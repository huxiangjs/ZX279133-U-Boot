// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE ZX279133 I2C controller driver ("i2c_zx", vendor compatible
 * "zte,zx-i2c").
 *
 * The vendor U-Boot carried this driver (registered in its device
 * registry, string "i2c_zx") but never instantiated it — no consumer.
 * The register layout and the transfer sequences below were
 * reverse-engineered from the vendor binary (u-boot.bin file offsets:
 * hw_init 0x6e55c, divider 0x6e460, start 0x6e82c, wait_done 0x6e4c0,
 * stop 0x6e410, xfer 0x6e94c; the vendor msg struct is U-Boot's struct
 * i2c_msg verbatim — addr@0, flags@4, len@8, buf@16, stride 0x18,
 * flags bit0 = I2C_M_RD).
 *
 * Register layout (base 0x14f03000 / 0x14f04000):
 *   CTRL      +0x04  bit0|bit1 = transfer mode select (1 for 7-bit,
 *                    3 when ADDR_H[2:0] != 0), bit4 = read direction,
 *                    bit6 = trigger/continue
 *   ADDR_H    +0x0c  target address >> 7 (10-bit support)
 *   ADDR_L    +0x10  target address & 0x7f
 *   CLK_DIV   +0x14  SCL divider: clamp(wclk/(freq*4) - 1, 2..255);
 *                    vendor clamps in unsigned arithmetic, so a zero
 *                    clock-frequency yields 255 (mirrored)
 *   CFG_A     +0x1c  0x9f at init/xfer start; bit7 re-set at stop
 *   CFG_B     +0x20  0x9f at init/xfer start; bits 4:0 = RX count-1
 *                    (read direction); bit7 re-set at stop
 *   DATA      +0x24  data register (byte values via 32-bit accesses)
 *   STATUS    +0x28  bit0 = done, bits 2:1 = error (NAK etc.),
 *                    bit6 = busy; write 0x80 clears
 *   TX_LVL    +0x2c  bits 7:2 = TX FIFO occupied count (FIFO size 32)
 *   RX_LVL    +0x30  bits 7:2 = RX FIFO available count
 *
 * Vendor hw_init post-config check (all must hold, else the vendor's
 * diagnostic codes -8/-32/-64/-128/-256/-512/-1024 are returned and
 * "i2c hardware inited error, ret=%d!" printed):
 *   (STATUS & 0xff) == 0; TX_LVL & 0xfc == 0 with bit1 = 1, bit0 = 0;
 *   RX_LVL & 0xfc == 0 with bit1 = 1, bit0 = 0.
 *
 * Transfer errors map to -EREMOTEIO (vendor: -121), matching the
 * uclass "slave did not ACK" convention so `i2c probe` enumerates
 * cleanly.  Deviations from the vendor code, all documented inline:
 * the start() return is propagated (vendor ignores it), and polling
 * loops carry a 10 us udelay between reads (vendor spins tight).
 *
 * Clocks: i2c_pclk/i2c_wclk on LSP1 CRM (registers 0x0c/0x10, gate
 * bits 0/1, no divider — wclk parent lsp1_100m per the vendor clock
 * tree).  U-Boot's clk driver models no rates, so the divider math
 * uses a fixed 100 MHz wclk.  "clock-frequency" is the target SCL
 * rate (vendor DTB: 100 kHz).
 *
 * Vendor properties not ported (no effect in the vendor code path or
 * no U-Boot consumer): interrupts, tx-pwrdown-gpio, resets.
 *
 * Board-level note (verified 2026-12-09): this peripheral
 * is NOT wired up in U-Boot.  The i2c0 pins (p0-6/p0-7) stay at mux 1
 * (GPIO) — the local pinctrl driver has no i2c function and the DTS
 * i2c node carries no pinctrl reference; the vendor DT maps the i2c0
 * function to mux 0 (its i2c0-pins state configs=[00 00], the same
 * per-pin mux encoding as pwm_pins).  With the controller's SDA/SCL
 * not connected to the physical pins, `i2c probe` reporting every
 * address valid is an ARTIFACT — the floating SDA input reads low and
 * produces a phantom ACK at each address — not a real bus result.
 * The board populates no i2c device, and internal pull-up control is
 * the vendor's proprietary pinconf (pu_bit/pd_bit), implemented by no
 * reference driver.  The driver itself is a faithful port of the
 * vendor RE (register interface confirmed by hw_init passing); see
 * RE_findings.md §E and AGENTS.md for the full investigation.
 */

#include <clk.h>
#include <errno.h>
#include <linux/types.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <asm/global_data.h>
#include <dm.h>
#include <i2c.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <log.h>
#include <time.h>

#define ZX_I2C_CTRL		0x04
#define ZX_I2C_ADDR_H		0x0c
#define ZX_I2C_ADDR_L		0x10
#define ZX_I2C_CLK_DIV		0x14
#define ZX_I2C_CFG_A		0x1c
#define ZX_I2C_CFG_B		0x20
#define ZX_I2C_DATA		0x24
#define ZX_I2C_STATUS		0x28
#define ZX_I2C_TX_LVL		0x2c
#define ZX_I2C_RX_LVL		0x30

#define ZX_I2C_CTRL_TRIGGER	BIT(6)
#define ZX_I2C_CTRL_READ	BIT(4)
#define ZX_I2C_STATUS_DONE	BIT(0)
#define ZX_I2C_STATUS_ERR	GENMASK(2, 1)
#define ZX_I2C_STATUS_BUSY	BIT(6)
#define ZX_I2C_STATUS_CLR	0x80
#define ZX_I2C_CFG_INIT		0x9f
#define ZX_I2C_CFG_FLUSH	BIT(7)
#define ZX_I2C_FIFO_SIZE	32

/* vendor polling guard / wait timeout, in ms (vendor: 1000 timer ticks) */
#define ZX_I2C_TIMEOUT_MS	1000

/* i2c wclk rate: no divider in the vendor clock tree (parent
 * lsp1_100m); U-Boot's clk driver models no rates — see the file
 * header.
 */
#define ZX_I2C_WCLK_RATE	100000000UL

struct zx_i2c_priv {
	void __iomem *base;
	struct clk pclk;
	struct clk wclk;
	uint clock_freq;	/* target SCL rate, Hz */
};

/*
 * Vendor post-init check (raw disasm 0x6e640): STATUS low byte must be
 * clear; TX_LVL/RX_LVL must have bits 7:2 clear, bit1 set, bit0 clear.
 * The negative return values are the vendor's diagnostic codes.
 */
static int zx_i2c_hw_check(struct zx_i2c_priv *priv)
{
	void __iomem *base = priv->base;
	u32 v;

	if (readl(base + ZX_I2C_STATUS) & 0xff)
		return -8;

	v = readl(base + ZX_I2C_TX_LVL);
	if (v & 0xfc)
		return -32;
	if (!(v & BIT(1)))
		return -64;
	if (v & BIT(0))
		return -128;

	v = readl(base + ZX_I2C_RX_LVL);
	if (v & 0xfc)
		return -256;
	if (!(v & BIT(1)))
		return -512;
	if (v & BIT(0))
		return -1024;

	return 0;
}

static int zx_i2c_hw_init(struct zx_i2c_priv *priv)
{
	void __iomem *base = priv->base;
	u32 q, div;
	int ret;

	writel(1, base + ZX_I2C_CTRL);

	/*
	 * SCL divider: clamp(rate / (clock-frequency * 4) - 1, 2..255).
	 * The vendor clamps in unsigned arithmetic — a zero
	 * clock-frequency wraps -1 to 0xffffffff and clamps to 255
	 * (mirrored; our DTS always sets 100 kHz).
	 */
	q = priv->clock_freq ?
	    ZX_I2C_WCLK_RATE / ((priv->clock_freq & 0x3fffffff) << 2) : 0;
	div = q - 1;
	if (div < 2)
		div = 2;
	else if (div > 255)
		div = 255;
	writel(div, base + ZX_I2C_CLK_DIV);

	writel(ZX_I2C_CFG_INIT, base + ZX_I2C_CFG_A);
	writel(ZX_I2C_CFG_INIT, base + ZX_I2C_CFG_B);

	ret = zx_i2c_hw_check(priv);
	if (ret)
		printf("i2c hardware inited error, ret=%d!\n", ret);

	return ret;
}

/*
 * Arm a transfer: clear status, set the config bits, wait for the
 * controller to go idle (busy bit clear), program the address and the
 * command word.  For reads, bits 4:0 of CFG_B get the RX count-1.
 */
static int zx_i2c_start(struct zx_i2c_priv *priv, u8 addr, bool rd, uint len)
{
	void __iomem *base = priv->base;
	unsigned long start;
	u32 cmd, val;

	writel(ZX_I2C_STATUS_CLR, base + ZX_I2C_STATUS);

	val = readl(base + ZX_I2C_CFG_A);
	writel(val | ZX_I2C_CFG_INIT, base + ZX_I2C_CFG_A);
	val = readl(base + ZX_I2C_CFG_B);
	writel(val | ZX_I2C_CFG_INIT, base + ZX_I2C_CFG_B);

	start = get_timer(0);
	while (readl(base + ZX_I2C_STATUS) & ZX_I2C_STATUS_BUSY) {
		if (get_timer(start) >= ZX_I2C_TIMEOUT_MS)
			return -EBUSY;
		udelay(10);
	}

	if (addr) {
		writel(addr & 0x7f, base + ZX_I2C_ADDR_L);
		writel(addr >> 7, base + ZX_I2C_ADDR_H);
	}

	/*
	 * Command: bit0|bit1 base mode (bit0 only when ADDR_H[2:0] == 0,
	 * i.e. plain 7-bit addressing), bit4 for the read direction.
	 */
	cmd = ((readl(base + ZX_I2C_ADDR_H) & 0x7) == 0) ? 1 : 3;
	if (rd) {
		cmd |= ZX_I2C_CTRL_READ;
		val = readl(base + ZX_I2C_CFG_B);
		val &= ~0x1fU;
		val |= len ? min(len, (uint)ZX_I2C_FIFO_SIZE) - 1 : 0;
		writel(val, base + ZX_I2C_CFG_B);
	}

	writel(cmd, base + ZX_I2C_CTRL);

	return 0;
}

/*
 * Wait for transfer completion.  Error bits (2:1) set -EIO (and print,
 * vendor behaviour: the loop keeps polling after an error report);
 * the done bit (0) ends the wait; a 1000 ms guard ends it with
 * -ETIMEDOUT.  STATUS is always cleared (0x80) at the end.
 */
static int zx_i2c_wait_done(struct zx_i2c_priv *priv)
{
	void __iomem *base = priv->base;
	unsigned long start = get_timer(0);
	u32 status;
	bool err_printed = false;
	int ret = 0;

	for (;;) {
		status = readl(base + ZX_I2C_STATUS);
		if (status & ZX_I2C_STATUS_ERR) {
			ret = -EIO;
			/* latch: print the error once, not on every poll
			 * iteration (a stuck ERR would spam the console for
			 * the whole timeout window) */
			if (!err_printed) {
				err_printed = true;
				printf("Failed for error,status  0x%x\n", status);
			}
		}
		if (status & ZX_I2C_STATUS_DONE)
			break;
		if (get_timer(start) >= ZX_I2C_TIMEOUT_MS) {
			ret = -ETIMEDOUT;
			printf("status 0x%x\n", status);
			break;
		}
		udelay(10);
	}

	writel(ZX_I2C_STATUS_CLR, base + ZX_I2C_STATUS);

	return ret;
}

/* Vendor stop (raw disasm 0x6e410): clear the CTRL trigger bit, re-set
 * the CFG bit7 (FIFO flush) on both config registers.
 */
static void zx_i2c_stop(struct zx_i2c_priv *priv)
{
	void __iomem *base = priv->base;

	writel(readl(base + ZX_I2C_CTRL) & ~ZX_I2C_CTRL_TRIGGER,
	       base + ZX_I2C_CTRL);
	writel(readl(base + ZX_I2C_CFG_B) | ZX_I2C_CFG_FLUSH,
	       base + ZX_I2C_CFG_B);
	writel(readl(base + ZX_I2C_CFG_A) | ZX_I2C_CFG_FLUSH,
	       base + ZX_I2C_CFG_A);
}

static int zx_i2c_xfer(struct udevice *bus, struct i2c_msg *msg, int nmsgs)
{
	struct zx_i2c_priv *priv = dev_get_priv(bus);
	void __iomem *base = priv->base;
	int i;

	for (i = 0; i < nmsgs; i++) {
		struct i2c_msg *m = &msg[i];
		u8 *buf = m->buf;
		uint len = m->len;
		bool rd = !!(m->flags & I2C_M_RD);
		unsigned long xfer_start;
		int ret;

		ret = zx_i2c_start(priv, m->addr & 0xff, rd, len);
		if (ret)
			return ret;	/* controller stuck (vendor ignores) */

		xfer_start = get_timer(0);

		if (rd) {
			/* trigger, then wait for the whole transfer */
			writel(readl(base + ZX_I2C_CTRL) | ZX_I2C_CTRL_TRIGGER,
			       base + ZX_I2C_CTRL);
			ret = zx_i2c_wait_done(priv);
			if (ret < 0)
				return -EREMOTEIO;	/* vendor: no stop */

			/*
			 * Drain the RX FIFO.  The vendor's 1000 ms guard
			 * falls through to the status check on expiry
			 * (mirrored below).
			 */
			while (len) {
				u32 lvl = (readl(base + ZX_I2C_RX_LVL) >> 2) &
					  0x3f;
				uint chunk = min(lvl, len);
				uint j;

				for (j = 0; j < chunk; j++)
					buf[j] = readl(base + ZX_I2C_DATA) &
						 0xff;
				buf += chunk;
				len -= chunk;
				if (!len)
					break;
				if (get_timer(xfer_start) >= ZX_I2C_TIMEOUT_MS)
					break;
			}

			if (readl(base + ZX_I2C_STATUS) & ZX_I2C_STATUS_ERR) {
				printf("Failed for error,status  0x%x\n",
				       readl(base + ZX_I2C_STATUS));
				ret = -EIO;
			} else if (len) {
				/*
				 * The drain loop timed out with bytes still
				 * unread — report the short read instead of
				 * silently succeeding with a partially
				 * filled buffer (the vendor's fall-through
				 * gave the caller no truncation signal).
				 */
				printf("i2c read truncated: %u byte(s) "
				       "unread\n", len);
				ret = -ETIMEDOUT;
			}
		} else {
			/*
			 * Write: push into the TX FIFO in chunks of the
			 * free space, trigger after every chunk (the
			 * do-while also covers the zero-length probe
			 * message, which the vendor triggers once).
			 */
			do {
				u32 occupied =
					(readl(base + ZX_I2C_TX_LVL) >> 2) &
					0x3f;
				uint chunk =
					min(ZX_I2C_FIFO_SIZE - occupied, len);
				uint j;

				for (j = 0; j < chunk; j++)
					writel(buf[j], base + ZX_I2C_DATA);
				buf += chunk;
				len -= chunk;
				writel(readl(base + ZX_I2C_CTRL) |
				       ZX_I2C_CTRL_TRIGGER, base + ZX_I2C_CTRL);
				if (!len)
					break;
				if (get_timer(xfer_start) >= ZX_I2C_TIMEOUT_MS)
					break;
			} while (len);

			ret = zx_i2c_wait_done(priv);
			if (ret < 0)
				return -EREMOTEIO;	/* vendor: no stop */
		}

		zx_i2c_stop(priv);
		if (ret)
			return -EREMOTEIO;
	}

	return 0;
}

static int zx_i2c_probe(struct udevice *dev)
{
	struct zx_i2c_priv *priv = dev_get_priv(dev);
	int ret;

	priv->base = dev_read_addr_ptr(dev);
	if (!priv->base)
		return -EINVAL;

	ret = clk_get_by_index(dev, 0, &priv->pclk);
	if (ret)
		return ret;
	ret = clk_enable(&priv->pclk);
	if (ret)
		return ret;

	ret = clk_get_by_index(dev, 1, &priv->wclk);
	if (ret)
		return ret;
	ret = clk_enable(&priv->wclk);
	if (ret)
		return ret;

	udelay(10);	/* vendor: settle after the clock enable */

	priv->clock_freq = dev_read_u32_default(dev, "clock-frequency",
						100000);

	return zx_i2c_hw_init(priv);
}

static const struct dm_i2c_ops zx_i2c_ops = {
	.xfer		= zx_i2c_xfer,
};

static const struct udevice_id zx_i2c_ids[] = {
	{ .compatible = "zte,zx-i2c" },
	{ }
};

U_BOOT_DRIVER(zx_i2c) = {
	.name	= "zx_i2c",
	.id	= UCLASS_I2C,
	.of_match = zx_i2c_ids,
	.ops	= &zx_i2c_ops,
	.probe	= zx_i2c_probe,
	.priv_auto = sizeof(struct zx_i2c_priv),
};