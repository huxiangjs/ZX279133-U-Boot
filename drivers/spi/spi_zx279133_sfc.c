// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE (Sanechips) ZX279133 Serial Flash Controller (SFC).
 *
 * The controller exposes a 64-byte (16 x 32-bit word) FIFO that is
 * streamed in PIO while a command is active.
 *
 * Per-transfer sequence (matches the vendor firmware's SFC driver):
 *
 *   1. wait until CTRL.START is clear (engine idle)
 *   2. select chip 0 (LSP0 0x2c bit29 = 0)
 *   3. TRIGGER = 1
 *   4. COMMAND = opcode
 *   5. CFG = 0x0001c440
 *   6. MODE / FORMAT / ADDRESS / LENGTH
 *   7. IRQ_STATUS = 0xff (clear), IRQ_ENABLE = 0x37
 *   8. CTRL = 1 (start)
 *   9. stream the FIFO (TX fill / RX drain; poll FIFO_STATUS, error
 *      = STATUS & 0x36)
 *  10. wait until STATUS & 0x37 (done = bit0, or error)
 *  11. TRIGGER = 0
 *
 * The bootrom leaves the SFC clocked and out of reset (LSP0 0x2c =
 * 0x1b: PCLK/WCLK enabled, WCLK divider 0, reset released, CS0) with
 * the 100 MHz WCLK source gate on (TOPCRM 0x38 bit16), so no clock
 * programming is needed.  The SFC is reset at probe time (assert, 10 ms
 * hold, deassert) to clear any stale engine state left by a previous
 * boot or power event.
 */

#include <errno.h>
#include <linux/types.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <asm/global_data.h>
#include <dm.h>
#include <linux/delay.h>
#include <linux/compiler.h>
#include <linux/io.h>
#include <spi.h>
#include <spi-mem.h>
#include <time.h>
#include <errno.h>
#include <mach/zx279133.h>

#define SFC_TIMEOUT_MS		100
#define SFC_DONE_TIMEOUT_MS	1000
#define SFC_RESET_HOLD_MS	10

struct zx_sfc_priv {
	void __iomem *base;
};

static inline u32 zx_sfc_read(struct zx_sfc_priv *sfc, unsigned int reg)
{
	return readl(sfc->base + reg);
}

static inline void zx_sfc_write(struct zx_sfc_priv *sfc, unsigned int reg,
				u32 value)
{
	writel(value, sfc->base + reg);
}

/* Chip select: LSP0 0x2c bit29; 0 selects CS0 (only chip we have). */
static void zx_sfc_cs_select(unsigned int cs)
{
	void __iomem *lsp = (void __iomem *)ZX279133_LSP0_BASE;

	if (cs)
		setbits_32(lsp + LSP0_SPIFC_CLK_CTRL, LSP0_SPIFC_CS);
	else
		clrbits_32(lsp + LSP0_SPIFC_CLK_CTRL, LSP0_SPIFC_CS);
}

/*
 * SFC reset: assert (clear the release bit), hold for 10 ms (the
 * controller's reset hold time), deassert (set the release bit).
 */
static void zx_sfc_reset(struct zx_sfc_priv *sfc)
{
	void __iomem *lsp = (void __iomem *)ZX279133_LSP0_BASE;
	unsigned long start;

	clrbits_32(lsp + LSP0_SPIFC_CLK_CTRL, LSP0_SPIFC_RESET);
	start = get_timer(0);
	while (get_timer(start) < SFC_RESET_HOLD_MS)
		;
	setbits_32(lsp + LSP0_SPIFC_CLK_CTRL, LSP0_SPIFC_RESET);
}

/* Wait until the engine is idle (CTRL.START clear). */
static int zx_sfc_wait_idle(struct zx_sfc_priv *sfc)
{
	unsigned long start = get_timer(0);

	while (zx_sfc_read(sfc, SFC_CTRL) & SFC_CTRL_START) {
		if (get_timer(start) >= SFC_TIMEOUT_MS)
			return -ETIMEDOUT;
	}
	return 0;
}

/*
 * Wait until the FIFO condition described by mask (RX count / TX space
 * field of FIFO_STATUS) is satisfied, or an error is reported.
 */
static int zx_sfc_wait_fifo(struct zx_sfc_priv *sfc, u32 mask)
{
	unsigned long start = get_timer(0);

	while (!(zx_sfc_read(sfc, SFC_FIFO_STATUS) & mask) &&
	       !(zx_sfc_read(sfc, SFC_STATUS) & SFC_STATUS_ERROR_MASK)) {
		if (get_timer(start) >= SFC_TIMEOUT_MS)
			return -ETIMEDOUT;
	}
	if (zx_sfc_read(sfc, SFC_STATUS) & SFC_STATUS_ERROR_MASK)
		return -EIO;
	return 0;
}

static int zx_sfc_tx_pio(struct zx_sfc_priv *sfc, const u8 *buf,
			 unsigned int len)
{
	while (len) {
		u32 words;
		int ret;

		ret = zx_sfc_wait_fifo(sfc, SFC_FIFO_TX_SPACE);
		if (ret)
			return ret;

		words = (zx_sfc_read(sfc, SFC_FIFO_STATUS) &
			 SFC_FIFO_TX_SPACE) >> 16;
		while (words-- && len) {
			u32 value = 0;
			unsigned int count = min_t(unsigned int, len,
						   sizeof(value));

			memcpy(&value, buf, count);
			zx_sfc_write(sfc, SFC_FIFO, value);
			buf += count;
			len -= count;
		}
	}
	return 0;
}

static int zx_sfc_rx_pio(struct zx_sfc_priv *sfc, u8 *buf, unsigned int len)
{
	while (len) {
		u32 words;
		int ret;

		ret = zx_sfc_wait_fifo(sfc, SFC_FIFO_RX_COUNT);
		if (ret)
			return ret;

		words = (zx_sfc_read(sfc, SFC_FIFO_STATUS) &
			 SFC_FIFO_RX_COUNT) >> 8;
		while (words-- && len) {
			u32 value = zx_sfc_read(sfc, SFC_FIFO);
			unsigned int count = min_t(unsigned int, len,
						   sizeof(value));

			memcpy(buf, &value, count);
			buf += count;
			len -= count;
		}
	}
	return 0;
}

/* Wait for completion: STATUS & 0x37 (done bit0, or any error bit). */
static int zx_sfc_wait_done(struct zx_sfc_priv *sfc)
{
	unsigned long start = get_timer(0);
	u32 status;

	while (((status = zx_sfc_read(sfc, SFC_STATUS)) &
	       SFC_STATUS_DONE_OR_ERR) == 0) {
		if (get_timer(start) >= SFC_DONE_TIMEOUT_MS)
			return -ETIMEDOUT;
	}
	if (status & SFC_STATUS_ERROR_MASK)
		return -EIO;
	return 0;
}

/* Execute one SFC operation (per-transfer sequence in the header). */
static int zx_sfc_xfer(struct zx_sfc_priv *sfc, const struct spi_mem_op *op)
{
	u32 mode = 0;
	u32 format = 0;
	unsigned int data_len = op->data.nbytes;
	int ret;

	ret = zx_sfc_wait_idle(sfc);
	if (ret) {
		/* Engine stuck: toggle the reset and retry once. */
		zx_sfc_reset(sfc);
		ret = zx_sfc_wait_idle(sfc);
		if (ret)
			return ret;
	}

	zx_sfc_cs_select(0);

	if (op->addr.nbytes) {
		format |= (op->addr.nbytes - 1) << SFC_FORMAT_ADDR_SHIFT;
		mode |= SFC_MODE_ADDRESS;
		if (op->addr.buswidth >= 2)
			format |= SFC_FORMAT_ADDR_BUSWIDTH;
	}

	if (op->dummy.nbytes) {
		unsigned int width = op->dummy.buswidth ?: 1;
		unsigned int whole = op->dummy.nbytes / width;
		unsigned int rem = op->dummy.nbytes % width;

		/*
		 * Split-byte dummy encoding: whole 16-bit groups in the
		 * upper field, remaining bits in the lower field.
		 */
		mode |= SFC_MODE_DUMMY;
		format |= (whole << SFC_FORMAT_DUMMY_WHOLE_SHIFT) |
			  (((rem << 3) / width) << SFC_FORMAT_DUMMY_REM_SHIFT);
	}

	if (op->data.buswidth == 2)
		format |= SFC_FORMAT_DATA_DUAL;
	else if (op->data.buswidth == 4)
		format |= SFC_FORMAT_DATA_QUAD;

	if (op->data.dir == SPI_MEM_DATA_IN)
		mode |= SFC_MODE_DATA_IN;
	else if (op->data.dir == SPI_MEM_DATA_OUT)
		mode |= SFC_MODE_DATA_OUT;

	zx_sfc_write(sfc, SFC_TRIGGER, SFC_TRIGGER_ON);
	zx_sfc_write(sfc, SFC_COMMAND, op->cmd.opcode);
	zx_sfc_write(sfc, SFC_CFG, SFC_CFG_DEFAULT);
	zx_sfc_write(sfc, SFC_MODE, mode);
	zx_sfc_write(sfc, SFC_FORMAT, format);
	zx_sfc_write(sfc, SFC_ADDRESS, (u32)op->addr.val);
	zx_sfc_write(sfc, SFC_LENGTH, data_len ? data_len - 1 : 0);
	zx_sfc_write(sfc, SFC_IRQ_STATUS, SFC_IRQ_CLEAR_ALL);
	zx_sfc_write(sfc, SFC_IRQ_ENABLE, SFC_IRQ_ALL);
	zx_sfc_write(sfc, SFC_CTRL, SFC_CTRL_START);

	if (op->data.dir == SPI_MEM_DATA_OUT && data_len)
		ret = zx_sfc_tx_pio(sfc, op->data.buf.out, data_len);
	else if (op->data.dir == SPI_MEM_DATA_IN && data_len)
		ret = zx_sfc_rx_pio(sfc, op->data.buf.in, data_len);
	else
		ret = 0;

	if (!ret)
		ret = zx_sfc_wait_done(sfc);

	zx_sfc_write(sfc, SFC_TRIGGER, SFC_TRIGGER_OFF);
	return ret;
}

static bool zx_sfc_supports_op(struct spi_slave *slave,
			       const struct spi_mem_op *op)
{
	/*
	 * The command phase is always one-bit on this controller.  Only
	 * one-bit (standard SPI) operations are advertised so the
	 * SPI-NAND core uses its 1-bit op variants (0x03/0x13, 0x02/0x12,
	 * 0x9F, 0xFF, 0xC0, ...).
	 */
	if (op->cmd.buswidth != 1)
		return false;
	if (op->addr.nbytes > 4)
		return false;
	if (op->addr.nbytes != 0 && op->addr.buswidth != 1)
		return false;
	if (op->dummy.buswidth != 0 && op->dummy.buswidth != 1)
		return false;
	if (op->data.buswidth != 0 && op->data.buswidth != 1)
		return false;
	return true;
}

static int zx_sfc_adjust_op_size(struct spi_slave *slave,
				 struct spi_mem_op *op)
{
	/* PIO streams the FIFO while the command is active: no size cap. */
	return 0;
}

static int zx_sfc_exec_op(struct spi_slave *slave, const struct spi_mem_op *op)
{
	struct udevice *bus = slave->dev->parent;
	struct zx_sfc_priv *sfc = dev_get_priv(bus);

	if (!zx_sfc_supports_op(slave, op))
		return -EOPNOTSUPP;

	return zx_sfc_xfer(sfc, op);
}

static const struct spi_controller_mem_ops zx_sfc_mem_ops = {
	.adjust_op_size = zx_sfc_adjust_op_size,
	.supports_op = zx_sfc_supports_op,
	.exec_op = zx_sfc_exec_op,
};

/*
 * The WCLK is fixed by the bootrom (100 MHz parent, divider 0) and the
 * chip-select / buswidth are handled inside the transfer, so the speed
 * and mode callbacks are no-ops.  Without them the DM SPI core rejects
 * every spi_mem operation with -EINVAL before exec runs.
 */
static int zx_sfc_set_speed(struct udevice *bus, uint hz)
{
	return 0;
}

static int zx_sfc_set_mode(struct udevice *bus, uint mode)
{
	return 0;
}

static const struct dm_spi_ops zx_sfc_ops = {
	.mem_ops = &zx_sfc_mem_ops,
	.set_speed = zx_sfc_set_speed,
	.set_mode = zx_sfc_set_mode,
};

static int zx_sfc_probe(struct udevice *bus)
{
	struct zx_sfc_priv *sfc = dev_get_priv(bus);
	fdt_addr_t base;

	base = dev_read_addr(bus);
	if (base == FDT_ADDR_T_NONE)
		return -EINVAL;

	sfc->base = (void __iomem *)base;

	/*
	 * Select CS0, then assert / 10 ms / deassert the SFC reset to
	 * clear any stale engine state.  The clock (100 MHz WCLK,
	 * divider 0) and the CS routing are inherited from the bootrom
	 * and left as-is.
	 */
	zx_sfc_cs_select(0);
	zx_sfc_reset(sfc);

	return 0;
}

static const struct udevice_id zx_sfc_ids[] = {
	{ .compatible = "zte,zx279133-sfc" },
	{ }
};

U_BOOT_DRIVER(zx279133_sfc) = {
	.name = "zx279133_sfc",
	.id = UCLASS_SPI,
	.of_match = zx_sfc_ids,
	.probe = zx_sfc_probe,
	.ops = &zx_sfc_ops,
	.priv_auto = sizeof(struct zx_sfc_priv),
};
