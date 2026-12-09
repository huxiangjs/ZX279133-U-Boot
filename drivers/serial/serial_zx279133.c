// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE (Sanechips) ZX279133 UART (PL011 variant).
 *
 * This UART uses a radically different register map from the standard
 * ARM PL011 (see include/linux/amba/serial.h), so the generic
 * serial_pl01x driver cannot be reused; this is a dedicated driver.
 *
 * The UART WCLK (25 MHz) and PCLK are already enabled by the vendor
 * first stage (which prints the boot banner on this port), so this
 * driver only configures the baud rate, 8N1 framing and enables the
 * port.
 */

#include <errno.h>
#include <linux/types.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <asm/global_data.h>
#include <dm.h>
#include <asm/io.h>
#include <linux/compiler.h>
#include <linux/delay.h>
#include <serial.h>
#include <mach/zx279133.h>

/* ZTE PL011 register offsets (non-standard). */
#define ZX_UART_DR		0x04
#define ZX_UART_FR		0x14
#define ZX_UART_IBRD		0x24
#define ZX_UART_FBRD		0x28
#define ZX_UART_LCRH		0x30
#define ZX_UART_CR		0x34

/*
 * Flag register bits.  FR bit 4 is the standard PL011 "RXFE" bit,
 * i.e. RX FIFO EMPTY (1 = empty, 0 = data present).
 */
#define ZX_UART_FR_RXFE		BIT(4)
#define ZX_UART_FR_TXFF		BIT(5)

/* Control register bits. */
#define ZX_UART_CR_UARTEN	BIT(0)
#define ZX_UART_CR_TXE		BIT(8)
#define ZX_UART_CR_RXE		BIT(9)

/* Line-control register bits. */
#define ZX_UART_LCRH_FEN		BIT(4)
#define ZX_UART_LCRH_WLEN_8		0x60

#define ZX_UART_WCLK_HZ_DEFAULT	25000000

struct zx_uart_priv {
	void __iomem *base;
	unsigned int wclk_hz;
};

static int zx_uart_putc(struct udevice *dev, const char ch)
{
	struct zx_uart_priv *priv = dev_get_priv(dev);
	unsigned int timeout = 10000;

	/*
	 * Wait for TX FIFO space with a bounded timeout; if the FIFO is
	 * stuck, drop the wait and write anyway (the byte is lost).
	 */
	while (readl(priv->base + ZX_UART_FR) & ZX_UART_FR_TXFF && timeout--)
		udelay(1);

	writel((unsigned int)ch, priv->base + ZX_UART_DR);

	return 0;
}

static int zx_uart_getc(struct udevice *dev)
{
	struct zx_uart_priv *priv = dev_get_priv(dev);

	/* RXFE bit (bit 4) SET = RX FIFO empty = no data available. */
	if (readl(priv->base + ZX_UART_FR) & ZX_UART_FR_RXFE)
		return -EAGAIN;

	return readl(priv->base + ZX_UART_DR) & 0xff;
}

static int zx_uart_pending(struct udevice *dev, bool input)
{
	struct zx_uart_priv *priv = dev_get_priv(dev);
	unsigned int fr = readl(priv->base + ZX_UART_FR);

	if (input)
		/* data present = RX FIFO not empty (bit 4 clear) */
		return !(fr & ZX_UART_FR_RXFE);
	return !(fr & ZX_UART_FR_TXFF);
}

static int zx_uart_setbrg(struct udevice *dev, int baudrate)
{
	struct zx_uart_priv *priv = dev_get_priv(dev);
	unsigned int divisor, ibrd, fbrd;

	if (!baudrate)
		return -EINVAL;	/* guard: a zero divisor silently mis-rates the port */

	divisor = priv->wclk_hz / 16;
	ibrd = divisor / baudrate;

	fbrd = ((divisor % baudrate) * 64 + baudrate / 2) / baudrate;

	writel(0, priv->base + ZX_UART_CR);		/* disable while configuring */
	writel(fbrd, priv->base + ZX_UART_FBRD);
	writel(ibrd, priv->base + ZX_UART_IBRD);
	writel(ZX_UART_LCRH_WLEN_8 | ZX_UART_LCRH_FEN, priv->base + ZX_UART_LCRH);
	writel(ZX_UART_CR_UARTEN | ZX_UART_CR_TXE | ZX_UART_CR_RXE,
	       priv->base + ZX_UART_CR);

	return 0;
}

static int zx_uart_probe(struct udevice *dev)
{
	struct zx_uart_priv *priv = dev_get_priv(dev);
	fdt_addr_t base;

	base = dev_read_addr(dev);
	if (base == FDT_ADDR_T_NONE)
		return -EINVAL;

	priv->base = (void __iomem *)base;
	priv->wclk_hz = dev_read_u32_default(dev, "clock-frequency",
					      ZX_UART_WCLK_HZ_DEFAULT);

	return zx_uart_setbrg(dev, gd->baudrate);
}

static const struct dm_serial_ops zx_uart_ops = {
	.putc = zx_uart_putc,
	.getc = zx_uart_getc,
	.pending = zx_uart_pending,
	.setbrg = zx_uart_setbrg,
};

static const struct udevice_id zx_uart_ids[] = {
	{ .compatible = "zte,zx279133-uart" },
	{ .compatible = "arm,pl011" },
	{ }
};

U_BOOT_DRIVER(serial_zx279133) = {
	.name = "serial_zx279133",
	.id = UCLASS_SERIAL,
	.of_match = of_match_ptr(zx_uart_ids),
	.probe = zx_uart_probe,
	.ops = &zx_uart_ops,
	.flags = DM_FLAG_PRE_RELOC,
	.priv_auto = sizeof(struct zx_uart_priv),
};
