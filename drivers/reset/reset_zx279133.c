// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE ZX279133 reset controller driver
 *
 * Two instances (vendor DTB "zte,zx296718-reset"):
 *   toprst@10e10060  — top-level reset control (the vendor WDT path
 *                      pulses bit 7 here)
 *   localrst@10e10070 — peripheral local resets; the 2.5G uni-serdes
 *                      RX/TX resets are bits 4/5 (board-verified: bit 0
 *                      must stay untouched, clearing it hangs the board)
 *
 * Reset model: one 32-bit control register at the block base; reset ID
 * n = bit n (1 = deasserted / not in reset).  assert clears the bit,
 * deassert sets it — matching the vendor's read-modify-write pulses.
 */

#include <errno.h>
#include <linux/types.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <asm/global_data.h>
#include <dm.h>
#include <reset-uclass.h>
#include <asm/io.h>

struct zx_reset_priv {
	void __iomem *base;
};

static int zx_reset_assert(struct reset_ctl *reset_ctl)
{
	struct zx_reset_priv *priv = dev_get_priv(reset_ctl->dev);

	if (reset_ctl->id >= 32)
		return -EINVAL;

	writel(readl(priv->base) & ~BIT(reset_ctl->id), priv->base);

	return 0;
}

static int zx_reset_deassert(struct reset_ctl *reset_ctl)
{
	struct zx_reset_priv *priv = dev_get_priv(reset_ctl->dev);

	if (reset_ctl->id >= 32)
		return -EINVAL;

	writel(readl(priv->base) | BIT(reset_ctl->id), priv->base);

	return 0;
}

static int zx_reset_status(struct reset_ctl *reset_ctl)
{
	struct zx_reset_priv *priv = dev_get_priv(reset_ctl->dev);

	if (reset_ctl->id >= 32)
		return -EINVAL;

	return !(readl(priv->base) & BIT(reset_ctl->id));
}

static const struct reset_ops zx_reset_ops = {
	.rst_assert	= zx_reset_assert,
	.rst_deassert	= zx_reset_deassert,
	.rst_status	= zx_reset_status,
};

static int zx_reset_ofdata_to_platdata(struct udevice *dev)
{
	struct zx_reset_priv *priv = dev_get_priv(dev);
	fdt_addr_t addr = dev_read_addr(dev);

	if (addr == FDT_ADDR_T_NONE)
		return -EINVAL;

	priv->base = (void __iomem *)addr;

	return 0;
}

static const struct udevice_id zx_reset_ids[] = {
	{ .compatible = "zte,zx296718-reset" },
	{ /* sentinel */ }
};

U_BOOT_DRIVER(zx_reset) = {
	.name		= "zx_reset",
	.id		= UCLASS_RESET,
	.of_match	= zx_reset_ids,
	.ops		= &zx_reset_ops,
	.of_to_plat = zx_reset_ofdata_to_platdata,
	.priv_auto = sizeof(struct zx_reset_priv),
};