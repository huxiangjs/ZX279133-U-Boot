// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE ZX279133 clock controller driver (LSP0/LSP1 CRM)
 *
 * Two instances, one per clock-control block (vendor DTB
 * "zxic,lsp-clock" / "zte,lsp1_crm"; mainline reference
 * drivers/clk/clk-zx279133.c):
 *
 *   LSP0 @ 0x10d00000: uart0 / spifc clock control
 *   LSP1 @ 0x14f00000: mdio0 / mdio1 / wdt0 / wdt1 / efuse / pwm / i2c0 / i2c1
 *
 * Register layout (from the mainline clk driver):
 *   LSP1 mdioN (N=0,1): reg 0x04 + N*4
 *     bit 0      PCLK gate
 *     bit 1      WCLK gate
 *     bit 3      WCLK-path auxiliary enable (vendor-private)
 *     bit 4      block reset (1 = deasserted)
 *     bits 17:11 WCLK divider (7 bits)
 *   LSP1 wdtN:  reg 0x34 + N*4, bit 0 PCLK, bit 1 WCLK, bits 20:11 divider
 *   LSP1 efuse: reg 0x54, bit 0 PCLK, bit 1 WCLK
 *   LSP1 pwm:   reg 0x50, bit 0 PCLK, bit 1 WCLK
 *   LSP0 uart0: reg 0x24, bit 0 PCLK, bit 1 WCLK
 *   LSP0 spifc: reg 0x2c, bit 0 PCLK, bit 1 WCLK, bits 11:6 divider
 *
 * The MDIO WCLK enable folds the vendor GEPHY bring-up state into the
 * clock enable: gate + auxiliary bit + reset deassert + the board-
 * verified divider value (39), so a plain clk_enable() of mdioN_wclk
 * reproduces the vendor's atomic 0x1381b write.  The mainline driver
 * splits the reset into a separate reset controller; U-Boot has no
 * consumer for it, so it lives here.
 *
 * Consumers reference clocks through the standard DT mechanism:
 *   clocks = <&lsp1_crm ZX_CLK_MDIO0_WCLK>;
 *   clock-names = "mdio0_wclk";
 * and clk_get_by_name()/clk_enable().
 */

#include <errno.h>
#include <linux/types.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <asm/global_data.h>
#include <clk-uclass.h>
#include <clk.h>
#include <dm.h>
#include <asm/io.h>

/* Clock IDs (also used as the DT #clock-cells argument) */
enum zx_clk_id {
	ZX_CLK_MDIO0_PCLK = 0,
	ZX_CLK_MDIO0_WCLK,
	ZX_CLK_MDIO1_PCLK,
	ZX_CLK_MDIO1_WCLK,
	ZX_CLK_WDT0_PCLK,
	ZX_CLK_WDT0_WCLK,
	ZX_CLK_WDT1_PCLK,
	ZX_CLK_WDT1_WCLK,
	ZX_CLK_EFUSE_PCLK,
	ZX_CLK_EFUSE_WCLK,
	ZX_CLK_PWM_PCLK,
	ZX_CLK_PWM_WCLK,
	ZX_CLK_UART0_PCLK,
	ZX_CLK_UART0_WCLK,
	ZX_CLK_SPIFC_PCLK,
	ZX_CLK_SPIFC_WCLK,
	ZX_CLK_I2C0_PCLK,
	ZX_CLK_I2C0_WCLK,
	ZX_CLK_I2C1_PCLK,
	ZX_CLK_I2C1_WCLK,
	ZX_CLK_COUNT,
};

#define ZX_CLK_LSP0	0
#define ZX_CLK_LSP1	1

#define ZX_CLK_NO_DIV	0xff

struct zx_clk_desc {
	const char *name;
	u8 base_sel;	/* ZX_CLK_LSP0 / ZX_CLK_LSP1 */
	u16 reg_off;
	u8 gate_bit;	/* 0xff = no gate bit */
	u8 aux_bits;	/* extra bits OR-ed in on enable */
	u8 div_shift;	/* ZX_CLK_NO_DIV = no divider field */
	u8 div_width;
	u8 div_val;	/* ZX_CLK_NO_DIV = leave the divider alone */
};

static const struct zx_clk_desc zx_clks[ZX_CLK_COUNT] = {
	[ZX_CLK_MDIO0_PCLK] = { "mdio0_pclk", ZX_CLK_LSP1, 0x04, 0, 0,
				ZX_CLK_NO_DIV, 0, ZX_CLK_NO_DIV },
	[ZX_CLK_MDIO0_WCLK] = { "mdio0_wclk", ZX_CLK_LSP1, 0x04, 1, 0x18,
				11, 7, 39 },
	[ZX_CLK_MDIO1_PCLK] = { "mdio1_pclk", ZX_CLK_LSP1, 0x08, 0, 0,
				ZX_CLK_NO_DIV, 0, ZX_CLK_NO_DIV },
	[ZX_CLK_MDIO1_WCLK] = { "mdio1_wclk", ZX_CLK_LSP1, 0x08, 1, 0x18,
				11, 7, 39 },
	[ZX_CLK_WDT0_PCLK] = { "wdt0_pclk", ZX_CLK_LSP1, 0x34, 0, 0,
				ZX_CLK_NO_DIV, 0, ZX_CLK_NO_DIV },
	[ZX_CLK_WDT0_WCLK] = { "wdt0_wclk", ZX_CLK_LSP1, 0x34, 1, 0,
				11, 10, ZX_CLK_NO_DIV },
	[ZX_CLK_WDT1_PCLK] = { "wdt1_pclk", ZX_CLK_LSP1, 0x38, 0, 0,
				ZX_CLK_NO_DIV, 0, ZX_CLK_NO_DIV },
	[ZX_CLK_WDT1_WCLK] = { "wdt1_wclk", ZX_CLK_LSP1, 0x38, 1, 0,
				11, 10, ZX_CLK_NO_DIV },
	[ZX_CLK_EFUSE_PCLK] = { "efuse_pclk", ZX_CLK_LSP1, 0x54, 0, 0,
				ZX_CLK_NO_DIV, 0, ZX_CLK_NO_DIV },
	[ZX_CLK_EFUSE_WCLK] = { "efuse_wclk", ZX_CLK_LSP1, 0x54, 1, 0,
				ZX_CLK_NO_DIV, 0, ZX_CLK_NO_DIV },
	[ZX_CLK_PWM_PCLK] = { "pwm_pclk", ZX_CLK_LSP1, 0x50, 0, 0,
				ZX_CLK_NO_DIV, 0, ZX_CLK_NO_DIV },
	[ZX_CLK_PWM_WCLK] = { "pwm_wclk", ZX_CLK_LSP1, 0x50, 1, 0,
				ZX_CLK_NO_DIV, 0, ZX_CLK_NO_DIV },
	[ZX_CLK_UART0_PCLK] = { "uart0_pclk", ZX_CLK_LSP0, 0x24, 0, 0,
				ZX_CLK_NO_DIV, 0, ZX_CLK_NO_DIV },
	[ZX_CLK_UART0_WCLK] = { "uart0_wclk", ZX_CLK_LSP0, 0x24, 1, 0,
				ZX_CLK_NO_DIV, 0, ZX_CLK_NO_DIV },
	[ZX_CLK_SPIFC_PCLK] = { "spifc_pclk", ZX_CLK_LSP0, 0x2c, 0, 0,
				ZX_CLK_NO_DIV, 0, ZX_CLK_NO_DIV },
	[ZX_CLK_SPIFC_WCLK] = { "spifc_wclk", ZX_CLK_LSP0, 0x2c, 1, 0,
				6, 6, ZX_CLK_NO_DIV },
	/*
	 * I2C0/I2C1 (vendor DTB "i2c0_clk"/"i2c1_clk": regmap cell 2 = the
	 * gate register, reset-bit 0x04, mux-bits <0x09 0x01> = shift 9
	 * width 1 (same {shift width} encoding as div-bits), no divider —
	 * wclk parent is lsp1_100m like MDIO).
	 */
	[ZX_CLK_I2C0_PCLK] = { "i2c0_pclk", ZX_CLK_LSP1, 0x0c, 0, 0,
				ZX_CLK_NO_DIV, 0, ZX_CLK_NO_DIV },
	[ZX_CLK_I2C0_WCLK] = { "i2c0_wclk", ZX_CLK_LSP1, 0x0c, 1, 0,
				ZX_CLK_NO_DIV, 0, ZX_CLK_NO_DIV },
	[ZX_CLK_I2C1_PCLK] = { "i2c1_pclk", ZX_CLK_LSP1, 0x10, 0, 0,
				ZX_CLK_NO_DIV, 0, ZX_CLK_NO_DIV },
	[ZX_CLK_I2C1_WCLK] = { "i2c1_wclk", ZX_CLK_LSP1, 0x10, 1, 0,
				ZX_CLK_NO_DIV, 0, ZX_CLK_NO_DIV },
};

struct zx_clk_priv {
	void __iomem *base;
	u8 base_sel;
};

static const struct zx_clk_desc *zx_clk_find(unsigned id)
{
	if (id >= ZX_CLK_COUNT)
		return NULL;

	return &zx_clks[id];
}

static int zx_clk_enable(struct clk *clk)
{
	struct udevice *dev = clk->dev;
	struct zx_clk_priv *priv = dev_get_priv(dev);
	const struct zx_clk_desc *d = zx_clk_find(clk->id);
	u32 val;

	if (!d || d->base_sel != priv->base_sel)
		return -EINVAL;

	val = readl(priv->base + d->reg_off);
	if (d->gate_bit != 0xff)
		val |= BIT(d->gate_bit);
	val |= d->aux_bits;
	if (d->div_shift != ZX_CLK_NO_DIV && d->div_val != ZX_CLK_NO_DIV) {
		u32 mask = GENMASK(d->div_shift + d->div_width - 1,
				   d->div_shift);

		val = (val & ~mask) | ((u32)d->div_val << d->div_shift);
	}
	writel(val, priv->base + d->reg_off);

	return 0;
}

static int zx_clk_disable(struct clk *clk)
{
	struct udevice *dev = clk->dev;
	struct zx_clk_priv *priv = dev_get_priv(dev);
	const struct zx_clk_desc *d = zx_clk_find(clk->id);

	if (!d || d->base_sel != priv->base_sel)
		return -EINVAL;
	if (d->gate_bit == 0xff)
		return 0;

	writel(readl(priv->base + d->reg_off) & ~BIT(d->gate_bit),
	       priv->base + d->reg_off);

	return 0;
}

static ulong zx_clk_get_rate(struct clk *clk)
{
	/*
	 * Rate reporting is not modelled: the parent tree (PLL/mux) is
	 * programmed by the first stage and no U-Boot consumer reads a
	 * clock rate on this SoC.
	 */
	return 0;
}

#if IS_ENABLED(CONFIG_CMD_CLK)
/*
 * zx_clk_dump() — the "clk dump" command hook.  Newer U-Boot (2026.10)
 * turned cmd/clk.c's soc_clk_dump() into a *static* function (no longer
 * an __weak symbol to override) and moved the per-controller dump onto
 * the clk_ops .dump hook, which it calls once per probed CLK device.
 * So instead of a global soc_clk_dump(), dump the CRM register state of
 * every clock this controller instance manages (filtered by base_sel):
 * the raw register, the gate bit and the divider field.  This shows the
 * bring-up effect directly, e.g. mdio0_wclk gate=on div=39 (register
 * 0x1381b) after the GEPHY bring-up enabled it.  Rate is not modelled
 * (get_rate() returns 0), so the register view is the useful one.
 */
static void zx_clk_dump(struct udevice *dev)
{
	struct zx_clk_priv *priv = dev_get_priv(dev);
	int i;

	for (i = 0; i < ZX_CLK_COUNT; i++) {
		const struct zx_clk_desc *d = &zx_clks[i];
		u32 val;

		if (d->base_sel != priv->base_sel)
			continue;

		val = readl(priv->base + d->reg_off);
		printf("%-13s reg[%02x]  0x%08x  ", d->name, d->reg_off, val);
		if (d->gate_bit != 0xff)
			printf("gate=%s", (val & BIT(d->gate_bit)) ? "on" : "off");
		if (d->div_shift != ZX_CLK_NO_DIV)
			printf(" div=%u",
			       (u32)((val >> d->div_shift) &
				     GENMASK(d->div_width - 1, 0)));
		printf("\n");
	}
}
#endif

static const struct clk_ops zx_clk_ops = {
	.enable		= zx_clk_enable,
	.disable	= zx_clk_disable,
	.get_rate	= zx_clk_get_rate,
#if IS_ENABLED(CONFIG_CMD_CLK)
	.dump		= zx_clk_dump,
#endif
};

static int zx_clk_ofdata_to_platdata(struct udevice *dev)
{
	struct zx_clk_priv *priv = dev_get_priv(dev);
	fdt_addr_t addr = dev_read_addr(dev);

	if (addr == FDT_ADDR_T_NONE)
		return -EINVAL;

	priv->base = (void __iomem *)addr;

	/* Which block this instance belongs to is fixed by its address. */
	if (addr == 0x10d00000UL)
		priv->base_sel = ZX_CLK_LSP0;
	else if (addr == 0x14f00000UL)
		priv->base_sel = ZX_CLK_LSP1;
	else
		return -EINVAL;

	return 0;
}

static const struct udevice_id zx_clk_ids[] = {
	{ .compatible = "zxic,lsp-clock" },
	{ .compatible = "zte,lsp1_crm" },
	{ /* sentinel */ }
};

U_BOOT_DRIVER(zx_clk) = {
	.name		= "zx_clk",
	.id		= UCLASS_CLK,
	.of_match	= zx_clk_ids,
	.ops		= &zx_clk_ops,
	.of_to_plat = zx_clk_ofdata_to_platdata,
	.priv_auto = sizeof(struct zx_clk_priv),
};