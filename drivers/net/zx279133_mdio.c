// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE (Sanechips) ZX279133 MDIO bus controller
 *
 * The SoC exposes two MDIO controllers (MDIO0 at 0x14f01000, MDIO1 at
 * 0x14f02000).  Each is a small hardware engine: a control register arms a
 * single transfer, a status register reports completion.
 *
 * Layout (relative to the controller base):
 *   0x04  write data
 *   0x08  read data
 *   0x10  status   (bit0 = transfer done)
 *   0x14  control
 *
 * The control register encodes a single transfer:
 *   bits 4:0   register number (clause-22: register; clause-45: MMD number
 *               for wide registers, register for short ones - see below)
 *   bits 9:5   PHY address
 *   bits 11:10 operation  (clause-22: 0x1 = write, 0x2 = read;
 *                          clause-45: 0 = address phase, 1 = data write,
 *                          3 = data read)
 *   bit  13    clause-45 mode
 *   bit  14    start
 *
 * Clause-45 transfers are two-phase (phase 1, OP = 0, arms the address;
 * phase 2, OP = 1/3, writes or reads the data word).  The 5-bit control
 * field (bits 4:0) and the 16-bit device register (0x0c) swap roles
 * between the two access widths:
 *   short register (<= 0x1f): register in bits 4:0, MMD in 0x0c
 *   wide register (16-bit):   MMD in bits 4:0, register in 0x0c
 *
 * MDIO0 also carries the four built-in 1000BASE-X (GEPHY) transceivers at
 * clause-22 addresses 0x0a-0x0d.  Those PHYs are not visible on the bus
 * until the board-level GEPHY bring-up has run (pin mux, PHY power/reset
 * pulse, MDIO clock setup, per-PHY initialization); it is performed in
 * probe() for the instance flagged "zxic,gephy-bus" in the device tree.
 */

#include <errno.h>
#include <linux/types.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <asm/global_data.h>
#include <dm.h>
#include <dm/pinctrl.h>
#include <clk.h>
#include <asm/io.h>
#include <errno.h>
#include <miiphy.h>
#include <linux/delay.h>
#include <linux/bitfield.h>

#define ZX_MDIO_WRITE_DATA		0x04
#define ZX_MDIO_READ_DATA		0x08
#define ZX_MDIO_C45_DEVAD		0x0c
#define ZX_MDIO_STATUS			0x10
#define ZX_MDIO_CONTROL			0x14

#define ZX_MDIO_STATUS_DONE		BIT(0)

#define ZX_MDIO_CONTROL_REG		GENMASK(4, 0)
#define ZX_MDIO_CONTROL_PHY		GENMASK(9, 5)
#define ZX_MDIO_CONTROL_OP		GENMASK(11, 10)
#define ZX_MDIO_CONTROL_READY		BIT(12)
#define ZX_MDIO_CONTROL_C45		BIT(13)
#define ZX_MDIO_CONTROL_START		BIT(14)

#define ZX_MDIO_OP_WRITE		1
#define ZX_MDIO_OP_READ			2

/* clause-45 phase operations (with the C45 bit set) */
#define ZX_MDIO_OP_C45_ADDR		0
#define ZX_MDIO_OP_C45_WRITE		1
#define ZX_MDIO_OP_C45_READ		3

#define ZX_MDIO_POLL_US			1
#define ZX_MDIO_TIMEOUT_US		10000

/* GEPHY (built-in 1000BASE-X PHY) board bring-up registers */
/*
 * GEPHY power/reset control block (0x15600018): pulsed directly in the
 * bring-up below — it is a PHY power-sequencing block, not a GPIO/clk/
 * pinctrl resource, so it stays a direct register write.  The pin-mux
 * and MDIO clock steps go through the pinctrl / clk uclass APIs.
 */
#define ZX_GEPHY_PWR			0x15600000UL + 0x18

#define ZX_GEPHY_ADDR0			0x0a
#define ZX_GEPHY_COUNT			4

/*
 * GEPHY extended registers are reached through the clause-22 indirect
 * pair: the selector goes to register 0x10, the data word to 0x11.
 */
#define ZX_GEPHY_IND_SEL_REG		0x10
#define ZX_GEPHY_IND_DATA_REG		0x11

struct zx_mdio_priv {
	phys_addr_t base;
	bool gephy_bus;
};

static int zx_mdio_transfer(struct zx_mdio_priv *priv, u32 control)
{
	unsigned int status;
	int ret;
	int i;

	writel(0, priv->base + ZX_MDIO_STATUS);
	writel(control | ZX_MDIO_CONTROL_START,
	       priv->base + ZX_MDIO_CONTROL);

	ret = -ETIMEDOUT;
	for (i = 0; i < ZX_MDIO_TIMEOUT_US; i++) {
		status = readl(priv->base + ZX_MDIO_STATUS);
		if (status & ZX_MDIO_STATUS_DONE) {
			ret = 0;
			break;
		}
		udelay(ZX_MDIO_POLL_US);
	}

	/* deassert the transfer */
	writel(0, priv->base + ZX_MDIO_STATUS);
	writel(control, priv->base + ZX_MDIO_CONTROL);

	return ret;
}

/*
 * Engine idle state.  The vendor normalizes both instances at bus
 * registration time: start and C45/op bits cleared, the ready bit (12)
 * set, empty device register.  The transfers below always re-prepare the
 * full control word, so this only sets the resting state.
 */
static void zx_mdio_engine_init(struct zx_mdio_priv *priv)
{
	writel(readl(priv->base + ZX_MDIO_CONTROL) &
	       ~(ZX_MDIO_CONTROL_START | ZX_MDIO_CONTROL_OP |
		 ZX_MDIO_CONTROL_C45),
	       priv->base + ZX_MDIO_CONTROL);
	writel(0, priv->base + ZX_MDIO_STATUS);
	writel(readl(priv->base + ZX_MDIO_CONTROL) | ZX_MDIO_CONTROL_READY,
	       priv->base + ZX_MDIO_CONTROL);
	writel(0, priv->base + ZX_MDIO_C45_DEVAD);
}

static int zx_mdio_c22_control(int addr, int regnum, u32 op, u32 *control)
{
	if (addr < 0 || addr > 0x1f || regnum < 0 || regnum > 0x1f)
		return -EINVAL;

	*control = FIELD_PREP(ZX_MDIO_CONTROL_OP, op) |
		   FIELD_PREP(ZX_MDIO_CONTROL_PHY, addr) |
		   FIELD_PREP(ZX_MDIO_CONTROL_REG, regnum);

	return 0;
}

static int zx_mdio_c22_read(struct udevice *dev, int addr, int reg)
{
	struct zx_mdio_priv *priv = dev_get_priv(dev);
	u32 control;
	int ret;

	ret = zx_mdio_c22_control(addr, reg, ZX_MDIO_OP_READ, &control);
	if (ret)
		return ret;

	ret = zx_mdio_transfer(priv, control);
	if (ret)
		return ret;

	return readl(priv->base + ZX_MDIO_READ_DATA) & 0xffff;
}

static int zx_mdio_c22_write(struct udevice *dev, int addr, int reg, u16 val)
{
	struct zx_mdio_priv *priv = dev_get_priv(dev);
	u32 control;
	int ret;

	ret = zx_mdio_c22_control(addr, reg, ZX_MDIO_OP_WRITE, &control);
	if (ret)
		return ret;

	writel(val, priv->base + ZX_MDIO_WRITE_DATA);

	return zx_mdio_transfer(priv, control);
}

/*
 * Build the clause-45 control word for a transfer to MMD "devad", register
 * "reg".  The 5-bit control field (bits 4:0) and the 16-bit device register
 * (0x0c) swap roles between the two clause-45 access widths:
 *
 *   short register (<= 0x1f): the register goes in the 5-bit field and the
 *   MMD in the device register;
 *   wide register (16-bit):   the MMD goes in the 5-bit field and the
 *   register in the device register.
 *
 * (A wide register cannot fit in the 5-bit field, so the hardware moves it
 * to the 16-bit device register and takes the MMD in its place.)
 */
static int zx_mdio_c45_control(int addr, int devad, int reg, u32 *control)
{
	if (addr < 0 || addr > 0x1f || devad < 0 || devad > 0x1f)
		return -EINVAL;

	if (reg <= 0x1f)
		*control = ZX_MDIO_CONTROL_C45 |
			   FIELD_PREP(ZX_MDIO_CONTROL_PHY, addr) |
			   FIELD_PREP(ZX_MDIO_CONTROL_REG, reg);
	else
		*control = ZX_MDIO_CONTROL_C45 |
			   FIELD_PREP(ZX_MDIO_CONTROL_PHY, addr) |
			   FIELD_PREP(ZX_MDIO_CONTROL_REG, devad);

	return 0;
}

/* The value parked in the 16-bit device register (0x0c). */
static u32 zx_mdio_c45_devreg(int devad, int reg)
{
	return reg > 0x1f ? (u32)reg : (u32)devad;
}

static int zx_mdio_c45_read(struct udevice *dev, int addr, int devad, int reg)
{
	struct zx_mdio_priv *priv = dev_get_priv(dev);
	u32 control;
	int ret;

	ret = zx_mdio_c45_control(addr, devad, reg, &control);
	if (ret)
		return ret;

	writel(zx_mdio_c45_devreg(devad, reg),
	       priv->base + ZX_MDIO_C45_DEVAD);

	/* phase 1: arm the MMD + register */
	ret = zx_mdio_transfer(priv, control);
	if (ret)
		return ret;

	/* phase 2: read the data word */
	ret = zx_mdio_transfer(priv, control |
			       FIELD_PREP(ZX_MDIO_CONTROL_OP,
					   ZX_MDIO_OP_C45_READ));
	if (ret)
		return ret;

	return readl(priv->base + ZX_MDIO_READ_DATA) & 0xffff;
}

static int zx_mdio_c45_write(struct udevice *dev, int addr, int devad,
			     int reg, u16 val)
{
	struct zx_mdio_priv *priv = dev_get_priv(dev);
	u32 control;
	int ret;

	ret = zx_mdio_c45_control(addr, devad, reg, &control);
	if (ret)
		return ret;

	writel(zx_mdio_c45_devreg(devad, reg),
	       priv->base + ZX_MDIO_C45_DEVAD);
	writel(val, priv->base + ZX_MDIO_WRITE_DATA);

	/* phase 1: arm the MMD + register */
	ret = zx_mdio_transfer(priv, control);
	if (ret)
		return ret;

	/* phase 2: write the data word */
	return zx_mdio_transfer(priv, control |
				FIELD_PREP(ZX_MDIO_CONTROL_OP,
					    ZX_MDIO_OP_C45_WRITE));
}

static int zx_mdio_read(struct udevice *dev, int addr, int devad, int reg)
{
	if (devad != MDIO_DEVAD_NONE)
		return zx_mdio_c45_read(dev, addr, devad, reg);

	return zx_mdio_c22_read(dev, addr, reg);
}

static int zx_mdio_write(struct udevice *dev, int addr, int devad, int reg,
			 u16 val)
{
	if (devad != MDIO_DEVAD_NONE)
		return zx_mdio_c45_write(dev, addr, devad, reg, val);

	return zx_mdio_c22_write(dev, addr, reg, val);
}

struct zx_gephy_indirect {
	u16 sel;
	u16 data;
};

/*
 * Per-PHY initialization program.  The two indirect phases are separated by
 * direct clause-22 register writes (0x15, 0x16), which must keep their
 * position in the sequence.  Each pair writes the selector to register 0x10
 * and the data word to register 0x11 (16-bit clause-22 values).
 */
static const struct zx_gephy_indirect zx_gephy_indirect_a[] = {
	{ 0xb640, 0x14 },
	{ 0xb6c7, 0x01 },
	{ 0xb6c8, 0x01 },
	{ 0xb407, 0x19 },
	{ 0xb644, 0x02 },
	{ 0xb64c, 0x05 },
	{ 0xb406, 0x20 },
	{ 0xb643, 0x02 },
	{ 0xb404, 0x17 },
	{ 0xb641, 0x02 },
};

static const struct zx_gephy_indirect zx_gephy_indirect_b[] = {
	{ 0xba1b, 0x00 },
	{ 0x8001, 0x00 },
	{ 0xb407, 0x28 },
	{ 0xb644, 0x01 },
	{ 0xb64c, 0x01 },
	{ 0xc202, 0x00 },
	{ 0xb40c, 0x10 },
	{ 0xb40d, 0x10 },
};

static int zx_gephy_indirect_program(struct udevice *dev, int addr,
				     const struct zx_gephy_indirect *table,
				     size_t count)
{
	int i;
	int ret;

	for (i = 0; i < count; i++) {
		ret = zx_mdio_write(dev, addr, MDIO_DEVAD_NONE,
				    ZX_GEPHY_IND_SEL_REG, table[i].sel);
		if (ret)
			return ret;
		ret = zx_mdio_write(dev, addr, MDIO_DEVAD_NONE,
				    ZX_GEPHY_IND_DATA_REG, table[i].data);
		if (ret)
			return ret;
	}

	return 0;
}

/*
 * Board-level bring-up of the four built-in GEPHY transceivers on MDIO0:
 *
 *   1. pin mux the MDIO/PHY lines out of reset (pinctrl 0x10e20008)
 *   2. pulse the GEPHY power/reset block (0x15600018): assert 2 ms,
 *      release 2 ms
 *   3. program the MDIO0/MDIO1 clocks (LSP1 0x14f00004/0x14f00008):
 *      PCLK + WCLK enabled, reset deasserted, WCLK divider for a legal
 *      MDIO bit rate
 *   4. clear the secondary pin-mux bits (pinctrl 0x10e20010)
 *   5. per PHY: select the active clock source (indirect 0xbc01); the
 *      data word selects the PHY number (0 for PHY 0, 1 for the rest)
 *   6. per PHY: run the GEPHY initialization program (indirect phases A/B
 *      with the 0x15/0x16 direct writes in between)
 */
static int zx_gephy_bringup(struct udevice *dev)
{
	int i;
	int ret;

	/*
	 * Pin-mux the MDIO lines through the pin controller: the "gephy"
	 * state selects the vendor mdio functions on p2-0/p2-1/p2-10/
	 * p2-11/p2-12 (see drivers/pinctrl/pinctrl-zx279133.c).
	 */
	ret = pinctrl_select_state(dev, "gephy");
	if (ret)
		return ret;
	udelay(2000);

	writel(readl(ZX_GEPHY_PWR) & ~0x1ff, ZX_GEPHY_PWR);
	udelay(2000);
	writel(readl(ZX_GEPHY_PWR) | 0x1ff, ZX_GEPHY_PWR);
	udelay(2000);

	/*
	 * MDIO0/MDIO1 clocks through the LSP1 clock controller: enabling
	 * each WCLK reproduces the vendor bring-up pattern (PCLK + WCLK
	 * gates, WCLK-path aux + reset deassert, divider 39 — the exact
	 * 0x1381b write), see drivers/clk/clk_zx279133.c.
	 */
	{
		static const char * const mdio_clks[] = {
			"mdio0_pclk", "mdio0_wclk",
			"mdio1_pclk", "mdio1_wclk",
		};
		struct clk clk;
		unsigned int j;

		for (j = 0; j < ARRAY_SIZE(mdio_clks); j++) {
			ret = clk_get_by_name(dev, mdio_clks[j], &clk);
			if (ret)
				return ret;
			/*
			 * The clocks are left enabled (no release): the
			 * MDIO bring-up needs them on, and the 2021.01
			 * clk_free() call here was a no-op anyway (the
			 * ZX279133 clk driver has no ->rfree; the API was
			 * removed in newer U-Boot).
			 */
			ret = clk_enable(&clk);
			if (ret)
				return ret;
		}
	}
	udelay(2000);

	/*
	 * Clear the secondary pin-mux bits through the pin controller
	 * (the "gephy-clr" state sets p4-2..p4-5 to function 0).
	 */
	ret = pinctrl_select_state(dev, "gephy-clr");
	if (ret)
		return ret;
	udelay(2000);

	for (i = 0; i < ZX_GEPHY_COUNT; i++) {
		int addr = ZX_GEPHY_ADDR0 + i;

		udelay(2500);
		ret = zx_mdio_write(dev, addr, MDIO_DEVAD_NONE,
				    ZX_GEPHY_IND_SEL_REG, 0xbc01);
		if (ret)
			return ret;
		ret = zx_mdio_write(dev, addr, MDIO_DEVAD_NONE,
				    ZX_GEPHY_IND_DATA_REG, i != 0);
		if (ret)
			return ret;
		udelay(2500);
	}
	udelay(2000);

	for (i = 0; i < ZX_GEPHY_COUNT; i++) {
		int addr = ZX_GEPHY_ADDR0 + i;

		ret = zx_gephy_indirect_program(dev, addr,
						zx_gephy_indirect_a,
						ARRAY_SIZE(zx_gephy_indirect_a));
		if (ret)
			return ret;
		ret = zx_mdio_write(dev, addr, MDIO_DEVAD_NONE, 0x15, 0x0c);
		if (ret)
			return ret;
		ret = zx_mdio_write(dev, addr, MDIO_DEVAD_NONE, 0x16, 0x8f08);
		if (ret)
			return ret;
		ret = zx_gephy_indirect_program(dev, addr,
						zx_gephy_indirect_b,
						ARRAY_SIZE(zx_gephy_indirect_b));
		if (ret)
			return ret;
	}

	debug("zx279133-mdio: GEPHY bring-up complete\n");
	return 0;
}

static const struct mdio_ops zx_mdio_ops = {
	.read = zx_mdio_read,
	.write = zx_mdio_write,
};

static int zx_mdio_probe(struct udevice *dev)
{
	struct zx_mdio_priv *priv = dev_get_priv(dev);
	int ret;

	priv->base = dev_read_addr(dev);
	if (priv->base == FDT_ADDR_T_NONE)
		return -EINVAL;

	priv->gephy_bus = dev_read_bool(dev, "zxic,gephy-bus");

	zx_mdio_engine_init(priv);

	if (priv->gephy_bus) {
		ret = zx_gephy_bringup(dev);
		if (ret)
			return ret;
	}

	return 0;
}

static const struct udevice_id zx_mdio_ids[] = {
	{ .compatible = "zte,zx279133-mdio" },
	{ }
};

U_BOOT_DRIVER(zx_mdio) = {
	.name		= "zx279133_mdio",
	.id		= UCLASS_MDIO,
	.of_match	= zx_mdio_ids,
	.probe		= zx_mdio_probe,
	.ops		= &zx_mdio_ops,
	.priv_auto = sizeof(struct zx_mdio_priv),
};
