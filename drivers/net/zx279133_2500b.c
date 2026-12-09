// SPDX-License-Identifier: GPL-2.0
/*
 * ZX279133 2.5G WAN port (XMAC0 + built-in uni-serdes + XPCS0).
 *
 * This is the board's 2.5GBASE-X uplink (user port 1), the port the
 * vendor firmware uses as its active NIC.  It is distinct from the
 * built-in 1000BASE-X (GEPHY) GE ports handled by zx279133_eth.c:
 * the WAN runs through the XMAC0 block (0x19140000) and the uni-serdes
 * (0x16100000) with the XPCS0 (0x1a000000), ending in the external
 * RTL8221B serdes PHY on an MDIO bus.
 *
 * The register sequences are the vendor's 2.5GBASE-X bring-up
 * (uni-serdes profile + PLL/CDR lock, XPCS mode, XMAC image) plus the
 * vendor's uni-serdes TX->RX PCS loopback (mode 0), which lets the port
 * be verified locally without a cable or a peer.
 *
 * Phase 1 scope (this file): SoC-side bring-up (serdes + XPCS + XMAC0),
 * the PCS loopback, status diagnostics, and clause-22 detection of the
 * external 2.5G PHY on MDIO0/MDIO1.  The PHY's clause-45 2.5GBASE-X
 * configuration and the IDM TX/RX data path land in a later phase.
 */

#include <env.h>
#include <errno.h>
#include <linux/types.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <asm/global_data.h>
#include <dm.h>
#include <dm/device.h>
#include <log.h>
#include <asm/gpio.h>
#include <asm/io.h>
#include <linux/delay.h>
#include <linux/mdio.h>
#include <miiphy.h>
#include <net.h>
#include <errno.h>
#include <command.h>
#include <string.h>
#include <zx279133_board.h>
#include "zx279133_eth.h"

/* --------------------------------------------------------------------- */
/* block bases                                                           */
/* --------------------------------------------------------------------- */

#define ZX2500B_UNI_SERDES_BASE		0x16100000UL
#define ZX2500B_PON_SERDES_BASE		0x16000000UL
#define ZX2500B_XPCS0_BASE		0x1a000000UL
#define ZX2500B_XMAC0_BASE		0x19140000UL
#define ZX2500B_NPPT_BASE		0x19000000UL
/* SIPC data-path config: 2 = configuration mode (the vendor's 8d54
 * step, held through the whole per-port / WAN bring-up), 3 = run mode
 * (the vendor's 8d40 step, raised only after the WAN configuration is
 * complete - the ROM arming state machine loads configuration in mode
 * 2 and arms the egress when the path goes to run mode).
 */
#define ZX2500B_NPPT_SIPC_CFG		(ZX2500B_NPPT_BASE + 0x4000)
#define ZX2500B_TOPCRM_BASE		0x10e10000UL
#define ZX2500B_LOCAL_RST		0x10e10070UL
#define ZX2500B_LSP1_MDIO0_CLK		0x14f00004UL
#define ZX2500B_LSP1_MDIO1_CLK		0x14f00008UL

/* SOPC (shared output port controller) per-port send-enable register:
 * bit N arms the egress for PPU port N.  The WAN port is PPU port 6.
 */
#define ZX2500B_SOPC_PORT_EN		0x192c0004UL
#define ZX2500B_SOPC_WAN_PORT_BIT	0x40

/* LSP0 pinctrl mux registers for the 2.5G WAN (chip 0x4425d/de) */
#define ZX2500B_PINCTRL_08		0x10e20008UL
#define ZX2500B_PINCTRL_0C		0x10e2000cUL

/* debug switch: per-frame bring-up tracing (off for clean data-path tests) */
#define ZX_ETH_DEBUG			0

/* --------------------------------------------------------------------- */
/* uni-serdes (0x16100000)                                               */
/* --------------------------------------------------------------------- */

/* enable: bit 0 */
#define ZX2500B_SD_ENABLE			0x54
/* PLL status: for the 2.5G mode, lock when bits 2:0 == 7 */
#define ZX2500B_SD_PLL_STS		0xcc
#define ZX2500B_SD_PLL_LOCK		0x7
/* CDR / ALOS status: bit 0 = ALOS, bit 1 = CDR lock */
#define ZX2500B_SD_CDR_STS		0xe4
#define ZX2500B_SD_ALOS			0x1
#define ZX2500B_SD_CDR_LOCK		0x2

/*
 * local reset (0x10e10070) for the uni-serdes.  The working sequence
 * pulses bits 4/5 (clear then set).  NOTE: bit 0 must stay set on this
 * board - clearing it hangs the SoC (board-verified), so the
 * vendor kernel's "clear bits 0/1" form is NOT used here.
 */
#define ZX2500B_RST_PULSE_RX		BIT(4)
#define ZX2500B_RST_PULSE_TX		BIT(5)

/* reset-settle: 10 x ~4.3 ms (matches the earlier working timing) */
#define ZX2500B_SD_RST_SETTLE_US	4294
#define ZX2500B_SD_RST_SETTLE_N		10

/* TOPCRM uni-serdes clock gates (0x10e10044): bit 8 = pclk, bit 9 = 50m */
#define ZX2500B_TOPCRM_SD_GATE		0x44
#define ZX2500B_TOPCRM_SD_PCLK		BIT(8)
#define ZX2500B_TOPCRM_SD_50M		BIT(9)

/* LSP1 MDIO clock control value (PCLK+WCLK gated, reset deasserted,
 * WCLK divider ~1.8 MHz) - the same value the GEPHY bring-up uses.
 */
#define ZX2500B_MDIO_CLK_VAL		0x1381b

/*
 * The 2.5GBASE-X serdes is banked over two register files that the vendor
 * programs with two different 49-word images (offsets 0x00..0xc0): the PMA
 * analog half at 0x16000000 and the digital-control / PLL-CDR-status half
 * at 0x16100000.  Both images below are the vendor's uni_mode_eth_2p5gbase_x
 * profile captured from a working boot; they differ in ~20 words (the analog
 * trim), so each file must get its own image.
 */
static const struct {
	u32	off;
	u32	val;
} zx2500b_serdes_profile_pma[] = {
	{ 0x00, 0xe0000004 }, { 0x04, 0x50a840a1 }, { 0x08, 0x013e860f },
	{ 0x0c, 0x0210c073 }, { 0x10, 0x00000048 }, { 0x14, 0x00000000 },
	{ 0x18, 0x00ff8000 }, { 0x1c, 0x00238520 }, { 0x20, 0x80000200 },
	{ 0x24, 0x00030000 }, { 0x28, 0x0c633830 }, { 0x2c, 0x00000007 },
	{ 0x30, 0x00000020 }, { 0x34, 0x00002000 }, { 0x38, 0x00000000 },
	{ 0x3c, 0x00ff0000 }, { 0x40, 0x05a85100 }, { 0x44, 0x00000000 },
	{ 0x48, 0x0f002b2a }, { 0x4c, 0x60002200 }, { 0x50, 0x34000003 },
	{ 0x54, 0x00000100 }, { 0x58, 0x00000080 }, { 0x5c, 0x00000000 },
	{ 0x60, 0x200554a8 }, { 0x64, 0x63f48091 }, { 0x68, 0x01000000 },
	{ 0x6c, 0x10cb3f00 }, { 0x70, 0xa9404000 }, { 0x74, 0x10670002 },
	{ 0x78, 0x000000da }, { 0x7c, 0xf20000c8 }, { 0x80, 0x103f103f },
	{ 0x84, 0x01000200 }, { 0x88, 0x00020001 }, { 0x8c, 0x10000000 },
	{ 0x90, 0x0000001c }, { 0x94, 0x802dc100 }, { 0x98, 0x000000ff },
	{ 0x9c, 0x55555500 }, { 0xa0, 0x55555555 }, { 0xa4, 0x00555555 },
	{ 0xa8, 0x30000818 }, { 0xac, 0x40002000 },
	{ 0xb0, 0x0000000c }, { 0xb4, 0x01000000 }, { 0xb8, 0x00000080 },
	{ 0xbc, 0x00010000 }, { 0xc0, 0x00000000 },
};

/* digital-control / PLL-CDR-status half (0x16100000) */
static const struct {
	u32	off;
	u32	val;
} zx2500b_serdes_profile[] = {
	{ 0x00, 0xe0000004 }, { 0x04, 0x4fa8c0a2 }, { 0x08, 0x013e8604 },
	{ 0x0c, 0x1f51c8f3 }, { 0x10, 0x00000044 }, { 0x14, 0x00194000 },
	{ 0x18, 0x0b080000 }, { 0x1c, 0x00238220 }, { 0x20, 0x80000100 },
	{ 0x24, 0x00050000 }, { 0x28, 0x0c633830 }, { 0x2c, 0x00000000 },
	{ 0x30, 0x00000020 }, { 0x34, 0x00002000 }, { 0x38, 0x00000000 },
	{ 0x3c, 0x00ff0000 }, { 0x40, 0x05a85100 }, { 0x44, 0x00000000 },
	{ 0x48, 0x04005b6a }, { 0x4c, 0x60002220 }, { 0x50, 0x34000003 },
	{ 0x54, 0x00000408 }, { 0x58, 0x00000080 }, { 0x5c, 0x00000000 },
	{ 0x60, 0x200574a8 }, { 0x64, 0x00649052 }, { 0x68, 0x01000000 },
	{ 0x6c, 0x40007700 }, { 0x70, 0xa9004000 }, { 0x74, 0x01108002 },
	{ 0x78, 0x000000da }, { 0x7c, 0x800000c8 }, { 0x80, 0x10371037 },
	{ 0x84, 0x01000200 }, { 0x88, 0x00020001 }, { 0x8c, 0x10000000 },
	{ 0x90, 0x0000001c }, { 0x94, 0x802dc000 }, { 0x98, 0x000000ff },
	{ 0x9c, 0x55555500 }, { 0xa0, 0x55555555 }, { 0xa4, 0x00555555 },
	{ 0xa8, 0x30000818 }, { 0xac, 0x40002000 },
	{ 0xb0, 0x0000000c }, { 0xb4, 0x01000000 }, { 0xb8, 0x00000080 },
	{ 0xbc, 0x00010000 }, { 0xc0, 0x00000000 },
};

/* lock-poll step (vendor: 0x8312b0 ns ~= 8.652 ms) */
#define ZX2500B_SD_POLL_US		8652
/* bounded poll count (vendor uses 1001; kept lower to bound the stall) */
#define ZX2500B_SD_POLL_TRIES		200

/*
 * TOPCRM (0x10e10000) PLL / reference-clock config for the 2.5GBASE-X WAN.
 *
 * The serdes PLL has no reference clock until the TOPCRM selects it and
 * programs the divider.  Until that happens the serdes can still lock its
 * CDR to the incoming line, but the XPCS (which deserialises the serdes
 * output) is not clocked and the PCS RX stays down.  These writes gate
 * the serdes reference and program the PLL with the words of the
 * board's working 2.5G state (see the 0x10e100c0 comment).
 */
#define ZX2500B_TOPCRM_REFSEL		0x04	/* uni-serdes ref clock select */
#define ZX2500B_TOPCRM_PLL_CFG0		0xc0
#define ZX2500B_TOPCRM_PLL_CFG1		0xc4
#define ZX2500B_TOPCRM_CLK_GATE		0x0c

static void zx2500b_topcrm_2p5g_init(void)
{
	/*
	 * 0x10e10004: select the uni-serdes reference clock
	 * ((old & ~0x30) | 0x20).  This is the uni-serdes (2.5G WAN)
	 * ref-select; the pon-serdes (PON uplink) uses 0x10e10010.
	 */
	writel((readl(ZX2500B_TOPCRM_BASE + ZX2500B_TOPCRM_REFSEL) & ~0x30) |
	       0x20,
	       ZX2500B_TOPCRM_BASE + ZX2500B_TOPCRM_REFSEL);

	/*
	 * 0x10e100c0 / 0x10e100c4: the mode-specific PLL words of the
	 * TOPCRM.  They must be the words of this board's working 2.5G
	 * state: with the GPON-mode (5-7) words the NPPT working-clock
	 * domain deadlocks as soon as the NPPT wclk mux (bits 26:24 of
	 * 0x10e1000c, 6 = 416 MHz) is switched while the serdes PLL is
	 * running - the SIPC / SMAC block stops answering reads and the
	 * CPU hangs on the access.
	 */
	writel(0x40202054, ZX2500B_TOPCRM_BASE + ZX2500B_TOPCRM_PLL_CFG0);

	/* 0x10e100c4: PLL config */
	writel(0x042673e2, ZX2500B_TOPCRM_BASE + ZX2500B_TOPCRM_PLL_CFG1);

	/* 0x10e1000c: clock gate bits ((old | 0x200) & ~0x100) */
	writel((readl(ZX2500B_TOPCRM_BASE + ZX2500B_TOPCRM_CLK_GATE) | 0x200) &
	       ~0x100,
	       ZX2500B_TOPCRM_BASE + ZX2500B_TOPCRM_CLK_GATE);
}

/*
 * Bring the uni-serdes up for 2.5GBASE-X: pulse the local reset (clear
 * then set, the vendor's polarity), program the profile, enable, then
 * poll for the PLL and CDR locks.  Returns 0 when both locks are seen,
 * -EIO otherwise (the register writes are applied regardless, so the
 * caller can still inspect the status registers).
 */
static int zx2500b_uni_serdes_init(void)
{
	phys_addr_t sd = ZX2500B_UNI_SERDES_BASE;
	unsigned int i;
	bool pll_ok = false, cdr_ok = false;

	/*
	 * local reset (0x10e10070): pulse bits 4/5 (clear then set).  Bit 0
	 * is left untouched (clearing it hangs this board).
	 */
	writel(readl(ZX2500B_LOCAL_RST) & ~ZX2500B_RST_PULSE_RX,
	       ZX2500B_LOCAL_RST);
	writel(readl(ZX2500B_LOCAL_RST) & ~ZX2500B_RST_PULSE_TX,
	       ZX2500B_LOCAL_RST);
	for (i = 0; i < ZX2500B_SD_RST_SETTLE_N; i++)
		udelay(ZX2500B_SD_RST_SETTLE_US);
	writel(readl(ZX2500B_LOCAL_RST) | ZX2500B_RST_PULSE_RX,
	       ZX2500B_LOCAL_RST);
	writel(readl(ZX2500B_LOCAL_RST) | ZX2500B_RST_PULSE_TX,
	       ZX2500B_LOCAL_RST);
	for (i = 0; i < ZX2500B_SD_RST_SETTLE_N; i++)
		udelay(ZX2500B_SD_RST_SETTLE_US);

	/* select the serdes reference clock and program the PLL (TOPCRM) */
	zx2500b_topcrm_2p5g_init();

	/*
	 * program the two banked register files with the vendor's distinct
	 * images: the PMA analog half (0x16000000) first, then the digital
	 * control / PLL-CDR half (0x16100000), then enable both (bit 0 of
	 * each file's 0x54 enable word).
	 */
	for (i = 0; i < ARRAY_SIZE(zx2500b_serdes_profile_pma); i++) {
		writel(zx2500b_serdes_profile_pma[i].val,
		       ZX2500B_PON_SERDES_BASE +
		       zx2500b_serdes_profile_pma[i].off);
	}
	for (i = 0; i < ARRAY_SIZE(zx2500b_serdes_profile); i++) {
		writel(zx2500b_serdes_profile[i].val,
		       sd + zx2500b_serdes_profile[i].off);
	}

	/* enable both register files (bit 0 of each 0x54) */
	writel(readl(ZX2500B_PON_SERDES_BASE + ZX2500B_SD_ENABLE) | 1,
	       ZX2500B_PON_SERDES_BASE + ZX2500B_SD_ENABLE);
	writel(readl(sd + ZX2500B_SD_ENABLE) | 1, sd + ZX2500B_SD_ENABLE);

	/* poll the PLL lock (bits 2:0 == 7 for the 2.5G mode) */
	for (i = 0; i < ZX2500B_SD_POLL_TRIES; i++) {
		if ((readl(sd + ZX2500B_SD_PLL_STS) & 0x7) ==
		    ZX2500B_SD_PLL_LOCK) {
			pll_ok = true;
			break;
		}
		udelay(ZX2500B_SD_POLL_US);
	}

	/* ALOS is diagnostic only; then poll the CDR lock (bit 1) */
	if (ZX_ETH_DEBUG)
		printf("zx2500b-eth: serdes alos=0x%x\n",
		       readl(sd + ZX2500B_SD_CDR_STS) & ZX2500B_SD_ALOS);
	for (i = 0; i < ZX2500B_SD_POLL_TRIES; i++) {
		if (readl(sd + ZX2500B_SD_CDR_STS) & ZX2500B_SD_CDR_LOCK) {
			cdr_ok = true;
			break;
		}
		udelay(ZX2500B_SD_POLL_US);
	}

	if (ZX_ETH_DEBUG)
		printf("zx2500b-eth: serdes pll_lock=%d cdr_lock=%d "
		       "(0x%08x=0x%08x 0x%08x=0x%08x)\n",
		       pll_ok, cdr_ok,
		       (unsigned)(sd + ZX2500B_SD_PLL_STS),
		       readl(sd + ZX2500B_SD_PLL_STS),
		       (unsigned)(sd + ZX2500B_SD_CDR_STS),
		       readl(sd + ZX2500B_SD_CDR_STS));

	return (pll_ok && cdr_ok) ? 0 : -EIO;
}

/*
 * uni-serdes TX->RX PCS loopback, vendor profile for a given mode.  The
 * frame sent on the port's TX is looped back to its RX inside the PCS,
 * so the port can be verified without a cable or a peer.
 *
 * The vendor saves the seven profile words on the first call and restores
 * them before every later call; mode 9 restores the defaults (disables
 * loopback).  This mirrors that behaviour exactly.
 */
static u32 zx2500b_sd_saved[7];
static bool zx2500b_sd_saved_valid;
static const u32 zx2500b_sd_saved_off[7] = {
	0x1c, 0x24, 0x40, 0x48, 0x60, 0x90, 0x94
};

static void zx2500b_set_loopback(int mode)
{
	phys_addr_t sd = ZX2500B_UNI_SERDES_BASE;
	unsigned int i;

	if (!zx2500b_sd_saved_valid) {
		for (i = 0; i < 7; i++)
			zx2500b_sd_saved[i] = readl(sd + zx2500b_sd_saved_off[i]);
		zx2500b_sd_saved_valid = true;
	} else {
		for (i = 0; i < 7; i++)
			writel(zx2500b_sd_saved[i],
			       sd + zx2500b_sd_saved_off[i]);
	}

	if (mode > 10) {
		printf("zx2500b-eth: loop mode %d out of range\n", mode);
		return;
	}

	switch (mode) {
	case 0: /* PATH1_TX2RX_PCS_LOOP0 */
	case 1: /* PATH1_TX2RX_PCS_LOOP1 */
	case 2: /* PATH1_TX2RX_PCS_LOOP2 */
		/* the three PCS loop taps differ only in the 2-bit loop
		 * select of 0x94 (01 / 10 / 11)
		 */
		writel(readl(sd + 0x1c) & ~0x100, sd + 0x1c);
		writel((readl(sd + 0x24) & 0xfff8ffff) | 0x00020000,
		       sd + 0x24);
		writel(readl(sd + 0x24) & 0xffe7ffff, sd + 0x24);
		writel(readl(sd + 0x24) & 0xff9fffff, sd + 0x24);
		writel((readl(sd + 0x40) & 0xfffe7fff) | 0x00008000,
		       sd + 0x40);
		writel(readl(sd + 0x48) & 0xffff8fff, sd + 0x48);
		writel(readl(sd + 0x48) & ~0x00020000, sd + 0x48);
		writel(readl(sd + 0x48) | 0x00040000, sd + 0x48);
		writel(readl(sd + 0x48) & ~0x00200000, sd + 0x48);
		writel((readl(sd + 0x90) & 0xffff9fff) | 0x00004000,
		       sd + 0x90);
		writel((readl(sd + 0x94) & 0xfffffff8) | (mode + 1),
		       sd + 0x94);
		break;
	case 4: /* PATH3_TX2RX_PMA_LOOP */
		writel(readl(sd + 0x1c) & ~0x100, sd + 0x1c);
		writel((readl(sd + 0x24) & 0xfff8ffff) | 0x00020000,
		       sd + 0x24);
		writel((readl(sd + 0x24) & 0xffe7ffff) | 0x00080000,
		       sd + 0x24);
		writel(readl(sd + 0x24) & 0xff9fffff, sd + 0x24);
		writel((readl(sd + 0x40) & 0xfffe7fff) | 0x00008000,
		       sd + 0x40);
		writel(readl(sd + 0x48) & 0xffff8fff, sd + 0x48);
		writel(readl(sd + 0x48) | 0x00020000, sd + 0x48);
		writel(readl(sd + 0x48) | 0x00040000, sd + 0x48);
		writel(readl(sd + 0x48) & ~0x00200000, sd + 0x48);
		writel((readl(sd + 0x90) & 0xffff9fff) | 0x00004000,
		       sd + 0x90);
		writel((readl(sd + 0x94) & 0xfffffff8) | 0x00000005,
		       sd + 0x94);
		break;
	case 9: /* recovery the default data (disable loopback) */
		break;
	default:
		printf("zx2500b-eth: loop mode %d not implemented\n", mode);
		return;
	}

	if (ZX_ETH_DEBUG) {
		printf("zx2500b-eth: loopback mode %d set%s\n", mode,
		       mode == 0 ? " (PATH1_TX2RX_PCS_LOOP0)" :
		       mode == 9 ? " (defaults restored)" : "");
		/* read the profile words back to confirm the loopback
		 * transaction actually landed in the PMA
		 */
		printf("zx2500b-eth: loopback rb: 0x1c=0x%08x 0x24=0x%08x "
		       "0x40=0x%08x 0x48=0x%08x\n",
		       readl(sd + 0x1c), readl(sd + 0x24),
		       readl(sd + 0x40), readl(sd + 0x48));
		printf("zx2500b-eth: loopback rb: 0x60=0x%08x 0x90=0x%08x "
		       "0x94=0x%08x | pll=%d cdr=%d alos=%d\n",
		       readl(sd + 0x60), readl(sd + 0x90), readl(sd + 0x94),
		       (readl(sd + ZX2500B_SD_PLL_STS) & 0x7) ==
		       ZX2500B_SD_PLL_LOCK,
		       !!(readl(sd + ZX2500B_SD_CDR_STS) &
			  ZX2500B_SD_CDR_LOCK),
		       !!(readl(sd + ZX2500B_SD_CDR_STS) &
			  ZX2500B_SD_ALOS));
	}
}

/* --------------------------------------------------------------------- */
/* XPCS0 (0x1a000000, xmac 0)                                            */
/* --------------------------------------------------------------------- */

/*
 * Direct-access window (8 MiB).  The XPCS is reached only through this
 * MMIO window (there is no MDIO bus path to it), and the 0x07c000-
 * 0x07e004 region ("VEND2") is dead on this silicon: it reads 0 and
 * does not retain writes.  The 2.5GBASE-X configuration therefore
 * programs the live direct register blocks (see
 * zx2500b_xpcs_vendor_2p5g_conf below); only the mode registers at
 * 0x040000 / 0x0c001c / 0x0e0014 retain values in this region.
 */
#define ZX2500B_XPCS_PMA_BMCR		0x040000	/* bit13 = speed_sel, bit11 = low power */
#define ZX2500B_XPCS_PCS_BMCR		0x0c0000	/* bit15 = soft reset */
#define ZX2500B_XPCS_PCS_TYPE		0x0c001c	/* PCS type (0x0e = 2.5GBASE-X) */
#define ZX2500B_XPCS_BYPASS		0x0e0014	/* bit4 = bypass */
#define ZX2500B_XPCS_VEND2_BMCR		0x07c000	/* dead region: reset wait only */
#define ZX2500B_XPCS_VEND2_AN_CTRL	0x07e004	/* dead region: inert writes */

static void zx2500b_xpcs_init(void)
{
	phys_addr_t x = ZX2500B_XPCS0_BASE;
	unsigned int i;

	/* wait for the PCS and VEND2 soft resets to clear (bit 15) */
	for (i = 0; i < 400; i++) {
		if (!(readl(x + ZX2500B_XPCS_PCS_BMCR) & BIT(15)))
			break;
		udelay(859);
	}
	for (i = 0; i < 400; i++) {
		if (!(readl(x + ZX2500B_XPCS_VEND2_BMCR) & BIT(15)))
			break;
		udelay(859);
	}

	/* clear the tx_config (bit 3) and mii_ctrl (bit 8) */
	writel(readl(x + ZX2500B_XPCS_VEND2_AN_CTRL) & ~BIT(3),
	       x + ZX2500B_XPCS_VEND2_AN_CTRL);
	writel(readl(x + ZX2500B_XPCS_VEND2_AN_CTRL) & ~BIT(8),
	       x + ZX2500B_XPCS_VEND2_AN_CTRL);
}

/* xpcs_2p5gbase_x_conf(0): PCS type 0x0e + PMA speed/low-power pulse */
static void zx2500b_xpcs_2p5gbase_x_conf(void)
{
	phys_addr_t x = ZX2500B_XPCS0_BASE;

	writel(0x0e, x + ZX2500B_XPCS_PCS_TYPE);
	/* PMA speed_sel for 2.5G: clear bit 13 (vendor &= 0xffffdfff) */
	writel(readl(x + ZX2500B_XPCS_PMA_BMCR) & ~BIT(13),
	       x + ZX2500B_XPCS_PMA_BMCR);
	/*
	 * PMA low-power pulse (bit 11) with an 859 us settle.  The vendor
	 * constant is 859000 ns.
	 */
	writel(readl(x + ZX2500B_XPCS_PMA_BMCR) | BIT(11),
	       x + ZX2500B_XPCS_PMA_BMCR);
	udelay(859);
	writel(readl(x + ZX2500B_XPCS_PMA_BMCR) & ~BIT(11),
	       x + ZX2500B_XPCS_PMA_BMCR);

	/* bypass enable (bit 4) */
	writel(readl(x + ZX2500B_XPCS_BYPASS) | BIT(4),
	       x + ZX2500B_XPCS_BYPASS);
}

/*
 * PPU / serdes prelude: the vendor's PON-init program for the
 * 0x18000000 engine, run right before the XPCS0 window is programmed.
 * Without it the queue engine behind the upper window region
 * (0x1a014000 / 0x1a01c000 / 0x1a020000) stays inactive: reads return
 * 0 and writes do not latch.
 *
 * The vendor's 1 GiB DRAM base is 0x80000000; this board's is
 * 0x88000000.  All of the vendor's DRAM addresses are remapped with a
 * +0x800000 offset.
 */
#define ZX2500B_PPU_BASE		0x18000000UL
#define ZX2500B_PPU_BUF_A		0x88800000UL	/* vendor 0x80800000 */
#define ZX2500B_PPU_BUF_B		(ZX2500B_PPU_BUF_A + 0x8000)
#define ZX2500B_PPU_MEM_LO		0x88000000UL	/* vendor 0x80000000 */
#define ZX2500B_PPU_MEM_HI		0x88400000UL	/* vendor 0x80400000 */
#define ZX2500B_PPU_DESC_ARENA		0x88a00000UL	/* vendor 0x80a00000 */

/*
 * clean a physical address range from the data cache so that the
 * engine's DMA reads see the CPU-written contents (the vendor's own
 * helper does the same line-by-line)
 */
static void zx2500b_dcache_clean(phys_addr_t start, size_t size)
{
	unsigned int cs;
	phys_addr_t a, end = start + size;

	asm volatile("mrs %0, ctr_el0" : "=r"(cs));
	cs = (cs >> 16) & 0xf;
	for (a = start & ~((phys_addr_t)(4 << cs) - 1); a < end;
	     a += (phys_addr_t)(4 << cs))
		asm volatile("dc civac, %0" :: "r"(a) : "memory");
	asm volatile("dsb sy" ::: "memory");
}

static int __maybe_unused zx2500b_ppu_serdes_prelude(void)
{
	phys_addr_t p = ZX2500B_PPU_BASE;
	u16 *buf_a = (u16 *)(uintptr_t)ZX2500B_PPU_BUF_A;
	u16 *buf_b = (u16 *)(uintptr_t)ZX2500B_PPU_BUF_B;
	unsigned int i, round;

	/*
	 * the 0x1800c000 block handshake: the ready flag (bit 0 of
	 * 0x1800c018) is a hardware state; while it is set, post 8
	 * rounds of the c014 / c028 / c024 / c020 / c01c words and
	 * the final c014 value.
	 *
	 * the vendor waits at most 20 reads and, if the flag never
	 * comes up, skips the block entirely and goes on with the
	 * rest of the program (the return value is not checked), so
	 * the same is done here
	 */
	for (i = 0; i < 20; i++) {
		if (readl(p + 0xc018) & 1)
			break;
		udelay(10);
	}
	if (readl(p + 0xc018) & 1) {
		for (round = 0; round < 8; round++) {
			writel(round, p + 0xc014);
			writel(0, p + 0xc028);
			writel(0, p + 0xc024);
			writel(0, p + 0xc020);
			writel(0x800400, p + 0xc01c);
			for (i = 0; i < 20; i++) {
				if (readl(p + 0xc018) & 1)
					break;
				udelay(10);
			}
		}
		for (i = 0; i < 20; i++) {
			if (readl(p + 0xc018) & 1)
				break;
			udelay(10);
		}
		if (readl(p + 0xc018) & 1) {
			writel(0x18000008, p + 0xc014);
			writel(0, p + 0xc028);
			writel(0, p + 0xc024);
			writel(0, p + 0xc020);
			writel(0x800400, p + 0xc01c);
		}
	} else {
		printf("zx2500b-eth: ppu prelude: 0x1800c018 not ready, "
		       "block skipped\n");
	}

	/* the 0x18018000 block (the buffer pointers are remapped) */
	writel(0x3f6564, p + 0x18000);
	writel(ZX2500B_PPU_DESC_ARENA + 0x10000, p + 0x18050);
	writel(ZX2500B_PPU_DESC_ARENA + 0x18000, p + 0x18060);
	writel(0x200020, p + 0x1803c);

	/* the 0x18004048 block */
	writel(0x303092, p + 0x4048);
	writel(2, p + 0x404c);
	writel(0, p + 0x4050);
	writel(1, p + 0x40b8);

	/*
	 * the pattern buffers: 16-bit entries holding the byte-swapped
	 * entry index, so the engine's DMA readout carries a verifiable
	 * signature; flushed to DRAM before the descriptors point at
	 * them
	 */
	for (i = 0; i < 2048; i++)
		buf_a[i] = (u16)(i << 8);
	for (i = 0; i < 512; i++)
		buf_b[i] = (u16)(i << 8);
	zx2500b_dcache_clean(ZX2500B_PPU_BUF_A, 0x9000);

	/* the buffer / memory descriptors (the vendor's order) */
	writel(0, p + 0x10000);
	writel(0x104c040, p + 0x10004);
	writel(0x104c040, p + 0x10008);
	writel(0x3f, p + 0x10058);
	writel(0xf, p + 0x1005c);
	writel(ZX2500B_PPU_MEM_LO, p + 0xf4);
	writel(ZX2500B_PPU_MEM_HI, p + 0xf8);
	writel(ZX2500B_PPU_BUF_A, p + 0xe8);
	writel(ZX2500B_PPU_BUF_B, p + 0xec);
	writel(0x8000800, p + 0x100);
	writel(0x8000000, p + 0x10048);
	writel(0x2000000, p + 0x1004c);
	writel(0, p + 0x10014);

	/* enable the block, then the descriptor-arena pointer word */
	writel(1, p + 0x10000);
	writel(ZX2500B_PPU_DESC_ARENA, p + 0xf0);

	/*
	 * 0x18000004 is the PPU command word (write-only; it always
	 * reads back as 0x3).  0x18000008 is a hardware state register
	 * whose reset default is 0x1fffffff -- all processing units
	 * ready -- and the working configuration leaves it untouched.
	 * It must not be written here: an earlier revision stored 0xd0
	 * in it, which clobbered the default and left the PPU consuming
	 * the CPU-TX descriptors and DMA-reading the frame data but
	 * never forwarding the frames to the XMAC0 egress.
	 */
	writel(0xd0010203, p + 0x4);

	if (ZX_ETH_DEBUG)
		printf("zx2500b-eth: ppu prelude: 0x18000004=0x%08x "
		       "0x18000008=0x%08x 0x1800c014=0x%08x "
		       "0x1800c018=0x%08x\n",
		       readl(p + 0x4), readl(p + 0x8),
		       readl(p + 0xc014), readl(p + 0xc018));

	return 0;
}

/*
 * XPCS0 2.5GBASE-X window configuration: the complete direct-window
 * register program of the vendor's PON-init XPCS bring-up, in its exact
 * order and values.
 *
 * The 128-entry queue handshake in the middle of the program posts the
 * per-queue buffer descriptors (address / length / status words at
 * 0x1a020014 / 0x1a02001c / 0x1a020020, gated by the ready flag at
 * 0x1a020018).  Without it the queue buffers are never staged: the PPU
 * consumes the CPU TX descriptors and DMA-reads the frame data, but the
 * frames have no egress staging buffer and never reach the XMAC0.
 */
static int __maybe_unused zx2500b_xpcs_vendor_2p5g_conf(void)
{
	phys_addr_t x = ZX2500B_XPCS0_BASE;
	/* vendor queue-map table (10 x u32): entry index -> register
	 * offset/4 within 0x1a0140d0; 0xffffffff = skip
	 */
	static const u32 zx2500b_xpcs_qmap[10] =
		{ 0, 1, 2, 3, 4, 0xffffffff, 5, 6, 0, 0 };
	unsigned int i, j;
	int ret = 0;

	/* TOPCRM: the XPCS clock/power bits (0x7e00) */
	writel(readl(ZX2500B_TOPCRM_BASE + 0x4c) | 0x7e00,
	       ZX2500B_TOPCRM_BASE + 0x4c);
	udelay(2000);

	/* the 0x1a000008 / 0x1a00000c pair */
	writel(0xffffffff, x + 0x8);
	writel(0xffffffff, x + 0xc);

	/*
	 * The PPU / serdes prelude is deliberately NOT run here.  The
	 * working reference never writes the 0x18000000 PPU block during
	 * 2.5G bring-up: the PPU runs on its reset-default state (and
	 * ROM microcode), and the CPU-TX frames egress through it without
	 * any software reprogramming.  An earlier revision ran a prelude
	 * here that stored into PPU state registers (notably 0x18000008,
	 * whose reset default 0x1fffffff marks all processing units
	 * ready); that clobbered the default and left the PPU consuming
	 * the CPU-TX descriptors and DMA-reading the frame data but never
	 * forwarding the frames to the XMAC0 egress.  Keeping the PPU at
	 * its reset default matches the reference.
	 */

	/* the 0x1a014000 block */
	writel(0xffffffff, x + 0x14000);
	writel(0xffffffff, x + 0x14004);
	writel(0xffffffff, x + 0x14008);
	for (i = 0; i < 10; i++) {
		if (zx2500b_xpcs_qmap[i] != 0xffffffff)
			writel(1, x + 0x140d0 + zx2500b_xpcs_qmap[i] * 4);
	}

	/* the 0x1a01c000 block (the vendor's exact write order) */
	writel(0x200003ff, x + 0x1c004);
	writel(0x555557ff, x + 0x1c340);
	writel(0x1e, x + 0x1c344);
	writel(0x180, x + 0x1c380);
	writel(0xaaaaaaaa, x + 0x1c63c);
	writel(0x3ff, x + 0x1c1c0);
	writel(0x55555, x + 0x1c1c4);
	writel(0xb000f874, x + 0x1c188);
	writel(0xffffffff, x + 0x1c2c0);
	writel(0xffffff, x + 0x1c300);
	writel(0x1e, x + 0x1c304);
	writel(0x80, x + 0x1c3e0);
	writel(0x100, x + 0x1c3dc);
	writel(0x1000000, x + 0x1c014);
	writel(0x70008001, x + 0x1c01c);
	writel(0x260000, x + 0x1c008);

	/*
	 * the 128-entry queue buffer-descriptor handshake: for each
	 * entry wait for the ready flag (bit 0 of 0x1a020018; the
	 * vendor retries 5 times per entry), then post the entry words
	 * in the vendor's order (address, status, length).  A failed
	 * entry aborts the handshake; the remaining configuration is
	 * still applied so the board state is fully observable.
	 */
	for (i = 0; i < 128; i++) {
		bool ok = false;

		for (j = 0; j < 5; j++) {
			if (readl(x + 0x20018) & 1) {
				ok = true;
				break;
			}
			udelay(10);
		}
		if (!ok) {
			printf("zx2500b-eth: xpcs0 queue handshake: entry %u "
			       "not ready (0x1a020018=0x%08x)\n", i,
			       readl(x + 0x20018));
			ret = -EAGAIN;
			break;
		}
		writel(i | 0x800000, x + 0x20014);
		writel(0, x + 0x20020);
		writel(0x80, x + 0x2001c);
	}
	if (!ret) {
		writel(0x400, x + 0x20044);
		writel(0x400, x + 0x20040);
	}

	/* the 0x1a00c000 word */
	writel(0x20000031, x + 0xc000);

	/* four per-channel words: clear bits 29/28/20/19/18, set bit 23 */
	for (i = 0; i < 4; i++)
		writel((readl(x + 0x60 + 4 * i) & 0xfc7fffff) | 0x800000,
		       x + 0x60 + 4 * i);

	/* the tail words */
	writel(0, x + 0x48);
	writel(0x800, x + 0x1f8);

	/* the system-control release word */
	writel(0, 0x17000018UL);
	udelay(1000);

	if (ZX_ETH_DEBUG)
		printf("zx2500b-eth: xpcs0 conf: 0xc000=0x%08x "
		       "0x20018=0x%08x 0x20040=0x%08x 0x20044=0x%08x "
		       "0x14000=0x%08x topcrm=0x%08x\n",
		       readl(x + 0xc000), readl(x + 0x20018),
		       readl(x + 0x20040), readl(x + 0x20044),
		       readl(x + 0x14000),
		       readl(ZX2500B_TOPCRM_BASE + 0x4c));
	return ret;
}

/* --------------------------------------------------------------------- */
/* XMAC0 (0x19140000)                                                    */
/* --------------------------------------------------------------------- */

#define ZX2500B_XMAC_TX_CTRL		0x00	/* bit 0 = TX enable */
#define ZX2500B_XMAC_RX_CTRL		0x10	/* bit 0 = RX enable */
#define ZX2500B_XMAC_FRAME_CFG		0x20
#define ZX2500B_XMAC_MODE_CFG		0x280
#define ZX2500B_XMAC_MISC		0x3400
#define ZX2500B_XMAC_DUPLEX		0x500	/* bit 24 = half duplex */

#define ZX2500B_XMAC_RESET_REG		(ZX2500B_NPPT_BASE + 0x2c0004)
#define ZX2500B_XMAC0_RESET_BIT		BIT(10)	/* 0x400 (XMAC1 is BIT(11)) */
#define ZX2500B_XMAC_RESET_US		1718

#define ZX2500B_NPPT_SOPC_DUPLEX	(ZX2500B_NPPT_BASE + 0x343f0)
#define ZX2500B_XMAC0_SOPC_SEND		(ZX2500B_NPPT_BASE + 0x342c0)

/*
 * XMAC0 (WAN) port-0 control bank (0x15900000): read back for the
 * debug output only.  The board reference's working state leaves this
 * bank at its power-on value (all zero) - the WAN egress is armed
 * through the NPPT / PPU port map, not through this window.
 */
#define ZX2500B_XMAC0_PORT_BASE		0x15900000UL

/* SOPC SPA port-attribute table: ready flag / commit (WAN port) */
#define ZX2500B_SOPC_ATTR_READY		(ZX2500B_NPPT_BASE + 0x342ac)
#define ZX2500B_SOPC_ATTR_COMMIT	(ZX2500B_NPPT_BASE + 0x342c8)

/*
 * SMAC blocks (built-in 1000BASE-X ports): base + 0x40000 * port, the
 * per-port configuration word (CFG0) at offset 0.  The reference boot
 * rewrites each SMAC block's CFG0 to the final configuration word and
 * clears the per-port state register in its tail, right before the
 * XMAC0 reset / configuration / enable.
 */
#define ZX2500B_SMAC_BASE		0x19040000UL
#define ZX2500B_SMAC_STRIDE		0x40000UL
#define ZX2500B_SMAC_CFG0_FINAL		0x00ba2200
#define ZX2500B_SMAC_CFG0_PREPARE	0x00ba2203

static void zx2500b_xmac0_reset(void)
{
	writel(readl(ZX2500B_XMAC_RESET_REG) & ~ZX2500B_XMAC0_RESET_BIT,
	       ZX2500B_XMAC_RESET_REG);
	udelay(ZX2500B_XMAC_RESET_US);
	writel(readl(ZX2500B_XMAC_RESET_REG) | ZX2500B_XMAC0_RESET_BIT,
	       ZX2500B_XMAC_RESET_REG);
}

static void zx2500b_xmac0_off(void)
{
	phys_addr_t m = ZX2500B_XMAC0_BASE;

	writel(readl(m + ZX2500B_XMAC_TX_CTRL) & ~1, m + ZX2500B_XMAC_TX_CTRL);
	writel(readl(m + ZX2500B_XMAC_RX_CTRL) & ~1, m + ZX2500B_XMAC_RX_CTRL);
}

/*
 * The 2.5G (speed code 6) register image for XMAC0.
 *
 * The core words (TX_CTRL / RX_CTRL / FRAME_CFG / MODE_CFG / DUPLEX)
 * are the vendor's 2.5G work-mode program.  The remaining non-zero
 * words of the XMAC0 block are mirrored word for word from the board
 * reference's working state (captured after a full reset with the WAN
 * port up); the vendor programs them during its boot-time network
 * bring-up and they are part of the state the egress runs with.
 */
static void zx2500b_xmac0_2p5g_init(void)
{
	phys_addr_t m = ZX2500B_XMAC0_BASE;

	writel(0x00010000, m + ZX2500B_XMAC_TX_CTRL);
	/* speed code 6 = 2.5G in bits 31:29 (6 << 29 = 0xc0000000) */
	writel((readl(m + ZX2500B_XMAC_TX_CTRL) & 0x1fffffff) |
	       (6U << 29),
	       m + ZX2500B_XMAC_TX_CTRL);
	writel(readl(m + ZX2500B_XMAC_DUPLEX) & 0xfeffffff,
	       m + ZX2500B_XMAC_DUPLEX);
	/* the factory image uses 0x3e8000c6 (RX_CTRL bit 6 set); the
	 * kernel reference drops it, but the factory (this board's
	 * ground truth) sets it
	 */
	writel(0x3e8000c6, m + ZX2500B_XMAC_RX_CTRL);
	writel(0x80000001, m + ZX2500B_XMAC_FRAME_CFG);
	writel(2, m + ZX2500B_XMAC_MODE_CFG);
	writel(readl(m + ZX2500B_XMAC_MISC) | 0x200, m + ZX2500B_XMAC_MISC);

	/* SOPC publish: clear the duplex bit, then the send-enable.
	 * The kernel reference (xmac_init_by_work_mode tail /
	 * xmac_sopc_send_enable) writes the XMAC0 SOPC send-enable
	 * XMAC_SOPC_ENABLE_REGISTER(0) = 0x190342c0 to a bare 1 (after
	 * polling the ready flag 0x190342a4); the vendor armed state
	 * also reads 1 here.  The earlier 0x2000 write was invalid --
	 * it reads back 0 (the register only accepts the armed value).
	 * The ready flag never asserts on this board, so (like the
	 * kernel's init tail, which does not poll) write 1 directly.
	 */
	writel(readl(ZX2500B_NPPT_SOPC_DUPLEX) & ~BIT(4),
	       ZX2500B_NPPT_SOPC_DUPLEX);
	udelay(4300);
	writel(1, ZX2500B_XMAC0_SOPC_SEND);

	/* enable RX + TX */
	writel(readl(m + ZX2500B_XMAC_RX_CTRL) | 1, m + ZX2500B_XMAC_RX_CTRL);
	writel(readl(m + ZX2500B_XMAC_TX_CTRL) | 1, m + ZX2500B_XMAC_TX_CTRL);
}

/* --------------------------------------------------------------------- */
/* clause-22 MDIO probe for the external 2.5G PHY (RTL8221B)            */
/* --------------------------------------------------------------------- */

static int zx2500b_mdio_c22_read(int bus_idx, int phy, int reg)
{
	struct udevice *mdio;
	const struct mdio_ops *ops;

	if (uclass_get_device(UCLASS_MDIO, bus_idx, &mdio))
		return -ENODEV;
	ops = device_get_ops(mdio);

	return ops->read(mdio, phy, MDIO_DEVAD_NONE, reg);
}

/* used by the clause-45 PHY configuration in a later phase */
static int __maybe_unused zx2500b_mdio_c22_write(int bus_idx, int phy,
						 int reg, u16 val)
{
	struct udevice *mdio;
	const struct mdio_ops *ops;

	if (uclass_get_device(UCLASS_MDIO, bus_idx, &mdio))
		return -ENODEV;
	ops = device_get_ops(mdio);

	return ops->write(mdio, phy, MDIO_DEVAD_NONE, reg, val);
}

/*
 * Clause-45 access.  The third parameter is the MMD (device address) and
 * the fourth is the register.  The MDIO engine picks the access width from
 * the register: a short register (<= 0x1f) is carried in the 5-bit control
 * field with the MMD in the 16-bit device register, while a wide (16-bit)
 * register is carried in the device register with the MMD in the 5-bit
 * field (devad != MDIO_DEVAD_NONE selects the C45 path in the driver).
 */
static int zx2500b_mdio_c45_read(int bus_idx, int phy, int mmd, int reg)
{
	struct udevice *mdio;
	const struct mdio_ops *ops;

	if (uclass_get_device(UCLASS_MDIO, bus_idx, &mdio))
		return -ENODEV;
	ops = device_get_ops(mdio);

	return ops->read(mdio, phy, mmd, reg);
}

static int zx2500b_mdio_c45_write(int bus_idx, int phy, int mmd, int reg,
				  u16 val)
{
	struct udevice *mdio;
	const struct mdio_ops *ops;

	if (uclass_get_device(UCLASS_MDIO, bus_idx, &mdio))
		return -ENODEV;
	ops = device_get_ops(mdio);

	return ops->write(mdio, phy, mmd, reg, val);
}

/* --------------------------------------------------------------------- */
/* External 2.5G PHY (RTL8221B): clause-45 setup                          */
/* --------------------------------------------------------------------- */

#define ZX2500B_8221B_MDIO_BUS		1	/* MDIO1 (0x14f02000) */
/*
 * The RTL8221B sits at clause-22 address 5 on MDIO1 (it also answers
 * broadcast 0; address 1 is dead on this board).  The vendor's 2.5G code
 * reaches it with a clause-45 transfer whose control-register PHY field is
 * 1 ("mdio_8226_id = <0x01>"), but on this board the live clause-45 PADDR
 * matches the clause-22 address, 5.
 */
#define ZX2500B_8221B_PHY		5
#define ZX2500B_8221B_PHY_FALLBACK	1

#define ZX2500B_MMD_PMA			1
#define ZX2500B_MMD_PCS			3
#define ZX2500B_MMD_AN			7
#define ZX2500B_MMD_VEND1		30
#define ZX2500B_MMD_VEND2		31

/* RTL8221B MMD register addresses */
#define ZX8221B_VEND1_MAGIC		0x75f3	/* 0 when no PHY on the bus */
#define ZX8221B_VEND2_PHYSR		0xa434	/* bit2 = real-time link */

#define ZX8221B_PHYSR_LINK		BIT(2)
#define ZX8221B_LINK_POLL_MAX		50000

/* --------------------------------------------------------------------- */
/* External 2.5G PHY power/reset GPIO                                    */
/* --------------------------------------------------------------------- */

/*
 * The vendor firmware releases the 2.5G PHY from reset (or power-down)
 * by toggling one of the SoC GPIOs (the vendor's phy_init does exactly a
 * set / 10 ms / clear pulse on it); the pin number comes from the
 * board-info node in the device tree ("phy-reset", vendor global GPIO
 * encoding — see zx279133_board.h).  The MDIO1 engine is verified to be
 * clocking (transfers complete, done bit sets) while the bus reads
 * 0x0000: the data line is actively held low, the classic signature of
 * a PHY that is present but held in reset / power-down.
 *
 * The GPIO banks themselves are driven through the DM GPIO uclass
 * (drivers/gpio/zx_gpio.c); see the helpers below.
 */
#define ZX2500B_GPIO_BANKS		5
#define ZX2500B_GPIO_LINES		16
#define ZX2500B_GPIO_LINE_SHIFT		4

/*
 * The 2.5G PHY power/reset line, from the board-info node ("phy-reset =
 * <0x28>" for this board — vendor global GPIO encoding (bank << 4) |
 * line, 16 lines per bank: 0x28 = 40, i.e. bank 40/16 = 2, line 40%16
 * = 8).  Resolved at run time by zx2500b_phy_reset_bank_line(); the
 * defines below are the fallback when the DTB carries no board-family
 * node or the VID matches no variant.
 */
#define ZX2500B_8221B_RST_BANK		2
#define ZX2500B_8221B_RST_LINE		8

/*
 * GPIO helpers on top of the DM GPIO uclass (drivers/gpio/zx_gpio.c).
 * The vendor global GPIO number is (bank << 4) | line; the DTS lists
 * the five banks in address order with 16 lines each, so U-Boot's
 * gpio_renumber() numbering coincides with the vendor encoding and the
 * compat API (gpio_direction_output/gpio_set_value) takes the number
 * directly.  gpio_direction_output() latches the level before enabling
 * the driver; the reset lines idle low, so the direction set drives
 * them low — electrically identical to the vendor's direction-register
 * write followed by the SET/CLEAR pulse below.
 *
 * The compat API checks that the line is reserved (check_reserved), so
 * the direction helper requests it first.  The request is idempotent
 * here: -EBUSY just means the line was already requested by an earlier
 * call in the same pulse sequence, which is fine.  Without the request
 * every gpio_direction_output()/gpio_set_value() below would silently
 * return -EBUSY and the reset pulse would never reach the wire.
 */
static void zx2500b_gpio_dir_output(int bank, int line)
{
	unsigned gpio = (bank << ZX2500B_GPIO_LINE_SHIFT) | line;

	gpio_request(gpio, "zx2500b-phy");
	gpio_direction_output(gpio, 0);
}

static void zx2500b_gpio_set(int bank, int line, bool value)
{
	gpio_set_value((bank << ZX2500B_GPIO_LINE_SHIFT) | line, value);
}

/*
 * Resolve the 2.5G PHY reset bank/line from the board-info node (VID-
 * matched variant, "phy-reset" property).  Falls back to the compiled-
 * in defaults when no board-family node is present or the VID matches
 * no variant.
 */
static void zx2500b_phy_reset_bank_line(int *bank, int *line)
{
	const struct zx_board_info *bi = zx_board_info_get();
	int b, l;

	*bank = ZX2500B_8221B_RST_BANK;
	*line = ZX2500B_8221B_RST_LINE;
	if (bi->found && zx_board_gpio_decode(bi->phy_reset, &b, &l)) {
		*bank = b;
		*line = l;
	}
}

/*
 * Check whether the RTL8221B is present on MDIO1.  The PHY answers clause-22
 * reads at address 5 (also broadcast 0); address 1 is probed as a fallback.
 * The OUI (0x001c) and the Realtek vendor high byte (0xc8) of the part
 * register are the presence signature.  Returns 1 when the ID matches (and
 * prints which address answered), 0 when the bus reads but the ID differs,
 * negative on MDIO error.
 */
static int zx2500b_8221b_check(const char *tag)
{
	static const int addrs[2] = { ZX2500B_8221B_PHY_FALLBACK,
				      ZX2500B_8221B_PHY };
	int i;

	for (i = 0; i < 2; i++) {
		int addr = addrs[i];
		int id1 = zx2500b_mdio_c22_read(ZX2500B_8221B_MDIO_BUS,
						addr, 2);
		int id2 = zx2500b_mdio_c22_read(ZX2500B_8221B_MDIO_BUS,
						addr, 3);

		if (id1 < 0 || id2 < 0) {
			printf("zx2500b-eth: %s: mdio1 c22 read failed "
			       "(addr %d: id1=%d id2=%d)\n",
			       tag, addr, id1, id2);
			return -EIO;
		}

		if (id1 == 0x001c && (id2 & 0xff00) == 0xc800) {
			printf("zx2500b-eth: %s: RTL8221B IS HERE at mdio1 "
			       "addr %d (ID=0x%04x%04x)\n",
			       tag, addr, id1, id2);
			return 1;
		}

		printf("zx2500b-eth: %s: mdio1 addr %d c22 ID=0x%04x%04x\n",
		       tag, addr, id1, id2);
	}

	return 0;
}

/*
 * Release the 2.5G PHY from reset.  The vendor's phy_init sequence is:
 * line high 10 ms, low 10 ms, high 10 ms (left high - that is the
 * running state), after which the PHY is expected to answer on MDIO.
 * The reset line comes from the board-info node (phy-reset), with the
 * compiled-in bank/line as fallback.
 */
static void zx2500b_8221b_release(void)
{
	const struct zx_board_info *bi = zx_board_info_get();
	int bank, line;

	/*
	 * A matched board variant that declares no phy-reset line has no
	 * external PHY reset to drive: leave the line untouched.  This is
	 * how the vendor's no-phy-reset board variants behave, and board
	 * testing showed that actively driving the line (holding it high
	 * after the pulse) keeps the RTL8221B from answering MDIO1 — the
	 * vendor leaves it undriven (input) and the PHY works.  The
	 * compiled-in bank2/line8 fallback inside
	 * zx2500b_phy_reset_bank_line() only applies when no board-info
	 * matched at all, so it must not override an explicit "none".
	 */
	if (bi->found && bi->phy_reset == ZX_BOARD_GPIO_NONE) {
		printf("zx2500b-eth: board-info has no phy-reset; leaving "
		       "the reset line undriven\n");
		return;
	}

	zx2500b_phy_reset_bank_line(&bank, &line);
	zx2500b_gpio_dir_output(bank, line);
	zx2500b_gpio_set(bank, line, true);
	mdelay(10);
	zx2500b_gpio_set(bank, line, false);
	mdelay(10);
	zx2500b_gpio_set(bank, line, true);
	mdelay(10);
}

/*
 * Scan every GPIO bank line: a vendor-style reset pulse (set, 10 ms,
 * clear), then a held-high state (power-enable candidate), checking the
 * RTL8221B on MDIO1 after each state.  The first line that
 * makes the PHY appear is its power/reset line; the scan stops there and
 * keeps the state that released the PHY.
 */
static void zx2500b_gpio_rstscan(void)
{
	int bank, line;
	int found = 0;

	printf("zx2500b-eth: rstscan: %d banks x %d lines, checking "
	       "mdio1 c45 addr 5 after each state\n",
	       ZX2500B_GPIO_BANKS, ZX2500B_GPIO_LINES);

	for (bank = 0; bank < ZX2500B_GPIO_BANKS && !found; bank++) {
		for (line = 0; line < ZX2500B_GPIO_LINES && !found; line++) {
			zx2500b_gpio_dir_output(bank, line);
			zx2500b_gpio_set(bank, line, true);
			mdelay(10);
			zx2500b_gpio_set(bank, line, false);
			mdelay(5);
			if (zx2500b_8221b_check("rstscan pulse") > 0) {
				printf("zx2500b-eth: HIT: bank %d line %d "
				       "(reset pulse) released the PHY\n",
				       bank, line);
				found = 1;
				break;
			}

			zx2500b_gpio_set(bank, line, true);
			mdelay(50);
			if (zx2500b_8221b_check("rstscan hold1") > 0) {
				printf("zx2500b-eth: HIT: bank %d line %d "
				       "(held high) powered the PHY - "
				       "line left high\n", bank, line);
				found = 1;
				break;
			}

			zx2500b_gpio_set(bank, line, false);
		}
	}

	if (!found)
		printf("zx2500b-eth: rstscan done: no line released the "
		       "RTL8221B\n");
}

/*
 * Bring-up of the external RTL8221B 2.5G PHY.  The vendor's complete
 * 8221B bring-up is the reset pulse, exactly three clause-45 wake-up
 * words (serdes/PLL) and one mode restore (2500BASE-X, see below); the
 * PHY then detects the 2.5GBASE-X on its MAC-side serdes by itself and
 * brings up the line side.  After the mode restore we only do a
 * read-only presence check and a read-only wait for the PHY's real-time
 * line link (verified on the board: any further write after the link
 * comes up drops it).
 */
static int zx2500b_rtl8221b_init(void)
{
	int bus = ZX2500B_8221B_MDIO_BUS;
	int phy = ZX2500B_8221B_PHY;
	int i;
	int ret;
	u16 physr;

	zx2500b_8221b_release();
	mdelay(100);

	/*
	 * The vendor's phy_init writes three clause-45 words before
	 * reading anything back (serdes/PLL wake-up): MMD30 reg0x8, MMD0
	 * reg0x1b and MMD30 reg0x1.
	 */
	ret = zx2500b_mdio_c45_write(bus, phy, ZX2500B_MMD_VEND1, 8,
				     0xa4fa);
	if (ret)
		return ret;
	ret = zx2500b_mdio_c45_write(bus, phy, 0, 27,
				     0x1f00);
	if (ret)
		return ret;
	ret = zx2500b_mdio_c45_write(bus, phy, ZX2500B_MMD_VEND1, 1,
				     0x3f0);
	if (ret)
		return ret;
	mdelay(20);

	/*
	 * Restore the MAC-side serdes to 2500BASE-X.  The reset pulse
	 * above returns MMD30 reg0x7580 bits 4:0 to the factory default
	 * mode (0x12), which is not what the SoC XPCS drives on the
	 * line: with it the PMA links up in both directions (the PHY
	 * detects our signal, our CDR locks onto the PHY's transmit),
	 * but the PCS never synchronises (MMD30 reg0x758d bit 2 stays
	 * 0), so no frame ever reaches the wire.  The vendor board
	 * runs with bits 4:0 = 0x16 (2500BASE-X) without the firmware
	 * ever writing the register - it is the power-on default there
	 * and the vendor only reads it back - so restore it explicitly
	 * after the reset.  The change applies live; no serdes reset
	 * is required (verified on the board: reg0x758d bit 2 went
	 * 0 -> 1 within a second of the write).
	 */
	ret = zx2500b_mdio_c45_read(bus, phy, ZX2500B_MMD_VEND1, 0x7580);
	if (ret < 0)
		return ret;
	printf("zx2500b-eth: RTL8221B serdes mode 0x7580=0x%04x, "
	       "restoring 2500BASE-X (bits 4:0 = 0x16)\n", (unsigned)ret);
	ret = zx2500b_mdio_c45_write(bus, phy, ZX2500B_MMD_VEND1, 0x7580,
				     (ret & 0xe01f) | 0x16);
	if (ret)
		return ret;

	ret = zx2500b_mdio_c22_read(bus, phy, 2);
	if (ret < 0 || ret == 0)
		printf("zx2500b-eth: RTL8221B not found (mdio%d phy 0x%x, "
		       "c22 reg2=%d)\n", bus, phy, ret);
	else
		printf("zx2500b-eth: RTL8221B present at mdio%d phy 0x%x "
		       "(c22 reg2=0x%04x)\n", bus, phy, ret);

	/*
	 * Read-only wait for the PHY's real-time line link (PHYSR bit 2,
	 * 500 us pace, up to ~25 s).  No further register writes after
	 * the wake-up words + mode restore: the vendor's 8221B bring-up
	 * ends here, and any write after the link comes up (auto-neg
	 * restart, "tuning" registers) drops the line link on this
	 * board.
	 */
	for (i = 0; i < ZX8221B_LINK_POLL_MAX; i++) {
		ret = zx2500b_mdio_c45_read(bus, phy, ZX2500B_MMD_VEND2,
					    ZX8221B_VEND2_PHYSR);
		if (ret < 0)
			return ret;
		if (ret & ZX8221B_PHYSR_LINK)
			break;
		udelay(500);
	}
	physr = ret;
	printf("zx2500b-eth: RTL8221B init done (physr=0x%04x link=%d)\n",
	       physr, !!(physr & ZX8221B_PHYSR_LINK));
	return 0;
}

/* --------------------------------------------------------------------- */
/* 2.5G USXGMII-mode PPU port configuration (SIPC)                       */
/* --------------------------------------------------------------------- */

/*
 * The WAN (2.5G USXGMII) port is configured in the PPU domain through
 * two CPU-side SIPC mailboxes.  The per-port register image is pushed
 * in six 8-word batches through the 0x1809xxxx buffer; each batch is
 * released by writing its sequence number to 0x18090d00 (bit 0 of the
 * register is the PPU accept flag).  The eight per-port configuration
 * messages then go through the NPPT command register 0x19008054: the
 * request word carries the 11-bit high field in bits 31:20 plus the
 * 0x8000000 request bit, the PPU asserts 0x19008058, the ack data is
 * read from 0x1900805c and returned with the response command (high
 * field only, no request bit).  Finally the port is released through
 * 0x180800d8 / 0x180800d4, gated by bit 0 of 0x180800d0.
 *
 * Measured on the board: replaying this configuration in the factory
 * (ROM) world at any point of a bring-up prevents the ROM-resident
 * PPU microcode from establishing the WAN egress port map, so the
 * driver keeps the sequence but does not run it there; it is enabled
 * only when the software-microcode world needs it.
 */

#define ZX2500B_SIPC_RDY		0x18090d04UL
#define ZX2500B_SIPC_SEQ		0x18090d00UL
#define ZX2500B_SIPC_BUF		0x18090d0cUL

#define ZX2500B_USXGMII_CMD		(ZX2500B_NPPT_BASE + 0x8054)
#define ZX2500B_USXGMII_RDY		(ZX2500B_NPPT_BASE + 0x8058)
#define ZX2500B_USXGMII_DATA		(ZX2500B_NPPT_BASE + 0x805c)

#define ZX2500B_WAN_REL_RDY		0x180800d0UL
#define ZX2500B_WAN_REL_CTRL		0x180800d8UL
#define ZX2500B_WAN_REL_DATA		0x180800d4UL

/*
 * The 23 per-port register pairs of the register image (first, second
 * word of each pair).  The SIPC batch stores each pair word-swapped
 * (second word first).
 */
static const u32 __maybe_unused zx2500b_usxgmii_pairs[23][2] = {
	{ 0x00003401, 0x00000000 }, { 0x00000102, 0x00000000 },
	{ 0x00000000, 0x00000000 }, { 0x00000000, 0x00000000 },
	{ 0x00000004, 0x00000002 }, { 0x00000000, 0x00000000 },
	{ 0x00000000, 0x00000000 }, { 0x00008401, 0x00000000 },
	{ 0x00000102, 0x00000000 }, { 0x00000000, 0x00000000 },
	{ 0x00000000, 0x00000000 }, { 0x00000001, 0x00000002 },
	{ 0x00000000, 0x00000000 }, { 0x00000000, 0x00000000 },
	{ 0x00003401, 0x00000000 }, { 0x00000102, 0x00000000 },
	{ 0x00000000, 0x00000000 }, { 0x00000000, 0x00000000 },
	{ 0x00000004, 0x00000002 }, { 0x00000000, 0x00000000 },
	{ 0x00000000, 0x00000000 }, { 0x00008401, 0x00000000 },
	{ 0x00000102, 0x00000000 },
};

/* the eight per-port configuration message words */
static const u32 __maybe_unused zx2500b_usxgmii_cfg[8] = { 0, 0, 0, 0, 1, 2, 0, 0 };

/* wait for bit 0 of reg; the PPU answers within a few hundred ns, but
 * allow a generous window when the PPU is busy or not listening */
static bool __maybe_unused zx2500b_sipc_wait_bit(phys_addr_t reg)
{
	unsigned int i;

	for (i = 0; i < 20000; i++) {
		if (readl(reg) & 1)
			return true;
		udelay(1);
	}
	return false;
}

/* push one 8-word batch into the SIPC buffer and release it */
static int __maybe_unused zx2500b_sipc_push_batch(const u32 words[8], u32 seq)
{
	unsigned int i;

	if (!zx2500b_sipc_wait_bit(ZX2500B_SIPC_RDY))
		return -ETIMEDOUT;
	for (i = 0; i < 8; i++)
		writel(words[i], ZX2500B_SIPC_BUF + 4 * i);
	writel(seq, ZX2500B_SIPC_SEQ);
	if (!zx2500b_sipc_wait_bit(ZX2500B_SIPC_SEQ))
		return -ETIMEDOUT;
	return 0;
}

/* one of the eight per-port configuration messages */
static int __maybe_unused zx2500b_usxgmii_cfg_msg(u32 cfg)
{
	u32 hi = cfg >> 21;
	u32 ack;

	writel((hi << 20) | BIT(27), ZX2500B_USXGMII_CMD);
	if (!zx2500b_sipc_wait_bit(ZX2500B_USXGMII_RDY))
		return -ETIMEDOUT;
	ack = readl(ZX2500B_USXGMII_DATA);
	writel(hi << 20, ZX2500B_USXGMII_CMD);
	writel((ack & 0xff000000) |
	       ((cfg >> 20) & 1) |
	       (((cfg >> 16) & 0xf) << 15) |
	       ((cfg & 0xffff) << 1),
	       ZX2500B_USXGMII_DATA);
	return 0;
}

static void __maybe_unused zx2500b_usxgmii_init(void)
{
	u32 words[8];
	u32 seq = 0;
	int i, j, n;
	int ret;

	/*
	 * The factory (ROM) world must NOT replay this SIPC-mailbox
	 * per-port configuration: the board-measured note above says
	 * replaying it at any point of a ROM-world bring-up prevents the
	 * ROM-resident PPU microcode from establishing the WAN egress
	 * port map.  An earlier revision ran it in the ROM world (the
	 * gate below was inverted), which matched the port-map staying 0
	 * on the factory path.  Run it only in the software-microcode
	 * world, where the CPU owns the port configuration.
	 */
	if (!zx_idm_sw_mcode())
		return;

	/* push the register image in six 8-word batches; the last
	 * batch is padded with 0xffffffff / 0x7ffffff word pairs */
	for (i = 0; i < 23; i += 4) {
		n = min(4, 23 - i);
		for (j = 0; j < 8; j++) {
			if (j < 2 * n)
				words[j] = zx2500b_usxgmii_pairs[i + j / 2]
					    [j & 1 ? 0 : 1];
			else
				words[j] = (j & 1) ? 0x7ffffff : 0xffffffff;
		}
		ret = zx2500b_sipc_push_batch(words, seq);
		if (ret) {
			printf("zx2500b-eth: usxgmii: batch %u not "
			       "accepted (%d)\n", seq, ret);
			return;
		}
		seq++;
	}

	for (i = 0; i < 8; i++) {
		ret = zx2500b_usxgmii_cfg_msg(zx2500b_usxgmii_cfg[i]);
		if (ret) {
			printf("zx2500b-eth: usxgmii: cfg %d not "
			       "accepted (%d)\n", i, ret);
			return;
		}
	}

	if (!zx2500b_sipc_wait_bit(ZX2500B_WAN_REL_RDY)) {
		printf("zx2500b-eth: usxgmii: release not ready\n");
		return;
	}
	/* release: the fixed working-state word of the 2.5G WAN port */
	writel(BIT(22) | BIT(23) | 1 | (9 << 6), ZX2500B_WAN_REL_CTRL);
	writel(0, ZX2500B_WAN_REL_DATA);

	if (ZX_ETH_DEBUG)
		printf("zx2500b-eth: usxgmii: init done (rel=0x%08x "
		       "data=0x%08x)\n",
		       readl(ZX2500B_WAN_REL_CTRL),
		       readl(ZX2500B_WAN_REL_DATA));
}

/*
 * Clause-45 probe at C22 address 5 on both buses: PRTAD/PRTTS (the 22-bit
 * PHY ID split over MMD 3/4, register 0) plus the presence magic register
 * and the PHY status register.  The RTL8221B is clause-45, so a C22 scan
 * cannot see it.
 */
static void zx2500b_mdio_c45_probe(void)
{
	int bus;

	for (bus = 0; bus < 2; bus++) {
		int prtad = zx2500b_mdio_c45_read(bus, ZX2500B_8221B_PHY, 3, 2);
		int prtts = zx2500b_mdio_c45_read(bus, ZX2500B_8221B_PHY, 3, 3);
		int magic = zx2500b_mdio_c45_read(bus, ZX2500B_8221B_PHY,
						  ZX2500B_MMD_VEND1,
						  ZX8221B_VEND1_MAGIC);
		int physr = zx2500b_mdio_c45_read(bus, ZX2500B_8221B_PHY,
						  ZX2500B_MMD_VEND2,
						  ZX8221B_VEND2_PHYSR);

		if (prtad < 0 || prtts < 0 || magic < 0 || physr < 0) {
			printf("zx2500b-eth: mdio%d c45 probe failed "
			       "(prtad=%d prtts=%d magic=%d physr=%d)\n",
			       bus, prtad, prtts, magic, physr);
			continue;
		}

		printf("zx2500b-eth: mdio%d phy 0x%02x c45: PRTAD=0x%04x "
		       "PRTTS=0x%04x (id=0x%06x) magic(30.75f3)=0x%04x "
		       "physr(31.a434)=0x%04x\n",
		       bus, ZX2500B_8221B_PHY, prtad, prtts,
		       ((u32)prtad << 6) | (prtts & 0x3f), magic, physr);
	}
}

/*
 * Scan MDIO0 and MDIO1 for a live clause-22 PHY (any non-0xffff ID).
 * Reports the PHY ID (regs 2/3), BMCR and BMSR; this sees the built-in
 * GEPHYs.  The external RTL8221B is clause-45 and is covered by the
 * c45 probe.
 */
static void zx2500b_mdio_probe_phy(void)
{
	int bus, phy;

	for (bus = 0; bus < 2; bus++) {
		for (phy = 0; phy < 32; phy++) {
			int id1 = zx2500b_mdio_c22_read(bus, phy, 2);
			int id2 = zx2500b_mdio_c22_read(bus, phy, 3);

			if (id1 == 0xffff && id2 == 0xffff)
				continue;

			printf("zx2500b-eth: MDIO%d phy 0x%02x: ID=0x%04x%04x "
			       "bmcr=0x%04x bmsr=0x%04x\n",
			       bus, phy, id1, id2,
			       zx2500b_mdio_c22_read(bus, phy, 0),
			       zx2500b_mdio_c22_read(bus, phy, 1));
		}
	}
}

/* --------------------------------------------------------------------- */
/* one-time bring-up                                                     */
/* --------------------------------------------------------------------- */

static bool zx2500b_up;
static bool zx2500b_port_attr_done;

/*
 * The one session the 2.5G port runs through: the NPPT global engine
 * bring-up happens at `zx2500b up` time (before the XMAC0 is enabled,
 * to match the reference boot order), so the session that owns the IDM
 * rings must survive between `up` and `tx`.
 */
static struct zx_idm_session zx2500b_session;

/* the board's CPU-side MAC (published to the NPPT filter) */
static const u8 zx2500b_cpu_mac[6] = { 0x00, 0x29, 0x47, 0x00, 0x00, 0x32 };

/*
 * 2.5G WAN egress NPPT logical port: PPU port 6 for XMAC0 on this
 * board, in the kernel-firmware (mcode) port model.  The loaded PPU
 * microcode marks the 2.5G WAN port as PPU port 6 in its runtime
 * LAN-up register (0x19000010, bits [11:6]) and its port-flow table
 * carries a flow for port 6; the reference kernel's CPU-TX path tags
 * WAN frames with port 6 (the switch-side WAN port 5 maps to PPU
 * port 6, getPort(5) = 6).  The 2.5G port is XMAC0/XPCS0 (uni-serdes)
 * on this board, the same XMAC as the mainline reference's WAN port.
 * The SoC ROM microcode (factory path) is a different port model: it
 * preconfigures its per-port register for port 4 (0x19000024 =
 * 0xa01000, the WAN bit); the factory path can be probed with an
 * explicit port 4.  The CPU ingress port is 15 in the kernel-firmware
 * model.
 */
#define ZX2500B_WAN_TX_PORT		6

static int zx2500b_wan_egress_init(void);
static void zx2500b_egress_readback(void);

/*
 * 2.5G USXGMII-mode bits for the XMAC0 (WAN) port.  The board
 * reference's working state leaves the XMAC0 port control bank
 * (0x15900000) at its power-on value (all zero): the WAN egress is
 * armed through the NPPT / PPU port map, not through this window, so
 * only the USXGMII-mode clock / mode bits are programmed here.
 */
static void zx2500b_xmac0_port_init(void)
{
	/* 2.5G USXGMII-mode clock / mode bits (TOPCRM + NPPT top) */
	writel(readl(ZX2500B_NPPT_BASE + 0x24) | 0x800000,
	       ZX2500B_NPPT_BASE + 0x24);
	writel(readl(ZX2500B_TOPCRM_BASE + 0x0c) | 0x10000,
	       ZX2500B_TOPCRM_BASE + 0x0c);
	writel(readl(ZX2500B_NPPT_BASE + 0x30) & ~0x60000,
	       ZX2500B_NPPT_BASE + 0x30);
}

/*
 * SPA port-attribute table commit for the WAN port: wait for the ready
 * flag (bit0 of 0x190342ac), then release with 0x190342c8.  Must run
 * after the port's SPA / protocol table writes, so the SOPC latches the
 * attributes we programmed.  One-shot (the factory runs it once).
 */
static void zx2500b_sopc_attr_commit(void)
{
	int i;

	if (zx2500b_port_attr_done)
		return;
	for (i = 0; i < 10; i++) {
		if (readl(ZX2500B_SOPC_ATTR_READY) & 1) {
			udelay(1000);
			break;
		}
		mdelay(100);
	}
	/*
	 * The reference writes the send-enable unconditionally after the
	 * ready poll: the ready bit is a status, not a precondition, and
	 * skipping the write when it does not latch leaves the egress
	 * held.
	 */
	writel(1, ZX2500B_SOPC_ATTR_COMMIT);
	zx2500b_port_attr_done = true;
}

/*
 * Final SMAC configuration words (reference boot tail): immediately
 * before the XMAC0 reset / configuration / enable the reference rewrites
 * each SMAC block's CFG0 to the final configuration word and clears the
 * per-port state register.  The PPU latches the per-port egress
 * configuration from these writes; with the prepare word still latched
 * the port's egress is held, the PPU consumes the CPU TX descriptors but
 * the frames never reach the WAN egress.  Ports 0-2 take the
 * configuration word (low two bits clear), port 3 keeps the prepare
 * word, exactly as the reference tail does.
 */
static void zx2500b_smac_final_words(void)
{
	phys_addr_t smac = ZX2500B_SMAC_BASE;
	unsigned int port;

	for (port = 0; port < 4; port++) {
		writel(port == 3 ? ZX2500B_SMAC_CFG0_PREPARE :
		       ZX2500B_SMAC_CFG0_FINAL, smac);
		writel(0, ZX2500B_NPPT_SOPC_DUPLEX);
		smac += ZX2500B_SMAC_STRIDE;
	}

#if ZX_ETH_DEBUG
	printf("zx2500b-eth: smac final words (0x19040000=0x%08x "
	       "0x19100000=0x%08x port-state=0x%08x)\n",
	       readl(ZX2500B_SMAC_BASE),
	       readl(ZX2500B_SMAC_BASE + 3 * ZX2500B_SMAC_STRIDE),
	       readl(ZX2500B_NPPT_SOPC_DUPLEX));
#endif
}

/*
 * Snapshot the WAN-egress arming state at a bring-up step, so a register
 * transition (e.g. the SOPC send-enable 0x190342c0 going 1 -> 0) can be
 * pinned to the exact step that causes it.
 */
static void zx2500b_arm_state(const char *tag)
{
	phys_addr_t b = ZX2500B_NPPT_BASE;

	if (!ZX_ETH_DEBUG)
		return;
	printf("zx2500b-eth: arm[%-14s] 0x342c0=%u pmap(0x340a8)=0x%08x "
	       "0x08=0x%08x 0x88=0x%08x 0xc0=0x%08x 0xc4=0x%08x xmac0tx=%u\n",
	       tag, readl(b + 0x342c0), readl(b + 0x340a8),
	       readl(b + 0x0008), readl(b + 0x0088), readl(b + 0x00c0),
	       readl(b + 0x00c4), readl(ZX2500B_XMAC0_BASE + 0x2070));
}

static int zx2500b_bring_up(bool loopback)
{
	int ret;

	if (zx2500b_up) {
		if (ZX_ETH_DEBUG)
			printf("zx2500b-eth: already up\n");
		return 0;
	}

	/* gate the uni-serdes pclk + 50m reference (active-high gates) */
	writel(readl(ZX2500B_TOPCRM_BASE + ZX2500B_TOPCRM_SD_GATE) |
	       (ZX2500B_TOPCRM_SD_PCLK | ZX2500B_TOPCRM_SD_50M),
	       ZX2500B_TOPCRM_BASE + ZX2500B_TOPCRM_SD_GATE);

	/* MDIO clocks (idempotent with the GEPHY bring-up) */
	writel(ZX2500B_MDIO_CLK_VAL, ZX2500B_LSP1_MDIO0_CLK);
	writel(ZX2500B_MDIO_CLK_VAL, ZX2500B_LSP1_MDIO1_CLK);

	/*
	 * PPU / NPPT global engine bring-up, while the XMAC0 is still in
	 * reset.  The reference boot order programs the PPU flow table,
	 * the per-port SPA attributes and flush, the per-port SMAC SOPC
	 * handshake and the IDM data path first, and only then resets,
	 * configures and enables the XMAC0 before the first doorbell.
	 * Running the global init with the XMAC0 already enabled leaves
	 * the PPU's per-port egress latch in a different state: the WAN
	 * port is never latched, the PPU consumes the CPU TX descriptors
	 * (and DMA-reads the frame data) but the frames never reach the
	 * XMAC0 egress.
	 */
	{
		const char *m = env_get("zx_mcode");

		zx_idm_set_sw_mcode(m && simple_strtol(m, NULL, 10) != 0);
	}
	zx_tm_cci_enable();

	zx2500b_session.tx_port = ZX2500B_WAN_TX_PORT;
	ret = zx_nppt_global_init(zx2500b_cpu_mac);
	if (ret) {
		printf("zx2500b-eth: up: NPPT init failed: %d\n", ret);
		return ret;
	}

	if (zx_idm_sw_mcode()) {
		zx_tm_init();
		zx_tm_post();
		zx_tm_readback();
	} else {
		zx_tm_rom_prepare();
	}

	ret = zx_nppt_global_tail(zx2500b_cpu_mac, &zx2500b_session);
	if (ret) {
		printf("zx2500b-eth: up: NPPT global tail failed: %d\n", ret);
		return ret;
	}
	zx2500b_arm_state("global_tail");

	/*
	 * The vendor runs its whole WAN NPPT configuration (the 97ac WAN
	 * branch: port-6 arm / pulse / bank / SOPC handshake, the egress
	 * gates and the final SMAC words) under SIPC_CFG=2 and raises the
	 * data path to run mode (3, its 8d40 step) only after it is
	 * complete.  Our shared global tail raises 3 early (sipc_final),
	 * so drop back to configuration mode for the WAN configuration
	 * below and raise run mode only once it is done: the ROM arming
	 * state machine loads the egress configuration in mode 2, and a
	 * mode-3 write of the same configuration does not feed it (board
	 * measured: a runtime 2->3 re-edge after the fact does not arm).
	 */
	if (!zx_idm_sw_mcode())
		writel(2, ZX2500B_NPPT_SIPC_CFG);

	ret = zx2500b_wan_egress_init();
	if (ret) {
		printf("zx2500b-eth: up: WAN egress init failed: %d\n", ret);
		return ret;
	}

	/*
	 * WAN-port PPU-domain configuration: push the per-port register
	 * image through the SIPC mailbox, send the per-port messages and
	 * release the port.  (Runs in the software-microcode path only;
	 * the factory/ROM path must not replay it - the board-measured
	 * note in zx2500b_usxgmii_init says it prevents the ROM PPU
	 * microcode from establishing the WAN egress port map.  The ROM
	 * path lets the microcode arm the port instead.)
	 */
	zx2500b_usxgmii_init();
	printf("zx2500b-eth: after usxgmii: port-map 0x190340a8=0x%08x "
	       "0x190340bc=0x%08x 0x19034130=0x%08x\n",
	       readl(ZX2500B_NPPT_BASE + 0x340a8),
	       readl(ZX2500B_NPPT_BASE + 0x340bc),
	       readl(ZX2500B_NPPT_BASE + 0x34130));
#if ZX_ETH_DEBUG
	zx2500b_egress_readback();
#endif

	/* reference boot tail: the final SMAC words, before the XMAC0 reset */
	zx2500b_smac_final_words();
	zx2500b_arm_state("smac_final");

	/*
	 * Raise the SIPC data path to run mode - the vendor's 8d40 step,
	 * at the same position: after the complete WAN configuration is
	 * in place under mode 2.  This is where the ROM microcode arms
	 * the WAN egress (it completes asynchronously, < 200 us later).
	 */
	if (!zx_idm_sw_mcode()) {
		writel(3, ZX2500B_NPPT_SIPC_CFG);
		udelay(1000);
		printf("zx2500b-eth: sipc run(3): pmap(0x340a8)=0x%08x "
		       "0xc4=0x%08x 0x08=0x%08x 0x88=0x%08x "
		       "sipc=0x%08x\n",
		       readl(ZX2500B_NPPT_BASE + 0x340a8),
		       readl(ZX2500B_NPPT_BASE + 0x00c4),
		       readl(ZX2500B_NPPT_BASE + 0x0008),
		       readl(ZX2500B_NPPT_BASE + 0x0088),
		       readl(ZX2500B_NPPT_SIPC_CFG));
	}

	/* vendor order: XPCS init, XMAC reset, MAC off, then the serdes */
	zx2500b_xpcs_init();
	{
		const char *xr = env_get("zx_xmac_reset");

		/*
		 * The NPPT XMAC0 reset (0x1902c004 bit 10) clears the SOPC
		 * send-enable (0x342c0) that the microcode armed earlier in
		 * bring-up; the vendor boot trace never writes that register
		 * (its XMAC0 reset is the soft 0x19140000/0x19140010 writes
		 * in xmac0_off / the 2.5G ramp).  zx_xmac_reset=0 skips it
		 * so the armed state survives into the TX burst.
		 */
		if (!xr || simple_strtol(xr, NULL, 10) != 0)
			zx2500b_xmac0_reset();
	}
	zx2500b_arm_state("xmac0_reset");
	zx2500b_xmac0_off();
	zx2500b_arm_state("xmac0_off");

	/* XMAC0 port-0 bank + 2.5G mode bits + SOPC attribute commit */
	zx2500b_xmac0_port_init();

	/*
	 * Local-reset release, the reference boot's exact sequence and
	 * position (right before the serdes init): the local reset
	 * lines of 0x10e10070 are released progressively, 0x1303 ->
	 * 0x1313 -> 0x1333.  The first stage leaves bit 6 asserted on
	 * this board and it only latches to released in this pre-serdes
	 * sequence (a plain set of the bit after the serdes init reads
	 * back 0); the reference's working state ends at 0x1333.
	 */
	writel(0x1303, ZX2500B_LOCAL_RST);
	writel(0x1303, ZX2500B_LOCAL_RST);
	writel(0x1313, ZX2500B_LOCAL_RST);
	writel(0x1333, ZX2500B_LOCAL_RST);
	if (ZX_ETH_DEBUG)
		printf("zx2500b-eth: localrst 0x10e10070=0x%08x\n",
		       readl(ZX2500B_LOCAL_RST));

	ret = zx2500b_uni_serdes_init();
	if (ret) {
		if (ZX_ETH_DEBUG)
			printf("zx2500b-eth: uni-serdes did not fully lock\n");
	}

	udelay(ZX2500B_SD_POLL_US);	/* vendor: 8.652 ms after serdes init */
	zx2500b_arm_state("serdes");

	/*
	 * The XPCS0 2.5GBASE-X mode programming below (PCS type, PMA
	 * speed / low-power pulse, bypass) is the working reference's
	 * actual XPCS0 setup.  A larger direct-window program that used
	 * to run here (TOPCRM XPCS clock bits, 0x1a000008/0xc window
	 * words, the 0x1a01c000 lane block and the 128-entry queue
	 * buffer-descriptor handshake, which never completed) is
	 * deliberately NOT run: the reference never writes those, and
	 * running them left the XPCS0 in a state where the mode
	 * programming that follows did not establish the 2.5G PCS path
	 * (the PPU forwarded the CPU-TX frames but the XMAC0 egress
	 * never emitted them).
	 */
	zx2500b_xpcs_2p5gbase_x_conf();
	zx2500b_xmac0_2p5g_init();

	/*
	 * Initialize the external RTL8221B 2.5G PHY (clause-45, MDIO1
	 * address 5) and restart its auto-negotiation; without it the
	 * PHY never presents 2.5GBASE-X on the wire.  In loopback mode
	 * the internal PCS loopback does not involve the PHY, so skip
	 * the (link-waiting) PHY bring-up there.
	 */
	if (!loopback) {
		ret = zx2500b_rtl8221b_init();
		if (ret)
			printf("zx2500b-eth: RTL8221B init failed (%d)\n", ret);
	}

	if (loopback)
		zx2500b_set_loopback(0);

	if (ZX_ETH_DEBUG)
		printf("zx2500b-eth: XMAC0 up (tx=0x%08x rx=0x%08x)\n",
		       readl(ZX2500B_XMAC0_BASE + ZX2500B_XMAC_TX_CTRL),
		       readl(ZX2500B_XMAC0_BASE + ZX2500B_XMAC_RX_CTRL));

	zx2500b_up = true;
	return 0;
}

static void zx2500b_status(void)
{
	phys_addr_t sd = ZX2500B_UNI_SERDES_BASE;

	printf("zx2500b-eth: serdes 0xcc=0x%08x 0xe4=0x%08x "
	       "(pll_lock=%d cdr_lock=%d alos=%d)\n",
	       readl(sd + ZX2500B_SD_PLL_STS), readl(sd + ZX2500B_SD_CDR_STS),
	       (readl(sd + ZX2500B_SD_PLL_STS) & 0x7) == ZX2500B_SD_PLL_LOCK,
	       !!(readl(sd + ZX2500B_SD_CDR_STS) & ZX2500B_SD_CDR_LOCK),
	       !!(readl(sd + ZX2500B_SD_CDR_STS) & ZX2500B_SD_ALOS));
	printf("zx2500b-eth: xmac0 tx=0x%08x rx=0x%08x frame=0x%08x "
	       "mode=0x%08x\n",
	       readl(ZX2500B_XMAC0_BASE + ZX2500B_XMAC_TX_CTRL),
	       readl(ZX2500B_XMAC0_BASE + ZX2500B_XMAC_RX_CTRL),
	       readl(ZX2500B_XMAC0_BASE + ZX2500B_XMAC_FRAME_CFG),
	       readl(ZX2500B_XMAC0_BASE + ZX2500B_XMAC_MODE_CFG));
}

/* --------------------------------------------------------------------- */
/* PCS loopback data-path self-test                                      */
/* --------------------------------------------------------------------- */

/* SPA memory id of the packet-type table */
#define ZX2500B_SPA_MEM_PKT_TYPE	0x40

/* SMMU0 ERAM block bases (the 28-bit address index is block * 128) */
#define ZX2500B_PRO_ERAM_BASE_BLOCK	21266	/* per-port protocol actions */
#define ZX2500B_PRO_BLOCKS_PER_PORT	16
#define ZX2500B_MF_ERAM_BASE_BLOCK	17106	/* MF extension entries */

/*
 * The WAN port's protocol action table (16 blocks x 4 words, the factory
 * values).  Without it the SPA tags CPU TX frames with the CPU exception
 * flow instead of the forwarding flow.
 */
static const u32 zx2500b_wan_proto_table[ZX2500B_PRO_BLOCKS_PER_PORT]
						[ZX_SMMU0_WORDS] = {
	{ 0x7c3c7c3c, 0x30307c3c, 0x70303030, 0x70307030 },
	{ 0x70307030, 0x70307030, 0x70307030, 0x70307030 },
	{ 0x70307030, 0x70307030, 0x70307030, 0x70307030 },
	{ 0x70307030, 0x70307030, 0x70307030, 0x70307434 },
	{ 0x74347030, 0x70307030, 0x70307030, 0x70307030 },
	{ 0x70307030, 0x70307030, 0x70303030, 0x30303030 },
	{ 0x30307030, 0x70307030, 0x70307030, 0x70307030 },
	{ 0x70307030, 0x70307030, 0x78387838, 0x70307030 },
	{ 0x70307030, 0x70307030, 0x70307030, 0x30307030 },
	{ 0x2c2c7030, 0x2c2c6022, 0x70302c2c, 0x6c2c6c2c },
	{ 0x70307030, 0x70307030, 0x70306030, 0x70307030 },
	{ 0x70307030, 0x70307030, 0x70307030, 0x70307030 },
	{ 0x6c2c6c2c, 0x70307030, 0x70307030, 0x70307030 },
	{ 0x70307030, 0x70307030, 0x70307030, 0x70307030 },
	{ 0x70307030, 0x70307030, 0x70307030, 0x70307030 },
	{ 0x70307030, 0x70307030, 0x70307030, 0x70307030 },
};

/*
 * NPPT egress routing for the 2.5G WAN port (PPU port 6 = XMAC0 on
 * this board, the kernel-firmware model; the mainline reference
 * targets the same PPU port 6 for its 2.5G WAN, also XMAC0).  This
 * is the WAN half of the factory port initialisation: on
 * the software-microcode path the CPU port's start PC (the
 * ordinary-Ethernet program, start PC 561), the start-PC copy to the WAN
 * port, the WAN protocol action table, the WAN port SPA attributes + MF
 * extension entry and the packet-type runtime entries; on both paths the
 * WAN port activation (the PPU port-map words, the NPPT global
 * activation words and the SOPC port state).  Without it the PPU
 * consumes the CPU TX descriptor (the frame reaches the SIPC) but it is
 * never routed out the XMAC0.
 */

/*
 * WAN port activation.
 *
 * Software-microcode path: present the board reference's working state
 * for the WAN port (its ping-activated state): the PPU port-map words
 * (base + 0x34000), the NPPT global activation words and the SOPC port
 * state.  The loaded PPU microcode owns the port-map memory (direct
 * CPU writes do not stick there) and performs the WAN flow setup
 * itself on the first CPU TX frame, using the SPA / MF / protocol
 * tables the egress init programs for PPU port 6.
 *
 * Factory (ROM microcode) path: present the PPU with the true boot
 * state and let the ROM microcode perform the flow setup on the first
 * CPU TX frame.  Pre-writing the working-state values (the PPU port-map
 * words, the NPPT global activation words, the gate tail) leaves the ROM
 * microcode with nothing to do and the flow is never set up, so the
 * boot-state values are programmed here instead.  The ROM factory
 * microcode preconfigures the per-port register for port 4
 * (0x19000024 = 0xa01000, the WAN bit); on the first frame it arms the
 * port in the PPU port map and releases its egress.  The per-port
 * port-map word pattern it writes is 0x10001 | (1 << port) |
 * (1 << (16 + port)) - for port 4 that is 0x00110011.
 */
static void zx2500b_wan_port_activate(void)
{
	phys_addr_t base = ZX2500B_NPPT_BASE;
	int i;

	if (!zx_idm_sw_mcode()) {
		/*
		 * Factory (ROM microcode) path: the boot-state values.
		 * The ROM microcode moves these to the working-state
		 * values on the first CPU TX frame (0x0008 |= 0x800,
		 * 0x0084 -> 1, 0x0088 -> 0xc78, 0x00c0 -> 0, 0x00c4 ->
		 * 0x440, the PPU port-map words, the gate tail -> 0).
		 * Pre-writing the boot state is required: without it the
		 * ROM microcode latches no egress (descriptors are
		 * consumed but no frame reaches the XMAC0, port-map stays
		 * 0).
		 */
		/*
		 * SOPC port state: ready clear for the four SMAC (GEPHY)
		 * ports, then their send-enable.  Only ports 0-3 are
		 * written here: the board reference's CPU writes the
		 * send-enable for the GEPHY ports 0-3 (0x342b0..0x342bc)
		 * and leaves the XMAC-side ports 4-7 (0x342c0..0x342cc,
		 * including the XMAC0 SOPC-send at 0x342c0 and the
		 * attribute-commit at 0x342c8) to the ROM microcode,
		 * which latches them while it arms the WAN egress on the
		 * first TX frame.  A CPU write to those XMAC-side words
		 * pre-empts that latch (their reset state is 0) and the
		 * WAN egress never arms.
		 */
		for (i = 0; i < 4; i++)
			writel(0, base + 0x34294 + 4 * i);
		for (i = 0; i < 4; i++)
			writel(1, base + 0x342b0 + 4 * i);
		/*
		 * The SOPC gate tail: the working reference clears this to 0
		 * during its 2.5G bring-up (its boot trace stores 0 to
		 * 0x190343c4).  An earlier revision left it at the 0x3f80
		 * reset default, on the assumption that the factory
		 * microcode transitions it on the first CPU-TX frame; the
		 * transition never happens, the value stays 0x3f80, and the
		 * egress path stays gated (the PPU consumes the descriptors
		 * and DMA-reads the frames but nothing reaches the XMAC0).
		 */
		writel(0, base + 0x343c4);

		/*
		 * The NPPT egress-control / status words (0x08, 0x84,
		 * 0x88, 0xc0, 0xc4) belong to the ROM microcode.  The
		 * board reference never has the CPU write them: it leaves
		 * them to the microcode, which latches the armed values
		 * (0x19000008 = 0x2800, 0x84 = 0x1, 0x88 = 0xc78,
		 * 0xc0 = 0x0, 0xc4 = 0x440) when it arms the WAN egress
		 * on the first TX frame.  An earlier revision pre-wrote
		 * guessed "boot-state" values here (0x2000 / 0 / 0x71 /
		 * 0x8000 / 0x400).  0x88 and 0xc4 are CPU-writable, so
		 * those writes stuck and clobbered the microcode's egress
		 * configuration: the egress was never armed (port-map
		 * stayed 0, the XMAC0 TX counter stayed 0).  They are
		 * deliberately left untouched now.
		 */
		writel(readl(base + 0x4000) | 3, base + 0x4000);

		/* the remaining NPPT port-control words (boot state) */
		writel(0x00000020, base + 0x00bc);
		writel(0x08020000, base + 0x00d8);
		writel(0, base + 0x010c);
		if (ZX_ETH_DEBUG)
			printf("zx2500b-eth: rom-preTX 0x342c0=0x%08x 0x8=0x%08x "
			       "0x342b0=0x%08x 0x343c4=0x%08x\n",
			       readl(base + 0x342c0), readl(base + 0x8),
			       readl(base + 0x342b0), readl(base + 0x343c4));
		return;
	}

	/*
	 * Software-microcode path: the board reference's full working
	 * state.  The PPU port-map words (base + 0x34000) - the
	 * reference leaves them in this state with the WAN port
	 * active; the kernel firmware owns this memory and rewrites it
	 * during its own flow setup - the NPPT global activation
	 * words and the gate tail.
	 */
	/* PPU port-map words (base + 0x34000): board reference working state */
	writel(0xe38001b8, base + 0x34084);
	writel(0x00000001, base + 0x34088);
	writel(0x00000080, base + 0x3408c);
	for (i = 0; i < 7; i++)
		writel(0x00110011, base + 0x340a8 + 4 * i);
	for (i = 0; i < 3; i++)
		writel(0x00010000, base + 0x340c8 + 4 * i);
	writel(0x00110011, base + 0x340d4);
	writel(0x00110011, base + 0x340d8);
	writel(0x00010000, base + 0x340e0);
	for (i = 0; i < 3; i++)
		writel(0x00040011, base + 0x340f4 + 4 * i);
	writel(0x00110011, base + 0x34100);
	writel(0x00110011, base + 0x34104);
	writel(0x00050011, base + 0x34108);
	writel(0x00040011, base + 0x3410c);
	for (i = 0; i < 8; i++)
		writel(0x00110011, base + 0x34120 + 4 * i);
	writel(0x0000000d, base + 0x341a8);
	writel(0x0000000d, base + 0x341ac);
	writel(0x0000000d, base + 0x341b0);
	writel(0x00000000, base + 0x341b4);
	writel(0x0000000c, base + 0x341bc);
	writel(0x0000000d, base + 0x341c0);
	writel(0x00770000, base + 0x341ec);
	writel(0x00000077, base + 0x341f0);
	writel(0x00000040, base + 0x34230);
	writel(0x00034420, base + 0x34240);
	writel(0x00034420, base + 0x34244);
	writel(0x00034420, base + 0x34248);
	writel(0x00000300, base + 0x3424c);
	writel(0x00000300, base + 0x34250);
	writel(0x00030461, base + 0x34254);
	writel(0x00034420, base + 0x34258);

	/*
	 * SOPC port-attribute commit.  The PPU (kernel firmware) owns the
	 * ready/commit handshake for the SMAC ports 0-3: it asserts the
	 * ready flag (bit 0 of 0x19034294 + N*4) once the port's
	 * attributes are latched, and a blind send-enable written before
	 * ready is undone by the PPU (the board then sits at ready=1,
	 * commit=0 for those ports, unlike the reference's committed
	 * state).  So poll each port's ready flag, then release the
	 * send-enable; the reference writes the send-enable
	 * unconditionally after the ready poll (ready is a status, not a
	 * precondition).  The XMAC-side ports 4-7 are not PPU-managed; a
	 * direct send-enable sticks there.
	 */
	for (i = 0; i < 4; i++) {
		int j;

		for (j = 0; j < 10; j++) {
			if (readl(base + 0x34294 + 4 * i) & 1)
				break;
			mdelay(100);
		}
		writel(1, base + 0x342b0 + 4 * i);
	}
	for (i = 4; i < 8; i++)
		writel(1, base + 0x342b0 + 4 * i);
	/* the board reference's working state leaves the gate tail at 0 */
	writel(0, base + 0x343c4);

	/* NPPT global activation words (the board reference's working
	 * state): the egress-control words
	 */
	writel(0x00002800, base + 0x0008);
	writel(0x00000001, base + 0x0084);
	writel(0x00000c78, base + 0x0088);
	writel(0, base + 0x00c0);
	writel(0x00000440, base + 0x00c4);
	writel(readl(base + 0x4000) | 3, base + 0x4000);

	/* the remaining NPPT port-control words of the board reference's
	 * working state (the factory bring-up leaves these at boot)
	 */
	writel(0x00000020, base + 0x00bc);
	writel(0x08020000, base + 0x00d8);
	writel(0, base + 0x010c);
}

/*
 * SOPC port send-enable pulse for the WAN port (PPU port 6): clear the
 * bit, settle, set it again.  The vendor pulses it in the WAN branch
 * right before the XMAC0 port-0 bank is programmed; it arms the egress
 * for the port (the per-MAC send-enable at 0x342b0 is a different,
 * complementary register).
 */
static void zx2500b_wan_sopc_pulse(void)
{
	writel(readl(ZX2500B_SOPC_PORT_EN) & ~ZX2500B_SOPC_WAN_PORT_BIT,
	       ZX2500B_SOPC_PORT_EN);
	udelay(400);
	writel(readl(ZX2500B_SOPC_PORT_EN) | ZX2500B_SOPC_WAN_PORT_BIT,
	       ZX2500B_SOPC_PORT_EN);
}

/*
 * The remaining vendor WAN-branch control writes, after the XMAC0 port-0
 * bank: the LSP0 pinctrl mux (chip 0x4425d/de) and the two NPPT
 * egress-control words.
 */
static void zx2500b_wan_egress_gates(void)
{
	/* pinctrl mux: set the low bits on 0x10e2000c, mask 0x10e20008 */
	writel((readl(ZX2500B_PINCTRL_0C) & 0xfffc0000) | 0x12492,
	       ZX2500B_PINCTRL_0C);
	writel(readl(ZX2500B_PINCTRL_08) & 0xff03ffff, ZX2500B_PINCTRL_08);

	/* NPPT egress-control words */
	writel(0x47000032, ZX2500B_NPPT_BASE + 0x8300);
	writel(0x29, ZX2500B_NPPT_BASE + 0x8304);
}

/*
 * WAN port-6 egress arm: the WAN branch of the vendor NPPT port init,
 * reproduced in its exact order and values (both firmware paths; the
 * vendor runs it regardless of the PPU microcode source).
 *
 * Without it the port-control bank (0x15900000) sits at its power-on
 * zero, the usxgmii per-port register (0x19000024) misses its bit 22,
 * the port-enable bit (bit 6 of 0x192c0004) is never pulsed, the SOPC
 * egress-control word (0x190343f0) keeps its bit 6 and the SOPC
 * attribute commit is never issued: the PPU consumes the CPU TX
 * descriptors (the frame reaches the SIPC) but nothing is routed out
 * the XMAC0.
 */
static void zx2500b_wan_port6_arm(void)
{
	phys_addr_t bank = ZX2500B_XMAC0_PORT_BASE;
	int i;

	/*
	 * usxgmii per-port register (0x19000024): set bit 22, clear
	 * bits 29/28/20/19/18.
	 */
	writel((readl(ZX2500B_NPPT_BASE + 0x24) & 0xfc7fffff) | 0x800000,
	       ZX2500B_NPPT_BASE + 0x24);
	/* 0x10e10030: set bit 16 */
	writel(readl(ZX2500B_TOPCRM_BASE + 0x30) | 0x10000,
	       ZX2500B_TOPCRM_BASE + 0x30);
	/* 0x19000030: keep bits 18:17 clear */
	writel(readl(ZX2500B_NPPT_BASE + 0x30) & 0xfff9ffff,
	       ZX2500B_NPPT_BASE + 0x30);

	/*
	 * SOPC port-enable pulse (bit 6 of 0x192c0004, clear -> 400 us
	 * -> set): the vendor runs this on the factory/ROM path too, as
	 * the WAN branch of FUN_880597ac via FUN_880652c8(0x40) ->
	 * FUN_88059154, unconditionally (not gated by the microcode
	 * source), so it runs here on both firmware paths for vendor
	 * fidelity.  Note: a board test (Part 20) showed the pulse on
	 * its own does NOT establish the WAN egress port map, so it is
	 * run for fidelity, not as a proven arming trigger.
	 */
	zx2500b_wan_sopc_pulse();

	/*
	 * The XMAC0 port-control bank (0x15900000): the vendor's 97ac
	 * WAN branch programs these unconditionally (both firmware paths,
	 * under SIPC_CFG=2, as part of the configuration the ROM arming
	 * state machine consumes).  A lone bank write at runtime does not
	 * arm the egress (Part 18.1-B), and the armed reference reads the
	 * bank back as zero (the microcode clears it after arming), but
	 * the vendor still writes it in the bring-up sequence - so match
	 * the vendor and program it here on both paths.
	 */
	writel(2, bank + 0xd00);
	writel(0xa8, bank + 0xd30);
	writel(0x32003, bank);
	writel(0x80000001, bank + 0x008);
	writel(0x300002, bank + 0x070);
	writel(0x100711, bank + 0xb00);
	writel(0x40000, bank + 0x0e0);
	writel(0x607f, bank + 0xb4);

	/*
	 * SOPC egress-control word (0x190343f0): bit 13 of the port
	 * control word (0x32003) is set -> clear bit 6.
	 */
	writel(readl(ZX2500B_NPPT_SOPC_DUPLEX) & ~BIT(6),
	       ZX2500B_NPPT_SOPC_DUPLEX);

	/*
	 * SOPC attribute commit: ~100 ms settle, then wait for the
	 * ready flag (bit 0 of 0x190342ac); commit once it is
	 * asserted, give up after 10 ms otherwise.
	 */
	mdelay(100);
	for (i = 0; i < 10; i++) {
		if (readl(ZX2500B_SOPC_ATTR_READY) & 1) {
			udelay(1000);
			break;
		}
		udelay(1000);
	}
	if (readl(ZX2500B_SOPC_ATTR_READY) & 1)
		writel(1, ZX2500B_SOPC_ATTR_COMMIT);

	/* LSP0 pinctrl mux (chips 0x4425d/0x4425de) */
	writel((readl(ZX2500B_PINCTRL_0C) & 0xfffc0000) | 0x12492,
	       ZX2500B_PINCTRL_0C);
	writel(readl(ZX2500B_PINCTRL_08) & 0xff03ffff, ZX2500B_PINCTRL_08);

	if (ZX_ETH_DEBUG)
		printf("zx2500b-eth: wan arm: 0x15900000=0x%08x "
		       "0x15900d00=0x%08x usxgmii=0x%08x 0x343f0=0x%08x "
		       "ready=0x%08x commit=0x%08x\n",
		       readl(bank), readl(bank + 0xd00),
		       readl(ZX2500B_NPPT_BASE + 0x24),
		       readl(ZX2500B_NPPT_SOPC_DUPLEX),
		       readl(ZX2500B_SOPC_ATTR_READY),
		       readl(ZX2500B_SOPC_ATTR_COMMIT));
}

static int zx2500b_wan_egress_init(void)
{
	u32 reg, i;
	int ret;

	/*
	 * WAN port-6 egress arm (the vendor NPPT port init's WAN
	 * branch), before the firmware-specific table writes: the
	 * vendor runs it for both firmware paths.
	 */
	zx2500b_wan_port6_arm();

	/*
	 * Software-microcode path: the SPA / MF / protocol tables are
	 * written by the CPU.  The factory (ROM microcode) path needs
	 * none of them: the SoC's ROM-resident PPU microcode carries the
	 * WAN egress routing (the port 4 -> XMAC0 mapping is baked into
	 * the factory microcode) and the global NPPT init plus the
	 * per-port SPA address-10 read-modify-write (done in
	 * zx_nppt_global_init / zx_spa_prepare) is all that is needed
	 * there - writing the software-microcode per-port SPA
	 * attributes would clobber the factory state.
	 */
	if (zx_idm_sw_mcode()) {
		/*
		 * CPU port (SPA memory 0): table valid + start PC 561.
		 * The factory switch port init programs this; the
		 * start-PC copy below propagates it to the WAN port.
		 */
		ret = zx_spa_read(0, 0, &reg);
		if (ret)
			return ret;
		reg = (reg & ~GENMASK(23, 0)) | 0x463;
		ret = zx_spa_write(0, 0, reg);
		if (ret)
			return ret;
		ret = zx_spa_write(0, 10, 0x01f4000c);
		if (ret)
			return ret;

		/* start-PC copy: WAN port (memory 4) <- CPU port (memory 0) */
		{
			u32 dst;

			ret = zx_spa_read(ZX2500B_WAN_TX_PORT, 0, &dst);
			if (ret)
				return ret;
			dst = (dst & ~GENMASK(23, 0)) | (reg & GENMASK(23, 0));
			ret = zx_spa_write(ZX2500B_WAN_TX_PORT, 0, dst);
			if (ret)
				return ret;
		}

		/* WAN port protocol action table: 16 blocks x 4 words */
		for (i = 0; i < ZX2500B_PRO_BLOCKS_PER_PORT; i++) {
			ret = zx_smmu0_write((ZX2500B_PRO_ERAM_BASE_BLOCK +
					      ZX2500B_WAN_TX_PORT *
					      ZX2500B_PRO_BLOCKS_PER_PORT + i) << 7,
					     zx2500b_wan_proto_table[i],
					     ZX_SMMU0_CMD_WRITE);
			if (ret)
				return ret;
		}

		/*
		 * WAN port SPA attributes, the factory final state: port
		 * attribute 0x88f, entry 10 (0x01f4000c), entry 13,
		 * entries 17/18 and the MF port-attribute word
		 * (iswanport | ppuinit | onumode | isolate | smac_learn
		 * | bit 26).
		 */
		ret = zx_spa_write(ZX2500B_WAN_TX_PORT, 1, 0x0000088f);
		if (ret)
			return ret;
		ret = zx_spa_write(ZX2500B_WAN_TX_PORT, 10, 0x01f4000c);
		if (ret)
			return ret;
		ret = zx_spa_write(ZX2500B_WAN_TX_PORT, 13, 0x00008008);
		if (ret)
			return ret;
		ret = zx_spa_write(ZX2500B_WAN_TX_PORT, 17, 0x0e014400);
		if (ret)
			return ret;
		ret = zx_spa_write(ZX2500B_WAN_TX_PORT, 18, 0x000001f1);
		if (ret)
			return ret;
		ret = zx_spa_write(ZX2500B_WAN_TX_PORT, 19, 0x148e0000);
		if (ret)
			return ret;

		/* WAN port MF extension entry (write + readback check) */
		{
			const u32 mf_wan[ZX_SMMU0_WORDS] = {
				0, 0x0e014400, 0x000001f1, 0x148e0000,
			};
			u32 rd[ZX_SMMU0_WORDS];
			u32 ind = (ZX2500B_MF_ERAM_BASE_BLOCK +
				   ZX2500B_WAN_TX_PORT) << 7;

			ret = zx_smmu0_write(ind, mf_wan, ZX_SMMU0_CMD_WRITE);
			if (ret)
				return ret;
			ret = zx_smmu0_read(ind, rd, ZX_SMMU0_CMD_READ);
			if (ret)
				return ret;
			if (ZX_ETH_DEBUG)
				printf("zx2500b-eth: wan egress: mf[%d] readback "
				       "%08x %08x %08x %08x\n",
				       ZX2500B_WAN_TX_PORT, rd[0], rd[1],
				       rd[2], rd[3]);
		}

		/*
		 * Packet-type runtime entries: the SPA uses them to tag
		 * CPU TX frames with the forwarding flow instead of the
		 * CPU exception flow.
		 */
		{
			static const u16 idx[4] = { 0, 1, 128, 129 };

			for (i = 0; i < 4; i++) {
				ret = zx_spa_write(ZX2500B_SPA_MEM_PKT_TYPE,
						   idx[i], 0x00f7c000);
				if (ret)
					return ret;
			}
		}

		/*
		 * Down-port config: the reference sets the 2.5G WAN PPU
		 * port in the NPPT 0x8000 field bits [11:6] (and clears
		 * the boot-state bit 27) when the WAN port comes up.
		 */
		writel((readl(ZX2500B_NPPT_BASE + 0x8000) &
			 ~(GENMASK(11, 6) | BIT(27))) |
		       (ZX2500B_WAN_TX_PORT << 6),
		       ZX2500B_NPPT_BASE + 0x8000);
	}

	/*
	 * WAN port activation: the PPU port-map words, the NPPT global
	 * activation words and the SOPC port state of the board
	 * reference's working state (both firmware paths).
	 */
#if ZX_ETH_DEBUG
	printf("zx2500b-eth: wan egress: activating port %d\n",
	       ZX2500B_WAN_TX_PORT);
#endif
	zx2500b_wan_port_activate();
#if ZX_ETH_DEBUG
	printf("zx2500b-eth: wan egress: activated, sopc attr commit\n");
#endif

	/*
	 * SOPC attribute commit - software-microcode path only.  The
	 * loaded PPU firmware owns the ready/commit handshake for this
	 * port.  The factory (ROM microcode) path has no such CPU
	 * commit: the ROM microcode latches the port state itself while
	 * it arms the WAN egress on the first TX frame, and a CPU commit
	 * write there (0x342c8, reset state 0) pre-empts that latch and
	 * the egress never arms.
	 */
	if (zx_idm_sw_mcode())
		zx2500b_sopc_attr_commit();
#if ZX_ETH_DEBUG
	printf("zx2500b-eth: wan egress: commit done\n");
#endif

#if ZX_ETH_DEBUG
	printf("zx2500b-eth: wan egress: port-0 bank 0x%08x 0x%08x "
	       "0x%08x 0x%08x\n",
	       readl(ZX2500B_XMAC0_PORT_BASE),
	       readl(ZX2500B_XMAC0_PORT_BASE + 0x008),
	       readl(ZX2500B_XMAC0_PORT_BASE + 0xb00),
	       readl(ZX2500B_XMAC0_PORT_BASE + 0xb4));
#endif

	/* pinctrl mux + NPPT egress-control words (after the bank) */
	zx2500b_wan_egress_gates();
#if ZX_ETH_DEBUG
	printf("zx2500b-eth: wan egress: sopc_port_en(0x192c0004)=0x%08x "
	       "nppt 0x8300=0x%08x 0x8304=0x%08x\n",
	       readl(ZX2500B_SOPC_PORT_EN),
	       readl(ZX2500B_NPPT_BASE + 0x8300),
	       readl(ZX2500B_NPPT_BASE + 0x8304));
#endif

	return 0;
}

/*
 * Read back the key WAN-egress state so the loopback test can show the
 * actual NPPT configuration on the board.
 */
static void zx2500b_egress_readback(void)
{
	phys_addr_t base = ZX2500B_NPPT_BASE;
	u32 v, i;

	if (!ZX_ETH_DEBUG)
		return;

	printf("zx2500b-eth: egress: sopc_send(0x342c0)=0x%08x "
	       "sopc_duplex(0x343f0)=0x%08x\n",
	       readl(base + 0x342c0), readl(base + 0x343f0));
	printf("zx2500b-eth: egress: 0x8000=0x%08x 0x10=0x%08x "
	       "port_en(0x192c0004)=0x%08x sipc_cfg(0x4000)=0x%08x\n",
	       readl(base + 0x8000), readl(base + 0x10),
	       readl(0x192c0004UL), readl(base + 0x4000));
	printf("zx2500b-eth: egress: xmac0-port(0x15900000)=0x%08x "
	       "0x08=0x%08x 0xe0=0x%08x\n",
	       readl(ZX2500B_XMAC0_PORT_BASE),
	       readl(ZX2500B_XMAC0_PORT_BASE + 0x008),
	       readl(ZX2500B_XMAC0_PORT_BASE + 0x0e0));
	printf("zx2500b-eth: egress: port-map(0x340a8)=0x%08x "
	       "(0x34138)=0x%08x nppt 0x8=0x%08x 0x88=0x%08x "
	       "0xc4=0x%08x send-en(0x342b0)=0x%08x\n",
	       readl(base + 0x340a8), readl(base + 0x34138),
	       readl(base + 0x0008), readl(base + 0x0088),
	       readl(base + 0x00c4), readl(base + 0x342b0));
	printf("zx2500b-eth: egress: sopc attr ready(0x342ac)=0x%08x "
	       "commit(0x342c8)=0x%08x usxgmii(0x19000024)=0x%08x\n",
	       readl(ZX2500B_SOPC_ATTR_READY),
	       readl(ZX2500B_SOPC_ATTR_COMMIT),
	       readl(base + 0x24));
	for (i = 0; i < 20; i++) {
		if (zx_spa_read(ZX2500B_WAN_TX_PORT, i, &v))
			break;
		if (v)
			printf("zx2500b-eth: egress: spa[%d][%u]=0x%08x\n",
			       ZX2500B_WAN_TX_PORT, i, v);
	}
}

/* XMAC0 frame counters (mainline offsets from the XMAC0 base) */
#define ZX2500B_XMAC_STAT_TX_FRAMES	0x2070
#define ZX2500B_XMAC_STAT_RX_FRAMES	0x2400

/*
 * Read the XMAC0 TX / RX frame counters and the key IDM pipeline
 * counters, so the loopback test can show where a frame is lost.
 */
static void zx2500b_idm_diag(const char *tag)
{
	phys_addr_t x = ZX2500B_XMAC0_BASE;
	phys_addr_t idm = ZX_IDM_BASE;
	phys_addr_t sd = ZX2500B_UNI_SERDES_BASE;

	printf("zx2500b-eth: diag[%s]: xmac0 tx=%u rx=%u | "
	       "cpu_tx_to_sipc=%u desc(err=%u ok=%u) axi_rd(req=%u ack=%u)\n",
	       tag,
	       readl(x + ZX2500B_XMAC_STAT_TX_FRAMES),
	       readl(x + ZX2500B_XMAC_STAT_RX_FRAMES),
	       readl(idm + 0x194),
	       (readl(idm + 0x1d8) >> 16) & 0xffff,
	       readl(idm + 0x1d8) & 0xffff,
	       (readl(idm + 0x198) >> 16) & 0xffff,
	       readl(idm + 0x198) & 0xffff);
	printf("zx2500b-eth: diag[%s]: serdes 0xcc=0x%08x 0xe4=0x%08x "
	       "(pll=%d cdr=%d alos=%d)\n",
	       tag,
	       readl(sd + ZX2500B_SD_PLL_STS), readl(sd + ZX2500B_SD_CDR_STS),
	       (readl(sd + ZX2500B_SD_PLL_STS) & 0x7) ==
	       ZX2500B_SD_PLL_LOCK,
	       !!(readl(sd + ZX2500B_SD_CDR_STS) & ZX2500B_SD_CDR_LOCK),
	       !!(readl(sd + ZX2500B_SD_CDR_STS) & ZX2500B_SD_ALOS));

	/* scan the DW XGMAC MMC RX block for any nonzero MIB counters
	 * (frames / octets / error / length / runt) - distinguishes a
	 * frame that reached the MAC but was dropped from one that never
	 * arrived
	 */
	{
		phys_addr_t mm = ZX2500B_XMAC0_BASE;
		unsigned int off, v;
		int any = 0;

		printf("zx2500b-eth: diag[%s]: mmc rx nonzero:", tag);
		for (off = 0x2400; off <= 0x2710; off += 4) {
			v = readl(mm + off);
			if (v) {
				printf(" +%04x=%u", off, v);
				any = 1;
			}
		}
		if (!any)
			printf(" (all zero)");
		printf("\n");
	}
}

/*
 * Prepare the WAN egress for a frame burst: latch the PPU firmware
 * mode, raise the IDM CCI gate, run the global / traffic-manager /
 * WAN-egress init unless the ROM microcode has already armed the
 * egress, then re-assert the SOPC send-enable / attribute-commit
 * writes.  Shared by the TX self-test command and the WAN eth driver's
 * start() so both leave the port in the same armed state.
 */
static int zx2500b_wan_egress_prepare(u32 port)
{
	struct zx_idm_session *session = &zx2500b_session;
	const char *m;
	int ret;

	/* latch the PPU firmware mode (gates the global init) */
	m = env_get("zx_mcode");
	zx_idm_set_sw_mcode(m && simple_strtol(m, NULL, 10) != 0);

	/* the IDM CCI gate, before the PPU bring-up */
	zx_tm_cci_enable();

	/*
	 * Armed-state guard: once the ROM microcode has armed the WAN
	 * egress (the first TX burst latches 0x190000c4 bit6+bit10 =
	 * 0x440 and programs the port map), re-running the global /
	 * traffic-manager / WAN-egress init below DESTROYS that arming
	 * (board-observed: 0x440 -> 0x2444, the xmac0 tx counter stops
	 * incrementing, no frames on the wire).  When the egress is
	 * already armed, skip the whole init block and go straight to
	 * the SOPC re-arm -- the IDM rings from the first burst are
	 * still live, and the SOPC send-enable / attr-commit writes
	 * below are idempotent (the armed state holds both at 1).
	 */
	if ((readl(ZX2500B_NPPT_BASE + 0xc4) & 0x440) == 0x440) {
		printf("zx2500b-eth: tx: egress already armed "
		       "(0xc4=0x%08x), skipping init re-run\n",
		       readl(ZX2500B_NPPT_BASE + 0xc4));
		goto armed;
	}

	/* global NPPT engine bring-up (idempotent; done at up time) */
	ret = zx_nppt_global_init(zx2500b_cpu_mac);
	if (ret) {
		printf("zx2500b-eth: tx: NPPT init failed: %d\n", ret);
		return ret;
	}

	/*
	 * One-shot traffic-manager (egress-side) global config, after the
	 * PPU firmware load: the firmware rewrites the RAM-based QMG / RED
	 * structures when it loads, so a write before the load would be
	 * overwritten.  In the software-microcode mode the reference
	 * driver's prepare runs; in ROM mode the factory egress bring-up
	 * (QMG / RED queue RAM / TM start) runs instead -- the reference
	 * does it at boot for the ROM-resident microcode, so skipping it
	 * here leaves the egress scheduler unconfigured.  The route-engine
	 * release still runs in the global tail.
	 */
	if (zx_idm_sw_mcode()) {
		zx_tm_init();

		/* route-engine release + VLAN table, after the global init */
		zx_tm_post();
		zx_tm_readback();
	} else {
		zx_tm_rom_prepare();
#if ZX_ETH_DEBUG
		printf("zx2500b-eth: tm rom: qmg wm=0x%08x "
		       "ssch=0x%08x red_cfg=0x%08x 0x19020050=0x%08x\n",
		       readl(ZX2500B_NPPT_BASE + 0x24014),
		       readl(ZX2500B_NPPT_BASE + 0x2c000),
		       readl(ZX2500B_NPPT_BASE + 0x20004),
		       readl(ZX2500B_NPPT_BASE + 0x20050));
#endif
	}

	/* global tail steps + IDM data path for this session */
	session->tx_port = port;
	ret = zx_nppt_global_tail(zx2500b_cpu_mac, session);
	if (ret) {
		printf("zx2500b-eth: tx: global tail failed: %d\n", ret);
		return ret;
	}

	/*
	 * Same SIPC mode ordering as the bring-up: the WAN egress config
	 * below must run under configuration mode (2), with run mode (3)
	 * raised only after it is complete - a mode-3 re-run of the WAN
	 * config can drop the ROM-microcode egress arming.
	 */
	if (!zx_idm_sw_mcode())
		writel(2, ZX2500B_NPPT_SIPC_CFG);

	/* NPPT egress routing for the WAN port (SPA / proto / activation) */
	ret = zx2500b_wan_egress_init();
	if (ret) {
		printf("zx2500b-eth: tx: WAN egress init failed: %d\n", ret);
		return ret;
	}
	if (!zx_idm_sw_mcode())
		writel(3, ZX2500B_NPPT_SIPC_CFG);
	zx2500b_egress_readback();

armed:
	/*
	 * Re-arm the WAN SOPC send-enable (0x190342c0 = 1) and the
	 * attribute commit (0x190342c8 = 1) immediately before the
	 * frames: the egress init / global-tail re-run above can clear
	 * them (the commit was observed dropping 1 -> 0 during TX), and
	 * the vendor armed state holds both at 1 (CPU-write-held, see
	 * the register-ownership analysis).  Writing them here -- after
	 * every init write and before the first doorbell -- is the last
	 * chance to leave the egress armed for the frame burst.
	 */
	writel(1, ZX2500B_XMAC0_SOPC_SEND);
	writel(1, ZX2500B_SOPC_ATTR_COMMIT);

	return 0;
}

/*
 * Run the 2.5G PCS loopback data-path self-test: bring the port up, set
 * the serdes TX->RX PCS loopback, then send a frame out the 2.5G egress
 * port and poll for it to be looped back.  This exercises the full
 * IDM-TX -> XMAC0 -> serdes -> (PCS loopback) -> serdes -> XMAC0 ->
 * IDM-RX path locally, without a cable or a peer.
 */
static int do_zx2500b_tx(int port, int loop_mode, int count)
{
	struct zx_idm_session *session = &zx2500b_session;
	u8 frame[64];
	u8 *rx = NULL;
	int len, i;
	int ret;

	/*
	 * TX data path for an already-brought-up 2.5G port: the WAN
	 * egress prepare (session tail + egress routing + armed-guard)
	 * runs first, then the loopback latch and the frame burst with
	 * RX polling.  The global NPPT engine init runs in
	 * zx2500b_bring_up() with the XMAC0 still in reset (the
	 * reference boot order); the re-run in the prepare is a no-op.
	 * It does not touch the serdes / XPCS / XMAC0 / external-PHY
	 * bring-up, so the data path can be re-tested without resetting
	 * the PHY (which would drop the 2500BASE-X serdes mode).
	 */

	ret = zx2500b_wan_egress_prepare(port);
	if (ret)
		return ret;

	/*
	 * Set the PCS loopback (mode 0: TX->RX inside the serdes) only
	 * after the PPU / IDM / egress initialisation, so nothing that
	 * reconfigures the XPCS / serdes runs after the loopback is
	 * latched.  Give the PMA a short settle before the first frame.
	 */
	zx2500b_set_loopback(loop_mode);
	udelay(100000);
	zx2500b_idm_diag("post-loopback");

	/*
	 * Build a 64-byte test frame carrying a valid IPv4 echo request
	 * (ping) to the host (192.168.1.13).  The L2 destination stays
	 * broadcast so the switch engine floods it out of every port of
	 * the VLAN (no MAC-table entry needed), and a host-side capture
	 * can see it on the wire (a malformed IP payload is dropped by
	 * the router before it reaches the host segment).
	 */
	memset(frame, 0xff, 6);			/* dst MAC = broadcast */
	memcpy(frame + 6, zx2500b_cpu_mac, 6);	/* src MAC */
	frame[12] = 0x08;
	frame[13] = 0x00;			/* EtherType IPv4 */
	{
		u32 sum;
		int k;

		frame[14] = 0x45;		/* version 4, IHL 5 */
		frame[15] = 0x00;		/* DSCP / ECN */
		frame[16] = 0x00;
		frame[17] = sizeof(frame) - 14;	/* total length */
		frame[18] = 0x00; frame[19] = 0x00;	/* id */
		frame[20] = 0x40; frame[21] = 0x00;	/* DF */
		frame[22] = 64;			/* TTL */
		frame[23] = 1;			/* protocol = ICMP */
		frame[24] = 0x00; frame[25] = 0x00;	/* checksum */
		frame[26] = 192; frame[27] = 168;
		frame[28] = 1; frame[29] = 25;	/* src 192.168.1.25 */
		frame[30] = 192; frame[31] = 168;
		frame[32] = 1; frame[33] = 13;	/* dst 192.168.1.13 */

		frame[34] = 8; frame[35] = 0;	/* ICMP echo request */
		frame[36] = 0x00; frame[37] = 0x00;	/* checksum */
		frame[38] = 0x00; frame[39] = 0x11;	/* id */
		frame[40] = 0x00; frame[41] = 0x01;	/* seq */
		for (i = 42; i < (int)sizeof(frame); i++)
			frame[i] = (u8)(i - 42);

		sum = 0;
		for (k = 14; k < 34; k += 2)
			sum += (frame[k] << 8) | frame[k + 1];
		while (sum >> 16)
			sum = (sum & 0xffff) + (sum >> 16);
		frame[24] = (sum >> 8) & 0xff;
		frame[25] = sum & 0xff;

		sum = 0;
		for (k = 34; k < (int)sizeof(frame); k += 2)
			sum += (frame[k] << 8) | frame[k + 1];
		while (sum >> 16)
			sum = (sum & 0xffff) + (sum >> 16);
		frame[36] = (sum >> 8) & 0xff;
		frame[37] = sum & 0xff;
	}

	/*
	 * The 2.5GBASE-X CDR can drop out during bring-up (PHY AN
	 * activity, XMAC0 start) and re-locks within a few seconds.
	 * Frames sent while the CDR is unlocked never reach the wire,
	 * so wait for a locked window before transmitting.
	 */
	{
		unsigned long wait_start = get_timer(0);
		u32 cdv;

		do {
			cdv = readl(ZX2500B_UNI_SERDES_BASE +
				    ZX2500B_SD_CDR_STS);
			if (cdv & ZX2500B_SD_CDR_LOCK)
				break;
			if (get_timer(wait_start) >= 20 * 1000)
				break;
			mdelay(100);
		} while (1);
		printf("zx2500b-eth: tx: cdr wait: 0x161000e4=0x%08x "
		       "(locked after %lu ms)\n", cdv,
		       (unsigned long)get_timer(wait_start));
	}

	if (ZX_ETH_DEBUG)
		printf("zx2500b-eth: tx: sending %d x %u-byte frames out "
		       "port %d (mcode=%d)\n",
		       count, (unsigned)sizeof(frame), port,
		       zx_idm_sw_mcode());

	zx2500b_idm_diag("pre-TX");

	for (i = 0; i < count; i++) {
		ret = zx_idm_tx_frame(session, frame, (int)sizeof(frame));
		if (ret < 0) {
			printf("zx2500b-eth: tx: TX frame %d failed: %d\n",
			       i, ret);
			break;
		}
		mdelay(20);
	}

	udelay(50000);
	zx2500b_idm_diag("post-TX");

	/*
	 * Re-ramp kick: re-assert the XMAC0 RX/TX control words to push
	 * frames that are stuck at the SIPC -> XMAC0 egress handoff.
	 * This is the second half of the vendor ROM-TX recipe (the
	 * brk-hook Phase-A test egressed 8 frames with enqueue + this
	 * kick).  Order matters: RX_CTRL (0x10) first, then TX_CTRL
	 * (0x00); the values restore the post-init control words in
	 * case the egress init / microcode cleared them meanwhile.
	 */
	writel(0x3e8000c7, ZX2500B_XMAC0_BASE + ZX2500B_XMAC_RX_CTRL);
	writel(0xc0010001, ZX2500B_XMAC0_BASE + ZX2500B_XMAC_TX_CTRL);
	udelay(100000);
	zx2500b_idm_diag("post-kick");

	/*
	 * Poll for the looped-back frame.  Only a frame carrying our own
	 * source MAC counts: the WAN port also receives the router's
	 * 1 Hz discovery broadcast (72 B, dst 01:00:5e:02:02:02), which
	 * would otherwise be mistaken for a loopback.  Keep polling for
	 * a few seconds so a slow loop path still has time to deliver.
	 */
	{
		unsigned long start = get_timer(0);
		int others = 0;

		while (get_timer(start) < 6000) {
			len = zx_idm_rx_frame(session, &rx);
			if (len <= 0)
				continue;
			if (len >= 14 && !memcmp(rx + 6, zx2500b_cpu_mac, 6))
				break;
			if (others < 3) {
				printf("zx2500b-eth: tx: rx other len=%d:", len);
				for (i = 0; i < 14 && i < len; i++)
					printf(" %02x", rx[i]);
				printf("\n");
			}
			others++;
			zx_idm_frame_free(session);
			rx = NULL;
			len = 0;
		}
	}

	if (len > 0) {
		printf("zx2500b-eth: tx: RX loopback frame len=%d\n", len);
		printf("zx2500b-eth: tx: rx[0..13]=");
		for (i = 0; i < 14 && i < len; i++)
			printf("%02x ", rx[i]);
		printf("\n");
		printf("zx2500b-eth: tx: PASS (frame looped back)\n");
		zx_idm_frame_free(session);
		return 0;
	}

	printf("zx2500b-eth: tx: no frame looped back (FAIL)\n");
	return 1;
}

static int do_zx2500b_test(int port, int loop_mode, int count)
{
	int ret;

	/* bring up the 2.5G port (serdes + XPCS + XMAC0 + external PHY) */
	ret = zx2500b_bring_up(false);
	if (ret) {
		printf("zx2500b-eth: test: 2.5G bring-up failed: %d\n", ret);
		return ret;
	}

	return do_zx2500b_tx(port, loop_mode, count);
}

/*
 * Page-table dump (debug): read the current-EL translation registers
 * (TTBR0/TCR/SCTLR) and walk the stage-1 page tables for a virtual
 * address, printing every level.  After the EL3-MMU fix this is used
 * to verify that U-Boot's own tables (built from mem_map) are
 * installed and walk correctly.
 */
static void zx2500b_pt_dump(u64 vaddr)
{
	DECLARE_GLOBAL_DATA_PTR;
	u64 el, ttbr0_1, tcr0_1, sctlr_1, ttbr0_3, tcr0_3, sctlr_3;
	u64 ttbr, tcr, table;
	int t0sz, va_bits, start_level;
	u64 idx, pte;
	int level;

	asm volatile("mrs %0, currentel" : "=r"(el));
	asm volatile("mrs %0, ttbr0_el1" : "=r"(ttbr0_1));
	asm volatile("mrs %0, tcr_el1" : "=r"(tcr0_1));
	asm volatile("mrs %0, sctlr_el1" : "=r"(sctlr_1));
	ttbr0_3 = tcr0_3 = sctlr_3 = 0;
	if ((el >> 2) == 3) {
		asm volatile("mrs %0, ttbr0_el3" : "=r"(ttbr0_3));
		asm volatile("mrs %0, tcr_el3" : "=r"(tcr0_3));
		asm volatile("mrs %0, sctlr_el3" : "=r"(sctlr_3));
	}

	printf("zx2500b-eth: pt: EL=%llu va=0x%llx\n",
	       (unsigned long long)(el >> 2), (unsigned long long)vaddr);
	printf("zx2500b-eth: pt: TTBR0_EL1=0x%llx TCR_EL1=0x%llx SCTLR_EL1.M=%llu\n",
	       (unsigned long long)ttbr0_1, (unsigned long long)tcr0_1,
	       (unsigned long long)(sctlr_1 & 1));
	printf("zx2500b-eth: pt: TTBR0_EL3=0x%llx TCR_EL3=0x%llx SCTLR_EL3.M=%llu\n",
	       (unsigned long long)ttbr0_3, (unsigned long long)tcr0_3,
	       (unsigned long long)(sctlr_3 & 1));
	printf("zx2500b-eth: pt: gd tlb_addr=0x%llx size=0x%llx fill=0x%llx "
	       "emerg=0x%llx\n",
	       (unsigned long long)(uintptr_t)gd->arch.tlb_addr,
	       (unsigned long long)(uintptr_t)gd->arch.tlb_size,
	       (unsigned long long)(uintptr_t)gd->arch.tlb_fillptr,
	       (unsigned long long)(uintptr_t)gd->arch.tlb_emerg);

	/* Walk the tables of the EL whose MMU is active */
	if ((el >> 2) == 3) {
		ttbr = ttbr0_3;
		tcr = tcr0_3;
	} else {
		ttbr = ttbr0_1;
		tcr = tcr0_1;
	}
	table = ttbr & 0x0000fffffffff000ULL;
	t0sz = (int)(tcr & 0xff);
	va_bits = 64 - t0sz;
	if (va_bits > 40)
		start_level = 0;
	else
		start_level = 1; /* 33..39 and 32-bit VAs both start at 1 GiB slots */

	printf("zx2500b-eth: pt: walk base=0x%llx T0SZ=%d va_bits=%d "
	       "start_level=%d\n",
	       (unsigned long long)table, t0sz, va_bits, start_level);

	for (level = start_level; level < 4; level++) {
		u64 *slot;

		idx = (vaddr >> (12 + 9 * (3 - level))) & 0x1ff;
		slot = (u64 *)table + idx;
		pte = *slot;
		printf("zx2500b-eth: pt: L%d[0x%03x] = 0x%llx%s\n",
		       level, (unsigned)idx, (unsigned long long)pte,
		       (pte & 3) == 3 ? " (table)" :
		       (pte & 3) == 1 ? " (block)" : " (INVALID)");
		if ((pte & 3) != 3)
			break;
		table = pte & 0x0000fffffffff000ULL;
	}
}

/* --------------------------------------------------------------------- */
/* U-Boot command                                                      */
/* --------------------------------------------------------------------- */

static int do_zx2500b(struct cmd_tbl *cmdtp, int flag, int argc,
		      char *const argv[])
{
	const char *sub = argv[1];
	int ret;

	if (!strcmp(sub, "up")) {
		bool loop = (argc > 2) && simple_strtol(argv[2], NULL, 10) != 0;

		ret = zx2500b_bring_up(loop);
		if (ret)
			return ret;
		zx2500b_status();
		zx2500b_mdio_probe_phy();
		zx2500b_mdio_c45_probe();
		return 0;
	}

	if (!strcmp(sub, "loop")) {
		int mode = simple_strtol(argv[2], NULL, 10);

		if (!zx2500b_up) {
			printf("zx2500b-eth: run 'zx2500b up' first\n");
			return 1;
		}
		zx2500b_set_loopback(mode);
		return 0;
	}

	if (!strcmp(sub, "status")) {
		zx2500b_status();
		return 0;
	}

	if (!strcmp(sub, "pt")) {
		zx2500b_pt_dump((argc > 2) ? simple_strtoull(argv[2], NULL, 16)
					    : 0x1a000000UL);
		return 0;
	}

	if (!strcmp(sub, "mdio")) {
		zx2500b_mdio_probe_phy();
		return 0;
	}

	if (!strcmp(sub, "c45")) {
		zx2500b_mdio_c45_probe();
		return 0;
	}

	if (!strcmp(sub, "phy")) {
		/*
		 * phy | phy lb <0|1>: read the RTL8221B diagnostic
		 * registers (clause-22 BMCR/BMSR, the PMA/PMD and PCS
		 * status MMDs), or set / clear the PMA local loopback
		 * (MMD 1 reg 0 bit 0).  The PMA loopback feeds the PHY's
		 * own wire-side transmit back to its wire-side receive,
		 * so a frame sent out by the board comes back to the
		 * board's RX when the whole board TX path is alive.
		 */
		int bus = ZX2500B_8221B_MDIO_BUS;
		int phy = ZX2500B_8221B_PHY;

		/* MDIO1 clock (idempotent with the bring-up) */
		writel(ZX2500B_MDIO_CLK_VAL, ZX2500B_LSP1_MDIO1_CLK);

		if (argc > 2 && !strcmp(argv[2], "lb")) {
			int on = simple_strtol(argv[3], NULL, 16);
			int v = zx2500b_mdio_c45_read(bus, phy,
						       ZX2500B_MMD_PMA, 0);

			if (v < 0) {
				printf("zx2500b-eth: phy: read MMD1 reg0 "
				       "failed: %d\n", v);
				return 1;
			}
			v = on ? (v | 1) : (v & ~1);
			if (zx2500b_mdio_c45_write(bus, phy,
						    ZX2500B_MMD_PMA, 0,
						    v) < 0) {
				printf("zx2500b-eth: phy: write MMD1 reg0 "
				       "failed\n");
				return 1;
			}
			printf("zx2500b-eth: phy: PMA local loopback %s "
			       "(MMD1 reg0=0x%04x)\n",
			       on ? "on" : "off", (unsigned)v);
			return 0;
		}

		if (argc > 2 && !strcmp(argv[2], "clb")) {
			/*
			 * clb <0|1>: enable / disable the PCS loopback
			 * (MMD 3 reg 0 bit 14).  The PCS loopback feeds
			 * the PHY's own MAC-to-PMA data back to the
			 * MAC-side receive, so a frame sent out by the
			 * board comes back to the board's RX when the
			 * board TX path and the PHY's 2.5GBASE-X
			 * receive side are alive.  It does not involve
			 * the wire-side PMA.
			 */
			int on = simple_strtol(argv[3], NULL, 16);
			int v = zx2500b_mdio_c45_read(bus, phy,
						       ZX2500B_MMD_PCS, 0);

			if (v < 0) {
				printf("zx2500b-eth: phy: read MMD3 reg0 "
				       "failed: %d\n", v);
				return 1;
			}
			v = on ? (v | 0x4000) : (v & ~0x4000);
			if (zx2500b_mdio_c45_write(bus, phy,
						    ZX2500B_MMD_PCS, 0,
						    v) < 0) {
				printf("zx2500b-eth: phy: write MMD3 reg0 "
				       "failed\n");
				return 1;
			}
			printf("zx2500b-eth: phy: PCS loopback %s "
			       "(MMD3 reg0=0x%04x)\n",
			       on ? "on" : "off", (unsigned)v);
			return 0;
		}

		if (argc > 3 && !strcmp(argv[2], "rd")) {
			int mmd = simple_strtol(argv[3], NULL, 16);
			int reg = simple_strtol(argv[4], NULL, 16);
			int v = zx2500b_mdio_c45_read(bus, phy, mmd, reg);

			printf("zx2500b-eth: phy: MMD%d reg 0x%x = 0x%04x\n",
			       mmd, reg, v < 0 ? 0xffff : (unsigned)v);
			return 0;
		}

		if (argc > 4 && !strcmp(argv[2], "wr")) {
			int mmd = simple_strtol(argv[3], NULL, 16);
			int reg = simple_strtol(argv[4], NULL, 16);
			int val = simple_strtol(argv[5], NULL, 16);
			int v;

			if (zx2500b_mdio_c45_write(bus, phy, mmd, reg,
						    val) < 0) {
				printf("zx2500b-eth: phy: write MMD%d reg "
				       "0x%x failed\n", mmd, reg);
				return 1;
			}
			v = zx2500b_mdio_c45_read(bus, phy, mmd, reg);
			printf("zx2500b-eth: phy: MMD%d reg 0x%x := "
			       "0x%04x (readback 0x%04x)\n",
			       mmd, reg, (unsigned)val,
			       v < 0 ? 0xffff : (unsigned)v);
			return 0;
		}

		{
			int v;

			printf("zx2500b-eth: phy: RTL8221B on mdio%d phy "
			       "0x%x\n", bus, phy);

			v = zx2500b_mdio_c22_read(bus, phy, 1);
			printf("  c22 reg1           = 0x%04x (not a BMCR on "
			       "this C45 PHY - vendor use)\n",
			       v < 0 ? 0xffff : (unsigned)v);
			v = zx2500b_mdio_c22_read(bus, phy, 2);
			printf("  c22 reg2 (BMSR)  = 0x%04x (speed 2.5G=%s, "
			       "an-done=%s, link=%s)\n",
			       v < 0 ? 0xffff : (unsigned)v,
			       v >= 0 && (v & 0x07f0) == 0x0600 ? "yes" :
			       "no",
			       v >= 0 && (v & 0x20) ? "yes" : "no",
			       v >= 0 && (v & 0x2000) ? "up" : "down");

			v = zx2500b_mdio_c45_read(bus, phy,
						   ZX2500B_MMD_PMA, 0);
			printf("  pma mmd1.reg0    = 0x%04x (local-lb=%s, "
			       "speed 2.5G=%s)\n",
			       v < 0 ? 0xffff : (unsigned)v,
			       v >= 0 && (v & 1) ? "on" : "off",
			       v >= 0 && (v & 0x3c) == 0x18 ? "yes" :
			       "no");
			v = zx2500b_mdio_c45_read(bus, phy,
						   ZX2500B_MMD_PMA, 1);
			printf("  pma mmd1.reg1    = 0x%04x (RX link=%s)\n",
			       v < 0 ? 0xffff : (unsigned)v,
			       v >= 0 && (v & 0x4) ? "UP" : "down");

			v = zx2500b_mdio_c45_read(bus, phy,
						   ZX2500B_MMD_PCS, 0);
			printf("  pcs mmd3.reg0    = 0x%04x\n",
			       v < 0 ? 0xffff : (unsigned)v);
			v = zx2500b_mdio_c45_read(bus, phy,
						   ZX2500B_MMD_PCS, 1);
			printf("  pcs mmd3.reg1    = 0x%04x (RX link=%s, "
			       "fault=%s)\n",
			       v < 0 ? 0xffff : (unsigned)v,
			       v >= 0 && (v & 0x4) ? "UP" : "down",
			       v >= 0 && (v & 0x100) ? "yes" : "no");
			v = zx2500b_mdio_c45_read(bus, phy,
						   ZX2500B_MMD_PCS, 4);
			printf("  pcs mmd3.reg4    = 0x%04x (2.5G capable=%s)\n",
			       v < 0 ? 0xffff : (unsigned)v,
			       v >= 0 && (v & 0x40) ? "yes" : "no");
		}
		return 0;
	}

	if (!strcmp(sub, "tx")) {
		int port = (argc > 2) ? simple_strtol(argv[2], NULL, 10)
				      : ZX2500B_WAN_TX_PORT;
		int mode = (argc > 3) ? simple_strtol(argv[3], NULL, 10)
				      : 9;
		int count = (argc > 4) ? simple_strtol(argv[4], NULL, 10)
				       : 1;

		if (count < 1)
			count = 1;
		if (count > 1000)
			count = 1000;

		if (!zx2500b_up) {
			printf("zx2500b-eth: run 'zx2500b up' first\n");
			return 1;
		}
		/* default mode 9 = no loopback (wire mode) */
		return do_zx2500b_tx(port, mode, count);
	}

	if (!strcmp(sub, "test")) {
		int port = (argc > 2) ? simple_strtol(argv[2], NULL, 10)
				      : ZX2500B_WAN_TX_PORT;
		int mode = (argc > 3) ? simple_strtol(argv[3], NULL, 10)
				      : 0;
		int count = (argc > 4) ? simple_strtol(argv[4], NULL, 10)
				       : 1;

		if (count < 1)
			count = 1;
		if (count > 1000)
			count = 1000;

		return do_zx2500b_test(port, mode, count);
	}

	if (!strcmp(sub, "reset")) {
		zx2500b_up = false;
		printf("zx2500b-eth: state reset (next up/test re-brings-up)\n");
		return 0;
	}

	if (!strcmp(sub, "cdr")) {
		/*
		 * Wait for the uni-serdes CDR lock (bit 1 of 0x161000e4)
		 * so a wire test can be run inside a locked window.
		 */
		unsigned int timeout = (argc > 2) ?
			(unsigned)simple_strtol(argv[2], NULL, 10) : 30;
		unsigned int start = get_timer(0);
		u32 v;
		bool locked = false;

		for (;;) {
			v = readl(ZX2500B_UNI_SERDES_BASE +
				  ZX2500B_SD_CDR_STS);
			if (v & ZX2500B_SD_CDR_LOCK) {
				locked = true;
				break;
			}
			if (get_timer(start) >= timeout * 1000)
				break;
			mdelay(100);
		}
		printf("zx2500b-eth: cdr: %s (0x161000e4=0x%08x "
		       "after %lu ms)\n",
		       locked ? "locked" : "not locked", v,
		       (unsigned long)get_timer(start));
		return locked ? 0 : 1;
	}

	if (!strcmp(sub, "rstscan")) {
		zx2500b_gpio_rstscan();
		return 0;
	}

	if (!strcmp(sub, "pwron")) {
		/*
		 * pwron [bank line] [settle_ms]: run the vendor power-on
		 * pulse (high 10 ms / low 10 ms / high 10 ms) on the
		 * 2.5G PHY reset line (default from the board-info node,
		 * fallback bank 2 line 8), wait, then check for the PHY
		 * on MDIO1.
		 */
		int def_bank, def_line;
		int bank, line;
		int settle;

		zx2500b_phy_reset_bank_line(&def_bank, &def_line);
		bank = (argc > 2) ? simple_strtol(argv[2], NULL, 16)
				  : def_bank;
		line = (argc > 3) ? simple_strtol(argv[3], NULL, 16)
				  : def_line;
		settle = (argc > 4) ? simple_strtol(argv[4], NULL, 10)
				    : 200;

		if (bank < 0 || bank >= ZX2500B_GPIO_BANKS ||
		    line < 0 || line >= ZX2500B_GPIO_LINES) {
			printf("zx2500b-eth: bad bank/line (bank 0-%d, "
			       "line 0-%d)\n", ZX2500B_GPIO_BANKS - 1,
			       ZX2500B_GPIO_LINES - 1);
			return 1;
		}

		printf("zx2500b-eth: pwron: pulse on bank %d line %d, "
		       "settle %d ms\n", bank, line, settle);
		zx2500b_gpio_dir_output(bank, line);
		zx2500b_gpio_set(bank, line, true);
		mdelay(10);
		zx2500b_gpio_set(bank, line, false);
		mdelay(10);
		zx2500b_gpio_set(bank, line, true);
		mdelay(10);
		mdelay(settle);
		return zx2500b_8221b_check("pwron") ? 0 : 1;
	}

	if (!strcmp(sub, "rst")) {
		/*
		 * rst <bank> <line> <action>: 0 = vendor-style pulse
		 * (set, 10 ms, clear), 1 = hold high, 2 = hold low,
		 * 3 = no action.  The RTL8221B presence is checked on
		 * MDIO1 after the action.
		 */
		int bank = simple_strtol(argv[2], NULL, 16);
		int line = simple_strtol(argv[3], NULL, 16);
		int action = simple_strtol(argv[4], NULL, 16);

		if (bank < 0 || bank >= ZX2500B_GPIO_BANKS ||
		    line < 0 || line >= ZX2500B_GPIO_LINES) {
			printf("zx2500b-eth: bad bank/line (bank 0-%d, "
			       "line 0-%d)\n", ZX2500B_GPIO_BANKS - 1,
			       ZX2500B_GPIO_LINES - 1);
			return 1;
		}
		if (action != 3)
			zx2500b_gpio_dir_output(bank, line);
		if (action == 0) {
			zx2500b_gpio_set(bank, line, true);
			mdelay(10);
			zx2500b_gpio_set(bank, line, false);
		} else if (action == 1) {
			zx2500b_gpio_set(bank, line, true);
		} else if (action == 2) {
			zx2500b_gpio_set(bank, line, false);
		}
		zx2500b_8221b_check("rst");
		return 0;
	}

	printf("usage:\n");
	printf("zx2500b up [loopback] - bring up the 2.5G WAN port\n");
	printf("zx2500b loop <0-9>    - set loopback mode (0=TX2RX PCS, 9=off)\n");
	printf("zx2500b test [port] [mode] [count] - data-path test "
	       "(port default %d, mode default 0, count default 1)\n",
	       ZX2500B_WAN_TX_PORT);
	printf("zx2500b reset         - clear the up-state (force re-bring-up)\n");
	printf("zx2500b cdr [timeout] - wait for the serdes CDR lock\n");
	printf("zx2500b status        - show serdes/XMAC status\n");
	printf("zx2500b mdio          - probe MDIO0/1 for the 2.5G PHY\n");
	printf("zx2500b c45           - clause-45 probe of the RTL8221B (addr 5)\n");
	printf("zx2500b phy           - RTL8221B diagnostic registers "
	       "(PMA/PCS link status)\n");
	printf("zx2500b phy lb <0|1>  - set/clear the 8221B PMA local "
	       "loopback (MMD1 reg0 bit0)\n");
	printf("zx2500b phy clb <0|1> - set/clear the 8221B PCS "
	       "loopback (MMD3 reg0 bit14)\n");
	printf("zx2500b phy rd <mmd> <reg> - raw clause-45 read\n");
	printf("zx2500b phy wr <mmd> <reg> <val> - raw clause-45 write\n");
	printf("zx2500b pt [va]       - dump page-table entries for va\n");
	printf("zx2500b pwron [bank line] [settle_ms] - 2.5G PHY power-on "
	       "pulse + check\n");
	printf("zx2500b rstscan       - scan GPIO lines for the PHY "
	       "power/reset line\n");
	printf("zx2500b rst <bank> <line> <0|1|2|3> - pulse/hold a GPIO "
	       "line, then check the PHY\n");
	return 1;
}

U_BOOT_CMD(zx2500b, 7, 1, do_zx2500b,
	   "ZX279133 2.5G WAN port (XMAC0) control",
	   "up [loopback] | loop <0|9> | test [port] [mode] [count] | "
	   "tx [port] [mode] [count] | "
	   "reset | status | mdio | c45 | phy [lb <0|1>] | pt [va] | "
	   "pwron [bank line] | rstscan | rst <bank> <line> <action>");

/* --------------------------------------------------------------------- */
/* DM eth driver glue (banner visibility; the data path lands later)    */
/* --------------------------------------------------------------------- */

struct zx2500b_priv {
	bool		up;
	bool		loopback;
};

static int zx2500b_eth_probe(struct udevice *dev)
{
	struct zx2500b_priv *priv = dev_get_priv(dev);

	priv->loopback = !!dev_read_u32_default(dev, "zxic,loopback", 0);

	return 0;
}

static int zx2500b_eth_start(struct udevice *dev)
{
	struct zx2500b_priv *priv = dev_get_priv(dev);
	int ret;

	if (!priv->up) {
		ret = zx2500b_bring_up(priv->loopback);
		if (ret)
			return ret;
		priv->up = true;
	}

	/*
	 * Leave the egress in the same armed state the TX self-test
	 * command produces (the armed-guard inside makes this
	 * idempotent on the netloops that follow), then wait for the
	 * 2.5GBASE-X CDR to re-lock before the first frame: it can drop
	 * out during bring-up (PHY AN activity) and frames sent while it
	 * is unlocked never reach the wire.
	 */
	ret = zx2500b_wan_egress_prepare(ZX2500B_WAN_TX_PORT);
	if (ret)
		return ret;

	{
		unsigned long wait_start = get_timer(0);
		u32 cdv;

		do {
			cdv = readl(ZX2500B_UNI_SERDES_BASE +
				    ZX2500B_SD_CDR_STS);
			if (cdv & ZX2500B_SD_CDR_LOCK)
				break;
			if (get_timer(wait_start) >= 20 * 1000)
				break;
			mdelay(100);
		} while (1);
	}

	return 0;
}

static int zx2500b_eth_send(struct udevice *dev, void *packet, int length)
{
	return zx_idm_tx_frame(&zx2500b_session, packet, length);
}

static int zx2500b_eth_recv(struct udevice *dev, int flags, uchar **packetp)
{
	return zx_idm_rx_frame(&zx2500b_session, packetp);
}

static int zx2500b_eth_free_pkt(struct udevice *dev, uchar *packet, int length)
{
	zx_idm_frame_free(&zx2500b_session);

	return 0;
}

static void zx2500b_eth_stop(struct udevice *dev)
{
	/*
	 * Keep the NPPT / serdes / XMAC0 running; the port is only idle
	 * between netloops.  eth_halt() calls ->stop unconditionally, so
	 * this must exist (a missing ->stop jumps through a NULL pointer
	 * and aborts the CPU on the first netloop restart).
	 */
}

static int zx2500b_eth_mcast(struct udevice *dev, const u8 *enetaddr, int join)
{
	return 0;
}

static int zx2500b_eth_write_hwaddr(struct udevice *dev)
{
	return 0;
}

static const struct eth_ops zx2500b_eth_ops = {
	.start		= zx2500b_eth_start,
	.stop		= zx2500b_eth_stop,
	.send		= zx2500b_eth_send,
	.recv		= zx2500b_eth_recv,
	.free_pkt	= zx2500b_eth_free_pkt,
	.mcast		= zx2500b_eth_mcast,
	.write_hwaddr	= zx2500b_eth_write_hwaddr,
};

static const struct udevice_id zx2500b_eth_ids[] = {
	{ .compatible = "zxic,zx279133-xmac0-eth" },
	{ }
};

U_BOOT_DRIVER(zx2500b_eth) = {
	.name		= "zx2500b_eth",
	.id		= UCLASS_ETH,
	.of_match	= zx2500b_eth_ids,
	.probe		= zx2500b_eth_probe,
	.ops		= &zx2500b_eth_ops,
	.priv_auto = sizeof(struct zx2500b_priv),
	/* the eth uclass keeps the MAC address in struct eth_pdata */
	.plat_auto = sizeof(struct eth_pdata),
};
