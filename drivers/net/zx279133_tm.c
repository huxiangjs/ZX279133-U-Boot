// SPDX-License-Identifier: GPL-2.0+
/*
 * NPPT traffic-manager global configuration for the ZX279133.
 *
 * The descriptor / PPU bring-up (zx_nppt_global_init) loads the PPU firmware
 * and the flow / SPA tables, but the egress side of the NPPT -- the queue
 * manager, the per-queue buffer thresholds, the output schedulers, the
 * output-port FIFOs and the SOPC -- is a separate set of registers that must
 * be programmed before a frame is scheduled from SIPC out to a MAC.  This
 * file ports that configuration from the reference driver's traffic-manager
 * prepare sequence, in the reference order:
 *
 *     cci -> dma -> bmu -> qmg -> sopc -> red -> ssch -> wsch ->
 *     woe_sch -> usch -> uopc -> se_frontend
 *
 * followed (by the caller) by the route-engine release and the VLAN action
 * table.  The SDET / PON soft-reset of the reference "np reset" step is
 * deliberately omitted: the PON serdes is already up at this point and the
 * reset would disturb it; the SIPC RX-SPA / RX-gap words and the global-init
 * status are still programmed.  All readiness polls are non-fatal (the
 * reference treats a timeout as an error, but here a stale / already-ready
 * status must not block bring-up).
 *
 * Ordering: the PPU firmware self-initializes a group of pipeline
 * registers -- the QMG watermark / descriptor-out watermarks, the RED
 * configuration and the BMU enable -- when it is loaded.  Programming them
 * before the firmware load is ineffective (the load overwrites the values),
 * so the CCI gate runs before the PPU bring-up while the rest of the
 * prepare runs after the firmware load.
 */

#include <errno.h>
#include <linux/types.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <malloc.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <asm/barriers.h>
#include <errno.h>
#include <linux/delay.h>
#include <linux/bitops.h>
#include <linux/bitfield.h>
#include <asm/byteorder.h>
#include "zx279133_eth.h"

/* bring-up diagnostics (kept consistent with the sibling drivers) */
#define ZX_ETH_DEBUG		1

/* NPPT main block, the PPS (packet-processing) block, the CCI gate and the
 * PON-route release register.
 */
#define ZX_TM_NPPT_BASE		0x19000000UL
#define ZX_TM_NPPT_SIPC_CFG	0x4000
#define ZX_TM_PPS_BASE		0x18000000UL
#define ZX_TM_CCI_BASE		0x10e00078UL
#define ZX_TM_PON_ROUTE		0x17000080UL

/*
 * The NPPT-internal buffer pool (BMU) lives in a dedicated DRAM window
 * allocated from the malloc pool (zx_tm_mem_alloc, pinned — same pattern
 * as the IDM region).  The window holds the BPPE index tables, the normal
 * and jumbo buffer pools and the descriptor pool, sized as the reference
 * requires.
 */
#define ZX_TM_BMU_SIZE		0x00f00000UL

/* dynamic DRAM windows (see zx_tm_mem_alloc) */
static phys_addr_t zx_tm_bmu_mem;
static phys_addr_t zx_tm_hash_mem;

/* ------------------------------------------------------------------ */
/* register map (offsets from the NPPT base unless noted)            */
/* ------------------------------------------------------------------ */

#define ZX_TM_SIPC_RX_GAP		0x4010
#define ZX_TM_SIPC_RX_GAP_VALUE		0x1042
#define ZX_TM_GLOBAL_INIT_DONE		0x0080
#define ZX_TM_GLOBAL_INIT_DONE_MASK	0x000001fd

/* greg (buffer geometry) -- shared with the data plane */
#define ZX_TM_GREG_BUFFER_SIZE		0x0068
#define ZX_TM_GREG_BUFFER_USABLE	0x006c
#define ZX_TM_GREG_RED_BUFFER_USABLE	0x20078
#define ZX_TM_GREG_BUFFER_SIZE_VALUE	0x27800940
#define ZX_TM_GREG_BUFFER_USABLE_VALUE	0x00000781
#define ZX_TM_GREG_SMAC_RUNT_MASK	BIT(18)
#define ZX_TM_GREG_SMAC6_RUNT_MASK	BIT(16)
#define ZX_TM_GREG_XMAC_RUNT_MASK	0x00000410
/* the per-MAC runt-mask registers (same layout as the data plane) */
#define ZX_TM_GREG_SMAC_RUNT(m)		(0x0034 + (m) * 4)
#define ZX_TM_GREG_SMAC6_RUNT		0x004c
#define ZX_TM_GREG_XMAC_RUNT(m)		(0x00d0 + (m) * 4)

/* dma (AXI master) */
#define ZX_TM_DMA_AXI_MODE		0x38000
#define ZX_TM_DMA_AXI_RID0		0x38080
#define ZX_TM_DMA_AXI_RID1		0x38084
#define ZX_TM_DMA_AXI_WID		0x38088
#define ZX_TM_DMA_RDSE_GAP		0x38398
#define ZX_TM_DMA_AXI_MODE_BIT		BIT(21)
#define ZX_TM_DMA_RDSE_GAP_MASK		GENMASK(14, 10)

/* bmu (buffer memory unit) */
#define ZX_TM_BMU_NORMAL_COUNT		0x1800
#define ZX_TM_BMU_NORMAL_SIZE		0x840
#define ZX_TM_BMU_JUMBO_COUNT		0x20
#define ZX_TM_BMU_JUMBO_SIZE		0x2600
#define ZX_TM_BMU_BPPE_SIZE		0x20000
#define ZX_TM_BMU_JUMBO_BPPE_OFFSET	0x10000
#define ZX_TM_BMU_ENABLE		0x3c000
#define ZX_TM_BMU_BPPI_THRESH		0x3c004
#define ZX_TM_BMU_BPO_THRESH		0x3c008
#define ZX_TM_BMU_BPPE_BASE		0x00054
#define ZX_TM_BMU_JUMBO_BPPE_BASE	0x00058
#define ZX_TM_BMU_DESC_BASE		0x0005c
#define ZX_TM_BMU_NORMAL_BASE		0x00060
#define ZX_TM_BMU_JUMBO_BASE		0x00064
#define ZX_TM_BMU_BUFFER_SIZE		0x00068
#define ZX_TM_BMU_NORMAL_CFG		0x3c048
#define ZX_TM_BMU_JUMBO_CFG		0x3c04c
#define ZX_TM_BMU_NORMAL_INDEX_MAX	0x3c058
#define ZX_TM_BMU_JUMBO_INDEX_MAX	0x3c05c
#define ZX_TM_BMU_NORMAL_RLS_CFG	0x3c060
#define ZX_TM_BMU_JUMBO_RLS_CFG	0x3c064
#define ZX_TM_BMU_NORMAL_COUNT_REG	0x20030
#define ZX_TM_BMU_JUMBO_COUNT_REG	0x20034
#define ZX_TM_BMU_USABLE_SIZE		0x20078

/* qmg (queue manager) */
#define ZX_TM_QMG_RAM_REQ		0x24000
#define ZX_TM_QMG_RAM_DONE		0x24004
#define ZX_TM_QMG_WATERMARK		0x24014
#define ZX_TM_QMG_DESC_OUT		0x24018
#define ZX_TM_QMG_WOE_OUT		0x24020
#define ZX_TM_QMG_DESC_IN		0x24060
#define ZX_TM_QMG_VR_GAP		0x24068
#define ZX_TM_QMG_WOE_RED_WATERMARK	0x20088
#define ZX_TM_QMG_RAM_MASK		GENMASK(4, 0)
#define ZX_TM_QMG_LOW16_MASK		GENMASK(15, 0)
#define ZX_TM_QMG_HIGH16_MASK		GENMASK(31, 16)
#define ZX_TM_QMG_ENABLE_BIT		BIT(31)
#define ZX_TM_QMG_VR_TOTAL_MASK		GENMASK(26, 18)
#define ZX_TM_QMG_VR_UP_MASK		GENMASK(17, 9)
#define ZX_TM_QMG_VR_DOWN_MASK		GENMASK(8, 0)

/* sopc (shared output port controller) */
#define ZX_TM_SOPC_CRC_PADDING		0x343c4
#define ZX_TM_SOPC_FIFO_THRESHOLD	0x343d0
#define ZX_TM_SOPC_CRC_PADDING_MASK	GENMASK(13, 0)
#define ZX_TM_SOPC_FIFO_THRESHOLD_MASK	0x00001f1f
#define ZX_TM_SOPC_FIFO_THRESHOLD_VALUE	2056

/* red (per-queue buffer management) */
#define ZX_TM_RED_CFG			0x20004
#define ZX_TM_RED_IN_SHARE_MAX		0x20040
#define ZX_TM_RED_UP_IN_SHARE_MAX	0x20060
#define ZX_TM_RED_DOWN_IN_SHARE_MAX	0x20064
#define ZX_TM_RED_ALL_OUT_SHARE_MAX	0x2006c
#define ZX_TM_RED_DOWN_OUT_MAX		0x20070
#define ZX_TM_RED_UP_OUT_MAX		0x20074
#define ZX_TM_RED_DESC_WATERMARK	0x20084
#define ZX_TM_RED_IDM_DESC_WATERMARK	0x20088
#define ZX_TM_RED_CPU133_CFG		0x2024c
#define ZX_TM_RED_IDM_IN_SHARE_MAX	0x20344
#define ZX_TM_RED_WOE_IN_SHARE_MAX	0x20348
#define ZX_TM_RED_WOE_OUT_SHARE_MAX	0x2034c
#define ZX_TM_RED_CFG_MASK		GENMASK(7, 0)
#define ZX_TM_RED_SHARE14_MASK		GENMASK(13, 0)
#define ZX_TM_RED_SHARE15_MASK		GENMASK(14, 0)
#define ZX_TM_RED_LOW16_MASK		GENMASK(15, 0)
#define ZX_TM_RED_NP1_Q0_TH		0x20010
#define ZX_TM_RED_NP1_Q1_TH		0x20354
#define ZX_TM_RED_NP1_DESC_WM		0x20368
#define ZX_TM_RED_NP1_ISU_TH		0x20260
#define ZX_TM_RED_NP1_TH_MASK		GENMASK(13, 0)
#define ZX_TM_RED_NP1_DESC_MASK		GENMASK(15, 0)
#define ZX_TM_RED_NP1_TH_VALUE		272
#define ZX_TM_RED_NP1_DESC_VALUE	0x100
#define ZX_TM_RED_NP1_ISU_VALUE		15
#define ZX_TM_RED_IND_CMD		0x20014
#define ZX_TM_RED_IND_DONE		0x20018
#define ZX_TM_RED_IND_DATA		0x2001c
#define ZX_TM_RED_IND_DONE_BIT		BIT(0)
#define ZX_TM_RED_IND_RAM_ID_MASK	GENMASK(24, 22)
#define ZX_TM_RED_AUTO_GATE_REG		0x00b8
#define ZX_TM_RED_AUTO_GATE_BIT		BIT(10)
#define ZX_TM_RED_QUEUE_COUNT		401

/* ssch / wsch / woe_sch / usch (schedulers) */
#define ZX_TM_SSCH_CFG			0x2c000
#define ZX_TM_SSCH_AGING_TIME		0x2c004
#define ZX_TM_SSCH_SPEND_BYTE		0x2c024
#define ZX_TM_SSCH_FILL_TIME		0x2c028
#define ZX_TM_SSCH_CFG_MASK		(BIT(13) | BIT(12) | BIT(1) | BIT(0))
#define ZX_TM_SSCH_SPEND_BYTE_MASK	(GENMASK(15, 8) | GENMASK(5, 0))
#define ZX_TM_SSCH_FILL_TIME_MASK	GENMASK(17, 0)

#define ZX_TM_WSCH_CFG			0x2c400
#define ZX_TM_WSCH_FILL_TIME		0x2c444
#define ZX_TM_WSCH_SHARP_ENABLE		BIT(1)
#define ZX_TM_WSCH_FILL_TIME_MASK	GENMASK(17, 0)

#define ZX_TM_WOE_SCH_CFG		0x2c800
#define ZX_TM_WOE_SCH_FILL_TIME	0x2c828
#define ZX_TM_WOE_SCH_SHARP_ENABLE	BIT(0)
#define ZX_TM_WOE_SCH_FILL_TIME_MASK	GENMASK(17, 0)

#define ZX_TM_USCH_CFG			0x28000
#define ZX_TM_USCH_AGING_TIME		0x28004
#define ZX_TM_USCH_CFG_MASK		GENMASK(6, 0)

/* uopc (output port controller) */
#define ZX_TM_UOPC_TCONT_CMD		0x30000
#define ZX_TM_UOPC_BURST_NUM		0x3004c
#define ZX_TM_UOPC_FIFO_DEPTH		0x30200
#define ZX_TM_UOPC_FIFO_ENABLE0		0x30204
#define ZX_TM_UOPC_FIFO_ENABLE1		0x30208
#define ZX_TM_UOPC_FIFO_SELECT0		0x3020c
#define ZX_TM_UOPC_FIFO_SELECT1		0x30210
#define ZX_TM_UOPC_FIFO_BASE0		0x30218
#define ZX_TM_UOPC_FIFO_BASE1		0x3021c
#define ZX_TM_UOPC_FIFO_BASE2		0x30220
#define ZX_TM_UOPC_FIFO_BASE3		0x30224
#define ZX_TM_UOPC_FIFO_BASE4		0x30228
#define ZX_TM_UOPC_INFO_AFULL_GAP	0x30240
#define ZX_TM_UOPC_PRE_AFULL_GAP0	0x30254
#define ZX_TM_UOPC_PRE_AFULL_GAP1	0x30258
#define ZX_TM_UOPC_TCONT_CMD_BIT	BIT(3)
#define ZX_TM_UOPC_TCONT_MODE_MASK	GENMASK(5, 3)
#define ZX_TM_UOPC_HIGH8_MASK		GENMASK(31, 24)
#define ZX_TM_UOPC_LOW8_MASK		GENMASK(7, 0)
#define ZX_TM_UOPC_LOW2_MASK		GENMASK(1, 0)
#define ZX_TM_UOPC_INFO_GAP_MASK	GENMASK(4, 0)
#define ZX_TM_UOPC_PRE_GAP_MASK		0x0fff0fff
#define ZX_TM_UOPC_LOW12_MASK		GENMASK(11, 0)

/* se frontend (PPS parser) */
#define ZX_TM_SE_PARSER_RAM_DONE	0x40008
#define ZX_TM_SE_PARSER_DEBUG_CFG	0x400c0
#define ZX_TM_SE_SMMU0_RAM_DONE		0x48084
#define ZX_TM_SE_PARSER_RAM_MASK	GENMASK(4, 0)
#define ZX_TM_SE_PARSER_DEBUG_MASK	GENMASK(1, 0)
#define ZX_TM_SE_SMMU0_RAM_MASK	BIT(0)

/* se hash (external search-engine hash table, PPS) */
#define ZX_TM_SE_SMMU1_HASH_BASE	0x44000
#define ZX_TM_SE_ALG_HASH_CRC		0x500c8
#define ZX_TM_SE_ALG_HASH_BULK		0x50208
#define ZX_TM_SE_ALG_HASH_DEPTH0	0x50280
#define ZX_TM_SE_ALG_HASH_DEPTH1	0x50284
#define ZX_TM_SE_HASH_WORDS		8
/* the 16 MiB hash window: allocated from the malloc pool (zx_tm_mem_alloc) */
#define ZX_TM_SE_HASH_SIZE		0x01000000UL

/* VLAN action table (SDT0), via SMMU0 */
#define ZX_TM_VLAN_ERAM_BASE_BLOCK	12288
#define ZX_TM_VLAN_VID_MIN		59
#define ZX_TM_VLAN_VID_MAX		62
static const u32 zx_tm_vlan0_entry[ZX_SMMU0_WORDS] = {
	0xffc00000, 0x0000ffff, 0xffffffff, 0x00003003,
};

/* ------------------------------------------------------------------ */
/* helpers                                                          */
/* ------------------------------------------------------------------ */

/*
 * Non-fatal readiness poll: return 0 when (value & mask) == want, else -1
 * after the deadline.  A miss is logged by the caller only; bring-up
 * continues either way.
 */
static int zx_tm_poll(u64 base, u32 offset, u32 mask, u32 want,
		      int step_us, int tries)
{
	int i;

	for (i = 0; i < tries; i++) {
		if ((readl(base + offset) & mask) == want)
			return 0;
		udelay(step_us);
	}
	return -1;
}

#if ZX_ETH_DEBUG
#define ZX_TM_DBG(fmt, ...)	printf("zx279133-tm: " fmt, ##__VA_ARGS__)
#else
#define ZX_TM_DBG(fmt, ...)	do { } while (0)
#endif

/* ------------------------------------------------------------------ */
/* cci: the IDM clock / config gate the reference enables first       */
/* ------------------------------------------------------------------ */

static void zx_tm_cci(void)
{
	writel(0x00200020, ZX_TM_CCI_BASE + 0x0);
	writel(0x00200020, ZX_TM_CCI_BASE + 0x4);
}

/* ------------------------------------------------------------------ */
/* dma: AXI master configuration                                      */
/* ------------------------------------------------------------------ */

static void zx_tm_dma(void)
{
	u64 base = ZX_TM_NPPT_BASE;
	u32 rdse;

	writel(readl(base + ZX_TM_DMA_AXI_MODE) & ~ZX_TM_DMA_AXI_MODE_BIT,
	       base + ZX_TM_DMA_AXI_MODE);
	writel(0x000c0b0a, base + ZX_TM_DMA_AXI_RID0);
	writel(0x000f0e0d, base + ZX_TM_DMA_AXI_RID1);
	writel(0x000e0c0b, base + ZX_TM_DMA_AXI_WID);
	rdse = readl(base + ZX_TM_DMA_RDSE_GAP);
	writel((rdse & ~ZX_TM_DMA_RDSE_GAP_MASK) |
	       FIELD_PREP(ZX_TM_DMA_RDSE_GAP_MASK, 8),
	       base + ZX_TM_DMA_RDSE_GAP);
}

/* ------------------------------------------------------------------ */
/* bmu: the NPPT-internal buffer pool                                 */
/* ------------------------------------------------------------------ */

static void zx_tm_bmu(void)
{
	u64 base = ZX_TM_NPPT_BASE;
	u64 bmu_base = zx_tm_bmu_mem;
	u64 normal_base = bmu_base + ZX_TM_BMU_BPPE_SIZE;
	u64 jumbo_base = normal_base +
		(u64)ZX_TM_BMU_NORMAL_COUNT * ZX_TM_BMU_NORMAL_SIZE;
	u64 desc_base = jumbo_base +
		(u64)ZX_TM_BMU_JUMBO_COUNT * ZX_TM_BMU_JUMBO_SIZE;
	u16 *bppe = (u16 *)bmu_base;
	unsigned int i;

	writel(0, base + ZX_TM_BMU_ENABLE);

	for (i = 0; i < ZX_TM_BMU_NORMAL_COUNT; i++)
		bppe[i] = cpu_to_be16(i);
	for (i = 0; i < ZX_TM_BMU_JUMBO_COUNT; i++)
		bppe[ZX_TM_BMU_JUMBO_BPPE_OFFSET / 2 + i] = cpu_to_be16(i);
	wmb();

	writel(0x0104c040, base + ZX_TM_BMU_BPPI_THRESH);
	writel(0x0104c040, base + ZX_TM_BMU_BPO_THRESH);
	writel(lower_32_bits(bmu_base), base + ZX_TM_BMU_BPPE_BASE);
	writel(lower_32_bits(bmu_base + ZX_TM_BMU_JUMBO_BPPE_OFFSET),
	       base + ZX_TM_BMU_JUMBO_BPPE_BASE);
	writel(lower_32_bits(desc_base), base + ZX_TM_BMU_DESC_BASE);
	writel(lower_32_bits(normal_base), base + ZX_TM_BMU_NORMAL_BASE);
	writel(lower_32_bits(jumbo_base), base + ZX_TM_BMU_JUMBO_BASE);
	writel(ZX_TM_BMU_NORMAL_SIZE | ZX_TM_BMU_JUMBO_SIZE << 16,
	       base + ZX_TM_BMU_BUFFER_SIZE);
	writel(ZX_TM_BMU_NORMAL_COUNT << 16, base + ZX_TM_BMU_NORMAL_CFG);
	writel(ZX_TM_BMU_JUMBO_COUNT << 16, base + ZX_TM_BMU_JUMBO_CFG);
	writel((ZX_TM_BMU_NORMAL_COUNT >> 5) - 1,
	       base + ZX_TM_BMU_NORMAL_INDEX_MAX);
	writel((ZX_TM_BMU_JUMBO_COUNT >> 5) - 1,
	       base + ZX_TM_BMU_JUMBO_INDEX_MAX);
	writel(ZX_TM_BMU_NORMAL_COUNT << 16, base + ZX_TM_BMU_NORMAL_RLS_CFG);
	writel(ZX_TM_BMU_JUMBO_COUNT << 16, base + ZX_TM_BMU_JUMBO_RLS_CFG);
	writel(ZX_TM_BMU_NORMAL_COUNT, base + ZX_TM_BMU_NORMAL_COUNT_REG);
	writel(ZX_TM_BMU_JUMBO_COUNT, base + ZX_TM_BMU_JUMBO_COUNT_REG);
	writel(ZX_TM_GREG_BUFFER_USABLE_VALUE, base + ZX_TM_BMU_USABLE_SIZE);
	writel(1, base + ZX_TM_BMU_ENABLE);
	writel(0x01058080, base + ZX_TM_BMU_BPPI_THRESH);
}

/* ------------------------------------------------------------------ */
/* qmg: queue manager (RAM init)                                      */
/* ------------------------------------------------------------------ */

static void zx_tm_qmg(void)
{
	u64 base = ZX_TM_NPPT_BASE;
	u32 woe_red = readl(base + ZX_TM_QMG_WOE_RED_WATERMARK);
	u32 desc_out = readl(base + ZX_TM_QMG_DESC_OUT);
	u32 woe_out = readl(base + ZX_TM_QMG_WOE_OUT);
	u32 ram_req = readl(base + ZX_TM_QMG_RAM_REQ);
	int ret;

	writel((woe_red & ~ZX_TM_QMG_HIGH16_MASK) |
	       FIELD_PREP(ZX_TM_QMG_HIGH16_MASK, 0x5e00),
	       base + ZX_TM_QMG_WOE_RED_WATERMARK);
	writel(FIELD_PREP(ZX_TM_QMG_HIGH16_MASK, 0x2bb8) |
	       FIELD_PREP(ZX_TM_QMG_LOW16_MASK, 0x2fa0),
	       base + ZX_TM_QMG_WATERMARK);
	writel((desc_out & ~(ZX_TM_QMG_ENABLE_BIT | ZX_TM_QMG_LOW16_MASK)) |
	       ZX_TM_QMG_ENABLE_BIT |
	       FIELD_PREP(ZX_TM_QMG_LOW16_MASK, 0x4e00),
	       base + ZX_TM_QMG_DESC_OUT);
	writel((woe_out & ~(ZX_TM_QMG_ENABLE_BIT | ZX_TM_QMG_LOW16_MASK)) |
	       ZX_TM_QMG_ENABLE_BIT |
	       FIELD_PREP(ZX_TM_QMG_LOW16_MASK, 0x0fa0),
	       base + ZX_TM_QMG_WOE_OUT);
	writel(FIELD_PREP(ZX_TM_QMG_HIGH16_MASK, 0x4000) |
	       FIELD_PREP(ZX_TM_QMG_LOW16_MASK, 0x3000),
	       base + ZX_TM_QMG_DESC_IN);
	writel(FIELD_PREP(ZX_TM_QMG_VR_TOTAL_MASK, 70) |
	       FIELD_PREP(ZX_TM_QMG_VR_UP_MASK, 20) |
	       FIELD_PREP(ZX_TM_QMG_VR_DOWN_MASK, 50),
	       base + ZX_TM_QMG_VR_GAP);
	writel((ram_req & ~ZX_TM_QMG_RAM_MASK) | ZX_TM_QMG_RAM_MASK,
	       base + ZX_TM_QMG_RAM_REQ);

	ret = zx_tm_poll(base, ZX_TM_QMG_RAM_DONE, ZX_TM_QMG_RAM_MASK,
			 ZX_TM_QMG_RAM_MASK, 1, 1000);
	if (ret)
		ZX_TM_DBG("qmg RAM init not done: 0x%08x\n",
			   readl(base + ZX_TM_QMG_RAM_DONE));
}

/* ------------------------------------------------------------------ */
/* sopc: CRC padding / FIFO threshold                                 */
/* ------------------------------------------------------------------ */

static void zx_tm_sopc(void)
{
	u64 base = ZX_TM_NPPT_BASE;
	u32 crc = readl(base + ZX_TM_SOPC_CRC_PADDING);
	u32 fifo = readl(base + ZX_TM_SOPC_FIFO_THRESHOLD);

	writel(crc & ~ZX_TM_SOPC_CRC_PADDING_MASK, base + ZX_TM_SOPC_CRC_PADDING);
	writel((fifo & ~ZX_TM_SOPC_FIFO_THRESHOLD_MASK) |
	       (ZX_TM_SOPC_FIFO_THRESHOLD_VALUE &
		ZX_TM_SOPC_FIFO_THRESHOLD_MASK),
	       base + ZX_TM_SOPC_FIFO_THRESHOLD);
}

/* ------------------------------------------------------------------ */
/* red: per-queue buffer thresholds                                   */
/* ------------------------------------------------------------------ */

/* one indirect RED RAM write: gate, wait idle, command, data words */
static void zx_tm_red_ind_write(u64 base, u32 ram_id, u32 addr,
				const u32 *data, unsigned int count)
{
	u32 gate = readl(base + ZX_TM_RED_AUTO_GATE_REG);
	unsigned int i;

	if (gate & ZX_TM_RED_AUTO_GATE_BIT)
		writel(gate & ~ZX_TM_RED_AUTO_GATE_BIT,
		       base + ZX_TM_RED_AUTO_GATE_REG);

	zx_tm_poll(base, ZX_TM_RED_IND_DONE, ZX_TM_RED_IND_DONE_BIT,
		   ZX_TM_RED_IND_DONE_BIT, 10, 200);

	writel(addr | FIELD_PREP(ZX_TM_RED_IND_RAM_ID_MASK, ram_id),
	       base + ZX_TM_RED_IND_CMD);
	for (i = count; i > 0; i--)
		writel(data[i - 1], base + ZX_TM_RED_IND_DATA + 4 * (i - 1));

	writel(gate, base + ZX_TM_RED_AUTO_GATE_REG);
}

static void zx_tm_red_np1(u64 base)
{
	u32 q0 = readl(base + ZX_TM_RED_NP1_Q0_TH);
	u32 desc = readl(base + ZX_TM_RED_NP1_DESC_WM);
	unsigned int i;

	writel((q0 & ~ZX_TM_RED_NP1_TH_MASK) | ZX_TM_RED_NP1_TH_VALUE,
	       base + ZX_TM_RED_NP1_Q0_TH);
	for (i = 1; i <= 5; i++) {
		u32 q1 = readl(base + ZX_TM_RED_NP1_Q1_TH + 4 * (i - 1));

		writel((q1 & ~ZX_TM_RED_NP1_TH_MASK) | ZX_TM_RED_NP1_TH_VALUE,
		       base + ZX_TM_RED_NP1_Q1_TH + 4 * (i - 1));
	}
	writel((desc & ~ZX_TM_RED_NP1_DESC_MASK) | ZX_TM_RED_NP1_DESC_VALUE,
	       base + ZX_TM_RED_NP1_DESC_WM);
	for (i = 0; i < 8; i++) {
		u32 isu = readl(base + ZX_TM_RED_NP1_ISU_TH + 4 * i);

		writel((isu & ~ZX_TM_RED_NP1_TH_MASK) | ZX_TM_RED_NP1_ISU_VALUE,
		       base + ZX_TM_RED_NP1_ISU_TH + 4 * i);
	}
}

/* the 401-queue RED buffer configuration */
static void zx_tm_red_buffer(u64 base)
{
	static const u32 buffer_cfg[4] = {
		0xff803fff, 0x0100ff80, 0x00100200, 0x00000020,
	};
	u32 in_guard, in_max, out_max, word;
	unsigned int q;

	for (q = 0; q < ZX_TM_RED_QUEUE_COUNT - 1; q++) {
		in_guard = 0x20;
		in_max = 0x0834;
		out_max = 0x0c00;
		if (q >= 320 && q < 360) {
			in_guard = 0x40;
			in_max = 0x0200;
			out_max = 0x0e00;
		} else if (q >= 360 && q < 376) {
			in_guard = 0x80;
			in_max = 0x0400;
			out_max = 0x0e00;
		}

		word = 0x20 | (out_max << 12);
		zx_tm_red_ind_write(base, 0, q, &word, 1);
		word = in_guard | (in_max << 14);
		zx_tm_red_ind_write(base, 2, q, &word, 1);
		zx_tm_red_ind_write(base, 4, q, buffer_cfg, 4);
	}

	q = ZX_TM_RED_QUEUE_COUNT - 1;
	word = 0x0080 << 12;
	zx_tm_red_ind_write(base, 0, q, &word, 1);
	word = 0x20 | (0x0400 << 14);
	zx_tm_red_ind_write(base, 2, q, &word, 1);
	zx_tm_red_ind_write(base, 4, q, buffer_cfg, 4);
}

static void zx_tm_red(void)
{
	u64 base = ZX_TM_NPPT_BASE;
	u32 v;

	v = readl(base + ZX_TM_RED_CFG);
	writel((v & ~ZX_TM_RED_CFG_MASK) | 0x7e, base + ZX_TM_RED_CFG);
	v = readl(base + ZX_TM_RED_IN_SHARE_MAX);
	writel((v & ~ZX_TM_RED_SHARE14_MASK) | 0x1400,
	       base + ZX_TM_RED_IN_SHARE_MAX);
	writel(0x000a0001, base + ZX_TM_RED_CPU133_CFG);
	v = readl(base + ZX_TM_RED_IDM_IN_SHARE_MAX);
	writel((v & ~ZX_TM_RED_SHARE15_MASK) | 0x500,
	       base + ZX_TM_RED_IDM_IN_SHARE_MAX);
	v = readl(base + ZX_TM_RED_WOE_IN_SHARE_MAX);
	writel((v & ~ZX_TM_RED_SHARE15_MASK) | 0x500,
	       base + ZX_TM_RED_WOE_IN_SHARE_MAX);
	v = readl(base + ZX_TM_RED_UP_IN_SHARE_MAX);
	writel((v & ~ZX_TM_RED_SHARE14_MASK) | 0x1200,
	       base + ZX_TM_RED_UP_IN_SHARE_MAX);
	v = readl(base + ZX_TM_RED_DOWN_IN_SHARE_MAX);
	writel((v & ~ZX_TM_RED_SHARE14_MASK) | 0x400,
	       base + ZX_TM_RED_DOWN_IN_SHARE_MAX);
	v = readl(base + ZX_TM_RED_UP_OUT_MAX);
	writel((v & ~ZX_TM_RED_LOW16_MASK) | 0x1000, base + ZX_TM_RED_UP_OUT_MAX);
	v = readl(base + ZX_TM_RED_DOWN_OUT_MAX);
	writel((v & ~ZX_TM_RED_LOW16_MASK) | 0x3000,
	       base + ZX_TM_RED_DOWN_OUT_MAX);
	v = readl(base + ZX_TM_RED_ALL_OUT_SHARE_MAX);
	writel((v & ~ZX_TM_RED_LOW16_MASK) | 0x4000,
	       base + ZX_TM_RED_ALL_OUT_SHARE_MAX);
	v = readl(base + ZX_TM_RED_WOE_OUT_SHARE_MAX);
	writel((v & ~ZX_TM_RED_SHARE15_MASK) | 0x3000,
	       base + ZX_TM_RED_WOE_OUT_SHARE_MAX);
	writel(0x60002000, base + ZX_TM_RED_DESC_WATERMARK);
	v = readl(base + ZX_TM_RED_IDM_DESC_WATERMARK);
	writel((v & ~ZX_TM_RED_LOW16_MASK) | 0x500,
	       base + ZX_TM_RED_IDM_DESC_WATERMARK);
	zx_tm_red_np1(base);
	zx_tm_red_buffer(base);
}

/* ------------------------------------------------------------------ */
/* schedulers: ssch / wsch / woe_sch / usch                           */
/* ------------------------------------------------------------------ */

static void zx_tm_ssch(void)
{
	u64 base = ZX_TM_NPPT_BASE;
	u32 cfg = readl(base + ZX_TM_SSCH_CFG);
	u32 spend = readl(base + ZX_TM_SSCH_SPEND_BYTE);
	u32 fill = readl(base + ZX_TM_SSCH_FILL_TIME);

	writel((cfg & ~ZX_TM_SSCH_CFG_MASK) | 0x3003, base + ZX_TM_SSCH_CFG);
	writel((spend & ~ZX_TM_SSCH_SPEND_BYTE_MASK) | 0x814,
	       base + ZX_TM_SSCH_SPEND_BYTE);
	writel((fill & ~ZX_TM_SSCH_FILL_TIME_MASK) | 0x400,
	       base + ZX_TM_SSCH_FILL_TIME);
	writel(250000000, base + ZX_TM_SSCH_AGING_TIME);
}

static void zx_tm_wsch(void)
{
	u64 base = ZX_TM_NPPT_BASE;
	u32 cfg = readl(base + ZX_TM_WSCH_CFG);
	u32 fill = readl(base + ZX_TM_WSCH_FILL_TIME);

	writel(cfg | ZX_TM_WSCH_SHARP_ENABLE, base + ZX_TM_WSCH_CFG);
	writel((fill & ~ZX_TM_WSCH_FILL_TIME_MASK) | 0x400,
	       base + ZX_TM_WSCH_FILL_TIME);
}

static void zx_tm_woe_sch(void)
{
	u64 base = ZX_TM_NPPT_BASE;
	u32 cfg = readl(base + ZX_TM_WOE_SCH_CFG);
	u32 fill = readl(base + ZX_TM_WOE_SCH_FILL_TIME);

	writel(cfg | ZX_TM_WOE_SCH_SHARP_ENABLE, base + ZX_TM_WOE_SCH_CFG);
	writel((fill & ~ZX_TM_WOE_SCH_FILL_TIME_MASK) | 0x400,
	       base + ZX_TM_WOE_SCH_FILL_TIME);
}

static void zx_tm_usch(void)
{
	u64 base = ZX_TM_NPPT_BASE;
	u32 cfg = readl(base + ZX_TM_USCH_CFG);

	writel(cfg | ZX_TM_USCH_CFG_MASK, base + ZX_TM_USCH_CFG);
	writel(250000000, base + ZX_TM_USCH_AGING_TIME);
}

/* ------------------------------------------------------------------ */
/* uopc: output port controller FIFOs                                 */
/* ------------------------------------------------------------------ */

/*
 * The tcont command: wait for the previous command to finish, issue the
 * (optional) mode set, then wait for the new command to finish.  Non-fatal
 * on a busy timeout.
 */
static void zx_tm_uopc_command(u64 base, bool set_mode)
{
	u32 value;

	zx_tm_poll(base, ZX_TM_UOPC_TCONT_CMD, ZX_TM_UOPC_TCONT_CMD_BIT,
		   0, 1, 1000);

	value = readl(base + ZX_TM_UOPC_TCONT_CMD);
	if (set_mode)
		value &= ~ZX_TM_UOPC_TCONT_MODE_MASK;
	writel(value | ZX_TM_UOPC_TCONT_CMD_BIT, base + ZX_TM_UOPC_TCONT_CMD);

	zx_tm_poll(base, ZX_TM_UOPC_TCONT_CMD, ZX_TM_UOPC_TCONT_CMD_BIT,
		   0, 1, 1000);
}

static void zx_tm_uopc(void)
{
	u64 base = ZX_TM_NPPT_BASE;
	u32 burst = readl(base + ZX_TM_UOPC_BURST_NUM);
	u32 depth = readl(base + ZX_TM_UOPC_FIFO_DEPTH);
	u32 en1 = readl(base + ZX_TM_UOPC_FIFO_ENABLE1);
	u32 sel1 = readl(base + ZX_TM_UOPC_FIFO_SELECT1);
	u32 base4 = readl(base + ZX_TM_UOPC_FIFO_BASE4);
	u32 info = readl(base + ZX_TM_UOPC_INFO_AFULL_GAP);
	u32 pre0 = readl(base + ZX_TM_UOPC_PRE_AFULL_GAP0);
	u32 pre1 = readl(base + ZX_TM_UOPC_PRE_AFULL_GAP1);

	zx_tm_uopc_command(base, true);

	writel((burst & ZX_TM_UOPC_HIGH8_MASK) | 0x00060606,
	       base + ZX_TM_UOPC_BURST_NUM);
	writel((depth & ZX_TM_UOPC_HIGH8_MASK) | 0x00090a08,
	       base + ZX_TM_UOPC_FIFO_DEPTH);
	writel(0x0001ffff, base + ZX_TM_UOPC_FIFO_ENABLE0);
	writel(en1 & ~ZX_TM_UOPC_LOW8_MASK, base + ZX_TM_UOPC_FIFO_ENABLE1);
	writel(0xaaa95554, base + ZX_TM_UOPC_FIFO_SELECT0);
	writel((sel1 & ~ZX_TM_UOPC_LOW2_MASK) | 2, base + ZX_TM_UOPC_FIFO_SELECT1);
	writel(0x1c120800, base + ZX_TM_UOPC_FIFO_BASE0);
	writel(0x443a3026, base + ZX_TM_UOPC_FIFO_BASE1);
	writel(0x6a61584e, base + ZX_TM_UOPC_FIFO_BASE2);
	writel(0x8e857c73, base + ZX_TM_UOPC_FIFO_BASE3);
	writel((base4 & ~ZX_TM_UOPC_LOW8_MASK) | 0x97, base + ZX_TM_UOPC_FIFO_BASE4);
	writel((info & ~ZX_TM_UOPC_INFO_GAP_MASK) | 10,
	       base + ZX_TM_UOPC_INFO_AFULL_GAP);
	writel((pre0 & ~ZX_TM_UOPC_PRE_GAP_MASK) | 0x00110011,
	       base + ZX_TM_UOPC_PRE_AFULL_GAP0);
	writel((pre1 & ~ZX_TM_UOPC_LOW12_MASK) | 17,
	       base + ZX_TM_UOPC_PRE_AFULL_GAP1);

	zx_tm_uopc_command(base, false);
}

/* ------------------------------------------------------------------ */
/* se frontend: PPS parser readiness                                  */
/* ------------------------------------------------------------------ */

static void zx_tm_se_frontend(void)
{
	u64 base = ZX_TM_PPS_BASE;
	u32 dbg = readl(base + ZX_TM_SE_PARSER_DEBUG_CFG);
	int ret;

	ret = zx_tm_poll(base, ZX_TM_SE_PARSER_RAM_DONE,
			 ZX_TM_SE_PARSER_RAM_MASK, ZX_TM_SE_PARSER_RAM_MASK,
			 1, 1000);
	if (ret)
		ZX_TM_DBG("se parser RAM not done: 0x%08x\n",
			   readl(base + ZX_TM_SE_PARSER_RAM_DONE));
	ret = zx_tm_poll(base, ZX_TM_SE_SMMU0_RAM_DONE,
			 ZX_TM_SE_SMMU0_RAM_MASK, ZX_TM_SE_SMMU0_RAM_MASK,
			 1, 1000);
	if (ret)
		ZX_TM_DBG("se smmu0 RAM not done: 0x%08x\n",
			   readl(base + ZX_TM_SE_SMMU0_RAM_DONE));

	writel((dbg & ~ZX_TM_SE_PARSER_DEBUG_MASK) | 1,
	       base + ZX_TM_SE_PARSER_DEBUG_CFG);
}

/*
 * The external search-engine hash table: one 16 MiB, depth-18 table in
 * bulk 0 (the reference's SDT14 512-bit table IDs live in bulk 0).  The
 * window is zeroed before the base is published to the PPS SMMU1, and the
 * algorithm word selects CRC32 (0x04c11db7) with a single active bulk.
 */
static void zx_tm_se_hash(void)
{
	u64 base = ZX_TM_PPS_BASE;
	u32 hash_base = (u32)(zx_tm_hash_mem >> 12);
	u32 crc, bulk;
	unsigned int i;

	memset((void *)(uintptr_t)zx_tm_hash_mem, 0, ZX_TM_SE_HASH_SIZE);
	/* publish the empty hash window before enabling hardware lookups */
	wmb();

	for (i = 0; i < ZX_TM_SE_HASH_WORDS; i++)
		writel(i ? 0 : hash_base,
		       base + ZX_TM_SE_SMMU1_HASH_BASE + 4 * i);

	crc = readl(base + ZX_TM_SE_ALG_HASH_CRC) & ~GENMASK(15, 0);
	bulk = (readl(base + ZX_TM_SE_ALG_HASH_BULK) & ~GENMASK(8, 1)) |
		BIT(1);
	writel(crc, base + ZX_TM_SE_ALG_HASH_CRC);
	writel(bulk, base + ZX_TM_SE_ALG_HASH_BULK);
	writel(18, base + ZX_TM_SE_ALG_HASH_DEPTH0);
	writel(0, base + ZX_TM_SE_ALG_HASH_DEPTH1);
}

/* ------------------------------------------------------------------ */
/* public entry points                                               */
/* ------------------------------------------------------------------ */

/*
 * The full traffic-manager prepare, in the reference order.  Run after
 * zx_nppt_global_init() (the firmware-load ordering -- see the file
 * header).  The SIPC RX-SPA / RX-gap words and the global-init status are
 * programmed here (the SDET / PON soft-reset of the reference is omitted --
 * see the file header).
 */
#define ZX_TM_MEM_ALIGN		0x10000	/* 64 KiB */

/*
 * Allocate the BMU and SE-hash DRAM windows from the malloc pool and latch
 * their bases.  Runs once (guarded); the windows are pinned for the
 * lifetime of the network stack (never freed).  U-Boot maps DRAM identity
 * (virtual == physical), so the malloc pointers are directly usable as the
 * physical bases the NPPT BMU / PPS SMMU1 registers expect.
 */
static int zx_tm_mem_alloc(void)
{
	void *p1, *p2;

	if (zx_tm_bmu_mem && zx_tm_hash_mem)
		return 0;	/* already allocated */

	p1 = malloc(ZX_TM_BMU_SIZE + ZX_TM_MEM_ALIGN);
	p2 = malloc(ZX_TM_SE_HASH_SIZE + ZX_TM_MEM_ALIGN);
	if (!p1 || !p2)
		return -ENOMEM;

	zx_tm_bmu_mem = ((phys_addr_t)(uintptr_t)p1 + ZX_TM_MEM_ALIGN - 1) &
		~((phys_addr_t)ZX_TM_MEM_ALIGN - 1);
	zx_tm_hash_mem = ((phys_addr_t)(uintptr_t)p2 + ZX_TM_MEM_ALIGN - 1) &
		~((phys_addr_t)ZX_TM_MEM_ALIGN - 1);

	printf("zx279133-tm: BMU window @ 0x%08lx (%u KiB, malloc), "
	       "SE hash window @ 0x%08lx (%u KiB, malloc)\n",
	       (unsigned long)zx_tm_bmu_mem, (unsigned)(ZX_TM_BMU_SIZE >> 10),
	       (unsigned long)zx_tm_hash_mem, (unsigned)(ZX_TM_SE_HASH_SIZE >> 10));

	return 0;
}

void zx_tm_prepare(void)
{
	u64 base = ZX_TM_NPPT_BASE;
	u32 sipc = readl(base + ZX_TM_NPPT_SIPC_CFG);

	if (zx_tm_mem_alloc()) {
		printf("zx279133-tm: ERROR: BMU/hash window alloc failed\n");
		return;
	}

	/* SIPC RX-SPA (bits 1:0 = 3) and the RX gap */
	writel((sipc & 0xfffffffc) | 0x3, base + ZX_TM_NPPT_SIPC_CFG);
	writel(ZX_TM_SIPC_RX_GAP_VALUE, base + ZX_TM_SIPC_RX_GAP);
	if (zx_tm_poll(base, ZX_TM_GLOBAL_INIT_DONE,
		       ZX_TM_GLOBAL_INIT_DONE_MASK,
		       ZX_TM_GLOBAL_INIT_DONE_MASK, 100, 40000))
		ZX_TM_DBG("global init not done: 0x%08x\n",
			   readl(base + ZX_TM_GLOBAL_INIT_DONE));

	zx_tm_dma();
	zx_tm_bmu();
	zx_tm_qmg();
	zx_tm_sopc();
	zx_tm_red();
	zx_tm_ssch();
	zx_tm_wsch();
	zx_tm_woe_sch();
	zx_tm_usch();
	zx_tm_uopc();
	zx_tm_se_frontend();
	zx_tm_se_hash();
}

/* the IDM CCI gate -- run first, before the traffic manager */
void zx_tm_cci_enable(void)
{
	zx_tm_cci();
}

/* ------------------------------------------------------------------ */
/* ROM-mode (factory microcode) egress bring-up                       */
/* ------------------------------------------------------------------ */

/*
 * The factory egress bring-up for the ROM-resident PPU microcode, in the
 * reference's order:
 *
 *   0x3c000  = 0
 *   0x24014  = 0x4bb84fa0        (QMG watermark)
 *   0x24018  = 0
 *   0x24060  = 0x50005000
 *   0x24000  = 0x1f              (QMG RAM request)
 *   poll 0x24004 & 0x1f == 0x1f  (400 x 10 us)
 *   0x20004  = 4
 *   0x20084  = 0x4eff4eff
 *   0x20088  = 0x4eff
 *   queue RAM init (401 + 56 + 17 mailbox commands, see zx_tm_rom_qram):
 *     q = 0..400:   op 0, data 0,0,0,0
 *     q = 320..375: op 2, data 0x20000b0,0,0,0
 *     q = 384..400: op 2, data 0x20000b0,0,0,0
 *   0x20050 = 0x1fff
 *   0x20064 = 0x1fff
 *   0x20068 = 0x1fff
 *   0x2c000 |= 0x3000           (traffic-manager start)
 *   0x343c4 = 0
 *
 * The queue-RAM mailbox command is (queue | op << 22) at 0x20014 with four
 * data words at 0x2001c; a command is issued only when 0x20018 bit0 reads
 * done (20 tries), matching the reference leaf.
 */

static int zx_tm_rom_qram(u32 queue, u32 op, const u32 *data)
{
	u64 base = ZX_TM_NPPT_BASE;
	int i;

	for (i = 0; i < 20; i++) {
		if (readl(base + ZX_TM_RED_IND_DONE) & ZX_TM_RED_IND_DONE_BIT)
			break;
		udelay(10);
	}
	if (i == 20)
		return -1;

	writel(queue | FIELD_PREP(ZX_TM_RED_IND_RAM_ID_MASK, op),
	       base + ZX_TM_RED_IND_CMD);
	writel(data[0], base + ZX_TM_RED_IND_DATA);
	writel(data[1], base + ZX_TM_RED_IND_DATA + 4);
	writel(data[2], base + ZX_TM_RED_IND_DATA + 8);
	writel(data[3], base + ZX_TM_RED_IND_DATA + 12);
	return 0;
}

void zx_tm_rom_prepare(void)
{
	u64 base = ZX_TM_NPPT_BASE;
	static const u32 q_zero[4] = { 0, 0, 0, 0 };
	static const u32 q_hi[4] = { 0x20000b0, 0, 0, 0 };
	unsigned int q;
	int fails = 0;

	writel(0, base + 0x3c000);

	writel(0x4bb84fa0, base + ZX_TM_QMG_WATERMARK);
	writel(0, base + ZX_TM_QMG_DESC_OUT);
	writel(0x50005000, base + ZX_TM_QMG_DESC_IN);
	writel(0x1f, base + ZX_TM_QMG_RAM_REQ);
	for (q = 0; q < 400; q++) {
		if ((readl(base + 0x24004) & 0x1f) == 0x1f)
			break;
		udelay(10);
	}

	writel(4, base + ZX_TM_RED_CFG);
	writel(0x4eff4eff, base + ZX_TM_RED_DESC_WATERMARK);
	writel(0x4eff, base + ZX_TM_RED_IDM_DESC_WATERMARK);

	for (q = 0; q < ZX_TM_RED_QUEUE_COUNT; q++)
		if (zx_tm_rom_qram(q, 0, q_zero))
			fails++;
	for (q = 320; q < 376; q++)
		if (zx_tm_rom_qram(q, 2, q_hi))
			fails++;
	for (q = 384; q < ZX_TM_RED_QUEUE_COUNT; q++)
		if (zx_tm_rom_qram(q, 2, q_hi))
			fails++;

	writel(0x1fff, base + 0x20050);
	writel(0x1fff, base + 0x20064);
	writel(0x1fff, base + 0x20068);

	writel(readl(base + ZX_TM_SSCH_CFG) | 0x3000, base + ZX_TM_SSCH_CFG);
	writel(0, base + 0x343c4);

	if (fails)
		ZX_TM_DBG("rom qram: %d mailbox command(s) timed out\n",
			 fails);
}

/*
 * The route-engine release: the reference enables the route clock, clears
 * the XMAC1 route bit and releases the PON route.  Run after the global
 * init.
 */
void zx_tm_route_set(bool enabled)
{
	u64 base = ZX_TM_NPPT_BASE;
	u32 clk = readl(base + 0x019c);
	u32 ctrl = readl(base + 0x2438);

	writel(enabled ? clk | BIT(0) : clk & ~BIT(0), base + 0x019c);
	writel(enabled ? 0 : 1, ZX_TM_PON_ROUTE);
	writel(enabled ? ctrl & ~BIT(2) : ctrl | BIT(2), base + 0x2438);
}

/* the VLAN action table for VID 0 and the LAN transport VIDs */
void zx_tm_vlan_prepare(void)
{
	u32 vid;

	zx_smmu0_write(ZX_TM_VLAN_ERAM_BASE_BLOCK << 7,
		       zx_tm_vlan0_entry, ZX_SMMU0_CMD_WRITE);
	for (vid = ZX_TM_VLAN_VID_MIN; vid <= ZX_TM_VLAN_VID_MAX; vid++)
		zx_smmu0_write((ZX_TM_VLAN_ERAM_BASE_BLOCK << 7) +
			       vid * 128,
			       zx_tm_vlan0_entry, ZX_SMMU0_CMD_WRITE);
}

/*
 * One-shot wrappers for the data path: zx_tm_init() runs the full
 * traffic-manager prepare (after the PPU / flow-table global init, see the
 * file header); zx_tm_post() runs the route-engine release and the VLAN
 * table (after zx_tm_init).  The CCI gate is separate (zx_tm_cci_enable)
 * and runs before the PPU bring-up.  All are idempotent.
 */
static bool zx_tm_pre_done;
static bool zx_tm_post_done;

void zx_tm_init(void)
{
	if (zx_tm_pre_done)
		return;
	zx_tm_prepare();
	zx_tm_pre_done = true;
}

void zx_tm_post(void)
{
	if (zx_tm_post_done)
		return;
	zx_tm_route_set(true);
	zx_tm_vlan_prepare();
	zx_tm_post_done = true;
}

/*
 * Read back the key egress registers so the bring-up can verify the
 * traffic-manager configuration took (the PPU firmware rewrites a group of
 * the RAM-based structures when it loads, so the values shown are what the
 * pipeline actually runs with).
 */
void zx_tm_readback(void)
{
	u64 base = ZX_TM_NPPT_BASE;

	printf("zx-tm: readback: qmg wm=0x%08x desc_out=0x%08x "
	       "woe_out=0x%08x\n",
	       readl(base + ZX_TM_QMG_WATERMARK),
	       readl(base + ZX_TM_QMG_DESC_OUT),
	       readl(base + ZX_TM_QMG_WOE_OUT));
	printf("zx-tm: readback: red_cfg=0x%08x | bmu en=0x%08x "
	       "bppe=0x%08x\n",
	       readl(base + ZX_TM_RED_CFG),
	       readl(base + ZX_TM_BMU_ENABLE),
	       readl(base + ZX_TM_BMU_BPPE_BASE));
	printf("zx-tm: readback: uopc fb0=0x%08x | se hash=0x%08x "
	       "cci=0x%08x route=0x%08x\n",
	       readl(base + ZX_TM_UOPC_FIFO_BASE0),
	       readl(ZX_TM_PPS_BASE + ZX_TM_SE_SMMU1_HASH_BASE),
	       readl(ZX_TM_CCI_BASE),
	       readl(base + 0x019c));
}
