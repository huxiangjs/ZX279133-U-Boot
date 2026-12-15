// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE (Sanechips) ZX279133 GE (built-in GEPHY) Ethernet driver
 *
 * The ZX279133 integrates a ZTE NPPT packet-processing engine
 * (0x19000000).  Its four GE ports are "SMAC" instances inside that
 * engine, each paired with a built-in 1000BASE-X (SGMII) GEPHY
 * transceiver that is reachable on MDIO0 at clause-22 addresses
 * 0x0a-0x0d.
 *
 * This driver brings one such port up:
 *
 *   1. one-time NPPT global bring-up: the vendor CPU-net sequence
 *      (chip-specific clock config, PPU microcode + flow table, SPA /
 *      TPID / SMCT tables, SMAC port configuration for all four GE
 *      ports, shared-memory bridge, BMU ready gate, SIPC data path)
 *      plus the GREG buffer geometry and runt-error masks
 *   2. per-port SMAC configuration + shared-queue (SOPC) publish
 *   3. GEPHY enable + link detection (clause-22 register 26)
 *   4. one-time IDM (descriptor / DMA engine) ring + buffer setup
 *
 * The PPU (packet processing unit, 0x18000000) is the engine's internal
 * microcode processor.  Two firmware sources are supported:
 *
 *   - the SoC's ROM-resident PPU microcode (the factory default): the
 *     factory bring-up never downloads a software image - the PPU runs
 *     the ROM program with the factory register state (dedicated TX
 *     buffer pool, factory TPID / port-flow values)
 *   - the kernel firmware image (mcode_133): the full instruction body
 *     is staged into the PPU cluster instruction memory together with
 *     the SPA runtime tables (packet-type, port-flow, reorder entries)
 *     installed from the image's tagged tail; selected with
 *     env zx_mcode=1
 *
 * The data path uses the IDM descriptor rings (IDM base 0x19280000,
 * i.e. NPPT base + 0x280000).  The register programming, descriptor
 * encoding, buffer-pool layout and polling follow the vendor CPU-net
 * data path (idm init 0x57668, tx 0x56dbc, rx poll 0x57374, buffer
 * return 0x57028, descriptor release 0x56f00/0x56f34), relocated into
 * a dynamically allocated DRAM region (malloc pool, see zx_idm_mem_alloc).
 *
 *   TX: queue 1 of the four 1024-entry descriptor queues (queue 0 is
 *       reserved for OAM/OMCI).  The frame is copied into a buffer-pool
 *       slot (0x80 B headroom), the descriptor is filled (word0 = first
 *       frame byte, word1 = 0x0f000000 | len<<1, word2 = 0x400000 |
 *       egress-port<<16) and the queue doorbell is rung (count << 17).
 *       Completions are reclaimed through the 16-bit done counter.
 *
 *   RX: 24 queues of 1024 32-byte descriptors.  The engine is handed a
 *       buffer pool through the big-endian pool tables (registers
 *       0x0104 / 0x0108); it writes each received frame 0x40 B after
 *       the buffer start and fills the descriptor (word0 = buffer
 *       start, word1 = length | flags, byte5 bit6 = jumbo).  The driver
 *       polls the queues through the per-pair count registers
 *       (0x00c4 + 4*(queue/2)), delivers the frame, releases the
 *       descriptor (0x0088 = count | queue<<12) and, once the stack is
 *       done with the frame, returns the buffer to the pool table and
 *       rings the refill doorbell (0x0100 = normal | jumbo<<16).
 *
 * Ring and buffer memory is allocated dynamically from the malloc pool
 * (zx_idm_mem_alloc, ~9.34 MiB, over-aligned to 64 KiB, pinned for the
 * lifetime of the network stack); the pool sits just below the U-Boot
 * runtime image at the top of the 512 MiB DRAM, so the region is high
 * and clear of the low load-address area.
 */

#include <command.h>
#include <env.h>
#include <errno.h>
#include <linux/types.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <malloc.h>
#include <asm/global_data.h>
#include <dm.h>
#include <cpu_func.h>
#include <asm/io.h>
#include <asm/barriers.h>
#include <errno.h>
#include <miiphy.h>
#include <linux/mdio.h>
#include <net.h>
#include <linux/delay.h>
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include "zx279133_ppu_mcode.h"
#include "zx279133_eth.h"
#include "zx279133_2500b.h"

/* ------------------------------------------------------------------- */
/* debug instrumentation (set to 0 for the release build)              */
/* ------------------------------------------------------------------- */

#define ZX_ETH_DEBUG	0

#if ZX_ETH_DEBUG
static u32 dbg_tx_sent;
static u32 dbg_tx_done;
static u32 dbg_rx_fill;
static u32 dbg_rx_deliver;
#endif

/*
 * PPU firmware mode (env zx_mcode): 0 = the SoC's ROM-resident PPU
 * microcode (the factory default), 1 = load the kernel firmware image
 * (mcode_133) into the PPU cluster instruction memory.
 */
static bool zx_ppu_sw_mcode;

void zx_idm_set_sw_mcode(bool on)
{
	zx_ppu_sw_mcode = on;
}

bool zx_idm_sw_mcode(void)
{
	return zx_ppu_sw_mcode;
}

/* ------------------------------------------------------------------- */
/* NPPT packet-processing block                                        */
/* ------------------------------------------------------------------- */

#define ZX_NPPT_BASE		0x19000000UL

/* NPPT global control registers (NPPT_BASE + offset) */
#define ZX_NPPT_SIPC_CFG		0x4000
#define ZX_NPPT_SIPC_SCH_MODE_SW	BIT(2)
#define ZX_NPPT_BUF_SIZE		0x0068
#define ZX_NPPT_BUF_USABLE		0x006c
#define ZX_NPPT_RED_BUF_USABLE	0x20078
#define ZX_NPPT_SOFT_RESET		0x2c0004
#define ZX_NPPT_READY			0x0080

/*
 * Buffer geometry (GREG) values.  The factory bring-up (ROM microcode)
 * and the kernel firmware image use different buffer / runt
 * configurations.
 */
#define ZX_NPPT_BUF_SIZE_FACTORY	0x28000800
#define ZX_NPPT_BUF_USABLE_FACTORY	0x10306583
#define ZX_NPPT_BUF_SIZE_VAL		0x27800940
#define ZX_NPPT_BUF_USABLE_VAL		0x00000781
#define ZX_NPPT_RED_BUF_USABLE_VAL	0x00000781

/* per-MAC handoff ready bits of the NPPT ready register */
#define ZX_NPPT_READY_MASK		0x01fd
#define ZX_NPPT_READY_TRIES		10
#define ZX_NPPT_READY_DELAY_US		1000

/*
 * Route block: the PPU route engine needs its clock enabled (bit 0 of
 * the route clock register) and the PON-route control released through
 * the system-control register (0 = route enabled); the XMAC1 bit of the
 * route control register must stay clear on this board.  Without the
 * clock bit the TX done counter stalls (the descriptors are consumed
 * but the route engine never runs).
 */
#define ZX_NPPT_ROUTE_CLK		0x019c
#define ZX_NPPT_ROUTE_CTRL		0x2438
#define ZX_NPPT_ROUTE_XMAC1		BIT(2)
#define ZX_PON_ROUTE			0x17000080UL

/* Per-MAC NPPT registers (offset from NPPT_BASE, computed from MAC id) */
#define ZX_NPPT_UNI_MODE(mac)		(((mac) + 5) << 2)
#define ZX_NPPT_UNI_MODE_CLR		0x3800000
#define ZX_NPPT_SMAC_RUNT(mac)		(0x34 + (mac) * 4)
#define ZX_NPPT_SMAC_RUNT_MASK		0x40000
#define ZX_NPPT_SMAC6_RUNT		0x4c
#define ZX_NPPT_SMAC6_RUNT_MASK	0x10000
#define ZX_NPPT_XMAC_RUNT(xmac)		(((xmac) + 0x34) << 2)
#define ZX_NPPT_XMAC_RUNT_MASK		0x410

/*
 * Per-port event registers, offset from NPPT_BASE.  The hardware sets
 * bit 0 of the status word when the port enable sequence has been
 * latched; the driver must acknowledge it by writing 1 to the ack word
 * (an ack write with no pending event is ignored by the hardware).
 * Until the ack is written the NPPT holds the port's egress.
 */
#define ZX_NPPT_SOPC_READY(mac)	(0x34000 + 4 * (((mac) + 0xa5) & 0x1ff))
#define ZX_NPPT_SOPC_SEND(mac)		(0x34000 + 4 * (((mac) + 0xac) & 0x1ff))

/* SMAC block: one per GE port, offset = 0x40000 * mac_id */
#define ZX_SMAC_BASE			0x19040000UL
#define ZX_SMAC_STRIDE			0x40000UL

/* SMAC block registers (smac_base + offset) */
#define ZX_SMAC_CFG0			0x000
#define ZX_SMAC_CFG4			0x004
#define ZX_SMAC_CFG8			0x008
#define ZX_SMAC_CFG_B00		0xb00
#define ZX_SMAC_CFG_E0			0x0e0
#define ZX_SMAC_CFG_D00		0xd00
#define ZX_SMAC_CFG_D30		0xd30

/*
 * NPPT per-port egress enable: bit n = logical port n.  The reference
 * brings up every logical port in start() by pulsing its bit (clear,
 * settle, set).
 *
 * Per-port half-duplex indicator: bit n is set iff port n runs
 * half-duplex (cleared for a full-duplex port).  The per-port SMAC
 * configuration and the link state handlers in start() maintain it.
 */
#define ZX_NPPT_PORT_ENABLE		0x192c0004UL
#define ZX_NPPT_PORT_MASK		0x190343f0UL

/*
 * SMAC block configuration word.  The reference writes it both before
 * and after the per-port soft reset (the reset may clobber CFG0).  The
 * low two bits are the port-enable bits, which the link state handlers
 * in start() clear (link down) or restore (link up).
 *
 * CFG0 speed/duplex encoding (bits 15:13): bit13 = full duplex,
 * bit14 = 10M, bit15 = 10/100M (1000M leaves 15:14 clear).
 */
#define ZX_SMAC_PREPARE_WORD		0x00ba2203
/*
 * The word programmed into CFG0 after the per-port soft reset.  It is the
 * prepare word with the two low port-enable bits cleared: the reference
 * leaves the port disabled after reset and lets the link-up handler raise
 * the bits (the 0 -> 3 transition is what latches the port-enable event
 * that the SOPC send-enable path consumes).
 */
#define ZX_SMAC_CONFIGURATION_WORD	0x00ba2200
#define ZX_SMAC_CFG0_DUPLEX		BIT(13)
#define ZX_SMAC_CFG0_SPEED_10M		BIT(14)
#define ZX_SMAC_CFG0_SPEED_10_100M	BIT(15)

/* CPU-side MAC filter registers (offset from NPPT_BASE) */
#define ZX_NPPT_CPU_MAC			0x8300

/* ------------------------------------------------------------------- */
/* NPPT global bring-up: PPU microcode + engine config                 */
/* ------------------------------------------------------------------- */

/* chip identification (the vendor keys several init steps on it) */
#define ZX_CHIP_ID_REG			0x10e00280UL
#define ZX_CHIP_ID_SUB_REG		0x14f1104cUL
#define ZX_CHIP_ID_4425C		0x4425c
#define ZX_CHIP_ID_4425D		0x4425d
#define ZX_CHIP_ID_4425DE		0x4425de

/* TOPCRM (LSP0) chip-specific clock / reset config */
#define ZX_TOPCRM_CFG			0x10e1000cUL

/* PPU (packet processing unit) microcode program interface (0x18000000) */
#define ZX_PPU_BASE			0x18000000UL

/*
 * Cluster instruction staging: while the ready bit is set, a block of
 * four 64-bit instructions is written to the staging registers (high
 * word first) and committed by writing the block index (word index / 4)
 * into the program counter; the engine clears its status bit while it
 * is taking the block.
 */
#define ZX_PPU_CLUSTER_RDY	(ZX_PPU_BASE + 0x090d04)	/* poll bit0 */
#define ZX_PPU_CLUSTER_PC	(ZX_PPU_BASE + 0x090d00)	/* poll bit0 */
#define ZX_PPU_CLUSTER_PC_MASK	0x1fff
#define ZX_PPU_CLUSTER_LO(j)	(ZX_PPU_BASE + 0x090d0c + 8 * (j))
#define ZX_PPU_CLUSTER_HI(j)	(ZX_PPU_BASE + 0x090d10 + 8 * (j))
#define ZX_PPU_CLUSTER_HI_MASK	0x0fffffff

/* cluster control: IKEY response FIFO almost-full config, bits [4:0] */
#define ZX_PPU_IKEY_AFULL		(ZX_PPU_BASE + 0x09043c)
#define ZX_PPU_IKEY_AFULL_MASK	0x1f

/* cluster runtime config: ME table (16 words) + packet-type detail */
#define ZX_PPU_ME_TABLE		(ZX_PPU_BASE + 0x090350)
#define ZX_PPU_ME_WORDS		16
#define ZX_PPU_PKT_TYPE_DETAIL	(ZX_PPU_BASE + 0x09045c)

/*
 * Reorder "block" (duplicate entry) interface: the engine accepts the
 * index / data pair only while its ready bit is set; the data word is
 * masked to 24 bits, the index to 7 bits.
 */
#define ZX_PPU_BLOCK_RDY		(ZX_PPU_BASE + 0x800d0)	/* poll bit0 */
#define ZX_PPU_BLOCK_INDEX		(ZX_PPU_BASE + 0x800d4)
#define ZX_PPU_BLOCK_INDEX_MASK	0x7f
#define ZX_PPU_BLOCK_DATA		(ZX_PPU_BASE + 0x800d8)
#define ZX_PPU_BLOCK_DATA_MASK	0x7fffff

/*
 * PPU advanced clock (AGCLK) control.  Individual engine clients are
 * quiesced by clearing their bit around the accesses that need it; the
 * core (bit 3) is gated off while the microcode image is staged, the
 * parser (bit 1) around SE parser commands, the stat clients (bit 2)
 * around the SE stat / policer windows, and the reorder engine (bit 12)
 * around the block writes.
 */
#define ZX_PPU_AGCLK_CFG		(ZX_PPU_BASE + 0x1c)
#define ZX_PPU_AGCLK_CORE		BIT(3)
#define ZX_PPU_AGCLK_REORDER		BIT(12)
#define ZX_PPU_AGCLK_VALUE_MASK	0x1fff

/*
 * SE (system engine) indirect table windows in the PPS block: the
 * parser command window (one status bit per command class), the stat
 * table writer and the policer (PLCR).  All of them are accessed with
 * the stat-client clock quiesced.
 */
#define ZX_SE_PARSER_STATUS	(ZX_PPU_BASE + 0x40000)
#define ZX_SE_PARSER_CMD	(ZX_PPU_BASE + 0x40004)
#define ZX_SE_PARSER_DATA	(ZX_PPU_BASE + 0x40040)
#define ZX_SE_PARSER_AGE_DEPTH	(ZX_PPU_BASE + 0x400c4)
#define ZX_SE_PARSER_G988_CFG	(ZX_PPU_BASE + 0x400cc)
#define ZX_SE_PLCR_CMD		(ZX_PPU_BASE + 0x58000)
#define ZX_SE_PLCR_ADDR		(ZX_PPU_BASE + 0x58004)
#define ZX_SE_PLCR_DATA		(ZX_PPU_BASE + 0x58008)
#define ZX_SE_PLCR_DATA_RD	(ZX_PPU_BASE + 0x5800c)
#define ZX_SE_STAT_CMD		(ZX_PPU_BASE + 0x58804)
#define ZX_SE_STAT_DATA0	(ZX_PPU_BASE + 0x58808)
#define ZX_SE_STAT_DATA1	(ZX_PPU_BASE + 0x5880c)
#define ZX_SE_STAT_STATUS	(ZX_PPU_BASE + 0x58818)
#define ZX_SE_STAT_RUNTIME	(ZX_PPU_BASE + 0x58520)
#define ZX_SE_STAT_RUNTIME_MASK	0xff

/*
 * SMMU0: the SE / PPU RAM bridge in the PPS block.  A transfer is a
 * 28-bit address plus four data words plus a command; it completes
 * when the RAM-done bit is set.  Data words are latched high word
 * first, and the read result window comes back in the reverse order.
 */
#define ZX_SMMU0_CMD		(ZX_PPU_BASE + 0x48004)
#define ZX_SMMU0_ADDR		(ZX_PPU_BASE + 0x48008)
#define ZX_SMMU0_WDATA		(ZX_PPU_BASE + 0x4800c)
#define ZX_SMMU0_RAM_DONE	(ZX_PPU_BASE + 0x4801c)	/* poll bit0 */
#define ZX_SMMU0_RDATA		(ZX_PPU_BASE + 0x48024)
#define ZX_SMMU0_CMD_READ64	0x08000000
#define ZX_SMMU0_CMD_SE_SDT	0xa8000000
#define ZX_SMMU0_CMD_MASK	0xfffff800
#define ZX_SMMU0_ADDR_MASK	0x0fffffff

/* per-flow fast-stat counters in the PPU RAM (packet / byte pair) */
#define ZX_FAST_STAT_BASE_BLOCK	0x9081
#define ZX_FAST_STAT_ENTRY_STRIDE	64
#define ZX_FAST_STAT_DEPTH	1024

/* per-WANID settings of the PPU init tail */
#define ZX_PPU_WANID_COUNT	32
#define ZX_PPU_WANID_L3_MTU	1996

/* MF extension table (SE ERAM table 50): 64 entries of 128 bits */
#define ZX_PPU_MF_ERAM_BASE_BLOCK	17106

/*
 * PON serdes (GPON upstream) control: the reference brings the PON
 * serdes into its operational mode as the last step of the NPPT init,
 * after the SIPC data path is enabled.
 */
#define ZX_PON_SERDES_BASE		0x16000000UL
#define ZX_PON_SERDES_MODE_CTRL		0x90
#define ZX_PON_SERDES_MODE_CTRL_CLR	0xffff9fff
#define ZX_PON_SERDES_MODE_CTRL_EN	0x4000
#define ZX_PON_SERDES_ACTIVATE0		0x40
#define ZX_PON_SERDES_ACTIVATE0_EN	0x8000

/* engine "ready gate" registers (NPPT_BASE + offset) */
#define ZX_NPPT_BMU_ENABLE		0x3c000
/* 0x19024xxx gate (chip specific) */
#define ZX_NPPT_GATE_CTRL0		0x24014
#define ZX_NPPT_GATE_CTRL1		0x24018
#define ZX_NPPT_GATE_CTRL0_VAL		0x4bb84fa0
#define ZX_NPPT_GATE_DATA		0x24060
#define ZX_NPPT_GATE_DATA_VAL		0x50005000
#define ZX_NPPT_GATE_ARM		0x24000
#define ZX_NPPT_GATE_ARM_VAL		0x1f
#define ZX_NPPT_GATE_STATUS		0x24004
#define ZX_NPPT_GATE_STATUS_VAL		0x1f
#define ZX_NPPT_GATE_TRIES		400
#define ZX_NPPT_GATE_DELAY_US		10
/* 0x19020000 queue-control block (indirect entry writer) */
#define ZX_NPPT_QE_CTRL		0x20004
#define ZX_NPPT_QE_W0		0x20084
#define ZX_NPPT_QE_W1		0x20088
#define ZX_NPPT_QE_WVAL		0x4eff4eff
#define ZX_NPPT_QE_STATUS	0x20018
#define ZX_NPPT_QE_CMD		0x20014
#define ZX_NPPT_QE_D0		0x2001c
#define ZX_NPPT_QE_D1		0x20020
#define ZX_NPPT_QE_D2		0x20024
#define ZX_NPPT_QE_D3		0x20034
#define ZX_NPPT_QE_F0		0x20050
#define ZX_NPPT_QE_F1		0x20064
#define ZX_NPPT_QE_F2		0x20068
#define ZX_NPPT_QE_FVAL		0x1fff
#define ZX_NPPT_QE_ENTRIES	401
/* gate enable */
#define ZX_NPPT_GATE_EN			0x2c000
#define ZX_NPPT_GATE_EN_MASK		0x3000

/* SDET (packet detection) frame config (factory bring-up values) */
#define ZX_NPPT_SDET_CFG0		0x2040
#define ZX_NPPT_SDET_CFG0_VAL		0x0fa0000c
#define ZX_NPPT_SDET_CFG1		0x2044
#define ZX_NPPT_SDET_CFG1_VAL		0x3e80000c

/* SPA (session/flow table) indirect access */
#define ZX_NPPT_SPA_CMD		0x8054
#define ZX_NPPT_SPA_STATUS	0x8058
#define ZX_NPPT_SPA_DATA	0x805c
#define ZX_NPPT_SPA_READ_BIT	0x8000000
#define ZX_NPPT_SPA_CMD_MASK	0x0fffffff
/*
 * SPA auto-gate: while bit 12 is set the engine services its own
 * accesses; manual indirect accesses quiesce it for the duration.
 */
#define ZX_NPPT_SPA_AUTO_GATE	0xb8
#define ZX_NPPT_SPA_AUTO_GATE_BIT	BIT(12)

/*
 * SPA per-port attribute / trap registers (NPPT_BASE + offset).  The
 * per-port attributes live in the SPA memories (memory id = port,
 * address = attribute), the trap eth-type list and trap DMACs are
 * direct registers, and the CPU MAC is published to the ONU MAC slots
 * (memory 0x8300 stride 8: high word = last four bytes, low word =
 * first two bytes in bits 15:8).
 */
#define ZX_NPPT_SPA_ONU_MAC_HI		0x8300
#define ZX_NPPT_SPA_ONU_MAC_LO		0x8304
#define ZX_NPPT_SPA_ONU_STRIDE		0x8
#define ZX_NPPT_SPA_ONU_COUNT		16
#define ZX_NPPT_SPA_TRAP_ETH_TYPE	0x82e4
#define ZX_NPPT_SPA_TRAP_DMAC_HI	0x8398
#define ZX_NPPT_SPA_TRAP_DMAC_LO	0x839c
#define ZX_NPPT_SPA_TRAP_DMAC_COUNT	4
#define ZX_NPPT_SPA_IPV6_CRC_MODE	0x8000
#define ZX_NPPT_SPA_MAC_HI_VALUE	0xffffffff
#define ZX_NPPT_SPA_MAC_LO_VALUE	0x7fff
#define ZX_NPPT_SPA_MAC_LO_MASK	GENMASK(15, 0)

/*
 * LAN-up port / OAM control (NPPT_BASE + 0x10).  The kernel firmware
 * programs the WAN (PON) port 6 in the low field, sets the lan-up
 * enable (bit 3) and all five OAM enables (bits 19:15); the factory
 * bring-up leaves the single OAM enable in bit 14.
 */
#define ZX_NPPT_GLB_LAN_UP		0x10
#define ZX_NPPT_GLB_LAN_UP_MASK		0x107
#define ZX_NPPT_GLB_LAN_UP_VAL		(0x006 | BIT(3) | GENMASK(19, 15))
#define ZX_NPPT_GLB_LAN_UP_FACTORY	0x00004146

/* ISU (ingress switch unit) scheduler (NPPT_BASE + offset) */
#define ZX_NPPT_ISU_CFG			0x10000
#define ZX_NPPT_ISU_INIT_REQ		0x10004
#define ZX_NPPT_ISU_INIT_REQ_MASK	0x7
#define ZX_NPPT_ISU_INIT_REQ_VALUE	0x7
#define ZX_NPPT_ISU_CFG_MASK		0x3
#define ZX_NPPT_ISU_SPA_SP_EN		BIT(1)
#define ZX_NPPT_ISU_DWRR_WEIGHT		0x10040
#define ZX_NPPT_ISU_DWRR_WEIGHT_VALUE	0x01010202
#define ZX_NPPT_ISU_RING_GAP		0x1010c
#define ZX_NPPT_ISU_RING_GAP_MASK	GENMASK(11, 0)
#define ZX_NPPT_ISU_RING_GAP_VALUE	3
#define ZX_NPPT_ODMA_ISU_SP_EN		0x14000
#define ZX_NPPT_ODMA_ISU_SP_EN_BIT	BIT(0)

/* PPU microcode factory image (mcode_133) header + tail tags */
#define ZX_PPU_MCODE_MAGIC		0xffffaaaa
#define ZX_PPU_MCODE_INST_NUM		12288
#define ZX_PPU_MCODE_TAG_PKT_TYPE	0xbdbdbdbd
#define ZX_PPU_MCODE_TAG_DUP		0xcccccccc
#define ZX_PPU_MCODE_TAG_SKIP		0xdddddddd
#define ZX_PPU_MCODE_TAG_VERSION	0xaaaaaaaa
#define ZX_PPU_MCODE_TAG_PORT_FLOW	0xbbbbbbbb

/* SPA memory 64: 512-entry packet-type runtime table */
#define ZX_SPA_MEM_PKT_TYPE		64

/* SPA TPID (TPID / protocol) base */
#define ZX_NPPT_SPA_TPID_BASE		0x8284

/* SMCT (shared memory control table) */
#define ZX_NPPT_SMCT_CTRL		0xc008

/*
 * Global SMAC egress gates, released right after the per-port SMAC
 * configuration: gate A selects the SMAC egress mode (bit 23) under
 * the reference mask, gate B clears the GE egress-pair bits 19:18,
 * and the TOPCRM bit 16 releases the SMAC clock / enable gate.
 */
#define ZX_NPPT_EGRESS_GATE_A		0x0024
#define ZX_NPPT_EGRESS_GATE_A_VAL	0x800000
#define ZX_NPPT_EGRESS_GATE_A_MASK	0xfc7fffff
#define ZX_NPPT_EGRESS_GATE_B		0x0030
#define ZX_NPPT_EGRESS_GATE_B_CLR	0xfff9ffff
#define ZX_TOPCRM_SMAC_GATE_BIT		0x10000
#define ZX_TOPCRM_SMAC_GATE_CLR		0xfffeffff

/*
 * SE core session-description-table layout: { sdt no, type, a, b }.
 * Type 1/5/7 allocate ERAM (a = mode, b = entry count), type 3 is a
 * hash table (a = key length, b = table flags), type 2 a plain table
 * and type 4 a stat table (b bits 31:5 = stat mode, a = depth).
 */
static const u32 zx_core_sdt_info[][4] = {
	{ 0x0,  1, 0x3, 0x1000 },  { 0x1,  1, 0x3, 0x1 },
	{ 0x37, 1, 0x3, 0x1 },     { 0x2,  1, 0x3, 0x20 },
	{ 0x14, 1, 0x3, 0x20 },    { 0x15, 1, 0x3, 0x20 },
	{ 0x19, 1, 0x2, 0x20 },    { 0x40, 1, 0x3, 0x20 },
	{ 0x41, 1, 0x3, 0x20 },    { 0x42, 1, 0x3, 0x20 },
	{ 0x2e, 5, 0x3, 0x100 },   { 0x2f, 5, 0x3, 0x100 },
	{ 0x32, 1, 0x3, 0x40 },    { 0x3,  1, 0x1, 0x4000 },
	{ 0x4,  1, 0x7, 0x2000 },  { 0x8,  1, 0x0, 0x10000 },
	{ 0x16, 1, 0x3, 0x20 },    { 0x18, 1, 0x3, 0x20 },
	{ 0xf,  1, 0x3, 0x20 },    { 0x10, 1, 0x3, 0x20 },
	{ 0x11, 1, 0x3, 0x20 },    { 0x27, 1, 0x6, 0x400 },
	{ 0x6,  1, 0x3, 0x40 },    { 0x28, 1, 0x2, 0x40 },
	{ 0x29, 1, 0x3, 0x20 },    { 0x2a, 1, 0x3, 0x20 },
	{ 0x2c, 1, 0x3, 0x1000 },  { 0x44, 1, 0x3, 0x20 },
	{ 0x45, 1, 0x3, 0x20 },    { 0x46, 1, 0x3, 0x20 },
	{ 0x9,  3, 0x8, 0x64 },    { 0xa,  3, 0xa, 0x94 },
	{ 0xb,  3, 0x22, 0xd4 },   { 0xd,  3, 0x30, 0xd8 },
	{ 0xe,  3, 0x10, 0xed },   { 0x2b, 3, 0x10, 0xb8 },
	{ 0x43, 3, 0x30, 0xd8 },   { 0x2d, 3, 0x2, 0x40 },
	{ 0x1e, 3, 0x6, 0x1000054 }, { 0x33, 3, 0x6, 0x54 },
	{ 0x21, 3, 0x4, 0x44 },    { 0x24, 3, 0x4, 0x40 },
	{ 0xc,  3, 0x8, 0x45 },    { 0x13, 3, 0x4, 0x41 },
	{ 0x1a, 4, 0x1, 0x60000000 }, { 0x1b, 4, 0xc0, 0x40000000 },
	{ 0x1c, 4, 0x40, 0x40000000 }, { 0x1d, 4, 0x800, 0x40000000 },
	{ 0x38, 4, 0x80, 0x40000000 }, { 0x3b, 4, 0x40, 0x40000000 },
	{ 0x3c, 4, 0x40, 0x40000000 }, { 0x3d, 4, 0x40, 0x40000000 },
	{ 0x3e, 4, 0x800, 0x40000000 }, { 0x3f, 4, 0x800, 0x40000000 },
	{ 0x1f, 4, 0xc, 0x20000000 }, { 0x20, 4, 0x2, 0x40000000 },
	{ 0x22, 4, 0x88, 0x20000000 }, { 0x23, 4, 0x22, 0x40000000 },
	{ 0x25, 4, 0x20, 0x40000000 }, { 0x26, 4, 0x10, 0x20000000 },
	{ 0x12, 4, 0x8, 0x20000000 }, { 0x31, 4, 0x8, 0x20000000 },
	{ 0x64, 1, 0x2, 0x1 },     { 0x65, 1, 0x3, 0x21 },
	{ 0x66, 1, 0x1, 0x40 },    { 0x67, 1, 0x2, 0x4b0 },
	{ 0x68, 1, 0x1, 0x40 },
	{ 0x6e, 3, 0x6, 0x88 },    { 0x6b, 3, 0x4, 0x45 },
	{ 0x6f, 3, 0x4, 0x44 },
	{ 0x69, 4, 0xa0, 0x40000000 },
};

/* ERAM entry width per SDT mode (indexed by mode & 7) */
static const u32 zx_se_sdt_bit_len[8] = {
	1, 32, 64, 128, 2, 4, 8, 16
};

/*
 * Factory runtime SE table contents (P2P-mode app values the microcode
 * reads directly): the 64-entry port table (sdt 6, entry 4) and the
 * sdt 0x10 runtime blocks.
 */
static const struct {
	u32 blk, w0, w1, w2, w3;
} zx_se_runtime_tabs[] = {
	{ 22898 + 4, 0x54145414, 0x58185414, 0x581a4014, 0x581a581a },
	{ 23026 + 1, 0xffff0140, 0x7801ffff, 0, 0 },
	{ 23026 + 2, 0xffff0140, 0x7801ffff, 0, 0 },
	{ 23026 + 3, 0xffff0140, 0x7801ffff, 0, 0 },
	{ 23026 + 4, 0xffff0140, 0x7801ffff, 0, 0 },
	{ 23026 + 5, 0xffff0140, 0x7801ffff, 0, 0 },
	{ 23026 + 6, 0x00000040, 0, 0, 0 },
	{ 23026 + 7, 0xffff0140, 0x7801ffff, 0, 0 },
	{ 23026 + 8, 0, 0, 0, 0x80000000 },
};

/* GEPHY clause-22 registers (on MDIO0, address 0x0a + mac_id) */
#define ZX_GEPHY_MDIO_ADDR0		0x0a
#define ZX_GEPHY_REG_BMCR		0x00
#define ZX_GEPHY_REG_STATUS		0x1a	/* reg26: link/speed/duplex */
#define ZX_GEPHY_REG_30			0x1e

#define ZX_GEPHY_ENABLE_BIT		BIT(11)	/* cleared = enabled */

#define ZX_GEPHY_STATUS_LINK		BIT(6)
#define ZX_GEPHY_STATUS_DUPLEX		BIT(7)
#define ZX_GEPHY_STATUS_SPEED_MASK	GENMASK(9, 8)

/* speed codes carried in reg26 bits 9:8 */
#define ZX_GEPHY_SPEED_10		0
#define ZX_GEPHY_SPEED_100		1
#define ZX_GEPHY_SPEED_1000		2

/* per-port soft-reset pulse width (us) */
#define ZX_NPPT_RESET_US		400
/* GEPHY link re-detection settle time (us) */
#define ZX_GEPHY_LINK_SETTLE_US		429500
/*
 * port-event poll: the reference polls the per-MAC status bit up to
 * 10 times with a ~4.3 ms settle between polls, then writes the
 * send-enable register regardless.  Matched here (10 x 4.3 ms).
 */
#define ZX_SOPC_READY_TRIES		10
#define ZX_SOPC_READY_DELAY_US		4300

/* ------------------------------------------------------------------- */
/* IDM descriptor / DMA engine (NPPT_BASE + 0x280000)                  */
/* ------------------------------------------------------------------- */

/*
 * Ring / buffer memory in DRAM.  The layout mirrors the vendor CPU-net
 * memory map (the vendor placed it at 0xb0000000; an earlier local build
 * used a fixed 0x90000000).  The region is now allocated dynamically from
 * the malloc pool (zx_idm_mem_alloc) so the base is not hard-coded and the
 * rings stay clear of the low DRAM / load-address region:
 *
 *   [normal pool table   4096 x 4 B]   <- register 0x0104
 *   [jumbo pool table    4096 x 4 B]   <- register 0x0108
 *   [TX queues 0-3       4 x 1024 x 32 B] <- register 0x0004 (region
 *       base; queue 1 = region + 0x8000 is the data TX queue)
 *   [RX descriptors      24 x 32 KB]   <- register 0x0008
 *   [normal buffer pool  1024 x 0x900 B]   (TX egress reuses these slots)
 *   [reserved            1024 x 0x900 B]
 *   [jumbo buffer pool   256 x 0x3f00 B]
 */
/*
 * The base is a single runtime global: the rings are one global set for the
 * whole SoC (shared by the GE and 2.5G data paths).  Every segment macro
 * below derives from it; all uses are runtime DMA addresses, never
 * compile-time constants.
 */
static phys_addr_t zx_idm_base;
#define ZX_IDM_MEM_BASE	zx_idm_base

#define ZX_IDM_NORMAL_TABLE	(ZX_IDM_MEM_BASE + 0x000000)
#define ZX_IDM_JUMBO_TABLE	(ZX_IDM_MEM_BASE + 0x004000)
#define ZX_IDM_TX_RING		(ZX_IDM_MEM_BASE + 0x008000)
#define ZX_IDM_RX_DESC		(ZX_IDM_MEM_BASE + 0x028000)
#define ZX_IDM_RX_POOL		(ZX_IDM_MEM_BASE + 0x0E8000)
#define ZX_IDM_TX_POOL		(ZX_IDM_MEM_BASE + 0x328000)
#define ZX_IDM_JUMBO_POOL	(ZX_IDM_MEM_BASE + 0x568000)
#define ZX_IDM_MEM_END		(ZX_IDM_JUMBO_POOL + \
				 (u32)ZX_IDM_JB_BUFS * ZX_IDM_JB_STRIDE)

#define ZX_IDM_RX_DEPTH		1024	/* descriptors per RX queue */
#define ZX_IDM_DESC_SIZE		32	/* bytes per descriptor */
#define ZX_IDM_RX_DESC_SZ		((u32)ZX_IDM_RX_QUEUES * \
					 (u32)ZX_IDM_RX_DEPTH * ZX_IDM_DESC_SIZE)

#define ZX_IDM_TX_DEPTH		1024	/* descriptors per TX ring */
#define ZX_IDM_TX_DESC_SZ		((u32)ZX_IDM_TX_DEPTH * ZX_IDM_DESC_SIZE)

/* pool tables: 4096 slots each (the engine pops from slot 0, returned
 * buffers are written from slot ZX_IDM_INIT_BUFS onward, wrapping) */
#define ZX_IDM_TABLE_SLOTS		4096
#define ZX_IDM_TABLE_SZ		((u32)ZX_IDM_TABLE_SLOTS * 4)

/* buffer pool geometry */
#define ZX_IDM_RX_BUFS		ZX_IDM_TABLE_SLOTS / 4	/* 1024 normal */
#define ZX_IDM_JB_BUFS		256	/* jumbo */
#define ZX_IDM_INIT_JB_BUFS	256	/* jumbo slots filled at init */
#define ZX_IDM_BUF_STRIDE	0x900	/* normal buffer stride */
#define ZX_IDM_JB_STRIDE	0x3f00	/* jumbo buffer stride */
#define ZX_IDM_RX_HEADROOM	0x40	/* space before the RX frame */
#define ZX_IDM_TX_HEADROOM	0x80	/* space before the TX frame */
#define ZX_IDM_RX_FRAME_MAX	(ZX_IDM_BUF_STRIDE - ZX_IDM_RX_HEADROOM)

/*
 * Egress NPPT logical port for LAN frames.  The SoC port model: SMAC n
 * is NPPT port n + 1, so the egress port for a GE port is mac_id + 1
 * (the factory egress port byte for SMAC3 is 0x4).  The kernel-firmware
 * (mcode) path instead uses the mainline LAN/WAN ports 5 / 6; that is
 * selected via the zx_outport environment when the firmware mode is on.
 */
#define ZX_IDM_TX_PORT_LAN	5
#define ZX_IDM_TX_PORT_WAN	6
#define ZX_IDM_TX_PORT_DEFAULT(mac)	((mac) + 1)

/*
 * TX descriptor encoding (reference CPU-TX path):
 *
 *   word0 = the frame start: the reference descriptor points directly at
 *           the first frame byte, so word0 = slot start + 0x80 (the
 *           headroom the engine expects); the factory (ROM) variant
 *           instead points at the slot start and carries the 0x80
 *           offset in word1 byte 6
 *   word1 = 0x0f000000 | (length << 1)
 *           (0x0f = TX selector in bits 31:24, the frame length doubled
 *            in bits 7:0)
 *   word2 = 0x400000 | (egress port << 16)
 *           (bit 22 = CPU-TX egress flag, the egress port in bits
 *            21:16, i.e. byte 10 of the 32-byte descriptor)
 *   word3..word7 = 0 (the word at offset 16 carries a queue/port select
 *           only on the non-CPU TX paths, e.g. port << 26)
 *
 * followed by a data-synchronization barrier and the per-ring doorbell
 * (count << 17).
 */
#define ZX_IDM_TX_WORD1_BASE	0x0f000000
#define ZX_IDM_TX_WORD2_FLAG	0x00400000	/* bit 22: CPU-TX egress */
#define ZX_IDM_TX_WORD2_PORTSHIFT	16	/* egress port in bits 21:16 */

/*
 * TX descriptor encoding of the SoC's ROM-resident PPU microcode (the
 * factory bring-up state).  The factory path egresses through queue 0
 * and a dedicated single-slot TX buffer pool; its descriptor words are
 * laid out differently from the kernel-firmware (software-microcode)
 * path:
 *
 *   word0 = TX buffer-pool slot start
 *   word1 = 0x0f800000 | (length << 1)
 *           (0x0f = TX selector, byte 6 fixed at 0x80 = the frame
 *            offset from the slot start, the doubled frame length in
 *            bytes 5:4 - the same low-16 field as the
 *            software-microcode variant)
 *   word2 = (egress port | 0x40) << 16
 *           (byte 10: the 6-bit egress port in word2 bits 21:16, the
 *            factory CPU-TX flag at word2 bit 22)
 *   word3..word6 = 0
 *
 * followed by the queue-0 doorbell (count << 17).
 */
#define ZX_IDM_ROM_TX_QUEUE		0	/* factory egress queue */
#define ZX_IDM_ROM_TX_RING		(ZX_IDM_TX_RING + \
					ZX_IDM_TX_Q_STRIDE * ZX_IDM_ROM_TX_QUEUE)
#define ZX_IDM_ROM_TX_DOORBELL	0x0080	/* queue 0 doorbell */
#define ZX_IDM_ROM_TX_DONE		0x0084	/* queue 0 done counter */
#define ZX_IDM_ROM_TX_WORD1_BASE	0x0f800000
#define ZX_IDM_ROM_TX_WORD2_FLAG	0x40	/* byte 10: factory CPU-TX flag */
/*
 * The factory TX pool (ZX_IDM_TX_POOL) holds this many 0x900 B slots; one
 * slot per in-flight frame, rotating.  64 slots leave room to the jumbo
 * pool (ZX_IDM_JUMBO_POOL) and are far beyond the PPU
 * pipeline depth, so a slot is never overwritten while the engine still
 * reads it.  The reference factory path rotates the same way across its
 * 1024-slot pool.
 */
#define ZX_IDM_ROM_TX_SLOTS		64

/*
 * CPU-TX hardware queues: the microcode routes data traffic through
 * queue 1 (queue 0 is reserved for OAM/OMCI).  Queue n > 0 doorbell =
 * 4 * (n + 39), done counter = 4 * (n + 42); queue 0 uses 0x0080/0x0084.
 * The descriptor regions are one contiguous area per 1024 descriptors
 * (0x8000 B), addressed from the single TX-region base register.
 */
#define ZX_IDM_TX_QUEUE			1	/* data TX queue */
#define ZX_IDM_TX_Q_STRIDE		0x8000	/* one queue region */
#define ZX_IDM_TX_DATA_RING		(ZX_IDM_TX_RING + \
					ZX_IDM_TX_Q_STRIDE * ZX_IDM_TX_QUEUE)
#define ZX_IDM_TX_DOORBELL	0x00a0	/* queue 1 doorbell */
#define ZX_IDM_TX_DONE		0x00ac	/* queue 1 done counter */
#define ZX_IDM_TX_DOORBELL_VAL	(1 << 17)	/* one descriptor */

/* descriptor release / buffer refill doorbells */
#define ZX_IDM_RX_RELEASE	0x0088	/* count | queue << 12 */
#define ZX_IDM_RX_RELEASE_BUSY	BIT(31)
#define ZX_IDM_RX_RELEASE_TRIES	20
#define ZX_IDM_REFILL		0x0100	/* normal | jumbo << 16 */
#define ZX_IDM_REFILL_JUMBO_SHIFT	16

/* per-pair RX count registers: 0x00c4 + 4*(queue/2); odd queue = high 16
 * bits, even queue = low 16 bits */
#define ZX_IDM_RX_COUNT_REG(queue)	(0x00c4 + 4 * ((queue) >> 1))
#define ZX_IDM_RX_COUNT_HI	0xffff0000
#define ZX_IDM_RX_COUNT_LO	0x0000ffff

/* no-packet polling pause (us) */
#define ZX_IDM_RX_POLL_DELAY_US	100

struct zx_idm_desc {
	__le32 address;	/* buffer start (RX) / pool slot start (TX) */
	__le32 length_flags;
	__le32 metadata[6];
};

/* ------------------------------------------------------------------- */
/* private data                                                        */
/* ------------------------------------------------------------------- */

struct zx_gephy_eth_priv {
	phys_addr_t	smac_base;
	int		mac_id;
	int		gephy_addr;
	struct udevice *mdio;
	bool		nppt_ready;
	int		link_speed;
	int		link_duplex;

	/* IDM data plane: the global rings, this port's software indices */
	struct zx_idm_session idm;
};

/* ------------------------------------------------------------------- */
/* MDIO access (clause-22, through the DM MDIO0 bus)                  */
/* ------------------------------------------------------------------- */

static int zx_gephy_mdio_read(struct zx_gephy_eth_priv *priv, int reg)
{
	const struct mdio_ops *ops = device_get_ops(priv->mdio);

	return ops->read(priv->mdio, priv->gephy_addr, MDIO_DEVAD_NONE, reg);
}

static int zx_gephy_mdio_write(struct zx_gephy_eth_priv *priv, int reg,
			       u16 val)
{
	const struct mdio_ops *ops = device_get_ops(priv->mdio);

	return ops->write(priv->mdio, priv->gephy_addr, MDIO_DEVAD_NONE,
			  reg, val);
}

/*
 * GEPHY PHY-level RX counters (board-local): the frame counter is a
 * 32-bit value selected through the clause-22 register-16 window and
 * read back from register 17 (high then low half); register 20 holds
 * the RX CRC-error count.  Non-zero here means frames physically
 * reached this PHY regardless of the CPU RX data path.
 */
#if ZX_ETH_DEBUG
static void zx_gephy_rx_stats(struct zx_gephy_eth_priv *priv)
{
	u32 hi, lo, crc;

	zx_gephy_mdio_write(priv, 16, 0x9409);
	hi = zx_gephy_mdio_read(priv, 17);
	zx_gephy_mdio_write(priv, 16, 0x940a);
	lo = zx_gephy_mdio_read(priv, 17);
	crc = zx_gephy_mdio_read(priv, 20);

	printf("zx279133-eth: dbg GEPHY 0x%02x rx_frames=%u rx_crc_err=%u\n",
	       priv->gephy_addr, ((u32)hi << 16) | lo, crc);
}
#endif /* ZX_ETH_DEBUG */

/* ------------------------------------------------------------------- */
/* NPPT global bring-up (runs once)                                    */
/* ------------------------------------------------------------------- */

/*
 * Poll a bit field of a status register until it reaches the wanted
 * level.  A 1 us tick for up to 1000 iterations (1 ms) comfortably
 * covers the slowest hardware turn-around in the engine.
 */
static bool zx_poll_bit_at(phys_addr_t reg, u32 mask, bool want_set)
{
	unsigned int i;

	for (i = 0; i < 1000; i++) {
		if (!!(readl(reg) & mask) == want_set)
			return true;
		udelay(1);
	}
	return false;
}

static bool zx_poll_bit(phys_addr_t reg, bool want_set)
{
	return zx_poll_bit_at(reg, 1, want_set);
}

/*
 * SPA (session / flow table) indirect access.  The engine is addressed
 * through three registers: a command word (20-bit address in the low
 * bits, 8-bit memory id at bits 27:20, a read flag at bit 27), a
 * status bit (bit 0) and a data word.  The command word is
 * read-modify-written so the high command-class bits survive, and the
 * auto-gate (bit 12 of 0xb8) is quiesced while a manual access is in
 * flight so the engine's own transactions cannot interleave.  A read
 * first waits for the status bit, issues the command and waits for the
 * status bit again; a write waits for the status bit, issues the
 * command and then stores the data.
 */
static u32 zx_spa_gate_save(void)
{
	u32 gate = readl(ZX_NPPT_BASE + ZX_NPPT_SPA_AUTO_GATE);

	if (gate & ZX_NPPT_SPA_AUTO_GATE_BIT)
		writel(gate & ~ZX_NPPT_SPA_AUTO_GATE_BIT,
		       ZX_NPPT_BASE + ZX_NPPT_SPA_AUTO_GATE);
	return gate & ZX_NPPT_SPA_AUTO_GATE_BIT;
}

static void zx_spa_gate_restore(u32 gate)
{
	if (gate)
		writel(readl(ZX_NPPT_BASE + ZX_NPPT_SPA_AUTO_GATE) |
		       ZX_NPPT_SPA_AUTO_GATE_BIT,
		       ZX_NPPT_BASE + ZX_NPPT_SPA_AUTO_GATE);
}

int zx_spa_read(u32 table, u32 idx, u32 *val)
{
	phys_addr_t base = ZX_NPPT_BASE;
	u32 gate, cmd;

	gate = zx_spa_gate_save();
	if (!zx_poll_bit(base + ZX_NPPT_SPA_STATUS, true)) {
		zx_spa_gate_restore(gate);
		return -ETIMEDOUT;
	}
	cmd = readl(base + ZX_NPPT_SPA_CMD);
	writel((cmd & ~ZX_NPPT_SPA_CMD_MASK) |
	       ZX_NPPT_SPA_READ_BIT | (table << 20) | idx,
	       base + ZX_NPPT_SPA_CMD);
	if (!zx_poll_bit(base + ZX_NPPT_SPA_STATUS, true)) {
		zx_spa_gate_restore(gate);
		return -ETIMEDOUT;
	}
	*val = readl(base + ZX_NPPT_SPA_DATA);
	zx_spa_gate_restore(gate);
	return 0;
}

int zx_spa_write(u32 table, u32 idx, u32 val)
{
	phys_addr_t base = ZX_NPPT_BASE;
	u32 gate, cmd;

	gate = zx_spa_gate_save();
	if (!zx_poll_bit(base + ZX_NPPT_SPA_STATUS, true)) {
		zx_spa_gate_restore(gate);
		return -ETIMEDOUT;
	}
	cmd = readl(base + ZX_NPPT_SPA_CMD);
	writel((cmd & ~ZX_NPPT_SPA_CMD_MASK) | (table << 20) | idx,
	       base + ZX_NPPT_SPA_CMD);
	writel(val, base + ZX_NPPT_SPA_DATA);
	zx_spa_gate_restore(gate);
	return 0;
}

/*
 * The chip id is the raw value of 0x10e00280, with one refinement the
 * vendor applies: a chip that reports 0x4425d but whose sub-register
 * field (bits 23:20 of 0x14f1104c) reads 2 is kept as 0x4425d, while
 * everything else normalises to 0x4425de.  The init steps below key on
 * the normalised id.
 */
static u32 zx_nppt_chip_id(void)
{
	u32 id = readl(ZX_CHIP_ID_REG);
	u32 sub;

	dsb();
	sub = (readl(ZX_CHIP_ID_SUB_REG) >> 20) & 0xf;
	dsb();

	if (id == ZX_CHIP_ID_4425D && sub == 2)
		return ZX_CHIP_ID_4425D;
	return ZX_CHIP_ID_4425DE;
}

/*
 * TOPCRM chip-specific clock / reset configuration.  For the 0x4425c
 * family a couple of bits are set; for the 0x4425d / 0x4425de family a
 * read-modify-write both clears and sets a fixed bit pattern.
 *
 * The reference-clock select pair (bits 9:8 of 0x10e1000c) must be "10"
 * (bit9=1, bit8=0) whenever bit24 is cleared: the "01" combination is
 * invalid and makes the SoC reset itself.  A plain read-modify-write
 * would keep the pair from the current value, which on a cold boot is
 * "01" (0x07713177) - producing the invalid 0x06713177 and resetting
 * the SoC.  Clear bit8 in the mask and set bit9 in the OR value so the
 * pair is always "10", regardless of the starting state.  The result
 * (0x06713277) is the board reference value.
 */
static int zx_nppt_topcrm(void)
{
	phys_addr_t reg = ZX_TOPCRM_CFG;
	u32 old;
	u32 id = zx_nppt_chip_id();

	if (id == ZX_CHIP_ID_4425C) {
		old = readl(reg);
		writel(old | 0x33, reg);
		return 0;
	}

	old = readl(reg);
	writel((old & 0xf88ffe88) | 0x06700277, reg);
	return 0;
}

/*
 * One queue-control entry write: wait for the block to be ready (bit0 of
 * 0x19020018), then issue the command word (mode at bits 31:22, entry
 * index in the low 16 bits) and the four data words.
 */
static int zx_nppt_qentry(u32 idx, const u32 *data, u32 mode)
{
	phys_addr_t base = ZX_NPPT_BASE;

	if (!zx_poll_bit(base + ZX_NPPT_QE_STATUS, true))
		return -ETIMEDOUT;

	writel(((mode & 0x3f) << 22) | (idx & 0xffff),
	       base + ZX_NPPT_QE_CMD);
	writel(data[3], base + ZX_NPPT_QE_D3);
	writel(data[2], base + ZX_NPPT_QE_D2);
	writel(data[1], base + ZX_NPPT_QE_D1);
	writel(data[0], base + ZX_NPPT_QE_D0);
	return 0;
}

/*
 * Engine ready-gate: the vendor disables the BMU, programs the 0x19024xxx
 * gate for the chip, then writes the 0x19020000 queue-control table (401
 * entries in two passes, a 56-entry re-write, and one extra entry for the
 * 0x4425d/de family), before setting the gate enable bits and clearing the
 * tail register.  Runs before the PPU microcode load.
 */
static int zx_nppt_gate_check(void)
{
	phys_addr_t base = ZX_NPPT_BASE;
	u32 chip = zx_nppt_chip_id();
	u32 buf[4] = { 0, 0, 0, 0 };
	u32 i;
	int ret;

	writel(0, base + ZX_NPPT_BMU_ENABLE);

	writel(ZX_NPPT_GATE_CTRL0_VAL, base + ZX_NPPT_GATE_CTRL0);
	writel(0, base + ZX_NPPT_GATE_CTRL1);

	if (chip == ZX_CHIP_ID_4425C) {
		writel(0x5000, base + ZX_NPPT_GATE_DATA);
		writel(0xf, base + ZX_NPPT_GATE_ARM);
	} else if (chip == ZX_CHIP_ID_4425D || chip == ZX_CHIP_ID_4425DE) {
		writel(ZX_NPPT_GATE_DATA_VAL, base + ZX_NPPT_GATE_DATA);
		writel(ZX_NPPT_GATE_ARM_VAL, base + ZX_NPPT_GATE_ARM);
	} else {
		return -ENODEV;
	}

	for (i = 0; i < ZX_NPPT_GATE_TRIES; i++) {
		if ((readl(base + ZX_NPPT_GATE_STATUS) &
		     ZX_NPPT_GATE_STATUS_VAL) == ZX_NPPT_GATE_STATUS_VAL)
			break;
		udelay(ZX_NPPT_GATE_DELAY_US);
	}
	if (i == ZX_NPPT_GATE_TRIES)
		return -ETIMEDOUT;

	writel(4, base + ZX_NPPT_QE_CTRL);
	writel(ZX_NPPT_QE_WVAL, base + ZX_NPPT_QE_W0);
	writel(ZX_NPPT_QE_WVAL, base + ZX_NPPT_QE_W1);

	/* two full passes over the 401-entry table, data = 0, mode 0 then 2 */
	for (i = 0; i < ZX_NPPT_QE_ENTRIES; i++) {
		ret = zx_nppt_qentry(i, buf, 0);
		if (ret)
			return ret;
	}
	for (i = 0; i < ZX_NPPT_QE_ENTRIES; i++) {
		ret = zx_nppt_qentry(i, buf, 2);
		if (ret)
			return ret;
	}

	/* entries 320..375 re-written with 0x200000b0 in data word 0 */
	buf[0] = 0x200000b0;
	for (i = 320; i <= 375; i++) {
		ret = zx_nppt_qentry(i, buf, 2);
		if (ret)
			return ret;
	}

	/* the 0x4425d/de family gets one extra entry (384) */
	if (chip == ZX_CHIP_ID_4425D || chip == ZX_CHIP_ID_4425DE) {
		ret = zx_nppt_qentry(384, buf, 2);
		if (ret)
			return ret;
	}

	writel(ZX_NPPT_QE_FVAL, base + ZX_NPPT_QE_F0);
	writel(ZX_NPPT_QE_FVAL, base + ZX_NPPT_QE_F1);
	writel(ZX_NPPT_QE_FVAL, base + ZX_NPPT_QE_F2);

	writel(readl(base + ZX_NPPT_GATE_EN) | ZX_NPPT_GATE_EN_MASK,
	       base + ZX_NPPT_GATE_EN);

	return 0;
}

/* ------------------------------------------------------------------- */
/* PPU factory microcode + SE engine tables (0x18000000)              */
/* ------------------------------------------------------------------- */

/* SE ERAM / hash / multi-hash allocator state (single device) */
static u32 zx_se_multi_idx_map;
static u32 zx_se_hash_id_map[4];
static bool zx_se_age_done;

/*
 * SMMU0 (SE / PPU RAM bridge): a transfer is a 28-bit address plus four
 * data words plus a command.  The bridge is shared with the engine's own
 * stat traffic, so while only its clock (AGCLK bit 0) is running it is
 * quiesced for the transfer.  The address and command registers keep
 * their high bits, data words are latched high word first, the result
 * window comes back in the reverse word order, and the transfer is
 * accepted only while the RAM-done bit is set.
 */
static bool zx_smmu0_wait(void)
{
	return zx_poll_bit_at(ZX_SMMU0_RAM_DONE, 0x3, true);
}

static int zx_smmu0_xfer(u32 addr_ind, u32 *data, bool read, u32 cmd)
{
	u32 agclk = readl(ZX_PPU_AGCLK_CFG) & ZX_PPU_AGCLK_VALUE_MASK;
	u32 reg;
	int i, ret;

	if (agclk == 1)
		writel(readl(ZX_PPU_AGCLK_CFG) & ~BIT(0),
		       ZX_PPU_AGCLK_CFG);

	if (!zx_smmu0_wait()) {
		ret = -ETIMEDOUT;
		goto out;
	}

	reg = readl(ZX_SMMU0_ADDR);
	writel((addr_ind & ZX_SMMU0_ADDR_MASK) |
	       (reg & ~ZX_SMMU0_ADDR_MASK),
	       ZX_SMMU0_ADDR);

	if (!read) {
		for (i = ZX_SMMU0_WORDS - 1; i >= 0; i--)
			writel(data[i], ZX_SMMU0_WDATA + 4 * i);
	}

	reg = readl(ZX_SMMU0_CMD);
	writel((cmd & ZX_SMMU0_CMD_MASK) | (reg & ~ZX_SMMU0_CMD_MASK),
	       ZX_SMMU0_CMD);

	if (read) {
		if (!zx_smmu0_wait()) {
			ret = -ETIMEDOUT;
			goto out;
		}
		for (i = 0; i < ZX_SMMU0_WORDS; i++)
			data[i] = readl(ZX_SMMU0_RDATA +
					4 * (ZX_SMMU0_WORDS - 1 - i));
	}
	ret = 0;
out:
	if (agclk == 1)
		writel(readl(ZX_PPU_AGCLK_CFG) | BIT(0),
		       ZX_PPU_AGCLK_CFG);
	return ret;
}

int zx_smmu0_write(u32 addr_ind, const u32 *data, u32 cmd)
{
	return zx_smmu0_xfer(addr_ind, (u32 *)data, false, cmd);
}

int zx_smmu0_read(u32 addr_ind, u32 *data, u32 cmd)
{
	return zx_smmu0_xfer(addr_ind, data, true, cmd);
}

/*
 * Per-flow fast-stat counter: a 64-bit SMMU0 read of one entry returns
 * the selected counter in words 2 and 3.  flow n uses the even index
 * (packets) and odd index (bytes).
 */
#if ZX_ETH_DEBUG
static int zx_ppu_fast_stat_read(u32 index, u64 *counter)
{
	u32 data[ZX_SMMU0_WORDS];
	int ret;

	ret = zx_smmu0_read((ZX_FAST_STAT_BASE_BLOCK << 7) +
			   index * ZX_FAST_STAT_ENTRY_STRIDE,
			   data, ZX_SMMU0_CMD_READ64);
	if (ret)
		return ret;
	*counter = (u64)data[3] << 32 | data[2];
	return 0;
}
#endif /* ZX_ETH_DEBUG */

/*
 * Board-local IDM / NPPT hardware counters (cumulative since boot).  The
 * reference diagnostic reads these from the NPPT block; the key egress
 * signals are the CPU-packets-sent-to-SIPC count and the CPU-TX-descriptor
 * accept counts.
 */
#define ZX_IDM_CNT_CPU_RX_PKTS		0x180	/* cpu pkts recv from DMA */
#define ZX_IDM_CNT_AXI_RD		0x198	/* hi16 read req / lo16 read ack */
#define ZX_IDM_CNT_AXI_WR		0x19c	/* hi16 write req / lo16 write ack */
#define ZX_IDM_CNT_CPU_TX_PKTS		0x194	/* cpu pkts sent to SIPC */
#define ZX_IDM_CNT_CPU_TX_DESC		0x1d8	/* hi16 err / lo16 correct */
#define ZX_IDM_CNT_BP_WR		0x1f8	/* hi16 bp write req / lo16 ack */
#define ZX_IDM_CNT_SMCT_PKT		0x208	/* pkts received from smct */

#if ZX_ETH_DEBUG
static void zx_idm_tx_counters(void)
{
	u32 desc = readl(ZX_IDM_BASE + ZX_IDM_CNT_CPU_TX_DESC);
	u32 rdx = readl(ZX_IDM_BASE + ZX_IDM_CNT_AXI_RD);
	u32 wdx = readl(ZX_IDM_BASE + ZX_IDM_CNT_AXI_WR);
	u32 bpx = readl(ZX_IDM_BASE + ZX_IDM_CNT_BP_WR);

	printf("zx279133-eth: dbg IDM: tx_sipc=%u tx_desc err=%u ok=%u cpu_rx=%u\n",
	       readl(ZX_IDM_BASE + ZX_IDM_CNT_CPU_TX_PKTS),
	       desc >> 16, desc & 0xffff,
	       readl(ZX_IDM_BASE + ZX_IDM_CNT_CPU_RX_PKTS));
	printf("zx279133-eth: dbg IDM: axi_rd req=%u ack=%u axi_wr req=%u ack=%u "
	       "bp_wr req=%u ack=%u smct=%u\n",
	       rdx >> 16, rdx & 0xffff, wdx >> 16, wdx & 0xffff,
	       bpx >> 16, bpx & 0xffff,
	       readl(ZX_IDM_BASE + ZX_IDM_CNT_SMCT_PKT));
}
#endif /* ZX_ETH_DEBUG */

/*
 * SE parser command window: the data words are latched first, then the
 * low 16 command bits are read-modify-written (the high class bits
 * survive).  The transfer is issued only while the status bit of the
 * command class is set, with the parser clock (AGCLK bit 1) quiesced.
 */
static int zx_se_parser_write(u32 cmd, const u32 *data, u32 words)
{
	u32 agclk = (readl(ZX_PPU_AGCLK_CFG) >> 1) & 1;
	u32 type = (cmd >> 9) & 7;
	u32 reg, i;
	int ret;

	if (agclk)
		writel(readl(ZX_PPU_AGCLK_CFG) & ~BIT(1),
		       ZX_PPU_AGCLK_CFG);

	ret = zx_poll_bit_at(ZX_SE_PARSER_STATUS, BIT(type), true) ? 0
						: -ETIMEDOUT;
	if (!ret) {
		for (i = 0; i < words; i++)
			writel(data[i], ZX_SE_PARSER_DATA + 4 * i);
		reg = readl(ZX_SE_PARSER_CMD);
		writel((cmd & 0xffff) | (reg & ~0xffff),
		       ZX_SE_PARSER_CMD);
	}

	if (agclk)
		writel(readl(ZX_PPU_AGCLK_CFG) | BIT(1),
		       ZX_PPU_AGCLK_CFG);

	return ret;
}

/* SE policer (PLCR) table: 24-bit address, write / read commands */
static int zx_se_plcr_write(u32 addr, u32 value)
{
	u32 agclk = (readl(ZX_PPU_AGCLK_CFG) >> 2) & 1;

	if (agclk)
		writel(readl(ZX_PPU_AGCLK_CFG) & ~BIT(2),
		       ZX_PPU_AGCLK_CFG);

	writel(addr & 0xffffff, ZX_SE_PLCR_ADDR);
	writel(value, ZX_SE_PLCR_DATA);
	writel(1, ZX_SE_PLCR_CMD);

	if (agclk)
		writel(readl(ZX_PPU_AGCLK_CFG) | BIT(2),
		       ZX_PPU_AGCLK_CFG);

	return 0;
}

static int zx_se_plcr_read(u32 addr, u32 *value)
{
	u32 agclk = (readl(ZX_PPU_AGCLK_CFG) >> 2) & 1;

	if (agclk)
		writel(readl(ZX_PPU_AGCLK_CFG) & ~BIT(2),
		       ZX_PPU_AGCLK_CFG);

	writel((addr & 0xffffff) | 0x80000000, ZX_SE_PLCR_ADDR);
	writel(1, ZX_SE_PLCR_CMD);
	*value = readl(ZX_SE_PLCR_DATA_RD);

	if (agclk)
		writel(readl(ZX_PPU_AGCLK_CFG) | BIT(2),
		       ZX_PPU_AGCLK_CFG);

	return 0;
}

static int zx_se_plcr_init(void)
{
	u32 status;
	int i, ret;

	/* 4096-flow policer table, mode 3, base block 40960 from the pool end */
	ret = zx_se_plcr_write(0x280017, 40960);
	if (ret)
		return ret;
	ret = zx_se_plcr_write(0x280016, 3);
	if (ret)
		return ret;
	ret = zx_se_plcr_write(0x280018, 62500);
	if (ret)
		return ret;
	ret = zx_se_plcr_write(0x280015, 1);
	if (ret)
		return ret;
	ret = zx_se_plcr_write(0x30000e, 24);
	if (ret)
		return ret;
	ret = zx_se_plcr_write(0x300010, 8000);
	if (ret)
		return ret;
	ret = zx_se_plcr_write(0x28001f, 16000);
	if (ret)
		return ret;
	ret = zx_se_plcr_write(0x280014, 33000);
	if (ret)
		return ret;

	for (i = 0; i < 20; i++) {
		if (zx_se_plcr_read(0x30000f, &status))
			return -ETIMEDOUT;
		if (status & BIT(0))
			return 0;
		udelay(1);
	}

#if ZX_ETH_DEBUG
	printf("zx279133-eth: dbg plc: init done status 0x%08x\n",
	       status);
#endif
	return -ETIMEDOUT;
}

/*
 * SE session-description-table creation: ERAM tables (mode / entry
 * count), hash tables (key length / table flags), stat tables (mode /
 * depth) and the WRAM parser tables.  The ERAM pool starts at block
 * 12288 and the stat pool at block 9 << 12; the allocator is strictly
 * sequential.
 */
static int zx_se_sdt_eram_write(u32 sdt_no, u32 depth, u32 base, u32 mode)
{
	u32 node[2];

	node[0] = depth << 2;
	node[1] = (16 * (base & 0xffff)) |
		  ((0x10 | (mode << 1)) << 24);

	return zx_smmu0_write(sdt_no, node, ZX_SMMU0_CMD_SE_SDT);
}

static int zx_se_stat_sdt_write(u32 sdt_no, const u32 *node)
{
	u32 agclk = (readl(ZX_PPU_AGCLK_CFG) >> 2) & 1;
	int ret;

	if (agclk)
		writel(readl(ZX_PPU_AGCLK_CFG) & ~BIT(2),
		       ZX_PPU_AGCLK_CFG);

	writel(node[0], ZX_SE_STAT_DATA0);
	writel(node[1], ZX_SE_STAT_DATA1);
	writel((sdt_no & 0xff) | 0x300, ZX_SE_STAT_CMD);
	ret = zx_poll_bit_at(ZX_SE_STAT_STATUS, 0xffffffff, true) ? 0
						: -ETIMEDOUT;

	if (agclk)
		writel(readl(ZX_PPU_AGCLK_CFG) | BIT(2),
		       ZX_PPU_AGCLK_CFG);

	return ret;
}

static int zx_se_hash_sdt_create(u32 sdt_no, u32 key_len, u32 tf)
{
	static const u32 key_base_tab[4] = { 4, 1, 2, 4 };
	u32 low = tf & 0xff;
	u32 width = (low >> 6) & 3;
	u32 as_rsp = (low >> 2) & 3;
	u32 multi = (tf >> 4) & 1;
	u32 age = (tf >> 5) & 1;
	u32 node[2], data = 0;
	u32 t, field;
	int i, ret;

	if (multi) {
		t = ffs(~zx_se_multi_idx_map) - 1;
		if (t >= 32)
			return -ENOSPC;
		zx_se_multi_idx_map |= BIT(t);
		t <<= 4;
		field = (t >> 5) & 0xf;
	} else {
		u32 key_base = key_base_tab[width];

		if (!key_len || ((key_base - 1) & key_len))
			return -EINVAL;
		t = ffs(~zx_se_hash_id_map[width]) - 1;
		if (t >= 32)
			return -ENOSPC;
		zx_se_hash_id_map[width] |= BIT(t);
		field = (key_len / key_base) & 0xf;
	}

	if (age && !zx_se_age_done) {
		/*
		 * one 1-bit x (0x1000 << 7) age table at age pool
		 * block 0 (262144 bits); 32 parser base-address writes,
		 * each with the age base (0)
		 */
		for (i = 0; i < 32; i++) {
			ret = zx_se_parser_write(i | 0x8400, &data, 1);
			if (ret)
				return ret;
		}
		zx_se_age_done = true;
	}

	node[0] = ((age << 3) | (multi << 2) | (((tf >> 24) & 1) << 4)) << 8;
	node[1] = 0x30000000 |
		  (((field << 3) | ((t >> 2) & 7)) << 16) |
		  ((width & 3) << 23) | ((tf & 1) << 25) |
		  (((as_rsp << 4) | ((t & 3) << 6)) << 8);

	ret = zx_se_parser_write(sdt_no | 0x8000, node, 2);
	if (ret)
		return ret;

	/* multi-hash index info: zero the hardware index entry */
	if (multi)
		return zx_se_parser_write(t | 0x8600, &data, 1);

	return 0;
}

static int zx_se_fast_multi_prepare(void)
{
	static const u32 config[] = {
		0xff000000, 0xffffffff, 0xffffffff, 0xffffffff,
		0, 0, 0, 0, 0, 0, 0, 0,
		0x01000344,
	};
	u32 index = 0x8000;
	int ret;

	/*
	 * SDT 43 starts at multi-hash index 48.  Config table 0
	 * extracts the 16-byte fast-flow key and selects 256-bit hash
	 * table ID 1.
	 */
	ret = zx_se_parser_write(0x8800, config, ARRAY_SIZE(config));
	if (ret)
		return ret;

	return zx_se_parser_write(0x8630, &index, 1);
}

static int zx_se_sdt_create(void)
{
	u32 eram_base = 12288;
	u32 stat_base = 9 << 12;
	u32 depth, base, bit_len;
	u32 node[2];
	unsigned int i;
	int ret;

	/* se_age_manage_init: parser age table depth register */
	writel(2047, ZX_SE_PARSER_AGE_DEPTH);

	for (i = 0; i < ARRAY_SIZE(zx_core_sdt_info); i++) {
		u32 sdt_no = zx_core_sdt_info[i][0];
		u32 type = zx_core_sdt_info[i][1];
		u32 a = zx_core_sdt_info[i][2];
		u32 b = zx_core_sdt_info[i][3];

		switch (type) {
		case 1:
		case 5:
			bit_len = zx_se_sdt_bit_len[a & 7];
			depth = (bit_len * b + 127) >> 7;
			base = eram_base;
			eram_base += depth;
			ret = zx_se_sdt_eram_write(sdt_no, depth, base, a);
			if (ret)
				return ret;
			if (type == 5) {
				node[0] = depth << 2;
				node[1] = (16 * (base & 0xffff)) |
					  ((0x10 | (a << 1)) << 24);
				ret = zx_se_parser_write(sdt_no | 0x8000,
							 node, 2);
				if (ret)
					return ret;
			}
			break;
		case 3:
			ret = zx_se_hash_sdt_create(sdt_no, a, b);
			if (ret)
				return ret;
			break;
		case 4: {
			u32 st_mode = (b >> 24) >> 5;

			bit_len = zx_se_sdt_bit_len[st_mode];
			depth = (bit_len * a + 127) >> 7;
			base = stat_base;
			stat_base += depth;
			node[0] = depth << 12;
			node[1] = (base & 0xfffff) |
				  ((0x40 | (st_mode << 1)) << 24);
			ret = zx_se_stat_sdt_write(sdt_no, node);
			if (ret)
				return ret;
			break;
		}
		default:
			break;
		}
	}

	ret = zx_se_fast_multi_prepare();
	if (ret)
		return ret;

	/*
	 * Factory runtime SE table contents the microcode reads
	 * directly: the 64-entry port table (sdt 6, entry 4), the sdt
	 * 0x10 runtime blocks and the port-type entries.
	 */
	for (i = 0; i < ARRAY_SIZE(zx_se_runtime_tabs); i++) {
		u32 node4[4] = { zx_se_runtime_tabs[i].w0,
				 zx_se_runtime_tabs[i].w1,
				 zx_se_runtime_tabs[i].w2,
				 zx_se_runtime_tabs[i].w3 };

		ret = zx_smmu0_write(zx_se_runtime_tabs[i].blk << 7,
				     node4, ZX_SMMU0_CMD_WRITE);
		if (ret)
			return ret;
	}
	for (i = 0; i < 16; i++) {
		u32 node4[4] = { 0x10000 << i, 0, 0, 0 };

		ret = zx_smmu0_write((23026 + 16 + i) << 7, node4,
				     ZX_SMMU0_CMD_WRITE);
		if (ret)
			return ret;
	}
	for (i = 0; i < 16; i++) {
		u32 node4[4] = { 0, 1 << i, 0, 0 };

		ret = zx_smmu0_write((23026 + 32 + i) << 7, node4,
				     ZX_SMMU0_CMD_WRITE);
		if (ret)
			return ret;
	}
	for (i = 0; i < 4; i++) {
		u32 node4[4] = { 0, 0, 0, 0x82000000 };

		ret = zx_smmu0_write((23026 + 59 + i) << 7, node4,
				     ZX_SMMU0_CMD_WRITE);
		if (ret)
			return ret;
	}

	return 0;
}

static void zx_se_stat_runtime_prepare(void)
{
	u32 agclk = readl(ZX_PPU_AGCLK_CFG);
	u32 value;

	/* enable every stat RAM client (133 path) */
	if (agclk & BIT(2))
		writel(agclk & ~BIT(2), ZX_PPU_AGCLK_CFG);

	value = readl(ZX_SE_STAT_RUNTIME);
	writel(value | ZX_SE_STAT_RUNTIME_MASK, ZX_SE_STAT_RUNTIME);

	if (agclk & BIT(2))
		writel(agclk, ZX_PPU_AGCLK_CFG);

	value = readl(ZX_SE_PARSER_G988_CFG);
	writel(value | BIT(1), ZX_SE_PARSER_G988_CFG);
}

/*
 * PPU cluster instruction staging: while the ready bit is set, a block
 * of four 64-bit instructions is written to the staging registers (lo
 * half into 0x18090d0c, hi half into 0x18090d10, both plain writes) and
 * committed by writing the block index to the program counter; the
 * engine clears its status bit while taking the block.
 */
static int zx_ppu_inst_block(u32 block, const u32 *lo, const u32 *hi)
{
	u32 i;
	int ret;

	if (!zx_poll_bit(ZX_PPU_CLUSTER_RDY, true))
		return -ETIMEDOUT;

	for (i = 0; i < 4; i++) {
		writel(lo[i], ZX_PPU_CLUSTER_LO(i));
		writel(hi[i], ZX_PPU_CLUSTER_HI(i));
	}
	writel(block, ZX_PPU_CLUSTER_PC);
	ret = zx_poll_bit(ZX_PPU_CLUSTER_PC, true) ? 0 : -ETIMEDOUT;

	return ret;
}

/*
 * Reorder "duplicate entry": the engine accepts the index / data pair
 * only while its ready bit is set, with the reorder clock (AGCLK bit
 * 12) quiesced; the data word is masked to 24 bits, the index to 7.
 */
static int zx_ppu_dup_entry(u32 index, u32 value)
{
	u32 agclk = readl(ZX_PPU_AGCLK_CFG);
	int ret;

	if (agclk & ZX_PPU_AGCLK_REORDER)
		writel(agclk & ~ZX_PPU_AGCLK_REORDER,
		       ZX_PPU_AGCLK_CFG);

	ret = zx_poll_bit(ZX_PPU_BLOCK_RDY, true) ? 0 : -ETIMEDOUT;
	if (!ret) {
		writel((readl(ZX_PPU_BLOCK_DATA) &
			 ~ZX_PPU_BLOCK_DATA_MASK) | value,
		       ZX_PPU_BLOCK_DATA);
		writel((readl(ZX_PPU_BLOCK_INDEX) &
			 ~ZX_PPU_BLOCK_INDEX_MASK) | index,
		       ZX_PPU_BLOCK_INDEX);
	}

	if (agclk & ZX_PPU_AGCLK_REORDER)
		writel(agclk, ZX_PPU_AGCLK_CFG);

	return ret;
}

/*
 * Cluster runtime dispatch: every fourth flow goes to ME0; the reset
 * value leaves the cluster with no executable ME for the CPU-TX flow.
 */
static void zx_ppu_cluster_runtime_prepare(void)
{
	unsigned int i;

	for (i = 0; i < ZX_PPU_ME_WORDS; i++)
		writel(1, ZX_PPU_ME_TABLE + 4 * i);
	writel(1, ZX_PPU_PKT_TYPE_DETAIL);
}

/*
 * PPU flow-table program for the ROM-resident microcode: the factory
 * bring-up installs the 23-entry flow / routing table into the PPU
 * cluster (one record per commit, block layout as decoded from the
 * reference), programs the per-port SPA port-attribute words, and
 * issues the final reorder flush.  With the kernel firmware the
 * image's tagged tail carries the equivalent configuration, so this
 * is ROM-mode only.  It runs under the SIPC data-path value 2, before
 * the per-port SMAC bring-up, in the reference order.
 */
static int zx_ppu_rom_flow_table(void)
{
	/* the 23-entry factory flow table (staging lo / hi words) */
	static const u32 rec_lo[23] = {
		0x00080000, 0x00084000, 0x04000004, 0x00180000,
		0x01080002, 0x04000000, 0x00180000, 0x04000008,
		0x00180000, 0x07000000, 0x07004000, 0x00000000,
		0x05000408, 0x00000000, 0x04000000, 0x00180000,
		0x07000000, 0x07004000, 0x01000400, 0x01004e03,
		0x04000000, 0x04000008, 0x00180000,
	};
	static const u32 rec_hi[23] = {
		0x0408061f, 0x0000041f, 0x00000319, 0x00000007,
		0x8001bfe0, 0x00000fd9, 0x00000001, 0x000002f8,
		0x00000000, 0x18280523, 0x18300521, 0x00000000,
		0x00000525, 0x00000000, 0x0000029b, 0x00000000,
		0x18280523, 0x18100523, 0x1e000525, 0x26000528,
		0x0000029b, 0x0000011b, 0x00000000,
	};
	/*
	 * per-port SPA port-attribute entries: table = port (1..7, 15),
	 * index 0, the low 24 bits set to (port << 15) | 0x21 (port 15
	 * uses (8 << 15) | 0x1).  Verified against the factory table
	 * (the 8 attr words the factory program reads from its image)
	 * and against the live PPU state after a factory bring-up.
	 */
	static const u32 spa_port[8] = { 1, 2, 3, 4, 5, 6, 7, 15 };
	static const u32 spa_bits[8] = {
		0x8021, 0x10021, 0x18021, 0x20021,
		0x28021, 0x30021, 0x38021, 0x40001,
	};
	u32 lo[4], hi[4], val;
	u32 i, j, block;
	int ret;

	/*
	 * The factory program installs its 23 instructions as six
	 * staging blocks of four: block n carries instructions 4n ..
	 * 4n+3, each instruction's first file word (file +0) in the
	 * HI slot and its second file word (file +4) in the LO slot
	 * of its staging slot, committed with the block number in the
	 * program counter.  The last block is partial (3 instructions)
	 * and is padded with the 0xffffffff / 0x07ffffff dummy
	 * instruction.
	 */
	for (block = 0; block < 6; block++) {
		for (j = 0; j < 4; j++) {
			i = 4 * block + j;
			if (i < 23) {
				lo[j] = rec_hi[i];
				hi[j] = rec_lo[i];
			} else {
				lo[j] = 0xffffffff;
				hi[j] = 0x07ffffff;
			}
		}
		ret = zx_ppu_inst_block(block, lo, hi);
		if (ret) {
#if ZX_ETH_DEBUG
			printf("zx279133-eth: dbg flow table: commit %u "
			       "failed (%d)\n", block, ret);
#endif
			return ret;
		}
	}

	/* per-port SPA port-attribute read-modify-write */
	for (i = 0; i < 8; i++) {
		if (zx_spa_read(spa_port[i], 0, &val))
			return -ETIMEDOUT;
		val = (val & 0xff000000) | spa_bits[i];
		if (zx_spa_write(spa_port[i], 0, val))
			return -ETIMEDOUT;
	}

	/*
	 * final reorder flush: data = 0xc00241, index = 0.  The block
	 * macros already carry the PPU base; the engine accepts the
	 * pair only while its ready bit is set.
	 */
	if (!zx_poll_bit(ZX_PPU_BLOCK_RDY, true))
		return -ETIMEDOUT;
	writel(0xc00241, ZX_PPU_BLOCK_DATA);
	writel(0, ZX_PPU_BLOCK_INDEX);

	return 0;
}

/*
 * Load the factory PPU microcode image (mcode_133): the leading
 * instruction body into slots 0..first (first word-aligned, four
 * instructions per commit), the trailing 80-instruction body into
 * slots 12208..12287, then the tagged tail: the 512-entry packet-type
 * table into SPA memory 64, the reorder duplicate entries, and the
 * per-port flow configuration (SPA port-attribute read-modify-write).
 * The core clock (AGCLK bit 3) is gated off while the image is staged.
 */
static int zx_ppu_mcode_prepare(void)
{
	const u8 *p;
	const u8 *end;
	u32 lo[4], hi[4];
	u32 first, inst_num, tag, value, entry, pkt_type, i, j;
	u32 agclk;
	int ret;

	inst_num = be32_to_cpu(*(const u32 *)(zx_ppu_mcode + 8));
	first = be32_to_cpu(*(const u32 *)(zx_ppu_mcode + 12));

	if (ZX_PPU_MCODE_SIZE < 48 ||
	    be32_to_cpu(*(const u32 *)zx_ppu_mcode) !=
		ZX_PPU_MCODE_MAGIC ||
	    inst_num != ZX_PPU_MCODE_INST_NUM ||
	    !first || first > ZX_PPU_MCODE_INST_NUM - 80 ||
	    first * 8 + 16 > ZX_PPU_MCODE_SIZE ||
	    inst_num * 8 < 624 ||
	    inst_num * 8 + 16 > ZX_PPU_MCODE_SIZE)
		return -EINVAL;
	first = ALIGN(first, 4);

	agclk = readl(ZX_PPU_AGCLK_CFG);
	if (agclk & ZX_PPU_AGCLK_CORE)
		writel(agclk & ~ZX_PPU_AGCLK_CORE,
		       ZX_PPU_AGCLK_CFG);

	p = zx_ppu_mcode + 16;
	for (i = 0; i < first; i += 4) {
		for (j = 0; j < 4; j++) {
			/* each file pair is stored high word, low word */
			hi[j] = be32_to_cpu(*(const u32 *)(p + 8 * j));
			lo[j] = be32_to_cpu(
				*(const u32 *)(p + 8 * j + 4));
		}
		ret = zx_ppu_inst_block(i / 4, lo, hi);
		if (ret)
			goto out_gate;
		p += 32;
	}

	writel(readl(ZX_PPU_IKEY_AFULL) & ~ZX_PPU_IKEY_AFULL_MASK,
	       ZX_PPU_IKEY_AFULL);

	p = zx_ppu_mcode + 8 * inst_num - 624;
	for (i = 0; i < 80; i += 4) {
		for (j = 0; j < 4; j++) {
			hi[j] = be32_to_cpu(*(const u32 *)(p + 8 * j));
			lo[j] = be32_to_cpu(
				*(const u32 *)(p + 8 * j + 4));
		}
		ret = zx_ppu_inst_block((12208 + i) / 4, lo, hi);
		if (ret)
			goto out_gate;
		p += 32;
	}

	p = zx_ppu_mcode + 8 * inst_num + 16;
	end = zx_ppu_mcode + ZX_PPU_MCODE_SIZE;
	pkt_type = 0;
	while (p + 8 <= end) {
		tag = be32_to_cpu(*(const u32 *)p);
		value = be32_to_cpu(*(const u32 *)(p + 4));
		switch (tag) {
		case ZX_PPU_MCODE_TAG_PKT_TYPE:
			if (pkt_type >= 512)
				goto err_layout;
			entry = (value & 0x3fff) |
				((value >> 16) & 0x3f) << 14 |
				((value >> 22) & 0x7) << 20 |
				(value & BIT(25) ? BIT(23) : 0);
			if (!(value & 0x02000000))
				entry = 0;
			ret = zx_spa_write(ZX_SPA_MEM_PKT_TYPE,
					   pkt_type, entry);
			if (ret)
				goto out_gate;
			pkt_type++;
			break;
		case ZX_PPU_MCODE_TAG_DUP:
			entry = value & BIT(23);
			if (value & BIT(23))
				entry |=
					((value & BIT(22)) ? BIT(22) : 0) |
					((value & 0xffff) << 6) |
					((value >> 16) & 0x3f);
			ret = zx_ppu_dup_entry(value >> 24, entry);
			if (ret)
				goto out_gate;
			break;
		case ZX_PPU_MCODE_TAG_SKIP:
			p += 16;
			break;
		case ZX_PPU_MCODE_TAG_VERSION:
#if ZX_ETH_DEBUG
			if (p + 16 <= end)
				printf("zx279133-eth: ppu mcode version "
				       "%#x.%#x\n",
				       value,
				       be32_to_cpu(*(const u32 *)(p + 8)));
#endif
			p += 8;
			break;
		case ZX_PPU_MCODE_TAG_PORT_FLOW:
			/*
			 * port-flow table update: SPA memory address 0
			 * (attr 1 bits 14:1, attr 3 bits 20:15, attr 4
			 * bits 23:21, attr 0 bit 0) in one
			 * read-modify-write cycle
			 */
			entry = value >> 26;
			if ((value & BIT(25)) && entry != 62) {
				u32 v;

				ret = zx_spa_read(entry, 0, &v);
				if (ret)
					goto out_gate;
				v &= ~(BIT(0) | GENMASK(14, 1) |
				       GENMASK(20, 15) | GENMASK(23, 21));
				v |= (value & 0x3fff) << 1;
				v |= ((value >> 16) & 0x3f) << 15;
				v |= ((value >> 22) & 0x7) << 21;
				v |= BIT(0);
				ret = zx_spa_write(entry, 0, v);
				if (ret)
					goto out_gate;
			}
			break;
		default:
			break;
		}
		p += 8;
	}
	if (pkt_type != 512)
		goto err_layout;

	ret = 0;
out_gate:
	writel(agclk, ZX_PPU_AGCLK_CFG);
	return ret;

err_layout:
	ret = -EINVAL;
	goto out_gate;
}

/*
 * PPU init tail: the i-key response FIFO almost-full config, the
 * global L2 MTU image (SE ERAM sdt 1), the per-WANID L3 MTU (1996),
 * the CPU MACs in the WANID entries (0, 1 and 16) and the cluster
 * runtime dispatch.
 */
static int zx_ppu_init_tail(const u8 *cpu_mac)
{
	u32 data[4] = { 0x04500600, 0x01f30036, 0, 0x40904400 };
	u32 reg, i;
	int ret;

	reg = readl(ZX_PPU_IKEY_AFULL);
	writel(reg & ~ZX_PPU_IKEY_AFULL_MASK, ZX_PPU_IKEY_AFULL);

	ret = zx_smmu0_write(16384 << 7, data, ZX_SMMU0_CMD_WRITE);
	if (ret)
		return ret;

	for (i = 0; i < ZX_PPU_WANID_COUNT; i++) {
		ret = zx_smmu0_read((16386 + i) << 7, data,
				    ZX_SMMU0_CMD_READ);
		if (ret)
			return ret;
		data[0] = (data[0] & ~GENMASK(15, 0)) |
			  ZX_PPU_WANID_L3_MTU;
		ret = zx_smmu0_write((16386 + i) << 7, data,
				     ZX_SMMU0_CMD_WRITE);
		if (ret)
			return ret;
	}

	{
		/*
		 * CPU MACs into the WANID entries: 0 and 1 (the two
		 * incremented CPU MACs) and 16 (the WAN-to-LAN route
		 * entry, the original MAC)
		 */
		int wanid;

		for (wanid = 0; wanid <= 2; wanid++) {
			u8 mac[6];
			int entry = wanid < 2 ? wanid : 16;
			int rep, byte;

			memcpy(mac, cpu_mac, 6);
			for (rep = 0; rep < (entry == 16 ? 0 : entry); rep++) {
				for (byte = 5; byte >= 0; byte--)
					if (++mac[byte])
						break;
			}
			ret = zx_smmu0_read((16386 + entry) << 7, data,
					    ZX_SMMU0_CMD_READ);
			if (ret)
				return ret;
			data[2] = (mac[2] << 24) | (mac[3] << 16) |
				  (mac[4] << 8) | mac[5];
			data[3] = (data[3] & ~GENMASK(15, 0)) |
				  ((mac[0] << 8) | mac[1]);
			ret = zx_smmu0_write((16386 + entry) << 7, data,
					     ZX_SMMU0_CMD_WRITE);
			if (ret)
				return ret;
		}
	}

	zx_ppu_cluster_runtime_prepare();

	return 0;
}

/*
 * SPA runtime preparation: the TPID base registers, the empty trap
 * eth-type list, the ONU MAC slots (the CPU MAC published into the
 * first two slots, the rest unassigned), the empty trap DMACs, the TCP
 * control mask and the per-port attribute tables of all 64 SPA
 * memories.
 */
static void zx_spa_prepare(const u8 *cpu_mac)
{
	phys_addr_t base = ZX_NPPT_BASE;
	u32 value, i, mem_id;

	if (zx_ppu_sw_mcode) {
		/* the kernel firmware TPID base (VLAN / QinQ /
		 * pause / PTP protocol identification)
		 */
		writel(0x88a88100, base + ZX_NPPT_SPA_TPID_BASE);
		writel(0x92009100, base + ZX_NPPT_SPA_TPID_BASE + 0x4);
		writel(0x07020701, base + ZX_NPPT_SPA_TPID_BASE + 0x8);
		writel(0x81000703, base + ZX_NPPT_SPA_TPID_BASE + 0xc);
	} else {
		/* the factory bring-up leaves both TPID fields at
		 * the standard 802.1Q value
		 */
		writel(0x81008100, base + ZX_NPPT_SPA_TPID_BASE);
		writel(0x81008100, base + ZX_NPPT_SPA_TPID_BASE + 0x4);
		writel(0x81008100, base + ZX_NPPT_SPA_TPID_BASE + 0x8);
		writel(0x81008100, base + ZX_NPPT_SPA_TPID_BASE + 0xc);

		/*
		 * The factory bring-up (ROM microcode) leaves the per-port
		 * SPA attributes at their power-on state except for the
		 * port-attribute word (address 10) of the LAN ports 0-7
		 * and the CPU port 15: a read-modify-write that keeps the
		 * top nibble and sets 0x00fffc00c.  Nothing else in the
		 * SPA memories is touched.
		 */
		for (i = 0; i <= 7; i++) {
			if (zx_spa_read(i, 10, &value))
				continue;
			value = (value & 0xf0000000) | 0x00fffc00c;
			(void)zx_spa_write(i, 10, value);
		}
		if (!zx_spa_read(15, 10, &value)) {
			value = (value & 0xf0000000) | 0x00fffc00c;
			(void)zx_spa_write(15, 10, value);
		}
		return;
	}

	writel(0, base + ZX_NPPT_SPA_TRAP_ETH_TYPE);
	writel(0, base + ZX_NPPT_SPA_TRAP_ETH_TYPE + 0x4);
	writel(0, base + ZX_NPPT_SPA_TRAP_ETH_TYPE + 0x8);

	for (i = 0; i < ZX_NPPT_SPA_ONU_COUNT; i++) {
		writel(ZX_NPPT_SPA_MAC_HI_VALUE,
		       base + ZX_NPPT_SPA_ONU_MAC_HI +
		       ZX_NPPT_SPA_ONU_STRIDE * i);
		writel((readl(base + ZX_NPPT_SPA_ONU_MAC_LO +
			      ZX_NPPT_SPA_ONU_STRIDE * i) &
			~ZX_NPPT_SPA_MAC_LO_MASK) |
		       ZX_NPPT_SPA_MAC_LO_VALUE,
		       base + ZX_NPPT_SPA_ONU_MAC_LO +
		       ZX_NPPT_SPA_ONU_STRIDE * i);
	}
	for (i = 0; i < 2; i++) {
		u8 mac[6];
		int k;

		memcpy(mac, cpu_mac, 6);
		for (k = 0; k < i; k++) {
			int byte;

			for (byte = 5; byte >= 0; byte--)
				if (++mac[byte])
					break;
		}
		writel((mac[2] << 24) | (mac[3] << 16) |
		       (mac[4] << 8) | mac[5],
		       base + ZX_NPPT_SPA_ONU_MAC_HI +
		       ZX_NPPT_SPA_ONU_STRIDE * i);
		writel((readl(base + ZX_NPPT_SPA_ONU_MAC_LO +
			      ZX_NPPT_SPA_ONU_STRIDE * i) &
			~ZX_NPPT_SPA_MAC_LO_MASK) |
		       ((mac[0] << 8) | mac[1]),
		       base + ZX_NPPT_SPA_ONU_MAC_LO +
		       ZX_NPPT_SPA_ONU_STRIDE * i);
	}

	for (i = 0; i < ZX_NPPT_SPA_TRAP_DMAC_COUNT; i++) {
		writel(ZX_NPPT_SPA_MAC_HI_VALUE,
		       base + ZX_NPPT_SPA_TRAP_DMAC_HI + 4 * i);
		writel((readl(base + ZX_NPPT_SPA_TRAP_DMAC_LO + 4 * i) &
			~ZX_NPPT_SPA_MAC_LO_MASK) |
		       ZX_NPPT_SPA_MAC_LO_VALUE,
		       base + ZX_NPPT_SPA_TRAP_DMAC_LO + 4 * i);
	}

	for (mem_id = 0; mem_id < 64; mem_id++) {
		if (!zx_spa_read(mem_id, 10, &value)) {
			value = (value & ~GENMASK(27, 0)) | 0x0a00000c;
			(void)zx_spa_write(mem_id, 10, value);
		}

		if (!zx_spa_read(mem_id, 1, &value)) {
			u32 attr8 = (mem_id == 10 || mem_id == 12 ||
				     mem_id == 14) ? 6 : 7;

			value = (value & ~GENMASK(11, 0)) |
				attr8 | (0x111 << 3);
			(void)zx_spa_write(mem_id, 1, value);
		}

		if (!zx_spa_read(mem_id, 13, &value)) {
			value = (value & ~GENMASK(23, 0)) | 0x8008;
			(void)zx_spa_write(mem_id, 13, value);
		}
	}
	if (!zx_spa_read(15, 13, &value)) {
		value = (value & ~GENMASK(23, 0)) | 0x8008;
		(void)zx_spa_write(15, 13, value);
	}

	for (mem_id = 49; mem_id < 55; mem_id++) {
		if (zx_spa_read(mem_id, 0, &value))
			continue;
		value = (value & ~GENMASK(23, 21)) | (7 << 21);
		(void)zx_spa_write(mem_id, 0, value);
	}
}

/*
 * ISU (ingress switch unit) init: the engine acknowledges the init
 * request by clearing its status bits around the configuration.
 */
static int zx_nppu_early_prepare(void)
{
	phys_addr_t base = ZX_NPPT_BASE;
	u32 value;

	if (!zx_poll_bit_at(base + ZX_NPPT_ISU_INIT_REQ,
			    ZX_NPPT_ISU_INIT_REQ_MASK, false))
		return -ETIMEDOUT;
	value = readl(base + ZX_NPPT_ISU_INIT_REQ);
	writel((value & ~ZX_NPPT_ISU_INIT_REQ_MASK) |
	       ZX_NPPT_ISU_INIT_REQ_VALUE,
	       base + ZX_NPPT_ISU_INIT_REQ);
	writel((readl(base + ZX_NPPT_ISU_CFG) & ~ZX_NPPT_ISU_CFG_MASK) |
	       ZX_NPPT_ISU_SPA_SP_EN,
	       base + ZX_NPPT_ISU_CFG);
	writel(ZX_NPPT_ISU_DWRR_WEIGHT_VALUE,
	       base + ZX_NPPT_ISU_DWRR_WEIGHT);
	writel((readl(base + ZX_NPPT_ISU_RING_GAP) &
		~ZX_NPPT_ISU_RING_GAP_MASK) |
	       ZX_NPPT_ISU_RING_GAP_VALUE,
	       base + ZX_NPPT_ISU_RING_GAP);
	writel(readl(base + ZX_NPPT_ODMA_ISU_SP_EN) |
	       ZX_NPPT_ODMA_ISU_SP_EN_BIT,
	       base + ZX_NPPT_ODMA_ISU_SP_EN);

	if (!zx_poll_bit_at(base + ZX_NPPT_ISU_INIT_REQ,
			    ZX_NPPT_ISU_INIT_REQ_MASK, false))
		return -ETIMEDOUT;

	return 0;
}

static void zx_nppu_late_prepare(void)
{
	phys_addr_t base = ZX_NPPT_BASE;

	/*
	 * 0x19008000: the board reference's working state leaves this at
	 * 0x68000000 - the TCP-ctrl-mask field (bits [19:12]) and the
	 * top bits stay clear.  Write the value directly instead of the
	 * earlier read-modify-write that set the TCP-ctrl-mask to 7.
	 * The 2.5G WAN egress init (software-microcode path) rewrites
	 * the down-port field (bits [11:6]) with the WAN PPU port when
	 * the WAN port comes up.
	 */
	writel(0x68000000, base + ZX_NPPT_SPA_IPV6_CRC_MODE);

	if (zx_ppu_sw_mcode)
		writel((readl(base + ZX_NPPT_GLB_LAN_UP) &
			~ZX_NPPT_GLB_LAN_UP_MASK) | ZX_NPPT_GLB_LAN_UP_VAL,
		       base + ZX_NPPT_GLB_LAN_UP);
	else
		writel(ZX_NPPT_GLB_LAN_UP_FACTORY,
		       base + ZX_NPPT_GLB_LAN_UP);
}

/*
 * Release the PPU route engine: gate its clock (bit 0 of the route
 * clock register), release the PON-route control through the system
 * control register (0 = route enabled) and clear the XMAC1 bit of the
 * route control register.  The route clock must run before any TX
 * descriptor is published or the done counter stalls.
 */
static void zx_route_set(void)
{
	phys_addr_t base = ZX_NPPT_BASE;

	writel(readl(base + ZX_NPPT_ROUTE_CLK) | BIT(0),
	       base + ZX_NPPT_ROUTE_CLK);
	writel(0, ZX_PON_ROUTE);
	writel(readl(base + ZX_NPPT_ROUTE_CTRL) & ~ZX_NPPT_ROUTE_XMAC1,
	       base + ZX_NPPT_ROUTE_CTRL);
}

/*
 * Shared-memory control table: the factory selection / control
 * registers, the per-COS and per-port threshold pairs (high threshold
 * pairs preserved), the multicast and the single-port / SDM thresholds.
 */
static const u32 zx_smct_offsets[] = {
	0xc000, 0xc004, 0xc008,
	0xc028, 0xc02c, 0xc030, 0xc034,
	0xc03c, 0xc040, 0xc044, 0xc048,
	0xc04c, 0xc050, 0xc054, 0xc058,
	0xc038, 0xc05c, 0xc060,
};

#define ZX_SMCT_COS_TH		0x1b00
#define ZX_SMCT_COS7_TH		0x1d00
#define ZX_SMCT_COS_LAST	0x1fff
#define ZX_SMCT_INPORT_TH	0x1c00
#define ZX_SMCT_NP1_TH		0x1a00
#define ZX_SMCT_MC_TH		0x1c00
#define ZX_SMCT_MC_TH_MASK	GENMASK(13, 0)
#define ZX_SMCT_PAIR_PRESERVE	(GENMASK(31, 30) | GENMASK(15, 14))

static const u32 zx_smct_cos_pairs[4] = {
	ZX_SMCT_COS_TH | (ZX_SMCT_COS_TH << 16),
	ZX_SMCT_COS_TH | (ZX_SMCT_COS_TH << 16),
	ZX_SMCT_COS_TH | (ZX_SMCT_COS_TH << 16),
	ZX_SMCT_COS_LAST | (ZX_SMCT_COS7_TH << 16),
};

static const u32 zx_smct_inport_pairs[8] = {
	ZX_SMCT_INPORT_TH | (ZX_SMCT_INPORT_TH << 16),
	ZX_SMCT_INPORT_TH | (ZX_SMCT_INPORT_TH << 16),
	ZX_SMCT_INPORT_TH | (ZX_SMCT_INPORT_TH << 16),
	ZX_SMCT_INPORT_TH | (ZX_SMCT_INPORT_TH << 16),
	ZX_SMCT_COS7_TH | (ZX_SMCT_INPORT_TH << 16),
	ZX_SMCT_INPORT_TH | (ZX_SMCT_COS7_TH << 16),
	ZX_SMCT_COS_LAST | (ZX_SMCT_COS_LAST << 16),
	ZX_SMCT_COS_LAST | (ZX_SMCT_INPORT_TH << 16),
};

static void zx_smct_prepare(void)
{
	phys_addr_t base = ZX_NPPT_BASE;
	u32 saved[ARRAY_SIZE(zx_smct_offsets)];
	u32 i;

	for (i = 0; i < ARRAY_SIZE(zx_smct_offsets); i++)
		saved[i] = readl(base + zx_smct_offsets[i]);

	writel(0x1f00, base + 0xc000);
	writel(0x1fff, base + 0xc004);
	writel(0x9, base + ZX_NPPT_SMCT_CTRL);
	for (i = 0; i < 4; i++)
		writel((saved[3 + i] & ZX_SMCT_PAIR_PRESERVE) |
		       zx_smct_cos_pairs[i],
		       base + 0xc028 + 4 * i);
	for (i = 0; i < 8; i++)
		writel((saved[7 + i] & ZX_SMCT_PAIR_PRESERVE) |
		       zx_smct_inport_pairs[i],
		       base + 0xc03c + 4 * i);
	writel((saved[15] & ~ZX_SMCT_MC_TH_MASK) | ZX_SMCT_MC_TH,
	       base + 0xc038);
	writel(ZX_SMCT_NP1_TH, base + 0xc05c);
	writel((saved[17] & GENMASK(31, 30)) | ZX_SMCT_NP1_TH |
	       (ZX_SMCT_NP1_TH << 16),
	       base + 0xc060);
}

/*
 * MF extension table (SE ERAM table 50): the per-SPA-memory port
 * attribute word, mirrored so the multi-forward engine accepts
 * CPU-originated frames for the port.  The SPA attribute (address 19)
 * is read-modify-written on the memory and its companion, then copied
 * into word 3 of the MF entry (with a read-back check).
 */
static int zx_mf_eram_entry_write(u32 mem_id, const u32 *data)
{
	u32 addr_ind = (mem_id + ZX_PPU_MF_ERAM_BASE_BLOCK) << 7;
	u32 rd[ZX_SMMU0_WORDS];
	int ret;

	ret = zx_smmu0_write(addr_ind, data, ZX_SMMU0_CMD_WRITE);
	if (ret)
		return ret;

	ret = zx_smmu0_read(addr_ind, rd, ZX_SMMU0_CMD_READ);
	if (ret)
		return ret;

#if ZX_ETH_DEBUG
	if (memcmp(data, rd, sizeof(rd)))
		printf("zx279133-eth: dbg mf mem %u readback %08x "
		       "%08x %08x %08x != %08x %08x %08x %08x\n",
		       mem_id, rd[0], rd[1], rd[2], rd[3],
		       data[0], data[1], data[2], data[3]);
#endif

	return 0;
}

static int zx_mf_eram_attr_set(u32 mem_id, u32 attr)
{
	u32 addr_ind = (mem_id + ZX_PPU_MF_ERAM_BASE_BLOCK) << 7;
	u32 data[ZX_SMMU0_WORDS];
	int ret;

	ret = zx_smmu0_read(addr_ind, data, ZX_SMMU0_CMD_READ);
	if (ret)
		return ret;
	data[3] = attr;

	return zx_mf_eram_entry_write(mem_id, data);
}

static int zx_mf_port_attr_set(u32 mem_id, u32 companion, u32 bit)
{
	u32 attr;
	int ret;

	ret = zx_spa_read(mem_id, 19, &attr);
	if (ret)
		return ret;
	attr |= bit;
	ret = zx_spa_write(mem_id, 19, attr);
	if (ret)
		return ret;
	ret = zx_spa_write(companion, 19, attr);
	if (ret)
		return ret;
	return zx_mf_eram_attr_set(mem_id, attr);
}

static int zx_mf_port_ppuinit(void)
{
	unsigned int mem_id;
	int ret;

	ret = zx_mf_port_attr_set(0, 14, BIT(17) | BIT(18));
	if (ret)
		return ret;

	for (mem_id = 1; mem_id <= 5; mem_id++) {
		ret = zx_mf_port_attr_set(mem_id,
					  mem_id == 5 ? 10 : mem_id,
					  BIT(18));
		if (ret)
			return ret;
	}

	/* CPU-originated frames enter the PPU through logical port 15 */
	return zx_mf_port_attr_set(15, 15, BIT(18));
}

/*
 * SIPC final step: the reference raises the SIPC data path to 3 (the
 * two-stage sequence is 2 before the per-port bring-up, 3 right after)
 * and clears the scheduler-mode-switch bit.  This runs in both the
 * factory (ROM) and software-microcode worlds: the reference's top-level
 * bring-up applies it unconditionally at the end.
 */
static void zx_sipc_final_prepare(void)
{
	u32 old = readl(ZX_NPPT_BASE + ZX_NPPT_SIPC_CFG);

#if ZX_ETH_DEBUG
	printf("zx279133-eth: dbg sipc: cfg 0x%08x -> 0x%08x\n", old,
	       (unsigned)((old & ~ZX_NPPT_SIPC_SCH_MODE_SW) | 3));
#endif
	writel((old & ~ZX_NPPT_SIPC_SCH_MODE_SW) | 3,
	       ZX_NPPT_BASE + ZX_NPPT_SIPC_CFG);
#if ZX_ETH_DEBUG
	printf("zx279133-eth: dbg sipc: write ok, readback 0x%08x\n",
	       readl(ZX_NPPT_BASE + ZX_NPPT_SIPC_CFG));
#endif
}

/*
 * Bring the PON serdes into its operational mode: select the mode and
 * enable it, then enable activate0.  The reference runs this as the final
 * NPPT init step, after the SIPC data path is enabled.
 */
static void zx_pon_serdes_enable(void)
{
	writel((readl(ZX_PON_SERDES_BASE + ZX_PON_SERDES_MODE_CTRL) &
		 ZX_PON_SERDES_MODE_CTRL_CLR) | ZX_PON_SERDES_MODE_CTRL_EN,
	       ZX_PON_SERDES_BASE + ZX_PON_SERDES_MODE_CTRL);
	writel(readl(ZX_PON_SERDES_BASE + ZX_PON_SERDES_ACTIVATE0) |
	       ZX_PON_SERDES_ACTIVATE0_EN,
	       ZX_PON_SERDES_BASE + ZX_PON_SERDES_ACTIVATE0);
}

/* packet-detection (SDET) frame configuration */
static void zx_nppt_sdet(void)
{
	phys_addr_t base = ZX_NPPT_BASE;

	if (zx_ppu_sw_mcode) {
		/* the kernel firmware keeps the frame-size limit
		 * fields and programs the detection thresholds
		 */
		writel((readl(base + ZX_NPPT_SDET_CFG0) &
			 0xf0000000) | 0x800000c,
		       base + ZX_NPPT_SDET_CFG0);
		writel((readl(base + ZX_NPPT_SDET_CFG1) &
			 0xc0000000) | 0x20000c,
		       base + ZX_NPPT_SDET_CFG1);
		return;
	}

	writel(ZX_NPPT_SDET_CFG0_VAL, base + ZX_NPPT_SDET_CFG0);
	writel(ZX_NPPT_SDET_CFG1_VAL, base + ZX_NPPT_SDET_CFG1);
}

/*
 * Release the global SMAC egress gates.  The reference bring-up runs
 * this immediately after the per-port SMAC configuration and before
 * the packet-detection / TPID / SMCT / IDM steps.
 */
static void zx_nppt_smac_data_path(void)
{
	phys_addr_t base = ZX_NPPT_BASE;

	writel((readl(base + ZX_NPPT_EGRESS_GATE_A) &
	       ZX_NPPT_EGRESS_GATE_A_MASK) | ZX_NPPT_EGRESS_GATE_A_VAL,
	       base + ZX_NPPT_EGRESS_GATE_A);
	writel((readl(ZX_TOPCRM_CFG) & ZX_TOPCRM_SMAC_GATE_CLR) |
	       ZX_TOPCRM_SMAC_GATE_BIT, ZX_TOPCRM_CFG);
	writel(readl(base + ZX_NPPT_EGRESS_GATE_B) & ZX_NPPT_EGRESS_GATE_B_CLR,
	       base + ZX_NPPT_EGRESS_GATE_B);
}

/*
 * Global egress configuration of the NPPT: buffer geometry (GREG), the
 * port-control registers and the egress control words.  The values are
 * the board reference state (the hardware configuration the factory
 * bring-up leaves behind); with any other combination the PPU consumes
 * the TX descriptors but the frames never reach the wire.  The vendor
 * runs this as part of the big CPU-net context function, after the PPU
 * microcode is loaded.
 */
static void zx_nppt_buf_runt(void)
{
	phys_addr_t base = ZX_NPPT_BASE;
	int mac;

	if (zx_ppu_sw_mcode) {
		/* buffer geometry of the kernel firmware, with the
		 * runt-error masks enabled
		 */
		writel(ZX_NPPT_BUF_SIZE_VAL, base + ZX_NPPT_BUF_SIZE);
		writel(ZX_NPPT_BUF_USABLE_VAL, base + ZX_NPPT_BUF_USABLE);
		writel(ZX_NPPT_RED_BUF_USABLE_VAL,
		       base + ZX_NPPT_RED_BUF_USABLE);

		for (mac = 0; mac < 4; mac++)
			writel(readl(base + ZX_NPPT_SMAC_RUNT(mac)) |
			       ZX_NPPT_SMAC_RUNT_MASK,
			       base + ZX_NPPT_SMAC_RUNT(mac));
		writel(readl(base + ZX_NPPT_SMAC6_RUNT) |
		       ZX_NPPT_SMAC6_RUNT_MASK,
		       base + ZX_NPPT_SMAC6_RUNT);
		writel(readl(base + ZX_NPPT_XMAC_RUNT(0)) |
		       ZX_NPPT_XMAC_RUNT_MASK,
		       base + ZX_NPPT_XMAC_RUNT(0));
		writel(readl(base + ZX_NPPT_XMAC_RUNT(1)) |
		       ZX_NPPT_XMAC_RUNT_MASK,
		       base + ZX_NPPT_XMAC_RUNT(1));
		return;
	}

	/*
	 * Global egress configuration of the factory bring-up (ROM
	 * microcode): the port-control registers and the buffer
	 * geometry the factory state leaves behind; the runt-error
	 * masks stay clear.
	 *
	 * These are the boot-state values (the board reference's state
	 * at the prompt, before any traffic).  The ROM microcode takes
	 * over at the first CPU TX frame and moves them to the
	 * working-state values on its own (0x0008 |= 0x800, 0x0084 -> 1,
	 * 0x0088 -> 0xc78, 0x00c0 -> 0, 0x00c4 -> 0x440, plus the UOPC
	 * block).  Pre-writing the working-state values leaves the ROM
	 * microcode with nothing to do and the flow is never set up, so
	 * the boot-state values are programmed here.
	 */
	writel(0x2000, base + 0x0008);

	writel(ZX_NPPT_BUF_SIZE_FACTORY, base + ZX_NPPT_BUF_SIZE);
	writel(ZX_NPPT_BUF_USABLE_FACTORY, base + ZX_NPPT_BUF_USABLE);
	writel(ZX_NPPT_RED_BUF_USABLE_VAL, base + ZX_NPPT_RED_BUF_USABLE);

	writel(0, base + 0x0084);
	writel(0x71, base + 0x0088);
	writel(0x8000, base + 0x00c0);
	writel(0x400, base + 0x00c4);
	writel(0x287, base + 0x0184);
	writel(0x4c, base + 0x0188);

	for (mac = 0; mac < 4; mac++)
		writel(0, base + ZX_NPPT_SMAC_RUNT(mac));
	writel(0, base + ZX_NPPT_SMAC6_RUNT);
	writel(0, base + ZX_NPPT_XMAC_RUNT(0));
	writel(0, base + ZX_NPPT_XMAC_RUNT(1));
}

/*
 * One-time NPPT engine bring-up: the vendor CPU-net global sequence
 * (TOPCRM chip config, SIPC data-path enable, BMU ready-gate and queue
 * entry table) plus the full PPU / SE preparation in the reference
 * order: SE policer, SE session-description tables and stat clients,
 * the factory PPU microcode (with its SPA packet-type / port-flow
 * tables), the PPU init tail (i-key config, L2/L3 MTU, WANID CPU MACs,
 * cluster runtime), the SPA runtime tables, the ISU init, the SMCT /
 * SDET thresholds and the late TCP / OAM config.  The per-port SMAC
 * configuration, the final SIPC step, the global SMAC egress gates,
 * the buffer geometry / runt masks, the IDM data path and the PON
 * serdes are done by the caller, in the vendor's order.
 */
/*
 * The NPPT engine bring-up is one-time and global: both the built-in
 * GEPHY (1000BASE-X) and the 2.5G (XMAC0) data paths share it, so guard
 * against running it more than once.
 */
static void zx_smac_sopc_pre_phase(void);
static void zx_smac_sopc_handshake(void);

static bool zx_nppt_global_done;

int zx_nppt_global_init(const u8 *cpu_mac)
{
	int ret;

	if (zx_nppt_global_done)
		return 0;
#if ZX_ETH_DEBUG
	int step = 0;

#define ZX_NPPT_STEP(name) do { \
	step++; \
	printf("zx279133-eth: dbg nppt step %d: %s\n", step, name); \
} while (0)
#else
#define ZX_NPPT_STEP(name) do { } while (0)
#endif

	ZX_NPPT_STEP("topcrm");
	ret = zx_nppt_topcrm();
	if (ret)
		goto out;

	/*
	 * SIPC data path: enable (2) now; the reference keeps it at 2
	 * through the per-port SMAC bring-up and only raises it to 3
	 * right after (zx_sipc_final_prepare in start()).
	 */
	writel(2, ZX_NPPT_BASE + ZX_NPPT_SIPC_CFG);

	ZX_NPPT_STEP("gate_check");
	ret = zx_nppt_gate_check();
	if (ret)
		goto out;

	/*
	 * SMAC port pre-phase (before the flow table): disable the four
	 * GE ports and mark them in the port-state register, the way the
	 * reference does at boot.
	 */
	ZX_NPPT_STEP("smac_sopc_pre");
	zx_smac_sopc_pre_phase();

	/*
	 * ROM-mode PPU flow table: with the SoC's ROM-resident microcode
	 * the factory bring-up programs the PPU's flow / routing table and
	 * the per-port SPA port-attribute words here, under the SIPC
	 * data-path value 2 and before the per-port SMAC bring-up.  The
	 * kernel firmware carries the equivalent configuration in its
	 * tagged tail, so the step is ROM-mode only.
	 */
	if (!zx_ppu_sw_mcode) {
		ZX_NPPT_STEP("ppu_flow_table");
		ret = zx_ppu_rom_flow_table();
		if (ret)
			goto out;
	}

	/*
	 * The SE / SMCT / MF-port tables and the PPU software-microcode
	 * image (with its init tail) are only needed when the PPU runs
	 * the kernel firmware.  With the SoC's ROM-resident microcode the
	 * factory bring-up state already carries them, so these SMMU0
	 * writes are skipped.
	 */
	if (zx_ppu_sw_mcode) {
		ZX_NPPT_STEP("se_plcr");
		ret = zx_se_plcr_init();
		if (ret)
			goto out;

		ZX_NPPT_STEP("se_sdt");
		ret = zx_se_sdt_create();
		if (ret)
			goto out;

		ZX_NPPT_STEP("se_stat");
		zx_se_stat_runtime_prepare();

		ZX_NPPT_STEP("ppu_mcode");
		ret = zx_ppu_mcode_prepare();
		if (ret)
			goto out;

		ZX_NPPT_STEP("ppu_init_tail");
		ret = zx_ppu_init_tail(cpu_mac);
		if (ret)
			goto out;

		ZX_NPPT_STEP("smct");
		zx_smct_prepare();

		ZX_NPPT_STEP("mf_port");
		ret = zx_mf_port_ppuinit();
		if (ret)
			goto out;
	}

	/*
	 * Per-port SMAC handshake (right after the flow table, the
	 * reference order): program each port's PPU word + SMAC block,
	 * pulse its egress enable, clear its port-state bit and ack the
	 * per-port send-enable.  The PPU builds its per-port routing
	 * state from this sequence.
	 */
	ZX_NPPT_STEP("smac_sopc_handshake");
	zx_smac_sopc_handshake();

	ZX_NPPT_STEP("spa");
	zx_spa_prepare(cpu_mac);

	/*
	 * Factory (ROM microcode) state: the shared-memory control
	 * register is cleared before the engine is handed the rings;
	 * the software-microcode path rewrites it later (SMCT).
	 */
	if (!zx_ppu_sw_mcode)
		writel(0, ZX_NPPT_BASE + ZX_NPPT_SMCT_CTRL);

	ZX_NPPT_STEP("nppu_early");
	ret = zx_nppu_early_prepare();
	if (ret)
		goto out;

	ZX_NPPT_STEP("nppu_late");
	zx_nppu_late_prepare();

	ZX_NPPT_STEP("sdet");
	zx_nppt_sdet();

#if ZX_ETH_DEBUG
	{
		unsigned int i;
		u32 v;

		printf("zx279133-eth: dbg ppu post: rdy=0x%08x pc=0x%08x "
		       "ikey=0x%08x agclk=0x%08x\n",
		       readl(ZX_PPU_CLUSTER_RDY),
		       readl(ZX_PPU_CLUSTER_PC),
		       readl(ZX_PPU_IKEY_AFULL),
		       readl(ZX_PPU_AGCLK_CFG));
		for (i = 0; i < 8; i++) {
			if (zx_spa_read(ZX_SPA_MEM_PKT_TYPE, i, &v))
				break;
			printf("zx279133-eth: dbg pkttype[%d] = 0x%08x\n",
			       i, v);
		}
	}
#endif

	ret = 0;
out:
#if ZX_ETH_DEBUG
	if (ret) {
		printf("zx279133-eth: dbg nppt FAILED at step %d (ret=%d)\n",
		       step, ret);
		printf("zx279133-eth: dbg regs: gate=0x%08x qe=0x%08x "
		       "ppu_rdy=0x%08x ppu_pc=0x%08x block=0x%08x "
		       "spa=0x%08x smmu=0x%08x\n",
		       readl(ZX_NPPT_BASE + ZX_NPPT_GATE_STATUS),
		       readl(ZX_NPPT_BASE + ZX_NPPT_QE_STATUS),
		       readl(ZX_PPU_CLUSTER_RDY),
		       readl(ZX_PPU_CLUSTER_PC),
		       readl(ZX_PPU_BLOCK_RDY),
		       readl(ZX_NPPT_BASE + ZX_NPPT_SPA_STATUS),
		       readl(ZX_SMMU0_RAM_DONE));
	}
#endif
	if (!ret)
		zx_nppt_global_done = true;
	return ret;
}

/*
 * The global tail steps, in the reference order: the final SIPC step, the
 * all-port egress enable, the global SMAC egress gates, the buffer
 * geometry / runt masks, the IDM ring + buffer initialisation, the PON
 * serdes enable and the PPU route-engine release.  This is the set of
 * steps that both the GEPHY (1000BASE-X) and the 2.5G (XMAC0) data paths
 * share; the per-port MAC / PHY bring-up (the GE SMAC configuration or the
 * 2.5G serdes + XMAC0) runs between zx_nppt_global_init() and this.
 *
 * s->tx_port must be set by the caller first; on return s->idm_ready is
 * set.
 */
static void zx_nppt_port_enable_all(void);
static void zx_idm_session_init(struct zx_idm_session *s, const u8 *mac);

/*
 * Total size of the ring/buffer region (jumbo-pool offset 0x568000 plus the
 * 256 jumbo buffers) and the allocation alignment.  The base is over-aligned
 * to 64 KiB so every segment keeps a DMA-safe (>= 4 KiB) alignment no matter
 * where the pool hands out the block.
 */
#define ZX_IDM_MEM_SIZE		((u32)(0x568000 + ZX_IDM_JB_BUFS * ZX_IDM_JB_STRIDE))
#define ZX_IDM_MEM_ALIGN	0x10000	/* 64 KiB */

/*
 * Allocate the global ring/buffer region from the malloc pool and latch its
 * base into zx_idm_base.  Runs once (guarded): the rings are a single global
 * set shared by the GE and 2.5G data paths, and the region is pinned for the
 * lifetime of the network stack (never freed).  U-Boot maps DRAM identity
 * (virtual == physical), so the malloc pointer is directly usable as the
 * physical base the IDM registers expect.
 */
static int zx_idm_mem_alloc(void)
{
	void *p;

	if (zx_idm_base)
		return 0;	/* already allocated */

	p = malloc(ZX_IDM_MEM_SIZE + ZX_IDM_MEM_ALIGN);
	if (!p)
		return -ENOMEM;

	zx_idm_base = ((phys_addr_t)(uintptr_t)p + ZX_IDM_MEM_ALIGN - 1) &
		      ~((phys_addr_t)ZX_IDM_MEM_ALIGN - 1);

	printf("zx279133-eth: IDM ring/buffer region @ 0x%08lx (%u KiB, malloc)\n",
	       (unsigned long)zx_idm_base, ZX_IDM_MEM_SIZE >> 10);

	return 0;
}

int zx_nppt_global_tail(const u8 *cpu_mac, struct zx_idm_session *s)
{
	int ret;

#if ZX_ETH_DEBUG
#define ZX_TAIL_STEP(name) do { \
	printf("zx279133-eth: dbg tail: %s\n", name); \
} while (0)
#else
#define ZX_TAIL_STEP(name) do { } while (0)
#endif

	ZX_TAIL_STEP("sipc_final");
	zx_sipc_final_prepare();

	/*
	 * per-port egress enable: the reference pulses every logical port
	 * here, right after the per-port configuration and before the
	 * global data-path step
	 */
	ZX_TAIL_STEP("port_enable_all");
	zx_nppt_port_enable_all();

	/*
	 * release the global SMAC egress gates, then the buffer geometry /
	 * runt masks and finally the IDM data path
	 */
	ZX_TAIL_STEP("smac_data_path");
	zx_nppt_smac_data_path();
	ZX_TAIL_STEP("buf_runt");
	zx_nppt_buf_runt();
	ZX_TAIL_STEP("idm_mem_alloc");
	ret = zx_idm_mem_alloc();
	if (ret)
		return ret;

	ZX_TAIL_STEP("idm_session_init");
	zx_idm_session_init(s, cpu_mac);
	s->idm_ready = true;

	/* final NPPT init step: bring the PON serdes up */
	ZX_TAIL_STEP("pon_serdes_enable");
	zx_pon_serdes_enable();

	/* release the PPU route engine before any TX descriptor is published */
	ZX_TAIL_STEP("route_set");
	zx_route_set();
	ZX_TAIL_STEP("done");

	return 0;
}

/* ------------------------------------------------------------------- */
/* per-port SMAC configuration                                         */
/* ------------------------------------------------------------------- */

/*
 * smac_reset(): pulse the per-MAC reset bit of the NPPT soft-reset
 * register.  The bit is cleared to assert the reset and set to release
 * it.
 */
static void zx_smac_reset(phys_addr_t base, int mac)
{
	u32 old = readl(base + ZX_NPPT_SOFT_RESET);

	writel(old & ~BIT(mac), base + ZX_NPPT_SOFT_RESET);
	udelay(ZX_NPPT_RESET_US);
	writel(old | BIT(mac), base + ZX_NPPT_SOFT_RESET);
}

/*
 * Release the port egress: the hardware sets bit 0 of the per-MAC
 * status word once the port-enable sequence is latched, and the NPPT
 * holds the port's egress until the driver writes 1 to the per-MAC
 * send-enable word.  The reference waits up to 10 short polls for the
 * status bit and then writes the send-enable register unconditionally
 * after the loop (a second write if the bit latched).  Writing it only
 * when the bit latches leaves the egress held when the bit does not
 * latch, so the final write is done unconditionally here as well.
 * Returns true if the status bit was seen before the final write.
 */
static bool zx_sopc_port_ack(phys_addr_t base, int mac)
{
	unsigned int i;
	bool ready = false;

	for (i = 0; i < ZX_SOPC_READY_TRIES; i++) {
		if (readl(base + ZX_NPPT_SOPC_READY(mac)) & 1) {
			ready = true;
			udelay(ZX_SOPC_READY_DELAY_US);
			writel(1, base + ZX_NPPT_SOPC_SEND(mac));
			break;
		}
		udelay(ZX_SOPC_READY_DELAY_US);
	}

	writel(1, base + ZX_NPPT_SOPC_SEND(mac));

	if (!ready && ZX_ETH_DEBUG)
		printf("zx279133-eth: port %d: enable event not latched "
		       "(0x%08x=0x%08x), send enable written anyway\n",
		       mac, (unsigned)(base + ZX_NPPT_SOPC_READY(mac)),
		       readl(base + ZX_NPPT_SOPC_READY(mac)));

	return ready;
}

/*
 * nppt_smac_init() for a single port: route the port to the unicast
 * PHY domain, pulse the per-port soft reset, program the SMAC block
 * and publish the port to the shared queue.  The reference runs this
 * for all four GE ports before the global data-path step.
 */
static void zx_smac_init_port(int mac)
{
	phys_addr_t smac = ZX_SMAC_BASE + (phys_addr_t)mac * ZX_SMAC_STRIDE;
	phys_addr_t base = ZX_NPPT_BASE;
	u32 word;

	writel(readl(base + ZX_NPPT_UNI_MODE(mac)) & ~ZX_NPPT_UNI_MODE_CLR,
	       base + ZX_NPPT_UNI_MODE(mac));

	/*
	 * Vendor-faithful GE SMAC per-port program (the reference's
	 * nppt_smac_init loop, 0x5904c): CFG0=0x00ba0000, CFG4=0x3fff,
	 * CFG8=0x80000001, CFG_E0=0x00010000, refresh the port mask from
	 * the duplex bit, then set the low enable bits (CFG0 |= 0x2).  The
	 * reference does NOT touch CFG_B00/CFG_D00 and does NOT preset the
	 * 0x2200 speed/duplex bits here (the link handler adds them).
	 */
	writel(0x00ba0000, smac + ZX_SMAC_CFG0);
	zx_smac_reset(base, mac);
	writel(0x00ba0000, smac + ZX_SMAC_CFG0);
	writel(0x3fff, smac + ZX_SMAC_CFG4);
	writel(0x80000001, smac + ZX_SMAC_CFG8);
	writel(0x00010000, smac + ZX_SMAC_CFG_E0);

	word = readl(smac + ZX_SMAC_CFG0);
	if (word & ZX_SMAC_CFG0_DUPLEX)
		writel(readl(ZX_NPPT_PORT_MASK) & ~BIT(mac), ZX_NPPT_PORT_MASK);
	else
		writel(readl(ZX_NPPT_PORT_MASK) | BIT(mac), ZX_NPPT_PORT_MASK);

	udelay(100);
	writel(readl(smac + ZX_SMAC_CFG0) | 0x2, smac + ZX_SMAC_CFG0);

	zx_sopc_port_ack(base, mac);
}

/*
 * The NPPT port-mask register (0x190343f0): bit n is set iff port n
 * runs half-duplex; a full-duplex port has its bit cleared.  The
 * reference refreshes it on every link state update.
 */
static void zx_smac_mask_update(int mac, bool fdx)
{
	u32 mask = readl(ZX_NPPT_PORT_MASK);

	if (fdx)
		mask &= ~BIT(mac);
	else
		mask |= BIT(mac);
	writel(mask, ZX_NPPT_PORT_MASK);
}

/*
 * Program the SMAC CFG0 speed/duplex bits and the port mask on a link
 * status change, the way the reference does.  When the full-duplex
 * state actually flips, the reference additionally re-pulses the port
 * and re-programs the SMAC block (CFG8, CFG_E0, CFG_D00, CFG_D30) and
 * re-acks the port-enable event.
 */
static void zx_smac_link_cfg(int mac, int speed, bool fdx)
{
	phys_addr_t smac = ZX_SMAC_BASE + (phys_addr_t)mac * ZX_SMAC_STRIDE;
	u32 old, cfg;

	old = readl(smac + ZX_SMAC_CFG0);
	switch (speed) {
	case 1000:
		cfg = (old & ~(ZX_SMAC_CFG0_DUPLEX | ZX_SMAC_CFG0_SPEED_10_100M)) |
		      (fdx ? ZX_SMAC_CFG0_DUPLEX : 0);
		break;
	case 100:
		cfg = (old & ~(ZX_SMAC_CFG0_DUPLEX | ZX_SMAC_CFG0_SPEED_10M)) |
		      ZX_SMAC_CFG0_SPEED_10_100M |
		      (fdx ? ZX_SMAC_CFG0_DUPLEX : 0);
		break;
	default: /* 10M */
		cfg = (old & ~(ZX_SMAC_CFG0_DUPLEX | ZX_SMAC_CFG0_SPEED_10M)) |
		      ZX_SMAC_CFG0_SPEED_10M | ZX_SMAC_CFG0_SPEED_10_100M |
		      (fdx ? ZX_SMAC_CFG0_DUPLEX : 0);
		break;
	}

	writel(cfg, smac + ZX_SMAC_CFG0);
	zx_smac_mask_update(mac, fdx);

	if (((old ^ cfg) & ZX_SMAC_CFG0_DUPLEX) == 0)
		return;

	/* full-duplex state flipped: full re-configuration */
	zx_smac_reset(ZX_NPPT_BASE, mac);
	writel(cfg, smac + ZX_SMAC_CFG0);
	zx_smac_mask_update(mac, fdx);
	writel(0x80000001, smac + ZX_SMAC_CFG8);
	writel(0x00011200, smac + ZX_SMAC_CFG_E0);
	writel(readl(smac + ZX_SMAC_CFG_D00) | 0x2, smac + ZX_SMAC_CFG_D00);
	writel(readl(smac + ZX_SMAC_CFG_D30) | 0x20, smac + ZX_SMAC_CFG_D30);
	zx_sopc_port_ack(ZX_NPPT_BASE, mac);
}

/* link up: restore the CFG0 port-enable bits (the reference does
 * |= 0x3) and refresh the port mask from the full-duplex state */
static void zx_smac_link_up(int mac)
{
	phys_addr_t smac = ZX_SMAC_BASE + (phys_addr_t)mac * ZX_SMAC_STRIDE;
	u32 cfg = readl(smac + ZX_SMAC_CFG0);

	writel(cfg | 0x3, smac + ZX_SMAC_CFG0);
	zx_smac_mask_update(mac, !!(cfg & ZX_SMAC_CFG0_DUPLEX));
}

/* link down: clear the CFG0 port-enable bits (the reference does
 * &= ~0x3) and refresh the port mask */
static void zx_smac_link_down(int mac)
{
	phys_addr_t smac = ZX_SMAC_BASE + (phys_addr_t)mac * ZX_SMAC_STRIDE;
	u32 cfg = readl(smac + ZX_SMAC_CFG0);

	writel(cfg & ~0x3, smac + ZX_SMAC_CFG0);
	zx_smac_mask_update(mac, !!(cfg & ZX_SMAC_CFG0_DUPLEX));
}

/*
 * Per-port egress enable, the way the reference brings the ports up in
 * start(): for every logical port, pulse bit (1 << port) of the port
 * enable register (clear, settle 400 us, set).  Without this the NPPT
 * accepts the TX descriptors but drops the frame at egress.
 *
 * The port-mask register (0x190343f0) is deliberately not touched
 * here: bit n is a half-duplex indicator (set = HDX, cleared = FDX),
 * and the per-port SMAC configuration and the link state handlers in
 * start() maintain it per port.
 */
static void zx_nppt_port_enable_all(void)
{
	unsigned int port;
	u32 old;

	for (port = 0; port < 8; port++) {
		old = readl(ZX_NPPT_PORT_ENABLE);
		writel(old & ~(1u << port), ZX_NPPT_PORT_ENABLE);
		udelay(400);
		writel(old | (1u << port), ZX_NPPT_PORT_ENABLE);
	}

#if ZX_ETH_DEBUG
	printf("zx279133-eth: dbg port enable: 0x192c0004=0x%08x 0x190343f0=0x%08x\n",
	       readl(ZX_NPPT_PORT_ENABLE), readl(ZX_NPPT_PORT_MASK));
#endif
}

/*
 * The four built-in SMAC (GE) ports publish to the PPU through a
 * per-port handshake (the reference runs it at boot, before any frame
 * is sent):
 *
 *   1. pre-phase: every port's configuration word is cleared (port
 *      disabled) and its bit is marked in the port-state register
 *      (0x190343f0), cumulatively 1 -> 3 -> 7 -> f
 *
 *   2. per-port loop: the port's PPU configuration word (0x19000014 +
 *      4*port), the SMAC block (configuration word with the port-enable
 *      bits, CFG4 / CFG8 / CFG_E0), a pulse of the per-port egress
 *      enable bit (0x192c0004), then the port-state bit is cleared and
 *      the per-port send-enable is acked (0x190342b0 + 4*port)
 *
 * The PPU builds its per-port routing (port-map) state from this
 * handshake; without it the engine consumes the CPU TX descriptors but
 * never publishes the frame to the MAC egress.
 */
static void zx_smac_sopc_pre_phase(void)
{
	unsigned int port;

	for (port = 0; port < 4; port++) {
		phys_addr_t smac = ZX_SMAC_BASE + (phys_addr_t)port * ZX_SMAC_STRIDE;

		writel(0, smac + ZX_SMAC_CFG0);
		writel(readl(ZX_NPPT_PORT_MASK) | BIT(port), ZX_NPPT_PORT_MASK);
	}
}

static void zx_smac_sopc_handshake(void)
{
	phys_addr_t base = ZX_NPPT_BASE;
	unsigned int port;

	for (port = 0; port < 4; port++) {
		phys_addr_t smac = ZX_SMAC_BASE + (phys_addr_t)port * ZX_SMAC_STRIDE;

		writel(0x00201000, base + 0x14 + 4 * port);
		writel(ZX_SMAC_PREPARE_WORD, smac + ZX_SMAC_CFG0);
		writel(readl(ZX_NPPT_PORT_ENABLE) & ~BIT(port),
		       ZX_NPPT_PORT_ENABLE);
		writel(0xffffffff, ZX_NPPT_PORT_ENABLE);
		writel(ZX_SMAC_PREPARE_WORD, smac + ZX_SMAC_CFG0);
		writel(0x00003fff, smac + ZX_SMAC_CFG4);
		writel(0x80000001, smac + ZX_SMAC_CFG8);
		writel(0x00011200, smac + ZX_SMAC_CFG_E0);
		writel(readl(ZX_NPPT_PORT_MASK) & ~BIT(port), ZX_NPPT_PORT_MASK);
		writel(1, base + ZX_NPPT_SOPC_SEND(port));
		writel(ZX_SMAC_PREPARE_WORD, smac + ZX_SMAC_CFG0);
	}
}

/*
 * The NPPT publishes descriptor handoff readiness through the per-MAC
 * bits of the ready register.  Poll it after the SMAC configuration.
 */
static bool zx_nppt_wait_ready(void)
{
	unsigned int i;

	for (i = 0; i < ZX_NPPT_READY_TRIES; i++) {
		if ((readl(ZX_NPPT_BASE + ZX_NPPT_READY) &
		     ZX_NPPT_READY_MASK) == ZX_NPPT_READY_MASK)
			return true;
		udelay(ZX_NPPT_READY_DELAY_US);
	}

	return false;
}

/*
 * Publish the CPU-side MAC to the NPPT filter registers, the way the
 * vendor data path does: the last four MAC bytes as one word (byte 2 in
 * the top byte), the first two as an 8-bit-pair word.
 */
static void zx_nppt_set_cpu_mac(const u8 *mac)
{
	writel(((u32)mac[2] << 24) | ((u32)mac[3] << 16) |
	       ((u32)mac[4] << 8) | mac[5], ZX_NPPT_BASE + ZX_NPPT_CPU_MAC);
	writel(((u32)mac[0] << 8) | mac[1], ZX_NPPT_BASE + ZX_NPPT_CPU_MAC + 4);
}

/* ------------------------------------------------------------------- */
/* GEPHY enable + link detection                                       */
/* ------------------------------------------------------------------- */

/*
 * zte_set_gephy_enable(): the transceiver is enabled by clearing bit 11
 * of clause-22 register 0.
 */
static int zx_gephy_enable(struct zx_gephy_eth_priv *priv)
{
	int val;

	val = zx_gephy_mdio_read(priv, ZX_GEPHY_REG_BMCR);
	if (val < 0)
		return val;

	return zx_gephy_mdio_write(priv, ZX_GEPHY_REG_BMCR,
				   val & ~ZX_GEPHY_ENABLE_BIT);
}

/*
 * check_phy_gephy(): latch a fresh link read from clause-22 register 26
 * (blank register 30, drop the stale read, settle, read again).  Returns
 * 0 with the speed / duplex filled in, or -ENOLINK when the link is
 * down.
 */
static int zx_gephy_get_link(struct zx_gephy_eth_priv *priv)
{
	int val;
	u32 speed_code;

	val = zx_gephy_mdio_read(priv, ZX_GEPHY_REG_30);
	if (val < 0)
		return val;
	if (zx_gephy_mdio_write(priv, ZX_GEPHY_REG_30, 0))
		return -EIO;
	(void)zx_gephy_mdio_read(priv, ZX_GEPHY_REG_STATUS);
	udelay(ZX_GEPHY_LINK_SETTLE_US);

	val = zx_gephy_mdio_read(priv, ZX_GEPHY_REG_STATUS);
	if (val < 0)
		return val;
	(void)zx_gephy_mdio_write(priv, ZX_GEPHY_REG_30, val);

	if (!(val & ZX_GEPHY_STATUS_LINK))
		return -ENOLINK;

	speed_code = FIELD_GET(ZX_GEPHY_STATUS_SPEED_MASK, val);
	switch (speed_code) {
	case ZX_GEPHY_SPEED_1000:
		priv->link_speed = 1000;
		break;
	case ZX_GEPHY_SPEED_100:
		priv->link_speed = 100;
		break;
	case ZX_GEPHY_SPEED_10:
	default:
		priv->link_speed = 10;
		break;
	}
	priv->link_duplex = (val & ZX_GEPHY_STATUS_DUPLEX) ? 1 : 0;

	return 0;
}

/* ------------------------------------------------------------------- */
/* on-demand automatic port selection ('autoport' command)              */
/* ------------------------------------------------------------------- */

/*
 * Link-negotiation poll window: the MDIO bring-up that this function
 * triggers holds the GEPHYs in reset, and 1000BASE-X negotiation takes
 * ~2-3 s after that, so poll for the first link-up with an early exit
 * ((ZX_AUTOPORT_ROUNDS - 1) * ZX_AUTOPORT_POLL_MS of polling budget).
 * The cost is paid only when the 'autoport' command runs -- the scan
 * is deliberately out of the boot path so the kernel boot is never
 * delayed by it.
 */
#define ZX_AUTOPORT_ROUNDS	8
#define ZX_AUTOPORT_POLL_MS	500

/*
 * Automatic port selection, run on demand from the 'autoport' command:
 *
 * Probe MDIO0 -- which runs the GEPHY bring-up (pin-mux, PHY power /
 * reset, per-PHY init) -- then poll the clause-22 status register
 * (0x1a, link bit 6) of every built-in GEPHY port in eth-device
 * order.  The first port that comes up is exported as 'ethact': every
 * network command resolves the active device through eth_set_current(),
 * which reads 'ethact' first -- so the next ping/tftp/dhcp uses the
 * selected port, exactly like a manual 'setenv ethact ethN'.  This is
 * deliberately NOT a boot-time hook: the ~2-3 s link negotiation would
 * delay the kernel boot and the kernel redoes the negotiation anyway.
 * Run 'autoport' once after a cable change, before using the network.
 * The selection stays in RAM (no saveenv): a saved 'ethact' would
 * outlive the cable change that prompted it and point at a dead port
 * on the next boot.  This also stays consistent with the NPPT
 * one-port-per-boot egress behaviour: only the selected port is ever
 * started.
 *
 * The link check is a direct register read -- no 0x1e trigger dance
 * like zx_gephy_get_link() does: the direct read is what 'mdio read'
 * issues and it is board-verified to track the cable state reliably,
 * and a pure read has no side effects across the poll rounds.  0xffff
 * (bus floating / PHY not answering) is rejected as no-link.
 *
 * The 2.5G WAN port carries no 'zxic,mac-id' property, so the GE scan
 * skips it; when no GEPHY port is cabled the scan falls back to the WAN
 * port via zx2500b_wan_link_up() (its serdes/PHY bring-up + a real-time
 * link read — the link is not a cheap register read like the GEPHY one).
 */
static int zx_gephy_autoport_select(void)
{
	struct udevice *mdio = NULL;
	const struct mdio_ops *mdio_ops;
	struct udevice *dev, *sel_dev = NULL;
	int sel_gephy = -1, sel_speed = 0, sel_duplex = 0;
	int rounds;
	char name[16];

	if (uclass_get_device(UCLASS_MDIO, 0, &mdio)) {
		printf("zx279133-eth: autoport: MDIO0 probe failed, "
		       "keeping default\n");
		return -EIO;
	}
	mdio_ops = device_get_ops(mdio);

	for (rounds = 0; rounds < ZX_AUTOPORT_ROUNDS && !sel_dev; rounds++) {
		uclass_first_device_check(UCLASS_ETH, &dev);
		while (dev) {
			int mac_id = dev_read_u32_default(dev, "zxic,mac-id", -1);

			if (mac_id >= 0 && mac_id <= 3) {
				int gephy = ZX_GEPHY_MDIO_ADDR0 + mac_id;
				int val = mdio_ops->read(mdio, gephy,
							 MDIO_DEVAD_NONE,
							 ZX_GEPHY_REG_STATUS);

				if (val >= 0 && val != 0xffff &&
				    (val & ZX_GEPHY_STATUS_LINK)) {
					sel_dev = dev;
					sel_gephy = gephy;
					switch (FIELD_GET(ZX_GEPHY_STATUS_SPEED_MASK,
							  val)) {
					case ZX_GEPHY_SPEED_1000:
						sel_speed = 1000;
						break;
					case ZX_GEPHY_SPEED_100:
						sel_speed = 100;
						break;
					default:
						sel_speed = 10;
						break;
					}
					sel_duplex = !!(val & ZX_GEPHY_STATUS_DUPLEX);
					break;
				}
			}
			uclass_next_device_check(&dev);
		}
		if (!sel_dev && rounds + 1 < ZX_AUTOPORT_ROUNDS)
			mdelay(ZX_AUTOPORT_POLL_MS);
	}

	/*
	 * No built-in GEPHY port is cabled — fall back to the 2.5G WAN
	 * port.  Its line link only exists after the serdes/PHY bring-up
	 * (unlike the GEPHY ports' cheap MDIO register read), so the WAN
	 * driver does the check; its bring-up is idempotent, so the port
	 * still works normally for the net loop that follows.  This makes
	 * 'autoport' pick the 2.5G port when that is the cabled one,
	 * without a manual 'setenv ethact eth1'.
	 */
	if (!sel_dev) {
		uclass_first_device_check(UCLASS_ETH, &dev);
		while (dev) {
			if (dev_read_u32_default(dev, "zxic,mac-id",
						 -1) < 0) {
				int link = zx2500b_wan_link_up();

				if (link == 1) {
					sel_dev = dev;
					sel_gephy = -1;	/* not a GEPHY */
					sel_speed = 2500;
					sel_duplex = 1;	/* 2500BASE-X FDX */
				}
				break;		/* exactly one WAN device */
			}
			uclass_next_device_check(&dev);
		}
	}

	if (!sel_dev) {
		printf("zx279133-eth: autoport: no link up on the GE or "
		       "2.5G WAN ports, keeping default\n");
		return -ENOLINK;
	}

	sprintf(name, "eth%d", dev_seq(sel_dev));
	env_set("ethact", name);
	if (sel_gephy >= 0)
		printf("zx279133-eth: autoport: %s (gephy 0x%02x) link up"
		       " %dM %s -> ethact\n", name, sel_gephy, sel_speed,
		       sel_duplex ? "FDX" : "HDX");
	else
		printf("zx279133-eth: autoport: %s (2.5G WAN) link up %dM"
		       " %s -> ethact\n", name, sel_speed,
		       sel_duplex ? "FDX" : "HDX");
	return 0;
}

static int do_autoport(struct cmd_tbl *cmdtp, int flag, int argc,
		       char *const argv[])
{
	if (argc > 1)
		return CMD_RET_USAGE;

	if (zx_gephy_autoport_select())
		return CMD_RET_FAILURE;

	return CMD_RET_SUCCESS;
}

U_BOOT_CMD(autoport, 1, 1, do_autoport,
	   "select the cabled network port automatically",
	   "autoport - scan the built-in GEPHY ports for the first\n"
	   "    link-up and set it as 'ethact'; if none is cabled, the\n"
	   "    2.5G WAN port is checked too (serdes bring-up + link\n"
	   "    read).  Run once after a cable change, before ping/tftp/dhcp.\n");

/* ------------------------------------------------------------------- */
/* IDM data plane                                                      */
/* ------------------------------------------------------------------- */

static u8 *zx_idm_rx_desc(int queue, u32 index)
{
	return (u8 *)(uintptr_t)(ZX_IDM_RX_DESC +
			(phys_addr_t)queue * ZX_IDM_RX_DEPTH * ZX_IDM_DESC_SIZE +
			(phys_addr_t)index * ZX_IDM_DESC_SIZE);
}

/*
 * Fill one pool-table slot with a big-endian buffer start address.  The
 * engine pops these slots to learn the buffer addresses; buffer starts
 * are 0x900-aligned, so the byte-swapped form is the vendor's 24-bit
 * pool encoding.
 */
static void zx_idm_pool_slot_fill(phys_addr_t table, u32 slot, u32 buf)
{
	u32 *p = (u32 *)(uintptr_t)(table + (phys_addr_t)slot * 4);

	*p = cpu_to_be32(buf);
}

/*
 * Engine control image (the vendor idm init register sequence) plus the
 * buffer-pool handoff: the whole initial pool is staged on the pool
 * tables and published in one refill (1024 normal + 256 jumbo).
 */
static void zx_idm_session_init(struct zx_idm_session *s, const u8 *mac)
{
	phys_addr_t idm = ZX_IDM_BASE;
	u32 v;
	int i;

	/* zero the descriptor rings and the pool tables */
	memset((void *)(uintptr_t)ZX_IDM_RX_DESC, 0, ZX_IDM_RX_DESC_SZ);
	memset((void *)(uintptr_t)ZX_IDM_TX_RING, 0,
	       4 * ZX_IDM_TX_DESC_SZ);
	memset((void *)(uintptr_t)ZX_IDM_NORMAL_TABLE, 0, ZX_IDM_TABLE_SZ);
	memset((void *)(uintptr_t)ZX_IDM_JUMBO_TABLE, 0, ZX_IDM_TABLE_SZ);

	/* stage the initial buffer pool on the pool tables */
	for (i = 0; i < ZX_IDM_RX_BUFS; i++)
		zx_idm_pool_slot_fill(ZX_IDM_NORMAL_TABLE, i,
				      ZX_IDM_RX_POOL +
				      (phys_addr_t)i * ZX_IDM_BUF_STRIDE);
	for (i = 0; i < ZX_IDM_INIT_JB_BUFS; i++)
		zx_idm_pool_slot_fill(ZX_IDM_JUMBO_TABLE, i,
				      ZX_IDM_JUMBO_POOL +
				      (phys_addr_t)i * ZX_IDM_JB_STRIDE);

	/* make the rings and the pool tables visible to the engine */
	flush_dcache_range((unsigned long)ZX_IDM_MEM_BASE,
			   (unsigned long)ZX_IDM_MEM_END);

	/*
	 * control word: set bits 16-19, then clear 20-23 and set 20-24
	 * (two read-modify-write steps, as the vendor does)
	 */
	v = readl(idm + 0x0000);
	v |= 0x000f0000;
	writel(v, idm + 0x0000);
	v = readl(idm + 0x0000);
	v = (v & 0xf00fffff) | 0x1f00000;
	writel(v, idm + 0x0000);

	writel(0x06060606, idm + 0x0054);
	writel(0x00060606, idm + 0x0058);
	writel(0x07070707, idm + 0x005c);
	writel(0x07070707, idm + 0x0060);
	writel(0x00000f49, idm + 0x03fc);
	writel(0, idm + 0x00bc);

	v = readl(idm + 0x02c8);
	writel((v & 0xc0ffffff) | 0x12000000, idm + 0x02c8);

	writel(0x40, idm + 0x0124);
	writel(0x100, idm + 0x010c);
	writel(0x100, idm + 0x0110);
	writel((u32)ZX_IDM_NORMAL_TABLE, idm + 0x0104);
	writel((u32)ZX_IDM_JUMBO_TABLE, idm + 0x0108);

	/* hand the whole initial pool to the engine */
	writel(ZX_IDM_RX_BUFS, idm + ZX_IDM_REFILL);
	writel(ZX_IDM_INIT_JB_BUFS << ZX_IDM_REFILL_JUMBO_SHIFT,
	       idm + ZX_IDM_REFILL);

	writel(0, idm + 0x00c0);

	v = readl(idm + 0x0000);
	writel(v & ~0x8000000, idm + 0x0000);

	writel(0x4000000, idm + 0x000c);
	writel((u32)ZX_IDM_TX_RING, idm + 0x0004);
	writel((u32)ZX_IDM_RX_DESC, idm + 0x0008);

	/*
	 * With the ROM-resident microcode the factory TX buffer pool base
	 * (0x01b8) is self-configured to the SoC's default memory map; point
	 * it at our relocated TX pool so the egress buffers are where the
	 * descriptors say they are.  The descriptors carry absolute slot
	 * addresses (pool base + slot * stride); the pool holds
	 * ZX_IDM_ROM_TX_SLOTS rotating slots, all within this base.
	 */
	if (!zx_ppu_sw_mcode)
		writel((u32)ZX_IDM_TX_POOL, idm + 0x01b8);

	/* software state */
	for (i = 0; i < ZX_IDM_RX_QUEUES; i++)
		s->rx_head[i] = 0;
	s->normal_ret = ZX_IDM_RX_BUFS;
	s->jumbo_ret = ZX_IDM_INIT_JB_BUFS;

	/*
	 * latch the engine's 16-bit TX completion counter of the active
	 * egress queue; the ring index runs with it, so the producer
	 * starts at done & 0x3ff
	 */
	s->tx_done = readl(idm + (zx_ppu_sw_mcode ?
				      ZX_IDM_TX_DONE : ZX_IDM_ROM_TX_DONE)) &
			0xffff;
	s->tx_prod = s->tx_done & (ZX_IDM_TX_DEPTH - 1);
	s->tx_pending = 0;

	/* publish the CPU MAC to the NPPT filter */
	zx_nppt_set_cpu_mac(mac);

#if ZX_ETH_DEBUG
	printf("zx279133-eth: dbg idm init: ctrl=0x%08x tx_done=%u tx_prod=%u "
	       "tx_ring=0x%x rx_descs=0x%x ntbl=0x%x jtbl=0x%x rxpool=0x%x "
	       "txpool=0x%x jpool=0x%x\n",
	       readl(idm + 0x0000),
	       s->tx_done, s->tx_prod,
	       (unsigned)ZX_IDM_TX_RING,
	       (unsigned)ZX_IDM_RX_DESC,
	       (unsigned)ZX_IDM_NORMAL_TABLE,
	       (unsigned)ZX_IDM_JUMBO_TABLE,
	       (unsigned)ZX_IDM_RX_POOL,
	       (unsigned)ZX_IDM_TX_POOL,
	       (unsigned)ZX_IDM_JUMBO_POOL);
#endif
}

/*
 * idm_rx_update(): release the descriptors consumed from one queue
 * (0x0088 = count | queue << 12) after a write barrier so the engine
 * sees the consumed descriptors first.  The engine holds bit 31 of the
 * register while it is mid-release; wait for it to clear first.
 */
static void zx_idm_rx_release(int queue, u32 count)
{
	unsigned int i;

	wmb();
	for (i = 0; i < ZX_IDM_RX_RELEASE_TRIES; i++) {
		if (!(readl(ZX_IDM_BASE + ZX_IDM_RX_RELEASE) &
		      ZX_IDM_RX_RELEASE_BUSY))
			break;
		udelay(1);
	}
	writel(count | (u32)queue << 12, ZX_IDM_BASE + ZX_IDM_RX_RELEASE);
}

/*
 * Recycle completed TX descriptors through the 16-bit done counter of the
 * data TX queue.  The kernel-firmware path maps pool slot to ring index
 * 1:1; the factory (ROM) path rotates a smaller slot pool, but either way
 * a completion only frees a slot that will not be re-written until the
 * ring has gone around, so no per-slot bookkeeping is needed - only the
 * pending count is tracked.
 */
static void zx_idm_tx_reclaim(struct zx_idm_session *s)
{
	u16 done = readl(ZX_IDM_BASE + (zx_ppu_sw_mcode ?
					 ZX_IDM_TX_DONE :
					 ZX_IDM_ROM_TX_DONE)) & 0xffff;
	u16 completed = done - s->tx_done;

	if (completed > s->tx_pending)
		completed = s->tx_pending;
	s->tx_done = done;
	s->tx_pending -= completed;

#if ZX_ETH_DEBUG
	dbg_tx_done += completed;
#endif
}

/*
 * Return a consumed frame buffer to its pool table and ring the refill
 * doorbell (0x0100 = normal | jumbo<<16).  Called once the stack is done
 * with the frame.
 */
static void zx_idm_buffer_return(struct zx_idm_session *s, u32 buf,
				 bool jumbo)
{
	phys_addr_t table = jumbo ? ZX_IDM_JUMBO_TABLE : ZX_IDM_NORMAL_TABLE;
	u32 *slot;
	u32 idx;

	if (jumbo) {
		idx = s->jumbo_ret;
		if (idx >= ZX_IDM_TABLE_SLOTS)
			idx = 0;
		s->jumbo_ret = idx + 1;
	} else {
		idx = s->normal_ret;
		if (idx >= ZX_IDM_TABLE_SLOTS)
			idx = 0;
		s->normal_ret = idx + 1;
	}

	slot = (u32 *)(uintptr_t)(table + (phys_addr_t)idx * 4);
	*slot = cpu_to_be32(buf);
	flush_dcache_range((unsigned long)slot, (unsigned long)(slot + 1));

	writel(jumbo ? (1u << ZX_IDM_REFILL_JUMBO_SHIFT) : 1u,
	       ZX_IDM_BASE + ZX_IDM_REFILL);
}

/*
 * Poll the RX queues for one frame.  A zeroed descriptor address marks
 * an empty slot; the L2 frame starts 0x40 B after the buffer start the
 * engine stored in word0.  The consumed descriptor is released; the
 * delivered frame's buffer is held until free_pkt() so the stack can
 * still read it.
 */
int zx_idm_rx_frame(struct zx_idm_session *s, u8 **framep)
{
	int queue;
	int len = 0;
	int found = 0;

	if (!s->idm_ready)
		return -ENETDOWN;

	/* poll all queues, the vendor order: 23, 22, 21, ..., 1, 0 */
	for (queue = ZX_IDM_RX_QUEUES - 1; queue >= 0 && !found; queue--) {
		u32 count_reg, count, buf, word1, len16;
		struct zx_idm_desc *desc;
		u8 *fbuf;
		bool jumbo;

		count_reg = readl(ZX_IDM_BASE +
				  ZX_IDM_RX_COUNT_REG(queue));
		count = (queue & 1) ?
			(count_reg & ZX_IDM_RX_COUNT_HI) >> 16 :
			(count_reg & ZX_IDM_RX_COUNT_LO);
		if (!count)
			continue;

		desc = (struct zx_idm_desc *)
			zx_idm_rx_desc(queue, s->rx_head[queue]);
		invalidate_dcache_range((unsigned long)desc,
					(unsigned long)(void *)(desc + 1));
		buf = le32_to_cpu(desc->address);
		if (!buf)
			continue;	/* the engine has not filled it yet */

		rmb();
		word1 = le32_to_cpu(desc->length_flags);
		jumbo = !!(word1 & BIT(14));
		len16 = word1 & 0x3fff;

#if ZX_ETH_DEBUG
		dbg_rx_fill++;
		printf("zx279133-eth: dbg RX fill #%u q=%d word1=0x%08x len=%u buf=0x%08x\n",
		       dbg_rx_fill, queue, word1, len16, buf);
#endif

		/* advance the head and release the descriptor */
		s->rx_head[queue] = (s->rx_head[queue] + 1) &
			(ZX_IDM_RX_DEPTH - 1);
		zx_idm_rx_release(queue, 1);

		if (len16 < ETH_HLEN || len16 > ZX_IDM_RX_FRAME_MAX) {
			/* unusable frame: drop, buffer goes back now */
			zx_idm_buffer_return(s, buf, jumbo);
			continue;
		}

		len = len16;
		fbuf = (u8 *)(uintptr_t)(buf + ZX_IDM_RX_HEADROOM);
		invalidate_dcache_range((unsigned long)fbuf,
					(unsigned long)(fbuf + len));
		*framep = fbuf;
		/* the buffer is returned by zx_idm_frame_free() */
		s->rx_holding = true;
		s->rx_hold_buf = buf;
		s->rx_hold_jumbo = jumbo;
		found = 1;
#if ZX_ETH_DEBUG
		dbg_rx_deliver++;
		printf("zx279133-eth: dbg RX deliver #%u len=%d\n",
		       dbg_rx_deliver, len);
#endif
	}

	if (!found)
		udelay(ZX_IDM_RX_POLL_DELAY_US);

	return found ? len : 0;
}

static int zx_gephy_eth_recv(struct udevice *dev, int flags, uchar **packetp)
{
	struct zx_gephy_eth_priv *priv = dev_get_priv(dev);
	int ret = zx_idm_rx_frame(&priv->idm, packetp);

#if ZX_ETH_DEBUG
	/* periodic engine / port counters while the port is idle */
	if (ret == 0) {
		static u32 dbg_rx_poll;

		dbg_rx_poll++;
		if (dbg_rx_poll % 100000 == 0) {
			unsigned int f;
			u64 pk, by;

			zx_idm_tx_counters();
			zx_gephy_rx_stats(priv);
			printf("zx279133-eth: dbg fast-stats (mcode=%d):\n",
			       zx_ppu_sw_mcode);
			for (f = 0; f < 8; f++) {
				if (zx_ppu_fast_stat_read(2 * f, &pk) ||
				    zx_ppu_fast_stat_read(2 * f + 1, &by))
					break;
				printf("  flow %2u: pk=%llu by=%llu\n",
				       f, (unsigned long long)pk,
				       (unsigned long long)by);
			}
		}
	}
#endif

	return ret;
}

int zx_idm_tx_frame(struct zx_idm_session *s, const void *packet, int length)
{
	struct zx_idm_desc *desc;
	u8 *buf;
	u32 buf_phys;
	u32 ring, doorbell, word1_base, word2;

	if (!s->idm_ready)
		return -ENETDOWN;

	if (length > ZX_IDM_RX_FRAME_MAX)
		return -EINVAL;

	if (zx_ppu_sw_mcode) {
		/*
		 * the kernel-firmware egress path: a slot of the normal
		 * buffer pool on the queue-1 ring.  The engine is handed
		 * that pool through the 0x0104 pool table (for RX), and the
		 * buffer manager only recognises pool-registered buffers, so
		 * the TX frame must live in the same pool.  The
		 * kernel-firmware descriptor points directly at the first
		 * frame byte (its word-1 headroom byte is 0), so the frame
		 * is written ZX_IDM_TX_HEADROOM B past the slot start and
		 * the descriptor targets the frame.
		 */
		ring = ZX_IDM_TX_DATA_RING;
		doorbell = ZX_IDM_TX_DOORBELL;
		word1_base = ZX_IDM_TX_WORD1_BASE;
		word2 = ZX_IDM_TX_WORD2_FLAG |
			((s->tx_port & 0xff) << ZX_IDM_TX_WORD2_PORTSHIFT);
		buf_phys = ZX_IDM_RX_POOL + (phys_addr_t)s->tx_prod *
			   ZX_IDM_BUF_STRIDE;
		if (s->tx_pending >= ZX_IDM_TX_DEPTH - 1) {
			zx_idm_tx_reclaim(s);
			if (s->tx_pending >= ZX_IDM_TX_DEPTH - 1)
				return -EIO;
		}
	} else {
		/*
		 * the ROM-microcode (factory) egress path: one TX buffer
		 * slot per in-flight frame on the queue-0 ring, rotating
		 * across ZX_IDM_ROM_TX_SLOTS slots (the reference factory
		 * path rotates across its 1024-slot pool the same way).
		 * A slot is reused only ZX_IDM_ROM_TX_SLOTS frames later,
		 * far beyond the PPU pipeline depth, so it is never
		 * overwritten while the engine still reads it.  The
		 * factory descriptor points at the slot start; its word-1
		 * headroom byte (0x80, in ZX_IDM_ROM_TX_WORD1_BASE) tells
		 * the engine the frame starts ZX_IDM_TX_HEADROOM B past
		 * the address, so the frame is written there.
		 */
		ring = ZX_IDM_ROM_TX_RING;
		doorbell = ZX_IDM_ROM_TX_DOORBELL;
		word1_base = ZX_IDM_ROM_TX_WORD1_BASE;
		word2 = ((s->tx_port & 0x3f) | ZX_IDM_ROM_TX_WORD2_FLAG)
			<< 16;
		buf_phys = ZX_IDM_TX_POOL +
			((phys_addr_t)(s->tx_prod &
					 (ZX_IDM_ROM_TX_SLOTS - 1)) *
			 ZX_IDM_BUF_STRIDE);
		if (s->tx_pending >= ZX_IDM_ROM_TX_SLOTS - 1) {
			zx_idm_tx_reclaim(s);
			if (s->tx_pending >= ZX_IDM_ROM_TX_SLOTS - 1)
				return -EIO;
		}
	}

	buf = (u8 *)(uintptr_t)buf_phys;
	memcpy(buf + ZX_IDM_TX_HEADROOM, packet, length);
	/*
	 * The engine rejects frames below the 60-byte Ethernet minimum
	 * (desc error counter).  Pad inside the pool-slot copy - never
	 * write into the caller's packet: lwIP hands over buffers that
	 * are exactly the frame length (pbuf payload / exact-sized
	 * memalign), and a pad past the end would trash the heap.
	 */
	if (length < ETH_ZLEN) {
		memset(buf + ZX_IDM_TX_HEADROOM + length, 0, ETH_ZLEN - length);
		length = ETH_ZLEN;
	}

	/*
	 * egress port word: the kernel-firmware path uses the CPU-TX flag
	 * (bit 22) with the egress port in word2 bits 21:16 (byte 10) and
	 * leaves the remaining descriptor words at zero (the word at
	 * offset 16 carries the queue/port select, e.g. port << 26, only
	 * on the non-CPU TX paths); the factory path puts the 6-bit
	 * egress port and its flag in word2 bits 21:16 as well.
	 */
	desc = (struct zx_idm_desc *)(uintptr_t)(ring +
			(phys_addr_t)s->tx_prod * ZX_IDM_DESC_SIZE);
	memset(desc, 0, sizeof(*desc));
	/*
	 * Descriptor address: the factory (ROM-microcode) descriptor
	 * targets the pool-slot start and carries the 0x80 headroom in
	 * word 1, while the kernel-firmware descriptor targets the first
	 * frame byte directly (headroom byte 0).  Both layouts put the
	 * frame ZX_IDM_TX_HEADROOM B past the slot start, so the address
	 * differs by exactly that headroom between the two paths.
	 */
	desc->address = cpu_to_le32(zx_ppu_sw_mcode ?
				     buf_phys + ZX_IDM_TX_HEADROOM :
				     buf_phys);
	/*
	 * word-1 low 16: the doubled frame length, on both microcode
	 * paths.  The factory (ROM) descriptor also carries the egress
	 * port in word2 (byte 10) from the global egress-port register,
	 * so the low-16 length field is identical in both variants.
	 * The engine rejects descriptors whose length is below the
	 * 60-byte minimum (desc error counter).
	 */
	desc->length_flags = cpu_to_le32(word1_base | ((u32)length << 1));
	desc->metadata[0] = cpu_to_le32(word2);

	flush_dcache_range((unsigned long)(buf + ZX_IDM_TX_HEADROOM),
			   (unsigned long)(buf + ZX_IDM_TX_HEADROOM +
					    length));
	flush_dcache_range((unsigned long)desc, (unsigned long)(void *)
			   (desc + 1));

	dsb();
	writel(ZX_IDM_TX_DOORBELL_VAL, ZX_IDM_BASE + doorbell);

	s->tx_prod = (s->tx_prod + 1) & (ZX_IDM_TX_DEPTH - 1);
	s->tx_pending++;

#if ZX_ETH_DEBUG
	{
		u16 done = readl(ZX_IDM_BASE + (zx_ppu_sw_mcode ?
						ZX_IDM_TX_DONE :
						ZX_IDM_ROM_TX_DONE)) & 0xffff;
		const u8 *f = buf + ZX_IDM_TX_HEADROOM;

		dbg_tx_sent++;
		printf("zx279133-eth: dbg TX #%u len=%d mcode=%d prod=%u pend=%u done=%u outport=%u\n",
		       dbg_tx_sent, length, zx_ppu_sw_mcode,
		       s->tx_prod, s->tx_pending, done, s->tx_port);
		printf("zx279133-eth: dbg   w0=0x%08x w1=0x%08x w2=0x%08x poolbase(0x192801b8)=0x%08x\n",
		       le32_to_cpu(desc->address),
		       le32_to_cpu(desc->length_flags),
		       le32_to_cpu(desc->metadata[0]),
		       readl(ZX_IDM_BASE + 0x01b8));
		printf("zx279133-eth: dbg   frame[0..7]=%02x %02x %02x %02x %02x %02x %02x %02x\n",
		       f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7]);
	}
#endif

	return length;
}

static int zx_gephy_eth_send(struct udevice *dev, void *packet, int length)
{
	struct zx_gephy_eth_priv *priv = dev_get_priv(dev);
	int ret = zx_idm_tx_frame(&priv->idm, packet, length);

	/*
	 * eth ops convention: 0 = success, <0 = error - the frame
	 * length is not part of the contract (the uclass wrapper and
	 * the lwIP glue both treat any non-zero return as a send
	 * failure, which would leave the segment queued for endless
	 * retransmission).
	 */
	return ret < 0 ? ret : 0;
}

void zx_idm_frame_free(struct zx_idm_session *s)
{
	/*
	 * The delivered frame's buffer goes back to its pool table now
	 * that the caller is done with it.
	 */
	if (!s->idm_ready || !s->rx_holding)
		return;
	s->rx_holding = false;
	zx_idm_buffer_return(s, s->rx_hold_buf, s->rx_hold_jumbo);
}

static int zx_gephy_eth_free_pkt(struct udevice *dev, uchar *packet, int length)
{
	struct zx_gephy_eth_priv *priv = dev_get_priv(dev);

	zx_idm_frame_free(&priv->idm);

	return 0;
}

static int zx_gephy_eth_start(struct udevice *dev)
{
	struct zx_gephy_eth_priv *priv = dev_get_priv(dev);
	struct eth_pdata *pdata = dev_get_plat(dev);
	int ret;
	int mac;

	/*
	 * bring-up hook: override the egress NPPT logical port from the
	 * environment (zx_outport, decimal) to probe the port numbering
	 */
	{
		const char *ep = env_get("zx_outport");

		if (ep)
			priv->idm.tx_port = (u32)simple_strtol(ep, NULL, 10);
	}

	/*
	 * PPU firmware mode (env zx_mcode): 1 = load the kernel firmware
	 * image into the PPU cluster, 0 = run the SoC's ROM-resident
	 * microcode (the factory default).  Latched before the one-time
	 * global bring-up so the firmware-dependent steps are gated on it.
	 */
	{
		const char *m = env_get("zx_mcode");

		zx_ppu_sw_mcode = m && simple_strtol(m, NULL, 10) != 0;
	}

	if (!priv->nppt_ready) {
		/* the IDM CCI gate, before the PPU bring-up */
		zx_tm_cci_enable();

		ret = zx_nppt_global_init(pdata->enetaddr);
		if (ret) {
			printf("zx279133-eth: NPPT init failed: %d\n", ret);
			return ret;
		}

		/*
		 * One-shot traffic-manager (egress-side) global config,
		 * after the PPU firmware load (see the tm driver header:
		 * the firmware rewrites the RAM-based QMG / RED structures
		 * when it loads).
		 */
		zx_tm_init();

		/* route-engine release + VLAN table, after the global init */
		zx_tm_post();

		ret = zx_gephy_enable(priv);
		if (ret) {
			printf("zx279133-eth: GEPHY enable failed: %d\n", ret);
			return ret;
		}

		/*
		 * The reference brings up all four GE SMAC ports here,
		 * under the SIPC data-path value 2, and raises it to 3
		 * right after the per-port bring-up (the final SIPC step),
		 * before the PON serdes enable.
		 */
		for (mac = 0; mac < 4; mac++)
			zx_smac_init_port(mac);

		/* global tail steps + IDM data path (shared with the 2.5G) */
		zx_nppt_global_tail(pdata->enetaddr, &priv->idm);
#if ZX_ETH_DEBUG
		printf("zx279133-eth: dbg smac gates: A=0x%08x B=0x%08x "
		       "topcrm=0x%08x cfg0[%d]=0x%08x sreset=0x%08x\n",
		       readl(ZX_NPPT_BASE + ZX_NPPT_EGRESS_GATE_A),
		       readl(ZX_NPPT_BASE + ZX_NPPT_EGRESS_GATE_B),
		       readl(ZX_TOPCRM_CFG),
		       priv->mac_id,
		       readl(priv->smac_base + ZX_SMAC_CFG0),
		       readl(ZX_NPPT_BASE + ZX_NPPT_SOFT_RESET));
#endif
		priv->nppt_ready = true;
	}

	{
		u32 ready;
		bool ok = zx_nppt_wait_ready();

		ready = readl(ZX_NPPT_BASE + ZX_NPPT_READY);
		if (ZX_ETH_DEBUG)
			printf("zx279133-eth: dbg NPPT ready reg 0x19000080 = 0x%08x (mask 0x%04x)\n",
			       ready, ZX_NPPT_READY_MASK);
		if (!ok)
			printf("zx279133-eth: port %d: NPPT not ready yet\n",
			       priv->mac_id);
	}

	/*
	 * Apply the link state to the SMAC block, the way the reference
	 * does on every start: link up programs the CFG0 speed/duplex
	 * bits (with a full re-configuration when the full-duplex state
	 * flips) and restores the CFG0 port-enable bits; link down
	 * clears the port-enable bits and refreshes the port mask.
	 */
	ret = zx_gephy_get_link(priv);
	if (ret) {
		printf("zx279133-eth: port %d (gephy 0x%02x): no link (%d)\n",
		       priv->mac_id, priv->gephy_addr, ret);
		zx_smac_link_down(priv->mac_id);
	} else {
		printf("zx279133-eth: port %d (gephy 0x%02x): link up %dM %s\n",
		       priv->mac_id, priv->gephy_addr, priv->link_speed,
		       priv->link_duplex ? "FDX" : "HDX");
		zx_smac_link_cfg(priv->mac_id, priv->link_speed,
				 priv->link_duplex != 0);
		zx_smac_link_up(priv->mac_id);
	}

	return 0;
}

static void zx_gephy_eth_stop(struct udevice *dev)
{
	/* keep the NPPT running; only the port is unused between starts */
}

static int zx_gephy_eth_mcast(struct udevice *dev, const u8 *enetaddr, int join)
{
	return 0;
}

static int zx_gephy_eth_write_hwaddr(struct udevice *dev)
{
	return 0;
}

static const struct eth_ops zx_gephy_eth_ops = {
	.start		= zx_gephy_eth_start,
	.stop		= zx_gephy_eth_stop,
	.send		= zx_gephy_eth_send,
	.recv		= zx_gephy_eth_recv,
	.free_pkt	= zx_gephy_eth_free_pkt,
	.mcast		= zx_gephy_eth_mcast,
	.write_hwaddr	= zx_gephy_eth_write_hwaddr,
};

/* ------------------------------------------------------------------- */
/* probe / driver registration                                         */
/* ------------------------------------------------------------------- */

static int zx_gephy_eth_probe(struct udevice *dev)
{
	struct zx_gephy_eth_priv *priv = dev_get_priv(dev);
	int mac_id;
	int ret;

	priv->mac_id = dev_read_u32_default(dev, "zxic,mac-id", 0);
	mac_id = priv->mac_id;

	if (mac_id < 0 || mac_id > 3)
		return -EINVAL;

	/*
	 * No MAC seeding here: each port's address comes from the
	 * eth<N>addr environment variables (CFG_EXTRA_ENV_SETTINGS in
	 * include/configs/zx279133.h), which the eth uclass
	 * (eth_post_probe) resolves by device seq.  Seeding
	 * pdata->enetaddr in probe would conflict with that and trip the
	 * uclass's "MAC addresses don't match" warning.
	 */

	priv->smac_base = ZX_SMAC_BASE + (phys_addr_t)mac_id * ZX_SMAC_STRIDE;
	priv->gephy_addr = ZX_GEPHY_MDIO_ADDR0 + mac_id;
	/* egress NPPT logical port: SMACn is NPPT port n + 1 on this SoC */
	priv->idm.tx_port = dev_read_u32_default(dev, "zxic,tx-port",
						  ZX_IDM_TX_PORT_DEFAULT(mac_id));

	/* the GEPHYs live on MDIO0 */
	ret = uclass_get_device(UCLASS_MDIO, 0, &priv->mdio);
	if (ret)
		return ret;

	return 0;
}

static const struct udevice_id zx_gephy_eth_ids[] = {
	{ .compatible = "zxic,zx279133-gephy-eth" },
	{ }
};

U_BOOT_DRIVER(zx_gephy_eth) = {
	.name		= "zx279133_gephy_eth",
	.id		= UCLASS_ETH,
	.of_match	= zx_gephy_eth_ids,
	.probe		= zx_gephy_eth_probe,
	.ops		= &zx_gephy_eth_ops,
	.priv_auto = sizeof(struct zx_gephy_eth_priv),
	/* the eth uclass keeps the MAC address in struct eth_pdata */
	.plat_auto = sizeof(struct eth_pdata),
};
