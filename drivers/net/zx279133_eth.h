// SPDX-License-Identifier: GPL-2.0+
/*
 * Shared NPPT / IDM (descriptor + DMA engine) data-plane interface.
 *
 * The descriptor rings and the buffer pools live in one DRAM region that is
 * allocated dynamically from the malloc pool (its base is latched at init)
 * and are global: there is a single set of rings for the whole
 * SoC, and the egress port is selected per frame by the TX descriptor.  The
 * per-context state that tracks the producer / consumer positions of those
 * global rings is kept in struct zx_idm_session.  Both the built-in GEPHY
 * (1000BASE-X) driver and the 2.5G (XMAC0) driver run frames through the
 * same engine, so the data path is factored out here and shared.
 */

#ifndef __ZX279133_ETH_H
#define __ZX279133_ETH_H

#include <errno.h>
#include <linux/types.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <asm/global_data.h>

/* hardware RX queue slots (one set of rings for the whole SoC) */
#define ZX_IDM_RX_QUEUES	24

/* the IDM (descriptor + DMA engine) block */
#define ZX_IDM_BASE		0x19280000UL

struct zx_idm_session {
	bool	idm_ready;		/* rings initialised */
	u32	tx_port;		/* egress NPPT logical port */
	u16	rx_head[ZX_IDM_RX_QUEUES];	/* per-queue head */
	u32	normal_ret;	/* normal pool-table return slot */
	u32	jumbo_ret;	/* jumbo pool-table return slot */
	u16	tx_prod;
	u16	tx_done;		/* latched 16-bit done counter */
	u16	tx_pending;	/* descriptors sent, not reclaimed */
	bool	rx_holding;	/* a frame buffer is with the stack */
	u32	rx_hold_buf;	/* buffer start of the held frame */
	bool	rx_hold_jumbo;	/* held frame came from the jumbo pool */
};

/*
 * One-time global NPPT engine bring-up (TOPCRM chip config, SIPC data-path
 * enable, BMU ready-gate, the PPU / SE preparation, the factory or
 * software-loaded PPU microcode, the SPA / SMCT / SDET tables).  Must run
 * before zx_nppt_global_tail() and before any TX descriptor is published.
 * Returns 0 on success.
 */
int zx_nppt_global_init(const u8 *cpu_mac);

/*
 * The global tail steps, in the reference order: the final SIPC step, the
 * all-port egress enable, the global SMAC egress gates, the buffer
 * geometry / runt masks, the IDM ring + buffer initialisation, the PON
 * serdes enable and the PPU route-engine release.  s->tx_port must be set
 * by the caller first; on return s->idm_ready is set.  Returns 0 on
 * success.
 */
int zx_nppt_global_tail(const u8 *cpu_mac, struct zx_idm_session *s);

/* transmit one frame out the session's egress port (returns the length) */
int zx_idm_tx_frame(struct zx_idm_session *s, const void *buf, int len);

/*
 * poll the RX queues for one frame; returns the frame length (>0) with the
 * frame pointer in *frame, or 0 when nothing is pending (the caller may
 * poll again).  The buffer is held until zx_idm_frame_free().
 */
int zx_idm_rx_frame(struct zx_idm_session *s, u8 **frame);

/* return the buffer of the frame held by the most recent zx_idm_rx_frame() */
void zx_idm_frame_free(struct zx_idm_session *s);

/* PPU firmware mode: true = software-loaded kernel microcode, false = the
 * SoC's ROM-resident (factory) microcode.  Must be set before
 * zx_nppt_global_init().
 */
void zx_idm_set_sw_mcode(bool on);
bool zx_idm_sw_mcode(void);

/*
 * SPA (session / flow table) indirect access on the NPPT block.  A table
 * (memory id) plus an entry index is addressed through the command word;
 * the result comes back in the data word.  Returns 0 on success.
 */
int zx_spa_read(u32 table, u32 idx, u32 *val);
int zx_spa_write(u32 table, u32 idx, u32 val);

/*
 * SMMU0 (SE / PPU RAM bridge) transfers: a 28-bit block address plus four
 * data words, written or read as a whole.  Returns 0 on success.
 */
#define ZX_SMMU0_WORDS		4
#define ZX_SMMU0_CMD_WRITE	0x8c000000
#define ZX_SMMU0_CMD_READ	0x0c000000
int zx_smmu0_write(u32 addr_ind, const u32 *data, u32 cmd);
int zx_smmu0_read(u32 addr_ind, u32 *data, u32 cmd);

/*
 * Traffic-manager (egress-side) global configuration: the queue manager,
 * the per-queue buffer thresholds, the output schedulers, the output-port
 * FIFOs and the SOPC.  The PPU firmware rewrites a group of the RAM-based
 * structures (QMG / RED watermarks, the BMU enable, the SE hash base) when
 * it is loaded, so the order around the PPU / flow-table bring-up is:
 * cci -> (global init) -> tm_prepare -> route -> vlan.  The one-shot
 * zx_tm_init() / zx_tm_post() wrappers run after zx_nppt_global_init().
 */
void zx_tm_cci_enable(void);
void zx_tm_prepare(void);
void zx_tm_route_set(bool enabled);
void zx_tm_vlan_prepare(void);
void zx_tm_init(void);
void zx_tm_post(void);
void zx_tm_readback(void);
void zx_tm_rom_prepare(void);

#endif /* __ZX279133_ETH_H */
