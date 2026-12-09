/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * ZTE (Sanechips) ZX279133 SoC register definitions.
 *
 * 2x Cortex-A53.  Physical DDR is 512 MiB at 0x80000000 (0x80000000 -
 * 0xA0000000); a bit-29 hardware mirror aliases it at 0xA0000000 -
 * 0xC0000000.  U-Boot proper is loaded at 0x88000000 by the vendor first
 * stage (the load address, 128 MiB into DDR), which also leaves the UART
 * and SFC clocks running.
 */
#ifndef __ZX279133_H
#define __ZX279133_H

#include <asm/io.h>
#include <linux/bitops.h>

/* ------------------------------------------------------------------ */
/* Base addresses                                                     */
/* ------------------------------------------------------------------ */
#define ZX279133_UART0_BASE		0x10d0d000
#define ZX279133_SFC_BASE		0x10d0f000
#define ZX279133_LSP0_BASE		0x10d00000
#define ZX279133_TOPCRM_BASE		0x10e10000

/* ------------------------------------------------------------------ */
/* Timer control register (0x700000)                                   */
/* ------------------------------------------------------------------ */
/*
 * SoC timer control register.  The vendor "timer init" routine sets
 * bit 0 (with a dmb sy on each side of the access) before it programs
 * cntfrq_el0; on this SoC the ARM generic counters do not advance
 * until this bit is set.
 */
#define ZX279133_TIMER_CTRL_BASE	0x700000
#define ZX279133_TIMER_CTRL_ENABLE	BIT(0)

/*
 * Physical DDR base: 0x80000000 - 0xA0000000 (512 MiB).  A hardware mirror
 * selected by address bit 29 (0x20000000) aliases this window at
 * 0xA0000000 - 0xC0000000 - it is NOT extra RAM (board-proven 2026-12-10,
 * RE_findings §4.1).  mem_map and gd->dram[] describe the real window.
 */
#define ZX279133_DRAM_BASE		0x80000000
#define ZX279133_DRAM_SIZE		0x20000000	/* 512 MiB */
/*
 * Load address the vendor first stage jumps to (TEXT_BASE).  Fixed by the
 * first stage; it is 128 MiB into DDR, distinct from the physical base
 * above.  U-Boot relocates to the top of the real DDR window (below
 * 0xA0000000), matching the vendor's own relocation.
 */
#define ZX279133_TEXT_BASE		0x88000000

/* ------------------------------------------------------------------ */
/* TOPCRM (0x10e10000) - top-level clock gate control                 */
/* ------------------------------------------------------------------ */
#define TOPCRM_SPIFC_GATE_CTRL		0x38
#define TOPCRM_SPIFC_GATE_BIT		16	/* SFC WCLK source (100 MHz) gate */

/* ------------------------------------------------------------------ */
/* LSP0 (0x10d00000) - local system peripheral clock / reset / CS     */
/* ------------------------------------------------------------------ */
/*
 * SPIFC clock-control register (offset 0x2c):
 *   bit0      PCLK clock enable
 *   bit1      WCLK clock enable
 *   bits[11:6] WCLK divider (0 = divide-by-1 on the 100 MHz parent)
 *   bit4      reset release: 1 = out of reset, 0 = in reset
 *   bit29     chip-select routing: 0 selects CS0
 *
 * The bootrom leaves this register at 0x1b: PCLK and WCLK enabled,
 * divider 0, reset released, CS0 selected.  The SFC driver toggles the
 * reset bit at probe time to clear any stale engine state.
 */
#define LSP0_SPIFC_CLK_CTRL		0x2c
#define LSP0_SPIFC_RESET		BIT(4)
#define LSP0_SPIFC_WCLK_DIV_SHIFT	6
#define LSP0_SPIFC_WCLK_DIV_MASK	0x3f
#define LSP0_SPIFC_CS			BIT(29)

/* ------------------------------------------------------------------ */
/* SFC - serial flash controller (0x10d0f000)                         */
/* A 64-byte (16 x 32-bit word) FIFO, PIO streamed while the command */
/* is active.                                                         */
/* ------------------------------------------------------------------ */
#define SFC_CTRL			0x04
#define SFC_TRIGGER			0x08
#define SFC_CFG				0x0c
#define SFC_MODE			0x10
#define SFC_FORMAT			0x14
#define SFC_LENGTH			0x18
#define SFC_ADDRESS			0x1c
#define SFC_COMMAND			0x20
#define SFC_IRQ_ENABLE		0x28
#define SFC_STATUS			0x2c
#define SFC_IRQ_STATUS		0x30
#define SFC_FIFO_STATUS		0x34
#define SFC_FIFO			0x38

#define SFC_CTRL_START		BIT(0)

/*
 * TRIGGER (0x08): written 1 to arm the engine just before each start
 * and 0 after completion.
 */
#define SFC_TRIGGER_ON		1
#define SFC_TRIGGER_OFF		0

/* CFG (0x0c): programmed with this constant before every transfer. */
#define SFC_CFG_DEFAULT		0x0001c440

/* MODE (0x10). */
#define SFC_MODE_DATA_OUT		BIT(0)
#define SFC_MODE_DATA_IN		BIT(1)
#define SFC_MODE_DUMMY		BIT(2)
#define SFC_MODE_ADDRESS		BIT(4)

/*
 * FORMAT (0x14):
 *   bits[9:5]   address length - 1
 *   bit4        address buswidth > 1
 *   bits[15:12] dummy full 16-bit groups: dummy.nbytes / dummy.buswidth
 *   bits[11:8]  dummy remaining bits: ((nbytes % width) * 8) / width
 *   bit2        data buswidth == 2
 *   bits0,2     data buswidth == 4
 *   0           data buswidth == 1
 */
#define SFC_FORMAT_ADDR_SHIFT		5
#define SFC_FORMAT_ADDR_BUSWIDTH	BIT(4)
#define SFC_FORMAT_DUMMY_WHOLE_SHIFT	12
#define SFC_FORMAT_DUMMY_REM_SHIFT	8
#define SFC_FORMAT_DATA_DUAL	4
#define SFC_FORMAT_DATA_QUAD	5

/*
 * STATUS (0x2c): bit0 = done, bits 0x36 = error conditions.  A
 * transfer completes when STATUS & 0x37; it has failed when
 * STATUS & 0x36.
 */
#define SFC_STATUS_DONE		BIT(0)
#define SFC_STATUS_ERROR_MASK	0x36
#define SFC_STATUS_DONE_OR_ERR	0x37

/* IRQs enabled before every transfer (done + errors). */
#define SFC_IRQ_ALL		0x37
/* IRQ_STATUS (0x30): writing 0xff clears all pending flags. */
#define SFC_IRQ_CLEAR_ALL	0xff

#define SFC_FIFO_RX_COUNT		GENMASK(12, 8)
#define SFC_FIFO_TX_SPACE		GENMASK(20, 16)

/* ------------------------------------------------------------------ */
/* Reboot control register (0x10e10204) - SoC reset path              */
/* ------------------------------------------------------------------ */
/*
 * Board device tree node reboot@10e10204 (reg = 0x10e10204, bit = 0).
 * The reset driver read-modify-writes bit 0 of the reboot register
 * (dmb sy around each access) to reset the SoC.
 */
#define ZX279133_REBOOT_REG		0x10e10204
#define ZX279133_REBOOT_TRIGGER	BIT(0)

#endif
