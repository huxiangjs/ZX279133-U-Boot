/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * ZX279133 BOOT0 hook - executed as the very first instructions of the
 * phase-2 image (start.S _start), before the stack is set up.  Under the
 * BL31 chain boot0 loads the SPL at 0x88000000, so the hook runs there
 * first; it runs again at U-Boot proper's entry (proper is entered via
 * BL31 and also starts at _start), where it is redundant but benign.
 *
 * The vendor first stage (bootrom -> 0x87FE0800 in SRAM) hands off with
 * IRQs left enabled (pending sources) and the four LSP1
 * watchdogs still armed (10 s timeout).  This hook does the two things
 * the firmware needs before it can manage that itself:
 *
 *  1. Mask IRQ+FIQ at the current exception level.
 *
 *  2. Stop all four LSP1 watchdogs (write KEY to the LOCK register at
 *     base+0x1c, the standard LSP1 watchdog stop).  Without this the SoC
 *     resets ~10 s after power-on, before U-Boot's own watchdog init can
 *     run.
 *
 * Notes:
 *  - No adrp (binutils 2.27 crashes on that fixup); absolute
 *    addresses are built with mov/movk.
 *  - The hook MUST end with "b reset" because it replaces the
 *    "b reset" of _start.
 */

	/* 1. Mask IRQ + FIQ at the current exception level */
	msr	daifset, #0x3

	/*
	 * 2. Stop all four LSP1 WDTs @ 0x14f09000, 0x14f0a000,
	 *    0x14f0b000, 0x14f0c000: write KEY to LOCK = base+0x1c.
	 *
	 *    NOTE: writing to FEED (base+0x18) hangs the bus on this
	 *    SoC, so the watchdogs are stopped, not fed.
	 */
	mov	w2, #0x0
	movk	w2, #0x1234, lsl #16	/* w2 = KEY */
	mov	x0, #0x901c
	movk	x0, #0x14f0, lsl #16	/* x0 = first WDT LOCK */
	mov	x1, #0xd01c
	movk	x1, #0x14f0, lsl #16	/* x1 = one past the last LOCK */
1:
	str	w2, [x0]		/* stop */
	add	x0, x0, #0x1000
	cmp	x0, x1
	b.ne	1b

	/* Return to the normal start code */
	b	reset
