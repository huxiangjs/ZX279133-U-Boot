/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * ZTE (Sanechips) ZX279133 (GPON board) configuration.
 *
 * Nearly everything is configured through Kconfig
 * (configs/zx279133_defconfig) and the embedded device tree
 * (arch/arm/dts/zx279133.dts).
 *
 * Boot contract (vendor first stage boot0, reused byte-for-byte):
 *   - boot0 loads the phase-2 image at 0x88000000 and jumps there.  With
 *     the BL31 chain that image is the SPL (CONFIG_SPL_TEXT_BASE); the
 *     SPL then loads BL31 (0x9ff00000) and U-Boot proper (0x89000000, a
 *     PIE build that links at TEXT_BASE 0), and BL31 enters proper at EL2.
 *   - DDR is 0x80000000 - 0xA0000000 (512 MiB physical; a bit-29 hardware
 *     mirror aliases it at 0xA0000000 - 0xC0000000), already initialized.
 *   - UART0 (PL011 variant @0x10d0d000) is already clocked (25 MHz)
 *     and printing before U-Boot proper starts.
 *   - The image must stay within 1536 KiB (0x180000).
 */
#ifndef __CONFIG_ZX279133_H
#define __CONFIG_ZX279133_H

/*
 * Note: CONFIG_SYS_LOAD_ADDR and CONFIG_SYS_MALLOC_LEN used to be
 * defined here; newer U-Boot made them Kconfig options, so they now
 * live in configs/zx279133_defconfig (same values as before).
 */

/*
 * Base address of the physical DDR3 (512 MiB, 0x80000000 - 0xA0000000),
 * set up by the vendor first stage.  board_f.c uses this for gd->ram_base
 * and computes the relocation destination from it: ram_top = base + size =
 * 0xA0000000 (the top of the real DDR window).  Under the BL31 chain
 * CONFIG_SYS_MEM_TOP_HIDE (0x100000) reserves the top 1 MiB for BL31, so
 * proper relocates just below 0x9FF00000.  The bit-29 mirror at
 * 0xA0000000 - 0xC0000000 is an alias of the real window, not extra RAM,
 * so it is deliberately NOT used.
 *
 * NOTE: current U-Boot (2026.x) board_f.c reads the CFG_ spelling
 * (setup_ram_base / board_get_usable_ram_top); the CONFIG_ alias is
 * kept for code that still uses the old name.  Without the CFG_ define
 * gd->ram_base stays 0 and the relocation destination is computed
 * outside DRAM.
 */
#define CONFIG_SYS_SDRAM_BASE		0x80000000
#define CFG_SYS_SDRAM_BASE		0x80000000

/*
 * Initial stack pointer fallback.  NOTE: this build uses
 * CONFIG_INIT_SP_RELATIVE=y, so crt0_64.S computes sp from
 * __bss_start + CONFIG_SYS_INIT_SP_BSS_OFFSET and this symbol is NOT
 * consumed; it is kept only as the value for a hypothetical
 * non-RELATIVE build.  (There is no lowlevel_init.S — the early
 * lowlevel_init() is a C function in arch/arm/mach-zx279133.)  Must be
 * in RAM available before relocation (within the running image's own
 * window).
 */
#define CONFIG_SYS_INIT_SP_ADDR		0x88200000

/* Legacy NAND core settings (used by drivers/mtd/nand/raw/nand.c). */
#define CONFIG_SYS_MAX_NAND_DEVICE	1
#define CONFIG_SYS_NAND_BASE		0x00000000
/*
 * The legacy NAND core still refers to the base through the old CFG_
 * spelling (CFG_SYS_NAND_BASE_LIST fallback in raw/nand.c); there is
 * no parallel-NAND base on this SoC, so the value is a dummy 0.
 */
#define CFG_SYS_NAND_BASE		0x00000000

#endif /* __CONFIG_ZX279133_H */
