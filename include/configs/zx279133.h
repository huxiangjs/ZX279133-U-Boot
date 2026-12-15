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
 *     SPL then loads BL31 (0x9ff70000) and U-Boot proper (0x89000000, a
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
 * CONFIG_SYS_MEM_TOP_HIDE (0x90000) reserves the top 576 KiB for BL31, so
 * proper relocates just below 0x9FF70000.  The bit-29 mirror at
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

/*
 * Default environment additions.  The MAC addresses have no Kconfig
 * hook of their own, so they ride in CFG_EXTRA_ENV_SETTINGS, which
 * env_default.h appends to the default environment last.
 *
 * Per-port MAC model: each port gets its own address, picked by the
 * eth device sequence (eth_env_get_enetaddr_by_index maps seq 0 ->
 * "ethaddr", seq N -> "eth<N>addr").  eth0 = port 4, eth1 = WAN
 * (port 1), eth2 = port 2, eth3 = port 3 — the same …:32/…:33/…:34/
 * …:35 split the original DTS carried.  These env vars are the
 * SINGLE source of the MACs: the DTS carries no local-mac-address
 * and the drivers do not seed pdata->enetaddr, so the standard eth
 * uclass (eth_post_probe) reads eth<N>addr from the environment for
 * each port.  Only one port is active at a time (the autoport
 * command picks the linked one and sets ethact).
 *
 * ipaddr/serverip live here for the same reason, one level deeper:
 * the production env (cfc6efd2) set them via CONFIG_USE_IPADDR /
 * CONFIG_USE_SERVERIP, but those Kconfig symbols live inside net/
 * Kconfig's "if NET_LEGACY" block — when the network stack moved to
 * lwIP (dca213f3, CONFIG_NET_LWIP) they became invisible and Kconfig
 * silently dropped the defconfig entries, so the env_default.h hooks
 * (#ifdef CONFIG_USE_IPADDR) stopped firing and the default env lost
 * ipaddr/serverip (the lwIP section of net/Kconfig has no equivalent
 * hooks).  CFG_EXTRA_ENV_SETTINGS has no Kconfig dependency, so the
 * values ride here — the httpd web updater and any manual net command
 * need ipaddr from the default env (the reset-key recovery boot runs
 * "autoport; httpd" with no chance to setenv first).
 */
/*
 * Boot-flow scripts ride in CFG_EXTRA_ENV_SETTINGS too (user-requested
 * split — the monolithic bootcmd one-liner was too long to read).
 * bootcmd (CONFIG_BOOTCOMMAND) is just:
 *     if run keystate; then run recoverycmd; else run normalcmd; fi
 * "run" propagates the sub-command's exit status (common/cli.c do_run)
 * and "gpio input" returns the reset-key pin value (pad p0-14,
 * active-low), so: key held (0 = success) -> recoverycmd (autoport +
 * httpd web recovery); idle (1) -> normalcmd (the kernel boot, whose
 * "|| autoport; httpd" tail is the boot-failure recovery).  These
 * three have no Kconfig hooks, so they ride here like the MACs.
 * (Note: the explanatory comment lives ABOVE the macro — a multi-line
 * comment between continued string literals truncates the #define.)
 */
#define CFG_EXTRA_ENV_SETTINGS		\
	"ethaddr=00:29:47:00:00:32\0"	\
	"eth1addr=00:29:47:00:00:33\0"	\
	"eth2addr=00:29:47:00:00:34\0"	\
	"eth3addr=00:29:47:00:00:35\0"	\
	"ipaddr=192.168.1.1\0"		\
	"serverip=192.168.1.2\0"	\
	"keystate=gpio input 0 0\0"			\
	"recoverycmd=echo \"reset key held: web recovery mode\"; autoport; httpd\0"	\
	"normalcmd=mtd read kernel 0x88000000; mtd read dtb 0x8A000000; booti 0x88000000 - 0x8A000000 || autoport; httpd\0"

#endif /* __CONFIG_ZX279133_H */
