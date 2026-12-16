// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE (Sanechips) ZX279133 SoC - machine support.
 *
 * The vendor first stage (bootrom -> 0x87FE0800 in SRAM) has already set
 * up the PLL, CRPM and DDR3 (512 MiB, physical base 0x80000000) before it
 * jumps to U-Boot proper at 0x88000000 (the load address).  U-Boot
 * therefore only needs a minimal
 * machine layer:
 *
 *  - mem_map:        ARMv8 MMU page-table map (DDR + peripheral window)
 *  - dram_init:      DDR is already initialized (return 0)
 *  - print_cpuinfo:  CPU banner
 */

#include <errno.h>
#include <linux/types.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <asm/global_data.h>
#include <dm.h>
#include <init.h>
#include <cpu_func.h>
#include <asm/global_data.h>
#include <asm/system.h>
#include <linux/delay.h>
#include <asm/armv8/mmu.h>
#include <mach/zx279133.h>
#include <zx279133_board.h>
#include <env.h>
#include <fdt_support.h>
#include <vsprintf.h>

/*
 * save_boot_params: executed as the very first instructions after
 * "b reset" in start.S.  There is no device tree to save on this board
 * (the vendor first stage provides none), so skip straight back.  NOTE:
 * x30 is NOT set by the "b" call, so we must branch back to
 * save_boot_params_ret, not "ret".
 */
void save_boot_params(void)
{
	asm volatile ("b save_boot_params_ret");
}

int lowlevel_init(void)
{
	uint32_t reg;
	unsigned int el = current_el();

	/*
	 * The EL3 translation mechanism is OFF here and stays off — there
	 * is nothing to undo.  Board-measured (2026-12-11, raw-UART dump
	 * in the SPL path): at lowlevel_init SCTLR_EL3.M = 0, TCR_EL3 = 0
	 * and TTBR0_EL3 is garbage, i.e. the bootrom never built an EL3
	 * translation regime at all.  This matches the static RE: boot0.bin
	 * and start.S contain no SCTLR/TTBR/TCR/MAIR access, so nothing
	 * between the bootrom and here ever turns translation on (and with
	 * the cache off there are no dirty lines to flush).  An earlier
	 * revision carried a defensive "clear the inherited EL3 MMU" branch
	 * here; the measurement proved it dead and it was removed.
	 *
	 * U-Boot proper reaches this at EL2 under the BL31 chain and
	 * enables its own MMU via dcache_enable()/mmu_setup() (mem_map).
	 */

	/*
	 * DRAM / caches are already set up by the earlier stage.
	 *
	 * The ARM generic timer is not enabled by the bootrom or the
	 * earlier stage: cntfrq_el0 reads 0 and the counters do not
	 * advance.  Enable it with the same two-step sequence the vendor
	 * entry uses (which also did scr_el3 |= 0xf and cptr_el3 = 0):
	 *
	 *   1. SoC register 0x700000: OR bit 0, dmb sy around it
	 *   2. in EL3: cntfrq_el0 = 25 MHz
	 *
	 * The s3_1_c15_c2_1 (CPUECTLR_EL1) SMPEN bit is set as well -
	 * the vendor does the same in its entry.
	 *
	 * cntfrq_el0 / CPUECTLR are EL3-only writes (UNDEF at EL2/EL1):
	 * gated on CurrentEL == EL3.  In the BL31 chain BL31 does this
	 * itself at EL3 (see plat/zte/zx279133 in TF-A); proper at EL2
	 * finds the timer already enabled and the frequency already set.
	 * The 0x700000 write is a plain SoC MMIO register and is fine at
	 * any EL (idempotent — it is already set by the earlier stage).
	 */
	reg = readl(ZX279133_TIMER_CTRL_BASE);

	asm volatile(
		"dmb	sy\n"
		: : : "memory");

	writel(reg | ZX279133_TIMER_CTRL_ENABLE, ZX279133_TIMER_CTRL_BASE);

	if (el == 3) {
		asm volatile(
			"dmb	sy\n"
			"mov	w0, #0x7840\n"
			"movk	w0, #0x017d, lsl #16\n"
			"msr	cntfrq_el0, x0\n"
			"mrs	x1, s3_1_c15_c2_1\n"
			"orr	x1, x1, #0x40\n"
			"msr	s3_1_c15_c2_1, x1\n"
			"isb\n"
			: : : "x0", "w0", "x1", "memory");
	}

	return 0;
}

/*
 * ARMv8 MMU memory map.
 *
 * DDR3 512 MiB, physical base 0x80000000 (Normal, inner-shareable:
 * 2x Cortex-A53).  U-Boot loads at 0x88000000 and relocates to the top
 * of this window (~0x9FF38000); the bit-29 mirror at 0xA0000000+ is not
 * mapped (not needed).
 * Peripheral windows (all Device, non-shareable, no execute):
 *   0x700000         timer control register (single page)
 *   0x10d00000-0x10e80000  LSP0 / UART0 / SFC / TOPCRM / reboot register /
 *                          pinctrl / PVT sensor
 *   0x14f00000-0x14f20000  LSP1 clock/reset, MDIO0/1, PWM, EFUSE
 *   0x15600000-0x15601000  GEPHY (built-in PHY) power/reset control block
 *   0x15900000-0x15901000  XMAC0 (2.5G WAN) port-0 control bank
 *   0x16000000-0x16200000  PON serdes (GPON) + UNI serdes (LAN)
 *   0x17000000-0x17001000  system control (PON-route release @0x17000080)
 *   0x18000000-0x19000000  PPU (packet processing unit) / PPS block:
 *                          the NPPT engine's internal microcode processor
 *   0x19000000-0x1a000000  NPPT ethernet: SMAC/XMAC blocks, SOPC, IDM
 *   0x1a000000-0x1a800000  XPCS0 (2.5G port PCS / SGMII window)
 */
#define ZX279133_DEV_ATTRS \
	(PTE_BLOCK_MEMTYPE(MT_DEVICE_NGNRNE) | \
	 PTE_BLOCK_NON_SHARE | PTE_BLOCK_PXN | PTE_BLOCK_UXN)

static struct mm_region zx279133_mem_map[] = {
	{
		.virt = ZX279133_TIMER_CTRL_BASE,
		.phys = ZX279133_TIMER_CTRL_BASE,
		.size = 0x00001000UL,
		.attrs = ZX279133_DEV_ATTRS,
	}, {
		.virt = ZX279133_DRAM_BASE,
		.phys = ZX279133_DRAM_BASE,
		.size = ZX279133_DRAM_SIZE,
		.attrs = PTE_BLOCK_MEMTYPE(MT_NORMAL) | PTE_BLOCK_INNER_SHARE,
	}, {
		.virt = 0x10d00000UL,
		.phys = 0x10d00000UL,
		.size = 0x00180000UL,
		.attrs = ZX279133_DEV_ATTRS,
	}, {
		.virt = 0x14f00000UL,
		.phys = 0x14f00000UL,
		.size = 0x00020000UL,
		.attrs = ZX279133_DEV_ATTRS,
	}, {
		.virt = 0x15600000UL,
		.phys = 0x15600000UL,
		.size = 0x00001000UL,
		.attrs = ZX279133_DEV_ATTRS,
	}, {
		/* XMAC0 (WAN) port-0 control bank */
		.virt = 0x15900000UL,
		.phys = 0x15900000UL,
		.size = 0x00001000UL,
		.attrs = ZX279133_DEV_ATTRS,
	}, {
		.virt = 0x16000000UL,
		.phys = 0x16000000UL,
		.size = 0x00200000UL,
		.attrs = ZX279133_DEV_ATTRS,
	}, {
		/* system control (PON-route release register at 0x17000080) */
		.virt = 0x17000000UL,
		.phys = 0x17000000UL,
		.size = 0x00001000UL,
		.attrs = ZX279133_DEV_ATTRS,
	}, {
		.virt = 0x18000000UL,
		.phys = 0x18000000UL,
		.size = 0x01000000UL,
		.attrs = ZX279133_DEV_ATTRS,
	}, {
		.virt = 0x19000000UL,
		.phys = 0x19000000UL,
		.size = 0x01000000UL,
		.attrs = ZX279133_DEV_ATTRS,
	}, {
		.virt = 0x1a000000UL,
		.phys = 0x1a000000UL,
		.size = 0x00800000UL,
		.attrs = ZX279133_DEV_ATTRS,
	}, {
		/* List terminator */
		0,
	}
};

struct mm_region *mem_map = zx279133_mem_map;

int arch_cpu_init(void)
{
	/*
	 * DRAM is already accessible (initialized by the first stage).
	 * Caches / MMU are enabled later by enable_caches() in
	 * board_init_r() using mem_map above.
	 */
	return 0;
}

int dram_init(void)
{
	DECLARE_GLOBAL_DATA_PTR;

	/*
	 * DDR3 (512 MiB, physical base 0x80000000) was initialized by the
	 * vendor first stage.  Report the size so that board_f.c can compute
	 * the relocation destination (top of the real DDR window, 0xA0000000);
	 * show_dram_config() in board_f.c prints the size (after the "DRAM:  "
	 * prefix from announce_dram_init()), so do not print it here.
	 */
	gd->ram_size = ZX279133_DRAM_SIZE;

	return 0;
}

int dram_init_banksize(void)
{
	DECLARE_GLOBAL_DATA_PTR;

	/*
	 * U-Boot >= 2026.x keeps the DRAM banks in gd->dram[] (the old
	 * gd->bd->bi_dram[] was removed together with include/common.h
	 * and the bd_info DRAM fields).
	 */
	gd->dram[0].start = ZX279133_DRAM_BASE;
	gd->dram[0].size = ZX279133_DRAM_SIZE;

	return 0;
}

/* Timer driver: reports the selected tick source and rate as the
 * "Timer:" banner line (needs the serial console to be up - it is). */
extern void timer_print_status(void);

int print_cpuinfo(void)
{
	printf("CPU:   ZTE ZX279133 (2x Cortex-A53 @ 1000 MHz)\n");
	timer_print_status();
	return 0;
}

/*
 * SoC reset via the reboot control register.
 *
 * The board device tree defines reboot@10e10204 (reg = 0x10e10204,
 * bit = 0).  Read-modify-write bit 0 of the reboot register (with a
 * dmb sy after the write) to reset the SoC.  If the SoC does not
 * reset, halt.
 */
void reset_cpu(void)
{
	uint32_t v = readl(ZX279133_REBOOT_REG);

	writel(v | ZX279133_REBOOT_TRIGGER, ZX279133_REBOOT_REG);
	asm volatile("dmb sy" ::: "memory");

	while (1)
		wfi();
}

/*
 * Probe every device of a uclass.  DM probes lazily (on first use), so
 * a driver with no consumer would stay bound-but-unprobed and its
 * probe-time setup would never run.  uclass_first_device() /
 * uclass_next_device() probe each device as they walk the uclass.
 */
static void zx_probe_uclass(enum uclass_id id)
{
	struct udevice *dev;

	uclass_first_device(id, &dev);
	while (dev)
		uclass_next_device(&dev);
}

/*
 * Board-family identification (vendor board_info mechanism): match the
 * board VID against the board_info_id of the "zxic,zx-board-family"
 * device-tree children and cache the matched variant's properties
 * (external-PHY reset GPIO, PON mode, ...).  Runs before any net
 * command, so the eth drivers see a cached board context.
 *
 * After the board context is cached, probe the passive board drivers
 * that have no U-Boot consumer: the four LSP1 watchdogs (stop the
 * watchdog — idempotent, the first stage already did) and the board
 * LEDs (drive each LED to its default-state; the LED driver matches
 * the board VID against its container).  Without this trigger they
 * would bind but never probe.
 *
 * The GEPHY auto-port selection is deliberately NOT here: its ~2-3 s
 * link-negotiation poll would delay the kernel boot.  It is an
 * on-demand 'autoport' command (drivers/net/zx279133_eth.c) -- run
 * it once after a cable change, before using the network.
 */
int board_late_init(void)
{
	zx_board_info_init();
	zx_probe_uclass(UCLASS_WDT);
	zx_probe_uclass(UCLASS_LED);
	return 0;
}

/*
 * Amend the kernel command line (fdt /chosen/bootargs) for every bootm/booti.
 *
 * The production boot config lives in U-Boot's environment; the kernel is
 * meant to consume the MTD partition table and the base MAC from there (single
 * source of truth) rather than from its own DTS / built-in defaults:
 *
 *  - mtdparts: appended from the "mtdparts" env var.  Its value already carries
 *    the "mtdparts=" parameter name (defconfig CONFIG_MTDPARTS_DEFAULT includes
 *    the prefix and env_default.h prepends another), so appending it verbatim
 *    yields a well-formed "mtdparts=<spec>" parameter for the kernel's
 *    cmdlinepart parser (CONFIG_MTD_CMDLINE_PARTS).  The mtd-id is "spi-nand0"
 *    on both sides — the kernel names its SPI-NAND MTD "spi-nand0" too (board-
 *    verified /proc/mtd), so the cmdlinepart mtd-id matches.
 *  - ethaddr: the base MAC only (eth1/2/3addr are deliberately not passed).
 *
 * Done via the board_fdt_chosen_bootargs hook (fdt_chosen -> /chosen/bootargs)
 * so it applies to every bootm/booti without mutating the environment.
 */
const char *board_fdt_chosen_bootargs(const struct fdt_property *fdt_ba)
{
	static char buf[512];
	const char *base = env_get("bootargs");
	const char *mtdparts = env_get("mtdparts");
	const char *ethaddr = env_get("ethaddr");
	int len = 0;

	if (base)
		len += scnprintf(buf + len, sizeof(buf) - len, "%s", base);
	if (mtdparts)
		len += scnprintf(buf + len, sizeof(buf) - len, " %s", mtdparts);
	if (ethaddr)
		len += scnprintf(buf + len, sizeof(buf) - len, " ethaddr=%s",
				 ethaddr);

	return buf;
}
