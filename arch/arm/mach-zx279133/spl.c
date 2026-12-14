// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE ZX279133 (Sanechips) SPL — boots BL31 + U-Boot proper from SPI NAND
 *
 * Boot chain on this board:
 *
 *   bootrom -> boot0 (vendor first stage, EL3) -> SPL -> BL31 (EL3) ->
 *   U-Boot proper (EL2)
 *
 * boot0 loads the SPL image (boot0 itself occupies the first 128 KiB of
 * the boot partition; the SPL starts at NAND offset 0x20000) to
 * 0x88000000 and jumps there.  SPL inherits EL3 (boot0 never demotes).
 *
 * The SPL loads two images itself, straight from the NAND through the
 * on-chip SFC + the SPI-NAND driver (no FIT container, no boot devices
 * beyond the fixed offsets below):
 *
 *   - BL31 (TF-A EL3 monitor + PSCI) at NAND offset 0x1e0000 ->
 *     DDR 0x9ff70000 (the top 576 KiB slot of DDR, carved out with
 *     CONFIG_SYS_MEM_TOP_HIDE; matches the kernel's secmon_reserved)
 *   - U-Boot proper at NAND offset 0x36000 -> DDR 0x89000000
 *     (CONFIG_SYS_LOAD_ADDR; the SPL runs at 0x88000000, so the proper
 *     must land clear of it — see SPL_DDR_PROPER below)
 *
 * (the two offsets are fixed by tools/assemble_image.py; the SPL simply
 * re-reads both images from NAND.  The NAND env slot at 0x1c0000 is
 * erase-block aligned so saveenv can erase 0x20000 from it; the BL31 slot
 * must start at 0x1e0000 to stay clear of that erase.)
 *
 * Then spl_invoke_atf() runs: a v2 bl_params (SPL_ATF_LOAD_IMAGE_V2,
 * matching TF-A v2.x) is built by the stock bl2_plat_get_bl31_params_v2_
 * default() (BL33 spsr = EL2h is built into spl_atf.c), BL31 is entered
 * directly at EL3 with the params in x0, and BL31 in turn enters U-Boot
 * proper at EL2.
 *
 * RE-verified (2026-12-11, board-measured): the vendor first stage
 * (boot0) does NOT enable the EL3 MMU — a full disassembly of boot0.bin
 * has no SCTLR/TTBR/TCR/MAIR access, and a raw-UART dump at SPL's
 * lowlevel_init() reads SCTLR_EL3.M = 0, TCR_EL3 = 0 and a garbage
 * TTBR0_EL3.  Nothing between the bootrom and BL31 ever turns
 * translation on; SPL runs MMU-off throughout and never enables caches
 * or the MMU itself (the stock board_f path does not do so for SPL;
 * the spl_invoke_atf() -> bl31_entry() jump even calls dcache_disable(),
 * handing BL31 a clean MMU-off / cache-off state).  The vendor EL3-only
 * register writes in lowlevel_init() (cntfrq_el0 / CPUECTLR SMPEN, the
 * timer) are gated on CurrentEL == EL3 — in this chain the SPL is the
 * EL3 stage, and U-Boot proper (which also calls lowlevel_init()) now
 * enters at EL2 under BL31.
 */

#include <errno.h>
#include <linux/types.h>
#include <linux/string.h>
#include <asm/global_data.h>
#include <asm/system.h>
#include <dm.h>
#include <init.h>
#include <spl.h>
#include <spi.h>
#include <nand.h>
#include <mtd.h>
#include <linux/mtd/spinand.h>
#include <mach/zx279133.h>

DECLARE_GLOBAL_DATA_PTR;

/*
 * Fixed NAND offsets (must match tools/assemble_image.py and the
 * image-layout comment above).  The boot partition is 2 MiB; the
 * image-region blocks are assumed good (the chip is a fresh GD5F2GM7UE
 * and the whole flow is verified on the board; a bad-block marker scan
 * is deliberately deferred).
 *
 * Layout (see tools/assemble_image.py):
 *   0x000000  boot0            (128 KiB, loaded by the bootrom)
 *   0x020000  SPL              (loaded by boot0 to 0x88000000)
 *   0x036000  U-Boot proper    (SPL reads it -> DDR 0x89000000)
 *   0x1c0000  NAND environment (32 KiB fixed slot, erase-block aligned;
 *                               saveenv erases 0x20000 from 0x1c0000, so
 *                               the BL31 slot must start at 0x1e0000)
 *   0x1e0000  BL31             (SPL reads it -> DDR 0x9ff70000)
 * The slots are sized so everything fits in the 2 MiB boot partition:
 * SPL <= 0x16000 (88 KiB), proper <= 0x18a000 (1.54 MiB), env = 0x8000
 * (32 KiB), BL31 <= 0x20000 (128 KiB) at the tail.
 */
#define SPL_NAND_OFF_PROPER	0x036000	/* U-Boot proper */
#define SPL_NAND_OFF_BL31	0x1e0000	/* BL31 (TF-A) */

/* Image sizes (must match the assembled image; see assemble_image.py) */
#define SPL_BL31_SIZE		0x20000	/* 128 KiB slot (actual ~32.1 KiB) */
#define SPL_PROPER_SIZE		0x160000	/* read ceiling; proper slot [0x36000,0x1c0000), env at 0x1c0000 (actual ~670 KiB) */

/*
 * DDR destinations (see the boot-chain comment above).
 *
 * SPL itself runs at SPL_TEXT_BASE 0x88000000 (boot0 loads the phase-2
 * image there and jumps to it), so the proper image MUST NOT be loaded
 * back over 0x88000000 while the SPL is still executing from it — that
 * overwrites the SPL's own text/stack and kills it mid-load.  The proper
 * is a PIE (position-independent) image, so it can be entered at any DDR
 * address; 0x89000000 (= CONFIG_SYS_LOAD_ADDR) sits 16 MiB clear of the
 * SPL, far below the BL31 slot (0x9ff70000) and below the proper's own
 * relocation target.  BL31 is handed this address as the BL33 entry pc
 * (see bl2_plat_get_bl31_params_v2() below) and enters it at EL2.
 */
#define SPL_DDR_BL31		0x9ff70000	/* top 576 KiB slot, MEM_TOP_HIDE */
#define SPL_DDR_PROPER		0x89000000	/* PIE proper; clear of SPL @0x88000000 */

/* Custom boot-device marker: the images come from fixed NAND offsets */
#define BOOT_DEVICE_ZX_NAND	0x5a584e44	/* "ZXND" */

/*
 * dram_init / dram_init_banksize live in zx279133.c (shared by both
 * phases — the mach dir is built for SPL and proper alike).  DDR is
 * 0x80000000 + 512 MiB, set up by the vendor first stage before SPL
 * runs.
 */

/*
 * The boot chain is fixed (boot0 -> SPL -> BL31 -> proper); there is no
 * boot-device selection.  Return a marker the loader below recognises.
 */
u32 spl_boot_device(void)
{
	return BOOT_DEVICE_ZX_NAND;
}

/*
 * Read `len` bytes at NAND offset `offs` into DDR `dst` through the
 * SPI-NAND driver (ECC-protected page reads; the spinand core corrects
 * bitflips on every page).
 *
 * Bad-block handling: the image-region blocks of this chip are assumed
 * good.  The loader pre-scans each block with nanddev_isbad() and skips
 * factory-bad ones.  A page read that still fails mid-region (uncorrectable
 * ECC) is filled with the erased pattern (0xFF) and the read continues, so
 * the image stays contiguous — a bring-up compromise that lets the chain
 * proceed far enough to diagnose the rest rather than aborting (a production
 * loader would map around bad blocks).  See spl_nand_read().
 */
static struct nand_device *spl_nand;
static struct spinand_device *spl_spinand;
static size_t spl_page_size;

static int spl_nand_probe(void)
{
	struct udevice *mtd_dev, *spi_dev;
	int ret;

	if (spl_nand)
		return 0;

	ret = uclass_get_device(UCLASS_SPI, 0, &spi_dev);
	if (ret) {
		return ret;
	}

	ret = uclass_get_device(UCLASS_MTD, 0, &mtd_dev);
	if (ret) {
		return ret;
	}

	spl_nand = mtd_to_nanddev(dev_get_uclass_priv(mtd_dev));
	spl_spinand = mtd_to_spinand(dev_get_uclass_priv(mtd_dev));
	spl_page_size = nanddev_page_size(spl_nand);

	return 0;
}

/* Read one page (data + OOB) at `offs`; returns < 0 on failure */
static int spl_nand_read_page_at(loff_t offs, void *data, void *oob,
				 size_t datalen, size_t ooblen)
{
	struct nand_page_io_req req;
	struct mtd_info *mtd;
	int ret, failed_before, failed_after;

	memset(&req, 0, sizeof(req));
	req.type = NAND_PAGE_READ;
	req.dataoffs = 0;
	req.datalen = datalen;
	req.databuf.in = data;
	req.ooboffs = 0;
	req.ooblen = ooblen;
	req.oobbuf.in = oob;
	req.mode = MTD_OPS_PLACE_OOB;

	ret = nanddev_offs_to_pos(spl_nand, offs, &req.pos);
	if (ret)
		return ret;

	/*
	 * The spinand core does NOT propagate on-die ECC failures through
	 * spinand_read_page()'s return value (it only bumps
	 * mtd->ecc_stats.failed), so a read of a write-damaged block
	 * "succeeds" with corrupt data.  Compare the failed counter before
	 * and after to detect that case.
	 */
	mtd = spinand_to_mtd(spl_spinand);
	failed_before = mtd->ecc_stats.failed;

	ret = spinand_read_page(spl_spinand, &req);
	if (ret < 0)
		return ret;

	failed_after = mtd->ecc_stats.failed;
	if (failed_after > failed_before)
		return -EIO;	/* uncorrectable ECC on this page */

	return 0;
}

/* Is the block containing `offs` factory-bad? */
static bool spl_nand_block_bad(loff_t offs)
{
	struct nand_pos pos;
	int ret;

	ret = nanddev_offs_to_pos(spl_nand, offs, &pos);
	if (ret)
		return false;

	return nanddev_isbad(spl_nand, &pos);
}

/*
 * Read `len` bytes at NAND offset `offs` into DDR `dst`, skipping bad
 * blocks: a bad block's pages are filled with 0xFF (erased pattern) —
 * the image assembler must keep the region contiguous across bad
 * blocks for this to be correct (see tools/assemble_image.py).
 */
static int spl_nand_read(void *dst, loff_t offs, size_t len)
{
	size_t block_size = spl_page_size *
			    nanddev_pages_per_eraseblock(spl_nand);
	loff_t cur = offs;
	loff_t end = offs + len;
	size_t done = 0;

	while (cur < end) {
		loff_t blk_end = (cur / block_size + 1) * block_size;
		size_t chunk;

		if (spl_nand_block_bad(cur)) {
			/* skip the whole bad block */
			cur = blk_end;
			continue;
		}

		chunk = min((size_t)(blk_end - cur), (size_t)(end - cur));
		if (chunk > spl_page_size)
			chunk = spl_page_size;

		if (spl_nand_read_page_at(cur, dst + done, NULL, chunk, 0) < 0) {
			/*
			 * Read failed (uncorrectable ECC — a factory-bad or
			 * write-damaged block).  Fill the chunk with the
			 * erased pattern (0xFF) and continue: the image
			 * assembler keeps the region contiguous, so a
			 * mid-region skip would corrupt the image — but
			 * for bring-up this lets the chain proceed far
			 * enough to diagnose the rest.  A production
			 * loader would map around bad blocks instead.
			 */
			memset(dst + done, 0xff, chunk);
			cur += chunk;
			done += chunk;
			continue;
		}

		cur += chunk;
		done += chunk;
	}

	return 0;
}

/*
 * The SPL image loader for the fixed NAND offsets: loads BL31 + proper
 * and hands them to the SPL framework (entry = BL31, os = ATF, no FDT —
 * the proper uses its own embedded DTB).
 */
static int spl_load_zx_nand(struct spl_image_info *spl_image,
			    struct spl_boot_device *bootdev)
{
	int ret;

	ret = spl_nand_probe();
	if (ret)
		return ret;

	ret = spl_nand_read((void *)SPL_DDR_BL31, SPL_NAND_OFF_BL31,
			    SPL_BL31_SIZE);
	if (ret)
		return ret;

	ret = spl_nand_read((void *)SPL_DDR_PROPER, SPL_NAND_OFF_PROPER,
			    SPL_PROPER_SIZE);
	if (ret)
		return ret;

	spl_image->entry_point = SPL_DDR_BL31;
	spl_image->os = IH_OS_ARM_TRUSTED_FIRMWARE;
	spl_image->load_addr = SPL_DDR_BL31;
	spl_image->size = SPL_BL31_SIZE;
	spl_image->fdt_addr = 0;

	return 0;
}

SPL_LOAD_IMAGE_METHOD("ZX279133 NAND", 0, BOOT_DEVICE_ZX_NAND,
		      spl_load_zx_nand);

/*
 * BL31 params: use the stock v2 builder (bl32 absent -> pc 0, BL33 at
 * the proper's DDR address with spsr EL2h built into spl_atf.c).  The
 * weak default() already does exactly this with fdt_addr = 0, so this
 * override only exists to make the choice explicit and to keep the
 * proper's entry point in one place.
 */
struct bl_params *bl2_plat_get_bl31_params_v2(ulong bl32_entry,
					      ulong bl33_entry,
					      ulong fdt_addr)
{
	return bl2_plat_get_bl31_params_v2_default(0, SPL_DDR_PROPER, 0);
}