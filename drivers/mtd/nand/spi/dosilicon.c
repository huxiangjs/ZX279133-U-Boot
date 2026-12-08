// SPDX-License-Identifier: GPL-2.0
/*
 * Dosilicon (DS35Q) SPI NAND support.
 *
 * The chip is identified by the 1-byte device ID that follows the
 * manufacturer byte (0xe5) in the READ_ID response.  The READ_ID of
 * this chip needs a dummy byte (without it the first captured byte is
 * garbage and the manufacturer byte lands at id[1] — the layout the
 * vendor U-Boot table implies), which the generic framework expresses
 * as SPINAND_READID_METHOD_OPCODE_DUMMY.
 *
 * Not board-verified: no Dosilicon chip is present on the ZX279133
 * reference board; the entry carries the vendor table geometry.
 */

#ifndef __UBOOT__
#include <malloc.h>
#include <linux/device.h>
#include <linux/kernel.h>
#endif
#include <linux/bug.h>
#include <linux/mtd/spinand.h>

#define SPINAND_MFR_DOSILICON			0xe5

static SPINAND_OP_VARIANTS(read_cache_variants,
		SPINAND_PAGE_READ_FROM_CACHE_1S_1S_4S_OP(0, 1, NULL, 0, 0),
		SPINAND_PAGE_READ_FROM_CACHE_1S_1S_2S_OP(0, 1, NULL, 0, 0),
		SPINAND_PAGE_READ_FROM_CACHE_FAST_1S_1S_1S_OP(0, 1, NULL, 0, 0),
		SPINAND_PAGE_READ_FROM_CACHE_1S_1S_1S_OP(0, 1, NULL, 0, 0));

static SPINAND_OP_VARIANTS(write_cache_variants,
		SPINAND_PROG_LOAD_1S_1S_4S_OP(true, 0, NULL, 0),
		SPINAND_PROG_LOAD_1S_1S_1S_OP(true, 0, NULL, 0));

static SPINAND_OP_VARIANTS(update_cache_variants,
		SPINAND_PROG_LOAD_1S_1S_4S_OP(false, 0, NULL, 0),
		SPINAND_PROG_LOAD_1S_1S_1S_OP(false, 0, NULL, 0));

static int dosilicon_ooblayout_ecc(struct mtd_info *mtd, int section,
				   struct mtd_oob_region *region)
{
	if (section)
		return -ERANGE;

	region->offset = mtd->oobsize / 2;
	region->length = mtd->oobsize / 2;

	return 0;
}

static int dosilicon_ooblayout_free(struct mtd_info *mtd, int section,
				    struct mtd_oob_region *region)
{
	if (section)
		return -ERANGE;

	/* Reserve 2 bytes for the BBM. */
	region->offset = 2;
	region->length = (mtd->oobsize / 2) - 2;

	return 0;
}

static const struct mtd_ooblayout_ops dosilicon_ooblayout = {
	.ecc = dosilicon_ooblayout_ecc,
	.rfree = dosilicon_ooblayout_free,
};

static int dosilicon_ecc_get_status(struct spinand_device *spinand,
				    u8 status)
{
	/*
	 * On-die ECC: the chip performs the correction itself, only
	 * uncorrectable errors need to be reported.
	 */
	if ((status & STATUS_ECC_MASK) == STATUS_ECC_UNCOR_ERROR)
		return -EBADMSG;
	return 0;
}

static const struct spinand_info dosilicon_spinand_table[] = {
	SPINAND_INFO("DS35Q2GB",
		     SPINAND_ID(SPINAND_READID_METHOD_OPCODE_DUMMY, 0xf2),
		     NAND_MEMORG(1, 2048, 128, 64, 2048, 40, 1, 1, 1),
		     NAND_ECCREQ(8, 512),
		     SPINAND_INFO_OP_VARIANTS(&read_cache_variants,
					      &write_cache_variants,
					      &update_cache_variants),
		     0,
		     SPINAND_ECCINFO(&dosilicon_ooblayout,
				     dosilicon_ecc_get_status)),
};

static const struct spinand_manufacturer_ops dosilicon_spinand_manuf_ops = {
};

const struct spinand_manufacturer dosilicon_spinand_manufacturer = {
	.id = SPINAND_MFR_DOSILICON,
	.name = "Dosilicon",
	.chips = dosilicon_spinand_table,
	.nchips = ARRAY_SIZE(dosilicon_spinand_table),
	.ops = &dosilicon_spinand_manuf_ops,
};