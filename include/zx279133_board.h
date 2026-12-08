/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * ZX279133 board-family identification.
 *
 * The vendor firmware is a single image for the whole ZX279133 board
 * family: at boot it reads a board VID, matches it against the
 * board_info_id of the per-board device-tree nodes, and takes the
 * board-specific properties (external-PHY reset GPIO, PON mode, ...)
 * from the matched node.  See RE_findings.md section 15 for the
 * reverse-engineered vendor mechanism and the six family variants.
 *
 * VID provenance: the vendor reads a "ZXICVID" provisioning header from
 * the "others" partition (offset 0x580000, absolute NAND 0x4780000;
 * boot0 also side-reads it).  That area is erased on the board, so
 * the DTS carries a default-vid fallback instead (VID 5, from
 * the vendor boot log "vid is [5]" / "board_info_id ... is 0x5").
 */

#ifndef __ZX279133_BOARD_H
#define __ZX279133_BOARD_H

/*
 * Vendor global GPIO encoding: (bank << 4) | line, 16 lines per bank
 * (gpio-zx279133 layout: banks every 0x40 bytes from 0x10d10000).
 * Example: phy-reset = <0x28> -> bank 2, line 8.
 */
#define ZX_BOARD_GPIO_NONE	((u32)~0)

struct zx_board_info {
	u32 board_info_id;
	u32 sky_ponmode;
	u32 phy_reset;		/* global GPIO (bank<<4|line); NONE if absent */
	u32 outerphy_mdio_addr;	/* outerphy_desc_mode[1]; 0xFF if absent */
	bool has_outerphy;
	const char *name;	/* points into the FDT blob */
	bool found;		/* a matching variant node was found */
};

/*
 * Parse the "zxic,zx-board-family" node, match the VID (default-vid
 * property) against the variant children, and cache the result.  Safe
 * to call multiple times; lazy-initialises on first zx_board_info_get()
 * if never called explicitly.  Prints the selection.
 */
void zx_board_info_init(void);

/* Cached board info (lazy-initialises).  Never NULL. */
const struct zx_board_info *zx_board_info_get(void);

/* Decode a vendor global GPIO number into bank/line (16 lines/bank). */
bool zx_board_gpio_decode(u32 gpio, int *bank, int *line);

#endif /* __ZX279133_BOARD_H */