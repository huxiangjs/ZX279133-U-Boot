// SPDX-License-Identifier: GPL-2.0+
/*
 * ZX279133 board-family identification (vendor board_info mechanism).
 *
 * Mirrors the vendor U-Boot: read the board VID, match it against the
 * board_info_id of the per-board device-tree nodes ("zxic,zx-board-family"
 * children), and cache the board-specific properties of the matched node.
 * See include/zx279133_board.h and RE_findings.md section 15.
 */

#include <errno.h>
#include <linux/types.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <asm/global_data.h>
#include <init.h>
#include <fdtdec.h>
#include <asm/global_data.h>
#include <zx279133_board.h>

static struct zx_board_info zx_board;
static bool zx_board_inited;

/*
 * Default fallback: board_info_id 5 ("TDY0A V1.0"), external RTL8226
 * PHY on MDIO1 address 5, reset GPIO 0x28 (bank 2, line 8), XG-PON
 * (sky_ponmode 0x40).  Used when the DTS carries no board-family node
 * or the VID matches no variant, so drivers can keep working with their
 * own compiled-in defaults.
 */
#define ZX_BOARD_FALLBACK_ID		5

static void zx_board_info_fill(int node)
{
	struct zx_board_info *b = &zx_board;
	u32 outerphy_mode[3];
	const fdt32_t *nameprop;
	int namelen;

	DECLARE_GLOBAL_DATA_PTR;

	b->board_info_id = fdtdec_get_int(gd->fdt_blob, node,
					  "board_info_id", ZX_BOARD_FALLBACK_ID);
	b->sky_ponmode = fdtdec_get_int(gd->fdt_blob, node,
					"sky_ponmode", 0);
	b->phy_reset = fdtdec_get_int(gd->fdt_blob, node, "phy-reset",
				      ZX_BOARD_GPIO_NONE);

	b->outerphy_mdio_addr = 0xff;
	b->has_outerphy = false;
	if (fdtdec_get_int_array(gd->fdt_blob, node, "outerphy_desc_mode",
				 outerphy_mode, 3) == 0 &&
	    outerphy_mode[1] != 0) {
		b->outerphy_mdio_addr = outerphy_mode[1];
		b->has_outerphy = true;
	}

	nameprop = fdt_getprop(gd->fdt_blob, node, "board_info_name",
			       &namelen);
	b->name = (nameprop && namelen > 0) ? (const char *)nameprop : "";
	b->found = true;
}

void zx_board_info_init(void)
{
	DECLARE_GLOBAL_DATA_PTR;

	const void *blob = gd->fdt_blob;
	struct zx_board_info *b = &zx_board;
	int node, child, vid;

	if (zx_board_inited)
		return;
	zx_board_inited = true;
	memset(b, 0, sizeof(*b));

	node = fdt_node_offset_by_compatible(blob, -1, "zxic,zx-board-family");
	if (node < 0) {
		printf("zx279133: no board-family node in DTB, drivers use "
		       "compiled-in defaults\n");
		return;
	}

	vid = fdtdec_get_int(blob, node, "default-vid", ZX_BOARD_FALLBACK_ID);

	for (child = fdt_first_subnode(blob, node); child > 0;
	     child = fdt_next_subnode(blob, child)) {
		u32 id = fdtdec_get_int(blob, child, "board_info_id", ~0u);

		if (id != (u32)vid)
			continue;
		zx_board_info_fill(child);
		printf("zx279133: board vid=%d -> board_info_id=%u (\"%s\"), "
		       "sky_ponmode=0x%x, phy-reset=",
		       vid, b->board_info_id, b->name, b->sky_ponmode);
		if (b->phy_reset == ZX_BOARD_GPIO_NONE)
			printf("none, ");
		else
			printf("0x%x (bank %d line %d), ", b->phy_reset,
			       (int)(b->phy_reset >> 4),
			       (int)(b->phy_reset & 0xf));
		printf("outerphy=%s\n", b->has_outerphy ? "yes" : "no");
		return;
	}

	printf("zx279133: board vid=%d matches no variant "
	       "(ids 0,1,2,4,5,7), drivers use compiled-in defaults\n", vid);
}

const struct zx_board_info *zx_board_info_get(void)
{
	if (!zx_board_inited)
		zx_board_info_init();
	return &zx_board;
}

bool zx_board_gpio_decode(u32 gpio, int *bank, int *line)
{
	if (gpio == ZX_BOARD_GPIO_NONE)
		return false;
	*bank = (int)(gpio >> 4);
	*line = (int)(gpio & 0xf);
	if (*bank >= 5)		/* five banks on this SoC */
		return false;
	return true;
}