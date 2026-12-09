// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE ZX279133 eFuse controller (UCLASS_MISC diagnostic provider)
 *
 * Ported from the mainline reference nvmem driver
 * (zx-kernel-ref/drivers/nvmem/zx279133-efuse.c): a 0x80-byte OTP shadow
 * of 32-bit little-endian words at the register base (0x14f11000).
 *
 * U-Boot 2026.10 has an nvmem uclass but CONFIG_NVMEM is off in this
 * build, so this is a UCLASS_MISC device
 * exporting zx279133_efuse_read_buf() (see include/zx279133_efuse.h);
 * consumers are the PVT driver (ttrim calibration cell @0x44 bits[14:10])
 * and the zx_efuse command.
 *
 * Unlike the kernel driver (which enables/disables pclk+wclk around
 * every read), probe enables both clocks once and keeps them on —
 * U-Boot is single-shot with no power management.
 */

#include <clk.h>
#include <command.h>
#include <errno.h>
#include <linux/types.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <asm/global_data.h>
#include <dm.h>
#include <linux/io.h>
#include <linux/libfdt.h>
#include <log.h>
#include <zx279133_efuse.h>

#define ZX279133_EFUSE_SHADOW_SIZE	0x80

struct zx279133_efuse_priv {
	void __iomem *base;
	struct clk pclk;
	struct clk wclk;
};

static void zx_efuse_put_le32(u8 *p, u32 v)
{
	p[0] = v;
	p[1] = v >> 8;
	p[2] = v >> 16;
	p[3] = v >> 24;
}

static u32 zx_efuse_get_le32(const u8 *p)
{
	return p[0] | (p[1] << 8) | (p[2] << 16) | ((u32)p[3] << 24);
}

int zx279133_efuse_read_buf(struct udevice *dev, u32 offset, void *buf,
			    u32 len)
{
	struct zx279133_efuse_priv *priv = dev_get_priv(dev);
	u8 *p = buf;
	u32 i;

	if (!len || (offset & 3) || (len & 3) ||
	    offset > ZX279133_EFUSE_SHADOW_SIZE ||
	    len > ZX279133_EFUSE_SHADOW_SIZE - offset)
		return -EINVAL;

	for (i = 0; i < len; i += sizeof(u32))
		zx_efuse_put_le32(p + i, readl(priv->base + offset + i));

	return 0;
}

static int zx279133_efuse_probe(struct udevice *dev)
{
	struct zx279133_efuse_priv *priv = dev_get_priv(dev);
	int ret;

	priv->base = dev_read_addr_ptr(dev);
	if (!priv->base)
		return -EINVAL;

	ret = clk_get_by_index(dev, 0, &priv->pclk);
	if (ret)
		return ret;
	ret = clk_enable(&priv->pclk);
	if (ret)
		return ret;

	ret = clk_get_by_index(dev, 1, &priv->wclk);
	if (ret)
		return ret;
	ret = clk_enable(&priv->wclk);
	if (ret)
		return ret;

	return 0;
}

static const struct udevice_id zx279133_efuse_ids[] = {
	{ .compatible = "zte,zx279133-efuse" },
	{ }
};

U_BOOT_DRIVER(zx279133_efuse) = {
	.name	= "zx279133_efuse",
	.id	= UCLASS_MISC,
	.of_match = zx279133_efuse_ids,
	.probe	= zx279133_efuse_probe,
	.priv_auto = sizeof(struct zx279133_efuse_priv),
};

/* ------------------------------------------------------------------ */
/* zx_efuse command                                                    */
/* ------------------------------------------------------------------ */

static int do_zx_efuse(struct cmd_tbl *cmdtp, int flag, int argc,
		       char * const argv[])
{
	struct udevice *dev;
	u32 offset = 0, len = ZX279133_EFUSE_SHADOW_SIZE;
	u8 buf[ZX279133_EFUSE_SHADOW_SIZE];
	int node, ret, i;

	if (argc > 1)
		offset = simple_strtoul(argv[1], NULL, 0);
	if (argc > 2)
		len = simple_strtoul(argv[2], NULL, 0);

	node = fdt_node_offset_by_compatible(gd->fdt_blob, -1,
					     "zte,zx279133-efuse");
	if (node < 0) {
		printf("zx_efuse: no efuse node in DTB\n");
		return CMD_RET_FAILURE;
	}
	ret = uclass_get_device_by_of_offset(UCLASS_MISC, node, &dev);
	if (ret) {
		printf("zx_efuse: efuse probe failed (%d)\n", ret);
		return CMD_RET_FAILURE;
	}

	ret = zx279133_efuse_read_buf(dev, offset, buf, len);
	if (ret) {
		printf("zx_efuse: bad offset/len (offset=%#x len=%#x, "
		       "shadow is %#x bytes, 4-byte aligned)\n",
		       offset, len, ZX279133_EFUSE_SHADOW_SIZE);
		return CMD_RET_FAILURE;
	}

	printf("eFuse shadow [%#08x, +%#x] (%s):\n", offset, len, dev->name);
	for (i = 0; i < (int)len; i += 32) {
		int j;

		printf("  %08x:", offset + i);
		for (j = 0; j < 32 && i + j < (int)len; j += 4)
			printf(" %08x", zx_efuse_get_le32(buf + i + j));
		printf("\n");
	}

	return CMD_RET_SUCCESS;
}

U_BOOT_CMD(zx_efuse, 3, 1, do_zx_efuse,
	   "dump the ZX279133 eFuse OTP shadow (0x80 bytes)",
	   "zx_efuse [offset [len]] - offsets/sizes are 4-byte aligned; "
	   "default: whole shadow");