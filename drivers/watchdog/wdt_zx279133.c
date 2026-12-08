// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE ZX279133 LSP1 watchdog driver.
 *
 * Four watchdog instances (vendor DTB "zte,lsp1-watchdog"; register
 * layout per the mainline reference drivers/watchdog/zx279133_wdt.c):
 *
 *   +0x04  CONFIG   write ZX_WDT_KEY | 0x1f00 to arm the counter
 *   +0x08  LOAD     write ZX_WDT_KEY | count to preload the counter
 *   +0x10  STATUS   bit1 = READY (counter loaded / running)
 *   +0x18  FEED     write ZX_WDT_KEY | (readl(FEED) ^ 0x3c) to reload
 *   +0x1c  LOCK     write ZX_WDT_KEY to stop, ZX_WDT_KEY|BIT(0) to lock
 *
 * Count rate is 32768 Hz / 32 = 1024 Hz; the maximum preload is
 * 0xffff (about 64 s).
 *
 * Passive on probe: the first stage already stopped all four
 * watchdogs before U-Boot proper runs (RE_findings.md section 11),
 * and on this SoC the watchdogs empirically never count down (the
 * countdown register reads back exactly what was written and no reset
 * ever fires — see AGENTS.md "WDT verdict").  So probe only re-stops
 * the watchdog (idempotent) and deliberately does NOT re-arm it.  The
 * start / feed / reset operations are implemented for completeness
 * and any future consumer, but nothing in U-Boot calls them here.
 */

#include <errno.h>
#include <linux/types.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <asm/global_data.h>
#include <dm.h>
#include <wdt.h>
#include <asm/io.h>
#include <linux/delay.h>
#include <errno.h>

#define ZX_WDT_CONFIG		0x04
#define ZX_WDT_LOAD		0x08
#define ZX_WDT_STATUS		0x10
#define ZX_WDT_FEED		0x18
#define ZX_WDT_LOCK		0x1c

#define ZX_WDT_KEY		0x12340000
#define ZX_WDT_CONFIG_VALUE	(ZX_WDT_KEY | 0x1f00)
#define ZX_WDT_FEED_MASK	0x3c
#define ZX_WDT_LOCKED		BIT(0)
#define ZX_WDT_READY		BIT(1)
#define ZX_WDT_DIVIDER		32
#define ZX_WDT_INPUT_RATE	32768
#define ZX_WDT_COUNT_RATE	(ZX_WDT_INPUT_RATE / ZX_WDT_DIVIDER)
#define ZX_WDT_MAX_COUNT	0xffff

struct zx_wdt_priv {
	void __iomem *base;
};

static void zx_wdt_feed(struct zx_wdt_priv *priv)
{
	u32 value = readl(priv->base + ZX_WDT_FEED);

	writel(ZX_WDT_KEY | (value ^ ZX_WDT_FEED_MASK),
	       priv->base + ZX_WDT_FEED);
}

static int zx_wdt_stop(struct udevice *dev)
{
	struct zx_wdt_priv *priv = dev_get_priv(dev);

	writel(ZX_WDT_KEY, priv->base + ZX_WDT_LOCK);
	readl(priv->base + ZX_WDT_LOCK);

	return 0;
}

static int zx_wdt_start(struct udevice *dev, u64 timeout_ms, ulong flags)
{
	struct zx_wdt_priv *priv = dev_get_priv(dev);
	u32 count;
	int i;

	count = (u32)((ZX_WDT_COUNT_RATE * timeout_ms) / 1000);
	if (count == 0)
		count = 1;
	count -= 1;
	if (count > ZX_WDT_MAX_COUNT)
		return -EINVAL;

	/* Stop, configure, preload, feed — then wait for READY. */
	writel(ZX_WDT_KEY, priv->base + ZX_WDT_LOCK);
	writel(ZX_WDT_CONFIG_VALUE, priv->base + ZX_WDT_CONFIG);
	writel(ZX_WDT_KEY | count, priv->base + ZX_WDT_LOAD);
	zx_wdt_feed(priv);

	for (i = 0; i < 10000; i++) {
		if (readl(priv->base + ZX_WDT_STATUS) & ZX_WDT_READY)
			break;
		udelay(1);
	}
	if (i >= 10000) {
		zx_wdt_stop(dev);
		return -ETIMEDOUT;
	}

	/* Lock the counter so it cannot be rewritten while running. */
	writel(ZX_WDT_KEY | ZX_WDT_LOCKED, priv->base + ZX_WDT_LOCK);

	return 0;
}

static int zx_wdt_reset(struct udevice *dev)
{
	struct zx_wdt_priv *priv = dev_get_priv(dev);

	zx_wdt_feed(priv);

	return 0;
}

static int zx_wdt_probe(struct udevice *dev)
{
	struct zx_wdt_priv *priv = dev_get_priv(dev);

	priv->base = dev_read_addr_ptr(dev);
	if (!priv->base)
		return -ENOENT;

	/*
	 * Passive: make sure the watchdog is stopped.  The first stage
	 * already did this; the write is idempotent and guarantees the
	 * watchdog cannot fire under U-Boot.
	 */
	zx_wdt_stop(dev);

	return 0;
}

static const struct wdt_ops zx_wdt_ops = {
	.start	= zx_wdt_start,
	.stop	= zx_wdt_stop,
	.reset	= zx_wdt_reset,
};

static const struct udevice_id zx_wdt_ids[] = {
	{ .compatible = "zte,lsp1-watchdog" },
	{ .compatible = "zte,zx279133-watchdog" },
	{ }
};

U_BOOT_DRIVER(wdt_zx279133) = {
	.name	= "zx279133_wdt",
	.id	= UCLASS_WDT,
	.of_match = zx_wdt_ids,
	.probe	= zx_wdt_probe,
	.ops	= &zx_wdt_ops,
	.priv_auto = sizeof(struct zx_wdt_priv),
};