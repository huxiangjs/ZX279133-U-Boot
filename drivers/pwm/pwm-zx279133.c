// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE ZX279133 PWM controller driver
 *
 * Ported from the mainline reference driver
 * (zx-kernel-ref/drivers/pwm/pwm-zx279133.c, Sanechips copyright):
 * 4 channels, per-channel register block at base + 0x10 + ch * 0x10:
 *
 *   MODE   +0x0: divider [11:2] (max 1023), polarity bit1, enable bit0
 *   PERIOD +0x4
 *   DUTY   +0x8
 *
 * The vendor U-Boot DTB declares #pwm-cells = <3> with a kernel-side
 * pwm-regulator consumer (CPU voltage scaling); U-Boot has no PWM
 * consumer, so the only user here is the zx_pwm command (diagnostic /
 * manual control).
 *
 * Clock rate: the vendor clock tree gives pwm_wclk no divider (parent
 * lsp1_100m), and U-Boot's clk driver does not model rates (get_rate()
 * returns 0), so the ns<->tick conversion uses a fixed 100 MHz.  If the
 * real wclk differs, the output frequency scales proportionally; the
 * divider math is otherwise identical to the kernel driver.
 *
 * The PWM pins (p0-8/p0-9) are muxed by the first stage (pinmux status
 * shows function 3); no pinctrl state is declared in the DTS.
 */

#include <clk.h>
#include <command.h>
#include <errno.h>
#include <linux/types.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <asm/global_data.h>
#include <div64.h>
#include <dm.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <log.h>
#include <pwm.h>
#include <time.h>

#define ZX_PWM_CH_BASE		0x10
#define ZX_PWM_CH_STRIDE	0x10
#define ZX_PWM_MODE		0x00
#define ZX_PWM_MODE_DIV	GENMASK(11, 2)
#define ZX_PWM_MODE_POLARITY	BIT(1)
#define ZX_PWM_MODE_ENABLE	BIT(0)
#define ZX_PWM_PERIOD		0x04
#define ZX_PWM_DUTY		0x08

#define ZX_PWM_CHANNELS		4
#define ZX_PWM_DIV_MAX		1023
#define ZX_PWM_PERIOD_MAX	65535

/* pwm_wclk rate: vendor clock tree has no divider on it (parent
 * lsp1_100m); see the file header.
 */
#define ZX_PWM_WCLK_RATE	100000000UL

struct zx_pwm_priv {
	void __iomem *base;
	struct clk pclk;
	struct clk wclk;
};

static void __iomem *zx_pwm_ch_reg(struct zx_pwm_priv *priv, unsigned int ch,
				   unsigned int off)
{
	return priv->base + ZX_PWM_CH_BASE + ch * ZX_PWM_CH_STRIDE + off;
}

static int zx_pwm_set_config(struct udevice *dev, uint channel,
			     uint period_ns, uint duty_ns)
{
	struct zx_pwm_priv *priv = dev_get_priv(dev);
	void __iomem *mode_reg, *period_reg, *duty_reg;
	u64 total_cycles, div, period, duty;
	u32 mode;

	if (channel >= ZX_PWM_CHANNELS)
		return -EINVAL;
	if (!period_ns || duty_ns > period_ns)
		return -EINVAL;

	mode_reg = zx_pwm_ch_reg(priv, channel, ZX_PWM_MODE);
	period_reg = zx_pwm_ch_reg(priv, channel, ZX_PWM_PERIOD);
	duty_reg = zx_pwm_ch_reg(priv, channel, ZX_PWM_DUTY);

	total_cycles = (u64)ZX_PWM_WCLK_RATE * period_ns;
	total_cycles /= 1000000000ULL;
	if (!total_cycles)
		return -ERANGE;
	if (total_cycles > (u64)ZX_PWM_PERIOD_MAX * ZX_PWM_DIV_MAX)
		return -ERANGE;

	div = DIV_ROUND_UP_ULL(total_cycles, ZX_PWM_PERIOD_MAX);
	if (!div)
		div = 1;
	period = total_cycles / div;
	if (!period)
		period = 1;
	duty = (u64)period * duty_ns;
	duty /= period_ns;

	/*
	 * Kernel driver's config-changed shortcut is skipped: always run
	 * the full disable -> reprogram -> enable sequence (idempotent,
	 * and U-Boot PWM use is one-shot diagnostic anyway).
	 */
	mode = readl(mode_reg);
	if (mode & ZX_PWM_MODE_ENABLE) {
		mode &= ~ZX_PWM_MODE_ENABLE;
		writel(mode, mode_reg);
	}

	/*
	 * Polarity: always NORMAL here (the POLARITY bit set), matching the
	 * kernel driver's default state; zx_pwm_set_invert() below adjusts
	 * it afterwards if asked.
	 */
	mode = readl(mode_reg);
	mode &= ~(ZX_PWM_MODE_DIV | ZX_PWM_MODE_POLARITY);
	mode |= FIELD_PREP(ZX_PWM_MODE_DIV, div) | ZX_PWM_MODE_POLARITY;
	writel(mode, mode_reg);

	writel(period, period_reg);
	writel(duty, duty_reg);

	mode = readl(mode_reg);
	mode |= ZX_PWM_MODE_ENABLE;
	writel(mode, mode_reg);

	return 0;
}

static int zx_pwm_set_enable(struct udevice *dev, uint channel, bool enable)
{
	struct zx_pwm_priv *priv = dev_get_priv(dev);
	void __iomem *mode_reg;
	u32 mode;

	if (channel >= ZX_PWM_CHANNELS)
		return -EINVAL;

	mode_reg = zx_pwm_ch_reg(priv, channel, ZX_PWM_MODE);
	mode = readl(mode_reg);
	if (enable)
		mode |= ZX_PWM_MODE_ENABLE;
	else
		mode &= ~ZX_PWM_MODE_ENABLE;
	writel(mode, mode_reg);

	return 0;
}

/*
 * U-Boot's set_invert polarity semantics: true = inverted output.  The
 * hardware POLARITY bit set = normal polarity (kernel driver maps
 * PWM_POLARITY_NORMAL -> bit set), so invert clears the bit.
 */
static int zx_pwm_set_invert(struct udevice *dev, uint channel, bool polarity)
{
	struct zx_pwm_priv *priv = dev_get_priv(dev);
	void __iomem *mode_reg;
	u32 mode;

	if (channel >= ZX_PWM_CHANNELS)
		return -EINVAL;

	mode_reg = zx_pwm_ch_reg(priv, channel, ZX_PWM_MODE);
	mode = readl(mode_reg);
	if (polarity)
		mode &= ~ZX_PWM_MODE_POLARITY;
	else
		mode |= ZX_PWM_MODE_POLARITY;
	writel(mode, mode_reg);

	return 0;
}

static int zx_pwm_probe(struct udevice *dev)
{
	struct zx_pwm_priv *priv = dev_get_priv(dev);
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

static const struct pwm_ops zx_pwm_ops = {
	.set_config	= zx_pwm_set_config,
	.set_enable	= zx_pwm_set_enable,
	.set_invert	= zx_pwm_set_invert,
};

static const struct udevice_id zx_pwm_ids[] = {
	{ .compatible = "zte,zx279133-pwm" },
	{ }
};

U_BOOT_DRIVER(pwm_zx279133) = {
	.name	= "pwm_zx279133",
	.id	= UCLASS_PWM,
	.of_match = zx_pwm_ids,
	.ops	= &zx_pwm_ops,
	.probe	= zx_pwm_probe,
	.priv_auto = sizeof(struct zx_pwm_priv),
};

/* ------------------------------------------------------------------ */
/* zx_pwm command (the standard cmd/pwm exists in 2026.10 but
 * CONFIG_CMD_PWM is off in this build, so this stays the diagnostic) */
/* ------------------------------------------------------------------ */

static int zx_pwm_dump(struct udevice *dev)
{
	struct zx_pwm_priv *priv = dev_get_priv(dev);
	int ch;

	printf("PWM %s: %d channels, wclk assumed %lu Hz\n",
	       dev->name, ZX_PWM_CHANNELS, ZX_PWM_WCLK_RATE);
	for (ch = 0; ch < ZX_PWM_CHANNELS; ch++) {
		void __iomem *mode_reg = zx_pwm_ch_reg(priv, ch, ZX_PWM_MODE);
		u32 mode = readl(mode_reg);
		u32 period = readl(zx_pwm_ch_reg(priv, ch, ZX_PWM_PERIOD));
		u32 duty = readl(zx_pwm_ch_reg(priv, ch, ZX_PWM_DUTY));
		u32 div = FIELD_GET(ZX_PWM_MODE_DIV, mode);
		u64 ticks = (u64)period * (div ? div : 1);
		u64 hz = ZX_PWM_WCLK_RATE / (ticks ? ticks : 1);

		printf("  ch%d: MODE=0x%08x (div=%u pol=%u en=%u) "
		       "PERIOD=%u DUTY=%u -> ~%lu.%03lu Hz\n",
		       ch, mode, div, !!(mode & ZX_PWM_MODE_POLARITY),
		       !!(mode & ZX_PWM_MODE_ENABLE), period, duty,
		       (unsigned long)hz,
		       (unsigned long)((ZX_PWM_WCLK_RATE * 1000 /
					(ticks ? ticks : 1)) % 1000));
	}

	return 0;
}

static int do_zx_pwm(struct cmd_tbl *cmdtp, int flag, int argc,
		     char * const argv[])
{
	struct udevice *dev;
	int ret;

	if (argc < 2)
		return CMD_RET_USAGE;

	ret = uclass_get_device(UCLASS_PWM, 0, &dev);
	if (ret) {
		printf("zx_pwm: no PWM device (%d)\n", ret);
		return CMD_RET_FAILURE;
	}

	if (!strcmp(argv[1], "dump")) {
		if (argc != 2)
			return CMD_RET_USAGE;
		return zx_pwm_dump(dev) ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
	}

	if (argc == 3 && !strcmp(argv[1], "stop")) {
		uint channel = simple_strtoul(argv[2], NULL, 0);

		ret = pwm_set_enable(dev, channel, false);
		if (ret)
			printf("zx_pwm: stop ch%u failed (%d)\n", channel, ret);
		return ret ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
	}

	if (argc != 4)
		return CMD_RET_USAGE;

	{
		uint channel = simple_strtoul(argv[1], NULL, 0);
		uint period_ns = simple_strtoul(argv[2], NULL, 0);
		uint duty_ns = simple_strtoul(argv[3], NULL, 0);

		if (channel >= ZX_PWM_CHANNELS) {
			printf("zx_pwm: channel %u out of range (0-%d)\n",
			       channel, ZX_PWM_CHANNELS - 1);
			return CMD_RET_FAILURE;
		}

		ret = pwm_set_config(dev, channel, period_ns, duty_ns);
		if (ret) {
			printf("zx_pwm: set_config ch%u failed (%d)\n",
			       channel, ret);
			return CMD_RET_FAILURE;
		}
		ret = pwm_set_enable(dev, channel, true);
		if (ret) {
			printf("zx_pwm: enable ch%u failed (%d)\n", channel, ret);
			return CMD_RET_FAILURE;
		}
		printf("zx_pwm: ch%u period=%u ns duty=%u ns enabled\n",
		       channel, period_ns, duty_ns);
	}

	return CMD_RET_SUCCESS;
}

U_BOOT_CMD(zx_pwm, 4, 1, do_zx_pwm,
	   "ZX279133 PWM control (diagnostic; standard cmd/pwm not enabled)",
	   "zx_pwm <ch> <period_ns> <duty_ns> - configure + enable a channel\n"
	   "    zx_pwm stop <ch>            - disable a channel\n"
	   "    zx_pwm dump                 - dump MODE/PERIOD/DUTY of all channels");