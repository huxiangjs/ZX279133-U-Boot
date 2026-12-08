// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE ZX279133 PVT sensor (process/voltage/temperature, CLN22ULP)
 *
 * Ported from the mainline reference hwmon driver
 * (zx-kernel-ref/drivers/hwmon/zx279133-pvt.c).  U-Boot 2021.01 has no
 * hwmon/thermal framework, so this is a UCLASS_MISC diagnostic device
 * with the zx_pvt command.
 *
 * Registers (base 0x10e70000):
 *   CTRL       +0x00  one-shot control (0x13 = temperature conversion,
 *                     0x33 = voltage conversion)
 *   TRIM       +0x04  temperature trim code (5-bit field)
 *   STATUS     +0x08  bit10 = conversion ready
 *   TEMP_DATA  +0x10  raw temperature ADC value (bits 9:0)
 *   VOLT_DATA  +0x14  raw voltage ADC value (bits 9:0)
 *   CONFIG     +0x20  bits 7:4 set at probe
 *
 * One-shot conversion sequence (vendor behaviour, kept by the mainline
 * port): CTRL=0 -> wait -> (temperature only: TRIM=trim) -> CTRL=ctrl
 * -> wait -> poll STATUS bit10 (5 us poll, 500 ms timeout) -> DATA.
 *
 * Clocks: pvt_pclk = TOPCRM 0x10e10030 bit12, tempsensor_wclk =
 * TOPCRM 0x10e10040 bit0 (parent "clk1m22" divider at 0x10e10058,
 * read-only — configured by the boot path).  U-Boot has no TOPCRM
 * clock controller, so probe pokes the two gates directly.
 *
 * ttrim: the eFuse calibration cell @0x44 bits[14:10] (mainline: nvmem
 * cell "ttrim" = fixed-layout calibration@44, bits <10 5>), read through
 * the efuse device named by the zxic,ttrim-efuse phandle.
 *
 * Temperature: the vendor polynomial in Horner form (a4..a0; the vendor
 * DTB coefficients 0x64a1/0x17c34/0x4add/0x782a/0xcbbc match the
 * magnitudes below, signs alternate -, +, -, +, -), result in
 * milli-degrees Celsius.  Voltage: mV = (raw * 79397 + 45605000) /
 * 100000 (the vendor conversion reports millivolts).
 */

#include <command.h>
#include <errno.h>
#include <linux/types.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <asm/global_data.h>
#include <dm.h>
#include <errno.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <log.h>
#include <time.h>
#include <zx279133_efuse.h>

#define ZX279133_PVT_CTRL		0x00
#define ZX279133_PVT_TRIM		0x04
#define ZX279133_PVT_STATUS		0x08
#define ZX279133_PVT_TEMP_DATA		0x10
#define ZX279133_PVT_VOLT_DATA		0x14
#define ZX279133_PVT_CONFIG		0x20

#define ZX279133_PVT_READY		BIT(10)
#define ZX279133_PVT_DATA_MASK		GENMASK(9, 0)
#define ZX279133_PVT_CONFIG_MASK	GENMASK(7, 4)
#define ZX279133_PVT_TRIM_MASK		GENMASK(4, 0)
#define ZX279133_PVT_TEMP_CTRL		0x13
#define ZX279133_PVT_VOLT_CTRL		0x33

#define ZX279133_PVT_POLL_US		5
#define ZX279133_PVT_TIMEOUT_MS		500

/* TOPCRM gate registers (mainline clk driver offsets; U-Boot has no
 * TOPCRM clock controller — see the file header).
 */
#define ZX279133_TOPCRM_BASE		0x10e10000UL
#define ZX279133_TOPCRM_PVT_PCLK_GATE	0x30
#define ZX279133_TOPCRM_PVT_PCLK_BIT	12
#define ZX279133_TOPCRM_PVT_GATE	0x40

/* ttrim: eFuse calibration cell @0x44, bits[14:10] */
#define ZX279133_PVT_TTRIM_EFUSE_OFF	0x44
#define ZX279133_PVT_TTRIM_SHIFT	10

/* Vendor temperature polynomial (Horner form, milli-degrees C output
 * after the 1e12 division; coefficients cross-checked against the
 * vendor DTB param-calc-temperature).
 */
#define ZX279133_PVT_A4		(-25761LL)
#define ZX279133_PVT_A3		97332000LL
#define ZX279133_PVT_A2		(-191650000000LL)
#define ZX279133_PVT_A1		307620000000000LL
#define ZX279133_PVT_A0		(-52156000000000000LL)
#define ZX279133_PVT_MC_DIV	1000000000000LL

/* Vendor voltage conversion (millivolts) */
#define ZX279133_PVT_VOLT_SLOPE		79397LL
#define ZX279133_PVT_VOLT_OFFSET	45605000LL
#define ZX279133_PVT_VOLT_DIV		100000LL

struct zx_pvt_priv {
	void __iomem *base;
	u8 trim;
};

static long zx_pvt_calc_temp(u32 raw)
{
	s64 value = ZX279133_PVT_A4;

	value = value * raw + ZX279133_PVT_A3;
	value = value * raw + ZX279133_PVT_A2;
	value = value * raw + ZX279133_PVT_A1;
	value = value * raw + ZX279133_PVT_A0;

	return div64_s64(value, ZX279133_PVT_MC_DIV);
}

static long zx_pvt_calc_voltage(u32 raw)
{
	return div64_s64((s64)raw * ZX279133_PVT_VOLT_SLOPE +
			 ZX279133_PVT_VOLT_OFFSET, ZX279133_PVT_VOLT_DIV);
}

static int zx_pvt_sample(struct udevice *dev, u32 control, u32 data_offset,
			 bool apply_trim, u32 *raw)
{
	struct zx_pvt_priv *priv = dev_get_priv(dev);
	void __iomem *base = priv->base;
	unsigned long start;
	u32 status;

	/* the vendor one-shot sequence */
	writel(0, base + ZX279133_PVT_CTRL);
	udelay(10);
	if (apply_trim)
		writel(priv->trim & ZX279133_PVT_TRIM_MASK,
		       base + ZX279133_PVT_TRIM);
	writel(control, base + ZX279133_PVT_CTRL);
	udelay(10);

	start = get_timer(0);
	for (;;) {
		status = readl(base + ZX279133_PVT_STATUS);
		if (status & ZX279133_PVT_READY) {
			*raw = readl(base + data_offset) &
			       ZX279133_PVT_DATA_MASK;
			return 0;
		}
		if (get_timer(start) >= ZX279133_PVT_TIMEOUT_MS)
			return -ETIMEDOUT;
		udelay(ZX279133_PVT_POLL_US);
	}
}

static int zx279133_pvt_probe(struct udevice *dev)
{
	struct zx_pvt_priv *priv = dev_get_priv(dev);
	struct ofnode_phandle_args args;
	struct udevice *efuse;
	u32 ttrim_raw = 0;
	u32 raw;
	int ret;

	priv->base = dev_read_addr_ptr(dev);
	if (!priv->base)
		return -EINVAL;

	/*
	 * TOPCRM gates: pvt_pclk (0x30 bit12) + tempsensor_wclk (0x40
	 * bit0).  Written directly — no TOPCRM clock controller in
	 * U-Boot; both are plain gate bits (mainline clk driver offsets).
	 */
	writel(readl(ZX279133_TOPCRM_BASE + ZX279133_TOPCRM_PVT_PCLK_GATE) |
	       BIT(ZX279133_TOPCRM_PVT_PCLK_BIT),
	       ZX279133_TOPCRM_BASE + ZX279133_TOPCRM_PVT_PCLK_GATE);
	writel(readl(ZX279133_TOPCRM_BASE + ZX279133_TOPCRM_PVT_GATE) | 1,
	       ZX279133_TOPCRM_BASE + ZX279133_TOPCRM_PVT_GATE);

	/* ttrim from the eFuse calibration cell (zxic,ttrim-efuse phandle) */
	ret = dev_read_phandle_with_args(dev, "zxic,ttrim-efuse", NULL, 0, 0,
					 &args);
	if (ret) {
		printf("pvt: no zxic,ttrim-efuse phandle (%d)\n", ret);
		return ret;
	}
	ret = uclass_get_device_by_of_offset(UCLASS_MISC,
					     ofnode_to_offset(args.node),
					     &efuse);
	if (ret) {
		printf("pvt: efuse device unavailable (%d)\n", ret);
		return ret;
	}
	ret = zx279133_efuse_read_buf(efuse, ZX279133_PVT_TTRIM_EFUSE_OFF,
				      &ttrim_raw, sizeof(ttrim_raw));
	if (ret) {
		printf("pvt: ttrim efuse read failed (%d)\n", ret);
		return ret;
	}
	priv->trim = (ttrim_raw >> ZX279133_PVT_TTRIM_SHIFT) &
		     ZX279133_PVT_TRIM_MASK;

	/* CONFIG bits 7:4 (mainline probe sequence) */
	writel(readl(priv->base + ZX279133_PVT_CONFIG) |
	       ZX279133_PVT_CONFIG_MASK,
	       priv->base + ZX279133_PVT_CONFIG);

	/* fail probe if the sensor cannot complete a first conversion */
	ret = zx_pvt_sample(dev, ZX279133_PVT_TEMP_CTRL,
			    ZX279133_PVT_TEMP_DATA, true, &raw);
	if (ret) {
		printf("pvt: initial conversion timed out (%d)\n", ret);
		return ret;
	}

	printf("pvt: ready ttrim=%u raw=%u temp=%ld mC\n", priv->trim, raw,
	       zx_pvt_calc_temp(raw));

	return 0;
}

static const struct udevice_id zx279133_pvt_ids[] = {
	{ .compatible = "zte,zx279133-pvt" },
	{ }
};

U_BOOT_DRIVER(zx279133_pvt) = {
	.name	= "zx279133_pvt",
	.id	= UCLASS_MISC,
	.of_match = zx279133_pvt_ids,
	.probe	= zx279133_pvt_probe,
	.priv_auto = sizeof(struct zx_pvt_priv),
};

/* ------------------------------------------------------------------ */
/* zx_pvt command                                                      */
/* ------------------------------------------------------------------ */

static int do_zx_pvt(struct cmd_tbl *cmdtp, int flag, int argc,
		     char * const argv[])
{
	struct udevice *dev;
	struct zx_pvt_priv *priv;
	int node, ret;
	bool do_temp = true, do_volt = true;
	u32 raw;

	if (argc > 1) {
		if (!strcmp(argv[1], "temp")) {
			do_volt = false;
		} else if (!strcmp(argv[1], "volt")) {
			do_temp = false;
		} else {
			return CMD_RET_USAGE;
		}
	}

	node = fdt_node_offset_by_compatible(gd->fdt_blob, -1,
					     "zte,zx279133-pvt");
	if (node < 0) {
		printf("zx_pvt: no pvt node in DTB\n");
		return CMD_RET_FAILURE;
	}
	ret = uclass_get_device_by_of_offset(UCLASS_MISC, node, &dev);
	if (ret) {
		printf("zx_pvt: pvt probe failed (%d)\n", ret);
		return CMD_RET_FAILURE;
	}
	priv = dev_get_priv(dev);

	if (do_temp) {
		long mC;

		ret = zx_pvt_sample(dev, ZX279133_PVT_TEMP_CTRL,
				    ZX279133_PVT_TEMP_DATA, true, &raw);
		if (ret) {
			printf("zx_pvt: temperature conversion failed (%d)\n",
			       ret);
			return CMD_RET_FAILURE;
		}
		mC = zx_pvt_calc_temp(raw);
		printf("pvt: temp = %ld mC, raw = %u, ttrim = %u\n",
		       mC, raw, priv->trim);
		if (mC >= 0)
			printf("      = %ld.%03lu C\n", mC / 1000,
			       (unsigned long)(mC % 1000));
	}

	if (do_volt) {
		ret = zx_pvt_sample(dev, ZX279133_PVT_VOLT_CTRL,
				    ZX279133_PVT_VOLT_DATA, false, &raw);
		if (ret) {
			printf("zx_pvt: voltage conversion failed (%d)\n",
			       ret);
			return CMD_RET_FAILURE;
		}
		printf("pvt: volt = %ld mV, raw = %u\n",
		       zx_pvt_calc_voltage(raw), raw);
	}

	return CMD_RET_SUCCESS;
}

U_BOOT_CMD(zx_pvt, 2, 1, do_zx_pvt,
	   "read the ZX279133 PVT sensor (temperature / supply voltage)",
	   "zx_pvt        - read temperature and voltage\n"
	   "    zx_pvt temp     - temperature only\n"
	   "    zx_pvt volt     - voltage only");