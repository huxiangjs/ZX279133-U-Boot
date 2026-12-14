// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE ZX279133 pin controller driver
 *
 * One 32-bit mux register per bank at 0x10e20000 + bank * 4; 70 pins
 * total (vendor DTB "zte,zx-pinctrl"; mainline reference
 * drivers/pinctrl/pinctrl-zx279133.c — the pin/mux tables below are
 * transcribed from it verbatim, and the vendor DTB's
 * "pinctrl-zx,bank-range-*" / "pinctrl-zx,gpio-range" properties carry
 * the same description).
 *
 * Bank pin counts: {15, 10, 18, 13, 10, 4} = 70.  Within a bank each
 * mux range is a (count, width) pair packed LSB-first from bit 0.
 *
 * Functions:
 *   gpio      every pin, default mux value from the GPIO-mux ranges
 *   spifc     pins 52-57 (p3-9..p4-1), mux 1
 *   pwm       pins 8/9 (p0-8/p0-9) mux 1, pins 12/13 (p0-12/p0-13) mux 2
 *   mdio      vendor-private GEPHY bring-up mux: p2-0/p2-1 -> 0 (MDIO1
 *             lines), p2-10 -> 2, p2-11 -> 3, p2-12 -> 1.  p2-11 = 3 is
 *             the value the vendor's GEPHY bring-up leaves on that pin
 *             and the external 2.5G PHY (RTL8221B, on MDIO1) only answers
 *             MDIO with; mux 4 here leaves the PHY dark on MDIO1
 *             (board-verified: p2-11=3 -> PHY ID 0x001cc849, =4 -> 0xffff).
 *   mdio-clr  vendor-private: p4-2..p4-5 -> 0 (secondary pin-mux clear)
 *   wan       vendor-private 2.5G WAN egress mux: p3-0..p3-5 -> 2 and
 *             p2-12..p2-17 -> 0.  The vendor WAN branch (chip
 *             0x4425d/de) sets the bank-3 register low field to 0x12492
 *             (p3-0..p3-5 = 2) and masks the bank-2 register with
 *             0xff03ffff, which preserves p2-11 (bits 15-17) and clears
 *             only p2-12..p2-17 (bits 18-23); it never re-muxes p2-11,
 *             so this state leaves p2-11 untouched (the 2.5G PHY needs
 *             it held at the GEPHY bring-up value of 3).
 *
 * Consumers select these through the standard DT state mechanism:
 * a peripheral node with pinctrl-names/pinctrl-N pointing at a state
 * subnode of this controller carrying "pins" (string list) and
 * "function".
 */

#include <errno.h>
#include <linux/types.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <asm/global_data.h>
#include <dm.h>
#include <dm/device_compat.h>
#include <dm/pinctrl.h>
#include <asm/io.h>

#define ZX_PINCTRL_NUM_PINS	70

struct zx_pin_data {
	u8 offset;	/* bank register offset from the controller base */
	u8 shift;
	u8 width;
};

struct zx_gpio_mux_range {
	u8 start;
	u8 count;
	u8 value;
};

struct zx_mux_range {
	u8 count;
	u8 width;
};

struct zx_pinctrl_priv {
	void __iomem *base;
	struct zx_pin_data pin_data[ZX_PINCTRL_NUM_PINS];
	u8 gpio_mux[ZX_PINCTRL_NUM_PINS];
	char names[ZX_PINCTRL_NUM_PINS][8];
};

static const struct zx_mux_range zx_mux_ranges[][6] = {
	{ { 5, 3 }, { 1, 2 }, { 2, 1 }, { 2, 2 }, { 2, 1 }, { 3, 2 } },
	{ { 2, 3 }, { 3, 2 }, { 3, 3 }, { 2, 2 } },
	{ { 2, 2 }, { 7, 1 }, { 2, 2 }, { 1, 3 }, { 6, 1 } },
	{ { 6, 3 }, { 7, 2 } },
	{ { 2, 2 }, { 8, 1 } },
	{ { 4, 2 } },
};

static const u8 zx_mux_range_counts[] = { 6, 4, 5, 2, 2, 1 };
static const u8 zx_bank_pins[] = { 15, 10, 18, 13, 10, 4 };

static const struct zx_gpio_mux_range zx_gpio_mux_ranges[] = {
	{ 0, 5, 3 }, { 5, 3, 1 }, { 8, 2, 3 }, { 10, 2, 1 },
	{ 12, 2, 3 }, { 14, 1, 1 }, { 15, 2, 3 }, { 17, 2, 1 },
	{ 19, 4, 3 }, { 23, 1, 1 }, { 24, 1, 2 }, { 25, 2, 3 },
	{ 27, 7, 1 }, { 34, 2, 2 }, { 36, 1, 3 }, { 37, 6, 1 },
	{ 43, 6, 3 }, { 49, 2, 2 }, { 51, 1, 1 }, { 52, 4, 2 },
	{ 56, 2, 2 }, { 58, 8, 1 }, { 66, 1, 3 }, { 67, 1, 2 },
	{ 68, 2, 3 },
};

enum zx_pinctrl_func {
	ZX_FUNC_GPIO,
	ZX_FUNC_SPIFC,
	ZX_FUNC_PWM,
	ZX_FUNC_MDIO,
	ZX_FUNC_MDIO_CLR,
	ZX_FUNC_WAN,
	ZX_FUNC_COUNT,
};

static const char * const zx_func_names[ZX_FUNC_COUNT] = {
	"gpio", "spifc", "pwm", "mdio", "mdio-clr", "wan",
};

/*
 * Resolve the mux value a function selects for one pin; -1 when the
 * function does not apply to that pin.
 */
static int zx_pinctrl_func_value(enum zx_pinctrl_func func, unsigned pin)
{
	switch (func) {
	case ZX_FUNC_GPIO:
		/* handled by the callers via gpio_mux[] */
		return -1;
	case ZX_FUNC_SPIFC:
		return (pin >= 52 && pin <= 57) ? 1 : -1;
	case ZX_FUNC_PWM:
		if (pin == 8 || pin == 9)
			return 1;
		if (pin == 12 || pin == 13)
			return 2;
		return -1;
	case ZX_FUNC_MDIO:
		if (pin == 25 || pin == 26)	/* p2-0, p2-1 */
			return 0;
		if (pin == 35)			/* p2-10 */
			return 2;
		if (pin == 36)			/* p2-11 */
			return 3;
		if (pin == 37)			/* p2-12 */
			return 1;
		return -1;
	case ZX_FUNC_MDIO_CLR:
		return (pin >= 58 && pin <= 61) ? 0 : -1;
	case ZX_FUNC_WAN:
		if (pin >= 43 && pin <= 48)	/* p3-0..p3-5 */
			return 2;
		if (pin >= 37 && pin <= 42)	/* p2-12..p2-17 */
			return 0;
		return -1;
	default:
		return -1;
	}
}

/* "p2-10" -> global pin index 35, or -1 (no sscanf in U-Boot) */
static int zx_pinctrl_pin_index(const char *name)
{
	unsigned bank = 0, line = 0, b;
	int idx = 0;

	if (name[0] != 'p')
		return -1;
	name++;

	while (*name >= '0' && *name <= '9')
		bank = bank * 10 + (*name++ - '0');
	if (*name != '-')
		return -1;
	name++;
	while (*name >= '0' && *name <= '9')
		line = line * 10 + (*name++ - '0');
	if (*name != '\0')
		return -1;

	if (bank >= ARRAY_SIZE(zx_bank_pins) || line >= zx_bank_pins[bank])
		return -1;

	for (b = 0; b < bank; b++)
		idx += zx_bank_pins[b];

	return idx + line;
}

static int zx_pinctrl_set_mux(struct udevice *dev, unsigned pin,
			      unsigned value)
{
	struct zx_pinctrl_priv *priv = dev_get_priv(dev);
	const struct zx_pin_data *d;
	u32 mask, val;

	if (pin >= ZX_PINCTRL_NUM_PINS)
		return -EINVAL;

	d = &priv->pin_data[pin];
	if (value >= (1u << d->width))
		return -EINVAL;

	mask = GENMASK(d->shift + d->width - 1, d->shift);
	val = readl(priv->base + d->offset);
	val = (val & ~mask) | (value << d->shift);
	writel(val, priv->base + d->offset);

	return 0;
}

static int zx_pinctrl_pinmux_set(struct udevice *dev, unsigned pin_selector,
				 unsigned func_selector)
{
	struct zx_pinctrl_priv *priv = dev_get_priv(dev);
	int value;

	if (pin_selector >= ZX_PINCTRL_NUM_PINS ||
	    func_selector >= ZX_FUNC_COUNT)
		return -EINVAL;

	if (func_selector == ZX_FUNC_GPIO)
		value = priv->gpio_mux[pin_selector];
	else
		value = zx_pinctrl_func_value(func_selector, pin_selector);

	if (value < 0)
		return -EINVAL;

	return zx_pinctrl_set_mux(dev, pin_selector, value);
}

/*
 * Mirror Linux's zx279133_gpio_request_enable(): when a GPIO consumer
 * requests one of this controller's lines, switch that pad to its GPIO
 * mux value (the same value the "gpio" function selects).  This is the
 * pinctrl_gpio_request() hook the GPIO driver wires up via its .request
 * op, driven by the "gpio-ranges" property in the GPIO DTS nodes.
 *
 * Without it a GPIO-only pad stays on whatever function the first stage
 * left it, so the GPIO DATA register never reflects the pin: the reset
 * key (gpio0.0 -> p0-14) sits at mux 0 and reads a constant 0, and the
 * LED pads (e.g. wan gpio1.8 -> p1-9) never follow the GPIO latch.  The
 * kernel works out of the box precisely because gpiolib calls this on
 * every gpio_request().
 */
static int zx_pinctrl_gpio_request_enable(struct udevice *dev,
					  unsigned int selector)
{
	struct zx_pinctrl_priv *priv = dev_get_priv(dev);

	if (selector >= ZX_PINCTRL_NUM_PINS)
		return -EINVAL;

	return zx_pinctrl_set_mux(dev, selector, priv->gpio_mux[selector]);
}

static int zx_pinctrl_set_state(struct udevice *dev, struct udevice *config)
{
	struct zx_pinctrl_priv *priv = dev_get_priv(dev);
	const void *prop;
	const char *func_name;
	int func, len, i, ret = 0;

	func_name = dev_read_string(config, "function");
	if (!func_name)
		return -EINVAL;

	func = -1;
	for (i = 0; i < ZX_FUNC_COUNT; i++) {
		if (!strcmp(func_name, zx_func_names[i])) {
			func = i;
			break;
		}
	}
	if (func < 0)
		return -EINVAL;

	prop = dev_read_prop(config, "pins", &len);
	if (!prop || len <= 0)
		return -EINVAL;

	for (i = 0; i < len; ) {
		const char *name = (const char *)prop + i;
		unsigned pin;
		int value;

		if (name[0] == '\0')
			break;

		pin = zx_pinctrl_pin_index(name);
		if (pin < 0 || pin >= ZX_PINCTRL_NUM_PINS) {
			dev_err(dev, "unknown pin '%s'\n", name);
			ret = -EINVAL;
			break;
		}

		value = (func == ZX_FUNC_GPIO) ?
			priv->gpio_mux[pin] :
			zx_pinctrl_func_value(func, pin);
		if (value < 0) {
			dev_err(dev, "function '%s' does not apply to '%s'\n",
				func_name, name);
			ret = -EINVAL;
			break;
		}

		ret = zx_pinctrl_set_mux(dev, pin, value);
		if (ret)
			break;

		i += strlen(name) + 1;
	}

	return ret;
}

static int zx_pinctrl_get_pins_count(struct udevice *dev)
{
	return ZX_PINCTRL_NUM_PINS;
}

static const char *zx_pinctrl_get_pin_name(struct udevice *dev,
					   unsigned selector)
{
	struct zx_pinctrl_priv *priv = dev_get_priv(dev);

	if (selector >= ZX_PINCTRL_NUM_PINS)
		return NULL;

	return priv->names[selector];
}

static int zx_pinctrl_get_functions_count(struct udevice *dev)
{
	return ZX_FUNC_COUNT;
}

static const char *zx_pinctrl_get_function_name(struct udevice *dev,
						unsigned selector)
{
	if (selector >= ZX_FUNC_COUNT)
		return NULL;

	return zx_func_names[selector];
}

/*
 * Current mux value of one pin, as the raw field (the "pinmux status"
 * command's get_pin_muxing op).  Decoding the value back to a function
 * name is ambiguous (the same field value means different functions on
 * different pins — e.g. 0 is the GPIO default on most pins but the
 * mdio/mdio-clr/wan select on others), so the raw value is reported;
 * it still shows the bring-up state (e.g. p2-10 = 2 after the GEPHY
 * mdio mux).
 */
static int zx_pinctrl_get_pin_muxing(struct udevice *dev, unsigned selector,
				     char *buf, int size)
{
	struct zx_pinctrl_priv *priv = dev_get_priv(dev);
	const struct zx_pin_data *d;
	u32 val;

	if (selector >= ZX_PINCTRL_NUM_PINS)
		return -EINVAL;

	d = &priv->pin_data[selector];
	val = (readl(priv->base + d->offset) >> d->shift) &
	      GENMASK(d->width - 1, 0);

	snprintf(buf, size, "%u", val);

	return 0;
}

static const struct pinctrl_ops zx_pinctrl_ops = {
	.get_pins_count		= zx_pinctrl_get_pins_count,
	.get_pin_name		= zx_pinctrl_get_pin_name,
	.get_functions_count	= zx_pinctrl_get_functions_count,
	.get_function_name	= zx_pinctrl_get_function_name,
	.get_pin_muxing		= zx_pinctrl_get_pin_muxing,
	.pinmux_set		= zx_pinctrl_pinmux_set,
	.gpio_request_enable	= zx_pinctrl_gpio_request_enable,
	.set_state		= zx_pinctrl_set_state,
};

static int zx_pinctrl_build_tables(struct zx_pinctrl_priv *priv)
{
	unsigned bank, range_index, entry, pin, index = 0;
	unsigned b, line;

	for (range_index = 0;
	     range_index < ARRAY_SIZE(zx_gpio_mux_ranges); range_index++) {
		const struct zx_gpio_mux_range *range =
			&zx_gpio_mux_ranges[range_index];

		for (pin = range->start; pin < range->start + range->count;
		     pin++) {
			if (pin >= ZX_PINCTRL_NUM_PINS)
				return -EINVAL;
			priv->gpio_mux[pin] = range->value;
		}
	}

	for (bank = 0; bank < ARRAY_SIZE(zx_bank_pins); bank++) {
		unsigned shift = 0;

		for (range_index = 0;
		     range_index < zx_mux_range_counts[bank];
		     range_index++) {
			const struct zx_mux_range *range =
				&zx_mux_ranges[bank][range_index];

			for (entry = 0; entry < range->count;
			     entry++, index++) {
				if (index >= ZX_PINCTRL_NUM_PINS)
					return -EINVAL;
				priv->pin_data[index].offset = bank * 4;
				priv->pin_data[index].shift =
					shift + entry * range->width;
				priv->pin_data[index].width = range->width;
			}
			shift += range->count * range->width;
		}
		if (shift > 32)
			return -EINVAL;
	}

	if (index != ZX_PINCTRL_NUM_PINS)
		return -EINVAL;

	/* pin names "pX-Y" */
	index = 0;
	for (b = 0; b < ARRAY_SIZE(zx_bank_pins); b++) {
		for (line = 0; line < zx_bank_pins[b]; line++) {
			snprintf(priv->names[index], sizeof(priv->names[index]),
				 "p%u-%u", b, line);
			index++;
		}
	}

	return 0;
}

static int zx_pinctrl_ofdata_to_platdata(struct udevice *dev)
{
	struct zx_pinctrl_priv *priv = dev_get_priv(dev);
	fdt_addr_t addr = dev_read_addr(dev);

	if (addr == FDT_ADDR_T_NONE)
		return -EINVAL;

	priv->base = (void __iomem *)addr;

	return zx_pinctrl_build_tables(priv);
}

static const struct udevice_id zx_pinctrl_ids[] = {
	{ .compatible = "zte,zx-pinctrl" },
	{ .compatible = "zte,zx279133-pinctrl" },
	{ /* sentinel */ }
};

U_BOOT_DRIVER(zx_pinctrl) = {
	.name		= "zx_pinctrl",
	.id		= UCLASS_PINCTRL,
	.of_match	= zx_pinctrl_ids,
	.ops		= &zx_pinctrl_ops,
	.of_to_plat = zx_pinctrl_ofdata_to_platdata,
	.priv_auto = sizeof(struct zx_pinctrl_priv),
};