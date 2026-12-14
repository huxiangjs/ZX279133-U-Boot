// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE ZX279133 GPIO controller driver
 *
 * Five 16-line banks at 0x10d10000 + bank * 0x40 (vendor DTB
 * "zte,zx-gpio"; mainline reference drivers/gpio/gpio-zx279133.c).
 *
 * Register map (16-bit accesses, per the mainline driver):
 *   +0x00  DIR     bit = 1: output, 0: input
 *   +0x14  DATA    input sample / output latch
 *   +0x18  SET     write BIT(n) to drive the line high
 *   +0x1c  CLEAR   write BIT(n) to drive the line low
 *
 * The vendor's global GPIO numbering is (bank << 4) | line.  The DTS
 * lists the banks in address order with ngpios = <16>, so U-Boot's
 * gpio_renumber() assigns gpio_base = bank * 16 and the two number
 * spaces coincide — consumers can pass the vendor global number
 * straight to gpio_request().
 *
 * Interrupt support is omitted: U-Boot has no consumer for GPIO
 * interrupts on this SoC.
 */

#include <errno.h>
#include <linux/types.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <asm/global_data.h>
#include <dm.h>
#include <dm/pinctrl.h>
#include <asm/gpio.h>
#include <asm/io.h>

#define ZX_GPIO_DIR		0x00
#define ZX_GPIO_DATA		0x14
#define ZX_GPIO_SET		0x18
#define ZX_GPIO_CLEAR		0x1c
#define ZX_GPIO_LINES		16

struct zx_gpio_priv {
	void __iomem *base;
	/*
	 * Bank name for "gpio status" (gpio_get_bank_info -> uc_priv->
	 * bank_name).  Each instance is one 16-line bank; name it after
	 * its device sequence (gpio0..gpio4), matching the vendor global
	 * GPIO numbering (bank << 4 | line) and the DTS labels.
	 */
	char bank_name[8];
};

static int zx_gpio_get_value(struct udevice *dev, unsigned offset)
{
	struct zx_gpio_priv *priv = dev_get_priv(dev);

	return !!(readw(priv->base + ZX_GPIO_DATA) & BIT(offset));
}

static int zx_gpio_set_value(struct udevice *dev, unsigned offset, int value)
{
	struct zx_gpio_priv *priv = dev_get_priv(dev);

	writew(BIT(offset),
	       priv->base + (value ? ZX_GPIO_SET : ZX_GPIO_CLEAR));

	return 0;
}

static int zx_gpio_dir_input(struct udevice *dev, unsigned offset)
{
	struct zx_gpio_priv *priv = dev_get_priv(dev);

	writew(readw(priv->base + ZX_GPIO_DIR) & ~BIT(offset),
	       priv->base + ZX_GPIO_DIR);

	return 0;
}

static int zx_gpio_dir_output(struct udevice *dev, unsigned offset,
			      int value)
{
	struct zx_gpio_priv *priv = dev_get_priv(dev);

	/* Latch the requested level before enabling the output driver,
	 * matching the mainline driver's direction_output order.
	 */
	zx_gpio_set_value(dev, offset, value);
	writew(readw(priv->base + ZX_GPIO_DIR) | BIT(offset),
	       priv->base + ZX_GPIO_DIR);

	return 0;
}

/*
 * Report the line's direction as a GPIO function so the "gpio status"
 * command can show input/output (and the value) per pin.  Without this
 * op the uclass falls back to GPIOF_UNKNOWN and the command prints a
 * bare "unknown" with no direction or value.  The DIR register is the
 * single source of truth (bit = 1: output, 0: input).
 */
static int zx_gpio_get_function(struct udevice *dev, unsigned offset)
{
	struct zx_gpio_priv *priv = dev_get_priv(dev);

	return (readw(priv->base + ZX_GPIO_DIR) & BIT(offset)) ?
	       GPIOF_OUTPUT : GPIOF_INPUT;
}

static const struct dm_gpio_ops zx_gpio_ops = {
	.request		= pinctrl_gpio_request,
	.direction_input	= zx_gpio_dir_input,
	.direction_output	= zx_gpio_dir_output,
	.get_value		= zx_gpio_get_value,
	.set_value		= zx_gpio_set_value,
	.get_function		= zx_gpio_get_function,
	.xlate			= gpio_xlate_offs_flags,
};

static int zx_gpio_ofdata_to_platdata(struct udevice *dev)
{
	struct zx_gpio_priv *priv = dev_get_priv(dev);
	struct gpio_dev_priv *uc_priv = dev_get_uclass_priv(dev);
	fdt_addr_t addr = dev_read_addr(dev);
	int ngpios;

	if (addr == FDT_ADDR_T_NONE)
		return -EINVAL;

	/* The board mem_map is an identity mapping (virt == phys), the
	 * same convention the other ZX279133 drivers use.
	 */
	priv->base = (void __iomem *)addr;

	ngpios = dev_read_u32_default(dev, "ngpios", ZX_GPIO_LINES);
	if (ngpios <= 0 || ngpios > ZX_GPIO_LINES)
		return -EINVAL;

	uc_priv->gpio_count = ngpios;

	/* Name the bank (gpio0..gpio4) so "gpio status -a" can print a
	 * "Bank gpioN:" header per controller instead of one undivided
	 * list.  The device sequence matches the DTS bank order, which is
	 * also the vendor global-GPIO bank number (bank << 4 | line).
	 */
	snprintf(priv->bank_name, sizeof(priv->bank_name), "gpio%d",
		 dev_seq(dev));
	uc_priv->bank_name = priv->bank_name;

	return 0;
}

static const struct udevice_id zx_gpio_ids[] = {
	{ .compatible = "zte,zx-gpio" },
	{ .compatible = "zte,zx279133-gpio" },
	{ /* sentinel */ }
};

U_BOOT_DRIVER(zx_gpio) = {
	.name		= "zx_gpio",
	.id		= UCLASS_GPIO,
	.of_match	= zx_gpio_ids,
	.ops		= &zx_gpio_ops,
	.of_to_plat = zx_gpio_ofdata_to_platdata,
	.priv_auto = sizeof(struct zx_gpio_priv),
};