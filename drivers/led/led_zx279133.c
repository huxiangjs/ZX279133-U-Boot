// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE ZX279133 board LED driver (vendor "zxic,zx-leds").
 *
 * The vendor firmware is a single image for a family of boards, so the
 * device tree carries several "zxic,zx-leds" container nodes (leds,
 * leds_2, leds_5).  Each container lists the board VIDs it applies to
 * (vid_list / sky_valied_vid) and a set of LED child nodes.  At boot
 * the vendor picks the container whose VID list contains the board VID
 * and drives every LED to its default-state.
 *
 * This driver mirrors that behaviour on top of the standard gpio_led
 * driver so the LEDs are first-class LED uclass devices:
 *
 *   - bind():  match the board VID (zx_board_info_get()->board_info_id)
 *     against this container's sky_valied_vid list; for the matching
 *     container create one gpio_led child device per LED node (the node
 *     name becomes the device label).  Non-matching containers create no
 *     children and stay idle.  This is the same parent-creates-children
 *     pattern the gpio_led driver uses for a "gpio-leds" node, just
 *     VID-gated. zx_board_info_get() lazily initialises from the DT, so
 *     it is safe to call this early (bind runs during the DM scan).
 *
 *   - probe(): drive each LED child to its DT default-state ("on" ->
 *     LEDST_ON, else LEDST_OFF).  device_probe() on a child is
 *     idempotent, and the parent is flagged activated before its own
 *     probe runs, so the child's parent-probe is a no-op (no re-entrancy).
 *
 * With the children in place the standard "led list" / "led <name>
 * on|off|toggle" commands work; the GPIO polarity comes from the DT
 * gpios flag cell (GPIO_ACTIVE_LOW) and is handled by dm_gpio.
 *
 * The vendor's private "lan_led" pin-mux (the pmx property and the
 * lan_led0-3 functions on p4-6..p4-9) is deliberately not reproduced:
 * the LED pins are driven as plain GPIOs here, which is all the
 * default-state set plus the manual led command need.  See AGENTS.md /
 * RE_findings.md section 16.D.
 */

#include <errno.h>
#include <linux/types.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <asm/global_data.h>
#include <dm.h>
#include <dm/lists.h>
#include <dm/read.h>
#include <dm/device-internal.h>
#include <dm/device_compat.h>
#include <fdtdec.h>
#include <led.h>
#include <log.h>
#include <string.h>
#include <zx279133_board.h>

#define ZX_LEDS_MAX		16

/*
 * VID match: this container applies iff its sky_valied_vid list contains
 * the board VID.  fdtdec_get_int_array_count() returns the element count
 * actually read (min of the request and the property length), or a
 * negative errno when the property is absent.  ofnode_read_u32_array()
 * cannot be used here: it demands the full requested cell count and fails
 * on a shorter property, which would make every container look list-less.
 */
static int zx_leds_vid_matched(struct udevice *dev)
{
	const struct zx_board_info *board;
	ofnode parent = dev_ofnode(dev);
	ofnode vid_list;
	u32 vid_array[ZX_LEDS_MAX];
	u32 board_vid;
	int count = -1, i;

	board = zx_board_info_get();
	board_vid = board ? board->board_info_id : 0;

	vid_list = ofnode_find_subnode(parent, "vid_list");
	if (ofnode_valid(vid_list)) {
		count = fdtdec_get_int_array_count(gd->fdt_blob,
						   ofnode_to_offset(vid_list),
						   "sky_valied_vid", vid_array,
						   ZX_LEDS_MAX);
		for (i = 0; i < count; i++) {
			if (vid_array[i] == board_vid)
				return 1;
		}
	}

	/*
	 * No list to match against and the board VID itself is unknown: the
	 * vendor falls back to "use the first container".  board_vid is
	 * always readable on this SoC, so this is belt-and-braces.
	 */
	if (count <= 0 && board_vid == 0)
		return 1;

	return 0;
}

/*
 * bind(): create one gpio_led child per LED node — but only for the
 * VID-matched container.  The child carries the node name as its label,
 * so "led list" shows it and "led <name> ..." controls it.  Mirrors the
 * gpio_led driver's own bind(), VID-gated; a leaf LED node has no
 * subnodes, so the gpio_led bind recursing into it is a no-op.
 */
static int zx_leds_bind(struct udevice *parent)
{
	ofnode node;
	int ret;

	if (!zx_leds_vid_matched(parent))
		return 0;	/* non-matching container: no children, idle */

	dev_for_each_subnode(node, parent) {
		struct led_uc_plat *uc_plat;
		struct udevice *cdev;
		const char *label;

		if (!strcmp(ofnode_get_name(node), "vid_list"))
			continue;

		label = ofnode_read_string(node, "label");
		if (!label)
			label = ofnode_get_name(node);

		ret = device_bind_driver_to_node(parent, "gpio_led",
						 ofnode_get_name(node),
						 node, &cdev);
		if (ret)
			return ret;
		uc_plat = dev_get_uclass_plat(cdev);
		uc_plat->label = label;
	}

	return 0;
}

/*
 * probe(): drive each LED child to its DT default-state.  The children
 * were created in bind(); device_probe() here is idempotent and ensures
 * the GPIO is requested before led_set_state() runs.  A single bad LED
 * is not fatal — the others are still driven.
 */
static int zx_leds_probe(struct udevice *dev)
{
	ofnode node;

	if (!zx_leds_vid_matched(dev))
		return 0;

	dev_for_each_subnode(node, dev) {
		struct udevice *cdev;
		const char *state_str;
		int ret;

		if (!strcmp(ofnode_get_name(node), "vid_list"))
			continue;

		if (device_find_child_by_name(dev, ofnode_get_name(node),
					      &cdev))
			continue;	/* child not created — shouldn't happen */

		ret = device_probe(cdev);
		if (ret)
			dev_warn(dev, "LED '%s' probe failed: %d\n",
				 ofnode_get_name(node), ret);

		state_str = ofnode_read_string(node, "default-state");
		ret = led_set_state(cdev,
			      (state_str && !strcmp(state_str, "on")) ?
			      LEDST_ON : LEDST_OFF);
		if (ret)
			dev_warn(dev, "LED '%s' default-state failed: %d\n",
				 ofnode_get_name(node), ret);
	}

	return 0;
}

static const struct udevice_id zx_leds_ids[] = {
	{ .compatible = "zxic,zx-leds" },
	{ }
};

U_BOOT_DRIVER(zx_leds) = {
	.name	= "zx279133_leds",
	.id	= UCLASS_LED,
	.of_match = zx_leds_ids,
	.bind	= zx_leds_bind,
	.probe	= zx_leds_probe,
};