// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE ZX279133 board - minimal bring-up.
 *
 * Device bring-up (UART, SFC, SPI NAND) is driven by the device tree and
 * the driver model, so no explicit board init is required here.  This
 * file exists to provide a home for board-specific code as it is added.
 */

#include <errno.h>
#include <linux/types.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <asm/global_data.h>
#include <init.h>
#include <nand.h>

int board_init(void)
{
	/*
	 * All hardware bring-up (UART clock, SFC clock/CS, ...) happens in
	 * the device-tree driven drivers; DDR was set up by the vendor
	 * first stage.  Nothing board-specific left to do.
	 */
	return 0;
}

/*
 * The SPI NAND is handled by the MTD (spinand) driver, which registers
 * the device through nand_register(); the legacy raw-NAND core has no
 * physical chip to initialize on this board.  board_nand_init() is the
 * legacy hook for that core — returning -ENOSYS simply declines it (it
 * is not on the SPI-NAND path anyway).  The environment falls back to
 * the built-in default because the NAND env partition is empty (bad
 * CRC), which matches the vendor board's behaviour.
 */
int board_nand_init(struct nand_chip *nand)
{
	return -ENOSYS;
}
