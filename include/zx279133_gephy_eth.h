/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * ZTE ZX279133 built-in GEPHY Ethernet driver interface
 * (drivers/net/zx279133_eth.c).
 *
 * Only the boot-time auto-port-selection hook is exported; the rest of
 * the driver interface stays private to drivers/net/.
 */
#ifndef __ZX279133_GEPHY_ETH_H
#define __ZX279133_GEPHY_ETH_H

/**
 * zx_gephy_autoport_select() - boot-time automatic port selection
 *
 * Called from board_late_init(): probes MDIO0 (running the GEPHY
 * bring-up), polls the built-in GEPHY ports for the first link-up and
 * exports it as 'ethprime', which eth_initialize() consumes -- that
 * port becomes the active device, 'ethact' is synced to it, and the
 * 'Net:' line marks it [PRIME].  Devices without a 'zxic,mac-id'
 * property (the 2.5G WAN port) are skipped -- WAN bring-up is manual
 * ('zx2500b up').  Set the 'zx_autop' environment variable to "0" to
 * disable the scan.
 *
 * Return: 0 on success (a port selected, or the scan disabled),
 *         -ENOLINK if no port came up within the poll window,
 *         -EIO if MDIO0 could not be probed.
 */
int zx_gephy_autoport_select(void);

#endif /* __ZX279133_GEPHY_ETH_H */