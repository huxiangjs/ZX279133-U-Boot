/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Public interface of the 2.5G WAN driver (zx279133_2500b.c: XMAC0 +
 * uni-serdes + external RTL8221B), for the built-in GEPHY GE driver's
 * port-selection (autoport) command.
 *
 * The autoport command scans the three built-in 1000BASE-X GEPHY ports
 * for the first link-up; when none of them is cabled it falls back to
 * the 2.5G WAN port.  Unlike the GEPHY ports — whose link is a cheap
 * MDIO register read — the WAN line link only exists after the
 * serdes/PHY bring-up, so the check is handed to this driver.
 */

#ifndef __ZX279133_2500B_H
#define __ZX279133_2500B_H

/*
 * Bring up the 2.5G WAN port and report its line-link state.  The
 * bring-up is idempotent (the driver's global up-guard turns a re-run
 * into a no-op), and the RTL8221B init inside it already polls the
 * real-time link register until the link bit sets, so the returned
 * state is settled — no extra polling needed here.
 *
 * Returns: 1 = link up, 0 = no link, <0 = bring-up / MDIO read error.
 */
int zx2500b_wan_link_up(void);

#endif /* __ZX279133_2500B_H */