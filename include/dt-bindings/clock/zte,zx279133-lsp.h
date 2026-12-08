/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * ZTE ZX279133 LSP clock IDs (drivers/clk/clk_zx279133.c)
 *
 * Used as the #clock-cells argument of the lsp_crm clock-controller
 * nodes.  Keep in sync with enum zx_clk_id in the driver.
 */
#ifndef __DT_BINDINGS_CLOCK_ZTE_ZX279133_LSP_H
#define __DT_BINDINGS_CLOCK_ZTE_ZX279133_LSP_H

/* LSP1 @ 0x14f00000 */
#define ZX_CLK_MDIO0_PCLK	0
#define ZX_CLK_MDIO0_WCLK	1
#define ZX_CLK_MDIO1_PCLK	2
#define ZX_CLK_MDIO1_WCLK	3
#define ZX_CLK_WDT0_PCLK	4
#define ZX_CLK_WDT0_WCLK	5
#define ZX_CLK_WDT1_PCLK	6
#define ZX_CLK_WDT1_WCLK	7
#define ZX_CLK_EFUSE_PCLK	8
#define ZX_CLK_EFUSE_WCLK	9
#define ZX_CLK_PWM_PCLK		10
#define ZX_CLK_PWM_WCLK		11

/* LSP0 @ 0x10d00000 */
#define ZX_CLK_UART0_PCLK	12
#define ZX_CLK_UART0_WCLK	13
#define ZX_CLK_SPIFC_PCLK	14
#define ZX_CLK_SPIFC_WCLK	15

/* LSP1 @ 0x14f00000 (appended; keeps the IDs above stable) */
#define ZX_CLK_I2C0_PCLK	16
#define ZX_CLK_I2C0_WCLK	17
#define ZX_CLK_I2C1_PCLK	18
#define ZX_CLK_I2C1_WCLK	19

#endif /* __DT_BINDINGS_CLOCK_ZTE_ZX279133_LSP_H */