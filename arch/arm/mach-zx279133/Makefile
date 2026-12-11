# SPDX-License-Identifier: GPL-2.0+
#
# ZTE ZX279133 (Sanechips) SoC machine support
#

obj-$(CONFIG_ARCH_ZX279133) += zx279133.o board_info.o

# SPL: the NAND image loader (BL31 + U-Boot proper) + the boot-device
# marker + dram_init (rockchip pattern: obj-spl- is consumed only by the
# SPL-phase build of this directory).
obj-spl-$(CONFIG_SPL) += spl.o
obj-$(CONFIG_XPL_BUILD) += $(obj-spl-y)
