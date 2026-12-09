/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * ZTE ZX279133 eFuse driver interface (drivers/misc/zx279133_efuse.c).
 *
 * U-Boot 2026.10 has an nvmem uclass but CONFIG_NVMEM is off in this
 * build, so the eFuse controller is a
 * UCLASS_MISC diagnostic device; this header exports the shadow read to
 * its consumers (the PVT driver's ttrim cell, the zx_efuse command).
 */
#ifndef __ZX279133_EFUSE_H
#define __ZX279133_EFUSE_H

#include <linux/types.h>

struct udevice;

/**
 * zx279133_efuse_read_buf() - read the eFuse OTP shadow
 *
 * @dev:	probed efuse device (UCLASS_MISC)
 * @offset:	shadow offset, 4-byte aligned
 * @buf:	destination buffer (len bytes)
 * @len:	transfer size, 4-byte aligned, offset + len <= 0x80
 * Return: 0 on success, -ve on error
 */
int zx279133_efuse_read_buf(struct udevice *dev, u32 offset, void *buf,
			    u32 len);

#endif /* __ZX279133_EFUSE_H */