/* SPDX-License-Identifier: GPL-2.0 */

/*
 * ZTE ZX279133 NPPT PPU (packet processing unit) factory microcode.
 *
 * This is the board's factory PPU program (mcode_133, taken from the
 * vendor rootfs /etc/mcode/).  The bootrom / early CPU-net init only
 * loads a 23-word CPU->WAN stub; this full image implements the
 * complete routing pipeline so that CPU-originated frames are
 * processed by packet type and delivered to the GE MAC ports without
 * WAN rewrites.
 *
 * Layout (all big-endian u32 fields):
 *   offset 0    : magic 0xffffaaaa
 *   offset 8    : instruction count (12288)
 *   offset 12   : first executable instruction index (5166)
 *   offset 16   : instruction words (8 bytes each, high word first)
 *   tail        : tagged tables (PKT_TYPE / DUP / PORT_FLOW / VERSION)
 */

#ifndef _ZX279133_PPU_MCODE_H_
#define _ZX279133_PPU_MCODE_H_

#define ZX_PPU_MCODE_SIZE		103456

extern const u8 zx_ppu_mcode[ZX_PPU_MCODE_SIZE];

#endif /* _ZX279133_PPU_MCODE_H_ */
