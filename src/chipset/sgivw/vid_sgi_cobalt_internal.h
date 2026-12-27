/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Private interfaces shared by the Cobalt graphics front end and
 *          its GRM packet engine.
 *
 * Authors: Dmitry Borisov, <di.sean@protonmail.com>
 *
 *          Copyright 2024 Dmitry Borisov
 */
#pragma once

#include <86box/sgivw/sgi_cobalt.h>

/* Rendering engine aperture.  SGCOMP uses these parts of it:
     0x8000..0xBFF8 (2048 entries) and 0xC000..0xC1F8 (64 entries)
              page address tables; an entry holds the low 24 bits of the
              physical address XORed with the page number
     0xC010   descriptor/base register written by 0x230458: low 21 bits
              physical address, bit 26 control
     0x10000  write: packet page << 12 | flags (0x800 starts the engine);
              init 0xFFFFF040.  read: the page of the packet that finished,
              and (bits 23:12) the scanline in asGetScanline
     0x10008  doorbell, written 0x400
     0x10018  event status: low 7 bits plus a 0x40 acknowledge bit; the engine
              interrupt handler accepts bits 0x60000000 and writes 0 to clear.
              Bit 31 is the idle status read before a context switch, which
              the driver then clears by writing 0x7FFFFFFF
     0x1001C  status byte (bit 0 tested in the retrace handler)
     0x10020/0x10024  interrupt mask (0x60000000 / 0x00FFFFFF)
     0x185C0/0x185C8  shadow images of the packet page and flags, read when
              0x10000 reads back as zero
     0x18800  write-only value taken from the old RNode on a context switch
   The engine walks the in-memory 32-byte-slot descriptor chain from the slot in
   0x10000, clears bit 0 of each consumed descriptor and raises an interrupt. */
#define CO_GFX_CTRL_BASE        0x10000
#define CO_GFX_CTRL_SIZE        0x30
#define CO_GFX_REG_PKT          (0x00 / 4)   /* 0x10000 */
#define CO_GFX_REG_DOORBELL     (0x08 / 4)   /* 0x10008 */
#define CO_GFX_REG_EVENT        (0x18 / 4)   /* 0x10018 */
#define CO_GFX_REG_STATUS       (0x1C / 4)   /* 0x1001C */

#define CO_GFX_TLB1_BASE        0x8000
#define CO_GFX_TLB1_ENTRIES     (0x4000 / 8)
#define CO_GFX_TLB2_BASE        0xC000
#define CO_GFX_TLB2_ENTRIES     (0x200 / 8)
#define CO_GFX_REG_C010         0xC010
#define CO_GFX_SHADOW_BASE      0x185C0
#define CO_GFX_REG_18800        0x18800

#define CO_GFX_PKT_FLAG_GO      0x00000800
#define CO_GFX_DOORBELL_KICK    0x00000400
#define CO_GFX_EVENT_IRQ_BITS   0x60000000
#define CO_GFX_EVENT_IDLE       0x80000000

#ifdef ENABLE_COBALT_GFX_LOG
void cobalt_gfx_log(const char *fmt, ...);
#else
#    define cobalt_gfx_log(fmt, ...)
#endif

uint32_t
cobalt_gfx_pkt_win_ram(co_t *dev, uint32_t addr);

void
cobalt_gfx_start(co_t *dev, uint32_t page);

void cobalt_gfx_fifo_run(co_t *dev);
void cobalt_gfx_trace(co_t *dev, char kind, uint32_t slot, uint32_t value, uint32_t seq);

void
cobalt_gfx_complete(void *priv);
