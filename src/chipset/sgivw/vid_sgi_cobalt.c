/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Cobalt Graphics Engine device emulation.
 *
 * Authors: Dmitry Borisov, <di.sean@protonmail.com>
 *
 *          Copyright 2024 Dmitry Borisov
 */
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <wchar.h>
#include <assert.h>
#define HAVE_STDARG_H
#include <86box/86box.h>
#include "cpu.h"
#include <86box/timer.h>
#include <86box/device.h>
#include <86box/io.h>
#include <86box/mem.h>
#include <86box/plat_unused.h>
#include <86box/chipset.h>

#include <86box/sgivw/sgi_cobalt.h>
#include <86box/sgivw/vid_sgi_arsenic.h>

#ifdef ENABLE_COBALT_GFX_LOG
int co_gfx_do_log = ENABLE_COBALT_GFX_LOG;

static void
cobalt_gfx_log(const char *fmt, ...)
{
    va_list ap;

    if (co_gfx_do_log) {
        va_start(ap, fmt);
        pclog_ex(fmt, ap);
        va_end(ap);
    }
}
#else
#    define cobalt_gfx_log(fmt, ...)
#endif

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
#define CO_GFX_EVENT_DONE       0x40000000
#define CO_GFX_EVENT_IDLE       0x80000000

static uint32_t
cobalt_gfx_pkt_win_ram(co_t *dev, uint32_t addr);

static void
cobalt_gfx_start(co_t *dev, uint32_t page);

static uint32_t
cobalt_gfx_slot_read32(co_t *dev, uint32_t slot)
{
    uint32_t ram = cobalt_gfx_pkt_win_ram(dev, 0x80000000u + (slot << 5));

    if (ram + 4 > (uint32_t) mem_ram_size())
        return 0;
    return mem_readl_phys(ram);
}

static void
cobalt_gfx_slot_write32(co_t *dev, uint32_t slot, uint32_t val)
{
    uint32_t ram = cobalt_gfx_pkt_win_ram(dev, 0x80000000u + (slot << 5));

    if (ram + 4 <= (uint32_t) mem_ram_size())
        mem_writel_phys(ram, val);
}

static uint32_t
cobalt_gfx_slot_word(co_t *dev, uint32_t slot, uint32_t byte_off)
{
    uint32_t ram = cobalt_gfx_pkt_win_ram(dev, 0x80000000u + (slot << 5) + byte_off);

    if (ram + 4 > (uint32_t) mem_ram_size())
        return 0;
    return mem_readl_phys(ram);
}

static uint32_t
cobalt_gfx_payload_word(co_t *dev, uint32_t slot, uint32_t idx)
{
    return cobalt_gfx_slot_word(dev, slot + 1 + (idx >> 3), (idx & 7u) * 4u);
}

static void
cobalt_gfx_tiled_pixel(co_t *dev, uint32_t pb, uint32_t wcols, uint32_t xb, uint32_t y, uint8_t col)
{
    uint32_t tile_idx = (y >> 7) * wcols + (xb >> 9);
    uint32_t tlb_idx = pb + tile_idx;
    uint32_t pfn, pa;

    if (tlb_idx >= 4096u)
        return;
    pfn = dev->gfx.grm_tlb[tlb_idx] & 0xFFFFFFu;
    if (!pfn)
        return;
    pa = (pfn << 12) + (y & 127u) * 512u + (xb & 511u);
    if (pa + 1u <= (uint32_t) mem_ram_size())
        mem_writeb_phys(pa, col);
}

static void
cobalt_gfx_screen_pixel(co_t *dev, int x, int y, uint8_t col)
{
    uint32_t dw = dev->gfx.grm_desc[2];
    uint32_t pb = dw ? (dw >> 21) : 16u;
    uint32_t wcols = dw ? ((dw >> 14) & 0x7Fu) : 2u;

    if (x < 0 || x >= 2048 || y < 0 || y >= 4096)
        return;
    if (!wcols || wcols > 32u)
        wcols = 2u;
    cobalt_gfx_tiled_pixel(dev, pb, wcols, (uint32_t) x, (uint32_t) y, col);
}

static float
cobalt_gfx_as_float(uint32_t u)
{
    float f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

static void
cobalt_gfx_fill_quad(co_t *dev, const float *vx, const float *vy, uint8_t col)
{
    float minx = vx[0], maxx = vx[0], miny = vy[0], maxy = vy[0];
    int x, y, x0, x1, y0, y1;
    int i;

    /* Only accept axis-aligned closed rectangle quads. */
    if (vx[0] != vx[3] || vx[1] != vx[2] || vy[0] != vy[1] || vy[2] != vy[3])
        return;

    for (i = 1; i < 4; i++) {
        if (vx[i] < minx) minx = vx[i];
        if (vx[i] > maxx) maxx = vx[i];
        if (vy[i] < miny) miny = vy[i];
        if (vy[i] > maxy) maxy = vy[i];
    }
    if (minx > 4096.0f || maxx < -1024.0f || miny > 4096.0f || maxy < -1024.0f)
        return;
    x0 = (int) minx; if (x0 < 0) x0 = 0;
    x1 = (int) maxx; if (x1 > 2048) x1 = 2048;
    y0 = (int) miny; if (y0 < 0) y0 = 0;
    y1 = (int) maxy; if (y1 > 4096) y1 = 4096;

    for (y = y0; y < y1; y++)
        for (x = x0; x < x1; x++)
            cobalt_gfx_screen_pixel(dev, x, y, col);
}

/* Track GRM stream-loaded page table and descriptor words using strict
   structural signatures (never writes guest memory). */
static void
cobalt_gfx_track_pages(co_t *dev, uint32_t slot, uint32_t desc)
{
    uint32_t nwords = ((desc >> 3) & 0x1FFu) * 8u;
    uint32_t i = 0;

    if (nwords > 4096u)
        nwords = 4096u;

    while (i < nwords) {
        uint32_t w = cobalt_gfx_payload_word(dev, slot, i);

        if ((w & 0xFF00FFFFu) == 0xD8000001u) {
            uint32_t d = (w >> 16) & 0xFFu;
            if (d > 0 && d < 64u && i + 1u < nwords) {
                uint32_t val = cobalt_gfx_payload_word(dev, slot, i + 1u);
                /* Descriptor words have page-base in bits 31:21; ignore all-zero junk. */
                if (val)
                    dev->gfx.grm_desc[d] = val;
            }
            i += 2u;
            continue;
        }

        if (w >= 0xD0000000u && w < 0xD8000000u) {
            uint32_t cnt = w & 0xFFFFu;
            uint32_t idx0 = ((w >> 16) & 0x3FFFu) - 0x1000u;
            if (cnt >= 1u && cnt <= 64u && i + cnt < nwords && idx0 < 4096u && idx0 + cnt <= 4096u) {
                uint32_t k, ok = 1;
                for (k = 0; k < cnt; k++) {
                    uint32_t v = cobalt_gfx_payload_word(dev, slot, i + 1u + k);
                    if (v < 0x100u || v >= 0x10000u) {
                        ok = 0;
                        break;
                    }
                }
                if (ok) {
                    for (k = 0; k < cnt; k++)
                        dev->gfx.grm_tlb[idx0 + k] = cobalt_gfx_payload_word(dev, slot, i + 1u + k);
                    i += cnt + 1u;
                    continue;
                }
            }
        }
        i++;
    }
}

/* Return the 64 KB tile geometry (pb, wcols) of a GRM surface tag.  Only
   code=2 (64 KB page) surfaces are handled by the 2D software paths. */
static int
cobalt_gfx_surf_geom(co_t *dev, uint32_t tag, uint32_t *pb, uint32_t *wcols)
{
    uint32_t descid = (tag >> 19) & 0x3Fu;
    uint32_t dw;

    if (!descid)
        descid = 2u;
    dw = dev->gfx.grm_desc[descid];
    if (dw && ((dw >> 10) & 7u) == 2u) {
        *pb = dw >> 21;
        *wcols = (dw >> 14) & 0x7Fu;
        if (!*wcols || *wcols > 32u)
            return 0;
        return 1;
    }
    if (descid == 2u) {
        *pb = dw ? (dw >> 21) : 16u;
        *wcols = dw ? ((dw >> 14) & 0x7Fu) : 2u;
        if (!*wcols || *wcols > 32u)
            *wcols = 2u;
        return 1;
    }
    return 0;
}

static int
cobalt_gfx_surf_read(co_t *dev, uint32_t pb, uint32_t wcols, int x, int y, uint8_t *out)
{
    uint32_t tlb_idx, pfn, pa;

    if (x < 0 || y < 0 || x >= (int) (wcols * 512u) || y >= 2048)
        return 0;
    tlb_idx = pb + (uint32_t) (y >> 7) * wcols + (uint32_t) (x >> 9);
    if (tlb_idx >= 4096u)
        return 0;
    pfn = dev->gfx.grm_tlb[tlb_idx] & 0xFFFFFFu;
    if (!pfn)
        return 0;
    pa = (pfn << 12) + (uint32_t) (y & 127) * 512u + (uint32_t) (x & 511);
    if ((uint64_t) pa >= (uint64_t) mem_ram_size())
        return 0;
    *out = mem_readb_phys(pa);
    return 1;
}

static void
cobalt_gfx_surf_write(co_t *dev, uint32_t pb, uint32_t wcols, int x, int y, uint8_t col)
{
    if (x < 0 || y < 0 || x >= (int) (wcols * 512u) || y >= 2048)
        return;
    cobalt_gfx_tiled_pixel(dev, pb, wcols, (uint32_t) x, (uint32_t) y, col);
}

static int
cobalt_gfx_f2i(uint32_t u)
{
    float f = cobalt_gfx_as_float(u);
    return (int) (f >= 0.0f ? f + 0.5f : f - 0.5f);
}

/* Emit a 4-vertex 0x18A33068 textured/blit quad.  In SGCODD's coordinate
   model the first pair is the destination (dstX,dstY) and the second pair is
   the source (srcX,srcY), both on GRM surfaces (commonly the shared heap
   surface descriptor 2). */
/* Execute a 4-vertex 0x18A33068 glyph-cache text quad (SGCODD mode
   0x66000000 via 0x91EA2040).  Plain 0x62000000 copies are left unhandled
   for now: their source texture binding is not fully decoded and blindly
   copying them from the shared heap overwrites visible windows. */
static void
cobalt_gfx_exec_quad68(co_t *dev)
{
    uint32_t pb_d, wc_d, pb_s, wc_s;
    int dx0, dy0, dx1, dy2, sx0, sy0, w, h, xx, yy;
    int ox = (int) (dev->gfx.grm_origin & 0xFFFFu);
    int oy = (int) ((dev->gfx.grm_origin >> 16) & 0xFFFFu);
    uint8_t col;

    if (dev->gfx.grm_src_mode != 0x66000000u)
        return;

    dx0 = cobalt_gfx_f2i(dev->gfx.grm_qu[0][0]) + ox;
    dy0 = cobalt_gfx_f2i(dev->gfx.grm_qu[0][1]) + oy;
    dx1 = cobalt_gfx_f2i(dev->gfx.grm_qu[1][0]) + ox;
    dy2 = cobalt_gfx_f2i(dev->gfx.grm_qu[2][1]) + oy;
    sx0 = cobalt_gfx_f2i(dev->gfx.grm_qu[0][2]);
    sy0 = cobalt_gfx_f2i(dev->gfx.grm_qu[0][3]);

    w = dx1 - dx0;
    h = dy2 - dy0;
    if (w <= 0 || h <= 0 || w > 256 || h > 256)
        return;

    if (!cobalt_gfx_surf_geom(dev, dev->gfx.grm_tag_dst, &pb_d, &wc_d))
        return;
    if (!cobalt_gfx_surf_geom(dev, dev->gfx.grm_tag_src, &pb_s, &wc_s)) {
        pb_s = pb_d;
        wc_s = wc_d;
    }

    /* Cache pixels are non-zero on glyph strokes and zero on background;
       draw strokes in color 1's index field (bits 15:8). */
    col = (uint8_t) ((dev->gfx.grm_color1 >> 8) & 0xFFu);
    for (yy = 0; yy < h; yy++)
        for (xx = 0; xx < w; xx++) {
            uint8_t v = 0;
            if (cobalt_gfx_surf_read(dev, pb_s, wc_s, sx0 + xx, sy0 + yy, &v) && v)
                cobalt_gfx_surf_write(dev, pb_d, wc_d, dx0 + xx, dy0 + yy, col);
        }
}

static void
cobalt_gfx_exec_seg60(co_t *dev)
{
    uint32_t pb_d, wc_d, w, i;
    int ox = (int) (dev->gfx.grm_origin & 0xFFFFu);
    int oy = (int) ((dev->gfx.grm_origin >> 16) & 0xFFFFu);
    int x0 = (int) (dev->gfx.grm_vx[0] >= 0.0f ? dev->gfx.grm_vx[0] + 0.5f : dev->gfx.grm_vx[0] - 0.5f) + ox;
    int y0 = (int) (dev->gfx.grm_vy[0] >= 0.0f ? dev->gfx.grm_vy[0] + 0.5f : dev->gfx.grm_vy[0] - 0.5f) + oy;
    int x1 = (int) (dev->gfx.grm_vx[1] >= 0.0f ? dev->gfx.grm_vx[1] + 0.5f : dev->gfx.grm_vx[1] - 0.5f) + ox;
    int y1 = (int) (dev->gfx.grm_vy[1] >= 0.0f ? dev->gfx.grm_vy[1] + 0.5f : dev->gfx.grm_vy[1] - 0.5f) + oy;
    int xa, xb;

    if (y0 != y1 || !cobalt_gfx_surf_geom(dev, dev->gfx.grm_tag_dst, &pb_d, &wc_d))
        return;
    xa = (x0 < x1) ? x0 : x1;
    xb = (x0 < x1) ? x1 : x0;
    w = (uint32_t) (xb - xa);
    if (!w || w > 1024u)
        return;

    /* SGCODD uses mode 0x2000 as transparent 1bpp text (bit=1 in color1,
       bit=0 left untouched), and other 0xA000-style modes write both bits
       with color0 on mask=1 and color1 on mask=0. */
    if (dev->gfx.grm_mode == 0x2000u) {
        for (i = 0; i < w; i++)
            if ((dev->gfx.grm_mask >> i) & 1u)
                cobalt_gfx_surf_write(dev, pb_d, wc_d, xa + (int) i, y0, (uint8_t) (dev->gfx.grm_color1 & 0xFFu));
    } else {
        for (i = 0; i < w; i++) {
            uint8_t col = ((dev->gfx.grm_mask >> i) & 1u) ?
                          (uint8_t) (dev->gfx.grm_color0 & 0xFFu) : (uint8_t) (dev->gfx.grm_color1 & 0xFFu);
            cobalt_gfx_surf_write(dev, pb_d, wc_d, xa + (int) i, y0, col);
        }
    }
}

/* Sequential 2D GRM interpreter for freshly dispatched user packets.  Only
   recognized opcodes from an explicit table are decoded; on any unknown word
   the packet is left unparsed rather than risking misaligned fake commands.
   Surface, color, mask and origin state persists across packets. */
static void
cobalt_gfx_exec_user(co_t *dev, uint32_t slot, uint32_t desc)
{
    uint32_t nwords = ((desc >> 3) & 0x1FFu) * 8u;
    uint32_t i = 0;

    if (nwords > 4096u)
        nwords = 4096u;

    while (i < nwords) {
        uint32_t w = cobalt_gfx_payload_word(dev, slot, i);
        uint32_t np = 0xFFFFFFFFu;

        if (w == 0u) {
            i++;
            continue;
        }
        if ((w & 0xFF00FFFFu) == 0xD8000001u)
            np = 1u;
        else if (w >= 0xD0000000u && w < 0xD8000000u) {
            uint32_t cnt = w & 0xFFFFu;
            if (cnt >= 1u && cnt <= 64u && i + cnt < nwords)
                np = cnt;
        } else switch (w) {
            case 0x97000040u: np = 2u; break; /* link header */
            case 0x98804000u: np = 0u; break;
            case 0x91AA0020u:
            case 0x80003020u:
            case 0x9845B020u:
            case 0x18002020u:
            case 0x04640020u: np = 1u; break;
            case 0x91CA1020u:
            case 0x92CA9020u: np = 1u; break;
            case 0x924A5040u:
            case 0x91EA2040u:
            case 0x04230040u:
            case 0x04A42040u:
            case 0x84E44040u: np = 2u; break;
            case 0x93CC0080u: np = 4u; break;
            case 0x99CE00A0u: np = 5u; break;
            case 0x18E84020u: np = 1u; break;
            case 0x04841020u: np = 1u; break;
            /* 0x98250160 spans 12 parameter dwords (type word, up to 10 clip
               slots with count+skip=10, and a zero terminator), followed by
               0x9845B020.  Unused clip slots hold stale buffer data. */
            case 0x98250160u: np = 12u; break;
            case 0x18A33060u: np = 2u; break;
            case 0x18A33068u: np = 4u; break;
            default: break;
        }

        if (np == 0xFFFFFFFFu || i + np >= nwords)
            break;

        if (w == 0x99CE00A0u) {
            uint32_t p[5], dw, pb, wcols, y0, c0, y1, c1, c, y, lane;

            for (lane = 0; lane < 5u; lane++)
                p[lane] = cobalt_gfx_payload_word(dev, slot, i + 1u + lane);
            dev->gfx.grm_solid_active = 0;
            dev->gfx.grm_nverts = 0;
            dev->gfx.grm_nqverts = 0;

            dw = (p[0] < 64u) ? dev->gfx.grm_desc[p[0]] : 0;
            if (dw) {
                pb = dw >> 21;
                wcols = (dw >> 14) & 0x7Fu;
                y0 = (p[3] >> 16) & 0xFFFFu;
                c0 = p[3] & 0xFFFFu;
                y1 = (p[4] >> 16) & 0xFFFFu;
                c1 = p[4] & 0xFFFFu;
                if (wcols && wcols <= 32u && y0 <= y1 && c0 <= c1 &&
                    (y1 - y0) < 4096u && (c1 - c0) < 256u && y1 < 4096u) {
                    for (c = c0; c <= c1; c++) {
                        uint32_t xb0 = c * 32u;
                        for (lane = 0; lane < 32u; lane++) {
                            if (!((p[1] >> lane) & 1u))
                                continue;
                            for (y = y0; y <= y1; y++)
                                cobalt_gfx_tiled_pixel(dev, pb, wcols, xb0 + lane, y, (uint8_t) (p[2] & 0xFFu));
                        }
                    }
                }
            }
        } else if (w == 0x91AA0020u) {
            dev->gfx.grm_tag_dst = cobalt_gfx_payload_word(dev, slot, i + 1u);
        } else if (w == 0x93CC0080u) {
            dev->gfx.grm_tag_src = cobalt_gfx_payload_word(dev, slot, i + 1u);
        } else if (w == 0x80003020u) {
            dev->gfx.grm_mode = cobalt_gfx_payload_word(dev, slot, i + 1u);
        } else if (w == 0x91EA2040u) {
            dev->gfx.grm_src_mode = cobalt_gfx_payload_word(dev, slot, i + 1u);
        } else if (w == 0x91CA1020u) {
            dev->gfx.grm_color0 = cobalt_gfx_payload_word(dev, slot, i + 1u) & 0xFFu;
            dev->gfx.grm_solid_active = 0;
            dev->gfx.grm_nverts = 0;
        } else if (w == 0x18E84020u) {
            dev->gfx.grm_color1 = cobalt_gfx_payload_word(dev, slot, i + 1u);
            dev->gfx.grm_solid_active = 1;
            dev->gfx.grm_nverts = 0;
        } else if (w == 0x18002020u) {
            dev->gfx.grm_draw_cmd = cobalt_gfx_payload_word(dev, slot, i + 1u);
            dev->gfx.grm_nverts = 0;
            dev->gfx.grm_nqverts = 0;
        } else if (w == 0x04841020u) {
            dev->gfx.grm_mask = cobalt_gfx_payload_word(dev, slot, i + 1u);
            dev->gfx.grm_solid_active = 0;
            dev->gfx.grm_nverts = 0;
        } else if (w == 0x04640020u) {
            dev->gfx.grm_mask_ctl = cobalt_gfx_payload_word(dev, slot, i + 1u);
        } else if (w == 0x9845B020u) {
            dev->gfx.grm_origin = cobalt_gfx_payload_word(dev, slot, i + 1u);
        } else if (w == 0x18A33060u) {
            if (dev->gfx.grm_draw_cmd == 0x20008000u) {
                if (dev->gfx.grm_nverts < 4u) {
                    dev->gfx.grm_vx[dev->gfx.grm_nverts] = cobalt_gfx_as_float(cobalt_gfx_payload_word(dev, slot, i + 1u));
                    dev->gfx.grm_vy[dev->gfx.grm_nverts] = cobalt_gfx_as_float(cobalt_gfx_payload_word(dev, slot, i + 2u));
                    dev->gfx.grm_nverts++;
                }
                if (dev->gfx.grm_nverts == 2u) {
                    cobalt_gfx_exec_seg60(dev);
                    dev->gfx.grm_nverts = 0;
                }
            } else if (dev->gfx.grm_solid_active) {
                if (dev->gfx.grm_nverts < 4u) {
                    dev->gfx.grm_vx[dev->gfx.grm_nverts] = cobalt_gfx_as_float(cobalt_gfx_payload_word(dev, slot, i + 1u));
                    dev->gfx.grm_vy[dev->gfx.grm_nverts] = cobalt_gfx_as_float(cobalt_gfx_payload_word(dev, slot, i + 2u));
                    dev->gfx.grm_nverts++;
                    if (dev->gfx.grm_nverts == 4u) {
                        cobalt_gfx_fill_quad(dev, dev->gfx.grm_vx, dev->gfx.grm_vy, (uint8_t) (dev->gfx.grm_color1 & 0xFFu));
                        dev->gfx.grm_nverts = 0;
                    }
                }
            }
        } else if (w == 0x18A33068u) {
            uint32_t lane;
            dev->gfx.grm_solid_active = 0;
            if (dev->gfx.grm_nqverts < 4u) {
                for (lane = 0; lane < 4u; lane++)
                    dev->gfx.grm_qu[dev->gfx.grm_nqverts][lane] = cobalt_gfx_payload_word(dev, slot, i + 1u + lane);
                dev->gfx.grm_nqverts++;
                if (dev->gfx.grm_nqverts == 4u) {
                    cobalt_gfx_exec_quad68(dev);
                    dev->gfx.grm_nqverts = 0;
                }
            }
        }

        i += np + 1u;
    }
}

static void
cobalt_gfx_complete(void *priv)
{
    co_t *dev = priv;
    uint32_t slot = dev->gfx.pkt_page;
    uint32_t last_user = 0;
    uint32_t last_desc = 0;
    int count = 0;

    while (count < 512) {
        uint32_t desc = cobalt_gfx_slot_read32(dev, slot);
        uint32_t next;

        if (!(desc & 1) || slot == 0 || slot >= 0x80000)
            break;

        next = desc >> 12;
        /* User GRM packet descriptors carry a shadow copy of the pending word
           at +8; context-chain link nodes do not.  Only user packet progress
           updates the engine progress shadow (0x185C8). */
        if (cobalt_gfx_slot_word(dev, slot, 8) == (desc | 1u))
            last_user = slot;

        cobalt_gfx_track_pages(dev, slot, desc);
        if (cobalt_gfx_slot_word(dev, slot, 8) == (desc | 1u)) {
            uint32_t seq = cobalt_gfx_slot_word(dev, slot, 12);
            if (dev->gfx.last_draw_seq == 0xFFFFFFFFu ||
                (int32_t) (seq - dev->gfx.last_draw_seq) > 0) {
                dev->gfx.last_draw_seq = seq;
                cobalt_gfx_exec_user(dev, slot, desc);
            }
        }

        last_desc = desc;

        /* Clear the pending bit in the in-memory descriptor; SGCOMP spins on it. */
        cobalt_gfx_slot_write32(dev, slot, desc & ~1u);
        count++;

        cobalt_gfx_log("CO: GFX chain slot=%05X desc=%08X next=%05X\n",
                       slot, desc, next);

        if (next == slot || next == 0 || next >= 0x80000)
            break;

        slot = next;
    }

    if (count >= 512 && (cobalt_gfx_slot_read32(dev, slot) & 1)) {
        dev->gfx.pkt_page = slot;
        timer_set_delay_u64(&dev->gfx.complete_timer, TIMER_USEC * 20);
        return;
    }

    dev->gfx.busy = 0;
    dev->gfx.pkt_page = slot;
    dev->gfx.ctrl[CO_GFX_REG_PKT] = (slot << 12) | 0x400;

    if (dev->gfx.kick_pending) {
        dev->gfx.kick_pending = 0;
        if (count == 0) {
            cobalt_gfx_start(dev, slot);
            return;
        }
    }

    if (!count)
        return;

    /* When user work ran, point 0x185C8 at the last user descriptor so the DPC
       records its sequence word (+0xC) and resets the idle counter; otherwise
       leave 0x185C8 at zero so the DPC counts an idle completion. */
    dev->gfx.shadow[0] = 0;
    dev->gfx.shadow[2] = last_user ? (last_user << 12) : 0;
    /* Fence descriptors (bit 1 set, e.g. flags 3 or 7 from _DrvSynchronize) wake
       the 0x8 completion event (RNode+0x560), which the DPC signals only when
       interrupt status bit 0x40000000 is present. */
    dev->gfx.ctrl[CO_GFX_REG_EVENT] |= (last_desc & 0x2) ? 0x60000000 : 0x20000000;

    ioapic_intin_irq(VW_CO_APIC_RE, 1, 1);
}

static void
cobalt_gfx_start(co_t *dev, uint32_t page)
{
    if (dev->gfx.busy) {
        dev->gfx.kick_pending = 1;
        cobalt_gfx_log("CO: GFX start deferred, page=%05X still busy\n", dev->gfx.pkt_page);
        return;
    }

    dev->gfx.busy = 1;
    dev->gfx.pkt_page = page & 0x7FFFF;
    dev->gfx.ctrl[CO_GFX_REG_EVENT] &= ~CO_GFX_EVENT_IRQ_BITS;

    cobalt_gfx_log("CO: GFX start: page=%05X ctrl=%08X\n",
                   dev->gfx.pkt_page, dev->gfx.ctrl[CO_GFX_REG_PKT]);

    timer_set_delay_u64(&dev->gfx.complete_timer, TIMER_USEC * 20);
}

static int
cobalt_gfx_tlb_index(uint32_t off, int *entry)
{
    if ((off & 7) == 4)
        return 0;

    if ((off >= CO_GFX_TLB1_BASE) && (off < (CO_GFX_TLB1_BASE + CO_GFX_TLB1_ENTRIES * 8))) {
        *entry = (int) ((off - CO_GFX_TLB1_BASE) >> 3);
        return 1;
    }
    if ((off >= CO_GFX_TLB2_BASE) && (off < (CO_GFX_TLB2_BASE + CO_GFX_TLB2_ENTRIES * 8))) {
        *entry = CO_GFX_TLB1_ENTRIES + (int) ((off - CO_GFX_TLB2_BASE) >> 3);
        return 1;
    }
    return 0;
}

static void
cobalt_gfx_mmio_write8(uint32_t addr, uint8_t val, void* priv)
{
    cobalt_gfx_log("CO: GFX [W08] [%08X] <-- %02X\n", addr & 0x001FFFFF, val);
}

static void
cobalt_gfx_mmio_write16(uint32_t addr, uint16_t val, void* priv)
{
    cobalt_gfx_log("CO: GFX [W16] [%08X] <-- %04X\n", addr & 0x001FFFFF, val);
}

static void
cobalt_gfx_mmio_write32(uint32_t addr, uint32_t val, void* priv)
{
    co_t    *dev = priv;
    uint32_t off = addr & 0x001FFFFF;   /* aperture offset (base 0xC8000000) */
    int      entry;

    if (off == CO_GFX_REG_C010) {
        dev->gfx.c010 = val;
        cobalt_gfx_log("CO: GFX [W32] [%08X] <-- %08X\n", off, val);
        return;
    }

    if (cobalt_gfx_tlb_index(off, &entry)) {
        dev->gfx.tlb[entry] = val;
        return;
    }

    if ((off >= CO_GFX_SHADOW_BASE) && (off < (CO_GFX_SHADOW_BASE + 3 * 4))) {
        dev->gfx.shadow[(off - CO_GFX_SHADOW_BASE) >> 2] = val;
        return;
    }

    if (off == CO_GFX_REG_18800) {
        dev->gfx.reg_18800 = val;
        cobalt_gfx_log("CO: GFX [W32] [%08X] <-- %08X\n", off, val);
        return;
    }

    if ((off < CO_GFX_CTRL_BASE) || (off >= (CO_GFX_CTRL_BASE + CO_GFX_CTRL_SIZE)))
        return;

    cobalt_gfx_log("CO: GFX [W32] [%08X] <-- %08X\n", off, val);

    switch (off - CO_GFX_CTRL_BASE) {
        case CO_GFX_REG_PKT * 4:
            dev->gfx.ctrl[CO_GFX_REG_PKT] = val;
            if (val & CO_GFX_PKT_FLAG_GO)
                cobalt_gfx_start(dev, val >> 12);
            break;

        case CO_GFX_REG_DOORBELL * 4:
            dev->gfx.ctrl[CO_GFX_REG_DOORBELL] = val;
            if (val & CO_GFX_DOORBELL_KICK)
                cobalt_gfx_start(dev, dev->gfx.ctrl[CO_GFX_REG_PKT] >> 12);
            break;

        case CO_GFX_REG_EVENT * 4:
            /* The engine interrupt handler and the context switch clear the
               event register by writing zero or all ones. */
            dev->gfx.ctrl[CO_GFX_REG_EVENT] = 0;
            ioapic_intin_irq(VW_CO_APIC_RE, 1, 0);
            break;

        default:
            dev->gfx.ctrl[(off - CO_GFX_CTRL_BASE) >> 2] = val;
            break;
    }
}

static uint32_t
cobalt_gfx_read(uint32_t addr, void* priv)
{
    co_t    *dev = priv;
    uint32_t off = addr & 0x001FFFFF;
    uint32_t val = 0;
    int      entry;

    if (off == CO_GFX_REG_C010)
        val = dev->gfx.c010;
    else if (cobalt_gfx_tlb_index(off, &entry))
        val = dev->gfx.tlb[entry];
    else if ((off >= CO_GFX_SHADOW_BASE) && (off < (CO_GFX_SHADOW_BASE + 3 * 4)))
        val = dev->gfx.shadow[(off - CO_GFX_SHADOW_BASE) >> 2];
    else if (off == CO_GFX_REG_18800)
        val = dev->gfx.reg_18800;
    else if ((off >= CO_GFX_CTRL_BASE) && (off < (CO_GFX_CTRL_BASE + CO_GFX_CTRL_SIZE)))
        val = dev->gfx.ctrl[(off - CO_GFX_CTRL_BASE) >> 2];

    if (off == CO_GFX_CTRL_BASE + CO_GFX_REG_EVENT * 4) {
        /* Bit 31 is the engine idle status polled before a context switch. */
        val &= ~CO_GFX_EVENT_IDLE;
        if (!dev->gfx.busy)
            val |= CO_GFX_EVENT_IDLE;
    }

    /* The retrace and interrupt handlers poll the status registers. */
    if ((off != CO_GFX_CTRL_BASE + CO_GFX_REG_STATUS * 4) && (off != CO_GFX_CTRL_BASE + CO_GFX_REG_EVENT * 4))
        cobalt_gfx_log("CO: GFX [R32] [%08X] --> %08X\n", off, val);

    return val;
}

static uint8_t
cobalt_gfx_mmio_read8(uint32_t addr, void* priv)
{
    return (uint8_t) (cobalt_gfx_read(addr & ~3u, priv) >> ((addr & 3) * 8));
}

static uint16_t
cobalt_gfx_mmio_read16(uint32_t addr, void* priv)
{
    return (uint16_t) (cobalt_gfx_read(addr & ~3u, priv) >> ((addr & 2) * 8));
}

static uint32_t
cobalt_gfx_mmio_read32(uint32_t addr, void* priv)
{
    return cobalt_gfx_read(addr, priv);
}

/* Packet pool window at 0x80000000..0x80FFFFFF: 16 one-megabyte pages mapped
   through TLB1 slots 0..15.  Each TLB entry holds the 4 KB frame number of the
   backing page in its low 24 bits, so a slot's RAM base is entry << 12. */
#define CO_GFX_PKT_WIN_BASE     0x80000000u
#define CO_GFX_PKT_WIN_SIZE     0x01000000u

/* Linear frame buffer window at 0x82000000..0x82FFFFFF: fixed 1:1 window onto
   RAM starting at 0x02000000, as seen through setupdd's page tables. */
#define CO_GFX_FB_WIN_BASE      0x82000000u
#define CO_GFX_FB_WIN_SIZE      0x01000000u
#define CO_GFX_FB_WIN_RAM_BASE  0x02000000u

static uint32_t
cobalt_gfx_pkt_win_ram(co_t *dev, uint32_t addr)
{
    uint32_t slot = (addr - 0x80000000u) >> 20;

    return ((dev->gfx.tlb[slot] & 0x00FFFFFFu) << 12) + (addr & 0xFFFFFu);
}

static uint8_t
cobalt_gfx_pkt_win_read8(uint32_t addr, void *priv)
{
    uint32_t ram = cobalt_gfx_pkt_win_ram((co_t *) priv, addr);

    if ((uint64_t) ram >= (uint64_t) mem_ram_size())
        return 0xFF;
    return mem_readb_phys(ram);
}

static uint16_t
cobalt_gfx_pkt_win_read16(uint32_t addr, void *priv)
{
    uint32_t ram = cobalt_gfx_pkt_win_ram((co_t *) priv, addr);

    if ((addr & 0xFFFFFu) > (0x100000u - 2))
        return (uint16_t) (cobalt_gfx_pkt_win_read8(addr, priv) |
                           (cobalt_gfx_pkt_win_read8(addr + 1, priv) << 8));
    if ((uint64_t) ram + 2 > (uint64_t) mem_ram_size())
        return 0xFFFF;
    return mem_readw_phys(ram);
}

static uint32_t
cobalt_gfx_pkt_win_read32(uint32_t addr, void *priv)
{
    uint32_t ram = cobalt_gfx_pkt_win_ram((co_t *) priv, addr);

    if ((addr & 0xFFFFFu) > (0x100000u - 4))
        return (uint32_t) cobalt_gfx_pkt_win_read16(addr, priv) |
               ((uint32_t) cobalt_gfx_pkt_win_read16(addr + 2, priv) << 16);
    if ((uint64_t) ram + 4 > (uint64_t) mem_ram_size())
        return 0xFFFFFFFFu;
    return mem_readl_phys(ram);
}

static void
cobalt_gfx_pkt_win_write8(uint32_t addr, uint8_t val, void *priv)
{
    uint32_t ram = cobalt_gfx_pkt_win_ram((co_t *) priv, addr);

    if ((uint64_t) ram >= (uint64_t) mem_ram_size())
        return;
    mem_writeb_phys(ram, val);
}

static void
cobalt_gfx_pkt_win_write16(uint32_t addr, uint16_t val, void *priv)
{
    uint32_t ram = cobalt_gfx_pkt_win_ram((co_t *) priv, addr);

    if ((addr & 0xFFFFFu) > (0x100000u - 2)) {
        cobalt_gfx_pkt_win_write8(addr, (uint8_t) val, priv);
        cobalt_gfx_pkt_win_write8(addr + 1, (uint8_t) (val >> 8), priv);
        return;
    }
    if ((uint64_t) ram + 2 > (uint64_t) mem_ram_size())
        return;
    mem_writew_phys(ram, val);
}

static void
cobalt_gfx_pkt_win_write32(uint32_t addr, uint32_t val, void *priv)
{
    uint32_t ram = cobalt_gfx_pkt_win_ram((co_t *) priv, addr);

    if ((addr & 0xFFFFFu) > (0x100000u - 4)) {
        cobalt_gfx_pkt_win_write16(addr, (uint16_t) val, priv);
        cobalt_gfx_pkt_win_write16(addr + 2, (uint16_t) (val >> 16), priv);
        return;
    }
    if ((uint64_t) ram + 4 > (uint64_t) mem_ram_size())
        return;
    mem_writel_phys(ram, val);
}

static uint32_t fb_win_cached_base = 0, fb_win_cached_entry = 0, fb_win_cached_taddr = 0;

/* Translate a bus address in the 0x82000000 linear/Drop aperture to a physical
   address, mirroring how arsenic_blit_frame() scans the active mode out. */
static int
cobalt_gfx_fb_win_pa(co_t *dev, uint32_t addr, uint32_t *pa_out)
{
    uint32_t off  = addr - CO_GFX_FB_WIN_BASE;
    ars_t   *ars  = (ars_t *) device_get_priv(&arsenic_device);
    uint32_t fb   = ars ? ars->regs[VW_ARS_REG_FB_CTRL] : 0u;
    uint32_t tile = ars ? ars->regs[VW_ARS_REG_FB_PARAMS] : 0u;

    if ((fb & 3u) != 0u && (fb & 2u) == 0u) {
        uint32_t tiles  = (tile >> 5) & 0xFFu;
        uint32_t rhs    = tile & 0x1Fu;
        uint32_t depth  = (tile >> 13) & 3u;
        uint32_t fb_bpp = (depth == 0u) ? 1u : ((depth == 1u) ? 2u : 4u);

        if (fb_bpp == 1u && tiles > 0u) {
            if (rhs == 0u) {
                /* SETUPDD's 1024x768 8bpp setup mode: Arsenic reads 1024-byte
                   rows at a fixed 0x2000-byte physical stride starting at
                   the first non-zero tile table entry. */
                uint32_t base  = fb & 0xfffffe00u;
                uint32_t taddr = 0, i, hi;

                if (fb_win_cached_taddr && fb_win_cached_base == base &&
                    ((uint32_t) mem_readw_phys(fb_win_cached_entry) << 16) == fb_win_cached_taddr) {
                    taddr = fb_win_cached_taddr;
                } else {
                    for (i = 0; i < 4096u; i++) {
                        hi = (uint32_t) mem_readw_phys(base + i * 2u) << 16;
                        if (hi != 0u) {
                            taddr = hi;
                            fb_win_cached_base  = base;
                            fb_win_cached_entry = base + i * 2u;
                            fb_win_cached_taddr = hi;
                            break;
                        }
                    }
                }
                if (!taddr)
                    taddr = CO_GFX_FB_WIN_RAM_BASE;
                *pa_out = taddr + off;
                return 1;
            }

            /* Standard 8 bpp GRM tiled surface (e.g. NT4 GUI): window rows
               use an 8 KB virtual stride and columns beyond the tile row
               pitch (wcols * 512) are not part of the GRM surface. */
            {
                uint32_t dw    = dev->gfx.grm_desc[2];
                uint32_t pb    = dw ? (dw >> 21) : 16u;
                uint32_t wcols = dw ? ((dw >> 14) & 0x7Fu) : 2u;
                uint32_t x_col = off & 0x1FFFu;
                uint32_t y_row = off >> 13;
                uint32_t tlb_idx, pfn;

                if (!wcols || wcols > 32u)
                    wcols = 2u;
                if (x_col >= wcols * 512u)
                    return 0;

                tlb_idx = pb + (y_row >> 7) * wcols + (x_col >> 9);
                if (tlb_idx >= 4096u)
                    return 0;
                pfn = dev->gfx.grm_tlb[tlb_idx] & 0xFFFFFFu;
                if (!pfn)
                    return 0;

                *pa_out = (pfn << 12) + (y_row & 127u) * 512u + (x_col & 511u);
                return 1;
            }
        }
    }

    /* Linear scanout and other depths keep the direct framebuffer mapping. */
    *pa_out = CO_GFX_FB_WIN_RAM_BASE + off;
    return 1;
}

static uint8_t
cobalt_gfx_fb_win_read8(uint32_t addr, void *priv)
{
    uint32_t ram;

    if (!cobalt_gfx_fb_win_pa((co_t *) priv, addr, &ram) ||
        (uint64_t) ram >= (uint64_t) mem_ram_size())
        return 0xFF;
    return mem_readb_phys(ram);
}

static uint16_t
cobalt_gfx_fb_win_read16(uint32_t addr, void *priv)
{
    uint8_t lo = cobalt_gfx_fb_win_read8(addr, priv);
    uint8_t hi = cobalt_gfx_fb_win_read8(addr + 1u, priv);

    return (uint16_t) (lo | ((uint16_t) hi << 8));
}

static uint32_t
cobalt_gfx_fb_win_read32(uint32_t addr, void *priv)
{
    uint32_t v = 0, k;

    for (k = 0; k < 4u; k++)
        v |= (uint32_t) cobalt_gfx_fb_win_read8(addr + k, priv) << (k * 8);
    return v;
}

static void
cobalt_gfx_fb_win_write8(uint32_t addr, uint8_t val, void *priv)
{
    uint32_t ram;

    if (!cobalt_gfx_fb_win_pa((co_t *) priv, addr, &ram) ||
        (uint64_t) ram >= (uint64_t) mem_ram_size())
        return;
    mem_writeb_phys(ram, val);
}

static void
cobalt_gfx_fb_win_write16(uint32_t addr, uint16_t val, void *priv)
{
    cobalt_gfx_fb_win_write8(addr, (uint8_t) (val & 0xFFu), priv);
    cobalt_gfx_fb_win_write8(addr + 1u, (uint8_t) (val >> 8), priv);
}

static void
cobalt_gfx_fb_win_write32(uint32_t addr, uint32_t val, void *priv)
{
    uint32_t k;

    for (k = 0; k < 4u; k++)
        cobalt_gfx_fb_win_write8(addr + k, (uint8_t) (val >> (k * 8)), priv);
}

static void
cobalt_gfx_int_status_mmio_write32(uint32_t addr, uint32_t val, void* priv)
{
    co_t *dev = priv;

    assert((addr & 0x3) == 0);

    cobalt_gfx_log("CO: GFX [W32] [%X] <-- %X\n", addr, val);

    /* The driver reads the register and writes back the complement, so the
       bits are write-one-to-clear, not a plain latch. */
    dev->gfx.interrupt_status &= ~val;
}

/* The display's vertical retrace reaches the driver as an interrupt on the
   APIC's AS input.  The driver connects it in SGCOMP's start routine and uses
   it to pace its event loop, so without it the engine appears dead even when
   nothing is wrong with the command path. */
static void
co_vblank_drop(void *priv)
{
    ioapic_intin_irq(VW_CO_APIC_AS, 0, 0);
}

static void
co_vblank(void *priv)
{
    co_t *dev = priv;

    dev->gfx.interrupt_status |= 0x02;
    ioapic_intin_irq(VW_CO_APIC_AS, 0, 1);

    timer_set_delay_u64(&dev->gfx.vblank_low_timer, TIMER_USEC * 30);
    timer_set_delay_u64(&dev->gfx.vblank_timer, TIMER_USEC * 16666);
}

static uint32_t
cobalt_gfx_int_status_mmio_read32(uint32_t addr, void* priv)
{
    co_t *dev = priv;
    uint32_t ret;

    assert((addr & 0x3) == 0);

    ret = dev->gfx.interrupt_status;

    cobalt_gfx_log("CO: GFX [R32] [%X] --> %X\n", addr, ret);
    return ret;
}

void
cobalt_gfx_init(co_t *dev)
{
    mem_mapping_add(&dev->gfx_mapping,
                    0xC8000000,
                    0x02000000, // TODO Verify
                    cobalt_gfx_mmio_read8,
                    cobalt_gfx_mmio_read16,
                    cobalt_gfx_mmio_read32,
                    cobalt_gfx_mmio_write8,
                    cobalt_gfx_mmio_write16,
                    cobalt_gfx_mmio_write32,
                    NULL,
                    MEM_MAPPING_EXTERNAL,
                    dev);

    mem_mapping_add(&dev->gfx_mapping_interrupt_status,
                    VW_CO_GFX_INT_STATUS_IO_BASE,
                    VW_CO_GFX_INT_STATUS_IO_SIZE,
                    NULL,
                    NULL,
                    cobalt_gfx_int_status_mmio_read32,
                    NULL,
                    NULL,
                    cobalt_gfx_int_status_mmio_write32,
                    NULL,
                    MEM_MAPPING_EXTERNAL,
                    dev);

    mem_mapping_add(&dev->gfx_pkt_win_mapping,
                    CO_GFX_PKT_WIN_BASE,
                    CO_GFX_PKT_WIN_SIZE,
                    cobalt_gfx_pkt_win_read8,
                    cobalt_gfx_pkt_win_read16,
                    cobalt_gfx_pkt_win_read32,
                    cobalt_gfx_pkt_win_write8,
                    cobalt_gfx_pkt_win_write16,
                    cobalt_gfx_pkt_win_write32,
                    NULL,
                    MEM_MAPPING_EXTERNAL,
                    dev);

    /* Cobalt bus addresses 0xC0000000.. map through TLB1 slots 1024.. just like
       0x80000000.. maps through slots 0..; SGCOMP maps descriptor pages there. */
    mem_mapping_add(&dev->gfx_pkt_win_c_mapping,
                    0xC0000000u,
                    0x01000000u,
                    cobalt_gfx_pkt_win_read8,
                    cobalt_gfx_pkt_win_read16,
                    cobalt_gfx_pkt_win_read32,
                    cobalt_gfx_pkt_win_write8,
                    cobalt_gfx_pkt_win_write16,
                    cobalt_gfx_pkt_win_write32,
                    NULL,
                    MEM_MAPPING_EXTERNAL,
                    dev);

    mem_mapping_add(&dev->gfx_fb_win_mapping,
                    CO_GFX_FB_WIN_BASE,
                    CO_GFX_FB_WIN_SIZE,
                    cobalt_gfx_fb_win_read8,
                    cobalt_gfx_fb_win_read16,
                    cobalt_gfx_fb_win_read32,
                    cobalt_gfx_fb_win_write8,
                    cobalt_gfx_fb_win_write16,
                    cobalt_gfx_fb_win_write32,
                    NULL,
                    MEM_MAPPING_EXTERNAL,
                    dev);

    dev->gfx.last_draw_seq = 0xFFFFFFFFu;
    timer_add(&dev->gfx.complete_timer, cobalt_gfx_complete, dev, 0);
    timer_add(&dev->gfx.vblank_timer, co_vblank, dev, 1);
    timer_add(&dev->gfx.vblank_low_timer, co_vblank_drop, dev, 1);
    timer_set_delay_u64(&dev->gfx.vblank_timer, TIMER_USEC * 16666);
}
