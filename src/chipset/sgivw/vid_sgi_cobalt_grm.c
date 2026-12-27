/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Cobalt GRM packet engine and software drawing emulation.
 *
 * Authors: Dmitry Borisov, <di.sean@protonmail.com>
 *
 *          Copyright 2024 Dmitry Borisov
 */
#include <stdint.h>
#include <stdio.h>
#include <86box/automation.h>
#include <string.h>
#include <86box/86box.h>
#include <86box/device.h>
#include <86box/chipset.h>
#include <86box/io.h>
#include <86box/mem.h>
#include <86box/timer.h>
#include "vid_sgi_cobalt_internal.h"

/* ---- GRM packet parsing and drawing ---- */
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
    uint32_t pfn;
    uint64_t pa;

    if (tlb_idx >= 4096u)
        return;
    pfn = dev->gfx.grm_tlb[tlb_idx] & 0xFFFFFFu;
    if (!pfn)
        return;
    pa = ((uint64_t) pfn << 12) + (y & 127u) * 512u + (xb & 511u);
    if (pa < (uint64_t) mem_ram_size())
        mem_writeb_phys((uint32_t) pa, col);
}

/* SGCODD packs absolute destination coordinates and subtracts one
   from the exclusive right/bottom edges before emitting the clip. */
static int
cobalt_gfx_clipped(const co_t *dev, int x, int y)
{
    for (uint32_t i = 0; i < dev->gfx.grm_clip_count; i++) {
        uint32_t lo = dev->gfx.grm_clip[i][0];
        uint32_t hi = dev->gfx.grm_clip[i][1];

        if (x >= (int) (lo & 0xffffu) && x <= (int) (hi & 0xffffu) &&
            y >= (int) (lo >> 16) && y <= (int) (hi >> 16))
            return 0;
    }
    return dev->gfx.grm_clip_count != 0;
}

static void
cobalt_gfx_set_clip(co_t *dev, uint32_t slot, uint32_t index)
{
    /* SGCODD _lHWClipMode: bits 27..31 form a run of enabled pairs.
       Never read the unused words, which can contain stale packet data. */
    uint32_t mode = cobalt_gfx_payload_word(dev, slot, index);
    uint32_t pairs = mode >> 27;

    dev->gfx.grm_clip_count = 0;
    if ((mode & 0x07ffffffu) || (pairs & (pairs + 1u)))
        return;
    for (; pairs; pairs >>= 1) {
        uint32_t *rect = dev->gfx.grm_clip[dev->gfx.grm_clip_count++];
        rect[0] = cobalt_gfx_payload_word(dev, slot, ++index);
        rect[1] = cobalt_gfx_payload_word(dev, slot, ++index);
    }
}

static float
cobalt_gfx_as_float(uint32_t u)
{
    float f;
    memcpy(&f, &u, sizeof(f));
    return f;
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

/* SGCODD selects 0x12000000 for RGBA5 and 0x24000000 for RGB8.
   The same tiled allocation can also hold byte-wide glyphs. */
static unsigned
cobalt_gfx_pixel_bytes(uint32_t tag)
{
    switch (tag & 0x06000000u) {
        case 0x02000000u: return 2;
        case 0x04000000u: return 4;
        default: return 1;
    }
}

/* Drawing colors use RRGGBB00. ClearRect already carries packed bytes. */
static uint32_t
cobalt_gfx_pack_color(uint32_t tag, uint32_t color)
{
    switch (cobalt_gfx_pixel_bytes(tag)) {
        case 2:
            return ((color >> 16) & 0xf800u) | ((color >> 13) & 0x07c0u) | ((color >> 10) & 0x003eu);
        case 4: return color;
        default: return color & 0xffu;
    }
}

static int
cobalt_gfx_surf_read(co_t *dev, uint32_t pb, uint32_t wcols, int x, int y, unsigned bytes, uint32_t *out)
{
    uint32_t tlb_idx, pfn, pa;
    uint64_t addr;

    if (x < 0 || y < 0 || (unsigned) x >= wcols * 512u / bytes || y >= 2048)
        return 0;
    x *= (int) bytes;
    tlb_idx = pb + (uint32_t) (y >> 7) * wcols + (uint32_t) (x >> 9);
    if (tlb_idx >= 4096u)
        return 0;
    pfn = dev->gfx.grm_tlb[tlb_idx] & 0xFFFFFFu;
    if (!pfn)
        return 0;
    addr = ((uint64_t) pfn << 12) + (uint32_t) (y & 127) * 512u + (uint32_t) (x & 511);
    if (addr + bytes > (uint64_t) mem_ram_size())
        return 0;
    pa = (uint32_t) addr;
    *out = (bytes == 4) ? mem_readl_phys(pa) : (bytes == 2) ? mem_readw_phys(pa) : mem_readb_phys(pa);
    return 1;
}

static void
cobalt_gfx_surf_write(co_t *dev, uint32_t pb, uint32_t wcols, int x, int y, uint32_t col)
{
    unsigned bytes = cobalt_gfx_pixel_bytes(dev->gfx.grm_tag_dst);

    if (x < 0 || y < 0 || (unsigned) x >= wcols * 512u / bytes || y >= 2048 || cobalt_gfx_clipped(dev, x, y))
        return;
    for (unsigned i = 0; i < bytes; i++)
        cobalt_gfx_tiled_pixel(dev, pb, wcols, (uint32_t) x * bytes + i, (uint32_t) y, (uint8_t) (col >> (8 * i)));
}

/* _DrvTextOut keys out index 255. The 8-bit DirectDraw path supplies
   the index in the second word of the same 0x924A5040 state. */
static int
cobalt_gfx_keyed(const co_t *dev, uint32_t src)
{
    return (dev->gfx.grm_mode & 0x00400000u) && dev->gfx.grm_key_ctl == 0x8A000000u &&
           src == (uint8_t) dev->gfx.grm_key;
}

/* The logic word persists across draws. Only mode bit 24 enables it.
   SGCODD combines the monochrome AND mask and the colour XOR image
   in separate passes before copying the result to the window. */
static void
cobalt_gfx_blit_pixel(co_t *dev, uint32_t pb, uint32_t wc, int x, int y, uint32_t src)
{
    if (cobalt_gfx_keyed(dev, src))
        return;

    if (dev->gfx.grm_mode & 0x01000000u) {
        uint32_t dst;

        if (!cobalt_gfx_surf_read(dev, pb, wc, x, y, cobalt_gfx_pixel_bytes(dev->gfx.grm_tag_dst), &dst))
            return;
        /* _lHWLogicOp stores the four ROP2 truth table bits in reverse
           order in the upper nibble. */
        switch (dev->gfx.grm_rop) {
            case 0x00000000u: src = 0; break;
            case 0x10000000u: src &= dst; break;
            case 0x20000000u: src = (src & ~dst); break;
            case 0x30000000u: break;
            case 0x40000000u: src = (~src & dst); break; /* R2_MASKNOTPEN */
            case 0x50000000u: return;
            case 0x60000000u: src ^= dst; break;
            case 0x70000000u: src |= dst; break;
            case 0x80000000u: src = ~(src | dst); break;
            case 0x90000000u: src = ~(src ^ dst); break;
            case 0xA0000000u: src = ~dst; break; /* R2_NOT */
            case 0xB0000000u: src = (src | ~dst); break;
            case 0xC0000000u: src = ~src; break;
            case 0xD0000000u: src = (~src | dst); break;
            case 0xE0000000u: src = ~(src & dst); break;
            case 0xF0000000u: src = 0xffffffffu; break;
            default: return;
        }
    }
    cobalt_gfx_surf_write(dev, pb, wc, x, y, src);
}

static void
cobalt_gfx_fill_quad(co_t *dev, const float *vx, const float *vy, uint32_t col)
{
    float minx = vx[0], maxx = vx[0], miny = vy[0], maxy = vy[0];
    int x, y, x0, x1, y0, y1;
    int ox = (int) (dev->gfx.grm_origin & 0xFFFFu);
    int oy = (int) (dev->gfx.grm_origin >> 16);
    uint32_t pb, wc;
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
    if (!cobalt_gfx_surf_geom(dev, dev->gfx.grm_tag_dst, &pb, &wc))
        return;
    if (!(minx >= -4096.0f && maxx <= 4096.0f && miny >= -4096.0f && maxy <= 4096.0f))
        return;
    int width = (int) (wc * 512u / cobalt_gfx_pixel_bytes(dev->gfx.grm_tag_dst));
    x0 = (int) minx + ox;
    x1 = (int) maxx + ox;
    y0 = (int) miny + oy;
    y1 = (int) maxy + oy;
    if (x0 < 0)
        x0 = 0;
    if (x1 > width)
        x1 = width;
    if (y0 < 0)
        y0 = 0;
    if (y1 > 2048)
        y1 = 2048;

    /* _vFillStip pre-aligns the 8x8 brush and sets 0xC000 independently
       of the logic enable. _vFillSolid uses color1 for every pixel. */
    uint32_t mode = dev->gfx.grm_mode;
    uint32_t bg   = cobalt_gfx_pack_color(dev->gfx.grm_tag_dst, dev->gfx.grm_color0);
    col = cobalt_gfx_pack_color(dev->gfx.grm_tag_dst, col);
    for (y = y0; y < y1; y++) {
        uint32_t row = 0xffu;

        if ((mode & 0x0000C000u) == 0x0000C000u)
            row = dev->gfx.grm_pattern[(y >> 2) & 1] >> ((y & 3) * 8);
        for (x = x0; x < x1; x++) {
            uint32_t src = (row & (1u << (x & 7))) ? col : bg;

            cobalt_gfx_blit_pixel(dev, pb, wc, x, y, src);
        }
    }
}

/* DescId 9 is the driver's mapped linear DMA buffer.  In the captured
   0x0B280000 descriptor, code=0, bit 19 marks the special mapping, the
   bits 20:14 field is 32 four-kilobyte pages, and pb=89.  Captured span
   coordinates linearize as byte_offset = y * 2048 + x. */
static int
cobalt_gfx_linear_addr(co_t *dev, uint32_t tag, uint32_t offset, uint32_t *addr)
{
    uint32_t descid = (tag >> 19) & 0x3Fu;
    uint32_t dw, pb, pages, tlb_idx, pfn;
    uint64_t pa;

    if (descid != 9u)
        return 0;
    dw = dev->gfx.grm_desc[descid];
    if (!dw || ((dw >> 10) & 7u) != 0u || !(dw & 0x00080000u))
        return 0;

    pb = dw >> 21;
    pages = (dw >> 14) & 0x7Fu;
    if (!pages || (uint64_t) offset >= (uint64_t) pages * 4096u)
        return 0;

    tlb_idx = pb + (offset >> 12);
    if (tlb_idx >= 4096u)
        return 0;
    pfn = dev->gfx.grm_tlb[tlb_idx] & 0xFFFFFFu;
    if (!pfn)
        return 0;

    pa = ((uint64_t) pfn << 12) + (offset & 0xFFFu);
    if (pa >= (uint64_t) mem_ram_size())
        return 0;
    *addr = (uint32_t) pa;
    return 1;
}

static int
cobalt_gfx_f2i(uint32_t u)
{
    float f = cobalt_gfx_as_float(u);
    return (int) (f >= 0.0f ? f + 0.5f : f - 0.5f);
}

/* Emit a 4-vertex 0x18A33068 blit quad.  SGCODD stores each vertex as
   (dstX, dstY, srcX, srcY); overlapping copies can reverse either axis. */
static void
cobalt_gfx_exec_quad68(co_t *dev)
{
    uint32_t pb_d, wc_d, pb_s, wc_s;
    int dx[4], dy[4], sx[4], sy[4];
    int w, h, row, col;

    if (dev->gfx.grm_src_mode == 0x62000000u) {
        unsigned bytes = cobalt_gfx_pixel_bytes(dev->gfx.grm_tag_src);
        int reverse_y, reverse_x;
        uint64_t pixels;

        uint32_t cmd = dev->gfx.grm_draw_cmd;
        if (bytes != cobalt_gfx_pixel_bytes(dev->gfx.grm_tag_dst) ||
            (cmd != 0x80000000u && (cmd & ~0x600u) != 0x80000100u) ||
            (dev->gfx.grm_mode & ~0x01400000u) != 0x000C0000u)
            return;

        /* _vCopyBlt can emit the Y edge first for horizontal scrolling.
           Use the actual edges to normalize both sets of endpoints. */
        int y_first = (cmd & 0x100u) && dev->gfx.grm_qu[0][0] == dev->gfx.grm_qu[1][0];
        int flip = 0;
        if (cmd & 0x100u) {
            if (cobalt_gfx_f2i(dev->gfx.grm_qu[0][0]) > cobalt_gfx_f2i(dev->gfx.grm_qu[3][0]))
                flip |= 1;
            if (cobalt_gfx_f2i(dev->gfx.grm_qu[0][1]) > cobalt_gfx_f2i(dev->gfx.grm_qu[3][1]))
                flip |= 2;
        }
        for (row = 0; row < 4; row++) {
            int idx = row ^ flip;
            if (y_first && (idx == 1 || idx == 2))
                idx = 3 - idx;
            const uint32_t *v = dev->gfx.grm_qu[idx];
            dx[row] = cobalt_gfx_f2i(v[0]);
            dy[row] = cobalt_gfx_f2i(v[1]);
            sx[row] = cobalt_gfx_f2i(v[2]);
            sy[row] = cobalt_gfx_f2i(v[3]);
        }

        /* Reject non-rectangular, scaled, flipped, or fractional geometry until
           a corresponding command sample establishes its raster rules. */
        if (dy[0] != dy[1] || dy[2] != dy[3] || dx[0] != dx[2] || dx[1] != dx[3] ||
            sy[0] != sy[1] || sy[2] != sy[3] || sx[0] != sx[2] || sx[1] != sx[3])
            return;
        w = dx[1] - dx[0];
        h = dy[2] - dy[0];
        if (w <= 0 || h <= 0 || sx[1] - sx[0] != w || sy[2] - sy[0] != h)
            return;
        pixels = (uint64_t) (uint32_t) w * (uint32_t) h;
        if (w > 4096 || h > 2048 || pixels > 4u * 1024u * 1024u)
            return;

        if (!cobalt_gfx_surf_geom(dev, dev->gfx.grm_tag_dst, &pb_d, &wc_d) ||
            !cobalt_gfx_surf_geom(dev, dev->gfx.grm_tag_src, &pb_s, &wc_s))
            return;

        reverse_y = pb_d == pb_s && wc_d == wc_s && dy[0] > sy[0] && dy[0] < sy[0] + h;
        reverse_x = pb_d == pb_s && wc_d == wc_s && dy[0] == sy[0] &&
                    dx[0] > sx[0] && dx[0] < sx[0] + w;
        for (row = 0; row < h; row++) {
            int y = reverse_y ? h - 1 - row : row;
            for (col = 0; col < w; col++) {
                int x = reverse_x ? w - 1 - col : col;
                uint32_t pixel;

                if (cobalt_gfx_surf_read(dev, pb_s, wc_s, sx[0] + x, sy[0] + y, bytes, &pixel))
                    cobalt_gfx_blit_pixel(dev, pb_d, wc_d, dx[0] + x, dy[0] + y, pixel);
            }
        }
        return;
    }

    if (dev->gfx.grm_src_mode != 0x66000000u)
        return;

    {
        int ox = (int) (dev->gfx.grm_origin & 0xFFFFu);
        int oy = (int) ((dev->gfx.grm_origin >> 16) & 0xFFFFu);
        int dx0 = cobalt_gfx_f2i(dev->gfx.grm_qu[0][0]) + ox;
        int dy0 = cobalt_gfx_f2i(dev->gfx.grm_qu[0][1]) + oy;
        int dx1 = cobalt_gfx_f2i(dev->gfx.grm_qu[1][0]) + ox;
        int dy2 = cobalt_gfx_f2i(dev->gfx.grm_qu[2][1]) + oy;
        int sx0 = cobalt_gfx_f2i(dev->gfx.grm_qu[0][2]);
        int sy0 = cobalt_gfx_f2i(dev->gfx.grm_qu[0][3]);
        uint32_t glyph_color = cobalt_gfx_pixel_bytes(dev->gfx.grm_tag_dst) == 1
                                   ? (dev->gfx.grm_color1 >> 8) & 0xFFu
                                   : cobalt_gfx_pack_color(dev->gfx.grm_tag_dst, dev->gfx.grm_color1);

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

        /* Test the cache index before replacing it with the glyph color. */
        int keyed = (dev->gfx.grm_mode & 0x00400000u) && dev->gfx.grm_key_ctl == 0x8A000000u;
        for (row = 0; row < h; row++)
            for (col = 0; col < w; col++) {
                uint32_t v;
                if (cobalt_gfx_surf_read(dev, pb_s, wc_s, sx0 + col, sy0 + row, 1, &v) &&
                    (keyed ? !cobalt_gfx_keyed(dev, v) : !v))
                    cobalt_gfx_surf_write(dev, pb_d, wc_d, dx0 + col, dy0 + row, glyph_color);
            }
    }
}

/* _vXferDMA_BS and _vXferDMA_SB encode the linear byte offset
   as (x * bytes_per_pixel + 2048*y). Each vertex pair describes one horizontal span. */
static void
cobalt_gfx_exec_dma68(co_t *dev)
{
    int upload = ((dev->gfx.grm_tag_src >> 19) & 0x3fu) == 9u;
    int lin = upload ? 2 : 0;
    int tile = 2 - lin;
    uint32_t linear_tag = upload ? dev->gfx.grm_tag_src : dev->gfx.grm_tag_dst;
    uint32_t tiled_tag = upload ? dev->gfx.grm_tag_dst : dev->gfx.grm_tag_src;
    unsigned bytes = cobalt_gfx_pixel_bytes(tiled_tag);
    uint32_t pb, wc;
    int lx = cobalt_gfx_f2i(dev->gfx.grm_qu[0][lin]);
    int ly = cobalt_gfx_f2i(dev->gfx.grm_qu[0][lin + 1]);
    int tx = cobalt_gfx_f2i(dev->gfx.grm_qu[0][tile]);
    int ty = cobalt_gfx_f2i(dev->gfx.grm_qu[0][tile + 1]);
    int64_t width = (int64_t) cobalt_gfx_f2i(dev->gfx.grm_qu[1][lin]) - lx;

    /* _vXferDMA_BS sends surface-relative destinations. The linear
       address and the span length are independent of the origin. */
    int ox = upload ? (int) (dev->gfx.grm_origin & 0xFFFFu) : 0;
    int oy = upload ? (int) (dev->gfx.grm_origin >> 16) : 0;

    if (lx < 0 || lx >= 2048 / (int) bytes || ly < 0 || ly >= 2 * (int) ((dev->gfx.grm_desc[9] >> 14) & 0x7Fu) ||
        tx < -ox || ty < -oy || ty >= 2048 - oy ||
        width <= 0 || width > 4096 || width != (int64_t) cobalt_gfx_f2i(dev->gfx.grm_qu[1][tile]) - tx ||
        ly != cobalt_gfx_f2i(dev->gfx.grm_qu[1][lin + 1]) ||
        ty != cobalt_gfx_f2i(dev->gfx.grm_qu[1][tile + 1]) ||
        !cobalt_gfx_surf_geom(dev, tiled_tag, &pb, &wc) || tx + width + ox > wc * 512u / bytes)
        return;

    tx += ox;
    ty += oy;
    for (int i = 0; i < width; i++) {
        uint32_t pa;
        uint32_t pixel;

        if (!cobalt_gfx_linear_addr(dev, linear_tag, (uint32_t) ly * 2048u + (uint32_t) (lx + i) * bytes, &pa))
            continue;
        if (upload) {
            pixel = (bytes == 4) ? mem_readl_phys(pa) : (bytes == 2) ? mem_readw_phys(pa) : mem_readb_phys(pa);
            cobalt_gfx_blit_pixel(dev, pb, wc, tx + i, ty, pixel);
        } else if (cobalt_gfx_surf_read(dev, pb, wc, tx + i, ty, bytes, &pixel)) {
            for (unsigned lane = 0; lane < bytes; lane++)
                mem_writeb_phys(pa + lane, (uint8_t) (pixel >> (lane * 8)));
        }
    }
}

/* _DrvLineTo uses the same two vertices as the mask expander. Include
   the first pixel and exclude the last so shared endpoints toggle once
   under XOR. Clip at the pixel write to preserve the line's phase. */
static void
cobalt_gfx_line(co_t *dev, uint32_t pb, uint32_t wc, int x, int y, int x1, int y1, uint32_t color)
{
    int sx = x < x1 ? 1 : -1;
    int sy = y < y1 ? 1 : -1;
    int dx = (x1 - x) * sx;
    int dy = (y1 - y) * sy;
    int error = dx - dy;

    while (x != x1 || y != y1) {
        int twice = 2 * error;

        cobalt_gfx_blit_pixel(dev, pb, wc, x, y, color);
        if (twice > -dy) {
            error -= dy;
            x += sx;
        }
        if (twice < dx) {
            error += dx;
            y += sy;
        }
    }
}

static void
cobalt_gfx_exec_seg60(co_t *dev)
{
    uint32_t pb_d, wc_d, w, i;
    int ox = (int) (dev->gfx.grm_origin & 0xFFFFu);
    int oy = (int) ((dev->gfx.grm_origin >> 16) & 0xFFFFu);

    /* Bound guest coordinates before converting floats and stepping a line. */
    for (i = 0; i < 2; i++) {
        if (!(dev->gfx.grm_vx[i] >= -32768.0f && dev->gfx.grm_vx[i] <= 32767.0f &&
              dev->gfx.grm_vy[i] >= -32768.0f && dev->gfx.grm_vy[i] <= 32767.0f))
            return;
    }
    int x0 = (int) (dev->gfx.grm_vx[0] >= 0.0f ? dev->gfx.grm_vx[0] + 0.5f : dev->gfx.grm_vx[0] - 0.5f) + ox;
    int y0 = (int) (dev->gfx.grm_vy[0] >= 0.0f ? dev->gfx.grm_vy[0] + 0.5f : dev->gfx.grm_vy[0] - 0.5f) + oy;
    int x1 = (int) (dev->gfx.grm_vx[1] >= 0.0f ? dev->gfx.grm_vx[1] + 0.5f : dev->gfx.grm_vx[1] - 0.5f) + ox;
    int y1 = (int) (dev->gfx.grm_vy[1] >= 0.0f ? dev->gfx.grm_vy[1] + 0.5f : dev->gfx.grm_vy[1] - 0.5f) + oy;
    int xa, xb;

    if (!cobalt_gfx_surf_geom(dev, dev->gfx.grm_tag_dst, &pb_d, &wc_d))
        return;

    uint32_t fg = cobalt_gfx_pack_color(dev->gfx.grm_tag_dst, dev->gfx.grm_color1);
    if ((dev->gfx.grm_mode & ~0x01000000u) == 0) {
        cobalt_gfx_line(dev, pb_d, wc_d, x0, y0, x1, y1, fg);
        return;
    }

    if (y0 != y1)
        return;
    xa = (x0 < x1) ? x0 : x1;
    xb = (x0 < x1) ? x1 : x0;
    w = (uint32_t) (xb - xa);
    /* _vXfer1bpp reverses each source byte and either pre-shifts the
       mask or supplies (source X & 7) in the control word. */
    uint32_t offset = dev->gfx.grm_mask_ctl & 7u;
    if (!w || w > 32u - offset || (dev->gfx.grm_mask_ctl & ~7u) != 0x1F00u)
        return;

    uint32_t mask = dev->gfx.grm_mask >> offset;
    uint32_t bg = cobalt_gfx_pack_color(dev->gfx.grm_tag_dst, dev->gfx.grm_color0);
    /* Transparent text leaves clear bits untouched. Opaque 1bpp
       expansion (0xA000) uses the same foreground bit polarity. */
    if (dev->gfx.grm_mode == 0x2000u) {
        for (i = 0; i < w; i++)
            if ((mask >> i) & 1u)
                cobalt_gfx_surf_write(dev, pb_d, wc_d, xa + (int) i, y0, fg);
    } else {
        for (i = 0; i < w; i++) {
            uint32_t col = ((mask >> i) & 1u) ? fg : bg;
            cobalt_gfx_blit_pixel(dev, pb_d, wc_d, xa + (int) i, y0, col);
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

        if (np == 0xFFFFFFFFu || i + np >= nwords) {
            cobalt_gfx_trace(dev, 'X', slot, w, i);
            break;
        }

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
                                cobalt_gfx_tiled_pixel(dev, pb, wcols, xb0 + lane, y, (uint8_t) (p[2] >> ((lane & 3u) * 8)));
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
        } else if (w == 0x92CA9020u) {
            dev->gfx.grm_rop = cobalt_gfx_payload_word(dev, slot, i + 1u);
        } else if (w == 0x924A5040u) {
            dev->gfx.grm_key_ctl = cobalt_gfx_payload_word(dev, slot, i + 1u);
            dev->gfx.grm_key = cobalt_gfx_payload_word(dev, slot, i + 2u);
        } else if (w == 0x91CA1020u) {
            dev->gfx.grm_color0 = cobalt_gfx_payload_word(dev, slot, i + 1u);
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
        } else if (w == 0x04A42040u) {
            dev->gfx.grm_pattern[0] = cobalt_gfx_payload_word(dev, slot, i + 1u);
            dev->gfx.grm_pattern[1] = cobalt_gfx_payload_word(dev, slot, i + 2u);
        } else if (w == 0x04841020u) {
            dev->gfx.grm_mask = cobalt_gfx_payload_word(dev, slot, i + 1u);
            dev->gfx.grm_solid_active = 0;
            dev->gfx.grm_nverts = 0;
        } else if (w == 0x04640020u) {
            dev->gfx.grm_mask_ctl = cobalt_gfx_payload_word(dev, slot, i + 1u);
        } else if (w == 0x98250160u) {
            cobalt_gfx_set_clip(dev, slot, i + 1u);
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
                        cobalt_gfx_fill_quad(dev, dev->gfx.grm_vx, dev->gfx.grm_vy, dev->gfx.grm_color1);
                        dev->gfx.grm_nverts = 0;
                    }
                }
            }
        } else if (w == 0x18A33068u) {
            uint32_t lane;
            uint32_t dst_id = (dev->gfx.grm_tag_dst >> 19) & 0x3Fu;
            uint32_t src_id = (dev->gfx.grm_tag_src >> 19) & 0x3Fu;
            int dma_span = dev->gfx.grm_draw_cmd == 0x20008000u &&
                           dev->gfx.grm_src_mode == 0x62000000u &&
                           ((dst_id == 9u) != (src_id == 9u));

            dev->gfx.grm_solid_active = 0;
            if (dma_span) {
                if (dev->gfx.grm_nqverts < 2u) {
                    for (lane = 0; lane < 4u; lane++)
                        dev->gfx.grm_qu[dev->gfx.grm_nqverts][lane] = cobalt_gfx_payload_word(dev, slot, i + 1u + lane);
                    dev->gfx.grm_nqverts++;
                    if (dev->gfx.grm_nqverts == 2u) {
                        cobalt_gfx_exec_dma68(dev);
                        dev->gfx.grm_nqverts = 0;
                    }
                }
            } else if (dev->gfx.grm_nqverts < 4u) {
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

/* Little-endian trace on x86 hosts. U/S records include padded user words.
   The timer scale is cycles per microsecond in 32.32 fixed point. */
void
cobalt_gfx_trace(co_t *dev, char kind, uint32_t slot, uint32_t value, uint32_t seq)
{
    FILE *out = dev->gfx.trace;
    if (!out)
        return;

    uint64_t ms = 0;
#ifdef USE_AUTOMATION
    ms = automation_elapsed_ms();
#endif
    uint64_t clock[3] = { ms, tsc, TIMER_USEC };
    uint32_t header[5] = { (uint32_t) kind, slot, value, seq, dev->gfx.ctrl[CO_GFX_REG_EVENT] };
    fwrite(clock, sizeof(clock), 1, out);
    fwrite(header, sizeof(header), 1, out);
    if (kind == 'U' || kind == 'S') {
        uint32_t words = ((value >> 3) & 0x1ffu) * 8u;
        for (uint32_t i = 0; i < words; i++) {
            uint32_t w = cobalt_gfx_payload_word(dev, slot, i);
            fwrite(&w, sizeof(w), 1, out);
        }
    }
}

/* ---- Packet completion and scheduling ---- */

#define CO_FIFO_SIZE(d) (sizeof((d)->gfx.fifo_page) / sizeof((d)->gfx.fifo_page[0]))

/* Keep one completion visible until EVENT is cleared. Do not snapshot the
   payload here: the driver owns its slot until pending is cleared. */
void
cobalt_gfx_fifo_run(co_t *dev)
{
    if (dev->gfx.busy || (dev->gfx.ctrl[CO_GFX_REG_EVENT] & CO_GFX_EVENT_IRQ_BITS))
        return;

    if (!dev->gfx.fifo_count)
        return;

    dev->gfx.pkt_page = dev->gfx.fifo_page[dev->gfx.fifo_head];
    dev->gfx.fifo_head = (dev->gfx.fifo_head + 1) % CO_FIFO_SIZE(dev);
    dev->gfx.fifo_count--;
    dev->gfx.busy = 1;
    cobalt_gfx_trace(dev, 'D', dev->gfx.pkt_page, dev->gfx.fifo_count, 0);
    timer_set_delay_u64(&dev->gfx.complete_timer, TIMER_USEC * (20 + dev->gfx.packet_us));
}

void
cobalt_gfx_complete(void *priv)
{
    co_t *dev = priv;
    uint32_t slot = dev->gfx.pkt_page;
    uint32_t last_user = dev->gfx.chain_user;
    uint32_t last_desc = dev->gfx.chain_desc;
    uint32_t count = dev->gfx.chain_count;

    cobalt_gfx_trace(dev, count ? 'P' : 'T', slot, dev->gfx.kick_pending, count);
    for (;;) {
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
                cobalt_gfx_trace(dev, 'U', slot, desc, seq);
                dev->gfx.last_draw_seq = seq;
                cobalt_gfx_exec_user(dev, slot, desc);
            } else
                cobalt_gfx_trace(dev, 'S', slot, desc, seq);
        } else {
            cobalt_gfx_trace(dev, 'L', slot, desc, 0);
        }

        last_desc = desc;

        /* Clear the pending bit in the in-memory descriptor; SGCOMP spins on it. */
        cobalt_gfx_slot_write32(dev, slot, desc & ~1u);
        cobalt_gfx_trace(dev, 'C', slot, desc, count);
        count++;

        cobalt_gfx_log("CO: GFX chain slot=%05X desc=%08X next=%05X\n",
                       slot, desc, next);

        if (next == slot || next == 0 || next >= 0x80000)
            break;

        slot = next;
        /* A fence ends this dispatch even when the next descriptor is
           already pending. SGCOMP re-links it via the context head after
           the interrupt. Consuming it now merges two serial completions. */
        if (desc & 2u) {
            if (dev->gfx.trace && (cobalt_gfx_slot_read32(dev, slot) & 1))
                cobalt_gfx_trace(dev, 'W', slot, desc, count);
            break;
        }
        if (dev->gfx.packet_us || count >= 512) {
            if (cobalt_gfx_slot_read32(dev, slot) & 1) {
                dev->gfx.pkt_page = slot;
                if (dev->gfx.packet_us) {
                    dev->gfx.chain_count = count;
                    dev->gfx.chain_user = last_user;
                    dev->gfx.chain_desc = last_desc;
                }
                timer_set_delay_u64(&dev->gfx.complete_timer,
                                    TIMER_USEC * (dev->gfx.packet_us ? dev->gfx.packet_us : 20));
                return;
            }
            break;
        }
    }

    dev->gfx.chain_count = dev->gfx.chain_user = dev->gfx.chain_desc = 0;

    dev->gfx.busy = 0;
    dev->gfx.pkt_page = slot;
    /* A queued kick can revisit an already retired context link after
       EVENT is acknowledged. SGCOMP's DPC still needs the completed
       user offset in PKT. Only stop an empty kick at its own offset
       if that offset is still selected. */
    if (count || (dev->gfx.ctrl[CO_GFX_REG_PKT] >> 12) == slot)
        dev->gfx.ctrl[CO_GFX_REG_PKT] = (slot << 12) | 0x400;
    if (!count && dev->gfx.trace)
        cobalt_gfx_trace(dev, 'E', slot, cobalt_gfx_slot_read32(dev, slot), dev->gfx.ctrl[CO_GFX_REG_PKT]);

    if (dev->gfx.kick_pending) {
        dev->gfx.kick_pending = 0;
        if (count == 0) {
            cobalt_gfx_start(dev, slot);
            return;
        }
    }

    if (!count) {
        cobalt_gfx_fifo_run(dev);
        return;
    }

    /* When user work ran, point 0x185C8 at the last user descriptor so the DPC
       records its sequence word (+0xC) and resets the idle counter; otherwise
       leave 0x185C8 at zero so the DPC counts an idle completion. */
    dev->gfx.shadow[0] = 0;
    dev->gfx.shadow[2] = last_user ? (last_user << 12) : 0;
    /* Fence descriptors (bit 1 set, e.g. flags 3 or 7 from _DrvSynchronize) wake
       the 0x8 completion event (RNode+0x560), which the DPC signals only when
       interrupt status bit 0x40000000 is present. */
    dev->gfx.ctrl[CO_GFX_REG_EVENT] |= (last_desc & 2u) ? 0x60000000 : 0x20000000;

    cobalt_gfx_trace(dev, 'I', last_user, last_desc, count);
    ioapic_intin_irq(VW_CO_APIC_RE, 1, 1);
}

void
cobalt_gfx_start(co_t *dev, uint32_t page)
{
    cobalt_gfx_trace(dev, dev->gfx.busy ? 'B' : 'K', page, dev->gfx.pkt_page, 0);
    if (dev->gfx.packet_us) {
        /* Capacity is a host-side bound, not a measured Cobalt property.
           Never overwrite an older doorbell on overflow. */
        if (dev->gfx.fifo_count == CO_FIFO_SIZE(dev)) {
            cobalt_gfx_trace(dev, 'O', page, dev->gfx.fifo_count, 0);
            return;
        }
        dev->gfx.fifo_page[(dev->gfx.fifo_head + dev->gfx.fifo_count) % CO_FIFO_SIZE(dev)] = page & 0x7ffffu;
        dev->gfx.fifo_count++;
        cobalt_gfx_trace(dev, 'Q', page, dev->gfx.fifo_count, 0);
        cobalt_gfx_fifo_run(dev);
        return;
    }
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
