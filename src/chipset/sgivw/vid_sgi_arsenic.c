/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Arsenic Display ASIC device emulation.
 *
 * Authors: Dmitry Borisov, <di.sean@protonmail.com>
 *
 *          Copyright 2024 Dmitry Borisov
 */
#include <86box/sgivw/vid_sgi_arsenic.h>
#include <86box/sgivw/vid_sgi_arsenic_reset.h>

#ifdef ENABLE_ARSENIC_LOG
int ars_do_log = ENABLE_ARSENIC_LOG;

static void
arsenic_log(const char *fmt, ...)
{
    va_list ap;

    if (ars_do_log) {
        va_start(ap, fmt);
        pclog_ex(fmt, ap);
        va_end(ap);
    }
}
#else
#    define arsenic_log(fmt, ...)
#endif

static uint32_t arsenic_mmio_decode_address(uint32_t addr);

static uint8_t
arsenic_mmio_read8(uint32_t addr, void* priv)
{
    const ars_t *dev   = priv;
    uint32_t     idx   = arsenic_mmio_decode_address(addr);
    uint8_t      ret   = (uint8_t) (dev->regs[idx] >> ((addr & 3) * 8));

    /*
     * The Linux dbe driver states that all I/O access for Arsenic must be 32-bit size.
     * However, the PROM attempts a byte access to 0x10003, 0x30008, 0x20004, and 0x40002.
     */
    arsenic_log("ARS: [R08] [%X] --> %X\n", addr & VW_ARS_IO_DECODE_MASK, ret);

    return ret;
}

static uint16_t
arsenic_mmio_read16(uint32_t addr, void* priv)
{
    const ars_t *dev = priv;
    uint32_t     idx = arsenic_mmio_decode_address(addr & ~1);
    uint16_t     ret = (uint16_t) (dev->regs[idx] >> ((addr & 2) * 8));

    arsenic_log("ARS: [R16] [%X] --> %X\n", addr, ret);
    return ret;
}

static inline uint32_t
arsenic_mmio_decode_address(uint32_t addr)
{
    addr &= VW_ARS_IO_DECODE_MASK;
    addr /= sizeof(uint32_t);

    /*
     * TODO: This is not quite right.
     * For example, the chip decodes [0x80048, 0x80088, 0x800C8] as 0x80008.
     *
     * For now, we wrap around at the end of the dev->regs[] buffer.
     */
    addr = MIN(addr, VW_ARS_IO_DECODE_MAX);

    /*
     * During POST test, the PROM attempts to read from the following "undefined" registers:
     * 0x10050, 0x2000C, 0x30010, 0x40008, 0x80024.
     *
     * Some undefined registers are wired to the previous defined range:
     * 0x10050 --> 0x10000
     * 0x10054 --> 0x10004
     * 0x10058 --> 0x10008
     * ... (and so on)
     */

    /* 0x10050 - 0x1FFFC */
    if (addr > VW_ARS_REG_VC_START_POS && addr < VW_ARS_REG_OVERLAY_PARAMS)
        addr -= (VW_ARS_REG_VC_START_POS - VW_ARS_REG_RETRACE_POS) + 1;  /* Map to 0x10000 - 0x1004C */
    /* 0x48080 - 0x4FFFC */
    else if (addr > VW_ARS_REG_MODE_REGS_END && addr < VW_ARS_REG_COLOR_MAP_START)
        addr -= (VW_ARS_REG_MODE_REGS_END - VW_ARS_REG_MODE_REGS_START) + 1;
    /* 0x70014 - 0x77FFC */
    else if (addr > VW_ARS_REG_CURSOR_MAP_END && addr < VW_ARS_REG_CURSOR_DATA_START)
        addr -= (VW_ARS_REG_CURSOR_MAP_END - VW_ARS_REG_CURSOR_POS) + 1;
    /* 0x78100 - 0x7FFFC */
    else if (addr > VW_ARS_REG_CURSOR_DATA_END && addr < VW_ARS_REG_VIDEO_CAPTURE_CTRL_0)
        addr -= (VW_ARS_REG_CURSOR_DATA_END - VW_ARS_REG_CURSOR_DATA_START) + 1;
    /* 0x80024 */
    else if (addr == VW_ARS_REG_VIDEO_CAPTURE_CTRL_8 + 1)
        addr -= (VW_ARS_REG_VIDEO_CAPTURE_CTRL_8 - VW_ARS_REG_VIDEO_CAPTURE_CTRL_0) + 1;

    return addr;
}


static void
arsenic_mmio_write8(uint32_t addr, uint8_t val, void* priv)
{
    ars_t   *dev   = priv;
    uint32_t idx   = arsenic_mmio_decode_address(addr & ~3);
    uint32_t shift = (addr & 3) * 8;

    dev->regs[idx] = (dev->regs[idx] & ~(0xFFu << shift)) | ((uint32_t) val << shift);
    arsenic_log("ARS: [W08] [%X] <-- %X\n", addr, val);
}

static void
arsenic_mmio_write16(uint32_t addr, uint16_t val, void* priv)
{
    ars_t   *dev   = priv;
    uint32_t idx   = arsenic_mmio_decode_address(addr & ~3);
    uint32_t shift = (addr & 2) * 8;

    dev->regs[idx] = (dev->regs[idx] & ~(0xFFFFu << shift)) | ((uint32_t) val << shift);
    arsenic_log("ARS: [W16] [%X] <-- %X\n", addr, val);
}

static uint32_t
arsenic_mmio_read32(uint32_t addr, void* priv)
{
    const ars_t *dev = priv;
    uint32_t ret;

    assert((addr & 0x3) == 0);

    addr = arsenic_mmio_decode_address(addr);

    ret = dev->regs[addr];

    switch (addr) {
        case VW_ARS_REG_CRT_I2C_CTRL: {
            ret = (VW_ARS_I2C_SDA_LOW | VW_ARS_I2C_SCL_LOW);

            if (i2c_gpio_get_scl(dev->crt_i2c))
                ret &= ~VW_ARS_I2C_SCL_LOW;

            if (i2c_gpio_get_sda(dev->crt_i2c))
                ret &= ~VW_ARS_I2C_SDA_LOW;
            break;
        }

        case VW_ARS_REG_LCD_I2C_CTRL: {
            ret = (VW_ARS_I2C_SDA_LOW | VW_ARS_I2C_SCL_LOW);

            if (i2c_gpio_get_scl(dev->lcd_i2c))
                ret &= ~VW_ARS_I2C_SCL_LOW;

            if (i2c_gpio_get_sda(dev->lcd_i2c))
                ret &= ~VW_ARS_I2C_SDA_LOW;
            break;
        }

        case VW_ARS_REG_COLOR_MAP_FIFO_STATUS:
            /* Free room in the colour map FIFO.  Linux sgivwfb waits for
               this to be non-zero, the Windows NT HAL leaves its loop when
               it reads 0 or at least 0x30, and the SGI bootvid keeps
               waiting while the value is 0x30 or less.  Report the FIFO as
               having room so all three get past the wait. */
            ret = 0x0000003F;
            break;

        default:
            break;
    }

    arsenic_log("ARS: [R32] [%X] --> %X\n", addr * sizeof(uint32_t), ret);
    return ret;
}


/* The display reads its pixels out of system memory; there is no VRAM of
   its own.  The PROM enables the linear frame buffer in FB_CTRL, puts the
   pixel height in FB_HEIGHT and then draws 1024x768 in 8 bpp, so this first
   cut of the output path copies that rectangle straight into 86Box's 32-bit
   frame buffer, one colour map entry per pixel. */
#define ARS_FB_WIDTH   1024
#define ARS_FB_HEIGHT  768

/* The cursor is a 32x32 glyph of two-bit pixels (64 words of storage, as the
   Linux visws header describes) drawn over the frame buffer with the three
   colours in CRS_CMAP.  A pixel value of 3 has no colour and leaves the
   picture alone. */
#define ARS_CURSOR_W 32
#define ARS_CURSOR_H 32

/* The 1600SW answers a one-byte status query at I2C address 0x38 (0x71 in
   the driver's 8-bit notation); mli2cFlatPanelStatus() in SGCOMP.SYS reads it
   before it will look at the panel EDID.  Report "present and ready". */
#define ARS_PANEL_STATUS_ADDR 0x38
#define ARS_PANEL_STATUS_READY 0x01

/* EDID segment pointer (0x51) and DDC/CI (0x53), both of which
   pCoDDC_GetEDID() in SGCOMP.SYS reads before it accepts a panel EDID. */
#define ARS_EDID_SEGMENT_ADDR 0x51
#define ARS_DDC_CI_ADDR       0x53

static uint8_t
arsenic_i2c_stub_start(void *bus, uint8_t addr, uint8_t read, void *priv)
{
    return 1;
}

static uint8_t
arsenic_i2c_stub_read(void *bus, uint8_t addr, void *priv)
{
    return 0;
}

static uint8_t
arsenic_i2c_stub_write(void *bus, uint8_t addr, uint8_t data, void *priv)
{
    return 1;
}

static uint8_t
arsenic_panel_status_start(void *bus, uint8_t addr, uint8_t read, void *priv)
{
    return 1;
}

static uint8_t
arsenic_panel_status_read(void *bus, uint8_t addr, void *priv)
{
    return ARS_PANEL_STATUS_READY;
}

static uint8_t
arsenic_panel_status_write(void *bus, uint8_t addr, uint8_t data, void *priv)
{
    return 1;
}

/* EDID for the SGI 1600SW flat panel that the Visual Workstation's
   36-pin OpenLDI connector drives.  The detailed timing is the one the
   Linux visws driver carries for the panel (dbeVTimings, DBE_VT_1600_1024_60:
   106.913 MHz, 1670x1067 total, hsync 1630..1650, vsync 1027..1030), which
   works out to 60.0 Hz.  The panel hangs off the Arsenic LCD I2C bus rather
   than the CRT one. */
static const uint8_t arsenic_lcd_edid[128] = {
    0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x4C, 0xE9, 0x20, 0x03,
    0x00, 0x00, 0x00, 0x00, 0x01, 0x09, 0x01, 0x03, 0xA0, 0x00, 0x00, 0x78,
    0x0A, 0xEE, 0x91, 0xA3, 0x54, 0x4C, 0x99, 0x26, 0x0F, 0x50, 0x54, 0x00,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0xC3, 0x29, 0x40, 0x46, 0x60, 0x00,
    0x2B, 0x40, 0x1E, 0x14, 0x33, 0x00, 0x6F, 0xEB, 0x10, 0x00, 0x00, 0x1E,
    0x00, 0x00, 0x00, 0xFC, 0x00, 0x53, 0x47, 0x49, 0x20, 0x31, 0x36, 0x30,
    0x30, 0x53, 0x57, 0x0A, 0x0A, 0x0A, 0x00, 0x00, 0x00, 0xFD, 0x00, 0x32,
    0x4B, 0x1E, 0x5A, 0x78, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x06,
};

/* One frame buffer pixel in 86Box's XXRRGGBB format.  The colour mode in the
   WID table (bits 4..2 of mode_regs[0]) says how a pixel is laid out: the
   Linux driver uses I8 for 8 bpp, RGBA5 for 16 bpp and RGB8 for 32 bpp. */
static uint32_t
arsenic_decode_pixel(ars_t *dev, uint32_t v)
{
    switch (dev->fb_bpp) {
        case 2:
            switch (dev->fb_cmode) {
                case 3:
                    /* RGB4: four bits per channel, as the WID name says and
                       as both SGI miniports that use 16 bpp expect. */
                    {
                        uint32_t r = (v >> 12) & 0x0f;
                        uint32_t g = (v >> 8) & 0x0f;
                        uint32_t b = (v >> 4) & 0x0f;

                        return 0xff000000 | ((r * 17) << 16) | ((g * 17) << 8) | (b * 17);
                    }

                case 6:
                    /* RGBA5: five bits each, alpha in the lowest bit. */
                    {
                        uint32_t r = (v >> 11) & 0x1f;
                        uint32_t g = (v >> 6) & 0x1f;
                        uint32_t b = (v >> 1) & 0x1f;

                        return 0xff000000 | (((r << 3) | (r >> 2)) << 16) |
                               (((g << 3) | (g >> 2)) << 8) | ((b << 3) | (b >> 2));
                    }

                default:
                    /* ARGB5 and anything else the table does not name. */
                    {
                        uint32_t r = (v >> 10) & 0x1f;
                        uint32_t g = (v >> 5) & 0x1f;
                        uint32_t b = v & 0x1f;

                        return 0xff000000 | (((r << 3) | (r >> 2)) << 16) |
                               (((g << 3) | (g >> 2)) << 8) | ((b << 3) | (b >> 2));
                    }
            }

        case 4:
            /* 32 bpp pixels use the same packing as the colour map,
               0xRRGGBB00, with a zero in the lowest byte: a sample of the
               desktop background reads 3A6EA500 and the button face
               D4D0C800.  Decoding the word as 00RRGGBB put the blue
               channel into green and turned the blue desktop green. */
            return 0xff000000 | ((v >> 8) & 0x00ffffff);

        default: {
            uint8_t idx = (uint8_t) v;

            v = dev->regs[VW_ARS_REG_COLOR_MAP_START + idx];

            return 0xff000000 | (v >> 8);
        }
    }
}

static uint32_t
arsenic_pixel(ars_t *dev, uint32_t base, uint32_t pos)
{
    uint32_t addr = base + pos;
    uint32_t v = (dev->fb_bpp == 4) ? mem_readl_phys(addr) :
                 (dev->fb_bpp == 2) ? mem_readw_phys(addr) : mem_readb_phys(addr);

    return arsenic_decode_pixel(dev, v);
}

/* One pixel of an 8 bpp tile: the colour map entry holds R<<24|G<<16|B<<8. */
static uint32_t
arsenic_index_pixel(ars_t *dev, uint8_t idx)
{
    uint32_t v = dev->regs[VW_ARS_REG_COLOR_MAP_START + idx];

    /* Colour map entries use the same 0xRRGGBB00 packing as 32 bpp pixels. */
    return 0xff000000 | (v >> 8);
}

static void
arsenic_cursor_rect(ars_t *dev, uint32_t *line[], int width, int height, int restore)
{
    int row, col;

    for (row = 0; row < ARS_CURSOR_H; row++) {
        int py = dev->cursor_y + row;

        if ((py < 0) || (py >= height))
            continue;

        for (col = 0; col < ARS_CURSOR_W; col++) {
            int      px = dev->cursor_x + col;
            uint32_t bit, word, value, c;

            if ((px < 0) || (px >= width))
                continue;

            if (restore) {
                uint32_t base = dev->regs[VW_ARS_REG_FB_CTRL] & 0xfffffe00;

                line[py][px] = arsenic_pixel(dev, base,
                                             (uint32_t) py * dev->fb_stride +
                                             (uint32_t) px * dev->fb_bpp);
                continue;
            }

            bit   = (uint32_t) (row * ARS_CURSOR_W + col) * 2;
            word  = dev->regs[VW_ARS_REG_CURSOR_DATA_START + (bit >> 5)];
            value = (word >> (30 - (bit & 31))) & 0x03;

            /* 0 is transparent; 1..3 pick one of the three colours. */
            if (value == 0)
                continue;

            c = dev->regs[VW_ARS_REG_CURSOR_MAP_START + (value - 1)];

            line[py][px] = 0xff000000 | (c >> 8);
        }
    }
}

static void
arsenic_draw_cursor(ars_t *dev, uint32_t *line[], int width, int height)
{
    uint32_t ctl = dev->regs[VW_ARS_REG_CURSOR_CTRL];
    uint32_t pos = dev->regs[VW_ARS_REG_CURSOR_POS];

    /* Erase whatever the last frame left behind. */
    if (dev->cursor_on)
        arsenic_cursor_rect(dev, line, width, height, 1);

    dev->cursor_on = 0;

    if (!(ctl & 0x00000001))
        return;

    /* The PROM packs the position as (y << 16) | x: its cursor move routine
       at 0xF4E090 shifts the row by 16, and the value it writes back
       (0x01200280 for (640, 288)) only decodes that way. */
    dev->cursor_x = (int) (pos & 0x0fff);
    dev->cursor_y = (int) ((pos >> 16) & 0x0fff);

    arsenic_cursor_rect(dev, line, width, height, 0);
    dev->cursor_on = 1;
}

static void
arsenic_blit_frame(ars_t *dev)
{
    uint32_t  fb    = dev->regs[VW_ARS_REG_FB_CTRL];
    uint32_t  base;
    uint32_t  tile;
    int       tiles;
    int       rhs;
    int       tile_cols = 0;
    int       depth;
    int       width  = ARS_FB_WIDTH;
    int       have_width = 0;
    int       height;
    int       size_h = 0;

    /* Nothing is on screen until the firmware has enabled the linear
       frame buffer and told us where it is. */
    if (!(fb & 0x00000003))
        return;

    /* Bit fields as defined by the Linux visws frame buffer driver
       (FRM_CONTROL/FRM_SIZE_TILE/FRM_SIZE_PIXEL): the tile pointer is held
       in bits 31..9, so masking it off gives the physical address back. */
    base = fb & 0xfffffe00;

    /* FRM_SIZE_TILE: width in full 512-byte tiles (bits 12..5), a partial
       tile in 32-byte units (bits 4..0), and the depth in bits 14..13. */
    tile   = dev->regs[VW_ARS_REG_FB_PARAMS];
    tiles  = (int) ((tile >> 5) & 0xff);
    rhs    = (int) (tile & 0x1f);
    depth  = (int) ((tile >> 13) & 0x03);

    /* 0 = 8 bpp through the colour map, 1 = 16 bpp, 2 = 32 bpp. */
    dev->fb_bpp = (depth == 0) ? 1 : ((depth == 1) ? 2 : 4);

    /* The WID table says how the pixels are packed. */
    dev->fb_cmode = (int) ((dev->regs[VW_ARS_REG_MODE_REGS_START] >> 2) & 0x07);

    /* Linear scanout uses a padded line pitch from FRM_SIZE_TILE. */
    dev->fb_stride = tiles * 512;

    if ((fb & 0x00000002) != 0) {
        /* In linear mode the active width comes from the video timing; it only
           replaces the tile count when the guest left the leftover field at
           zero and drew fewer bytes than the tile count implies (the boot video
           draws 640-byte lines into a two-tile pitch). */
        uint32_t hb = dev->regs[VW_ARS_REG_RETRACE_HBLANK];
        int      hd = ((int) ((hb >> 12) & 0x0fff) + 7) & ~7;
        int      hbytes = hd * dev->fb_bpp;

        if ((hd >= 320) && (hd <= 2048) && (hbytes > 0) && (hbytes <= 4096)) {
            dev->fb_stride = (hbytes + 511) & ~511;
            if ((rhs == 0) && (hbytes < (tiles * 512)))
                dev->fb_stride = hbytes;

            /* The pitch is padded to whole tiles; the visible width is not. */
            width      = hd;
            have_width = 1;
        }

        /* 0x10010 (VBLANK_ON/OFF) is kept for the existing linear fallback. */
        {
            uint32_t size = dev->regs[VW_ARS_REG_RETRACE_VBLANK];
            int      sw   = (int) ((size >> 12) & 0x0fff);
            int      sh   = (int) (size & 0x0fff);
            int      sbytes;
            int      fbh = (int) ((dev->regs[VW_ARS_REG_FB_HEIGHT] >> 16) & 0xffff);

            if ((sw >= 320) && (sw <= 2048) && (sh >= 200) && (sh <= 1200) &&
                ((fbh == 0) || (fbh == sh))) {
                sbytes = sw * dev->fb_bpp;
                if ((sbytes > 0) && (sbytes <= dev->fb_stride) &&
                    ((dev->fb_stride - sbytes) < 512)) {
                    size_h = sh;
                    if (!have_width) {
                        width      = sw;
                        have_width = 1;
                    }
                }
            }
        }

        if (dev->fb_stride <= 0)
            dev->fb_stride = ARS_FB_WIDTH * dev->fb_bpp;
    } else {
        /* Tiled scanout: FRM_SIZE_TILE holds the number of complete 512-byte
           tiles per line in bits 12..5 and the remaining 32-byte units in bits
           4..0 (SGCOMP's floor(width / 512) and (width % 512) / 32).  Each tile
           table column is one such tile, so a non-empty remainder adds one
           partial tile column. */
        int line_bytes = (tiles * 512) + (rhs * 32);
        int line_px    = line_bytes / dev->fb_bpp;

        tile_cols = tiles + ((rhs != 0) ? 1 : 0);

        /* The active pixel width is HCMAP's upper field (VTP horizontal
           active width).  Use it when it fits inside the line's tile bytes;
           otherwise fall back to the width encoded by FRM_SIZE_TILE. */
        {
            int active_w = (int) ((dev->regs[VW_ARS_REG_RETRACE_HCOLOR_MAP] >> 12) & 0x0fff);

            if ((active_w >= 320) && (active_w <= 2048) &&
                (line_px > 0) && (active_w <= line_px)) {
                width      = active_w;
                have_width = 1;
            } else if ((line_px > 0) && (line_px <= 2048)) {
                width      = line_px;
                have_width = 1;
            }
        }
    }

    if (!have_width) {
        width = dev->fb_stride / dev->fb_bpp;
        if ((width <= 0) || (width > 2048))
            width = ARS_FB_WIDTH;
    }

    /* FB_HEIGHT carries the panel height in its upper half. */
    height = (int) ((dev->regs[VW_ARS_REG_FB_HEIGHT] >> 16) & 0xffff);
    if (height <= 0)
        height = ARS_FB_HEIGHT;
    if (size_h > 0)
        height = size_h;

    /* Never write outside the frame buffer the renderer gave us. */
    if (width > dev->monitor->target_buffer->w)
        width = dev->monitor->target_buffer->w;
    if (height > dev->monitor->target_buffer->h)
        height = dev->monitor->target_buffer->h;

    /* FRM_CONTROL bit 1 selects linear scanout.  With it clear the frame
       buffer address is a table of 16-bit entries holding the top 16 bits
       of 64 KB tile addresses, each a 512-byte by 128-line tile. */
    if (((fb & 0x00000002) == 0) && ((tiles > 0) || (rhs > 0))) {
        if (dev->fb_bpp == 1 && rhs == 0) {
            /* The 8 bpp set-up mode leaves the remainder empty and has
               SETUPDD draw 1024-byte rows at a 0x2000-byte stride from the
               first tile's physical address; keep scanning that layout. */
            uint32_t taddr = 0;
            int      i;

            for (i = 0; (i < 4096) && (taddr == 0); i++)
                taddr = (uint32_t) mem_readw_phys(base + (uint32_t) i * 2) << 16;

            if (taddr != 0) {
                uint32_t pitch = 0x2000;
                int      y;

                for (y = 0; y < height; y++) {
                    const uint8_t *src = mem_phys_ptr(taddr + (uint32_t) y * pitch, (uint32_t) width);
                    int             c;

                    if (src == NULL)
                        continue;

                    for (c = 0; c < width; c++)
                        dev->monitor->target_buffer->line[y][c] = arsenic_index_pixel(dev, src[c]);
                }
            }
        } else {
            /* Standard tile layout: each 64 KB tile holds 128 lines of 512
               bytes, and the table lists the tiles of each 128-line band. */
            int      pixels_per_tile = 512 / dev->fb_bpp;
            int      cols  = tile_cols;
            int      bands = (height + 127) >> 7;
            uint32_t tbase[256]; /* 2048 x 2048 at four bytes per pixel */
            int      n = bands * cols;
            int      y;

            if (n > (int) (sizeof(tbase) / sizeof(tbase[0])))
                n = (int) (sizeof(tbase) / sizeof(tbase[0]));

            for (y = 0; y < n; y++)
                tbase[y] = (uint32_t) mem_readw_phys(base + (uint32_t) y * 2) << 16;

            for (y = 0; y < height; y++) {
                int band = y >> 7;
                int row  = y & 127;
                int c;

                for (c = 0; (c < cols) && ((c * pixels_per_tile) < width); c++) {
                    int      idx = band * cols + c;
                    int      x0  = c * pixels_per_tile;
                    int      len = width - x0;
                    uint32_t addr;
                    const uint8_t *src;

                    if (idx >= n)
                        break;
                    if (len > pixels_per_tile)
                        len = pixels_per_tile;
                    if (tbase[idx] == 0)
                        continue;

                    addr = tbase[idx] + (uint32_t) row * 512;
                    src  = mem_phys_ptr(addr, (uint32_t) (len * dev->fb_bpp));
                    for (int i = 0; i < len; i++) {
                        uint32_t pos = (uint32_t) (i * dev->fb_bpp);
                        uint32_t pixel;

                        if (!src)
                            pixel = arsenic_pixel(dev, addr, pos);
                        else {
                            uint32_t v = src[pos];
                            if (dev->fb_bpp >= 2)
                                v |= (uint32_t) src[pos + 1] << 8;
                            if (dev->fb_bpp == 4)
                                v |= ((uint32_t) src[pos + 2] << 16) | ((uint32_t) src[pos + 3] << 24);
                            pixel = arsenic_decode_pixel(dev, v);
                        }
                        dev->monitor->target_buffer->line[y][x0 + i] = pixel;
                    }
                }
            }
        }

        if ((dev->monitor->mon_xsize != width) ||
            (dev->monitor->mon_ysize != height) ||
            video_force_resize_get_monitor(dev->monitor)) {
            dev->monitor->mon_xsize = width;
            dev->monitor->mon_ysize = height;

            set_screen_size_monitor(width, height, dev->monitor);
            video_force_resize_set_monitor(0, dev->monitor);
        }

        /* Tiled scanout rebuilds the frame, including the old cursor area.
           Do not restore that rectangle through the linear aperture. */
        dev->cursor_on = 0;
        arsenic_draw_cursor(dev, dev->monitor->target_buffer->line, width, height);
        video_blit_memtoscreen_monitor(0, 0, width, height, dev->monitor);
        return;
    }

    /* Only the parts of the frame buffer that actually changed are converted.
       The frame buffer is plain system memory, so it has no write handlers of
       its own; a shadow copy plus a per-4K compare gives the same effect
       without converting a million pixels on every field. */
    {
        uint32_t total = (uint32_t) dev->fb_stride * height;
        uint32_t off;

        for (off = 0; off < total; off += 4096) {
            uint32_t       len = (total - off > 4096) ? 4096 : (total - off);
            const uint8_t *p   = mem_phys_ptr(base + off, len);
            uint32_t       i;

            if ((p != NULL) && (memcmp(p, dev->fb_shadow + off, len) == 0))
                continue;

            if (p != NULL)
                memcpy(dev->fb_shadow + off, p, len);

            for (i = 0; (i + (uint32_t) dev->fb_bpp) <= len; i += (uint32_t) dev->fb_bpp) {
                uint32_t pos = off + i;
                int      py  = (int) (pos / (uint32_t) dev->fb_stride);
                int      px  = (int) ((pos % (uint32_t) dev->fb_stride) /
                                      (uint32_t) dev->fb_bpp);

                if ((py >= height) || (px >= width))
                    continue;

                dev->monitor->target_buffer->line[py][px] = arsenic_pixel(dev, base, pos);
            }
        }

        dev->fb_valid = 1;
    }

    /* The OSD can reset the window size behind our back (the Force 4:3
       toggle and a settings restart both call reset_screen_size(), which
       drops it to the unscaled default), so re-assert the mode every time
       the OSD asks for a resize, not only when the mode itself changed. */
    if ((dev->monitor->mon_xsize != width) ||
        (dev->monitor->mon_ysize != height) ||
        video_force_resize_get_monitor(dev->monitor)) {
        dev->monitor->mon_xsize = width;
        dev->monitor->mon_ysize = height;

        set_screen_size_monitor(width, height, dev->monitor);
        video_force_resize_set_monitor(0, dev->monitor);
    }

    arsenic_draw_cursor(dev, dev->monitor->target_buffer->line, width, height);

    video_blit_memtoscreen_monitor(0, 0, width, height, dev->monitor);
}
/* Field rates the DBE can be programmed for, from the dot clock PLL and the
   total raster size: f = refclk * M / (N * 2^P) / (htotal * vtotal).  The
   27 MHz reference is the one the Linux visws timings fit (800x600 at 75 Hz
   comes out at exactly 49.5 MHz). */
static double
arsenic_refresh_hz(const ars_t *dev)
{
    uint32_t clk    = dev->regs[VW_ARS_REG_DOT_CLOCK];
    uint32_t xymax  = dev->regs[VW_ARS_REG_RETRACE_POS_MAX];
    int      m      = (int) (clk & 0xff) + 1;
    int      n      = (int) ((clk >> 8) & 0x3f) + 1;
    int      p      = (int) ((clk >> 14) & 0x03);
    int      htotal = (int) (xymax & 0xfff);
    int      vtotal = (int) ((xymax >> 12) & 0xfff);
    double   dotclk;
    double   hz;

    if (!(clk & 0x00100000) || (htotal == 0) || (vtotal == 0))
        return 0.0;

    dotclk = 27000000.0 * m / (n * (1 << p));
    hz     = dotclk / ((double) htotal * (double) vtotal);

    /* Anything outside a sane raster rate means the registers are not
       programmed yet. */
    if ((hz < 30.0) || (hz > 200.0))
        return 0.0;

    return hz;
}


static void
arsenic_blit_tick(void *priv)
{
    ars_t *dev = priv;
    double hz  = arsenic_refresh_hz(dev);
    uint64_t period;

    arsenic_blit_frame(dev);

    /* Follow the programmed field rate; fall back to 20 Hz until the
       firmware has set the dot clock up. */
    period = (hz > 0.0) ? (uint64_t) (1000000.0 / hz) : 50000ULL;
    timer_advance_u64(&dev->blit_timer, period * TIMER_USEC);
}

static void
arsenic_retrace(void *priv)
{
    ars_t   *dev  = priv;
    uint32_t max  = dev->regs[VW_ARS_REG_RETRACE_POS_MAX];
    uint32_t maxx = max & 0x0fff;
    uint32_t maxy = (max >> 12) & 0x0fff;
    uint32_t pos  = dev->regs[VW_ARS_REG_RETRACE_POS];
    uint32_t y    = (pos >> 12) & 0x0fff;

    if (maxx == 0)
        maxx = 1279;
    if (maxy == 0)
        maxy = 1023;

    y++;
    if (y > maxy)
        y = 0;

    /* x is left at the end of the line; software only uses y for vblank. */
    dev->regs[VW_ARS_REG_RETRACE_POS] = (maxx & 0x0fff) | ((y & 0x0fff) << 12);

    timer_advance_u64(&dev->retrace_timer, 1000 * TIMER_USEC);
}

static void
arsenic_mmio_write32(uint32_t addr, uint32_t val, void* priv)
{
    ars_t *dev = priv;
    uint32_t write_bits_mask;

    assert((addr & 0x3) == 0);

    addr = arsenic_mmio_decode_address(addr);

    arsenic_log("ARS: [W32] [%X] <-- %X\n", addr * sizeof(uint32_t), val);

    switch (addr) {
        /* 0x00000 - 0x0001C */
        case VW_ARS_REG_GENERAL_CTRL:
            write_bits_mask = 0x3FFFFFE0;
            break;
        case VW_ARS_REG_DOT_CLOCK:
            write_bits_mask = 0xFFFFFFFF;
            break;
        case VW_ARS_REG_CRT_I2C_CTRL:
        case VW_ARS_REG_LCD_I2C_CTRL:
            write_bits_mask = 0x00000003;
            break;
        case VW_ARS_REG_BIST:
        case VW_ARS_REG_SYSCLK_CTRL:
        case VW_ARS_REG_ID:
            write_bits_mask = 0;
            break;
        case VW_ARS_REG_POWER_CONFIG:
            write_bits_mask = 0x000000EF;
            break;

        /* 0x10000 - 0x1004C */
        case VW_ARS_REG_RETRACE_POS:
        case VW_ARS_REG_RETRACE_POS_MAX:
        case VW_ARS_REG_RETRACE_VSYNC:
        case VW_ARS_REG_RETRACE_HSYNC:
        case VW_ARS_REG_RETRACE_VBLANK:
        case VW_ARS_REG_RETRACE_HBLANK:
        case VW_ARS_REG_RETRACE_CTRL:
        case VW_ARS_REG_RETRACE_CLK:
        case VW_ARS_REG_RETRACE_INTR_CTRL_1:
        case VW_ARS_REG_RETRACE_INTR_CTRL_2:
        case VW_ARS_REG_LCD_HDRV:
        case VW_ARS_REG_LCD_VDRV:
        case VW_ARS_REG_LCD_DATA_ENABLE:
        case VW_ARS_REG_RETRACE_HPIX_ENABLE:
        case VW_ARS_REG_RETRACE_VPIX_ENABLE:
        case VW_ARS_REG_RETRACE_HCOLOR_MAP:
        case VW_ARS_REG_RETRACE_VCOLOR_MAP:
        case VW_ARS_REG_DID_START_POS:
        case VW_ARS_REG_CURSOR_START_POS:
        case VW_ARS_REG_VC_START_POS:
            // TODO: Should be dynamic:
            // 0x00FFFFFF, 0x0000007F, 0x00000000
            write_bits_mask = 0x00FFFFFF;
            break;

        /* 0x20000 - 0x20008 */
        case VW_ARS_REG_OVERLAY_PARAMS:
            write_bits_mask = 0x00003FFF;
            break;
        case VW_ARS_REG_OVERLAY_STATUS:
        case VW_ARS_REG_OVERLAY_CTRL:
            write_bits_mask = 0xFFFFFFFF;
            break;

        /* 0x30000 - 0x3000C */
        case VW_ARS_REG_FB_PARAMS:
            write_bits_mask = 0x0000FFFF;
            break;
        case VW_ARS_REG_FB_HEIGHT:
            write_bits_mask = 0xFFFF0000;
            break;
        case VW_ARS_REG_FB_STATUS:
        case VW_ARS_REG_FB_CTRL:
            write_bits_mask = 0xFFFFFFFF;
            break;

        /* 0x40000 - 0x40004 */
        case VW_ARS_REG_DID_STATUS:
        case VW_ARS_REG_DID_CTRL:
            write_bits_mask = 0xFFFFFFFF;
            break;

        /* 0x48000 */
        case VW_ARS_REG_COLOR_MAP_FIFO_STATUS:
            write_bits_mask = 0;
            break;

        /* 0x70000 - 0x70004 */
        case VW_ARS_REG_CURSOR_POS:
            write_bits_mask = 0xFFFFFFFF;
            break;
        case VW_ARS_REG_CURSOR_CTRL:
            write_bits_mask = 0x00000003;
            break;

        /* 0x80000 - 0x80020 */
        case VW_ARS_REG_VIDEO_CAPTURE_CTRL_0:
        case VW_ARS_REG_VIDEO_CAPTURE_CTRL_1:
            write_bits_mask = 0x00FFFFFF;
            break;
        case VW_ARS_REG_VIDEO_CAPTURE_CTRL_2:
            write_bits_mask = 0x0000001F;
            break;
        case VW_ARS_REG_VIDEO_CAPTURE_CTRL_3:
            write_bits_mask = 0x0000000D;
            break;
        case VW_ARS_REG_VIDEO_CAPTURE_CTRL_7:
            write_bits_mask = 0x0000FFFF;
            break;
        case VW_ARS_REG_VIDEO_CAPTURE_CTRL_4:
        case VW_ARS_REG_VIDEO_CAPTURE_CTRL_5:
        case VW_ARS_REG_VIDEO_CAPTURE_CTRL_6:
        case VW_ARS_REG_VIDEO_CAPTURE_CTRL_8:
            write_bits_mask = 0xFFFFFFFF;
            break;

        default: {
            /* 0x48000 - 0x4807C */
            if (addr >= VW_ARS_REG_MODE_REGS_START && addr <= VW_ARS_REG_MODE_REGS_END)
                write_bits_mask = 0x0000FFFF;
            /* 0x50000 - 0x55FFC */
            else if (addr >= VW_ARS_REG_COLOR_MAP_START && addr <= VW_ARS_REG_COLOR_MAP_END)
                write_bits_mask = 0xFFFFFFFF;
            /* 0x60000 - 0x603FC */
            else if (addr >= VW_ARS_REG_GAMMA_MAP_START && addr <= VW_ARS_REG_GAMMA_MAP_END)
                write_bits_mask = 0xFFFFFF00;
            /* 0x68000 - 0x68FFC */
            else if (addr >= VW_ARS_REG_GAMMA_MAP_10_START && addr <= VW_ARS_REG_GAMMA_MAP_10_END)
                write_bits_mask = 0xFFFFFFFC;
            /* 0x70008 - 0x70010 */
            else if (addr >= VW_ARS_REG_CURSOR_MAP_START && addr <= VW_ARS_REG_CURSOR_MAP_END)
                write_bits_mask = 0xFFFFFF00;
            /* 0x78000 - 0x780FC */
            else if (addr >= VW_ARS_REG_CURSOR_DATA_START && addr <= VW_ARS_REG_CURSOR_DATA_END)
                write_bits_mask = 0xFFFFFFFF;
            else
                write_bits_mask = 0;
        }
    }

    val &= write_bits_mask;

    dev->regs[addr] = val | (dev->regs[addr] & ~write_bits_mask);

    switch (addr) {
        case VW_ARS_REG_CRT_I2C_CTRL:
            i2c_gpio_set(dev->crt_i2c, !(val & VW_ARS_I2C_SCL_LOW), !(val & VW_ARS_I2C_SDA_LOW));
            break;

        case VW_ARS_REG_LCD_I2C_CTRL:
            i2c_gpio_set(dev->lcd_i2c, !(val & VW_ARS_I2C_SCL_LOW), !(val & VW_ARS_I2C_SDA_LOW));
            break;

        /* The "in hardware" registers mirror the enable bits of the
           corresponding control registers (sgivw.h: OVR_INHWCTRL,
           FRM_INHWCTRL and DID_INHWCTRL). */
        case VW_ARS_REG_OVERLAY_CTRL:
            dev->regs[VW_ARS_REG_OVERLAY_STATUS] =
                (dev->regs[VW_ARS_REG_OVERLAY_STATUS] & ~0x00000001) | (val & 0x00000001);
            break;

        case VW_ARS_REG_FB_CTRL:
            dev->regs[VW_ARS_REG_FB_STATUS] =
                (dev->regs[VW_ARS_REG_FB_STATUS] & ~0x00000001) | (val & 0x00000001);
            break;

        case VW_ARS_REG_DID_CTRL:
            dev->regs[VW_ARS_REG_DID_STATUS] =
                (dev->regs[VW_ARS_REG_DID_STATUS] & ~0x00010000) | ((val & 0x00000001) << 16);
            break;

        default:
            break;
    }
}

static void
arsenic_close(void *priv)
{
    ars_t *dev = priv;

    i2c_removehandler(i2c_gpio_get_bus(dev->lcd_i2c), ARS_PANEL_STATUS_ADDR, 1,
                      arsenic_panel_status_start, arsenic_panel_status_read,
                      arsenic_panel_status_write, NULL, dev);
    i2c_removehandler(i2c_gpio_get_bus(dev->lcd_i2c), ARS_EDID_SEGMENT_ADDR, 1,
                        arsenic_i2c_stub_start, arsenic_i2c_stub_read,
                        arsenic_i2c_stub_write, NULL, dev);
    i2c_removehandler(i2c_gpio_get_bus(dev->lcd_i2c), ARS_DDC_CI_ADDR, 1,
                        arsenic_i2c_stub_start, arsenic_i2c_stub_read,
                        arsenic_i2c_stub_write, NULL, dev);
    ddc_close(dev->lcd_ddc);
    ddc_close(dev->ddc);
    i2c_gpio_close(dev->crt_i2c);
    i2c_gpio_close(dev->lcd_i2c);

    free(dev->fb_shadow);
    free(dev);
}

static void *
arsenic_init(const device_t *info)
{
    ars_t *dev = calloc(1, sizeof(ars_t));

    dev->monitor = video_monitor_pending;

    /* SGI 1600SW flat panel (display option connector): its DDC bus is
       separate from the CRT one and only answers with the panel EDID. */
    dev->lcd_i2c = i2c_gpio_init("i2c_lcd_arsenic");
    dev->lcd_ddc = ddc_init_ex(i2c_gpio_get_bus(dev->lcd_i2c),
                               arsenic_lcd_edid, sizeof(arsenic_lcd_edid));
    i2c_sethandler(i2c_gpio_get_bus(dev->lcd_i2c), ARS_PANEL_STATUS_ADDR, 1,
                    arsenic_panel_status_start, arsenic_panel_status_read,
                    arsenic_panel_status_write, NULL, dev);
    i2c_sethandler(i2c_gpio_get_bus(dev->lcd_i2c), ARS_EDID_SEGMENT_ADDR, 1,
                    arsenic_i2c_stub_start, arsenic_i2c_stub_read,
                    arsenic_i2c_stub_write, NULL, dev);
    i2c_sethandler(i2c_gpio_get_bus(dev->lcd_i2c), ARS_DDC_CI_ADDR, 1,
                    arsenic_i2c_stub_start, arsenic_i2c_stub_read,
                    arsenic_i2c_stub_write, NULL, dev);

    /* VGA interface (monitor connector) */
    dev->crt_i2c = i2c_gpio_init("ddc_crt_arsenic");
    dev->ddc = ddc_init(i2c_gpio_get_bus(dev->crt_i2c));

    mem_mapping_add(&dev->mmio_mapping,
                    VW_ARS_IO_BASE,
                    VW_ARS_IO_SIZE,
                    arsenic_mmio_read8,
                    arsenic_mmio_read16,
                    arsenic_mmio_read32,
                    arsenic_mmio_write8,
                    arsenic_mmio_write16,
                    arsenic_mmio_write32,
                    NULL,
                    MEM_MAPPING_EXTERNAL,
                    dev);

    /* The firmware addresses the ASIC through the window at BD000000h. */
    mem_mapping_add(&dev->mmio_alt_mapping,
                    0xBD000000,
                    VW_ARS_IO_SIZE,
                    arsenic_mmio_read8,
                    arsenic_mmio_read16,
                    arsenic_mmio_read32,
                    arsenic_mmio_write8,
                    arsenic_mmio_write16,
                    arsenic_mmio_write32,
                    NULL,
                    MEM_MAPPING_EXTERNAL,
                    dev);

    timer_add(&dev->retrace_timer, arsenic_retrace, dev, 1);
    timer_add(&dev->blit_timer, arsenic_blit_tick, dev, 1);

    dev->fb_shadow_size = 4 * 1024 * 1024;
    dev->fb_shadow      = calloc(1, dev->fb_shadow_size);

    arsenic_reset_hard(dev);

    return dev;
}

void arsenic_reset_hard(ars_t *dev);

static void
arsenic_reset(void *priv)
{
    arsenic_reset_hard((ars_t *) priv);
}

const device_t arsenic_device = {
    .name          = "Arsenic Display ASIC",
    .internal_name = "arsenic",
    .flags         = 0,
    .local         = 0,
    .init          = arsenic_init,
    .close         = arsenic_close,
    .reset         = arsenic_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = NULL
};

void
arsenic_reset_hard(ars_t *dev)
{
    memset(dev->regs, 0, sizeof(dev->regs));

    dev->regs[VW_ARS_REG_GENERAL_CTRL] = 0x23FFFFE2;
    dev->regs[VW_ARS_REG_ID] = 0x00000666;
    dev->regs[VW_ARS_REG_POWER_CONFIG] = 0x000000F7;
    dev->regs[VW_ARS_REG_RETRACE_POS] = 0x80000000;
    dev->regs[VW_ARS_REG_RETRACE_POS_MAX] = 0x80000000;
    dev->regs[VW_ARS_REG_RETRACE_VSYNC] = 0x80000000;
    dev->regs[VW_ARS_REG_RETRACE_HSYNC] = 0x80000000;
    dev->regs[VW_ARS_REG_RETRACE_VBLANK] = 0x80000000;
    dev->regs[VW_ARS_REG_RETRACE_HBLANK] = 0x80000000;
    dev->regs[VW_ARS_REG_RETRACE_CTRL] = 0x80000000;
    dev->regs[VW_ARS_REG_RETRACE_CLK] = 0x80000000;
    dev->regs[VW_ARS_REG_RETRACE_INTR_CTRL_1] = 0x80FFFFFF;
    dev->regs[VW_ARS_REG_RETRACE_INTR_CTRL_2] = 0x80FFFFFF;
    dev->regs[VW_ARS_REG_LCD_HDRV] = 0x80000000;
    dev->regs[VW_ARS_REG_LCD_VDRV] = 0x80000000;
    dev->regs[VW_ARS_REG_LCD_DATA_ENABLE] = 0x80000000;
    dev->regs[VW_ARS_REG_RETRACE_HPIX_ENABLE] = 0x80000000;
    dev->regs[VW_ARS_REG_RETRACE_VPIX_ENABLE] = 0x80000000;
    dev->regs[VW_ARS_REG_RETRACE_HCOLOR_MAP] = 0x80000FFF;
    dev->regs[VW_ARS_REG_RETRACE_VCOLOR_MAP] = 0x80000FFF;
    dev->regs[VW_ARS_REG_DID_START_POS] = 0x80000000;
    dev->regs[VW_ARS_REG_CURSOR_START_POS] = 0x80000000;
    dev->regs[VW_ARS_REG_VC_START_POS] = 0x80000000;
    dev->regs[VW_ARS_REG_VIDEO_CAPTURE_CTRL_2] = 0x00000006;
    dev->regs[VW_ARS_REG_VIDEO_CAPTURE_CTRL_3] = 0x00000010;

    memcpy(&dev->regs[VW_ARS_REG_MODE_REGS_START], ars_default_mode_regs, sizeof(ars_default_mode_regs));
    memcpy(&dev->regs[VW_ARS_REG_COLOR_MAP_START], ars_default_color_map, sizeof(ars_default_color_map));
    memcpy(&dev->regs[VW_ARS_REG_GAMMA_MAP_START], ars_default_gamma_map, sizeof(ars_default_gamma_map));
    memcpy(&dev->regs[VW_ARS_REG_GAMMA_MAP_10_START], ars_default_gamma_map10, sizeof(ars_default_gamma_map10));
    memcpy(&dev->regs[VW_ARS_REG_CURSOR_DATA_START], ars_default_cursor_data, sizeof(ars_default_cursor_data));
}
