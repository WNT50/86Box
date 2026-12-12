/*
 * 86Box integration for the PC-9801 video core.
 *
 * This device maps the standard low-resolution PC-98 video apertures and I/O
 * ports, and loads the PC-9801VX banked IPL plus a 0x46800-byte font
 * dump.  The VX exposes a 96 KiB CPU window into a 192 KiB IPL region: bank 0
 * contains the ITF reset firmware, bank 1 the main BIOS.  The PC-9801VX
 * motherboard integration lives in m_pc98.c; this
 * file owns the display-side memory map, firmware mappings and presentation.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <86box/86box.h>
#include <86box/device.h>
#include <86box/io.h>
#include <86box/mem.h>
#include <86box/pic.h>
#include <86box/rom.h>
#include <86box/pc98_log.h>
#include <86box/pc98_rom.h>
#include <86box/pc98_bios_patch.h>
#include <86box/sound.h>
#include <86box/timer.h>
#include <86box/nvr.h>
#include <86box/vid_cga.h>
#include <86box/vid_pc98.h>
#include "vid_s3_pc98.h"
#include "vid_cl54xx_pc98.h"
#include <86box/vid_pc98_wab.h>
#include <86box/video.h>
#include <86box/ui.h>
#include "cpu.h"
#include <limits.h>

#define PC98_FONT_PATH            "roms/machines/pc9801/font.rom"
/* Optional 24-dot kanji font for the PC-H98S high-resolution text screen.
 * 94x94 JIS cells of 72 bytes (24 rows of 3 bytes, MSB left), indexed like
 * the GDC character code; a cell the font does not cover stays zero. */
#define PC98_FONT24_PATH          "roms/machines/pc9801/font24.rom"
/* Set to 1 to log every AGDC command and its parameters. */
#define PC98_AGDC_TRACE           0
#define PC98_FONT24_CELLS         (94u * 94u)
#define PC98_FONT24_GLYPH         72u
#define PC98_FONT24_SIZE          (PC98_FONT24_CELLS * PC98_FONT24_GLYPH)
#define PC98_KANJI_X01_PATH       "roms/machines/pc9801/24256c-x01.bin"
#define PC98_KANJI_X02_PATH       "roms/machines/pc9801/24256c-x02.bin"
#define PC98_KANJI_X03_PATH       "roms/machines/pc9801/24256c-x03.bin"
#define PC98_KANJI_X04_PATH       "roms/machines/pc9801/24256c-x04.bin"
#define PC9821AP2_BACKUP_RAM_FILE "pc9821ap2_sram.nvr"
#define PC9801BX4_BACKUP_RAM_FILE "pc9801bx4_sram.nvr"
#define PC9821XE10_BACKUP_RAM_FILE "pc9821xe10_sram.nvr"
#define PC9821AP2_MEMSW_FILE      "pc9821ap2_memsw.nvr"
#define PC98_MEMSW_FILE           "pc98_memsw.nvr"

#define PC98_DEFAULT_ACTIVE_START 25u
#define PC98_DEFAULT_ACTIVE_END   425u
#define PC98_DEFAULT_TOTAL_LINES  440u
#define PC98_DEFAULT_VSYNC_LINES  8u
/* NEC Technical Data Book, hardware (1993), pp. 349/351: 21.0526 MHz
 * video clock, 30.4 us active and 40.28 us total. Keep the published clock
 * as an integer; text 2xWCLK is dot/4, graphics is dot/8 or dot/4. */
#define PC98_DOT_CLOCK_HZ 21052600u
/* 31.47 kHz (port 09A8h bit 0): the VGA-rate dot clock.  The GDCs' word
 * clocks are derived from it, so command execution speeds up with it. */
#define PC98_DOT_CLOCK_31K_HZ 25175000u
/* The PC-H98S runs its text GDC with the repeat bit set and AL=376, so its
 * high-resolution text screen is 752 lines; its 40 display cycles of 28
 * dots fill a 1120-dot line.  Size the frame buffer for that and keep the
 * usual 640x400 well inside it. */
#define PC98_MAX_LINES        800u
#define PC98_MAX_WIDTH        1120u

typedef struct pc98_86box_t pc98_86box_t;

/* Where each GDC's picture sits in the frame buffer.
 *
 * The graphics GDC is a video sync slave of the text GDC (VSYNC command 6Eh
 * versus 6Fh).  At the end of each master VSYNC pulse the slave resets its
 * sync generator to line up with the master, and from then on each chip
 * runs its own SYNC timing (uPD7220 GDC Design Manual v3, section 4.25.1).
 * Both chips therefore start counting their back porch at the same raster
 * line and each begins its active display after its own VBP; horizontally,
 * each starts after its own HS + HBP.  The board overlays the two outputs.
 * Dragon Buster sets the graphics VBP 32 lines larger than the text VBP to
 * show its playfield below a two-row score bar.
 *
 * The frame is the union of both layers' active areas, in both directions,
 * so a game that narrows or shortens the picture gets a frame of that size
 * (Dragon Buster: 576x448) rather than a 640x400 frame with a black margin.
 *
 * Each chip also reports vertical blanking for its own active window.
 *
 * The offsets only have meaning while the two chips stay locked, that is
 * while their frame and line periods match.  Otherwise, and for interlaced
 * graphics, the layers keep their old shared 640-dot origin and blanking.
 *
 * The layout is computed once per frame, at raster line 0, so a frame is
 * drawn and presented with one geometry. */
typedef struct pc98_layout_t {
    unsigned start;   /* raster line of frame buffer row 0 */
    unsigned end;     /* raster line after the last frame buffer row */
    unsigned width;   /* frame width in dots */
    unsigned height;  /* frame height in frame buffer rows */
    unsigned active_start[2]; /* text, graphics: raster lines of each chip's */
    unsigned active_end[2];   /* active display, for its vertical blanking */
    unsigned text_dy; /* frame buffer row of the text layer's first line */
    unsigned graph_dy;
    unsigned text_dx; /* frame buffer column of the text layer's first dot */
    unsigned graph_dx;
    int      locked;
} pc98_layout_t;

typedef struct pc98_plane_map_t {
    pc98_86box_t *dev;
    uint8_t       plane;
} pc98_plane_map_t;

struct pc98_86box_t {
    pc98_video_t     core;
    monitor_t       *monitor;
    uint32_t       (*linear_graphics)[PC98_MAX_WIDTH];
    /* Even entries mark cached graphics. Odd entries mark rows to interpolate. */
    uint8_t          linear_rows[PC98_MAX_LINES];
    pc_timer_t       scan_timer;
    uint32_t         frame_no;
    uint16_t         raster_line;
    pc_timer_t       gdc_timer;
    uint64_t         gdc_last_tsc;
    uint64_t         gdc_timer_usec;
    uint128_t        gdc_clock_remainder[2];
    uint128_t        gdc_clock_denominator[2];
    uint32_t         raster_clock_remainder;
    uint64_t         vram_page_deadline;
    uint8_t          vram_write_read;
    uint8_t          in_vsync;
    uint8_t          in_vblank[2]; /* text, graphics GDC */
    pc98_layout_t    layout;       /* current frame; see pc98_update_layout */
    uint8_t          vrtc_armed;
    uint16_t         odd_line_level; /* 0..256 scale for hidden 200-line rasters */
    uint8_t          raster_phase;
    uint8_t          need_resize;
    uint8_t          output_override;
    uint8_t          memsw_dirty;
    void            *wab_gpu;
    mem_mapping_t    wab_map;
    uint8_t          wab_index;
    uint8_t          wab_regs[5];
#if PC98_LOG_ENABLED
    uint8_t          display_on; /* last presented state of video FF 7 */
    uint8_t          logged_state;
#endif
    uint8_t         *ipl;
    uint8_t         *font24;      /* optional; see PC98_FONT24_PATH */
    uint8_t         *font24_have; /* one bit per font24 cell that has dots */
    /* NEC uPD72120 AGDC: register n sits at I/O 4(n>>4)A(n&0F)h, so the
     * block runs from 40A0h to 4FAFh.  The firmware also writes 006Ah to say
     * which chip draws, but it issues the AGDC commands either way, so the
     * engine executes them as they arrive. */
    uint16_t         agdc[0x80];
    /* PGPORT (43AEh) carries PUT/GET data; the command sets the address. */
    uint16_t         agdc_port;
    uint32_t         agdc_port_addr;
    int              agdc_port_left;
    uint8_t         *firmware_banks;
    rom_t           *sound_bios;
    const uint8_t   *ide_bios;
    uint8_t          ipl_bank;
    uint8_t          ipl_h98s;
    /* Experiment: RAM behind the F0000h-FFFFFh window while 43Dh selects 12h. */
    uint8_t          h98s_shadow[0x10000];
    mem_mapping_t    h98s_shadow_map;
    /* Experiment: the H98S E0000h-E3FFFh window as its own 16 KiB store,
     * independent of the A0000h text VRAM. */
    uint16_t         ext_tvram[0x2000];
    /* Experiment: linear RAM behind the H98S A4000h-A7FFFh window, which
     * the ITF POST writes and verifies like plain memory. */
    uint8_t          h98_cgram[0x4000];
    mem_mapping_t    h98_cgram_map;
    uint8_t          flash_bank;
    uint8_t          ems[0x10000];
    uint8_t          backup_ram[PC98_BACKUP_RAM_SIZE];
    mem_mapping_t    ipl_low_map;
    mem_mapping_t    tvram_map;
    mem_mapping_t    cg_map;
    /* PC-H98S additionally exposes the text and CG windows at E0000h and
     * E4000h; the normal A0000h/A4000h windows stay mapped as well. */
    mem_mapping_t    tvram_hi_map;
    mem_mapping_t    cg_hi_map;
    mem_mapping_t    gvram_map[6];
    /* Four extra plane windows for the PC-H98S 128 KiB GVRAM block. */
    mem_mapping_t    gvram_hi_map[4];
    mem_mapping_t    ipl_high_map;
    mem_mapping_t    ipl_reset_map;
    mem_mapping_t    ide_bios_map;
    /* BX4 063Ch flash window at D8000h: the IDE BIOS (bank 3), the PCI
     * BIOS or the ACFG ROM (bank 0); see flash_window_out(). */
    uint8_t          flash_window;
    mem_mapping_t    pci_bios_map;
    void            *onboard_gd5430;
    pc98_plane_map_t plane_map[6];
    /* BX4 BIOS shadow: the RAM hidden under C0000h-FFFFFh, reached through
     * the 80000h-9FFFFh window (0461h) and shown at E8000h-FFFFFh by 053Dh. */
    uint8_t         *shadow_ram;
    uint8_t          window_bank;
    uint8_t          window_a_bank; /* 0463h: A0000h-BFFFFh RAM window bank */
    uint8_t          ram_bios_ctrl;
    uint8_t          vram_detach;   /* 0EAAh: detach planar/text VRAM from CPU bus */
    uint8_t          display_relay; /* 0FACh: display output relay */
    mem_mapping_t    window_map;
    pc98_plane_map_t plane_hi_map[4];
};

static void pc98_gdc_sync(pc98_86box_t *d);
static void pc98_ap2_apply_sound_switch(pc98_86box_t *d);
static void pc98_gdc_schedule(pc98_86box_t *d);
static void pc98_vram_begin(pc98_86box_t *d, unsigned index, int write);
static void pc98_vram_stall(pc98_86box_t *d, unsigned index, uint32_t clocks);

static void
pc98_graph_write(pc98_plane_map_t *m, uint16_t off,
                 uint16_t val, uint16_t mask)
{
    uint16_t        before[4];
    const uint16_t *captured = NULL;
    if (m->dev->vram_write_read) {
        pc98_gvram_capture(&m->dev->core, off, before);
        captured = before;
        pc98_vram_stall(m->dev, 1, 2); /* Write follows the captured read. */
    }
    pc98_gvram_write16_latched(&m->dev->core, m->plane, off, val, mask, captured);
}

static void
pc98_vram_end(pc98_86box_t *d, unsigned index)
{
    upd7220_t *g = index ? &d->core.graph_gdc : &d->core.text_gdc;
    if (g->host_bus_requested) {
        upd7220_host_bus_end(g);
        pc98_gdc_schedule(d);
    }
}

static uint8_t
tvram_read_lane(uint32_t addr, pc98_86box_t *d)
{
    /* Experiment: the H98S E0000h-E3FFFh window is its own 16 KiB store,
     * not an alias of the A0000h text VRAM. */
    const int      ext = (addr >= 0xe0000u) && (addr < 0xe4000u);
    const uint32_t off = ext ? (addr - 0xe0000u) : ((addr - 0xa0000u) & 0x3fffu);

    /* A3FE2-A3FFF is the firmware memory-switch window.  It occupies the
     * low byte of each word; the high byte remains the ordinary nonexistent
     * attribute lane.  The H98S has no such window, it keeps its setup in
     * the EEPROM: its ITF tests the text VRAM as plain memory and reports
     * MEMORY ERROR at A3FE4h when the window answers instead. */
    if (!d->ipl_h98s && off >= 0x3fe2u) {
        if (off & 1u)
            return 0xff;
        return d->core.memsw[(off >> 1) & 0x0fu];
    }

    /* Attribute RAM has no odd byte lane on the standard PC-98 text VRAM.
     * The H98S is full width instead: its ITF POST writes AAAA/5555 words
     * across all 16 KiB (hcz8k[0ABA4] reports a mismatch at A000:2004h
     * otherwise) and prints TEXT VIDEO RAM ERROR when it reads them back. */
    if (!ext && !d->ipl_h98s && off >= 0x2000u && (off & 1u))
        return 0xff;

    uint16_t w = ext ? d->ext_tvram[off >> 1] : d->core.tvram[(off >> 1) & 0x1fffu];
    return (off & 1u) ? (uint8_t) (w >> 8) : (uint8_t) w;
}

static uint8_t
tvram_rb(uint32_t addr, void *priv)
{
    pc98_86box_t *d = priv;
    pc98_vram_begin(d, 0, 0);
    uint8_t value = tvram_read_lane(addr, d);
    pc98_vram_end(d, 0);
    return value;
}

static uint16_t
tvram_rw(uint32_t addr, void *priv)
{
    pc98_86box_t *d = priv;
    if (addr & 1u) {
        uint8_t lo = tvram_rb(addr, priv);
        return (uint16_t) (lo | ((uint16_t) mem_readb_phys(addr + 1u) << 8));
    }
    pc98_vram_begin(d, 0, 0);
    uint16_t value = tvram_read_lane(addr, d) | ((uint16_t) tvram_read_lane(addr + 1u, d) << 8);
    pc98_vram_end(d, 0);
    return value;
}

static void
tvram_write_lane(uint32_t addr, uint8_t val, pc98_86box_t *d)
{
    const int      ext = (addr >= 0xe0000u) && (addr < 0xe4000u);
    const uint32_t off = ext ? (addr - 0xe0000u) : ((addr - 0xa0000u) & 0x3fffu);
    if (!d->ipl_h98s && off >= 0x3fe2u) {
        if (!(off & 1u) && d->core.video_ff[6]) {
            const unsigned index = (off >> 1) & 0x0fu;
            if ((d->core.model == PC98_MODEL_AP2) && (d->core.memsw[index] != val))
                d->memsw_dirty = 1;
            d->core.memsw[index] = val;
        }
        return;
    }
    if (!ext && !d->ipl_h98s && off >= 0x2000u && (off & 1u))
        return;

    uint16_t *p = ext ? &d->ext_tvram[off >> 1] : &d->core.tvram[(off >> 1) & 0x1fffu];
    if (off & 1u)
        *p = (uint16_t) ((*p & 0x00ffu) | ((uint16_t) val << 8));
    else
        *p = (uint16_t) ((*p & 0xff00u) | val);
}

static void
tvram_wb(uint32_t addr, uint8_t val, void *priv)
{
    pc98_86box_t *d = priv;
    pc98_vram_begin(d, 0, 1);
    tvram_write_lane(addr, val, d);
    pc98_vram_end(d, 0);
}

static void
tvram_ww(uint32_t addr, uint16_t val, void *priv)
{
    pc98_86box_t *d = priv;
    if (addr & 1u) {
        tvram_wb(addr, (uint8_t) val, priv);
        mem_writeb_phys(addr + 1u, (uint8_t) (val >> 8));
        return;
    }
    pc98_vram_begin(d, 0, 1);
    tvram_write_lane(addr, (uint8_t) val, d);
    tvram_write_lane(addr + 1u, (uint8_t) (val >> 8), d);
    pc98_vram_end(d, 0);
}

static uint8_t
cg_rb(uint32_t addr, void *priv)
{
    pc98_86box_t *d = priv;
    return pc98_cg_window_read(&d->core, addr - 0xa4000u);
}

static uint16_t
cg_rw(uint32_t addr, void *priv)
{
    return (uint16_t) (cg_rb(addr, priv) | ((uint16_t) cg_rb(addr + 1u, priv) << 8));
}

static uint8_t
h98s_shadow_rb(uint32_t addr, void *priv)
{
    return ((pc98_86box_t *) priv)->h98s_shadow[addr & 0xffffu];
}

static uint16_t
h98s_shadow_rw(uint32_t addr, void *priv)
{
    const pc98_86box_t *d = (const pc98_86box_t *) priv;
    const uint32_t      o = addr & 0xffffu;
    return (uint16_t) (d->h98s_shadow[o] | ((uint16_t) d->h98s_shadow[(o + 1u) & 0xffffu] << 8));
}

static uint32_t
h98s_shadow_rl(uint32_t addr, void *priv)
{
    const pc98_86box_t *d = (const pc98_86box_t *) priv;
    uint32_t            v = 0u;
    for (unsigned i = 0u; i < 4u; i++)
        v |= (uint32_t) d->h98s_shadow[(addr + i) & 0xffffu] << (8u * i);
    return v;
}

static void
h98s_shadow_wb(uint32_t addr, uint8_t val, void *priv)
{
    ((pc98_86box_t *) priv)->h98s_shadow[addr & 0xffffu] = val;
}

static void
h98s_shadow_ww(uint32_t addr, uint16_t val, void *priv)
{
    h98s_shadow_wb(addr, (uint8_t) val, priv);
    h98s_shadow_wb(addr + 1u, (uint8_t) (val >> 8), priv);
}

static void
h98s_shadow_wl(uint32_t addr, uint32_t val, void *priv)
{
    h98s_shadow_ww(addr, (uint16_t) val, priv);
    h98s_shadow_ww(addr + 2u, (uint16_t) (val >> 16), priv);
}

static uint8_t
h98_cgram_rb(uint32_t addr, void *priv)
{
    return ((pc98_86box_t *) priv)->h98_cgram[addr & 0x3fffu];
}

static uint16_t
h98_cgram_rw(uint32_t addr, void *priv)
{
    const pc98_86box_t *d = priv;
    const uint32_t      o = addr & 0x3fffu;
    return (uint16_t) (d->h98_cgram[o] | ((uint16_t) d->h98_cgram[(o + 1u) & 0x3fffu] << 8));
}

static void
h98_cgram_wb(uint32_t addr, uint8_t val, void *priv)
{
    ((pc98_86box_t *) priv)->h98_cgram[addr & 0x3fffu] = val;
}

static void
h98_cgram_ww(uint32_t addr, uint16_t val, void *priv)
{
    h98_cgram_wb(addr, (uint8_t) val, priv);
    h98_cgram_wb(addr + 1u, (uint8_t) (val >> 8), priv);
}

static void
cg_wb(uint32_t addr, uint8_t val, void *priv)
{
    pc98_86box_t *d = priv;
    pc98_cg_window_write(&d->core, addr - 0xa4000u, val);
}

static void
cg_ww(uint32_t addr, uint16_t val, void *priv)
{
    /* Model the word access as the two CPU byte-lane cycles the hardware
     * sees.  For ordinary Kanji they select opposite halves; for 56xx/57xx
     * PCG both lanes use the A5h L/R latch and therefore target the same
     * selected half. */
    cg_wb(addr, (uint8_t) val, priv);
    cg_wb(addr + 1u, (uint8_t) (val >> 8), priv);
}

static int
gvram_ems_plane(const pc98_plane_map_t *m)
{
    return (m->plane == PC98_PLANE_R) || (m->plane == PC98_PLANE_G);
}

static uint32_t
gvram_ems_offset(const pc98_plane_map_t *m, uint32_t addr)
{
    /* 0x43F=0x22 selects a 64 KiB EMS window at B0000-BFFFF.  The R
     * plane occupies the first half and the G plane the second half. */
    return ((m->plane == PC98_PLANE_G) ? 0x8000u : 0u) + (addr & 0x7fffu);
}

static void
pc98_pegc_sync_linear_map(pc98_86box_t *d)
{
    if (!d->core.has_pegc)
        return;

    if (d->core.pegc_linear_enabled) {
        mem_mapping_enable(&d->gvram_map[4]);
        mem_mapping_enable(&d->gvram_map[5]);
    } else {
        mem_mapping_disable(&d->gvram_map[4]);
        mem_mapping_disable(&d->gvram_map[5]);
    }
    flushmmucache();
}

static uint8_t
gvram_rb(uint32_t addr, void *priv)
{
    pc98_plane_map_t *m = (pc98_plane_map_t *) priv;

    if (m->dev->core.ems_selected && gvram_ems_plane(m))
        return m->dev->ems[gvram_ems_offset(m, addr)];

    if (m->dev->core.has_pegc && m->dev->core.pegc_palette_active) {
        if (m->plane == 3)
            return pc98_pegc_mmio_read8(&m->dev->core, addr & 0x7fffu);
        return pc98_pegc_vram_read8(&m->dev->core, addr - 0xa8000u);
    }

    pc98_vram_begin(m->dev, 1, 0);
    uint16_t off   = (uint16_t) (addr & 0x7fffu);
    uint8_t  value = pc98_gvram_read8(&m->dev->core, m->plane, off);
    pc98_vram_end(m->dev, 1);
    return value;
}

static uint16_t
gvram_rw(uint32_t addr, void *priv)
{
    pc98_plane_map_t *m = (pc98_plane_map_t *) priv;

    if (m->dev->core.ems_selected && gvram_ems_plane(m)) {
        uint32_t off = gvram_ems_offset(m, addr);
        uint8_t  lo  = m->dev->ems[off];
        uint8_t  hi  = (off < 0xffffu) ? m->dev->ems[off + 1u] : 0u;
        return (uint16_t) (lo | ((uint16_t) hi << 8));
    }

    if (m->dev->core.has_pegc && m->dev->core.pegc_palette_active) {
        if (m->plane == 3)
            return pc98_pegc_mmio_read16(&m->dev->core, addr & 0x7fffu);
        return pc98_pegc_vram_read16(&m->dev->core, addr - 0xa8000u);
    }

    if (addr & 1) {
        /* The VX has a 16-bit bus: an unaligned word is two byte cycles.
         * Dispatch the second cycle through its actual aperture, including
         * accesses crossing a plane or ROM boundary. */
        uint8_t lo = gvram_rb(addr, priv);
        uint8_t hi = mem_readb_phys(addr + 1u);
        return (uint16_t) (lo | ((uint16_t) hi << 8));
    }
    pc98_vram_begin(m->dev, 1, 0);
    uint16_t off   = (uint16_t) ((addr & 0x7fffu) >> 1);
    uint16_t value = pc98_gvram_read16(&m->dev->core, m->plane, off, 0xffff);
    pc98_vram_end(m->dev, 1);
    return value;
}

static uint32_t
gvram_rl(uint32_t addr, void *priv)
{
    pc98_plane_map_t *m = (pc98_plane_map_t *) priv;

    if (m->dev->core.has_pegc && m->dev->core.pegc_palette_active && !(m->dev->core.ems_selected && gvram_ems_plane(m))) {
        if (m->plane == 3)
            return pc98_pegc_mmio_read32(&m->dev->core, addr & 0x7fffu);
        return pc98_pegc_vram_read32(&m->dev->core, addr - 0xa8000u);
    }

    return (uint32_t) gvram_rw(addr, priv) | ((uint32_t) gvram_rw(addr + 2u, priv) << 16);
}

static void
gvram_wb(uint32_t addr, uint8_t val, void *priv)
{
    pc98_plane_map_t *m = (pc98_plane_map_t *) priv;

    if (m->dev->core.ems_selected && gvram_ems_plane(m)) {
        m->dev->ems[gvram_ems_offset(m, addr)] = val;
        return;
    }

    if (m->dev->core.has_pegc && m->dev->core.pegc_palette_active) {
        if (m->plane == 3) {
            const bool prev_linear = m->dev->core.pegc_linear_enabled;
            pc98_pegc_mmio_write8(&m->dev->core, addr & 0x7fffu, val);
            if (prev_linear != m->dev->core.pegc_linear_enabled)
                pc98_pegc_sync_linear_map(m->dev);
        } else {
            pc98_pegc_vram_write8(&m->dev->core, addr - 0xa8000u, val);
        }
        return;
    }

    pc98_vram_begin(m->dev, 1, 1);
    uint16_t off = (uint16_t) (addr & 0x7fffu);
    pc98_graph_write(m, off >> 1, (off & 1) ? (uint16_t) val << 8 : val,
                     (off & 1) ? 0xff00 : 0x00ff);
    pc98_vram_end(m->dev, 1);
}

static void
gvram_ww(uint32_t addr, uint16_t val, void *priv)
{
    pc98_plane_map_t *m = (pc98_plane_map_t *) priv;

    if (m->dev->core.ems_selected && gvram_ems_plane(m)) {
        uint32_t off = gvram_ems_offset(m, addr);
        m->dev->ems[off] = (uint8_t) val;
        if (off < 0xffffu)
            m->dev->ems[off + 1u] = (uint8_t) (val >> 8);
        return;
    }

    if (m->dev->core.has_pegc && m->dev->core.pegc_palette_active) {
        if (m->plane == 3) {
            const bool prev_linear = m->dev->core.pegc_linear_enabled;
            pc98_pegc_mmio_write16(&m->dev->core, addr & 0x7fffu, val);
            if (prev_linear != m->dev->core.pegc_linear_enabled)
                pc98_pegc_sync_linear_map(m->dev);
        } else {
            pc98_pegc_vram_write16(&m->dev->core, addr - 0xa8000u, val);
        }
        return;
    }

    if (addr & 1) {
        gvram_wb(addr, (uint8_t) val, priv);
        mem_writeb_phys(addr + 1u, (uint8_t) (val >> 8));
        return;
    }
    pc98_vram_begin(m->dev, 1, 1);
    uint16_t off = (uint16_t) ((addr & 0x7fffu) >> 1);
    pc98_graph_write(m, off, val, 0xffff);
    pc98_vram_end(m->dev, 1);
}

static void
gvram_wl(uint32_t addr, uint32_t val, void *priv)
{
    pc98_plane_map_t *m = (pc98_plane_map_t *) priv;

    if (m->dev->core.has_pegc && m->dev->core.pegc_palette_active && !(m->dev->core.ems_selected && gvram_ems_plane(m))) {
        if (m->plane == 3) {
            const bool prev_linear = m->dev->core.pegc_linear_enabled;
            pc98_pegc_mmio_write32(&m->dev->core, addr & 0x7fffu, val);
            if (prev_linear != m->dev->core.pegc_linear_enabled)
                pc98_pegc_sync_linear_map(m->dev);
        } else {
            pc98_pegc_vram_write32(&m->dev->core, addr - 0xa8000u, val);
        }
        return;
    }

    gvram_ww(addr, (uint16_t) val, priv);
    gvram_ww(addr + 2u, (uint16_t) (val >> 16), priv);
}

static uint8_t
ext_gvram_rb(uint32_t addr, void *priv)
{
    pc98_plane_map_t *m = (pc98_plane_map_t *) priv;
    return m->dev->core.ext_gvram[addr & 0x7ffffu];
}

static uint16_t
ext_gvram_rw(uint32_t addr, void *priv)
{
    pc98_plane_map_t *m   = (pc98_plane_map_t *) priv;
    const uint32_t    off = addr & 0x7ffffu;
    if (off <= 0x7fffeu) {
        return (uint16_t) (m->dev->core.ext_gvram[off] |
                           ((uint16_t) m->dev->core.ext_gvram[off + 1u] << 8));
    }
    return (uint16_t) (ext_gvram_rb(addr, priv) | ((uint16_t) ext_gvram_rb(addr + 1u, priv) << 8));
}

static uint32_t
ext_gvram_rl(uint32_t addr, void *priv)
{
    pc98_plane_map_t *m   = (pc98_plane_map_t *) priv;
    const uint32_t    off = addr & 0x7ffffu;
    if (off <= 0x7fffcu) {
        return (uint32_t) m->dev->core.ext_gvram[off] |
               ((uint32_t) m->dev->core.ext_gvram[off + 1u] << 8) |
               ((uint32_t) m->dev->core.ext_gvram[off + 2u] << 16) |
               ((uint32_t) m->dev->core.ext_gvram[off + 3u] << 24);
    }
    return (uint32_t) ext_gvram_rw(addr, priv) | ((uint32_t) ext_gvram_rw(addr + 2u, priv) << 16);
}

static void
ext_gvram_wb(uint32_t addr, uint8_t val, void *priv)
{
    pc98_plane_map_t *m                      = (pc98_plane_map_t *) priv;
    m->dev->core.ext_gvram[addr & 0x7ffffu] = val;
}

static void
ext_gvram_ww(uint32_t addr, uint16_t val, void *priv)
{
    pc98_plane_map_t *m   = (pc98_plane_map_t *) priv;
    const uint32_t    off = addr & 0x7ffffu;
    if (off <= 0x7fffeu) {
        m->dev->core.ext_gvram[off]      = (uint8_t) val;
        m->dev->core.ext_gvram[off + 1u] = (uint8_t) (val >> 8);
        return;
    }
    ext_gvram_wb(addr, (uint8_t) val, priv);
    ext_gvram_wb(addr + 1u, (uint8_t) (val >> 8), priv);
}

static void
ext_gvram_wl(uint32_t addr, uint32_t val, void *priv)
{
    pc98_plane_map_t *m   = (pc98_plane_map_t *) priv;
    const uint32_t    off = addr & 0x7ffffu;
    if (off <= 0x7fffcu) {
        m->dev->core.ext_gvram[off]      = (uint8_t) val;
        m->dev->core.ext_gvram[off + 1u] = (uint8_t) (val >> 8);
        m->dev->core.ext_gvram[off + 2u] = (uint8_t) (val >> 16);
        m->dev->core.ext_gvram[off + 3u] = (uint8_t) (val >> 24);
        return;
    }
    ext_gvram_ww(addr, (uint16_t) val, priv);
    ext_gvram_ww(addr + 2u, (uint16_t) (val >> 16), priv);
}

static uint8_t
pc98_inb(uint16_t port, void *priv)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;
    pc98_gdc_sync(d);
    uint8_t value = (port == 0x09a0u) ? pc98_video_ext2_ff_in(&d->core)
                                      : pc98_video_in8(&d->core, port);
    pc98_gdc_schedule(d);
    return value;
}

static void
pc98_page_changed(pc98_86box_t *d, uint8_t display, uint8_t cpu)
{
    if (d->core.model != PC98_MODEL_VX || !cpu_pc98_vx_bus_active() || !TIMER_USEC || (display == d->core.display_page && cpu == d->core.cpu_page))
        return;
    /* NEC Hardware p.188: 700-800 ns after a page switch on the dedicated
     * CRT used by this raster model. Round the upper bound to a CPU edge.
     * Standard-CRT mode's 1.2 us requires a separate raster/clock profile. */
    uint128_t clocks      = (uint128_t) TIMER_USEC * 800u;
    uint64_t  divisor     = 1000ULL << 32;
    d->vram_page_deadline = tsc + (uint64_t) ((clocks + divisor - 1) / divisor);
}

/* Report the graphics modes that C-bus window accelerators yield to. */
static void
pc98_gfx_mode_sync(const pc98_86box_t *d)
{
    pc98_gfx_mode_set((d->core.ex_video_ff[0x00] ? PC98_GFX_16COLOR : 0) |
                      (d->core.ex_video_ff[0x10] ? PC98_GFX_256COLOR : 0));
}

static void
pc98_outb(uint16_t port, uint8_t val, void *priv)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;
    pc98_gdc_sync(d);
    if (port == 0x09a0u) {
        pc98_video_ext2_ff_out(&d->core, val);
    } else {
        uint8_t display = d->core.display_page, cpu = d->core.cpu_page;
        pc98_video_out8(&d->core, port, val);
        pc98_page_changed(d, display, cpu);
        if (port == 0x006au)
            pc98_gfx_mode_sync(d);
    }
    pc98_gdc_schedule(d);
}

static uint16_t
pc98_inw(uint16_t port, void *priv)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;
    pc98_gdc_sync(d);
    uint16_t value = pc98_video_in16(&d->core, port);
    pc98_gdc_schedule(d);
    return value;
}

static void
pc98_outw(uint16_t port, uint16_t val, void *priv)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;
    pc98_gdc_sync(d);
    uint8_t display = d->core.display_page, cpu = d->core.cpu_page;
    pc98_video_out16(&d->core, port, val);
    pc98_page_changed(d, display, cpu);
    pc98_gdc_schedule(d);
}

/*
 * NEC uPD72120 AGDC (PC-H98 series).
 *
 * The PC-H98 keeps the uPD7220 pair for text and adds this engine for the
 * high-resolution graphics screen.  The ITF selects it with 006Ah = 67h,
 * programs coordinates and a command, then waits for status bits 0-1 to
 * clear; the reference disk's setup screens draw the same way.
 *
 * Register n appears at I/O 4(n>>4)A(n&0F)h, so the block runs over
 * 40A0h-4FAFh.  Only the drawing half is modelled, and only the commands the
 * firmware issues: dot, line, rectangle (outline and fill), copy and
 * PUT/GET, all with the sixteen logic operations over the planar display
 * memory.  The display-timing half of the chip just latches.
 */
enum {
    AGDC_EADORG_L = 0x00, AGDC_EADORG_H = 0x02,
    AGDC_EAD1_L   = 0x04, AGDC_EAD1_H   = 0x06,
    AGDC_EAD2_L   = 0x08, AGDC_EAD2_H   = 0x0a,
    AGDC_PDISPS_L = 0x0c, AGDC_PDISPS_H = 0x0e,
    AGDC_PDISPD_L = 0x10, AGDC_PDISPD_H = 0x12,
    AGDC_PMAX     = 0x14,
    AGDC_MOD      = 0x16,
    AGDC_PTNP_L   = 0x18, AGDC_PTNP_H   = 0x1a,
    AGDC_STATUS   = 0x3c, AGDC_CTRL      = 0x3d, AGDC_PGPORT = 0x3e,
    AGDC_X        = 0x40, AGDC_Y         = 0x42,
    AGDC_DX       = 0x44, AGDC_DY        = 0x46,
    AGDC_XS       = 0x48, AGDC_YS        = 0x4a,
    AGDC_XE       = 0x4c, AGDC_YE        = 0x4e,
    AGDC_XC       = 0x50, AGDC_YC        = 0x52,
    AGDC_DH       = 0x54, AGDC_DV        = 0x56,
    AGDC_PITCHS   = 0x58, AGDC_PITCHD    = 0x5a,
    AGDC_STMAX    = 0x5c, AGDC_PLANES    = 0x5e,
    AGDC_PTNCNT   = 0x60,
    AGDC_XCLMIN   = 0x62, AGDC_YCLMIN    = 0x64,
    AGDC_XCLMAX   = 0x66, AGDC_YCLMAX    = 0x68,
    AGDC_MAGCLIP  = 0x6c,
    AGDC_CMD_L    = 0x6e, AGDC_CMD_H     = 0x6f
};

static uint16_t *
agdc_mem(pc98_86box_t *d, unsigned plane, uint32_t addr)
{
    return &d->core.gvram[d->core.cpu_page & 1u][plane & (PC98_GVRAM_PLANES - 1u)]
                         [addr & (PC98_GVRAM_WORDS - 1u)];
}

static uint32_t
agdc_ead(const pc98_86box_t *d, unsigned lo, unsigned hi)
{
    return ((uint32_t) (d->agdc[hi] & 0xffu) << 16) | d->agdc[lo];
}

/* PMAX marks planes 0..N: the highest set bit decides how many are drawn.
 * The firmware programs values for the chip's full sixteen planes, so clamp
 * to the four the PC-98 display memory has. */
static unsigned
agdc_planes(const pc98_86box_t *d)
{
    unsigned planes = 1u;

    for (unsigned i = 0; i < PC98_GVRAM_PLANES; i++)
        if (d->agdc[AGDC_PMAX] & (1u << i))
            planes = i + 1u;
    if (d->agdc[AGDC_PMAX] & ~((1u << PC98_GVRAM_PLANES) - 1u))
        planes = PC98_GVRAM_PLANES;
    return planes;
}

/* The sixteen drawing modes of the chip, applied per plane. */
static uint16_t
agdc_logic(unsigned mode, uint16_t dst, uint16_t src)
{
    const uint16_t nd = (uint16_t) ~dst;

    switch (mode & 0x0fu) {
        case 0x0: return src;
        case 0x1: return (uint16_t) ~src;
        case 0x2: return 0x0000;
        case 0x3: return 0xffff;
        case 0x4: return (uint16_t) (dst ^ src);
        case 0x5: return (uint16_t) (dst ^ ~src);
        case 0x6: return (uint16_t) ~dst;
        case 0x7: return dst;
        case 0x8: return (uint16_t) (dst & src);
        case 0x9: return (uint16_t) (dst & ~src);
        case 0xa: return (uint16_t) (nd & src);
        case 0xb: return (uint16_t) (nd & ~src);
        case 0xc: return (uint16_t) (dst | src);
        case 0xd: return (uint16_t) (dst | ~src);
        case 0xe: return (uint16_t) (nd | src);
        default:  return (uint16_t) (nd | ~src);
    }
}

/* Write src through the mode of that plane, only over the masked dots. */
static void
agdc_write_word(pc98_86box_t *d, unsigned plane, uint32_t addr, uint16_t mask, uint16_t src)
{
    uint16_t      *p    = agdc_mem(d, plane, addr);
    const unsigned mode = (d->agdc[AGDC_PLANES] & (1u << plane))
                            ? ((d->agdc[AGDC_MOD] >> 4) & 0x0fu)
                            : (d->agdc[AGDC_MOD] & 0x0fu);

    *p = (uint16_t) ((*p & ~mask) | (agdc_logic(mode, *p, src) & mask));
}

static int
agdc_clip_x(const pc98_86box_t *d, int *x0, int *x1)
{
    /* Clipping mode 00 keeps drawing inside the rectangle; 01 disables it. */
    if (((d->agdc[AGDC_MAGCLIP] >> 8) & 3u) != 0u)
        return (*x0 <= *x1);
    if (*x0 < (int) (int16_t) d->agdc[AGDC_XCLMIN])
        *x0 = (int) (int16_t) d->agdc[AGDC_XCLMIN];
    if (*x1 > (int) (int16_t) d->agdc[AGDC_XCLMAX])
        *x1 = (int) (int16_t) d->agdc[AGDC_XCLMAX];
    return (*x0 <= *x1);
}

static int
agdc_clip_y(const pc98_86box_t *d, int *y0, int *y1)
{
    if (((d->agdc[AGDC_MAGCLIP] >> 8) & 3u) != 0u)
        return (*y0 <= *y1);
    if (*y0 < (int) (int16_t) d->agdc[AGDC_YCLMIN])
        *y0 = (int) (int16_t) d->agdc[AGDC_YCLMIN];
    if (*y1 > (int) (int16_t) d->agdc[AGDC_YCLMAX])
        *y1 = (int) (int16_t) d->agdc[AGDC_YCLMAX];
    return (*y0 <= *y1);
}

/* Paint the rectangle (x0,y0)-(x1,y1) with a solid source. */
static void
agdc_fill(pc98_86box_t *d, int x0, int y0, int x1, int y1)
{
    const unsigned planes = agdc_planes(d);
    const unsigned dorg   = (d->agdc[AGDC_EADORG_H] >> 8) & 0x0fu;
    const uint32_t base   = agdc_ead(d, AGDC_EADORG_L, AGDC_EADORG_H);
    const unsigned pitch  = d->agdc[AGDC_PITCHD] & 0x0fffu;

    if (x0 > x1) {
        const int t = x0;
        x0          = x1;
        x1          = t;
    }
    if (y0 > y1) {
        const int t = y0;
        y0          = y1;
        y1          = t;
    }
    if (!agdc_clip_x(d, &x0, &x1) || !agdc_clip_y(d, &y0, &y1))
        return;
    if ((x0 < 0) || (y0 < 0))
        return;

    for (int y = y0; y <= y1; y++) {
        const unsigned wx0  = (unsigned) (x0 + dorg) >> 4;
        const unsigned wx1  = (unsigned) (x1 + dorg) >> 4;
        const uint32_t line = base + (uint32_t) y * pitch;
        for (unsigned w = wx0; w <= wx1; w++) {
            const unsigned lo = (w == wx0) ? ((unsigned) (x0 + dorg) & 0x0fu) : 0u;
            const unsigned hi = (w == wx1) ? ((unsigned) (x1 + dorg) & 0x0fu) : 15u;
            const uint16_t mask = (uint16_t) (((1u << (hi + 1u)) - 1u) & ~((1u << lo) - 1u));
            for (unsigned p = 0; p < planes; p++)
                agdc_write_word(d, p, line + w, mask, 0xffffu);
        }
    }
}

static unsigned
agdc_get_bit(pc98_86box_t *d, unsigned plane, uint32_t base, unsigned pitch,
             unsigned dorg, int x, int y)
{
    const uint32_t a = base + (uint32_t) y * pitch + ((unsigned) (x + (int) dorg) >> 4);

    return (*agdc_mem(d, plane, a) >> ((unsigned) (x + (int) dorg) & 0x0fu)) & 1u;
}

static void
agdc_put_bit(pc98_86box_t *d, unsigned plane, uint32_t base, unsigned pitch,
             unsigned dorg, int x, int y, unsigned bit)
{
    const uint32_t a    = base + (uint32_t) y * pitch + ((unsigned) (x + (int) dorg) >> 4);
    const uint16_t mask = (uint16_t) (1u << ((unsigned) (x + (int) dorg) & 0x0fu));

    agdc_write_word(d, plane, a, mask, bit ? 0xffffu : 0x0000u);
}

/* Dot at (x,y). */
static void
agdc_dot(pc98_86box_t *d, int x, int y)
{
    const unsigned planes = agdc_planes(d);
    const unsigned dorg   = (d->agdc[AGDC_EADORG_H] >> 8) & 0x0fu;
    const uint32_t base   = agdc_ead(d, AGDC_EADORG_L, AGDC_EADORG_H);
    const unsigned pitch  = d->agdc[AGDC_PITCHD] & 0x0fffu;

    if (!agdc_clip_x(d, &x, &x) || !agdc_clip_y(d, &y, &y))
        return;
    if ((x < 0) || (y < 0))
        return;

    for (unsigned p = 0; p < planes; p++)
        agdc_put_bit(d, p, base, pitch, dorg, x, y, 1u);
}

/* Straight line, Bresenham, both ends inclusive. */
static void
agdc_line(pc98_86box_t *d, int x0, int y0, int x1, int y1)
{
    int dx = (x1 > x0) ? (x1 - x0) : (x0 - x1);
    int dy = (y1 > y0) ? (y1 - y0) : (y0 - y1);
    const int sx = (x1 > x0) ? 1 : -1;
    const int sy = (y1 > y0) ? 1 : -1;
    int       err = dx - dy;

    for (;;) {
        agdc_dot(d, x0, y0);
        if ((x0 == x1) && (y0 == y1))
            break;
        {
            const int e2 = err << 1;
            if (e2 > -dy) {
                err -= dy;
                x0 += sx;
            }
            if (e2 < dx) {
                err += dx;
                y0 += sy;
            }
        }
    }
}

/* Copy a width x height area, bit by bit, from the source to the target. */
static void
agdc_copy(pc98_86box_t *d, uint32_t sbase, unsigned sdorg,
          uint32_t dbase, unsigned ddorg, int w, int h)
{
    const unsigned planes = agdc_planes(d);
    const unsigned spitch = d->agdc[AGDC_PITCHS] & 0x0fffu;
    const unsigned dpitch = d->agdc[AGDC_PITCHD] & 0x0fffu;

    if ((w <= 0) || (h <= 0))
        return;

    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++)
            for (unsigned p = 0; p < planes; p++) {
                const unsigned bit = agdc_get_bit(d, p, sbase, spitch, sdorg, x, y);
                agdc_put_bit(d, p, dbase, dpitch, ddorg, x, y, bit);
            }
}

static void
agdc_command(pc98_86box_t *d, uint8_t opcode, uint8_t flags)
{
    const int x  = (int) (int16_t) d->agdc[AGDC_X];
    const int y  = (int) (int16_t) d->agdc[AGDC_Y];
    const int dx = (int) (int16_t) d->agdc[AGDC_DX];
    const int dy = (int) (int16_t) d->agdc[AGDC_DY];
    const int xs = (int) (int16_t) d->agdc[AGDC_XS];
    const int ys = (int) (int16_t) d->agdc[AGDC_YS];
    const int dh = (int) d->agdc[AGDC_DH];
    const int dv = (int) d->agdc[AGDC_DV];

#if PC98_AGDC_TRACE
    pclog("[AGDC] op=%02X fl=%02X X=%d Y=%d XS=%d YS=%d DX=%d DY=%d DH=%d DV=%d MOD=%04X PLN=%04X PMAX=%04X EADORG=%06X PITCH=%u CLIP=%d,%d-%d,%d\n",
          opcode, flags, x, y, xs, ys, dx, dy, dh, dv, d->agdc[AGDC_MOD],
          d->agdc[AGDC_PLANES], d->agdc[AGDC_PMAX],
          agdc_ead(d, AGDC_EADORG_L, AGDC_EADORG_H), d->agdc[AGDC_PITCHD] & 0x0fffu,
          (int) (int16_t) d->agdc[AGDC_XCLMIN], (int) (int16_t) d->agdc[AGDC_YCLMIN],
          (int) (int16_t) d->agdc[AGDC_XCLMAX], (int) (int16_t) d->agdc[AGDC_YCLMAX]);
#endif

    switch (opcode) {
        case 0x08: /* DOT_D: dot at (X, Y) */
            agdc_dot(d, x, y);
            break;
        case 0x0c: /* A_DOT_M / 0x10 R_DOT_M: dot, relative adds (DX, DY) */
        case 0x10:
            agdc_dot(d, x, y);
            break;
        case 0x14: /* absolute lines, (X,Y) - (XS,YS) */
        case 0x18:
        case 0x1c:
        case 0x20:
        case 0x24:
        case 0x28:
        case 0x2c:
            agdc_line(d, x, y, xs, ys);
            break;
        case 0x30: /* relative lines, (X,Y) - (X+DX,Y+DY) */
        case 0x32:
        case 0x34:
        case 0x38:
        case 0x3c:
        case 0x40:
        case 0x44:
            agdc_line(d, x, y, x + dx, y + dy);
            break;
        case 0x48: /* A_REC: rectangle outline, (X,Y) - (XS,YS) */
            agdc_line(d, x, y, xs, y);
            agdc_line(d, x, ys, xs, ys);
            agdc_line(d, x, y, x, ys);
            agdc_line(d, xs, y, xs, ys);
            break;
        case 0x4c: /* R_REC: rectangle outline by (DX, DY) */
            agdc_line(d, x, y, x + dx, y);
            agdc_line(d, x, y + dy, x + dx, y + dy);
            agdc_line(d, x, y, x, y + dy);
            agdc_line(d, x + dx, y, x + dx, y + dy);
            break;
        case 0x8c: /* A_REC_FILL_C: rectangle fill, (X,Y) - (XS,YS) */
        case 0x8e: /* A_REC_FILL_A: same, the address form is not needed */
            agdc_fill(d, x, y, xs, ys);
            break;
        case 0x90: /* R_REC_FILL: rectangle fill by (DX, DY) */
            agdc_fill(d, x, y, x + dx, y + dy);
            break;
        case 0x78: /* COPY_AA: EAD2 -> EAD1 */
            agdc_copy(d, agdc_ead(d, AGDC_EAD2_L, AGDC_EAD2_H), (d->agdc[AGDC_EAD2_H] >> 8) & 0x0fu,
                      agdc_ead(d, AGDC_EAD1_L, AGDC_EAD1_H), (d->agdc[AGDC_EAD1_H] >> 8) & 0x0fu,
                      dh, dv);
            break;
        case 0x7c: /* COPY_CA: (XS,YS) -> EAD1 */
            agdc_copy(d, agdc_ead(d, AGDC_EADORG_L, AGDC_EADORG_H),
                      (d->agdc[AGDC_EADORG_H] >> 8) & 0x0fu,
                      agdc_ead(d, AGDC_EAD1_L, AGDC_EAD1_H), (d->agdc[AGDC_EAD1_H] >> 8) & 0x0fu,
                      dh, dv);
            break;
        case 0x80: /* COPY_AC: (XS,YS) -> (X,Y) */
        case 0x84: /* COPY_CC: (XS,YS) -> (X,Y) */
            agdc_copy(d, agdc_ead(d, AGDC_EADORG_L, AGDC_EADORG_H),
                      (d->agdc[AGDC_EADORG_H] >> 8) & 0x0fu,
                      agdc_ead(d, AGDC_EADORG_L, AGDC_EADORG_H),
                      (d->agdc[AGDC_EADORG_H] >> 8) & 0x0fu,
                      dh, dv);
            break;
        case 0x94: /* PUT_A: PGPORT -> display memory at EAD1 */
        case 0x96: /* GET_A: display memory at EAD1 -> PGPORT */
            d->agdc_port_addr = agdc_ead(d, AGDC_EAD1_L, AGDC_EAD1_H);
            d->agdc_port_left = dh ? dh : 1;
            break;
        default:
            break;
    }
    (void) flags;
}

static uint8_t
agdc_in(uint16_t port, void *priv)
{
    pc98_86box_t  *d   = (pc98_86box_t *) priv;
    const unsigned r   = (unsigned) ((((port >> 8) & 0x0fu) << 4) | (port & 0x0fu));
    const unsigned hi  = port & 1u;

    if ((port & 0x00f0u) != 0x00a0u)
        return 0xffu;

    /* Status is a read-only word.  Nothing is ever in flight, and no dot has
     * been clipped away, so it always reads zero. */
    if ((r & 0x7eu) == AGDC_STATUS)
        return 0x00u;

    if ((r & 0x7eu) == AGDC_PGPORT) {
        if (!hi && (d->agdc_port_left > 0)) {
            d->agdc_port = *agdc_mem(d, 0, d->agdc_port_addr);
            d->agdc_port_addr++;
            d->agdc_port_left--;
        }
        return hi ? (uint8_t) (d->agdc_port >> 8) : (uint8_t) (d->agdc_port & 0xffu);
    }

    return hi ? (uint8_t) (d->agdc[r & 0x7fu] >> 8)
              : (uint8_t) (d->agdc[r & 0x7fu] & 0xffu);
}

static void
agdc_out(uint16_t port, uint8_t val, void *priv)
{
    pc98_86box_t  *d  = (pc98_86box_t *) priv;
    const unsigned r  = (unsigned) ((((port >> 8) & 0x0fu) << 4) | (port & 0x0fu));
    const unsigned hi = port & 1u;

    if ((port & 0x00f0u) != 0x00a0u)
        return;

    if (r == AGDC_STATUS) { /* BANK, next to the status word */
        d->agdc[AGDC_STATUS] = (uint16_t) ((d->agdc[AGDC_STATUS] & 0xff00u) | val);
        return;
    }
    if (r == AGDC_CTRL) {
        if (val & 0x01u) /* software reset */
            memset(d->agdc, 0, sizeof(d->agdc));
        return;
    }
    if ((r & 0x7eu) == AGDC_PGPORT) {
        d->agdc_port = hi ? (uint16_t) ((d->agdc_port & 0x00ffu) | ((uint16_t) val << 8))
                          : (uint16_t) ((d->agdc_port & 0xff00u) | val);
        if (hi && (d->agdc_port_left > 0)) {
            *agdc_mem(d, 0, d->agdc_port_addr) = d->agdc_port;
            d->agdc_port_addr++;
            d->agdc_port_left--;
        }
        return;
    }

    d->agdc[r & 0x7fu] = (uint16_t) ((d->agdc[r & 0x7fu] & 0xff00u) | val);

    if ((r & 0x7fu) == AGDC_CMD_H)
        agdc_command(d, val, (uint8_t) (d->agdc[AGDC_CMD_L] & 0xffu));
}

/*
 * BX4 BIOS shadow RAM.  There is no NEC documentation; this is what the ITF
 * (logical bank 4) does with it:
 *
 *   F800:01D3  0461h <- 0Eh, then copies F800:0 (32 KiB) to 9800:0 and
 *              E800:0 (64 KiB) to 8800:0: the 80000h-9FFFFh window now
 *              reaches E0000h-FFFFFh, so this fills the RAM under the BIOS.
 *   F800:0201  0461h <- 0Ch: the window reaches C0000h-DFFFFh (the IDE BIOS
 *              is copied to D8000h when F0h reports an IDE drive).
 *   F800:025B  053Dh <- 02h and the ITF checksums E800/F800 again: from now
 *              on E8000h-FFFFFh read the RAM copy.  0461h <- 08h (F800:0265)
 *              puts the window back on 80000h.
 *   F800:19DA  0461h <- 0Eh, and the ITF patches the copy: 98E8:0010 is the
 *              IDE drive mask the IDE BIOS later reads at F8E8:0010.
 *
 * So 0461h selects the window bank as (value & FEh) << 16, with 08h the
 * identity mapping, and 053Dh bit 1 shows the RAM at E8000h-FFFFFh in place of
 * the BIOS ROM whenever 043Dh selects the normal BIOS.  The other 053Dh bits
 * (2, 4, 6) are stored but not modelled.  The RAM is kept apart from the
 * 384 KiB hole backing that 86Box remaps to the top of memory.
 */
#define PC98_SHADOW_BASE       0x000c0000u
#define PC98_SHADOW_SIZE       0x00040000u
#define PC98_SHADOW_IPL_OFFSET (0x000e8000u - PC98_SHADOW_BASE)
#define PC98_WINDOW_BASE       0x00080000u
#define PC98_WINDOW_SIZE       0x00020000u
#define PC98_WINDOW_IDENTITY   0x08u
#define PC98_RAM_BIOS_E8000    0x02u

static uint32_t
pc98_window_target(const pc98_86box_t *d, uint32_t addr)
{
    return ((uint32_t) (d->window_bank & 0xfeu) << 16) + (addr & (PC98_WINDOW_SIZE - 1u));
}

static uint8_t
window_rb(uint32_t addr, void *priv)
{
    const pc98_86box_t *d      = (const pc98_86box_t *) priv;
    const uint32_t      target = pc98_window_target(d, addr);

    if ((target >= PC98_SHADOW_BASE) && (target < PC98_SHADOW_BASE + PC98_SHADOW_SIZE))
        return d->shadow_ram[target - PC98_SHADOW_BASE];
    return mem_readb_phys(target);
}

static uint16_t
window_rw(uint32_t addr, void *priv)
{
    return (uint16_t) (window_rb(addr, priv) | ((uint16_t) window_rb(addr + 1u, priv) << 8));
}

static uint32_t
window_rl(uint32_t addr, void *priv)
{
    return (uint32_t) window_rw(addr, priv) | ((uint32_t) window_rw(addr + 2u, priv) << 16);
}

static void
window_wb(uint32_t addr, uint8_t val, void *priv)
{
    pc98_86box_t  *d      = (pc98_86box_t *) priv;
    const uint32_t target = pc98_window_target(d, addr);

    if ((target >= PC98_SHADOW_BASE) && (target < PC98_SHADOW_BASE + PC98_SHADOW_SIZE))
        d->shadow_ram[target - PC98_SHADOW_BASE] = val;
    else
        mem_writeb_phys(target, val);
}

static void
window_ww(uint32_t addr, uint16_t val, void *priv)
{
    window_wb(addr, (uint8_t) val, priv);
    window_wb(addr + 1u, (uint8_t) (val >> 8), priv);
}

static void
window_wl(uint32_t addr, uint32_t val, void *priv)
{
    window_ww(addr, (uint16_t) val, priv);
    window_ww(addr + 2u, (uint16_t) (val >> 16), priv);
}

static void
window_bank_out(uint16_t port, uint8_t val, void *priv)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;
    (void) port;

    d->window_bank = val;
    if ((val & 0xfeu) == PC98_WINDOW_IDENTITY)
        mem_mapping_disable(&d->window_map);
    else
        mem_mapping_enable(&d->window_map);
    flushmmucache();
}

static uint8_t
window_bank_in(uint16_t port, void *priv)
{
    (void) port;
    return ((const pc98_86box_t *) priv)->window_bank;
}

static void
ram_bios_out(uint16_t port, uint8_t val, void *priv)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;
    (void) port;

    d->ram_bios_ctrl = val;
    flushmmucache();
}

static uint8_t
ram_bios_in(uint16_t port, void *priv)
{
    (void) port;
    return ((const pc98_86box_t *) priv)->ram_bios_ctrl;
}

static void
window_a_bank_out(uint16_t port, uint8_t val, void *priv)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;
    (void) port;

    d->window_a_bank = val & 0xfeu;
    flushmmucache();
}

static uint8_t
window_a_bank_in(uint16_t port, void *priv)
{
    (void) port;
    return ((const pc98_86box_t *) priv)->window_a_bank;
}

static void
vram_detach_apply(pc98_86box_t *d)
{
    const int attach = !(d->vram_detach & 1u);

    if (attach) {
        mem_mapping_enable(&d->tvram_map);
        for (unsigned i = 0; i < 4u; i++)
            mem_mapping_enable(&d->gvram_map[i]);
    } else {
        mem_mapping_disable(&d->tvram_map);
        for (unsigned i = 0; i < 4u; i++)
            mem_mapping_disable(&d->gvram_map[i]);
    }
    flushmmucache();
}

static uint8_t
vram_detach_in(uint16_t port, void *priv)
{
    (void) port;
    return ((const pc98_86box_t *) priv)->vram_detach & 1u;
}

static void
vram_detach_out(uint16_t port, uint8_t val, void *priv)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;
    (void) port;

    d->vram_detach = val & 1u;
    vram_detach_apply(d);
}

static uint8_t
display_relay_in(uint16_t port, void *priv)
{
    (void) port;
    return (uint8_t) (0xfcu | (((const pc98_86box_t *) priv)->display_relay & 0x03u));
}

static void
display_relay_out(uint16_t port, uint8_t val, void *priv)
{
    (void) port;
    ((pc98_86box_t *) priv)->display_relay = val & 0x03u;
}

static uint8_t
ipl_rb(uint32_t addr, void *priv)
{
    pc98_86box_t *d   = (pc98_86box_t *) priv;
    uint32_t      off = pc98_ipl_window_offset(addr);
    if (!d->ipl || off >= PC98_IPL_WINDOW_SIZE)
        return 0xff;
    if (d->ipl_h98s) {
        /* Only F0000-FFFFF is banked; bank 0E (E8000-EFFFF) is not
         * modelled and reads as erased. */
        if (off < PC98_IPL_LOW_SIZE)
            return 0xff;
        return d->ipl[(uint32_t) d->ipl_bank * PC98_IPL_HIGH_SIZE + (off - PC98_IPL_LOW_SIZE)];
    }
    if (d->firmware_banks && d->flash_bank < 8 && off >= 0x10000u)
        return d->firmware_banks[d->flash_bank * PC98_BX4_BANK_SIZE + off - 0x10000u];
    if (d->shadow_ram && d->ipl_bank && (d->ram_bios_ctrl & PC98_RAM_BIOS_E8000))
        return d->shadow_ram[PC98_SHADOW_IPL_OFFSET + off];
    return d->ipl[(uint32_t) d->ipl_bank * PC98_IPL_WINDOW_SIZE + off];
}

static uint16_t
ipl_rw(uint32_t addr, void *priv)
{
    return (uint16_t) (ipl_rb(addr, priv) | ((uint16_t) ipl_rb(addr + 1u, priv) << 8));
}

static uint32_t
ipl_rl(uint32_t addr, void *priv)
{
    return (uint32_t) ipl_rw(addr, priv) | ((uint32_t) ipl_rw(addr + 2u, priv) << 16);
}

/* The onboard IDE interface's BIOS (hdc_ide_pc9821ap.c maps none of its own):
 * 8 KiB of the machine's flash at D8000h. On the Ap2 it is the first 8 KiB of
 * logical bank 3, an expansion-ROM image with 55h AAh at offset 9 that sums to
 * 00h; its own code puts it at segment D800h in normal mode (bank 3 offset
 * 0C79h). Not modelled: the hi-res placement at E6000h/E8000h (port 063Dh
 * bit 1). Other models map nothing until their copy has been located. */
#define PC98_IDE_BIOS_BASE 0x000d8000u
#define PC98_IDE_BIOS_SIZE 0x2000u

static const uint8_t *
pc98_ide_bios_find(const pc98_86box_t *d)
{
    const uint8_t *bios;
    uint8_t        sum = 0;

    /* The BX4's bank 3 is the same kind of image (55h AAh at offset 9,
     * 8 KiB summing to 00h). */
    if (!d->firmware_banks ||
        ((d->core.model != PC98_MODEL_AP2) && (d->core.model != PC98_MODEL_BX4)))
        return NULL;

    bios = d->firmware_banks + 3u * PC98_BX4_BANK_SIZE;
    for (uint32_t i = 0; i < PC98_IDE_BIOS_SIZE; i++)
        sum += bios[i];
    if ((bios[9] != 0x55u) || (bios[10] != 0xaau) || (sum != 0u))
        return NULL;

    return bios;
}

static uint8_t
ide_bios_rb(uint32_t addr, void *priv)
{
    const pc98_86box_t *d = (const pc98_86box_t *) priv;
    return d->ide_bios[addr & (PC98_IDE_BIOS_SIZE - 1u)];
}

static uint16_t
ide_bios_rw(uint32_t addr, void *priv)
{
    return (uint16_t) (ide_bios_rb(addr, priv) | ((uint16_t) ide_bios_rb(addr + 1u, priv) << 8));
}

static uint32_t
ide_bios_rl(uint32_t addr, void *priv)
{
    return (uint32_t) ide_bios_rw(addr, priv) | ((uint32_t) ide_bios_rw(addr + 2u, priv) << 16);
}


/*
 * BX4 flash window select, port 063Ch.  The BX4 shows one 16 KiB half of a
 * flash bank at D8000h-DBFFFh: bit 0 picks logical bank 0 (1) or the IDE
 * BIOS in bank 3 (0), and with bank 0 bit 1 picks its upper half.  There is
 * no NEC documentation; this is what the firmware does with it:
 *
 *   - The system BIOS's PCI BIOS gates (bank 6 offsets 56C3h and 56D2h, the
 *     targets of the F000:560Ch/560Fh jump table) read 063Ch, clear bit 1,
 *     set bit 0 and far-jump to D800:0018h (AH=CCh) or D800:001Bh (AH=B1h),
 *     the bank-0 PCI BIOS dispatchers, restoring 063Ch on the way out.  The
 *     BIOS32 service directory (_32_ at bank 6 offset 4C40h) enters through
 *     the same gates.
 *   - The ACFG gate (bank 6 offset 5672h, F560:0018h) sets bit 0, copies
 *     BL bit 0 to bit 1 and far-calls the pointer at 0000:04ACh.
 *     F560:0015h enters it with BL = 1 and D800:000Ch (so 03h); POST does
 *     this once, from FD80:2690h, before the option-ROM scan.  The
 *     upper half of bank 0 is NEC's ACFG (C-bus plug and play) ROM: its
 *     000Ch entry copies 16 KiB from D800:0000h to 4000:0000h, i.e. itself,
 *     runs the copy, then switches to 01h for 3 KiB of the PCI BIOS
 *     (bank 0 offsets 4133h-418Dh) and back to 03h.  Its 0018h entry is a
 *     PnP-BIOS style dispatcher (function 40h, else 82h), which the IDE BIOS
 *     and the bank-0 halves reach through the shared gate at offset 003Ah
 *     that sets 03h and jumps to D800:0018h.
 *   - The BIOS's IDE BIOS data reader (bank 6 offset 6000h) writes 00h and
 *     reads IDE BIOS tables at D9C0h.  With no IDE device the ITF leaves 01h
 *     (bank 4 offset 0231h), which hides the IDE BIOS from the option-ROM
 *     scan.
 *
 * So 01h shows the PCI BIOS, 03h the ACFG ROM, and 00h/02h the IDE BIOS.
 * Neither bank-0 half is an option ROM at D8000h (the ACFG ROM's 55AAh sits
 * at offset 4009h, i.e. at its offset 0009h only while 03h is selected,
 * which the scan never sees).  The IDE BIOS work RAM at DA000h-DBFFFh stays
 * in front of the window while its 1E8Eh gate is open; the real-mode PCI
 * BIOS functions (bank 0 offsets 065Eh and 02EFh-03BCh) are below DA000h.
 */
#define PC98_FLASH_WINDOW_BASE 0x000d8000u
#define PC98_FLASH_WINDOW_SIZE 0x00004000u
#define PC98_FLASH_WINDOW_INIT 0xfeu

static uint8_t
pci_bios_rb(uint32_t addr, void *priv)
{
    const pc98_86box_t *d = (const pc98_86box_t *) priv;
    /* 063Ch bit 1: the upper half of bank 0 (the ACFG ROM). */
    const uint32_t      half = (d->flash_window & 0x02u) ? PC98_FLASH_WINDOW_SIZE : 0u;
    return d->firmware_banks[half + (addr & (PC98_FLASH_WINDOW_SIZE - 1u))];
}

static uint16_t
pci_bios_rw(uint32_t addr, void *priv)
{
    return (uint16_t) (pci_bios_rb(addr, priv) | ((uint16_t) pci_bios_rb(addr + 1u, priv) << 8));
}

static uint32_t
pci_bios_rl(uint32_t addr, void *priv)
{
    return (uint32_t) pci_bios_rw(addr, priv) | ((uint32_t) pci_bios_rw(addr + 2u, priv) << 16);
}

static void
flash_window_update(pc98_86box_t *d)
{
    /* Bit 0: bank 0 (PCI BIOS or ACFG ROM) instead of the IDE BIOS. */
    if (d->flash_window & 0x01u)
        mem_mapping_enable(&d->pci_bios_map);
    else
        mem_mapping_disable(&d->pci_bios_map);
    flushmmucache();
}

static void
flash_window_out(uint16_t port, uint8_t val, void *priv)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;
    (void) port;

    d->flash_window = val;
    flash_window_update(d);
}

static uint8_t
flash_window_in(uint16_t port, void *priv)
{
    (void) port;
    return ((const pc98_86box_t *) priv)->flash_window;
}

static void
ipl_bank_out(uint16_t port, uint8_t val, void *priv)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;
    (void) port;
    if (d->ipl_h98s) {
        /* The two chips wire their 64 KiB halves to opposite polarities, so
         * the four banks are spelled out.  0x10 selects the hcz8k high half,
         * whose reset entry sits at F800:0000 (hcz8k[0x18000]).  The reset
         * stub then writes 0x02 and jumps through the 0000:04F8 trampoline:
         * with [0501] bit 3 clear the target is FD80:0002, the BIOS entry
         * (hcz7k[0xD802]) which is positioned to run at FD80:xxxx, so 0x02
         * selects the hcz7k low half. */
        /* Experiment: the ITF selects 0x12, relocates itself to RAM and then
         * runs its RAM patterns over F0000h-FFFFFh (hcz8k[0B139]), so this
         * selection is modelled as the window showing RAM instead of ROM. */
        const int shadow = ((val & 0x1au) == 0x12u);
        switch (val & 0x1au) {
            case 0x10u:
                d->ipl_bank = 0u;
                break;
            case 0x18u:
                d->ipl_bank = 1u;
                break;
            case 0x02u:
                d->ipl_bank = 3u;
                break;
            case 0x12u:
                d->ipl_bank = 2u;
                break;
            default:
                return;
        }
        if (shadow)
            mem_mapping_enable(&d->h98s_shadow_map);
        else
            mem_mapping_disable(&d->h98s_shadow_map);
        flushmmucache();
        d->flash_bank = 0xffu;
        return;
    }
    if (((val & 0xf0u) == 0x00u || (val & 0xf0u) == 0x10u) && ((val & 0xedu) == 0x00u)) {
        uint8_t bank = (val >> 1) & 1u;
#if PC98_LOG_ENABLED
        if (bank != d->ipl_bank)
            pc98_log("[PC98] IPL bank %u -> %u (43D=%02X)\n", d->ipl_bank, bank, val);
#endif
        d->ipl_bank   = bank;
        d->flash_bank = 0xffu;
    }
}

static void
pc98_flash_bank_out(uint16_t port, uint8_t val, void *priv)
{
    pc98_86box_t *d = priv;
    (void) port;
    /* getitf98's documented E0,E2,...EE logical bank selection at F8000h. */
    if ((val & 0xf1u) == 0xe0u)
        d->flash_bank = (val >> 1) & 7u;
    else if (PC98_MODEL_IS_486(d->core.model)) {
        if ((val & 0xf0) == 0x20)
            d->core.ems_selected = !!(val & 0x02);
    }
}

static void
pc98_ems_bank_out(uint16_t port, uint8_t val, void *priv)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;
    (void) port;

    /* PC-98 B0000-BFFFF bank latch.  0x22 selects the 64 KiB EMS window;
     * 0x20 restores the normal graphics planes. */
    if (val == 0x20u)
        d->core.ems_selected = 0;
    else if (val == 0x22u)
        d->core.ems_selected = 1;
}

static int
load_font_from_rom_path(pc98_video_t *v)
{
    uint8_t                 *dump     = (uint8_t *) malloc(PC98_FONT_DUMP_SIZE);
    uint8_t                 *raw      = (uint8_t *) malloc(PC98_RAW_KANJI_SIZE);
    uint8_t                 *part     = (uint8_t *) malloc(0x8000u);
    static const char *const paths[4] = {
        PC98_KANJI_X01_PATH, PC98_KANJI_X02_PATH,
        PC98_KANJI_X03_PATH, PC98_KANJI_X04_PATH
    };
    int ok = 0;

    if (!dump || !raw || !part)
        goto done;
    if (!pc98_rom_read_exact(PC98_FONT_PATH, dump, PC98_FONT_DUMP_SIZE))
        goto done;

    /* Reproduce MAME's ROM_LOAD16_BYTE + ROM_CONTINUE layout.  X01/X02
     * supply even/odd bytes at 00000h and 20000h; X03/X04 do the same at
     * 40000h and 60000h. */
    memset(raw, 0xff, PC98_RAW_KANJI_SIZE);
    for (unsigned rom = 0; rom < 4u; rom++) {
        const size_t bank = (rom >> 1) ? 0x40000u : 0u;
        const size_t lane = rom & 1u;
        if (!pc98_rom_read_exact(paths[rom], part, 0x8000u))
            goto done;
        for (unsigned half = 0; half < 2u; half++)
            for (unsigned i = 0; i < 0x4000u; i++)
                raw[bank + half * 0x20000u + lane + i * 2u] = part[half * 0x4000u + i];
    }

    ok = pc98_video_install_font_set(v, dump, PC98_FONT_DUMP_SIZE,
                                     raw, PC98_RAW_KANJI_SIZE)
        == 0;
done:
    free(part);
    free(raw);
    free(dump);
    return ok;
}

uint8_t *
pc9801_video_load_font_rom(void)
{
    pc98_video_t *v    = calloc(1, sizeof(*v));
    uint8_t      *font = NULL;

    if (v && load_font_from_rom_path(v))
        font = v->font_rom;
    free(v);
    return font;
}

/* Load the optional 24-dot kanji font and record which cells it covers, so
 * the renderer can fall back to FONT.ROM for the characters it lacks. */
static void
load_font24(pc98_86box_t *d)
{
    d->font24      = (uint8_t *) malloc(PC98_FONT24_SIZE);
    d->font24_have = (uint8_t *) calloc((PC98_FONT24_CELLS + 7u) / 8u, 1u);
    if (!d->font24 || !d->font24_have || !pc98_rom_read_exact(PC98_FONT24_PATH, d->font24, PC98_FONT24_SIZE)) {
        free(d->font24_have);
        free(d->font24);
        d->font24_have = NULL;
        d->font24      = NULL;
        return;
    }

    for (unsigned cell = 0; cell < PC98_FONT24_CELLS; cell++) {
        const uint8_t *glyph = &d->font24[cell * PC98_FONT24_GLYPH];
        for (unsigned i = 0; i < PC98_FONT24_GLYPH; i++) {
            if (glyph[i]) {
                d->font24_have[cell >> 3] |= (uint8_t) (1u << (cell & 7u));
                break;
            }
        }
    }
}

static const video_timings_t pc98_timings = {
    .type    = VIDEO_ISA,
    .write_b = 4,
    .write_w = 8,
    .write_l = 16,
    .read_b  = 4,
    .read_w  = 8,
    .read_l  = 16
};

static uint32_t
pc98_digital_rgb(unsigned color)
{
    const uint8_t b = (color & 1u) ? 0xffu : 0u;
    const uint8_t r = (color & 2u) ? 0xffu : 0u;
    const uint8_t g = (color & 4u) ? 0xffu : 0u;
    return makecol(r, g, b);
}

static uint32_t
pc98_graphics_rgb(const pc98_video_t *v, unsigned pen)
{
    if (v->ex_video_ff[0]) {
        const uint8_t *rgb = v->analog_palette[pen & 0x0fu];
        return makecol((uint8_t) (rgb[0] * 0x11u),
                       (uint8_t) (rgb[1] * 0x11u),
                       (uint8_t) (rgb[2] * 0x11u));
    }

    return pc98_digital_rgb(pc98_video_digital_color(v, pen));
}

/* Width in dots of one text display cycle.
 *
 * A text cycle is 8 font dots on the normal boards, and the 16-dot
 * character mode (video FF 2) doubles that.  The PC-H98S high-resolution
 * text mode instead runs its GDC at 1.5 MHz, so a cycle lasts 28 dot
 * clocks: 40 cycles then fill the 1120-dot line, and the ITF's timings
 * give the text and graphics layers the same 1456-dot line period
 * ((40 + 12) * 28 = (70 + 21) * 16). */
static unsigned
pc98_text_cycle_dots(const pc98_86box_t *d)
{
    unsigned dots = (d->ipl_h98s && (d->core.text_gdc.mode & 0x08u)) ? 28u : 8u;

    if (d->core.video_ff[2])
        dots <<= 1;
    return dots;
}

/* Text VRAM the display should be scanned from.
 *
 * The PC-H98S keeps the high-resolution console in the E0000h window: while
 * its ITF runs the mode-18h timing all of its output lands there, and the
 * A0000h window stays empty. */
static const uint16_t *
pc98_text_ram(const pc98_86box_t *d, const upd7220_t *g)
{
    return (d->ipl_h98s && (g->mode & 0x08u)) ? d->ext_tvram : d->core.tvram;
}

/* 24-dot glyph for a double-byte GDC code, or NULL when the font does not
 * cover it.  The code keeps the JIS ten byte in its high byte and the row
 * number (JIS ku, without the 0x20 offset) in its low byte, so the cell
 * index is the same dense (ku, ten) numbering the PS/55 font card uses.
 * The PS/55 system font is not complete; a cell it leaves empty falls back
 * to the 16-dot FONT.ROM image instead of showing a blank. */
static const uint8_t *
pc98_font24_glyph(const pc98_86box_t *d, uint16_t code)
{
    const unsigned ku  = (code >> 8) & 0x7fu;
    const unsigned ten = code & 0x7fu;
    unsigned       cell;

    if (!d->font24 || (ku < 1u) || (ku > 94u) || (ten < 0x21u) || (ten > 0x7eu))
        return NULL;

    cell = (ku - 1u) * 94u + (ten - 0x21u);
    if (!(d->font24_have[cell >> 3] & (1u << (cell & 7u))))
        return NULL;

    return &d->font24[cell * PC98_FONT24_GLYPH];
}

static uint8_t
pc98_semigraphics_bits(uint8_t tile, unsigned line, unsigned char_size)
{
    uint8_t        bits = 0;
    const unsigned tall = (char_size == 16u);

    for (unsigned sx = 0; sx < 8u; sx++) {
        unsigned gfx_bit = sx & 4u;
        gfx_bit += (line & (2u << tall)) >> (1u + tall);
        gfx_bit += (line & (4u << tall)) >> (1u + tall);
        if ((tile >> gfx_bit) & 1u)
            bits |= (uint8_t) (0x80u >> sx);
    }
    return bits;
}

static int
pc98_cursor_phase(const pc98_86box_t *d, const upd7220_t *g)
{
    if (!g->dc)
        return 0;
    if (g->sc)
        return 1;

    /* uPD7220 CCHAR defines cursor on-time and off-time as 2*BR frames.
     * BR=0 is treated as the shortest useful rate rather than divide-by-zero. */
    unsigned br   = g->br ? g->br : 1u;
    unsigned span = 2u * br;
    return ((d->frame_no / span) & 1u) == 0u;
}

static int
pc98_attribute_blink_off(const pc98_86box_t *d, const upd7220_t *g)
{
    unsigned br     = g->br ? g->br : 1u;
    unsigned period = 8u * br;
    unsigned phase  = d->frame_no % period;

    /* Attribute blink is half the cursor rate with a 3/4-on, 1/4-off duty. */
    return phase >= 6u * br;
}

/* Cosmetic option, like NP2's skipline revision: draw the rasters hidden by
 * the 200-line flip-flop at reduced brightness instead of leaving them black. */
static inline uint32_t
pc98_scale_rgb(uint32_t rgb, unsigned level)
{
    const uint32_t rb = (((rgb & 0x00ff00ffu) * level) >> 8) & 0x00ff00ffu;
    const uint32_t g  = (((rgb & 0x0000ff00u) * level) >> 8) & 0x0000ff00u;

    return (rgb & 0xff000000u) | rb | g;
}

static void
pc98_render_graphics(pc98_86box_t *d, unsigned first, unsigned last)
{
    const unsigned   oy           = d->layout.graph_dy;
    const unsigned   ox           = d->layout.graph_dx;
    const unsigned   width        = d->layout.width;
    pc98_video_t    *v            = &d->core;
    const upd7220_t *g            = &v->graph_gdc;
    const unsigned   lr           = g->lr ? g->lr : 1u;
    const unsigned   zoom         = (unsigned) g->disp + 1u;
    const unsigned   interlace    = ((g->mode & 0x09u) == 0x09u) ? 1u : 0u;
    const unsigned   display_mode = g->mode & 0x22u;
    const int        mixed_mode   = (display_mode == 0x00u);
    const int        bitmap_mode  = (display_mode == 0x02u);
    const int        hide_odd     = v->video_ff[4] && lr > 1u;
    /* linear_graphics pairs frame buffer rows; an odd layer offset would
     * pair the wrong lines. */
    const bool       interpolate  = d->linear_graphics && lr == 2u && !(g->mode & 0x08u) && zoom == 1u && !(oy & 1u);
    const unsigned   active_lines = g->al ? ((unsigned) g->al << interlace) : 400u;
    unsigned         back_y       = 0;

    if (!g->de || (!mixed_mode && !bitmap_mode))
        return;

    /* Each of the four GDC areas has its own start address, length, memory
     * increment and pitch mode. In mixed mode, IM selects bitmap areas and
     * bitmap memory advances once per scanline. */
    for (unsigned part = 0; part < 4u && back_y < last; part++) {
        upd7220_partition_t area;
        upd7220_get_graphics_partition(g, part, &area);

        /* The GDC exposes only three bitmap areas in mixed mode.  Area four
         * may still be text there; the area limit applies when IM selects
         * bitmap data, matching the controller's update path. */
        if (mixed_mode && area.im && part >= 3u)
            break;

        /* Every area paints from bitmap memory.  In graphics mode the
         * uPD7220A datasheet requires IM=0 in every area, and the PC-98 BIOS
         * programs it that way.  In mixed mode an IM=0 area is a character
         * area, but the graphics GDC has no character generator: the board
         * still reads G-VRAM at the address the GDC puts out (Plamo Linux's
         * egcfb console runs in mixed mode with IM=0). */
        unsigned lines = area.len ? area.len : 0x400u;
        if (interlace)
            lines <<= 1;

        /* With IM set the GDC advances its display address every other
         * display cycle (uPD7220A datasheet, PRAM byte 3), so the area
         * fetches AW/2 words per line at half the pitch.  Mixed mode uses
         * the halved pitch and width for every area, as before; the egcfb
         * console needs it to fill 400 lines instead of repeating every
         * 200.  MAME uses the same rule. */
        const unsigned pitch_shift = bitmap_mode ? area.im : 1u;
        unsigned       addr_pitch  = g->pitch >> pitch_shift;
        if (!addr_pitch)
            addr_pitch = 40u;
        unsigned display_pitch = g->pitch >> pitch_shift;
        if (!display_pitch)
            display_pitch = 40u;
        unsigned width_words = g->aw ? (g->aw >> pitch_shift) : 40u;
        if (width_words > 40u)
            width_words = 40u;

        unsigned start = first > back_y ? (first - back_y) / zoom : 0u;
        for (unsigned y = start; y < lines && back_y + y * zoom < last; y++) {
            const unsigned y_divisor = mixed_mode ? 1u : lr;
            const uint32_t line_addr = (area.sad & 0x3ffffu) + (y / y_divisor) * addr_pitch;
            for (unsigned z = 0; z < zoom; z++) {
                /* Rows count from this GDC's first active line; oy places
                 * that line in the frame buffer (see pc98_layout). */
                const unsigned src_y = back_y + y * zoom + z;
                if (src_y < first || src_y >= last || src_y >= active_lines)
                    continue;
                /* Frame buffer row: the layer starts oy rows down. */
                const unsigned dst_y = src_y + oy;
                if (dst_y >= PC98_MAX_LINES)
                    continue;
                /* The PC-98 200-line flip-flop blanks odd graphics rasters;
                   the odd-raster brightness option dims them.
                   The text layer is rendered independently. */
                const int dim = hide_odd && (src_y & 1u);
                if (interpolate && (dst_y & 1u) && (dim || (!mixed_mode && (y & 1u)))) {
                    d->linear_rows[dst_y] = 1;
                    continue;
                }
                if (dim && !d->odd_line_level)
                    continue;

                for (unsigned w = 0; w < width_words; w++) {
                    /* Each plane is a 32 KB window, so the word address wraps
                     * at 16384 words (14 bits), not at the 16000-word picture. */
                    const uint32_t wa = (line_addr + (area.wd + 1u) * (w % display_pitch)) & 0x3fffu;
                    const uint16_t pb = v->gvram[v->display_page & 1][PC98_PLANE_B][wa];
                    const uint16_t pr = v->gvram[v->display_page & 1][PC98_PLANE_R][wa];
                    const uint16_t pg = v->gvram[v->display_page & 1][PC98_PLANE_G][wa];
                    const uint16_t pi = v->gvram[v->display_page & 1][PC98_PLANE_E][wa];
                    for (unsigned bit = 0; bit < 16; bit++) {
                        const unsigned x = w * 16u + bit + ox;
                        if (x >= width)
                            break;
                        unsigned pen = ((pb >> bit) & 1u) | (((pr >> bit) & 1u) << 1) | (((pg >> bit) & 1u) << 2);
                        if (v->ex_video_ff[0])
                            pen |= ((pi >> bit) & 1u) << 3;
                        uint32_t rgb = pc98_graphics_rgb(v, pen);
                        if (dim)
                            rgb = pc98_scale_rgb(rgb, d->odd_line_level);
                        d->monitor->target_buffer->line[dst_y][x] = rgb;
                    }
                }
                if (interpolate && !(dst_y & 1u)) {
                    memcpy(d->linear_graphics[dst_y / 2u], d->monitor->target_buffer->line[dst_y], sizeof(*d->linear_graphics));
                    d->linear_rows[dst_y] = 1;
                }
            }
        }

        back_y += lines * zoom;
    }
}

static void
pc98_render_text_scanline(pc98_86box_t *d, const upd7220_t *g,
                          uint32_t base,
                          unsigned cols, unsigned widthmul, unsigned cell_dots,
                          unsigned lr, unsigned char_size,
                          unsigned sy, unsigned sub, unsigned y,
                          int cursor_on, int blink_off)
{
    const unsigned ox             = d->layout.text_dx;
    const unsigned width          = d->layout.width;
    pc98_video_t *v              = &d->core;
    const uint16_t *tvram        = pc98_text_ram(d, g);
    unsigned      last_underline = 0;
    uint16_t      last_pcg       = 0xffffu;

    /* The PC-H98S high-resolution text puts a 15-line character cell (30
     * raster lines with the repeat bit) on the same 16-line font.  Its last
     * row would never be fetched, so fold it into the row above instead of
     * resampling: no stroke is lost and no row is shown twice. */
    const int     merge_last      = (char_size == 16u) && (lr == 15u) && (sy == 14u);
    /* A 24-dot kanji dropped into the same 30-line cell keeps whole pixels
     * too: centre its 24 rows, three blank rows above and below. */
    const int     font24_row      = (int) (sy * 2u + sub) - ((int) lr - 12);
    const int     font24_ok       = d->font24 && d->ipl_h98s && (g->mode & 0x08u);

    for (unsigned col = 0; col < cols;) {
        const uint32_t ta       = (base + col * widthmul) & 0x0fffu;
        uint16_t       tw       = tvram[ta];
        uint8_t        lo       = (uint8_t) tw;
        uint8_t        hi       = (uint8_t) (tw >> 8);
        uint16_t       code     = lo;
        unsigned       halves   = 1;
        unsigned       pcg_half = 0;

        if (hi) {
            code = pc98_text_kanji_code(tw);
            /* 56xx/57xx programmable gaiji are stored as 16-pixel strips,
             * but software commonly writes the same code into two adjacent
             * text cells with LR clear in both.  The second occurrence is
             * the right half.  Treating every 56xx/57xx cell as left-half
             * only is what made symbols such as the return-key glyph show
             * the first 8 pixels twice.  This matches the real-PC-98/MAME
             * pairing rule while keeping the attribute address per cell. */
            if ((code & 0x7e00u) == 0x5600u) {
                if (last_pcg == code) {
                    pcg_half = 1;
                    last_pcg = 0xffffu;
                } else {
                    pcg_half = 0;
                    last_pcg = code;
                }
                halves = 1;
            } else if ((code & 0x7c00u) == 0x0800u) {
                halves   = 1;
                last_pcg = 0xffffu;
            } else {
                halves   = 2;
                last_pcg = 0xffffu;
            }
        } else {
            last_pcg = 0xffffu;
        }

        for (unsigned half = 0; half < halves && col + half < cols; half++) {
            uint32_t attr_addr    = ((ta + half) & 0x0fffu) | 0x1000u;
            uint8_t  attr         = (uint8_t) tvram[attr_addr];
            unsigned color        = (attr >> 5) & 7u;
            unsigned reverse      = !!(attr & 0x04u);
            unsigned underline    = !!(attr & 0x08u);
            unsigned hidden       = !(attr & 0x01u);
            unsigned blink        = !!(attr & 0x02u) && blink_off;
            unsigned vline        = !v->video_ff[0] && !!(attr & 0x10u);
            unsigned semigraphics = v->video_ff[0] && !!(attr & 0x10u) && !hi;
            unsigned cursor_here  = cursor_on && (((g->ead & 0x0fffu) == ta) || (halves == 2u && ((g->ead + 1u) & 0x0fffu) == ta));

            /* One row of the glyph, one bit per font dot, MSB on the left.
             * The 24-dot font feeds twelve columns per half cell. */
            unsigned font_cols = 8u;
            uint32_t bits      = 0;
            int      wide24    = 0;

            if (!hidden) {
                if (hi) {
                    /* Only ordinary kanji come from the 24-dot font; the
                     * 08xx single-byte area and the 56xx/57xx gaiji RAM have
                     * their own storage. */
                    const uint8_t *glyph = (font24_ok && (halves == 2u)) ? pc98_font24_glyph(d, code) : NULL;
                    if (glyph) {
                        wide24    = 1;
                        font_cols = 12u;
                        if ((font24_row >= 0) && (font24_row < 24)) {
                            const uint32_t row24 = ((uint32_t) glyph[font24_row * 3u] << 16)
                                                 | ((uint32_t) glyph[font24_row * 3u + 1u] << 8)
                                                 | (uint32_t) glyph[font24_row * 3u + 2u];
                            bits = half ? (row24 & 0x0fffu) : (row24 >> 12);
                        }
                    } else if (sy < 16u) {
                        const unsigned glyph_half = ((code & 0x7e00u) == 0x5600u) ? pcg_half : half;
                        bits                      = pc98_text_glyph_row(v, tw, sy, glyph_half, lr);
                        if (merge_last)
                            bits |= pc98_text_glyph_row(v, tw, 15u, glyph_half, lr);
                    }
                } else if (semigraphics) {
                    bits = pc98_semigraphics_bits(lo, sy, char_size);
                } else if (sy < char_size) {
                    bits = pc98_text_glyph_row(v, tw, sy, 0, lr);
                    if (merge_last)
                        bits |= pc98_text_glyph_row(v, tw, 15u, 0, lr);
                }
            }

            const uint32_t dot_mask  = (1u << font_cols) - 1u;
            const uint32_t half_mask = (1u << (font_cols / 2u)) - 1u;

            if (sy == lr - 1u) {
                if (wide24) {
                    /* The 24-dot glyph sits two dots inside its cell on each
                     * side; the underline runs under the whole character. */
                    if (underline || last_underline)
                        bits = dot_mask;
                } else {
                    if (underline)
                        bits = half_mask;
                    if (last_underline)
                        bits |= half_mask << (font_cols / 2u);
                }
            }
            if (vline)
                bits |= 1u << (font_cols - 5u);

            if (cursor_here && sy >= g->ctop && sy <= g->cbot)
                bits ^= dot_mask;
            if (blink)
                bits = 0;
            if (reverse)
                bits ^= dot_mask;

            if (wide24) {
                /* 24 columns of whole pixels in the 28-dot character cell:
                 * two blank dots on the left, the rest on the right. */
                const unsigned xbase = col * cell_dots + ox + 2u;
                for (unsigned sx = 0; sx < font_cols; sx++) {
                    if (!(bits & (1u << (font_cols - 1u - sx))))
                        continue;
                    const unsigned x = xbase + half * font_cols + sx;
                    if (x < width)
                        d->monitor->target_buffer->line[y][x] = pc98_digital_rgb(color);
                }
            } else {
                for (unsigned sx = 0; sx < font_cols; sx++) {
                    if (!(bits & (1u << (font_cols - 1u - sx))))
                        continue;
                    /* One font dot spans cell_dots/8 screen dots: 1 normally, 2
                     * in the 16-dot character mode and 3.5 on the PC-H98S high-
                     * resolution screen. */
                    const unsigned cell = col + half;
                    const unsigned x0   = cell * cell_dots + (sx * cell_dots) / 8u + ox;
                    const unsigned x1   = cell * cell_dots + ((sx + 1u) * cell_dots) / 8u + ox;
                    for (unsigned x = x0; x < x1 && x < width; x++)
                        d->monitor->target_buffer->line[y][x] = pc98_digital_rgb(color);
                }
            }
            last_underline = underline;
        }
        col += halves;
    }
}

static void
pc98_render_text(pc98_86box_t *d, const upd7220_t *g,
                 unsigned first, unsigned last)
{
    const unsigned oy = d->layout.text_dy;
    pc98_video_t *v = &d->core;
    unsigned      pitch, cols, lr, widthmul, char_size;
    /* The PC-H98S high-resolution text cycle carries two characters, each 14
     * dots wide, so its 40 cycles hold the 80 columns of a line. */
    const unsigned per_cycle = (d->ipl_h98s && (g->mode & 0x08u)) ? 2u : 1u;
    const unsigned cell_dots = pc98_text_cycle_dots(d) / per_cycle;
    const int     cursor_on = pc98_cursor_phase(d, g);
    const int     blink_off = pc98_attribute_blink_off(d, g);
    unsigned      back_y    = 0;

    if (!g->de || !v->font_rom)
        return;
    pitch = g->pitch ? g->pitch : 80u;
    if (pitch > 80u)
        pitch = 80u;
    /* AW is the number of display cycles per line; the pitch can be longer
     * (the PC-H98S scans its 80 columns as 40 cycles of two 14-dot cells). */
    cols = ((g->aw && g->aw < pitch) ? g->aw : pitch) * per_cycle;
    if (cols > pitch)
        cols = pitch;
    lr = g->lr ? g->lr : 16u;
    if (lr > 32u)
        lr = 32u;
    widthmul  = v->video_ff[2] ? 2u : 1u;
    char_size = v->video_ff[3] ? 16u : 8u;
    if (!v->video_ff[3] && lr >= 16u)
        char_size = 16u;

    /* 76h is a four-bit scanline offset (0..15); 78h is the two's-complement
     * top text row and 7Ah stores the scroll-window height minus one. */
    const unsigned scroll       = v->txt_scroll[3] & 0x0fu;
    const unsigned scroll_start = (32u - v->txt_scroll[4]) & 0x1fu;
    unsigned       scroll_rows  = (unsigned) v->txt_scroll[5] + 1u;
    if (scroll_rows > 32u)
        scroll_rows = 32u;

    /* Mode bit 3 is the uPD7220 "interlace repeat" bit: every raster line of
     * the field is shown twice, so the picture is twice as tall as AL.  The
     * PC-H98S runs its text GDC with mode 0x18, AL=376 and CL=14 (15-line
     * characters), and relies on this bit for the 25 rows of 30-dot glyphs
     * (750 lines) that the PC-9800 Hardware reference manual lists as the
     * high-resolution text size.  A character line shorter than the glyph
     * repeats glyph lines the same way (Programmers Bible, character line
     * count at I/O 74h). */
    const unsigned doubled = !!(g->mode & 0x08u);

    for (unsigned part = 0; part < 4u && (back_y << doubled) < last; part++) {
        upd7220_partition_t area;
        upd7220_get_text_partition(g, part, &area);
        /* PRAM LEN counts raster lines. Loading a new SAD does not restart
         * the character-row clock. Keep its partial-row phase, including
         * the smooth-scroll carry, across area boundaries. */
        unsigned start = (first >> doubled) > back_y ? (first >> doubled) - back_y : 0u;
        for (unsigned line = start; line < area.len && ((back_y + line) << doubled) < last; line++) {
            const unsigned sline       = back_y + line;
            const unsigned y           = sline << doubled;
            const unsigned display_row = sline / lr;
            const int      in_scroll   = scroll && display_row >= scroll_start && display_row - scroll_start < scroll_rows;
            const unsigned source_line = (back_y % lr) + line + (in_scroll ? scroll : 0u);
            const uint32_t source_base = (area.sad + (source_line / lr) * pitch) & 0x0fffu;

            pc98_render_text_scanline(d, g, source_base, cols, widthmul, cell_dots,
                                      lr, char_size, source_line % lr, 0u, y + oy,
                                      cursor_on, blink_off);
            if (doubled && (y + 1u) < last)
                pc98_render_text_scanline(d, g, source_base, cols, widthmul, cell_dots,
                                          lr, char_size, source_line % lr, 1u, y + 1u,
                                          cursor_on, blink_off);
        }
        /* A zero-length text area is empty and introduces no gap. */
        back_y += area.len;
    }
}


static unsigned
pc98_active_width(const pc98_86box_t *d)
{
    return d->layout.width;
}

static unsigned
pc98_active_height(const pc98_86box_t *d)
{
    return d->layout.height;
}

static void
pc98_render_pegc_graphics(pc98_86box_t *d, const upd7220_t *g, unsigned first, unsigned last)
{
    const pc98_video_t *v     = &d->core;
    const unsigned      oy    = d->layout.graph_dy;
    const unsigned      ox    = d->layout.graph_dx;
    const unsigned      width = d->layout.width;
    if (!g->de)
        return;

    const bool     boundary_512k = (v->ex_video_ff[0x34] != 0);
    const uint32_t page_base     = boundary_512k ? 0u : ((uint32_t) (v->display_page & 1u) * 0x40000u);
    const uint32_t page_mask     = boundary_512k ? 0x7ffffu : 0x3ffffu;
    unsigned       pitch_8px     = g->pitch ? g->pitch : (v->graph_clock_fast ? 80u : 40u);
    if (!v->graph_clock_fast)
        pitch_8px <<= 1;
    pitch_8px &= 0xfeu;
    if (!pitch_8px)
        pitch_8px = 80u;

    unsigned back_y = 0u;
    for (unsigned part = 0; part < 4u && back_y < last; part++) {
        upd7220_partition_t area;
        upd7220_get_graphics_partition(g, part, &area);
        const unsigned lines   = area.len ? area.len : (part == 0u ? last : 0u);
        const uint32_t vad_8px = ((uint32_t) area.sad << 1) & (boundary_512k ? 0xffffu : 0x7fffu);

        const unsigned start = (first > back_y) ? (first - back_y) : 0u;
        for (unsigned line = start; line < lines && back_y + line < last; line++) {
            const unsigned y       = back_y + line + oy;
            if (y >= PC98_MAX_LINES || (int) y >= d->monitor->target_buffer->h)
                break;
            const uint32_t row_off = (vad_8px + line * pitch_8px) << 3;
            uint32_t      *dst     = d->monitor->target_buffer->line[y];
            for (unsigned x = 0; x < 640u; x++) {
                const unsigned dx = x + ox;
                if (dx >= width)
                    break;
                const uint8_t pen = v->ext_gvram[page_base + ((row_off + x) & page_mask)];
                dst[dx]           = makecol(v->pegc_palette[pen][0],
                                            v->pegc_palette[pen][1],
                                            v->pegc_palette[pen][2]);
            }
        }
        back_y += lines;
    }
}

static void
pc98_render_lines(pc98_86box_t *d, unsigned first, unsigned last)
{
    const unsigned disp_h = pc98_active_height(d);
    bitmap_t      *target = d->monitor->target_buffer;
    const unsigned max_y  = (target && (unsigned) target->h < disp_h) ? (unsigned) target->h : disp_h;
    if (!target || first >= max_y)
        return;
    if (last > max_y)
        last = max_y;
    for (unsigned y = first; y < last; y++) {
        memset(d->monitor->target_buffer->line[y], 0, PC98_MAX_WIDTH * sizeof(uint32_t));
        d->linear_rows[y] = 0;
    }

    if (d->core.video_ff[7] && !(d->core.dpms_ctrl & 0xc0u)) {
        const pc98_layout_t *layout = &d->layout;
        /* Each layer renders in its own line numbering; first/last are
         * frame buffer rows, so shift them by the layer's offset. */
        if (last > layout->graph_dy) {
            const unsigned gf = first > layout->graph_dy ? first - layout->graph_dy : 0u;
            const unsigned gl = last - layout->graph_dy;
            if (d->core.has_pegc && d->core.pegc_palette_active)
                pc98_render_pegc_graphics(d, &d->core.graph_gdc, gf, gl);
            else
                pc98_render_graphics(d, gf, gl);
        }
        if (last > layout->text_dy) {
            const unsigned tf = first > layout->text_dy ? first - layout->text_dy : 0u;
            unsigned       tl = last - layout->text_dy;
            /* The text GDC blanks after its own active lines, doubled when
             * the repeat bit is set.  tl counts frame buffer rows. */
            const unsigned text_lines = (unsigned) d->core.text_gdc.al
                                      << (!!(d->core.text_gdc.mode & 0x08u));
            if (layout->locked && tl > text_lines)
                tl = text_lines;
            if (tl > tf)
                pc98_render_text(d, &d->core.text_gdc, tf, tl);
        }
    }
}

static void
pc98_interpolate_rasters(pc98_86box_t *d)
{
    static const uint32_t black[PC98_MAX_WIDTH] = { 0 };

    const unsigned        height     = pc98_active_height(d);
    const unsigned        width      = pc98_active_width(d);

    for (unsigned y = 1; y < height; y += 2u) {
        if (!d->linear_rows[y])
            continue;

        const uint32_t *above = d->linear_rows[y - 1u] ? d->linear_graphics[y / 2u] : black;
        const uint32_t *below = y + 1u < height && d->linear_rows[y + 1u] ? d->linear_graphics[y / 2u + 1u] : black;
        uint32_t *dst = d->monitor->target_buffer->line[y];

        /* Text uses opaque pixels, including black. Only fill the graphics gaps. */
        for (unsigned x = 0; x < width; x++) {
            if (!dst[x])
                dst[x] = cga_interpolate_linear_pixel(above[x], below[x]) | 0xff000000u;
        }
    }
}

/* The device that currently owns the display.
 *
 * pc98_init() can run more than once for a single emulator session - 86Box
 * initialises the machine again after its first pass - and each run registers
 * a frame timer that lives *inside* the device allocation.  A device that is
 * no longer current must not present: otherwise two timers fight over the
 * frame buffer, and the stale one, whose guest never runs, has display enable
 * clear and so blanks the screen every time it fires.  That is what left the
 * display dead until the first machine reset, which is where 86Box purges the
 * timer list.
 *
 * The check is a pointer comparison only.  A stale device may already have
 * been freed, so the callback must not touch it - and returning without
 * re-arming is what stops the timer for good. */
static pc98_86box_t *pc98_active = NULL;

static int pc98_present_frame(pc98_86box_t *d);

static unsigned
pc98_gdc_clock_divisor(const pc98_86box_t *d, unsigned index)
{
    /* Text always uses the fast clock, except for the PC-H98S high-resolution
     * mode: there the GDC runs at 1.5 MHz so that one display cycle covers
     * 28 dot clocks and 40 cycles fill the 1120-dot line (see
     * pc98_text_cycle_dots()).  Graphics uses the physical SW2-8 selection
     * reported at PPI port 31h bit 7, not BIOS bookkeeping RAM. */
    if (!index) {
        if (d->ipl_h98s && (d->core.text_gdc.mode & 0x08u))
            return 14u;
        return 4u;
    }
    return d->core.graph_clock_fast ? 4u : 8u;
}

static uint32_t
pc98_dot_clock_hz(const pc98_86box_t *d)
{
    return (d->core.display_freq & 1u) ? PC98_DOT_CLOCK_31K_HZ : PC98_DOT_CLOCK_HZ;
}

static uint64_t
pc98_gdc_deadline(const pc98_86box_t *d, unsigned index,
                  uint32_t clocks)
{
    if (!clocks)
        return UINT64_MAX;
    uint128_t clock_denominator = (uint128_t) TIMER_USEC * (1000000u * pc98_gdc_clock_divisor(d, index));
    uint128_t numerator         = clocks * clock_denominator - d->gdc_clock_remainder[index];
    uint128_t denominator       = (uint128_t) pc98_dot_clock_hz(d) << 32;
    uint64_t  cpu_clocks        = (uint64_t) ((numerator + denominator - 1) / denominator);
    return cpu_clocks ? cpu_clocks : 1;
}

static void
pc98_gdc_schedule(pc98_86box_t *d)
{
    uint32_t text  = upd7220_next_event(&d->core.text_gdc);
    uint32_t graph = upd7220_next_event(&d->core.graph_gdc);
    timer_disable(&d->gdc_timer);
    if ((!text && !graph) || !TIMER_USEC)
        return;

    /* Round the deadline up to a CPU cycle, since the timer dispatcher uses
     * integer TSC timestamps. Preserve fractional GDC clocks between events. */
    uint64_t text_deadline  = pc98_gdc_deadline(d, 0, text);
    uint64_t graph_deadline = pc98_gdc_deadline(d, 1, graph);
    uint64_t cpu_clocks     = text_deadline < graph_deadline ? text_deadline : graph_deadline;
    timer_set_delay_u64(&d->gdc_timer, cpu_clocks << 32);
}

static void
pc98_gdc_sync(pc98_86box_t *d)
{
    uint64_t elapsed = tsc >= d->gdc_last_tsc ? tsc - d->gdc_last_tsc : 0;
    d->gdc_last_tsc  = tsc;
    for (unsigned index = 0; index < 2; index++) {
        upd7220_t *g           = index ? &d->core.graph_gdc : &d->core.text_gdc;
        uint128_t  denominator = (uint128_t) TIMER_USEC * (1000000u * pc98_gdc_clock_divisor(d, index));
        uint128_t  previous    = d->gdc_clock_denominator[index];
        if (!previous)
            previous = (uint128_t) d->gdc_timer_usec * (1000000u * pc98_gdc_clock_divisor(d, index));
        if (previous) {
            uint128_t numerator           = ((uint128_t) elapsed << 32) * pc98_dot_clock_hz(d) + d->gdc_clock_remainder[index];
            uint64_t  clocks              = (uint64_t) (numerator / previous);
            d->gdc_clock_remainder[index] = numerator % previous;
            while (clocks) {
                uint32_t step = clocks > UINT32_MAX ? UINT32_MAX : (uint32_t) clocks;
                upd7220_advance(g, step);
                clocks -= step;
            }
            /* Preserve subclock phase when the CPU speed or graphics divider
             * changes. Normal execution carries the exact division remainder;
             * polling frequency therefore cannot accumulate clock drift. */
            if (previous != denominator) {
                uint128_t fraction            = (d->gdc_clock_remainder[index] << 32) / previous;
                d->gdc_clock_remainder[index] = (fraction * denominator) >> 32;
            }
        }
        d->gdc_clock_denominator[index] = denominator;
    }
    d->gdc_timer_usec = TIMER_USEC;
    pc98_gdc_schedule(d);
}

static void
pc98_vram_stall(pc98_86box_t *d, unsigned index, uint32_t clocks)
{
    if (!clocks)
        return;
    uint64_t remaining = pc98_gdc_deadline(d, index, clocks);
    while (remaining) {
        int step = remaining > INT_MAX ? INT_MAX : (int) remaining;
        cpu_bus_stall(step);
        remaining -= step;
        pc98_gdc_sync(d);
    }
}

static void
pc98_vram_begin(pc98_86box_t *d, unsigned index, int write)
{
    pc98_gdc_sync(d);
    d->vram_write_read = 0;
    /* This host interface applies only to the stock VX 8/10 MHz 286.
     * Upgraded CPUs and later boards keep the pre-existing access path. */
    if (d->core.model != PC98_MODEL_VX || !cpu_pc98_vx_bus_active() || !TIMER_USEC)
        return;
    if (index) {
        while (d->vram_page_deadline > tsc) {
            uint64_t remaining = d->vram_page_deadline - tsc;
            cpu_bus_stall(remaining > INT_MAX ? INT_MAX : (int) remaining);
            pc98_gdc_sync(d);
        }
    }
    upd7220_t *g      = index ? &d->core.graph_gdc : &d->core.text_gdc;
    unsigned   phases = index ? pc98_gvram_access_phases(&d->core, write) : write ? PC98_VRAM_WRITE
                                                                                  : PC98_VRAM_READ;
    if (!phases) {
        /* CPU-source readback and shifter priming clock internal latches,
         * leaving the GDC memory bus available throughout. */
        pc98_vram_stall(d, index, 2);
        return;
    }
    uint32_t finish = upd7220_host_bus_begin(g);
    pc98_vram_stall(d, index, finish);

    /* The GDC manual defines two clocks per normal memory cycle, four for
     * RMW. Charger planes operate in parallel, not as four CPU accesses.
     * Using these costs for the external CPU glue is a model assumption;
     * CPU/display fetch slots and EGC-specific READY traces remain unverified. */
    d->vram_write_read = write && phases == (PC98_VRAM_READ | PC98_VRAM_WRITE);
    uint32_t cost      = d->vram_write_read ? 4 : 2;
    uint32_t wait      = upd7220_host_bus_wait(g, cost);
    pc98_vram_stall(d, index, wait);
    pc98_vram_stall(d, index, 2); /* Read or single write; RMW write follows. */
}

static void
pc98_gdc_tick(void *priv)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;
    if (d == pc98_active)
        pc98_gdc_sync(d);
}

static void
pc98_speed_changed(void *priv)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;
    if (!cpu_pc98_vx_bus_active())
        d->vram_page_deadline = 0;
    else if (d->gdc_timer_usec && d->gdc_timer_usec != TIMER_USEC && d->vram_page_deadline > tsc) {
        uint128_t remaining   = (uint128_t) (d->vram_page_deadline - tsc) * TIMER_USEC;
        d->vram_page_deadline = tsc + (uint64_t) ((remaining + d->gdc_timer_usec - 1) / d->gdc_timer_usec);
    }
    pc98_gdc_sync(d);
}

static void
pc98_set_retrace(pc98_86box_t *d, int hblank)
{
    upd7220_set_retrace(&d->core.text_gdc, hblank, d->in_vsync, d->in_vblank[0]);
    upd7220_set_retrace(&d->core.graph_gdc, hblank, d->in_vsync, d->in_vblank[1]);
}

static void
pc98_begin_vsync(pc98_86box_t *d)
{
    d->in_vsync     = 1;
    d->in_vblank[0] = d->in_vblank[1] = 1;
    pc98_set_retrace(d, 0);
    /* CRTV fires once after power-on and once per reset write at 64h, as on
     * real hardware.
     *
     * Note: Touhou 1 (TH01) freezes at the stage intro on the VX and DA because
     * of this.  It reads glyphs with INT 18h AH=14h, and the BIOS then borrows
     * IRQ 2 without writing 64h again, so the game's own handler never runs
     * again to rearm it.  This is not an emulation bug, so do not raise IRQ 2
     * on every retrace to work around it: use the PC-9801BX4 or the PC-9821Xe10
     * for that game instead. */
    if (d->vrtc_armed) {
        d->vrtc_armed = 0;
        picint(1u << 2);
    }
}

/* Port 09A8h: the horizontal scan rate, bit 0 set for 31.47 kHz, clear for
 * 24.83 kHz.  Both GDCs and the raster run from the selected dot clock, so
 * account the time spent so far at the old rate before switching. */
void
pc9801_video_set_display_freq(void *priv, uint8_t freq)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;
    if (!d)
        return;
    if (!((d->core.display_freq ^ freq) & 1u)) {
        d->core.display_freq = freq;
        return;
    }
    if (d == pc98_active && TIMER_USEC)
        pc98_gdc_sync(d);
    d->core.display_freq      = freq;
    d->raster_clock_remainder = 0;
    d->need_resize            = 1;
    if (d == pc98_active && TIMER_USEC)
        pc98_gdc_schedule(d);
}

void
pc9801_video_vrtc_reset(void *priv)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;
    if (!d)
        return;
    picintc(1u << 2);
    d->vrtc_armed = 1;
}

/* JIS X 0208 row/cell to Shift JIS. */
static void
pc98_jis_to_sjis(uint8_t j1, uint8_t j2, uint8_t *s1, uint8_t *s2)
{
    *s1 = (uint8_t) (((j1 + 1u) >> 1) + ((j1 <= 0x5eu) ? 0x70u : 0xb0u));
    if (j1 & 1u)
        *s2 = (uint8_t) (j2 + ((j2 >= 0x60u) ? 0x20u : 0x1fu));
    else
        *s2 = (uint8_t) (j2 + 0x7eu);
}

/* The text screen as the CPU wrote it, for the automation socket: one byte
 * per cell, row by row, as Shift JIS (a full-width character gives its lead
 * byte in its left cell and its trail byte in the right one), and each cell's
 * attribute. Cells that have no Shift JIS form (half-width kanji rows, gaiji)
 * read as '?'. Reads the text RAM directly, so it has none of the side
 * effects of a CPU access (GDC bus arbitration). Returns 0 if no PC-98
 * display is active. */
int
pc98_video_text_screen(uint8_t *chars, uint8_t *attrs, int max_cols, int max_rows,
                       int *cols, int *rows, int *cur_row, int *cur_col)
{
    const pc98_86box_t *d = pc98_active;
    const pc98_video_t *v;
    const upd7220_t    *g;
    unsigned            pitch, lr, widthmul, nrows, back_y = 0, part = 0;
    upd7220_partition_t area;

    if (!d)
        return 0;
    v = &d->core;
    g = &v->text_gdc;

    pitch = g->pitch ? g->pitch : 80u;
    if (pitch > 80u)
        pitch = 80u;
    lr = g->lr ? g->lr : 16u;
    if (lr > 32u)
        lr = 32u;
    widthmul = v->video_ff[2] ? 2u : 1u;
    /* Only the text GDC's own active lines hold text rows.  Each field line
     * fills two frame buffer rows when the repeat bit is set. */
    nrows    = ((d->layout.locked && g->al) ? g->al
                                            : (pc98_active_height(d) >> (!!(g->mode & 0x08u)))) / lr;
    if (pitch > (unsigned) max_cols)
        pitch = (unsigned) max_cols;
    if (nrows > (unsigned) max_rows)
        nrows = (unsigned) max_rows;

    *cols    = (int) pitch;
    *rows    = (int) nrows;
    *cur_row = -1;
    *cur_col = -1;

    upd7220_get_text_partition(g, 0, &area);
    for (unsigned r = 0; r < nrows; r++) {
        const unsigned  y     = r * lr;
        const uint16_t *tvram = pc98_text_ram(d, g);
        uint32_t        base;
        uint8_t        *c = chars + (r * max_cols);
        uint8_t        *a = attrs + (r * max_cols);

        /* The display area (scroll partition) this row starts in. */
        while ((y >= back_y + area.len) && (part < 3u)) {
            back_y += area.len;
            upd7220_get_text_partition(g, ++part, &area);
        }
        base = (area.sad + (((back_y % lr) + (y - back_y)) / lr) * pitch) & 0x0fffu;

        for (unsigned col = 0; col < pitch;) {
            const uint32_t ta = (base + col * widthmul) & 0x0fffu;
            const uint16_t tw = tvram[ta];
            const uint8_t  lo = (uint8_t) tw;
            const uint8_t  hi = (uint8_t) (tw >> 8);

            if (((g->ead & 0x0fffu) == ta) && (*cur_row < 0)) {
                *cur_row = (int) r;
                *cur_col = (int) col;
            }
            a[col] = (uint8_t) tvram[ta | 0x1000u];
            if (!hi) {
                c[col++] = lo;
                continue;
            }

            {
                const uint8_t  j1   = (uint8_t) ((lo & 0x7fu) + 0x20u);
                const uint8_t  j2   = hi & 0x7fu;
                const uint16_t code = (uint16_t) (((uint16_t) (lo & 0x7fu) << 8) | j2);

                if (((code & 0x7c00u) == 0x0800u) || ((code & 0x7e00u) == 0x5600u) ||
                    (j1 < 0x21u) || (j1 > 0x7eu) || (j2 < 0x21u) || (j2 > 0x7eu) || ((col + 1u) >= pitch)) {
                    /* Half-width rows, gaiji, or not a valid code. */
                    c[col++] = '?';
                    continue;
                }
                pc98_jis_to_sjis(j1, j2, &c[col], &c[col + 1u]);
                a[col + 1u] = (uint8_t) tvram[((ta + 1u) & 0x0fffu) | 0x1000u];
                col += 2u;
            }
        }
    }
    return 1;
}

static void
pc98_raster_limits(const pc98_86box_t *d, uint16_t *total_lines,
                   uint16_t *active_start, uint16_t *active_end,
                   uint16_t *vsync_start)
{
    const upd7220_t *g = &d->core.text_gdc;
    if (!g->al || !g->vs)
        g = &d->core.graph_gdc;
    else if (d->core.graph_gdc.de && d->core.graph_gdc.al && d->core.graph_gdc.vs &&
             d->core.graph_gdc.al > g->al)
        g = &d->core.graph_gdc;
    unsigned total  = (unsigned) g->vs + g->vbp + g->al + g->vfp;
    unsigned active = (unsigned) g->vbp + g->al;
    unsigned top    = g->vbp;

    if (!g->al || !g->vs || total <= active || total > 1024u) {
        total        = PC98_DEFAULT_TOTAL_LINES;
        active       = PC98_DEFAULT_ACTIVE_END;
        top          = PC98_DEFAULT_ACTIVE_START;
        *vsync_start = (uint16_t) (total - PC98_DEFAULT_VSYNC_LINES);
    } else {
        *vsync_start = (uint16_t) (total - g->vs);
    }

    *total_lines  = (uint16_t) total;
    *active_start = (uint16_t) top;
    *active_end   = (uint16_t) active;
}

static unsigned
pc98_gdc_frame_lines(const upd7220_t *g)
{
    return (unsigned) g->vs + g->vbp + g->al + g->vfp;
}

static unsigned
pc98_gdc_line_cycles(const upd7220_t *g)
{
    return (unsigned) g->hs + g->hbp + g->aw + g->hfp;
}

/* Height of the shared-origin frame, used while the chips are not locked. */
static unsigned
pc98_unlocked_height(const pc98_86box_t *d)
{
    unsigned h = 0u;
    /* Text mode bit 3 makes every raster line of the field appear twice,
     * so the text layer is twice as tall as AL (PC-H98S: 376 -> 752). */
    if (d->core.text_gdc.de && d->core.text_gdc.al)
        h = (unsigned) d->core.text_gdc.al << (!!(d->core.text_gdc.mode & 0x08u));
    if (d->core.graph_gdc.de && d->core.graph_gdc.al) {
        const unsigned interlace = ((d->core.graph_gdc.mode & 0x09u) == 0x09u) ? 1u : 0u;
        const unsigned gh        = (unsigned) d->core.graph_gdc.al << interlace;
        if (gh > h)
            h = gh;
    }
    if (!h)
        h = 400u;
    if (h > PC98_MAX_LINES)
        h = PC98_MAX_LINES;
    return h;
}

static void
pc98_update_layout(pc98_86box_t *d)
{
    const upd7220_t *t = &d->core.text_gdc;
    const upd7220_t *g = &d->core.graph_gdc;
    pc98_layout_t   *l = &d->layout;
    uint16_t         total, active_start, active_end, vsync_start;
    /* Dots per text display cycle: 8 normally, 16 in the 16-dot character
     * mode and 28 on the PC-H98S high-resolution screen. */
    const unsigned   cell_dots = pc98_text_cycle_dots(d);

    pc98_raster_limits(d, &total, &active_start, &active_end, &vsync_start);
    l->start           = active_start;
    l->end             = active_end;
    /* AW counts display cycles of the text GDC; fall back to the 80-column
     * default while the guest has not programmed it yet. */
    l->width           = (unsigned) (t->aw ? t->aw : 80u) * cell_dots;
    if (l->width > PC98_MAX_WIDTH)
        l->width = PC98_MAX_WIDTH;
    l->height          = pc98_unlocked_height(d);
    l->active_start[0] = l->active_start[1] = active_start;
    l->active_end[0]   = l->active_end[1] = active_end;
    l->text_dy         = 0u;
    l->graph_dy        = 0u;
    l->text_dx         = 0u;
    l->graph_dx        = 0u;
    l->locked          = 0;

    /* Lock on timing alone: the sync generators run while display is off,
     * so toggling DE must not resize the frame. */
    if (!t->al || !t->vs || !g->al || !g->vs)
        return;
    if (g->mode & 0x08u)
        return;
    if (pc98_gdc_frame_lines(t) != total || pc98_gdc_frame_lines(g) != total)
        return;

    const unsigned t_end = (unsigned) t->vbp + t->al;
    const unsigned g_end = (unsigned) g->vbp + g->al;
    const unsigned start = t->vbp < g->vbp ? t->vbp : g->vbp;
    const unsigned end   = t_end > g_end ? t_end : g_end;
    if (end > vsync_start)
        return;

    l->start           = start;
    l->end             = end;
    l->height          = end - start;
    if (l->height > PC98_MAX_LINES)
        l->height = PC98_MAX_LINES;
    l->active_start[0] = t->vbp;
    l->active_end[0]   = t_end;
    l->active_start[1] = g->vbp;
    l->active_end[1]   = g_end;
    l->text_dy         = (unsigned) t->vbp - start;
    l->graph_dy        = (unsigned) g->vbp - start;
    l->locked          = 1;

    /* A text display cycle is one 8-dot character.  Both chips share the
     * line period, so a graphics cycle is 8 dots times the ratio of the two
     * line lengths: 2 at 2.5 MHz (16-dot words), 1 at 5 MHz. */
    const unsigned t_line = pc98_gdc_line_cycles(t);
    const unsigned g_line = pc98_gdc_line_cycles(g);
    if (t->aw && g->aw && g_line && (t_line == g_line || t_line == 2u * g_line)) {
        const unsigned g_dots  = 8u * (t_line / g_line);
        /* At 31.47 kHz the two layers share one left edge whatever their
         * HS + HBP.  The firmware's 31 kHz SYNC blocks (text HS 8 / HBP 8
         * characters, graphics HS 2 / HBP 4 words; NP2kai's defaults are the
         * same) start the text 128 dots and the graphics 96 dots after
         * HSYNC, yet are meant to overlay, as the 24 kHz blocks do exactly
         * (176 dots each).  Placed by HS + HBP, every text screen sat 32 dots
         * right of the graphics and lost its last four columns to the
         * 640-dot frame.  MAME and the MiSTer PC-9821 core draw both layers
         * from one origin. */
        const unsigned t_dots  = cell_dots;
        const int      common  = !!(d->core.display_freq & 1u);
        const unsigned t_left  = common ? 0u : t_dots * ((unsigned) t->hs + t->hbp);
        const unsigned g_left  = common ? 0u : g_dots * ((unsigned) g->hs + g->hbp);
        const unsigned t_right = t_left + t_dots * t->aw;
        const unsigned g_right = g_left + g_dots * g->aw;
        const unsigned left    = t_left < g_left ? t_left : g_left;
        const unsigned right   = t_right > g_right ? t_right : g_right;
        l->text_dx             = t_left - left;
        l->graph_dx            = g_left - left;
        l->width               = right - left;
        if (l->width > PC98_MAX_WIDTH)
            l->width = PC98_MAX_WIDTH;
    }
}

/* Each phase is an integer number of master GDC display words (two clocks).
 * Prefer the text master; use graphics when only the slave is programmed.
 * The reset fallback is the NEC 24 kHz, 80-word, 440-line display. */
static uint64_t
pc98_raster_phase_delay(pc98_86box_t *d, unsigned phase)
{
    const upd7220_t *g       = &d->core.text_gdc;
    unsigned         divisor = pc98_gdc_clock_divisor(d, 0);
    if (!g->aw || !g->hfp || !g->hs || !g->hbp) {
        g       = &d->core.graph_gdc;
        divisor = pc98_gdc_clock_divisor(d, 1);
    }
    unsigned words;
    if (!g->aw || !g->hfp || !g->hs || !g->hbp) {
        static const unsigned defaults[] = { 80, 8, 8, 10 };
        words                            = defaults[phase - 1];
        divisor                          = 4;
    } else {
        words = phase == 1 ? g->aw : phase == 2 ? g->hfp
            : phase == 3                        ? g->hs
                                                : g->hbp;
    }
    const uint32_t dot_clock_hz = pc98_dot_clock_hz(d);
    uint128_t numerator       = (uint128_t) TIMER_USEC * words * 2u * (1000000u * divisor) + d->raster_clock_remainder;
    uint64_t  delay           = (uint64_t) (numerator / dot_clock_hz);
    d->raster_clock_remainder = (uint32_t) (numerator % dot_clock_hz);
    return delay ? delay : 1;
}

/* Start the free-running raster close to its first vertical retrace. A short
 * initial wait lets VX firmware observe VRTC without delaying boot by a full
 * frame. Phases: 0=first VRTC, 1=AW, 2=HFP, 3=HS, 4=HBP. */
static void
pc98_arm_raster(pc98_86box_t *d, unsigned first_vsync_us)
{
    d->in_vsync     = 0;
    d->in_vblank[0] = d->in_vblank[1] = 1;
    d->raster_line  = 0;
    pc98_update_layout(d);
    memset(d->gdc_clock_remainder, 0, sizeof(d->gdc_clock_remainder));
    for (unsigned i = 0; i < 2; i++)
        d->gdc_clock_denominator[i] = (uint128_t) TIMER_USEC * (1000000u * pc98_gdc_clock_divisor(d, i));
    d->raster_clock_remainder = 0;
    d->gdc_last_tsc           = tsc;
    d->gdc_timer_usec         = TIMER_USEC;
    timer_disable(&d->gdc_timer);
    d->raster_phase = 0;
    upd7220_enable_bus_timing(&d->core.text_gdc, 1);
    upd7220_enable_bus_timing(&d->core.graph_gdc, 1);
    upd7220_set_bus_position(&d->core.text_gdc, 0, 0);
    upd7220_set_bus_position(&d->core.graph_gdc, 0, 0);
    pc98_set_retrace(d, 0);
    timer_set_delay_u64(&d->scan_timer, TIMER_USEC * (uint64_t) first_vsync_us);
}

/* Undocumented 9801/9821 vol. 2, io_wab.txt, onboard interface FAA/FAB.
 * XF98_NECS3 uses the low 5Fh window. NEC's ACCMXX driver writes the high
 * address byte to register 02h for its F0/F4/F8/FC local-bus windows. */
static void
pc98_wab_update_windows(pc98_86box_t *d)
{
    const uint8_t page    = d->wab_regs[1];
    const uint8_t segment = d->wab_regs[2] & 0xfcu;
    const bool    enabled = (d->wab_regs[3] & 1u) != 0;
    const bool    high    = (segment & 0xf0u) == 0xf0u;
    const uint32_t prefix = high ? (uint32_t) segment << 24 : 0;
    uint32_t       base   = 0;

    if (page == 0x5f)
        base = 0xdf000;
    else if ((page & 0xe7) == 0x80 && (high || d->wab_regs[2] == 0))
        base = prefix | (0xf80000 + ((uint32_t) (page & 0x18) << 12));

    if (enabled && base)
        mem_mapping_set_addr(&d->wab_map, base, 0x1000);
    else
        mem_mapping_disable(&d->wab_map);

    /* A zero segment selects the 15 MB window. Keep it distinct from disabled. */
    s3_pc98_set_window(d->wab_gpu, enabled && (high || (base && !d->wab_regs[2])), prefix);
}

static uint8_t
pc98_wab_in(uint16_t port, void *priv)
{
    pc98_86box_t *d = priv;
    if (port == 0xfaa)
        return d->wab_index;
    if (d->wab_index == 0)
        return 0x12;
    return d->wab_index < sizeof(d->wab_regs) ? d->wab_regs[d->wab_index] : 0xff;
}

static void
pc98_wab_out(uint16_t port, uint8_t val, void *priv)
{
    pc98_86box_t *d = priv;
    if (port == 0xfaa) {
        d->wab_index = val;
        return;
    }
    switch (d->wab_index) {
        case 1:
            d->wab_regs[1] = val;
            pc98_wab_update_windows(d);
            break;
        case 2:
            d->wab_regs[2] = val;
            pc98_wab_update_windows(d);
            break;
        case 3: {
            uint8_t changed = d->wab_regs[3] ^ val;
            d->wab_regs[3] = val & 3;
            if (changed & 1)
                pc98_wab_update_windows(d);
            if (changed & 2) {
                s3_pc98_select_output(d->wab_gpu, !!(val & 2));
                d->need_resize = 1;
            }
            break;
        }
        case 4:
            d->wab_regs[4] = val & 0x8c;
            break;
    }
}

static void
pc98_wab_reset(pc98_86box_t *d)
{
    d->wab_index = 0;
    memset(d->wab_regs, 0, sizeof(d->wab_regs));
    d->wab_regs[1] = 0x80;
    pc98_wab_update_windows(d);
    s3_pc98_select_output(d->wab_gpu, false);
}

static void
pc98_scan_tick(void *priv)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;

    if (d != pc98_active)
        return;

    pc98_gdc_sync(d);

    if (d->raster_phase == 0) {
        uint16_t total_lines;
        uint16_t active_start;
        uint16_t active_end;
        uint16_t vsync_start;
        pc98_raster_limits(d, &total_lines, &active_start, &active_end, &vsync_start);
        (void) total_lines;
        (void) active_end;
        d->raster_line = vsync_start;
        upd7220_set_bus_position(&d->core.text_gdc, 0, vsync_start);
        upd7220_set_bus_position(&d->core.graph_gdc, 0, vsync_start);
        pc98_begin_vsync(d);
        d->raster_phase = 1;
        timer_advance_u64(&d->scan_timer, pc98_raster_phase_delay(d, 1));
        return;
    }

    if (d->raster_phase == 1) {
        /* Games use HBLANK to pace raster effects and line-at-a-time animation. */
        d->raster_phase = 2;
        pc98_set_retrace(d, 1);
        timer_advance_u64(&d->scan_timer, pc98_raster_phase_delay(d, 2));
        return;
    }

    if (d->raster_phase < 4) {
        ++d->raster_phase;
        timer_advance_u64(&d->scan_timer,
                          pc98_raster_phase_delay(d, d->raster_phase));
        return;
    }

    /* End HBLANK and advance one scanline. Command/memory execution has its
     * own clock and no longer advances in coarse raster-sized batches. */
    d->raster_phase = 1;

    uint16_t total_lines;
    uint16_t active_start;
    uint16_t active_end;
    uint16_t vsync_start;
    pc98_raster_limits(d, &total_lines, &active_start, &active_end, &vsync_start);

    d->raster_line++;
    if (d->raster_line >= total_lines) {
        d->raster_line = 0;
        d->in_vsync    = 0;
        pc98_update_layout(d);
    }
    const pc98_layout_t *layout = &d->layout;
    for (unsigned i = 0; i < 2u; i++)
        d->in_vblank[i] = d->raster_line < layout->active_start[i] || d->raster_line >= layout->active_end[i];
    pc98_set_retrace(d, 0);

    /* The frame buffer covers both GDCs' active lines, which can start and
     * end on different raster lines (see pc98_layout_t). */
    if (d->raster_line == layout->end)
        pc98_present_frame(d);
    if (d->raster_line == vsync_start)
        pc98_begin_vsync(d);

    /* Sample display memory as the beam enters each active line. Writes to
     * an already scanned row must not redraw that row at frame end. */
    if (!d->output_override && !(d->wab_regs[3] & 2) && d->raster_line >= layout->start && d->raster_line < layout->end && d->monitor->target_buffer) {
        /* Graphics needs bit 0 as well (two-field interlace); the text GDC's
         * repeat bit works on its own (see pc98_render_text()). */
        const unsigned graph_doubled = ((d->core.graph_gdc.mode & 0x09u) == 0x09u);
        const unsigned text_doubled  = !!(d->core.text_gdc.mode & 0x08u);
        unsigned       interlace     = graph_doubled || text_doubled;
        unsigned       y             = (d->raster_line - layout->start) << interlace;
        if (!y) {
            video_wait_for_buffer_monitor(d->monitor);
            memset(d->linear_rows, 0, sizeof(d->linear_rows));
            unsigned height = (layout->end - layout->start) << interlace;
            unsigned max_h  = pc98_active_height(d);
            if ((unsigned) d->monitor->target_buffer->h < max_h)
                max_h = (unsigned) d->monitor->target_buffer->h;
            for (unsigned row = height; row < max_h; row++)
                memset(d->monitor->target_buffer->line[row], 0, PC98_MAX_WIDTH * sizeof(uint32_t));
        }
        pc98_render_lines(d, y, y + (1u << interlace));
    }

    timer_advance_u64(&d->scan_timer, pc98_raster_phase_delay(d, 1));
}

/* Present the completed raster. Returns 0 if there is nowhere to draw. */
static int
pc98_present_frame(pc98_86box_t *d)
{
    monitor_t *monitor = d->monitor;

    if (d->output_override || (d->wab_regs[3] & 2)) {
        d->frame_no++;
        return 0;
    }
    if (!monitor->target_buffer)
        return 0;

#if PC98_LOG_ENABLED
    if (d->core.video_ff[7] != d->display_on || !d->logged_state) {
        d->display_on   = d->core.video_ff[7];
        d->logged_state = 1;
        pc98_log("[PC98] display %s at frame %u (text GDC de=%u, graphics de=%u)\n",
              d->display_on ? "enabled" : "disabled", d->frame_no,
              d->core.text_gdc.de, d->core.graph_gdc.de);
    }
#endif

    /* Reapply the geometry after init and reset, when the renderer may
     * need sizing even if the monitor's dimensions match. */
    const int disp_x = (int) pc98_active_width(d);
    const int disp_y = (int) pc98_active_height(d);
    if (d->need_resize || monitor->mon_xsize != disp_x || monitor->mon_ysize != disp_y || video_force_resize_get_monitor(monitor)) {
        monitor->mon_xsize = disp_x;
        monitor->mon_ysize = disp_y;
        set_screen_size_monitor(disp_x, disp_y, monitor);
        video_force_resize_set_monitor(0, monitor);
        d->need_resize = 0;
    }
    if (d->linear_graphics)
        pc98_interpolate_rasters(d);
    video_blit_memtoscreen_monitor(0, 0, disp_x, disp_y, monitor);
    frames++;
    monitor->mon_res_x = disp_x;
    monitor->mon_res_y = disp_y;
    monitor->mon_bpp   = (d->core.has_pegc && d->core.pegc_palette_active) ? 8 : 4;
    d->frame_no++;
    return 1;
}

/* Pass-through output, using the same override interface as the Voodoo. */
static void
pc98_set_override(void *priv, int val)
{
    pc98_86box_t *d = priv;

    if (d->output_override && !val) {
        d->need_resize = 1;
        video_force_resize_set_monitor(1, d->monitor);
    }
    d->output_override = !!val;
}

int
pc9801_video_firmware_available_for_model(pc98_model_t model)
{
    int have_ipl = pc98_ipl_available_for_model(model);
    return have_ipl && pc98_rom_has_size(PC98_FONT_PATH, PC98_FONT_DUMP_SIZE) && pc98_rom_has_size(PC98_KANJI_X01_PATH, 0x8000u) && pc98_rom_has_size(PC98_KANJI_X02_PATH, 0x8000u) && pc98_rom_has_size(PC98_KANJI_X03_PATH, 0x8000u) && pc98_rom_has_size(PC98_KANJI_X04_PATH, 0x8000u);
}

int
pc9801_video_firmware_available(void)
{
    return pc9801_video_firmware_available_for_model(PC98_MODEL_VX);
}

static int
pc98_available(void)
{
    return pc9801_video_firmware_available();
}

static int
pc9821ap2_available(void)
{
    return pc9801_video_firmware_available_for_model(PC98_MODEL_AP2);
}

static int
pc98_fonts_available(void)
{
    return pc98_rom_has_size(PC98_FONT_PATH, PC98_FONT_DUMP_SIZE) && pc98_rom_has_size(PC98_KANJI_X01_PATH, 0x8000u) && pc98_rom_has_size(PC98_KANJI_X02_PATH, 0x8000u) && pc98_rom_has_size(PC98_KANJI_X03_PATH, 0x8000u) && pc98_rom_has_size(PC98_KANJI_X04_PATH, 0x8000u);
}

/* The BX4 and the Xe10 share one ROM set. */
static int
pc98_bx4_available(void)
{
    return pc98_bx4_banks_available() && pc98_fonts_available();
}

/* The NVR file of a model's battery-backed CG backup RAM, or NULL. */
static const char *
pc98_backup_ram_file(pc98_model_t model)
{
    if (model == PC98_MODEL_AP2)
        return PC9821AP2_BACKUP_RAM_FILE;
    if (model == PC98_MODEL_BX4)
        return (pc98_board_variant == PC98_VARIANT_XE10) ? PC9821XE10_BACKUP_RAM_FILE : PC9801BX4_BACKUP_RAM_FILE;
    return NULL;
}

static void
pc98_backup_ram_save(pc98_86box_t *d)
{
    const char *file = pc98_backup_ram_file(d->core.model);

    if (!d->core.backup_ram_dirty || !file)
        return;
    FILE *f = nvr_fopen((char *) file, "wb");
    if (f) {
        (void) fwrite(d->backup_ram, 1, sizeof(d->backup_ram), f);
        fclose(f);
        d->core.backup_ram_dirty = false;
    }
}

/* The board's CG backup RAM select line.  The firmware releases it after each
 * access to its settings (and the BX4 PCI BIOS after each ESCD access), so
 * the contents are written out then: device close does not run on every
 * way out of the emulator. */
void
pc9801_video_set_cg_backup(void *priv, int select)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;

    if (!d)
        return;
    if (d->core.cg_backup_select && !select) {
        pc98_backup_ram_save(d);
        pc98_ap2_apply_sound_switch(d);
    }
    d->core.cg_backup_select = !!select;
}

static int
pc98_h98s_available(void)
{
    return pc9801_video_firmware_available_for_model(PC98_MODEL_H98S);
}

/* The Ap2 memory switches sit in battery-backed RAM behind the tail of text
 * VRAM, so they keep their values across power cycles.  Whether POST then
 * keeps them is the guest's choice: SETUP's memory-switch option (DIP SW2-5)
 * makes the BIOS rewrite its defaults at every boot. */
static void
pc98_memsw_load(pc98_86box_t *d)
{
    /* MSW4 bit 3 (A3FEEh) defaults on for built-in FM sound. A saved
     * switch image takes precedence, even when the guest cleared it. */
    if ((d->core.model == PC98_MODEL_AP2) ||
        ((d->core.model == PC98_MODEL_DA) && machine_get_config_int("onboard_sound")))
        d->core.memsw[7] |= 0x08u;

    d->memsw_dirty = 0;
    if (d->core.model == PC98_MODEL_AP2) {
        uint8_t memsw[sizeof(d->core.memsw)];
        FILE   *f = nvr_fopen(PC9821AP2_MEMSW_FILE, "rb");

        if (!f)
            return;
        if (fread(memsw, 1, sizeof(memsw), f) == sizeof(memsw))
            memcpy(d->core.memsw, memsw, sizeof(memsw));
        fclose(f);
    } else {
        FILE   *fp = nvr_fopen(PC98_MEMSW_FILE, "rb");
        uint8_t buf[sizeof(d->core.memsw)];

        if (!fp)
            return;
        if (fread(buf, 1, sizeof(buf), fp) == sizeof(buf))
            memcpy(d->core.memsw, buf, sizeof(buf));
        fclose(fp);
    }
}

static int
pc98_memsw_save(pc98_86box_t *d)
{
    if (d->core.model == PC98_MODEL_AP2) {
        FILE *f = nvr_fopen(PC9821AP2_MEMSW_FILE, "wb");

        if (!f)
            return 0;
        const int ok = fwrite(d->core.memsw, 1, sizeof(d->core.memsw), f) == sizeof(d->core.memsw);
        fclose(f);
        return ok;
    } else {
        FILE *fp = nvr_fopen(PC98_MEMSW_FILE, "wb");

        if (!fp)
            return 0;
        const int ok = fwrite(d->core.memsw, 1, sizeof(d->core.memsw), fp) == sizeof(d->core.memsw);
        fclose(fp);
        return ok;
    }
}

void
pc9801_video_memsw_commit(void *priv)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;

    if (!d || (d->core.model != PC98_MODEL_AP2) || !d->memsw_dirty)
        return;

    if (pc98_memsw_save(d))
        d->memsw_dirty = 0;
    pc98_ap2_apply_sound_switch(d);
}

static void
pc98_ap2_apply_sound_switch(pc98_86box_t *d)
{
    if (!d || (d->core.model != PC98_MODEL_AP2))
        return;

    /* SETUP stores inverted sound bits at CG 5620h, line 4 (RAM 409h):
     * 0 = disabled, 2 = sound without BIOS, 3 = sound with BIOS.
     * The firmware treats the remaining encoding, 1, as 3. */
    const uint8_t sound = (uint8_t) ~d->backup_ram[0x409u] & 3u;
    pc98_86_set_internal_enabled(sound != 0);
    if (d->sound_bios) {
        if (sound & 1u)
            mem_mapping_enable(&d->sound_bios->mapping);
        else
            mem_mapping_disable(&d->sound_bios->mapping);
    }
}

static int
pc98_da_available(void)
{
    return pc9801_video_firmware_available_for_model(PC98_MODEL_DA);
}

/* Replace the ITF's default text timing table with the standard PC-98
 * 640x400 parameters.  The H98S has a normal-mode 640x400 display, but its
 * ITF programs the 750-line H98 high-resolution timing (mode 18h, AL=376,
 * CL=14) whenever it skips the normal hand-off.  These eight bytes are the
 * PRAM stream the PC-9801VX firmware uses: mode 10h, AL=400 and 8x16 cells. */
static void
pc98_h98s_patch_normal_text(uint8_t *ipl)
{
    static const uint8_t timing[8] = { 0x10, 0x4e, 0x07, 0x25, 0x07, 0x07, 0x90, 0x65 };
    uint8_t             *p          = ipl + 0x0e79fu;

    if ((p[0] == 0x18) && (p[1] == 0x26) && (p[6] == 0x77) && (p[7] == 0x6d)) {
        memcpy(p, timing, sizeof(timing));
        if (ipl[0x0e797u] == 0x0e)
            ipl[0x0e797u] = 0x0f;
    }
}

/* Experimental: the ITF polls [055Fh] for SASI completion before it has
 * programmed the PIC, so an unresponsive unit stalls the boot.  Turn that
 * test into an unconditional set; the XOR that follows clears it again. */
static void
pc98_h98s_patch_timeout(uint8_t *ipl)
{
    uint8_t *p = ipl + 0x0be2bu; /* chip 1BE2Bh = bank 0, offset BE2Bh */

    if ((p[0] == 0xf6) && (p[1] == 0x06) && (p[2] == 0x5f) && (p[3] == 0x05) && (p[4] == 0x01)) {
        p[0] = 0x80; /* or byte ptr [055Fh], 1 */
        p[1] = 0x0e;
    }
}

/* The ITF sums the whole F0000h-FFFFFh window of the bank selected by 43Dh
 * = 10h (the RAM stub at 1000:1C82, copied from F800:9C82) and reports MAIN
 * ROM SUM ERROR unless each byte lane adds up to zero.  The unmodified
 * hcz8k high half balances; the patches above live in that bank, so restore
 * the balance with two bytes of the alignment padding in front of the FA000h
 * module (hcz8k[19FFEh], erased to 00h). */
static void
pc98_h98s_patch_checksum(uint8_t *ipl)
{
    unsigned lo = 0u;
    unsigned hi = 0u;

    if (ipl[0x99feu] || ipl[0x99ffu])
        return;
    for (unsigned i = 0; i < 0x10000u; i += 2u) {
        lo = (lo + ipl[i]) & 0xffu;
        hi = (hi + ipl[i + 1u]) & 0xffu;
    }
    ipl[0x99feu] = (uint8_t) (0u - lo);
    ipl[0x99ffu] = (uint8_t) (0u - hi);
}

static void *
pc98_init(const device_t *info)
{
    pc98_86box_t *d = (pc98_86box_t *) calloc(1, sizeof(*d));
    if (!d)
        return NULL;

    pc98_video_init(&d->core);

    if (!load_font_from_rom_path(&d->core)) {
        pc98_video_destroy(&d->core);
        free(d);
        return NULL;
    }

    /* The 24-dot kanji font is optional: without it the high-resolution text
     * screen keeps using the 16-dot FONT.ROM image. */
    load_font24(d);

    d->core.model = (pc98_model_t) info->local;
    pc98_memsw_load(d);
    /* The BX4 has the PEGC too: its ITF turns on 256-colour mode (6Ah <- 07h,
     * 21h), sets E0102h = 1 and tests 512 KiB of linear VRAM at F00000h
     * (F800:1416, EXTENDED GVRAM ERROR if absent), and its BIOS switches to
     * 256 colours itself (bank 6 offsets 6231h and 7D4Fh, BDA 054Dh bit 7). */
    d->core.has_pegc = (d->core.model == PC98_MODEL_AP2) || (d->core.model == PC98_MODEL_BX4);

    d->odd_line_level = (uint16_t) ((machine_get_config_int("odd_line_brightness") * 256) / 100);
    d->ipl            = pc98_ipl_load_for_model(d->core.model);
    if (d->core.model == PC98_MODEL_H98S) {
        d->ipl_h98s = 1u;
        if (d->ipl) {
            pc98_h98s_patch_timeout(d->ipl);
            if (!machine_get_config_int("h98s_display"))
                pc98_h98s_patch_normal_text(d->ipl);
            pc98_h98s_patch_checksum(d->ipl);
        }
    }
    if (d->ipl_h98s) {
        /* The H98S ITF never writes the FF7 display-enable bit; it relies on
         * the power-on default, which is "display on" on real hardware. */
        d->core.video_ff[7] = 1u;
    }
    if (d->ipl && d->core.model == PC98_MODEL_BX4) {
        d->firmware_banks = pc98_bx4_banks_load();
        if (!d->firmware_banks) {
            free(d->ipl);
            d->ipl = NULL;
        }
    } else if (d->ipl && d->core.model == PC98_MODEL_AP2) {
        /* NULL with a separate itf.rom + bios.rom: 043Fh then selects nothing. */
        d->firmware_banks = pc9821ap2_banks_load();
    }
    if (!d->ipl) {
        pc98_video_destroy(&d->core);
        free(d);
        return NULL;
    }
    if (d->core.model == PC98_MODEL_DA && machine_get_config_int("skip_timer_checks") && pc98_bios_patch_da_timer(d->ipl + 0x10000u, 0x8000u) == PC98_BIOS_PATCH_UNSUPPORTED) {
        ui_msgbox_header(MBX_ERROR, "PC-9801DA BIOS timer patch",
                         "The loaded DA BIOS revision is not supported by the timer patch. "
                         "Disable Skip BIOS timer checks to start with the original firmware.");
        free(d->ipl);
        pc98_video_destroy(&d->core);
        free(d);
        return NULL;
    }
    if (device_get_config_int("linear_line_doubling")) {
        d->linear_graphics = malloc((PC98_MAX_LINES / 2u) * sizeof(*d->linear_graphics));
        if (!d->linear_graphics) {
            free(d->ipl);
            free(d->firmware_banks);
            pc98_video_destroy(&d->core);
            free(d);
            return NULL;
        }
        cga_interpolate_init();
    }
    /* Hardware reset enters the banked window with the ITF low half selected
     * (43Dh power-on state 0x18): both hcz8k halves end in "ljmp F800:0000",
     * and with the low half selected F800:0000 is the 386 cache-init stub
     * (which reads back and rewrites 43Dh to preserve the bank) leading into
     * the full ITF main body.  The other machines' ITF lives entirely in the
     * high half, so they come up with bank 0. */
    d->ipl_bank   = (d->core.model == PC98_MODEL_H98S) ? 1u : 0u;
    d->flash_bank = 0xffu;
#if PC98_LOG_ENABLED
    pc98_log("[PC98] IPL reset vector bytes:");
    for (unsigned i = 0; i < 16; i++)
        pc98_log(" %02X", d->ipl[0x17ff0u + i]);
    pc98_log("\n");
#endif
    d->core.ipl_rom  = d->ipl;
    d->core.ipl_size = d->ipl_h98s ? PC98_IPL_H98S_REGION_SIZE : PC98_IPL_REGION_SIZE;
    d->core.owns_ipl = 0;

    /* The Ap2 maps its CG backup RAM with SDIP 8E1Eh bit 2, the BX4 with
     * 18F2h index 17h bit 0 (both in m_pc98.c). */
    if (pc98_backup_ram_file(d->core.model)) {
        FILE *f = nvr_fopen((char *) pc98_backup_ram_file(d->core.model), "rb");
        if (!f || fread(d->backup_ram, 1, sizeof(d->backup_ram), f) != sizeof(d->backup_ram))
            memset(d->backup_ram, 0xff, sizeof(d->backup_ram));
        if (f)
            fclose(f);
        d->core.backup_ram = d->backup_ram;
    }

    /* VX presents a 0x18000 banked IPL window at E8000-FFFFF and mirrors the
     * same window at FE8000-FFFFFF for the 80286 reset vector.  The PC-H98S
     * only decodes F0000h-FFFFFh: its ITF tests E0000h-EFFFFh as plain RAM
     * (hcz8k[0B139] block table) and banks the 64 KiB window through 43Dh. */
    const uint32_t ipl_base = d->ipl_h98s ? 0x000f0000u : 0x000e8000u;
    const uint32_t ipl_size = d->ipl_h98s ? 0x00010000u : PC98_IPL_WINDOW_SIZE;
    mem_mapping_add(&d->ipl_low_map, ipl_base, ipl_size,
                    ipl_rb, ipl_rw, ipl_rl, NULL, NULL, NULL,
                    NULL, MEM_MAPPING_EXTERNAL | MEM_MAPPING_ROM, d);
    mem_mapping_add(&d->ipl_high_map, 0x00fe8000, PC98_IPL_WINDOW_SIZE,
                    ipl_rb, ipl_rw, ipl_rl, NULL, NULL, NULL,
                    NULL, MEM_MAPPING_EXTERNAL | MEM_MAPPING_ROM, d);
    /* 32-bit upgrades fetch the reset vector at FFFFFFF0h. */
    if (PC98_MODEL_IS_486(d->core.model) || (is386 && !cpu_16bitbus))
        mem_mapping_add(&d->ipl_reset_map, 0xfffe8000u, PC98_IPL_WINDOW_SIZE,
                        ipl_rb, ipl_rw, ipl_rl, NULL, NULL, NULL,
                        NULL, MEM_MAPPING_EXTERNAL | MEM_MAPPING_ROM, d);

    if (d->core.model == PC98_MODEL_BX4) {
        d->shadow_ram = (uint8_t *) calloc(1, PC98_SHADOW_SIZE);
        if (d->shadow_ram) {
            d->window_bank = PC98_WINDOW_IDENTITY;
            mem_mapping_add(&d->window_map, PC98_WINDOW_BASE, PC98_WINDOW_SIZE,
                            window_rb, window_rw, window_rl,
                            window_wb, window_ww, window_wl,
                            NULL, MEM_MAPPING_INTERNAL, d); /* overrides conventional RAM */
            mem_mapping_disable(&d->window_map);
            io_sethandler(0x0461, 1, window_bank_in, NULL, NULL, window_bank_out, NULL, NULL, d);
            io_sethandler(0x053d, 1, ram_bios_in, NULL, NULL, ram_bios_out, NULL, NULL, d);
        }
    }
    d->window_a_bank = 0x0au;
    io_sethandler(0x0463, 1, (d->core.model == PC98_MODEL_BX4) ? window_a_bank_in : NULL, NULL, NULL,
                  window_a_bank_out, NULL, NULL, d);

    d->ide_bios = pc98_ide_bios_find(d);
    if (d->ide_bios)
        mem_mapping_add(&d->ide_bios_map, PC98_IDE_BIOS_BASE, PC98_IDE_BIOS_SIZE,
                        ide_bios_rb, ide_bios_rw, ide_bios_rl, NULL, NULL, NULL,
                        NULL, MEM_MAPPING_EXTERNAL | MEM_MAPPING_ROM, d);

    if ((d->core.model == PC98_MODEL_BX4) && d->firmware_banks) {
        /* Added before the onboard IDE device (machine init order), so the
         * IDE BIOS work RAM, when its gate is open, takes priority. */
        mem_mapping_add(&d->pci_bios_map, PC98_FLASH_WINDOW_BASE, PC98_FLASH_WINDOW_SIZE,
                        pci_bios_rb, pci_bios_rw, pci_bios_rl, NULL, NULL, NULL,
                        NULL, MEM_MAPPING_EXTERNAL | MEM_MAPPING_ROM, d);
        mem_mapping_disable(&d->pci_bios_map);
        d->flash_window = PC98_FLASH_WINDOW_INIT;
        io_sethandler(0x063c, 1, flash_window_in, NULL, NULL, flash_window_out, NULL, NULL, d);
    }

    mem_mapping_add(&d->tvram_map, 0x000a0000, 0x4000,
                    tvram_rb, tvram_rw, NULL, tvram_wb, tvram_ww, NULL,
                    NULL, MEM_MAPPING_EXTERNAL, d);
    mem_mapping_add(&d->cg_map, 0x000a4000, 0x1000,
                    cg_rb, cg_rw, NULL, cg_wb, cg_ww, NULL,
                    NULL, MEM_MAPPING_EXTERNAL, d);

    static const uint32_t base[6] = { 0x000a8000, 0x000b0000, 0x000b8000, 0x000e0000, 0x00f00000, 0xfff00000};
    /* The H98 series keeps the standard windows but also shows the same
     * text VRAM and CG window at E0000h/E4000h, and exposes all four GVRAM
     * planes in the 128 KiB block at C0000h.  Its E0000-E4FFF area is text
     * and CG, so the VX plane-3 window at E0000h is not installed and
     * E5000-E7FFF stays unmapped (option-ROM space there is not modelled). */
    const unsigned planes = d->ipl_h98s ? 3u : 6u;
    for (unsigned i = 0; i < planes; i++) {
        d->plane_map[i].dev   = d;
        d->plane_map[i].plane = (uint8_t) i;
        if (i >= 4) {
            if (d->core.has_pegc) {
                mem_mapping_add(&d->gvram_map[i], base[i], 0x80000,
                                ext_gvram_rb, ext_gvram_rw, ext_gvram_rl,
                                ext_gvram_wb, ext_gvram_ww, ext_gvram_wl,
                                NULL, MEM_MAPPING_EXTERNAL, &d->plane_map[i]);
                mem_mapping_disable(&d->gvram_map[i]);
            }
        } else {
            mem_mapping_add(&d->gvram_map[i], base[i], 0x8000,
                            gvram_rb, gvram_rw, gvram_rl, gvram_wb, gvram_ww, gvram_wl,
                            NULL, MEM_MAPPING_EXTERNAL, &d->plane_map[i]);
        }
    }
    if (d->ipl_h98s) {
        /* Experiment: RAM in place of the F0000h window while 43Dh = 12h. */
        mem_mapping_add(&d->h98s_shadow_map, 0x000f0000, 0x10000,
                        h98s_shadow_rb, h98s_shadow_rw, h98s_shadow_rl,
                        h98s_shadow_wb, h98s_shadow_ww, h98s_shadow_wl,
                        NULL, MEM_MAPPING_EXTERNAL, d);
        mem_mapping_disable(&d->h98s_shadow_map);
        /* The high-resolution text timing keeps its console in the E0000h
         * window, and the display scans it there.  It stays mapped for the
         * whole session: the ITF also verifies that area as plain memory,
         * which the 16 KiB store satisfies, and anything else answering
         * there makes its POST report a memory error. */
        mem_mapping_add(&d->tvram_hi_map, 0x000e0000, 0x4000,
                        tvram_rb, tvram_rw, NULL, tvram_wb, tvram_ww, NULL,
                        NULL, MEM_MAPPING_EXTERNAL, d);
        /* Experiment (takes priority over the A4000h CG window). */
        mem_mapping_add(&d->h98_cgram_map, 0x000a4000, 0x4000,
                        h98_cgram_rb, h98_cgram_rw, NULL, h98_cgram_wb, h98_cgram_ww, NULL,
                        NULL, MEM_MAPPING_EXTERNAL, d);
        static const uint32_t h98_base[4] = { 0x000c0000, 0x000c8000, 0x000d0000, 0x000d8000 };
        for (unsigned i = 0; i < 4; i++) {
            d->plane_hi_map[i].dev   = d;
            d->plane_hi_map[i].plane = (uint8_t) i;
            mem_mapping_add(&d->gvram_hi_map[i], h98_base[i], 0x8000,
                            gvram_rb, gvram_rw, NULL, gvram_wb, gvram_ww, NULL,
                            NULL, MEM_MAPPING_EXTERNAL, &d->plane_hi_map[i]);
        }
    }

    /* Install only real video ports.  In particular the odd 71/73/75/77
     * ports are the motherboard PIT and must remain available. */
    {
        static const uint16_t vp[] = {
            0x0060, 0x0062, 0x0068, 0x006a, 0x006c, 0x006e,
            0x0070, 0x0072, 0x0074, 0x0076, 0x0078, 0x007a, 0x007c, 0x007e,
            0x00a0, 0x00a1, 0x00a2, 0x00a3, 0x00a4, 0x00a5, 0x00a6, 0x00a8, 0x00a9, 0x00aa, 0x00ac, 0x00ae
        };
        for (unsigned i = 0; i < sizeof(vp) / sizeof(vp[0]); i++)
            io_sethandler(vp[i], 1, pc98_inb, NULL, NULL, pc98_outb, NULL, NULL, d);

        io_sethandler(0x04a0, 0x10, pc98_inb, pc98_inw, NULL, pc98_outb, pc98_outw, NULL, d);

        /* NEC uPD72120 AGDC.  Only the register blocks are decoded; the
         * 43Ah block stops short of the IPL bank latch at 043Dh. */
        if (d->ipl_h98s) {
            io_sethandler(0x40a0, 0x10, agdc_in, NULL, NULL, agdc_out, NULL, NULL, d);
            io_sethandler(0x41a0, 0x10, agdc_in, NULL, NULL, agdc_out, NULL, NULL, d);
            io_sethandler(0x43ac, 0x04, agdc_in, NULL, NULL, agdc_out, NULL, NULL, d);
            io_sethandler(0x44a0, 0x10, agdc_in, NULL, NULL, agdc_out, NULL, NULL, d);
            io_sethandler(0x45a0, 0x10, agdc_in, NULL, NULL, agdc_out, NULL, NULL, d);
            io_sethandler(0x46a0, 0x10, agdc_in, NULL, NULL, agdc_out, NULL, NULL, d);
            io_sethandler(0x47a0, 0x10, agdc_in, NULL, NULL, agdc_out, NULL, NULL, d);
        }

        io_sethandler(0x043d, 1, NULL, NULL, NULL, ipl_bank_out, NULL, NULL, d);
        /* The H98S ITF detects EMS by writing AA55h at B0000h with 43Dh's
         * neighbour 043Fh at 22h and reading it back at 20h (hcz8k[0B823]);
         * it reports EMS ERROR when the byte survives.  043Fh bit 1 swaps
         * the B0000h page frame between VRAM and EMS (io_mem). */
        if ((d->core.model == PC98_MODEL_DA) || d->ipl_h98s)
            io_sethandler(0x043f, 1, NULL, NULL, NULL, pc98_ems_bank_out, NULL, NULL, d);
        else if (PC98_MODEL_IS_486(d->core.model))
            io_sethandler(0x043f, 1, NULL, NULL, NULL, pc98_flash_bank_out, NULL, NULL, d);
        if (d->core.has_pegc) {
            io_sethandler(0x00a7, 1, pc98_inb, NULL, NULL, pc98_outb, NULL, NULL, d);
            io_sethandler(0x09a0, 1, pc98_inb, NULL, NULL, pc98_outb, NULL, NULL, d);
            io_sethandler(0x09a2, 1, pc98_inb, NULL, NULL, pc98_outb, NULL, NULL, d);
            io_sethandler(0x0eaa, 1, vram_detach_in, NULL, NULL, vram_detach_out, NULL, NULL, d);
        }
        if (d->core.model == PC98_MODEL_BX4)
            io_sethandler(0x0fac, 1, display_relay_in, NULL, NULL, display_relay_out, NULL, NULL, d);
    }

    d->monitor = video_monitor_pending;
    video_inform_card(NULL, &pc98_timings, VIDEO_FLAG_TYPE_SPECIAL, d->monitor);
    d->need_resize = 1;
    pc98_active    = d; /* this device now owns the display; see pc98_scan_tick */
    pc98_gfx_mode_sync(d);
    video_set_override_handler(d, pc98_set_override);
    d->vrtc_armed  = 1; /* The hardware produces one initial CRTV request. */
    timer_add(&d->scan_timer, pc98_scan_tick, d, 0);
    timer_add(&d->gdc_timer, pc98_gdc_tick, d, 0);
    pc98_arm_raster(d, 1000u);

    /* The BX4's GD5430 sits on the FAAh/FABh registers too, so a C-Bus WAB
     * replaces it rather than sharing those ports. */
    if ((d->core.model == PC98_MODEL_BX4) && (pc98_board_variant == PC98_VARIANT_BX4) && !pc98_wab_enabled &&
        device_get_config_int("onboard_gd5430"))
        d->onboard_gd5430 = device_add(&pc98_gd5430_onboard_device);

    if (d->core.model == PC98_MODEL_AP2 && !pc98_wab_enabled && device_get_config_int("onboard_s3")) {
        d->wab_gpu = device_add(&s3_pc9821ap2_device);
        if (d->wab_gpu) {
            s3_pc98_init_window(d->wab_gpu, &d->wab_map);
            pc98_wab_reset(d);
            io_sethandler(0xfaa, 2, pc98_wab_in, NULL, NULL, pc98_wab_out, NULL, NULL, d);
        }
    }

    /* Deliberately no frame is presented here.  Composing one would mean
     * blitting from inside machine initialisation, before the renderer is
     * guaranteed to have a target buffer or a running blit thread - a null
     * dereference in the first case and a wait that never completes in the
     * second.  need_resize makes the first scheduled frame establish the
     * geometry instead, which is a millisecond away. */
    if ((d->core.model == PC98_MODEL_AP2) && d->firmware_banks) {
        d->sound_bios = calloc(1, sizeof(*d->sound_bios));
        if (d->sound_bios && rom_init_data(d->sound_bios,
                                          d->firmware_banks + 0x0c000u,
                                          0xcc000u, 0x4000, 0x3fff,
                                          MEM_MAPPING_EXTERNAL) != 0) {
            free(d->sound_bios);
            d->sound_bios = NULL;
        }
    }
    pc98_ap2_apply_sound_switch(d);
    return d;
}

static void
pc98_reset(void *priv)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;

    pc9801_video_memsw_commit(d);
    pc98_ap2_apply_sound_switch(d);
    d->ipl_bank        = 0;
    d->flash_bank      = 0xffu;
    if ((d->core.model == PC98_MODEL_BX4) && d->firmware_banks) {
        d->flash_window = PC98_FLASH_WINDOW_INIT;
        flash_window_update(d);
    }
    if (d->shadow_ram) {
        /* Power-on: the ITF runs from ROM and fills the RAM copy itself. */
        d->ram_bios_ctrl = 0;
        d->window_bank   = PC98_WINDOW_IDENTITY;
        mem_mapping_disable(&d->window_map);
    }
    d->window_a_bank   = 0x0au;
    d->vram_detach     = 0;
    d->display_relay   = 0;
    vram_detach_apply(d);
    d->need_resize     = 1;
    d->output_override = 0;
    d->core.ems_selected = 0;
    memset(d->ems, 0, sizeof(d->ems));
#if PC98_LOG_ENABLED
    d->logged_state = 0;
#endif
    pc98_video_reset(&d->core);
    pc98_gfx_mode_sync(d);
    if (d->wab_gpu)
        pc98_wab_reset(d);
    pc98_pegc_sync_linear_map(d);
    d->vram_page_deadline = 0;
    d->vram_write_read    = 0;
    pc9801_video_vrtc_reset(d);
    pc98_arm_raster(d, 1000u);
    video_force_resize_set_monitor(1, d->monitor);
}

static void
pc98_force_redraw(void *priv)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;
    d->need_resize  = 1;
}

static void
pc98_close(void *priv)
{
    pc98_86box_t *d = (pc98_86box_t *) priv;

    if (d->wab_gpu) {
        io_removehandler(0xfaa, 2, pc98_wab_in, NULL, NULL, pc98_wab_out, NULL, NULL, d);
        mem_mapping_disable(&d->wab_map);
    }
    /* The frame timer lives inside this allocation and is linked into 86Box's
     * timer list, so it has to be taken out before the memory goes away. */
    if (d->core.model == PC98_MODEL_AP2)
        pc9801_video_memsw_commit(d);
    else
        (void) pc98_memsw_save(d);
    timer_disable(&d->scan_timer);
    timer_disable(&d->gdc_timer);
    if (pc98_active == d) {
        video_set_override_handler(NULL, NULL);
        pc98_active = NULL;
        pc98_gfx_mode_set(0);
    }

    pc98_backup_ram_save(d);

    if (d->sound_bios) {
        /* Keep the registered mapping node alive until the memory reset. */
        mem_mapping_disable(&d->sound_bios->mapping);
        mem_mapping_set_handler(&d->sound_bios->mapping, NULL, NULL, NULL, NULL, NULL, NULL);
        mem_mapping_set_exec(&d->sound_bios->mapping, NULL);
        mem_mapping_set_p(&d->sound_bios->mapping, NULL);
        free(d->sound_bios->rom);
        d->sound_bios->rom = NULL;
    }
    free(d->ipl);
    free(d->firmware_banks);
    free(d->shadow_ram);
    free(d->linear_graphics);
    free(d->font24);
    free(d->font24_have);
    d->ipl          = NULL;
    d->core.ipl_rom = NULL;
    pc98_video_destroy(&d->core);
    free(d);
}

pc98_video_t *
pc9801_video_get_core(void *priv)
{
    return priv ? &((pc98_86box_t *) priv)->core : NULL;
}

pc98_model_t
pc9801_video_get_model(void *priv)
{
    return priv ? ((pc98_86box_t *) priv)->core.model : PC98_MODEL_VX;
}

static const device_config_t pc98_video_config[] = {
    { .name        = "linear_line_doubling",
      .description = "Linear interpolation (200-line graphics)",
      .type        = CONFIG_BINARY,
      .default_int = 0 },
    { .name = "", .type = CONFIG_END }
};

const device_t pc9801_video_device = {
    .name          = "NEC PC-9801 dual GDC + GRCG/EGC",
    .internal_name = "pc9801_video",
    .flags         = DEVICE_ONBOARD,
    .local         = PC98_MODEL_VX,
    .init          = pc98_init,
    .close         = pc98_close,
    .reset         = pc98_reset,
    .available     = pc98_available,
    .speed_changed = pc98_speed_changed,
    .force_redraw  = pc98_force_redraw,
    .config        = pc98_video_config
};

/* PC-H98S (NESA): the same dual-GDC board, with its own ITF/BIOS images and
 * a text mode that doubles the character height (750 lines from AL=376). */
const device_t pc9801h98s_video_device = {
    .name          = "NEC PC-H98S dual GDC + GRCG/EGC",
    .internal_name = "pc9801h98s_video",
    .flags         = DEVICE_ONBOARD,
    .local         = PC98_MODEL_H98S,
    .init          = pc98_init,
    .close         = pc98_close,
    .reset         = pc98_reset,
    .available     = pc98_h98s_available,
    .speed_changed = pc98_speed_changed,
    .force_redraw  = pc98_force_redraw,
    .config        = pc98_video_config
};

static const device_config_t pc9821ap2_video_config[] = {
    { .name = "onboard_s3", .description = "G8PHH S3 daughterboard (86C928, 1 MB, Ap2/U8W and Ap2/C9W)",
      .type = CONFIG_BINARY, .default_int = 0 },
    { .name = "", .type = CONFIG_END }
};

const device_t pc9821ap2_video_device = {
    .name          = "NEC PC-9821 dual GDC + GRCG/EGC/PEGC",
    .internal_name = "pc9821ap2_video",
    .flags         = DEVICE_ONBOARD,
    .local         = PC98_MODEL_AP2,
    .init          = pc98_init,
    .close         = pc98_close,
    .reset         = pc98_reset,
    .available     = pc9821ap2_available,
    .speed_changed = pc98_speed_changed,
    .force_redraw  = pc98_force_redraw,
    .config        = pc9821ap2_video_config
};

static const device_config_t pc9801bx4_video_config[] = {
    { .name        = "linear_line_doubling",
      .description = "Linear interpolation (200-line graphics)",
      .type        = CONFIG_BINARY,
      .default_int = 0 },
    { .name        = "onboard_gd5430",
      .description = "Onboard Cirrus Logic GD5430 window accelerator",
      .type        = CONFIG_BINARY,
      .default_int = 1 },
    { .name = "", .type = CONFIG_END }
};

const device_t pc9801bx4_video_device = {
    .name          = "NEC PC-9801BX4 legacy graphics (experimental)",
    .internal_name = "pc9801bx4_video",
    .flags         = DEVICE_ONBOARD,
    .local         = PC98_MODEL_BX4,
    .init          = pc98_init,
    .close         = pc98_close,
    .reset         = pc98_reset,
    .available     = pc98_bx4_available,
    .speed_changed = pc98_speed_changed,
    .force_redraw  = pc98_force_redraw,
    .config        = pc9801bx4_video_config
};

/* The PC-9821Xe10 runs the BX4 firmware on a board without a PCI bus or the
 * onboard GD5430 (MiSTer PC-9821 core, docs/user/hardware.md); a C-bus
 * window accelerator can still be fitted. */
static const device_config_t pc9821xe10_video_config[] = {
    { .name        = "linear_line_doubling",
      .description = "Linear interpolation (200-line graphics)",
      .type        = CONFIG_BINARY,
      .default_int = 0 },
    { .name = "", .type = CONFIG_END }
};

const device_t pc9821xe10_video_device = {
    .name          = "NEC PC-9821Xe10 graphics (experimental)",
    .internal_name = "pc9821xe10_video",
    .flags         = DEVICE_ONBOARD,
    .local         = PC98_MODEL_BX4,
    .init          = pc98_init,
    .close         = pc98_close,
    .reset         = pc98_reset,
    .available     = pc98_bx4_available,
    .speed_changed = pc98_speed_changed,
    .force_redraw  = pc98_force_redraw,
    .config        = pc9821xe10_video_config
};

/* The DA is VX-class video: dual GDC, GRCG and EGC, 640x400.  What differs
 * is the firmware: 256 KiB in two EPROMs and a software-DIP setup menu. */
const device_t pc9801da_video_device = {
    .name          = "NEC PC-9801DA dual GDC + GRCG/EGC (experimental)",
    .internal_name = "pc9801da_video",
    .flags         = DEVICE_ONBOARD,
    .local         = PC98_MODEL_DA,
    .init          = pc98_init,
    .close         = pc98_close,
    .reset         = pc98_reset,
    .available     = pc98_da_available,
    .speed_changed = pc98_speed_changed,
    .force_redraw  = pc98_force_redraw
};
