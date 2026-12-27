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

#include "vid_sgi_cobalt_internal.h"
#include <86box/sgivw/vid_sgi_arsenic.h>

#ifdef ENABLE_COBALT_GFX_LOG
int co_gfx_do_log = ENABLE_COBALT_GFX_LOG;

void
cobalt_gfx_log(const char *fmt, ...)
{
    va_list ap;

    if (co_gfx_do_log) {
        va_start(ap, fmt);
        pclog_ex(fmt, ap);
        va_end(ap);
    }
}
#endif

/* ---- MMIO registers and TLB ---- */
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
        if (dev->gfx.trace)
            cobalt_gfx_trace(dev, 'w', off, val, cpu_state.pc);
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
            if (dev->gfx.trace)
                cobalt_gfx_trace(dev, 'w', off, val, cpu_state.pc);
            dev->gfx.ctrl[CO_GFX_REG_PKT] = val;
            if (val & CO_GFX_PKT_FLAG_GO)
                cobalt_gfx_start(dev, val >> 12);
            break;

        case CO_GFX_REG_DOORBELL * 4:
            if (dev->gfx.trace)
                cobalt_gfx_trace(dev, 'w', off, val, cpu_state.pc);
            dev->gfx.ctrl[CO_GFX_REG_DOORBELL] = val;
            if (val & CO_GFX_DOORBELL_KICK)
                cobalt_gfx_start(dev, dev->gfx.ctrl[CO_GFX_REG_PKT] >> 12);
            break;

        case CO_GFX_REG_EVENT * 4:
            /* The engine interrupt handler and the context switch clear the
               event register by writing zero or all ones. */
            cobalt_gfx_trace(dev, 'A', dev->gfx.pkt_page, val, 0);
            dev->gfx.ctrl[CO_GFX_REG_EVENT] = 0;
            ioapic_intin_irq(VW_CO_APIC_RE, 1, 0);
            cobalt_gfx_fifo_run(dev);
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

    if (dev->gfx.trace && (off == CO_GFX_CTRL_BASE + CO_GFX_REG_PKT * 4 ||
                           (off >= CO_GFX_SHADOW_BASE && off < CO_GFX_SHADOW_BASE + 12)))
        cobalt_gfx_trace(dev, 'r', off, val, cpu_state.pc);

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

/* ---- Packet pool aperture ---- */
/* Packet pool window at 0x80000000..0x80FFFFFF: 16 one-megabyte pages mapped
   through TLB1 slots 0..15.  Each TLB entry holds the 4 KB frame number of the
   backing page in its low 24 bits, so a slot's RAM base is entry << 12. */
#define CO_GFX_PKT_WIN_BASE     0x80000000u
#define CO_GFX_PKT_WIN_SIZE     0x01000000u

/* ---- Framebuffer / Drop aperture ---- */
/* Linear frame buffer window at 0x82000000..0x82FFFFFF: fixed 1:1 window onto
   RAM starting at 0x02000000, as seen through setupdd's page tables. */
#define CO_GFX_FB_WIN_BASE      0x82000000u
#define CO_GFX_FB_WIN_SIZE      0x01000000u
#define CO_GFX_FB_WIN_RAM_BASE  0x02000000u

uint32_t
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

        if (tiles > 0u) {
            if (fb_bpp == 1u && rhs == 0u) {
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

            /* Standard byte-addressed GRM tiled surface (e.g. NT4 GUI): window rows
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

    /* Linear scanout and unconfigured surfaces keep the direct framebuffer mapping. */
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

/* ---- Interrupt status and vertical retrace ---- */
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

/* ---- Mapping registration and timer initialization ---- */
void
cobalt_gfx_init(co_t *dev)
{
    /* Modelled service time per descriptor, not a measured clock.
       Zero selects the batch scheduler for timing comparisons. */
    dev->gfx.packet_us = 20;
    const char *delay = getenv("COBALT_GRM_PACKET_US");
    if (delay && *delay) {
        char *end;
        unsigned long us = strtoul(delay, &end, 10);
        if (!*end && us <= 1000)
            dev->gfx.packet_us = (uint32_t) us;
    }

    const char *path = getenv("COBALT_GRM_TRACE");
    if (path && *path)
        dev->gfx.trace = fopen(path, "wbx");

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
