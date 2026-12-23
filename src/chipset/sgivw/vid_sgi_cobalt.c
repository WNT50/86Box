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

static void
cobalt_gfx_complete(void *priv)
{
    co_t *dev = priv;
    uint32_t slot = dev->gfx.pkt_page;
    uint32_t last_user = 0;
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

    if (!count)
        return;

    /* When user work ran, point 0x185C8 at the last user descriptor so the DPC
       records its sequence word (+0xC) and resets the idle counter; otherwise
       leave 0x185C8 at zero so the DPC counts an idle completion. */
    dev->gfx.shadow[0] = 0;
    dev->gfx.shadow[2] = last_user ? (last_user << 12) : 0;
    dev->gfx.ctrl[CO_GFX_REG_EVENT] |= 0x20000000;

    ioapic_intin_irq(VW_CO_APIC_RE, 1, 1);
}

static void
cobalt_gfx_start(co_t *dev, uint32_t page)
{
    if (dev->gfx.busy) {
        cobalt_gfx_log("CO: GFX start ignored, page=%05X still busy\n", dev->gfx.pkt_page);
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

static uint32_t
cobalt_gfx_fb_win_ram(uint32_t addr)
{
    return CO_GFX_FB_WIN_RAM_BASE + (addr - CO_GFX_FB_WIN_BASE);
}

static uint8_t
cobalt_gfx_fb_win_read8(uint32_t addr, void *priv)
{
    uint32_t ram = cobalt_gfx_fb_win_ram(addr);

    if ((uint64_t) ram >= (uint64_t) mem_ram_size())
        return 0xFF;
    return mem_readb_phys(ram);
}

static uint16_t
cobalt_gfx_fb_win_read16(uint32_t addr, void *priv)
{
    uint32_t ram = cobalt_gfx_fb_win_ram(addr);

    if ((uint64_t) ram + 2 > (uint64_t) mem_ram_size())
        return 0xFFFF;
    return mem_readw_phys(ram);
}

static uint32_t
cobalt_gfx_fb_win_read32(uint32_t addr, void *priv)
{
    uint32_t ram = cobalt_gfx_fb_win_ram(addr);

    if ((uint64_t) ram + 4 > (uint64_t) mem_ram_size())
        return 0xFFFFFFFFu;
    return mem_readl_phys(ram);
}

static void
cobalt_gfx_fb_win_write8(uint32_t addr, uint8_t val, void *priv)
{
    uint32_t ram = cobalt_gfx_fb_win_ram(addr);

    if ((uint64_t) ram >= (uint64_t) mem_ram_size())
        return;
    mem_writeb_phys(ram, val);
}

static void
cobalt_gfx_fb_win_write16(uint32_t addr, uint16_t val, void *priv)
{
    uint32_t ram = cobalt_gfx_fb_win_ram(addr);

    if ((uint64_t) ram + 2 > (uint64_t) mem_ram_size())
        return;
    mem_writew_phys(ram, val);
}

static void
cobalt_gfx_fb_win_write32(uint32_t addr, uint32_t val, void *priv)
{
    uint32_t ram = cobalt_gfx_fb_win_ram(addr);

    if ((uint64_t) ram + 4 > (uint64_t) mem_ram_size())
        return;
    mem_writel_phys(ram, val);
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

    timer_add(&dev->gfx.complete_timer, cobalt_gfx_complete, dev, 0);
    timer_add(&dev->gfx.vblank_timer, co_vblank, dev, 1);
    timer_add(&dev->gfx.vblank_low_timer, co_vblank_drop, dev, 1);
    timer_set_delay_u64(&dev->gfx.vblank_timer, TIMER_USEC * 16666);
}
