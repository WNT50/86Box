/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          NEC PC-9821 A-Mate L1 cache-test window (ports 043Dh, 043Fh).
 *
 *          NEC did not publish these Mate chipset cache-control registers in
 *          the PC-9800 Series Hardware Technical Databook.  Register semantics
 *          follow the NEC PC-9821Ap2 ITF / BIOS firmware and Intel i486 L1
 *          behavior (16-byte cache lines):
 *
 *            - 043Dh (W): IPL/System ROM bank select (00h/10h = ITF bank at
 *              F8000h, 02h/12h = System BIOS bank at E8000h..FFFFFh, owned by
 *              vid_pc98.c).  Switching to System BIOS disarms monitoring.
 *            - 043Dh (R): Bit 2 latches 1 on an external DRAM read (L1 miss)
 *              and clears on read.  ITF reads 8 KB at 00008000h..00009FFFh in
 *              4-byte steps after enabling CR0 cache, expecting bit 2 = 1 on
 *              each 16-byte line fill and 0 on subsequent dwords of the line
 *              (Ap2 ITF 12DAh..12F7h).
 *            - 043Fh (W): A0h..AFh flushes/invalidates cache lines around
 *              CR0.CD/NW updates (Ap2 ITF 5F07h/5F1Dh, BIOS 15F83h).
 *
 *          Ports 063Dh/063Fh (optional 2nd cache board) are left unclaimed so
 *          reads return FFh (no L2 cache board installed).
 *
 *          The PC-9801H98S ITF reports the same miss latch on bit 0 of the
 *          undocumented port 9891h and tests the 8 KiB at 1000:0000h, where it
 *          has relocated itself (H98S ITF F800:BCF7 block, run at C000:3CF7).
 *          It fills the area with a 00h-FFh pattern while CR0.CD/NW keep the
 *          cache out of the way, then reads it back and expects the miss latch
 *          on the first byte of every 16-byte line and clear on the rest.
 *          The fill is a CPU write, so it must also invalidate the line that
 *          was cached before the test: with the cache disabled a real L1 does
 *          not hold the new data, and without that invalidation every line
 *          stays "cached" from the earlier pass and the ITF reports CACHE
 *          ERROR.  043Dh and 043Fh belong to vid_pc98.c on that machine.
 *
 *          The PC-9801BX4 ITF runs the same test on another area: it reads
 *          5800:0000 upward for 8, 16 or 32 KiB (BX4 ITF F800:16CB..1764),
 *          expecting the miss bit on the first dword of each line and never
 *          on the second pass; without it the ITF reports CACHE ERROR.
 */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include <86box/86box.h>
#include <86box/device.h>
#include <86box/io.h>
#include <86box/mem.h>
#include <86box/chipset.h>
#include <86box/plat_unused.h>

#define PC9821_CACHE_MAX_LINES (0x8000u / 16u)

typedef struct pc9821_cache_t {
    uint32_t      base;
    uint32_t      size;
    uint8_t       lines[PC9821_CACHE_MAX_LINES / 8];
    uint8_t       miss;
    uint8_t       h98s; /* local 2: status on 9891h */
    mem_mapping_t mon_map;
} pc9821_cache_t;

static void
pc9821_cache_set_mon(pc9821_cache_t *dev, int enable)
{
    if (!!enable == !!dev->mon_map.enable)
        return;

    if (enable)
        mem_mapping_enable(&dev->mon_map);
    else
        mem_mapping_disable(&dev->mon_map);

    flushmmucache();
}

static uint8_t
pc9821_cache_read_b(uint32_t addr, void *priv)
{
    pc9821_cache_t *dev  = (pc9821_cache_t *) priv;
    const uint32_t  line = (addr - dev->base) >> 4;
    const uint8_t   bit  = (uint8_t) (1u << (line & 7u));

    if (!(dev->lines[line >> 3] & bit)) {
        dev->lines[line >> 3] |= bit;
        dev->miss              = 1;
    }

    /* MEM_MAPPING_CPU_ONLY leaves read_mapping_bus on ram_low_mapping, and
     * mem_readb_phys() skips addreadlookup() so readlookup2[] stays clear. */
    return mem_readb_phys(addr);
}

/* A CPU write with the cache off goes straight to DRAM and invalidates any
 * line that was cached for that address, which is what makes the ITF's
 * pattern fill leave the following read cold. */
static void
pc9821_cache_write_b(uint32_t addr, uint8_t val, void *priv)
{
    pc9821_cache_t *dev  = (pc9821_cache_t *) priv;
    const uint32_t  line = (addr - dev->base) >> 4;

    dev->lines[line >> 3] &= (uint8_t) ~(1u << (line & 7u));
    mem_writeb_phys(addr, val);
}

static void
pc9821_cache_write_w(uint32_t addr, uint16_t val, void *priv)
{
    pc9821_cache_t *dev  = (pc9821_cache_t *) priv;
    const uint32_t  line = (addr - dev->base) >> 4;

    dev->lines[line >> 3] &= (uint8_t) ~(1u << (line & 7u));
    mem_writew_phys(addr, val);
}

static void
pc9821_cache_write_l(uint32_t addr, uint32_t val, void *priv)
{
    pc9821_cache_t *dev  = (pc9821_cache_t *) priv;
    const uint32_t  line = (addr - dev->base) >> 4;

    dev->lines[line >> 3] &= (uint8_t) ~(1u << (line & 7u));
    mem_writel_phys(addr, val);
}

static uint8_t
pc9821_cache_status_in(UNUSED(uint16_t port), void *priv)
{
    pc9821_cache_t *dev = (pc9821_cache_t *) priv;
    const uint8_t   ret = dev->miss ? (dev->h98s ? 0x01u : 0x04u) : 0x00u;

    dev->miss = 0;
    pc9821_cache_set_mon(dev, 1);
    return ret;
}

static void
pc9821_cache_bank_watch_out(UNUSED(uint16_t port), uint8_t val, void *priv)
{
    /* 043Dh <- 02h/12h leaves the ITF bank for the system BIOS (vid_pc98.c). */
    if ((val & 0xefu) == 0x02u)
        pc9821_cache_set_mon((pc9821_cache_t *) priv, 0);
}

static void
pc9821_cache_ctrl_out(UNUSED(uint16_t port), uint8_t val, void *priv)
{
    pc9821_cache_t *dev = (pc9821_cache_t *) priv;

    if ((val & 0xf0u) == 0xa0u) {
        memset(dev->lines, 0, sizeof(dev->lines));
        dev->miss = 0;
    }
}

static void
pc9821_cache_reset(void *priv)
{
    pc9821_cache_t *dev = (pc9821_cache_t *) priv;

    pc9821_cache_set_mon(dev, 0);
    memset(dev->lines, 0, sizeof(dev->lines));
    dev->miss = 0;
}

static void
pc9821_cache_close(void *priv)
{
    free(priv);
}

static void *
pc9821_cache_init(const device_t *info)
{
    pc9821_cache_t *dev = (pc9821_cache_t *) calloc(1, sizeof(*dev));
    if (!dev)
        return NULL;

    /* local 0: Ap2 ITF, 8 KiB at 8000h.  local 1: BX4 ITF, up to 32 KiB at
     * 58000h.  local 2: H98S ITF, 8 KiB at 10000h. */
    dev->h98s = (uint8_t) (info->local == 2);
    if (dev->h98s) {
        dev->base = 0x00010000u;
        dev->size = 0x00008000u;
    } else if (info->local) {
        dev->base = 0x00058000u;
        dev->size = 0x00008000u;
    } else {
        dev->base = 0x00008000u;
        dev->size = 0x00002000u;
    }
    mem_mapping_add(&dev->mon_map, dev->base, dev->size,
                    pc9821_cache_read_b, NULL, NULL,
                    pc9821_cache_write_b, pc9821_cache_write_w, pc9821_cache_write_l,
                    NULL, MEM_MAPPING_INTERNAL | MEM_MAPPING_CPU_ONLY, dev);
    mem_mapping_disable(&dev->mon_map);

    if (dev->h98s) {
        io_sethandler(0x9891, 1, pc9821_cache_status_in, NULL, NULL, NULL, NULL, NULL, dev);
        return dev;
    }

    io_sethandler(0x043d, 1, pc9821_cache_status_in, NULL, NULL,
                  pc9821_cache_bank_watch_out, NULL, NULL, dev);
    io_sethandler(0x043f, 1, NULL, NULL, NULL, pc9821_cache_ctrl_out, NULL, NULL, dev);

    return dev;
}

const device_t pc9821_cache_device = {
    .name          = "NEC PC-9821 A-Mate Cache Controller",
    .internal_name = "pc9821_cache",
    .flags         = 0,
    .local         = 0,
    .init          = pc9821_cache_init,
    .close         = pc9821_cache_close,
    .reset         = pc9821_cache_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = NULL
};

const device_t pc9801bx4_cache_device = {
    .name          = "NEC PC-9801BX4 Cache Controller",
    .internal_name = "pc9801bx4_cache",
    .flags         = 0,
    .local         = 1,
    .init          = pc9821_cache_init,
    .close         = pc9821_cache_close,
    .reset         = pc9821_cache_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = NULL
};

const device_t pc9801h98s_cache_device = {
    .name          = "NEC PC-9801H98S Cache Controller",
    .internal_name = "pc9801h98s_cache",
    .flags         = 0,
    .local         = 2,
    .init          = pc9821_cache_init,
    .close         = pc9821_cache_close,
    .reset         = pc9821_cache_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = NULL
};
