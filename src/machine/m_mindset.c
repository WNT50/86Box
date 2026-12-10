/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Mindset Personal Computer emulation.
 *
 *          The Mindset (1984) is an MS-DOS-compatible machine built around
 *          an 80186: a 32 KB BIOS made of two 16 KB EPROMs on a 16-bit bus,
 *          256 KB of RAM and 32 KB of display RAM driven by a graphics
 *          coprocessor.  Two 8042s (system and sound controllers) and an
 *          8749 keyboard scanner share the board with the CPU, and the CPU
 *          reaches them through mailbox ports rather than chip registers.
 *
 * Authors: WNT50
 *
 *          Copyright 2026 WNT50.
 */
#include <stdio.h>
#include <stdint.h>
#define HAVE_STDARG_H
#include <86box/86box.h>
#include <86box/device.h>
#include <86box/mem.h>
#include <86box/machine.h>
#include <86box/rom.h>
#include <86box/plat_unused.h>

/* Two 16 KB EPROMs on the 16-bit bus: U60 drives the even (low) byte lane
   and U59 the odd (high) lane, and the CPU sees them interleaved at F8000h. */
#define MIND_BIOS_EVEN    "roms/machines/mindset/mindset_u60_1.7_lo.bin"
#define MIND_BIOS_ODD     "roms/machines/mindset/mindset_u59_1.7_hi.bin"
#define MIND_BIOS_ADDR    0x000f8000
#define MIND_BIOS_SIZE    0x8000

const device_t mindset_device = {
    .name          = "Mindset Personal Computer",
    .internal_name = "mindset",
    .flags         = 0,
    .local         = 0,
    .init          = NULL,
    .close         = NULL,
    .reset         = NULL,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = NULL
};

int
machine_mindset_init(UNUSED(const machine_t *model))
{
    /* The board has no PC system devices to bring up here: the 80186's own
       ICU and DMA, the system MCU mailbox, the GCP video and the 8272A
       floppy controller are all registered by the machine itself, and they
       get added to this function as they are implemented. */
    int ret = bios_load_interleaved(MIND_BIOS_EVEN, MIND_BIOS_ODD,
                                    MIND_BIOS_ADDR, MIND_BIOS_SIZE, 0);

    pclog("[MIND] init: %d KB RAM, BIOS 32 KB at %05X\n", mem_size, MIND_BIOS_ADDR);

    return ret;
}
