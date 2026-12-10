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
#include <stdlib.h>
#include <string.h>
#define HAVE_STDARG_H
#include <86box/86box.h>
#include <86box/device.h>
#include <86box/i8018x.h>
#include <86box/io.h>
#include <86box/keyboard.h>
#include <86box/mem.h>
#include <86box/machine.h>
#include <86box/rom.h>
#include <86box/timer.h>
#include <86box/plat_unused.h>

/* Two 16 KB EPROMs on the 16-bit bus: U60 drives the even (low) byte lane
   and U59 the odd (high) lane, and the CPU sees them interleaved at F8000h. */
#define MIND_BIOS_EVEN    "roms/machines/mindset/mindset_u60_1.7_lo.bin"
#define MIND_BIOS_ODD     "roms/machines/mindset/mindset_u59_1.7_hi.bin"
#define MIND_BIOS_ADDR    0x000f8000
#define MIND_BIOS_SIZE    0x8000

/* Channel 1 of the 80186's own DMA unit moves the floppy's sector bytes from
   the controller's data port into memory. */
#define MIND_FDC_DMA_CH   1

/* The system controller keeps a 256-byte register file that the BIOS reaches
   through an index port and a data port; the sound controller is wired the
   same way.  The values below are what the firmware answers on the board. */
typedef struct {
    uint8_t idx;         /* register index latched from the index port */
    uint8_t regs[256];
} mind_mailbox_t;

static struct i8018x_pcb_t *mind_pcb;
static mind_mailbox_t       mind_sys;
static mind_mailbox_t       mind_snd;
static uint8_t              mind_sys_sts; /* status byte the controller reports */
static pc_timer_t           mind_rtc_timer;

/* The keyboard scanner hands one byte at a time to the system controller,
   which flags it in the status byte until the BIOS has picked it up out of
   register 8Ch.  Bytes that arrive while the previous one is still waiting
   go into a short queue. */
static uint8_t mind_kbd_key;
static int     mind_kbd_valid; /* a byte is waiting in register 8Ch */
static int     mind_kbd_ready; /* the BIOS sees this as status bit 5 */
static uint8_t mind_kbd_queue[16];
static int     mind_kbd_qhead;
static int     mind_kbd_qtail;
static int     mind_kbd_qcount;

static uint8_t
mind_bcd(uint8_t val)
{
    return (uint8_t) (((val / 10) << 4) | (val % 10));
}

static uint8_t
mind_unbcd(uint8_t val)
{
    return (uint8_t) (((val >> 4) * 10) + (val & 0x0f));
}

static void
mind_mcu_reset(void)
{
    memset(&mind_sys, 0x00, sizeof(mind_sys));
    memset(&mind_snd, 0x00, sizeof(mind_snd));

    mind_sys.regs[0x00] = 0xbf; /* POST control byte */
    mind_sys.regs[0x01] = 0x7b; /* configuration byte */
    mind_sys.regs[0x81] = 0x01;
    mind_sys.regs[0x82] = 0x07; /* machine state block */

    for (int i = 0x83; i <= 0x8b; i++)
        mind_sys.regs[i] = 0x01;

    /* Register 9Dh is the stored configuration: bit 5 says one exists, bit 6
       marks it as saved by the setup screen.  Without bit 5 the BIOS takes the
       "no configuration" path and never programs the text-mode control word. */
    mind_sys.regs[0x9d] = 0x34;
    mind_sys.regs[0x9e] = 0x01; /* monitor type */

    mind_sys_sts = 0x00;
}

/* The clock lives in the controller's register file; the BIOS reads seconds,
   minutes and hours as BCD. */
static void
mind_rtc_tick(void *priv)
{
    uint8_t *r = mind_sys.regs;
    int      sec = mind_unbcd(r[0x84]);
    int      min = mind_unbcd(r[0x83]);
    int      hr  = mind_unbcd(r[0x82]);

    if (++sec >= 60) {
        sec = 0;

        if (++min >= 60) {
            min = 0;

            if (++hr >= 24)
                hr = 0;
        }
    }

    r[0x82] = mind_bcd((uint8_t) hr);
    r[0x83] = mind_bcd((uint8_t) min);
    r[0x84] = mind_bcd((uint8_t) sec);

    timer_set_delay_u64(&mind_rtc_timer, (uint64_t) TIMER_USEC * 1000000u);
}

/* The keyboard's own 8749 is bypassed: the host keyboard's bytes are dropped
   straight into the controller's register 8Ch and flagged in the status byte.
   The system controller signals the CPU over INT3 (type 15, vector 0Fh, whose
   handler is the poll routine at F800:14D0), which acknowledges bit 5 with a
   40h write and then issues int 9. */
static void
mind_keyboard_deliver(uint8_t code)
{
    mind_kbd_key   = code;
    mind_kbd_valid = 1;
    mind_kbd_ready = 1;

    if (mind_pcb != NULL)
        i8018x_pcb_icu_int(mind_pcb, 3, 1);
}

static void
mind_keyboard_send(uint16_t val)
{
    /* E0-prefixed (0x1xx) keys have no Mindset scan code. */
    if ((val & 0xff00) != 0x0000)
        return;

    if (mind_kbd_valid) {
        if (mind_kbd_qcount < (int) sizeof(mind_kbd_queue)) {
            mind_kbd_queue[mind_kbd_qtail] = (uint8_t) (val & 0xff);
            mind_kbd_qtail = (mind_kbd_qtail + 1) % (int) sizeof(mind_kbd_queue);
            mind_kbd_qcount++;
        }

        return;
    }

    mind_keyboard_deliver((uint8_t) (val & 0xff));
}

/* The controller answers at once; holding the busy bits up makes the BIOS's
   timed waits fall through to their failure path and retry. */
static uint8_t
mind_sys_status_read(UNUSED(uint16_t port), UNUSED(void *priv))
{
    uint8_t ret = mind_sys_sts;

    /* Bit 5 tells the timer handler that a keyboard byte is waiting; it
       acknowledges with a 40h write and then issues int 9. */
    if (mind_kbd_ready)
        ret |= 0x20;

    return ret;
}

static void
mind_sys_index_write(UNUSED(uint16_t port), uint8_t val, UNUSED(void *priv))
{
    /* 40h is the keyboard acknowledge: it only releases the status bit and the
       interrupt input, the byte stays in 8Ch until the handler reads it. */
    if (val == 0x40 && mind_kbd_ready) {
        mind_kbd_ready = 0;

        if (mind_pcb != NULL)
            i8018x_pcb_icu_int(mind_pcb, 3, 0);
    }

    mind_sys.idx = val;
}

static uint8_t
mind_sys_data_read(UNUSED(uint16_t port), UNUSED(void *priv))
{
    uint8_t ret;

    if ((mind_sys.idx == 0x8c) && mind_kbd_valid) {
        ret = mind_kbd_key;

        mind_kbd_valid = 0;
        mind_kbd_ready = 0;

        if (mind_pcb != NULL)
            i8018x_pcb_icu_int(mind_pcb, 3, 0);

        /* Anything typed while this byte was waiting goes out now. */
        if (mind_kbd_qcount > 0) {
            uint8_t next = mind_kbd_queue[mind_kbd_qhead];

            mind_kbd_qhead = (mind_kbd_qhead + 1) % (int) sizeof(mind_kbd_queue);
            mind_kbd_qcount--;
            mind_keyboard_deliver(next);
        }

        return ret;
    }

    ret = mind_sys.regs[mind_sys.idx];

    /* The completion bit is a latch the BIOS expects to find set once per
       controller interrupt, so reading it clears it. */
    if (mind_sys.idx == 0x02)
        mind_sys.regs[0x02] &= (uint8_t) ~0x01;

    return ret;
}

static void
mind_sys_data_write(UNUSED(uint16_t port), uint8_t val, UNUSED(void *priv))
{
    /* The BIOS writes a value twice; keeping the last one is what the firmware
       does too.  Bit 6 of the configuration byte is an input the firmware
       feeds from the board, so writing it changes nothing. */
    if (mind_sys.idx == 0x01)
        mind_sys.regs[0x01] = (uint8_t) ((val & ~0x40) | 0x40);
    else
        mind_sys.regs[mind_sys.idx] = val;
}

static uint16_t
mind_sys_status_readw(uint16_t port, void *priv)
{
    return (uint16_t) (mind_sys_status_read(port, priv) |
                       (mind_sys_data_read(port + 1, priv) << 8));
}

static void
mind_sys_index_writew(uint16_t port, uint16_t val, void *priv)
{
    mind_sys_index_write(port, (uint8_t) (val & 0xff), priv);
    mind_sys_data_write(port + 1, (uint8_t) (val >> 8), priv);
}

/* The sound controller takes a two-byte command and never has to answer: the
   BIOS polls its status and never reads a data byte back. */
static uint8_t
mind_snd_status_read(UNUSED(uint16_t port), UNUSED(void *priv))
{
    return 0x00;
}

static uint8_t
mind_snd_data_read(UNUSED(uint16_t port), UNUSED(void *priv))
{
    return 0xff;
}

static void
mind_snd_index_write(UNUSED(uint16_t port), uint8_t val, UNUSED(void *priv))
{
    mind_snd.idx = val;
}

static void
mind_snd_data_write(UNUSED(uint16_t port), uint8_t val, UNUSED(void *priv))
{
    mind_snd.regs[mind_snd.idx] = val;
}

static uint16_t
mind_snd_status_readw(uint16_t port, void *priv)
{
    return (uint16_t) (mind_snd_status_read(port, priv) |
                       (mind_snd_data_read(port + 1, priv) << 8));
}

static void
mind_snd_index_writew(uint16_t port, uint16_t val, void *priv)
{
    mind_snd_index_write(port, (uint8_t) (val & 0xff), priv);
    mind_snd_data_write(port + 1, (uint8_t) (val >> 8), priv);
}

/* The board has 32 KB of display RAM of its own; the CPU reaches it through
   a window in its address space.  Until the GCP is modelled this is plain
   storage, which is what the BIOS needs to keep its screen state in (the
   keyboard handler reads the configuration-screen flag out of it). */
static uint8_t       mind_vram[0x8000];
static mem_mapping_t mind_vram_map;

static uint8_t
mind_vram_read(uint32_t addr, UNUSED(void *priv))
{
    return mind_vram[(addr - 0xb8000) & 0x7fff];
}

static uint16_t
mind_vram_readw(uint32_t addr, void *priv)
{
    uint32_t off = (addr - 0xb8000) & 0x7fff;

    return (uint16_t) (mind_vram_read(off + 0xb8000, priv) |
                       (mind_vram_read(((off + 1) & 0x7fff) + 0xb8000, priv) << 8));
}

static uint32_t
mind_vram_readl(uint32_t addr, void *priv)
{
    uint32_t off = (addr - 0xb8000) & 0x7fff;

    return (uint32_t) mind_vram_readw(off + 0xb8000, priv) |
           ((uint32_t) mind_vram_readw(((off + 2) & 0x7fff) + 0xb8000, priv) << 16);
}

static void
mind_vram_write(uint32_t addr, uint8_t val, UNUSED(void *priv))
{
    mind_vram[(addr - 0xb8000) & 0x7fff] = val;
}

static void
mind_vram_writew(uint32_t addr, uint16_t val, void *priv)
{
    uint32_t off = (addr - 0xb8000) & 0x7fff;

    mind_vram_write(off + 0xb8000, (uint8_t) (val & 0xff), priv);
    mind_vram_write(((off + 1) & 0x7fff) + 0xb8000, (uint8_t) (val >> 8), priv);
}

static void
mind_vram_writel(uint32_t addr, uint32_t val, void *priv)
{
    uint32_t off = (addr - 0xb8000) & 0x7fff;

    mind_vram_writew(off + 0xb8000, (uint16_t) (val & 0xffff), priv);
    mind_vram_writew(((off + 2) & 0x7fff) + 0xb8000, (uint16_t) (val >> 16), priv);
}

/* Temporary instrumentation (MIND_TRACE=1): a census observer for the
   real I/O space.  Everything from 8000h up is board I/O (the reset code
   opens with an OUT to FFFA0h), so the window spans 8000h-FFFFh.  The
   read side returns 0xFF, the identity element for io.c's AND-chained
   read path, so a real device layered on the same port keeps its value;
   the write side only logs.  Word accesses fall back to per-byte calls in
   io.c when no word handler claims the port, so byte handlers alone see
   both byte and word traffic.  Remove once the real devices answer. */
static uint8_t
mind_trace_read(uint16_t port, UNUSED(void *priv))
{
    uint8_t ret = 0xff;

    pclog("[MIND] IO r %04X = %02X\n", port, ret);

    return ret;
}

static void
mind_trace_write(uint16_t port, uint8_t val, UNUSED(void *priv))
{
    pclog("[MIND] IO w %04X = %02X\n", port, val);
}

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
machine_mindset_init(const machine_t *model)
{
    int ret = bios_load_interleaved(MIND_BIOS_EVEN, MIND_BIOS_ODD,
                                    MIND_BIOS_ADDR, MIND_BIOS_SIZE, 0);

    if (bios_only || !ret)
        return ret;

    /* Sets up the DMA core the 80186 unit registers itself with below; the
       board itself has no separate 8237 or 8259. */
    machine_common_init(model);

    /* The display RAM window; the GCP will take it over once it is modelled. */
    memset(mind_vram, 0x00, sizeof(mind_vram));
    mem_mapping_add(&mind_vram_map, 0xb8000, 0x8000,
                    mind_vram_read, mind_vram_readw, mind_vram_readl,
                    mind_vram_write, mind_vram_writew, mind_vram_writel,
                    NULL, MEM_MAPPING_EXTERNAL, NULL);

    /* 80186 on-chip peripherals: the ICU answers the board's interrupt lines
       and the DMA unit owns channel 1 for the floppy. */
    mind_pcb = device_add(&i8018x_pcb_device);
    if (mind_pcb != NULL)
        i8018x_pcb_set_dma_channels(mind_pcb, -1, MIND_FDC_DMA_CH);

    /* Both controllers talk through an index port and a data port; the BIOS
       polls the status byte before every transfer. */
    mind_mcu_reset();

    mind_kbd_key   = 0x00;
    mind_kbd_valid = 0;
    mind_kbd_ready = 0;
    mind_kbd_qhead = 0;
    mind_kbd_qtail = 0;
    mind_kbd_qcount = 0;

    /* The keyboard scanner is bypassed: the host's bytes go straight into the
       controller's register file, in the XT scan code set the BIOS decodes. */
    keyboard_set_table(scancode_xt);
    keyboard_send = mind_keyboard_send;

    io_sethandler(0x8280, 0x0001,
                  mind_sys_data_read, NULL, NULL,
                  mind_sys_data_write, NULL, NULL, NULL);
    io_sethandler(0x8282, 0x0001,
                  mind_sys_status_read, mind_sys_status_readw, NULL,
                  mind_sys_index_write, mind_sys_index_writew, NULL, NULL);
    io_sethandler(0x82a0, 0x0001,
                  mind_snd_data_read, NULL, NULL,
                  mind_snd_data_write, NULL, NULL, NULL);
    io_sethandler(0x82a2, 0x0001,
                  mind_snd_status_read, mind_snd_status_readw, NULL,
                  mind_snd_index_write, mind_snd_index_writew, NULL, NULL);

    timer_add(&mind_rtc_timer, mind_rtc_tick, NULL, 0);
    timer_set_delay_u64(&mind_rtc_timer, (uint64_t) TIMER_USEC * 1000000u);

    pclog("[MIND] init: %d KB RAM, BIOS 32 KB at %05X, 80186 PCB %s\n",
          mem_size, MIND_BIOS_ADDR, (mind_pcb != NULL) ? "up" : "missing");

    /* Temporary instrumentation, see mind_trace_read above. */
    if (getenv("MIND_TRACE") != NULL) {
        io_sethandler(0x8000, 0x8000,
                      mind_trace_read, NULL, NULL,
                      mind_trace_write, NULL, NULL, NULL);
        pclog("[MIND] trace: observing 8000-FFFF\n");
    }

    return ret;
}
