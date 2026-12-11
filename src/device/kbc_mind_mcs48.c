/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Mindset keyboard controller emulation.
 *
 *          The keyboard's U5 is an 8749 that scans an 11 by 9 key matrix,
 *          queues the scan codes it produces into its own RAM and shifts
 *          them out over P2.6 to the system controller's T0 pin, LSB first,
 *          with an even parity bit as the stop bit.  The firmware image runs
 *          on the generic MCS-48 core; the board side supplies the matrix,
 *          the ninth column on T1 and the clock ratio between the two
 *          controllers.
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
#include <86box/mem.h>
#include <86box/plat_unused.h>
#include <86box/rom.h>
#include <86box/upi42.h>

#define KBC_MINDSET_ROM      "roms/machines/mindset/mindset_kbd_v3.0.bin"
#define KBC_MINDSET_ROM_SIZE 2048

/* The 8749 runs at 6 MHz, or 400000 machine cycles per second; the system
   controller's 7.159091 MHz work out to 477272.7. */
#define KBC_MINDSET_U5_HZ  400000
#define KBC_MINDSET_U17_HZ 477273

/* P1.0-P1.7 and P2.0-P2.2 pull one matrix row low at a time.  The first
   eight columns of that row come back over the bus port and the ninth over
   T1.  All bits are active low, as the firmware inverts what it reads. */
#define KBC_MINDSET_ROWS 11

typedef struct {
    upi42_t *mcu;
    uint8_t *rom;
    uint8_t  p1; /* port output latches, mirrored from the firmware */
    uint8_t  p2;
    uint16_t matrix[KBC_MINDSET_ROWS];
    uint64_t acc;  /* fractional U5 cycles owed by the clock ratio */
    int64_t  owed; /* whole U5 cycles not executed yet */
} kbc_mindset_t;

static kbc_mindset_t *kbc_mindset;

/* The released state of a row: no column and no T1 switch pulled low. */
#define KBC_MINDSET_ROW_IDLE 0x1ff

static uint16_t
kbc_mindset_scan(kbc_mindset_t *dev)
{
    uint16_t src = ((uint16_t) dev->p2 << 8) | dev->p1;
    uint16_t res = KBC_MINDSET_ROW_IDLE;

    for (int row = 0; row < KBC_MINDSET_ROWS; row++) {
        if (!(src & (1 << row)))
            res &= dev->matrix[row];
    }

    /* P2.7 selects the mouse: its quadrature counter is idle here, so the
       low nibble reads back as no movement and the buttons stay released. */
    if (!(src & 0x8000))
        res &= 0x1f0;

    return res;
}

/* The firmware reads the columns through the bus port, so its input has to
   follow the row the current output latch selects.  The latch is 0xff after
   reset, which reads every column released. */
static void
kbc_mindset_update_bus(kbc_mindset_t *dev)
{
    upi42_port_write(dev->mcu, 0, (uint8_t) kbc_mindset_scan(dev));
}

static int
kbc_mindset_t1_in(void *priv)
{
    kbc_mindset_t *dev = (kbc_mindset_t *) priv;

    return (kbc_mindset_scan(dev) & 0x100) != 0;
}

static void
kbc_mindset_port_out(void *priv, int port, uint8_t val)
{
    kbc_mindset_t *dev = (kbc_mindset_t *) priv;

    switch (port) {
        case 1:
            dev->p1 = val;
            break;

        case 2:
            dev->p2 = val;
            break;

        default:
            return;
    }

    kbc_mindset_update_bus(dev);
}

static const upi42_hooks kbc_mindset_hooks = {
    .t0_in    = NULL,
    .t1_in    = kbc_mindset_t1_in,
    .p1_in    = NULL,
    .p2_in    = NULL,
    .port_out = kbc_mindset_port_out,
    .irq_out  = NULL
};

/* P2.6 is the serial line to the system controller's T0 input. */
int
kbc_mindset_i8749_t0(void)
{
    if (kbc_mindset == NULL)
        return 0;

    return !!(kbc_mindset->p2 & 0x40);
}

/* Press or release a key on the matrix.  Rows and column bits follow the
   board's wiring: rows 0-7 sit on P1.0-P1.7, rows 8-10 on P2.0-P2.2, and the
   column bit is the BUS bit (or 0x100 for the T1 column).  Matrix bits idle
   high; a pressed key pulls its column low while its row is selected. */
int
kbc_mind_mcs48_key(int row, uint16_t bit, int pressed)
{
    kbc_mindset_t *dev = kbc_mindset;

    if ((dev == NULL) || (row < 0) || (row >= KBC_MINDSET_ROWS) || !(bit & KBC_MINDSET_ROW_IDLE))
        return 0;

    if (pressed)
        dev->matrix[row] &= (uint16_t) ~bit;
    else
        dev->matrix[row] |= bit;

    kbc_mindset_update_bus(dev);

    return 1;
}

/* Advance the scanner by the time the system controller has just spent: its
   T0 input is sampled on every instruction, so the two cores have to share
   one emulated timeline.  The scanner runs only once the whole cycles it is
   owed add up to an instruction, and the cycles an instruction overshoots by
   stay owed, so the wire keeps the same rhythm as on the board instead of
   running one instruction per controller step. */
void
kbc_mindset_i8749_advance(uint32_t cycles)
{
    kbc_mindset_t *dev = kbc_mindset;
    uint32_t       count;

    if (dev == NULL)
        return;

    dev->acc += (uint64_t) cycles * KBC_MINDSET_U5_HZ;

    count = (uint32_t) (dev->acc / KBC_MINDSET_U17_HZ);
    dev->acc %= KBC_MINDSET_U17_HZ;

    dev->owed += count;

    while (dev->owed > 0) {
        int cost = upi42_step(dev->mcu);

        /* A suspended core consumes no time. */
        if (cost <= 0) {
            dev->owed = 0;
            break;
        }

        dev->owed -= cost;
    }
}

static void *
kbc_mindset_init(UNUSED(const device_t *info))
{
    kbc_mindset_t *dev;
    FILE          *fp;

    dev = (kbc_mindset_t *) calloc(1, sizeof(kbc_mindset_t));
    if (dev == NULL)
        return NULL;

    dev->rom = (uint8_t *) malloc(KBC_MINDSET_ROM_SIZE);
    if (dev->rom == NULL) {
        free(dev);
        return NULL;
    }

    fp = rom_fopen(KBC_MINDSET_ROM, "rb");
    if (fp == NULL) {
        free(dev->rom);
        free(dev);
        return NULL;
    }

    if (fread(dev->rom, 1, KBC_MINDSET_ROM_SIZE, fp) != KBC_MINDSET_ROM_SIZE) {
        fclose(fp);
        free(dev->rom);
        free(dev);
        return NULL;
    }

    fclose(fp);

    dev->mcu = upi42_create(UPI42_8049, dev->rom);
    if (dev->mcu == NULL) {
        free(dev->rom);
        free(dev);
        return NULL;
    }

    upi42_attach(dev->mcu, &kbc_mindset_hooks, dev);
    upi42_reset(dev->mcu);

    dev->p1 = 0xff;
    dev->p2 = 0xff;

    for (int row = 0; row < KBC_MINDSET_ROWS; row++)
        dev->matrix[row] = KBC_MINDSET_ROW_IDLE;

    kbc_mindset_update_bus(dev);

    kbc_mindset = dev;

    return dev;
}

static void
kbc_mindset_close(void *priv)
{
    kbc_mindset_t *dev = (kbc_mindset_t *) priv;

    if (dev == NULL)
        return;

    if (kbc_mindset == dev)
        kbc_mindset = NULL;

    upi42_close(dev->mcu);
    free(dev->rom);
    free(dev);
}

const device_t kbc_mindset_i8749_device = {
    .name          = "Mindset keyboard controller (8749)",
    .internal_name = "mindset_kbd_i8749",
    .flags         = 0,
    .local         = 0,
    .init          = kbc_mindset_init,
    .close         = kbc_mindset_close,
    .reset         = NULL,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = NULL
};
