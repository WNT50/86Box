/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          WD1010 and WD2010 hard disk controller emulation. WD2010
 *          extends WD1010 controller with a 32-bit ECC engine and
 *          one more cylinder address bit.
 *
 * Authors: Karl-Ludwig Deisenhofer
 *          Curt Coder
 *          WNT50
 *
 *          Copyright 2015-2017 Karl-Ludwig Deisenhofer.
 *          Copyright 2010-2026 Curt Coder.
 *          Copyright 2026 WNT50.
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <stdarg.h>
#define HAVE_STDARG_H
#include <86box/86box.h>
#include <86box/device.h>
#include <86box/timer.h>
#include <86box/hdc.h>
#include <86box/hdd.h>
#include <86box/io.h>
#include <86box/ui.h>
#include <86box/mem.h>
#include <86box/rom.h>
#include <86box/dma.h>
#include <86box/pic.h>
#include <86box/hdd_audio.h>
#include <86box/hdc_st506_wd10.h>
#include <86box/plat_unused.h>

/* Sector geometry, shared by both layers. */
#define SECTOR_SIZE             512
#define WD15_MFM_SECTORS        17
#define WD15_RLL_SECTORS        26

/* ---- Layer 1: WD1010 / WD2010 task file ----------------------------- */

/* Task file commands. */
#define WD10_CMD_RESTORE        0x10
#define WD10_CMD_READ_SECTOR    0x20
#define WD10_CMD_WRITE_SECTOR   0x30
#define WD10_CMD_SECT_SCAN_ID   0x40
#define WD10_CMD_WRITE_FORMAT   0x50
#define WD10_CMD_SEEK           0x70
#define WD10_CMD_DIAGS          0x90

/* Error register bits. */
#define WD10_ERR_AC             0x04
#define WD10_ERR_ID             0x10
#define WD10_ERR_BB             0x80

/* Mechanism states. */
#define WD10_STATE_IDLE         0
#define WD10_STATE_READ_WAIT    1
#define WD10_STATE_WRITE_WAIT   2
#define WD10_STATE_FORMAT_SEEK  3
#define WD10_STATE_FORMAT_SEND  4
#define WD10_STATE_SEEK_WAIT    5

/* Time the watchdog allows for all four-byte ID fields of one sector
   during FORMAT TRACK. The initial seek overhead for the head to
   reach the track is now supplied by wd10_hdc_seek_delay(). */
#define WD10_FORMAT_SECTOR      (1000 * TIMER_USEC)

/* Delay used when the selected drive isn't present. hdd_seek_get_time()
   cannot be asked about a missing drive, so the caller still gets a
   nonzero timer value for the seek to "complete". */
#define WD10_SEEK_ABSENT_TIME   (20 * TIMER_USEC * 1000)

/* ---- Layer 2: WD1015 / PAL boards ----------------------------------- */

/* Board types. */
#define WD15_TYPE_WDXT_GEN      1
#define WD15_TYPE_WD1002A_WX1   21
#define WD15_TYPE_WD1002A_WX1_NOBIOS 22
#define WD15_TYPE_WD1002A_27X   23
#define WD15_TYPE_WD1004A_WX1   24
#define WD15_TYPE_WD1004_27X    25
#define WD15_TYPE_WD1004A_27X   26

/* ROM images. */
#define WDXT_GEN_BIOS_FILE      "roms/hdd/st506/wdxt-gen/62-000128-000.bin"
#define WD1002A_WX1_BIOS_FILE   "roms/hdd/st506/wd1002a_wx1-62-000094-032.bin"
#define WD1004A_WX1_BIOS_FILE   "roms/hdd/st506/western_digital_WD1004A-27X.bin"
/* SuperBIOS was for both the WX1 and 27X, users jumpers readout to determine
   if to use 26 sectors per track, 26 -> 17 sectors per track translation, or
   17 sectors per track. */
#define WD1002A_27X_BIOS_FILE   "roms/hdd/st506/wd1002a_27x-62-000094-032.bin"
#define WD1004_27X_BIOS_FILE    "roms/hdd/st506/western_digital_WD1004A-27X.bin"
#define WD1004A_27X_BIOS_FILE   "roms/hdd/st506/western_digital_WD1004A-27X.bin"

/* Command timer granularity. */
#define WD15_TIME               (250 * TIMER_USEC)
#define WD15_TIME_MS            (1000 * TIMER_USEC)

/* Status register. */
#define WD15_STAT_REQ           0x01 /* controller ready */
#define WD15_STAT_IO            0x02 /* input, data to host */
#define WD15_STAT_CD            0x04 /* command mode (else data) */
#define WD15_STAT_BSY           0x08 /* controller is busy */
#define WD15_STAT_DRQ           0x10 /* controller needs DMA */
#define WD15_STAT_IRQ           0x20 /* interrupt, we have info */

/* DMA/IRQ enable register. */
#define WD15_DMA_ENA            0x01 /* DMA operation enabled */
#define WD15_IRQ_ENA            0x02 /* IRQ operation enabled */

/* Error codes in sense report. */

/* No, um, errors.. */
#define WD15_ERR_NONE           0x00

/* Group 0: drive errors. */
#define WD15_ERR_WR_FAULT       0x03 /* write fault */
#define WD15_ERR_NOT_READY      0x04 /* drive not ready */
#define WD15_ERR_NOT_AVAILABLE  0x09 /* drive not available */

/* Group 1: controller errors. */
#define WD15_ERR_UNC_ERR        0x11 /* uncorrectable data */
#define WD15_ERR_SEEK_ERROR     0x15 /* seek error- cyl not found */
#define WD15_ERR_NO_RECOVERY    0x1f /* recovery mode not avail */

/* Group 2: command errors. */
#define WD15_ERR_BAD_COMMAND    0x20 /* invalid command */
#define WD15_ERR_ILLEGAL_ADDR   0x21 /* address beyond disk size */
#define WD15_ERR_BAD_PARAMETER  0x22 /* invalid command parameter */

/* Group 3: misc errors. */

/* Controller commands. */
#define WD15_CMD_TEST_DRIVE_READY 0x00
#define WD15_CMD_RECALIBRATE    0x01
/* reserved                      0x02 */
#define WD15_CMD_STATUS         0x03
#define WD15_CMD_FORMAT_DRIVE   0x04
#define WD15_CMD_VERIFY         0x05
#define WD15_CMD_FORMAT_TRACK   0x06
#define WD15_CMD_FORMAT_BAD_TRACK 0x07
#define WD15_CMD_READ           0x08
#define WD15_CMD_WRITE          0x0a
#define WD15_CMD_SEEK           0x0b
#define WD15_CMD_SPECIFY        0x0c
#define WD15_CMD_READ_ECC_BURST_LEN 0x0d
#define WD15_CMD_READ_BUFFER    0x0e
#define WD15_CMD_WRITE_BUFFER   0x0f
#define WD15_CMD_RAM_DIAGNOSTIC 0xe0
/* reserved                      0xe1 */
/* reserved                      0xe2 */
#define WD15_CMD_CTRLR_DIAGNOSTIC 0xe4

/* Host transfer state, owned by the port layer. A command handler only
   reads it to find out whether the host finished moving a data block. */
enum {
    WD15_BUS_IDLE,       /* no command in progress */
    WD15_BUS_COMMAND,    /* collecting the six-byte command block */
    WD15_BUS_POLL,       /* waiting on the chip or on a command timer */
    WD15_BUS_OUT,        /* host is reading a data block */
    WD15_BUS_IN,         /* host is writing a data block */
    WD15_BUS_COMPLETION  /* waiting for the host to read the completion byte */
};

/* Phase inside the current command, advanced by its own handler. */
enum {
    WD15_PHASE_START,      /* command accepted, first handler pass */
    WD15_PHASE_XFER,       /* moving sectors or waiting on the chip */
    WD15_PHASE_BLOCK_DONE, /* one data block finished (set by the port layer) */
    WD15_PHASE_DONE        /* finished, waiting for the timer to retire it */
};

/* ---- Types ---------------------------------------------------------- */

/* The WD2010 is the same task file with a 32-bit ECC engine (READ/WRITE
   with ECC is accepted) and one more cylinder address bit. */
typedef struct wd10_variant_t {
    uint8_t cyl_mask; /* mask applied to the high cylinder register */
    uint8_t ecc;      /* accept READ/WRITE with ECC (command bit 1) */
} wd10_variant_t;

/* The chip: task file registers, sector buffer and mechanism timers.
   The host interface around it lives in the board files. */
struct wd10_t {
    const wd10_variant_t *var;

    void  (*intrq)(void *priv, int level);
    void  *priv;
    int   irq_level;

    uint8_t  buf[SECTOR_SIZE];
    uint16_t buf_ptr;

    uint8_t  status;
    uint8_t  errors;
    uint8_t  sector;
    uint8_t  cyl_lo;
    uint8_t  cyl_hi;
    uint8_t  count;
    uint8_t  sdh;

    uint8_t  head;
    uint8_t  hs3; /* head bit 3, driven by the board, not by the chip */
    uint8_t  unit;

    uint8_t  present[MFM_NUM];
    uint8_t  hdd_num[MFM_NUM];
    uint32_t tracks[MFM_NUM];
    uint32_t spt[MFM_NUM];
    uint32_t hpc[MFM_NUM];

    uint32_t   xfers; /* sectors left in the current transfer */
    uint32_t   fmt_bytes;
    uint32_t   lba_prev;
    uint32_t   sectors;
    int        state;
    pc_timer_t timer;
};

/* The Tandy 2000HD option is a WD1010 with a one-sector buffer in front of it.
   The host moves a sector through the buffer at register 0 and drives the WD1010
   task file at registers 1-7; the board has no DOR and nothing raises INTRQ, so
   the host polls the status register. This wrapper supplies the IO mapping and
   the image lifecycle around the chip. */
typedef struct {
    wd10_t  *wd;
    uint8_t  present[MFM_NUM];
    uint8_t  hdd_num[MFM_NUM];
} wd10_hdc_t;

typedef struct wd15_drive_t {
    int8_t  present;
    uint8_t hdd_num;

    uint8_t interleave; /* default interleave */

    uint16_t cylinder; /* current cylinder */

    uint8_t  spt; /* physical parameters */
    uint8_t  hpc;
    uint16_t tracks;

    uint8_t  cfg_spt; /* configured parameters */
    uint8_t  cfg_hpc;
    uint16_t cfg_cyl;
} wd15_drive_t;

typedef struct wd15_t {
    uint8_t type; /* controller type */

    uint8_t spt; /* sectors-per-track for controller */

    uint16_t base; /* controller configuration */
    int8_t   irq;
    int8_t   dma;
    uint8_t  switches;
    uint8_t  nr_err;
    uint8_t  err_bv;
    uint32_t bios_addr;
    uint32_t bios_size;
    rom_t    bios_rom;

    int        state; /* host transfer state (WD15_BUS_*) */
    int        phase; /* phase of the current command (WD15_PHASE_*) */
    uint8_t    irq_dma;
    uint8_t    error;
    uint8_t    status;
    pc_timer_t timer;

    uint8_t command[6]; /* current command request */
    int     drive_sel;
    int     sector;
    int     head;
    int     cylinder;
    int     count;
    uint8_t compl; /* current request completion code */

    int buff_pos; /* pointers to the RAM buffer */
    int buff_cnt;

    wd10_t *wd;        /* WD1010/WD2010 chip, NULL when the board runs its own state machine */
    uint8_t xfer_chip; /* data register is served by the chip instead of buff[] */
    uint8_t hs3;       /* board-driven head bit 3 */

    wd15_drive_t drives[MFM_NUM];  /* the attached drives */
    uint8_t      buff[SECTOR_SIZE + 4]; /* sector buffer RAM (+ ECC bytes) */
} wd15_t;

/* Supported drives table for the boards without a BIOS-set geometry. */
typedef struct hd_type_t {
    uint16_t tracks;
    uint8_t  hpc;
    uint8_t  spt;
} hd_type_t;

/* ---- Static data ---------------------------------------------------- */

static const wd10_variant_t wd10_variant_1010 = { 0x03, 0 };
static const wd10_variant_t wd10_variant_2010 = { 0x07, 1 };

static hd_type_t hd_types_olivetti[16] = {
  // clang-format off
    { 697,  5, WD15_MFM_SECTORS},
    { 612,  4, WD15_MFM_SECTORS}, /* type 16 */
    { 612,  4, WD15_MFM_SECTORS}, /* type 16 */
    { 306,  4, WD15_MFM_SECTORS}, /* type 0  */
    { 612,  8, WD15_MFM_SECTORS},
    { 820,  6, WD15_MFM_SECTORS},
    { 820,  6, WD15_MFM_SECTORS},
    { 823, 10, WD15_MFM_SECTORS},
    { 981,  5, WD15_MFM_SECTORS},
    { 981,  5, WD15_MFM_SECTORS},
    {1024,  8, WD15_MFM_SECTORS},
    {1024,  9, WD15_MFM_SECTORS},
    { 872,  5, WD15_MFM_SECTORS},
    { 612,  4, WD15_MFM_SECTORS}, /* type 16 */
    { 612,  4, WD15_MFM_SECTORS}, /* type 16 */
    { 306,  4, WD15_MFM_SECTORS}  /* "not present" with the second hard disk */
  // clang-format on
};

#define ENABLE_WD_HDC_LOG 1
#ifdef ENABLE_WD_HDC_LOG
int wd_hdc_do_log = ENABLE_WD_HDC_LOG;

static void
wd_hdc_log(const char *fmt, ...)
{
    va_list ap;

    if (wd_hdc_do_log) {
        va_start(ap, fmt);
        pclog_ex(fmt, ap);
        va_end(ap);
    }
}
#else
#    define wd_hdc_log(fmt, ...)
#endif

/* The chip only drives its INTRQ output; routing it to the host is up to
   the board that created the device. */
static void
wd10_irq(wd10_t *dev, int level)
{
    if (dev->irq_level == level)
        return;

    dev->irq_level = level;

    if (dev->intrq != NULL)
        dev->intrq(dev->priv, level);
}

static void
wd10_hdc_led_off(void)
{
    ui_sb_update_icon(SB_HDD | HDD_BUS_MFM, 0);
    ui_sb_update_icon_write(SB_HDD | HDD_BUS_MFM, 0);
}

static void
wd10_hdc_led(wd10_t *dev, int write)
{
    ui_sb_update_icon(SB_HDD | HDD_BUS_MFM, !write);
    ui_sb_update_icon_write(SB_HDD | HDD_BUS_MFM, write);
}

static void
wd10_hdc_reset_state(wd10_t *dev)
{
    timer_disable(&dev->timer);

    /* After a reset the error register reads 01h, the value host firmware
       probes for to confirm the controller came back. */
    dev->errors    = 0x01;
    dev->cyl_lo    = 0x00;
    dev->cyl_hi    = 0x00;
    dev->sector    = 0x00;
    dev->count     = 0x00;
    dev->head      = 0x00;
    dev->unit      = 0x00;
    dev->sdh       = 0x00;
    dev->hs3       = 0x00;
    dev->xfers     = 0;
    dev->buf_ptr   = 0;
    dev->sectors   = 0;
    dev->lba_prev  = 0;
    dev->fmt_bytes = 0;
    dev->state     = WD10_STATE_IDLE;
    dev->status    = dev->present[0] ? (WD10_ST_RDY | WD10_ST_SC) : 0x00;
}

/* Turn the task file's CHS into a linear sector number, checking it
   against the geometry of the drive the SDH register selected. */
static int
wd10_hdc_lba(wd10_t *dev, uint32_t *lba)
{
    uint32_t cyl;
    uint32_t head;
    uint32_t sector;
    uint8_t  unit = dev->unit;

    if (!dev->present[unit])
        return 0;

    cyl    = ((uint32_t) dev->cyl_hi << 8) | dev->cyl_lo;
    head   = dev->head;
    sector = dev->sector;

    if ((sector < 1) || (sector > dev->spt[unit]) || (head >= dev->hpc[unit]) ||
        (cyl >= dev->tracks[unit]))
        return 0;

    *lba = ((cyl * dev->hpc[unit]) + head) * dev->spt[unit] + (sector - 1);

    return 1;
}

/* Calculate the delay (in 32:32 timer units) needed for the mechanism
   to reach the given linear sector. For the read and write operations
   hdd_seek_get_time() also adds the average rotational latency of the
   target sector. It updates the disk's "current head position"
   bookkeeping too, so subsequent calls can tell a same-track
   hop from a full cylinder seek. */
static uint64_t
wd10_hdc_seek_delay(wd10_t *dev, uint32_t dst_lba,
                    uint8_t continuous, uint8_t operation)
{
    double seek_us;

    if (!dev->present[dev->unit])
        return (uint64_t) WD10_SEEK_ABSENT_TIME;

    seek_us = hdd_seek_get_time(&hdd[dev->hdd_num[dev->unit]],
                                dst_lba, operation, continuous, 0.0);

    wd_hdc_log("WD10 HDC: seek to LBA %u, %s, %.0f us\n",
                 dst_lba, (operation == HDD_OP_SEEK) ? "seek" : "access",
                 seek_us);

    return (uint64_t) (seek_us * TIMER_USEC);
}

static void
wd10_hdc_command(wd10_t *dev, uint8_t command)
{
    uint32_t lba;

    dev->buf_ptr = 0;
    dev->errors  = 0x00;
    dev->status  = WD10_ST_RDY | WD10_ST_SC;

    wd_hdc_log("WD10 HDC: command %02X, unit %i, %i/%i/%i, count %i\n",
                 command, dev->unit, ((uint32_t) dev->cyl_hi << 8) | dev->cyl_lo,
                 dev->head, dev->sector, dev->count);

    if (!dev->present[dev->unit]) {
        /* Nothing is attached to that unit. The controller cannot tell:
           selecting a drive is only a bit in the SDH register, so the head
           positioning commands complete as usual and only a command that needs
           an ID field fails. Answering every command with an error would make
           host firmware give up on the controller. */
        switch (command & 0xf0) {
            case WD10_CMD_RESTORE:
            case WD10_CMD_SEEK:
                dev->errors = 0x00;
                dev->status = WD10_ST_RDY | WD10_ST_SC;
                break;
            case WD10_CMD_DIAGS:
                /* The diagnostic checks the board's own buffer RAM, so it
                   answers the same whatever is selected on the bus. */
                dev->errors = 0x01;
                dev->status = WD10_ST_RDY | WD10_ST_SC;
                break;
            default:
                dev->errors = WD10_ERR_AC;
                dev->status = WD10_ST_RDY | WD10_ST_SC | WD10_ST_ERR;
                break;
        }

        if (!(dev->status & WD10_ST_BUSY))
            wd10_irq(dev, 1);

        return;
    }

    switch (command & 0xf0) {
        case WD10_CMD_RESTORE:
            /* The head starts from wherever it happened to sit in
               the previous command. Seek to track 0, wait the same seek
               time the other commands use, then announce completion. */
            dev->cyl_hi = dev->cyl_lo = 0x00;
            dev->status = WD10_ST_RDY | WD10_ST_SC | WD10_ST_BUSY;
            dev->state  = WD10_STATE_SEEK_WAIT;
            timer_set_delay_u64(&dev->timer,
                                wd10_hdc_seek_delay(dev, 0, 0,
                                                    HDD_OP_SEEK));
            break;

        case WD10_CMD_SEEK: {
            /* The cylinder/head registers hold the target. Wait for the
               head to arrive, then clear BUSY so the polling host sees
               the seek complete. */
            uint32_t cyl = ((uint32_t) dev->cyl_hi << 8) | dev->cyl_lo;
            uint32_t dst_lba = ((cyl * dev->hpc[dev->unit]) + dev->head)
                               * dev->spt[dev->unit];

            dev->status = WD10_ST_RDY | WD10_ST_SC | WD10_ST_BUSY;
            dev->state  = WD10_STATE_SEEK_WAIT;
            timer_set_delay_u64(&dev->timer,
                                wd10_hdc_seek_delay(dev, dst_lba, 0,
                                                    HDD_OP_SEEK));
            break;
        }

        case WD10_CMD_DIAGS:
            /* Execute Diagnostic. The model reports 01h in the error
               register, the "no error detected" result host firmware
               expects, instead of simulating the self test itself. */
            dev->errors = 0x01;
            dev->status = WD10_ST_RDY | WD10_ST_SC;
            break;

        case WD10_CMD_READ_SECTOR:
        case WD10_CMD_WRITE_SECTOR:
            /* Command bit 1 selects the ECC form of the transfer; the WD1010
               has no ECC engine and rejects it, the WD2010 accepts it (the
               ECC itself is not modelled, the data path is unchanged). */
            if ((command & 0x02) && !dev->var->ecc) {
                wd_hdc_log("WD10 HDC: ECC form rejected (WD1010)\n");
                dev->status |= WD10_ST_ERR;
                dev->errors  = WD10_ERR_AC;
                break;
            }

            if (!wd10_hdc_lba(dev, &lba)) {
                wd_hdc_log("WD10 HDC: sector past end of medium\n");
                dev->status |= WD10_ST_ERR;
                dev->errors  = WD10_ERR_ID;
                break;
            }

            dev->lba_prev = lba;
            dev->status  |= WD10_ST_BUSY;
            dev->xfers    = dev->count ? dev->count : 256;
            dev->state    = ((command & 0xf0) == WD10_CMD_READ_SECTOR) ? WD10_STATE_READ_WAIT : WD10_STATE_WRITE_WAIT;

            wd10_hdc_led(dev, dev->state == WD10_STATE_WRITE_WAIT);

            timer_set_delay_u64(&dev->timer,
                                wd10_hdc_seek_delay(dev, lba, 0,
                                    (command & 0xf0) == WD10_CMD_READ_SECTOR ?
                                    HDD_OP_READ : HDD_OP_WRITE));
            break;

        case WD10_CMD_WRITE_FORMAT: {
            /* The Tandy format utility sends one of these per track, with the
               sector count set to the sectors per track and the sector number
               register left at an unused value, so the track is numbered from
               sector one here. */
            uint32_t cyl     = ((uint32_t) dev->cyl_hi << 8) | dev->cyl_lo;
            uint32_t sectors = dev->count ? dev->count : 256;

            if ((dev->head >= dev->hpc[dev->unit]) || (cyl >= dev->tracks[dev->unit])) {
                dev->status |= WD10_ST_ERR;
                dev->errors  = WD10_ERR_ID;
                break;
            }

            if (sectors > dev->spt[dev->unit])
                sectors = dev->spt[dev->unit];

            dev->lba_prev  = ((cyl * dev->hpc[dev->unit]) + dev->head) * dev->spt[dev->unit];
            dev->fmt_bytes = 0;
            dev->sectors   = sectors;
            dev->status   |= WD10_ST_BUSY;
            dev->state     = WD10_STATE_FORMAT_SEEK;

            wd10_hdc_led(dev, 1);

            /* A seek, and then the host supplies one four byte ID per sector
               through the data register while DRQ is up. */
            timer_set_delay_u64(&dev->timer,
                                wd10_hdc_seek_delay(dev, dev->lba_prev, 0,
                                                    HDD_OP_SEEK));
            break;
        }

        case WD10_CMD_SECT_SCAN_ID: {
            /* Scan ID reads the cylinder number from the track under the
               heads and copies it into the present cylinder position register;
               it never seeks. Nothing moves in this model, so the head always
               sits on the track the cylinder registers name and the command
               only has to reject an address past the end of the medium. */
            uint32_t cyl = ((uint32_t) dev->cyl_hi << 8) | dev->cyl_lo;

            if (cyl >= dev->tracks[dev->unit]) {
                dev->status |= WD10_ST_ERR;
                dev->errors  = WD10_ERR_ID;
                break;
            }

            dev->cyl_hi = (cyl >> 8) & 0xff;
            dev->cyl_lo = cyl & 0xff;
            break;
        }

        default:
            /* Read/Write with ECC on the WD1010 and every opcode the chip
               does not define end here. No known host software issues them,
               so they answer with the same aborted command instead of
               carrying a half-model of each. */
            wd_hdc_log("WD10 HDC: undefined command %02X\n", command);
            dev->status |= WD10_ST_ERR;
            dev->errors  = WD10_ERR_AC;
            break;
    }

    /* Commands that do not hand the mechanism a timer have completed by
       now (seeks and transfers leave BUSY set and finish in the callback). */
    if (!(dev->status & WD10_ST_BUSY))
        wd10_irq(dev, 1);
}

/* Fills the track the format command selected with the E5 pattern the chip
   writes into data fields it is not given contents for. */
static void
wd10_hdc_finish_format(wd10_t *dev)
{
    dev->fmt_bytes = 0;
    dev->state    = WD10_STATE_IDLE;
    dev->status  &= ~(WD10_ST_BUSY | WD10_ST_DRQ);

    memset(dev->buf, 0xe5, SECTOR_SIZE);

    for (uint32_t s = 0; s < dev->sectors; s++) {
        if (hdd_image_write(dev->hdd_num[dev->unit], dev->lba_prev + s, 1, dev->buf) < 0) {
            dev->status |= WD10_ST_ERR;
            dev->errors  = WD10_ERR_BB;
            break;
        }
    }
    wd10_hdc_led_off();
}

/* Runs when the mechanism has finished the operation: a read or write
   releases the host with DRQ (or with the error the drive reported)
   and a seek only clears BUSY. */
static void
wd10_hdc_callback(void *priv)
{
    wd10_t *dev = (wd10_t *) priv;

    wd_hdc_log("WD10 HDC: callback, state %i, status %02X\n",
                 dev->state, dev->status);

    switch (dev->state) {
        case WD10_STATE_READ_WAIT:
            dev->state   = WD10_STATE_IDLE;
            dev->status &= ~WD10_ST_BUSY;

            if (hdd_image_read(dev->hdd_num[dev->unit], dev->lba_prev, 1, dev->buf) < 0) {
                wd_hdc_log("WD10 HDC: read error at LBA %u\n", dev->lba_prev);
                dev->status |= WD10_ST_ERR;
                dev->errors  = WD10_ERR_BB;
                dev->xfers   = 0;
                wd10_hdc_led_off();
                break;
            }

            dev->status |= WD10_ST_DRQ;
            break;

        case WD10_STATE_WRITE_WAIT:
            dev->state   = WD10_STATE_IDLE;
            dev->status &= ~WD10_ST_BUSY;
            dev->status |= WD10_ST_DRQ;
            break;

        case WD10_STATE_FORMAT_SEEK:
            /* The head is over the track: request the ID of the first sector
               and let the host stream four bytes per sector through the data
               register. The watchdog covers hosts that ignore DRQ. */
            dev->fmt_bytes = 0;
            dev->buf_ptr   = 0;
            dev->status   |= WD10_ST_DRQ;
            dev->state     = WD10_STATE_FORMAT_SEND;

            timer_set_delay_u64(&dev->timer,
                                wd10_hdc_seek_delay(dev, dev->lba_prev, 0,
                                                    HDD_OP_SEEK) +
                                (dev->sectors * WD10_FORMAT_SECTOR));
            break;

        case WD10_STATE_FORMAT_SEND:
            /* The host never supplied the IDs, so give it sequential ones. */
            wd10_hdc_finish_format(dev);
            break;

        case WD10_STATE_SEEK_WAIT:
            /* RESTORE or SEEK finally lands the head; clear BUSY so the
               polling host sees the seek complete. */
            dev->state   = WD10_STATE_IDLE;
            dev->status &= ~WD10_ST_BUSY;
            break;

        default:
            break;
    }

    /* A completed command with no data left in flight asserts INTRQ. */
    if ((dev->state == WD10_STATE_IDLE) && (dev->xfers == 0))
        wd10_irq(dev, 1);

    wd_hdc_log("WD10 HDC: done, status %02X, error %02X\n", dev->status, dev->errors);
}

static uint8_t
wd10_hdc_read_data(wd10_t *dev)
{
    uint8_t ret = dev->buf[dev->buf_ptr];

    dev->buf_ptr++;
    if (dev->buf_ptr >= SECTOR_SIZE) {
        dev->buf_ptr = 0;
        dev->status &= ~WD10_ST_DRQ;
        wd10_hdc_led_off();

        if (dev->xfers > 1) {
            /* Multi-sector transfer: the mechanism has to reach the next
               sector before the chip raises DRQ again. */
            dev->xfers--;
            dev->lba_prev++;
            dev->status |= WD10_ST_BUSY;
            dev->state   = WD10_STATE_READ_WAIT;
            timer_set_delay_u64(&dev->timer,
                                wd10_hdc_seek_delay(dev, dev->lba_prev, 1,
                                                    HDD_OP_READ));
        } else {
            dev->xfers = 0;
            wd10_irq(dev, 1);
        }
    }

    return ret;
}

static void
wd10_hdc_write_data(wd10_t *dev, uint8_t val)
{
    if (dev->state == WD10_STATE_FORMAT_SEND) {
        /* Four ID bytes per sector arrive in one burst; the IDs themselves
           do not matter here because the sector numbers follow the track. */
        dev->fmt_bytes++;

        if (dev->fmt_bytes >= (dev->sectors << 2)) {
            timer_disable(&dev->timer);
            wd10_hdc_finish_format(dev);
        }

        return;
    }

    if (!(dev->status & WD10_ST_DRQ))
        return;

    dev->buf[dev->buf_ptr] = val;

    dev->buf_ptr++;
    if (dev->buf_ptr >= SECTOR_SIZE) {
        dev->buf_ptr = 0;
        dev->status &= ~WD10_ST_DRQ;
        wd10_hdc_led_off();

        if (hdd_image_write(dev->hdd_num[dev->unit], dev->lba_prev, 1, dev->buf) < 0) {
            wd_hdc_log("WD10 HDC: write error at LBA %u\n", dev->lba_prev);
            dev->status |= WD10_ST_ERR;
            dev->errors  = WD10_ERR_BB;
            dev->xfers   = 0;
            return;
        }

        if (dev->xfers > 1) {
            /* Multi-sector write: hand the buffer back to the host for the
               next sector straight away. */
            dev->xfers--;
            dev->lba_prev++;
            dev->buf_ptr = 0;
            dev->status |= WD10_ST_DRQ;
        } else {
            dev->xfers = 0;
            wd10_irq(dev, 1);
        }
    }
}

/* On Tandy 2000HD the task file sits at 270h - 27Fh on even addresses:
   DATA 270h, ERROR 272h (write = precomp), COUNT 274h, SECTOR 276h,
   CYL_LO 278h, CYL_HI 27ah, SDH 27ch, STATUS 27eh (read = status,
   write = command). */
static int
wd10_hdc_reg(uint16_t addr)
{
    return (addr - 0x0270) >> 1;
}

static uint8_t
wd10_hdc_read(uint16_t addr, void *priv)
{
    wd10_hdc_t *hdc = (wd10_hdc_t *) priv;

    return wd10_read(hdc->wd, wd10_hdc_reg(addr));
}

static void
wd10_hdc_write(uint16_t addr, uint8_t val, void *priv)
{
    wd10_hdc_t *hdc = (wd10_hdc_t *) priv;

    wd10_write(hdc->wd, wd10_hdc_reg(addr), val);
}

wd10_t *
wd10_create(const wd10_config_t *cfg)
{
    wd10_t *dev = (wd10_t *) calloc(1, sizeof(wd10_t));

    dev->var   = (cfg->variant == 1) ? &wd10_variant_2010 : &wd10_variant_1010;
    dev->intrq = cfg->intrq;
    dev->priv  = cfg->priv;

    wd_hdc_log("WD10 HDC: %s, %i unit(s)\n",
                 (cfg->variant == 1) ? "WD2010" : "WD1010", cfg->units);

    for (uint8_t unit = 0; unit < MFM_NUM; unit++) {
        if (cfg->unit[unit].hdd_num < 0)
            continue;

        dev->present[unit] = 1;
        dev->hdd_num[unit] = (uint8_t) cfg->unit[unit].hdd_num;
        dev->tracks[unit]  = cfg->unit[unit].tracks;
        dev->spt[unit]     = cfg->unit[unit].spt;
        dev->hpc[unit]     = cfg->unit[unit].hpc;

        wd_hdc_log("WD10 HDC: unit %i: hdd %i (%u/%u/%u)\n",
                     unit, cfg->unit[unit].hdd_num, cfg->unit[unit].tracks,
                     cfg->unit[unit].hpc, cfg->unit[unit].spt);
    }

    timer_add(&dev->timer, wd10_hdc_callback, dev, 0);

    wd10_reset(dev);

    return dev;
}

void
wd10_destroy(wd10_t *dev)
{
    timer_disable(&dev->timer);

    free(dev);
}

void
wd10_reset(wd10_t *dev)
{
    wd_hdc_log("WD10 HDC: reset\n");

    wd10_hdc_reset_state(dev);
    wd10_irq(dev, 0);
}

void
wd10_set_hs3(wd10_t *dev, int level)
{
    dev->hs3  = level ? 1 : 0;
    dev->head = (dev->sdh & 0x07) | (dev->hs3 << 3);

    wd_hdc_log("WD10 HDC: HS3 %i, head %i\n", dev->hs3, dev->head);
}

uint8_t
wd10_read(wd10_t *dev, int reg)
{
    uint8_t ret;

    if (reg == WD10_REG_STATUS)
        wd10_irq(dev, 0);

    switch (reg) {
        case WD10_REG_DATA:
            ret = wd10_hdc_read_data(dev);
            break;
        case WD10_REG_STATUS:
            ret = dev->status;
            break;
        case WD10_REG_SECTOR:
            ret = dev->sector;
            break;
        case WD10_REG_CYL_LO:
            ret = dev->cyl_lo;
            break;
        case WD10_REG_CYL_HI:
            ret = dev->cyl_hi;
            break;
        case WD10_REG_ERROR:
            ret = dev->errors;
            break;
        case WD10_REG_COUNT:
            ret = dev->count;
            break;
        case WD10_REG_SDH:
            ret = dev->sdh;
            break;
        default:
            ret = 0xff;
            break;
    }

    wd_hdc_log("WD10 HDC: read(%i) = %02X\n", reg, ret);

    return ret;
}

void
wd10_write(wd10_t *dev, int reg, uint8_t val)
{
    wd_hdc_log("WD10 HDC: write(%i, %02X)\n", reg, val);

    /* Writing the command register also acknowledges the previous INTRQ. */
    if (reg == WD10_REG_STATUS)
        wd10_irq(dev, 0);

    switch (reg) {
        case WD10_REG_DATA:
            wd10_hdc_write_data(dev, val);
            break;
        case WD10_REG_ERROR:
            /* Write only: write precompensation, not modelled. */
            break;
        case WD10_REG_COUNT:
            dev->count = val;
            break;
        case WD10_REG_SECTOR:
            dev->sector = val;
            break;
        case WD10_REG_CYL_LO:
            dev->cyl_lo = val;
            break;
        case WD10_REG_CYL_HI:
            dev->cyl_hi = val & dev->var->cyl_mask;
            break;
        case WD10_REG_SDH:
            dev->sdh  = val;
            dev->head = (val & 0x07) | (dev->hs3 << 3);
            /* The Tandy board uses bits 3-4 as a straight unit number. */
            dev->unit = (val >> 3) & 0x03;

            /* Selecting a drive clears a transfer that was left pending. */
            if (dev->status & WD10_ST_DRQ)
                wd10_hdc_led_off();

            dev->status &= ~WD10_ST_DRQ;
            break;
        case WD10_REG_STATUS:
            /* The chip ignores a new command while it is still busy with the
               previous one. */
            if (!(dev->status & WD10_ST_BUSY))
                wd10_hdc_command(dev, val);
            break;
        default:
            break;
    }
}

uint8_t *
wd10_buffer(wd10_t *dev)
{
    return dev->buf;
}

/* The board's reset port answers reads and takes writes; either one resets
   the controller, which is how the BIOS probes for the card. */
static uint8_t
wd10_hdc_reset_r(UNUSED(uint16_t addr), void *priv)
{
    wd10_hdc_t *hdc = (wd10_hdc_t *) priv;

    wd10_reset(hdc->wd);

    return 0xff;
}

static void
wd10_hdc_reset_w(UNUSED(uint16_t addr), UNUSED(uint8_t val), void *priv)
{
    wd10_hdc_t *hdc = (wd10_hdc_t *) priv;

    wd10_reset(hdc->wd);
}

static void
wd10_hdc_reset(void *priv)
{
    wd10_hdc_t *hdc = (wd10_hdc_t *) priv;

    wd10_hdc_led_off();

    wd10_reset(hdc->wd);
}

static void *
wd10_hdc_init(const device_t *info)
{
    wd10_hdc_t   *hdc = (wd10_hdc_t *) calloc(1, sizeof(wd10_hdc_t));
    wd10_config_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.variant = 0;
    cfg.intrq   = NULL;
    cfg.priv    = NULL;
    cfg.units   = MFM_NUM;

    for (uint8_t i = 0; i < MFM_NUM; i++)
        cfg.unit[i].hdd_num = -1;

    for (uint8_t i = 0; i < HDD_NUM; i++) {
        if ((hdd[i].bus_type != HDD_BUS_MFM) || (hdd[i].mfm_channel >= MFM_NUM))
            continue;

        if (!hdd_image_load(i))
            continue;

        hdc->present[hdd[i].mfm_channel] = 1;
        hdc->hdd_num[hdd[i].mfm_channel] = i;

        cfg.unit[hdd[i].mfm_channel].hdd_num = i;
        cfg.unit[hdd[i].mfm_channel].spt     = hdd[i].spt;
        cfg.unit[hdd[i].mfm_channel].hpc     = hdd[i].hpc;
        cfg.unit[hdd[i].mfm_channel].tracks  = hdd[i].tracks;
    }

    /* The only board using this file is the Tandy 2000HD, which carries the
       WD1010 and leaves INTRQ unconnected. */
    hdc->wd = wd10_create(&cfg);

    io_sethandler(0x026c, 0x0002, wd10_hdc_reset_r, NULL, NULL,
                  wd10_hdc_reset_w, NULL, NULL, hdc);
    io_sethandler(0x0270, 0x0010, wd10_hdc_read, NULL, NULL,
                  wd10_hdc_write, NULL, NULL, hdc);

    return hdc;
}

static void
wd10_hdc_close(void *priv)
{
    wd10_hdc_t *hdc = (wd10_hdc_t *) priv;

    wd10_destroy(hdc->wd);

    for (uint8_t i = 0; i < MFM_NUM; i++) {
        if (hdc->present[i])
            hdd_image_close(hdc->hdd_num[i]);
    }

    free(hdc);
}

const device_t st506_wd1010_device = {
    .name          = "WD1010 Hard Disk Controller",
    .internal_name = "st506_wd1010",
    .flags         = 0,
    .local         = 0,
    .init          = wd10_hdc_init,
    .close         = wd10_hdc_close,
    .reset         = wd10_hdc_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = NULL
};

/* =====================================================================
 * Layer 2: WD1015 / PAL logic.
 *
 * WD1015 is the buffer manager and host interface of the WD1002 and
 * WD1004 boards; the PAL variant is the one-sector buffer glue used by
 * the Tandy 2000HD option. The board defines live with the other
 * declarations at the top of the file; what follows is the behaviour.
 * The chip above is the only exported half.
 * ===================================================================== */

/* ---- timing ------------------------------------------------ */

/* Advance the command timer by one controller tick. */
static void
wd15_delay(wd15_t *dev)
{
    timer_advance_u64(&dev->timer, WD15_TIME);
}

/* Advance the command timer by a number of milliseconds. */
static void
wd15_delay_ms(wd15_t *dev, int ms)
{
    timer_advance_u64(&dev->timer, (uint64_t) ms * WD15_TIME_MS);
}

/* Restart the command timer from now; used for chip polling and for the
   hand-off after the host finishes a data block. */
static void
wd15_hold(wd15_t *dev)
{
    timer_set_delay_u64(&dev->timer, WD15_TIME);
}

/* ---- completion and errors ---- */

/* Retire the command: clear BUSY, raise DRQ off the bus and pulse IRQ. */
static void
wd15_finish(wd15_t *dev)
{
    dev->status = WD15_STAT_REQ | WD15_STAT_CD | WD15_STAT_IO | WD15_STAT_BSY;
    dev->state  = WD15_BUS_COMPLETION;
    dev->phase  = WD15_PHASE_DONE;

    if (dev->irq_dma & WD15_DMA_ENA)
        dma_set_drq(dev->dma, 0);

    if (dev->irq_dma & WD15_IRQ_ENA) {
        dev->status |= WD15_STAT_IRQ;
        picint(1 << dev->irq);
    }
}

static void
wd15_error(wd15_t *dev, uint8_t err)
{
    dev->compl |= 0x02;
    dev->error = err;
}

/* Report an error and retire the command. */
static void
wd15_finish_error(wd15_t *dev, uint8_t err)
{
    wd15_error(dev, err);
    wd15_finish(dev);
}

/* ---- geometry conversion ---- */

static int
get_sector(wd15_t *dev, wd15_drive_t *drive, off64_t *addr)
{
    if (!drive->present) {
        /* No need to log this. */
        dev->error = dev->nr_err;
        return 0;
    }

    if (dev->head >= drive->cfg_hpc) {
        wd_hdc_log("ST506: get_sector: past end of configured heads\n");
        dev->error = WD15_ERR_ILLEGAL_ADDR;
        return 0;
    }
    if (dev->sector >= drive->cfg_spt) {
        wd_hdc_log("ST506: get_sector: past end of configured sectors\n");
        dev->error = WD15_ERR_ILLEGAL_ADDR;
        return 0;
    }

    *addr = ((((off64_t) dev->cylinder * drive->cfg_hpc) + dev->head) * drive->cfg_spt) + dev->sector;

    return 1;
}

static void
next_sector(wd15_t *dev, wd15_drive_t *drive)
{
    if (++dev->sector >= drive->cfg_spt) {
        dev->sector = 0;
        if (++dev->head >= drive->cfg_hpc) {
            dev->head = 0;
            if (++drive->cylinder >= drive->cfg_cyl) {
                /*
                 * This really is an error, we cannot move
                 * past the end of the drive, which should
                 * result in an WD15_ERR_ILLEGAL_ADDR.  --FvK
                 */
                drive->cylinder = drive->cfg_cyl - 1;
            } else
                dev->cylinder++;
        }
    }
}

/* Extract the CHS info from a command block. */
static int
get_chs(wd15_t *dev, wd15_drive_t *drive)
{
    dev->err_bv = 0x80;

    dev->head = dev->command[1] & 0x1f;
    /* 6 bits are used for the sector number even on the IBM PC controller. */
    dev->sector = dev->command[2] & 0x3f;
    dev->count  = dev->command[4];
    dev->cylinder = dev->command[3] | ((dev->command[2] & 0xc0) << 2);

    if (dev->cylinder >= drive->cfg_cyl) {
        /*
         * This really is an error, we cannot move
         * past the end of the drive, which should
         * result in an WD15_ERR_ILLEGAL_ADDR.  --FvK
         */
        drive->cylinder = drive->cfg_cyl - 1;
        return 0;
    }

    drive->cylinder = dev->cylinder;

    return 1;
}

static int
get_chs_format(wd15_t *dev, wd15_drive_t *drive)
{
    dev->err_bv = 0x80;

    dev->head = dev->command[1] & 0x1f;
    /* 6 bits are used for the sector number even on the IBM PC controller. */
    dev->sector = 1;
    dev->count  = dev->command[4];
    dev->cylinder = dev->command[3] | ((dev->command[2] & 0xc0) << 2);

    if (dev->cylinder >= drive->cfg_cyl) {
        /*
         * This really is an error, we cannot move
         * past the end of the drive, which should
         * result in an WD15_ERR_ILLEGAL_ADDR.  --FvK
         */
        drive->cylinder = drive->cfg_cyl - 1;
        return 0;
    }

    drive->cylinder = dev->cylinder;

    return 1;
}

/* ---- WD1010/WD2010 chip bridge ---- */

/* WD1002A-WX1: the chip owns the transfer, the board only programs it and
   polls its status register. */

/* HS3 is the fourth head bit. It never passes through the three-bit SDH
   field of the chip, so the board drives it separately. */
static int
wd15_program(wd15_t *dev, uint8_t chip_cmd)
{
    int drive_sel = dev->drive_sel & 0x03;

    if ((dev->head > 15) || (dev->sector > 255))
        return 0;

    dev->hs3 = (dev->head >> 3) & 1;
    wd10_set_hs3(dev->wd, dev->hs3);

    wd10_write(dev->wd, WD10_REG_COUNT, (uint8_t) dev->count);
    wd10_write(dev->wd, WD10_REG_SECTOR, (uint8_t) (dev->sector + 1));
    wd10_write(dev->wd, WD10_REG_CYL_LO, (uint8_t) (dev->cylinder & 0xff));
    wd10_write(dev->wd, WD10_REG_CYL_HI, (uint8_t) ((dev->cylinder >> 8) & 0x03));
    wd10_write(dev->wd, WD10_REG_SDH,
               (uint8_t) ((drive_sel << 3) | (dev->head & 0x07)));
    wd10_write(dev->wd, WD10_REG_STATUS, chip_cmd);

    return 1;
}

/* Pull the address of the last operation back out of the chip so that a
   following STATUS command reports it. */
static void
wd15_sync(wd15_t *dev)
{
    wd15_drive_t *drive = &dev->drives[dev->drive_sel];
    uint8_t  sdh   = wd10_read(dev->wd, WD10_REG_SDH);
    uint8_t  sec   = wd10_read(dev->wd, WD10_REG_SECTOR);

    dev->sector   = sec ? (sec - 1) : 0;
    dev->cylinder = ((wd10_read(dev->wd, WD10_REG_CYL_HI) & 0x03) << 8) |
                    wd10_read(dev->wd, WD10_REG_CYL_LO);
    dev->head     = (sdh & 0x07) | (dev->hs3 << 3);

    drive->cylinder = (uint16_t) dev->cylinder;
}

static void
wd15_chip_callback(wd15_t *dev)
{
    wd15_drive_t *drive;
    off64_t       addr;
    uint8_t       st;
    int           val;

    if (dev->drive_sel >= MFM_NUM) {
        wd15_finish_error(dev, dev->nr_err);
        return;
    }

    drive = &dev->drives[dev->drive_sel];

    /* First pass: hand the command to the chip. */
    if (dev->phase == WD15_PHASE_START) {
        if (!drive->present) {
            wd15_finish_error(dev, dev->nr_err);
            return;
        }

        switch (dev->command[0]) {
            case WD15_CMD_RECALIBRATE:
                dev->cylinder   = 0;
                dev->head       = 0;
                dev->sector     = 0;
                dev->count      = 0;
                drive->cylinder = (uint16_t) dev->cylinder;

                if (!wd15_program(dev, 0x10)) {
                    wd15_finish_error(dev, WD15_ERR_BAD_PARAMETER);
                    return;
                }
                break;

            case WD15_CMD_SEEK:
                if (!get_chs(dev, drive)) {
                    wd15_finish_error(dev, WD15_ERR_SEEK_ERROR);
                    return;
                }
                if (!get_sector(dev, drive, &addr)) {
                    wd15_finish_error(dev, WD15_ERR_BAD_PARAMETER);
                    return;
                }
                dev->count = 0;

                if (!wd15_program(dev, 0x70)) {
                    wd15_finish_error(dev, WD15_ERR_BAD_PARAMETER);
                    return;
                }
                break;

            case WD15_CMD_READ:
                (void) get_chs(dev, drive);
                wd_hdc_log("WD10 HDC: READ %i/%i/%i, count %i\n",
                           dev->cylinder, dev->head, dev->sector, dev->count);

                if (!get_sector(dev, drive, &addr)) {
                    wd_hdc_log("WD10 HDC: READ address out of range\n");
                    wd15_finish_error(dev, dev->error);
                    return;
                }
                wd_hdc_log("WD10 HDC: READ LBA %u\n", (uint32_t) addr);

                ui_sb_update_icon(SB_HDD | HDD_BUS_MFM, 1);

                if (!wd15_program(dev, 0x20)) {
                    ui_sb_update_icon(SB_HDD | HDD_BUS_MFM, 0);
                    wd15_finish_error(dev, WD15_ERR_BAD_PARAMETER);
                    return;
                }
                break;

            case WD15_CMD_WRITE:
                (void) get_chs(dev, drive);
                wd_hdc_log("WD10 HDC: WRITE %i/%i/%i, count %i\n",
                           dev->cylinder, dev->head, dev->sector, dev->count);

                if (!get_sector(dev, drive, &addr)) {
                    wd_hdc_log("WD10 HDC: WRITE address out of range\n");
                    wd15_finish_error(dev, WD15_ERR_BAD_PARAMETER);
                    return;
                }
                wd_hdc_log("WD10 HDC: WRITE LBA %u\n", (uint32_t) addr);

                ui_sb_update_icon_write(SB_HDD | HDD_BUS_MFM, 1);

                if (!wd15_program(dev, 0x30)) {
                    ui_sb_update_icon_write(SB_HDD | HDD_BUS_MFM, 0);
                    wd15_finish_error(dev, WD15_ERR_BAD_PARAMETER);
                    return;
                }
                break;

            default:
                break;
        }

        dev->phase = WD15_PHASE_XFER;
        dev->state = WD15_BUS_POLL;
        wd15_hold(dev);
        return;
    }

    /* Later passes: poll the chip and move the sector when it asks. */
    st = wd10_read(dev->wd, WD10_REG_STATUS);

    if (st & WD10_ST_DRQ) {
        dev->xfer_chip = 1;
        dev->buff_pos  = 0;
        dev->buff_cnt  = SECTOR_SIZE;

        if (!(dev->irq_dma & WD15_DMA_ENA)) {
            dev->status = WD15_STAT_BSY | WD15_STAT_REQ;
            if (dev->command[0] == WD15_CMD_READ)
                dev->status |= WD15_STAT_IO;
            dev->state = (dev->command[0] == WD15_CMD_READ) ? WD15_BUS_OUT : WD15_BUS_IN;
            return;
        }

        dma_set_drq(dev->dma, 1);

        if (dev->command[0] == WD15_CMD_READ) {
            for (dev->buff_pos = 0; dev->buff_pos < SECTOR_SIZE; dev->buff_pos++) {
                if (dma_channel_write(dev->dma,
                                      wd10_read(dev->wd, WD10_REG_DATA)) == DMA_NODATA) {
                    dma_set_drq(dev->dma, 0);
                    ui_sb_update_icon(SB_HDD | HDD_BUS_MFM, 0);
                    wd15_finish_error(dev, WD15_ERR_NO_RECOVERY);
                    return;
                }
            }
        } else {
            for (dev->buff_pos = 0; dev->buff_pos < SECTOR_SIZE; dev->buff_pos++) {
                val = dma_channel_read(dev->dma);
                if (val == DMA_NODATA) {
                    dma_set_drq(dev->dma, 0);
                    ui_sb_update_icon_write(SB_HDD | HDD_BUS_MFM, 0);
                    wd15_finish_error(dev, WD15_ERR_NO_RECOVERY);
                    return;
                }
                wd10_write(dev->wd, WD10_REG_DATA, (uint8_t) val);
            }
        }

        dma_set_drq(dev->dma, 0);

        dev->buff_pos = 0;
        dev->buff_cnt = 0;
        dev->state    = WD15_BUS_POLL;
        wd15_hold(dev);
        return;
    }

    if (st & WD10_ST_BUSY) {
        wd15_hold(dev);
        return;
    }

    dev->xfer_chip = 0;
    ui_sb_update_icon(SB_HDD | HDD_BUS_MFM, 0);
    ui_sb_update_icon_write(SB_HDD | HDD_BUS_MFM, 0);

    if (st & WD10_ST_ERR)
        wd15_finish_error(dev, wd10_read(dev->wd, WD10_REG_ERROR));
    else {
        wd15_sync(dev);
        wd15_finish(dev);
    }
}

/* ---- sector transfer helpers ---- */

/* Account for the access time of a transfer and raise DRQ. */
static void
wd15_dma_start(wd15_t *dev, wd15_drive_t *drive, off64_t addr, int write, int first)
{
    double seek_us;

    if (!(dev->irq_dma & WD15_DMA_ENA))
        return;

    seek_us = hdd_seek_get_time(&hdd[drive->hdd_num], (uint32_t) addr,
                                write ? HDD_OP_WRITE : HDD_OP_READ, first, 0.0);
    timer_advance_u64(&dev->timer, (uint64_t) (seek_us * TIMER_USEC));
    dma_set_drq(dev->dma, 1);
}

/* Move the sector buffer to the host over the DMA channel. */
static int
wd15_dma_out(wd15_t *dev, const char *what)
{
    int val;

    for (; dev->buff_pos < dev->buff_cnt; dev->buff_pos++) {
        val = dma_channel_write(dev->dma, dev->buff[dev->buff_pos]);
        if (val == DMA_NODATA) {
            wd_hdc_log("ST506: %s out of data!\n", what);
            return 0;
        }
    }

    return 1;
}

/* Fill the sector buffer from the host over the DMA channel. */
static int
wd15_dma_in(wd15_t *dev, const char *what)
{
    int val;

    for (; dev->buff_pos < dev->buff_cnt; dev->buff_pos++) {
        val = dma_channel_read(dev->dma);
        if (val == DMA_NODATA) {
            wd_hdc_log("ST506: %s out of data!\n", what);
            return 0;
        }
        dev->buff[dev->buff_pos] = val & 0xff;
    }

    return 1;
}

/* Fetch one sector into the buffer and arm the read transfer. */
static int
wd15_read_sector(wd15_t *dev, wd15_drive_t *drive, off64_t addr, int first)
{
    if (hdd_image_read(drive->hdd_num, addr, 1, (uint8_t *) dev->buff) < 0) {
        dev->error = WD15_ERR_UNC_ERR;
        return 0;
    }

    dev->buff_pos = 0;
    dev->buff_cnt = SECTOR_SIZE;
    dev->status   = WD15_STAT_BSY | WD15_STAT_IO | WD15_STAT_REQ;
    wd15_dma_start(dev, drive, addr, 0, first);
    dev->state = WD15_BUS_OUT;
    dev->phase = WD15_PHASE_XFER;

    return 1;
}

/* Arm the write transfer. */
static void
wd15_write_setup(wd15_t *dev, wd15_drive_t *drive, off64_t addr, int first)
{
    dev->buff_pos = 0;
    dev->buff_cnt = SECTOR_SIZE;
    dev->status   = WD15_STAT_BSY | WD15_STAT_REQ;
    wd15_dma_start(dev, drive, addr, 1, first);
    dev->state = WD15_BUS_IN;
    dev->phase = WD15_PHASE_XFER;
}

/* Store the buffer into the image. */
static int
wd15_write_sector(wd15_t *dev, wd15_drive_t *drive, off64_t addr)
{
    if (hdd_image_write(drive->hdd_num, addr, 1, (uint8_t *) dev->buff) < 0) {
        dev->error = WD15_ERR_UNC_ERR;
        return 0;
    }

    return 1;
}

/* Zero one track in the image. */
static int
wd15_format_track(wd15_t *dev, wd15_drive_t *drive)
{
    off64_t addr;

    if (!get_sector(dev, drive, &addr))
        return 0;

    hdd_image_zero(drive->hdd_num, addr, drive->cfg_spt);

    return 1;
}

/* ---- command handling ---- */

static void
wd15_cmd_test_ready(wd15_t *dev)
{
    wd15_drive_t *drive = &dev->drives[dev->drive_sel];

    wd_hdc_log("ST506: TEST_READY(%i) = %i\n",
               dev->drive_sel, drive->present);
    if (!drive->present)
        wd15_error(dev, dev->nr_err);
    wd15_finish(dev);
}

static void
wd15_cmd_recalibrate(wd15_t *dev)
{
    wd15_drive_t *drive = &dev->drives[dev->drive_sel];

    switch (dev->phase) {
        case WD15_PHASE_START:
            wd_hdc_log("ST506: RECALIBRATE(%i) [%i]\n",
                       dev->drive_sel, drive->present);
            if (!drive->present) {
                wd15_finish_error(dev, dev->nr_err);
            } else {
                double seek_us = hdd_seek_get_time(&hdd[drive->hdd_num], 0, HDD_OP_SEEK, 0, 0.0);
                timer_advance_u64(&dev->timer, (uint64_t) (seek_us * TIMER_USEC));

                hdd_audio_seek(&hdd[drive->hdd_num], 0);
                hdd[drive->hdd_num].cur_cylinder = 0;

                dev->cylinder   = 0;
                drive->cylinder = dev->cylinder;
                dev->phase      = WD15_PHASE_DONE;
            }
            break;

        case WD15_PHASE_DONE:
            wd15_finish(dev);
            break;

        default:
            break;
    }
}

static void
wd15_cmd_status(wd15_t *dev)
{
    switch (dev->phase) {
        case WD15_PHASE_START:
            wd_hdc_log("ST506: STATUS\n");
            dev->buff_pos = 0;
            dev->buff_cnt = 4;
            dev->buff[0]  = dev->err_bv | dev->error;
            dev->error    = 0;

            /* Give address of last operation. */
            dev->buff[1] = (dev->drive_sel ? 0x20 : 0) | dev->head;
            dev->buff[2] = ((dev->cylinder & 0x0300) >> 2) | dev->sector;
            dev->buff[3] = (dev->cylinder & 0xff);

            dev->status = WD15_STAT_BSY | WD15_STAT_IO | WD15_STAT_REQ;
            dev->state  = WD15_BUS_OUT;
            dev->phase  = WD15_PHASE_XFER;
            break;

        case WD15_PHASE_BLOCK_DONE:
            wd15_finish(dev);
            break;

        default:
            break;
    }
}

static void
wd15_cmd_format_drive(wd15_t *dev)
{
    wd15_drive_t *drive = &dev->drives[dev->drive_sel];
    off64_t       addr;
    uint32_t      capac;

    switch (dev->phase) {
        case WD15_PHASE_START:
            (void) get_chs(dev, drive);
            wd_hdc_log("ST506: FORMAT_DRIVE(%i) interleave=%i\n",
                       dev->drive_sel, dev->command[4]);
            ui_sb_update_icon_write(SB_HDD | HDD_BUS_MFM, 1);
            wd15_delay(dev);
            dev->phase = WD15_PHASE_XFER;
            break;

        case WD15_PHASE_XFER: /* wrong, but works */
            if (!get_sector(dev, drive, &addr)) {
                ui_sb_update_icon_write(SB_HDD | HDD_BUS_MFM, 0);
                wd15_finish_error(dev, dev->error);
                return;
            }

            /* FIXME: should be drive->capac, not ->spt */
            capac = (drive->tracks - 1) * drive->hpc * drive->spt;
            hdd_image_zero(drive->hdd_num, addr, capac);

            /* Wait 20msec per cylinder. */
            wd15_delay_ms(dev, 20);

            dev->phase = WD15_PHASE_BLOCK_DONE;
            break;

        case WD15_PHASE_BLOCK_DONE:
            ui_sb_update_icon_write(SB_HDD | HDD_BUS_MFM, 0);
            wd15_finish(dev);
            break;

        default:
            break;
    }
}

static void
wd15_cmd_verify(wd15_t *dev)
{
    wd15_drive_t *drive = &dev->drives[dev->drive_sel];
    off64_t       addr;

    switch (dev->phase) {
        case WD15_PHASE_START:
            (void) get_chs(dev, drive);
            wd_hdc_log("ST506: VERIFY(%i, %i/%i/%i, %i)\n",
                       dev->drive_sel, dev->cylinder,
                       dev->head, dev->sector, dev->count);
            ui_sb_update_icon(SB_HDD | HDD_BUS_MFM, 1);
            wd15_delay(dev);
            dev->phase = WD15_PHASE_XFER;
            break;

        case WD15_PHASE_XFER:
            if (dev->count-- == 0) {
                ui_sb_update_icon(SB_HDD | HDD_BUS_MFM, 0);
                wd15_finish(dev);
            }

            if (!get_sector(dev, drive, &addr)) {
                ui_sb_update_icon(SB_HDD | HDD_BUS_MFM, 0);
                wd15_finish_error(dev, dev->error);
                return;
            }

            next_sector(dev, drive);

            wd15_delay(dev);
            break;

        default:
            break;
    }
}

static void
wd15_cmd_format_track(wd15_t *dev)
{
    wd15_drive_t *drive = &dev->drives[dev->drive_sel];

    switch (dev->phase) {
        case WD15_PHASE_START:
            (void) get_chs_format(dev, drive);
            wd_hdc_log("ST506: FORMAT_%sTRACK(%i, %i/%i)\n",
                       (dev->command[0] == WD15_CMD_FORMAT_BAD_TRACK) ? "BAD_" : "",
                       dev->drive_sel, dev->cylinder, dev->head);
            ui_sb_update_icon_write(SB_HDD | HDD_BUS_MFM, 1);
            wd15_delay(dev);
            dev->phase = WD15_PHASE_XFER;
            break;

        case WD15_PHASE_XFER: /* wrong, but works */
            if (!wd15_format_track(dev, drive)) {
                ui_sb_update_icon_write(SB_HDD | HDD_BUS_MFM, 0);
                wd15_finish_error(dev, dev->error);
                return;
            }

            /* Wait 20 msec per cylinder. */
            wd15_delay_ms(dev, 20);

            dev->phase = WD15_PHASE_BLOCK_DONE;
            break;

        case WD15_PHASE_BLOCK_DONE:
            ui_sb_update_icon_write(SB_HDD | HDD_BUS_MFM, 0);
            wd15_finish(dev);
            break;

        default:
            break;
    }
}

static void
wd15_cmd_read(wd15_t *dev)
{
    wd15_drive_t *drive = &dev->drives[dev->drive_sel];
    off64_t       addr;

    switch (dev->phase) {
        case WD15_PHASE_START:
            (void) get_chs(dev, drive);
            wd_hdc_log("ST506: READ(%i, %i/%i/%i, %i)\n",
                       dev->drive_sel, dev->cylinder,
                       dev->head, dev->sector, dev->count);

            if (!get_sector(dev, drive, &addr)) {
                wd15_finish_error(dev, dev->error);
                return;
            }
            ui_sb_update_icon(SB_HDD | HDD_BUS_MFM, 1);

            if (!wd15_read_sector(dev, drive, addr, 0)) {
                wd15_finish_error(dev, dev->error);
                return;
            }
            break;

        case WD15_PHASE_XFER:
            if (!wd15_dma_out(dev, "WD15_CMD_READ")) {
                wd15_finish_error(dev, WD15_ERR_NO_RECOVERY);
                return;
            }
            dma_set_drq(dev->dma, 0);
            wd15_delay(dev);
            dev->state = WD15_BUS_POLL;
            dev->phase = WD15_PHASE_BLOCK_DONE;
            break;

        case WD15_PHASE_BLOCK_DONE:
            if (--dev->count == 0) {
                ui_sb_update_icon(SB_HDD | HDD_BUS_MFM, 0);
                wd15_finish(dev);
                break;
            }

            next_sector(dev, drive);

            if (!get_sector(dev, drive, &addr)) {
                ui_sb_update_icon(SB_HDD | HDD_BUS_MFM, 0);
                wd15_finish_error(dev, dev->error);
                return;
            }

            if (!wd15_read_sector(dev, drive, addr, 1)) {
                ui_sb_update_icon(SB_HDD | HDD_BUS_MFM, 0);
                wd15_finish_error(dev, dev->error);
                return;
            }
            break;

        default:
            break;
    }
}

static void
wd15_cmd_write(wd15_t *dev)
{
    wd15_drive_t *drive = &dev->drives[dev->drive_sel];
    off64_t       addr;

    switch (dev->phase) {
        case WD15_PHASE_START:
            (void) get_chs(dev, drive);
            wd_hdc_log("ST506: WRITE(%i, %i/%i/%i, %i)\n",
                       dev->drive_sel, dev->cylinder,
                       dev->head, dev->sector, dev->count);

            if (!get_sector(dev, drive, &addr)) {
                wd15_finish_error(dev, WD15_ERR_BAD_PARAMETER);
                return;
            }

            ui_sb_update_icon_write(SB_HDD | HDD_BUS_MFM, 1);
            wd15_write_setup(dev, drive, addr, 0);
            break;

        case WD15_PHASE_XFER:
            if (!wd15_dma_in(dev, "WD15_CMD_WRITE")) {
                wd15_finish_error(dev, WD15_ERR_NO_RECOVERY);
                return;
            }

            dma_set_drq(dev->dma, 0);
            wd15_delay(dev);
            dev->state = WD15_BUS_POLL;
            dev->phase = WD15_PHASE_BLOCK_DONE;
            break;

        case WD15_PHASE_BLOCK_DONE:
            if (!get_sector(dev, drive, &addr)) {
                ui_sb_update_icon_write(SB_HDD | HDD_BUS_MFM, 0);
                wd15_finish_error(dev, dev->error);
                return;
            }

            if (!wd15_write_sector(dev, drive, addr)) {
                ui_sb_update_icon_write(SB_HDD | HDD_BUS_MFM, 0);
                wd15_finish_error(dev, dev->error);
                return;
            }

            if (--dev->count == 0) {
                ui_sb_update_icon_write(SB_HDD | HDD_BUS_MFM, 0);
                wd15_finish(dev);
                break;
            }

            next_sector(dev, drive);
            wd15_write_setup(dev, drive, addr, 1);
            break;

        default:
            break;
    }
}

static void
wd15_cmd_seek(wd15_t *dev)
{
    wd15_drive_t *drive = &dev->drives[dev->drive_sel];
    off64_t       addr;
    int           val;

    switch (dev->phase) {
        case WD15_PHASE_START:
            wd_hdc_log("ST506: RECALIBRATE(%i) [%i]\n",
                       dev->drive_sel, drive->present);
            if (!drive->present) {
                wd15_finish_error(dev, dev->nr_err);
            } else {
                val = get_chs(dev, drive);

                if (val) {
                    if (get_sector(dev, drive, &addr)) {
                        double seek_us = hdd_seek_get_time(&hdd[drive->hdd_num], addr, HDD_OP_SEEK, 0, 0.0);
                        timer_advance_u64(&dev->timer, (uint64_t) (seek_us * TIMER_USEC));

                        uint16_t new_cylinder = (uint16_t) dev->cylinder;
                        hdd_audio_seek(&hdd[drive->hdd_num], new_cylinder);
                        hdd[drive->hdd_num].cur_cylinder = new_cylinder;

                        dev->phase = WD15_PHASE_DONE;
                    } else {
                        wd15_finish_error(dev, WD15_ERR_BAD_PARAMETER);
                    }
                } else {
                    wd15_finish_error(dev, WD15_ERR_SEEK_ERROR);
                }
            }
            break;

        case WD15_PHASE_DONE:
            wd15_finish(dev);
            break;

        default:
            break;
    }
}

static void
wd15_cmd_specify(wd15_t *dev)
{
    wd15_drive_t *drive = &dev->drives[dev->drive_sel];

    switch (dev->phase) {
        case WD15_PHASE_START:
            dev->buff_pos = 0;
            dev->buff_cnt = 8;
            dev->status   = WD15_STAT_BSY | WD15_STAT_REQ;
            dev->state    = WD15_BUS_IN;
            dev->phase    = WD15_PHASE_XFER;
            break;

        case WD15_PHASE_BLOCK_DONE:
            drive->cfg_cyl = dev->buff[1] | (dev->buff[0] << 8);
            drive->cfg_hpc = dev->buff[2];
            /* For a 615/4/26 we get 666/2/31 geometry. */
            wd_hdc_log("ST506: drive%i: cyls=%i, heads=%i\n",
                       dev->drive_sel, drive->cfg_cyl, drive->cfg_hpc);
            wd15_finish(dev);
            break;

        default:
            break;
    }
}

static void
wd15_cmd_read_ecc_burst(wd15_t *dev)
{
    switch (dev->phase) {
        case WD15_PHASE_START:
            wd_hdc_log("ST506: READ_ECC_BURST_LEN\n");
            dev->buff_pos = 0;
            dev->buff_cnt = 1;
            dev->buff[0]  = 0; /* 0 bits */
            dev->status   = WD15_STAT_BSY | WD15_STAT_IO | WD15_STAT_REQ;
            dev->state    = WD15_BUS_OUT;
            dev->phase    = WD15_PHASE_XFER;
            break;

        case WD15_PHASE_BLOCK_DONE:
            wd15_finish(dev);
            break;

        default:
            break;
    }
}

static void
wd15_cmd_read_buffer(wd15_t *dev)
{
    switch (dev->phase) {
        case WD15_PHASE_START:
            dev->buff_pos = 0;
            dev->buff_cnt = SECTOR_SIZE;
            wd_hdc_log("ST506: READ_BUFFER (%i)\n",
                       dev->buff_cnt);

            dev->status = WD15_STAT_BSY | WD15_STAT_IO | WD15_STAT_REQ;
            if (dev->irq_dma & WD15_DMA_ENA) {
                wd15_delay(dev);
                dma_set_drq(dev->dma, 1);
            }
            dev->state = WD15_BUS_OUT;
            dev->phase = WD15_PHASE_XFER;
            break;

        case WD15_PHASE_XFER:
            if (!wd15_dma_out(dev, "WD15_CMD_READ_BUFFER")) {
                wd15_finish_error(dev, WD15_ERR_NO_RECOVERY);
                return;
            }

            dma_set_drq(dev->dma, 0);
            wd15_delay(dev);
            dev->state = WD15_BUS_POLL;
            dev->phase = WD15_PHASE_BLOCK_DONE;
            break;

        case WD15_PHASE_BLOCK_DONE:
            wd15_finish(dev);
            break;

        default:
            break;
    }
}

static void
wd15_cmd_write_buffer(wd15_t *dev)
{
    switch (dev->phase) {
        case WD15_PHASE_START:
            dev->buff_pos = 0;
            dev->buff_cnt = SECTOR_SIZE;
            wd_hdc_log("ST506: WRITE_BUFFER (%i)\n",
                       dev->buff_cnt);

            dev->status = WD15_STAT_BSY | WD15_STAT_REQ;
            if (dev->irq_dma & WD15_DMA_ENA) {
                wd15_delay(dev);
                dma_set_drq(dev->dma, 1);
            }
            dev->state = WD15_BUS_IN;
            dev->phase = WD15_PHASE_XFER;
            break;

        case WD15_PHASE_XFER:
            if (!wd15_dma_in(dev, "WD15_CMD_WRITE_BUFFER")) {
                wd15_finish_error(dev, WD15_ERR_NO_RECOVERY);
                return;
            }

            dma_set_drq(dev->dma, 0);
            wd15_delay(dev);
            dev->state = WD15_BUS_POLL;
            dev->phase = WD15_PHASE_BLOCK_DONE;
            break;

        case WD15_PHASE_BLOCK_DONE:
            wd15_finish(dev);
            break;

        default:
            break;
    }
}

static void
wd15_cmd_ram_diag(wd15_t *dev)
{
    wd_hdc_log("ST506: RAM_DIAG\n");
    wd15_finish(dev);
}

static void
wd15_cmd_ctrlr_diag(wd15_t *dev)
{
    wd_hdc_log("ST506: CTRLR_DIAG\n");
    wd15_finish(dev);
}

typedef struct wd15_op_t {
    uint8_t opcode;
    void  (*run)(wd15_t *dev);
} wd15_op_t;

static const wd15_op_t wd15_ops[] = {
    { WD15_CMD_TEST_DRIVE_READY,  wd15_cmd_test_ready  },
    { WD15_CMD_RECALIBRATE,       wd15_cmd_recalibrate },
    { WD15_CMD_STATUS,            wd15_cmd_status      },
    { WD15_CMD_FORMAT_DRIVE,      wd15_cmd_format_drive },
    { WD15_CMD_VERIFY,            wd15_cmd_verify      },
    { WD15_CMD_FORMAT_TRACK,      wd15_cmd_format_track },
    { WD15_CMD_FORMAT_BAD_TRACK,  wd15_cmd_format_track },
    { WD15_CMD_READ,              wd15_cmd_read        },
    { WD15_CMD_WRITE,             wd15_cmd_write       },
    { WD15_CMD_SEEK,              wd15_cmd_seek        },
    { WD15_CMD_SPECIFY,           wd15_cmd_specify     },
    { WD15_CMD_READ_ECC_BURST_LEN, wd15_cmd_read_ecc_burst },
    { WD15_CMD_READ_BUFFER,       wd15_cmd_read_buffer },
    { WD15_CMD_WRITE_BUFFER,      wd15_cmd_write_buffer },
    { WD15_CMD_RAM_DIAGNOSTIC,    wd15_cmd_ram_diag    },
    { WD15_CMD_CTRLR_DIAGNOSTIC,  wd15_cmd_ctrlr_diag  }
};

/* Disks are driven by the WD1010/WD2010 on the boards that carry one;
   everything else runs in the board state machine. */
static int
wd15_on_chip(const wd15_t *dev)
{
    if (dev->wd == NULL)
        return 0;

    switch (dev->command[0]) {
        case WD15_CMD_READ:
        case WD15_CMD_WRITE:
        case WD15_CMD_SEEK:
        case WD15_CMD_RECALIBRATE:
            return 1;
        default:
            return 0;
    }
}

static void
wd15_callback(void *priv)
{
    wd15_t *dev = (wd15_t *) priv;

    /* A command step can arm a timer that outlives the command itself, so a
       tick may arrive while the host is still sending its command block or
       has already read the completion byte. Only act while the host is
       actually waiting on the controller. */
    if (dev->state != WD15_BUS_POLL)
        return;

    /* Get the drive info. Note that the API supports up to 8 drives! */
    dev->drive_sel = (dev->command[1] >> 5) & 0x07;

    /* Preset the completion byte to "No error" and the selected drive. */
    dev->compl = (dev->drive_sel << 5) | WD15_ERR_NONE;

    if (dev->command[0] != WD15_CMD_STATUS)
        dev->err_bv = 0x00;

    if (wd15_on_chip(dev)) {
        wd15_chip_callback(dev);
        return;
    }

    for (size_t i = 0; i < sizeof(wd15_ops) / sizeof(wd15_ops[0]); i++) {
        if (wd15_ops[i].opcode == dev->command[0]) {
            wd15_ops[i].run(dev);
            return;
        }
    }

    wd_hdc_log("ST506: unknown command:\n");
    wd_hdc_log("ST506: %02x %02x %02x %02x %02x %02x\n",
               dev->command[0], dev->command[1], dev->command[2],
               dev->command[3], dev->command[4], dev->command[5]);
    wd15_finish_error(dev, WD15_ERR_BAD_COMMAND);
}

/* ---- port layer ---- */

/* Read from one of the registers. */
static uint8_t
wd15_read(uint16_t port, void *priv)
{
    wd15_t  *dev = (wd15_t *) priv;
    uint8_t ret = 0xff;

    switch (port & 3) {
        case 0: /* read data */
            dev->status &= ~WD15_STAT_IRQ;
            switch (dev->state) {
                case WD15_BUS_COMPLETION:
                    ret         = dev->compl;
                    dev->status = 0x00;
                    dev->state  = WD15_BUS_IDLE;
                    dev->phase  = WD15_PHASE_START;
                    break;

                case WD15_BUS_OUT:
                    ret = dev->xfer_chip ? wd10_read(dev->wd, WD10_REG_DATA)
                                         : dev->buff[dev->buff_pos];
                    dev->buff_pos++;
                    if (dev->buff_pos == dev->buff_cnt) {
                        dev->buff_pos = 0;
                        dev->buff_cnt = 0;
                        dev->status   = WD15_STAT_BSY;
                        dev->state    = WD15_BUS_POLL;
                        if (!dev->xfer_chip)
                            dev->phase = WD15_PHASE_BLOCK_DONE;
                        wd15_hold(dev);
                    }
                    break;

                default:
                    break;
            }
            break;

        case 1: /* read status */
            ret = dev->status;
            if ((dev->irq_dma & WD15_DMA_ENA) && dma_get_drq(dev->dma))
                ret |= WD15_STAT_DRQ;
            break;

        case 2: /* read option jumpers */
            ret = dev->switches;
            break;

        default:
            break;
    }
    wd_hdc_log("ST506: read(%04x) = %02x\n", port, ret);

    return ret;
}

/* Write to one of the registers. */
static void
wd15_write(uint16_t port, uint8_t val, void *priv)
{
    wd15_t *dev = (wd15_t *) priv;

    wd_hdc_log("ST506: write(%04x, %02x)\n", port, val);
    switch (port & 3) {
        case 0: /* write data */
            switch (dev->state) {
                case WD15_BUS_COMMAND: /* command data */
                    /* Write directly to the command buffer to avoid overwriting
                       the data buffer. */
                    dev->command[dev->buff_pos++] = val;
                    if (dev->buff_pos == dev->buff_cnt) {
                        /* We have a new command. */
                        dev->buff_pos = 0;
                        dev->buff_cnt = 0;
                        dev->status   = WD15_STAT_BSY;
                        dev->state    = WD15_BUS_POLL;
                        dev->phase    = WD15_PHASE_START;
                        wd15_hold(dev);
                    }
                    break;

                case WD15_BUS_IN: /* data */
                    if (dev->xfer_chip)
                        wd10_write(dev->wd, WD10_REG_DATA, val);
                    else
                        dev->buff[dev->buff_pos] = val;
                    dev->buff_pos++;
                    if (dev->buff_pos == dev->buff_cnt) {
                        dev->buff_pos = 0;
                        dev->buff_cnt = 0;
                        dev->status   = WD15_STAT_BSY;
                        dev->state    = WD15_BUS_POLL;
                        if (!dev->xfer_chip)
                            dev->phase = WD15_PHASE_BLOCK_DONE;
                        wd15_hold(dev);
                    }
                    break;

                default:
                    break;
            }
            break;

        case 1: /* controller reset */
            dev->status    = 0x00;
            dev->xfer_chip = 0;
            if (dev->wd != NULL)
                wd10_reset(dev->wd);
            break;

        case 2: /* generate controller-select-pulse */
            dev->status    = WD15_STAT_BSY | WD15_STAT_CD | WD15_STAT_REQ;
            dev->buff_pos  = 0;
            dev->buff_cnt  = sizeof(dev->command);
            dev->state     = WD15_BUS_COMMAND;
            dev->xfer_chip = 0;
            break;

        case 3: /* DMA/IRQ enable register */
            dev->irq_dma = val;

            if (!(dev->irq_dma & WD15_DMA_ENA))
                dma_set_drq(dev->dma, 0);

            if (!(dev->irq_dma & WD15_IRQ_ENA)) {
                dev->status &= ~WD15_STAT_IRQ;
                picintc(1 << dev->irq);
            }
            break;

        default:
            break;
    }
}

/* ---- BIOS ROM ---- */

/* Write to the ROM window; the WD boards treat it as read-only. */
static void
wd15_mem_write(uint32_t addr, uint8_t val, void *priv)
{
    wd15_t *dev = (wd15_t *) priv;

    /* Ignore accesses to anything below the configured address,
       needed because of the emulator's 4k mapping granularity. */
    if (addr < dev->bios_addr)
        return;

    (void) val;
}

static uint8_t
wd15_mem_read(uint32_t addr, void *priv)
{
    const wd15_t *dev = (wd15_t *) priv;
    uint8_t         ret;

    /* Ignore accesses to anything below the configured address,
       needed because of the emulator's 4k mapping granularity. */
    if (addr < dev->bios_addr)
        return 0xff;

    addr -= dev->bios_addr;

    if (addr >= 0x002000)
        return 0xff;

    addr = addr & dev->bios_rom.mask;
    ret  = dev->bios_rom.rom[addr];

    return ret;
}

/*
 * Set up and load the ROM BIOS for this controller.
 *
 * The option ROM is mapped as a window over the configured address.
 */
static void
wd15_loadrom(wd15_t *dev, const char *fn)
{
    uint32_t size;
    FILE    *fp;

    if (fn == NULL) {
        wd_hdc_log("ST506: NULL BIOS ROM file pointer!\n");
        return;
    }

    if ((fp = rom_fopen((char *) fn, "rb")) == NULL) {
        wd_hdc_log("ST506: BIOS ROM '%s' not found!\n", fn);
        return;
    }

    /* Initialize the ROM entry. */
    memset(&dev->bios_rom, 0x00, sizeof(rom_t));

    /* Manually load and process the ROM image. */
    (void) fseek(fp, 0L, SEEK_END);
    size = ftell(fp);
    (void) fseek(fp, 0L, SEEK_SET);

    /* Load the ROM data. */
    dev->bios_rom.rom = (uint8_t *) calloc(1, size);
    memset(dev->bios_rom.rom, 0xff, size);
    if (fread(dev->bios_rom.rom, 1, size, fp) != size)
        fatal("ST-506 XT wd15_loadrom(): Error reading data\n");
    (void) fclose(fp);

    /* Set up an address mask for this memory. */
    dev->bios_size     = size;
    dev->bios_rom.mask = (size - 1);

    /* Map this system into the memory map. */
    mem_mapping_add(&dev->bios_rom.mapping, dev->bios_addr, size,
                    wd15_mem_read, NULL, NULL, wd15_mem_write, NULL, NULL,
                    dev->bios_rom.rom, MEM_MAPPING_EXTERNAL, dev);
}

/* ---- images and switches ---- */

static void
wd15_loadhd(wd15_t *dev, int c, int d, UNUSED(const char *fn))
{
    wd15_drive_t *drive = &dev->drives[c];

    if (!hdd_image_load(d)) {
        drive->present = 0;
        return;
    }

    /* Make sure we can do this. */
    /* Allow 31 sectors per track on RLL controllers, for the
       ST225R, which is 667/2/31. */
    if ((hdd[d].spt != dev->spt) && (hdd[d].spt != 31) && (dev->spt != 26)) {
        /*
         * Uh-oh, MFM/RLL mismatch.
         *
         * Although this would be no issue in the code itself,
         * most of the BIOSes were hardwired to whatever their
         * native SPT setting was, so, do not allow this here.
         */
        wd_hdc_log("ST506: drive%i: MFM/RLL mismatch (%i/%i)\n",
                     c, hdd[d].spt, dev->spt);
        hdd_image_close(d);
        drive->present = 0;
        return;
    }

    drive->spt    = (uint8_t) hdd[d].spt;
    drive->hpc    = (uint8_t) hdd[d].hpc;
    drive->tracks = (uint16_t) hdd[d].tracks;

    drive->hdd_num = d;
    drive->present = 1;
}

/* Set the drive type switches from the geometry table. */
static void
set_switches(wd15_t *dev, hd_type_t *hdt, int num)
{
    const wd15_drive_t *drive;
    int            c;
    int            e;

    dev->switches = 0x00;

    for (uint8_t d = 0; d < MFM_NUM; d++) {
        drive = &dev->drives[d];

        if (!drive->present) {
            if (dev->type == WD15_TYPE_WD1002A_WX1_NOBIOS)
                dev->switches |= (0x33 << (d ? 0 : 2));
            continue;
        }

        for (c = 0; c < num; c++) {
            /* Match the drive geometry against the type table. */
            if ((drive->spt == hdt[c].spt) && (drive->hpc == hdt[c].hpc) && (drive->tracks == hdt[c].tracks)) {
                /* Olivetti M24/M240: Move the upper 2 bites up by 2 bits, as the
                   layout is as follows: D0_3 D0_2 D1_3 D1_2 D0_1 D0_0 D1_1 D1_0. */
                if (dev->type == WD15_TYPE_WD1002A_WX1_NOBIOS)
                    e = (c & 0x03) | ((c >> 2) << 4);
                else
                    e = c;
                dev->switches |= (e << (d ? 0 : 2));
                break;
            }
        }

        wd_hdc_log("ST506: ");
        if (c == num)
            wd_hdc_log("*WARNING* drive%i unsupported", d);
        else
            wd_hdc_log("drive%i is type %i", d, c);
        wd_hdc_log(" (%i/%i/%i)\n", drive->tracks, drive->hpc, drive->spt);
    }
}

/* ---- lifecycle ---- */

/* The WD1002/WD1004 boards carry a WD1010 whose transfers are handled by
   the chip model above. The RLL variants are included because the 26 -> 17
   translation happens in their option ROM: the chip only ever sees physical
   CHS. */
static void *
wd15_init(const device_t *info)
{
    const char *fn = NULL;
    wd15_t      *dev;
    int         i;
    int         c;

    dev = (wd15_t *) calloc(1, sizeof(wd15_t));
    dev->type = info->local & 255;

    /* Set defaults for the controller. */
    dev->spt       = WD15_MFM_SECTORS;
    dev->base      = 0x0320;
    dev->irq       = 5;
    dev->dma       = 3;
    dev->bios_addr = 0xc8000;
    dev->nr_err    = WD15_ERR_NOT_READY;

    switch (dev->type) {
        case WD15_TYPE_WDXT_GEN: /* WDXT-GEN (MFM) */
            fn = WDXT_GEN_BIOS_FILE;
            break;

        case WD15_TYPE_WD1002A_WX1: /* Western Digital WD1002A-WX1 (MFM) */
            dev->nr_err = WD15_ERR_NOT_AVAILABLE;
            fn          = WD1002A_WX1_BIOS_FILE;
            /* The switches are read in reverse: 0 = closed, 1 = open.
               Both open means MFM, 17 sectors per track. */
            dev->switches = 0x30; /* autobios */
            dev->base     = device_get_config_hex16("base");
            dev->irq      = device_get_config_int("irq");
            if (dev->irq == 2)
                dev->switches |= 0x80;
            dev->bios_addr = device_get_config_hex20("bios_addr");
            break;

        case WD15_TYPE_WD1002A_WX1_NOBIOS: /* Western Digital WD1002A-WX1 (MFM, No BIOS) */
            /* Supported base addresses: 320h, 324h, 328h, 32Ch. */
            dev->nr_err = WD15_ERR_NOT_AVAILABLE;
            fn          = NULL;
            break;

        case WD15_TYPE_WD1004A_WX1: /* Western Digital WD1004A-WX1 (MFM) */
            dev->nr_err = WD15_ERR_NOT_AVAILABLE;
            fn          = WD1004A_WX1_BIOS_FILE;
            /* The switches are read in reverse: 0 = closed, 1 = open.
               Both open means MFM, 17 sectors per track. */
            dev->switches = 0x30; /* autobios */
            dev->base     = device_get_config_hex16("base");
            dev->irq      = device_get_config_int("irq");
            if (dev->irq == 2)
                dev->switches |= 0x80;
            dev->bios_addr = device_get_config_hex20("bios_addr");
            break;

        case WD15_TYPE_WD1002A_27X: /* Western Digital WD1002A-27X (RLL) */
            dev->nr_err = WD15_ERR_NOT_AVAILABLE;
            fn          = WD1002A_27X_BIOS_FILE;
            /* The switches are read in reverse: 0 = closed, 1 = open.
               Both closed means translate 26 sectors per track to 17,
               SW6 closed, SW5 open means 26 sectors per track. */
            dev->switches = device_get_config_int("translate") ? 0x00 : 0x10; /* autobios */
            dev->spt      = WD15_RLL_SECTORS;
            dev->base     = device_get_config_hex16("base");
            dev->irq      = device_get_config_int("irq");
            if (dev->irq == 2)
                dev->switches |= 0x80;
            dev->bios_addr = device_get_config_hex20("bios_addr");
            break;

        case WD15_TYPE_WD1004_27X: /* Western Digital WD1004-27X (RLL) */
            dev->nr_err = WD15_ERR_NOT_AVAILABLE;
            fn          = WD1004_27X_BIOS_FILE;
            /* The switches are read in reverse: 0 = closed, 1 = open.
               Both closed means translate 26 sectors per track to 17,
               SW6 closed, SW5 open means 26 sectors per track. */
            dev->switches = device_get_config_int("translate") ? 0x00 : 0x10; /* autobios */
            dev->spt      = WD15_RLL_SECTORS;
            dev->base     = device_get_config_hex16("base");
            dev->irq      = device_get_config_int("irq");
            if (dev->irq == 2)
                dev->switches |= 0x80;
            dev->bios_addr = device_get_config_hex20("bios_addr");
            break;

        case WD15_TYPE_WD1004A_27X: /* Western Digital WD1004A-27X (RLL) */
            dev->nr_err = WD15_ERR_NOT_AVAILABLE;
            fn          = WD1004A_27X_BIOS_FILE;
            /* The switches are read in reverse: 0 = closed, 1 = open.
               Both closed means translate 26 sectors per track to 17,
               SW6 closed, SW5 open means 26 sectors per track. */
            dev->switches = device_get_config_int("translate") ? 0x00 : 0x10; /* autobios */
            dev->spt      = WD15_RLL_SECTORS;
            dev->base     = device_get_config_hex16("base");
            dev->irq      = device_get_config_int("irq");
            if (dev->irq == 2)
                dev->switches |= 0x80;
            dev->bios_addr = device_get_config_hex20("bios_addr");
            break;

        default:
            break;
    }

    /* Load the ROM BIOS. */
    wd15_loadrom(dev, fn);

    /* Set up the I/O region. */
    io_sethandler(dev->base, 4,
                  wd15_read, NULL, NULL, wd15_write, NULL, NULL, dev);

    /* Add the timer. */
    timer_add(&dev->timer, wd15_callback, dev, 0);

    wd_hdc_log("ST506: %s (I/O=%03X, IRQ=%i, DMA=%i, BIOS @0x%06lX, size %lu)\n",
                 info->name, dev->base, dev->irq, dev->dma, dev->bios_addr, dev->bios_size);

    /* Load any drives configured for us. */
    wd_hdc_log("ST506: looking for disks...\n");
    for (c = 0, i = 0; i < HDD_NUM; i++) {
        if ((hdd[i].bus_type == HDD_BUS_MFM) && (hdd[i].mfm_channel < MFM_NUM)) {
            wd_hdc_log("ST506: disk '%s' on channel %i\n",
                         hdd[i].fn, hdd[i].mfm_channel);
            wd15_loadhd(dev, hdd[i].mfm_channel, i, hdd[i].fn);

            if (++c > MFM_NUM)
                break;
        }
    }
    wd_hdc_log("ST506: %i disks loaded.\n", c);

    if (dev->type == WD15_TYPE_WD1002A_WX1_NOBIOS)
        set_switches(dev, (hd_type_t *) hd_types_olivetti, 16);

    /* Initial "active" drive parameters. */
    for (c = 0; c < MFM_NUM; c++) {
        dev->drives[c].cfg_cyl = dev->drives[c].tracks;
        dev->drives[c].cfg_hpc = dev->drives[c].hpc;
        dev->drives[c].cfg_spt = dev->drives[c].spt;
    }

    /* Every board here carries a WD1010, so the chip is always present. */
    {
        wd10_config_t wcfg;
        int           ok = 1;

        memset(&wcfg, 0, sizeof(wcfg));
        wcfg.variant = 0; /* WD1002 series uses the WD1010 */
        wcfg.intrq   = NULL;
        wcfg.priv    = NULL;
        wcfg.units   = MFM_NUM;

        for (int d = 0; d < MFM_NUM; d++) {
            wcfg.unit[d].hdd_num = -1;

            if (!dev->drives[d].present)
                continue;

            if (dev->drives[d].hpc > 16) {
                wd_hdc_log("ST506: drive%i has too many heads for HS3 (%i)\n",
                             d, dev->drives[d].hpc);
                ok = 0;
            }

            wcfg.unit[d].hdd_num = dev->drives[d].hdd_num;
            wcfg.unit[d].spt     = dev->drives[d].spt;
            wcfg.unit[d].hpc     = dev->drives[d].hpc;
            wcfg.unit[d].tracks  = dev->drives[d].tracks;
        }

        if (ok)
            dev->wd = wd10_create(&wcfg);
    }

    return dev;
}

static void
wd15_close(void *priv)
{
    wd15_t         *dev = (wd15_t *) priv;
    const wd15_drive_t *drive;

    if (dev->wd != NULL)
        wd10_destroy(dev->wd);

    for (uint8_t d = 0; d < MFM_NUM; d++) {
        drive = &dev->drives[d];

        hdd_image_close(drive->hdd_num);
    }

    if (dev->bios_rom.rom != NULL) {
        free(dev->bios_rom.rom);
        dev->bios_rom.rom = NULL;
    }

    free(dev);
}


/* ---- device availability ---- */

static int
wdxt_available(void)
{
    return (rom_present(WDXT_GEN_BIOS_FILE));
}


static int
wd1002a_wx1_available(void)
{
    return (rom_present(WD1002A_WX1_BIOS_FILE));
}

static int
wd1002a_27x_available(void)
{
    return (rom_present(WD1002A_27X_BIOS_FILE));
}

static int
wd1004a_wx1_available(void)
{
    return (rom_present(WD1004A_WX1_BIOS_FILE));
}

static int
wd1004_27x_available(void)
{
    return (rom_present(WD1004_27X_BIOS_FILE));
}

static int
wd1004a_27x_available(void)
{
    return (rom_present(WD1004A_27X_BIOS_FILE));
}

/* ---- device configuration ---- */

static const device_config_t wd_config[] = {
    {
        .name           = "bios_addr",
        .description    = "BIOS address",
        .type           = CONFIG_HEX20,
        .default_string = NULL,
        .default_int    = 0xc8000,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "Disabled", .value = 0x00000 },
            { .description = "C800H",    .value = 0xc8000 },
            { .description = ""                           }
        },
        .bios           = { { 0 } }
    },
    {
        .name           = "base",
        .description    = "Address",
        .type           = CONFIG_HEX16,
        .default_string = NULL,
        .default_int    = 0x0320,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "320H", .value = 0x0320 },
            { .description = "324H", .value = 0x0324 },
            { .description = ""                      }
        },
        .bios           = { { 0 } }
    },
    {
        .name           = "irq",
        .description    = "IRQ",
        .type           = CONFIG_SELECTION,
        .default_string = NULL,
        .default_int    = 5,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "IRQ 2", .value = 2 },
            { .description = "IRQ 5", .value = 5 },
            { .description = ""                  }
        },
        .bios           = { { 0 } }
    },
    { .name = "", .description = "", .type = CONFIG_END }
};

static const device_config_t wd_nobios_config[] = {
    {
        .name           = "base",
        .description    = "Address",
        .type           = CONFIG_HEX16,
        .default_string = NULL,
        .default_int    = 0x0320,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "320H", .value = 0x0320 },
            { .description = "324H", .value = 0x0324 },
            { .description = ""                      }
        },
        .bios           = { { 0 } }
    },
    {
        .name           = "irq",
        .description    = "IRQ",
        .type           = CONFIG_SELECTION,
        .default_string = NULL,
        .default_int    = 5,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "IRQ 2", .value = 2 },
            { .description = "IRQ 5", .value = 5 },
            { .description = ""                  }
        },
        .bios           = { { 0 } }
    },
    { .name = "", .description = "", .type = CONFIG_END }
};

static const device_config_t wd_rll_config[] = {
    {
        .name           = "bios_addr",
        .description    = "BIOS address",
        .type           = CONFIG_HEX20,
        .default_string = NULL,
        .default_int    = 0xc8000,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "Disabled", .value = 0x00000 },
            { .description = "C800H",    .value = 0xc8000 },
            { .description = ""                           }
        },
        .bios           = { { 0 } }
    },
    {
        .name           = "base",
        .description    = "Address",
        .type           = CONFIG_HEX16,
        .default_string = NULL,
        .default_int    = 0x0320,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "320H", .value = 0x0320 },
            { .description = "324H", .value = 0x0324 },
            { .description = ""                      }
        },
        .bios           = { { 0 } }
    },
    {
        .name           = "irq",
        .description    = "IRQ",
        .type           = CONFIG_SELECTION,
        .default_string = NULL,
        .default_int    = 5,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "IRQ 2", .value = 2 },
            { .description = "IRQ 5", .value = 5 },
            { .description = ""                  }
        },
        .bios           = { { 0 } }
    },
    {
        .name           = "translate",
        .description    = "Translate 26 -> 17",
        .type           = CONFIG_SELECTION,
        .default_string = NULL,
        .default_int    = 0,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "Off", .value = 0 },
            { .description = "On",  .value = 1 },
            { .description = ""                }
        },
        .bios           = { { 0 } }
    },
    { .name = "", .description = "", .type = CONFIG_END }
};

static const device_config_t wd1004a_config[] = {
    {
        .name           = "bios_addr",
        .description    = "BIOS address",
        .type           = CONFIG_HEX20,
        .default_string = NULL,
        .default_int    = 0xc8000,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "Disabled", .value = 0x00000 },
            { .description = "C800H",    .value = 0xc8000 },
            { .description = ""                           }
        },
        .bios           = { { 0 } }
    },
    {
        .name           = "base",
        .description    = "Address",
        .type           = CONFIG_HEX16,
        .default_string = NULL,
        .default_int    = 0x0320,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "320H", .value = 0x0320 },
            { .description = "324H", .value = 0x0324 },
            { .description = ""                      }
        },
        .bios           = { { 0 } }
    },
    {
        .name           = "irq",
        .description    = "IRQ",
        .type           = CONFIG_SELECTION,
        .default_string = NULL,
        .default_int    = 5,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "IRQ 2", .value = 2 },
            { .description = "IRQ 5", .value = 5 },
            { .description = ""                  }
        },
        .bios           = { { 0 } }
    },
    { .name = "", .description = "", .type = CONFIG_END }
};

static const device_config_t wd1004_rll_config[] = {
    {
        .name           = "bios_addr",
        .description    = "BIOS address",
        .type           = CONFIG_HEX20,
        .default_string = NULL,
        .default_int    = 0xc8000,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "Disabled", .value = 0x00000 },
            { .description = "C800H",    .value = 0xc8000 },
            { .description = "CA00H",    .value = 0xca000 },
            { .description = "CC00H",    .value = 0xcc000 },
            { .description = "CE00H",    .value = 0xce000 },
            { .description = ""                           }
        },
        .bios           = { { 0 } }
    },
    {
        .name           = "base",
        .description    = "Address",
        .type           = CONFIG_HEX16,
        .default_string = NULL,
        .default_int    = 0x0320,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "320H", .value = 0x0320 },
            { .description = "324H", .value = 0x0324 },
            { .description = "328H", .value = 0x0328 },
            { .description = "32CH", .value = 0x032c },
            { .description = ""                      }
        },
        .bios           = { { 0 } }
    },
    {
        .name           = "irq",
        .description    = "IRQ",
        .type           = CONFIG_SELECTION,
        .default_string = NULL,
        .default_int    = 5,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "IRQ 2", .value = 2 },
            { .description = "IRQ 5", .value = 5 },
            { .description = ""                  }
        },
        .bios           = { { 0 } }
    },
    {
        .name           = "translate",
        .description    = "Translate 26 -> 17",
        .type           = CONFIG_SELECTION,
        .default_string = NULL,
        .default_int    = 0,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "Off", .value = 0 },
            { .description = "On",  .value = 1 },
            { .description = ""                }
        },
        .bios           = { { 0 } }
    },
    { .name = "", .description = "", .type = CONFIG_END }
};

/* ---- devices ---- */

const device_t st506_xt_wdxt_gen_device = {
    .name          = "WDXT-GEN (MFM)",
    .internal_name = "st506_xt_gen",
    .flags         = DEVICE_ISA,
    .local         = (HDD_BUS_MFM << 8) | WD15_TYPE_WDXT_GEN,
    .init          = wd15_init,
    .close         = wd15_close,
    .reset         = NULL,
    .available     = wdxt_available,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = NULL
};


const device_t st506_xt_wd1002a_wx1_device = {
    .name          = "WD1002A-WX1 (MFM)",
    .internal_name = "st506_xt_wd1002a_wx1",
    .flags         = DEVICE_ISA,
    .local         = (HDD_BUS_MFM << 8) | WD15_TYPE_WD1002A_WX1,
    .init          = wd15_init,
    .close         = wd15_close,
    .reset         = NULL,
    .available     = wd1002a_wx1_available,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = wd_config
};

const device_t st506_xt_wd1002a_wx1_nobios_device = {
    .name          = "WD1002A-WX1 (MFM) (No BIOS)",
    .internal_name = "st506_xt_wd1002a_wx1",
    .flags         = DEVICE_ISA,
    .local         = (HDD_BUS_MFM << 8) | WD15_TYPE_WD1002A_WX1_NOBIOS,
    .init          = wd15_init,
    .close         = wd15_close,
    .reset         = NULL,
    .available     = wd1002a_wx1_available,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = wd_nobios_config
};

const device_t st506_xt_wd1002a_27x_device = {
    .name          = "WD1002A-27X (RLL)",
    .internal_name = "st506_xt_wd1002a_27x",
    .flags         = DEVICE_ISA,
    .local         = (HDD_BUS_MFM << 8) | WD15_TYPE_WD1002A_27X,
    .init          = wd15_init,
    .close         = wd15_close,
    .reset         = NULL,
    .available     = wd1002a_27x_available,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = wd_rll_config
};

const device_t st506_xt_wd1004a_wx1_device = {
    .name          = "WD1004A-WX1 (MFM)",
    .internal_name = "st506_xt_wd1004a_wx1",
    .flags         = DEVICE_ISA,
    .local         = (HDD_BUS_MFM << 8) | WD15_TYPE_WD1004A_WX1,
    .init          = wd15_init,
    .close         = wd15_close,
    .reset         = NULL,
    .available     = wd1004a_wx1_available,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = wd1004a_config
};

const device_t st506_xt_wd1004_27x_device = {
    .name          = "WD1004-27X (RLL)",
    .internal_name = "st506_xt_wd1004_27x",
    .flags         = DEVICE_ISA,
    .local         = (HDD_BUS_MFM << 8) | WD15_TYPE_WD1004_27X,
    .init          = wd15_init,
    .close         = wd15_close,
    .reset         = NULL,
    .available     = wd1004_27x_available,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = wd1004_rll_config
};

const device_t st506_xt_wd1004a_27x_device = {
    .name          = "WD1004a-27X (RLL)",
    .internal_name = "st506_xt_wd1004a_27x",
    .flags         = DEVICE_ISA,
    .local         = (HDD_BUS_MFM << 8) | WD15_TYPE_WD1004A_27X,
    .init          = wd15_init,
    .close         = wd15_close,
    .reset         = NULL,
    .available     = wd1004a_27x_available,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = wd_rll_config
};

