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
 *          64 to 256 KB of RAM in 32 KB banks and 32 KB of display RAM driven
 *          by a graphics coprocessor.  Two 8042s (system and sound
 *          controllers) and an 8749 keyboard scanner share the board with the
 *          CPU, and the CPU reaches them through mailbox ports rather than
 *          chip registers.
 *
 * Authors: WNT50
 *
 *          Copyright 2026 WNT50.
 */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#define HAVE_STDARG_H
#include <86box/86box.h>
#include <86box/timer.h>
#include <86box/device.h>
#include <86box/dma.h>
#include <86box/fdc.h>
#include <86box/i8018x.h>
#include <86box/io.h>
#include <86box/keyboard.h>
#include <86box/mem.h>
#include <86box/machine.h>
#include <86box/nvr.h>
#include <86box/rom.h>
#include <86box/plat_unused.h>
#include <86box/upi42.h>

/* Two 16 KB EPROMs on the 16-bit bus: U60 drives the even (low) byte lane
   and U59 the odd (high) lane, and the CPU sees them interleaved at F8000h. */
#define MIND_BIOS_EVEN    "roms/machines/mindset/mindset_u60_1.7_lo.bin"
#define MIND_BIOS_ODD     "roms/machines/mindset/mindset_u59_1.7_hi.bin"
#define MIND_BIOS_ADDR    0x000f8000
#define MIND_BIOS_SIZE    0x8000

/* Channel 1 of the 80186's own DMA unit moves the floppy's sector bytes from
   the controller's data port into memory. */
#define MIND_FDC_DMA_CH   1

/* The display is a device of its own: it owns the display RAM and drives the
   two interrupt lines the 80186's ICU answers. */
extern void mindset_video_set_irq(void (*cb)(void *priv, int line, int level), void *priv);

/* The keyboard's 8749 scans the matrix and shifts its scan codes to the
   system controller over a single wire: U5 P2.6 to U17 T0. */
extern const device_t kbc_mindset_i8749_device;
extern int            kbc_mindset_i8749_t0(void);
extern void           kbc_mindset_i8749_advance(uint32_t cycles);
extern int            kbc_mind_mcs48_key(int row, uint16_t bit, int pressed);

/* The system controller keeps a 256-byte register file that the BIOS reaches
   through an index port and a data port; the sound controller is wired the
   same way.  The values below are what the firmware answers on the board. */
typedef struct {
    uint8_t idx;         /* register index latched from the index port */
    uint8_t regs[256];
} mind_mailbox_t;

static struct i8018x_pcb_t *mind_pcb;
static mind_mailbox_t       mind_sys;
static uint8_t              mind_sys_sts; /* status byte the controller reports */
static pc_timer_t           mind_rtc_timer;

/* Releases the board's floppy-completion latch; the system controller reports
   it as register 2 bit 0 through its T1 pin. */
static void mind_fdc_complete_ack(void);

/* The 8272's interrupt lands on two latches at once.  The board's latch holds
   the ICU's INT0 level and is cleared by the ack port read (805Ch); the
   controller keeps its own, reported as register 2 bit 0 over the T1 pin and
   cleared when the BIOS reads that register.  The BIOS's reset flow reads the
   ack port before it looks at register 2, so merging the two loses the
   completion before it is seen. */
static int mind_fdc_latched;   /* board latch: the ICU's INT0 level */
static int mind_fdc_done;      /* controller latch: register 2 bit 0, on T1 */
static int mind_fdc_data_cmd;  /* a media command is on the 8272 */

/* The real system controller: U17 runs the mailbox protocol itself, with the
   register file living in its internal RAM (register N = RAM 20h+N, which the
   firmware builds with an ADD A,#20 before every indexed access).  With the
   firmware image in place the ports below feed the core, and mind_mcu stays
   NULL when there is no dump so the static register file keeps answering. */
#define MIND_SYSMCU_ROM      "roms/machines/mindset/mindset_u17_253002.bin"
#define MIND_SYSMCU_ROM_SIZE 2048
#define MIND_SYSMCU_RAM_OFF  0x20 /* register N lives at RAM 20h+N */
#define MIND_SYSMCU_REG_BASE 0x82 /* the clock block, up to 88h */
#define MIND_SYSMCU_REG_END  0x88
#define MIND_SYSMCU_KBD_REG  0x8c

static upi42_t *mind_mcu;
static uint8_t  mind_mcu_rom[MIND_SYSMCU_ROM_SIZE];
static uint64_t mind_mcu_tsc; /* emulated time the firmware has been run to */
static uint32_t mind_mcu_acc; /* fractional machine cycles it is owed */
static int      mind_mcu_irq; /* the firmware's INT pin, the other driver of INT3 */
static int      mind_mcu_p27; /* P2.7: the firmware drives INT3 low to signal */

/* The controller runs on its own crystal: the part MAME reports works out to
   7159091 Hz / 15, or 477272.7 machine cycles per second.  The firmware is
   advanced on demand rather than by a periodic timer: the BIOS polls the
   mailbox within microseconds of posting a command, so a tick coarse enough
   to be cheap makes the controller look slow to the BIOS, while one fine
   enough to look right costs more than the emulation itself. */
#define MIND_MCU_CYC_PER_US 21 /* 477272.7 cycles/s = 21/44 machine cycle per us */
#define MIND_MCU_US_PER_CYC 44

/* One advancement slice.  The keyboard scanner delivers its bytes 4 ms
   apart, and the BIOS has to run its INT3 -> int 9 -> register 8Ch chain
   between two of them; the controller's byte register is a single byte that
   the next frame overwrites.  Advancing the controller pair at most one
   slice per call, with a timer carrying on the rest on the emulated clock,
   keeps those gaps real for the host instead of handing it a burst of bytes
   that overwrite each other. */
#define MIND_MCU_SLICE_US 500

/* The pair is advanced from mailbox accesses, the one-second tick and this
   timer, whichever sees emulated time pass first. */
static pc_timer_t mind_mcu_timer;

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

/* The display leaves two separate lines: INT1 is vertical blank, held as a
   level, and INT2 the scan-line compare, a short pulse.  Merging them makes
   the BIOS read back the control word at the wrong moment and its display
   self-test fails. */
static void
mind_display_irq(UNUSED(void *priv), int line, int level)
{
    if (mind_pcb != NULL)
        i8018x_pcb_icu_int(mind_pcb, line, level);
}

static void
mind_mcu_reset(void)
{
    time_t     now;
    struct tm *tm;
    int        yr;
    int        i;

    memset(&mind_sys, 0x00, sizeof(mind_sys));

    mind_sys.regs[0x00] = 0xbf; /* POST control byte */
    mind_sys.regs[0x01] = 0x7b; /* configuration byte */
    mind_sys.regs[0x81] = 0x01;

    /* The clock block starts on the host's time.  The BIOS overwrites it
       with 1980-01-01 00:00:00 on every POST (the real board has no
       battery), so this only shows through when that does not happen;
       the year stays inside 1980-1999 either way, the range the BIOS's
       own defaults and MS-DOS 2.11 accept. */
    now = time(NULL);
    tm  = localtime(&now);
    yr  = tm->tm_year + 1900;
    if (yr < 1980)
        yr = 1980;
    else if (yr > 1999)
        yr = 1980 + ((yr - 1980) % 20);

    mind_sys.regs[0x82] = (uint8_t) tm->tm_sec;
    mind_sys.regs[0x83] = (uint8_t) tm->tm_min;
    mind_sys.regs[0x84] = (uint8_t) tm->tm_hour;
    mind_sys.regs[0x85] = 0x01; /* read and written by the BIOS, meaning unconfirmed */
    mind_sys.regs[0x86] = (uint8_t) tm->tm_mday;
    mind_sys.regs[0x87] = (uint8_t) (tm->tm_mon + 1);
    mind_sys.regs[0x88] = (uint8_t) (yr - 1900);

    for (i = 0x89; i <= 0x8b; i++)
        mind_sys.regs[i] = 0x01;

    /* Register 9Dh is the stored configuration: bit 5 says one exists, bit 6
       marks it as saved by the setup screen.  Without bit 5 the BIOS takes the
       "no configuration" path and never programs the text-mode control word. */
    mind_sys.regs[0x9d] = 0x34;
    mind_sys.regs[0x9e] = 0x01; /* monitor type */

    mind_sys_sts = 0x00;
}

static int
mind_sysmcu_load(void)
{
    FILE *fp = rom_fopen(MIND_SYSMCU_ROM, "rb");

    if (fp == NULL)
        return 0;

    if (fread(mind_mcu_rom, 1, sizeof(mind_mcu_rom), fp) != sizeof(mind_mcu_rom)) {
        fclose(fp);
        return 0;
    }

    fclose(fp);
    return 1;
}

/* T0 is the keyboard scanner's serial line: the keyboard's 8749 drives it
   through P2.6, holding it low while it is idle and sending each byte as a
   low start bit, eight data bits and an even parity stop bit.  The firmware's
   100h main loop and its 27Ah interrupt entry both branch on the pin, running
   the keyboard receiver (200h) while it is high and the host mailbox (278h)
   while it is low.  Without the keyboard image the pin stays low, so the
   mailbox is always reachable and the host keyboard path below answers
   register 8Ch. */
static int
mind_mcu_t0_in(UNUSED(void *priv))
{
    return kbc_mindset_i8749_t0();
}

/* T1 carries the controller's own completion latch.  The firmware answers a
   read of register 2 with this pin (02A5h-02AAh), which is how the BIOS's
   floppy interrupt handler learns that the controller finished the operation. */
static int
mind_mcu_t1_in(UNUSED(void *priv))
{
    return mind_fdc_done;
}

/* The controller's INT3 output is P2.7, active low: the firmware clears it
   when a byte is waiting for the host and sets it again once the host has
   acknowledged.  A keyboard byte of our own and the firmware's INT pin are
   requests on the same line, so they all feed the ICU level. */
static void
mind_mcu_update_int3(void)
{
    int level = mind_mcu_p27 || mind_mcu_irq || mind_kbd_ready;

    if (mind_pcb != NULL)
        i8018x_pcb_icu_int(mind_pcb, 3, level);
}

/* The firmware's INT pin output feeds the board's INT3 line.  A keyboard byte
   waiting for the BIOS is a request of our own on the same line: the firmware
   has no idea it is there, and it drops its own level as it retires its
   interrupts, so the line has to stay up until the byte has been taken. */
static void
mind_mcu_irq_out(UNUSED(void *priv), int level)
{
    mind_mcu_irq = level;
    mind_mcu_update_int3();
}

/* The firmware's P2 carries the three front LEDs in bits 0-2 and the module
   sockets' mode in bit 6: low puts every socket's window into its ID mode,
   high gives them back to the modules.  Bit 7 is the INT3 line, driven low
   while the firmware has something for the host.  The BIOS sets and clears
   bit 6 around its scan for installed modules. */
static void
mind_mcu_port_out(UNUSED(void *priv), int port, uint8_t val)
{
    if (port != 2)
        return;

    mindset_snd_window_id(!(val & 0x40));

    if (mind_mcu_p27 != !(val & 0x80)) {
        mind_mcu_p27 = !(val & 0x80);
        mind_mcu_update_int3();
    }
}

static const upi42_hooks mind_mcu_hooks = {
    .t0_in    = mind_mcu_t0_in, /* held low: external interrupts are mailbox ones */
    .t1_in    = mind_mcu_t1_in, /* the board's floppy-completion latch */
    .p1_in    = NULL,
    .p2_in    = NULL,
    .port_out = mind_mcu_port_out,
    .irq_out  = mind_mcu_irq_out
};

/* Run the firmware up to the current emulated time.  Every mailbox access and
   the one-second tick call this, so the controller answers the moment the CPU
   looks at it while the host only pays for the accesses that happen. */
/* The firmware's reset fills its whole register file with 1s (048h-04Fh), which
   clears the "a configuration is stored" flag the BIOS looks for in register
   9Dh (RAM 3Dh, bit 5); without it the BIOS drops into its setup screen and
   never boots.  Put the board's default configuration back whenever the flag
   is clear - a configuration the user saved in setup sets the flag, so that one
   survives (and the NVR file keeps it across restarts). */
static int mind_clock_pending; /* seed the clock once the firmware has started */

static void mind_clock_sync(void);

static void
mind_mcu_ensure_config(void)
{
    if (upi42_get_ram(mind_mcu, (uint8_t) (MIND_SYSMCU_RAM_OFF + 0x9D)) & 0x20)
        return;

    upi42_set_ram(mind_mcu, (uint8_t) (MIND_SYSMCU_RAM_OFF + 0x9D), 0x34);
    upi42_set_ram(mind_mcu, (uint8_t) (MIND_SYSMCU_RAM_OFF + 0x9E), 0x01);
}

static void
mind_mcu_poll(void)
{
    uint64_t delta;
    uint32_t cycles;

    if (mind_mcu == NULL)
        return;

    delta = tsc - mind_mcu_tsc;
    if (delta > MIND_MCU_SLICE_US)
        delta = MIND_MCU_SLICE_US;

    mind_mcu_tsc += delta;

    mind_mcu_acc += (uint32_t) (delta * MIND_MCU_CYC_PER_US);
    cycles = mind_mcu_acc / MIND_MCU_US_PER_CYC;
    mind_mcu_acc %= MIND_MCU_US_PER_CYC;

    if (cycles > 0) {
        /* The keyboard scanner shares this timeline: its transmit line is
           sampled by the controller on every instruction, so the scanner is
           advanced by the same span after each step instead of running the
           controller in one batch and freezing the wire for the whole gap. */
        while (cycles > 0) {
            int cost = upi42_step(mind_mcu);

            if (cost <= 0)
                break;

            kbc_mindset_i8749_advance((uint32_t) cost);

            if ((uint32_t) cost >= cycles)
                break;

            cycles -= (uint32_t) cost;
        }

        mind_mcu_ensure_config();

        if (mind_clock_pending) {
            mind_clock_pending = 0;
            mind_clock_sync();
        }
    }

    /* Emulated time is still waiting: keep slicing from the timer. */
    if (tsc - mind_mcu_tsc >= MIND_MCU_SLICE_US)
        timer_set_delay_u64(&mind_mcu_timer, MIND_MCU_SLICE_US * TIMER_USEC);
    else
        timer_disable(&mind_mcu_timer);
}

static void
mind_mcu_tick(UNUSED(void *priv))
{
    mind_mcu_poll();
}

/* The clock lives in the controller's register file as plain binary:
   82h/83h/84h are the seconds, minutes and hours and 86h/87h/88h the day,
   month and year counted from 1900, so the BIOS's own 1980-01-01 00:00:00
   default is 01h, 01h, 50h.  The BIOS reads the first three at F800:1481
   and the CLOCK$ driver passes them straight to MS-DOS, which prints what
   the bytes hold; its set path writes the date back the same way.  The
   firmware counts the same fields at internal RAM 03h/04h/05h.

   The register file is CMOS on the real board: it keeps the clock and the
   stored configuration for as long as the machine has power.  It is saved
   to the machine's NVR file with the host time it was taken at, so a
   restart picks the clock up where it was left, the way it does across a
   soft power cycle. */

/* Battery-backed state: magic, the host time of the snapshot, then the
   controller's 256-byte register file. */
#define MIND_NVR_MAGIC  "MND1"
#define MIND_NVR_REGOFF 12
#define MIND_NVR_SIZE   (MIND_NVR_REGOFF + 256)

static nvr_t mind_nvr;

static void
mind_nvr_put_i64(uint8_t *p, int64_t val)
{
    for (int i = 0; i < 8; i++)
        p[i] = (uint8_t) (val >> (i << 3));
}

static int64_t
mind_nvr_get_i64(const uint8_t *p)
{
    int64_t val = 0;

    for (int i = 7; i >= 0; i--)
        val = (val << 8) | p[i];

    return val;
}

/* Copy the register file into the NVR area and mark it dirty; the main
   loop writes it out within a couple of seconds and on exit.  With the
   real firmware running, the register file lives in the core's RAM. */
static void
mind_nvr_snapshot(void)
{
    if (mind_mcu != NULL) {
        for (int i = 0; i < 256; i++)
            mind_nvr.regs[MIND_NVR_REGOFF + i] = upi42_get_ram(mind_mcu, (uint8_t) i);
    } else
        memcpy(&mind_nvr.regs[MIND_NVR_REGOFF], mind_sys.regs, sizeof(mind_sys.regs));

    memcpy(mind_nvr.regs, MIND_NVR_MAGIC, 4);
    mind_nvr_put_i64(&mind_nvr.regs[4], (int64_t) time(NULL));

    nvr_dosave = 1;
}

/* Move the clock forward by one second, carrying through the calendar.
   The year wraps inside 1980-1999, the range the BIOS's own defaults and
   MS-DOS 2.11 accept.  The fields live in the core's RAM with the firmware
   running; the static file mirrors them so the HLE fallback and the BIOS's
   word accesses keep working either way. */
static uint8_t
mind_clock_reg_get(uint8_t idx)
{
    if (mind_mcu != NULL)
        return upi42_get_ram(mind_mcu, (uint8_t) (MIND_SYSMCU_RAM_OFF + idx));

    return mind_sys.regs[idx];
}

static void
mind_clock_reg_set(uint8_t idx, uint8_t val)
{
    mind_sys.regs[idx] = val;

    if (mind_mcu != NULL)
        upi42_set_ram(mind_mcu, (uint8_t) (MIND_SYSMCU_RAM_OFF + idx), val);
}

static void
mind_clock_advance(int seconds)
{
    static const uint8_t mdays[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
    int      sec = mind_clock_reg_get(0x82);
    int      min = mind_clock_reg_get(0x83);
    int      hr  = mind_clock_reg_get(0x84);
    int      day = mind_clock_reg_get(0x86);
    int      mon = mind_clock_reg_get(0x87);
    int      yr  = 1900 + mind_clock_reg_get(0x88);

    while (seconds-- > 0) {
        if (++sec < 60)
            continue;

        sec = 0;

        if (++min < 60)
            continue;

        min = 0;

        if (++hr < 24)
            continue;

        hr = 0;

        int len = mdays[(mon >= 1 && mon <= 12) ? (mon - 1) : 0];
        if ((mon == 2) && ((yr % 4) == 0))
            len = 29;

        if (++day <= len)
            continue;

        day = 1;

        if (++mon <= 12)
            continue;

        mon = 1;

        if (++yr > 1999)
            yr = 1980;
    }

    mind_clock_reg_set(0x82, (uint8_t) sec);
    mind_clock_reg_set(0x83, (uint8_t) min);
    mind_clock_reg_set(0x84, (uint8_t) hr);
    mind_clock_reg_set(0x86, (uint8_t) day);
    mind_clock_reg_set(0x87, (uint8_t) mon);
    mind_clock_reg_set(0x88, (uint8_t) (yr - 1900));
}

static void
mind_rtc_tick(void *priv)
{
    /* The firmware keeps its own clock chain from the timer interrupts it
       takes, so it has to be run even while nothing touches the mailbox. */
    mind_mcu_poll();

    mind_clock_advance(1);
    mind_nvr_snapshot();

    /* Following the host's clock means correcting whatever the firmware or
       the BIOS has put in the register file: the BIOS posts its own
       1980-01-01 default on every boot. */
    if (time_sync & TIME_SYNC_ENABLED)
        mind_clock_sync();

    timer_set_delay_u64(&mind_rtc_timer, (uint64_t) TIMER_USEC * 1000000u);
}

/* The generic NVR path has already put the host clock into intclk, with the
   UTC, fixed-year and year-offset options the settings page offers applied to
   it (nvr_init calls nvr_time_sync when the machine asks for the host's
   time).  Take it from there into the register file the BIOS reads, the way
   the machines with a board clock of their own do. */
static void
mind_clock_sync(void)
{
    struct tm tm;
    int       yr;

    nvr_time_get(&tm);

    /* The BIOS's own defaults and MS-DOS 2.11 only take 1980-1999. */
    yr = tm.tm_year + 1900;
    if (yr < 1980)
        yr = 1980;
    else if (yr > 1999)
        yr = 1980 + ((yr - 1980) % 20);

    mind_clock_reg_set(0x82, (uint8_t) tm.tm_sec);
    mind_clock_reg_set(0x83, (uint8_t) tm.tm_min);
    mind_clock_reg_set(0x84, (uint8_t) tm.tm_hour);
    mind_clock_reg_set(0x86, (uint8_t) tm.tm_mday);
    mind_clock_reg_set(0x87, (uint8_t) (tm.tm_mon + 1));
    mind_clock_reg_set(0x88, (uint8_t) (yr - 1900));

    /* The firmware counts the fields itself at internal RAM 03h/04h/05h and
       writes the register file from them, so setting only the file would be
       undone on its next pass. */
    if (mind_mcu != NULL) {
        upi42_set_ram(mind_mcu, 0x03, (uint8_t) tm.tm_sec);
        upi42_set_ram(mind_mcu, 0x04, (uint8_t) tm.tm_min);
        upi42_set_ram(mind_mcu, 0x05, (uint8_t) tm.tm_hour);
    }

    /* The clock now holds a real time, which is what the BIOS's date prompt
       asks before it lets the machine boot. */
    mind_clock_reg_set(0x85, 0x01);
}

/* The NVR file was saved without power ever being removed: put the whole
   register file back and run the clock forward over the time the machine
   was off, like the CMOS keeping count.  Beyond a year of darkness the
   count is clipped; the calendar only cycles within 1980-1999 anyway.  When
   the machine is set to follow the host's clock, that file says nothing about
   the time and only the rest of the register file is worth restoring. */
static void
mind_nvr_start(nvr_t *nvr)
{
    time_t elapsed;

    if (time_sync & TIME_SYNC_ENABLED) {
        if (memcmp(nvr->regs, MIND_NVR_MAGIC, 4) == 0) {
            if (mind_mcu != NULL) {
                for (int i = 0; i < 256; i++)
                    upi42_set_ram(mind_mcu, (uint8_t) i, nvr->regs[MIND_NVR_REGOFF + i]);
            } else
                memcpy(mind_sys.regs, &nvr->regs[MIND_NVR_REGOFF], sizeof(mind_sys.regs));
        }

        mind_clock_pending = 1;

        return;
    }

    if (memcmp(nvr->regs, MIND_NVR_MAGIC, 4) != 0)
        return;

    elapsed = (time_t) (time(NULL) - (time_t) mind_nvr_get_i64(&nvr->regs[4]));
    if (elapsed < 0)
        elapsed = 0;
    if (elapsed > (366 * 86400))
        elapsed = 366 * 86400;

    /* The firmware is not running yet at this point (the tick starts after
       machine init), so writing the register file straight into the core's
       RAM is safe; the firmware's own reset keeps 20h-3Fh and leaves the
       clock block alone. */
    if (mind_mcu != NULL) {
        for (int i = 0; i < 256; i++)
            upi42_set_ram(mind_mcu, (uint8_t) i, nvr->regs[MIND_NVR_REGOFF + i]);
    } else
        memcpy(mind_sys.regs, &nvr->regs[MIND_NVR_REGOFF], sizeof(mind_sys.regs));

    if (elapsed > 0)
        mind_clock_advance((int) elapsed);

    mind_nvr_snapshot();
}

static void
mind_nvr_reset(nvr_t *nvr)
{
    memset(nvr->regs, 0x00, nvr->size);
}

/* Register 8Ch is only answered by the emulation when the keyboard scanner's
   own firmware is not in the loop (its image missing, so nothing drives the
   wire and its scanner never runs).  The BIOS is signalled over INT3 (type
   15, vector 0Fh, whose handler is the poll routine at F800:14D0), which
   acknowledges bit 5 with a 40h write and then issues int 9, and the int 9
   handler reads register 8Ch for the byte.  With the firmware running, the
   scanner produces the bytes and raises the same status bit itself. */
static void
mind_keyboard_deliver(uint8_t code)
{
    mind_kbd_key   = code;
    mind_kbd_valid = 1;
    mind_kbd_ready = 1;

    mind_mcu_update_int3();
}

/* 40h is the keyboard acknowledge: it releases the status bit and the
   interrupt request, the byte stays in 8Ch until the handler reads it. */
static void
mind_kbd_ack(void)
{
    if (!mind_kbd_ready)
        return;

    mind_kbd_ready = 0;

    /* The line is shared with the firmware's own INT3 output, so it only
       drops when that one is idle as well. */
    mind_mcu_update_int3();
}

/* The byte has been taken: drop the status flag and the interrupt, then hand
   anything typed while it was waiting to the controller. */
static void
mind_kbd_take(void)
{
    mind_kbd_valid = 0;
    mind_kbd_ready = 0;

    mind_mcu_update_int3();

    if (mind_kbd_qcount > 0) {
        uint8_t next = mind_kbd_queue[mind_kbd_qhead];

        mind_kbd_qhead = (mind_kbd_qhead + 1) % (int) sizeof(mind_kbd_queue);
        mind_kbd_qcount--;
        mind_keyboard_deliver(next);
    }
}

/* The board's key matrix in XT scan code order: the index is the make code
   the keyboard layer sends, the value the matrix position as row<<8|BUS bit
   (bit 0x100 is the T1 column).  The layout follows the board's 84 keys, so
   keys the real keyboard does not have (the numpad, F11/F12) map nowhere and
   are ignored. */
static const uint16_t mind_key_matrix[0x54] = {
    [0x01] = (1 << 8) | 0x040, /* Esc */
    [0x02] = (1 << 8) | 0x080, /* 1 */
    [0x03] = (0 << 8) | 0x001, /* 2 */
    [0x04] = (0 << 8) | 0x002, /* 3 */
    [0x05] = (0 << 8) | 0x004, /* 4 */
    [0x06] = (0 << 8) | 0x008, /* 5 */
    [0x07] = (0 << 8) | 0x010, /* 6 */
    [0x08] = (0 << 8) | 0x020, /* 7 */
    [0x09] = (0 << 8) | 0x040, /* 8 */
    [0x0a] = (0 << 8) | 0x080, /* 9 */
    [0x0b] = (3 << 8) | 0x001, /* 0 */
    [0x0c] = (3 << 8) | 0x002, /* - */
    [0x0d] = (3 << 8) | 0x004, /* = */
    [0x0e] = (5 << 8) | 0x020, /* Backspace */
    [0x0f] = (4 << 8) | 0x001, /* Tab */
    [0x10] = (4 << 8) | 0x002, /* Q */
    [0x11] = (4 << 8) | 0x004, /* W */
    [0x12] = (4 << 8) | 0x008, /* E */
    [0x13] = (4 << 8) | 0x010, /* R */
    [0x14] = (4 << 8) | 0x020, /* T */
    [0x15] = (4 << 8) | 0x040, /* Y */
    [0x16] = (4 << 8) | 0x080, /* U */
    [0x17] = (5 << 8) | 0x001, /* I */
    [0x18] = (5 << 8) | 0x002, /* O */
    [0x19] = (5 << 8) | 0x004, /* P */
    [0x1a] = (5 << 8) | 0x008, /* [ */
    [0x1b] = (5 << 8) | 0x010, /* ] */
    [0x1c] = (7 << 8) | 0x020, /* Return */
    [0x1d] = (6 << 8) | 0x002, /* Ctrl */
    [0x1e] = (6 << 8) | 0x004, /* A */
    [0x1f] = (6 << 8) | 0x008, /* S */
    [0x20] = (6 << 8) | 0x010, /* D */
    [0x21] = (6 << 8) | 0x020, /* F */
    [0x22] = (6 << 8) | 0x040, /* G */
    [0x23] = (6 << 8) | 0x080, /* H */
    [0x24] = (7 << 8) | 0x001, /* J */
    [0x25] = (7 << 8) | 0x002, /* K */
    [0x26] = (7 << 8) | 0x004, /* L */
    [0x27] = (7 << 8) | 0x008, /* ; */
    [0x28] = (7 << 8) | 0x010, /* ' */
    [0x29] = (3 << 8) | 0x008, /* ` */
    [0x2a] = (8 << 8) | 0x004, /* Left Shift */
    [0x2b] = (3 << 8) | 0x010, /* \ */
    [0x2c] = (8 << 8) | 0x008, /* Z */
    [0x2d] = (8 << 8) | 0x010, /* X */
    [0x2e] = (8 << 8) | 0x020, /* C */
    [0x2f] = (8 << 8) | 0x040, /* V */
    [0x30] = (8 << 8) | 0x080, /* B */
    [0x31] = (9 << 8) | 0x001, /* N */
    [0x32] = (9 << 8) | 0x002, /* M */
    [0x33] = (9 << 8) | 0x004, /* , */
    [0x34] = (9 << 8) | 0x008, /* . */
    [0x35] = (9 << 8) | 0x010, /* / */
    [0x36] = (9 << 8) | 0x020, /* Right Shift */
    [0x37] = (9 << 8) | 0x040, /* Prt Scn */
    [0x38] = (8 << 8) | 0x002, /* Alt */
    [0x39] = (10 << 8) | 0x004, /* Space */
    [0x3a] = (5 << 8) | 0x100, /* Caps Lock */
    [0x3b] = (2 << 8) | 0x001, /* F1 */
    [0x3c] = (2 << 8) | 0x002, /* F2 */
    [0x3d] = (2 << 8) | 0x004, /* F3 */
    [0x3e] = (2 << 8) | 0x008, /* F4 */
    [0x3f] = (2 << 8) | 0x010, /* F5 */
    [0x40] = (2 << 8) | 0x020, /* F6 */
    [0x41] = (2 << 8) | 0x040, /* F7 */
    [0x42] = (2 << 8) | 0x080, /* F8 */
    [0x43] = (1 << 8) | 0x001, /* F9 */
    [0x44] = (1 << 8) | 0x002, /* F10 */
    [0x46] = (9 << 8) | 0x100, /* Scr Lock */
    [0x47] = (7 << 8) | 0x040, /* Home */
    [0x48] = (7 << 8) | 0x080, /* Up */
    [0x49] = (3 << 8) | 0x040, /* Pg Up */
    [0x4b] = (9 << 8) | 0x080, /* Left */
    [0x4d] = (10 << 8) | 0x002, /* Right */
    [0x4f] = (8 << 8) | 0x001, /* End */
    [0x50] = (10 << 8) | 0x001, /* Down */
    [0x51] = (5 << 8) | 0x080, /* Pg Dn */
    [0x52] = (3 << 8) | 0x020, /* Insert */
    [0x53] = (5 << 8) | 0x040, /* Del */
};

static void
mind_keyboard_send(uint16_t val)
{
    /* 0x100/0x101 are the keyboard layer's fake-shift markers: the board has
       no numpad, so no key needs them. */
    if (val >= 0x100)
        return;

    /* With the scanner's firmware running, the host keyboard presses and
       releases keys on the matrix and the 8749 does the rest: scanning,
       debouncing, repeating and shifting the code to the controller.  Keys
       the real keyboard does not have are dead, the way the board is.  When
       the device answers, the matrix path is the whole story. */
    if ((val & 0x7f) < 0x54) {
        uint16_t key = mind_key_matrix[val & 0x7f];

        if (key && kbc_mind_mcs48_key(key >> 8, key & 0x1ff, !(val & 0x80)))
            return;
    }

    /* Fallback without the keyboard image: answer the bytes out of register
       8Ch ourselves. */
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
   timed waits fall through to their failure path and retry.  With the real
   firmware the status byte is what it publishes through MOV STS,A. */
static uint8_t
mind_sys_status_read(UNUSED(uint16_t port), UNUSED(void *priv))
{
    uint8_t ret;

    if (mind_mcu != NULL) {
        mind_mcu_poll();
        ret = upi42_master_read_status(mind_mcu);
    } else
        ret = mind_sys_sts;

    /* Bit 5 tells the timer handler that a keyboard byte is waiting; it
       acknowledges with a 40h write and then issues int 9.  The firmware
       signals its own keyboard bytes on the same bit, but never sees the
       host keyboard's one, so the flag is added here. */
    if (mind_kbd_ready)
        ret |= 0x20;

    return ret;
}

static void
mind_sys_index_write(UNUSED(uint16_t port), uint8_t val, UNUSED(void *priv))
{
    /* 40h is the keyboard acknowledge: it only releases the status bit and the
       interrupt input, the byte stays in 8Ch until the handler reads it. */
    if (val == 0x40)
        mind_kbd_ack();

    if (mind_mcu != NULL) {
        /* The firmware latches every byte the host posts, one at a time.  Keep
           the index too: the data read below needs to know which register the
           BIOS is asking for. */
        mind_mcu_poll();
        upi42_master_write_cmd(mind_mcu, val);
    }

    mind_sys.idx = val;
}

static uint8_t
mind_sys_data_read(UNUSED(uint16_t port), UNUSED(void *priv))
{
    uint8_t ret;

    if (mind_mcu != NULL) {
        mind_mcu_poll();
        ret = upi42_master_read_data(mind_mcu);

        /* Register 2 is the completion bit the firmware reports on T1, so the
           read is also the acknowledgement that ends the floppy operation: it
           clears the controller's own latch once answered, and the MCU's ack
           takes the board's latch down with it. */
        if ((mind_sys.idx & 0x7f) == 0x02) {
            mind_fdc_done = 0;
            mind_fdc_complete_ack();
        }

        /* Register 8Ch is the host keyboard's byte, which the firmware does
           not hold: answer it here, over whatever the mailbox returned. */
        if ((mind_sys.idx == MIND_SYSMCU_KBD_REG) && mind_kbd_valid) {
            ret = mind_kbd_key;
            mind_kbd_take();
        }

        return ret;
    }

    if ((mind_sys.idx == MIND_SYSMCU_KBD_REG) && mind_kbd_valid) {
        ret = mind_kbd_key;
        mind_kbd_take();

        return ret;
    }

    ret = mind_sys.regs[mind_sys.idx];

    /* The completion bit is a latch the BIOS expects to find set once per
       controller interrupt, so reading it clears it. */
    if (mind_sys.idx == 0x02) {
        mind_sys.regs[0x02] &= (uint8_t) ~0x01;
        mind_fdc_complete_ack();
    }

    return ret;
}

static void
mind_sys_data_write(UNUSED(uint16_t port), uint8_t val, UNUSED(void *priv))
{
    if (mind_mcu != NULL) {
        mind_mcu_poll();
        upi42_master_write_data(mind_mcu, val);
        return;
    }

    /* The BIOS writes a value twice; keeping the last one is what the firmware
       does too.  Bit 6 of the configuration byte is an input the firmware
       feeds from the board, so writing it changes nothing. */
    if (mind_sys.idx == 0x01)
        mind_sys.regs[0x01] = (uint8_t) ((val & ~0x40) | 0x40);
    else
        mind_sys.regs[mind_sys.idx] = val;

    /* A set to the clock block goes out to the saved state right away. */
    if ((mind_sys.idx >= 0x82) && (mind_sys.idx <= 0x88))
        mind_nvr_snapshot();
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

/* The 8272A hangs off the board's own ports: the CPU moves every byte through
   8054h and channel 1 of the 80186's DMA unit does the memory side.  The host
   side keeps a queue between the two and the terminal count the BIOS arms. */
#define MIND_FIFO_SIZE 0x8000

typedef struct {
    uint8_t  buf[MIND_FIFO_SIZE];
    int      head;
    int      tail;
    int      count;
    uint32_t left; /* bytes the terminal count still covers */
} mind_fifo_t;

static mind_fifo_t mind_datafifo;
static fdc_t      *mind_fdc;
static pc_timer_t  mind_fdc_timer;
static int         mind_fdc_sched;   /* interrupt pending, waiting out its delay */
                                     /* mind_fdc_latched: see the top of the file */

static void
mind_fifo_reset(mind_fifo_t *q)
{
    q->head = 0;
    q->tail = 0;
    q->count = 0;
    q->left = 0;
}

static void
mind_fifo_push(mind_fifo_t *q, uint8_t val)
{
    if (q->count >= MIND_FIFO_SIZE)
        return;

    q->buf[q->tail] = val;
    q->tail = (q->tail + 1) % MIND_FIFO_SIZE;
    q->count++;
}

static int
mind_fifo_pop(mind_fifo_t *q)
{
    int val;

    if (q->count == 0)
        return -1;

    val = q->buf[q->head];
    q->head = (q->head + 1) % MIND_FIFO_SIZE;
    q->count--;

    return val;
}

/* One byte of the channel's traffic.  The controller's DMA descriptor names
   the memory side, so the board hands the byte to the 80186 unit, which
   deposits or fetches it and reports the terminal count back. */
static int
mind_fdc_dma_read(UNUSED(void *priv))
{
    return dma_channel_read(MIND_FDC_DMA_CH);
}

static int
mind_fdc_dma_write(UNUSED(void *priv), uint8_t val)
{
    return dma_channel_write(MIND_FDC_DMA_CH, val);
}

static void
mind_fdc_drq(UNUSED(void *priv), UNUSED(int set))
{
}

/* The BIOS's floppy interrupt handler asks the system MCU about register 2 and
   reads bit 0 as "the controller finished".  Only a media command ends with
   one: the interrupts that end a reset, seek or recalibrate read back as
   zero, and the handler flags those in the BDA for the command's wait loop.
   A media command also takes the diskette-interrupt flag in the BDA (0x3E
   bit 7, the PC convention) - on the board the handler's success path gets
   there through the event pump, which this build does not model - and the
   INT13 flow waits on that bit before it reads the result, so the board
   sets it as the interrupt is raised.  The ICU latch waits out the 200 us,
   which keeps the reset-time interrupt from mixing with a command
   completion on the line. */
static void
mind_fdc_irq(UNUSED(void *priv), int set)
{
    extern uint8_t *ram;

    if (set) {
        mind_fdc_sched = 1;

        if (mind_fdc_data_cmd) {
            mind_fdc_data_cmd = 0;
            mind_fdc_done     = 1;
            ram[0x43e] |= 0x80;

            if (mind_mcu == NULL)
                mind_sys.regs[0x02] |= 0x01;
        }

        timer_set_delay_u64(&mind_fdc_timer, 200 * TIMER_USEC);
    }
}

static const fdc_host_t mind_fdc_host = {
    .dma_read  = mind_fdc_dma_read,
    .dma_write = mind_fdc_dma_write,
    .drq       = mind_fdc_drq,
    .irq       = mind_fdc_irq
};

static void
mind_fdc_raise(UNUSED(void *priv))
{
    if (!mind_fdc_sched)
        return;

    mind_fdc_sched   = 0;
    mind_fdc_latched = 1;

    if (mind_pcb != NULL)
        i8018x_pcb_icu_int(mind_pcb, 0, 1);
}

/* 8050h: drive select, motor and the reset pulse, in the board's own layout.
   The 8272A has no DOR: the command byte names the drive, and 8050h only
   picks which unit the select line reaches (bit 0), turns the motor on
   (bit 1) and pulses the reset (bit 2).  Map them onto the PC-side DOR the
   hosted controller listens to, keeping the select and the motor on the same
   unit; the fdc takes its drive number from this DOR, so it has to agree with
   the unit the command byte names. */
static void
mind_fdc_ctrl_write(UNUSED(uint16_t port), uint8_t val, UNUSED(void *priv))
{
    uint8_t dor = 0x0c; /* enabled, out of reset */

    if (val & 0x01) {   /* the select line reaches drive 1 */
        dor |= 0x01;    /* DOR: drive 1 selected */
        dor |= 0x20;    /* its motor */
    } else
        dor |= 0x10;    /* drive 0's motor */

    /* The board's bit 2 is a reset pulse, the opposite sense of the PC's DOR
       bit.  A reset starts the controller over, and its own interrupt is what
       the BIOS waits for: the 8272 raises INT as it comes out of reset, and
       the BIOS polls the MCU's completion bit within a few instructions of the
       pulse - sooner than the controller model's reset timer delivers the
       interrupt callback - so the completion latch sets here. */
    if (val & 0x04) {
        mind_fdc_sched   = 0;
        mind_fdc_latched = 0;
        mind_fdc_done    = 0;
        mind_fdc_data_cmd  = 0;

        if (mind_pcb != NULL)
            i8018x_pcb_icu_int(mind_pcb, 0, 0);

        fdc_write(0x03f2, (uint8_t) (dor & ~0x04), mind_fdc);
    }

    fdc_write(0x03f2, dor, mind_fdc);
}

static uint8_t
mind_fdc_msr_read(UNUSED(uint16_t port), UNUSED(void *priv))
{
    return fdc_read(0x03f4, mind_fdc);
}

static uint8_t
mind_fdc_data_read(UNUSED(uint16_t port), UNUSED(void *priv))
{
    return fdc_read(0x03f5, mind_fdc);
}

static void
mind_fdc_data_write(UNUSED(uint16_t port), uint8_t val, UNUSED(void *priv))
{
    /* The first byte written while the command phase is idle names the
       command.  Only the media commands end with a data result, so only they
       set the controller's completion bit: the interrupt that ends a reset,
       seek or recalibrate reads back as zero, which is how the BIOS's
       interrupt handler tells those apart. */
    if (!(fdc_read(0x03f4, mind_fdc) & 0x10)) {
        switch (val & 0x1f) {
            case 0x02: case 0x05: case 0x06: case 0x09: case 0x0a:
            case 0x0c: case 0x0d: case 0x11: case 0x16: case 0x19:
            case 0x1d:
                mind_fdc_data_cmd = 1;
                break;

            default:
                mind_fdc_data_cmd = 0;
                break;
        }
    }

    fdc_write(0x03f5, val, mind_fdc);
}

static uint8_t
mind_fdc_dma_read_port(UNUSED(uint16_t port), UNUSED(void *priv))
{
    int val = mind_fifo_pop(&mind_datafifo);

    if ((val < 0) && (mind_datafifo.left != 0))
        val = 0xff;

    return (uint8_t) ((val < 0) ? 0xff : val);
}

static void
mind_fdc_dma_write_port(UNUSED(uint16_t port), uint8_t val, UNUSED(void *priv))
{
    mind_fifo_push(&mind_datafifo, val);
}

static void
mind_fdc_count_write(UNUSED(uint16_t port), uint16_t val, UNUSED(void *priv))
{
    mind_datafifo.left = val;
}

/* The BIOS has taken the completion: drop the latch and with it the ICU line.
   Reading the ack port (805Ch) and reading register 2 both end the operation,
   and the latch only reports once so the next interrupt is a real one. */
static void
mind_fdc_complete_ack(void)
{
    if (!mind_fdc_latched)
        return;

    mind_fdc_latched = 0;

    if (mind_pcb != NULL)
        i8018x_pcb_icu_int(mind_pcb, 0, 0);
}

static uint8_t
mind_fdc_ack_read(UNUSED(uint16_t port), UNUSED(void *priv))
{
    mind_fdc_complete_ack();

    return 0x00;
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

    /* The boot loader's probe read DMA's its sector into the EPROM window
       (es = CS); the write falls off the EPROM exactly as it does on the
       board, and the probe looks at the INT13 status alone, so the plain
       read-only mapping answers for the whole run. */

    /* Sets up the DMA core the 80186 unit registers itself with below; the
       board itself has no separate 8237 or 8259. */
    machine_common_init(model);

    /* The display owns the 32 KB of display RAM and the GCP's ports. */
    device_add(&mindset_video_device);

    /* 80186 on-chip peripherals: the ICU answers the board's interrupt lines
       and the DMA unit owns channel 1 for the floppy. */
    mind_pcb = device_add(&i8018x_pcb_device);
    if (mind_pcb != NULL) {
        i8018x_pcb_set_dma_channels(mind_pcb, -1, MIND_FDC_DMA_CH);
        mindset_video_set_irq(mind_display_irq, NULL);
    }

    /* Both controllers talk through an index port and a data port; the BIOS
       polls the status byte before every transfer. */
    mind_mcu_reset();

    /* The keyboard's own 8749 scans the matrix and shifts its scan codes to
       the system controller's T0 pin.  When its image is missing the device
       is not created and T0 stays low, leaving the host keyboard path to
       answer register 8Ch. */
    device_add(&kbc_mindset_i8749_device);

    /* The real firmware, when its image is present, takes the mailbox over:
       the ports above switch to the core, and the clock fields the BIOS reads
       live in the core's RAM at 20h+N.  Seed those from the host clock the
       same way mind_mcu_reset seeds the static file; the firmware's own reset
       keeps 20h-3Fh and leaves the clock block alone.  Without the image
       mind_mcu stays NULL and the static register file keeps answering. */
    if (mind_sysmcu_load()) {
        mind_mcu = upi42_create(UPI42_8049, mind_mcu_rom);

        if (mind_mcu != NULL) {
            upi42_attach(mind_mcu, &mind_mcu_hooks, NULL);
            upi42_reset(mind_mcu);

            for (int i = MIND_SYSMCU_REG_BASE; i <= MIND_SYSMCU_REG_END; i++)
                upi42_set_ram(mind_mcu, (uint8_t) (MIND_SYSMCU_RAM_OFF + i), mind_sys.regs[i]);

            /* From here on the firmware is run up to the current time on
               every mailbox access. */
            mind_mcu_tsc = tsc;
            mind_mcu_acc = 0;
        }
    }

    /* The controller's register file is CMOS: load what was saved and let
       the clock pick up where it left off.  Without a file the defaults
       from mind_mcu_reset stay. */
    mind_nvr.data  = NULL;
    mind_nvr.size  = MIND_NVR_SIZE;
    mind_nvr.reset = mind_nvr_reset;
    mind_nvr.start = mind_nvr_start;
    nvr_init(&mind_nvr);

    mind_kbd_key   = 0x00;
    mind_kbd_valid = 0;
    mind_kbd_ready = 0;
    mind_kbd_qhead = 0;
    mind_kbd_qtail = 0;
    mind_kbd_qcount = 0;
    mind_mcu_irq   = 0;
    mind_mcu_p27   = 0;

    /* The keyboard scanner is bypassed: the host's bytes are answered out of
       register 8Ch by the emulation, in the XT scan code set the BIOS decodes. */
    keyboard_set_table(scancode_xt);
    keyboard_send = mind_keyboard_send;

    io_sethandler(0x8280, 0x0001,
                  mind_sys_data_read, NULL, NULL,
                  mind_sys_data_write, NULL, NULL, NULL);
    io_sethandler(0x8282, 0x0001,
                  mind_sys_status_read, mind_sys_status_readw, NULL,
                  mind_sys_index_write, mind_sys_index_writew, NULL, NULL);

    /* The sound processor is a device of its own: its firmware owns the
       mailbox at 82A0h/82A2h and the D/A converter behind it. */
    device_add(&mindset_snd_device);

    /* The 8272A runs as a hosted controller: its PC-side port model is where
       the commands and results live, while the board's own ports below carry
       the bytes and the reset pulse. */
    mind_fifo_reset(&mind_datafifo);
    mind_fdc_sched   = 0;
    mind_fdc_latched = 0;
    mind_fdc_done    = 0;
    mind_fdc_data_cmd  = 0;
    timer_add(&mind_fdc_timer, mind_fdc_raise, NULL, 0);

    mind_fdc = (fdc_t *) device_add(&fdc_hosted_nec_device);
    if (mind_fdc != NULL) {
        /* The board's drives run at 250 kbit/s, double density; the hosted
           controller's default is high density and then cannot find a sector. */
        mind_fdc->rate = 2;
        fdc_set_host(mind_fdc, &mind_fdc_host, NULL);
    }

    io_sethandler(0x8050, 0x0001,
                  NULL, NULL, NULL,
                  mind_fdc_ctrl_write, NULL, NULL, NULL);
    io_sethandler(0x8054, 0x0001,
                  mind_fdc_dma_read_port, NULL, NULL,
                  mind_fdc_dma_write_port, NULL, NULL, NULL);
    io_sethandler(0x8058, 0x0001,
                  NULL, NULL, NULL,
                  NULL, mind_fdc_count_write, NULL, NULL);
    io_sethandler(0x805c, 0x0001,
                  mind_fdc_ack_read, NULL, NULL,
                  NULL, NULL, NULL, NULL);
    io_sethandler(0x8060, 0x0001,
                  mind_fdc_msr_read, NULL, NULL,
                  NULL, NULL, NULL, NULL);
    io_sethandler(0x8062, 0x0001,
                  mind_fdc_data_read, NULL, NULL,
                  mind_fdc_data_write, NULL, NULL, NULL);

    timer_add(&mind_mcu_timer, mind_mcu_tick, NULL, 0);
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
