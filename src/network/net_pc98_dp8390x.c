/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Implementation of the NEC PC-9801-77 (B4680) C-Bus Ethernet
 *          board, an NE2000-compatible design built around the DP8390 NIC.
 *
 *          Unlike the ISA NE2000, the board decodes a 64 KB I/O window:
 *          NIC register n sits at base + n*0x1000 (A12-A15 select the
 *          register), the remote DMA data port sits at base + 0x0100 and
 *          the reset port at base + 0xF100 (the "16 + 2" ports of the
 *          LA-98 manual). base + 0x0200 is the board ID / IRQ select
 *          register and base + 0x2100 a board control register.
 *
 * Authors: WNT50, <173389620+WNT50@users.noreply.github.com>
 *
 *          Copyright 2026 WNT50.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free  Software  Foundation; either  version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is  distributed in the hope that it will be useful, but
 * WITHOUT   ANY  WARRANTY;  without  even   the  implied   warranty  of
 * MERCHANTABILITY  or FITNESS  FOR A PARTICULAR  PURPOSE. See  the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the:
 *
 *   Free Software Foundation, Inc.
 *   59 Temple Place - Suite 330
 *   Boston, MA 02111-1307
 *   USA.
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include <wchar.h>
#define HAVE_STDARG_H
#include <86box/86box.h>
#include <86box/device.h>
#include <86box/io.h>
#include <86box/pic.h>
#include <86box/plat_unused.h>
#include <86box/random.h>
#include <86box/timer.h>
#include <86box/network.h>
#include <86box/net_dp8390.h>

#ifdef ENABLE_PC98_DP8390X_LOG
int pc98_dp8390x_do_log = ENABLE_PC98_DP8390X_LOG;

static void
nelog(int lvl, const char *fmt, ...)
{
    va_list ap;

    if (pc98_dp8390x_do_log >= lvl) {
        va_start(ap, fmt);
        pclog_ex(fmt, ap);
        va_end(ap);
    }
}
#else
#    define nelog(lvl, fmt, ...)
#endif

/* IRQ select encodings held in bits 1-3 of the board ID / IRQ select
   register, per the FreeBSD ed(4) driver (ED_NEC77_* in if_ed_cbus.c)
   and the SV4680 NetWare driver's own table (code 0x0EA5-0x0EEE). */
#define SV4680_IRQ3  0x04
#define SV4680_IRQ5  0x06
#define SV4680_IRQ6  0x08
#define SV4680_IRQ12 0x0a
#define SV4680_IRQ13 0x02

typedef struct nic_t {
    dp8390_t *dp8390;

    uint16_t io_base;
    uint8_t  base_irq;
    uint8_t  irq_level;
    uint8_t  irq_reg;   /* IRQ select latch, base + 0x0200 bits 0-3 */
    uint8_t  ctrl_reg;  /* board control register, base + 0x2100 */

    uint8_t  maclocal[6]; /* configured MAC (local) address */
} nic_t;

static void
pc98_dp8390x_irq(void *priv, int set)
{
    nic_t *dev = (nic_t *) priv;

    if (!dev->irq_level)
        set ^= 1;

    if (set)
        picint(1u << dev->base_irq);
    else
        picintc(1u << dev->base_irq);
}

/* reset - restore state to power-up, cancelling all i/o */
static void
pc98_dp8390x_reset(void *priv)
{
    nic_t *dev = (nic_t *) priv;

    nelog(1, "PC9801-77: reset\n");

    dev->irq_level = 0x02;
    dp8390_reset(dev->dp8390);
}

static void
pc98_dp8390x_soft_reset(nic_t *dev)
{
    dev->irq_level = 0x02;
    dp8390_soft_reset(dev->dp8390);
}

/* Dispatch a byte access to one of the sixteen NIC registers, which the
   board places every 4 KB instead of on consecutive ports. */
static uint32_t
nic_reg_read(nic_t *dev, uint8_t off, unsigned int len)
{
    uint32_t retval = 0x00;

    if (off == 0x00)
        return dp8390_read_cr(dev->dp8390);

    switch (dev->dp8390->CR.pgsel) {
        case 0x00:
            retval = dp8390_page0_read(dev->dp8390, off, len);
            break;

        case 0x01:
            retval = dp8390_page1_read(dev->dp8390, off, len);
            break;

        case 0x02:
            retval = dp8390_page2_read(dev->dp8390, off, len);
            break;

        default:
            nelog(2, "PC9801-77: page %d read register %02x\n",
                  dev->dp8390->CR.pgsel, off);
            break;
    }

    return retval;
}

static void
nic_reg_write(nic_t *dev, uint8_t off, uint32_t val, unsigned int len)
{
    if (off == 0x00) {
        dp8390_write_cr(dev->dp8390, val);
        return;
    }

    switch (dev->dp8390->CR.pgsel) {
        case 0x00:
            dp8390_page0_write(dev->dp8390, off, val, len);
            break;

        case 0x01:
            dp8390_page1_write(dev->dp8390, off, val, len);
            break;

        case 0x02:
            dp8390_page2_write(dev->dp8390, off, val, len);
            break;

        default:
            /* Page 3 is not implemented on a plain DP8390. */
            nelog(2, "PC9801-77: page %d write register %02x\n",
                  dev->dp8390->CR.pgsel, off);
            break;
    }
}

/* Access the remote DMA data port at base + 0x0100. The chip has to have
   the DMA registers set up, and after that, insw/outsw instructions can
   be used to move the appropriate number of bytes to/from the device. */
static uint32_t
asic_data_read(nic_t *dev, unsigned int len)
{
    uint32_t retval;

    if (len > (unsigned int) dev->dp8390->remote_bytes)
        nelog(2, "PC9801-77: DMA read underrun iolen=%d remote_bytes=%d\n",
              len, dev->dp8390->remote_bytes);

    retval = dp8390_chipmem_read(dev->dp8390, dev->dp8390->remote_dma, len);

    /* The 8390 bumps the address and decreases the byte count by the
       selected word size after every access, not by the amount of data
       requested by the host. */
    dev->dp8390->remote_dma += (dev->dp8390->DCR.wdsize + 1);

    if (dev->dp8390->remote_dma == dev->dp8390->page_stop << 8)
        dev->dp8390->remote_dma = dev->dp8390->page_start << 8;

    /* Keep remote_bytes from underflowing. */
    if (dev->dp8390->remote_bytes > dev->dp8390->DCR.wdsize)
        dev->dp8390->remote_bytes -= (dev->dp8390->DCR.wdsize + 1);
    else
        dev->dp8390->remote_bytes = 0;

    /* If all bytes have been read, signal remote-DMA complete. */
    if (dev->dp8390->remote_bytes == 0) {
        dev->dp8390->ISR.rdma_done = 1;
        if (dev->dp8390->IMR.rdma_inte)
            pc98_dp8390x_irq(dev, 1);
    }

    return retval;
}

static void
asic_data_write(nic_t *dev, uint32_t val, unsigned int len)
{
    if ((len > 1) && (dev->dp8390->DCR.wdsize == 0)) {
        nelog(2, "PC9801-77: DMA write length %d on byte mode operation\n", len);
        return;
    }

    if (dev->dp8390->remote_bytes == 0)
        nelog(2, "PC9801-77: DMA write, byte count 0\n");

    dp8390_chipmem_write(dev->dp8390, dev->dp8390->remote_dma, val, len);

    dev->dp8390->remote_dma += (dev->dp8390->DCR.wdsize + 1);

    if (dev->dp8390->remote_dma == dev->dp8390->page_stop << 8)
        dev->dp8390->remote_dma = dev->dp8390->page_start << 8;

    dev->dp8390->remote_bytes -= (dev->dp8390->DCR.wdsize + 1);

    if ((uint32_t) dev->dp8390->remote_bytes > dev->dp8390->mem_size)
        dev->dp8390->remote_bytes = 0;

    /* If all bytes have been written, signal remote-DMA complete. */
    if (dev->dp8390->remote_bytes == 0) {
        dev->dp8390->ISR.rdma_done = 1;
        if (dev->dp8390->IMR.rdma_inte)
            pc98_dp8390x_irq(dev, 1);
    }
}

/* Board ID readback at base + 0x0200. The NetWare SV4680 driver compares
   the high nibble against the configured I/O base (encodings observed in
   SV4680.LAN, code 0x0E2F-0x0E98). */
static uint8_t
pc98_dp8390x_board_id(const nic_t *dev)
{
    switch (dev->io_base) {
        case 0x00d0:
            return 0xe0;

        case 0x00d2:
            return 0xd0;

        case 0x00d4:
            return 0xb0;

        case 0x00d8:
            return 0x70;

        default:
            return 0xff;
    }
}

/* The interrupt level is selected in software through bits 1-3 of the
   same register (the NetWare driver writes the encoding and verifies the
   readback; FreeBSD programs it the same way), so a write to it also
   re-routes the board's interrupt line. */
static uint8_t
pc98_dp8390x_irq_encoding(uint8_t irq)
{
    switch (irq) {
        case 3:
            return SV4680_IRQ3;

        case 5:
            return SV4680_IRQ5;

        case 6:
            return SV4680_IRQ6;

        case 12:
            return SV4680_IRQ12;

        case 13:
            return SV4680_IRQ13;

        default:
            return 0x00;
    }
}

static uint8_t
pc98_dp8390x_inb(uint16_t port, void *priv)
{
    nic_t   *dev = (nic_t *) priv;
    uint32_t off = port - dev->io_base;
    uint8_t  ret = 0xff;

    switch (off & 0x0f00) {
        case 0x0000:
            /* NIC register, selected by A12-A15. */
            ret = (uint8_t) nic_reg_read(dev, (uint8_t) (off >> 12), 1);
            break;

        case 0x0100:
            switch (off >> 12) {
                case 0x00: /* Remote DMA data port. */
                    ret = (uint8_t) asic_data_read(dev, 1);
                    break;

                case 0x02: /* Board control register. */
                    ret = dev->ctrl_reg;
                    break;

                case 0x0f: /* Reset port: reading triggers a soft reset. */
                    pc98_dp8390x_soft_reset(dev);
                    ret = 0x00;
                    break;

                default:
                    break;
            }
            break;

        case 0x0200:
            if ((off >> 12) == 0x00) {
                /* Board ID strap (high nibble) + IRQ select latch
                   (bits 0-3). */
                ret = (pc98_dp8390x_board_id(dev) & 0xf0) | (dev->irq_reg & 0x0f);
            }
            break;

        default:
            break;
    }

    nelog(3, "PC9801-77: in b(%04X) = %02X\n", port, ret);
    return ret;
}

static uint16_t
pc98_dp8390x_inw(uint16_t port, void *priv)
{
    nic_t   *dev = (nic_t *) priv;
    uint32_t off = port - dev->io_base;

    if (((off & 0x0f00) == 0x0100) && ((off >> 12) == 0x00))
        return (uint16_t) asic_data_read(dev, 2);

    return 0xffff;
}

static void
pc98_dp8390x_outb(uint16_t port, uint8_t val, void *priv)
{
    nic_t   *dev = (nic_t *) priv;
    uint32_t off = port - dev->io_base;

    switch (off & 0x0f00) {
        case 0x0000:
            nic_reg_write(dev, (uint8_t) (off >> 12), val, 1);
            break;

        case 0x0100:
            switch (off >> 12) {
                case 0x00: /* Remote DMA data port. */
                    asic_data_write(dev, val, 1);
                    break;

                case 0x02: /* Board control register. */
                    dev->ctrl_reg = val;
                    break;

                case 0x0f: /* Reset port: end of reset pulse. */
                    break;

                default:
                    break;
            }
            break;

        case 0x0200:
            if ((off >> 12) == 0x00) {
                /* IRQ select: bits 1-3 hold one of the NEC77 encodings
                   and re-route the board's interrupt line on the fly. */
                dev->irq_reg = val & 0x0f;
                switch (dev->irq_reg & 0x0e) {
                    case SV4680_IRQ3:
                        dev->base_irq = 3;
                        break;

                    case SV4680_IRQ5:
                        dev->base_irq = 5;
                        break;

                    case SV4680_IRQ6:
                        dev->base_irq = 6;
                        break;

                    case SV4680_IRQ12:
                        dev->base_irq = 12;
                        break;

                    case SV4680_IRQ13:
                        dev->base_irq = 13;
                        break;

                    default:
                        break;
                }
                nelog(2, "PC9801-77: IRQ select = %02X (IRQ %d)\n",
                      val, dev->base_irq);
            }
            break;

        default:
            break;
    }
}

static void
pc98_dp8390x_outw(uint16_t port, uint16_t val, void *priv)
{
    nic_t   *dev = (nic_t *) priv;
    uint32_t off = port - dev->io_base;

    if (((off & 0x0f00) == 0x0100) && ((off >> 12) == 0x00))
        asic_data_write(dev, val, 2);
}

static void
pc98_dp8390x_ioset(nic_t *dev)
{
    /* NIC registers: one port every 4 KB, selected by A12-A15. */
    for (uint8_t n = 0; n < 16; n++)
        io_sethandler(dev->io_base + (n << 12), 1,
                      pc98_dp8390x_inb, NULL, NULL,
                      pc98_dp8390x_outb, NULL, NULL, dev);

    /* Remote DMA data port, board ID / IRQ select, board control and
       reset port. */
    io_sethandler(dev->io_base + 0x0100, 1,
                  pc98_dp8390x_inb, pc98_dp8390x_inw, NULL,
                  pc98_dp8390x_outb, pc98_dp8390x_outw, NULL, dev);
    io_sethandler(dev->io_base + 0x0200, 1,
                  pc98_dp8390x_inb, NULL, NULL,
                  pc98_dp8390x_outb, NULL, NULL, dev);
    io_sethandler(dev->io_base + 0x2100, 1,
                  pc98_dp8390x_inb, NULL, NULL,
                  pc98_dp8390x_outb, NULL, NULL, dev);
    io_sethandler(dev->io_base + 0xf100, 1,
                  pc98_dp8390x_inb, NULL, NULL,
                  pc98_dp8390x_outb, NULL, NULL, dev);
}

static void
pc98_dp8390x_ioremove(nic_t *dev)
{
    for (uint8_t n = 0; n < 16; n++)
        io_removehandler(dev->io_base + (n << 12), 1,
                         pc98_dp8390x_inb, NULL, NULL,
                         pc98_dp8390x_outb, NULL, NULL, dev);

    io_removehandler(dev->io_base + 0x0100, 1,
                     pc98_dp8390x_inb, pc98_dp8390x_inw, NULL,
                     pc98_dp8390x_outb, pc98_dp8390x_outw, NULL, dev);
    io_removehandler(dev->io_base + 0x0200, 1,
                     pc98_dp8390x_inb, NULL, NULL,
                     pc98_dp8390x_outb, NULL, NULL, dev);
    io_removehandler(dev->io_base + 0x2100, 1,
                     pc98_dp8390x_inb, NULL, NULL,
                     pc98_dp8390x_outb, NULL, NULL, dev);
    io_removehandler(dev->io_base + 0xf100, 1,
                     pc98_dp8390x_inb, NULL, NULL,
                     pc98_dp8390x_outb, NULL, NULL, dev);
}

static void *
pc98_dp8390x_init(UNUSED(const device_t *info))
{
    nic_t   *dev;
    uint32_t mac;

    dev = (nic_t *) calloc(1, sizeof(nic_t));

    dev->base_irq = (uint8_t) device_get_config_int("irq");
    dev->io_base  = (uint16_t) device_get_config_int("base");
    dev->irq_reg  = pc98_dp8390x_irq_encoding(dev->base_irq);

    /* See if we have a local MAC address configured. */
    mac = device_get_config_mac("mac", -1);

    /* Set up our BIA. */
    if (mac & 0xff000000) {
        /* Generate new local MAC. */
        dev->maclocal[3] = random_generate();
        dev->maclocal[4] = random_generate();
        dev->maclocal[5] = random_generate();
        mac              = (((int) dev->maclocal[3]) << 16);
        mac             |= (((int) dev->maclocal[4]) << 8);
        mac             |= ((int) dev->maclocal[5]);
        device_set_config_mac("mac", mac);
    } else {
        dev->maclocal[3] = (mac >> 16) & 0xff;
        dev->maclocal[4] = (mac >> 8) & 0xff;
        dev->maclocal[5] = (mac & 0xff);
    }

    /* 00:00:4C is NEC Corporation's oldest IEEE OUI, contemporary with this
       board; the PROM value of an actual card has not been verified. */
    dev->maclocal[0] = 0x00;
    dev->maclocal[1] = 0x00;
    dev->maclocal[2] = 0x4C;

    dev->dp8390            = device_add_inst(&dp8390_device, dp3890_inst++);
    dev->dp8390->priv      = dev;
    dev->dp8390->interrupt = pc98_dp8390x_irq;

    dp8390_set_defaults(dev->dp8390, DP8390_FLAG_EVEN_MAC | DP8390_FLAG_CHECK_CR | DP8390_FLAG_CLEAR_IRQ);
    dp8390_mem_alloc(dev->dp8390, 0x4000, 0x4000);

    memcpy(dev->dp8390->physaddr, dev->maclocal, sizeof(dev->maclocal));

    dev->irq_level = 0x02;

    pc98_dp8390x_ioset(dev);

    dev->dp8390->card = network_attach(dev->dp8390, dev->dp8390->physaddr, dp8390_rx, NULL);

    nelog(1, "PC9801-77: I/O=%04X, IRQ=%d, MAC=%02x:%02x:%02x:%02x:%02x:%02x\n",
          dev->io_base, dev->base_irq,
          dev->dp8390->physaddr[0], dev->dp8390->physaddr[1], dev->dp8390->physaddr[2],
          dev->dp8390->physaddr[3], dev->dp8390->physaddr[4], dev->dp8390->physaddr[5]);

    return dev;
}

static void
pc98_dp8390x_close(void *priv)
{
    nic_t *dev = (nic_t *) priv;

    nelog(1, "PC9801-77: closed\n");

    pc98_dp8390x_ioremove(dev);
    free(dev);
}

// clang-format off
static const device_config_t sv4680_config[] = {
    {
        .name           = "base",
        .description    = "I/O base",
        .type           = CONFIG_SELECTION,
        .default_string = NULL,
        .default_int    = 0x00d0,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            /* Source: NetWare SSV4680.LAN hardware options. */
            { .description = "00D0H", .value = 0x00d0 },
            { .description = "00D2H", .value = 0x00d2 },
            { .description = "00D4H", .value = 0x00d4 },
            { .description = "00D8H", .value = 0x00d8 },
            { .description = ""                       }
        },
        .bios           = { { 0 } }
    },
    {
        .name           = "irq",
        .description    = "IRQ",
        .type           = CONFIG_SELECTION,
        .default_string = NULL,
        .default_int    = 3,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            /* Source: FreeBSD ED_NEC77_* encodings (IRQ 3/5/6/12/13);
               factory default INT 0 (IRQ 3) per the LA-98 manual. */
            { .description = "IRQ 3",  .value = 3 },
            { .description = "IRQ 5",  .value = 5 },
            { .description = "IRQ 6",  .value = 6 },
            { .description = "IRQ 12", .value = 12 },
            { .description = "IRQ 13", .value = 13 },
            { .description = ""                    }
        },
        .bios           = { { 0 } }
    },
    {
        .name           = "mac",
        .description    = "MAC Address",
        .type           = CONFIG_MAC,
        .default_string = NULL,
        .default_int    = -1,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = { { 0 } },
        .bios           = { { 0 } }
    },
    { .name = "", .description = "", .type = CONFIG_END }
};
// clang-format on

const device_t sv4680_device = {
    .name          = "NEC PC-9801-77/78",
    .internal_name = "sv4680",
    .flags         = DEVICE_CBUS,
    .local         = 0,
    .init          = pc98_dp8390x_init,
    .close         = pc98_dp8390x_close,
    .reset         = pc98_dp8390x_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .alias         = "NEC B4680",
    .config        = sv4680_config
};
