/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Implementation of the NEC PC-9801-83/84 Ethernet adapters
 *          (C-Bus, NEC DP83934 SONIC controller, NS46C46 serial EEPROM),
 *          board contract from FreeBSD/NetBSD-pc98 snc(4).
 *
 * Authors: 86Box contributors
 *
 *          Copyright 2026 86Box contributors.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define HAVE_STDARG_H
#include <86box/86box.h>
#include <86box/io.h>
#include <86box/mem.h>
#include <86box/pic.h>
#include <86box/random.h>
#include <86box/device.h>
#include <86box/timer.h>
#include <86box/network.h>
#include <86box/nmc93cxx.h>
#include <86box/net_dp8393x.h>
#include <86box/plat_unused.h>

#define PC9801_83_RAM_SIZE    0x20000 /* 16 banks x 8 KB on-card SRAM */
#define PC9801_83_WINDOW_SIZE 0x02000

/* NEC/SONIC register ports, offsets from the I/O base. */
#define SNEC_CTRL   0 /* SONIC register data (word) */
#define SNEC_CTRLB  1 /* NEC ASIC register data (byte) */
#define SNEC_ADDR   3 /* SONIC/ASIC register address */
#define SNEC_NPORTS 6

/* NEC ASIC registers, selected through SNEC_ADDR. */
#define SNECR_MEMBS  0x80 /* memory bank select */
#define SNECR_MEMSEL 0x82 /* memory window base select */
#define SNECR_IRQSEL 0x84 /* IRQ select */
#define SNECR_EEP    0x86 /* serial EEPROM interface */
#define SNECR_IDENT  0x88 /* board identification */

#define SNECR_MEMBS_BSEN 0x01
#define SNECR_EEP_DI     0x10
#define SNECR_EEP_CS     0x20
#define SNECR_EEP_SK     0x40
#define SNECR_EEP_DO     0x80
/* snc(4) probes expect exactly MAGIC | CBUS | LEGACY on legacy C-Bus boards. */
#define SNECR_IDENT_LEGACY_CBUS 0x05

/* ASIC codes 0-6, per snc_nec16_validate_irq (IRQ 11 unsupported). */
static const uint8_t pc9801_83_irq_table[7] = { 3, 5, 6, 9, 10, 12, 13 };

typedef struct pc9801_83_t {
    dp8393x_t          sonic;
    mem_mapping_t      window;
    uint8_t            ram[PC9801_83_RAM_SIZE];
    nmc93cxx_eeprom_t *eeprom;
    uint16_t           eeprom_defaults[64];
    uint8_t            mac[6];
    uint16_t           io_base;
    uint32_t           mem_base;
    uint8_t            reg_addr;
    uint8_t            membs;
    uint8_t            bank;
    uint8_t            irq_enc;
    uint8_t            irq;
    uint8_t            irq_state;
    uint8_t            variant; /* 0 = PC-9801-83, 1 = PC-9801-84 */
    bool               window_on;
    bool               link_down;
} pc9801_83_t;

#ifdef ENABLE_PC9801_83_LOG
int pc9801_83_do_log = ENABLE_PC9801_83_LOG;

static void
pc9801_83_log(const char *fmt, ...)
{
    va_list ap;

    if (pc9801_83_do_log) {
        va_start(ap, fmt);
        pclog_ex(fmt, ap);
        va_end(ap);
    }
}
#else
#    define pc9801_83_log(fmt, ...)
#endif

static void
pc9801_83_update_irq(pc9801_83_t *dev)
{
    if (dev->sonic.irq_level)
        picintlevel(1u << dev->irq, &dev->irq_state);
    else
        picintclevel(1u << dev->irq, &dev->irq_state);
}

static void
pc9801_83_sonic_irq(void *priv, UNUSED(int level))
{
    pc9801_83_t *dev = (pc9801_83_t *) priv;

    pc9801_83_update_irq(dev);
}

static int
pc9801_83_rx(void *priv, uint8_t *buf, int pkt_size)
{
    pc9801_83_t *dev = (pc9801_83_t *) priv;

    if (dev->link_down)
        return 1;

    return dp8393x_rx(&dev->sonic, buf, pkt_size);
}

static int
pc9801_83_set_link_state(void *priv, uint32_t link_state)
{
    pc9801_83_t *dev = (pc9801_83_t *) priv;

    dev->link_down = !!(link_state & NET_LINK_DOWN);
    return 0;
}

static void
pc9801_83_sonic_mem_read(void *priv, uint32_t addr, uint8_t *buf, int len)
{
    const pc9801_83_t *dev = (const pc9801_83_t *) priv;

    for (int i = 0; i < len; i++)
        buf[i] = dev->ram[(addr + (uint32_t) i) & (PC9801_83_RAM_SIZE - 1)];
}

static void
pc9801_83_sonic_mem_write(void *priv, uint32_t addr, const uint8_t *buf, int len)
{
    pc9801_83_t *dev = (pc9801_83_t *) priv;

    for (int i = 0; i < len; i++)
        dev->ram[(addr + (uint32_t) i) & (PC9801_83_RAM_SIZE - 1)] = buf[i];
}

static uint8_t
pc9801_83_window_readb(uint32_t addr, void *priv)
{
    const pc9801_83_t *dev = (const pc9801_83_t *) priv;

    return dev->ram[(dev->bank * PC9801_83_WINDOW_SIZE) + (addr & (PC9801_83_WINDOW_SIZE - 1))];
}

static uint16_t
pc9801_83_window_readw(uint32_t addr, void *priv)
{
    return (uint16_t) pc9801_83_window_readb(addr, priv) |
           ((uint16_t) pc9801_83_window_readb(addr + 1, priv) << 8);
}

static uint32_t
pc9801_83_window_readl(uint32_t addr, void *priv)
{
    return (uint32_t) pc9801_83_window_readw(addr, priv) |
           ((uint32_t) pc9801_83_window_readw(addr + 2, priv) << 16);
}

static void
pc9801_83_window_writeb(uint32_t addr, uint8_t val, void *priv)
{
    pc9801_83_t *dev = (pc9801_83_t *) priv;

    dev->ram[(dev->bank * PC9801_83_WINDOW_SIZE) + (addr & (PC9801_83_WINDOW_SIZE - 1))] = val;
}

static void
pc9801_83_window_writew(uint32_t addr, uint16_t val, void *priv)
{
    pc9801_83_window_writeb(addr, val & 0xff, priv);
    pc9801_83_window_writeb(addr + 1, (val >> 8) & 0xff, priv);
}

static void
pc9801_83_window_writel(uint32_t addr, uint32_t val, void *priv)
{
    pc9801_83_window_writew(addr, val & 0xffff, priv);
    pc9801_83_window_writew(addr + 2, (val >> 16) & 0xffff, priv);
}

static void
pc9801_83_update_window(pc9801_83_t *dev)
{
    mem_mapping_set_addr(&dev->window, dev->mem_base, PC9801_83_WINDOW_SIZE);

    if (dev->window_on)
        mem_mapping_enable(&dev->window);
    else
        mem_mapping_disable(&dev->window);
}

static uint8_t
pc9801_83_asic_read(pc9801_83_t *dev)
{
    switch (dev->reg_addr) {
        case SNECR_MEMBS:
            return dev->membs;

        case SNECR_MEMSEL:
            return (dev->mem_base >> 13) & 0x0f;

        case SNECR_IRQSEL:
            return dev->irq_enc;

        case SNECR_EEP:
            return nmc93cxx_eeprom_read(dev->eeprom) ? SNECR_EEP_DO : 0x00;

        case SNECR_IDENT:
            return SNECR_IDENT_LEGACY_CBUS;

        default:
            return 0xff;
    }
}

static void
pc9801_83_asic_write(pc9801_83_t *dev, uint8_t val)
{
    switch (dev->reg_addr) {
        case SNECR_MEMBS:
            dev->membs     = val & 0x7f;
            dev->bank      = (val >> 2) & 0x0f;
            dev->window_on = !!(val & SNECR_MEMBS_BSEN);
            pc9801_83_update_window(dev);
            break;

        case SNECR_MEMSEL:
            dev->mem_base = 0xc0000U + (((uint32_t) (val & 0x0f)) << 13);
            pc9801_83_update_window(dev);
            break;

        case SNECR_IRQSEL: {
            uint8_t enc = val & 0x07;

            if ((enc > 6) || (enc == dev->irq_enc))
                break;

            picintclevel(1u << dev->irq, &dev->irq_state);
            dev->irq_enc = enc;
            dev->irq     = pc9801_83_irq_table[enc];
            pc9801_83_update_irq(dev);
            break;
        }

        case SNECR_EEP:
            nmc93cxx_eeprom_write(dev->eeprom,
                                  !!(val & SNECR_EEP_CS), !!(val & SNECR_EEP_SK),
                                  !!(val & SNECR_EEP_DI));
            break;

        default:
            break;
    }
}

static uint8_t
pc9801_83_io_readb(uint16_t port, void *priv)
{
    pc9801_83_t *dev = (pc9801_83_t *) priv;

    switch (port - dev->io_base) {
        case SNEC_CTRL:
            return (uint8_t) (dp8393x_reg_read(&dev->sonic, dev->reg_addr) & 0xff);

        case SNEC_CTRLB:
            return pc9801_83_asic_read(dev);

        case SNEC_ADDR:
            return dev->reg_addr;

        default:
            return 0xff;
    }
}

static uint16_t
pc9801_83_io_readw(uint16_t port, void *priv)
{
    pc9801_83_t *dev = (pc9801_83_t *) priv;

    if ((port - dev->io_base) == SNEC_CTRL)
        return dp8393x_reg_read(&dev->sonic, dev->reg_addr);

    return (uint16_t) pc9801_83_io_readb(port, priv) |
           ((uint16_t) pc9801_83_io_readb(port + 1, priv) << 8);
}

static void
pc9801_83_io_writeb(uint16_t port, uint8_t val, void *priv)
{
    pc9801_83_t *dev = (pc9801_83_t *) priv;
    uint16_t     cur;

    switch (port - dev->io_base) {
        case SNEC_CTRL:
            cur = dp8393x_reg_read(&dev->sonic, dev->reg_addr);
            dp8393x_reg_write(&dev->sonic, dev->reg_addr, (uint16_t) ((cur & 0xff00) | val));
            break;

        case SNEC_CTRLB:
            pc9801_83_asic_write(dev, val);
            break;

        case SNEC_ADDR:
            dev->reg_addr = val;
            break;

        default:
            break;
    }
}

static void
pc9801_83_io_writew(uint16_t port, uint16_t val, void *priv)
{
    pc9801_83_t *dev = (pc9801_83_t *) priv;

    if ((port - dev->io_base) == SNEC_CTRL) {
        dp8393x_reg_write(&dev->sonic, dev->reg_addr, val);
        return;
    }

    pc9801_83_io_writeb(port, val & 0xff, priv);
    pc9801_83_io_writeb(port + 1, (val >> 8) & 0xff, priv);
}

static void
pc9801_83_eeprom_defaults(pc9801_83_t *dev)
{
    uint16_t *data = dev->eeprom_defaults;
    uint8_t   sum;

    memset(data, 0, 64 * sizeof(uint16_t));

    /* snc(4) reads words 4-6 as the station address and XORs bytes 6..13
       against byte 14; bytes 6/7 (key) are zero on the reference layout. */
    data[4] = (uint16_t) ((dev->mac[0] << 8) | dev->mac[1]);
    data[5] = (uint16_t) ((dev->mac[2] << 8) | dev->mac[3]);
    data[6] = (uint16_t) ((dev->mac[4] << 8) | dev->mac[5]);
    sum     = (uint8_t) (dev->mac[0] ^ dev->mac[1] ^ dev->mac[2] ^
                         dev->mac[3] ^ dev->mac[4] ^ dev->mac[5]);
    data[7] = (uint16_t) (sum << 8);
}

static void
pc9801_83_reset(void *priv)
{
    pc9801_83_t *dev = (pc9801_83_t *) priv;

    dev->membs     = 0x00;
    dev->bank      = 0x00;
    dev->window_on = false;
    pc9801_83_update_window(dev);
    dp8393x_reset(&dev->sonic);
    pc9801_83_update_irq(dev);
}

static void *
pc9801_83_init(const device_t *info)
{
    pc9801_83_t *dev = (pc9801_83_t *) calloc(1, sizeof(pc9801_83_t));
    nmc93cxx_eeprom_params_t params;
    char                     filename[1024];
    int32_t                  mac_cfg;
    int                      enc = -1;

    if (!dev)
        return NULL;

    dev->io_base  = (uint16_t) device_get_config_int("base");
    dev->mem_base = (uint32_t) device_get_config_hex20("mem_base");
    dev->irq      = (uint8_t) device_get_config_int("irq");
    dev->variant  = (uint8_t) info->local;

    for (int i = 0; i < 7; i++) {
        if (pc9801_83_irq_table[i] == dev->irq) {
            enc = (int) i;
            break;
        }
    }
    if ((enc < 0) || ((dev->mem_base & ~0x1e000U) != 0xc0000U)) {
        pclog("[PC98-83] init rejected invalid config: IRQ=%u MEM=%05X\n",
              dev->irq, dev->mem_base);
        free(dev);
        return NULL;
    }
    dev->irq_enc = (uint8_t) enc;

    /* The station address carries the board identity: NEC OUI, the legacy
       C-Bus series byte, and the 83/84 variant in bit 7 of byte 4 (snc(4)
       snc_nec16_detect_type); a configured MAC only replaces bytes 4-5. */
    dev->mac[0] = 0x00;
    dev->mac[1] = 0x00;
    dev->mac[2] = 0x4c;
    dev->mac[3] = 0xa5;
    dev->mac[4] = (dev->variant == 1) ? 0x80 : 0x00;
    dev->mac[5] = (uint8_t) random_generate();

    mac_cfg = device_get_config_mac("mac", -1);
    if (mac_cfg >= 0) {
        dev->mac[4] = (uint8_t) ((mac_cfg >> 8) & 0xff);
        dev->mac[5] = (uint8_t) (mac_cfg & 0xff);
    }

    pc9801_83_eeprom_defaults(dev);

    params.type            = NMC_93C46_x16_64;
    params.default_content = dev->eeprom_defaults;
    snprintf(filename, sizeof(filename), "nmc93cxx_eeprom_%s_%d.nvr",
             info->internal_name, device_get_instance());
    params.filename = filename;
    dev->eeprom     = device_add_inst_params(&nmc93cxx_device, device_get_instance(), &params);

    dp8393x_init(&dev->sonic, SONIC_SR_DP83934, SONIC_DCR2_MASK_DP83934,
                 0x0000, false,
                 pc9801_83_sonic_mem_read, pc9801_83_sonic_mem_write,
                 pc9801_83_sonic_irq, dev);

    mem_mapping_add(&dev->window, dev->mem_base, PC9801_83_WINDOW_SIZE,
                    pc9801_83_window_readb, pc9801_83_window_readw, pc9801_83_window_readl,
                    pc9801_83_window_writeb, pc9801_83_window_writew, pc9801_83_window_writel,
                    NULL, MEM_MAPPING_EXTERNAL, dev);
    mem_mapping_disable(&dev->window);

    dev->sonic.nic = network_attach(dev, dev->mac, pc9801_83_rx, pc9801_83_set_link_state);

    io_sethandler(dev->io_base, SNEC_NPORTS,
                  pc9801_83_io_readb, pc9801_83_io_readw, NULL,
                  pc9801_83_io_writeb, pc9801_83_io_writew, NULL,
                  dev);

    pc9801_83_log("[PC98-83] initialized: %s I/O=%04X MEM=%05X IRQ=%u MAC=%02X:%02X:%02X:%02X:%02X:%02X\n",
                  (dev->variant == 1) ? "PC-9801-84" : "PC-9801-83",
                  dev->io_base, dev->mem_base, dev->irq,
                  dev->mac[0], dev->mac[1], dev->mac[2],
                  dev->mac[3], dev->mac[4], dev->mac[5]);

    return dev;
}

static void
pc9801_83_close(void *priv)
{
    pc9801_83_t *dev = (pc9801_83_t *) priv;

    io_removehandler(dev->io_base, SNEC_NPORTS,
                     pc9801_83_io_readb, pc9801_83_io_readw, NULL,
                     pc9801_83_io_writeb, pc9801_83_io_writew, NULL,
                     dev);
    picintclevel(1u << dev->irq, &dev->irq_state);
    dp8393x_close(&dev->sonic);
    free(dev);
}

// clang-format off
static const device_config_t pc9801_83_config[] = {
    {
        .name           = "base",
        .description    = "I/O base",
        .type           = CONFIG_SELECTION,
        .default_string = NULL,
        .default_int    = 0x0888,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "0888H", .value = 0x0888 },
            { .description = "1888H", .value = 0x1888 },
            { .description = "2888H", .value = 0x2888 },
            { .description = "3888H", .value = 0x3888 },
            { .description = ""                       }
        },
        .bios           = { { 0 } }
    },
    {
        .name           = "mem_base",
        .description    = "Memory window base",
        .type           = CONFIG_HEX20,
        .default_string = NULL,
        .default_int    = 0xc0000,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "C0000H", .value = 0xc0000 },
            { .description = "C8000H", .value = 0xc8000 },
            { .description = "D0000H", .value = 0xd0000 },
            { .description = "D8000H", .value = 0xd8000 },
            { .description = ""                         }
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
            { .description = "IRQ 3",  .value = 3 },
            { .description = "IRQ 5",  .value = 5 },
            { .description = "IRQ 6",  .value = 6 },
            { .description = "IRQ 9",  .value = 9 },
            { .description = "IRQ 10", .value = 10 },
            { .description = "IRQ 12", .value = 12 },
            { .description = "IRQ 13 (PC-98 mouse clock)", .value = 13 },
            { .description = ""                                           }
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

const device_t pc9801_83_device = {
    .name          = "NEC PC-9801-83",
    .internal_name = "pc9801_83",
    .flags         = DEVICE_CBUS,
    .local         = 0,
    .init          = pc9801_83_init,
    .close         = pc9801_83_close,
    .reset         = pc9801_83_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = pc9801_83_config
};

const device_t pc9801_84_device = {
    .name          = "NEC PC-9801-84",
    .internal_name = "pc9801_84",
    .flags         = DEVICE_CBUS,
    .local         = 1,
    .init          = pc9801_83_init,
    .close         = pc9801_83_close,
    .reset         = pc9801_83_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = pc9801_83_config
};
