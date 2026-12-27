/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Definitions for the Cobalt I/O ASIC device emulation.
 *
 * Authors: Dmitry Borisov, <di.sean@protonmail.com>
 *
 *          Copyright 2024 Dmitry Borisov
 */
#pragma once
#include <stdio.h>

/* 100 MHz */
#define VW_COBALT_CLOCK_FREQ    100000000

#define VW_CO_CPU_IO_BASE                   0xC2000000
#define VW_CO_CPU_IO_SIZE                   0x02000000
#define VW_CO_CPU_IO_DECODE_MASK            0x0000007C
#define VW_CO_CPU_REGS_SIZE                 0x00000080

#define VW_CO_CPU_REG_00                    (0x00 / 4)
#define VW_CO_CPU_REG_04                    (0x04 / 4)
#define VW_CO_CPU_REG_REVISION              (0x08 / 4)
#define VW_CO_CPU_REG_CTRL                  (0x10 / 4)
#define VW_CO_CPU_REG_18                    (0x18 / 4)
#define VW_CO_CPU_REG_STAT                  (0x20 / 4)
#define VW_CO_CPU_REG_28                    (0x28 / 4)
#define VW_CO_CPU_REG_TIMER_AUTO_RELOAD     (0x30 / 4)
#define VW_CO_CPU_REG_TIMER_VALUE           (0x38 / 4)
#define VW_CO_CPU_REG_40                    (0x40 / 4)
#define VW_CO_CPU_REG_48                    (0x48 / 4)

#define VW_CO_CPU_REV_A4   0xA4
#define VW_CO_CPU_REV_A5   0xA5

/* CO_CPU_CTRL bits (Linux mach-visws/cobalt.h, CO_CTRL_*): the timer runs
   while TIMERUN is set and its interrupt is masked while TIMEMASK is. */
#define VW_CO_CPU_TIMERUN       0x04
#define VW_CO_CPU_TIMEMASK      0x08

/* CO_CPU_STAT bits: the timer's interrupt is pending; writing a zero to the
   bit clears it (CO_STAT_TIMEINTR). */
#define VW_CO_CPU_STAT_TIMEINTR 0x02

/* ****************************************************************************/

#define VW_CO_APIC_IO_BASE                   0xC4000000
#define VW_CO_APIC_IO_SIZE                   0x02000000
#define VW_CO_APIC_IO_DECODE_MASK            0x00000FFF // TODO

/* The input the 8259's INTR reaches the APIC on, the serial/floppy/
   parallel IRQs with it (Linux mach-visws/cobalt.h, CO_APIC_8259). */
#define VW_CO_APIC_8259_INPUT                12

/* The Cobalt timer and cache interrupt (CO_APIC_CPU). */
#define VW_CO_APIC_CPU_INPUT                 28

/* The display and the rendering engine each have an input of their own; the
   miniport connects both (level and vector 0x18/0x19 in its start routine). */
#define VW_CO_APIC_AS                        24
#define VW_CO_APIC_RE                        25

/* ****************************************************************************/

#define VW_CO_MEM_IO_BASE                   0xC6000000
#define VW_CO_MEM_IO_SIZE                   0x02000000
#define VW_CO_MEM_IO_DECODE_MASK            0x000000FC
#define VW_CO_MEM_REGS_SIZE                 0x00000100

#define VW_CO_MEM_REG_RAM_BUS_CTRL       (0x00 / 4)
#define VW_CO_MEM_REG_TIMER_AUTO_RELOAD  (0x08 / 4)
#define VW_CO_MEM_REG_TIMER_VALUE        (0x10 / 4)
#define VW_CO_MEM_REG_ERROR_STATUS       (0x18 / 4)
#define VW_CO_MEM_REG_38                 (0x38 / 4)
#define VW_CO_MEM_REG_40                 (0x40 / 4)
#define VW_CO_MEM_REG_DIMM_STATUS_CTRL   (0x48 / 4)
#define VW_CO_MEM_REG_BANK_A_128_CTRL    (0x50 / 4)
#define VW_CO_MEM_REG_BANK_A_256_CTRL    (0x58 / 4)
#define VW_CO_MEM_REG_BANK_A_384_CTRL    (0x60 / 4)
#define VW_CO_MEM_REG_BANK_A_512_CTRL    (0x68 / 4)
#define VW_CO_MEM_REG_BANK_B_128_CTRL    (0x70 / 4)
#define VW_CO_MEM_REG_BANK_B_256_CTRL    (0x78 / 4)
#define VW_CO_MEM_REG_BANK_B_384_CTRL    (0x80 / 4)
#define VW_CO_MEM_REG_BANK_B_512_CTRL    (0x88 / 4)
#define VW_CO_MEM_REG_BANK_C_128_CTRL    (0x90 / 4)
#define VW_CO_MEM_REG_BANK_C_256_CTRL    (0x98 / 4)
#define VW_CO_MEM_REG_BANK_C_384_CTRL    (0xA0 / 4)
#define VW_CO_MEM_REG_BANK_C_512_CTRL    (0xA8 / 4)
#define VW_CO_MEM_REG_BANK_D_128_CTRL    (0xB0 / 4)
#define VW_CO_MEM_REG_BANK_D_256_CTRL    (0xB8 / 4)
#define VW_CO_MEM_REG_BANK_D_384_CTRL    (0xC0 / 4)
#define VW_CO_MEM_REG_BANK_D_512_CTRL    (0xC8 / 4)

#define VW_CO_MEM_STATUS_CLEAR             0x00000000

/* ****************************************************************************/

/* For some reason, this 4-byte only register is spread over 32 MB of MMIO space */
#define VW_CO_GFX_INT_STATUS_IO_BASE                   0xCA000000
#define VW_CO_GFX_INT_STATUS_IO_SIZE                   0x02000000
#define VW_CO_GFX_INT_STATUS_IO_DECODE_MASK            0x00000004

/* ****************************************************************************/

typedef struct co_t
{
    mem_mapping_t cpu_mapping;
    mem_mapping_t mem_mapping;
    mem_mapping_t gfx_mapping;
    mem_mapping_t gfx_mapping_interrupt_status;
    mem_mapping_t gfx_pkt_win_mapping;
    mem_mapping_t gfx_pkt_win_c_mapping;
    mem_mapping_t gfx_fb_win_mapping;
    struct {
        uint32_t regs[VW_CO_CPU_REGS_SIZE / sizeof(uint32_t)];
        uint64_t last_timer_tsc;
        uint8_t  timer_irq_level;
        pc_timer_t countdown_timer;
    } cpu;
    struct {
        uint32_t regs[VW_CO_MEM_REGS_SIZE / sizeof(uint32_t)];
        pc_timer_t countdown_timer;
    } mem;
    struct {
        uint32_t   interrupt_status;
        /* Rendering engine aperture state (vid_sgi_cobalt.c). */
        uint32_t   ctrl[0x30 / sizeof(uint32_t)];   /* 0x10000.. */
        uint32_t   shadow[3];                       /* 0x185C0.. */
        uint32_t   tlb[(0x4000 + 0x200) / 8];        /* 0x8000..0xC200 */
        uint32_t   c010;                             /* 0xC010 descriptor/base */
        uint32_t   reg_18800;                        /* 0x18800 context switch value */
        FILE      *trace;
        /* Doorbell FIFO. Entries name chains in guest RAM. */
        uint32_t   fifo_page[64];
        uint32_t   fifo_head, fifo_count, packet_us;
        uint32_t   chain_count, chain_user, chain_desc;
        uint32_t   busy;                             /* packet in flight */
        uint32_t   pkt_page;                         /* page of the packet in flight */
        uint32_t   kick_pending;                     /* deferred doorbell while busy */
        uint32_t   grm_tlb[4096];                    /* GRM stream-loaded page table (PFN) */
        uint32_t   grm_desc[64];                     /* GRM descriptor words by descid */
        /* GRM 2D drawing state (persists across user packets). */
        uint32_t   grm_tag_dst;                      /* 0x91AA0020 destination tag */
        uint32_t   grm_tag_src;                      /* 0x93CC0080 source tag */
        uint32_t   grm_mode;                         /* 0x80003020 mode */
        uint32_t   grm_rop;                          /* 0x92CA9020 raster op */
        uint32_t   grm_src_mode;                     /* 0x91EA2040 source mode */
        uint32_t   grm_color0;                       /* 0x91CA1020 background color */
        uint32_t   grm_color1;                       /* 0x18E84020 foreground/solid color */
        uint32_t   grm_pattern[2];                   /* 0x04A42040 8x8 monochrome brush */
        uint32_t   grm_mask;                         /* 0x04841020 32-bit pixel mask */
        uint32_t   grm_mask_ctl;                     /* 0x04640020 mask control */
        uint32_t   grm_origin;                       /* 0x9845B020 (y<<16 | x) origin */
        uint32_t   grm_clip[5][2];                   /* 0x98250160 inclusive destination bounds */
        uint32_t   grm_clip_count;
        uint32_t   grm_key_ctl, grm_key;             /* 0x924A5040 source color key */
        uint32_t   grm_draw_cmd;                     /* 0x18002020 primitive control */
        uint32_t   grm_solid_active;                 /* solid quad state from 0x18E84020 */
        uint32_t   grm_nverts;                       /* collected 0x18A33060 vertices */
        uint32_t   grm_nqverts;                      /* collected 0x18A33068 vertices */
        uint32_t   last_draw_seq;                    /* last drawn user packet serial */
        float      grm_vx[4];
        float      grm_vy[4];
        uint32_t   grm_qu[4][4];                     /* 0x18A33068 raw quad words */
        pc_timer_t complete_timer;
        pc_timer_t vblank_timer;
        pc_timer_t vblank_low_timer;
    } gfx;
} co_t;

extern const device_t cobalt_device;

void
cobalt_cpu_init(co_t *dev);

void
cobalt_gfx_init(co_t *dev);

void
cobalt_mem_init(co_t *dev);
