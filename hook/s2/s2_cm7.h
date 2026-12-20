/* SPDX-License-Identifier: MIT */
/*
 * s2_cm7.h — ARM Cortex-M7 architectural primitives (SCB, VTOR, MPU, DWT, SysTick, barriers).
 */
#ifndef S2_CM7_H
#define S2_CM7_H

#include <stdint.h>
#include "s2_hw.h"

/* System Control Block (SCB) */
#define CM7_SCB_CPUID    0xe000ed00u
#define CM7_SCB_VTOR     0xe000ed08u
#define CM7_SCB_CCR      0xe000ed14u
#define CM7_SCB_CCSIDR   0xe000ed80u
#define CM7_SCB_CSSELR   0xe000ed84u
#define CM7_SCB_CPACR    0xe000ed88u
#define CM7_SCB_DCIMVAC  0xe000ef5cu
#define CM7_SCB_DCISW    0xe000ef60u
#define CM7_SCB_DCCMVAC  0xe000ef68u

/* Memory Protection Unit (MPU) */
#define CM7_MPU_TYPE     0xe000ed90u
#define CM7_MPU_CTRL     0xe000ed94u
#define CM7_MPU_RNR      0xe000ed98u
#define CM7_MPU_RBAR     0xe000ed9cu
#define CM7_MPU_RASR     0xe000eda0u

/* Data Watchpoint & Trace (DWT) cycle counter */
#define CM7_DEMCR        0xe000edfcu
#define CM7_DWT_CTRL     0xe0001000u
#define CM7_DWT_CYCCNT   0xe0001004u
#define CM7_DWT_LAR      0xe0001fb0u

/* SysTick */
#define CM7_SYST_CSR     0xe000e010u
#define CM7_SYST_RVR     0xe000e014u
#define CM7_SYST_CVR     0xe000e018u

/* MPU RASR helper constants matching stock stock AP firmware @ 0x37574 */
#define CM7_MPU_ENABLE          (1u << 0)
#define CM7_MPU_PRIVDEFENA      (1u << 2)

#define CM7_RASR_SIZE_16K       (13u << 1)
#define CM7_RASR_SIZE_64K       (15u << 1)
#define CM7_RASR_SIZE_128K      (16u << 1)
#define CM7_RASR_SIZE_512K      (18u << 1)
#define CM7_RASR_SIZE_1M        (19u << 1)
#define CM7_RASR_SIZE_2M        (20u << 1)
#define CM7_RASR_SIZE_4M        (21u << 1)
#define CM7_RASR_SIZE_512M      (28u << 1)

/* Attributes matching verified AP MPU entries (TEX/C/B/S/AP/XN + ENABLE) */
#define CM7_RASR_ATTR_ITCM_RX     0x06080001u  /* Normal RO, executable */
#define CM7_RASR_ATTR_RAM_RW_XN   0x13080001u  /* Normal non-cacheable RW, XN */
#define CM7_RASR_ATTR_RAM_WBWA_XN 0x130b0001u  /* Normal WB-WA cacheable RW, XN (TEX=1,C=1,B=1) */
#define CM7_RASR_ATTR_DEV_RW_XN   0x13010001u  /* Device RW, XN */
#define CM7_RASR_ATTR_PPB_RW_XN   0x13000001u  /* Strongly-ordered RW, XN */

static inline void cm7_dsb(void) { __asm__ volatile("dsb sy" ::: "memory"); }
static inline void cm7_isb(void) { __asm__ volatile("isb sy" ::: "memory"); }
static inline void cm7_dmb(void) { __asm__ volatile("dmb sy" ::: "memory"); }
static inline void cm7_nop(void) { __asm__ volatile("nop"); }
static inline void cm7_wfi(void) { __asm__ volatile("wfi" ::: "memory"); }
static inline void cm7_irq_disable(void) { __asm__ volatile("cpsid i" ::: "memory"); }
static inline void cm7_irq_enable(void)  { __asm__ volatile("cpsie i" ::: "memory"); }

static inline void cm7_fpu_enable(void)
{
    S2_REG32(CM7_SCB_CPACR) |= (0xfu << 20); /* Full access to CP10 & CP11 (FPv5) */
    cm7_dsb();
    cm7_isb();
}

static inline void cm7_dcache_enable(void)
{
    if (S2_REG32(CM7_SCB_CCR) & (1u << 16)) return;
    S2_REG32(CM7_SCB_CSSELR) = 0u; /* Select L1 D-Cache */
    cm7_dsb();
    uint32_t ccsidr = S2_REG32(CM7_SCB_CCSIDR);
    uint32_t sets   = ((ccsidr >> 13) & 0x7fffu);
    uint32_t ways   = ((ccsidr >> 3)  & 0x3ffu);
    for (uint32_t s = 0u; s <= sets; s++) {
        for (uint32_t w = 0u; w <= ways; w++) {
            S2_REG32(CM7_SCB_DCISW) = (w << 30) | (s << 5);
        }
    }
    cm7_dsb();
    S2_REG32(CM7_SCB_CCR) |= (1u << 16); /* Enable L1 D-Cache */
    cm7_dsb();
    cm7_isb();
}

static inline void cm7_dcache_invalidate_range(uint32_t addr, uint32_t len)
{
    uint32_t start = addr & ~31u;
    uint32_t end   = (addr + len + 31u) & ~31u;
    cm7_dsb();
    for (uint32_t a = start; a < end; a += 32u) {
        S2_REG32(CM7_SCB_DCIMVAC) = a;
    }
    cm7_dsb();
    cm7_isb();
}

static inline void cm7_dcache_clean_range(uint32_t addr, uint32_t len)
{
    uint32_t start = addr & ~31u;
    uint32_t end   = (addr + len + 31u) & ~31u;
    cm7_dsb();
    for (uint32_t a = start; a < end; a += 32u) {
        S2_REG32(CM7_SCB_DCCMVAC) = a;
    }
    cm7_dsb();
    cm7_isb();
}

static inline void cm7_dwt_init(void)
{
    S2_REG32(CM7_DEMCR) |= (1u << 24);        /* TRCENA */
    S2_REG32(CM7_DWT_LAR) = 0xc5acce55u;      /* Unlock DWT on Cortex-M7 */
    S2_REG32(CM7_DWT_CYCCNT) = 0u;
    S2_REG32(CM7_DWT_CTRL) |= 1u;             /* CYCCNTENA */
}

static inline uint32_t cm7_cycles(void)
{
    return S2_REG32(CM7_DWT_CYCCNT);
}

static inline void cm7_delay_cycles(uint32_t cycles)
{
    uint32_t t0 = cm7_cycles();
    while ((uint32_t)(cm7_cycles() - t0) < cycles) {
        cm7_nop();
    }
}

static inline void cm7_mpu_set_region(uint32_t idx, uint32_t base,
                                      uint32_t size_enc, uint32_t attr)
{
    S2_REG32(CM7_MPU_RNR)  = idx;
    S2_REG32(CM7_MPU_RBAR) = base;
    S2_REG32(CM7_MPU_RASR) = attr | size_enc;
}

/*
 * Install a clean SDK MPU map for standalone AP firmware, derived from stock
 * stock AP firmware @ 0x37574 plus full 4 MiB SHARERAM (0x73000000) and CP/L1C ITCM access.
 */
static inline void s2_ap_mpu_init_sdk(void)
{
    cm7_dsb();
    S2_REG32(CM7_MPU_CTRL) = 0u;

    /* R0: AP ITCM 0x00000000 (1 MiB, RX) */
    cm7_mpu_set_region(0u, 0x00000000u, CM7_RASR_SIZE_1M,   CM7_RASR_ATTR_ITCM_RX);
    /* R1: AP DTCM 0x20000000 (1 MiB, RW/XN) */
    cm7_mpu_set_region(1u, 0x20000000u, CM7_RASR_SIZE_1M,   CM7_RASR_ATTR_RAM_RW_XN);
    /* R2: Peripherals 0x40000000 (512 MiB, Device RW/XN) */
    cm7_mpu_set_region(2u, 0x40000000u, CM7_RASR_SIZE_512M, CM7_RASR_ATTR_DEV_RW_XN);
    /* R3: LK / IPC / NVRAM SRAM 0x61000000 (2 MiB, RW/XN) */
    cm7_mpu_set_region(3u, 0x61000000u, CM7_RASR_SIZE_2M,   CM7_RASR_ATTR_RAM_RW_XN);
    /* R4: CP ITCM 0x70000000 (1 MiB, RW/XN) */
    cm7_mpu_set_region(4u, 0x70000000u, CM7_RASR_SIZE_1M,   CM7_RASR_ATTR_RAM_RW_XN);
    /* R5: CP DTCM 0x70200000 (1 MiB, RW/XN) */
    cm7_mpu_set_region(5u, 0x70200000u, CM7_RASR_SIZE_1M,   CM7_RASR_ATTR_RAM_RW_XN);
    /* R6: L1C DTCM 0x71200000 (1 MiB, RW/XN) */
    cm7_mpu_set_region(6u, 0x71200000u, CM7_RASR_SIZE_1M,   CM7_RASR_ATTR_RAM_RW_XN);
    /* R7: DSP bus window 0x72000000 (512 KiB, RW/XN) */
    cm7_mpu_set_region(7u, 0x72000000u, CM7_RASR_SIZE_512K, CM7_RASR_ATTR_RAM_RW_XN);
    /* R8: Full SHARERAM 0x73000000 (4 MiB, RW/XN) */
    cm7_mpu_set_region(8u, 0x73000000u, CM7_RASR_SIZE_4M,   CM7_RASR_ATTR_RAM_RW_XN);
    /* R9: Cortex-M7 PPB 0xe0000000 (1 MiB, Strongly-ordered RW/XN) */
    cm7_mpu_set_region(9u, 0xe0000000u, CM7_RASR_SIZE_1M,   CM7_RASR_ATTR_PPB_RW_XN);
    /* R10: L1C ITCM 0x71000000 (1 MiB, non-cacheable RW/XN) */
    cm7_mpu_set_region(10u, 0x71000000u, CM7_RASR_SIZE_1M,  CM7_RASR_ATTR_RAM_RW_XN);
    /* R11: Phase C DSP->AP SHARERAM staging 0x73310000 (64 KiB, WB-WA cacheable, overrides R8!) */
    cm7_mpu_set_region(11u, 0x73310000u, CM7_RASR_SIZE_64K, CM7_RASR_ATTR_RAM_WBWA_XN);

    S2_REG32(CM7_MPU_CTRL) = CM7_MPU_ENABLE | CM7_MPU_PRIVDEFENA;
    cm7_dsb();
    cm7_isb();
    cm7_dcache_enable();
}

/*
 * Install a clean non-cacheable SDK MPU map for standalone CP firmware, covering
 * local ITCM/DTCM, peripherals (including 0x48112000 mailbox & 0x5204xxxx RXDFE),
 * IPC SRAM (0x61000000), L1C DTCM (0x71200000), and SHARERAM (0x73000000).
 */
static inline void s2_cp_mpu_init_sdk(void)
{
    cm7_dsb();
    S2_REG32(CM7_MPU_CTRL) = 0u;

    /* R0: CP local ITCM 0x00000000 (1 MiB, RX) */
    cm7_mpu_set_region(0u, 0x00000000u, CM7_RASR_SIZE_1M,   CM7_RASR_ATTR_ITCM_RX);
    /* R1: CP local DTCM 0x20000000 (1 MiB, non-cacheable RW/XN) */
    cm7_mpu_set_region(1u, 0x20000000u, CM7_RASR_SIZE_1M,   CM7_RASR_ATTR_RAM_RW_XN);
    /* R2: Peripherals 0x40000000 (512 MiB, Device RW/XN) */
    cm7_mpu_set_region(2u, 0x40000000u, CM7_RASR_SIZE_512M, CM7_RASR_ATTR_DEV_RW_XN);
    /* R3: IPC / NVRAM SRAM 0x61000000 (2 MiB, non-cacheable RW/XN) */
    cm7_mpu_set_region(3u, 0x61000000u, CM7_RASR_SIZE_2M,   CM7_RASR_ATTR_RAM_RW_XN);
    /* R4: L1C DTCM 0x71200000 (1 MiB, non-cacheable RW/XN) */
    cm7_mpu_set_region(4u, 0x71200000u, CM7_RASR_SIZE_1M,   CM7_RASR_ATTR_RAM_RW_XN);
    /* R5: DSP bus window 0x72000000 (512 KiB, non-cacheable RW/XN) */
    cm7_mpu_set_region(5u, 0x72000000u, CM7_RASR_SIZE_512K, CM7_RASR_ATTR_RAM_RW_XN);
    /* R6: Full SHARERAM 0x73000000 (4 MiB, non-cacheable RW/XN) */
    cm7_mpu_set_region(6u, 0x73000000u, CM7_RASR_SIZE_4M,   CM7_RASR_ATTR_RAM_RW_XN);
    /* R7: Cortex-M7 PPB 0xe0000000 (1 MiB, Strongly-ordered RW/XN) */
    cm7_mpu_set_region(7u, 0xe0000000u, CM7_RASR_SIZE_1M,   CM7_RASR_ATTR_PPB_RW_XN);
    /* R8: L1C ITCM 0x71000000 (1 MiB, non-cacheable RW/XN) */
    cm7_mpu_set_region(8u, 0x71000000u, CM7_RASR_SIZE_1M,   CM7_RASR_ATTR_RAM_RW_XN);
    /* R9: Phase D DSP<->CP SHARERAM staging 0x73310000 (64 KiB, WB-WA cacheable, overrides R6!) */
    cm7_mpu_set_region(9u, 0x73310000u, CM7_RASR_SIZE_64K,  CM7_RASR_ATTR_RAM_WBWA_XN);

    S2_REG32(CM7_MPU_CTRL) = CM7_MPU_ENABLE | CM7_MPU_PRIVDEFENA;
    cm7_dsb();
    cm7_isb();
    cm7_dcache_enable();
}

#endif /* S2_CM7_H */
