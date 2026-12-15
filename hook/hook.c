// SPDX-License-Identifier: MIT
// Copyright (c) 2026 LAP87 and contributors (https://github.com/LAP87/OpenDJI, sdr/s2_ap_hook.c)
/*
 * The receive hook: a task of ours in the radio's application core (Sparrow2, Cortex-M7), which sends
 * the receiver's samples over a USB channel the firmware leaves unused. Goggles 3, fw 01.00.1600.
 *
 * view/load.c puts it into free instruction RAM at 0x51000 and into the firmware's list of start
 * functions in place of omc_init, which it calls. Its data lives where the boot loader was. It only
 * receives: writes to the transmitter and to the cores' release registers are refused.
 *
 * Reduced from OpenDJI's hook to what view/radio.c uses; the protocol is the same, so OpenDJI's
 * s2_usb3_ctl works with it (ping, read, tune, streampk, restore).
 */
#include <stdint.h>
#include <stddef.h>

#include "../view/iq_pack.h"
#include "../view/antenna.h"
#include "cp_offload.h"

typedef int      (*omc_init_fn)(void);
typedef int      (*kal_task_create_fn)(void **handle, const void *attr);
typedef void     (*vtask_delay_fn)(uint32_t ticks);
typedef uint32_t (*xtask_tick_fn)(void);
typedef void    *(*dev_find_name_fn)(const char *name);
typedef void    *(*dev_open_id_fn)(uint32_t dev_id, uint16_t flags);
typedef int      (*dev_read_fn)(void *dev, uint32_t off, void *buf, uint32_t len);
typedef int      (*dev_write_fn)(void *dev, uint32_t off, const void *buf, uint32_t len);

/* The firmware's functions (Thumb: bit 0 set) */
#define STOCK_OMC_INIT   ((omc_init_fn)0x0000a625u)
#define KAL_TASK_CREATE  ((kal_task_create_fn)0x0001e3d1u)
#define VTASK_DELAY      ((vtask_delay_fn)0x00031809u)
#define XTASK_GET_TICK   ((xtask_tick_fn)0x000350edu)
#define DEV_FIND_NAME    ((dev_find_name_fn)0x0000e311u)
#define DEV_OPEN_ID      ((dev_open_id_fn)0x0000e36du)
#define DEV_READ         ((dev_read_fn)0x0000e399u)
#define DEV_WRITE        ((dev_write_fn)0x0000e425u)

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))
#define REG16(addr) (*(volatile uint16_t *)(uintptr_t)(addr))

/* Cortex-M7 MPU registers */
#define MPU_RNR   0xe000ed98u
#define MPU_RBAR  0xe000ed9cu
#define MPU_RASR  0xe000eda0u

/* The receiver's sample dump: its engine, and its control word in the physical layer core's RAM */
#define L1C_DUMP_BASE_PTR  0x71202780u
#define L1C_RXDFE_DUMP_CTL 0x71203634u
#define IQ_DUMP_FALLBACK   0x50020000u

#define ODJI_MAGIC           0x494a444fu
#define CMD_PING             1u
#define CMD_READ_MEM         4u     /* a0 address, a1 bytes */
#define CMD_W32_BATCH        8u     /* a0 pairs of address and value behind the request */
#define CMD_TUNE_5G          9u     /* a0 channel number */
#define CMD_RESTORE_DIGITAL  14u
#define READ_MAX             0x00100000u

/* The O4 search's channels: bandwidth code << 16 | channel, twice for each of two */
#define G3_SCAN_SLOT0_A      0x71286ab0u
#define G3_SCAN_SLOT1_A      0x71286ab8u
#define G3_SCAN_SLOT1_BW     0x71286abcu
#define G3_SCAN_SLOT0_B      0x71286ac4u
#define G3_SCAN_SLOT1_B      0x71286ac8u
/* The four receivers: a counter of milliseconds while it is on, the mean of I^2 + Q^2 over the last one */
#define RXDFE_TICKS(i)       (0x520410b8u + 0x1000u * (i))
#define RXDFE_POWER(i)       (0x52041038u + 0x1000u * (i))
#define L1C_RF_CUR_NF        0x71248f7cu  /* the same for what is tuned */
/* Two branches of L1C's O4 search: its listening and candidate-found states. HOLD sends both
 * to the search's own "keep listening" exit, so it never stops the receiver. */
/* The search uses four antennas, but at 20 MHz two. One call computes that for the receivers: instead, the number as
 * configured. (The same for the search's O4 detector, which nobody needs here, restarts the radio.) */
#define L1C_RX_COUNT         0x7302f8a8u
#define L1C_RX_COUNT_STOCK   0xfe1ff7fbu  /* bl limit */
#define L1C_RX_COUNT_ALL     0xbf004608u  /* mov r0, r1; nop */
#define L1C_SEARCH_BR        0x7302a690u
#define L1C_SEARCH_STOCK     0xe027e146u
#define L1C_SEARCH_HOLD      0xe11ae11bu

struct __attribute__((packed)) odji_req {
    uint32_t magic;
    uint32_t cmd;
    uint32_t a0;
    uint32_t a1;
    uint32_t a2;
    uint32_t a3;
};

struct __attribute__((packed)) odji_rsp {
    uint32_t magic;
    uint32_t cmd;
    uint32_t status;
    uint32_t len;
};

/* kal_task_create's argument */
struct kal_task_attr {
    const char *name;
    void       *stack_buf;
    uint32_t    stack_size;
    uint32_t    priority;
    uint32_t    flags;
    void      (*entry)(void *);
    void       *arg;
    uint32_t    rsv[3];
};

static void    *g_task_handle;
static uint8_t  g_rx_buf[2048];
static uint8_t  g_stream_buf[65536];
static uint32_t g_usb_wide;
/* test: the two-antenna frame on this task's own stack, when the firmware gave it one in DTCM (stores in a cycle,
 * nothing taken from the 8 KiB D-cache, the driver's copy 3.5 x cheaper from there) */
#define PK_FAST_LEN 32768u
static uint8_t *g_pk_fast;

static int usb_send_all(void *dev, const uint8_t *src, uint32_t len);

/* Map 0x73000000..0x733fffff (4 MiB SHARERAM/HARQRAM) RW via unused MPU region R12 */
static void map_shareram_mpu_r12(void)
{
    REG32(MPU_RNR)  = 12u;
    REG32(MPU_RBAR) = 0x73000000u | 0x10u | 12u;
    /* XN=1 (bit28), AP=3 full RW (bits26:24), TEX=0 C=0 B=0 S=0, SIZE=21 (4 MiB -> 0x2a), EN=1 */
    REG32(MPU_RASR) = 0x1308002bu;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

/* Map 0x71000000..0x710fffff (1 MiB L1C ITCM) Non-Cacheable RW via unused MPU region R14 */
static void map_l1c_itcm_mpu_r14(void)
{
    REG32(MPU_RNR)  = 14u;
    REG32(MPU_RBAR) = 0x71000000u | 0x10u | 14u;
    /* XN=1 (bit28), AP=3 full RW (bits26:24), TEX=0 C=0 B=0 S=0, SIZE=19 (1 MiB -> 0x26), EN=1 */
    REG32(MPU_RASR) = 0x13080027u;
    REG32(MPU_RNR)  = 12u;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

/* ==== Strictly RX-only volatile L1C ITCM tuning helpers (Goggles 3 fw 01.00.1600 O4 Air Unit Pro) ====
 * Every helper signature-verifies fixed unchanged anchor words in L1C ITCM before writing anything.
 * On any mismatched firmware, all checks fail cleanly with zero writes and the hook falls back to stock.
 *
 * 1. Wideband RX passband (Door 1 RFIC analog LPF + Door 2 RXDFE ChFIR bypass):
 *    - Door 1: l1c_bllk @ 0x710129c0 holds the bw=5 RX-only analog baseband LPF multiplier
 *      (stock 0x0002127f -> fc ~ +/-10.1 MHz; 0x00014000 -> fc ~ +/-16.5 MHz, ~33 MHz RF BW).
 *      Only read inside L1C's [r1,#2]==1 RX SPI branch; never touches TX LPF registers.
 *      0x710129e0 low16 (0x2000 -> 0x2001) disables the freq_same && bw_same SPI cache-skip so L1C
 *      re-commits 0x7700|r7 when toggling narrowband <-> wideband on the same channel.
 *    - Door 2: l1c_bllk @ 0x71015d44 (`bic #8` 0x0008f020 -> `orr #8` 0x0008f040) sets RXDFE
 *      descriptor +0x18 bit 3 to bypass the +/-9.5 MHz LTE Channel FIR (+38.8 dB at +/-11.72 MHz)
 *      while preserving the /8 Half-Band Decimators.
 * 2. Native RXDFE hardware 27.000 MS/s fractional resampler:
 *    - l1c_bllk @ 0x71015dbc holds the bw=5 target sample rate literal (stock 30720000 Hz, bracketed
 *      by 61440000 at 0x71015db8 and 15360000 at 0x71015dc0). Writing 27000000 makes L1C program
 *      RXDFE_STEP = 0x2497b425 (247 MHz / 8 / 27 MHz * 2^29) for exact 27.000 MS/s straight out of
 *      hardware at 0% CP/AP resampling cost.
 * 3. Hardware RXDFE +500 kHz NCO:
 *    - l1c_bllk @ 0x71016862..0x71016869 computes desc[+0x74] (NCO step). Replacing the 8-byte
 *      bl; bl with `movw r0, #lo; movt r0, #hi` shifts Sparrow2's X.5 MHz Band 4 LO grid onto
 *      exact integer-MHz HDZero channels (f_NCO = f_ADC = 247.000 MHz -> +500 kHz = 0x0084a9fa). */
#define L1C_RFIC_RC_CAL       0x7120109eu  /* uint16_t rc_cal[2] */
#define L1C_LPF_MULT_ADDR     0x710129c0u
#define L1C_LPF_MULT_STOCK    0x0002127fu  /* stock bw=5: fc ~ +/-10.1 MHz */
#define L1C_LPF_MULT_WB33M    0x00014000u  /* wideband 33 MHz: fc ~ +/-16.5 MHz (-0.87 dB @ +/-11.72 MHz) */
#define L1C_LPF_SKIP_ADDR     0x710129e0u
#define L1C_CHFIR_ADDR        0x71015d44u
#define L1C_CHFIR_ON          0x0008f020u  /* bic.w r0, r0, #8 */
#define L1C_CHFIR_BYPASS      0x0008f040u  /* orr.w r0, r0, #8 */
#define L1C_RESAMP_BW5_ADDR   0x71015dbcu
#define L1C_RESAMP_BW5_STOCK  30720000u
#define L1C_RESAMP_BW5_27M    27000000u
#define L1C_NCO_PATCH_ADDR    0x71016862u
#define AFE_PLL_FBDIV_REG     0x48058120u  /* stock 0x25 -> N=38 -> f_ADC = 52*38/8 = 247.000 MHz */
#define L1C_SEARCH_STATE_REG  0x71248f40u  /* 2=held, writing 1 opens a fresh receive window */

static int l1c_set_rx_wideband(int enable)
{
    const uint32_t w_skip = REG32(L1C_LPF_SKIP_ADDR);
    const uint32_t w_fir  = REG32(L1C_CHFIR_ADDR);
    if (REG32(0x710129bcu) != 0x2000109eu || REG32(0x710129c4u) != 0x0001c2f0u ||
        (w_skip >> 16) != 0xf8b1u || (w_fir >> 16) != 0x0008u ||
        ((w_fir & 0xffffu) != 0xf020u && (w_fir & 0xffffu) != 0xf040u)) {
        return 0;
    }
    const uint32_t mult = enable ? L1C_LPF_MULT_WB33M : L1C_LPF_MULT_STOCK;
    if (enable) {
        const uint32_t rc_lo = REG32(L1C_RFIC_RC_CAL & ~3u);
        const uint32_t rc_hi = REG32((L1C_RFIC_RC_CAL & ~3u) + 4u);
        const uint32_t rc0   = rc_lo >> 16;
        const uint32_t rc1   = rc_hi & 0xffffu;
        if (rc0 > 20000u || rc1 > 20000u) return 0;
        const int32_t r7_0 = -9 + (int32_t)((mult * (rc0 + 34u)) >> 15);
        const int32_t r7_1 = -9 + (int32_t)((mult * (rc1 + 34u)) >> 15);
        if (r7_0 < 48 || r7_0 > 255 || r7_1 < 48 || r7_1 > 255) return 0;
    }
    REG32(L1C_LPF_MULT_ADDR) = mult;
    REG32(L1C_LPF_SKIP_ADDR) = (w_skip & 0xffff0000u) | (enable ? 0x2001u : 0x2000u);
    REG32(L1C_CHFIR_ADDR)    = enable ? L1C_CHFIR_BYPASS : L1C_CHFIR_ON;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
    return 1;
}

static int l1c_resamp_27m_supported(void)
{
    return REG32(0x71015db8u) == 61440000u && REG32(0x71015dc0u) == 15360000u;
}

static int l1c_set_rx_resamp_27m(int enable)
{
    if (!l1c_resamp_27m_supported()) return 0;
    REG32(L1C_RESAMP_BW5_ADDR) = enable ? L1C_RESAMP_BW5_27M : L1C_RESAMP_BW5_STOCK;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
    return 1;
}

static int l1c_set_rx_nco_500k(int enable)
{
    if (REG32(0x7101685cu) != 0x4628221fu || REG16(0x7101686au) != 0x6760u ||
        REG32(0x7101686cu) != 0x67a06c70u) {
        return 0;
    }
    if (!enable) {
        /* Restore verbatim stock 8 bytes: bl 0x710466bc; bl 0x7104600c */
        REG16(L1C_NCO_PATCH_ADDR + 0u) = 0xf02fu;
        REG16(L1C_NCO_PATCH_ADDR + 2u) = 0xff2bu;
        REG16(L1C_NCO_PATCH_ADDR + 4u) = 0xf02fu;
        REG16(L1C_NCO_PATCH_ADDR + 6u) = 0xfbd1u;
    } else {
        const uint32_t fbdiv = REG32(AFE_PLL_FBDIV_REG) & 0xffu;
        uint32_t step;
        if (fbdiv == 0x25u)      step = 0x0084a9fau; /* +500 kHz @ f_ADC = 247.000 MHz */
        else if (fbdiv == 0x21u) step = 0x00944581u; /* +500 kHz @ f_ADC = 221.000 MHz */
        else return 0;
        const uint32_t lo = step & 0xffffu;
        const uint32_t hi = step >> 16;
        REG16(L1C_NCO_PATCH_ADDR + 0u) = (uint16_t)(0xf240u | (((lo >> 11) & 1u) << 10) | ((lo >> 12) & 0xfu));
        REG16(L1C_NCO_PATCH_ADDR + 2u) = (uint16_t)((((lo >> 8) & 7u) << 12) | (lo & 0xffu));
        REG16(L1C_NCO_PATCH_ADDR + 4u) = (uint16_t)(0xf2c0u | (((hi >> 11) & 1u) << 10) | ((hi >> 12) & 0xfu));
        REG16(L1C_NCO_PATCH_ADDR + 6u) = (uint16_t)((((hi >> 8) & 7u) << 12) | (hi & 0xffu));
    }
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
    return 1;
}

static void l1c_restore_rx_stock(void)
{
    (void)l1c_set_rx_wideband(0);
    (void)l1c_set_rx_resamp_27m(0);
    (void)l1c_set_rx_nco_500k(0);
}

/* Receive only: no writes to the transmitter or to the cores' reset and release registers */
static int is_write_forbidden(uint32_t addr)
{
    if (addr >= 0x52080000u && addr < 0x520a0000u) return 1; /* TXDFETOP/TXDFE/TXSRP/TXBRP */
    if (addr >= 0x50013150u && addr < 0x50013160u) return 1; /* CP/TX core release regs */
    return 0;
}

static uint32_t get_live_dump_base(void)
{
    uint32_t base = REG32(L1C_DUMP_BASE_PTR);
    if (base < 0x50000000u || base > 0x53000000u || (base & 0xfffu) != 0u) {
        base = IQ_DUMP_FALLBACK;
    }
    return base;
}

/* Receive-only 5 GHz NF band validator (5.13-5.249 GHz & expanded Band 4: 5.4705-5.9695 GHz) */
static int is_valid_nf(uint32_t nf)
{
    if (nf >= 0x0810u && nf <= 0x0887u) return 1; /* 5130.0 .. 5249.0 MHz */
    if (nf >= 0x08ecu && nf <= 0x0adfu) return 1; /* 5470.5 .. 5969.5 MHz (all 48 analog FPV ch) */
    return 0;
}

/* Let the stock search run again: it is what carries out a tune or a bw change */
static void search_release(void)
{
    if (REG32(L1C_SEARCH_BR) == L1C_SEARCH_HOLD) {
        REG32(L1C_SEARCH_BR) = L1C_SEARCH_STOCK;
        __asm__ volatile("dsb sy\n\t" ::: "memory");
    }
}

/* Hold the search, but only on the channel and bw asked for (waiting up to wait_ms for the
 * radio to get there) and only if the firmware has the word we know. Otherwise nothing is
 * written and the stream runs with pauses. */
static int code_swap(uint32_t addr, uint32_t from, uint32_t to)
{
    if (REG32(addr) != from) return 0;
    REG32(addr) = to;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    return 1;
}

static uint32_t g_rx_on;        /* the receivers that were on in the last millisecond, a bit each */
static uint32_t g_rx_asked;     /* requests since the search was let go */

static void search_hold(uint32_t wait_ms)
{
    if (REG32(L1C_SEARCH_BR) != L1C_SEARCH_STOCK) return;
    /* with four receivers at 20 MHz: in a window that has all of them on. While streaming there is no time to wait: the
     * stream looks at them every millisecond, and asks again with its next request. But not for ever: held with
     * two is better than the search's pauses. */
    const uint32_t all = REG32(L1C_RX_COUNT) == L1C_RX_COUNT_ALL;
    uint32_t ms = 0u, was = REG32(RXDFE_TICKS(0u)), on = 0u;
    if (all && wait_ms == 0u && (g_rx_on == 0x0fu || ++g_rx_asked > 8u)) on = 3u;
    while (((REG32(L1C_RF_CUR_NF) ^ REG32(G3_SCAN_SLOT0_A)) & 0x00ffffffu) != 0u || (all && on < 3u)) {
        if (ms++ >= wait_ms) return;
        VTASK_DELAY(1);
        const uint32_t t = REG32(RXDFE_TICKS(0u));
        on = t != was ? on + 1u : 0u;
        was = t;
    }
    if (ms > 3u) VTASK_DELAY(35);   /* as in tune_5g_sync */
    REG32(L1C_SEARCH_BR) = L1C_SEARCH_HOLD;
    g_rx_asked = 0u;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
}

static uint32_t set_bw_code(uint32_t bw)
{
    search_release();
    uint32_t w_ab0 = (REG32(G3_SCAN_SLOT0_A) & 0x0000ffffu) | (bw << 16);
    uint32_t w_ac4 = (REG32(G3_SCAN_SLOT0_B) & 0x0000ffffu) | (bw << 16);
    uint32_t w_ac8 = (REG32(G3_SCAN_SLOT1_B) & 0x0000ffffu) | (bw << 16);
    REG32(G3_SCAN_SLOT0_A)  = w_ab0;
    REG32(G3_SCAN_SLOT1_BW) = bw;
    REG32(G3_SCAN_SLOT0_B)  = w_ac4;
    REG32(G3_SCAN_SLOT1_B)  = w_ac8;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    return REG32(G3_SCAN_SLOT0_A);
}

static void restore_digital_stock(void)
{
    search_release();
    l1c_restore_rx_stock();
    REG32(G3_SCAN_SLOT0_A)  = 0x00040a00u;
    REG32(G3_SCAN_SLOT1_A)  = 0x08560001u;
    REG32(G3_SCAN_SLOT1_BW) = 0x00000005u;
    REG32(G3_SCAN_SLOT0_B)  = 0x00040a00u;
    REG32(G3_SCAN_SLOT1_B)  = 0x00050856u;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
}

static uint32_t tune_5g_sync(uint32_t nf, uint32_t *out_ms)
{
    search_release();
    uint32_t bw0 = REG32(G3_SCAN_SLOT0_A) & 0xffff0000u;
    uint32_t bw1 = REG32(G3_SCAN_SLOT1_B) & 0xffff0000u;
    uint32_t flg = REG32(G3_SCAN_SLOT1_A) & 0x0000ffffu;
    REG32(G3_SCAN_SLOT0_A) = bw0 | nf;
    REG32(G3_SCAN_SLOT1_A) = flg | (nf << 16);
    REG32(G3_SCAN_SLOT0_B) = bw0 | nf;
    REG32(G3_SCAN_SLOT1_B) = bw1 | nf;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    uint32_t cur = 0u;
    uint32_t ms = 0u;
    for (; ms < 800u; ms++) {
        cur = REG32(L1C_RF_CUR_NF) & 0xffffu;
        if (cur == nf) break;
        VTASK_DELAY(1);
    }
    if (cur == nf && ms > 0u) {
        VTASK_DELAY(35); /* RFIC PLL/AGC stays muted ~15-30 ms after CUR_NF updates */
    }
    if (out_ms) *out_ms = ms;
    return cur;
}

/* ==== Packed continuous stream: one byte per sample (iq_pack.h) ====
 *
 * The ring fills at 122.88 MB/s per antenna and USB carries about 25 MB/s, so the ring
 * cannot be handed to USB as it is. Each sample is reduced to one byte
 * here and sent in frames: 15.36 MB/s at 15.36 MSPS.
 *
 * Measured on a G3 (fw 01.00.1600), 2026-12-07: the core runs at about 620 MHz with both
 * caches off (CCR = 0x00040200; CLIDR/CCSIDR: 8 KiB 4-way D-cache, 32-byte lines), and every
 * stock MPU region is non-cacheable or device, without a background region. So each access
 * to RAM is a bus transaction of roughly 30 cycles: the first packer took 70 cycles per
 * sample for IQ44 (one load, one byte store) and 106 for PHASE8 (one more load, the table),
 * 8.9 and 5.9 MSPS against the 15.36 needed.
 *
 * Hence: the phase table is a constant in ITCM (read in a cycle), output goes out a word
 * at a time, and with IQP_F_CACHED the D-cache is switched on for the duration of the
 * command with the ring and a frame buffer next to it as the only cacheable regions
 * (MPU R13..R15, which stock leaves unused). Stock code keeps running on its own
 * non-cacheable regions and never sees the cache; the ring area is not mapped by any stock
 * region at all.
 */
/* The ring is a whole number of 1 ms subframes: 122880 bytes at bw=4 (the DMA moves 30.72 M
 * words/s), twice that at bw=5 (measured 2026-12-08: 122.1 and 244.2 MB/s), so at bw=5 the
 * 8 subframe ring laps in 4 ms. L1C drives the dump per subframe; with a 1.5 MiB ring
 * (12.8 subframes) the stream measured 14.54 MSPS instead of 15.36 and
 * the video broke once per lap: a pause and a gain transient at every wrap. */
#define PK_SUBFRAME     122880u
#define PK_SUBFRAME_27M 216000u                 /* 27.000 MS/s * 8 B/sample * 1 ms (3 subframes = 648000 B <= PK_RING_MAX) */
/* Where the ring may live. Measured on the G3 with the capture stopped: stock keeps writing 16-bit I/Q to
 * 0x73200000..0x73277fff at 10 MHz (2026-12-07) and to twice that, 0x73200000..0x732effff, at 20 MHz (2026-12-09), and
 * from 0x733c0000 up, inside the "dump area" 0x731d8000..0x733bffff. A ring across stock's part carries its samples in
 * every lap: as 8-bit I/Q of four antennas they were 16 times too loud, torn lines every 4 ms and the gain pulled down.
 * 0x732f0000..0x733bffff is quiet at both: 6 subframes of ring and the frame buffer. */
#define PK_RING_BASE  0x732f0000u
#define PK_RING_MS    6u
#define PK_RING_MAX   (PK_RING_MS * PK_SUBFRAME) /* 0xb4000: ends at 0x733a4000 */
#define PK_RING_LEN   g_pk_len
#define PK_OUT_CACHED 0x733a4000u                /* frame buffer right after the ring, inside R13 (64 KiB, to 0x733b4000) */

#define SCB_CCR       0xe000ed14u
#define SCB_CCSIDR    0xe000ed80u
#define SCB_CSSELR    0xe000ed84u
#define SCB_DCIMVAC   0xe000ef5cu
#define SCB_DCISW     0xe000ef60u
#define SCB_DCCMVAC   0xe000ef68u
#define SCB_DCCISW    0xe000ef74u
#define SCB_CCR_DC    (1u << 16)
#define DEMCR         0xe000edfcu
#define DWT_CTRL      0xe0001000u
#define DWT_CYCCNT    0xe0001004u
#define DWT_LAR       0xe0001fb0u

static uint32_t g_pk_len;       /* ring length of the current or last packed command */
static uint8_t  g_pk_armed;     /* ring left armed by the last packed stream (IQP_F_KEEP) */
static uint32_t g_pk_peak;      /* level of the last full frame */
static uint32_t g_pk_rd;        /* its read offset */
static uint32_t g_pk_stride;    /* ring words per sample it was read with */
static uint32_t g_pk_shift, g_pk_shift_b;     /* b: of the second antenna (IQP_FMT_PH8X2) */
static uint32_t g_pk_sub;       /* ring bytes of a 1 ms subframe at the bw of the stream */
static uint32_t g_pk_rf_cfg;    /* active L1C RXDFE/LPF/NCO config flags for resume validation */
static uint16_t g_pk_seq;

/* ---- Antennas ----
 * With ant mask 0x0f the ring gets one antenna's samples, the best one's. A change of the dump's mask written in the
 * middle of a subframe takes effect, to the sample, at the second boundary after it (measured; 2 of 24 were one
 * late). The frame before the change ends there. */
static struct {
    antenna_t a;
    uint32_t on;            /* the stream chooses */
    uint32_t sent;          /* the antenna of the samples at the read offset */
    uint32_t pending, at;   /* a change on its way, and the ring offset it takes effect at */
    uint32_t sub;           /* the subframe looked at last */
    uint32_t ticks[ANTENNAS];
    uint32_t x[ANTENNAS];   /* the meters as read last */
    uint32_t full;          /* what a meter reads at a peak of ANT_FULL, learnt from the frames (0: not yet) */
    uint32_t comb, mate;    /* IQP_F_COMBINE: the second antenna in the mask (the best itself: none) */
    uint32_t smate, next;   /* the second antenna of the samples at the read offset; of the change pending */
    uint32_t mode[ANTENNAS];/* path modes from the radio's start-up calibration: only antennas of one mode pair as [a b] */
    uint32_t dwell;         /* subframes left before a pair may change again */
    uint32_t miss;          /* receivers whose counter stood still at the last read, a bit each */
} g_pk_ant;
#define ANT_FULL 1650u      /* a peak 2 dB under full scale: 2 to 3 ms later it may clip */

#define DUMP_CTL(mask) (1u | (1u << 8) | ((mask) << 16))
#define PK_DWELL 40u        /* ms a combined pair stays */
/* An antenna's entry in L1C's calibration table, group 2: byte 2 its path mode (2 or 3), the start-up calibration's result
 * (read only; the gain session's static analysis and 10 radio starts, 2026-12-09) */
#define L1C_CAL_MODE(a) (0x7120eb50u + 2u * 0x70u + (a) * 0x1cu)

static uint32_t pk_antenna_best(void)
{
    uint32_t x[ANTENNAS];
    for (uint32_t i = 0; i < ANTENNAS; i++) {
        const uint32_t t = REG32(RXDFE_TICKS(i));
        /* 0: it is off. Reads come about once a millisecond, with jitter: two in one tick are a miss, not off (one
         * such took a combined pair's mate for 40 ms, 8 % of frames, 2026-12-09) */
        const uint32_t bit = 1u << i;
        if (t != g_pk_ant.ticks[i]) { x[i] = REG32(RXDFE_POWER(i)) & 0xffffffu; g_pk_ant.miss &= ~bit; }
        else if (!(g_pk_ant.miss & bit)) { x[i] = g_pk_ant.x[i]; g_pk_ant.miss |= bit; }
        else x[i] = 0u;
        g_pk_ant.ticks[i] = t;
        g_pk_ant.x[i] = x[i];
    }
    g_rx_on = (x[0] ? 1u : 0u) | (x[1] ? 2u : 0u) | (x[2] ? 4u : 0u) | (x[3] ? 8u : 0u);
    return antenna_pick(&g_pk_ant.a, x);
}

/* The second antenna of a combined stream: the strongest of the others that does not clip; the one it has stays until
 * another is 1.5 dB better */
static uint32_t pk_antenna_mate(uint32_t best, uint32_t cur)
{
    uint32_t s[ANTENNAS], pick = best;
    for (uint32_t i = 0; i < ANTENNAS; i++) {
        s[i] = (g_pk_ant.mode[i] != g_pk_ant.mode[best]) ? 0u : g_pk_ant.a.over[i] ? (g_pk_ant.x[i] >> 14) + 1u : g_pk_ant.x[i];
        if (i != best && s[i] && (pick == best || s[i] > s[pick])) pick = i;
    }
    if (pick == best) return best;      /* none of its mode on: it alone */
    if (cur != best && s[cur] && s[pick] / 5u * 5u <= (s[cur] / 5u) * 7u) return cur;
    return pick;
}

/* The dump's mask; the ring has the lower antenna of two in the first word of a sample */
static uint32_t pk_antenna_mask(void)
{
    g_pk_ant.next = g_pk_ant.comb ? g_pk_ant.mate : g_pk_ant.a.now;
    return (1u << g_pk_ant.a.now) | (1u << g_pk_ant.next);
}

/* A full frame of one antenna with this peak: what the meters read for a level, so that antenna_pick knows which
 * antennas clip. Only from levels where neither the samples' steps nor clipping bend the ratio. */
static void pk_antenna_scale(uint32_t peak)
{
    const uint32_t x = g_pk_ant.x[g_pk_ant.sent];
    if (peak < 300u || peak > 1400u || x < 4096u) return;
    const uint32_t full = (x >> 8) * ((ANT_FULL * ANT_FULL * 256u) / (peak * peak));   /* x (ANT_FULL / peak)^2 */
    g_pk_ant.full = g_pk_ant.full ? g_pk_ant.full - (g_pk_ant.full >> 4) + (full >> 4) : full;
    g_pk_ant.a.hi = g_pk_ant.full;
    g_pk_ant.a.lo = g_pk_ant.full / 2u;
}

/* Before the ring is armed: the mask to arm it with */
/* Two antennas pair cleanly ([a b] in the ring) only with the same path mode. The mode is the whole part of a delay the
 * radio's start-up I/Q calibration measures, the rest a 4-tap filter; all four come out at 4 +- 0.025 samples, so the
 * mode follows the sign of a tiny offset and differs between antennas and starts (~/goggles-fw/PATH-MODE.md). A mode 3
 * antenna is moved to mode 2 with its filter one tap later: the same delay. Into the result copy too, which the firmware
 * copies into the table again; a radio start brings the calibration back. Forced mode 2 on antenna 1 gave clean pairs
 * at once (2026-12-09). */
#define L1C_CAL_RESULT(a) (0x73194b30u + (a) * 0x24u)  /* group 2, + 0x90 receive mode, + 0x94.. taps, + 0xb0 valid */
static void pk_cal_align(void)
{
    for (uint32_t i = 0; i < ANTENNAS; i++) {
        const uint32_t e = REG32(L1C_CAL_MODE(i));
        if ((e & 0xffffu) || ((e >> 16) & 0xffu) != 3u) continue;    /* not calibrated, or mode 2 already */
        const uint32_t w1 = REG32(L1C_CAL_MODE(i) + 4u), w2 = REG32(L1C_CAL_MODE(i) + 8u);
        const int32_t c0 = (int16_t)(w1 & 0xffffu), c1 = (int16_t)(w1 >> 16), c2 = (int16_t)(w2 & 0xffffu), c3 = (int16_t)(w2 >> 16);
        const int32_t t3 = c2 + c3;
        if (t3 > 511 || t3 < -512) continue;
        const uint32_t r = L1C_CAL_RESULT(i);
        if ((REG32(r + 0x90u) & 0xffu) == 3u && REG32(r + 0xb0u)) {
            REG32(r + 0x90u) = (REG32(r + 0x90u) & ~0xffu) | 2u;
            REG32(r + 0x94u) = 0u;
            REG32(r + 0x98u) = (uint32_t)c0;
            REG32(r + 0x9cu) = (uint32_t)c1;
            REG32(r + 0xa0u) = (uint32_t)t3;
        }
        REG32(L1C_CAL_MODE(i) + 4u) = (uint32_t)c0 << 16;
        REG32(L1C_CAL_MODE(i) + 8u) = ((uint32_t)c1 & 0xffffu) | (uint32_t)t3 << 16;
        REG32(L1C_CAL_MODE(i)) = (e & ~0xff0000u) | 2u << 16;
    }
}

static uint32_t pk_antenna_start(void)
{
    if (g_pk_ant.comb) pk_cal_align();
    g_pk_ant.a.started = 0u; g_pk_ant.a.now = 2u; g_pk_ant.a.stay = 0u; g_pk_ant.a.turns = 0u;
    g_pk_ant.a.hi = g_pk_ant.a.lo = g_pk_ant.full = 0u;
    for (uint32_t i = 0; i < ANTENNAS; i++) g_pk_ant.a.last[i] = g_pk_ant.a.way[i] = g_pk_ant.a.fell[i] = g_pk_ant.a.over[i] = 0u;
    g_pk_ant.pending = 0u;
    g_pk_ant.sub = 99u;
    g_pk_ant.dwell = 0u;
    for (uint32_t i = 0; i < ANTENNAS; i++) {
        g_pk_ant.ticks[i] = REG32(RXDFE_TICKS(i));
        g_pk_ant.mode[i] = (REG32(L1C_CAL_MODE(i)) >> 16) & 0xffu;
    }
    VTASK_DELAY(2);
    g_pk_ant.sent = pk_antenna_best();
    g_pk_ant.mate = pk_antenna_mate(g_pk_ant.sent, g_pk_ant.sent);
    const uint32_t mask = pk_antenna_mask();
    g_pk_ant.smate = g_pk_ant.next;
    return mask;
}

/* wr: the write offset, sub: bytes of a subframe, len: of the ring */
static void pk_antenna_watch(uint32_t wr, uint32_t sub, uint32_t len)
{
    const uint32_t k = wr / sub, in = wr % sub;
    if (k == g_pk_ant.sub || in < sub / 8u || in > sub * 5u / 8u) return;
    g_pk_ant.sub = k;
    const uint32_t was = g_pk_ant.a.now;
    if (g_pk_ant.pending) return;
    const uint32_t to = pk_antenna_best();
    const uint32_t mate = g_pk_ant.comb ? pk_antenna_mate(to, g_pk_ant.mate) : g_pk_ant.mate;
    if (to == was && mate == g_pk_ant.mate) return;
    /* A pair is combined, so the weaker of the two costs little: it stays PK_DWELL ms, unless both of it fall far below the
     * best (close to the quad they changed up to 87 times a second, each change a seam in the picture, 2026-12-09) */
    if (g_pk_ant.comb) {
        const uint32_t xa = g_pk_ant.x[was], xb = g_pk_ant.x[g_pk_ant.mate], xt = g_pk_ant.x[to];
        if (g_pk_ant.dwell && (xa > xt / 8u || xb > xt / 8u)) { g_pk_ant.dwell--; g_pk_ant.a.now = was; return; }  /* the pick undone */
        g_pk_ant.dwell = PK_DWELL;
    }
    g_pk_ant.mate = mate;
    REG32(L1C_RXDFE_DUMP_CTL) = DUMP_CTL(pk_antenna_mask());
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    g_pk_ant.pending = 1u;
    g_pk_ant.at = ((k + 2u) * sub) % len;
}

/* One D-cache operation on every line of the cache, by set and way (DCISW or DCCISW) */
static void pk_dcache_all(uint32_t reg)
{
    REG32(SCB_CSSELR) = 0u;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    const uint32_t id = REG32(SCB_CCSIDR);
    const uint32_t sets = (id >> 13) & 0x7fffu, ways = (id >> 3) & 0x3ffu;
    for (uint32_t st = 0; st <= sets; st++)
        for (uint32_t w = 0; w <= ways; w++) REG32(reg) = (st << 5) | (w << 30);
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

/* MPU R13: write-back cacheable Normal memory over the ring and the frame buffer,
 * 0x732c0000..0x733bffff (2 MiB at 0x73200000 with subregions 0, 1, 2, 7 off). It takes
 * priority over R12, the hook's non-cacheable window on all of SHARERAM. */
static void pk_cache_regions(int on)
{
    __asm__ volatile("cpsid i" ::: "memory");
    REG32(MPU_RBAR) = 0x73200000u | 0x10u | 13u;
    REG32(MPU_RASR) = on ? 0x130b8729u : 0u;
    REG32(MPU_RNR)  = 12u;
    __asm__ volatile("dsb sy\n\tisb sy\n\tcpsie i" ::: "memory");
}

static void pk_cache_on(void)
{
    pk_cache_regions(1);
    if (!(REG32(SCB_CCR) & SCB_CCR_DC)) {
        pk_dcache_all(SCB_DCISW);               /* its contents are undefined until invalidated */
        REG32(SCB_CCR) |= SCB_CCR_DC;
        __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
    }
}

/* Back to how stock runs: cache off and empty, regions gone */
static void pk_cache_off(void)
{
    if (REG32(SCB_CCR) & SCB_CCR_DC) {
        REG32(SCB_CCR) &= ~SCB_CCR_DC;
        __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
        pk_dcache_all(SCB_DCCISW);              /* write back what is dirty, drop everything */
    }
    pk_cache_regions(0);
}

/* Drop [addr, addr + len) from the D-cache so the next reads fetch what the DMA wrote.
 * The ring is never written by this core, so there is nothing dirty to lose. */
static void pk_dcache_invalidate(uint32_t addr, uint32_t len)
{
    const uint32_t end = addr + len;
    for (uint32_t a = addr & ~31u; a < end; a += 32u) REG32(SCB_DCIMVAC) = a;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

/* Write [addr, addr + len) back to RAM, where the USB controller reads it */
static void pk_dcache_clean(uint32_t addr, uint32_t len)
{
    const uint32_t end = addr + len;
    for (uint32_t a = addr & ~31u; a < end; a += 32u) REG32(SCB_DCCMVAC) = a;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

static void pk_cycle_counter_start(void)
{
    REG32(DEMCR)   |= 1u << 24;         /* TRCENA */
    REG32(DWT_LAR)  = 0xc5acce55u;
    REG32(DWT_CTRL) |= 1u;              /* CYCCNTENA */
}

static uint32_t pk_cycles_per_tick(void)
{
    uint32_t t = XTASK_GET_TICK(), guard = 0u;
    while (XTASK_GET_TICK() == t && ++guard < 50000000u) { }
    const uint32_t c0 = REG32(DWT_CYCCNT);
    t = XTASK_GET_TICK();
    guard = 0u;
    while (XTASK_GET_TICK() == t && ++guard < 50000000u) { }
    return REG32(DWT_CYCCNT) - c0;
}

/* Samples after the receive filter, into a ring of PK_RING_LEN */
static void pk_ring_arm(uint32_t base, uint32_t ant_mask)
{
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 0u;
    REG32(base + 0x38u) = 1u;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    VTASK_DELAY(2);

    REG32(base + 0x38u) = 0u;
    REG32(base + 0x20u) = 0x55aau;
    REG32(base + 0x24u) = 0x00103100u;
    REG32(base + 0x28u) = PK_RING_LEN;
    REG32(base + 0x2cu) = PK_RING_BASE;
    (void)REG32(base + 0x5cu);
    REG32(base + 0x5cu) = 0u;
    REG32(base + 0x30u) = 1u;
    __asm__ volatile("isb sy\n\tdsb sy\n\t" ::: "memory");
    REG32(base + 0x30u) = 0u;

    REG32(L1C_RXDFE_DUMP_CTL + 0x04u) = 0u;
    REG32(L1C_RXDFE_DUMP_CTL + 0x08u) = 0xffffu;
    REG32(L1C_RXDFE_DUMP_CTL + 0x0cu) = 0u;
    REG32(L1C_RXDFE_DUMP_CTL + 0x10u) = 0u;
    REG32(L1C_RXDFE_DUMP_CTL + 0x14u) = 0u;
    REG32(L1C_RXDFE_DUMP_CTL + 0x20u) = 0u;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 1u | (1u << 8) | (ant_mask << 16);

    for (uint32_t w = 0; w < 100u; w++) {
        const uint32_t cur = REG32(base + 0x5cu);
        if (cur >= PK_RING_BASE && cur < PK_RING_BASE + PK_RING_LEN) break;
        VTASK_DELAY(1);
    }
}

static void pk_ring_stop(uint32_t base)
{
    search_release();
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 0u;
    REG32(base + 0x38u) = 1u;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
    g_pk_armed = 0u;
}

/* Is the ring still the one a packed stream armed? (Any other capture command re-arms it
 * with its own geometry or stops it.) */
static int pk_ring_is_ours(uint32_t base)
{
    const uint32_t wr = REG32(base + 0x5cu);
    return g_pk_armed &&
           REG32(base + 0x28u) == PK_RING_LEN && REG32(base + 0x2cu) == PK_RING_BASE &&
           (REG32(L1C_RXDFE_DUMP_CTL + 0x00u) & 1u) != 0u &&
           wr >= PK_RING_BASE && wr < PK_RING_BASE + PK_RING_LEN;
}

/* The hot loops: 16 samples per round, four ring words in (one cache line at bw=4) and one
 * word out at a time, everything in registers (the stack is uncached RAM too). One instance
 * per format and ring layout. At stride 4 a step of four samples spans two cache lines, and
 * fetching them three steps ahead instead of one took the packer from 21.5 to 19.5 core cycles
 * per sample at bw=5 (measured 2026-12-08, with the whole-cache maintenance of pk_pack).
 * Returns max(|I|, |Q|) over every 16th sample. */
#define PK_B44(w, sh)  (((((w) >> (sh)) & 15u) << 4) | (((w) >> (sh) >> 16) & 15u))

#define PK_SPAN_FN(NAME, STRIDE, BYTE)                                                  \
__attribute__((noinline))                                                               \
static uint32_t NAME(const uint32_t *src, uint32_t rounds, uint32_t shift, uint32_t *dst) \
{                                                                                       \
    uint32_t pk = 0u;                                                                   \
    for (const uint32_t *const end = src + rounds * 16u * (STRIDE); src != end;) {      \
        const uint32_t w = src[0];                                                      \
        IQP_PEAK_UPDATE(pk, w);                                                         \
        for (const uint32_t *const e4 = src + 16u * (STRIDE); src != e4;) {             \
            uint32_t v, acc;                                                            \
            __builtin_prefetch((const uint8_t *)src + ((STRIDE) > 2 ? 192 : 64), 0, 0); \
            if ((STRIDE) > 2) __builtin_prefetch((const uint8_t *)src + 224, 0, 0);     \
            v = src[0];             acc  = BYTE(v, shift);                              \
            v = src[STRIDE];        acc |= BYTE(v, shift) << 8;                         \
            v = src[2 * (STRIDE)];  acc |= BYTE(v, shift) << 16;                        \
            v = src[3 * (STRIDE)];  acc |= BYTE(v, shift) << 24;                        \
            src += 4 * (STRIDE);                                                        \
            *dst++ = acc;                                                               \
        }                                                                               \
    }                                                                                   \
    return pk;                                                                          \
}
PK_SPAN_FN(pk_span44_1, 1, PK_B44)
PK_SPAN_FN(pk_span44_2, 2, PK_B44)
PK_SPAN_FN(pk_span44_4, 4, PK_B44)

/* HDZero 20.48 MS/s (3:2 decimation of bw=5 30.72 MS/s, stride 3 words = 12 bytes per output sample):
 * 3 input samples (s0, s1, s2 at src[0], src[2], src[4]) -> 2 output samples at uniform 1.5-sample spacing:
 *   o0 = (3*s0 + s1)/4 at t=0.25,  o1 = (s1 + 3*s2)/4 at t=1.75
 * Both phases have identical magnitude response (zero periodic image) and use 2 shadd16 instructions each. */
__attribute__((noinline))
static uint32_t pk_span44_3(const uint32_t *src, uint32_t rounds, uint32_t shift, uint32_t *dst)
{
    uint32_t pk = 0u;
    for (const uint32_t *const end = src + rounds * 48u; src != end;) {
        const uint32_t w = src[0];
        IQP_PEAK_UPDATE(pk, w);
        for (const uint32_t *const e4 = src + 48u; src != e4;) {
            __builtin_prefetch((const uint8_t *)src + 192, 0, 0);
            uint32_t s0 = src[0], s1 = src[2], s2 = src[4];
            uint32_t o0 = iqp_shadd16(s0, iqp_shadd16(s0, s1));
            uint32_t o1 = iqp_shadd16(s2, iqp_shadd16(s1, s2));
            uint32_t acc = iqp_b44_sat(o0, shift) | (iqp_b44_sat(o1, shift) << 8);
            s0 = src[6]; s1 = src[8]; s2 = src[10];
            o0 = iqp_shadd16(s0, iqp_shadd16(s0, s1));
            o1 = iqp_shadd16(s2, iqp_shadd16(s1, s2));
            acc |= (iqp_b44_sat(o0, shift) << 16) | (iqp_b44_sat(o1, shift) << 24);
            src += 12;
            *dst++ = acc;
        }
    }
    return pk;
}
/* HDZero Wideband 30.72 MS/s direct (bw=5 tap=1, stride 2 words = 8 bytes per sample). */
__attribute__((noinline))
static uint32_t pk_span44_2_hdz30(const uint32_t *src, uint32_t rounds, uint32_t shift, uint32_t *dst)
{
    uint32_t pk = 0u;
    for (const uint32_t *const end = src + rounds * 32u; src != end;) {
        const uint32_t w = src[0];
        IQP_PEAK_UPDATE(pk, w);
        for (const uint32_t *const e4 = src + 32u; src != e4;) {
            __builtin_prefetch((const uint8_t *)src + 128, 0, 0);
            uint32_t acc = iqp_b44_sat(src[0], shift) | (iqp_b44_sat(src[2], shift) << 8) |
                           (iqp_b44_sat(src[4], shift) << 16) | (iqp_b44_sat(src[6], shift) << 24);
            src += 8;
            *dst++ = acc;
        }
    }
    return pk;
}
static uint32_t g_pk_peak2[2];  /* unused in HDZero IQ44 hook */

/* Four antennas (IQP_FMT_IQ8X4): the ring's 8-byte records as they are at bw=4 (stride 2), two of them averaged byte by
 * byte at bw=5 (stride 4). The dump engine writes 8-bit I/Q for a mask of three or four antennas (2026-12-09). */
__attribute__((noinline))
static void pk_span8x4_2(const uint32_t *src, uint32_t *d, uint32_t *const dend)
{
    while (d != dend) {
        __asm__ volatile("pld [%0, #256]" :: "r"(src));
        d[0] = src[0]; d[1] = src[1]; d[2] = src[2]; d[3] = src[3];
        d[4] = src[4]; d[5] = src[5]; d[6] = src[6]; d[7] = src[7];
        src += 8; d += 8;
    }
}
__attribute__((noinline))
static void pk_span8x4_4(const uint32_t *src, uint32_t *d, uint32_t *const dend)
{
    while (d != dend) {
        uint32_t a, b;
        __asm__ volatile("pld [%0, #1024]" :: "r"(src));
        __asm__("shadd8 %0, %1, %2" : "=r"(a) : "r"(src[0]), "r"(src[2]));
        __asm__("shadd8 %0, %1, %2" : "=r"(b) : "r"(src[1]), "r"(src[3]));
        d[0] = a; d[1] = b;
        __asm__("shadd8 %0, %1, %2" : "=r"(a) : "r"(src[4]), "r"(src[6]));
        __asm__("shadd8 %0, %1, %2" : "=r"(b) : "r"(src[5]), "r"(src[7]));
        d[2] = a; d[3] = b;
        src += 8; d += 4;
    }
}
/* the largest |byte| of a record, on the 16-bit scale (the engine's bytes are about the 16-bit values >> 4) */
static uint32_t pk_peak8(uint32_t w0, uint32_t w1)
{
    uint32_t m = 0u;
    for (uint32_t j = 0; j < 4u; j++) {
        const int32_t x = (int8_t)(w0 >> (8u * j)), y = (int8_t)(w1 >> (8u * j));
        const uint32_t ax = (uint32_t)(x < 0 ? -x : x), ay = (uint32_t)(y < 0 ? -y : y);
        m = ax > m ? ax : m; m = ay > m ? ay : m;
    }
    return m << 4;
}

static uint32_t pk_span(const uint32_t *src, uint32_t stride, uint32_t n, uint32_t fmt,
                        uint32_t shift, uint8_t *dst)
{
    if (fmt == IQP_FMT_IQ8X4) {
        uint32_t *const d = (uint32_t *)(void *)dst;
        const uint32_t whole = stride == 4u ? n & ~1u : n & ~3u;
        if (whole) {
            if (stride == 4u) pk_span8x4_4(src, d, d + whole * 2u);
            else              pk_span8x4_2(src, d, d + whole * 2u);
        }
        for (uint32_t i = whole; i < n; i++) {
            const uint32_t *x = src + i * stride;
            uint32_t a = x[0], b = x[1];
            if (stride == 4u) { __asm__("shadd8 %0, %1, %2" : "=r"(a) : "r"(x[0]), "r"(x[2])); __asm__("shadd8 %0, %1, %2" : "=r"(b) : "r"(x[1]), "r"(x[3])); }
            d[2u * i] = a; d[2u * i + 1u] = b;
        }
        uint32_t pk = 0u;
        for (uint32_t i = 0; i < n; i += 32u) { const uint32_t p = pk_peak8(src[i * stride], src[i * stride + 1u]); pk = p > pk ? p : pk; }
        return pk;
    }
    if (fmt == IQP_FMT_IQ44_30M || fmt == IQP_FMT_IQ44_27M) {
        if (shift > IQP_SHIFT_MAX_IQ44) shift = IQP_SHIFT_MAX_IQ44;
        uint32_t pk = 0u, rounds = ((uintptr_t)dst & 3u) ? 0u : n / 16u;
        if (rounds) pk = pk_span44_2_hdz30(src, rounds, shift, (uint32_t *)(void *)dst);
        for (uint32_t k = rounds * 16u; k < n; k++) {
            const uint32_t w = src[k * 2u];
            if ((k & 15u) == 0u) IQP_PEAK_UPDATE(pk, w);
            dst[k] = (uint8_t)iqp_b44_sat(w, shift);
        }
        return pk;
    }
    if (fmt == IQP_FMT_IQ44_20M) {
        if (shift > IQP_SHIFT_MAX_IQ44) shift = IQP_SHIFT_MAX_IQ44;
        uint32_t pk = 0u, rounds = ((uintptr_t)dst & 3u) ? 0u : n / 16u;
        if (rounds) pk = pk_span44_3(src, rounds, shift, (uint32_t *)(void *)dst);
        for (uint32_t k = rounds * 16u; k + 1u < n; k += 2u) {
            const uint32_t *x = src + k * 3u;
            if ((k & 15u) == 0u) IQP_PEAK_UPDATE(pk, x[0]);
            const uint32_t o0 = iqp_shadd16(x[0], iqp_shadd16(x[0], x[2]));
            const uint32_t o1 = iqp_shadd16(x[4], iqp_shadd16(x[2], x[4]));
            dst[k] = (uint8_t)iqp_b44_sat(o0, shift);
            dst[k + 1u] = (uint8_t)iqp_b44_sat(o1, shift);
        }
        return pk;
    }
    if (shift > IQP_SHIFT_MAX_IQ44) shift = IQP_SHIFT_MAX_IQ44;
    uint32_t pk = 0u, rounds = ((uintptr_t)dst & 3u) ? 0u : n / 16u;
    if (rounds) {
        uint32_t *const d = (uint32_t *)(void *)dst;
        if (stride == 2u)      pk = pk_span44_2(src, rounds, shift, d);
        else if (stride == 1u) pk = pk_span44_1(src, rounds, shift, d);
        else if (stride == 4u) pk = pk_span44_4(src, rounds, shift, d);
        else rounds = 0u;
    }
    for (uint32_t k = rounds * 16u; k < n; k++) {
        const uint32_t w = src[k * stride];
        if ((k & 15u) == 0u) IQP_PEAK_UPDATE(pk, w);
        dst[k] = (uint8_t)PK_B44(w, shift);
    }
    return pk;
}

/* Pack n samples from ring offset *rd into dst, following the ring around its end.
 * Returns the level (max |I|, |Q| of a sparse scan).
 * The 8 KiB D-cache is cleaned and emptied by set and way (256 operations) rather than the span
 * invalidated by line (one per 32 bytes: 4088 per frame at bw=5): 25.2 against 21.5 core cycles
 * per sample at bw=5, 13.8 against 12.4 at bw=4 (measured 2026-12-08). Cleaning keeps what
 * the frame buffer already holds when a span follows the ring around its end. */
static uint32_t pk_pack(uint32_t *rd, uint32_t n, uint32_t stride, uint32_t fmt, uint32_t shift,
                        uint32_t cached, uint8_t *dst)
{
    const uint32_t step = 4u * stride;
    uint32_t pk = 0u, off = *rd;
    while (n > 0u) {
        uint32_t span = (PK_RING_LEN - off) / step;
        if (span == 0u) { off = 0u; continue; }
        if (span > n) span = n;
        if (fmt == IQP_FMT_IQ44_20M && (span & 1u) && span > 1u) span--;
        /* the ring's lines in the cache are older than what the DMA wrote: the whole cache, or for a raw frame only the
         * span about to be read (the whole cache would also write back the frame being built, 4 bytes a sample) */
        if (cached && (fmt == IQP_FMT_PH8X2 || fmt == IQP_FMT_IQ8X4)) pk_dcache_invalidate(PK_RING_BASE + off, span * step);
        else if (cached) pk_dcache_all(SCB_DCCISW);
        const uint32_t p = pk_span((const uint32_t *)(uintptr_t)(PK_RING_BASE + off), stride, span,
                                   fmt, shift, dst);
        if (p > pk) pk = p;
        dst += span * (fmt == IQP_FMT_IQ8X4 ? 8u : fmt == IQP_FMT_PH8X2 ? 2u : 1u);
        n   -= span;
        off += span * step;
        if (off >= PK_RING_LEN) off = 0u;
    }
    *rd = off;
    return pk;
}

/* Level of the n samples at ring offset rd (sparse scan), to pick the shift of a
 * frame that has no previous frame to go by: the first, the first after a pause (the gain may be another one) and
 * the first of another antenna, which is stronger by what made us change (recorded: 1 to 13 dB; a shift that is too
 * small wraps every sample of the frame, and one such frame in twenty leaves no picture) */
static uint32_t pk_level(uint32_t rd, uint32_t n, uint32_t stride)
{
    const uint32_t step = 4u * stride;
    uint32_t pk = 0u;
    for (uint32_t k = 0; k < n; k += 16u) {
        uint32_t off = rd + k * step;
        if (off >= PK_RING_LEN) off -= PK_RING_LEN;
        const uint32_t w = *(const volatile uint32_t *)(uintptr_t)(PK_RING_BASE + off);
        IQP_PEAK_UPDATE(pk, w);
    }
    return pk;
}

/* ---- Sparrow2 CP (624 MHz Cortex-M7) offload helpers ---- */
static uint32_t g_cp_pending_seq;

static int cp_is_ready(void)
{
    cp_ctrl_t *const cp = (cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR;
    if (cp->cp_ready != CP_READY_MAGIC) return 0;
    if (g_cp_pending_seq != 0u) {
        if (cp->done_seq != g_cp_pending_seq) return 0;
        g_cp_pending_seq = 0u;
    }
    return 1;
}

static uint32_t cp_start_job(uint32_t op, uint32_t flg, uint32_t ring_base, uint32_t ring_len,
                             uint32_t in_rd, uint32_t dst, uint32_t n_out, uint32_t shift, uint32_t active)
{
    cp_ctrl_t *const cp = (cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR;
    if (!cp_is_ready()) return 0u;
    uint32_t seq = cp->req_seq + 1u;
    if (seq == 0u) seq = 1u;
    cp->op          = op;
    cp->flags       = flg;
    cp->ring_base   = ring_base;
    cp->ring_len    = ring_len;
    cp->in_rd       = in_rd;
    cp->dst_addr    = dst;
    cp->n_out       = n_out;
    cp->shift       = shift;
    cp->active_hint = active;
    cp->magic       = CP_CTRL_MAGIC;
    __asm__ volatile("dsb sy" ::: "memory");
    cp->req_seq     = seq;
    return seq;
}

static uint32_t cp_wait_job(uint32_t seq)
{
    cp_ctrl_t *const cp = (cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR;
    const uint32_t t0 = XTASK_GET_TICK();
    while (cp->done_seq != seq) {
        const uint32_t dt = XTASK_GET_TICK() - t0;
        if (dt > 40u) { g_cp_pending_seq = seq; return 0u; }
        if (dt >= 10u) VTASK_DELAY(1);
    }
    __asm__ volatile("dmb sy" ::: "memory");
    return 1u;
}

static uint32_t cp_run_job(uint32_t op, uint32_t active)
{
    const uint32_t seq = cp_start_job(op, 0u, 0u, 0u, 0u, 0u, 0u, 0u, active);
    return seq ? cp_wait_job(seq) : 0u;
}

static inline uint32_t hdz27_in_bytes(uint32_t take)
{
    return (take + (224u + 31u * take) / 225u + 4u) * 8u;
}

/* Decode the common arguments of the two packed commands */
static void pk_args(uint32_t *ant_mask, uint32_t *n, uint32_t flags, uint32_t *fmt, uint32_t *stride,
                    uint32_t *cp_on, uint32_t *hw27)
{
    const uint32_t bw = (flags >> 8) & 15u;
    if (*ant_mask == 0u) *ant_mask = 0x04u;
    if (*n == 0u) *n = 32752u;
    if (*n > IQP_FRAME_MAX) *n = IQP_FRAME_MAX;
    *hw27  = (bw == 5u && (flags & IQP_F_HDZ27_HW) && l1c_resamp_27m_supported()) ? 1u : 0u;
    *cp_on = (!*hw27 && (flags & IQP_F_HDZ27_CP) && cp_is_ready()) ? 1u : 0u;
    {
        *fmt = (*hw27 || *cp_on) ? IQP_FMT_IQ44_27M :
               (flags & IQP_F_HDZ30) ? IQP_FMT_IQ44_30M :
               (flags & IQP_F_HDZ20) ? IQP_FMT_IQ44_20M :
               (flags & IQP_F_IQ44) ? IQP_FMT_IQ44 :
               ((flags & IQP_F_FOUR) && *ant_mask == 0x0fu) ? IQP_FMT_IQ8X4 :
               ((flags & IQP_F_COMBINE) && *ant_mask == 0x0fu) ? IQP_FMT_PH8X2 : IQP_FMT_PHASE8;
        if (*cp_on && *n > CP_OUT_SLOT_MAX - (uint32_t)sizeof(struct iqp_frame_hdr))
            *n = CP_OUT_SLOT_MAX - (uint32_t)sizeof(struct iqp_frame_hdr);
        const uint32_t bpp = (*fmt == IQP_FMT_IQ8X4) ? 8u : (*fmt == IQP_FMT_PH8X2) ? 2u : 1u, pre = (*fmt == IQP_FMT_PH8X2) ? IQP_PH8X2_PRELUDE : 0u;
        uint32_t total = (*n * bpp + pre + (uint32_t)sizeof(struct iqp_frame_hdr)) & ~1023u;
        if (total < 1024u) total = 1024u;
        *n = (total - pre - (uint32_t)sizeof(struct iqp_frame_hdr)) / bpp;
    }
    *stride = (*fmt == IQP_FMT_IQ44_20M) ? 3u : (*fmt == IQP_FMT_IQ44_30M || *fmt == IQP_FMT_IQ44_27M) ? 2u : ((flags >> 12) & 15u);
    if (*stride != 1u && *stride != 3u && *stride != 4u) *stride = 2u;
}

static uint32_t pk_ring_len(uint32_t flags, uint32_t hw27)
{
    if (hw27) return 3u * PK_SUBFRAME_27M;
    const uint32_t ms = (flags >> 16) & 15u;
    return (ms >= 1u && ms <= PK_RING_MS) ? ms * PK_SUBFRAME : PK_RING_MAX;
}

/* A fresh start: the ring stopped, then the bw code if one was asked for, then armed.
 * Only 4 (10 MHz) and 5 (20 MHz) are accepted by L1C; bw=3 and bw=6 crash/halt L1C. */
static void pk_start(uint32_t base, uint32_t ant_mask, uint32_t flags, uint32_t hw27, uint32_t rf_changed)
{
    const uint32_t bw = (flags >> 8) & 15u;
    pk_ring_stop(base);
    if (bw == 5u) {
        (void)l1c_set_rx_wideband((flags & IQP_F_WIDE_RF) != 0u);
        (void)l1c_set_rx_resamp_27m(hw27 != 0u);
        (void)l1c_set_rx_nco_500k((flags & IQP_F_NCO_500K) != 0u);
    } else if (bw == 4u) {
        l1c_restore_rx_stock();
    }
    if (bw == 4u || bw == 5u) {
        /* If already parked at bw=5 and LPF/ChFIR/resampler/NCO changed (e.g. probe_channel -> wideband),
         * bounce bw=4 -> bw=5 so L1C is guaranteed to rebuild RXDFE descriptors and re-commit RFIC SPI. */
        if (bw == 5u && rf_changed && (((REG32(L1C_RF_CUR_NF) >> 16) & 0xffu) == 5u)) {
            (void)set_bw_code(4u);
            VTASK_DELAY(25);
        }
        (void)set_bw_code(bw);
        if (bw == 5u) {
            (void)code_swap(L1C_RX_COUNT, L1C_RX_COUNT_STOCK, L1C_RX_COUNT_ALL);
            if (REG32(L1C_SEARCH_STATE_REG) == 2u) {
                REG32(L1C_SEARCH_STATE_REG) = 1u;
                __asm__ volatile("dsb sy\n\t" ::: "memory");
            }
        } else {
            (void)code_swap(L1C_RX_COUNT, L1C_RX_COUNT_ALL, L1C_RX_COUNT_STOCK);
        }
        VTASK_DELAY(bw == 5u ? 60 : 20);
    }
    if (flags & IQP_F_HOLD) search_hold(400u);
    pk_ring_arm(base, ant_mask);
}

static void pk_stats_init(struct iqp_stats *st)
{
    volatile uint32_t *w = (volatile uint32_t *)st;     /* no memset in this image */
    for (uint32_t i = 0; i < sizeof(*st) / 4u; i++) w[i] = 0u;
    st->magic = IQP_STATS_MAGIC;
}

/* The frame buffer of this command and whether the cache is in play */
static uint8_t *pk_buffers(uint32_t flags, uint32_t *cached)
{
    *cached = (flags & IQP_F_CACHED) ? 1u : 0u;
    if (*cached && !(flags & IQP_F_SLOWBUF)) return (uint8_t *)(uintptr_t)PK_OUT_CACHED;
    return g_stream_buf;
}

/* ---- Receiver pauses ----
 * The stock radio stops the receiver for whole milliseconds (6, 9 or 14 at a time, about
 * 13 times a second on the G3): the DMA's write pointer then stands at a subframe boundary
 * and the samples of that time are never written. The stream says where and for how long,
 * so that the video decoder can keep its line and field timing across the hole.
 * A pause is measured from the write pointer alone: whenever it is observed, the time since
 * the last observation less the time the DMA needed for the bytes written in between is
 * time it stood still. */
static struct {
    uint32_t valid;
    uint32_t w, t;          /* last observation: ring offset of the write pointer, core cycles */
    uint32_t cpt;           /* core cycles per millisecond */
    uint32_t c4k;           /* core cycles in which the DMA writes 4096 ring bytes */
    int32_t  acc;           /* cycles the pointer has stood still */
    uint32_t open;          /* a pause is being measured */
    uint32_t stood;         /* ... and the pointer has been seen standing */
    uint32_t pos;           /* ring offset it happened at */
    uint32_t pend_ms;       /* a finished pause not yet passed on to the stream (0 = none) */
    uint32_t pend_pos;
} g_pk_gw;

static void pk_gap_watch(uint32_t wr, uint32_t now)
{
    if (!g_pk_gw.valid) {
        g_pk_gw.valid = 1u; g_pk_gw.w = wr; g_pk_gw.t = now;
        g_pk_gw.acc = 0; g_pk_gw.open = 0u;
        return;
    }
    const uint32_t dw = (wr >= g_pk_gw.w) ? wr - g_pk_gw.w : wr + PK_RING_LEN - g_pk_gw.w;
    const uint32_t dt = now - g_pk_gw.t;
    g_pk_gw.w = wr;
    g_pk_gw.t = now;
    const uint32_t laps = g_pk_sub ? (PK_RING_LEN / g_pk_sub) : 0u;
    const uint32_t dt_lim = (laps > 1u) ? (laps - 1u) * g_pk_gw.cpt : (g_pk_gw.cpt * 3u) / 4u;
    if (dt > dt_lim) {
        /* not looked at for most of a lap: the bytes written are no longer known */
        g_pk_gw.acc = 0; g_pk_gw.open = 0u;
        return;
    }
    const int32_t slack = (int32_t)dt - (int32_t)(((dw >> 6) * g_pk_gw.c4k) >> 6);
    if (!g_pk_gw.open) {
        if (slack > (int32_t)(g_pk_gw.cpt / 16u)) g_pk_gw.acc += slack;
        else                                      g_pk_gw.acc = 0;
        if (g_pk_gw.acc <= (int32_t)(g_pk_gw.cpt / 2u)) return;
        /* Half a millisecond unaccounted for. If the pointer stands, it stands where the
         * pause began (measured: 0, 32 or 64 bytes past a subframe boundary); if it moved,
         * the pause began at the last boundary and may or may not be over: the next
         * observation tells. */
        g_pk_gw.open = 1u;
        g_pk_gw.stood = (dw == 0u) ? 1u : 0u;
        g_pk_gw.pos = (dw == 0u) ? (wr & ~15u) : wr - wr % g_pk_sub;
        return;
    }
    g_pk_gw.acc += slack;
    if (dw == 0u) {
        if (!g_pk_gw.stood) { g_pk_gw.stood = 1u; g_pk_gw.pos = wr & ~15u; }
        return;
    }
    const uint32_t ms = ((uint32_t)g_pk_gw.acc + g_pk_gw.cpt / 2u) / g_pk_gw.cpt;
    if (ms > 0u) {
        /* (a pause still waiting to be passed on cannot happen: they are 30 ms apart) */
        g_pk_gw.pend_ms  = ms;
        g_pk_gw.pend_pos = g_pk_gw.pos;
    }
    g_pk_gw.open = 0u;
    g_pk_gw.acc = 0;
}

/* Until `cycles` after `from`. A round takes more than 4 of them: ends also if the counter stands still. */
static void pk_spin(uint32_t from, uint32_t cycles)
{
    for (uint32_t i = 0; i < cycles / 4u && REG32(DWT_CYCCNT) - from < cycles; i++) { }
}

#define PK_LATE  5u              /* a frame may be this part of a ms late for the sake of the other tasks */
static uint32_t g_pk_tick;      /* core cycles at a tick */
#define PK_SPINS 4u             /* short waits for one frame, then a tick: the writer may have stopped */

static void run_iq_stream_packed(void *dev, uint32_t frames, uint32_t ant_mask, uint32_t n,
                                 uint32_t flags)
{
    const uint32_t base = get_live_dump_base();
    uint32_t fmt, stride, cp_on, hw27;
    pk_args(&ant_mask, &n, flags, &fmt, &stride, &cp_on, &hw27);
    if (frames == 0u) frames = 256u;
    uint32_t cached;
    uint8_t *const buf0 = pk_buffers(flags, &cached);
    const uint32_t frame_bytes = (fmt == IQP_FMT_IQ8X4 ? n * 8u : fmt == IQP_FMT_PH8X2 ? n * 2u + IQP_PH8X2_PRELUDE : n) +
                                 (uint32_t)sizeof(struct iqp_frame_hdr);
    uint8_t *const buf_base = cp_on ? (uint8_t *)(uintptr_t)CP_OUT_SLOT0
                            : (g_pk_fast && (flags & (IQP_F_COMBINE | IQP_F_FOUR | IQP_F_HDZ20 | IQP_F_HDZ30 | IQP_F_HDZ27_HW)) && frame_bytes <= PK_FAST_LEN) ? g_pk_fast : buf0;
    const uint32_t buf_cached = (!cp_on && cached && buf_base == buf0 && !(flags & IQP_F_SLOWBUF)) ? 1u : 0u;
    const uint32_t rf_cfg = (flags & (IQP_F_WIDE_RF | IQP_F_NCO_500K)) | (hw27 ? IQP_F_HDZ27_HW : 0u);

    const uint32_t resumed = ((flags & IQP_F_CONTINUE) && g_pk_len == pk_ring_len(flags, hw27) &&
                              pk_ring_is_ours(base) && g_pk_stride == stride && g_pk_rf_cfg == rf_cfg) ? 1u : 0u;
    pk_cycle_counter_start();
    if (g_pk_gw.cpt == 0u) {
        /* once, and before the ring is armed: this takes 8 ms, a whole lap */
        uint32_t c = 0u;
        for (int i = 0; i < 4; i++) c += pk_cycles_per_tick();
        g_pk_gw.cpt = c / 4u;
    }
    if (!resumed) {
        const uint32_t bw = (flags >> 8) & 15u;
        /* two antennas of the same path mode come as [a b] in the bytes of one, at bw=4 and bw=5 (measured 2026-12-09) */
        g_pk_ant.comb = fmt == IQP_FMT_PH8X2 && ((bw == 4u && stride == 2u) || (bw == 5u && stride == 4u));
        if (hw27) g_pk_sub = PK_SUBFRAME_27M;
        else if (bw == 4u || bw == 5u || g_pk_sub == 0u) g_pk_sub = (bw == 5u) ? 2u * PK_SUBFRAME : PK_SUBFRAME;
        g_pk_gw.c4k = (g_pk_gw.cpt * 64u) / (g_pk_sub / 64u);
        const uint32_t rf_changed = (g_pk_rf_cfg != rf_cfg) ? 1u : 0u;
        g_pk_len = pk_ring_len(flags, hw27);
        g_pk_rf_cfg = rf_cfg;
        g_pk_ant.on = ant_mask == 0x0fu && fmt != IQP_FMT_IQ8X4;
        if (fmt == IQP_FMT_IQ8X4) pk_cal_align();      /* all four in one mode: the records clean */
        if (cp_on) cp_run_job(CP_OP_RESET, 1u);
        pk_start(base, g_pk_ant.on ? pk_antenna_start() : ant_mask, flags, hw27, rf_changed);
        g_pk_rd = 0u;
        g_pk_shift = 99u;
        g_pk_shift_b = 99u;
        g_pk_stride = stride;
        g_pk_gw.valid = 0u;
        g_pk_gw.pend_ms = 0u;
    } else if (flags & IQP_F_HOLD) {
        search_hold(0u);        /* a tune between two chunks released it */
    }
    g_pk_armed = 1u;
    const uint32_t spms = g_pk_sub / (4u * stride);         /* samples per millisecond */

    struct iqp_stats st;
    pk_stats_init(&st);
    const uint32_t t0 = XTASK_GET_TICK();
    struct odji_rsp hdr = { ODJI_MAGIC, CMD_IQ_STREAM_PACKED,
                            IQP_STATUS(n, fmt, resumed) | (hw27 ? IQP_STATUS_HW27_BIT : 0u),
                            frames * frame_bytes + (uint32_t)sizeof(st) };
    if (usb_send_all(dev, (const uint8_t *)&hdr, sizeof(hdr)) < 0) {
        if (cp_on && !g_cp_pending_seq) ((cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR)->active_hint = 0u;
        pk_ring_stop(base);
        return;
    }

    if (cached) pk_cache_on();
    st.ccr = REG32(SCB_CCR);

    uint32_t rd = g_pk_rd, shift = g_pk_shift, shiftb = g_pk_shift_b, lost = 0u, gap = 0u, stalls = 0u, spins = 0u, other = 0u, busy = 0u;
    uint64_t cycles = 0u, usb_cycles = 0u;
    uint8_t *cp_prev = (uint8_t *)0;
    uint32_t cp_slot = 0u;
    int ok = 1;
    while (st.frames < frames) {
        const uint32_t wr = REG32(base + 0x5cu);
        const uint32_t now = REG32(DWT_CYCCNT);
        if (wr < PK_RING_BASE || wr >= PK_RING_BASE + PK_RING_LEN) {
            VTASK_DELAY(1);
            if (++stalls > 500u) { ok = 0; break; }
            continue;
        }
        pk_gap_watch(wr - PK_RING_BASE, now);
        /* whole samples at any stride (a pause leaves the pointer 0, 32 or 64 bytes past a
         * subframe boundary, and the frame before it ends exactly there) */
        const uint32_t wr_raw = wr - PK_RING_BASE;
        const uint32_t wr_off = (stride == 3u) ? (wr_raw - (wr_raw % 24u)) : (wr_raw & ~15u);
        uint32_t avail = (wr_off >= rd) ? (wr_off - rd) : (PK_RING_LEN - rd + wr_off);
        if (avail > st.max_backlog) st.max_backlog = avail;
        /* The writer is about to lap the reader: skip ahead and tell the receiver how much */
        if (avail > (PK_RING_LEN * 3u) / 4u) {
            const uint32_t keep = PK_RING_LEN / 4u;
            if (g_pk_ant.pending && (g_pk_ant.at + PK_RING_LEN - rd) % PK_RING_LEN <= avail - keep) {
                g_pk_ant.sent = g_pk_ant.a.now;         /* it took effect in what is skipped */
                g_pk_ant.smate = g_pk_ant.next;
                g_pk_ant.pending = 0u;
                other = 1u;
            }
            lost += (avail - keep) / (4u * stride);
            rd = (wr_off + PK_RING_LEN - keep) % PK_RING_LEN;
            if (stride == 3u) rd -= rd % 24u;
            avail = keep;
            if (cp_on) other = 1u;
        }
        /* Only now: a change takes effect up to 2 ms ahead of the writer, and with all but 2 ms of the ring unread (6 ms at
         * bw=4, 2 ms at bw=5) that would be a whole lap ahead of the reader */
        if (g_pk_ant.on && avail + 2u * g_pk_sub <= PK_RING_LEN) pk_antenna_watch(wr - PK_RING_BASE, g_pk_sub, PK_RING_LEN);
        /* A receiver pause lies ahead: the frame that reaches it ends there, and the next
         * one says how many samples the pause swallowed. While the pause is still being
         * measured, nothing past it is read. */
        uint32_t take = n, hold = 0u;
        if (g_pk_gw.open || g_pk_gw.pend_ms != 0u) {
            const uint32_t at = g_pk_gw.open ? g_pk_gw.pos : g_pk_gw.pend_pos;
            uint32_t d = (at >= rd) ? at - rd : at + PK_RING_LEN - rd;
            /* stride 3 reads in 24-byte pairs but a pause stands 0, 32 or 64 bytes past a boundary: off the grid, d never
             * reached 0 and the frames shrank to empty ones until the ring overran */
            if (stride == 3u) d -= d % 24u;
            if (d == 0u || d > avail) {         /* reached (or skipped over by an overrun) */
                if (g_pk_gw.open) {
                    hold = (d == 0u) ? 1u : 0u;
                } else {
                    gap += g_pk_gw.pend_ms * spms;
                    st.pauses++;
                    g_pk_gw.pend_ms = 0u;
                    other = 1u;         /* a pause is how the gain changes: the level after it is another one too */
                }
            } else {
                const uint32_t need_d = cp_on ? hdz27_in_bytes(take) : n * 4u * stride;
                if (d < need_d) {
                    take = cp_on ? ((d / 8u > 4u) ? ((d / 8u - 4u) * 225u) / 256u : 0u) : (d / (4u * stride));
                }
            }
        }
        if (g_pk_ant.pending) {
            const uint32_t d = (g_pk_ant.at >= rd) ? g_pk_ant.at - rd : g_pk_ant.at + PK_RING_LEN - rd;
            if (d == 0u) { g_pk_ant.sent = g_pk_ant.a.now; g_pk_ant.smate = g_pk_ant.next; g_pk_ant.pending = 0u; other = 1u; }
            else {
                const uint32_t lim = cp_on ? ((d / 8u > 4u) ? ((d / 8u - 4u) * 225u) / 256u : 0u) : (d / (4u * stride));
                if (lim < take) take = lim;
            }
        }
        if (cp_on && take == 0u) {
            /* Too few bytes remain before a pause/antenna boundary for 4-tap polyphase: skip across cleanly */
            other = 1u;
            continue;
        }
        if (stride == 3u) take &= ~1u;
        const uint32_t need_take = cp_on ? hdz27_in_bytes(take) : (take * 4u * stride);
        if (cp_prev && (busy > 16u || hold || avail < need_take)) {
            const uint32_t u0 = REG32(DWT_CYCCNT);
            const int sent = usb_send_all(dev, cp_prev, frame_bytes);
            usb_cycles += (uint32_t)(REG32(DWT_CYCCNT) - u0);
            cp_prev = (uint8_t *)0;
            if (sent < 0) { ok = 0; break; }
            continue;
        }
        /* When the ring never runs dry (at bw=5 when the packer is behind) the task would never sleep, and about 5.4 s
         * later the radio resets and leaves USB (measured 6 of 6 times 2026-12-08; with a sleep every 16 frames, none in
         * 45 s). */
        if (busy > 16u) {
            busy = 0u;
            VTASK_DELAY(1);
            g_pk_tick = REG32(DWT_CYCCNT);
            continue;
        }
        if (hold || avail < need_take) {
            /* Packing and sending a frame takes most of its time, so the next one is nearly there, but a delay lasts until the next
             * tick and makes it up to 1 ms late. So only if that tick comes soon after the frame; otherwise wait here. Not
             * always: without any delay the radio restarts after 5 s (measured), its other tasks need the core too. */
            const uint32_t left = (((need_take - (hold ? 0u : avail)) >> 6) * g_pk_gw.c4k) >> 6;
            const uint32_t tick = g_pk_gw.cpt - (now - g_pk_tick) % g_pk_gw.cpt;       /* cycles until the next one */
            if (hold || spins >= PK_SPINS || left > g_pk_gw.cpt * 3u / 8u || (tick >= left && tick - left < g_pk_gw.cpt / PK_LATE)) {
                spins = 0u;
                busy = 0u;
                VTASK_DELAY(1);
                g_pk_tick = REG32(DWT_CYCCNT);
                if (++stalls > 500u) { ok = 0; break; }
            } else {
                spins++;
                pk_spin(now, left + 64u);
            }
            continue;
        }
        spins = 0u;
        stalls = 0u;
        busy++;

        uint8_t *const buf = cp_on ? (uint8_t *)(uintptr_t)(cp_slot ? CP_OUT_SLOT1 : CP_OUT_SLOT0) : buf_base;
        struct iqp_frame_hdr *fh = (struct iqp_frame_hdr *)buf;
        if (shift > IQP_SHIFT_MAX_IQ44) {
            /* first frame after arming: no previous frame to take the level from */
            if (cached) pk_dcache_invalidate(PK_RING_BASE, PK_RING_LEN);
            shift = iqp_pick_shift(fmt, pk_level(rd, n, stride), shift);
        } else if (other) {
            if (cached) {
                const uint32_t bytes = take * 4u * stride, first = PK_RING_LEN - rd < bytes ? PK_RING_LEN - rd : bytes;
                pk_dcache_invalidate(PK_RING_BASE + rd, first);
                if (first < bytes) pk_dcache_invalidate(PK_RING_BASE, bytes - first);
            }
            shift = iqp_pick_shift(fmt, pk_level(rd, take, stride), IQP_SHIFT_MAX_IQ44 + 1u);
            if (cp_on) cp_run_job(CP_OP_RESET, 1u);
        }
        const uint32_t whole = !other && take == n;
        other = 0u;
        const uint32_t c0 = REG32(DWT_CYCCNT);
        const uint32_t ph2 = fmt == IQP_FMT_PH8X2;
        if (ph2) { g_pk_peak2[0] = g_pk_peak2[1] = 0u; if (shiftb > IQP_SHIFT_MAX_IQ44) shiftb = shift; }
        uint32_t peak;
        if (cp_on) {
            const uint32_t seq = cp_start_job(CP_OP_HDZ27_IQ44, 0u, PK_RING_BASE, PK_RING_LEN, rd,
                                              (uint32_t)(uintptr_t)(buf + sizeof(*fh)), take, shift, 1u);
            if (!seq) { ok = 0; break; }
            int sent = 0;
            if (cp_prev) {
                const uint32_t u0 = REG32(DWT_CYCCNT);
                sent = usb_send_all(dev, cp_prev, frame_bytes);
                usb_cycles += (uint32_t)(REG32(DWT_CYCCNT) - u0);
                cp_prev = (uint8_t *)0;
            }
            if (!cp_wait_job(seq) || sent < 0) { ok = 0; break; }
            cp_ctrl_t *const cp = (cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR;
            peak = cp->out_peak;
            rd   = cp->out_rd;
            cycles += cp->last_cycles;
        } else {
            peak = pk_pack(&rd, take, stride, fmt, ph2 ? shift | shiftb << 8 : shift, cached, buf + sizeof(*fh) + (ph2 ? IQP_PH8X2_PRELUDE : 0u));
            cycles += (uint32_t)(REG32(DWT_CYCCNT) - c0);
        }
        if (take < 1024u) peak = g_pk_peak;     /* too few samples to judge the level by */
        g_pk_peak = peak;
        if (g_pk_ant.on && whole && !g_pk_ant.pending) pk_antenna_scale(peak);
        fh->magic = IQP_MAGIC;
        fh->seq   = g_pk_seq++;
        if (ph2) {
            const uint32_t a = g_pk_ant.sent, b = g_pk_ant.smate, lo = a < b ? a : b, hi = a < b ? b : a;
            uint8_t *const pre = buf + sizeof(*fh);
            fh->fmt   = (uint8_t)(fmt | (gap ? IQP_FMT_PAUSE : 0u) | lo << 4);
            fh->shift = (uint8_t)shift;
            pre[0] = (uint8_t)hi; pre[1] = (uint8_t)shiftb; pre[2] = a != b ? IQP_PH8X2_PAIR : 0u; pre[3] = 0u;
        } else {
            fh->fmt   = (uint8_t)(fmt | (gap ? IQP_FMT_PAUSE : 0u) | (g_pk_ant.on ? g_pk_ant.sent << 4 : 0u));
            fh->shift = (uint8_t)shift;
        }
        fh->n     = (uint16_t)take;
        fh->peak  = (uint16_t)(peak > 0xffffu ? 0xffffu : peak);
        fh->lost  = lost + gap;
        st.lost += lost;
        st.paused += gap;
        lost = 0u;
        gap = 0u;
        if (ph2) {
            shift = iqp_pick_shift(fmt, take < 1024u ? peak : g_pk_peak2[0], shift);
            shiftb = iqp_pick_shift(fmt, take < 1024u ? peak : g_pk_peak2[1], shiftb);
        } else shift = iqp_pick_shift(fmt, peak, shift);
        if (buf_cached && !ph2) pk_dcache_clean((uint32_t)(uintptr_t)buf, frame_bytes);
        if (cp_on) {
            cp_prev = buf;
            cp_slot ^= 1u;
        } else {
            const uint32_t c1 = REG32(DWT_CYCCNT);
            const int sent = usb_send_all(dev, buf, frame_bytes);
            /* The driver copies a frame into its own buffers with the core, through the cache (the USB session, 2026-12-09):
             * a two-antenna frame's 16 KiB need no write-back, so its lines are dropped instead of cleaned */
            if (buf_cached && ph2) pk_dcache_invalidate((uint32_t)(uintptr_t)buf, frame_bytes);
            usb_cycles += (uint32_t)(REG32(DWT_CYCCNT) - c1);
            if (sent < 0) { ok = 0; break; }
        }
        st.frames++;
        st.samples += take;
    }

    if (ok && cp_prev) {
        const uint32_t u0 = REG32(DWT_CYCCNT);
        if (usb_send_all(dev, cp_prev, frame_bytes) < 0) ok = 0;
        usb_cycles += (uint32_t)(REG32(DWT_CYCCNT) - u0);
    }

    if (cached) pk_cache_off();
    if (gap != 0u) {            /* a pause found after the last frame: the next chunk passes it on */
        g_pk_gw.pend_ms  = gap / spms;
        g_pk_gw.pend_pos = rd;
        st.pauses--;
    }
    g_pk_rd = rd;
    g_pk_shift = shift;
    g_pk_shift_b = shiftb;
    if (!ok || !(flags & IQP_F_KEEP)) {
        if (cp_on && !g_cp_pending_seq) ((cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR)->active_hint = 0u;
        pk_ring_stop(base);
    }

    st.ticks = XTASK_GET_TICK() - t0;
    st.pack_cycles_lo = (uint32_t)cycles;
    st.pack_cycles_hi = (uint32_t)(cycles >> 32);
    st.usb_cycles_lo = (uint32_t)usb_cycles;
    st.usb_cycles_hi = (uint32_t)(usb_cycles >> 32);
    if (ok) {
        /* frames the receiver still expects are not coming if we bailed out; the stats
         * trailer is only meaningful after a complete stream */
        usb_send_all(dev, (const uint8_t *)&st, sizeof(st));
    }
}

static int usb_send_all(void *dev, const uint8_t *src, uint32_t len)
{
    uint32_t sent = 0;
    uint32_t retries = 0;
    while (sent < len) {
        uint32_t chunk = len - sent;
        if (chunk > 65536u) chunk = 65536u;
        int n = DEV_WRITE(dev, 0, src + sent, chunk);
        if (n > 0) {
            sent += (uint32_t)n;
            retries = 0;
        } else {
            if (++retries > 500u) return -1;
            VTASK_DELAY(1);
        }
    }
    return (int)sent;
}

/* The USB driver sends usb0bulk10's IN data from a pool of five 2 KiB buffers, one transfer and one
 * zero-length packet per buffer, each with an interrupt: about 31 MB/s. Pointed at bigger buffers in
 * LK SRAM nobody uses, the same writes go out in 32 KiB transfers: 94 MB/s with 8 KiB frames, measured
 * 2026-12-09 (fw 01.00.1600). Each pool entry is node + 0x10 and holds the data pointer, then the
 * capacity at +8. Only a pool exactly as stock leaves it is changed. */
#define USB_POOL        0x61021bb8u
#define USB_POOL_NODES  5u
#define USB_NODE_SIZE   0x83cu
#define USB_NODE_CAP    0x800u
#define USB_NODE_MAGIC  0x0002f0b3u
#define USB_BIG_BASE    0x61100000u     /* 0x61100000..0x6117ffff: zero and untouched under load */
#define USB_BIG_CAP     0x8000u

static uint32_t usb_pool_widen(void)
{
    if (REG32(USB_POOL + 4u * USB_POOL_NODES) != USB_NODE_SIZE) return 0u;
    for (uint32_t i = 0; i < USB_POOL_NODES; i++) {
        const uint32_t e = REG32(USB_POOL + 4u * i);
        if (e < 0x61000000u || e >= 0x61100000u || (e & 3u)) return 0u;
        if (REG32(e - 0x0cu) != USB_NODE_SIZE || REG32(e + 0x28u) != USB_NODE_MAGIC) return 0u;
        if (REG32(e) == USB_BIG_BASE + i * USB_BIG_CAP && REG32(e + 8u) == USB_BIG_CAP) continue;   /* done before */
        if (REG32(e) != e + 0x34u || REG32(e + 8u) != USB_NODE_CAP) return 0u;
    }
    for (uint32_t i = 0; i < USB_POOL_NODES; i++) {
        const uint32_t e = REG32(USB_POOL + 4u * i);
        __asm__ volatile("cpsid i" ::: "memory");
        REG32(e) = USB_BIG_BASE + i * USB_BIG_CAP;
        REG32(e + 8u) = USB_BIG_CAP;
        __asm__ volatile("dsb sy\n\tcpsie i" ::: "memory");
    }
    return 1u;
}

#ifdef HOOK_RAW_TEST
/* ==== Raw ring test: -DHOOK_RAW_TEST builds it in place of the packed stream (both do not fit) ====
 * The ring as it is, in windows straight from SHARERAM, the first 16 bytes of each overwritten with
 * magic, sequence, bytes lost so far and the write offset. Reader: usbbench raw (analog-tools/usb).
 * With IQP_F_CACHED the ring is read through the D-cache: uncached, the copies into the USB pool
 * reach 117 MB/s, under the ring's 122.88, keep the core 98 % busy and the radio reset after 30 s. */
#define CMD_RAW_TEST  44u   /* a0 windows (0: until a write fails), a1 ant mask, a2 IQP_F_* (bw, hold), a3 window bytes */
#define RAW_MAGIC     0x57415254u   /* "TRAW" */
#define RAW_STATS     0x53574152u   /* "RAWS" */
struct raw_stats {
    uint32_t magic, windows, lost_bytes, overruns, pauses, paused_ms, ticks, cpt;
    uint32_t usb_lo, usb_hi, max_backlog, stalls, win, len, ccr, fails;
    uint32_t ring_lo, ring_hi, slot0, slot1b, cur_nf, rx_ticks2, rx_ticks3, spare;
};

static void raw_test(void *dev, uint32_t windows, uint32_t ant_mask, uint32_t flags, uint32_t win)
{
    const uint32_t base = get_live_dump_base();
    struct raw_stats st;
    for (uint32_t i = 0; i < sizeof st / 4u; i++) ((volatile uint32_t *)&st)[i] = 0u;
    if (ant_mask == 0u) ant_mask = 0x0cu;
    pk_cycle_counter_start();
    if (g_pk_gw.cpt == 0u) {
        uint32_t c = 0u;
        for (int i = 0; i < 4; i++) c += pk_cycles_per_tick();
        g_pk_gw.cpt = c / 4u;
    }
    const uint32_t bw = (flags >> 8) & 15u;
    if (bw == 4u || bw == 5u || g_pk_sub == 0u) g_pk_sub = (bw == 5u) ? 2u * PK_SUBFRAME : PK_SUBFRAME;
    g_pk_gw.c4k = g_pk_gw.cpt / (g_pk_sub / 4096u);
    g_pk_len = pk_ring_len(flags, 0u);
    win &= ~1023u;
    if (win < 4096u || win > 0x10000u) win = 0x10000u;
    pk_start(base, ant_mask, flags, 0u, 0u);
    g_pk_armed = 1u;
    const uint32_t cached = (flags & IQP_F_CACHED) ? 1u : 0u;       /* the ring read through the D-cache (MPU R13) */
    const uint32_t nap = ((flags >> 24) & 15u) ? ((flags >> 24) & 15u) : 16u;   /* windows between sleeps */
    if (cached) pk_cache_on();
    g_pk_gw.valid = 0u;
    g_pk_gw.pend_ms = 0u;
    const uint32_t len = PK_RING_LEN;

    struct odji_rsp hdr = { ODJI_MAGIC, CMD_RAW_TEST, win, 0xffffffffu };
    if (usb_send_all(dev, (const uint8_t *)&hdr, sizeof hdr) < 0) { pk_ring_stop(base); return; }

    const uint32_t t0 = XTASK_GET_TICK();
    uint64_t usb = 0u;
    uint32_t rd = 0u, seq = 0u, busy = 0u, stalls = 0u, lastw = 0xffffffffu;
    uint64_t ring = 0u;
    const uint32_t tk2 = REG32(RXDFE_TICKS(2)), tk3 = REG32(RXDFE_TICKS(3));
    while (windows == 0u || seq < windows) {
        const uint32_t wr = REG32(base + 0x5cu);
        if (wr < PK_RING_BASE || wr >= PK_RING_BASE + len) {
            VTASK_DELAY(1);
            if (++stalls > 500u) { st.fails++; break; }
            continue;
        }
        stalls = 0u;
        if (lastw != 0xffffffffu) ring += (wr >= lastw) ? wr - lastw : wr + len - lastw;
        lastw = wr;
        pk_gap_watch(wr - PK_RING_BASE, REG32(DWT_CYCCNT));
        if (g_pk_gw.pend_ms) { st.pauses++; st.paused_ms += g_pk_gw.pend_ms; g_pk_gw.pend_ms = 0u; }
        const uint32_t off = (wr - PK_RING_BASE) & ~15u;
        uint32_t avail = (off >= rd) ? off - rd : len - rd + off;
        if (avail > st.max_backlog) st.max_backlog = avail;
        if (avail > len - 2u * win) {           /* the writer is about to lap us: skip to two windows behind it */
            const uint32_t keep = win;
            const uint32_t nrd = (off + len - keep) % len;
            st.lost_bytes += (avail - keep);
            st.overruns++;
            rd = nrd - nrd % 1024u;
            continue;
        }
        if (busy >= nap) { busy = 0u; VTASK_DELAY(1); continue; }   /* the radio resets after ~5 s without a sleep */
        if (avail < win) { VTASK_DELAY(1); continue; }
        /* rd + win may cross the end of the ring: send to the end, the rest from the start */
        const uint32_t first = (len - rd < win) ? len - rd : win;
        if (cached) {
            pk_dcache_invalidate(PK_RING_BASE + rd, first);
            if (first < win) pk_dcache_invalidate(PK_RING_BASE, win - first);
        }
        uint32_t *h = (uint32_t *)(uintptr_t)(PK_RING_BASE + rd);
        h[0] = RAW_MAGIC; h[1] = seq; h[2] = st.lost_bytes; h[3] = off;
        if (cached) pk_dcache_clean(PK_RING_BASE + rd, 16u);   /* else a later eviction writes it over newer samples */
        const uint32_t c0 = REG32(DWT_CYCCNT);
        int ok = usb_send_all(dev, (const uint8_t *)(uintptr_t)(PK_RING_BASE + rd), first) >= 0;
        if (ok && first < win) ok = usb_send_all(dev, (const uint8_t *)(uintptr_t)PK_RING_BASE, win - first) >= 0;
        usb += (uint32_t)(REG32(DWT_CYCCNT) - c0);
        if (!ok) { st.fails++; break; }
        rd = (rd + win) % len;
        seq++;
        busy++;
    }
    if (cached) pk_cache_off();
    pk_ring_stop(base);
    st.magic = RAW_STATS; st.windows = seq; st.ticks = XTASK_GET_TICK() - t0; st.cpt = g_pk_gw.cpt;
    st.ring_lo = (uint32_t)ring; st.ring_hi = (uint32_t)(ring >> 32);
    st.slot0 = REG32(G3_SCAN_SLOT0_A); st.slot1b = REG32(G3_SCAN_SLOT1_B); st.cur_nf = REG32(L1C_RF_CUR_NF);
    st.rx_ticks2 = REG32(RXDFE_TICKS(2)) - tk2; st.rx_ticks3 = REG32(RXDFE_TICKS(3)) - tk3;
    st.usb_lo = (uint32_t)usb; st.usb_hi = (uint32_t)(usb >> 32); st.win = win; st.len = len; st.ccr = REG32(SCB_CCR);
    if (!st.fails) usb_send_all(dev, (const uint8_t *)&st, sizeof st);
}
#endif

static void send_rsp(void *dev, uint32_t cmd, uint32_t status,
                     const void *payload, uint32_t len)
{
    struct odji_rsp hdr;
    hdr.magic  = ODJI_MAGIC;
    hdr.cmd    = cmd;
    hdr.status = status;
    hdr.len    = len;
    if (usb_send_all(dev, (const uint8_t *)&hdr, sizeof(hdr)) < 0) return;
    if (len > 0 && payload != NULL) {
        usb_send_all(dev, (const uint8_t *)payload, len);
    }
}

static void odji_sdr_task(void *arg);
static void odji_sdr_task_big(void *arg)
{
    uint8_t fast[PK_FAST_LEN] __attribute__((aligned(32)));
    if (((uintptr_t)fast >> 20) == 0x200u) g_pk_fast = fast;
    REG32(0x6117fff4u) = (uint32_t)(uintptr_t)fast;     /* test: where it went */
    odji_sdr_task(arg);
}

static void odji_sdr_task(void *arg)
{
    (void)arg;
    VTASK_DELAY(300);

    void *dev = NULL;
    for (int i = 0; i < 50 && !dev; i++) {
        dev = DEV_FIND_NAME("usb0bulk10");
        if (!dev) VTASK_DELAY(200);
    }
    if (!dev) {
        for (;;) VTASK_DELAY(1000);
    }

    uint32_t dev_id = *(uint32_t *)((uint8_t *)dev + 12);
    void *opened = DEV_OPEN_ID(dev_id, 3u);
    if (!opened) {
        for (;;) VTASK_DELAY(1000);
    }

    for (;;) {
        int n = DEV_READ(opened, 0, g_rx_buf, sizeof(g_rx_buf));
        if (n < 0) {
            VTASK_DELAY(20);
            continue;
        }
        if (n < (int)sizeof(struct odji_req)) {
            continue;
        }

        const struct odji_req *req = (const struct odji_req *)g_rx_buf;
        if (req->magic != ODJI_MAGIC) {
            continue;
        }
        if (!g_usb_wide) g_usb_wide = usb_pool_widen();

        switch (req->cmd) {
        case CMD_PING: {
            uint32_t base = get_live_dump_base();
            uint32_t info[8];
            info[0] = XTASK_GET_TICK();
            info[1] = REG32(base + 0x00u);
            info[2] = REG32(base + 0x24u);
            info[3] = REG32(base + 0x2cu);
            info[4] = REG32(0x52040000u);
            info[5] = REG32(0x5200c000u);
            info[6] = base;
            info[7] = g_usb_wide;
            send_rsp(opened, CMD_PING, 0u, info, sizeof(info));
            break;
        }
        case CMD_READ_MEM: {
            uint32_t addr = req->a0;
            uint32_t len  = req->a1;
            if (len > READ_MAX) len = READ_MAX;
            send_rsp(opened, CMD_READ_MEM, 0u, (const void *)(uintptr_t)addr, len);
            break;
        }
        case CMD_W32_BATCH: {
            uint32_t pairs = req->a0;
            /* all that it announces, or nothing: the rest of the buffer is an older request's */
            if (pairs > 64u || (uint32_t)n < sizeof(struct odji_req) + pairs * 8u) pairs = 0u;
            const uint32_t *kv = (const uint32_t *)(g_rx_buf + sizeof(struct odji_req));
            uint32_t ok = 0u;
            for (uint32_t i = 0; i < pairs; i++) {
                uint32_t a = kv[i * 2u] & ~3u;
                if (is_write_forbidden(a)) continue;
                REG32(a) = kv[i * 2u + 1u];
                ok++;
            }
            send_rsp(opened, CMD_W32_BATCH, ok, NULL, 0u);
            break;
        }
        case CMD_TUNE_5G: {
            uint32_t nf = req->a0 & 0xffffu;
            if (!is_valid_nf(nf)) {
                uint32_t err = 0xe0000002u;
                send_rsp(opened, CMD_TUNE_5G, err, &err, 4u);
                break;
            }
            uint32_t ms = 0u;
            uint32_t cur = tune_5g_sync(nf, &ms);
            uint32_t res[2] = { cur, ms };
            send_rsp(opened, CMD_TUNE_5G, (cur == nf) ? 0u : 0xe0000003u, res, sizeof(res));
            break;
        }
#ifdef HOOK_RAW_TEST
        case CMD_RAW_TEST: {
            raw_test(opened, req->a0, req->a1, req->a2, req->a3);
            break;
        }
#else
        case CMD_IQ_STREAM_PACKED: {
            run_iq_stream_packed(opened, req->a0, req->a1, req->a2, req->a3);
            break;
        }
#endif
        case CMD_RESTORE_DIGITAL: {
            restore_digital_stock();
            uint32_t ok = REG32(G3_SCAN_SLOT0_A);
            send_rsp(opened, CMD_RESTORE_DIGITAL, 0u, &ok, 4u);
            break;
        }
        default:
            send_rsp(opened, req->cmd, 0xdead0001u, NULL, 0u);
            break;
        }
    }
}

__attribute__((section(".text.entry")))
int odji_omc_hook(void)
{
    /* Map SHARERAM 0x73000000..0x733fffff RW via R12 and L1C ITCM 0x71000000..0x710fffff RW via R14 */
    map_shareram_mpu_r12();
    map_l1c_itcm_mpu_r14();

    /* Zero .bss in already-RW former LK SRAM (0x61180000, MPU R4) */
    extern uint32_t __bss_start, __bss_end;
    for (uint32_t *p = &__bss_start; p < &__bss_end; p++) {
        *p = 0u;
    }

    int ret = STOCK_OMC_INIT();

    struct kal_task_attr attr;
    attr.name       = "odji_sdr";
    attr.stack_buf  = NULL;
    attr.stack_size = 0x1000u + PK_FAST_LEN + 0x400u;
    attr.priority   = 0x1au;
    attr.flags      = 0u;
    attr.entry      = odji_sdr_task_big;
    attr.arg        = NULL;
    attr.rsv[0]     = 0u;
    attr.rsv[1]     = 0u;
    attr.rsv[2]     = 0u;

    (void)KAL_TASK_CREATE(&g_task_handle, &attr);
    if (!g_task_handle) {               /* no room for the big stack: as before */
        attr.stack_size = 0x1000u;
        attr.entry = odji_sdr_task;
        (void)KAL_TASK_CREATE(&g_task_handle, &attr);
    }
    return ret;
}
