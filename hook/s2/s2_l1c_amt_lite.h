/* SPDX-License-Identifier: MIT */
#ifndef S2_L1C_AMT_LITE_H
#define S2_L1C_AMT_LITE_H

#include <stddef.h>
#include <stdint.h>
#include "s2_hw.h"

#define S2_AMT_LITE_MAGIC 0x5332414cu /* S2AL */
#define S2_AMT_LITE_VERSION 1u
#define S2_AMT_LITE_MAILBOX_GLOBAL S2_L1C_DTCM_GLOBAL

/* Optional flags in S2_AMT_LITE_CONFIGURE arg1:
 *   bit 31: select 17.0 MS/s narrowband resampler (default 27.0 MS/s wideband)
 *   bit  8: opt out of Door 2 (0x52110000) planar 16-bit DMA in 4-ant mode (fallback to 4x8-bit DUMP_DMA) */
#define S2_AMT_LITE_CFG_NARROW   (1u << 31)
#define S2_AMT_LITE_CFG_NO_DOOR2 (1u << 8)

enum s2_amt_lite_command {
    S2_AMT_LITE_QUERY = 1,
    S2_AMT_LITE_SET_CALIBRATION = 2, /* args: signed reference trim, RC result, 0 */
    S2_AMT_LITE_CONFIGURE = 3,       /* args: center kHz, Band 4 RX mask, signed gain dB */
    S2_AMT_LITE_START = 4,           /* args: 0, 0, 0 */
    S2_AMT_LITE_STOP = 5,            /* args: 0, 0, 0 */
    S2_AMT_LITE_MEASURE_RC = 6,      /* args: RFIC port (0/1, or 2=both), signed reference trim, 0 */
    S2_AMT_LITE_SET_GAIN = 7,        /* args: ant_mask, signed gain_ant2_db, signed gain_ant3_db */
    S2_AMT_LITE_SET_NCO = 8,         /* args: nco_step, 0, 0 */
    S2_AMT_LITE_SET_RX_TRIM = 9,     /* args: packed 4 x int8 Band 4 LUT step trims (A0..A3), 0, 0 */
    S2_AMT_LITE_CAL_DCOC = 10,       /* args: ant_mask (0=active), mode (0=cal, 1=reset 0x08), 0 */
};

enum s2_amt_lite_state {
    S2_AMT_LITE_IDLE = 0,
    S2_AMT_LITE_PREPARED = 1, /* RF settings computed, capture hardware idle */
    S2_AMT_LITE_FAULT = 2,
    S2_AMT_LITE_RUNNING = 3,  /* RFIC locked, RXDFE descriptors active, I/Q DMA streaming */
};

enum s2_amt_lite_status {
    S2_AMT_LITE_OK = 0,
    S2_AMT_LITE_BAD_COMMAND = 1,
    S2_AMT_LITE_BAD_ARGUMENT = 2,
    S2_AMT_LITE_NO_CALIBRATION = 3,
    S2_AMT_LITE_NOT_PREPARED = 4,
    S2_AMT_LITE_RF_BRINGUP_PENDING = 5,
    S2_AMT_LITE_UNAVAILABLE = 6,
    S2_AMT_LITE_BUSY = 7,
    S2_AMT_LITE_TIMEOUT = 8,
    S2_AMT_LITE_CLOCK_UNLOCKED = 9,
};

struct s2_amt_lite_tune {
    uint32_t center_khz;
    uint32_t lo_khz;
    uint32_t nf;
    uint32_t ant_mask;
    int32_t gain_db;
    uint32_t pll_integer;
    uint32_t pll_fraction;
    uint32_t nco_step;
    uint32_t resampler_step;
    uint32_t lpf_cap;
    uint32_t pll_words[4]; /* Divider and fraction writes within RFIC event 0x65 */
    uint32_t lpf_words[6]; /* RX LPF event 0x68 */
};

/* A single AP/CP writer publishes nonzero req_seq after the three arguments.
 * L1C publishes rsp_seq last. Wait for that sequence before reusing the slot.
 * Read the tune and calibration data after the response barrier, before the next request. */
struct s2_amt_lite_mailbox {
    uint32_t magic;
    uint32_t version;
    uint32_t heartbeat;
    uint32_t state;
    uint32_t req_seq;
    uint32_t req_op;
    uint32_t req_args[3];
    uint32_t rsp_seq;
    uint32_t rsp_status;
    uint32_t calibration_valid;
    int32_t reference_trim;
    uint32_t rc_code;
    struct s2_amt_lite_tune tune;
    uint32_t fault_cfsr;
    uint32_t fault_hfsr;
    uint32_t rxdfe_done_ant2;
    uint32_t rxdfe_done_ant3;
    uint32_t dma_cursor;
    uint32_t rf_reg_check;
    /* Phase E3 calibration extensions (append-only after +0xa0 for ABI compatibility) */
    uint32_t rc_code_port[2];    /* +0xa0: per-port RC cal result (port0=RFIC0, port1=RFIC1) */
    uint32_t rc_valid_mask;      /* +0xa8: bit0=RFIC0 valid, bit1=RFIC1 valid */
    int8_t   rx_gain_trim[4];    /* +0xac: per-antenna Band 4 factory AMT LUT step trim */
    uint8_t  dcoc_cal[4][4];     /* +0xb0: per-antenna RFIC B5/B6 analog DCOC regs [4e..51] */
    uint32_t dcoc_valid_mask;    /* +0xc0: bit a = antenna a analog DCOC calibrated */
    uint32_t dcoc_before_rms;    /* +0xc4: packed 4 x uint8 pre-cal |DC_I|+|DC_Q| residual */
    uint32_t dcoc_after_rms;     /* +0xc8: packed 4 x uint8 post-cal |DC_I|+|DC_Q| residual */
    /* Door 2 (0x52110000) 4-antenna planar 16-bit Raw Time-Domain DMA metadata (append-only) */
    uint32_t door2_en;           /* +0xcc: 1 when Door 2 planar 16-bit DMA is active (default for 4-ant) */
    uint32_t door2_ring_base;    /* +0xd0: SHARERAM base (0x73200000, 4 x 256 KiB = 1 MiB) */
    uint32_t door2_lane_stride;  /* +0xd4: byte stride between adjacent antenna rings (0x40000 = 256 KiB) */
    uint32_t door2_ring_words;   /* +0xd8: 32-bit complex samples per antenna ring (0x10000 = 65,536) */
    uint32_t door2_wr0;          /* +0xdc: initial 0x521100e4 counter latched at Door 2 arm */
};

_Static_assert(offsetof(struct s2_amt_lite_mailbox, req_seq) == 0x10u, "AMT Lite request layout");
_Static_assert(offsetof(struct s2_amt_lite_mailbox, rsp_seq) == 0x24u, "AMT Lite response layout");
_Static_assert(offsetof(struct s2_amt_lite_mailbox, tune) == 0x38u, "AMT Lite tune layout");
_Static_assert(offsetof(struct s2_amt_lite_mailbox, rc_code_port) == 0xa0u, "AMT Lite ext layout");
_Static_assert(offsetof(struct s2_amt_lite_mailbox, door2_en) == 0xccu, "AMT Lite Door 2 layout");
_Static_assert(sizeof(struct s2_amt_lite_mailbox) == 0xe0u, "AMT Lite mailbox size");

#endif
