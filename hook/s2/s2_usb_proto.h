/* SPDX-License-Identifier: MIT */
/*
 * s2_usb_proto.h — Lean binary USB 3.0 bulk command + zero-copy I/Q streaming
 * protocol shared between standalone Sparrow2 ap_usb firmware and E3T Linux host tools.
 */
#ifndef S2_USB_PROTO_H
#define S2_USB_PROTO_H

#include <stdint.h>

#define S2_USB_PROTO_MAGIC  0x53325533u /* "S2U3" */
#define S2_USB_PROTO_VID    0x1209u
#define S2_USB_PROTO_PID    0x5332u
#define S2_USB_EP_OUT       0x01u
#define S2_USB_EP_IN        0x81u

#define S2_USB_OP_PING        1u /* -> v0=cpuid, v1=gsnpsid, v2=(spd<<16)|ipc, v3=cp_hb */
#define S2_USB_OP_BENCH_TX    2u /* a0=bytes (default 8 MiB) -> zero-copy SHARERAM burst */
#define S2_USB_OP_CP_KICK     3u /* kick CP if halted -> v0=cp_magic, v1=ipc_ready */
#define S2_USB_OP_AMT_MODE    4u /* a0=1 enter / 0 exit -> forwards to cp_sdr */
#define S2_USB_OP_AMT_TUNE    5u /* a0=nf, a1=bw(3..5), a2=ant, a3=gain_db -> cp_sdr */
#define S2_USB_OP_SET_GAIN    6u /* a0=ant_mask, a1=(int32_t)gain_db -> cp_sdr */
#define S2_USB_OP_IQ_CAPTURE  7u /* a0=ant, a1=tap, a2=bytes (<=1 MiB) -> rsp + raw I/Q */
#define S2_USB_OP_READ32        8u  /* a0=addr (non-TX) -> v0=val */
#define S2_USB_OP_SET_RX_FILTER 9u  /* a0=rfic_lpf_mult (0=stock), a1=rxdfe_flags (bits 0..2) -> cp_sdr */
#define S2_USB_OP_DSP_BOOT      10u /* a0=0 built-in dsp_rpc, 1=custom container @ 0x73200000 -> v0=magic, v1=boot_cyc, v2=ipc1400, v3=dsp_pll */
#define S2_USB_OP_DSP_CALL      11u /* a0=dsp_op, a1=in_dmem, a2=out_dmem, a3=scratch_dmem -> v0=exec_cyc, v1=status, v2=magic */
#define S2_USB_OP_DSP_HALT      12u /* halt CEVA-XC DSP cleanly */
#define S2_USB_OP_MEM_WRITE     13u /* a0=dst (DMEM/SHARERAM), a1=len (<=256 KiB) -> ready rsp, host sends bulk OUT, done rsp */
#define S2_USB_OP_MEM_READ      14u /* a0=src (DMEM/SHARERAM), a1=len (<=256 KiB) -> rsp (extra_len=len) + bulk IN */
#define S2_USB_OP_AFE_PLL_WRITE      15u /* a0=reg_off (0x100..0x17c), a1=val, a2=relock(0/1) -> v0=stat180, v1=lock_us, v2=readback, v3=bb_pll */
#define S2_USB_OP_RXDFE_RESAMP_WRITE 16u /* a0=fs_hz (0=stock 30720000, else 20M..40M) -> patches L1C 0x71015dbc */
#define S2_USB_OP_IQ_STREAM          17u /* a0=ant, a1=tap, a2=num_512k_chunks (0=query telemetry) */
#define S2_USB_OP_FFT_STREAM         18u /* a0=ant|(sel<<4)|flags, a1=tap, a2=chunks(0=stat), a3=(cp_skip<<16)|stride */
#define S2_USB_OP_RXDFE_NCO_WRITE    19u /* a0=nco_step (0 & a1==0 restores stock), a1=force -> patches L1C 0x71016862 */
#define S2_USB_OP_FFT_SLIP           20u /* mid-stream EP1 OUT: a0=(int32_t)delta_samps (adjusts FFT_STREAM rd_samp) */
#define S2_USB_OP_SET_IQMC           21u /* a0=enable(0/1), a1=(w6<<16)|(w5&0xffff), a2=(w0<<16)|w4, a3=ant_mask(0=all) */
#define S2_USB_OP_TELEM              22u /* query 128-byte live Sparrow2 OpenOFDM front-end telemetry (extra_len=128) */
#define S2_USB_OP_AUTO_IQMC          23u /* local SHARERAM Gram-Schmidt IQMC cal for ANT2+ANT3 -> programs 0x731948f0 */
#define S2_USB_OP_DEMOD_STREAM       24u /* Phase C autonomous 2-ant MRC demod -> 480 B/sym packed cells (12.2 MB/s) */
#define S2_USB_OP_DEMOD_BATCH        25u /* Phase C zero-VTX silicon loopback: feed 2-ant IQ -> demod -> 480 B/sym */
#define S2_USB_OP_AMT_LITE           26u /* a0=AMT Lite command, a1..a3=args -> state, LO kHz, NCO, RC */
#define S2_USB_OP_RFIC_DUMP          27u /* a0=port(0/1), a1=bank(0..15) -> extra_len=128 (regs 0x00..0x7f) */

/* S2_USB_OP_FFT_STREAM a0 feature flags */
#define S2_FFT_FLAG_CMUL             (1u << 8)  /* chain stock OP_CMUL_CONJ after FFT */
#define S2_FFT_FLAG_SHL3             (1u << 9)  /* run 16-bit SIMD <<3 (OP_VSHL3_16) before FFT (+18 dB SQNR) */
#define S2_FFT_FLAG_AUTO_FE          (1u << 10) /* Phase B autonomous Sparrow2 AP front-end (AGC/CP/slip/NCO) */

/* S2_USB_OP_DEMOD_STREAM a0 feature flags (compatible with lukdmine's Sparrow2 DSP profile) */
#define S2_DEMOD_TRACK_SHIFT         16u
#define S2_DEMOD_TRACK_MASK          0x0fu      /* bits 16..19: REFRESH(0..3) | XSIGN | RECOVER */
#define S2_DEMOD_TRACK_REFRESH       3u         /* level 1..3: weights every 64, 32, 16 symbols from 8-sym window */
#define S2_DEMOD_TRACK_XSIGN         (1u << 2)  /* 2-ant: align ANT3 sign per comb pilot from conj(P0)*P1 */
#define S2_DEMOD_TRACK_RECOVER       (1u << 3)  /* fast demod restart when pilots return after fade/loss */
#define S2_DEMOD_CATCHUP             (1u << 21) /* skip whole banks to 2 banks behind writer after start/restart */
#define S2_DEMOD_RSP_CATCHUP         (1u << 13)
#define S2_DEMOD_KEEP_SHIFT          (1u << 22) /* keep carrier shift + gather tables across restarts if NCO steady */
#define S2_DEMOD_RSP_KEEP_SHIFT      (1u << 14)
#define S2_DEMOD_SLIP                (1u << 25) /* exact pilot turns, 4/3 CP amp fix, instant DSP weight rotation */
#define S2_DEMOD_RSP_SLIP            (1u << 15)
#define S2_DEMOD_LEVEL               (1u << 26) /* instant pow_avg step recovery + mean-weight rescale */
#define S2_DEMOD_RSP_LEVEL           (1u << 9)
#define S2_DEMOD_GAIN_HOLD           (1u << 28) /* hold RX gain at a3 bits 24..31 (int8 dB), disable AGC */
#define S2_DEMOD_HOLD_SHIFT          24u
#define S2_DEMOD_HOLD_MIN            (-33)
#define S2_DEMOD_HOLD_MAX            45
#define S2_DEMOD_RSP_GAIN_HOLD       (1u << 11)
#define S2_DEMOD_AGC_PEAKS           (1u << 29) /* AGC panic requires >=3/256 samples & >=2 ticks post-change */
#define S2_DEMOD_DC_HOLE             (1u << 30) /* exclude receiver DC bin (+-1.5 bins) from shift search & noise */
#define S2_DEMOD_RSP2_DC_HOLE        (1u << 0)
#define S2_DEMOD_SKIP_AHEAD          (1u << 31) /* skip 2 banks before ring overrun mark instead of lapping */
#define S2_DEMOD_RSP2_SKIP_AHEAD     (1u << 1)
#define S2_DEMOD_RSP2_DOOR2          (1u << 2)  /* 1 = Door 2 4-ant planar 16-bit DMA active (12-bit RMS scale) */

#define S2_OFDM_TELEM_ADDR            0x733f0100u
#define S2_OFDM_TELEM_MAGIC           0x5332544du /* "S2TM" */
#define S2_BUILD_INFO_ADDR            0x733f0180u /* 128 B NUL-terminated "S2BUILD:..." tag written by ap_ofdm */
#define S2_BUILD_INFO_LEN             128u

struct s2_ofdm_telem {
    uint32_t magic;         /* +0x00: "S2TM" */
    uint32_t seq;           /* +0x04: incremented every 32-sym (1.25 ms) control tick */
    uint32_t state;         /* +0x08: 0=IDLE, 1=ACQ, 2=TRACK */
    int32_t  gain_a2;       /* +0x0c: ANT2 live gain_db (-15..+45) */
    int32_t  gain_a3;       /* +0x10: ANT3 live gain_db (-15..+45) */
    uint32_t rms_a2;        /* +0x14: ANT2 RMS LSB */
    uint32_t rms_a3;        /* +0x18: ANT3 RMS LSB */
    uint32_t peak_a2;       /* +0x1c: ANT2 peak LSB */
    uint32_t peak_a3;       /* +0x20: ANT3 peak LSB */
    int32_t  nco_hz;        /* +0x24: live RXDFE NCO frequency (Hz) */
    int32_t  cfo_resid_hz;  /* +0x28: latest CP fine-CFO residual (Hz) */
    int32_t  slip_total;    /* +0x2c: net even-sample slips applied */
    uint32_t slip_count;    /* +0x30: total slip events */
    uint32_t slip_rev;      /* +0x34: slip direction reversals (target: 0) */
    uint32_t cp_coh_q10;    /* +0x38: CP correlation ratio in Q10 (0..1024) */
    uint32_t overruns;      /* +0x3c: RXDFE ring overruns */
    uint32_t dsp_us;        /* +0x40: last 32-sym batch DSP+DDMA time (us) */
    uint32_t agc_updates;   /* +0x44: total AGC gain latch updates */
    uint32_t lna_switches;  /* +0x48: total LNA +8<->+9 boundary switches */
    uint32_t chunks_sent;   /* +0x4c: total 32-sym FFT/demod chunks streamed */
    /* Phase D 4-antenna + CP async MRC extensions (+0x50..+0x7f, total 128 B) */
    int32_t  gain_a0;       /* +0x50: ANT0 live gain_db (-15..+45) */
    int32_t  gain_a1;       /* +0x54: ANT1 live gain_db (-15..+45) */
    uint32_t rms_a0;        /* +0x58: ANT0 RMS LSB */
    uint32_t rms_a1;        /* +0x5c: ANT1 RMS LSB */
    uint32_t peak_a0;       /* +0x60: ANT0 peak LSB */
    uint32_t peak_a1;       /* +0x64: ANT1 peak LSB */
    uint32_t ant_mask;      /* +0x68: active antenna mask (0x04/0x08/0x0c/0x0f) */
    uint32_t clip_mask;     /* +0x6c: 4-bit clipping-excluded antenna mask */
    uint32_t cp_build_us;   /* +0x70: latest CP Viterbi+MRC weight build duration (us) */
    uint32_t cp_builds;     /* +0x74: total CP MRC weight builds completed */
    uint32_t share_q8;      /* +0x78: packed 4 x uint8 MRC combining share [0..255] (ANT0..ANT3) */
    uint32_t reserved_d1;   /* +0x7c: reserved */
};

_Static_assert(sizeof(struct s2_ofdm_telem) == 128u, "s2_ofdm_telem size");

/* Phase C/D compact per-OFDM-symbol demodulated output packet (480 B/sym = 12.27 MB/s @ 25,568 sym/s;
 * 32 symbols = 15,360 B = exact 15 x 1024 B USB 3.0 burst, zero ZLP, 8.5x smaller than FFT stream!). */
#define S2_OFDM_SYM_PKT_MAGIC         0x5348u /* "SH" */
#define S2_OFDM_SYM_FLAG_GOOD         (1u << 0)
#define S2_OFDM_SYM_FLAG_2ANT_MRC     (1u << 1)
#define S2_OFDM_SYM_FLAG_LOCK_RESET   (1u << 2)
#define S2_OFDM_SYM_FLAG_SKIP         (1u << 3) /* first packet after a catch-up or skip-ahead bank jump */
#define S2_OFDM_SYM_FLAG_4ANT_MRC     (1u << 4) /* 4-antenna per-subcarrier CEVA-XC MRC active */
#define S2_OFDM_SYM_FLAG_AXES         (1u << 5) /* inner_q15 carries signed Q15 axes share [-32767..+32767] */

struct s2_ofdm_sym_pkt {
    uint16_t magic;       /* +0x00: S2_OFDM_SYM_PKT_MAGIC (0x5348) */
    uint8_t  ph;          /* +0x02: scattered pilot comb phase (0..3) */
    uint8_t  flags;       /* +0x03: S2_OFDM_SYM_FLAG_* */
    uint32_t sym_idx;     /* +0x04: monotonic symbol index */
    uint16_t inner_q15;   /* +0x08: inner-ring share [0..32768] (QPSK header vs 16-QAM picture) */
    uint16_t evm_q15;     /* +0x0a: mean constellation err * 32768 */
    float    band_pwr;    /* +0x0c: raw band power (for fade detector) */
    int16_t  dl_iq[6];    /* +0x10: 3 equalized+normalized datalink QPSK symbols (Q12: 1.0 = 4096) */
    uint32_t reserved;    /* +0x1c: inline live per-antenna telemetry (0 = absent/legacy .s2sym):
                           *        [31:28] tag = 0x8 | ant (0=R0, 1=R1, 2=A2, 3=A3)
                           *        [27]    clipped (1 = excluded by clip_mask)
                           *        [26]    active  (1 = enabled in ant_mask)
                           *        [25:20] share_q6 (MRC combining share >> 2, 0..63)
                           *        [19:12] gain_db + 64 (covers -64..+191 dB)
                           *        [11:0]  rms (clamped 0..4095) */
    uint8_t  nib[448];    /* +0x20: 896 packed 4-bit 16-QAM nibbles for carriers K=-444..+444
                           *        j=0..888: low nibble = even j, high nibble = odd j
                           *        bit0=(re>0), bit1=(im>0), bit2=(|re|>0.67), bit3=(|im|>0.67) */
};

_Static_assert(sizeof(struct s2_ofdm_sym_pkt) == 480u, "s2_ofdm_sym_pkt size");

#define S2_OFDM_PKT_TELEM_TAG_MASK    0xf0000000u
#define S2_OFDM_PKT_TELEM_TAG_BASE    0x80000000u
#define S2_OFDM_PKT_TELEM_TAG_VALID(w) (((w) & 0xc0000000u) == 0x80000000u)

static inline uint32_t s2_ofdm_pkt_pack_ant_telem(uint32_t ant, uint32_t active, uint32_t clipped,
                                                  uint32_t share_q8, int32_t gain_db, uint32_t rms)
{
    int32_t g = gain_db + 64;
    if (g < 0)   g = 0;
    if (g > 255) g = 255;
    if (rms > 4095u) rms = 4095u;
    return S2_OFDM_PKT_TELEM_TAG_BASE
         | ((ant & 3u) << 28)
         | ((clipped ? 1u : 0u) << 27)
         | ((active ? 1u : 0u) << 26)
         | (((share_q8 >> 2) & 0x3fu) << 20)
         | (((uint32_t)g & 0xffu) << 12)
         | (rms & 0xfffu);
}

static inline int s2_ofdm_pkt_unpack_ant_telem(uint32_t w, uint32_t *ant, uint32_t *active,
                                               uint32_t *clipped, uint32_t *share_q8,
                                               int32_t *gain_db, uint32_t *rms)
{
    if (!S2_OFDM_PKT_TELEM_TAG_VALID(w)) return 0;
    if (ant)      *ant      = (w >> 28) & 3u;
    if (clipped)  *clipped  = (w >> 27) & 1u;
    if (active)   *active   = (w >> 26) & 1u;
    if (share_q8) *share_q8 = (((w >> 20) & 0x3fu) << 2) | (((w >> 20) & 0x3fu) >> 4);
    if (gain_db)  *gain_db  = (int32_t)((w >> 12) & 0xffu) - 64;
    if (rms)      *rms      = w & 0xfffu;
    return 1;
}

struct s2_usb_cmd {
    uint32_t magic;
    uint32_t op;
    uint32_t a0;
    uint32_t a1;
    uint32_t a2;
    uint32_t a3;
};

struct s2_usb_rsp {
    uint32_t magic;
    uint32_t op;
    uint32_t status;
    uint32_t v0;
    uint32_t v1;
    uint32_t v2;
    uint32_t v3;
    uint32_t extra_len;
};

_Static_assert(sizeof(struct s2_usb_cmd) == 24u, "s2_usb_cmd size");
_Static_assert(sizeof(struct s2_usb_rsp) == 32u, "s2_usb_rsp size");

#endif /* S2_USB_PROTO_H */
