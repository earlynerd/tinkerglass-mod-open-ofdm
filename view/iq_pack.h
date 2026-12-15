// SPDX-License-Identifier: MIT
// Copyright (c) 2026 LAP87 and contributors (https://github.com/LAP87/OpenDJI, sdr/)
/*
 * iq_pack.h — 1 byte per sample I/Q transport for the continuous analog video stream
 *
 * The Sparrow2 RXDFE ring carries 8 bytes per 15.36 MSPS sample (122.88 MB/s per antenna);
 * the USB link to the E3T moves about 25 MB/s. FM video only needs the phase of each
 * sample, so the Cortex-M7 hook reduces every sample to one byte before sending it:
 *
 *   IQP_FMT_PHASE8  the angle atan2(Q, I) in 1/256 turn, looked up from the top 6 + 6 bits
 *                   of I and Q. The receiver's discriminator is a byte subtraction
 *                   (fm_cvbs_process_phase8).
 *   IQP_FMT_IQ44    the top 4 + 4 bits of I and Q, no table on the sender; the receiver
 *                   turns them into phase bytes with a 256-entry table.
 *
 * "Top bits" means bits [shift+5 : shift] (or [shift+3 : shift]) of the 16-bit sample,
 * with the shift picked from the signal level once per frame. Truncation (no rounding,
 * no saturation) keeps the sender's inner loop at one load, two bit-field extracts, one
 * table load and one store per sample; the tables hold the angle of the centre of each
 * truncation cell, so truncating adds no offset.
 *
 * Shared by s2_ap_hook.c (Cortex-M7, -nostdlib), the E3T tools and the host tests:
 * integer only, no libc, no 64-bit division.
 */

#ifndef ODJI_IQ_PACK_H
#define ODJI_IQ_PACK_H

#ifndef IQP_NO_STDINT   /* -nostdinc builds typedef the uintN_t names themselves */
#include <stdint.h>
#endif

#define IQP_MAGIC        0x31505149u   /* "IQP1" little-endian: start of every frame */
#define IQP_FMT_PHASE8   1u
#define IQP_FMT_IQ44     2u
#define IQP_FMT_PH8X2    3u   /* two antennas: a 4-byte prelude, then [phase a, phase b] a sample (a: the lower antenna) */
#define IQP_FMT_IQ8X4    4u   /* four antennas: [I0 Q0 I1 Q1 I2 Q2 I3 Q3] int8 a sample, as the dump engine writes them */
#define IQP_FMT_IQ44_20M 5u   /* HDZero narrowband: bw=5 (30.72 MS/s) 3:2 decimated -> 20.48 MS/s 4+4-bit I/Q */
#define IQP_FMT_IQ44_30M 6u   /* HDZero wideband: bw=5 tap=1 direct (30.72 MS/s) 4+4-bit I/Q */
#define IQP_FMT_IQ44_27M 7u   /* HDZero wideband: bw=5 native RXDFE or CP-resampled (27.00 MS/s) 4+4-bit I/Q */
#define IQP_FMT_MASK     0x0fu
#define IQP_FMT_ANT(f)   (((f) >> 4) & 3u)   /* in a frame header's fmt: which antenna, with ant mask 0x0f */
#define IQP_FMT_PAUSE    0x80u   /* in a frame header's fmt: `lost` holds a receiver pause */
#define IQP_LUT_SIZE     8192u         /* 7 + 7 bit phase table, the half with Q >= 0 */
#define IQP_FRAME_MAX    65520u        /* most samples in one frame (header + payload <= 64 KiB) */
#define IQP_SHIFT_MAX_PHASE8  9u    /* bits [15:9]: the largest shift that stays inside 16 bits */
#define IQP_SHIFT_MAX_IQ44    12u   /* bits [15:12] */

/* Every frame: this header, then `n` payload bytes (one per sample, oldest first) */
struct iqp_frame_hdr {
    uint32_t magic;     /* IQP_MAGIC */
    uint16_t seq;       /* frame counter, wraps */
    uint8_t  fmt;       /* IQP_FMT_*, with IQP_FMT_PAUSE if `lost` holds a receiver pause, and the antenna */
    uint8_t  shift;     /* bit position of the payload's least significant bit in the int16 samples */
    uint16_t n;         /* payload samples: the stream's frame size, or fewer in the frame that
                           ends at a receiver pause (the transfer keeps its size) */
    uint16_t peak;      /* max(|I|, |Q|) seen in this frame (sparse scan): the receiver's signal level */
    uint32_t lost;      /* samples missing between the previous frame and this one: skipped by
                           the reader after a ring overrun, or never received because the
                           receiver paused (the stock radio stops it for whole milliseconds).
                           The receiving end keeps its timing with fm_cvbs_skip(). */
};

/* ---- Hook commands for the packed stream (binary USB protocol of s2_ap_hook.c) ----
 *
 * CMD_IQ_STREAM_PACKED  a0 = frames (0 = 256), a1 = antenna mask (0 = 0x04),
 *                       a2 = samples per frame (0 = 32752; header + payload is rounded down
 *                            to a multiple of 1024 bytes so every frame is whole USB packets),
 *                       a3 = IQP_F_* flags
 *   -> odji_rsp { status = IQP_STATUS(...), len = bytes that follow }, then `frames` frames,
 *      then one struct iqp_stats.
 * CMD_PACK_BENCH        same arguments, a0 = samples to pack (0 = 2 M). Packs the ring as fast
 *                       as the core can, sends nothing but a struct iqp_stats: the packer's
 *                       speed without USB in the way.
 */
#define CMD_IQ_STREAM_PACKED 15u
#define CMD_PACK_BENCH       16u
#define CMD_RING_PROBE       17u   /* a0 = milliseconds to watch (at most 5000), a1 = ant mask,
                                      a2 = report pauses of the write pointer longer than this
                                      many microseconds (0 = 200), a3 = IQP_F_* (bw, ring length).
                                      Arms the ring and only watches its write pointer: answers
                                      one struct iqp_probe. */

#define IQP_F_IQ44      0x0001u   /* IQP_FMT_IQ44 instead of IQP_FMT_PHASE8 */
#define IQP_F_CONTINUE  0x0002u   /* the ring of the previous packed stream is still armed: carry on
                                     from where that stream stopped reading (gapless chunks) */
#define IQP_F_KEEP      0x0004u   /* leave the ring armed when this stream ends */
#define IQP_F_CACHED    0x0008u   /* D-cache on for the ring and the frame buffer (stock runs with it off) */
#define IQP_F_SLOWBUF   0x0010u   /* with IQP_F_CACHED: keep the frame buffer in uncached RAM (A/B test) */
#define IQP_F_HOLD      0x0020u   /* hold the stock O4 search while the ring is armed: no receiver pauses
                                     (Goggles 3 only). Any tune, bw or restore command releases it. */
#define IQP_F_FOUR      0x0080u   /* with ant mask 0x0f: all four antennas at once (the dump engine's 8-bit I/Q for a mask of
                                     three or four), IQP_FMT_IQ8X4, combined by the goggles */
#define IQP_F_BW(code)      (((uint32_t)(code) & 15u) << 8)    /* set this bw code first (0 = keep) */
#define IQP_F_STRIDE(words) (((uint32_t)(words) & 15u) << 12)  /* ring words per sample (0 = 2, as at bw=4) */
#define IQP_F_RING_MS(ms)   (((uint32_t)(ms) & 15u) << 16)     /* ring length in 1 ms subframes of 122880 bytes
                                                                  (0 = 6; at most 6) */
#define IQP_F_HDZ20         0x00100000u   /* HDZero 20.48 MS/s 3:2 decimated IQ44 at bw=5 (stride=3 words/sample) */
#define IQP_F_HDZ30         0x00200000u   /* HDZero 30.72 MS/s direct IQ44 at bw=5 tap=1 (stride=2 words/sample) */
#define IQP_F_HDZ27_CP      0x00400000u   /* HDZero 27.00 MS/s CP-offloaded polyphase IQ44 at bw=5 */
#define IQP_F_HDZ27_HW      0x00800000u   /* HDZero 27.00 MS/s native RXDFE hardware resampler IQ44 at bw=5 */
#define IQP_F_WIDE_RF       0x10000000u   /* RX-only wideband RF: analog LPF (~33 MHz) + RXDFE ChFIR bypass */
#define IQP_F_NCO_500K      0x20000000u   /* RXDFE hardware +500 kHz NCO to center X.5 MHz LO grid on integer MHz */

#define IQP_STATUS(n, fmt, resumed) ((uint32_t)(n) | ((uint32_t)(fmt) << 16) | ((uint32_t)(resumed) << 24))
#define IQP_STATUS_HW27_BIT     (1u << 25)
#define IQP_STATUS_N(st)        ((st) & 0xffffu)
#define IQP_STATUS_FMT(st)      (((st) >> 16) & 0xffu)
#define IQP_STATUS_RESUMED(st)  (((st) >> 24) & 1u)
#define IQP_STATUS_HW27(st)     (((st) >> 25) & 1u)

#define IQP_STATS_MAGIC 0x53505149u   /* "IQPS" */
struct iqp_stats {
    uint32_t magic;
    uint32_t frames;
    uint32_t samples;
    uint32_t lost;              /* samples skipped because the ring overran the reader */
    uint32_t ticks;             /* RTOS ticks from start to end */
    uint32_t pack_cycles_lo;    /* core cycles spent in the packer (0 if the cycle counter is stuck) */
    uint32_t pack_cycles_hi;
    uint32_t cycles_per_tick;   /* core cycles in one RTOS tick */
    uint32_t ccr;               /* SCB CCR: bit 16 = D-cache enabled */
    uint32_t max_backlog;       /* most unread ring bytes seen */
    uint32_t usb_cycles_lo;     /* core cycles spent inside the USB writes of the frames */
    uint32_t usb_cycles_hi;
    uint32_t paused;            /* samples not received because the receiver paused */
    uint32_t pauses;            /* how many pauses */
};

#define IQP_PROBE_MAGIC 0x52505149u   /* "IQPR" */
#define IQP_PROBE_EVENTS 48u
struct iqp_probe {
    uint32_t magic;
    uint32_t cycles;            /* core cycles watched */
    uint32_t cycles_per_tick;
    uint32_t ring_len;
    uint32_t bytes_lo;          /* ring bytes the write pointer advanced */
    uint32_t bytes_hi;
    uint32_t laps;              /* times it wrapped */
    uint32_t updates;           /* times it was seen to change */
    uint32_t max_step;          /* largest single advance, bytes */
    uint32_t n_events;          /* pauses longer than the threshold (all of them, not only the stored) */
    uint32_t sleep_cycles;      /* core cycles counted across a 50-tick task delay ... */
    uint32_t sleep_ticks;       /* ... and the ticks it took (does the counter run while the task sleeps?) */
    struct { uint32_t at_cycles, len_cycles, wr_off; } ev[IQP_PROBE_EVENTS];
};

/* Angle of the vector (x, y) in 1/65536 turn. |x|, |y| < 65536. Error below 2 units. */
static inline uint32_t iqp_angle16(int32_t y, int32_t x)
{
    const uint32_t ax = (uint32_t)(x < 0 ? -x : x), ay = (uint32_t)(y < 0 ? -y : y);
    const uint32_t mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
    uint32_t a = 0u;                                /* first octant, 0 .. 8192 */
    if (mx != 0u) {
        const int32_t q  = (int32_t)((mn << 15) / mx);          /* Q15 */
        const int32_t q2 = (q * q) >> 15;
        /* atan(q) = q (a1 + a3 q^2 + a5 q^4 + a7 q^6 + a9 q^8), |error| <= 1e-5 rad
         * (Abramowitz & Stegun 4.4.49), coefficients in Q15 */
        int32_t p = 683;
        p = -2790  + ((p * q2) >> 15);
        p = 5903   + ((p * q2) >> 15);
        p = -10823 + ((p * q2) >> 15);
        p = 32764  + ((p * q2) >> 15);
        const uint32_t rad_q15 = (uint32_t)((p * q) >> 15);     /* 0 .. 25736 */
        a = (rad_q15 * 10430u + 16384u) >> 15;                  /* * 65536 / (2 pi) / 32768 */
    }
    if (ay > ax) a = 16384u - a;
    if (x < 0)   a = 32768u - a;
    if (y < 0)   a = 65536u - a;
    return a & 0xffffu;
}

/* Phase byte of the truncation cell (i, q), i and q being signed cell indices */
static inline uint8_t iqp_cell_phase(int32_t i, int32_t q)
{
    return (uint8_t)((iqp_angle16(2 * q + 1, 2 * i + 1) + 128u) >> 8);
}

/* lut[(I7 << 6) | Q6]: I7 a 7-bit two's complement cell index, Q6 the cell index of a Q >= 0. A
 * sample with Q < 0 is looked up as its opposite, half a turn away: complementing every bit of
 * both indices gives exactly the opposite cell. */
static inline void iqp_build_phase_lut(uint8_t lut[IQP_LUT_SIZE])
{
    for (uint32_t idx = 0; idx < IQP_LUT_SIZE; idx++) {
        const int32_t i = (int32_t)((idx >> 6) ^ 64u) - 64;
        const int32_t q = (int32_t)(idx & 63u);
        lut[idx] = iqp_cell_phase(i, q);
    }
}

/* Phase byte of a ring word (I in the low half, Q in the high half) */
static inline __attribute__((always_inline)) uint32_t
iqp_phase_byte(uint32_t w, const uint32_t shift, const uint8_t *lut)
{
    const uint32_t s = (uint32_t)((int32_t)w >> 31);    /* all ones for Q < 0 */
    const uint32_t v = (w ^ s) >> shift;
    return lut[((v & 127u) << 6) | ((v >> 16) & 63u)] ^ (s & 128u);
}

/* lut[byte] for IQP_FMT_IQ44 bytes ((I4 << 4) | Q4) */
static inline void iqp_build_iq44_lut(uint8_t lut[256])
{
    for (uint32_t idx = 0; idx < 256u; idx++) {
        const int32_t i = (int32_t)((idx >> 4) ^ 8u) - 8;
        const int32_t q = (int32_t)((idx & 15u) ^ 8u) - 8;
        lut[idx] = iqp_cell_phase(i, q);
    }
}

/* Shift for the next frame from the level of the last one. PHASE8 wants the peak within
 * 40 of its 63 steps (the rest is headroom for fades and noise bursts), IQ44 within 3 bits. The current
 * shift is kept while the level stays in a 3:1 window around the target. */
static inline uint32_t iqp_pick_shift(uint32_t fmt, uint32_t peak, uint32_t cur)
{
    /* IQ44_20M (OFDM): a frame peak of ~14 steps (sigma ~3.2) is the 4-bit optimum, -17.5 dB EVM against -15 at 7
     * and -11 at 4 (host sweep, test/test_hdz_e2e.cpp, 2026-12-12). Kept within 9..23: just over an octave, no ping-pong. */
    const int ofdm = (fmt == IQP_FMT_IQ44_20M || fmt == IQP_FMT_IQ44_30M || fmt == IQP_FMT_IQ44_27M);
    const uint32_t hi  = ofdm ? 19u : (fmt == IQP_FMT_IQ44) ? 6u : 40u;
    const uint32_t lo  = ofdm ? hi / 2u : hi / 3u;
    const uint32_t max = (fmt == IQP_FMT_IQ44 || ofdm) ? IQP_SHIFT_MAX_IQ44 : IQP_SHIFT_MAX_PHASE8;
    if (cur <= max) {
        const uint32_t v = peak >> cur;
        if (v <= hi + hi / 4u && v >= lo) return cur;
    }
    uint32_t s = 0u;
    while ((peak >> s) > hi && s < max) s++;
    return s;
}

/* The packers read one 32-bit word per sample (I in the low half, Q in the high half)
 * every `stride` words, straight from the capture ring. Returns max(|I|, |Q|) over every
 * 16th sample. `shift` is a constant in each instance below, so the bit-field extracts
 * compile to single instructions. */
#define IQP_PEAK_UPDATE(pk, w)                                          \
    do {                                                                \
        int32_t i_ = (int16_t)((w) & 0xffffu), q_ = (int16_t)((w) >> 16); \
        if (i_ < 0) i_ = -i_;                                           \
        if (q_ < 0) q_ = -q_;                                           \
        if ((uint32_t)i_ > (pk)) (pk) = (uint32_t)i_;                   \
        if ((uint32_t)q_ > (pk)) (pk) = (uint32_t)q_;                   \
    } while (0)

static inline __attribute__((always_inline)) uint32_t
iqp_pack_phase8_s(const volatile uint32_t *src, uint32_t stride, uint32_t n, const uint32_t shift,
                  const uint8_t *lut, uint8_t *dst)
{
    uint32_t pk = 0u, k = 0u;
    while (k < n) {
        uint32_t e = k + 16u;
        if (e > n) e = n;
        uint32_t w = *src;
        IQP_PEAK_UPDATE(pk, w);
        for (;;) {
            src += stride;
            dst[k++] = (uint8_t)iqp_phase_byte(w, shift, lut);
            if (k >= e) break;
            w = *src;
        }
    }
    return pk;
}

static inline __attribute__((always_inline)) uint32_t
iqp_pack_iq44_s(const volatile uint32_t *src, uint32_t stride, uint32_t n, const uint32_t shift,
                uint8_t *dst)
{
    uint32_t pk = 0u, k = 0u;
    while (k < n) {
        uint32_t e = k + 16u;
        if (e > n) e = n;
        uint32_t w = *src;
        IQP_PEAK_UPDATE(pk, w);
        for (;;) {
            src += stride;
            dst[k++] = (uint8_t)((((w >> shift) & 15u) << 4) | ((w >> (16u + shift)) & 15u));
            if (k >= e) break;
            w = *src;
        }
    }
    return pk;
}

#define IQP_SHIFT_CASES(CALL)                                                           \
    switch (shift) {                                                                    \
    case 0:  return CALL(0u);  case 1:  return CALL(1u);  case 2:  return CALL(2u);     \
    case 3:  return CALL(3u);  case 4:  return CALL(4u);  case 5:  return CALL(5u);     \
    case 6:  return CALL(6u);  case 7:  return CALL(7u);  case 8:  return CALL(8u);     \
    case 9:  return CALL(9u);  case 10: return CALL(10u); case 11: return CALL(11u);    \
    default: return CALL(12u);                                                          \
    }

static inline uint32_t iqp_pack_phase8(const volatile uint32_t *src, uint32_t stride, uint32_t n,
                                       uint32_t shift, const uint8_t *lut, uint8_t *dst)
{
    if (shift > IQP_SHIFT_MAX_PHASE8) shift = IQP_SHIFT_MAX_PHASE8;
#define IQP_CALL_(s) iqp_pack_phase8_s(src, stride, n, s, lut, dst)
    IQP_SHIFT_CASES(IQP_CALL_)
#undef IQP_CALL_
}

static inline uint32_t iqp_pack_iq44(const volatile uint32_t *src, uint32_t stride, uint32_t n,
                                     uint32_t shift, uint8_t *dst)
{
#define IQP_CALL_(s) iqp_pack_iq44_s(src, stride, n, s, dst)
    IQP_SHIFT_CASES(IQP_CALL_)
#undef IQP_CALL_
}

/* ---- Two antennas, raw ----
 * With two antennas of the same path mode in the dump's mask a ring sample is [a b], the lower antenna and the higher, in
 * the 8 bytes one antenna has with a zero, at bw=4 and bw=5. Antennas of different path modes (set by the radio's start-up
 * calibration) come staggered at twice the bytes ([A0 B0][A0 B1][A1 B1]..., measured 2026-12-09), so the hook pairs only
 * antennas of one mode. The hook sends each antenna's phase byte (IQP_FMT_PH8X2) and the goggles combine them (pair.c):
 * weighed by each antenna's phase noise this does as well as maximal ratio combining on full I/Q (simulated, 2026-12-09)
 * at half the bytes, which the radio's core needs (8-bit I/Q took 32 core cycles a sample with the USB copy on top). */
#define IQP_F_COMBINE    0x0040u   /* with ant mask 0x0f: the best antenna and the best other one of its path mode, both
                                      phases (IQP_FMT_PH8X2), combined by the goggles */

#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
static inline __attribute__((always_inline)) uint32_t iqp_shadd16(uint32_t x, uint32_t y)
{ uint32_t r; __asm__("shadd16 %0, %1, %2" : "=r"(r) : "r"(x), "r"(y)); return r; }
#else
#define IQP_LO(x) ((int32_t)(int16_t)((x) & 0xffffu))
#define IQP_HI(x) ((int32_t)(int16_t)((x) >> 16))
static inline uint32_t iqp_shadd16(uint32_t x, uint32_t y)
{ return ((uint32_t)((IQP_LO(x) + IQP_LO(y)) >> 1) & 0xffffu) | ((uint32_t)((IQP_HI(x) + IQP_HI(y)) >> 1) << 16); }
#endif

/* ---- IQP_FMT_PH8X2: two antennas, each one's phase byte ----
 * The payload starts with a prelude: [antenna b, b's shift, IQP_PH8X2_PAIR if b is there (else every b byte is 0), 0], then
 * a sample is [phase of a, phase of b], a the antenna in the header's fmt (the lower one; the ring's first word) with the
 * header's shift. Each antenna has its own shift: their levels differ. */
#define IQP_PH8X2_PRELUDE    4u
#define IQP_PH8X2_PAIR       1u

/* The packer's loops for IQP_FMT_PH8X2 frames, until d reaches end: one sample a turn, [phase a, phase b] as a halfword,
 * a's and b's chains side by side. ST 2: a ring sample [a b] (bw=4); ST 4: two of them, averaged (bw=5). In assembly for
 * the hook: compiled from C the loop took 27 instructions a sample with register moves; test/ph8x2_asm.c checks it. */
#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
#define IQP_PH8X2_TAIL                                                                              \
    "eor     %[t2], %[t0], %[t0], asr #31\n\t"  /* the sign of Q folded away */                    \
    "eor     %[t3], %[t1], %[t1], asr #31\n\t"                                                     \
    "lsr     %[t2], %[t2], %[sa]\n\t"                                                              \
    "lsr     %[t3], %[t3], %[sb]\n\t"                                                              \
    "ubfx    %[t4], %[t2], #16, #6\n\t"         /* the table's index: I's 7 bits, Q's 6 */          \
    "ubfx    %[t5], %[t3], #16, #6\n\t"                                                            \
    "bfi     %[t4], %[t2], #6, #7\n\t"                                                             \
    "bfi     %[t5], %[t3], #6, #7\n\t"                                                             \
    "ldrb    %[t4], [%[lut], %[t4]]\n\t"                                                           \
    "ldrb    %[t5], [%[lut], %[t5]]\n\t"                                                           \
    "lsr     %[t0], %[t0], #31\n\t"                                                                \
    "lsr     %[t1], %[t1], #31\n\t"                                                                \
    "eor     %[t4], %[t4], %[t0], lsl #7\n\t"   /* and back: the half turn */                       \
    "eor     %[t5], %[t5], %[t1], lsl #7\n\t"                                                      \
    "orr     %[t4], %[t4], %[t5], lsl #8\n\t"                                                      \
    "strh    %[t4], [%[d]], #2\n\t"                                                                \
    "cmp     %[d], %[e]\n\t"                                                                       \
    "bne     1b\n\t"
#define IQP_PH8X2_ARGS                                                                              \
    : [s] "+&r"(src), [d] "+&r"(d), [t0] "=&r"(t0), [t1] "=&r"(t1), [t2] "=&r"(t2), [t3] "=&r"(t3),   \
      [t4] "=&r"(t4), [t5] "=&r"(t5)                                                                \
    : [e] "r"(end), [lut] "r"(lut), [sa] "r"(sa), [sb] "r"(sb)                                      \
    : "cc", "memory"
static inline void iqp_ph8x2_loop4(const uint32_t *src, uint16_t *d, uint16_t *end, uint32_t sa, uint32_t sb, const uint8_t *lut)
{
    uint32_t t0, t1, t2, t3, t4, t5;
    if (d == end) return;
    __asm__ volatile("1:\n\t"
                     "pld     [%[s], #256]\n\t"
                     "ldrd    %[t0], %[t1], [%[s]]\n\t"
                     "ldrd    %[t2], %[t3], [%[s], #8]\n\t"
                     "adds    %[s], %[s], #16\n\t"
                     "shadd16 %[t0], %[t0], %[t2]\n\t"
                     "shadd16 %[t1], %[t1], %[t3]\n\t"
                     IQP_PH8X2_TAIL IQP_PH8X2_ARGS);
}
static inline void iqp_ph8x2_loop2(const uint32_t *src, uint16_t *d, uint16_t *end, uint32_t sa, uint32_t sb, const uint8_t *lut)
{
    uint32_t t0, t1, t2, t3, t4, t5;
    if (d == end) return;
    __asm__ volatile("1:\n\t"
                     "pld     [%[s], #256]\n\t"
                     "ldrd    %[t0], %[t1], [%[s]], #8\n\t"
                     IQP_PH8X2_TAIL IQP_PH8X2_ARGS);
}
#else
static inline void iqp_ph8x2_loop4(const uint32_t *src, uint16_t *d, uint16_t *end, uint32_t sa, uint32_t sb, const uint8_t *lut)
{
    for (; d != end; src += 4)
        *d++ = (uint16_t)(iqp_phase_byte(iqp_shadd16(src[0], src[2]), sa, lut) | iqp_phase_byte(iqp_shadd16(src[1], src[3]), sb, lut) << 8);
}
static inline void iqp_ph8x2_loop2(const uint32_t *src, uint16_t *d, uint16_t *end, uint32_t sa, uint32_t sb, const uint8_t *lut)
{
    for (; d != end; src += 2) *d++ = (uint16_t)(iqp_phase_byte(src[0], sa, lut) | iqp_phase_byte(src[1], sb, lut) << 8);
}
#endif

static inline __attribute__((always_inline)) uint32_t iqp_sat4(int32_t v)
{
#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
    int32_t r;
    __asm__("ssat %0, #4, %1" : "=r"(r) : "r"(v));
    return (uint32_t)r & 15u;
#else
    if (v < -8) v = -8; else if (v > 7) v = 7;
    return (uint32_t)v & 15u;
#endif
}

/* Saturating 4+4-bit I/Q pack for OFDM signals (clips rare high-PAPR peaks instead of wrapping). */
static inline __attribute__((always_inline)) uint32_t iqp_b44_sat(uint32_t w, uint32_t sh)
{
    int32_t iv = (int32_t)(int16_t)(w & 0xffffu) >> sh;
    int32_t qv = (int32_t)(int16_t)(w >> 16) >> sh;
    return (iqp_sat4(iv) << 4) | iqp_sat4(qv);
}

#endif /* ODJI_IQ_PACK_H */
