/* SPDX-License-Identifier: MIT */
/*
 * s2_cp_mrc.h — Shared 4-Antenna 2-State Viterbi + MRC Weight Synthesis Engine & AP<->CP Protocol.
 *
 * Runs asynchronously on Sparrow2 CP (416 MHz Cortex-M7, FPv5-SP, WB-WA L1 D-Cache on 0x73310000)
 * in parallel with AP + CEVA-XC DSP, and also compiles identically on host C/C++ (and as an
 * inline AP fallback if CP is unavailable).
 *
 * Stage D0.3/D0.4 locked memory & math contracts:
 *   - Uncached AP<->CP control block in CP DTCM: local 0x20000100 / global 0x70200100 (4 KiB)
 *   - Cacheable WB-WA SHARERAM (0x73310000..0x7331EFFF, 60 KiB <= 64 KiB, strict single-writer):
 *       GPRE[0..1] @ 0x73310000 / 0x73312800 (10 KiB each; DSP writes, AP & CP read-only)
 *       GPST[0..1] @ 0x73315000 / 0x73315800 ( 2 KiB each; DSP writes, AP reads)
 *       NIB [0..1] @ 0x73316000 / 0x73316800 ( 2 KiB each; DSP writes, AP reads)
 *       W_BUF[0..1]@ 0x73317000 / 0x7331B000 (16 KiB each; CP writes + cleans, DSP DDMA_IN reads)
 *   - Per-antenna 2-state Viterbi unwrap_pilots + mean_turn anchored to pref[a] * OFDM_PILOT_SIGNS
 *     with clipping-aware inverse-noise MRC weighting and half-band sign safety check.
 */
#ifndef S2_CP_MRC_H
#define S2_CP_MRC_H

#include <stdint.h>
#include "s2_ofdm_demod.h"

#ifdef __cplusplus
extern "C" {
#endif

#define S2_CP_MRC_MAX_ANTS      4u
#define S2_CP_MRC_CTRL_LOCAL    0x20000100u
#define S2_CP_MRC_CTRL_GLOBAL   0x70200100u
#define S2_CP_MRC_MAGIC         0x53324d34u /* "S2M4" */

/* Generation-stamped live 4-ant comb-pilot CSI snapshot in uncached CP DTCM (readable via MEM_READ) */
#define S2_CSI_SNAP_LOCAL       0x20001000u
#define S2_CSI_SNAP_GLOBAL      0x70201000u
#define S2_CSI_SNAP_MAGIC       0x53324353u /* "S2CS" */
#define S2_CSI_SNAP_VERSION     1u

/* Unified Stage D0.3 60 KiB WB-WA SHARERAM map (0x73310000..0x7331EFFF) */
#define S2_DEM_SRAM_GPRE(b)     (0x73310000u + ((b) * 0x00002800u)) /* 10 KiB/bank */
#define S2_DEM_SRAM_GPST(b)     (0x73315000u + ((b) * 0x00000800u)) /*  2 KiB/bank */
#define S2_DEM_SRAM_NIB(b)      (0x73316000u + ((b) * 0x00000800u)) /*  2 KiB/bank */
#define S2_DEM_SRAM_WBUF(slot)  (0x73317000u + ((slot) * 0x00004000u)) /* 16 KiB/slot */
#define S2_DEM_GPRE_ANT_OFF     0x00000280u /* 640 B per antenna (160 bins >= 148) */

static inline uint32_t s2_dem_gpre_sym_stride(uint32_t ants)
{
    return (ants == 4u) ? 0x00000a00u : 0x00000500u;
}

/* Request bitmask written by AP into s2_cp_mrc_ctrl.req_flags before bumping req_seq */
#define S2_CP_MRC_REQ_RESET      (1u << 0) /* reset ring/accumulators for new stream/relock */
#define S2_CP_MRC_REQ_SHIFT_REF  (1u << 1) /* rotate sq ring by req_shift_samps (+-2) */
#define S2_CP_MRC_REQ_INGEST     (1u << 2) /* read DEM_SRAM_GPRE(req_bank) into sq ring */
#define S2_CP_MRC_REQ_BUILD      (1u << 3) /* full 4-ant Viterbi + interp + W_BUF[next_slot] */
#define S2_CP_MRC_REQ_REBAKE     (1u << 4) /* slope-only rebake (reuse g_re/im, a2) */

/*
 * Lock-free uncached AP<->CP control block in CP DTCM (0x20000100 local / 0x70200100 global).
 * Fits comfortably inside the 4 KiB reserved .mrc_ctrl window (~1,088 B).
 */
struct s2_cp_mrc_ctrl {
    /* Status & sequence counters (strictly single-writer per field!) */
    volatile uint32_t magic;            /* CP writes S2_CP_MRC_MAGIC at boot */
    volatile uint32_t ready;            /* CP writes 1 when ready for AP jobs */
    volatile uint32_t active;           /* AP writes 1 while DEMOD_STREAM/BATCH is active */
    volatile uint32_t req_seq;          /* AP increments after filling req_* fields */
    volatile uint32_t gpre_done_seq;    /* CP sets = req_seq immediately after reading GPRE(b) */
    volatile uint32_t ack_seq;          /* CP sets = req_seq after completing all req_flags */
    volatile uint32_t w_gen;            /* CP increments after cleaning W_BUF[w_slot] to SHARERAM */
    volatile uint32_t w_slot;           /* 0 or 1: latest valid W_BUF slot */

    /* CP performance & health telemetry */
    volatile uint32_t ingest_cnt;
    volatile uint32_t build_cnt;
    volatile uint32_t last_ingest_cyc;
    volatile uint32_t last_build_cyc;
    volatile uint32_t max_build_cyc;
    volatile uint32_t active_build;     /* 1 while CP is inside build_weights */

    /* AP -> CP request payload (written ONLY by AP while req_seq == gpre_done_seq) */
    uint32_t req_flags;
    uint32_t req_bank;                  /* 0 or 1 */
    uint32_t req_n_syms;                /* 1..4 */
    uint32_t req_ants;                  /* 1, 2, or 4 */
    int32_t  req_sh;                    /* carrier bin shift (-6..+6) */
    uint32_t req_track;                 /* S2_DEMOD_TRACK_* */
    uint32_t req_slip_mode;             /* S2_DEMOD_SLIP enabled */
    uint32_t req_level_mode;            /* S2_DEMOD_LEVEL enabled */
    int32_t  req_shift_samps;           /* +-2 when S2_CP_MRC_REQ_SHIFT_REF */
    uint32_t req_clip_mask;             /* bit a = 1 => antenna a excluded due to clipping */
    uint32_t req_freq_khz;              /* tuned RF center frequency (kHz) for CSI snapshot */
    int32_t  req_nco_hz;                /* live NCO offset (Hz) for CSI snapshot */
    int32_t  req_gain_db[4];            /* per-antenna RF gain (dB) for CSI snapshot */
    uint32_t req_rms[4];                /* per-antenna time-domain RMS LSB for CSI snapshot */
    float    req_avg_g;                 /* target slope to bake into W0..W3 */
    int32_t  req_bake_acc;              /* AP g_dem_acc snapshot at build request */
    uint32_t req_sym_in_end;            /* d->sym_in AFTER this bank's pre_mrc_gathered */

    uint32_t req_sym_idx[4];
    uint8_t  req_use_full[4];
    uint8_t  req_pred_ph[4];
    uint8_t  req_ph[4];
    uint8_t  req_good[4];
    float    req_c[4];
    float    req_g[4];
    float    req_noise[4];

    /* Continual pilot references copied by AP on BUILD (4 x 24 x 8 B = 768 B) */
    float    req_pref_re[4][24];
    float    req_pref_im[4][24];

    /* CP -> AP published weight metadata (written by CP BEFORE bumping w_gen) */
    float    w_g_baked;
    int32_t  w_bake_acc;
    float    w_sc_ratio;
    float    w_mean_last;
    float    w_agree_coh;
    float    w_share[4];
    uint32_t w_used_mask;
    uint32_t w_pad;
};

static inline volatile struct s2_cp_mrc_ctrl *s2_cp_mrc_ctrl_ap(void)
{
    return (volatile struct s2_cp_mrc_ctrl *)(uintptr_t)S2_CP_MRC_CTRL_GLOBAL;
}

/*
 * Lock-free seqlock-stamped 4-antenna unweighted comb-pilot CSI snapshot (~1.85 KiB) in
 * uncached CP DTCM (`0x20001000` local / `0x70201000` global).
 * Updated by CP on every full weight rebuild with zero AP or DSP overhead.
 * Host tools read via `S2_USB_OP_MEM_READ(0x70201000, sizeof(struct s2_csi_snap))` and
 * verify `magic == S2_CSI_SNAP_MAGIC && gen_start == gen_end && gen_start != 0`.
 */
struct s2_csi_snap {
    volatile uint32_t magic;              /* +0x000: "S2CS" */
    volatile uint32_t version;            /* +0x004: 1 */
    volatile uint32_t gen_start;          /* +0x008: seqlock start (= w_gen before write) */
    volatile uint32_t w_gen;              /* +0x00c: weight generation counter */
    uint32_t          sym_idx;            /* +0x010: OFDM symbol index at rebuild */
    uint32_t          freq_khz;           /* +0x014: tuned RF frequency (kHz) */
    int32_t           nco_hz;             /* +0x018: live NCO offset (Hz) */
    int32_t           sh;                 /* +0x01c: carrier bin shift (-6..+6) */
    uint32_t          ants;               /* +0x020: active antenna count (1, 2, or 4) */
    uint32_t          clip_mask;          /* +0x024: 4-bit clipping-excluded antenna mask */
    int32_t           gain_db[4];         /* +0x028: per-antenna RF gain (dB) */
    float             noise[4];           /* +0x038: per-antenna DC-hole noise variance */
    uint32_t          rms[4];             /* +0x048: per-antenna time-domain RMS LSB */
    float             h_scale;            /* +0x058: Q15 scale: H_comb[a][n] = int16 / h_scale */
    float             g_baked;            /* +0x05c: baked timing slope (rad/bin) */
    uint32_t          h_comb_q15[4][112]; /* +0x060: 1792 B: unweighted comb CSI {int16 re, int16 im} */
    volatile uint32_t gen_end;            /* +0x760: seqlock end (= w_gen after write) */
};

static inline volatile struct s2_csi_snap *s2_csi_snap_ap(void)
{
    return (volatile struct s2_csi_snap *)(uintptr_t)S2_CSI_SNAP_GLOBAL;
}

/*
 * Private CP DTCM (or host / AP-fallback) working state for 4-antenna Viterbi + MRC engine.
 * Size: ~58 KiB (CP has 440 KiB DTCM!).
 */
struct s2_cp_mrc_engine {
    uint32_t ants;
    int32_t  sh;
    uint32_t track;
    uint32_t slip_mode;
    uint32_t level_mode;
    uint32_t sym_in;
    uint32_t weights_valid;
    uint32_t cur_slot;

    uint8_t  win_ph[S2_DEMOD_AVG];
    float    sq_re[S2_CP_MRC_MAX_ANTS][S2_DEMOD_AVG][28];
    float    sq_im[S2_CP_MRC_MAX_ANTS][S2_DEMOD_AVG][28];
    float    h2_re[S2_CP_MRC_MAX_ANTS][112];
    float    h2_im[S2_CP_MRC_MAX_ANTS][112];
    uint16_t h2_cnt[112];

    float    amp[S2_CP_MRC_MAX_ANTS][113];
    float    ur[S2_CP_MRC_MAX_ANTS][112];
    float    ui[S2_CP_MRC_MAX_ANTS][112];
    float    g_re[S2_CP_MRC_MAX_ANTS][896];
    float    g_im[S2_CP_MRC_MAX_ANTS][896];
    float    a2[S2_CP_MRC_MAX_ANTS][896];

    float    c_re[S2_CP_MRC_MAX_ANTS][S2_DEMOD_NB];
    float    c_im[S2_CP_MRC_MAX_ANTS][S2_DEMOD_NB];

    float    agree[S2_CP_MRC_MAX_ANTS][2];
    float    wn[S2_CP_MRC_MAX_ANTS];
    float    dl_re[S2_CP_MRC_MAX_ANTS];
    float    dl_im[S2_CP_MRC_MAX_ANTS];
    float    share[S2_CP_MRC_MAX_ANTS];
    float    agree_coh;
    float    last_w_sc;
    float    w_mean_last;
    float    last_w_ratio;
    float    g_baked;
    uint32_t used_mask;
};

static inline void s2_cp_mrc_engine_reset(struct s2_cp_mrc_engine *e,
                                          uint32_t ants, int32_t sh,
                                          uint32_t track, uint32_t slip_mode, uint32_t level_mode)
{
    e->ants          = (ants == 4u) ? 4u : ((ants == 2u) ? 2u : 1u);
    e->sh            = sh;
    e->track         = track;
    e->slip_mode     = slip_mode;
    e->level_mode    = level_mode;
    e->sym_in        = 0u;
    e->weights_valid = 0u;
    e->last_w_sc     = 0.0f;
    e->w_mean_last   = 0.0f;
    e->last_w_ratio  = 1.0f;
    e->g_baked       = 0.0f;
    e->agree_coh     = 1.0f;
    e->used_mask     = (1u << e->ants) - 1u;
    for (uint32_t a = 0u; a < S2_CP_MRC_MAX_ANTS; a++) {
        e->share[a]    = (a < e->ants) ? (1.0f / (float)e->ants) : 0.0f;
        e->agree[a][0] = 1.0f;
        e->agree[a][1] = 1.0f;
        e->wn[a]       = (a < e->ants) ? 1.0f : 0.0f;
        for (int n = 0; n < 112; n++) {
            e->h2_re[a][n] = 0.0f;
            e->h2_im[a][n] = 0.0f;
        }
    }
    for (int n = 0; n < 112; n++) e->h2_cnt[n] = 0u;
    for (uint32_t s = 0u; s < S2_DEMOD_AVG; s++) e->win_ph[s] = 0u;
}

/* Rotate stored comb-pilot squares by exp(+j * 2*omega*k) on +-2 sample CP-centering slip */
static S2_DEMOD_NOINLINE void s2_cp_mrc_engine_shift_ref(struct s2_cp_mrc_engine *e, int32_t delta_samps)
{
    if (delta_samps == 0 || e->sym_in == 0u) return;
    const float omega = (float)delta_samps * (6.283185307f / 1024.0f);
    float c2[112], s2[112];
    float sn, cs, dsn, dcs;
    s2_sincosf_fast(2.0f * omega * (-444.0f), &sn, &cs);
    s2_sincosf_fast(2.0f * omega * 8.0f, &dsn, &dcs);
    for (int n = 0; n < 112; n++) {
        c2[n] = cs;
        s2[n] = sn;
        float ncs = cs * dcs - sn * dsn;
        sn = cs * dsn + sn * dcs;
        cs = ncs;
    }
    uint32_t n_slots = (e->sym_in < S2_DEMOD_AVG) ? e->sym_in : S2_DEMOD_AVG;
    for (uint32_t s = 0u; s < n_slots; s++) {
        int ph_s = (int)e->win_ph[s];
        for (int idx = 0; idx < 28; idx++) {
            int n = ph_s + (idx << 2);
            float cr = c2[n], ci = s2[n];
            for (uint32_t a = 0u; a < e->ants; a++) {
                float r = e->sq_re[a][s][idx], im = e->sq_im[a][s][idx];
                e->sq_re[a][s][idx] = r * cr - im * ci;
                e->sq_im[a][s][idx] = r * ci + im * cr;
            }
        }
    }
    e->g_baked -= omega;
}

/*
 * Ingest 1..4 symbols of gathered pre-MRC comb bins from `gpre_base` into `e->sq_re/im[0..ants-1]`.
 * Runs in ~12 us on CP @ 416 MHz so `GPRE[b]` can be released back to DSP immediately!
 */
static S2_DEMOD_NOINLINE void s2_cp_mrc_engine_ingest_bank(struct s2_cp_mrc_engine *e,
                                                           const uint8_t *gpre_base,
                                                           uint32_t n_syms,
                                                           const uint32_t sym_idx[4],
                                                           const uint8_t  use_full[4],
                                                           const uint8_t  pred_ph[4],
                                                           const uint8_t  ph[4],
                                                           const float    c_in[4],
                                                           const float    g_in[4])
{
    const float kS  = 1.0f / 32768.0f;
    const float wph = -0.04908738521234052f;
    const uint32_t ants = e->ants;
    const uint32_t sym_stride = s2_dem_gpre_sym_stride(ants);
    const uint32_t every = s2_demod_refresh_every(e->track);
    const uint32_t win   = (e->track & S2_DEMOD_TRACK_REFRESH) ? S2_DEMOD_FAST_AVG : S2_DEMOD_AVG;

    for (uint32_t f = 0u; f < n_syms; f++) {
        uint32_t si = sym_idx[f];
        int need_ring = (si < S2_DEMOD_AVG || (si & (every - 1u)) >= (every - win)) ? 1 : 0;
        if (need_ring && (use_full[f] || ph[f] == pred_ph[f])) {
            uint32_t slot = si & (S2_DEMOD_AVG - 1u);
            e->win_ph[slot] = ph[f];
            int k0 = -444 + (int)ph[f] * 8;
            float sn, cs, dsn, dcs;
            s2_sincosf_fast(wph * (float)(k0 + 1) - c_in[f] - g_in[f] * (float)k0, &sn, &cs);
            s2_sincosf_fast(32.0f * (wph - g_in[f]), &dsn, &dcs);
            const uint8_t *sym_ptr = gpre_base + f * sym_stride;
            for (int idx = 0; idx < 28; idx++) {
                int gi = use_full[f] ? (35 + (int)ph[f] + 4 * idx) : (35 + idx);
                for (uint32_t a = 0u; a < ants; a++) {
                    const int16_t *ga = (const int16_t *)(const void *)(sym_ptr + a * S2_DEM_GPRE_ANT_OFF);
                    float r = (float)ga[2 * gi] * kS, im = (float)ga[2 * gi + 1] * kS;
                    float er = r * cs - im * sn, ei = r * sn + im * cs;
                    e->sq_re[a][slot][idx] = er * er - ei * ei;
                    e->sq_im[a][slot][idx] = 2.0f * er * ei;
                }
                float ncs = cs * dcs - sn * dsn;
                sn = cs * dsn + sn * dcs;
                cs = ncs;
            }
        }
        e->sym_in = si + 1u;
    }
}

/*
 * Stage D0.4 verified per-antenna 2-state Viterbi unwrap_pilots + mean_turn!
 * Anchored directly to pref[a][0..23] * k_s2_ofdm_pilot_signs[0..23] so every antenna's
 * 112 comb phase roots resolve to the true +H[a] polarity across notches and the DC hole.
 */
static S2_DEMOD_NOINLINE void s2_cp_mrc_unwrap_viterbi_ant(const float *amp, float *ur, float *ui,
                                                           const float *pref_r, const float *pref_i)
{
    /* 1. Power-agnostic squared-step mean turn across interior comb pilots [16..94] */
    float sr = 0.0f, si = 0.0f;
    for (int n = 16; n < 95; n++) {
        float ar = ur[n + 1] * ur[n] + ui[n + 1] * ui[n];
        float ai = ui[n + 1] * ur[n] - ur[n + 1] * ui[n];
        sr += ar * ar - ai * ai;
        si += 2.0f * ar * ai;
    }
    float m  = s2_sqrtf(sr * sr + si * si);
    float c  = (m > 0.0f) ? (sr / m) : 1.0f;
    float tr = s2_sqrtf(s2_fmaxf(0.0f, 0.5f * (1.0f + c)));
    float ti = s2_copysignf(s2_sqrtf(s2_fmaxf(0.0f, 0.5f * (1.0f - c))), si);

    /* 2. Soft sign evidence from all 24 continual pilots anchored to pref[a] * pilot_sign */
    float ev[112];
    float mean = 0.0f;
    for (int n = 0; n < 112; n++) {
        ev[n] = 0.0f;
        mean += amp[n];
    }
    mean = mean * (1.0f / 112.0f) + 1e-30f;
    const float inv = 1.0f / mean, inv2 = inv * inv;
    for (int i = 0; i < 24; i++) {
        const float sgn = (float)k_s2_ofdm_pilot_signs[i];
        const float pr  = pref_r[i] * sgn;
        const float pi  = pref_i[i] * sgn;
        const int   at  = (int)k_s2_ofdm_pilots[i] + 444;
        const int   n   = at >> 3;
        ev[n] += (ur[n] * pr + ui[n] * pi) * amp[n] * inv2;
        if (at & 7) {
            ev[n + 1] += (ur[n + 1] * pr + ui[n + 1] * pi) * amp[n + 1] * inv2;
        }
    }

    /* 3. Forward 2-state Viterbi DP (states: 0 = keep +, 1 = flip -) */
    const float k_neighbour = 2.0f;
    uint8_t from[112];
    from[0] = 0u;
    float p = ev[0], mn = -ev[0];
    for (int n = 1; n < 112; n++) {
        const float w = s2_fminf(amp[n], amp[n - 1]);
        const float d = k_neighbour * w * inv *
            ((ur[n] * ur[n - 1] + ui[n] * ui[n - 1]) * tr +
             (ui[n] * ur[n - 1] - ur[n] * ui[n - 1]) * ti);
        const float pp = p + d, pm = mn - d;
        const float mp = p - d, mm = mn + d;
        from[n] = (uint8_t)(((pm > pp) ? 1u : 0u) | (((mm > mp) ? 1u : 0u) << 1));
        p  = ((pm > pp) ? pm : pp) + ev[n];
        mn = ((mm > mp) ? mm : mp) - ev[n];
    }

    /* 4. Backtrack optimal sign sequence */
    int neg = (mn > p) ? 1 : 0;
    for (int n = 111; n >= 0; n--) {
        if (neg) {
            ur[n] = -ur[n];
            ui[n] = -ui[n];
        }
        if (n > 0) neg = (from[n] >> neg) & 1;
    }
}

/* Optional inter-antenna cooperative callback so CP can ingest a new GPRE bank with <50 us latency */
typedef void (*s2_cp_mrc_poll_fn)(void *ctx);

/*
 * Full (or slope-only rebake) 1/2/4-antenna MRC weight builder -> contiguous Q15 `W0..W(ants-1)`
 * at `w_out_base` (`ants * 4096 B`, 64B aligned, stride `0x1000` per antenna for `OP_OFDM_MRC4_COMBINE`!).
 *
 * Clipping-aware: any antenna with bit `a` set in `clip_mask` receives weight `0` (unless ALL
 * antennas are flagged, in which case all are retained so demod never goes completely blind).
 */
static S2_DEMOD_NOINLINE void s2_cp_mrc_engine_build_weights(struct s2_cp_mrc_engine *e,
                                                             int rebake_only,
                                                             float g_cur,
                                                             uint32_t clip_mask,
                                                             const float noise_in[4],
                                                             const float pref_re[4][24],
                                                             const float pref_im[4][24],
                                                             int16_t *w_out_base,
                                                             s2_cp_mrc_poll_fn poll_cb,
                                                             void *poll_ctx)
{
    const float wph = -0.04908738521234052f;
    const uint32_t ants = e->ants;
    const int sh = e->sh;
    const uint32_t all_mask = (1u << ants) - 1u;
    uint32_t active_mask = all_mask & ~clip_mask;
    if (active_mask == 0u) active_mask = all_mask; /* safety: never zero all chains */
    e->used_mask = active_mask;

    if (!e->weights_valid) {
        uint32_t *wp = (uint32_t *)(void *)w_out_base;
        for (uint32_t i = 0u; i < ants * 1024u; i++) wp[i] = 0u;
    }

    if (!rebake_only || !e->weights_valid) {
        /* 1. Re-sum comb window h2_re/im[0..ants-1][0..111] */
        for (int n = 0; n < 112; n++) {
            for (uint32_t a = 0u; a < ants; a++) {
                e->h2_re[a][n] = 0.0f;
                e->h2_im[a][n] = 0.0f;
            }
            e->h2_cnt[n] = 0u;
        }
        uint32_t n_slots = (e->sym_in < S2_DEMOD_AVG) ? e->sym_in : S2_DEMOD_AVG;
        uint32_t s0 = 0u;
        if ((e->track & S2_DEMOD_TRACK_REFRESH) && e->sym_in >= S2_DEMOD_AVG) {
            n_slots = S2_DEMOD_FAST_AVG;
            s0 = (e->sym_in & ~(s2_demod_refresh_every(e->track) - 1u)) - S2_DEMOD_FAST_AVG;
        }
        for (uint32_t i = 0u; i < n_slots; i++) {
            const uint32_t s = (s0 + i) & (S2_DEMOD_AVG - 1u);
            int ph_s = (int)e->win_ph[s];
            for (int n = ph_s; n < 112; n += 4) {
                int idx = n >> 2;
                for (uint32_t a = 0u; a < ants; a++) {
                    e->h2_re[a][n] += e->sq_re[a][s][idx];
                    e->h2_im[a][n] += e->sq_im[a][s][idx];
                }
                e->h2_cnt[n]++;
            }
        }

        /* 2. Per-antenna half-angle roots + CP-comb 4/3 amp fix + 2-state Viterbi unwrap + 8th-root interp */
        static const uint8_t k_cp_n[4] = { 0u, 101u, 106u, 111u };
        for (uint32_t a = 0u; a < ants; a++) {
            if (poll_cb) poll_cb(poll_ctx);
            s2_ofdm_channel_gain_roots_range(e->h2_re[a], e->h2_im[a], e->h2_cnt,
                                             e->amp[a], e->ur[a], e->ui[a], 0, 112, 0);
            if (e->slip_mode) {
                for (int ci = 0; ci < 4; ci++) e->amp[a][k_cp_n[ci]] *= 1.33333333f;
            }
            e->amp[a][112] = e->amp[a][111];
            if (poll_cb) poll_cb(poll_ctx);
            s2_cp_mrc_unwrap_viterbi_ant(e->amp[a], e->ur[a], e->ui[a], pref_re[a], pref_im[a]);
            if (poll_cb) poll_cb(poll_ctx);
            s2_ofdm_channel_gain_interp_range(e->amp[a], e->ur[a], e->ui[a],
                                              e->g_re[a], e->g_im[a], e->a2[a], 0, 112);
        }
        if (poll_cb) poll_cb(poll_ctx);

        /* 3. Clipping-aware inverse-noise weights + half-band sign safety verification vs strongest chain */
        float nmax = 1e-12f;
        for (uint32_t a = 0u; a < ants; a++) {
            if (!(active_mask & (1u << a))) continue;
            float na = s2_fmaxf(noise_in[a], 1e-12f);
            if (na > nmax) nmax = na;
        }
        uint32_t ref_ant = 0u;
        float best_snr = -1.0f;
        for (uint32_t a = 0u; a < ants; a++) {
            if (!(active_mask & (1u << a))) {
                e->wn[a] = 0.0f;
                e->agree[a][0] = 1.0f;
                e->agree[a][1] = 1.0f;
                continue;
            }
            float na = s2_fmaxf(noise_in[a], 1e-12f);
            e->wn[a] = s2_fminf(nmax / na, 1e4f);
            float psum = 0.0f;
            for (int i = 0; i < 24; i++) {
                int j = (int)k_s2_ofdm_pilots[i] + 444;
                psum += e->a2[a][j];
            }
            float snr = psum * e->wn[a];
            if (snr > best_snr) {
                best_snr = snr;
                ref_ant  = a;
            }
        }

        float share_num[S2_CP_MRC_MAX_ANTS] = { 0.0f, 0.0f, 0.0f, 0.0f };
        float share_den = 1e-30f;
        float min_coh = 1.0f;
        e->agree[ref_ant][0] = 1.0f;
        e->agree[ref_ant][1] = 1.0f;
        for (uint32_t a = 0u; a < ants; a++) {
            if (!(active_mask & (1u << a))) continue;
            for (int i = 0; i < 24; i++) {
                int j = (int)k_s2_ofdm_pilots[i] + 444;
                share_num[a] += e->a2[a][j] * e->wn[a];
            }
            share_den += share_num[a];
            if (a == ref_ant) continue;
            for (int half = 0; half < 2; half++) {
                float dot = 0.0f, mag = 0.0f;
                for (int i = half * 12; i < half * 12 + 12; i++) {
                    int j = (int)k_s2_ofdm_pilots[i] + 444;
                    float z0r = pref_re[ref_ant][i] * e->g_re[ref_ant][j] - pref_im[ref_ant][i] * e->g_im[ref_ant][j];
                    float z0i = pref_re[ref_ant][i] * e->g_im[ref_ant][j] + pref_im[ref_ant][i] * e->g_re[ref_ant][j];
                    float z1r = pref_re[a][i] * e->g_re[a][j] - pref_im[a][i] * e->g_im[a][j];
                    float z1i = pref_re[a][i] * e->g_im[a][j] + pref_im[a][i] * e->g_re[a][j];
                    float qv  = e->a2[ref_ant][j] * e->wn[ref_ant] * e->a2[a][j] * e->wn[a];
                    float v   = (z0r * z1r + z0i * z1i) * qv;
                    dot += v;
                    mag += s2_fabsf(v);
                }
                e->agree[a][half] = (dot < 0.0f) ? -1.0f : 1.0f;
                float c_h = s2_fabsf(dot) / (mag + 1e-30f);
                if (c_h < min_coh) min_coh = c_h;
            }
        }
        e->agree_coh = min_coh;
        for (uint32_t a = 0u; a < S2_CP_MRC_MAX_ANTS; a++) {
            e->share[a] = (a < ants && (active_mask & (1u << a))) ? (share_num[a] / share_den) : 0.0f;
        }

        /* 4. Datalink carrier equalizer at K=-12 (comb index dl_n = 54) */
        const int dl_n = 54;
        float dl_den = 1e-30f;
        float dl_k[S2_CP_MRC_MAX_ANTS];
        for (uint32_t a = 0u; a < ants; a++) {
            dl_k[a] = e->amp[a][dl_n] * e->amp[a][dl_n] * e->wn[a];
            dl_den += dl_k[a];
        }
        float inv_dl = 1.0f / dl_den;
        for (uint32_t a = 0u; a < ants; a++) {
            float sa = (dl_k[a] * inv_dl * e->agree[a][0]) / (e->amp[a][dl_n] + 1e-30f);
            e->dl_re[a] =  e->ur[a][dl_n] * sa;
            e->dl_im[a] = -e->ui[a][dl_n] * sa;
        }
    }

    /* 5. Combine per-subcarrier MRC weights + bake slope exp(+j*(wph*(k+1) - g_cur*k)) */
    float sn, cs, dsn, dcs;
    s2_sincosf_fast(wph * (-443.0f) - g_cur * (-444.0f), &sn, &cs);
    s2_sincosf_fast(wph - g_cur, &dsn, &dcs);
    float max_mag = 1e-30f, sum_mag = 0.0f;
    uint32_t cnt_mag = 0u;

    for (int j = 0; j < S2_DEMOD_NB; j++) {
        if (((j & 255) == 0) && j > 0 && poll_cb) poll_cb(poll_ctx);
        int k = j - 444;
        int half = (j < 444) ? 0 : 1;
        int is_dl = (k >= -11 && k <= -9);
        float q_sum = 1e-30f;
        float qa[S2_CP_MRC_MAX_ANTS];
        if (!is_dl) {
            for (uint32_t a = 0u; a < ants; a++) {
                qa[a] = e->a2[a][j] * e->wn[a];
                q_sum += qa[a];
            }
        }
        float inv_q = 1.0f / q_sum;
        float m_bin = 0.0f;
        int in_data = !(k >= -8 && k <= 3);
        for (uint32_t a = 0u; a < ants; a++) {
            float ra, ia;
            if (is_dl) {
                ra = e->dl_re[a];
                ia = e->dl_im[a];
            } else {
                float fa = qa[a] * inv_q * e->agree[a][half];
                ra = e->g_re[a][j] * fa;
                ia = e->g_im[a][j] * fa;
            }
            float cr = ra * cs - ia * sn;
            float ci = ra * sn + ia * cs;
            e->c_re[a][j] = cr;
            e->c_im[a][j] = ci;
            if (in_data) {
                float acr = s2_fabsf(cr), aci = s2_fabsf(ci);
                float am  = s2_fmaxf(acr, aci);
                if (am > max_mag) max_mag = am;
                float l1 = acr + aci;
                if (l1 > m_bin) m_bin = l1;
            }
        }
        if (in_data) {
            sum_mag += m_bin;
            cnt_mag++;
        }
        float ncs = cs * dcs - sn * dsn;
        sn = cs * dsn + sn * dcs;
        cs = ncs;
    }

    if (poll_cb) poll_cb(poll_ctx);

    /* 6. Quantize conjugated Q15 weights into contiguous 4 KiB-strided W0..W(ants-1) */
    float mean_mag = (cnt_mag > 0u) ? (sum_mag / (float)cnt_mag) : max_mag;
    float ref_mag  = s2_fminf(max_mag, 3.0f * mean_mag);
    if (ref_mag < 1e-30f) ref_mag = 1.0f;
    float sc = 28672.0f / ref_mag;

    for (uint32_t a = 0u; a < ants; a++) {
        if (poll_cb) poll_cb(poll_ctx);
        uint32_t *pa = (uint32_t *)(void *)(w_out_base + a * 2048u);
        for (int j = 0; j < S2_DEMOD_NB; j++) {
            int f = s2_demod_fft_bin(j, sh);
            float cr = e->c_re[a][j], ci = e->c_im[a][j];
            float ka = sc;
            if (e->slip_mode) {
                float m2 = (cr * cr + ci * ci) * sc * sc;
                if (m2 > 32000.0f * 32000.0f) ka = sc * 32000.0f / s2_sqrtf(m2);
            }
            uint32_t qr = (uint16_t)s2_clamp_i16((int32_t)(cr * ka));
            uint32_t qi = (uint16_t)s2_clamp_i16((int32_t)(-ci * ka));
            pa[f] = qr | (qi << 16);
        }
    }

    e->last_w_ratio = (e->last_w_sc > 0.0f) ? (sc / e->last_w_sc) : 1.0f;
    if (e->level_mode) {
        float wm = sc * ((cnt_mag > 0u) ? (sum_mag / (float)cnt_mag) : 1.0f);
        e->last_w_ratio = (e->w_mean_last > 0.0f) ? (wm / e->w_mean_last) : 1.0f;
        e->w_mean_last  = wm;
    }
    e->last_w_sc     = sc;
    e->g_baked       = g_cur;
    e->weights_valid = 1u;
}

/*
 * Publish unweighted per-antenna comb-pilot CSI `H[a][0..111]` into `snap` with seqlock framing.
 * Preserves exact relative amplitude and phase across all active antennas and all 112 comb bins
 * (`K = -444 + 8*n`), scaled uniformly by `h_scale = 32000.0f / max(|Hr|, |Hi|)`.
 */
static S2_DEMOD_NOINLINE void s2_cp_mrc_write_csi_snap(volatile struct s2_csi_snap *snap,
                                                       const struct s2_cp_mrc_engine *e,
                                                       uint32_t new_w_gen,
                                                       uint32_t sym_idx,
                                                       uint32_t freq_khz,
                                                       int32_t  nco_hz,
                                                       uint32_t clip_mask,
                                                       const int32_t  gain_db[4],
                                                       const float    noise[4],
                                                       const uint32_t rms[4])
{
    if (!snap) return;
    snap->magic     = S2_CSI_SNAP_MAGIC;
    snap->version   = S2_CSI_SNAP_VERSION;
    snap->gen_start = new_w_gen;
#if defined(__arm__) && !defined(__linux__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    snap->w_gen     = new_w_gen;
    snap->sym_idx   = sym_idx;
    snap->freq_khz  = freq_khz;
    snap->nco_hz    = nco_hz;
    snap->sh        = e->sh;
    snap->ants      = e->ants;
    snap->clip_mask = clip_mask;
    snap->g_baked   = e->g_baked;
    for (uint32_t a = 0u; a < S2_CP_MRC_MAX_ANTS; a++) {
        snap->gain_db[a] = gain_db[a];
        snap->noise[a]   = noise[a];
        snap->rms[a]     = rms[a];
    }

    float max_h = 1e-30f;
    for (uint32_t a = 0u; a < e->ants; a++) {
        for (int n = 0; n < 112; n++) {
            float am = e->amp[a][n];
            float ar = s2_fabsf(am * e->ur[a][n]);
            float ai = s2_fabsf(am * e->ui[a][n]);
            float m  = s2_fmaxf(ar, ai);
            if (m > max_h) max_h = m;
        }
    }
    float h_sc = 32000.0f / max_h;
    snap->h_scale = h_sc;

    for (uint32_t a = 0u; a < S2_CP_MRC_MAX_ANTS; a++) {
        if (a < e->ants) {
            for (int n = 0; n < 112; n++) {
                float agr = e->agree[a][(n < 56) ? 0 : 1];
                float k   = e->amp[a][n] * agr * h_sc;
                uint32_t qr = (uint16_t)s2_clamp_i16((int32_t)(e->ur[a][n] * k));
                uint32_t qi = (uint16_t)s2_clamp_i16((int32_t)(e->ui[a][n] * k));
                snap->h_comb_q15[a][n] = qr | (qi << 16);
            }
        } else {
            for (int n = 0; n < 112; n++) snap->h_comb_q15[a][n] = 0u;
        }
    }
#if defined(__arm__) && !defined(__linux__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    snap->gen_end = new_w_gen;
#if defined(__arm__) && !defined(__linux__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

#ifdef __cplusplus
}
#endif

#endif /* S2_CP_MRC_H */
