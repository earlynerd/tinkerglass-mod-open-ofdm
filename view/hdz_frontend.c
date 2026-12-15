/* SPDX-License-Identifier: GPL-2.0-or-later */
/* HDZero OFDM FrontEnd (ported from fpvDROID/kepyur native/dsp/hdz/frontend.cpp, mode.h, symbol_kind.h). */
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif
#include "hdz_frontend.h"
#include "hdz_channel.h"
#include "hdz_fft.h"
#include "hdz_tables.h"
#include <math.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#if defined(__aarch64__)
#include <arm_neon.h>
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define RING_SZ      (1u << 19)
#define RING_MASK    (RING_SZ - 1u)
#define ACQ_SYMS     200
/* cp_start's line: the prefix is the CP places that agree to half the samples' power; and the line of a try for a
 * lock that looks first (fe_acq_prefix), a fiftieth under it */
#define PREFIX_LINE  0.5
#define LOOK_LINE    0.49
#define SEARCH_SYMS  64
#define HOLD_SYMS    512
#define BACK_SAMPLES 8
#define NO_FRAME_SYM 12800u
#define FLY_MAX      30
#define UNREAD_LIM   8
#define UNREAD_EVERY 64
#define MOVES_UNREAD 3u
#define GAIN_EVERY   16
#define BAD_SYM      0.016f
#define KP_LOOP      0.1
#define KI_LOOP      0.0025
#define KF_LOOP      0.02

#define BIN(k)     ((k) + 513)
#define CARRIER(j) ((j) - 513)
#define B0         BIN(-444)
#define MID_BIN    BIN(0)
#define END_BIN    (B0 + HDZ_EQ_NB)

/* ---- Carrier layout ---- */
typedef struct {
    int      pil[24];
    int      pil_fft[24];
    int      comb[112];
    uint8_t  data[HDZ_N], scale[HDZ_N], all_data[HDZ_N], band[HDZ_N];
    float    scale_f[HDZ_N], all_data_f[HDZ_N];
    float    pil_f[24], pil_off[24], pil_k[24], pil_sk, pil_inv_denom;
    int      occupied[HDZ_N], n_occupied;
    int      hole[16], n_hole;
    int      n_scale, n_all_data;
    uint8_t  gx[4][HDZ_N], gx_cell[4][HDZ_N];
    uint16_t cell[4][HDZ_N];
    int      n_cell[4];
} layout_t;

static layout_t g_lay;
static int      g_lay_ready = 0;

static void layout_init(void) {
    if (g_lay_ready) return;
    memset(&g_lay, 0, sizeof g_lay);
    for (int i = 0; i < 24; i++) g_lay.pil[i] = BIN(HDZ_PILOTS[i]);
    float pil_sk = 0.0f, pil_skk = 0.0f;
    for (int i = 0; i < 24; i++) {
        const float pk = (float)HDZ_PILOTS[i];
        g_lay.pil_f[i] = (float)g_lay.pil[i];
        g_lay.pil_k[i] = pk;
        g_lay.pil_fft[i] = (g_lay.pil[i] + HDZ_N / 2) & (HDZ_N - 1);
        g_lay.pil_off[i] = (float)(g_lay.pil[i] - HDZ_N / 2);
        pil_sk += pk;
        pil_skk += pk * pk;
    }
    g_lay.pil_sk = pil_sk;
    g_lay.pil_inv_denom = 1.0f / (24.0f * pil_skk - pil_sk * pil_sk);
    int n_comb = 0;
    for (int j = 0; j < HDZ_N; j++) {
        int k = CARRIER(j);
        int is_pil = 0;
        for (int i = 0; i < 24; i++) if (HDZ_PILOTS[i] == k) { is_pil = 1; break; }
        g_lay.band[j] = (abs(k) <= 444) ? 1 : 0;
        if (g_lay.band[j] && (((k % 8) + 8) % 8) == 4) g_lay.comb[n_comb++] = j;
        g_lay.data[j]  = (g_lay.band[j] && abs(k) >= 12 && !is_pil) ? 1 : 0;
        g_lay.scale[j] = (g_lay.data[j] && (((k % 8) + 8) % 8) != 4) ? 1 : 0;
        g_lay.all_data[j] = HDZ_DATA_CELL[0][j] & HDZ_DATA_CELL[1][j] & HDZ_DATA_CELL[2][j] & HDZ_DATA_CELL[3][j];
        if (g_lay.band[j] && !(k >= -8 && k <= 3)) g_lay.occupied[g_lay.n_occupied++] = k;
        g_lay.n_scale += g_lay.scale[j];
        g_lay.n_all_data += g_lay.all_data[j];
        g_lay.scale_f[j] = (float)g_lay.scale[j];
        g_lay.all_data_f[j] = (float)g_lay.all_data[j];
        if (k >= -8 && k <= 3 && k != 0) g_lay.hole[g_lay.n_hole++] = k;
    }
    for (int ph = 0; ph < 4; ph++) {
        for (int j = HDZ_N - 1; j >= 0; j--) {
            int fi = HDZ_XOR_PATTERN[ph][j] >> 2;
            int fq = HDZ_XOR_PATTERN[ph][j] & 3;
            g_lay.gx[ph][j] = (uint8_t)((fi >= 2) | ((fq >= 2) << 1)
                                        | ((fi == 0 || fi == 3) << 2)
                                        | ((fq == 0 || fq == 3) << 3));
            if (HDZ_DATA_CELL[ph][j] && g_lay.band[j])
                g_lay.cell[ph][g_lay.n_cell[ph]++] = (uint16_t)j;
        }
        for (int i = 0; i < g_lay.n_cell[ph]; i++)
            g_lay.gx_cell[ph][i] = g_lay.gx[ph][g_lay.cell[ph][i]];
    }
    g_lay_ready = 1;
}

/* ---- Fast math helpers ---- */
static inline double wrap_d(double a) {
    return a - 2.0 * M_PI * floor((a + M_PI) / (2.0 * M_PI));
}

static inline float atan2_fast(float y, float x) {
    float ax = fabsf(x), ay = fabsf(y);
    float mn = ax < ay ? ax : ay, mx = ax > ay ? ax : ay;
    float t = mn / (mx + 1e-30f), u = t * t;
    float r = t * (0.999999328f + u * (-0.333263745f + u * (0.198798722f
                + u * (-0.134804056f + u * (0.0837415565f + u * (-0.0368986292f + u * 0.00782548295f))))));
    if (ay > ax) r = (float)(M_PI * 0.5) - r;
    if (x < 0.0f) r = (float)M_PI - r;
    return copysignf(r, y);
}

static inline float wrap_fast(float a) {
    return a - (float)(2.0 * M_PI) * (float)((int)(a * (float)(1.0 / (2.0 * M_PI)) + (a < 0.0f ? -0.5f : 0.5f)));
}

static inline void sincos_fast(float a, float *sn, float *cs) {
    float h = a * 0.5f, u = h * h;
    float sh = h * (0.999999996f + u * (-0.16666658f + u * (0.00833305062f
                + u * (-0.000198090464f + u * 2.60516628e-06f))));
    float ch = 0.999999953f + u * (-0.499999051f + u * (0.0416635789f
                + u * (-0.00138536669f + u * 2.31531742e-05f)));
    *sn = 2.0f * sh * ch;
    *cs = 1.0f - 2.0f * sh * sh;
}

#if !defined(__aarch64__)
static void turn_c(const float *restrict x, const float *restrict cr, const float *restrict ci,
                   float *restrict yr, float *restrict yi, int n, int conj) {
    if (!conj) {
        for (int i = 0; i < n; i++) {
            yr[i] = x[2 * i] * cr[i] - x[2 * i + 1] * ci[i];
            yi[i] = x[2 * i] * ci[i] + x[2 * i + 1] * cr[i];
        }
    } else {
        for (int i = 0; i < n; i++) {
            float xr = x[2 * i], xi = -x[2 * i + 1];
            yr[i] = xr * cr[i] - xi * ci[i];
            yi[i] = xr * ci[i] + xi * cr[i];
        }
    }
}

static void turn_to(const float *restrict xr, const float *restrict xi,
                    const float *restrict cr, const float *restrict ci,
                    float *restrict y, int n) {
    for (int i = 0; i < n; i++) {
        y[2 * i]     = xr[i] * cr[i] - xi[i] * ci[i];
        y[2 * i + 1] = xr[i] * ci[i] + xi[i] * cr[i];
    }
}
#endif

static float corr_add(const float *restrict x, const float *restrict y,
                      float *restrict fr, float *restrict fi, int n) {
    float pw = 0.0f;
    for (int i = 0; i < n; i++) {
        float xr = x[2 * i], xi = x[2 * i + 1], yr = y[2 * i], yi = y[2 * i + 1];
        fr[i] += xr * yr + xi * yi;
        fi[i] += xi * yr - xr * yi;
        pw += xr * xr + xi * xi;
    }
    return pw;
}

#if defined(__aarch64__)
#define HDZ_FP16 __attribute__((target("fullfp16")))
/* exp(i(a + b k)) for k = 0..7 in two vectors and the turn to k + 8: the rotations below make their oscillator as
 * they go, where a separate pass of hdz_ramp wrote and read back 8 KB a symbol (on the goggles it cost the tracker
 * as much as the rotations themselves). Chains of 128 steps: a float error of about 1e-5, far below the signal's. */
typedef struct { float32x4_t r[2], i[2]; float wr, wi; } osc8_t;

static osc8_t osc8_scaled(double a, double b, double scale) {
    osc8_t o;
    float r[8], q[8];
    double cr = cos(a) * scale, ci = sin(a) * scale;
    const double wr = cos(b), wi = sin(b);
    for (int k = 0; k < 8; k++) {
        r[k] = (float)cr; q[k] = (float)ci;
        const double t = cr * wr - ci * wi;
        ci = cr * wi + ci * wr; cr = t;
    }
    const double w2r = wr * wr - wi * wi, w2i = 2.0 * wr * wi;
    const double w4r = w2r * w2r - w2i * w2i, w4i = 2.0 * w2r * w2i;
    o.wr = (float)(w4r * w4r - w4i * w4i); o.wi = (float)(2.0 * w4r * w4i);
    o.r[0] = vld1q_f32(r); o.r[1] = vld1q_f32(r + 4);
    o.i[0] = vld1q_f32(q); o.i[1] = vld1q_f32(q + 4);
    return o;
}

static osc8_t osc8(double a, double b) { return osc8_scaled(a, b, 1.0); }

static inline void osc8_step(osc8_t *o) {
    for (int h = 0; h < 2; h++) {
        const float32x4_t r = o->r[h], q = o->i[h];
        o->r[h] = vfmsq_n_f32(vmulq_n_f32(r, o->wr), q, o->wi);
        o->i[h] = vfmaq_n_f32(vmulq_n_f32(r, o->wi), q, o->wr);
    }
}

/* y = x (interleaved, conjugated when conj) * exp(i(a + b k)), into split arrays */
static void turn_c_ramp(const float *restrict x, float *restrict yr, float *restrict yi, int n, int conj, double a, double b) {
    osc8_t o = osc8(a, b);
    const float32x4_t sg = vdupq_n_f32(conj ? -1.0f : 1.0f);
    int k = 0;
    for (; k + 8 <= n; k += 8, osc8_step(&o)) {
        for (int h = 0; h < 2; h++) {
            const float32x4x2_t v = vld2q_f32(x + 2 * (k + 4 * h));
            const float32x4_t p = v.val[0], q = vmulq_f32(v.val[1], sg);
            vst1q_f32(yr + k + 4 * h, vfmsq_f32(vmulq_f32(p, o.r[h]), q, o.i[h]));
            vst1q_f32(yi + k + 4 * h, vfmaq_f32(vmulq_f32(p, o.i[h]), q, o.r[h]));
        }
    }
    float cr[8], ci[8];
    vst1q_f32(cr, o.r[0]); vst1q_f32(cr + 4, o.r[1]); vst1q_f32(ci, o.i[0]); vst1q_f32(ci + 4, o.i[1]);
    for (int t = 0; k < n; k++, t++) {
        const float p = x[2 * k], q = conj ? -x[2 * k + 1] : x[2 * k + 1];
        yr[k] = p * cr[t] - q * ci[t];
        yi[k] = p * ci[t] + q * cr[t];
    }
}

/* y = x (interleaved, conjugated when conj) * exp(i(a + b k)) * HDZ_FFT_H_SCALE, into split FP16 arrays */
HDZ_FP16 static void turn_c_ramp_f16(const float *restrict x, float16_t *restrict yr, float16_t *restrict yi,
                                     int n, int conj, double a, double b) {
    float sa, ca, sb, cb;
    sincos_fast(wrap_fast((float)a), &sa, &ca);
    sincos_fast(wrap_fast((float)b), &sb, &cb);
    double cr = (double)ca, ci = (double)sa;
    const double wr = (double)cb, wi = (double)sb;
    float u_r[8], u_i[8];
    double pr = 1.0, pi = 0.0;
    for (int q = 0; q < 8; q++) {
        u_r[q] = (float)pr; u_i[q] = (float)pi;
        const double nr = pr * wr - pi * wi;
        pi = pr * wi + pi * wr; pr = nr;
    }
    const double w8r = pr, w8i = pi;
    const double w16r = w8r * w8r - w8i * w8i, w16i = 2.0 * w8r * w8i;
    const double w32r = w16r * w16r - w16i * w16i, w32i = 2.0 * w16r * w16i;
    const double w64r = w32r * w32r - w32i * w32i, w64i = 2.0 * w32r * w32i;
    const double w128r = w64r * w64r - w64i * w64i, w128i = 2.0 * w64r * w64i;
    const float32x4_t ur0 = vld1q_f32(u_r), ur1 = vld1q_f32(u_r + 4);
    const float32x4_t ui0 = vld1q_f32(u_i), ui1 = vld1q_f32(u_i + 4);
    const float16x8_t w8r_h = vdupq_n_f16((float16_t)w8r), w8i_h = vdupq_n_f16((float16_t)w8i);
    int k = 0;
    while (k < n) {
        const float c_r = (float)cr, c_i = (float)ci;
        const float32x4_t r0 = vfmsq_n_f32(vmulq_n_f32(ur0, c_r), ui0, c_i);
        const float32x4_t r1 = vfmsq_n_f32(vmulq_n_f32(ur1, c_r), ui1, c_i);
        const float32x4_t q0 = vfmaq_n_f32(vmulq_n_f32(ur0, c_i), ui0, c_r);
        const float32x4_t q1 = vfmaq_n_f32(vmulq_n_f32(ur1, c_i), ui1, c_r);
        float16x8_t or_h = vcombine_f16(vcvt_f16_f32(r0), vcvt_f16_f32(r1));
        float16x8_t oi_h = vcombine_f16(vcvt_f16_f32(q0), vcvt_f16_f32(q1));
        int blk_end = k + 128;
        if (blk_end > n) blk_end = n;
        if (!conj) {
            for (; k + 8 <= blk_end; k += 8) {
                const float32x4x2_t v0 = vld2q_f32(x + 2 * k), v1 = vld2q_f32(x + 2 * k + 8);
                const float16x8_t p_h = vcombine_f16(vcvt_f16_f32(vmulq_n_f32(v0.val[0], HDZ_FFT_H_SCALE)),
                                                     vcvt_f16_f32(vmulq_n_f32(v1.val[0], HDZ_FFT_H_SCALE)));
                const float16x8_t q_h = vcombine_f16(vcvt_f16_f32(vmulq_n_f32(v0.val[1], HDZ_FFT_H_SCALE)),
                                                     vcvt_f16_f32(vmulq_n_f32(v1.val[1], HDZ_FFT_H_SCALE)));
                vst1q_f16(yr + k, vfmsq_f16(vmulq_f16(p_h, or_h), q_h, oi_h));
                vst1q_f16(yi + k, vfmaq_f16(vmulq_f16(p_h, oi_h), q_h, or_h));
                const float16x8_t nr = vfmsq_f16(vmulq_f16(or_h, w8r_h), oi_h, w8i_h);
                oi_h = vfmaq_f16(vmulq_f16(or_h, w8i_h), oi_h, w8r_h);
                or_h = nr;
            }
        } else {
            for (; k + 8 <= blk_end; k += 8) {
                const float32x4x2_t v0 = vld2q_f32(x + 2 * k), v1 = vld2q_f32(x + 2 * k + 8);
                const float16x8_t p_h = vcombine_f16(vcvt_f16_f32(vmulq_n_f32(v0.val[0], HDZ_FFT_H_SCALE)),
                                                     vcvt_f16_f32(vmulq_n_f32(v1.val[0], HDZ_FFT_H_SCALE)));
                const float16x8_t q_h = vcombine_f16(vcvt_f16_f32(vmulq_n_f32(v0.val[1], HDZ_FFT_H_SCALE)),
                                                     vcvt_f16_f32(vmulq_n_f32(v1.val[1], HDZ_FFT_H_SCALE)));
                vst1q_f16(yr + k, vfmaq_f16(vmulq_f16(p_h, or_h), q_h, oi_h));
                vst1q_f16(yi + k, vfmsq_f16(vmulq_f16(p_h, oi_h), q_h, or_h));
                const float16x8_t nr = vfmsq_f16(vmulq_f16(or_h, w8r_h), oi_h, w8i_h);
                oi_h = vfmaq_f16(vmulq_f16(or_h, w8i_h), oi_h, w8r_h);
                or_h = nr;
            }
        }
        if (k < blk_end) {
            float16_t cr_h[8], ci_h[8];
            vst1q_f16(cr_h, or_h); vst1q_f16(ci_h, oi_h);
            for (int q = 0; k < blk_end; k++, q++) {
                const float xp = x[2 * k] * HDZ_FFT_H_SCALE;
                const float xq = (conj ? -x[2 * k + 1] : x[2 * k + 1]) * HDZ_FFT_H_SCALE;
                const float rc = (float)cr_h[q], ic = (float)ci_h[q];
                yr[k] = (float16_t)(xp * rc - xq * ic);
                yi[k] = (float16_t)(xp * ic + xq * rc);
            }
            break;
        }
        const double ncr = cr * w128r - ci * w128i;
        ci = cr * w128i + ci * w128r; cr = ncr;
    }
}

/* y (split FP16) = x (split FP16) * exp(i(a + b k)); returns scaled band power (0.0625^2 * sum |y|^2). */
HDZ_FP16 static float turn_to_ramp_f16(const float16_t *restrict xr, const float16_t *restrict xi,
                                       float16_t *restrict yr, float16_t *restrict yi, int n, double a, double b) {
    float sa, ca, sb, cb;
    sincos_fast(wrap_fast((float)a), &sa, &ca);
    sincos_fast(wrap_fast((float)b), &sb, &cb);
    double cr = (double)ca, ci = (double)sa;
    const double wr = (double)cb, wi = (double)sb;
    float u_r[8], u_i[8];
    double pr = 1.0, pi = 0.0;
    for (int q = 0; q < 8; q++) {
        u_r[q] = (float)pr; u_i[q] = (float)pi;
        const double nr = pr * wr - pi * wi;
        pi = pr * wi + pi * wr; pr = nr;
    }
    const double w8r = pr, w8i = pi;
    const double w16r = w8r * w8r - w8i * w8i, w16i = 2.0 * w8r * w8i;
    const double w32r = w16r * w16r - w16i * w16i, w32i = 2.0 * w16r * w16i;
    const double w64r = w32r * w32r - w32i * w32i, w64i = 2.0 * w32r * w32i;
    const double w128r = w64r * w64r - w64i * w64i, w128i = 2.0 * w64r * w64i;
    const float32x4_t ur0 = vld1q_f32(u_r), ur1 = vld1q_f32(u_r + 4);
    const float32x4_t ui0 = vld1q_f32(u_i), ui1 = vld1q_f32(u_i + 4);
    const float16x8_t w8r_h = vdupq_n_f16((float16_t)w8r), w8i_h = vdupq_n_f16((float16_t)w8i);
    const float16x8_t s0625 = vdupq_n_f16((float16_t)0.0625f);
    float32x4_t acc = vdupq_n_f32(0.0f);
    float tail_bp = 0.0f;
    int k = 0;
    while (k < n) {
        const float c_r = (float)cr, c_i = (float)ci;
        const float32x4_t r0 = vfmsq_n_f32(vmulq_n_f32(ur0, c_r), ui0, c_i);
        const float32x4_t r1 = vfmsq_n_f32(vmulq_n_f32(ur1, c_r), ui1, c_i);
        const float32x4_t q0 = vfmaq_n_f32(vmulq_n_f32(ur0, c_i), ui0, c_r);
        const float32x4_t q1 = vfmaq_n_f32(vmulq_n_f32(ur1, c_i), ui1, c_r);
        float16x8_t or_h = vcombine_f16(vcvt_f16_f32(r0), vcvt_f16_f32(r1));
        float16x8_t oi_h = vcombine_f16(vcvt_f16_f32(q0), vcvt_f16_f32(q1));
        int blk_end = k + 128;
        if (blk_end > n) blk_end = n;
        for (; k + 8 <= blk_end; k += 8) {
            const float16x8_t hr = vld1q_f16(xr + k), hi = vld1q_f16(xi + k);
            const float16x8_t yr_v = vfmsq_f16(vmulq_f16(hr, or_h), hi, oi_h);
            const float16x8_t yi_v = vfmaq_f16(vmulq_f16(hr, oi_h), hi, or_h);
            vst1q_f16(yr + k, yr_v);
            vst1q_f16(yi + k, yi_v);
            const float16x8_t yr_s = vmulq_f16(yr_v, s0625), yi_s = vmulq_f16(yi_v, s0625);
            const float16x8_t p = vfmaq_f16(vmulq_f16(yr_s, yr_s), yi_s, yi_s);
            acc = vaddq_f32(acc, vaddq_f32(vcvt_f32_f16(vget_low_f16(p)), vcvt_f32_f16(vget_high_f16(p))));
            const float16x8_t nr = vfmsq_f16(vmulq_f16(or_h, w8r_h), oi_h, w8i_h);
            oi_h = vfmaq_f16(vmulq_f16(or_h, w8i_h), oi_h, w8r_h);
            or_h = nr;
        }
        if (k < blk_end) {
            float16_t cr_h[8], ci_h[8];
            vst1q_f16(cr_h, or_h); vst1q_f16(ci_h, oi_h);
            for (int q = 0; k < blk_end; k++, q++) {
                const float pr_f = (float)xr[k], pi_f = (float)xi[k];
                const float rc = (float)cr_h[q], ic = (float)ci_h[q];
                const float16_t yo_r = (float16_t)(pr_f * rc - pi_f * ic);
                const float16_t yo_i = (float16_t)(pr_f * ic + pi_f * rc);
                yr[k] = yo_r;
                yi[k] = yo_i;
                const float rs = (float)yo_r * 0.0625f, is = (float)yo_i * 0.0625f;
                tail_bp += rs * rs + is * is;
            }
            break;
        }
        const double ncr = cr * w128r - ci * w128i;
        ci = cr * w128i + ci * w128r; cr = ncr;
    }
    return vaddvq_f32(acc) + tail_bp;
}

static inline float32x4_t atan2_fast_v4(float32x4_t y, float32x4_t x) {
    const float32x4_t ax = vabsq_f32(x), ay = vabsq_f32(y);
    const float32x4_t mn = vminq_f32(ax, ay), mx = vmaxq_f32(ax, ay);
    const float32x4_t t = vdivq_f32(mn, vaddq_f32(mx, vdupq_n_f32(1e-30f)));
    const float32x4_t u = vmulq_f32(t, t);
    float32x4_t p = vfmaq_n_f32(vdupq_n_f32(-0.0368986292f), u, 0.00782548295f);
    p = vfmaq_f32(vdupq_n_f32(0.0837415565f), u, p);
    p = vfmaq_f32(vdupq_n_f32(-0.134804056f), u, p);
    p = vfmaq_f32(vdupq_n_f32(0.198798722f), u, p);
    p = vfmaq_f32(vdupq_n_f32(-0.333263745f), u, p);
    p = vfmaq_f32(vdupq_n_f32(0.999999328f), u, p);
    float32x4_t r = vmulq_f32(t, p);
    r = vbslq_f32(vcgtq_f32(ay, ax), vsubq_f32(vdupq_n_f32((float)(M_PI * 0.5)), r), r);
    r = vbslq_f32(vcltzq_f32(x), vsubq_f32(vdupq_n_f32((float)M_PI), r), r);
    return vreinterpretq_f32_u32(vorrq_u32(vreinterpretq_u32_f32(r),
                                           vandq_u32(vreinterpretq_u32_f32(y), vdupq_n_u32(0x80000000u))));
}

static inline float32x4_t wrap_fast_v4(float32x4_t a) {
    const float32x4_t q = vrndaq_f32(vmulq_n_f32(a, (float)(1.0 / (2.0 * M_PI))));
    return vfmsq_n_f32(a, q, (float)(2.0 * M_PI));
}

static inline void sincos_fast_v4(float32x4_t a, float32x4_t *sn, float32x4_t *cs) {
    const float32x4_t h = vmulq_n_f32(a, 0.5f), u = vmulq_f32(h, h);
    float32x4_t s = vfmaq_n_f32(vdupq_n_f32(-0.000198090464f), u, 2.60516628e-06f);
    s = vfmaq_f32(vdupq_n_f32(0.00833305062f), u, s);
    s = vfmaq_f32(vdupq_n_f32(-0.16666658f), u, s);
    s = vmulq_f32(h, vfmaq_f32(vdupq_n_f32(0.999999996f), u, s));
    float32x4_t c = vfmaq_n_f32(vdupq_n_f32(-0.00138536669f), u, 2.31531742e-05f);
    c = vfmaq_f32(vdupq_n_f32(0.0416635789f), u, c);
    c = vfmaq_f32(vdupq_n_f32(-0.499999051f), u, c);
    c = vfmaq_f32(vdupq_n_f32(0.999999953f), u, c);
    *sn = vmulq_n_f32(vmulq_f32(s, c), 2.0f);
    *cs = vfmsq_n_f32(vdupq_n_f32(1.0f), vmulq_f32(s, s), 2.0f);
}
#endif

/* ---- SymbolKinds ---- */
#define SK_WIN       128
#define SK_EVERY     16
#define SK_CLEAN     0.258f
#define SK_MIN       0.1f
#define SK_MAX       0.3f
#define SK_NOISE     0.42f
#define SK_LOUD      1.08f
#define SK_QUIET     0.14f
#define SK_AXES_QAM  (-0.15f)
#define SK_AXES_KIND 0.2f
#define SK_AXES_ON   0.45f
#define SK_AXES_EDGE 0.25f
#define SK_NEAR      0.06f
#define SK_LOUD_AXES 1.07f
#define SK_LOUDER    1.12f
#define SK_FAR       0.12f
#define SK_NONE      (~0ULL)

/* what the equalizer measures of every symbol; the share by its own power, which sk_picture_cells alone weighs, is
 * worked out only when it asks (fe_own_share) */
typedef struct { float inner, axes; } shares_t;
typedef struct { uint64_t sym; float power; } came_t;
typedef enum { PLACE_BEFORE = 0, PLACE_INSIDE = 1, PLACE_END = 2 } place_t;

typedef struct {
    float   share[SK_WIN];
    float   mid;
    int     since;
    came_t *came;
    size_t  came_n;
} sym_kinds_t;

static void sk_reset(sym_kinds_t *sk) {
    for (int i = 0; i < SK_WIN; i++) sk->share[i] = SK_CLEAN;
    sk->mid = SK_CLEAN;
    sk->since = 0;
    for (size_t i = 0; i < sk->came_n; i++) { sk->came[i].sym = SK_NONE; sk->came[i].power = 0.0f; }
}

static void sk_came(sym_kinds_t *sk, uint64_t sym, float power) {
    sk->came[sym % sk->came_n].sym = sym;
    sk->came[sym % sk->came_n].power = power;
}

static float sk_power(const sym_kinds_t *sk, uint64_t sym) {
    const came_t *c = &sk->came[sym % sk->came_n];
    return c->sym == sym ? c->power : -1.0f;
}

static float sk_line(const sym_kinds_t *sk) {
    float v = 1.5f * sk->mid - SK_CLEAN;
    if (v < SK_MIN) return SK_MIN;
    if (v > SK_MAX) return SK_MAX;
    return v;
}

static float select_kth(float *a, int n, int k) {
    int lo = 0, hi = n - 1;
    while (lo < hi) {
        const float piv = a[(lo + hi) >> 1];
        int i = lo, j = hi;
        while (i <= j) {
            while (a[i] < piv) i++;
            while (a[j] > piv) j--;
            if (i <= j) {
                const float t = a[i]; a[i] = a[j]; a[j] = t;
                i++; j--;
            }
        }
        if (j < k) lo = i;
        if (k < i) hi = j;
    }
    return a[k];
}

static int sk_picture(sym_kinds_t *sk, uint64_t s, shares_t c) {
    sk->share[s % SK_WIN] = c.inner;
    if (sk->since < SK_WIN) sk->since++;
    if (s % SK_EVERY == 0) {
        float w[SK_WIN];
        memcpy(w, sk->share, sizeof w);
        sk->mid = select_kth(w, SK_WIN, SK_WIN / 2);
    }
    return c.axes < SK_AXES_QAM || (c.axes <= SK_AXES_KIND && c.inner >= sk_line(sk));
}

static float sk_loudness(const sym_kinds_t *sk, uint64_t s) {
    if (s < 2) return -1.0f;
    float a[4] = { sk_power(sk, s - 2), sk_power(sk, s - 1), sk_power(sk, s + 1), sk_power(sk, s + 2) };
#define SWP_F(x, y) do { if ((x) > (y)) { float t_ = (x); (x) = (y); (y) = t_; } } while (0)
    SWP_F(a[0], a[1]); SWP_F(a[2], a[3]);
    SWP_F(a[0], a[2]); SWP_F(a[1], a[3]);
#undef SWP_F
    float me = sk_power(sk, s), mid = 0.5f * (a[1] + a[2]);
    return (me < 0.0f || a[0] < 0.0f || !(mid > 0.0f)) ? -1.0f : (me / mid);
}

/* own(arg): the share by the symbol's own power. Only the two rules that weigh how far over the line the share is ask
 * for it (points on the axes of a symbol that is not loud: NEAR; a LOUDER symbol: FAR), so it is worked out for those
 * symbols alone (fpvDROID #89) */
static int sk_picture_cells(const sym_kinds_t *sk, uint64_t s, shares_t c, place_t at,
                            float (*own)(const void *), const void *arg) {
    if (c.axes < SK_AXES_QAM) return 1;
    if (at == PLACE_BEFORE && c.axes > SK_AXES_EDGE) return 0;
    float loud = sk_loudness(sk, s);
    const int on_axes = c.axes > SK_AXES_ON;
    if (on_axes && loud >= SK_LOUD_AXES) return 0;
    if (on_axes || loud >= SK_LOUDER) {
        const float o = own(arg), mn = c.inner < o ? c.inner : o;
        if (mn - sk_line(sk) < (on_axes ? SK_NEAR : SK_FAR)) return 0;
    }
    if (c.inner >= sk_line(sk)) return 1;
    if (at == PLACE_INSIDE && c.inner >= SK_MIN && loud >= 0.0f && loud < SK_LOUD) return 1;
    return 0;
}

static inline int sk_quiet(const sym_kinds_t *sk) { return sk->since == SK_WIN && sk_line(sk) < SK_QUIET; }
static inline int sk_neither(shares_t c) { return c.axes >= SK_AXES_QAM && c.axes <= SK_AXES_ON; }

/* ---- Mode tracking (ModeReader, ModeVote, VtxMode, PictureStart) ---- */
#define MR_SHORT_FROM 19
#define MR_SHORT_TO   26
#define MR_LONG_FROM  43
#define MR_LONG_TO    50
#define MODE_FIRST    3
#define MODE_CHANGE   60

typedef struct { int header_like, picture; } mode_reader_t;

static const hdz_mode_t *mr_symbol(mode_reader_t *mr, int s, int picture) {
    if (s >= MR_SHORT_FROM && s <= MR_SHORT_TO && !picture) mr->header_like++;
    if (s == MR_SHORT_TO && mr->header_like < 5) return &HDZ_MODE_720P60;
    if (s >= MR_LONG_FROM && s <= MR_LONG_TO && picture) mr->picture++;
    if (s == MR_LONG_TO && mr->header_like >= 5) return mr->picture >= 4 ? &HDZ_MODE_1080P30 : &HDZ_MODE_540P90CROP;
    return NULL;
}

static int mr_tells(const hdz_mode_t *m) {
    return m == &HDZ_MODE_720P60 || m == &HDZ_MODE_1080P30 || m == &HDZ_MODE_540P90CROP;
}

typedef struct {
    const hdz_mode_t *mode;
    int               settled;
    int               agree;
    int               other[HDZ_NUM_MODES];
} mode_vote_t;

static int mv_told(mode_vote_t *mv, const hdz_mode_t *m) {
    if (m == mv->mode) {
        for (int i = 0; i < HDZ_NUM_MODES; i++) if (mv->other[i] > 0) mv->other[i]--;
        if (!mv->settled && ++mv->agree >= MODE_FIRST) mv->settled = 1;
        return 0;
    }
    mv->agree = 0;
    int idx = 0;
    for (int i = 0; i < HDZ_NUM_MODES; i++) if (HDZ_MODES[i] == m) { idx = i; break; }
    if (++mv->other[idx] < (mv->settled ? MODE_CHANGE : MODE_FIRST)) return 0;
    mv->mode = m;
    mv->settled = 1;
    memset(mv->other, 0, sizeof mv->other);
    return 1;
}

typedef struct {
    mode_vote_t       vote;
    const hdz_mode_t *told;
    mode_reader_t     reader;
    const hdz_mode_t *said;
    int               agreed;
} vtx_mode_t;

static const hdz_mode_t *vm_mode(const vtx_mode_t *vm) { return vm->told ? vm->told : vm->vote.mode; }

static int vm_told(vtx_mode_t *vm, const hdz_mode_t *m) {
    int other = (m != vm_mode(vm));
    vm->told = m;
    if (other) vm->said = NULL;
    return other;
}

static int vm_frame_begins(vtx_mode_t *vm, int header_seen, uint64_t gap) {
    const hdz_mode_t *said = vm->said;
    vm->said = NULL;
    memset(&vm->reader, 0, sizeof vm->reader);
    if (!header_seen || !said || vm->told) return 0;
    uint64_t frame = (uint64_t)said->frame;
    return (gap == frame || gap == frame + 1) && mv_told(&vm->vote, said);
}

static int vm_symbol(vtx_mode_t *vm, int s, int picture) {
    const hdz_mode_t *said = mr_symbol(&vm->reader, s, picture);
    if (!said) return 1;
    vm->said = said;
    vm->agreed = (said == vm_mode(vm)) || (vm->told && !mr_tells(vm->told));
    return vm->agreed;
}

typedef struct {
    uint16_t began[64];
    int      learn, header;
    int      first, from, run;
    unsigned n;
} pic_start_t;

static void ps_mode(pic_start_t *ps, const hdz_mode_t *m) {
    memset(ps->began, 0, sizeof ps->began);
    ps->first = ps->from = m->picture_from;
    ps->learn = !m->measured;
    ps->n = 0;
}

static void ps_symbol(pic_start_t *ps, int s, int picture, int quiet) {
    if (ps->run >= 3) return;
    ps->run = picture ? ps->run + 1 : 0;
    if (ps->run == 3 && ps->header && quiet && ps->learn) {
        int at = s - 2 - ps->first;
        if (at < 0) at = 0;
        if (at > 63) at = 63;
        ps->began[at]++;
        if (++ps->n == 4096u) {
            ps->n = 0;
            for (int i = 0; i < 64; i++) { ps->began[i] /= 2; ps->n += ps->began[i]; }
        }
        if (ps->n < 256u) return;
        unsigned least = ps->n / 256u;
        if (least < 2u) least = 2u;
        int i = 0;
        while (i < 63 && ps->began[i] < least) i++;
        if (ps->n == 256u || ps->first + i < ps->from || ps->began[ps->from - ps->first] < least / 2u)
            ps->from = ps->first + i;
    }
}

static const hdz_status_mode_t *find_status_mode(uint8_t code) {
    for (size_t i = 0; i < sizeof(HDZ_STATUS_MODES) / sizeof(HDZ_STATUS_MODES[0]); i++)
        if (HDZ_STATUS_MODES[i].code == code) return &HDZ_STATUS_MODES[i];
    return NULL;
}

static int is_undecoded_mode(const hdz_osd_t *o) {
    if (!o->have_status) return 0;
    const hdz_status_mode_t *sm = find_status_mode(o->status[0]);
    if (!sm) return 0;
    for (int i = 0; i < HDZ_NUM_MODES; i++)
        if (strcmp(HDZ_MODES[i]->name, sm->name) == 0) return 0;
    return 1;
}

static const hdz_mode_t *told_mode_from_osd(const hdz_osd_t *o, hdz_band_t band) {
    if (!o->have_status || o->status_repeats < 2) return NULL;
    const hdz_status_mode_t *sm = find_status_mode(o->status[0]);
    if (!sm) return NULL;
    for (int i = 0; i < HDZ_NUM_MODES; i++)
        if (strcmp(HDZ_MODES[i]->name, sm->name) == 0 && HDZ_MODES[i]->band == band)
            return HDZ_MODES[i];
    return NULL;
}

/* ---- Frame timing math ---- */
typedef struct { int64_t n, longs; } frames_in_t;

static frames_in_t frames_in(const hdz_mode_t *m, uint64_t gap) {
    uint64_t cyc = (uint64_t)hdz_mode_cycle(m);
    int64_t n = (int64_t)((gap * (uint64_t)m->long_every + cyc / 2u) / cyc);
    frames_in_t r = { n, (int64_t)gap - n * m->frame };
    return r;
}

static int whole_frames_mode(const hdz_mode_t *m, uint64_t gap) {
    frames_in_t f = frames_in(m, gap);
    return f.n >= 1 && f.longs >= 0 && f.longs <= f.n / m->long_every + 1;
}

static int whole_frames_band(uint64_t gap, hdz_band_t band) {
    for (int i = 0; i < HDZ_NUM_MODES; i++)
        if (HDZ_MODES[i]->band == band && whole_frames_mode(HDZ_MODES[i], gap)) return 1;
    return 0;
}

static int late_header(const hdz_mode_t *m, uint64_t gap) {
    frames_in_t f = frames_in(m, gap);
    int64_t late = f.longs - (f.n / m->long_every + 1);
    return f.n >= 1 && late > 0 && late <= m->picture_from - 16;
}

/* ---- EqIn & FrontEnd struct ---- */
typedef struct {
#if defined(__aarch64__)
    float16_t br[HDZ_N], bi[HDZ_N];     /* raw FFT output from fe_track, rotated in-place to [0..HDZ_EQ_NB-1] */
#else
    float     tr[HDZ_N], ti[HDZ_N];
    hdz_cf_t  band[HDZ_EQ_NB];
#endif
    double    A, B;
    float     dc;
    uint64_t  sym;
    uint32_t  epoch;    /* the tracker's resets so far: a slot from before the last one is not this symbol's past */
    uint8_t   good;
} eq_in_t;

#if defined(__aarch64__)
HDZ_FP16 static inline hdz_cf_t in_band_at(const eq_in_t *in, int idx) {
    hdz_cf_t v = { (float)in->br[idx], (float)in->bi[idx] };
    return v;
}
#else
static inline hdz_cf_t in_band_at(const eq_in_t *in, int idx) { return in->band[idx]; }
#endif

/* cp_start's sums (fe_prefix_sums) */
#define PS_NONE (~(uint64_t)0)
typedef struct {
    float    re[HDZ_T], im[HDZ_T];
    double   power;
    int      syms;
    uint64_t at;       /* PS_NONE: no samples */
} prefix_sums_t;

/* Tracker -> equalizer, in order: a symbol (its slot in `own`) or a reset of the equalizer's state */
enum { EQ_SYM = 0, EQ_RESET = 1 };
typedef struct {
    uint8_t  kind, is_lock, is_moved;
    uint32_t move_n;
    uint64_t slot;
} eq_msg_t;
#define EQ_Q 32u

typedef struct {
    float scale[2];
    float err;
    shares_t shares;
    float t_own;      /* the inner points' bound by the symbol's own power (fe_own_share) */
} equalized_t;

struct hdz_frontend {
    hdz_band_t band;
    double     fs, sp, offset_hz;
    int        avg, look;

    hdz_resampler_t rs;
    hdz_cf_t  *rs_out;
    size_t     rs_out_cap;
    hdz_cf_t  *ring;
    uint64_t   ny, acq_from;

    int        locked, conj, acq_d;
    float      acq_cp, acq_hole, acq_pil;
    double     sym_t, drift, cfo, nco_phase, nco_at, last_c, last_w;
    int        have_ref, bad;
    hdz_cf_t   pref[24];
#if defined(__aarch64__)
    float      pref_r[24], pref_i[24];
#endif
    uint64_t   sym_in;

    eq_in_t   *own;
    hdz_cf_t  *sq;
    uint8_t   *win_ph;
    float      ph_votes[4];
    double     h2_sum_r[112], h2_sum_i[112];
    int        h2_cnt[112];
    float      noise;

    hdz_cf_t   fft_buf[HDZ_N], eq[HDZ_N];
    float      fr[HDZ_N], fi[HDZ_N], tr[HDZ_N], ti[HDZ_N];
#if defined(__aarch64__)
    float16_t  fr_h[HDZ_N], fi_h[HDZ_N], tr_h[HDZ_N], ti_h[HDZ_N];
#endif
    float      cr[HDZ_N], ci[HDZ_N];
    double     pow_bins[HDZ_N];
    double     pow_avg;

    uint8_t    eq_qcode[HDZ_N];

    uint64_t   last_frame_sym, seen_frames;

    sym_kinds_t kinds;
    int         special_run;
    int         gain_ok, in_frame, have_start, rhythm, have_odd, frame_sched;
    uint64_t    frame_start, odd_start;
    vtx_mode_t  vtx_mode;
    pic_start_t picture;
    unsigned    cycle;
    int         fly, frame_syms, frame_bad, frame_noise;
    uint64_t    told_packets;

    float       g_amp[113], g_ur[112], g_ui[112], g_re[896], g_im[896], g_a2[896];
    float       eq_scale_w[HDZ_EQ_NB], eq_data_w[HDZ_EQ_NB], eq_n_scale, eq_n_all;
#if defined(__aarch64__)
    float16_t   g_re_h[896], g_im_h[896];
    float16_t   eq_r[HDZ_N], eq_i[HDZ_N];
    uint16_t    eq_scale_m[HDZ_EQ_NB], eq_data_m[HDZ_EQ_NB];
#endif
    uint8_t     eq_pil_ok[24];
    uint8_t    *cells;
    size_t      n_cells;
    hdz_datalink_t dl;

    uint64_t   frames, dropped, held;
    uint64_t   track_us, eq_us, wait_us;
    double     evm_acc;
    float      signal;
    const hdz_mode_t *shown_mode;

    int        unread;
    uint32_t   prefix_asks, asks_seen, moves, lock_moves, eq_move, moves_read;
    int        read_run;
    uint64_t   unread_from;
    prefix_sums_t kept;   /* fe_acq_prefix: the last try's second half, when it found no prefix */

    /* The equalizer (fe_equalize_in on) can run on a thread of its own: on the goggles' A55 tracker and equalizer
     * together needed two cores (2026-12-12). The tracker reads only prefix_asks, moves_read and frames of its
     * state, a few symbols late; `own` holds the symbols it still reads besides those in the queue. */
    size_t                n_own;
    uint64_t              prod;
    uint32_t              epoch;
    uint64_t              eq_sym_in;
    float                 eq_h2r[HDZ_EQ_NC], eq_h2i[HDZ_EQ_NC], eq_cnt[HDZ_EQ_NC];
    eq_msg_t              q[EQ_Q];
    _Alignas(64) uint64_t q_head;
    uint64_t              q_tail_cache;
    _Alignas(64) uint64_t q_tail;
    uint64_t              q_head_cache;
    _Alignas(64) int      eq_waits;
    _Alignas(64) int      tr_waits;
    int                   threaded, eq_stop;
    pthread_t             eq_th;
    pthread_mutex_t       q_mu;
    pthread_cond_t        q_cv;
    hdz_frame_cb_t        on_frame;
    void                 *on_ctx;
};

static inline uint64_t fe_mono_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ull + (uint64_t)ts.tv_nsec / 1000ull;
}

static inline double fe_carrier_hz(const hdz_frontend_t *fe) {
    return fe->offset_hz + fe->cfo + fe->sp;
}

static void fe_fresh_symbols(hdz_frontend_t *fe) {
    fe->have_ref = 0;
    fe->bad = 0;
    fe->sym_in = fe->last_frame_sym = 0;
    fe->seen_frames = __atomic_load_n(&fe->frames, __ATOMIC_RELAXED);
}

static void fe_eq_reset(hdz_frontend_t *fe, int is_lock, int is_moved, uint32_t move_n) {
    if (!is_lock && fe->in_frame) fe->dropped++;
    fe->in_frame = 0;
    fe->special_run = 0;
    fe->unread = 0;
    fe->have_start = fe->have_odd = fe->rhythm = 0;
    fe->cycle = (1u << vm_mode(&fe->vtx_mode)->long_every) - 1u;
    fe->fly = 0;
    sk_reset(&fe->kinds);
    fe->vtx_mode.vote.agree = 0;
    fe->vtx_mode.said = NULL;
    fe->vtx_mode.agreed = 0;
    fe->gain_ok = 0;
    fe->eq_sym_in = 0;
    memset(fe->ph_votes, 0, sizeof fe->ph_votes);
    memset(fe->h2_sum_r, 0, sizeof fe->h2_sum_r);
    memset(fe->h2_sum_i, 0, sizeof fe->h2_sum_i);
    memset(fe->h2_cnt, 0, sizeof fe->h2_cnt);
    if (is_lock) { fe->signal = 0.0f; fe->noise = -1.0f; }
    hdz_datalink_reset(&fe->dl);
    fe->unread_from = is_moved ? 0u : (uint64_t)(ACQ_SYMS / 2);
    fe->eq_move = move_n;
    fe->read_run = 0;
}

static void fe_equalize_in(hdz_frontend_t *fe, uint64_t slot);

static void eq_run(hdz_frontend_t *fe, const eq_msg_t *m) {
    if (m->kind == EQ_RESET) fe_eq_reset(fe, m->is_lock, m->is_moved, m->move_n);
    else fe_equalize_in(fe, m->slot);
}

static inline void eq_wait_space(hdz_frontend_t *fe) {
    if (!fe->threaded) return;
    if (fe->q_head - fe->q_tail_cache >= EQ_Q) {
        fe->q_tail_cache = __atomic_load_n(&fe->q_tail, __ATOMIC_ACQUIRE);
        if (fe->q_head - fe->q_tail_cache >= EQ_Q) {
            pthread_mutex_lock(&fe->q_mu);
            __atomic_store_n(&fe->tr_waits, 1, __ATOMIC_SEQ_CST);
            const uint64_t w0 = fe_mono_us();
            while (fe->q_head - __atomic_load_n(&fe->q_tail, __ATOMIC_SEQ_CST) >= EQ_Q) {
                if (__atomic_load_n(&fe->eq_waits, __ATOMIC_RELAXED)) pthread_cond_broadcast(&fe->q_cv);
                pthread_cond_wait(&fe->q_cv, &fe->q_mu);
            }
            fe->q_tail_cache = __atomic_load_n(&fe->q_tail, __ATOMIC_RELAXED);
            fe->wait_us += fe_mono_us() - w0;
            __atomic_store_n(&fe->tr_waits, 0, __ATOMIC_RELEASE);
            pthread_mutex_unlock(&fe->q_mu);
        }
    }
}

static inline void eq_flush_wake(hdz_frontend_t *fe) {
    if (fe->threaded && __atomic_load_n(&fe->eq_waits, __ATOMIC_ACQUIRE)) {
        pthread_mutex_lock(&fe->q_mu);
        pthread_cond_broadcast(&fe->q_cv);
        pthread_mutex_unlock(&fe->q_mu);
    }
}

/* on the tracker's side: hand a message over, or run it here when there is no equalizer thread */
static void eq_send(hdz_frontend_t *fe, eq_msg_t m) {
    if (!fe->threaded) { eq_run(fe, &m); return; }
    eq_wait_space(fe);
    fe->q[fe->q_head % EQ_Q] = m;
    __atomic_store_n(&fe->q_head, fe->q_head + 1, __ATOMIC_RELEASE);
    if ((m.kind == EQ_RESET || (fe->q_head & 7u) == 0u) && __atomic_load_n(&fe->eq_waits, __ATOMIC_ACQUIRE)) {
        pthread_mutex_lock(&fe->q_mu);
        pthread_cond_broadcast(&fe->q_cv);
        pthread_mutex_unlock(&fe->q_mu);
    }
}

static void eq_reset(hdz_frontend_t *fe, int is_lock, int is_moved, uint32_t move_n) {
    fe->epoch++;
    eq_msg_t m = { EQ_RESET, (uint8_t)is_lock, (uint8_t)is_moved, move_n, 0 };
    eq_send(fe, m);
}

static void *eq_thread(void *arg) {
    hdz_frontend_t *fe = (hdz_frontend_t *)arg;
    for (;;) {
        uint64_t t = fe->q_tail;
        if (t == fe->q_head_cache) {
            fe->q_head_cache = __atomic_load_n(&fe->q_head, __ATOMIC_ACQUIRE);
            if (t == fe->q_head_cache) {
                pthread_mutex_lock(&fe->q_mu);
                __atomic_store_n(&fe->eq_waits, 1, __ATOMIC_SEQ_CST);
                while (t == (fe->q_head_cache = __atomic_load_n(&fe->q_head, __ATOMIC_SEQ_CST)) && !fe->eq_stop)
                    pthread_cond_wait(&fe->q_cv, &fe->q_mu);
                __atomic_store_n(&fe->eq_waits, 0, __ATOMIC_RELEASE);
                const int stop = fe->eq_stop && t == fe->q_head_cache;
                pthread_mutex_unlock(&fe->q_mu);
                if (stop) break;
                continue;
            }
        }
        const uint64_t lim = fe->q_head_cache;
        const uint64_t eq0 = fe_mono_us();
        while (t < lim) {
            eq_run(fe, &fe->q[t % EQ_Q]);
            t++;
            __atomic_store_n(&fe->q_tail, t, __ATOMIC_RELEASE);
            if (__atomic_load_n(&fe->tr_waits, __ATOMIC_ACQUIRE)) {
                pthread_mutex_lock(&fe->q_mu);
                pthread_cond_broadcast(&fe->q_cv);
                pthread_mutex_unlock(&fe->q_mu);
            }
        }
        __atomic_fetch_add(&fe->eq_us, fe_mono_us() - eq0, __ATOMIC_RELAXED);
    }
    return NULL;
}

static void fe_unlock(hdz_frontend_t *fe) {
    eq_reset(fe, 0, 0, 0);
    fe->locked = 0;
    fe->acq_from = fe->sym_t > 0.0 ? (uint64_t)fe->sym_t : 0u;
}

/* ofdm.cp_start's sums of `syms` symbols of samples from `at` on: per place in the symbol period, every sample against
 * the one N later, and the samples' power */
static void fe_prefix_sums(const hdz_frontend_t *fe, uint64_t at, int syms, prefix_sums_t *ps) {
    memset(ps->re, 0, sizeof ps->re);
    memset(ps->im, 0, sizeof ps->im);
    ps->power = 0.0;
    ps->syms = syms;
    ps->at = at;
    for (int s = 0; s < syms; s++) {
        for (int n = 0; n < HDZ_T;) {
            uint64_t i = (at + (uint64_t)s * HDZ_T + (uint64_t)n) & RING_MASK;
            uint64_t j = (i + HDZ_N) & RING_MASK;
            uint64_t mx = i > j ? i : j;
            uint64_t rem = RING_SZ - mx;
            int len = (int)((uint64_t)(HDZ_T - n) < rem ? (uint64_t)(HDZ_T - n) : rem);
            ps->power += corr_add((const float *)&fe->ring[i], (const float *)&fe->ring[j], ps->re + n, ps->im + n, len);
            n += len;
        }
    }
}

/* with the sums of the symbols after these: the sums of both */
static void ps_add(prefix_sums_t *ps, const prefix_sums_t *next) {
    for (int n = 0; n < HDZ_T; n++) { ps->re[n] += next->re[n]; ps->im[n] += next->im[n]; }
    ps->power += next->power;
    ps->syms += next->syms;
}

/* ofdm.cp_start's search: the place from which the CP places agree best; false when under `line` of the power */
static int ps_search(const prefix_sums_t *ps, double line, int *best_i, double *best_wr, double *best_wi, float *out_ratio) {
    const double power = ps->power / ((double)ps->syms * HDZ_T);
    double wr = 0.0, wi = 0.0, bwr = 0.0, bwi = 0.0, bmag2 = -1.0;
    int bi = 0;
    for (int m = 0; m < HDZ_CP; m++) { wr += ps->re[m]; wi += ps->im[m]; }
    for (int i = 0; i < HDZ_T; i++) {
        double m2 = wr * wr + wi * wi;
        if (m2 > bmag2) { bmag2 = m2; bwr = wr; bwi = wi; bi = i; }
        int j = (i + HDZ_CP) % HDZ_T;
        wr += (double)ps->re[j] - (double)ps->re[i];
        wi += (double)ps->im[j] - (double)ps->im[i];
    }
    *best_i = bi; *best_wr = bwr; *best_wi = bwi;
    double ratio = sqrt(bmag2) / ((double)HDZ_CP * (double)ps->syms * power + 1e-30);
    if (out_ratio) *out_ratio = (float)ratio;
    return ratio >= line;
}

static int fe_cp_start(const hdz_frontend_t *fe, uint64_t a, int syms,
                       int *best_i, double *best_wr, double *best_wi, float *out_ratio) {
    prefix_sums_t ps;
    fe_prefix_sums(fe, a, syms, &ps);
    return ps_search(&ps, PREFIX_LINE, best_i, best_wr, best_wi, out_ratio);
}

/* cp_start over acquire's 200 symbols at `a` (fpvDROID #90). With no signal the tries come 100 symbols apart, so
 * cp_start summed every sample twice; on the goggles that search kept the tracking thread busy, reading the ring
 * back from memory. A try that finds no prefix keeps its second half's sums, and the next try, whose first half that
 * is, sums its own second half alone and looks first, at LOOK_LINE: the two sums differ by rounding alone (0.65 % of
 * the line at the very most), so where cp_start would find the prefix the look does, and cp_start is then asked as
 * always: every lock is the one it was. */
static int fe_acq_prefix(hdz_frontend_t *fe, uint64_t a, int *best_i, double *best_wr, double *best_wi, float *out_ratio) {
    const uint64_t second = a + (uint64_t)(ACQ_SYMS / 2) * HDZ_T;
    if (fe->kept.at == a) {
        prefix_sums_t both = fe->kept;
        fe_prefix_sums(fe, second, ACQ_SYMS / 2, &fe->kept);
        ps_add(&both, &fe->kept);
        int at;
        double wr, wi;
        if (!ps_search(&both, LOOK_LINE, &at, &wr, &wi, out_ratio)) return 0;
    }
    if (fe_cp_start(fe, a, ACQ_SYMS, best_i, best_wr, best_wi, out_ratio)) {
        fe->kept.at = PS_NONE;
        return 1;
    }
    if (fe->kept.at != second) fe_prefix_sums(fe, second, ACQ_SYMS / 2, &fe->kept);
    return 0;
}

static double fe_fft_symbol(hdz_frontend_t *fe, double start) {
    double w = start + HDZ_CP - BACK_SAMPLES;
    uint64_t i = (uint64_t)floor(w);
    double frac = w - (double)i;
    fe->nco_phase = wrap_d(fe->nco_phase + 2.0 * M_PI * fe->cfo * ((double)i - fe->nco_at) / fe->fs);
    fe->nco_at = (double)i;
    uint64_t at0 = i & RING_MASK;
#if !defined(__aarch64__)
    hdz_ramp(fe->cr, fe->ci, HDZ_N, -fe->nco_phase, -2.0 * M_PI * fe->cfo / fe->fs);
#endif
    const hdz_cf_t *x = &fe->ring[at0];
    if (at0 + HDZ_N > RING_SZ) {
        size_t first = (size_t)(RING_SZ - at0);
        memcpy(fe->fft_buf, &fe->ring[at0], first * sizeof(hdz_cf_t));
        memcpy(fe->fft_buf + first, fe->ring, (HDZ_N - first) * sizeof(hdz_cf_t));
        x = fe->fft_buf;
    }
#if defined(__aarch64__)
    turn_c_ramp((const float *)x, fe->fr, fe->fi, HDZ_N, fe->conj, -fe->nco_phase, -2.0 * M_PI * fe->cfo / fe->fs);
#else
    turn_c((const float *)x, fe->cr, fe->ci, fe->fr, fe->fi, HDZ_N, fe->conj);
#endif
#if defined(__aarch64__)
    hdz_fft1024_h(fe->fr, fe->fi, fe->tr, fe->ti);
#else
    hdz_fft1024(fe->fr, fe->fi, fe->tr, fe->ti);
#endif
    return 2.0 * M_PI * (frac - BACK_SAMPLES) / HDZ_N;
}

#if defined(__aarch64__)
static double fe_fft_symbol_track(hdz_frontend_t *fe, double start, float16_t *tr_out, float16_t *ti_out) {
    double w = start + HDZ_CP - BACK_SAMPLES;
    uint64_t i = (uint64_t)floor(w);
    double frac = w - (double)i;
    fe->nco_phase = wrap_d(fe->nco_phase + 2.0 * M_PI * fe->cfo * ((double)i - fe->nco_at) / fe->fs);
    fe->nco_at = (double)i;
    uint64_t at0 = i & RING_MASK;
    const hdz_cf_t *x = &fe->ring[at0];
    if (at0 + HDZ_N > RING_SZ) {
        size_t first = (size_t)(RING_SZ - at0);
        memcpy(fe->fft_buf, &fe->ring[at0], first * sizeof(hdz_cf_t));
        memcpy(fe->fft_buf + first, fe->ring, (HDZ_N - first) * sizeof(hdz_cf_t));
        x = fe->fft_buf;
    }
    turn_c_ramp_f16((const float *)x, fe->fr_h, fe->fi_h, HDZ_N, fe->conj, -fe->nco_phase, -2.0 * M_PI * fe->cfo / fe->fs);
    hdz_fft1024_h_f16(fe->fr_h, fe->fi_h, tr_out, ti_out);
    return 2.0 * M_PI * (frac - BACK_SAMPLES) / HDZ_N;
}
#else
static double fe_fft_symbol_track(hdz_frontend_t *fe, double start, float *tr_out, float *ti_out) {
    const double wph = fe_fft_symbol(fe, start);
    memcpy(tr_out, fe->tr, sizeof fe->tr);
    memcpy(ti_out, fe->ti, sizeof fe->ti);
    return wph;
}
#endif

static int fe_acquire(hdz_frontend_t *fe) {
    uint64_t need = (uint64_t)ACQ_SYMS * HDZ_T + HDZ_N + HDZ_CP;
    if (fe->ny > RING_SZ / 2 && fe->acq_from < fe->ny - RING_SZ / 2)
        fe->acq_from = fe->ny - RING_SZ / 2;
    if (fe->ny < fe->acq_from + need) return 0;

    uint64_t a = fe->acq_from;
    int best_i = 0;
    double bwr = 0.0, bwi = 0.0;
    float cp_ratio = 0.0f;
    if (!fe_acq_prefix(fe, a, &best_i, &bwr, &bwi, &cp_ratio)) {
        fe->acq_cp = cp_ratio;
        fe->acq_from += (uint64_t)(ACQ_SYMS / 2) * HDZ_T;
        return 0;
    }
    fe->acq_cp = cp_ratio;
    double fine = -atan2(bwi, bwr) / (2.0 * M_PI) * fe->fs / HDZ_N;
    memset(fe->pow_bins, 0, sizeof fe->pow_bins);
    float prev_r[HDZ_N], prev_i[HDZ_N];
    double coh_r[HDZ_N], coh_i[HDZ_N];
    memset(coh_r, 0, sizeof coh_r);
    memset(coh_i, 0, sizeof coh_i);

    double cfo_before = fe->cfo;
    int conj_before = fe->conj;
    fe->cfo = fine; fe->conj = 0; fe->nco_at = (double)a; fe->nco_phase = 0.0;
    for (int s = 0; s < SEARCH_SYMS; s++) {
        fe_fft_symbol(fe, (double)(a + (uint64_t)best_i + (uint64_t)s * HDZ_T));
        for (int n = 0; n < HDZ_N; n++) {
            double tr = fe->tr[n], ti = fe->ti[n];
            fe->pow_bins[n] += tr * tr + ti * ti;
            if (s > 0) {
                coh_r[n] += tr * prev_r[n] + ti * prev_i[n];
                coh_i[n] += ti * prev_r[n] - tr * prev_i[n];
            }
            prev_r[n] = (float)tr;
            prev_i[n] = (float)ti;
        }
    }
    fe->cfo = cfo_before;
    fe->conj = conj_before;

    /* Search integer bin offset d in [-36..+36] for BOTH normal (c=0) and mirrored/conjugated (c=1)
     * spectrum using both the asymmetric DC hole and the 24 asymmetric continual pilots' symbol-to-symbol
     * coherence (PDF Section 6). Wide range covers Sparrow2's +500 kHz X.5 MHz LO grid (d ~ -19 at 27M, -30 at 17M) plus CFO. */
    int best_d = 0, best_conj = 0;
    double best_score = -1e300, best_hr = 1.0, best_pil = 0.0;
    for (int c = 0; c < 2; c++) {
        for (int d = -36; d <= 36; d++) {
            double o = 0.0, h = 0.0, pc = 0.0;
            for (int i = 0; i < g_lay.n_occupied; i++) {
                int idx = c ? (-(g_lay.occupied[i] + 1) + d) : (g_lay.occupied[i] + 1 + d);
                o += fe->pow_bins[idx & (HDZ_N - 1)];
            }
            for (int i = 0; i < g_lay.n_hole; i++) {
                int idx = c ? (-(g_lay.hole[i] + 1) + d) : (g_lay.hole[i] + 1 + d);
                h += fe->pow_bins[idx & (HDZ_N - 1)];
            }
            for (int i = 0; i < 24; i++) {
                int idx = (c ? (-(HDZ_PILOTS[i] + 1) + d) : (HDZ_PILOTS[i] + 1 + d)) & (HDZ_N - 1);
                pc += hypot(coh_r[idx], coh_i[idx]) / (fe->pow_bins[idx] + 1e-30);
            }
            o /= g_lay.n_occupied;
            h /= g_lay.n_hole;
            pc /= 24.0;
            double hr = h / (o + 1e-30);
            double score = pc + 0.5 * (1.0 - hr);
            if (score > best_score) {
                best_score = score; best_d = d; best_conj = c; best_hr = hr; best_pil = pc;
            }
        }
    }
    fe->acq_hole = (float)best_hr;
    fe->acq_pil  = (float)best_pil;
    fe->acq_d    = best_d;
    if (!(best_hr < 0.25 || (best_pil >= 0.45 && best_hr < 0.45))) {
        fe->acq_from += (uint64_t)(ACQ_SYMS / 2) * HDZ_T;
        return 0;
    }
    fe->locked = 1;
    fe->conj = best_conj;
    fe->cfo = best_conj ? (-fine - best_d * fe->sp) : (fine + best_d * fe->sp);
    fe->sym_t = (double)(a + (uint64_t)best_i);
    fe->drift = 0.0;
    fe->nco_at = (double)a;
    fe->nco_phase = 0.0;
    fe_fresh_symbols(fe);
    fe->noise = -1.0f;
    fe->lock_moves = fe->moves;
    eq_reset(fe, 1, 0, 0);
    return 1;
}

#if defined(__aarch64__)
HDZ_FP16 static float eq_pass1_f16(const float16_t *restrict br, const float16_t *restrict bi,
                                   const float16_t *restrict gr_h, const float16_t *restrict gi_h,
                                   const uint16_t *restrict scale_m, float16_t *restrict eq_r, float16_t *restrict eq_i) {
    float32x4_t pw0 = vdupq_n_f32(0.0f), pw1 = vdupq_n_f32(0.0f);
    for (int j = 0; j + 8 <= HDZ_EQ_NB; j += 8) {
        const float16x8_t xr = vld1q_f16(br + j), xi = vld1q_f16(bi + j);
        const float16x8_t gr = vld1q_f16(gr_h + j), gi = vld1q_f16(gi_h + j);
        const float16x8_t er = vfmsq_f16(vmulq_f16(xr, gr), xi, gi);
        const float16x8_t ei = vfmaq_f16(vmulq_f16(xr, gi), xi, gr);
        vst1q_f16(eq_r + j, er);
        vst1q_f16(eq_i + j, ei);
        const float16x8_t p = vfmaq_f16(vmulq_f16(er, er), ei, ei);
        const float16x8_t pm = vreinterpretq_f16_u16(vandq_u16(vreinterpretq_u16_f16(p), vld1q_u16(scale_m + j)));
        pw0 = vaddq_f32(pw0, vcvt_f32_f16(vget_low_f16(pm)));
        pw1 = vaddq_f32(pw1, vcvt_f32_f16(vget_high_f16(pm)));
    }
    return vaddvq_f32(vaddq_f32(pw0, pw1));
}

HDZ_FP16 static void eq_pass2_f16(const float16_t *restrict eq_r, const float16_t *restrict eq_i,
                                  const uint16_t *restrict data_m, const float *restrict data_w,
                                  int j0, int j1, float k, uint8_t *restrict qc,
                                  float *out_inner, float *out_axes, float *out_err) {
    const float16x8_t K = vdupq_n_f16((float16_t)k), P = vdupq_n_f16((float16_t)0.67f);
    const float16x8_t N = vdupq_n_f16((float16_t)-0.67f), Z = vdupq_n_f16((float16_t)0.0f);
    const float16x8_t HI = vdupq_n_f16((float16_t)0.894f), LO = vdupq_n_f16((float16_t)0.447f);
    const float16x8_t TAN = vdupq_n_f16((float16_t)0.41421356f);
    const uint16x8_t U1 = vdupq_n_u16(1), U2 = vdupq_n_u16(2), U4 = vdupq_n_u16(4), U8 = vdupq_n_u16(8);
    uint16x8_t a_in = vdupq_n_u16(0), a_ax = vdupq_n_u16(0);
    float32x4_t a_err = vdupq_n_f32(0.0f);
    int j = j0;
    for (; j + 8 <= j1; j += 8) {
        const float16x8_t re = vmulq_f16(vld1q_f16(eq_r + j), K);
        const float16x8_t im = vmulq_f16(vld1q_f16(eq_i + j), K);
        const uint16x8_t m16 = vld1q_u16(&data_m[j - B0]);
        const float16x8_t ar = vabsq_f16(re), ai = vabsq_f16(im);
        const float16x8_t hv = vmaxq_f16(ar, ai), lv = vminq_f16(ar, ai);
        const uint16x8_t in = vbicq_u16(vcleq_f16(hv, P), vceqq_f16(vminq_f16(re, im), N));
        const uint16x8_t ax = vcltq_f16(lv, vmulq_f16(hv, TAN));
        a_in = vsubq_u16(a_in, vandq_u16(in, m16));
        a_ax = vsubq_u16(a_ax, vandq_u16(ax, m16));
        const float16x8_t er = vsubq_f16(ar, vbslq_f16(vcgtq_f16(ar, P), HI, LO));
        const float16x8_t ei = vsubq_f16(ai, vbslq_f16(vcgtq_f16(ai, P), HI, LO));
        const float16x8_t sq = vfmaq_f16(vmulq_f16(er, er), ei, ei);
        const float16x8_t sqm = vreinterpretq_f16_u16(vandq_u16(vreinterpretq_u16_f16(sq), m16));
        a_err = vaddq_f32(a_err, vaddq_f32(vcvt_f32_f16(vget_low_f16(sqm)), vcvt_f32_f16(vget_high_f16(sqm))));
        uint16x8_t code = vandq_u16(vcgtq_f16(re, Z), U1);
        code = vorrq_u16(code, vandq_u16(vcgtq_f16(im, Z), U2));
        code = vorrq_u16(code, vandq_u16(vorrq_u16(vcleq_f16(re, N), vcgtq_f16(re, P)), U4));
        code = vorrq_u16(code, vandq_u16(vorrq_u16(vcleq_f16(im, N), vcgtq_f16(im, P)), U8));
        vst1_u8(&qc[j], vmovn_u16(code));
    }
    float innerf = (float)vaddvq_u16(a_in), axesf = (float)vaddvq_u16(a_ax), err = vaddvq_f32(a_err);
    for (; j < j1; j++) {
        const float re = (float)eq_r[j] * k, im = (float)eq_i[j] * k;
        const float m = data_w[j - B0];
        const float ar = fabsf(re), ai = fabsf(im);
        const float hi_v = ar > ai ? ar : ai, lo_v = ar < ai ? ar : ai;
        if (hi_v <= 0.67f && (re < im ? re : im) != -0.67f) innerf += m;
        if (lo_v < 0.41421356f * hi_v) axesf += m;
        const float er = ar - (ar > 0.67f ? 0.894f : 0.447f);
        const float ei = ai - (ai > 0.67f ? 0.894f : 0.447f);
        err += m * (er * er + ei * ei);
        qc[j] = (uint8_t)((re > 0.0f) | ((im > 0.0f) << 1)
                  | (((re <= -0.67f) | (re > 0.67f)) << 2)
                  | (((im <= -0.67f) | (im > 0.67f)) << 3));
    }
    *out_inner += innerf; *out_axes += axesf; *out_err += err;
}
#endif

static equalized_t fe_equalize_symbol(hdz_frontend_t *fe, uint64_t s, const eq_in_t *then,
                                      const float *h2r, const float *h2i, const float *cnt, float dc) {
    int fresh = !fe->gain_ok || (s % GAIN_EVERY == 0);
    fe->gain_ok = 1;
    if (fresh) {
        hdz_channel_gain(h2r, h2i, cnt, dc, fe->band,
                         fe->g_amp, fe->g_ur, fe->g_ui, fe->g_re, fe->g_im, fe->g_a2);
        float p = 0.0f;
        for (int n = 0; n < 112; n++) p += fe->g_amp[n] * fe->g_amp[n];
        p /= 112.0f;
        fe->signal = fe->signal <= 0.0f ? p : fe->signal + (p - fe->signal) * (1.0f / 64.0f);

        float sa2 = 0.0f;
        for (int n = 16; n < 96; n++) sa2 += fe->g_amp[n] * fe->g_amp[n];
        const float thr = 0.12f * (sa2 / 80.0f);
        float ns = 0.0f, na = 0.0f;
        for (int j = 0; j < HDZ_EQ_NB; j++) {
            const float w = (fe->g_a2[j] >= thr) ? 1.0f : 0.0f;
            const float sw = g_lay.scale_f[B0 + j] * w;
            const float dw = g_lay.all_data_f[B0 + j] * w;
            fe->eq_scale_w[j] = sw;
            fe->eq_data_w[j]  = dw;
            ns += sw;
            na += dw;
        }
        if (na < 100.0f || ns < 50.0f) {
            for (int j = 0; j < HDZ_EQ_NB; j++) {
                fe->eq_scale_w[j] = g_lay.scale_f[B0 + j];
                fe->eq_data_w[j]  = g_lay.all_data_f[B0 + j];
            }
            ns = (float)g_lay.n_scale;
            na = (float)g_lay.n_all_data;
        }
        fe->eq_n_scale = ns;
        fe->eq_n_all   = na;
        for (int i = 0; i < 24; i++) fe->eq_pil_ok[i] = (fe->g_a2[g_lay.pil[i] - B0] >= thr) ? 1 : 0;
#if defined(__aarch64__)
        for (int j = 0; j < HDZ_EQ_NB; j++) {
            fe->g_re_h[j] = (float16_t)fe->g_re[j];
            fe->g_im_h[j] = (float16_t)fe->g_im[j];
            fe->eq_scale_m[j] = (fe->eq_scale_w[j] > 0.5f) ? 0xffffu : 0u;
            fe->eq_data_m[j]  = (fe->eq_data_w[j]  > 0.5f) ? 0xffffu : 0u;
        }
#endif
    }

    float pw = 0.0f;
#if defined(__aarch64__)
    pw = eq_pass1_f16(then->br, then->bi, fe->g_re_h, fe->g_im_h, fe->eq_scale_m, &fe->eq_r[B0], &fe->eq_i[B0]);
#else
    const float *x = (const float *)then->band;
    float *o = (float *)&fe->eq[B0];
    const float *sf = fe->eq_scale_w;
    for (int j = 0; j < HDZ_EQ_NB; j++) {
        float a = x[2 * j], b = x[2 * j + 1];
        float re = a * fe->g_re[j] - b * fe->g_im[j];
        float im = a * fe->g_im[j] + b * fe->g_re[j];
        o[2 * j] = re; o[2 * j + 1] = im;
        pw += sf[j] * (re * re + im * im);
    }
#endif

    int dl_n = (-12 + 444) / 8;
    float inv_dl = 1.0f / (fe->g_amp[dl_n] + 1e-30f);
    float hr = fe->g_ur[dl_n] * inv_dl, hi = -fe->g_ui[dl_n] * inv_dl;
    hdz_cf_t dl[3];
    for (int i = 0; i < 3; i++) {
        hdz_cf_t v = in_band_at(then, BIN(-9 - i) - B0);
        dl[i].re = v.re * hr - v.im * hi;
        dl[i].im = v.re * hi + v.im * hr;
    }

    pw /= fe->eq_n_scale;
    fe->pow_avg = (s == 0) ? (double)pw : fe->pow_avg + ((double)pw - fe->pow_avg) / 64.0;

    float sc[2];
    float inv_rms = (float)(1.0 / sqrt(fe->pow_avg + 1e-30));
    for (int half = 0; half < 2; half++) {
        int vote = 0;
        for (int i = half * 12; i < half * 12 + 12; i++) {
            if (!fe->eq_pil_ok[i]) continue;
#if defined(__aarch64__)
            vote += HDZ_PILOT_SIGNS[i] * ((float)fe->eq_r[g_lay.pil[i]] > 0.0f ? 1 : -1);
#else
            vote += HDZ_PILOT_SIGNS[i] * (fe->eq[g_lay.pil[i]].re > 0.0f ? 1 : -1);
#endif
        }
        if (vote == 0) {
            for (int i = half * 12; i < half * 12 + 12; i++) {
#if defined(__aarch64__)
                vote += HDZ_PILOT_SIGNS[i] * ((float)fe->eq_r[g_lay.pil[i]] > 0.0f ? 1 : -1);
#else
                vote += HDZ_PILOT_SIGNS[i] * (fe->eq[g_lay.pil[i]].re > 0.0f ? 1 : -1);
#endif
            }
        }
        sc[half] = (vote < 0 ? -1.0f : 1.0f) * inv_rms;
    }

    hdz_cf_t dlc[3];
    for (int i = 0; i < 3; i++) { dlc[i].re = dl[i].re * sc[0]; dlc[i].im = dl[i].im * sc[0]; }
    hdz_datalink_push(&fe->dl, dlc);

    /* the inner points, re and im in (-0.67, 0.67], are the larger of |re| and |im| up to 0.67 but for a part at -0.67
     * itself: the same count from what `axes` needs anyway */
    float innerf = 0.0f, err = 0.0f, axesf = 0.0f;
    float t_own = 0.67f * sqrtf((float)(pw / (fe->pow_avg + 1e-30)));
    for (int half = 0; half < 2; half++) {
        float k = sc[half];
        int j0 = half ? MID_BIN : B0, j1 = half ? END_BIN : MID_BIN;
#if defined(__aarch64__)
        eq_pass2_f16(fe->eq_r, fe->eq_i, fe->eq_data_m, fe->eq_data_w, j0, j1, k, fe->eq_qcode, &innerf, &axesf, &err);
#else
        const float *z = (const float *)fe->eq;
        for (int j = j0; j < j1; j++) {
            float re = z[2 * j] * k, im = z[2 * j + 1] * k;
            float m = fe->eq_data_w[j - B0];
            float ar = fabsf(re), ai = fabsf(im);
            float hi_v = ar > ai ? ar : ai, lo_v = ar < ai ? ar : ai;
            if (hi_v <= 0.67f && (re < im ? re : im) != -0.67f) innerf += m;
            if (lo_v < 0.41421356f * hi_v) axesf += m;
            float er = ar - (ar > 0.67f ? 0.894f : 0.447f);
            float ei = ai - (ai > 0.67f ? 0.894f : 0.447f);
            err += m * (er * er + ei * ei);
            fe->eq_qcode[j] = (uint8_t)((re > 0.0f) | ((im > 0.0f) << 1)
                              | (((re <= -0.67f) | (re > 0.67f)) << 2)
                              | (((im <= -0.67f) | (im > 0.67f)) << 3));
        }
#endif
    }
    float nf = fe->eq_n_all;
    equalized_t res = { { sc[0], sc[1] }, err, { innerf / nf, 2.0f * axesf / nf - 1.0f }, t_own };
    return res;
}

/* The share of the cells every phase carries on the inner points by the symbol's own power, of the symbol
 * fe_equalize_symbol has just left in fe->eq (sk_picture_cells' own(), for few symbols) */
typedef struct { const hdz_frontend_t *fe; const equalized_t *e; } own_arg_t;

static float fe_own_share(const void *arg) {
    const own_arg_t *oa = (const own_arg_t *)arg;
    int n = 0;
    for (int half = 0; half < 2; half++) {
        const float k = oa->e->scale[half];
        for (int j = half ? MID_BIN : B0; j < (half ? END_BIN : MID_BIN); j++) {
#if defined(__aarch64__)
            const float ar = fabsf((float)oa->fe->eq_r[j] * k), ai = fabsf((float)oa->fe->eq_i[j] * k);
#else
            const float *z = (const float *)oa->fe->eq;
            const float ar = fabsf(z[2 * j] * k), ai = fabsf(z[2 * j + 1] * k);
#endif
            n += ((ar > ai ? ar : ai) <= oa->e->t_own) & g_lay.all_data[j];
        }
    }
    return (float)n / (float)g_lay.n_all_data;
}

static void fe_mode_changed(hdz_frontend_t *fe) {
    const hdz_mode_t *m = vm_mode(&fe->vtx_mode);
    fe->cycle = (1u << m->long_every) - 1u;
    fe->shown_mode = m;
    ps_mode(&fe->picture, m);
}

static void fe_take_cells(hdz_frontend_t *fe, int ph) {
    const uint16_t *at = g_lay.cell[ph];
    const uint8_t *gxc = g_lay.gx_cell[ph];
    const uint8_t *qc = fe->eq_qcode;
    size_t max_stream = hdz_mode_stream(vm_mode(&fe->vtx_mode));
    size_t avail = max_stream > fe->n_cells ? max_stream - fe->n_cells : 0;
    size_t n = (size_t)g_lay.n_cell[ph] < avail ? (size_t)g_lay.n_cell[ph] : avail;
    uint8_t *restrict dst = fe->cells + fe->n_cells;   /* a local: byte stores through fe made it reload fe->cells */
    for (size_t i = 0; i < n; i++) dst[i] = qc[at[i]] ^ gxc[i];
    fe->n_cells += n;
}

static void fe_start_frame(hdz_frontend_t *fe, uint64_t s, int picture) {
    fe->special_run = picture ? 0 : fe->special_run + 1;
    const hdz_mode_t *m = vm_mode(&fe->vtx_mode);
    int le = m->long_every, cyc = hdz_mode_cycle(m);
    uint64_t start = s >= 15 ? s - 15 : 0;
    uint64_t gap = fe->have_start ? start - fe->frame_start : 0;
    int seen = (fe->special_run == 13 && s >= 15);
    int long_hdr = (fe->vtx_mode.said == m && m->picture_from > MR_SHORT_TO);
    uint64_t own_span = long_hdr ? (uint64_t)(m->frame - (m->picture_from - 16)) : (uint64_t)HDZ_HEADER_SPAN;
    if (seen && fe->have_start && gap < own_span) {
        if (gap == 1 && fe->in_frame && fe->frame_sched) { fe->frame_sched = 0; fe->fly = 0; }
        return;
    }
    int fits = whole_frames_band(gap, fe->band);
    int moved = 0;
    if (seen && fe->rhythm && !fits && gap < 64ULL * (uint64_t)cyc) {
        if (late_header(m, gap)) {
            seen = 0;
        } else {
            seen = moved = (fe->have_odd && whole_frames_band(start - fe->odd_start, fe->band));
            fe->have_odd = 1; fe->odd_start = start;
        }
    }
    int known = (fe->cycle & (fe->cycle - 1u)) == 0u;
    int due = !seen && known && fe->vtx_mode.agreed && fe->fly < FLY_MAX
              && s == fe->frame_start + (uint64_t)m->frame + (uint64_t)(fe->cycle == (1u << (le - 1))) + 15u;
    if (!seen && !due) return;

    if (vm_frame_begins(&fe->vtx_mode, seen, gap)) {
        fe_mode_changed(fe);
    } else {
        frames_in_t fi = frames_in(m, gap);
        unsigned next = 0;
        for (int c = 0; c < le; c++)
            if (((fe->cycle >> c) & 1u) && (c + fi.n) / le == fi.longs)
                next |= 1u << ((c + fi.n) % le);
        fe->cycle = (fe->have_start && gap < 64ULL * (uint64_t)cyc && next) ? next : ((1u << le) - 1u);
    }
    fe->have_odd = 0;
    if (!due) fe->rhythm = fits || moved;
    fe->fly = due ? fe->fly + 1 : 0;
    fe->frame_sched = due;
    fe->frame_syms = fe->frame_bad = fe->frame_noise = 0;
    fe->picture.run = 0;
    fe->picture.header = seen;
    if (fe->in_frame) fe->dropped++;
    fe->in_frame = 1;
    fe->have_start = 1;
    fe->frame_start = start;
    fe->n_cells = 0;
}

static void fe_equalize_in(hdz_frontend_t *fe, uint64_t slot) {
    eq_in_t *in = &fe->own[slot % fe->n_own];
    hdz_frame_cb_t on_frame = fe->on_frame;
    void *ctx = fe->on_ctx;
    const int lo = HDZ_N / 2 - B0;
#if defined(__aarch64__)
    float16_t lo_r[448], lo_i[448];
    memcpy(lo_r, in->br, (size_t)(HDZ_EQ_NB - lo) * sizeof(float16_t));
    memcpy(lo_i, in->bi, (size_t)(HDZ_EQ_NB - lo) * sizeof(float16_t));
    float bp = turn_to_ramp_f16(&in->br[HDZ_N - lo], &in->bi[HDZ_N - lo], in->br, in->bi, lo, in->A + in->B * B0, in->B);
    bp += turn_to_ramp_f16(lo_r, lo_i, in->br + lo, in->bi + lo, HDZ_EQ_NB - lo, in->A + in->B * (B0 + lo), in->B);
#else
    float *o = (float *)in->band;
    /* Keep the equalizer's phase ramp off fe->cr/fe->ci, which the tracker thread writes in fe_fft_symbol(). */
    float eq_cr[HDZ_EQ_NB], eq_ci[HDZ_EQ_NB];
    hdz_ramp(eq_cr, eq_ci, HDZ_EQ_NB, in->A + in->B * B0, in->B);
    turn_to(&in->tr[HDZ_N - lo], &in->ti[HDZ_N - lo], eq_cr, eq_ci, o, lo);
    turn_to(in->tr, in->ti, &eq_cr[lo], &eq_ci[lo], o + 2 * lo, HDZ_EQ_NB - lo);
    float bp = 0.0f;
    for (int bfi = 0; bfi < 2 * HDZ_EQ_NB; bfi++) bp += o[bfi] * o[bfi];
#endif
    {
        float pw = 0.0f;
        for (int i = 0; i < g_lay.n_hole; i++) {
            const hdz_cf_t v = in_band_at(in, BIN(g_lay.hole[i]) - B0);
            pw += v.re * v.re + v.im * v.im;
        }
        pw /= (float)g_lay.n_hole;
        fe->noise = fe->noise < 0.0f ? pw : fe->noise + (pw - fe->noise) * (1.0f / 64.0f);
    }
    const uint64_t sym_in = fe->eq_sym_in;
    hdz_cf_t *sq = &fe->sq[(size_t)(sym_in % (uint64_t)fe->avg) * 28u];
    if (sym_in >= (uint64_t)fe->avg) {
        const int ph_old = fe->win_ph[sym_in % (uint64_t)fe->avg];
        for (int n = ph_old; n < 112; n += 4) {
            fe->h2_sum_r[n] -= sq[n / 4].re;
            fe->h2_sum_i[n] -= sq[n / 4].im;
            fe->h2_cnt[n]--;
        }
    }
    const int ask = (sym_in < 64u || sym_in % 32u == 0u);
    int meas = 0;
    float best = -1.0f;
    for (int b = 0; ask && b < 4; b++) {
        float pw[28], med = 0.0f;
        for (int n = 0; n < 28; n++) {
            const hdz_cf_t v = in_band_at(in, g_lay.comb[b + 4 * n] - B0);
            pw[n] = v.re * v.re + v.im * v.im;
        }
        for (int i = 0; i < 28; i++) {
            int rank = 0;
            for (int j = 0; j < 28; j++) if (pw[j] < pw[i]) rank++;
            if (rank == 13 || rank == 14) med += pw[i];
        }
        if (med > best) { best = med; meas = b; }
    }
    const int off = (int)(((uint64_t)meas + sym_in) % 4u);
    if (in->good && ask)
        for (int o = 0; o < 4; o++) fe->ph_votes[o] = fe->ph_votes[o] * 0.98f + (o == off ? 1.0f : 0.0f);
    int best_off = 0;
    for (int o = 1; o < 4; o++) if (fe->ph_votes[o] > fe->ph_votes[best_off]) best_off = o;
    const int ph_cur = (((best_off - (int)(sym_in % 4u)) % 4) + 4) % 4;
    fe->win_ph[sym_in % (uint64_t)fe->avg] = (uint8_t)ph_cur;
    for (int n = ph_cur; n < 112; n += 4) {
        const hdz_cf_t v = in_band_at(in, g_lay.comb[n] - B0);
        const hdz_cf_t sqv = { v.re * v.re - v.im * v.im, 2.0f * v.re * v.im };
        sq[n / 4] = sqv;
        fe->h2_sum_r[n] += sqv.re;
        fe->h2_sum_i[n] += sqv.im;
        fe->h2_cnt[n]++;
    }
    fe->eq_sym_in++;

    sk_came(&fe->kinds, in->sym, bp);
    if (in->sym < (uint64_t)fe->look) return;
    uint64_t s = in->sym - (uint64_t)fe->look;
    const eq_in_t *then = &fe->own[(slot - (uint64_t)fe->look) % fe->n_own];
    if (then->sym != s || then->epoch != in->epoch) return;
    {   /* the next symbol to equalize was stored `look` symbols ago and has left the cache since: fetch it now, while
         * this one runs (on the goggles the equalizer otherwise waited on memory) */
        const char *nx = (const char *)&fe->own[(slot + 1u - (uint64_t)fe->look) % fe->n_own];
#if defined(__aarch64__)
        const size_t pf_lim = (size_t)HDZ_EQ_NB * sizeof(float16_t);
        for (size_t o = 0; o < pf_lim; o += 64) {
            __builtin_prefetch(nx + offsetof(eq_in_t, br) + o);
            __builtin_prefetch(nx + offsetof(eq_in_t, bi) + o);
        }
#else
        for (size_t o = 0; o < sizeof(in->band); o += 64)
            __builtin_prefetch(nx + offsetof(eq_in_t, band) + o);
#endif
    }

    if (!fe->gain_ok || (s % GAIN_EVERY == 0)) {
        for (int n = 0; n < HDZ_EQ_NC; n++) {
            fe->eq_h2r[n] = (float)fe->h2_sum_r[n];
            fe->eq_h2i[n] = (float)fe->h2_sum_i[n];
            fe->eq_cnt[n] = (float)fe->h2_cnt[n];
        }
    }
    equalized_t e = fe_equalize_symbol(fe, s, then, fe->eq_h2r, fe->eq_h2i, fe->eq_cnt, in->dc);
    const int ph = fe->win_ph[s % (uint64_t)fe->avg];

    int unread = sk_neither(e.shares);
    fe->unread = (s >= fe->unread_from && unread) ? fe->unread + 1 : 0;
    if (fe->unread % UNREAD_EVERY == UNREAD_LIM) __atomic_fetch_add(&fe->prefix_asks, 1u, __ATOMIC_RELAXED);
    if (fe->eq_move) {
        fe->read_run = unread ? 0 : fe->read_run + 1;
        if (fe->read_run == UNREAD_LIM) { __atomic_store_n(&fe->moves_read, fe->eq_move, __ATOMIC_RELAXED); fe->eq_move = 0; }
    }

    int picture = sk_picture(&fe->kinds, s, e.shares);
    if (picture) {
        double err = (double)e.err / (double)fe->eq_n_all;
        fe->evm_acc = fe->evm_acc >= 0.0 ? fe->evm_acc + (err - fe->evm_acc) / 256.0 : err;
    }

    fe_start_frame(fe, s, picture);
    if (fe->in_frame && !fe->frame_sched && !vm_symbol(&fe->vtx_mode, (int)(s - fe->frame_start), picture)) {
        fe->in_frame = 0; fe->dropped++;
    }

    const hdz_mode_t *m = vm_mode(&fe->vtx_mode);
    int deliver = 0;
    if (fe->in_frame && s >= fe->frame_start + (uint64_t)m->picture_from) {
        int noise = e.shares.inner > SK_NOISE;
        fe->frame_syms++;
        if (e.err > BAD_SYM * fe->eq_n_all) fe->frame_bad++;
        if (noise) fe->frame_noise++;
        ps_symbol(&fe->picture, (int)(s - fe->frame_start), picture, sk_quiet(&fe->kinds));
        place_t at = (fe->picture.run < 3) ? PLACE_BEFORE
                   : (s + 2 < fe->frame_start + (uint64_t)m->frame) ? PLACE_INSIDE : PLACE_END;
        if (s >= fe->frame_start + (uint64_t)fe->picture.from && sk_picture_cells(&fe->kinds, s, e.shares, at, fe_own_share, &(own_arg_t){ fe, &e }))
            fe_take_cells(fe, ph);

        if (fe->n_cells >= hdz_mode_stream(m) || s == fe->frame_start + (uint64_t)m->frame + HDZ_TAIL_END + 1u) {
            fe->in_frame = 0;
            if ((fe->frame_sched && 2 * fe->frame_bad > fe->frame_syms) || 2 * fe->frame_noise > fe->frame_syms) {
                fe->dropped++;
            } else {
                __atomic_store_n(&fe->frames, fe->frames + 1u, __ATOMIC_RELAXED);
                deliver = 1;
            }
        }
    }

    if (fe->dl.osd.packets != fe->told_packets) {
        fe->told_packets = fe->dl.osd.packets;
        const hdz_mode_t *tm = told_mode_from_osd(&fe->dl.osd, fe->band);
        if (tm && vm_told(&fe->vtx_mode, tm)) {
            if (fe->in_frame) { fe->in_frame = 0; fe->dropped++; }
            fe_mode_changed(fe);
            return;
        }
    }

    if (deliver) {
        if (!is_undecoded_mode(&fe->dl.osd)) {
            if (on_frame) on_frame(ctx, fe->cells, fe->n_cells, m);
        } else {
            fe->held++;
        }
    }
}

static void fe_track(hdz_frontend_t *fe) {
    while (fe->locked) {
        double w = fe->sym_t + HDZ_CP - BACK_SAMPLES;
        if ((double)fe->ny < w + HDZ_N + 1.0) break;

        eq_wait_space(fe);
        eq_in_t *in = &fe->own[fe->prod % fe->n_own];

#if defined(__aarch64__)
        double wph = fe_fft_symbol_track(fe, fe->sym_t, in->br, in->bi);
#else
        double wph = fe_fft_symbol_track(fe, fe->sym_t, in->tr, in->ti);
#endif

        float mg[24], phi[24];
        float g0, c0, coherence, g1, c1;
#if defined(__aarch64__)
        float vr[24], vi[24];
        for (int i = 0; i < 24; i++) {
            const int f = g_lay.pil_fft[i];
            vr[i] = (float)in->br[f];
            vi[i] = (float)in->bi[f];
        }
        if (!fe->have_ref) {
            for (int i = 0; i < 24; i++) {
                const float a = (float)(wph * (double)g_lay.pil_off[i]);
                const float cs = cosf(a), sn = sinf(a);
                fe->pref_r[i] = vr[i] * cs - vi[i] * sn;
                fe->pref_i[i] = vr[i] * sn + vi[i] * cs;
            }
            fe->have_ref = 1;
        }
        const float32x4_t eps = vdupq_n_f32(1e-30f), wph_v = vdupq_n_f32((float)wph);
        for (int i = 0; i < 24; i += 4) {
            const float32x4_t pr = vld1q_f32(fe->pref_r + i), pi = vld1q_f32(fe->pref_i + i);
            const float32x4_t vrv = vld1q_f32(vr + i), viv = vld1q_f32(vi + i);
            const float32x4_t zr = vfmaq_f32(vmulq_f32(vrv, pr), viv, pi);
            const float32x4_t zi = vfmsq_f32(vmulq_f32(viv, pr), vrv, pi);
            const float32x4_t pp = vfmaq_f32(vmulq_f32(pr, pr), pi, pi);
            const float32x4_t mgv = vdivq_f32(vsqrtq_f32(vfmaq_f32(vmulq_f32(zr, zr), zi, zi)), vaddq_f32(pp, eps));
            const float32x4_t phv = vfmaq_f32(atan2_fast_v4(zi, zr), wph_v, vld1q_f32(g_lay.pil_off + i));
            vst1q_f32(mg + i, mgv);
            vst1q_f32(phi + i, phv);
        }
        float num = 0.0f;
        for (int i = 0; i < 23; i++) num += wrap_fast(phi[i + 1] - phi[i]);
        g0 = num / (float)(HDZ_PILOTS[23] - HDZ_PILOTS[0]);
        float32x4_t sre_v = vdupq_n_f32(0.0f), sim_v = vdupq_n_f32(0.0f), mag_v = vdupq_n_f32(0.0f);
        for (int i = 0; i < 24; i += 4) {
            const float32x4_t phv = wrap_fast_v4(vfmsq_n_f32(vld1q_f32(phi + i), vld1q_f32(g_lay.pil_k + i), g0));
            vst1q_f32(phi + i, phv);
            float32x4_t snv, csv;
            sincos_fast_v4(phv, &snv, &csv);
            const float32x4_t mgv = vld1q_f32(mg + i);
            sre_v = vfmaq_f32(sre_v, mgv, csv);
            sim_v = vfmaq_f32(sim_v, mgv, snv);
            mag_v = vaddq_f32(mag_v, mgv);
        }
        const float sre = vaddvq_f32(sre_v), sim = vaddvq_f32(sim_v), mag = vaddvq_f32(mag_v);
        c0 = atan2_fast(sim, sre);
        coherence = sqrtf(sre * sre + sim * sim) / (mag + 1e-30f);
        float32x4_t sa_v = vdupq_n_f32(0.0f), ska_v = vdupq_n_f32(0.0f);
        const float32x4_t c0_v = vdupq_n_f32(c0);
        for (int i = 0; i < 24; i += 4) {
            const float32x4_t anv = wrap_fast_v4(vsubq_f32(vld1q_f32(phi + i), c0_v));
            sa_v = vaddq_f32(sa_v, anv);
            ska_v = vfmaq_f32(ska_v, vld1q_f32(g_lay.pil_k + i), anv);
        }
        const float sa = vaddvq_f32(sa_v), ska = vaddvq_f32(ska_v);
        g1 = (24.0f * ska - g_lay.pil_sk * sa) * g_lay.pil_inv_denom;
        c1 = (sa - g1 * g_lay.pil_sk) * (1.0f / 24.0f);
#else
        if (!fe->have_ref) {
            for (int i = 0; i < 24; i++) {
                int j = g_lay.pil[i], f = (j + HDZ_N / 2) & (HDZ_N - 1);
                float a = (float)(wph * (j - HDZ_N / 2));
                float cs = cosf(a), sn = sinf(a);
                fe->pref[i].re = in->tr[f] * cs - in->ti[f] * sn;
                fe->pref[i].im = in->tr[f] * sn + in->ti[f] * cs;
            }
            fe->have_ref = 1;
        }
        for (int i = 0; i < 24; i++) {
            int j = g_lay.pil[i], f = (j + HDZ_N / 2) & (HDZ_N - 1);
            float pr = fe->pref[i].re, pi = fe->pref[i].im;
            float zr = in->tr[f] * pr + in->ti[f] * pi;
            float zi = in->ti[f] * pr - in->tr[f] * pi;
            float pp = pr * pr + pi * pi;
            mg[i] = sqrtf(zr * zr + zi * zi) / (pp + 1e-30f);
            phi[i] = atan2_fast(zi, zr) + (float)wph * (float)(j - HDZ_N / 2);
        }
        float num = 0.0f;
        for (int i = 0; i < 23; i++) num += wrap_fast(phi[i + 1] - phi[i]);
        g0 = num / (float)(HDZ_PILOTS[23] - HDZ_PILOTS[0]);
        float sre = 0.0f, sim = 0.0f, mag = 0.0f;
        for (int i = 0; i < 24; i++) {
            float sn, cs;
            phi[i] = wrap_fast(phi[i] - g0 * (float)HDZ_PILOTS[i]);
            sincos_fast(phi[i], &sn, &cs);
            sre += mg[i] * cs; sim += mg[i] * sn; mag += mg[i];
        }
        c0 = atan2_fast(sim, sre);
        coherence = sqrtf(sre * sre + sim * sim) / (mag + 1e-30f);
        float sk = 0.0f, sa = 0.0f, skk = 0.0f, ska = 0.0f;
        for (int i = 0; i < 24; i++) {
            float k = (float)HDZ_PILOTS[i], an = wrap_fast(phi[i] - c0);
            sk += k; sa += an; skk += k * k; ska += k * an;
        }
        g1 = (24.0f * ska - sk * sa) / (24.0f * skk - sk * sk);
        c1 = (sa - g1 * sk) / 24.0f;
#endif
        double c = (double)c0 + (double)c1;
        double g = (double)g0 + (double)g1;

        int good = (coherence >= 0.5f), was_good = (fe->bad == 0);
        fe->bad = good ? 0 : fe->bad + 1;
        uint32_t asks = __atomic_load_n(&fe->prefix_asks, __ATOMIC_RELAXED);
        int pilots_ask = (fe->bad >= 8 && fe->bad % 64 == 8);
        int eq_asks = (asks != fe->asks_seen && fe->sym_in >= 8);
        fe->asks_seen = asks;
        if (pilots_ask || eq_asks) {
            int at = 0; double bwr = 0.0, bwi = 0.0;
            uint64_t base = fe->sym_t >= 8.0 * HDZ_T ? (uint64_t)fe->sym_t - 8u * HDZ_T : 0u;
            if (fe_cp_start(fe, base, 8, &at, &bwr, &bwi, NULL)) {
                int move = (at <= HDZ_T / 2) ? at : (at - HDZ_T);
                if (abs(move) > (pilots_ask ? 8 : HDZ_CP)) {
                    const uint32_t mr = __atomic_load_n(&fe->moves_read, __ATOMIC_RELAXED);
                    uint32_t ref_m = fe->lock_moves > mr ? fe->lock_moves : mr;
                    if (fe->moves - ref_m < MOVES_UNREAD) {
                        fe->sym_t = floor(fe->sym_t) + (double)move;
                        fe_fresh_symbols(fe);
                        eq_reset(fe, 0, 1, ++fe->moves);
                        continue;
                    }
                    fe_unlock(fe);
                    break;
                }
                if (pilots_ask) fe->have_ref = 0;
            }
        }
        if (fe->bad >= HOLD_SYMS) { fe_unlock(fe); break; }

        const double B = wph - g;
        const double A = -wph * (HDZ_N / 2) - c - g * CARRIER(0);
        if (good) {
#if defined(__aarch64__)
            const float32x4_t alpha = vdupq_n_f32(1.0f / 64.0f);
            for (int i = 0; i < 24; i += 4) {
                const float32x4_t ang = vfmaq_n_f32(vdupq_n_f32((float)A), vld1q_f32(g_lay.pil_f + i), (float)B);
                float32x4_t sn, cs;
                sincos_fast_v4(wrap_fast_v4(ang), &sn, &cs);
                const float32x4_t vrv = vld1q_f32(vr + i), viv = vld1q_f32(vi + i);
                const float32x4_t pr = vld1q_f32(fe->pref_r + i), pi = vld1q_f32(fe->pref_i + i);
                const float32x4_t rr = vfmsq_f32(vmulq_f32(vrv, cs), viv, sn);
                const float32x4_t ri = vfmaq_f32(vmulq_f32(vrv, sn), viv, cs);
                vst1q_f32(fe->pref_r + i, vfmaq_f32(pr, vsubq_f32(rr, pr), alpha));
                vst1q_f32(fe->pref_i + i, vfmaq_f32(pi, vsubq_f32(ri, pi), alpha));
            }
#else
            for (int i = 0; i < 24; i++) {
                const int f = g_lay.pil_fft[i];
                const float ang = wrap_fast((float)(A + B * (double)g_lay.pil[i]));
                float sn, cs;
                sincos_fast(ang, &sn, &cs);
                const float rr = in->tr[f] * cs - in->ti[f] * sn;
                const float ri = in->tr[f] * sn + in->ti[f] * cs;
                fe->pref[i].re += (rr - fe->pref[i].re) * (1.0f / 64.0f);
                fe->pref[i].im += (ri - fe->pref[i].im) * (1.0f / 64.0f);
            }
#endif
        }

        if (fe->sym_in > 0 && good && was_good)
            fe->cfo += KF_LOOP * wrap_d(c - fe->last_c - 2.0 * M_PI * (w - fe->last_w) / HDZ_N) / (2.0 * M_PI) * fe->fs / HDZ_T;
        if (good) { fe->last_c = c; fe->last_w = w; }

        double delta = good ? g * HDZ_N / (2.0 * M_PI) : 0.0;
        fe->drift -= KI_LOOP * delta;
        fe->sym_t += HDZ_T + fe->drift - KP_LOOP * delta;

        const uint64_t slot = fe->prod++;
        in->sym = fe->sym_in++;
        in->epoch = fe->epoch;
        in->A = A;
        in->B = B;
        in->dc = (float)(-fe_carrier_hz(fe) / fe->sp);
        in->good = (uint8_t)good;
        eq_msg_t msg = { EQ_SYM, 0, 0, 0, slot };
        eq_send(fe, msg);

        const uint64_t out = (fe->sym_in > (uint64_t)fe->look) ? (fe->sym_in - (uint64_t)fe->look) : 0u;
        const uint64_t frames = __atomic_load_n(&fe->frames, __ATOMIC_RELAXED);
        if (frames != fe->seen_frames) {
            fe->seen_frames = frames;
            fe->last_frame_sym = out ? out - 1u : 0u;
        }
        if (out > fe->last_frame_sym + NO_FRAME_SYM) {
            fe_unlock(fe);
            break;
        }
    }
    eq_flush_wake(fe);
}

hdz_frontend_t *hdz_frontend_create(uint32_t in_hz, double offset_hz, int avg_cycles, hdz_band_t band) {
    layout_init();
    hdz_fft_init();
    void *mem = NULL;
    if (posix_memalign(&mem, 64, sizeof(hdz_frontend_t)) != 0 || !mem) return NULL;
    hdz_frontend_t *fe = (hdz_frontend_t *)mem;
    memset(fe, 0, sizeof *fe);
    pthread_mutex_init(&fe->q_mu, NULL);
    pthread_cond_init(&fe->q_cv, NULL);
    fe->band = band;
    fe->fs = (double)hdz_band_msps(band) * 1e6;
    fe->sp = fe->fs / HDZ_N;
    fe->offset_hz = offset_hz;
    fe->avg = 4 * (avg_cycles < 1 ? 1 : avg_cycles);
    fe->look = fe->avg / 2 - 1;
    fe->evm_acc = -1.0;
    fe->kept.at = PS_NONE;

    if (hdz_resampler_init(&fe->rs, in_hz, offset_hz, band) < 0) { free(fe); return NULL; }
    fe->rs_out_cap = hdz_resampler_capacity(&fe->rs, 4096);
    fe->rs_out     = (hdz_cf_t *)malloc(fe->rs_out_cap * sizeof(hdz_cf_t));
    fe->ring       = (hdz_cf_t *)calloc(RING_SZ, sizeof(hdz_cf_t));
    fe->n_own      = (size_t)fe->look + 1u + EQ_Q;
    fe->own        = (eq_in_t *)calloc(fe->n_own, sizeof(eq_in_t));
    fe->sq         = (hdz_cf_t *)calloc((size_t)fe->avg * 28u, sizeof(hdz_cf_t));
    fe->win_ph     = (uint8_t *)calloc((size_t)fe->avg, 1);
    fe->kinds.came_n = (size_t)fe->look + 3u;
    fe->kinds.came = (came_t *)calloc(fe->kinds.came_n, sizeof(came_t));
    fe->cells      = (uint8_t *)malloc(HDZ_MAX_STREAM);
    if (!fe->rs_out || !fe->ring || !fe->own || !fe->sq || !fe->win_ph || !fe->kinds.came || !fe->cells) {
        hdz_frontend_destroy(fe);
        return NULL;
    }

    fe->vtx_mode.vote.mode = &HDZ_MODE_720P60;
    fe->vtx_mode.told = (band == HDZ_BAND_NARROW) ? &HDZ_MODE_540P60 : NULL;
    fe->shown_mode = vm_mode(&fe->vtx_mode);
    ps_mode(&fe->picture, fe->shown_mode);
    fe->cycle = (1u << fe->shown_mode->long_every) - 1u;
    sk_reset(&fe->kinds);
    hdz_datalink_init(&fe->dl);
    return fe;
}

int hdz_frontend_start_thread(hdz_frontend_t *fe) {
    if (fe->threaded) return 0;
    if (pthread_create(&fe->eq_th, NULL, eq_thread, fe) != 0) return -1;
    fe->threaded = 1;
    return 0;
}

void hdz_frontend_drain(hdz_frontend_t *fe) {
    if (!fe->threaded) return;
    pthread_mutex_lock(&fe->q_mu);
    pthread_cond_broadcast(&fe->q_cv);
    __atomic_store_n(&fe->tr_waits, 1, __ATOMIC_SEQ_CST);
    while (__atomic_load_n(&fe->q_tail, __ATOMIC_SEQ_CST) != fe->q_head) pthread_cond_wait(&fe->q_cv, &fe->q_mu);
    __atomic_store_n(&fe->tr_waits, 0, __ATOMIC_RELAXED);
    pthread_mutex_unlock(&fe->q_mu);
}

void hdz_frontend_destroy(hdz_frontend_t *fe) {
    if (!fe) return;
    if (fe->threaded) {
        pthread_mutex_lock(&fe->q_mu);
        fe->eq_stop = 1;
        pthread_cond_broadcast(&fe->q_cv);
        pthread_mutex_unlock(&fe->q_mu);
        pthread_join(fe->eq_th, NULL);
    }
    pthread_mutex_destroy(&fe->q_mu);
    pthread_cond_destroy(&fe->q_cv);
    hdz_resampler_free(&fe->rs);
    free(fe->rs_out);
    free(fe->ring);
    free(fe->own);
    free(fe->sq);
    free(fe->win_ph);
    free(fe->kinds.came);
    free(fe->cells);
    free(fe);
}

void hdz_frontend_push_resampled(hdz_frontend_t *fe, const hdz_cf_t *y, size_t rem,
                                 hdz_frame_cb_t on_frame, void *ctx) {
    fe->on_frame = on_frame;    /* the equalizer calls it, on its thread when it has one */
    fe->on_ctx = ctx;
    while (rem > 0) {
        /* a couple of symbols at a time, so the FFT reads them from the cache they were just copied into (on the
         * goggles, larger steps left it waiting on memory for most of each symbol) */
        size_t m = rem < 2048u ? rem : 2048u;
        size_t at = (size_t)(fe->ny & RING_MASK);
        size_t first = m < (RING_SZ - at) ? m : (RING_SZ - at);
        memcpy(&fe->ring[at], y, first * sizeof(hdz_cf_t));
        if (m > first) memcpy(fe->ring, y + first, (m - first) * sizeof(hdz_cf_t));
        fe->ny += m; y += m; rem -= m;

        for (;;) {
            if (!fe->locked && !fe_acquire(fe)) break;
            if (fe->locked) {
                const uint64_t t0 = fe_mono_us();
                fe_track(fe);
                fe->track_us += fe_mono_us() - t0;
                if (fe->locked) break;
            }
        }
    }
}

void hdz_frontend_push_iq44_direct(hdz_frontend_t *fe, hdz_resampler_t *rs,
                                   const uint8_t *iq44, size_t rem, unsigned shift,
                                   hdz_frame_cb_t on_frame, void *ctx) {
    fe->on_frame = on_frame;
    fe->on_ctx = ctx;
    while (rem > 0) {
        const size_t at = (size_t)(fe->ny & RING_MASK);
        size_t m = rem < 2048u ? rem : 2048u;
        if (RING_SZ - at < m) m = RING_SZ - at;
        const size_t got = hdz_resampler_process_iq44(rs, iq44, m, shift, &fe->ring[at]);
        fe->ny += got;
        iq44 += m;
        rem -= m;

        for (;;) {
            if (!fe->locked && !fe_acquire(fe)) break;
            if (fe->locked) {
                const uint64_t t0 = fe_mono_us();
                fe_track(fe);
                fe->track_us += fe_mono_us() - t0;
                if (fe->locked) break;
            }
        }
    }
}

void hdz_frontend_push(hdz_frontend_t *fe, const int16_t *iq, size_t pairs,
                       hdz_frame_cb_t on_frame, void *ctx) {
    while (pairs > 0) {
        size_t n = pairs < 4096u ? pairs : 4096u;
        size_t got = hdz_resampler_process(&fe->rs, iq, n, fe->rs_out);
        iq += 2 * n;
        pairs -= n;
        hdz_frontend_push_resampled(fe, fe->rs_out, got, on_frame, ctx);
    }
}

void hdz_frontend_status(const hdz_frontend_t *fe, hdz_status_t *out) {
    out->locked     = fe->locked;
    out->conj       = fe->conj;
    out->acq_d      = fe->acq_d;
    out->acq_cp     = fe->acq_cp;
    out->acq_hole   = fe->acq_hole;
    out->acq_pil    = fe->acq_pil;
    out->carrier_hz = fe_carrier_hz(fe);
    out->clock_ppm  = fe->drift / HDZ_T * 1e6;
    out->evm_db     = fe->evm_acc >= 0.0 ? 10.0 * log10(fe->evm_acc) : 0.0;
    out->frames     = fe->frames;
    out->dropped    = fe->dropped;
    out->held       = fe->held;
    out->snr_db     = (fe->locked && fe->signal > 0.0f && fe->noise > 0.0f)
                    ? 10.0f * log10f(fe->signal / fe->noise) : 0.0f;
    out->mode       = fe->shown_mode;
    out->track_us   = fe->track_us;
    out->eq_us      = __atomic_load_n(&fe->eq_us, __ATOMIC_RELAXED);
    out->wait_us    = fe->wait_us;
}

const hdz_osd_t *hdz_frontend_osd(const hdz_frontend_t *fe) {
    return &fe->dl.osd;
}
