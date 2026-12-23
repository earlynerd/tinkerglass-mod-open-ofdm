/* SPDX-License-Identifier: GPL-2.0-or-later */
/* OpenOFDM data link (Viterbi + CRC8 + MSP DisplayPort OSD, ported from fpvDROID native/dsp/hdz/datalink.cpp). */
#include "ofdm_datalink.h"
#include "ofdm_tables.h"
#include <string.h>
#if defined(__aarch64__)
#include <arm_neon.h>
#endif

static float   g_eu[2][64], g_ev[2][64];
static uint8_t g_crc8[256];
static int     g_code_ready = 0;

static const uint8_t DL_SYNC[6] = { 1, 0, 0, 1, 1, 1 };

static void code_init(void) {
    if (g_code_ready) return;
    for (int s = 0; s < 64; s++) {
        for (int hi = 0; hi < 2; hi++) {
            int reg = (((s >> 1) | (hi ? 32 : 0)) << 1) | (s & 1);
            g_eu[hi][s] = __builtin_parity((unsigned)(reg & 0x6d)) ? 1.0f : -1.0f;
            g_ev[hi][s] = __builtin_parity((unsigned)(reg & 0x4f)) ? 1.0f : -1.0f;
        }
    }
    for (int i = 0; i < 256; i++) {
        int c = i;
        for (int k = 0; k < 8; k++) c = (c & 0x80) ? (((c << 1) ^ 0xD5) & 0xFF) : ((c << 1) & 0xFF);
        g_crc8[i] = (uint8_t)c;
    }
    g_code_ready = 1;
}

void ofdm_datalink_init(ofdm_datalink_t *dl) {
    code_init();
    memset(dl, 0, sizeof *dl);
    ofdm_datalink_reset(dl);
}

void ofdm_datalink_reset(ofdm_datalink_t *dl) {
    memset(dl->pm, 0, sizeof dl->pm);
    dl->n = 0;
    dl->synced = 0;
    dl->nb = 0;
    dl->fill = 0;
    dl->bad_sync = 0;
    dl->nbuf = 0;
    dl->osd.status_repeats = 0;
}

static void dl_packet(ofdm_datalink_t *dl, uint8_t type, const uint8_t *d, int n) {
    if (type == 0xFF) {
        if (n == 15) {
            if (dl->osd.have_status && dl->osd.status[0] == d[0]) {
                if (dl->osd.status_repeats < 1000u) dl->osd.status_repeats++;
            } else {
                dl->osd.status_repeats = 1;
            }
            memcpy(dl->osd.status, d, 15);
            dl->osd.have_status = 1;
        }
        return;
    }
    int res = (type >> 5) & 3, row = type & 31;
    int hd = (res == 1 || res == 3);
    int in_cols = res == 1 ? 50 : res == 3 ? 53 : 30;
    int in_rows = res == 1 ? 18 : res == 3 ? 20 : 16;
    int text = hd ? 7 : 8;
    int cols = res == 3 ? 53 : 50;
    int rows = res == 3 ? 20 : 18;
    if ((type >> 7) || row >= in_rows || n < text) return;
    int on = 0;
    for (int c = 0; c < in_cols; c++) on += (d[c >> 3] >> (c & 7)) & 1;
    if (text + on > n) return;
    uint32_t loc = res == 0 ? ((uint32_t)d[4] | ((uint32_t)d[5] << 8) | ((uint32_t)d[6] << 16) | ((uint32_t)d[7] << 24)) : 0u;
    uint16_t line[OFDM_OSD_COLS];
    memset(line, 0, sizeof line);
    for (int c = 0, k = 0, w = 0; c < in_cols; c++) {
        uint16_t ch = 0;
        if ((d[c >> 3] >> (c & 7)) & 1) {
            int at = text + on + (k >> 3);
            ch = (uint16_t)(d[text + k] + ((at < n && ((d[at] >> (k & 7)) & 1)) ? 256 : 0));
            k++;
        }
        if (res == 0) {
            if ((loc >> c) & 1u) w = (c * 427) >> 8;
            line[w] = ch;
            w = (w + 1 < 50) ? w + 1 : 0;
        } else {
            line[res == 2 ? c + 10 : c] = ch;
        }
    }
    int to = res == 2 ? row + 1 : row;
    if (dl->osd.cols != cols || dl->osd.rows != rows) {
        memset(dl->osd.cell, 0, sizeof dl->osd.cell);
        dl->osd.cols = cols;
        dl->osd.rows = rows;
        dl->osd.serial++;
    }
    if (memcmp(dl->osd.cell[to], line, sizeof line) != 0) {
        memcpy(dl->osd.cell[to], line, sizeof line);
        dl->osd.serial++;
    }
}

static void dl_drop(ofdm_datalink_t *dl, int k) {
    dl->nbuf -= k;
    if (dl->nbuf > 0) memmove(dl->buf, dl->buf + k, (size_t)dl->nbuf);
}

static void dl_byte(ofdm_datalink_t *dl, uint8_t v) {
    if (dl->nbuf >= (int)sizeof(dl->buf)) dl_drop(dl, 1);
    dl->buf[dl->nbuf++] = v;
    for (;;) {
        if (dl->nbuf && dl->buf[0] != 0x56) { dl_drop(dl, 1); continue; }
        if (dl->nbuf >= 2 && dl->buf[1] != 0x80) { dl_drop(dl, 1); continue; }
        if (dl->nbuf < 4) return;
        int len = dl->buf[3], all = len + 6;
        if (all > 74) { dl->osd.bad++; dl_drop(dl, 2); continue; }
        if (dl->nbuf < all) return;
        uint8_t c0 = 0, c1 = 0;
        for (int i = 0; i < all - 2; i++) {
            c0 ^= dl->buf[i];
            c1 = g_crc8[c1 ^ dl->buf[i]];
        }
        if (c0 != dl->buf[all - 2] || c1 != dl->buf[all - 1]) {
            dl->osd.bad++;
            dl_drop(dl, 2);
            continue;
        }
        dl->osd.packets++;
        dl_packet(dl, dl->buf[2], dl->buf + 4, len);
        dl_drop(dl, all);
    }
}

static void dl_block(ofdm_datalink_t *dl) {
    int place = dl->place;
    dl->place = (place + 1) % 8;
    /* Tolerate 1 bit error in the 6-bit block sync word (payload integrity is guarded by XOR + CRC-8),
     * and require 8 consecutive failed sync words before dropping lock (bridges brief snow bursts). */
    int err = 0;
    for (int i = 0; i < 6; i++) {
        if (dl->blk[2 + i] != (DL_SYNC[i] ^ (uint8_t)(place == 0))) err++;
    }
    if (err > 1) {
        if (++dl->bad_sync >= 8) dl->synced = 0;
        return;
    }
    if (err == 0) dl->bad_sync = 0;
    if (!(dl->blk[0] && dl->blk[1])) return; /* idle */
    const uint8_t *idle = OFDM_DL_IDLE[place];
    uint8_t pay[120];
    for (int i = 0; i < 120; i++)
        pay[i] = dl->blk[8 + i] ^ ((idle[1 + i / 8] >> (7 - i % 8)) & 1);
    for (int d = 0; d < 15; d++) {
        int v = 0;
        for (int i = 0; i < 8; i++) v = (v << 1) | pay[OFDM_DL_PERM[8 * d + i]];
        dl_byte(dl, (uint8_t)v);
    }
}

static void dl_bit(ofdm_datalink_t *dl, uint8_t b) {
    if (dl->synced) {
        dl->blk[dl->fill++] = b ^ (uint8_t)dl->pol;
        if (dl->fill == 128) { dl_block(dl); dl->fill = 0; }
        return;
    }
    dl->ring[dl->nb++ % 1024] = b;
    if (dl->nb < 1024) return;
    /* Optimal O(48) Hamming match across all 8 superframe phases x 2 polarities:
     * allow <= 2 bit errors across the 48 sync bits (<1e-10 FAR, ~6.6x better acquisition in snow). */
    int sum_hit = 0, min_hit = 7, max_hit = -1, min_j = 0, max_j = 0;
    for (int j = 0; j < 8; j++) {
        uint64_t at = dl->nb - 1024 + (uint64_t)(128 * j + 2);
        int hit = 0;
        for (int i = 0; i < 6; i++) {
            if (dl->ring[(at + (uint64_t)i) % 1024] == DL_SYNC[i]) hit++;
        }
        sum_hit += hit;
        if (hit < min_hit) { min_hit = hit; min_j = j; }
        if (hit > max_hit) { max_hit = hit; max_j = j; }
    }
    const int err0 = (48 - sum_hit) + 2 * min_hit - 6; /* pol=0: 7x DL_SYNC + 1x ~DL_SYNC at min_j */
    const int err1 = sum_hit + 6 - 2 * max_hit;        /* pol=1: 7x ~DL_SYNC + 1x DL_SYNC at max_j */
    int pol, odd, best_err;
    if (err0 <= err1) { pol = 0; odd = min_j; best_err = err0; }
    else              { pol = 1; odd = max_j; best_err = err1; }
    if (best_err > 2) return;
    dl->pol = pol;
    dl->synced = 1;
    dl->fill = 0;
    dl->bad_sync = 0;
    dl->nb = 0;
    dl->place = (8 - odd) % 8;
}

static void dl_cell(ofdm_datalink_t *dl, float su, float sv) {
    float nm[64];
    uint64_t dec = 0;
#if defined(__aarch64__)
    const float32x4_t vsu = vdupq_n_f32(su), vsv = vdupq_n_f32(sv);
    const uint32x4_t bit4 = { 1u, 2u, 4u, 8u };
    for (int b = 0; b < 32; b += 4) {
        const float32x4_t p0 = vld1q_f32(&dl->pm[b]), p1 = vld1q_f32(&dl->pm[b + 32]);
        const float32x4_t p0_lo = vzip1q_f32(p0, p0), p0_hi = vzip2q_f32(p0, p0);
        const float32x4_t p1_lo = vzip1q_f32(p1, p1), p1_hi = vzip2q_f32(p1, p1);
        const int s0 = 2 * b, s1 = s0 + 4;
        const float32x4_t m0_0 = vfmaq_f32(vfmaq_f32(p0_lo, vsu, vld1q_f32(&g_eu[0][s0])), vsv, vld1q_f32(&g_ev[0][s0]));
        const float32x4_t m1_0 = vfmaq_f32(vfmaq_f32(p1_lo, vsu, vld1q_f32(&g_eu[1][s0])), vsv, vld1q_f32(&g_ev[1][s0]));
        vst1q_f32(&nm[s0], vmaxq_f32(m0_0, m1_0));
        dec |= (uint64_t)vaddvq_u32(vandq_u32(vcgtq_f32(m1_0, m0_0), bit4)) << s0;
        const float32x4_t m0_1 = vfmaq_f32(vfmaq_f32(p0_hi, vsu, vld1q_f32(&g_eu[0][s1])), vsv, vld1q_f32(&g_ev[0][s1]));
        const float32x4_t m1_1 = vfmaq_f32(vfmaq_f32(p1_hi, vsu, vld1q_f32(&g_eu[1][s1])), vsv, vld1q_f32(&g_ev[1][s1]));
        vst1q_f32(&nm[s1], vmaxq_f32(m0_1, m1_1));
        dec |= (uint64_t)vaddvq_u32(vandq_u32(vcgtq_f32(m1_1, m0_1), bit4)) << s1;
    }
#else
    for (int s = 0; s < 64; s++) {
        float m0 = dl->pm[s >> 1] + su * g_eu[0][s] + sv * g_ev[0][s];
        float m1 = dl->pm[(s >> 1) | 32] + su * g_eu[1][s] + sv * g_ev[1][s];
        nm[s] = m1 > m0 ? m1 : m0;
        if (m1 > m0) dec |= (1ULL << s);
    }
#endif
    memcpy(dl->pm, nm, sizeof nm);
    dl->hist[dl->n % OFDM_DL_HIST] = dec;
    dl->n++;
    if (dl->n < 128 + OFDM_DL_LAG || (dl->n - OFDM_DL_LAG) % 128 != 0) return;

    int best = 0;
    for (int s = 1; s < 64; s++) if (dl->pm[s] > dl->pm[best]) best = s;
    float top = dl->pm[best];
    for (int s = 0; s < 64; s++) dl->pm[s] -= top;

    uint8_t out[128 + OFDM_DL_LAG];
    int s = best;
    for (int i = 0; i < 128 + OFDM_DL_LAG; i++) {
        out[128 + OFDM_DL_LAG - 1 - i] = (uint8_t)(s & 1);
        uint64_t h = dl->hist[(dl->n - 1 - (uint64_t)i) % OFDM_DL_HIST];
        s = (s >> 1) | (((h >> s) & 1ULL) ? 32 : 0);
    }
    for (int i = 0; i < 128; i++) dl_bit(dl, out[i]);
}

void ofdm_datalink_push(ofdm_datalink_t *dl, const ofdm_cf_t c[3]) {
    for (int i = 0; i < 3; i++) dl_cell(dl, c[i].im, c[i].re);
}
