/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * ofdm_tx.h — Self-contained synthetic OpenOFDM 1024-pt OFDM color-bar transmitter for host E2E tests.
 *
 * Uses only this repository's view/ofdm_{mode,tables}.h definitions so host verification runs
 * with zero external repository checkout.
 */
#ifndef TEST_OFDM_TX_H
#define TEST_OFDM_TX_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

extern "C" {
#include "ofdm_mode.h"
#include "ofdm_tables.h"
}

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace ofdm_tx {

struct Options {
    const ofdm_mode_t *mode = &OFDM_MODE_720P60;
    double             offset_hz = 0.0;
    uint8_t            status = 0x99;
    double             out_rate_hz = 40000000.0;
    double             amplitude = 2000.0; /* RMS output scale in int16 LSB */
    bool               real_sequences = false; /* true: HDZero 0x2b1u comb LFSR + SEQ_SYNC/SEQ_FILL headers */
};

class Transmitter {
public:
    explicit Transmitter(const Options &opt) : opt_(opt) {
        init_fft();
        init_layout();
        build_color_bars();
        build_dl_crc();
        build_sinc_lut();
        fs_ofdm_ = double(ofdm_band_msps(opt_.mode->band)) * 1e6;
        step_ = fs_ofdm_ / opt_.out_rate_hz;
        nco_step_ = 2.0 * M_PI * opt_.offset_hz / opt_.out_rate_hz;
        /* Seed the resampling history with 2 full symbols before output index 0 */
        hist_.assign(2 * SINC_HALF, {0.0f, 0.0f});
        while (hist_.size() < size_t(4 * OFDM_T)) append_symbol();
        pos_ = double(SINC_HALF);
    }

    /* Generate `n_pairs` interleaved int16 I/Q samples at `opt.out_rate_hz`. */
    void next(int16_t *iq_out, void * /*unused*/, size_t n_pairs) {
        const size_t need_tail = size_t(SINC_HALF + 2);
        for (size_t i = 0; i < n_pairs; i++) {
            const size_t idx = size_t(pos_);
            if (idx + need_tail >= hist_.size()) {
                /* Compact consumed history while preserving SINC_HALF lookbehind */
                if (idx > size_t(4 * OFDM_T)) {
                    const size_t drop = idx - size_t(SINC_HALF);
                    hist_.erase(hist_.begin(), hist_.begin() + ptrdiff_t(drop));
                    pos_ -= double(drop);
                }
                while (size_t(pos_) + need_tail >= hist_.size()) append_symbol();
            }
            const size_t k0 = size_t(pos_);
            const double frac = pos_ - double(k0);
            int ph = int(std::lround(frac * double(SINC_PHASES)));
            size_t base = k0;
            if (ph >= SINC_PHASES) { ph = 0; base++; }
            const float *t = &sinc_lut_[size_t(ph) * SINC_TAPS];
            float re = 0.0f, im = 0.0f;
            const size_t start = base - size_t(SINC_HALF - 1);
            for (int tap = 0; tap < SINC_TAPS; tap++) {
                const float w = t[tap];
                re += hist_[start + size_t(tap)].re * w;
                im += hist_[start + size_t(tap)].im * w;
            }
            if (nco_step_ != 0.0) {
                const float cs = float(std::cos(nco_phase_));
                const float sn = float(std::sin(nco_phase_));
                const float r2 = re * cs - im * sn;
                const float i2 = re * sn + im * cs;
                re = r2;
                im = i2;
                nco_phase_ += nco_step_;
                if (nco_phase_ > M_PI) nco_phase_ -= 2.0 * M_PI;
                else if (nco_phase_ < -M_PI) nco_phase_ += 2.0 * M_PI;
            }
            const long qi = std::lround(double(re) * out_scale_);
            const long qq = std::lround(double(im) * out_scale_);
            iq_out[2 * i + 0] = int16_t(std::clamp(qi, -32767L, 32767L));
            iq_out[2 * i + 1] = int16_t(std::clamp(qq, -32767L, 32767L));
            pos_ += step_;
        }
    }

private:
    struct Cf { float re, im; };

    static constexpr int BIN_OFF     = 513;
    static constexpr int SINC_HALF   = 16;
    static constexpr int SINC_TAPS   = 2 * SINC_HALF;
    static constexpr int SINC_PHASES = 128;

    Options opt_;
    double  fs_ofdm_   = 27e6;
    double  step_      = 27.0 / 40.0;
    double  pos_       = 0.0;
    double  nco_phase_ = 0.0;
    double  nco_step_  = 0.0;
    double  out_scale_ = 2000.0;

    /* Layout mirrors view/ofdm_frontend.c */
    uint16_t fft_rev_[OFDM_N] = {};
    float    fft_wr_[OFDM_N / 2] = {};
    float    fft_wi_[OFDM_N / 2] = {};
    int      comb_[112] = {};
    uint8_t  gx_[4][OFDM_N] = {};
    uint16_t cell_j_[4][OFDM_N] = {};
    int      n_cell_[4] = {};

    /* Pre-encoded 8-bar frame cell stream */
    std::vector<uint8_t> frame_cells_;

    /* Frame / symbol state */
    uint64_t sym_total_  = 0;
    int      frame_idx_  = 0;
    int      sym_in_frm_ = 0;
    size_t   cell_pos_   = 0;
    uint32_t prng_       = 0x12345678u;

    /* Data-link convolutional encoder + packetizer state */
    uint8_t crc8_[256] = {};
    int     dl_place_  = 0;
    int     dl_bit_at_ = 128;
    uint8_t dl_blk_[128] = {};
    uint8_t dl_conv_st_  = 0;
    size_t  dl_pkt_pos_  = 0;
    uint8_t dl_pkt_[21]  = {};

    /* Windowed-sinc LUT and baseband history */
    std::vector<float> sinc_lut_;
    std::vector<Cf>    hist_;

    uint32_t xorshift() {
        uint32_t x = prng_;
        x ^= x << 13; x ^= x >> 17; x ^= x << 5;
        prng_ = x;
        return x;
    }

    void init_fft() {
        for (int i = 0; i < OFDM_N; i++) {
            int r = 0, x = i;
            for (int b = 0; b < 10; b++) { r = (r << 1) | (x & 1); x >>= 1; }
            fft_rev_[i] = uint16_t(r);
        }
        for (int k = 0; k < OFDM_N / 2; k++) {
            const double ang = -2.0 * M_PI * double(k) / double(OFDM_N);
            fft_wr_[k] = float(std::cos(ang));
            fft_wi_[k] = float(std::sin(ang));
        }
    }

    void fft1024(const float *xr, const float *xi, float *yr, float *yi) const {
        for (int i = 0; i < OFDM_N; i++) {
            const int r = fft_rev_[i];
            yr[r] = xr[i];
            yi[r] = xi[i];
        }
        for (int len = 2; len <= OFDM_N; len <<= 1) {
            const int half = len >> 1;
            const int step = OFDM_N / len;
            for (int i = 0; i < OFDM_N; i += len) {
                for (int j = 0; j < half; j++) {
                    const float wr = fft_wr_[j * step], wi = fft_wi_[j * step];
                    const float ur = yr[i + j], ui = yi[i + j];
                    const float vr = yr[i + j + half] * wr - yi[i + j + half] * wi;
                    const float vi = yr[i + j + half] * wi + yi[i + j + half] * wr;
                    yr[i + j] = ur + vr;
                    yi[i + j] = ui + vi;
                    yr[i + j + half] = ur - vr;
                    yi[i + j + half] = ui - vi;
                }
            }
        }
    }

    void init_layout() {
        int nc = 0;
        for (int j = 0; j < OFDM_N; j++) {
            const int k = j - BIN_OFF;
            if (std::abs(k) <= 444 && (((k % 8) + 8) % 8) == 4) comb_[nc++] = j;
        }
        for (int ph = 0; ph < 4; ph++) {
            n_cell_[ph] = 0;
            for (int j = OFDM_N - 1; j >= 0; j--) {
                const int fi = OFDM_XOR_PATTERN[ph][j] >> 2;
                const int fq = OFDM_XOR_PATTERN[ph][j] & 3;
                gx_[ph][j] = uint8_t((fi >= 2) | ((fq >= 2) << 1)
                                   | ((fi == 0 || fi == 3) << 2)
                                   | ((fq == 0 || fq == 3) << 3));
                const int k = j - BIN_OFF;
                if (OFDM_DATA_CELL[ph][j] && std::abs(k) <= 444)
                    cell_j_[ph][n_cell_[ph]++] = uint16_t(j);
            }
        }
    }

    static void pack_bits_to_cells(const uint8_t *bits, int n_cells, uint8_t *out) {
        for (int c = 0; c < n_cells; c++) {
            const uint8_t b0 = bits[2 * c + 0];
            const uint8_t b1 = bits[2 * c + 1];
            const uint8_t b2 = bits[2 * n_cells + 2 * c + 0];
            const uint8_t b3 = bits[2 * n_cells + 2 * c + 1];
            out[c] = uint8_t(b0 | (b1 << 1) | (b2 << 2) | (b3 << 3));
        }
    }

    static void put_bits(uint8_t *bits, int pos, int width, uint32_t val) {
        for (int i = 0; i < width; i++)
            bits[pos + i] = uint8_t((val >> (width - 1 - i)) & 1u);
    }

    /* Encode a flat DC-only 8x8 luma block (code 40 = {L=8, w=0}, Y in [-128..+127]). */
    void encode_luma_dc(float y_centered, int n_cells, uint8_t *out) {
        uint8_t bits[128] = {};
        const int neg = y_centered < 0.0f ? 1 : 0;
        const int mag = std::clamp(int(std::lround(std::fabs(y_centered) * 1.5f)), 0, 255);
        put_bits(bits, 0, 6, 40u); /* OFDM_LUMA_TAB[40] = {L=8, w=0} */
        /* w4(3)=0, c8(4)=0, w12(3)=0, w16(3)=0, w24(2)=0 -> bits 6..20 stay 0 */
        bits[21] = uint8_t(neg);   /* DC sign */
        /* bits 22..24 = AC[1..3] signs (0) */
        put_bits(bits, 25, 8, uint32_t(mag));
        pack_bits_to_cells(bits, n_cells, out);
    }

    /* Encode a flat DC-only 16x8 chroma block (code 22 = {L=6, w=0}, C in [-128..+127]). */
    void encode_chroma_dc(float c_centered, int n_cells, uint8_t *out) {
        uint8_t bits[128] = {};
        const int neg = c_centered < 0.0f ? 1 : 0;
        const int mag = std::clamp(int(std::lround(std::fabs(c_centered) / (256.0f * 127.0f / 15360.0f))), 0, 63);
        put_bits(bits, 0, 5, 22u); /* OFDM_LUMA_TAB[22] = {L=6, w=0} */
        /* w4(3)=0, w8(2)=0 -> bits 5..9 stay 0 */
        bits[10] = uint8_t(neg);   /* DC sign */
        /* bits 11..13 = AC[1..3] signs (0) */
        put_bits(bits, 14, 6, uint32_t(mag));
        pack_bits_to_cells(bits, n_cells, out);
    }

    void build_color_bars() {
        static const float kBars[8][3] = {
            {191.0f, 191.0f, 191.0f}, {191.0f, 191.0f,   0.0f},
            {  0.0f, 191.0f, 191.0f}, {  0.0f, 191.0f,   0.0f},
            {191.0f,   0.0f, 191.0f}, {191.0f,   0.0f,   0.0f},
            {  0.0f,   0.0f, 191.0f}, {  0.0f,   0.0f,   0.0f},
        };
        const ofdm_mode_t *m = opt_.mode;
        const int lc = m->unit.luma, cc = m->unit.chroma;
        const int uc = ofdm_unit_cells(m->unit);
        const size_t rc = ofdm_mode_row_cells(m);
        frame_cells_.assign(ofdm_mode_stream(m), 0u);

        auto rgb_to_y = [](int b) {
            return 0.299f * kBars[b][0] + 0.587f * kBars[b][1] + 0.114f * kBars[b][2] - 128.0f;
        };
        auto rgb_to_cb = [](int b) {
            return -0.168736f * kBars[b][0] - 0.331264f * kBars[b][1] + 0.500000f * kBars[b][2];
        };
        auto rgb_to_cr = [](int b) {
            return  0.500000f * kBars[b][0] - 0.418688f * kBars[b][1] - 0.081312f * kBars[b][2];
        };
        for (int r = 0; r < m->rows; r++) {
            uint8_t *row_dst = &frame_cells_[size_t(r) * rc];
            for (int u = 0; u < m->units; u++) {
                const int x0 = u * 16;
                const int b0 = std::clamp((x0 + 4) * 8 / m->w, 0, 7);
                const int b1 = std::clamp((x0 + 12) * 8 / m->w, 0, 7);
                uint8_t *dst = row_dst + size_t(u) * size_t(uc);
                encode_luma_dc(rgb_to_y(b0), lc, dst);
                encode_luma_dc(rgb_to_y(b1), lc, dst + lc);
                encode_chroma_dc(0.5f * (rgb_to_cb(b0) + rgb_to_cb(b1)), cc, dst + 2 * lc);
                encode_chroma_dc(0.5f * (rgb_to_cr(b0) + rgb_to_cr(b1)), cc, dst + 2 * lc + cc);
            }
        }
    }

    void build_dl_crc() {
        for (int i = 0; i < 256; i++) {
            int c = i;
            for (int k = 0; k < 8; k++) c = (c & 0x80) ? (((c << 1) ^ 0xD5) & 0xFF) : ((c << 1) & 0xFF);
            crc8_[i] = uint8_t(c);
        }
        /* Build 21-byte VTX status packet (type 0xFF, len 15) */
        std::memset(dl_pkt_, 0, sizeof dl_pkt_);
        dl_pkt_[0] = 0x56;
        dl_pkt_[1] = 0x80;
        dl_pkt_[2] = 0xFF;
        dl_pkt_[3] = 15;
        dl_pkt_[4] = opt_.status;
        uint8_t c0 = 0, c1 = 0;
        for (int i = 0; i < 19; i++) {
            c0 ^= dl_pkt_[i];
            c1 = crc8_[c1 ^ dl_pkt_[i]];
        }
        dl_pkt_[19] = c0;
        dl_pkt_[20] = c1;
    }

    void build_sinc_lut() {
        sinc_lut_.resize(size_t(SINC_PHASES) * size_t(SINC_TAPS));
        for (int ph = 0; ph < SINC_PHASES; ph++) {
            const double frac = double(ph) / double(SINC_PHASES);
            double sum = 0.0;
            for (int k = 0; k < SINC_TAPS; k++) {
                const double x = double(k - (SINC_HALF - 1)) - frac;
                const double s = (std::fabs(x) < 1e-9) ? 1.0 : std::sin(M_PI * x) / (M_PI * x);
                const double u = M_PI * (x + double(SINC_HALF)) / double(SINC_HALF);
                const double w = 0.35875 - 0.48829 * std::cos(u) + 0.14128 * std::cos(2.0 * u) - 0.01168 * std::cos(3.0 * u);
                const double v = s * w;
                sinc_lut_[size_t(ph) * SINC_TAPS + size_t(k)] = float(v);
                sum += v;
            }
            for (int k = 0; k < SINC_TAPS; k++)
                sinc_lut_[size_t(ph) * SINC_TAPS + size_t(k)] = float(double(sinc_lut_[size_t(ph) * SINC_TAPS + size_t(k)]) / sum);
        }
    }

    void refill_dl_block() {
        static const uint8_t kSync[6] = {1, 0, 0, 1, 1, 1};
        const int place = dl_place_;
        dl_place_ = (dl_place_ + 1) % 8;
        dl_blk_[0] = 1;
        dl_blk_[1] = 1;
        for (int i = 0; i < 6; i++)
            dl_blk_[2 + i] = uint8_t(kSync[i] ^ uint8_t(place == 0));
        uint8_t bytes[15];
        for (int d = 0; d < 15; d++) {
            bytes[d] = dl_pkt_[dl_pkt_pos_];
            dl_pkt_pos_ = (dl_pkt_pos_ + 1) % sizeof(dl_pkt_);
        }
        uint8_t pay[120] = {};
        for (int d = 0; d < 15; d++)
            for (int i = 0; i < 8; i++)
                pay[OFDM_DL_PERM[8 * d + i]] = uint8_t((bytes[d] >> (7 - i)) & 1u);
        const uint8_t *idle = OFDM_DL_IDLE[place];
        for (int i = 0; i < 120; i++)
            dl_blk_[8 + i] = uint8_t(pay[i] ^ ((idle[1 + i / 8] >> (7 - i % 8)) & 1u));
        dl_bit_at_ = 0;
    }

    Cf next_dl_cell() {
        if (dl_bit_at_ >= 128) refill_dl_block();
        const uint8_t b = dl_blk_[dl_bit_at_++];
        const unsigned reg = (unsigned(dl_conv_st_) << 1) | b;
        dl_conv_st_ = uint8_t(reg & 63u);
        const float u = __builtin_parity(reg & 0x6du) ? 0.707107f : -0.707107f; /* im -> su */
        const float v = __builtin_parity(reg & 0x4fu) ? 0.707107f : -0.707107f; /* re -> sv */
        return {v, u};
    }

    void append_symbol() {
        float xr[OFDM_N] = {}, xi[OFDM_N] = {};
        float tr[OFDM_N], ti[OFDM_N];

        const int ph = int((4u - (sym_total_ & 3u)) & 3u);
        const ofdm_mode_t *m = opt_.mode;
        const int is_special = (sym_in_frm_ >= 3 && sym_in_frm_ < m->picture_from);
        const int is_picture = (sym_in_frm_ >= m->picture_from);

        /* 1. Data cells */
        if (is_special || (opt_.real_sequences && (sym_in_frm_ == 0 || sym_in_frm_ == 1))) {
            static const uint32_t kSeqNeg[2][28] = {
                { 0x7faf0a14u, 0x9363d294u, 0x2b073e69u, 0x1162841du, 0x1b3372a0u, 0x11260c0du, 0xd3b373a3u,
                  0xeddae0c0u, 0x69d7cbd7u, 0x1b77dab4u, 0x076ac187u, 0x64c8d0a0u, 0x84090303u, 0xdd1beec9u,
                  0x956b870eu, 0x54ec9c69u, 0x844d8b03u, 0x975fefdau, 0x79976bc3u, 0xee98241du, 0x72e0b177u,
                  0xf9f2e59au, 0x163861d7u, 0x7debe689u, 0x59e78f1eu, 0xe8906087u, 0x0d0a1377u, 0x0055ea84u },
                { 0x18102264u, 0xf9fbdd99u, 0x8d20e978u, 0x040a9d12u, 0x872effc7u, 0xa54ab7c7u, 0x78d3bfd7u,
                  0x91bb562cu, 0x0cb9db1cu, 0xf37edf16u, 0x44a95838u, 0xeb7efd72u, 0xbd5285a1u, 0x1a7c140au,
                  0xb95818b3u, 0xe160ebddu, 0x1c12af74u, 0x99b3441au, 0x9db9f958u, 0x951a9f16u, 0x7ec7264eu,
                  0xd1a3c72eu, 0x95b9db3cu, 0x6ce1428fu, 0xf3e7cf36u, 0xd5a95a3cu, 0x128624ebu, 0x00abf548u }
            };
            const int seq_id = (sym_in_frm_ == 3) ? 1 : 0;
            /* Special/header symbols: BPSK on axes (or deterministic SEQ_SYNC / SEQ_FILL on real axis) */
            for (int i = 0; i < n_cell_[ph]; i++) {
                const int j = cell_j_[ph][i];
                const int f = (j + OFDM_N / 2) & (OFDM_N - 1);
                if (opt_.real_sequences) {
                    const int idx = (j - BIN_OFF) + 444;
                    const float s = ((kSeqNeg[seq_id][idx >> 5] >> (idx & 31)) & 1u) ? -1.0f : 1.0f;
                    xr[f] = s;
                    xi[f] = 0.0f;
                } else {
                    const uint32_t r = xorshift();
                    const float s = (r & 1u) ? 1.0f : -1.0f;
                    if (r & 2u) { xr[f] = s; xi[f] = 0.0f; }
                    else        { xr[f] = 0.0f; xi[f] = s; }
                }
            }
        } else {
            /* Picture (or 3-symbol frame-start filler) 16-QAM cells */
            for (int i = 0; i < n_cell_[ph]; i++) {
                const int j = cell_j_[ph][i];
                const int f = (j + OFDM_N / 2) & (OFDM_N - 1);
                uint8_t cell;
                if (is_picture && cell_pos_ < frame_cells_.size())
                    cell = frame_cells_[cell_pos_++];
                else
                    cell = uint8_t(xorshift() & 0x0fu);
                const uint8_t qc = uint8_t((cell ^ gx_[ph][j]) & 0x0fu);
                const float ar = (qc & 4u) ? 0.89442719f : 0.44721360f;
                const float ai = (qc & 8u) ? 0.89442719f : 0.44721360f;
                xr[f] = (qc & 1u) ? ar : -ar;
                xi[f] = (qc & 2u) ? ai : -ai;
            }
        }

        /* 2. Scattered comb pilots for phase `ph` (boosted BPSK -> phase detection & channel EQ);
         * skip the DC hole k in [-8..+3] (notably k = -4) so the hole stays clean. */
        static const uint32_t kCombNeg[4] = { 0x8f7655e0u, 0x7217494du, 0xbdc95d85u, 0x0000cb9cu };
        for (int n = ph; n < 112; n += 4) {
            const int j = comb_[n];
            const int k = j - BIN_OFF;
            if (k >= -8 && k <= 3) continue;
            const int f = (j + OFDM_N / 2) & (OFDM_N - 1);
            const float sg = opt_.real_sequences
                           ? (((kCombNeg[n >> 5] >> (n & 31)) & 1u) ? -1.0f : 1.0f)
                           : 1.0f;
            xr[f] = 1.33f * sg;
            xi[f] = 0.0f;
        }

        /* 3. Continual pilots (24 carriers with fixed signs) */
        for (int i = 0; i < 24; i++) {
            const int j = OFDM_PILOTS[i] + BIN_OFF;
            const int f = (j + OFDM_N / 2) & (OFDM_N - 1);
            xr[f] = float(OFDM_PILOT_SIGNS[i]) * 1.33f;
            xi[f] = 0.0f;
        }

        /* 4. Data-link carriers K = -9, -10, -11 */
        for (int i = 0; i < 3; i++) {
            const int j = (-9 - i) + BIN_OFF;
            const int f = (j + OFDM_N / 2) & (OFDM_N - 1);
            const Cf d = next_dl_cell();
            xr[f] = d.re;
            xi[f] = d.im;
        }

        /* IFFT1024 via conj(FFT(conj(X))) / sqrt(N_active) so time-domain RMS ~ 1.0 */
        for (int k = 0; k < OFDM_N; k++) xi[k] = -xi[k];
        fft1024(xr, xi, tr, ti);
        /* Normalize so time-domain complex RMS ~ 1.0 (889 active bins of avg power ~1.0 -> sqrt(889) ~ 29.8) */
        const float norm = 1.0f / 29.8f;
        if (sym_total_ == 0) out_scale_ = opt_.amplitude;

        const size_t base = hist_.size();
        hist_.resize(base + OFDM_T);
        for (int k = 0; k < OFDM_CP; k++) {
            const int s = OFDM_N - OFDM_CP + k;
            hist_[base + size_t(k)] = {tr[s] * norm, -ti[s] * norm};
        }
        for (int k = 0; k < OFDM_N; k++) {
            hist_[base + size_t(OFDM_CP + k)] = {tr[k] * norm, -ti[k] * norm};
        }

        sym_total_++;
        sym_in_frm_++;
        const int frm_len = m->frame + (((frame_idx_ % m->long_every) == (m->long_every - 1)) ? 1 : 0);
        if (sym_in_frm_ >= frm_len) {
            sym_in_frm_ = 0;
            frame_idx_++;
            cell_pos_ = 0;
        }
    }
};

} /* namespace ofdm_tx */

#endif /* TEST_OFDM_TX_H */
