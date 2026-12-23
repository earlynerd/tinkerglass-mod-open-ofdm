/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Host end-to-end verification of OpenOFDM's Sparrow2-resident PHY + thin host decoder:
 *   0. channel table invariants (view/ofdm_channels.h)
 *   1. Sparrow2 Phase C 2-ant MRC 720p60 (s2_ofdm_demod.h -> s2_ofdm_sym_pkt -> ofdm_frontend_push_s2_pkt -> NV12/RGBX)
 *   2. Sparrow2 Phase C 2-ant MRC 540p90
 *   3. NV12 pixel-QA analyzer self-test (view/ofdm_nv12_qa.h)
 */
#include <algorithm>
#include <cctype>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "ofdm_tx.h"

extern "C" {
#include "ofdm_blocks.h"
#include "ofdm_channels.h"
#include "ofdm_frontend.h"
#include "ofdm_nv12_qa.h"
#include "upscale.h"
}
#include "../hook/s2/s2_ofdm_demod.h"
#include "../hook/s2/s2_cp_mrc.h"
#include "../hook/s2/s2_track_guard.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static void test_fft1024(const float *xr, const float *xi, float *yr, float *yi) {
    constexpr int N = 1024;
    for (int i = 0; i < N; i++) {
        int r = 0, x = i;
        for (int b = 0; b < 10; b++) { r = (r << 1) | (x & 1); x >>= 1; }
        yr[r] = xr[i];
        yi[r] = xi[i];
    }
    for (int len = 2; len <= N; len <<= 1) {
        const double ang = -2.0 * M_PI / double(len);
        const float wr0 = float(std::cos(ang)), wi0 = float(std::sin(ang));
        const int half = len >> 1;
        for (int i = 0; i < N; i += len) {
            float wr = 1.0f, wi = 0.0f;
            for (int j = 0; j < half; j++) {
                const float ur = yr[i + j], ui = yi[i + j];
                const float vr = yr[i + j + half] * wr - yi[i + j + half] * wi;
                const float vi = yr[i + j + half] * wi + yi[i + j + half] * wr;
                yr[i + j] = ur + vr;
                yi[i + j] = ui + vi;
                yr[i + j + half] = ur - vr;
                yi[i + j + half] = ui - vi;
                const float nwr = wr * wr0 - wi * wi0;
                wi = wr * wi0 + wi * wr0;
                wr = nwr;
            }
        }
    }
}

struct CheckCtx {
    int frames = 0;
    int w = 0, h = 0;
    const char *mode_name = nullptr;
    std::vector<uint8_t> rgbx;
    std::vector<uint8_t> nv12_y, nv12_uv;
    std::vector<uint8_t> row_y, row_uv;
    int row_stride = 0;
    const ofdm_mode_t *row_mode = nullptr;
    int row_mismatches = 0;
    int bar_checks_ok = 0;
};

static void on_row_check(void *vctx, int row, const uint8_t *row_cells, size_t n_cells, const ofdm_mode_t *mode) {
    if (row < 0) return; /* frame-begin notification for picstream */
    auto *ctx = static_cast<CheckCtx *>(vctx);
    int stride = mode->w;
    if (row == 0 || ctx->row_mode != mode) {
        ctx->row_mode = mode;
        ctx->row_stride = stride;
        ctx->row_y.assign(size_t(stride) * size_t(mode->h), 0);
        ctx->row_uv.assign(size_t(stride) * size_t(mode->h / 2), 0);
    }
    ofdm_decode_row_nv12(mode, row_cells, n_cells, row, ctx->row_y.data(), ctx->row_uv.data(), stride);
}

static void on_frame_check(void *vctx, const uint8_t *cells, size_t n_cells, const ofdm_mode_t *mode) {
    auto *ctx = static_cast<CheckCtx *>(vctx);
    ctx->frames++;
    ctx->w = mode->w;
    ctx->h = mode->h;
    ctx->mode_name = mode->name;

    ctx->rgbx.resize(size_t(mode->w) * size_t(mode->h) * 4u);
    ofdm_decode_frame_rgbx(mode, cells, n_cells, ctx->rgbx.data());

    int stride = mode->w;
    ctx->nv12_y.resize(size_t(stride) * size_t(mode->h));
    ctx->nv12_uv.resize(size_t(stride) * size_t(mode->h / 2));
    ofdm_decode_frame_nv12(mode, cells, n_cells, ctx->nv12_y.data(), ctx->nv12_uv.data(), stride);
    if (!ctx->row_y.empty() && ctx->row_mode == mode) {
        const size_t rc = ofdm_mode_row_cells(mode);
        if (n_cells >= size_t(mode->rows) * rc) {
            if (ctx->row_y != ctx->nv12_y || ctx->row_uv != ctx->nv12_uv) ctx->row_mismatches++;
        }
    }

    static const int exp_rgb[8][3] = {
        {191,191,191}, {191,191,0}, {0,191,191}, {0,191,0},
        {191,0,191},   {191,0,0},   {0,0,191},   {0,0,0}
    };
    int y = mode->h / 4;
    int ok = 1;
    for (int b = 0; b < 8; b++) {
        int x = b * (mode->w / 8) + (mode->w / 16);
        const uint8_t *p = &ctx->rgbx[(size_t(y) * size_t(mode->w) + size_t(x)) * 4u];
        int dr = std::abs(int(p[0]) - exp_rgb[b][0]);
        int dg = std::abs(int(p[1]) - exp_rgb[b][1]);
        int db = std::abs(int(p[2]) - exp_rgb[b][2]);
        if (dr > 25 || dg > 25 || db > 25) ok = 0;
        const double yn = double(ctx->nv12_y[size_t(y) * size_t(stride) + size_t(x)]);
        const double cbn = double(ctx->nv12_uv[size_t(y / 2) * size_t(stride) + size_t(x & ~1)]) - 128.0;
        const double crn = double(ctx->nv12_uv[size_t(y / 2) * size_t(stride) + size_t(x & ~1) + 1]) - 128.0;
        const int nr = std::clamp(int(std::lround(yn + 1.402 * crn)), 0, 255);
        const int ng = std::clamp(int(std::lround(yn - 0.344 * cbn - 0.714 * crn)), 0, 255);
        const int nb = std::clamp(int(std::lround(yn + 1.772 * cbn)), 0, 255);
        if (std::abs(nr - int(p[0])) > 6 || std::abs(ng - int(p[1])) > 6 || std::abs(nb - int(p[2])) > 6) {
            ctx->row_mismatches++;
        }
    }
    if (ok) ctx->bar_checks_ok++;
}

static int check_channels() {
    static const struct { const char *label; int mhz; } kExpected[] = {
        { "R1", 5658 }, { "R2", 5695 }, { "R3", 5732 }, { "R4", 5769 },
        { "R5", 5806 }, { "R6", 5843 }, { "R7", 5880 }, { "R8", 5917 },
        { "E1", 5705 }, { "F1", 5740 }, { "F2", 5760 }, { "F4", 5800 },
        { "L4", 5473 }, { "L5", 5510 }, { "L6", 5547 }, { "L7", 5584 }, { "L8", 5621 },
    };
    int fail = 0;
    const int n_exp = int(sizeof(kExpected) / sizeof(kExpected[0]));
    if (OFDM_NUM_CH != n_exp) {
        std::printf("channels: %d offered, %d expected\n", OFDM_NUM_CH, n_exp);
        fail = 1;
    }
    for (int k = 0; k < n_exp; k++) {
        const int mhz = kExpected[k].mhz;
        if (mhz < 5470 || mhz > 5969) fail = 1;
        const int i = ofdm_ch_index(mhz);
        if (i < 0 || std::strcmp(OFDM_CH[i].label, kExpected[k].label) != 0) {
            std::printf("channel %s %d MHz missing\n", kExpected[k].label, mhz);
            fail = 1;
        }
    }
    std::printf("[channels] %s (%d)\n", fail ? "FAIL" : "ok", OFDM_NUM_CH);
    return fail;
}

static void resample_40_to_2700_hq(const std::vector<int16_t> &in40, std::vector<int16_t> &out27) {
    const size_t n_in = in40.size() / 2;
    const size_t n_out = size_t(double(n_in) * 27.0 / 40.0) - 8;
    out27.resize(n_out * 2);
    const double step = 40.0 / 27.0;
    for (size_t i = 0; i < n_out; i++) {
        double pos = double(i) * step;
        long c = std::lround(std::floor(pos));
        if (c < 4 || size_t(c + 4) >= n_in) { out27[2 * i] = out27[2 * i + 1] = 0; continue; }
        double frac = pos - double(c), sr = 0.0, si = 0.0, ws = 0.0;
        for (int k = -3; k <= 4; k++) {
            double x = frac - double(k);
            double sc = (std::abs(x) < 1e-9) ? 1.0 : std::sin(M_PI * 0.67 * x) / (M_PI * 0.67 * x);
            double w = 0.5 * (1.0 + std::cos(M_PI * x / 4.0)) * sc;
            sr += in40[2 * size_t(c + k)] * w;
            si += in40[2 * size_t(c + k) + 1] * w;
            ws += w;
        }
        out27[2 * i]     = int16_t(std::clamp(std::lround(sr / ws), -32768L, 32767L));
        out27[2 * i + 1] = int16_t(std::clamp(std::lround(si / ws), -32768L, 32767L));
    }
}

/* Phase C end-to-end test: 2-antenna 27.000 MS/s TX -> Sparrow2 AP+DSP s2_ofdm_demod.h
 * (gather + Q15 MRC + rot_slice -> 480 B/sym s2_ofdm_sym_pkt) -> host ofdm_frontend_push_s2_pkt(). */
static int run_sparrow2_phase_c_test(const char *label, const ofdm_mode_t &tx_mode,
                                     ofdm_band_t band, uint8_t exp_status, double cfo_hz) {
    ofdm_tx::Options opt;
    opt.mode = &tx_mode;
    opt.offset_hz = cfo_hz;
    opt.status = exp_status;
    ofdm_tx::Transmitter tx(opt);

    const size_t n40 = 10000000;
    std::vector<int16_t> iq40(n40 * 2);
    tx.next(iq40.data(), nullptr, n40);

    std::vector<int16_t> iq27;
    resample_40_to_2700_hq(iq40, iq27);
    iq40.clear();
    iq40.shrink_to_fit();
    const size_t n27 = iq27.size() / 2;

    double rms_acc = 0.0;
    for (size_t i = 0; i < n27; i += 8) {
        double r = double(iq27[2 * i]), q = double(iq27[2 * i + 1]);
        rms_acc += r * r + q * q;
    }
    const double sc = 280.0 / std::sqrt(rms_acc / double(n27 / 8) + 1e-9);
    const double g_ant[2] = { 1.00 * sc, 0.78 * sc };
    const double ph_ant[2] = { 0.0, 1.35 };
    const double cr[2] = { g_ant[0] * std::cos(ph_ant[0]), g_ant[1] * std::cos(ph_ant[1]) };
    const double ci[2] = { g_ant[0] * std::sin(ph_ant[0]), g_ant[1] * std::sin(ph_ant[1]) };

    std::mt19937 rng(7331u);
    std::normal_distribution<double> awgn(0.0, 10.0);
    std::vector<int16_t> ant_iq(n27 * 4u);
    for (size_t i = 0; i < n27; i++) {
        double r = double(iq27[2 * i]), q = double(iq27[2 * i + 1]);
        for (int a = 0; a < 2; a++) {
            double xr = r * cr[a] - q * ci[a] + awgn(rng);
            double xi = r * ci[a] + q * cr[a] + awgn(rng);
            ant_iq[i * 4u + 2 * a + 0] = int16_t(std::clamp(std::lround(xr), -2047L, 2047L));
            ant_iq[i * 4u + 2 * a + 1] = int16_t(std::clamp(std::lround(xi), -2047L, 2047L));
        }
    }

    const double fs = 27000000.0;
    double best_m = -1.0;
    int best_off = 0;
    std::complex<double> best_c(0.0, 0.0);
    for (int off = 0; off < OFDM_T; off += 2) {
        std::complex<double> acc(0.0, 0.0);
        for (int sym = 0; sym < 8; sym++) {
            size_t b = size_t(sym * OFDM_T + off);
            for (int k = 0; k < OFDM_CP; k++) {
                std::complex<double> x0(ant_iq[(b + k) * 4u], ant_iq[(b + k) * 4u + 1]);
                std::complex<double> x1(ant_iq[(b + k + OFDM_N) * 4u], ant_iq[(b + k + OFDM_N) * 4u + 1]);
                acc += std::conj(x0) * x1;
            }
        }
        if (std::abs(acc) > best_m) { best_m = std::abs(acc); best_off = off; best_c = acc; }
    }
    const double cfo_est = std::atan2(best_c.imag(), best_c.real()) * fs / (2.0 * M_PI * double(OFDM_N));
    const double w_nco = -2.0 * M_PI * cfo_est / fs;

    struct s2_ofdm_demod dem;
    s2_ofdm_demod_init(&dem, 2);
    int16_t w0_q15[2048] = {}, w1_q15[2048] = {};
    int16_t y0[2048], y1[2048], z_mrc[2048];
    int16_t g0_buf[S2_OFDM_GATHER_PRE_FULL_N * 2], g1_buf[S2_OFDM_GATHER_PRE_FULL_N * 2];
    int16_t z_post[S2_OFDM_GATHER_POST_N * 2];
    uint32_t tbl_full[S2_OFDM_GATHER_PRE_FULL_N];
    uint32_t tbl_fast[4][S2_OFDM_GATHER_PRE_FAST_N];
    uint32_t tbl_post[S2_OFDM_GATHER_POST_N];
    uint8_t  post_half[S2_OFDM_POST_DATA_N];
    float xr[1024], xi[1024], yr[1024], yi[1024];

    ofdm_frontend_t *fe = ofdm_frontend_create(band);
    if (!fe) return 1;
    CheckCtx ctx;
    ofdm_frontend_set_row_cb(fe, on_row_check, &ctx);

    auto q16_shl3 = [](float v) -> int16_t {
        float s = v / 8.0f;
        if (s > 32767.0f) s = 32767.0f;
        if (s < -32768.0f) s = -32768.0f;
        return int16_t(std::lrintf(s));
    };

    std::vector<int16_t> probe_ffts;
    probe_ffts.reserve(16u * 2048u);
    size_t pos = size_t(best_off);
    uint32_t syms_out = 0u;
    while (pos + size_t(OFDM_T + 16) <= n27) {
        size_t base = pos + size_t(OFDM_CP - 8);
        for (int a = 0; a < 2; a++) {
            for (int k = 0; k < 1024; k++) {
                size_t idx = base + size_t(k);
                double di = double(ant_iq[idx * 4u + 2 * a]);
                double dq = double(ant_iq[idx * 4u + 2 * a + 1]);
                double ang = w_nco * double(idx);
                double cs = std::cos(ang), sn = std::sin(ang);
                xr[k] = float(di * cs - dq * sn);
                xi[k] = float(di * sn + dq * cs);
            }
            test_fft1024(xr, xi, yr, yi);
            int16_t *dst = (a == 0) ? y0 : y1;
            for (int k = 0; k < 1024; k++) { dst[2 * k] = q16_shl3(yr[k]); dst[2 * k + 1] = q16_shl3(yi[k]); }
        }
        if (!dem.locked) {
            probe_ffts.insert(probe_ffts.end(), y0, y0 + 2048);
            if (probe_ffts.size() >= 16u * 2048u) {
                (void)s2_ofdm_demod_detect_shift(&dem, probe_ffts.data(), 16u);
                s2_ofdm_demod_build_gather_tables(&dem, tbl_full, tbl_fast, tbl_post, post_half);
            }
            pos += size_t(OFDM_T);
            continue;
        }

        int use_full = 1;
        uint8_t pred_ph = 0u;
        s2_ofdm_demod_predict_gather(&dem, 0u, &use_full, &pred_ph);
        const uint32_t *gtbl = use_full ? tbl_full : tbl_fast[pred_ph];
        uint32_t gcnt = use_full ? S2_OFDM_GATHER_PRE_FULL_N : S2_OFDM_GATHER_PRE_FAST_N;
        s2_ofdm_gather_emu(y0, g0_buf, gtbl, gcnt);
        s2_ofdm_gather_emu(y1, g1_buf, gtbl, gcnt);

        float c = 0.0f, g = 0.0f, bpwr = 0.0f;
        int good = 0, need_w = 0, slip_req = 0;
        uint8_t ph = 0u;
        uint32_t sym_idx = 0u;
        s2_ofdm_demod_pre_mrc_gathered(&dem, g0_buf, g1_buf, use_full, pred_ph,
                                       &c, &g, &good, &ph, &bpwr, &need_w, &slip_req, &sym_idx);
        if (need_w) {
            s2_ofdm_demod_build_mrc_weights(&dem, g, w0_q15, w1_q15);
        }
        s2_ofdm_mrc_q15_emu(w0_q15, y0, w1_q15, y1, z_mrc, 1);
        s2_ofdm_gather_emu(z_mrc, z_post, tbl_post, S2_OFDM_GATHER_POST_N);

        struct s2_ofdm_sym_pkt pkt;
        struct s2_ofdm_rot_slice_params rsp;
        std::memset(&pkt, 0, sizeof pkt);
        std::memset(&rsp, 0, sizeof rsp);
        s2_ofdm_demod_prep_slice_dg(&dem, z_post, post_half, c, g - dem.g_baked,
                                    good, ph, bpwr, sym_idx, &pkt, &rsp);
        s2_ofdm_rot_slice_emu(z_mrc, &rsp, pkt.nib);

        if (sym_idx >= 8u) {
            ofdm_frontend_push_s2_pkt(fe, pkt.sym_idx, pkt.ph, pkt.flags, pkt.inner_q15, pkt.evm_q15,
                                      pkt.band_pwr, pkt.dl_iq, pkt.nib, on_frame_check, &ctx);
            syms_out++;
        }
        pos += size_t(OFDM_T);
        if (slip_req != 0) {
            if (slip_req < 0 && pos >= size_t(-slip_req)) pos -= size_t(-slip_req);
            else if (slip_req > 0) pos += size_t(slip_req);
        }
    }

    ofdm_status_t st;
    ofdm_frontend_status(fe, &st);
    const ofdm_osd_t *osd = ofdm_frontend_osd(fe);
    const uint64_t max_drop = (&tx_mode == &OFDM_MODE_720P60) ? 0u : 2u;
    const bool pass = st.locked && st.dropped <= max_drop &&
                      ctx.frames >= 5 && ctx.bar_checks_ok == ctx.frames && ctx.row_mismatches == 0 &&
                      st.evm_db <= -18.0 && osd->have_status && osd->status[0] == exp_status;
    std::printf("[%s] syms=%u sh=%d locked=%d mode=%s frames=%llu dropped=%llu evm=%.1fdB osd_pkts=%llu status=0x%02x bar_ok=%d/%d row_mis=%d %s\n",
                label, syms_out, dem.sh, st.locked, st.mode ? st.mode->name : "?",
                (unsigned long long)st.frames, (unsigned long long)st.dropped, st.evm_db,
                (unsigned long long)osd->packets, osd->have_status ? osd->status[0] : 0,
                ctx.bar_checks_ok, ctx.frames, ctx.row_mismatches, pass ? "ok" : "FAIL");
    ofdm_frontend_destroy(fe);
    return pass ? 0 : 1;
}

/* Phase D Stage D1 end-to-end test: 4-antenna 8-bit 27.000 MS/s multipath TX ->
 * Sparrow2 AP (s2_ofdm_demod.h) + CP async Viterbi MRC (s2_cp_mrc.h) + Q15 4-ant MRC +
 * s2_csi_snap verification -> host ofdm_frontend_push_s2_pkt() -> NV12/RGBX QA. */
static int run_sparrow2_phase_d_4ant_test(const char *label, const ofdm_mode_t &tx_mode,
                                          ofdm_band_t band, uint8_t exp_status, double cfo_hz,
                                          bool clip_ant0) {
    ofdm_tx::Options opt;
    opt.mode = &tx_mode;
    opt.offset_hz = cfo_hz;
    opt.status = exp_status;
    ofdm_tx::Transmitter tx(opt);

    const size_t n40 = 10000000;
    std::vector<int16_t> iq40(n40 * 2);
    tx.next(iq40.data(), nullptr, n40);

    std::vector<int16_t> iq27;
    resample_40_to_2700_hq(iq40, iq27);
    iq40.clear();
    iq40.shrink_to_fit();
    const size_t n27 = iq27.size() / 2;

    double rms_acc = 0.0;
    for (size_t i = 0; i < n27; i += 8) {
        double r = double(iq27[2 * i]), q = double(iq27[2 * i + 1]);
        rms_acc += r * r + q * q;
    }
    /* Scale to 8-bit RXDFE operating point (~26 LSB RMS -> << 4 gives ~416 LSB into FFT) */
    const double sc = 26.0 / std::sqrt(rms_acc / double(n27 / 8) + 1e-9);

    /* 4 distinct 2-tap multipath channels (different gains, carrier phases, and echo delays/notches) */
    const double g0[4]   = { 1.00 * sc, 0.85 * sc, 0.92 * sc, 0.78 * sc };
    const double ph0[4]  = { 0.00,      1.42,     -2.15,      0.68 };
    const double g1[4]   = { 0.45 * sc, 0.55 * sc, 0.40 * sc, 0.50 * sc };
    const double ph1[4]  = { 2.10,     -0.95,      1.15,     -2.40 };
    const int    tap1[4] = { 3,         5,         2,         6 };
    double c0r[4], c0i[4], c1r[4], c1i[4];
    for (int a = 0; a < 4; a++) {
        c0r[a] = g0[a] * std::cos(ph0[a]); c0i[a] = g0[a] * std::sin(ph0[a]);
        c1r[a] = g1[a] * std::cos(ph1[a]); c1i[a] = g1[a] * std::sin(ph1[a]);
    }

    std::mt19937 rng(clip_ant0 ? 9442u : 9441u);
    std::normal_distribution<double> awgn(0.0, 0.9);
    std::vector<int8_t> ant_iq8(n27 * 8u);
    for (size_t i = 0; i < n27; i++) {
        double r0 = double(iq27[2 * i]), q0 = double(iq27[2 * i + 1]);
        for (int a = 0; a < 4; a++) {
            size_t i1 = (i >= size_t(tap1[a])) ? (i - size_t(tap1[a])) : 0u;
            double r1 = double(iq27[2 * i1]), q1 = double(iq27[2 * i1 + 1]);
            double xr = r0 * c0r[a] - q0 * c0i[a] + r1 * c1r[a] - q1 * c1i[a] + awgn(rng);
            double xi = r0 * c0i[a] + q0 * c0r[a] + r1 * c1i[a] + q1 * c1r[a] + awgn(rng);
            if (clip_ant0 && a == 0) {
                /* Severely overloaded / clipping antenna 0 (hard-rail +-127) */
                xr *= 12.0;
                xi *= 12.0;
            }
            ant_iq8[i * 8u + 2 * a + 0] = int8_t(std::clamp(std::lround(xr), -127L, 127L));
            ant_iq8[i * 8u + 2 * a + 1] = int8_t(std::clamp(std::lround(xi), -127L, 127L));
        }
    }
    iq27.clear();
    iq27.shrink_to_fit();

    const int acq_ant = clip_ant0 ? 1 : 0;
    const double fs = 27000000.0;
    double best_m = -1.0;
    int best_off = 0;
    std::complex<double> best_c(0.0, 0.0);
    for (int off = 0; off < OFDM_T; off += 2) {
        std::complex<double> acc(0.0, 0.0);
        for (int sym = 0; sym < 8; sym++) {
            size_t b = size_t(sym * OFDM_T + off);
            for (int k = 0; k < OFDM_CP; k++) {
                std::complex<double> x0(ant_iq8[(b + k) * 8u + 2 * acq_ant], ant_iq8[(b + k) * 8u + 2 * acq_ant + 1]);
                std::complex<double> x1(ant_iq8[(b + k + OFDM_N) * 8u + 2 * acq_ant], ant_iq8[(b + k + OFDM_N) * 8u + 2 * acq_ant + 1]);
                acc += std::conj(x0) * x1;
            }
        }
        if (std::abs(acc) > best_m) { best_m = std::abs(acc); best_off = off; best_c = acc; }
    }
    const double cfo_est = std::atan2(best_c.imag(), best_c.real()) * fs / (2.0 * M_PI * double(OFDM_N));
    const double w_nco = -2.0 * M_PI * cfo_est / fs;

    struct s2_ofdm_demod dem;
    s2_ofdm_demod_init(&dem, 4);
    dem.clip_mask = clip_ant0 ? 0x1u : 0x0u;

    auto cp_eng_ptr = std::make_unique<struct s2_cp_mrc_engine>();
    struct s2_cp_mrc_engine &cp_eng = *cp_eng_ptr;
    struct s2_csi_snap csi_snap;
    std::memset(&csi_snap, 0, sizeof csi_snap);
    uint32_t csi_w_gen = 0u;

    int16_t w4_q15[4 * 2048] = {};
    int16_t y4[4][2048], z_mrc[2048];
    uint8_t gpre_sym[4 * S2_DEM_GPRE_ANT_OFF] = {};
    int16_t z_post[S2_OFDM_GATHER_POST_N * 2];
    uint32_t tbl_full[S2_OFDM_GATHER_PRE_FULL_N];
    uint32_t tbl_fast[4][S2_OFDM_GATHER_PRE_FAST_N];
    uint32_t tbl_post[S2_OFDM_GATHER_POST_N];
    uint8_t  post_half[S2_OFDM_POST_DATA_N];
    float xr[1024], xi[1024], yr[1024], yi[1024];

    ofdm_frontend_t *fe = ofdm_frontend_create(band);
    if (!fe) return 1;
    CheckCtx ctx;
    ofdm_frontend_set_row_cb(fe, on_row_check, &ctx);

    auto q16_shl3 = [](float v) -> int16_t {
        float s = v / 8.0f;
        if (s > 32767.0f) s = 32767.0f;
        if (s < -32768.0f) s = -32768.0f;
        return int16_t(std::lrintf(s));
    };

    std::vector<int16_t> probe_ffts;
    probe_ffts.reserve(16u * 2048u);
    size_t pos = size_t(best_off);
    uint32_t syms_out = 0u;
    int cp_ready = 0;

    while (pos + size_t(OFDM_T + 16) <= n27) {
        size_t base = pos + size_t(OFDM_CP - 8);
        for (int a = 0; a < 4; a++) {
            for (int k = 0; k < 1024; k++) {
                size_t idx = base + size_t(k);
                /* Exact OP_OFDM_UNPACK_4ANT(shift=4) equivalent */
                double di = double(int(ant_iq8[idx * 8u + 2 * a]) << 4);
                double dq = double(int(ant_iq8[idx * 8u + 2 * a + 1]) << 4);
                double ang = w_nco * double(idx);
                double cs = std::cos(ang), sn = std::sin(ang);
                xr[k] = float(di * cs - dq * sn);
                xi[k] = float(di * sn + dq * cs);
            }
            test_fft1024(xr, xi, yr, yi);
            for (int k = 0; k < 1024; k++) { y4[a][2 * k] = q16_shl3(yr[k]); y4[a][2 * k + 1] = q16_shl3(yi[k]); }
        }
        if (!dem.locked) {
            probe_ffts.insert(probe_ffts.end(), y4[acq_ant], y4[acq_ant] + 2048);
            if (probe_ffts.size() >= 16u * 2048u) {
                (void)s2_ofdm_demod_detect_shift(&dem, probe_ffts.data(), 16u);
                s2_ofdm_demod_build_gather_tables(&dem, tbl_full, tbl_fast, tbl_post, post_half);
                s2_cp_mrc_engine_reset(&cp_eng, 4u, dem.sh, dem.track, dem.slip, dem.level);
                cp_ready = 1;
            }
            pos += size_t(OFDM_T);
            continue;
        }

        int use_full = 1;
        uint8_t pred_ph = 0u;
        s2_ofdm_demod_predict_gather(&dem, 0u, &use_full, &pred_ph);
        const uint32_t *gtbl = use_full ? tbl_full : tbl_fast[pred_ph];
        uint32_t gcnt = use_full ? S2_OFDM_GATHER_PRE_FULL_N : S2_OFDM_GATHER_PRE_FAST_N;
        const int16_t *g_ptrs[4];
        for (int a = 0; a < 4; a++) {
            int16_t *ga = reinterpret_cast<int16_t *>(gpre_sym + size_t(a) * S2_DEM_GPRE_ANT_OFF);
            s2_ofdm_gather_emu(y4[a], ga, gtbl, gcnt);
            g_ptrs[a] = ga;
        }

        float c = 0.0f, g = 0.0f, bpwr = 0.0f;
        int good = 0, need_w = 0, slip_req = 0;
        uint8_t ph = 0u;
        uint32_t sym_idx = 0u;
        s2_ofdm_demod_pre_mrc_gathered_n(&dem, g_ptrs, use_full, pred_ph, 1,
                                         &c, &g, &good, &ph, &bpwr, &need_w, &slip_req, &sym_idx);

        if (cp_ready) {
            uint32_t si_arr[4] = { sym_idx, 0u, 0u, 0u };
            uint8_t  uf_arr[4] = { uint8_t(use_full), 0u, 0u, 0u };
            uint8_t  pp_arr[4] = { pred_ph, 0u, 0u, 0u };
            uint8_t  ph_arr[4] = { ph, 0u, 0u, 0u };
            float    c_arr[4]  = { c, 0.0f, 0.0f, 0.0f };
            float    g_arr[4]  = { g, 0.0f, 0.0f, 0.0f };
            s2_cp_mrc_engine_ingest_bank(&cp_eng, gpre_sym, 1u, si_arr, uf_arr, pp_arr, ph_arr, c_arr, g_arr);
            if (need_w) {
                s2_cp_mrc_engine_build_weights(&cp_eng, 0, g, dem.clip_mask, dem.noise,
                                               dem.pref_re, dem.pref_im, w4_q15, nullptr, nullptr);
                dem.g_baked = cp_eng.g_baked;
                dem.known_mode = cp_eng.known_mode;
                dem.weights_valid = 1;
                if (cp_eng.last_w_ratio > 0.0f) {
                    if (dem.pow_avg > 1.0f) dem.pow_avg *= cp_eng.last_w_ratio * cp_eng.last_w_ratio;
                    if (dem.pil_q8_avg > 1.0f) dem.pil_q8_avg *= cp_eng.last_w_ratio;
                }
                csi_w_gen++;
                const int32_t  g_db[4] = { 12, 12, 12, 12 };
                const uint32_t r_u[4]  = { 26u, 26u, 26u, 26u };
                s2_cp_mrc_write_csi_snap(&csi_snap, &cp_eng, csi_w_gen, sym_idx,
                                         5917000u, int32_t(std::lround(cfo_est)), dem.clip_mask,
                                         g_db, dem.noise, r_u);
            }
        }

        /* Exact OP_OFDM_MRC4_COMBINE bit-exact emulation */
        for (int k = 0; k < 1024; k++) {
            int32_t zr = 0, zi = 0;
            for (int a = 0; a < 4; a++) {
                int32_t wr = w4_q15[a * 2048 + 2 * k],     wi = w4_q15[a * 2048 + 2 * k + 1];
                int32_t yr_k = y4[a][2 * k],               yi_k = y4[a][2 * k + 1];
                int32_t pr = (wr * yr_k + wi * yi_k) >> 15;
                int32_t pi = (wr * yi_k - wi * yr_k) >> 15;
                if (pr > 32767) pr = 32767; else if (pr < -32768) pr = -32768;
                if (pi > 32767) pi = 32767; else if (pi < -32768) pi = -32768;
                zr += pr;
                zi += pi;
                if (zr > 32767) zr = 32767; else if (zr < -32768) zr = -32768;
                if (zi > 32767) zi = 32767; else if (zi < -32768) zi = -32768;
            }
            z_mrc[2 * k]     = int16_t(zr);
            z_mrc[2 * k + 1] = int16_t(zi);
        }
        s2_ofdm_gather_emu(z_mrc, z_post, tbl_post, S2_OFDM_GATHER_POST_N);

        struct s2_ofdm_sym_pkt pkt;
        struct s2_ofdm_rot_slice_params rsp;
        std::memset(&pkt, 0, sizeof pkt);
        std::memset(&rsp, 0, sizeof rsp);
        s2_ofdm_demod_prep_slice_dg(&dem, z_post, post_half, c, g - dem.g_baked,
                                    good, ph, bpwr, sym_idx, &pkt, &rsp);
        s2_ofdm_rot_slice_emu(z_mrc, &rsp, pkt.nib);

        if (sym_idx >= 8u) {
            ofdm_frontend_push_s2_pkt(fe, pkt.sym_idx, pkt.ph, pkt.flags, pkt.inner_q15, pkt.evm_q15,
                                      pkt.band_pwr, pkt.dl_iq, pkt.nib, on_frame_check, &ctx);
            syms_out++;
        }
        pos += size_t(OFDM_T);
        if (slip_req != 0) {
            s2_ofdm_demod_shift_ref(&dem, slip_req);
            s2_cp_mrc_engine_shift_ref(&cp_eng, slip_req);
            if (slip_req < 0 && pos >= size_t(-slip_req)) pos -= size_t(-slip_req);
            else if (slip_req > 0) pos += size_t(slip_req);
        }
    }

    ofdm_status_t st;
    ofdm_frontend_status(fe, &st);
    const ofdm_osd_t *osd = ofdm_frontend_osd(fe);

    int w0_nonzero = 0;
    for (int k = 0; k < 2048; k++) if (w4_q15[k] != 0) w0_nonzero++;
    const bool csi_ok = (csi_snap.magic == S2_CSI_SNAP_MAGIC && csi_snap.gen_start == csi_w_gen &&
                         csi_snap.gen_end == csi_w_gen && csi_w_gen > 0u && csi_snap.ants == 4u &&
                         csi_snap.clip_mask == (clip_ant0 ? 0x1u : 0x0u) && csi_snap.h_scale > 0.0f);
    const bool clip_ok = !clip_ant0 || (cp_eng.used_mask == 0x0eu && cp_eng.share[0] == 0.0f && w0_nonzero == 0);
    const bool pass = st.locked && st.dropped == 0u &&
                      ctx.frames >= 5 && ctx.bar_checks_ok == ctx.frames && ctx.row_mismatches == 0 &&
                      st.evm_db <= -20.0 && osd->have_status && osd->status[0] == exp_status &&
                      csi_ok && clip_ok;
    std::printf("[%s] syms=%u sh=%d locked=%d mode=%s frames=%llu dropped=%llu evm=%.1fdB "
                "used=0x%x share=%.2f/%.2f/%.2f/%.2f csi_gen=%u bar_ok=%d/%d row_mis=%d %s\n",
                label, syms_out, dem.sh, st.locked, st.mode ? st.mode->name : "?",
                (unsigned long long)st.frames, (unsigned long long)st.dropped, st.evm_db,
                cp_eng.used_mask, cp_eng.share[0], cp_eng.share[1], cp_eng.share[2], cp_eng.share[3],
                csi_snap.w_gen, ctx.bar_checks_ok, ctx.frames, ctx.row_mismatches, pass ? "ok" : "FAIL");
    ofdm_frontend_destroy(fe);
    return pass ? 0 : 1;
}

/* Regression test for weak-signal multipath + mid-stream slope-preserving reseed + pure-noise fade:
 *  - Verifies 4-ant 8-bit demod holds strong EVM at low per-antenna SNR (~+4 dB/ant) with track=15
 *  - Verifies mid-stream LNA phase-jump reseed preserves slope frame (zero 28-sym -0.2 dB collapse!)
 *  - Verifies pure-noise burst drives bad_streak monotonically (never fakes good=1 on reseed!) */
static int run_sparrow2_low_snr_fade_test(const char *label) {
    ofdm_tx::Options opt;
    opt.mode = &OFDM_MODE_720P60;
    opt.offset_hz = -7400.0;
    opt.status = 0x55;
    ofdm_tx::Transmitter tx(opt);

    const size_t n40 = 8000000;
    std::vector<int16_t> iq40(n40 * 2);
    tx.next(iq40.data(), nullptr, n40);

    std::vector<int16_t> iq27;
    resample_40_to_2700_hq(iq40, iq27);
    iq40.clear();
    iq40.shrink_to_fit();
    const size_t n27 = iq27.size() / 2;

    double rms_acc = 0.0;
    for (size_t i = 0; i < n27; i += 8) {
        double r = double(iq27[2 * i]), q = double(iq27[2 * i + 1]);
        rms_acc += r * r + q * q;
    }
    const double sc = 16.0 / std::sqrt(rms_acc / double(n27 / 8) + 1e-9);
    const double g0[4]   = { 1.00 * sc, 0.85 * sc, 0.90 * sc, 0.80 * sc };
    const double ph0[4]  = { 0.00,      1.30,     -2.10,      0.75 };
    const double g1[4]   = { 0.72 * sc, 0.65 * sc, 0.70 * sc, 0.60 * sc };
    const double ph1[4]  = { 2.30,     -1.10,      1.40,     -2.20 };
    const int    tap1[4] = { 3,         5,         4,         6 };
    double c0r[4], c0i[4], c1r[4], c1i[4];
    for (int a = 0; a < 4; a++) {
        c0r[a] = g0[a] * std::cos(ph0[a]); c0i[a] = g0[a] * std::sin(ph0[a]);
        c1r[a] = g1[a] * std::cos(ph1[a]); c1i[a] = g1[a] * std::sin(ph1[a]);
    }

    std::mt19937 rng(0x70514e52u);
    /* ~+4 dB per-antenna SNR (~+10 dB 4-ant combined) with deep 2-tap multipath notches */
    std::normal_distribution<double> awgn(0.0, 9.0);
    std::vector<int8_t> ant_iq8(n27 * 8u);
    for (size_t i = 0; i < n27; i++) {
        double r0 = double(iq27[2 * i]), q0 = double(iq27[2 * i + 1]);
        for (int a = 0; a < 4; a++) {
            size_t i1 = (i >= size_t(tap1[a])) ? (i - size_t(tap1[a])) : 0u;
            double r1 = double(iq27[2 * i1]), q1 = double(iq27[2 * i1 + 1]);
            double xr = r0 * c0r[a] - q0 * c0i[a] + r1 * c1r[a] - q1 * c1i[a] + awgn(rng);
            double xi = r0 * c0i[a] + q0 * c0r[a] + r1 * c1i[a] + q1 * c1r[a] + awgn(rng);
            ant_iq8[i * 8u + 2 * a + 0] = int8_t(std::clamp(std::lround(xr), -127L, 127L));
            ant_iq8[i * 8u + 2 * a + 1] = int8_t(std::clamp(std::lround(xi), -127L, 127L));
        }
    }
    iq27.clear();
    iq27.shrink_to_fit();

    /* Multi-antenna CP acquire */
    const double fs = 27000000.0;
    double best_m = -1.0;
    int best_off = 0;
    std::complex<double> best_c(0.0, 0.0);
    for (int off = 0; off < OFDM_T; off += 2) {
        std::complex<double> acc(0.0, 0.0);
        for (int sym = 0; sym < 8; sym++) {
            size_t b = size_t(sym * OFDM_T + off);
            for (int k = 0; k < OFDM_CP; k += 2) {
                for (int a = 0; a < 4; a++) {
                    std::complex<double> x0(ant_iq8[(b + k) * 8u + 2 * a], ant_iq8[(b + k) * 8u + 2 * a + 1]);
                    std::complex<double> x1(ant_iq8[(b + k + OFDM_N) * 8u + 2 * a], ant_iq8[(b + k + OFDM_N) * 8u + 2 * a + 1]);
                    acc += std::conj(x0) * x1;
                }
            }
        }
        if (std::abs(acc) > best_m) { best_m = std::abs(acc); best_off = off; best_c = acc; }
    }
    const double cfo_est = std::atan2(best_c.imag(), best_c.real()) * fs / (2.0 * M_PI * double(OFDM_N));
    const double w_nco = -2.0 * M_PI * cfo_est / fs;

    struct s2_ofdm_demod dem;
    s2_ofdm_demod_init(&dem, 4);
    dem.track = 15u; /* REFRESH | RECOVER | XSIGN | FAST_PREF (exact live flight setting) */
    dem.slip  = 1u;

    auto cp_eng_ptr = std::make_unique<struct s2_cp_mrc_engine>();
    struct s2_cp_mrc_engine &cp_eng = *cp_eng_ptr;
    int16_t w4_q15[4 * 2048] = {};
    int16_t y4[4][2048], z_mrc[2048];
    uint8_t gpre_sym[4 * S2_DEM_GPRE_ANT_OFF] = {};
    int16_t z_post[S2_OFDM_GATHER_POST_N * 2];
    uint32_t tbl_full[S2_OFDM_GATHER_PRE_FULL_N];
    uint32_t tbl_fast[4][S2_OFDM_GATHER_PRE_FAST_N];
    uint32_t tbl_post[S2_OFDM_GATHER_POST_N];
    uint8_t  post_half[S2_OFDM_POST_DATA_N];
    float xr[1024], xi[1024], yr[1024], yi[1024];

    ofdm_frontend_t *fe = ofdm_frontend_create(OFDM_BAND_WIDE);
    if (!fe) return 1;
    CheckCtx ctx;
    ofdm_frontend_set_row_cb(fe, on_row_check, &ctx);

    auto q16_shl3 = [](float v) -> int16_t {
        float s = v / 8.0f;
        if (s > 32767.0f) s = 32767.0f;
        if (s < -32768.0f) s = -32768.0f;
        return int16_t(std::lrintf(s));
    };

    std::vector<int16_t> probe_ffts;
    probe_ffts.reserve(16u * 2048u);
    size_t pos = size_t(best_off);
    uint32_t syms_out = 0u, bad_after_lna = 0u, max_noise_streak = 0u;
    uint32_t good_pre = 0u, good_mid = 0u, good_post = 0u;
    int cp_ready = 0;
    double lna_phase_rad = 0.0;
    std::normal_distribution<double> pure_noise(0.0, 20.0);

    while (pos + size_t(OFDM_T + 16) <= n27) {
        /* Inject a 40-symbol pure-noise blackout at sym 1200..1239 to test bad_streak monotonicity
         * (old code reset bad_streak=0 every 9th symbol!), and an LNA phase jump at sym 600! */
        const bool in_noise = (cp_ready && dem.sym_in >= 1200u && dem.sym_in < 1240u);
        if (cp_ready && dem.sym_in == 600u) {
            lna_phase_rad = 1.15; /* ~66 deg RFIC LNA switch phase step */
            dem.reseed_pending = 1u;
            dem.need_rec_build = 4u;
            s2_cp_mrc_engine_flush_ring(&cp_eng);
        }
        size_t base = pos + size_t(OFDM_CP - 8);
        for (int a = 0; a < 4; a++) {
            const double ph_rot = lna_phase_rad * (1.0 + 0.1 * double(a));
            const double cr_l = std::cos(ph_rot), ci_l = std::sin(ph_rot);
            for (int k = 0; k < 1024; k++) {
                size_t idx = base + size_t(k);
                double di, dq;
                if (in_noise) {
                    di = pure_noise(rng) * 16.0;
                    dq = pure_noise(rng) * 16.0;
                } else {
                    di = double(int(ant_iq8[idx * 8u + 2 * a]) << 4);
                    dq = double(int(ant_iq8[idx * 8u + 2 * a + 1]) << 4);
                    if (lna_phase_rad != 0.0) {
                        double nr = di * cr_l - dq * ci_l;
                        double ni = di * ci_l + dq * cr_l;
                        di = nr; dq = ni;
                    }
                }
                double ang = w_nco * double(idx);
                double cs = std::cos(ang), sn = std::sin(ang);
                xr[k] = float(di * cs - dq * sn);
                xi[k] = float(di * sn + dq * cs);
            }
            test_fft1024(xr, xi, yr, yi);
            for (int k = 0; k < 1024; k++) { y4[a][2 * k] = q16_shl3(yr[k]); y4[a][2 * k + 1] = q16_shl3(yi[k]); }
        }
        if (!dem.locked) {
            for (int a = 0; a < 4; a++) {
                probe_ffts.insert(probe_ffts.end(), y4[a], y4[a] + 2048);
            }
            if (probe_ffts.size() >= 32u * 2048u) {
                (void)s2_ofdm_demod_detect_shift(&dem, probe_ffts.data(), 32u);
                s2_ofdm_demod_build_gather_tables(&dem, tbl_full, tbl_fast, tbl_post, post_half);
                s2_cp_mrc_engine_reset(&cp_eng, 4u, dem.sh, dem.track, dem.slip, dem.level);
                cp_ready = 1;
            }
            pos += size_t(OFDM_T);
            continue;
        }

        int use_full = 1;
        uint8_t pred_ph = 0u;
        s2_ofdm_demod_predict_gather(&dem, 0u, &use_full, &pred_ph);
        const uint32_t *gtbl = use_full ? tbl_full : tbl_fast[pred_ph];
        uint32_t gcnt = use_full ? S2_OFDM_GATHER_PRE_FULL_N : S2_OFDM_GATHER_PRE_FAST_N;
        const int16_t *g_ptrs[4];
        for (int a = 0; a < 4; a++) {
            int16_t *ga = reinterpret_cast<int16_t *>(gpre_sym + size_t(a) * S2_DEM_GPRE_ANT_OFF);
            s2_ofdm_gather_emu(y4[a], ga, gtbl, gcnt);
            g_ptrs[a] = ga;
        }

        float c = 0.0f, g = 0.0f, bpwr = 0.0f;
        int good = 0, need_w = 0, slip_req = 0;
        uint8_t ph = 0u;
        uint32_t sym_idx = 0u;
        s2_ofdm_demod_pre_mrc_gathered_n(&dem, g_ptrs, use_full, pred_ph, 1,
                                         &c, &g, &good, &ph, &bpwr, &need_w, &slip_req, &sym_idx);
        if (in_noise && dem.bad_streak > max_noise_streak) max_noise_streak = dem.bad_streak;
        if (sym_idx >= 10u && sym_idx < 590u && good) good_pre++;
        if (sym_idx >= 606u && sym_idx < 1190u && good) good_mid++;
        if (sym_idx >= 1250u && sym_idx < 1850u && good) good_post++;
        if (sym_idx >= 606u && sym_idx < 640u && !good) bad_after_lna++;

        if (cp_ready) {
            uint32_t si_arr[4] = { sym_idx, 0u, 0u, 0u };
            uint8_t  uf_arr[4] = { uint8_t(use_full), 0u, 0u, 0u };
            uint8_t  pp_arr[4] = { pred_ph, 0u, 0u, 0u };
            uint8_t  ph_arr[4] = { ph, 0u, 0u, 0u };
            uint8_t  gd_arr[4] = { uint8_t(good), 0u, 0u, 0u };
            float    c_arr[4]  = { c, 0.0f, 0.0f, 0.0f };
            float    g_arr[4]  = { g, 0.0f, 0.0f, 0.0f };
            s2_cp_mrc_engine_ingest_bank_g(&cp_eng, gpre_sym, 1u, si_arr, uf_arr, pp_arr, ph_arr, gd_arr, c_arr, g_arr);
            if (need_w) {
                s2_cp_mrc_engine_build_weights(&cp_eng, 0, g, dem.clip_mask, dem.noise,
                                               dem.pref_re, dem.pref_im, w4_q15, nullptr, nullptr);
                dem.g_baked = cp_eng.g_baked;
                dem.known_mode = cp_eng.known_mode;
                dem.weights_valid = 1;
                if (cp_eng.last_w_ratio > 0.0f) {
                    if (dem.pow_avg > 1.0f) dem.pow_avg *= cp_eng.last_w_ratio * cp_eng.last_w_ratio;
                    if (dem.pil_q8_avg > 1.0f) dem.pil_q8_avg *= cp_eng.last_w_ratio;
                }
            }
        }

        for (int k = 0; k < 1024; k++) {
            int32_t zr = 0, zi = 0;
            for (int a = 0; a < 4; a++) {
                int32_t wr = w4_q15[a * 2048 + 2 * k], wi = w4_q15[a * 2048 + 2 * k + 1];
                int32_t yr_k = y4[a][2 * k], yi_k = y4[a][2 * k + 1];
                int32_t pr = (wr * yr_k + wi * yi_k) >> 15;
                int32_t pi = (wr * yi_k - wi * yr_k) >> 15;
                if (pr > 32767) pr = 32767; else if (pr < -32768) pr = -32768;
                if (pi > 32767) pi = 32767; else if (pi < -32768) pi = -32768;
                zr += pr; zi += pi;
                if (zr > 32767) zr = 32767; else if (zr < -32768) zr = -32768;
                if (zi > 32767) zi = 32767; else if (zi < -32768) zi = -32768;
            }
            z_mrc[2 * k] = int16_t(zr);
            z_mrc[2 * k + 1] = int16_t(zi);
        }
        s2_ofdm_gather_emu(z_mrc, z_post, tbl_post, S2_OFDM_GATHER_POST_N);

        struct s2_ofdm_sym_pkt pkt;
        struct s2_ofdm_rot_slice_params rsp;
        std::memset(&pkt, 0, sizeof pkt);
        std::memset(&rsp, 0, sizeof rsp);
        s2_ofdm_demod_prep_slice_dg(&dem, z_post, post_half, c, g - dem.g_baked,
                                    good, ph, bpwr, sym_idx, &pkt, &rsp);
        s2_ofdm_rot_slice_emu(z_mrc, &rsp, pkt.nib);

        if (sym_idx >= 8u) {
            ofdm_frontend_push_s2_pkt(fe, pkt.sym_idx, pkt.ph, pkt.flags, pkt.inner_q15, pkt.evm_q15,
                                      pkt.band_pwr, pkt.dl_iq, pkt.nib, on_frame_check, &ctx);
            syms_out++;
        }
        pos += size_t(OFDM_T);
        if (slip_req != 0) {
            s2_ofdm_demod_shift_ref(&dem, slip_req);
            s2_cp_mrc_engine_shift_ref(&cp_eng, slip_req);
            if (slip_req < 0 && pos >= size_t(-slip_req)) pos -= size_t(-slip_req);
            else if (slip_req > 0) pos += size_t(slip_req);
        }
    }

    ofdm_status_t st;
    ofdm_frontend_status(fe, &st);
    const bool pass = st.locked && ctx.frames >= 8 && st.evm_db <= -10.0 &&
                      good_pre >= 575u && good_mid >= 580u && good_post >= 595u &&
                      bad_after_lna == 0u && max_noise_streak == 40u;
    std::printf("[%s] syms=%u sh=%d cfo=%.0f locked=%d frames=%llu evm=%.1fdB good=%u/%u/%u bad_post_lna=%u max_noise_streak=%u %s\n",
                label, syms_out, dem.sh, cfo_est, st.locked, (unsigned long long)st.frames, st.evm_db,
                good_pre, good_mid, good_post, bad_after_lna, max_noise_streak, pass ? "ok" : "FAIL");
    ofdm_frontend_destroy(fe);
    return pass ? 0 : 1;
}

/* Real-HDZero sequence ultra-weak-signal test (~+1 dB/ant = ~+7 dB 4-ant combined with deep multipath!):
 * Exercises ALL new range upgrades together:
 *   - Coherent linear known-comb-sign averaging (0x2b1u LFSR, cp_eng.known_mode == 1, zero squaring loss!)
 *   - 8-tap Wiener comb denoising + DC-hole n=55 fill + SNR-adaptive MMSE regularization
 *   - Unbiased pilot-derived slicing threshold + matched-filter SNR-weighted datalink OSD
 *   - Host hard-sign SEQ_SYNC / SEQ_FILL frame lock + BAD_SEQ threshold */
static int run_sparrow2_known_seq_ultralow_test(const char *label) {
    ofdm_tx::Options opt;
    opt.mode = &OFDM_MODE_720P60;
    opt.offset_hz = +9300.0;
    opt.status = 0xAA; /* 720p60 */
    opt.real_sequences = true;
    ofdm_tx::Transmitter tx(opt);

    const size_t n40 = 8000000;
    std::vector<int16_t> iq40(n40 * 2);
    tx.next(iq40.data(), nullptr, n40);

    std::vector<int16_t> iq27;
    resample_40_to_2700_hq(iq40, iq27);
    iq40.clear();
    iq40.shrink_to_fit();
    const size_t n27 = iq27.size() / 2;

    double rms_acc = 0.0;
    for (size_t i = 0; i < n27; i += 8) {
        double r = double(iq27[2 * i]), q = double(iq27[2 * i + 1]);
        rms_acc += r * r + q * q;
    }
    const double sc = 16.0 / std::sqrt(rms_acc / double(n27 / 8) + 1e-9);
    const double g0[4]   = { 1.00 * sc, 0.85 * sc, 0.90 * sc, 0.80 * sc };
    const double ph0[4]  = { 0.00,      1.30,     -2.10,      0.75 };
    const double g1[4]   = { 0.72 * sc, 0.65 * sc, 0.70 * sc, 0.60 * sc };
    const double ph1[4]  = { 2.30,     -1.10,      1.40,     -2.20 };
    const int    tap1[4] = { 3,         5,         4,         6 };
    double c0r[4], c0i[4], c1r[4], c1i[4];
    for (int a = 0; a < 4; a++) {
        c0r[a] = g0[a] * std::cos(ph0[a]); c0i[a] = g0[a] * std::sin(ph0[a]);
        c1r[a] = g1[a] * std::cos(ph1[a]); c1i[a] = g1[a] * std::sin(ph1[a]);
    }

    std::mt19937 rng(0x514e5231u);
    /* ~+1.0 dB per-antenna SNR (~+7.0 dB 4-ant combined) with deep 2-tap multipath notches! */
    std::normal_distribution<double> awgn(0.0, 12.5);
    std::vector<int8_t> ant_iq8(n27 * 8u);
    for (size_t i = 0; i < n27; i++) {
        double r0 = double(iq27[2 * i]), q0 = double(iq27[2 * i + 1]);
        for (int a = 0; a < 4; a++) {
            size_t i1 = (i >= size_t(tap1[a])) ? (i - size_t(tap1[a])) : 0u;
            double r1 = double(iq27[2 * i1]), q1 = double(iq27[2 * i1 + 1]);
            double xr = r0 * c0r[a] - q0 * c0i[a] + r1 * c1r[a] - q1 * c1i[a] + awgn(rng);
            double xi = r0 * c0i[a] + q0 * c0r[a] + r1 * c1i[a] + q1 * c1r[a] + awgn(rng);
            ant_iq8[i * 8u + 2 * a + 0] = int8_t(std::clamp(std::lround(xr), -127L, 127L));
            ant_iq8[i * 8u + 2 * a + 1] = int8_t(std::clamp(std::lround(xi), -127L, 127L));
        }
    }
    iq27.clear();
    iq27.shrink_to_fit();

    /* 16-symbol multi-antenna CP acquire */
    const double fs = 27000000.0;
    double best_m = -1.0;
    int best_off = 0;
    std::complex<double> best_c(0.0, 0.0);
    for (int off = 0; off < OFDM_T; off += 2) {
        std::complex<double> acc(0.0, 0.0);
        for (int sym = 0; sym < 16; sym++) {
            size_t b = size_t(sym * OFDM_T + off);
            for (int k = 0; k < OFDM_CP; k += 2) {
                for (int a = 0; a < 4; a++) {
                    std::complex<double> x0(ant_iq8[(b + k) * 8u + 2 * a], ant_iq8[(b + k) * 8u + 2 * a + 1]);
                    std::complex<double> x1(ant_iq8[(b + k + OFDM_N) * 8u + 2 * a], ant_iq8[(b + k + OFDM_N) * 8u + 2 * a + 1]);
                    acc += std::conj(x0) * x1;
                }
            }
        }
        if (std::abs(acc) > best_m) { best_m = std::abs(acc); best_off = off; best_c = acc; }
    }
    const double cfo_est = std::atan2(best_c.imag(), best_c.real()) * fs / (2.0 * M_PI * double(OFDM_N));
    const double w_nco = -2.0 * M_PI * cfo_est / fs;

    struct s2_ofdm_demod dem;
    s2_ofdm_demod_init(&dem, 4);
    dem.track = 15u;
    dem.slip  = 1u;

    auto cp_eng_ptr = std::make_unique<struct s2_cp_mrc_engine>();
    struct s2_cp_mrc_engine &cp_eng = *cp_eng_ptr;
    int16_t w4_q15[4 * 2048] = {};
    int16_t y4[4][2048], z_mrc[2048];
    uint8_t gpre_sym[4 * S2_DEM_GPRE_ANT_OFF] = {};
    int16_t z_post[S2_OFDM_GATHER_POST_N * 2];
    uint32_t tbl_full[S2_OFDM_GATHER_PRE_FULL_N];
    uint32_t tbl_fast[4][S2_OFDM_GATHER_PRE_FAST_N];
    uint32_t tbl_post[S2_OFDM_GATHER_POST_N];
    uint8_t  post_half[S2_OFDM_POST_DATA_N];
    float xr[1024], xi[1024], yr[1024], yi[1024];

    ofdm_frontend_t *fe = ofdm_frontend_create(OFDM_BAND_WIDE);
    if (!fe) return 1;
    CheckCtx ctx;
    ofdm_frontend_set_row_cb(fe, on_row_check, &ctx);

    auto q16_shl3 = [](float v) -> int16_t {
        float s = v / 8.0f;
        if (s > 32767.0f) s = 32767.0f;
        if (s < -32768.0f) s = -32768.0f;
        return int16_t(std::lrintf(s));
    };

    std::vector<int16_t> probe_ffts;
    probe_ffts.reserve(32u * 2048u);
    size_t pos = size_t(best_off);
    uint32_t syms_out = 0u, known_builds = 0u, total_builds = 0u;
    int cp_ready = 0;

    while (pos + size_t(OFDM_T + 16) <= n27) {
        size_t base = pos + size_t(OFDM_CP - 8);
        for (int a = 0; a < 4; a++) {
            for (int k = 0; k < 1024; k++) {
                size_t idx = base + size_t(k);
                double di = double(int(ant_iq8[idx * 8u + 2 * a]) << 4);
                double dq = double(int(ant_iq8[idx * 8u + 2 * a + 1]) << 4);
                double ang = w_nco * double(idx);
                double cs = std::cos(ang), sn = std::sin(ang);
                xr[k] = float(di * cs - dq * sn);
                xi[k] = float(di * sn + dq * cs);
            }
            test_fft1024(xr, xi, yr, yi);
            for (int k = 0; k < 1024; k++) { y4[a][2 * k] = q16_shl3(yr[k]); y4[a][2 * k + 1] = q16_shl3(yi[k]); }
        }
        if (!dem.locked) {
            for (int a = 0; a < 4; a++) probe_ffts.insert(probe_ffts.end(), y4[a], y4[a] + 2048);
            if (probe_ffts.size() >= 32u * 2048u) {
                (void)s2_ofdm_demod_detect_shift(&dem, probe_ffts.data(), 32u);
                s2_ofdm_demod_build_gather_tables(&dem, tbl_full, tbl_fast, tbl_post, post_half);
                s2_cp_mrc_engine_reset(&cp_eng, 4u, dem.sh, dem.track, dem.slip, dem.level);
                cp_ready = 1;
            }
            pos += size_t(OFDM_T);
            continue;
        }

        int use_full = 1;
        uint8_t pred_ph = 0u;
        s2_ofdm_demod_predict_gather(&dem, 0u, &use_full, &pred_ph);
        const uint32_t *gtbl = use_full ? tbl_full : tbl_fast[pred_ph];
        uint32_t gcnt = use_full ? S2_OFDM_GATHER_PRE_FULL_N : S2_OFDM_GATHER_PRE_FAST_N;
        const int16_t *g_ptrs[4];
        for (int a = 0; a < 4; a++) {
            int16_t *ga = reinterpret_cast<int16_t *>(gpre_sym + size_t(a) * S2_DEM_GPRE_ANT_OFF);
            s2_ofdm_gather_emu(y4[a], ga, gtbl, gcnt);
            g_ptrs[a] = ga;
        }

        float c = 0.0f, g = 0.0f, bpwr = 0.0f;
        int good = 0, need_w = 0, slip_req = 0;
        uint8_t ph = 0u;
        uint32_t sym_idx = 0u;
        s2_ofdm_demod_pre_mrc_gathered_n(&dem, g_ptrs, use_full, pred_ph, 1,
                                         &c, &g, &good, &ph, &bpwr, &need_w, &slip_req, &sym_idx);
        if (cp_ready) {
            uint32_t si_arr[4] = { sym_idx, 0u, 0u, 0u };
            uint8_t  uf_arr[4] = { uint8_t(use_full), 0u, 0u, 0u };
            uint8_t  pp_arr[4] = { pred_ph, 0u, 0u, 0u };
            uint8_t  ph_arr[4] = { ph, 0u, 0u, 0u };
            uint8_t  gd_arr[4] = { uint8_t(good), 0u, 0u, 0u };
            float    c_arr[4]  = { c, 0.0f, 0.0f, 0.0f };
            float    g_arr[4]  = { g, 0.0f, 0.0f, 0.0f };
            s2_cp_mrc_engine_ingest_bank_g(&cp_eng, gpre_sym, 1u, si_arr, uf_arr, pp_arr, ph_arr, gd_arr, c_arr, g_arr);
            if (need_w) {
                s2_cp_mrc_engine_build_weights(&cp_eng, 0, g, dem.clip_mask, dem.noise,
                                               dem.pref_re, dem.pref_im, w4_q15, nullptr, nullptr);
                total_builds++;
                if (cp_eng.known_mode) known_builds++;
                dem.g_baked = cp_eng.g_baked;
                dem.known_mode = cp_eng.known_mode;
                dem.weights_valid = 1;
                if (cp_eng.last_w_ratio > 0.0f) {
                    if (dem.pow_avg > 1.0f) dem.pow_avg *= cp_eng.last_w_ratio * cp_eng.last_w_ratio;
                    if (dem.pil_q8_avg > 1.0f) dem.pil_q8_avg *= cp_eng.last_w_ratio;
                }
            }
        }

        for (int k = 0; k < 1024; k++) {
            int32_t zr = 0, zi = 0;
            for (int a = 0; a < 4; a++) {
                int32_t wr = w4_q15[a * 2048 + 2 * k], wi = w4_q15[a * 2048 + 2 * k + 1];
                int32_t yr_k = y4[a][2 * k], yi_k = y4[a][2 * k + 1];
                int32_t pr = (wr * yr_k + wi * yi_k) >> 15;
                int32_t pi = (wr * yi_k - wi * yr_k) >> 15;
                if (pr > 32767) pr = 32767; else if (pr < -32768) pr = -32768;
                if (pi > 32767) pi = 32767; else if (pi < -32768) pi = -32768;
                zr += pr; zi += pi;
                if (zr > 32767) zr = 32767; else if (zr < -32768) zr = -32768;
                if (zi > 32767) zi = 32767; else if (zi < -32768) zi = -32768;
            }
            z_mrc[2 * k] = int16_t(zr);
            z_mrc[2 * k + 1] = int16_t(zi);
        }
        s2_ofdm_gather_emu(z_mrc, z_post, tbl_post, S2_OFDM_GATHER_POST_N);

        struct s2_ofdm_sym_pkt pkt;
        struct s2_ofdm_rot_slice_params rsp;
        std::memset(&pkt, 0, sizeof pkt);
        std::memset(&rsp, 0, sizeof rsp);
        s2_ofdm_demod_prep_slice_dg(&dem, z_post, post_half, c, g - dem.g_baked,
                                    good, ph, bpwr, sym_idx, &pkt, &rsp);
        s2_ofdm_rot_slice_emu(z_mrc, &rsp, pkt.nib);

        if (sym_idx >= 8u) {
            ofdm_frontend_push_s2_pkt(fe, pkt.sym_idx, pkt.ph, pkt.flags, pkt.inner_q15, pkt.evm_q15,
                                      pkt.band_pwr, pkt.dl_iq, pkt.nib, on_frame_check, &ctx);
            syms_out++;
        }
        pos += size_t(OFDM_T);
        if (slip_req != 0) {
            s2_ofdm_demod_shift_ref(&dem, slip_req);
            s2_cp_mrc_engine_shift_ref(&cp_eng, slip_req);
            if (slip_req < 0 && pos >= size_t(-slip_req)) pos -= size_t(-slip_req);
            else if (slip_req > 0) pos += size_t(slip_req);
        }
    }

    ofdm_status_t st;
    ofdm_frontend_status(fe, &st);
    const ofdm_osd_t *osd = ofdm_frontend_osd(fe);
    const bool pass = st.locked && st.frames >= 9u && st.dropped == 0u &&
                      known_builds >= total_builds - 2u && total_builds > 20u &&
                      st.evm_db <= -8.0 && osd->have_status && osd->status[0] == 0xAA;
    std::printf("[%s] syms=%u sh=%d locked=%d frames=%llu dropped=%llu evm=%.1fdB known=%u/%u osd=0x%02x %s\n",
                label, syms_out, dem.sh, st.locked, (unsigned long long)st.frames,
                (unsigned long long)st.dropped, st.evm_db, known_builds, total_builds,
                osd->have_status ? osd->status[0] : 0u, pass ? "ok" : "FAIL");
    ofdm_frontend_destroy(fe);
    return pass ? 0 : 1;
}

/* Edge-of-range (-1 dB/ant = +5 dB 4-ant combined) + full dropout + shifted-boundary re-lock test:
 * Exercises:
 *   - Edge-of-range 4-ant MRC with timing offset (~0.85 samp inside PI deadband) & good=0 slope hold
 *   - Latched known_mode=1 (no fallback to squaring+Viterbi) + joint 24-pilot sign vote
 *   - Hold existing MRC weights when a fade starves comb phases (no stale ring-slot poisoning)
 *   - Complete RF dropout (pure noise + 410-sample symbol boundary shift + CFO shift) -> 16-sym CP
 *     re-acquire + 16-FFT (4-sym x 4-ant) detect_shift_ex + clean re-lock & frame recovery! */
static int run_sparrow2_edge_dropout_relock_test(const char *label) {
    ofdm_tx::Options opt;
    opt.mode = &OFDM_MODE_720P60;
    opt.offset_hz = -8400.0;
    opt.status = 0xAA;
    opt.real_sequences = true;
    ofdm_tx::Transmitter tx(opt);

    const size_t n40 = 8400000;
    std::vector<int16_t> iq40(n40 * 2);
    tx.next(iq40.data(), nullptr, n40);

    std::vector<int16_t> iq27;
    resample_40_to_2700_hq(iq40, iq27);
    iq40.clear();
    iq40.shrink_to_fit();
    const size_t n27 = iq27.size() / 2;

    double rms_acc = 0.0;
    for (size_t i = 0; i < n27; i += 8) {
        double r = double(iq27[2 * i]), q = double(iq27[2 * i + 1]);
        rms_acc += r * r + q * q;
    }
    const double sc = 13.5 / std::sqrt(rms_acc / double(n27 / 8) + 1e-9);
    const double g0[4]   = { 1.00 * sc, 0.85 * sc, 0.92 * sc, 0.80 * sc };
    const double ph0[4]  = { 0.00,      1.20,     -1.90,      0.60 };
    const double g1[4]   = { 0.70 * sc, 0.62 * sc, 0.68 * sc, 0.58 * sc };
    const double ph1[4]  = { 2.10,     -1.30,      1.50,     -2.00 };
    const int    tap1[4] = { 3,         5,         4,         6 };
    double c0r[4], c0i[4], c1r[4], c1i[4];
    for (int a = 0; a < 4; a++) {
        c0r[a] = g0[a] * std::cos(ph0[a]); c0i[a] = g0[a] * std::sin(ph0[a]);
        c1r[a] = g1[a] * std::cos(ph1[a]); c1i[a] = g1[a] * std::sin(ph1[a]);
    }

    const size_t drop_s0 = size_t(1600) * size_t(OFDM_T);
    const size_t drop_s1 = size_t(2200) * size_t(OFDM_T); /* ~23.5 ms complete RF dropout */
    const size_t post_shift = 410u; /* large non-aligned boundary shift after dropout */
    const double cfo_jump_hz = +4500.0; /* post-dropout frequency shift */
    const double fs = 27000000.0;

    std::mt19937 rng(0xED6E0001u);
    /* ~-1.0 dB/ant (~+5.0 dB 4-ant combined) with deep 2-tap multipath notches */
    std::normal_distribution<double> awgn(0.0, 14.5);
    std::vector<int8_t> ant_iq8(n27 * 8u);
    for (size_t i = 0; i < n27; i++) {
        if (i >= drop_s0 && i < drop_s1) {
            for (int a = 0; a < 4; a++) {
                ant_iq8[i * 8u + 2 * a + 0] = int8_t(std::clamp(std::lround(awgn(rng)), -127L, 127L));
                ant_iq8[i * 8u + 2 * a + 1] = int8_t(std::clamp(std::lround(awgn(rng)), -127L, 127L));
            }
            continue;
        }
        size_t src_i = (i >= drop_s1) ? (i - post_shift) : i;
        double r0 = double(iq27[2 * src_i]), q0 = double(iq27[2 * src_i + 1]);
        if (i >= drop_s1) {
            double ang = 2.0 * M_PI * cfo_jump_hz * double(i - drop_s1) / fs;
            double cs = std::cos(ang), sn = std::sin(ang);
            double nr = r0 * cs - q0 * sn, nq = r0 * sn + q0 * cs;
            r0 = nr; q0 = nq;
        }
        for (int a = 0; a < 4; a++) {
            size_t i1 = (src_i >= size_t(tap1[a])) ? (src_i - size_t(tap1[a])) : 0u;
            double r1 = double(iq27[2 * i1]), q1 = double(iq27[2 * i1 + 1]);
            if (i >= drop_s1) {
                double ang = 2.0 * M_PI * cfo_jump_hz * double(i - drop_s1) / fs;
                double cs = std::cos(ang), sn = std::sin(ang);
                double nr = r1 * cs - q1 * sn, nq = r1 * sn + q1 * cs;
                r1 = nr; q1 = nq;
            }
            double xr = r0 * c0r[a] - q0 * c0i[a] + r1 * c1r[a] - q1 * c1i[a] + awgn(rng);
            double xi = r0 * c0i[a] + q0 * c0r[a] + r1 * c1i[a] + q1 * c1r[a] + awgn(rng);
            ant_iq8[i * 8u + 2 * a + 0] = int8_t(std::clamp(std::lround(xr), -127L, 127L));
            ant_iq8[i * 8u + 2 * a + 1] = int8_t(std::clamp(std::lround(xi), -127L, 127L));
        }
    }
    iq27.clear();
    iq27.shrink_to_fit();

    auto cp_acq16 = [&](size_t base_s, int &best_off_out, double &cfo_out, uint32_t &coh_q10_out) {
        double best_m = -1.0, best_e = 1.0;
        int best_off = 0;
        std::complex<double> best_c(0.0, 0.0);
        for (int off = 0; off < OFDM_T; off += 2) {
            std::complex<double> acc(0.0, 0.0);
            double en = 0.0;
            for (int sym = 0; sym < 16; sym++) {
                size_t b = base_s + size_t(sym * OFDM_T + off);
                for (int k = 0; k < OFDM_CP; k += 2) {
                    for (int a = 0; a < 4; a++) {
                        std::complex<double> x0(ant_iq8[(b + k) * 8u + 2 * a], ant_iq8[(b + k) * 8u + 2 * a + 1]);
                        std::complex<double> x1(ant_iq8[(b + k + OFDM_N) * 8u + 2 * a], ant_iq8[(b + k + OFDM_N) * 8u + 2 * a + 1]);
                        acc += std::conj(x0) * x1;
                        en += 0.5 * (std::norm(x0) + std::norm(x1));
                    }
                }
            }
            if (std::abs(acc) > best_m) { best_m = std::abs(acc); best_e = en; best_off = off; best_c = acc; }
        }
        best_off_out = best_off;
        cfo_out = std::atan2(best_c.imag(), best_c.real()) * fs / (2.0 * M_PI * double(OFDM_N));
        coh_q10_out = uint32_t(std::min(1024.0, (best_m / (best_e + 1e-9)) * 1024.0));
    };

    int best_off = 0;
    double cfo_est = 0.0;
    uint32_t coh0 = 0u;
    cp_acq16(0u, best_off, cfo_est, coh0);
    double w_nco = -2.0 * M_PI * cfo_est / fs;

    struct s2_ofdm_demod dem;
    s2_ofdm_demod_init(&dem, 4);
    dem.track = 15u;
    dem.slip  = 1u;

    auto cp_eng_ptr = std::make_unique<struct s2_cp_mrc_engine>();
    struct s2_cp_mrc_engine &cp_eng = *cp_eng_ptr;
    int16_t w4_q15[4 * 2048] = {};
    int16_t y4[4][2048], z_mrc[2048];
    uint8_t gpre_sym[4 * S2_DEM_GPRE_ANT_OFF] = {};
    int16_t z_post[S2_OFDM_GATHER_POST_N * 2];
    uint32_t tbl_full[S2_OFDM_GATHER_PRE_FULL_N];
    uint32_t tbl_fast[4][S2_OFDM_GATHER_PRE_FAST_N];
    uint32_t tbl_post[S2_OFDM_GATHER_POST_N];
    uint8_t  post_half[S2_OFDM_POST_DATA_N];
    float xr[1024], xi[1024], yr[1024], yi[1024];

    ofdm_frontend_t *fe = ofdm_frontend_create(OFDM_BAND_WIDE);
    if (!fe) return 1;
    CheckCtx ctx;
    ofdm_frontend_set_row_cb(fe, on_row_check, &ctx);

    auto q16_shl3 = [](float v) -> int16_t {
        float s = v / 8.0f;
        if (s > 32767.0f) s = 32767.0f;
        if (s < -32768.0f) s = -32768.0f;
        return int16_t(std::lrintf(s));
    };

    std::vector<int16_t> probe_ffts;
    probe_ffts.reserve(16u * 2048u);
    size_t pos = size_t(best_off);
    uint32_t syms_out = 0u, known_builds = 0u, total_builds = 0u;
    uint32_t no_good_chunks = 0u, low_cp_chunks = 0u, good_in_ck = 0u, ck_syms = 0u;
    uint32_t relocks = 0u, frames_pre = 0u;
    int cp_ready = 0;

    auto cp_ontime_q10 = [&](size_t base_s) -> uint32_t {
        std::complex<double> acc(0.0, 0.0);
        double en = 0.0;
        for (int sym = 0; sym < 4; sym++) {
            size_t b = base_s + size_t(sym * 8 * OFDM_T);
            if (b + size_t(OFDM_N + OFDM_CP) >= n27) break;
            for (int k = 0; k < OFDM_CP; k += 2) {
                for (int a = 0; a < 4; a++) {
                    std::complex<double> x0(ant_iq8[(b + k) * 8u + 2 * a], ant_iq8[(b + k) * 8u + 2 * a + 1]);
                    std::complex<double> x1(ant_iq8[(b + k + OFDM_N) * 8u + 2 * a], ant_iq8[(b + k + OFDM_N) * 8u + 2 * a + 1]);
                    acc += std::conj(x0) * x1;
                    en += 0.5 * (std::norm(x0) + std::norm(x1));
                }
            }
        }
        return uint32_t(std::min(1024.0, (std::abs(acc) / (en + 1e-9)) * 1024.0));
    };

    while (pos + size_t(18 * OFDM_T) <= n27) {
        size_t base = pos + size_t(OFDM_CP - 8);
        for (int a = 0; a < 4; a++) {
            for (int k = 0; k < 1024; k++) {
                size_t idx = base + size_t(k);
                double di = double(int(ant_iq8[idx * 8u + 2 * a]) << 4);
                double dq = double(int(ant_iq8[idx * 8u + 2 * a + 1]) << 4);
                double ang = w_nco * double(idx);
                double cs = std::cos(ang), sn = std::sin(ang);
                xr[k] = float(di * cs - dq * sn);
                xi[k] = float(di * sn + dq * cs);
            }
            test_fft1024(xr, xi, yr, yi);
            for (int k = 0; k < 1024; k++) { y4[a][2 * k] = q16_shl3(yr[k]); y4[a][2 * k + 1] = q16_shl3(yi[k]); }
        }
        if (!dem.locked) {
            for (int a = 0; a < 4; a++) probe_ffts.insert(probe_ffts.end(), y4[a], y4[a] + 2048);
            if (probe_ffts.size() >= 16u * 2048u) {
                /* Exercise exact 2-pass 16-FFT (4-sym x 4-ant) detect_shift_ex used by ap_ofdm.c! */
                (void)s2_ofdm_demod_detect_shift_ex(&dem, probe_ffts.data(), 8u, 1, 0);
                (void)s2_ofdm_demod_detect_shift_ex(&dem, probe_ffts.data() + 8u * 2048u, 8u, 0, 1);
                s2_ofdm_demod_build_gather_tables(&dem, tbl_full, tbl_fast, tbl_post, post_half);
                s2_cp_mrc_engine_reset(&cp_eng, 4u, dem.sh, dem.track, dem.slip, dem.level);
                probe_ffts.clear();
                cp_ready = 1;
            }
            pos += size_t(OFDM_T);
            continue;
        }

        int use_full = 1;
        uint8_t pred_ph = 0u;
        s2_ofdm_demod_predict_gather(&dem, 0u, &use_full, &pred_ph);
        const uint32_t *gtbl = use_full ? tbl_full : tbl_fast[pred_ph];
        uint32_t gcnt = use_full ? S2_OFDM_GATHER_PRE_FULL_N : S2_OFDM_GATHER_PRE_FAST_N;
        const int16_t *g_ptrs[4];
        for (int a = 0; a < 4; a++) {
            int16_t *ga = reinterpret_cast<int16_t *>(gpre_sym + size_t(a) * S2_DEM_GPRE_ANT_OFF);
            s2_ofdm_gather_emu(y4[a], ga, gtbl, gcnt);
            g_ptrs[a] = ga;
        }

        float c = 0.0f, g = 0.0f, bpwr = 0.0f;
        int good = 0, need_w = 0, slip_req = 0;
        uint8_t ph = 0u;
        uint32_t sym_idx = 0u;
        s2_ofdm_demod_pre_mrc_gathered_n(&dem, g_ptrs, use_full, pred_ph, 1,
                                         &c, &g, &good, &ph, &bpwr, &need_w, &slip_req, &sym_idx);
        if (good) good_in_ck++;
        if (++ck_syms == 32u) {
            if (good_in_ck >= 4u) no_good_chunks = 0u;
            else no_good_chunks++;
            const uint32_t on_coh = (pos >= size_t(32 * OFDM_T)) ? cp_ontime_q10(pos - size_t(32 * OFDM_T)) : 512u;
            if (on_coh < 240u) low_cp_chunks++;
            else low_cp_chunks = (low_cp_chunks > 2u) ? (low_cp_chunks - 2u) : 0u;
            good_in_ck = 0u;
            ck_syms = 0u;
            if (pos < drop_s0) {
                ofdm_status_t st0;
                ofdm_frontend_status(fe, &st0);
                frames_pre = uint32_t(st0.frames);
            }
            /* Trigger mid-stream 16-sym CP re-acquire + full relock on dropout or off-boundary ISI */
            const uint32_t max_lcp = (dem.evm_avg > 0.16f) ? 8u : 24u;
            if (no_good_chunks >= 20u || low_cp_chunks >= max_lcp) {
                int new_off = 0;
                double new_cfo = 0.0;
                uint32_t coh_re = 0u;
                cp_acq16(pos, new_off, new_cfo, coh_re);
                if (coh_re >= 280u) {
                    pos += size_t(new_off);
                    w_nco = -2.0 * M_PI * new_cfo / fs;
                    s2_ofdm_demod_relock(&dem);
                    dem.locked = 0;
                    cp_ready = 0;
                    probe_ffts.clear();
                    no_good_chunks = 0u;
                    low_cp_chunks = 0u;
                    relocks++;
                    continue;
                }
            }
        }
        if (cp_ready) {
            uint32_t si_arr[4] = { sym_idx, 0u, 0u, 0u };
            uint8_t  uf_arr[4] = { uint8_t(use_full), 0u, 0u, 0u };
            uint8_t  pp_arr[4] = { pred_ph, 0u, 0u, 0u };
            uint8_t  ph_arr[4] = { ph, 0u, 0u, 0u };
            uint8_t  gd_arr[4] = { uint8_t(good), 0u, 0u, 0u };
            float    c_arr[4]  = { c, 0.0f, 0.0f, 0.0f };
            float    g_arr[4]  = { g, 0.0f, 0.0f, 0.0f };
            s2_cp_mrc_engine_ingest_bank_g(&cp_eng, gpre_sym, 1u, si_arr, uf_arr, pp_arr, ph_arr, gd_arr, c_arr, g_arr);
            if (need_w) {
                s2_cp_mrc_engine_build_weights(&cp_eng, 0, g, dem.clip_mask, dem.noise,
                                               dem.pref_re, dem.pref_im, w4_q15, nullptr, nullptr);
                total_builds++;
                if (cp_eng.known_mode) known_builds++;
                dem.g_baked = cp_eng.g_baked;
                dem.known_mode = cp_eng.known_mode;
                dem.weights_valid = 1;
                if (cp_eng.last_w_ratio > 0.0f) {
                    if (dem.pow_avg > 1.0f) dem.pow_avg *= cp_eng.last_w_ratio * cp_eng.last_w_ratio;
                    if (dem.pil_q8_avg > 1.0f) dem.pil_q8_avg *= cp_eng.last_w_ratio;
                }
            }
        }

        for (int k = 0; k < 1024; k++) {
            int32_t zr = 0, zi = 0;
            for (int a = 0; a < 4; a++) {
                int32_t wr = w4_q15[a * 2048 + 2 * k], wi = w4_q15[a * 2048 + 2 * k + 1];
                int32_t yr_k = y4[a][2 * k], yi_k = y4[a][2 * k + 1];
                int32_t pr = (wr * yr_k + wi * yi_k) >> 15;
                int32_t pi = (wr * yi_k - wi * yr_k) >> 15;
                if (pr > 32767) pr = 32767; else if (pr < -32768) pr = -32768;
                if (pi > 32767) pi = 32767; else if (pi < -32768) pi = -32768;
                zr += pr; zi += pi;
                if (zr > 32767) zr = 32767; else if (zr < -32768) zr = -32768;
                if (zi > 32767) zi = 32767; else if (zi < -32768) zi = -32768;
            }
            z_mrc[2 * k] = int16_t(zr);
            z_mrc[2 * k + 1] = int16_t(zi);
        }
        s2_ofdm_gather_emu(z_mrc, z_post, tbl_post, S2_OFDM_GATHER_POST_N);

        struct s2_ofdm_sym_pkt pkt;
        struct s2_ofdm_rot_slice_params rsp;
        std::memset(&pkt, 0, sizeof pkt);
        std::memset(&rsp, 0, sizeof rsp);
        s2_ofdm_demod_prep_slice_dg(&dem, z_post, post_half, c, g - dem.g_baked,
                                    good, ph, bpwr, sym_idx, &pkt, &rsp);
        s2_ofdm_rot_slice_emu(z_mrc, &rsp, pkt.nib);

        if (sym_idx >= 8u) {
            ofdm_frontend_push_s2_pkt(fe, pkt.sym_idx, pkt.ph, pkt.flags, pkt.inner_q15, pkt.evm_q15,
                                      pkt.band_pwr, pkt.dl_iq, pkt.nib, on_frame_check, &ctx);
            syms_out++;
        }
        pos += size_t(OFDM_T);
        if (slip_req != 0) {
            s2_ofdm_demod_shift_ref(&dem, slip_req);
            s2_cp_mrc_engine_shift_ref(&cp_eng, slip_req);
            if (slip_req < 0 && pos >= size_t(-slip_req)) pos -= size_t(-slip_req);
            else if (slip_req > 0) pos += size_t(slip_req);
        }
    }

    ofdm_status_t st;
    ofdm_frontend_status(fe, &st);
    const uint32_t frames_post = (st.frames > frames_pre) ? uint32_t(st.frames - frames_pre) : 0u;
    const bool pass = st.locked && relocks >= 1u && frames_pre >= 2u && frames_post >= 5u &&
                      known_builds >= total_builds - 4u && total_builds > 20u;
    std::printf("[%s] syms=%u sh=%d relocks=%u locked=%d pre=%u post=%u drop=%llu evm=%.1fdB known=%u/%u %s\n",
                label, syms_out, dem.sh, relocks, st.locked, frames_pre, frames_post,
                (unsigned long long)st.dropped, st.evm_db, known_builds, total_builds, pass ? "ok" : "FAIL");
    ofdm_frontend_destroy(fe);
    return pass ? 0 : 1;
}

/* Unit check for Part 1 (signed LO offset DC-hole centering) and Part 2 (host snow-through & LOCK_RESET recovery). */
static int run_dc_hole_and_snow_through_test(const char *label) {
    /* 1. Signed 15-bit LO offset round-trip (-500..+500 kHz) + s2_demod_dc_near @ -92 kHz (K=-3.49) */
    int lo_ok = 1;
    const int test_lo[] = { -500, -92, -58, -1, 0, 1, 92, 500 };
    for (int v : test_lo) {
        uint32_t packed = 0x0fu | (((uint32_t)v & 0x7fffu) << 16) | (1u << 31);
        uint32_t raw    = (packed >> 16) & 0x7fffu;
        int32_t  unpk   = (raw & 0x4000u) ? (int32_t)(raw | 0xffff8000u) : (int32_t)raw;
        if (unpk != v) lo_ok = 0;
    }
    struct s2_ofdm_demod d;
    s2_ofdm_demod_init(&d, 4);
    d.sh      = -1;
    d.dc_skip = 1u;
    d.dc_q8   = (-92000 * 1024) / (int32_t)(27000000u / 256u); /* -893 => K = -3.49 */
    auto dc_near_k = [&](int k) { return s2_demod_dc_near(&d, (k + 1 + d.sh) & 1023); };
    if (!dc_near_k(-4) || !dc_near_k(-3) || !dc_near_k(-2) || dc_near_k(0) || dc_near_k(+4) || dc_near_k(-9)) {
        lo_ok = 0;
    }
    /* 1b. Verify modulo-subcarrier CP CFO unwrap around DSP-NCO baseband offsets (+92 kHz wide, +58 kHz narrow) */
    {
        auto check_unwrap = [&](uint32_t fs_hz, int32_t base_hz, int32_t true_cfo) {
            const int32_t sc_q4   = (int32_t)(fs_hz >> 6);
            const int32_t half_q4 = sc_q4 >> 1;
            int32_t sig_q4 = (base_hz + true_cfo) << 4;
            int32_t k0 = (sig_q4 >= 0) ? ((sig_q4 + half_q4) / sc_q4) : ((sig_q4 - half_q4) / sc_q4);
            int32_t raw_q4 = sig_q4 - k0 * sc_q4;
            int32_t diff_q4 = raw_q4 - (base_hz << 4);
            int32_t k1 = (diff_q4 >= 0) ? ((diff_q4 + half_q4) / sc_q4) : ((diff_q4 - half_q4) / sc_q4);
            int32_t got = (diff_q4 - k1 * sc_q4) >> 4;
            if (std::abs(got - true_cfo) > 1) lo_ok = 0;
        };
        for (int32_t cfo : { -11000, -5000, -500, 0, +500, +3500, +8200, +11500 }) {
            check_unwrap(27000000u, +92000, cfo);
            check_unwrap(27000000u, 0, cfo);
        }
        for (int32_t cfo : { -7000, -3200, 0, +2500, +7000 }) {
            check_unwrap(17000000u, +58000, cfo);
        }
    }

    /* 2. Host snow-through: confirm zero frames on pre-lock noise, pass-through on -5.5 dB flywheeled
     *    snow after SEQ_SYNC lock, 1-header recovery after LOCK_RESET, and drop on pure noise (0 dB). */
    ofdm_frontend_t *fe = ofdm_frontend_create(OFDM_BAND_WIDE);
    if (!fe) return 1;
    int got_frames = 0;
    auto count_cb = [](void *ctx, const uint8_t *, size_t, const ofdm_mode_t *) {
        (*static_cast<int *>(ctx))++;
    };
    static const uint32_t kSeqNeg[2][(OFDM_EQ_NB + 31) / 32] = {
        { 0x7faf0a14u, 0x9363d294u, 0x2b073e69u, 0x1162841du, 0x1b3372a0u, 0x11260c0du, 0xd3b373a3u,
          0xeddae0c0u, 0x69d7cbd7u, 0x1b77dab4u, 0x076ac187u, 0x64c8d0a0u, 0x84090303u, 0xdd1beec9u,
          0x956b870eu, 0x54ec9c69u, 0x844d8b03u, 0x975fefdau, 0x79976bc3u, 0xee98241du, 0x72e0b177u,
          0xf9f2e59au, 0x163861d7u, 0x7debe689u, 0x59e78f1eu, 0xe8906087u, 0x0d0a1377u, 0x0055ea84u },
        { 0x18102264u, 0xf9fbdd99u, 0x8d20e978u, 0x040a9d12u, 0x872effc7u, 0xa54ab7c7u, 0x78d3bfd7u,
          0x91bb562cu, 0x0cb9db1cu, 0xf37edf16u, 0x44a95838u, 0xeb7efd72u, 0xbd5285a1u, 0x1a7c140au,
          0xb95818b3u, 0xe160ebddu, 0x1c12af74u, 0x99b3441au, 0x9db9f958u, 0x951a9f16u, 0x7ec7264eu,
          0xd1a3c72eu, 0x95b9db3cu, 0x6ce1428fu, 0xf3e7cf36u, 0xd5a95a3cu, 0x128624ebu, 0x00abf548u }
    };
    auto fill_nib_seq = [&](uint8_t nib[448], int which) {
        std::memset(nib, 0, 448);
        for (int j = 0; j < OFDM_EQ_NB; j++) {
            uint8_t pos = uint8_t(((kSeqNeg[which][j >> 5] >> (j & 31)) & 1u) ? 0u : 1u);
            uint8_t b = uint8_t(pos | 4u); /* outer real-axis BPSK point */
            if (j & 1) nib[j >> 1] |= uint8_t(b << 4);
            else       nib[j >> 1] |= b;
        }
    };
    auto fill_nib_qam = [&](uint8_t nib[448], int inner_pct, uint32_t seed) {
        std::memset(nib, 0, 448);
        uint32_t x = seed | 1u;
        for (int j = 0; j < OFDM_EQ_NB; j++) {
            x ^= x << 13; x ^= x >> 17; x ^= x << 5;
            uint8_t b = uint8_t(x & 3u);
            if (int((x >> 8) % 100u) >= inner_pct) b |= uint8_t(((x >> 16) & 3u) ? (((x >> 16) & 3u) << 2) : 4u);
            if (j & 1) nib[j >> 1] |= uint8_t(b << 4);
            else       nib[j >> 1] |= b;
        }
    };

    uint8_t nib_fill[448], nib_sync[448], nib_clean[448], nib_snow[448], nib_garbage[448];
    fill_nib_seq(nib_fill, 0);
    fill_nib_seq(nib_sync, 1);
    fill_nib_qam(nib_clean, 25, 0x12345u);
    fill_nib_qam(nib_snow, 46, 0x6789au);   /* heavy snow: 46% inner > old SK_NOISE 0.42 */
    fill_nib_qam(nib_garbage, 55, 0xabcdeu);
    const int16_t dl0[6] = { 0, 0, 0, 0, 0, 0 };
    uint32_t sym = 0u;

    /* (a) Pre-lock pure noise: 600 symbols -> must emit 0 frames */
    for (int i = 0; i < 600; i++, sym++) {
        ofdm_frontend_push_s2_pkt(fe, sym, uint8_t(sym & 3u), 32u, 0, 22000u, 1.0f, dl0, nib_garbage, count_cb, &got_frames);
    }
    const int f_pre_noise = got_frames;

    /* (b) 4 clean 720p60 frames with real long_every=7 cadence (427 on f%7==2, else 426) */
    int f_seq = 0;
    auto push_frame = [&](int send_hdr, int only_sync, uint16_t evm_q15, const uint8_t *data_nib, uint8_t first_flag) {
        const int f_len = OFDM_MODE_720P60.frame + ((f_seq++ % OFDM_MODE_720P60.long_every) == 2 ? 1 : 0);
        for (int k = 0; k < f_len; k++, sym++) {
            const uint8_t *nb = data_nib;
            uint16_t ax_q15 = 0u; /* axes = 0.0 */
            if (send_hdr && k < 16) {
                if (k == 3) { nb = nib_sync; ax_q15 = 29000u; }
                else if (!only_sync && k != 2) { nb = nib_fill; ax_q15 = 29000u; }
            }
            uint8_t fl = uint8_t(1u | 32u | ((k == 0) ? first_flag : 0u));
            ofdm_frontend_push_s2_pkt(fe, sym, uint8_t(sym & 3u), fl, ax_q15, evm_q15, 1.0f, dl0, nb, count_cb, &got_frames);
        }
    };
    for (int f = 0; f < 4; f++) push_frame(1, 0, 1000u, nib_clean, 0u);
    const int f_after_clean = got_frames;

    /* (c) 3 flywheeled heavy-snow frames (no headers detected, -5.5 dB EVM = 0.282 => 9240 Q15, inner=46%) */
    for (int f = 0; f < 3; f++) push_frame(0, 0, 9240u, nib_snow, 0u);
    const int f_after_snow = got_frames;

    /* (d) 2 flywheeled total-loss garbage frames (evm = 0.55 => 18022 Q15 > BAD_SEQ 0.38) -> must drop */
    for (int f = 0; f < 2; f++) push_frame(0, 0, 18022u, nib_garbage, 0u);
    const int f_after_loss = got_frames;

    /* (e) LOCK_RESET followed by 1 frame with ONLY SEQ_SYNC (no 12x SEQ_FILL) -> must recover in 1 frame! */
    push_frame(1, 1, 9240u, nib_snow, 4u); /* flags |= LOCK_RESET on sym 0 */
    push_frame(0, 0, 9240u, nib_snow, 0u);
    const int f_after_rec = got_frames;

    ofdm_frontend_destroy(fe);
    const bool pass = lo_ok && f_pre_noise == 0 && f_after_clean >= 3 &&
                      (f_after_snow - f_after_clean) >= 3 &&
                      (f_after_loss == f_after_snow) &&
                      (f_after_rec > f_after_loss);
    std::printf("[%s] lo_ok=%d pre=%d clean=%d snow=+%d loss=+%d rec=+%d %s\n",
                label, lo_ok, f_pre_noise, f_after_clean,
                f_after_snow - f_after_clean, f_after_loss - f_after_snow, f_after_rec - f_after_loss,
                pass ? "ok" : "FAIL");
    return pass ? 0 : 1;
}

/* Unit check for shadow-candidate pref probing during locked fades:
 *   (a) 260-symbol pure-noise fade (crossing bad_streak=128 & 256): original clean pref MUST stay
 *       intact (never overwritten by single-symbol noise), so symbol 0 after fade is immediately good=1!
 *   (b) 132-symbol unflagged inter-antenna phase scramble (channel H' != H, no explicit reseed_pending):
 *       shadow candidate captures at bad_streak=128, verifies on next sym, promotes coherently into pref,
 *       and recovers good=1 cleanly! */
static int run_shadow_pref_probe_test(const char *label) {
    struct s2_ofdm_demod d;
    s2_ofdm_demod_init(&d, 4);
    d.sh = -1;
    d.locked = 1;
    d.weights_valid = 1u;

    /* Synthetic 4-antenna gathered continual-pilot + DC-hole + comb buffers (148 bins/ant) */
    int16_t gbuf[4][S2_OFDM_GATHER_PRE_FULL_N * 2];
    const int16_t *gptrs[4] = { gbuf[0], gbuf[1], gbuf[2], gbuf[3] };
    std::mt19937 rng(0x50726566u);
    std::normal_distribution<double> n_clean(0.0, 40.0);
    std::normal_distribution<double> n_fade(0.0, 2200.0);

    /* Per-antenna, per-pilot base channel H0 (random phases across 4 antennas & 24 pilots) */
    double h0_re[4][24], h0_im[4][24], h1_re[4][24], h1_im[4][24];
    std::uniform_real_distribution<double> u_ang(-M_PI, M_PI);
    for (int a = 0; a < 4; a++) {
        for (int i = 0; i < 24; i++) {
            double ph0 = u_ang(rng);
            double ph1 = u_ang(rng); /* independent frequency-selective channel H1 != H0 */
            h0_re[a][i] = 3000.0 * std::cos(ph0);
            h0_im[a][i] = 3000.0 * std::sin(ph0);
            h1_re[a][i] = 3000.0 * std::cos(ph1);
            h1_im[a][i] = 3000.0 * std::sin(ph1);
        }
    }

    const float wph = -0.04908738521234052f;
    auto feed_sym = [&](int mode, double sym_phase) -> int {
        std::memset(gbuf, 0, sizeof gbuf);
        for (int a = 0; a < 4; a++) {
            for (int i = 0; i < 24; i++) {
                double re = 0.0, im = 0.0;
                if (mode == 0 || mode == 2) {
                    /* Signal H0 or H1 with exact carrier phase (-wph*(k+1) + sym_phase) */
                    double ang = sym_phase - double(wph) * double(k_s2_ofdm_pilots[i] + 1);
                    double cs = std::cos(ang), sn = std::sin(ang);
                    double hr = (mode == 0) ? h0_re[a][i] : h1_re[a][i];
                    double hi = (mode == 0) ? h0_im[a][i] : h1_im[a][i];
                    re = hr * cs - hi * sn + n_clean(rng);
                    im = hr * sn + hi * cs + n_clean(rng);
                } else {
                    re = n_fade(rng);
                    im = n_fade(rng);
                }
                gbuf[a][2 * i]     = int16_t(std::clamp(std::lround(re), -32767L, 32767L));
                gbuf[a][2 * i + 1] = int16_t(std::clamp(std::lround(im), -32767L, 32767L));
            }
        }
        float c = 0.0f, g = 0.0f, bp = 0.0f;
        int good = 0, need_w = 0, sl = 0;
        uint8_t ph = 0u;
        uint32_t sidx = 0u;
        s2_ofdm_demod_pre_mrc_gathered_n(&d, gptrs, 1, 0u, 1, &c, &g, &good, &ph, &bp, &need_w, &sl, &sidx);
        return good;
    };

    /* 1. Train clean pref on 32 clean H0 symbols */
    for (int s = 0; s < 32; s++) (void)feed_sym(0, 0.3 * double(s));
    float saved_re[4][24], saved_im[4][24];
    std::memcpy(saved_re, d.pref_re, sizeof saved_re);
    std::memcpy(saved_im, d.pref_im, sizeof saved_im);

    /* 2. Inject 260 symbols of pure noise (crosses bad_streak=128 AND 256!) */
    int noise_goods = 0;
    uint32_t max_noise_bs = 0u;
    for (int s = 0; s < 260; s++) {
        noise_goods += feed_sym(1, 0.0);
        if (d.bad_streak > max_noise_bs) max_noise_bs = d.bad_streak;
    }
    int pref_preserved = (std::memcmp(saved_re, d.pref_re, sizeof saved_re) == 0 &&
                          std::memcmp(saved_im, d.pref_im, sizeof saved_im) == 0) ? 1 : 0;

    /* 3. Return to H0 -> VERY FIRST symbol must immediately return good=1! */
    int first_h0_good = feed_sym(0, 0.5);

    /* 4. Unflagged channel scramble H1 (no explicit reseed_pending): should recover after bad_streak=128 */
    int h1_rec_sym = -1;
    for (int s = 0; s < 140; s++) {
        if (feed_sym(2, 0.25 * double(s)) && h1_rec_sym < 0) h1_rec_sym = s;
    }
    int h1_hold_goods = 0;
    for (int s = 0; s < 16; s++) h1_hold_goods += feed_sym(2, 0.25 * double(140 + s));

    const bool pass = (noise_goods <= 2) && (max_noise_bs >= 130u) && pref_preserved && (first_h0_good == 1) &&
                      (h1_rec_sym >= 128 && h1_rec_sym <= 135) && (h1_hold_goods == 16);
    std::printf("[%s] noise_good=%d max_bs=%u preserved=%d imm_rec=%d h1_rec_at=%d h1_hold=%d/16 %s\n",
                label, noise_goods, max_noise_bs, pref_preserved, first_h0_good, h1_rec_sym, h1_hold_goods,
                pass ? "ok" : "FAIL");
    return pass ? 0 : 1;
}

/* Unit check for OSD datalink Hamming-tolerant sync acquisition & burst hold (optimization #2):
 *   (a) Acquire superframe sync with 2 bit errors across the 48 sync bits and decode a valid CRC-8 status packet.
 *   (b) Survive a 1-bit error in a subsequent 6-bit block sync word and decode its payload cleanly.
 *   (c) Hold lock across 7 consecutive corrupted sync words, then drop lock on the 8th. */
static int run_osd_hamming_sync_test(const char *label) {
    ofdm_datalink_t dl;
    ofdm_datalink_init(&dl);

    static const uint8_t kSync[6] = { 1, 0, 0, 1, 1, 1 };
    auto crc8_step = [](uint8_t c, uint8_t v) -> uint8_t {
        c ^= v;
        for (int k = 0; k < 8; k++) c = (c & 0x80u) ? uint8_t(((c << 1) ^ 0xD5u) & 0xFFu) : uint8_t((c << 1) & 0xFFu);
        return c;
    };

    /* Build a valid 21-byte type=0xFF status packet: [0x56, 0x80, 0xFF, 15, payload[15], xor, crc8] */
    uint8_t pkt[21];
    pkt[0] = 0x56u; pkt[1] = 0x80u; pkt[2] = 0xFFu; pkt[3] = 15u;
    for (int i = 0; i < 15; i++) pkt[4 + i] = uint8_t(0x30u + i);
    uint8_t x = 0u, c = 0u;
    for (int i = 0; i < 19; i++) { x ^= pkt[i]; c = crc8_step(c, pkt[i]); }
    pkt[19] = x; pkt[20] = c;

    /* Helper to build one 128-bit coded block (before rate-1/2 K=7 conv encoding). */
    auto build_blk = [&](uint8_t blk[128], int place, int active, const uint8_t bytes15[15], uint8_t sync_flip_mask) {
        std::memset(blk, 0, 128);
        blk[0] = uint8_t(active ? 1 : 0);
        blk[1] = uint8_t(active ? 1 : 0);
        for (int i = 0; i < 6; i++) {
            uint8_t sb = kSync[i] ^ uint8_t(place == 0);
            if ((sync_flip_mask >> i) & 1u) sb ^= 1u;
            blk[2 + i] = sb;
        }
        if (active) {
            uint8_t pay[120];
            std::memset(pay, 0, sizeof pay);
            for (int d = 0; d < 15; d++) {
                for (int i = 0; i < 8; i++) {
                    pay[OFDM_DL_PERM[8 * d + i]] = uint8_t((bytes15[d] >> (7 - i)) & 1u);
                }
            }
            const uint8_t *idle = OFDM_DL_IDLE[place];
            for (int i = 0; i < 120; i++) {
                blk[8 + i] = pay[i] ^ uint8_t((idle[1 + i / 8] >> (7 - i % 8)) & 1u);
            }
        }
    };

    /* Convolutional encoder matching view/ofdm_datalink.c (G0=0x6d -> u=im, G1=0x4f -> v=re).
     * Never zero-pad mid-stream (128 is not a multiple of 3): keep 0..2 residual cells across flushes. */
    int reg = 0;
    std::vector<ofdm_cf_t> cells;
    auto push_bits = [&](const uint8_t *bits, int n, float amp) {
        for (int i = 0; i < n; i++) {
            reg = ((reg << 1) | int(bits[i] & 1u)) & 0x7f;
            float u = (__builtin_parity((unsigned)(reg & 0x6d)) ? 1.0f : -1.0f) * amp;
            float v = (__builtin_parity((unsigned)(reg & 0x4f)) ? 1.0f : -1.0f) * amp;
            cells.push_back({ v, u });
        }
        size_t full = (cells.size() / 3u) * 3u;
        for (size_t i = 0; i < full; i += 3u) ofdm_datalink_push(&dl, &cells[i]);
        cells.erase(cells.begin(), cells.begin() + ptrdiff_t(full));
    };

    /* (a) 8-block superframe with 2 bit errors across the 48 sync bits -> must acquire sync! */
    uint8_t blk[128], b15[15];
    for (int p = 0; p < 8; p++) {
        uint8_t flip = (p == 1) ? 0x01u : (p == 5) ? 0x08u : 0x00u; /* 2 total sync errors */
        build_blk(blk, p, 0, b15, flip);
        push_bits(blk, 128, 1.0f);
    }
    /* 2 active blocks carrying our 21-byte packet:
     * block 8 (place=0) has a 1-bit sync error (must still decode!); block 9 (place=1) is clean. */
    std::memcpy(b15, pkt, 15);
    build_blk(blk, 0, 1, b15, 0x04u);
    push_bits(blk, 128, 1.0f);
    std::memset(b15, 0, 15);
    std::memcpy(b15, pkt + 15, 6);
    build_blk(blk, 1, 1, b15, 0x00u);
    push_bits(blk, 128, 1.0f);
    /* Block 10 (place=2, clean idle) flushes block 9 past the 48-bit Viterbi traceback lag. */
    build_blk(blk, 2, 0, b15, 0x00u);
    push_bits(blk, 128, 1.0f);

    const int synced_a = dl.synced;
    const uint32_t pkts_a = dl.osd.packets;
    const int have_st = dl.osd.have_status && (std::memcmp(dl.osd.status, pkt + 4, 15) == 0);

    /* (b) 7 consecutive severely corrupted sync words (3 bit errors each):
     *     with OFDM_DL_LAG=64, pushing 7 bad blocks + first 72 bits of the 8th bad block flushes
     *     block 10 (clean) + all 7 bad blocks (bad_sync == 7 -> still synced!). */
    for (int k = 0; k < 7; k++) {
        build_blk(blk, (3 + k) % 8, 0, b15, 0x07u);
        push_bits(blk, 128, 1.0f);
    }
    uint8_t blk8[128];
    build_blk(blk8, (3 + 7) % 8, 0, b15, 0x07u);
    push_bits(blk8, 72, 1.0f); /* >= OFDM_DL_LAG (64) so 7th bad block flushes, < 192 so 8th stays buffered */
    const int held_7 = dl.synced && (dl.bad_sync == 7);

    /* (c) Finish 8th bad block + 1 more block to flush it past Viterbi lag -> bad_sync == 8 -> drop sync! */
    push_bits(blk8 + 72, 128 - 72, 1.0f);
    build_blk(blk, (3 + 8) % 8, 0, b15, 0x07u);
    push_bits(blk, 128, 1.0f);
    const int dropped_8 = !dl.synced;

    const bool pass = synced_a && (pkts_a >= 1u) && have_st && held_7 && dropped_8;
    std::printf("[%s] acq_2err=%d pkts=%u status=%d hold7=%d drop8=%d %s\n",
                label, synced_a, pkts_a, have_st, held_7, dropped_8, pass ? "ok" : "FAIL");
    return pass ? 0 : 1;
}

/* Regression test for dangyfpv log findings:
 *  (a) Comb-phase vote excludes empty DC-hole m=13 (n=55, K=-4) and DC-near bins (zero confetti!)
 *  (b) Single-symbol >0.41-sample timing slope spike is clamped (needs 2 consecutive syms to snap)
 *  (c) +-1.20 sample timing oscillation stays inside +-1.35 hysteresis (zero +-2 ping-pong!)
 *  (d) s2_track_guard drops REFRESH on sustained overruns AND restores it after 8 clean windows */
static int run_comb_vote_timing_and_guard_test(const char *label) {
    /* (a) Comb-phase vote immunity to huge spur at n=55 (m=13, ph=3) AND at dc_q8 (m=12, ph=1) */
    struct s2_ofdm_demod d;
    s2_ofdm_demod_init(&d, 4);
    d.sh      = 0;
    d.locked  = 1;
    d.dc_skip = 1u;
    /* Place receiver DC right on comb bin m=12, b=1 -> k = -444 + (1+48)*8 = -52, f = -51 & 1023 = 973 */
    d.dc_q8   = 973 << 8;

    int16_t gbuf[4][S2_OFDM_GATHER_PRE_FULL_N * 2];
    const int16_t *gptrs[4] = { gbuf[0], gbuf[1], gbuf[2], gbuf[3] };
    auto fill_sym = [&](uint8_t true_ph, float slope_rad, bool inject_spurs) {
        std::memset(gbuf, 0, sizeof gbuf);
        const float wph = -0.04908738521234052f;
        for (int a = 0; a < 4; a++) {
            for (int i = 0; i < 24; i++) {
                float k   = float(k_s2_ofdm_pilots[i]);
                float ang = slope_rad * k - wph * (k + 1.0f);
                gbuf[a][2 * i + 0] = int16_t(std::lrintf(8000.0f * std::cos(ang)));
                gbuf[a][2 * i + 1] = int16_t(std::lrintf(8000.0f * std::sin(ang)));
            }
            for (int m = 0; m < 28; m++) {
                for (int b = 0; b < 4; b++) {
                    int gi = 35 + (m << 2) + b;
                    int16_t amp = (b == int(true_ph)) ? 2400 : 1200;
                    gbuf[a][2 * gi + 0] = amp;
                    gbuf[a][2 * gi + 1] = 0;
                }
            }
            if (inject_spurs) {
                /* Massive spur on n=55 (m=13, phase 3) + massive spur on m=12, phase 1 (dc_q8) */
                int gi_hole = 35 + (13 << 2) + 3;
                int gi_dc   = 35 + (12 << 2) + 1;
                gbuf[a][2 * gi_hole + 0] = 30000;
                gbuf[a][2 * gi_dc + 0]   = 30000;
            }
        }
    };

    int ph_wrong = 0;
    for (uint32_t s = 0; s < 32; s++) {
        uint8_t expect_ph = uint8_t((4u - (s & 3u)) & 3u); /* constant off = (ph + s) & 3 == 0 */
        fill_sym(expect_ph, 0.0f, true);
        float c = 0.0f, g = 0.0f, bp = 0.0f;
        int good = 0, need_w = 0, slip = 0;
        uint8_t ph = 0u;
        uint32_t idx = 0u;
        s2_ofdm_demod_pre_mrc_gathered_n(&d, gptrs, 1, expect_ph, 1,
                                         &c, &g, &good, &ph, &bp, &need_w, &slip, &idx);
        if (s >= 4u && ph != expect_ph) ph_wrong++;
    }

    /* (b) Single-symbol outlier spike (>0.41 samp = 0.0050 rad/bin) must NOT snap g_filt! */
    float g_before = d.g_filt;
    fill_sym(uint8_t((4u - (d.sym_in & 3u)) & 3u), 0.0050f, false);
    float c1 = 0.0f, g1 = 0.0f, bp1 = 0.0f;
    int good1 = 0, nw1 = 0, sl1 = 0;
    uint8_t ph1 = 0u; uint32_t idx1 = 0u;
    s2_ofdm_demod_pre_mrc_gathered_n(&d, gptrs, 1, 0u, 1, &c1, &g1, &good1, &ph1, &bp1, &nw1, &sl1, &idx1);
    const bool outlier_clamped = (std::fabs(g1 - g_before) <= 0.0006f);

    /* (c) Oscillating +-1.20 samples (below +-1.35 trigger) must produce ZERO timing slips! */
    int pingpong_slips = 0;
    for (int s = 0; s < 64; s++) {
        float target_samp = ((s / 8) & 1) ? 1.20f : -1.20f;
        float slope = target_samp * (6.283185307f / 1024.0f);
        fill_sym(uint8_t((4u - (d.sym_in & 3u)) & 3u), slope, false);
        float c = 0.0f, g = 0.0f, bp = 0.0f;
        int good = 0, nw = 0, sl = 0;
        uint8_t ph = 0u; uint32_t idx = 0u;
        s2_ofdm_demod_pre_mrc_gathered_n(&d, gptrs, 1, 0u, 1, &c, &g, &good, &ph, &bp, &nw, &sl, &idx);
        if (sl != 0) pingpong_slips++;
    }

    /* (d) s2_track_guard drops REFRESH on 2 bad windows and restores after 8 clean windows */
    struct s2_track_guard tg = { 0u, 0u, 0u, 0u, 0u };
    uint32_t trk = 15u;
    uint32_t ovr = 0u;
    ovr = 5u; trk = s2_track_guard(&tg, 256u, ovr, trk); /* window 1 bad -> prev_bad=1, still 15 */
    const bool still_15 = (trk == 15u);
    ovr = 10u; trk = s2_track_guard(&tg, 300u, ovr, trk); /* window 2 bad -> drops to 12 (bits 0..1 cleared) */
    const bool dropped = ((trk & S2_DEMOD_TRACK_REFRESH) == 0u);
    /* Advance 9 clean windows (0 new overruns) -> must restore to 15! */
    for (uint32_t w = 2u; w <= 10u; w++) {
        trk = s2_track_guard(&tg, w * 256u, ovr, trk);
    }
    const bool restored = (trk == 15u);

    const bool pass = (ph_wrong == 0) && outlier_clamped && (pingpong_slips == 0) &&
                      still_15 && dropped && restored;
    std::printf("[%s] ph_wrong=%d clamp=%d(dg=%.4f) pp_slips=%d guard=%d/%d/%d %s\n",
                label, ph_wrong, int(outlier_clamped), double(g1 - g_before),
                pingpong_slips, int(still_15), int(dropped), int(restored), pass ? "ok" : "FAIL");
    return pass ? 0 : 1;
}

int main(void) {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    ofdm_blocks_init();
    int fail = check_channels();
    fail |= run_comb_vote_timing_and_guard_test("Comb-Vote DC + Timing + TrackGuard ");
    fail |= run_dc_hole_and_snow_through_test("DC-Hole Signed LO + Snow-Through   ");
    fail |= run_shadow_pref_probe_test("Shadow-Candidate pref Probe        ");
    fail |= run_osd_hamming_sync_test("OSD Hamming-Tolerant Sync + Hold   ");
    fail |= run_sparrow2_phase_c_test("Sparrow2 Phase C 2-Ant MRC 720p60", OFDM_MODE_720P60, OFDM_BAND_WIDE, 0x99, -15500.0);
    fail |= run_sparrow2_phase_c_test("Sparrow2 Phase C 2-Ant MRC 540p90", OFDM_MODE_540P90, OFDM_BAND_WIDE, 0xEE,  +8200.0);
    fail |= run_sparrow2_phase_d_4ant_test("Sparrow2 Phase D 4-Ant 8b MRC 720p60", OFDM_MODE_720P60, OFDM_BAND_WIDE, 0xAA, -11200.0, false);
    fail |= run_sparrow2_phase_d_4ant_test("Sparrow2 Phase D 4-Ant Clip Exclude ", OFDM_MODE_720P60, OFDM_BAND_WIDE, 0x99,  +6400.0, true);
    fail |= run_sparrow2_low_snr_fade_test("Sparrow2 Low-SNR + LNA + Noise Fade");
    fail |= run_sparrow2_known_seq_ultralow_test("Sparrow2 Known-LFSR+SEQ +1dB/ant 4A");
    fail |= run_sparrow2_edge_dropout_relock_test("Sparrow2 Edge -1dB/ant + Relock 4A ");

    {
        const uint32_t W = 1280u, H = 720u;
        std::vector<uint8_t> y_good(W * H), uv_good(W * (H / 2u));
        std::vector<uint8_t> y_snow(W * H), uv_snow(W * (H / 2u));
        std::vector<uint8_t> y_solid(W * H, 128u), uv_solid(W * (H / 2u), 128u);
        std::mt19937 qr(0x51415453u);
        for (uint32_t r = 0; r < H; r++) {
            for (uint32_t c = 0; c < W; c++) {
                y_good[r * W + c] = uint8_t(32u + ((c / 160u) * 28u));
                y_snow[r * W + c] = uint8_t(qr() & 0xffu);
            }
        }
        for (uint32_t r = 0; r < H / 2u; r++) {
            for (uint32_t c = 0; c < W; c++) {
                uv_good[r * W + c] = uint8_t(110u + ((c / 320u) * 12u));
                uv_snow[r * W + c] = uint8_t(qr() & 0xffu);
            }
        }
        ofdm_nv12_qa_t qa_g, qa_b;
        ofdm_nv12_qa_init(&qa_g, 1);
        ofdm_nv12_qa_init(&qa_b, 1);
        ofdm_nv12_qa_push(&qa_g, y_good.data(), uv_good.data(), W, H, W);
        for (auto &px : y_good) px = uint8_t(px + 2u);
        ofdm_nv12_qa_push(&qa_g, y_good.data(), uv_good.data(), W, H, W);
        ofdm_nv12_qa_push(&qa_b, y_solid.data(), uv_solid.data(), W, H, W);
        ofdm_nv12_qa_push(&qa_b, y_snow.data(), uv_snow.data(), W, H, W);
        ofdm_nv12_qa_summary_t sg, sb;
        ofdm_nv12_qa_finish(&qa_g, &sg);
        ofdm_nv12_qa_finish(&qa_b, &sb);
        ofdm_nv12_qa_free(&qa_g);
        ofdm_nv12_qa_free(&qa_b);
        const bool qa_ok = (sg.frames == 2 && sg.bad_vis == 0 && sg.y_std >= 15.0 && sg.spat_r >= 0.90 &&
                            sg.uv_jit <= 5.0 && sg.inter_med <= 5.0 && sg.frozen == 0 &&
                            sb.frames == 2 && sb.bad_vis == 2);
        std::printf("[NV12 Pixel-QA Analyzer             ] good(y_std=%.1f spat_r=%.3f uv_jit=%.2f bad=%d) bad_rej=%d/2 %s\n",
                    sg.y_std, sg.spat_r, sg.uv_jit, sg.bad_vis, sb.bad_vis, qa_ok ? "ok" : "FAIL");
        if (!qa_ok) fail = 1;
    }

    std::printf("RESULT: %s\n", fail ? "FAIL" : "ALL PASS");
    return fail;
}
