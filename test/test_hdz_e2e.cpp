/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Host end-to-end verification of mods/hdzero's C11 HDZero decoder against fpvDROID's
 * synthetic HDZero transmitter (fpvDROID/native/tools/hdz_tx.h):
 *   0. the channel table against fpvDROID's (native/dsp/spectrum.h)
 *   1. 40 MS/s 540p60 Narrowband (17 MS/s OFDM) + VTX status packet
 *   2. 40 MS/s 720p60 Wideband (27 MS/s OFDM) + VTX status packet
 *   3. Sparrow2 bw=5 simulation: 30.72 MS/s -> 3:2 shadd16 decimation -> 20.48 MS/s IQ44 -> C11 decoder!
 */
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <cctype>
#include <algorithm>
#include <vector>

#include "hdz_tx.h"
#include "spectrum.h"

extern "C" {
#include "hdz_blocks.h"
#include "hdz_channels.h"
#include "hdz_frontend.h"
#include "hdz_iq.h"
#include "iq_pack.h"
#include "../hook/cp_hdz27.h"
}

struct CheckCtx {
    int frames = 0;
    int w = 0, h = 0;
    const char *mode_name = nullptr;
    std::vector<uint8_t> rgbx;
    std::vector<uint8_t> nv12_y, nv12_uv;
    int bar_checks_ok = 0;
};

static void on_frame_check(void *vctx, const uint8_t *cells, size_t n_cells, const hdz_mode_t *mode) {
    auto *ctx = static_cast<CheckCtx *>(vctx);
    ctx->frames++;
    ctx->w = mode->w;
    ctx->h = mode->h;
    ctx->mode_name = mode->name;

    ctx->rgbx.resize(size_t(mode->w) * size_t(mode->h) * 4u);
    hdz_decode_frame_rgbx(mode, cells, n_cells, ctx->rgbx.data());

    /* Also verify NV12 output matches Y luma of RGBX */
    int stride = mode->w;
    ctx->nv12_y.resize(size_t(stride) * size_t(mode->h));
    ctx->nv12_uv.resize(size_t(stride) * size_t(mode->h / 2));
    hdz_decode_frame_nv12(mode, cells, n_cells, ctx->nv12_y.data(), ctx->nv12_uv.data(), stride);

    /* Sample middle of the 8 color bars at row y = mode->h / 4:
     * bar 0: grey (191,191,191), bar 1: yellow (191,191,0), bar 2: cyan (0,191,191),
     * bar 3: green (0,191,0), bar 4: magenta (191,0,191), bar 5: red (191,0,0),
     * bar 6: blue (0,0,191), bar 7: black (0,0,0) */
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
    }
    if (ok) ctx->bar_checks_ok++;
}

static int run_40m_test(const char *label, const hdz::Mode &tx_mode, hdz_band_t band, uint8_t exp_status) {
    kp::hdztx::Options opt;
    opt.mode = &tx_mode;
    opt.offset_hz = 0.0;
    opt.status = exp_status;
    kp::hdztx::Transmitter tx(opt);

    hdz_frontend_t *fe = hdz_frontend_create(40000000u, 0.0, 8, band);
    if (!fe) return 1;

    CheckCtx ctx;
    std::vector<int16_t> chunk(65536 * 2);
    /* Generate ~0.25 s of 40 MS/s IQ (10M pairs -> ~15 frames at 60 fps) */
    for (int i = 0; i < 160; i++) {
        tx.next(chunk.data(), nullptr, 65536);
        hdz_frontend_push(fe, chunk.data(), 65536, on_frame_check, &ctx);
    }

    hdz_status_t st;
    hdz_frontend_status(fe, &st);
    const hdz_osd_t *osd = hdz_frontend_osd(fe);
    std::printf("[%s] locked=%d mode=%s frames=%llu dropped=%llu evm=%.1fdB osd_pkts=%llu status=0x%02x bar_ok=%d/%d\n",
                label, st.locked, st.mode ? st.mode->name : "?",
                (unsigned long long)st.frames, (unsigned long long)st.dropped, st.evm_db,
                (unsigned long long)osd->packets, osd->have_status ? osd->status[0] : 0,
                ctx.bar_checks_ok, ctx.frames);

    int pass = (st.locked && ctx.frames >= 5 && ctx.bar_checks_ok >= 5
                && osd->have_status && osd->status[0] == exp_status);
    hdz_frontend_destroy(fe);
    return pass ? 0 : 1;
}

/* Linear resampler 40 MS/s -> arbitrary rate (to simulate Sparrow2 RXDFE DMA ring at 30.72 or native 27.00 MS/s) */
static void resample_40_to_rate(const std::vector<int16_t> &in40, double target_msps, std::vector<int16_t> &out) {
    size_t n_in = in40.size() / 2;
    size_t n_out = size_t(double(n_in) * target_msps / 40.0) - 2;
    out.resize(n_out * 2);
    double step = 40.0 / target_msps;
    for (size_t i = 0; i < n_out; i++) {
        double pos = double(i) * step;
        size_t idx = size_t(pos);
        double f = pos - double(idx);
        double re = (1.0 - f) * in40[2 * idx]     + f * in40[2 * (idx + 1)];
        double im = (1.0 - f) * in40[2 * idx + 1] + f * in40[2 * (idx + 1) + 1];
        out[2 * i]     = int16_t(std::lround(re));
        out[2 * i + 1] = int16_t(std::lround(im));
    }
}

static void resample_40_to_3072(const std::vector<int16_t> &in40, std::vector<int16_t> &out3072) {
    resample_40_to_rate(in40, 30.72, out3072);
}

static int run_sparrow2_iq44_test(const char *label, const hdz::Mode &tx_mode, hdz_band_t band,
                                  uint8_t exp_status, double cfo_hz, bool mirror_iq, double dc = 0.0,
                                  bool threaded = false, size_t quiet_pairs = 0, double fade_db = 0.0,
                                  int antennas = 0, double hop_ms = 0.0) {
    kp::hdztx::Options opt;
    opt.mode = &tx_mode;
    opt.offset_hz = cfo_hz;
    opt.status = exp_status;
    kp::hdztx::Transmitter tx(opt);

    const size_t n40 = 10000000;
    std::vector<int16_t> iq40(n40 * 2);
    tx.next(iq40.data(), nullptr, n40);
    if (mirror_iq) {
        for (size_t i = 0; i < n40; i++) iq40[2 * i + 1] = int16_t(-iq40[2 * i + 1]);
    }

    std::vector<int16_t> iq3072;
    resample_40_to_3072(iq40, iq3072);
    if (dc != 0.0) {    /* the receiver's own DC offset (LO leakage), as a part of the signal's RMS */
        double p = 0;
        for (int16_t v : iq3072) p += double(v) * v;
        const double a = dc * std::sqrt(p / double(iq3072.size()));
        for (size_t i = 0; i < iq3072.size(); i += 2) {
            iq3072[i]     = int16_t(std::max(-32768.0, std::min(32767.0, iq3072[i] + a)));
            iq3072[i + 1] = int16_t(std::max(-32768.0, std::min(32767.0, iq3072[i + 1] - 0.6 * a)));
        }
    }

    if (fade_db != 0.0) {   /* fades of fade_db every 60 ms: the radio's shift follows the level frame by frame */
        const double T = 0.06 * 30720000.0;
        for (size_t i = 0; i < iq3072.size() / 2; i++) {
            const double g = std::pow(10.0, -fade_db / 40.0 * (1.0 - std::cos(2.0 * M_PI * double(i) / T)));
            iq3072[2 * i] = int16_t(iq3072[2 * i] * g);
            iq3072[2 * i + 1] = int16_t(iq3072[2 * i + 1] * g);
        }
    }
    if (antennas) {     /* the goggles' antennas: each its own gain, phase and receiver DC (in the signal's RMS) */
        static const double g[2] = { 1.0, 0.7 }, ph[2] = { 0.0, 1.9 }, dcr[2] = { 0.05, -0.12 }, dci[2] = { -0.08, 0.06 };
        double p = 0;
        for (int16_t v : iq3072) p += double(v) * v;
        const double rms = std::sqrt(p / double(iq3072.size()));
        const size_t hop = hop_ms > 0 ? size_t(hop_ms * 30720.0) : 0;
        for (size_t i = 0; i < iq3072.size() / 2; i++) {
            const int a = antennas == 2 ? int(hop ? (i / hop) & 1 : 1) : 1;    /* one antenna: B, the awkward one */
            const double c = g[a] * std::cos(ph[a]), sn = g[a] * std::sin(ph[a]);
            const double xr = iq3072[2 * i], xi = iq3072[2 * i + 1];
            iq3072[2 * i]     = int16_t(std::clamp(xr * c - xi * sn + dcr[a] * rms, -32768.0, 32767.0));
            iq3072[2 * i + 1] = int16_t(std::clamp(xr * sn + xi * c + dci[a] * rms, -32768.0, 32767.0));
        }
    }
    uint32_t peak = 0;
    for (size_t i = 0; i < iq3072.size(); i += 32) {
        uint32_t a = uint32_t(std::abs(int(iq3072[i])));
        if (a > peak) peak = a;
    }
    uint32_t shift = iqp_pick_shift(IQP_FMT_IQ44_20M, peak, 99u);

    size_t n3072 = iq3072.size() / 2;
    std::vector<uint8_t> packed((n3072 / 3) * 2 + 4);
    /* as the hook sends them: frames of FR pairs, each at the shift its own peak picks (iqp_pick_shift) */
    const size_t FR = 8160;
    std::vector<uint8_t> fshift;
    size_t n_packed = 0;
    for (size_t in = 0, cur = 99; in + FR * 3 / 2 <= n3072; in += FR * 3 / 2) {
        uint32_t pk = 0;
        for (size_t i = in; i < in + FR * 3 / 2; i += 16) pk = std::max<uint32_t>(pk, uint32_t(std::abs(int(iq3072[2 * i]))));
        cur = fade_db != 0.0 ? iqp_pick_shift(IQP_FMT_IQ44_20M, pk, uint32_t(cur)) : shift;
        fshift.push_back(uint8_t(cur));
        n_packed += hdz_pack_iq44_20m_ref(iq3072.data() + 2 * in, FR * 3 / 2, uint8_t(cur), packed.data() + n_packed);
    }
    if (quiet_pairs) {  /* the VTX switched on later: first an empty channel, the receiver's 4-bit noise */
        std::mt19937 rng(7);
        std::vector<uint8_t> q(quiet_pairs);
        for (auto &b : q) { int i = int(rng() % 3) - 1, r = int(rng() % 3) - 1; b = uint8_t(((i & 15) << 4) | (r & 15)); }
        packed.resize(n_packed);
        packed.insert(packed.begin(), q.begin(), q.end());
        n_packed += quiet_pairs;
        fshift.insert(fshift.begin(), (quiet_pairs + FR - 1) / FR, uint8_t(shift));
    }

    hdz_frontend_t *fe = hdz_frontend_create(20480000u, 0.0, 8, band);
    hdz_resampler_t rs;
    if (!fe || hdz_resampler_init(&rs, 20480000u, 0.0, band) < 0) return 1;
    if (threaded && hdz_frontend_start_thread(fe) < 0) return 1;

    CheckCtx ctx;
    if (const char *dir = std::getenv("HDZ_E2E_DUMPS")) {   /* the case as the radio's frames (hdzero_view --replay) */
        std::string fn = std::string(dir) + "/";
        for (const char *c = label; *c; c++) fn += std::isalnum((unsigned char)*c) ? *c : '_';
        if (FILE *df = std::fopen((fn + ".bin").c_str(), "wb")) {
            const size_t lead0 = quiet_pairs % FR;
            for (size_t off = 0, k = 0; off < n_packed; k++) {
                const size_t n = std::min<size_t>(k == 0 && lead0 ? lead0 : FR, n_packed - off);
                iqp_frame_hdr h = {};
                h.magic = IQP_MAGIC; h.seq = uint16_t(k); h.fmt = IQP_FMT_IQ44_20M; h.n = uint16_t(n);
                h.shift = fshift[std::min(k, fshift.size() - 1)]; h.peak = uint16_t(std::min<uint32_t>(0xffff, 15u << h.shift));
                std::fwrite(&h, sizeof h, 1, df);
                std::fwrite(packed.data() + off, 1, n, df);
                off += n;
            }
            std::fclose(df);
        }
    }
    std::vector<hdz_cf_t> rs_out(hdz_resampler_capacity(&rs, FR));
    /* the quiet part's frames are FR long from its start; the signal's frames follow it whole */
    const size_t lead = quiet_pairs % FR;
    for (size_t off = 0, k = 0; off < n_packed; k++) {
        size_t n = std::min<size_t>(k == 0 && lead ? lead : FR, n_packed - off);
        size_t got = hdz_resampler_process_iq44(&rs, packed.data() + off, n, fshift[std::min(k, fshift.size() - 1)], rs_out.data());
        off += n;
        hdz_frontend_push_resampled(fe, rs_out.data(), got, on_frame_check, &ctx);
    }
    hdz_frontend_drain(fe);

    hdz_status_t st;
    hdz_frontend_status(fe, &st);
    const hdz_osd_t *osd = hdz_frontend_osd(fe);
    std::printf("[%s] shift=%u locked=%d conj=%d d=%d cp=%.2f hr=%.2f pil=%.2f mode=%s frames=%llu dropped=%llu evm=%.1fdB osd_pkts=%llu status=0x%02x bar_ok=%d/%d\n",
                label, shift, st.locked, st.conj, st.acq_d, st.acq_cp, st.acq_hole, st.acq_pil,
                st.mode ? st.mode->name : "?",
                (unsigned long long)st.frames, (unsigned long long)st.dropped, st.evm_db,
                (unsigned long long)osd->packets, osd->have_status ? osd->status[0] : 0,
                ctx.bar_checks_ok, ctx.frames);

    int pass = (st.locked && st.conj == (mirror_iq ? 1 : 0) && ctx.frames >= 5 && ctx.bar_checks_ok >= 5
                && osd->have_status && osd->status[0] == exp_status);
    hdz_resampler_free(&rs);
    hdz_frontend_destroy(fe);
    return pass ? 0 : 1;
}

/* Simulate Sparrow2 bw=5 tap=1 direct (30.72 MS/s -> IQ44) -> C11 decoder */
static int run_sparrow2_30m_test(const char *label, const hdz::Mode &tx_mode, hdz_band_t band,
                                 uint8_t exp_status, double cfo_hz, bool mirror_iq = false) {
    kp::hdztx::Options opt;
    opt.mode = &tx_mode;
    opt.offset_hz = cfo_hz;
    opt.status = exp_status;
    kp::hdztx::Transmitter tx(opt);

    const size_t n40 = 10000000;
    std::vector<int16_t> iq40(n40 * 2);
    tx.next(iq40.data(), nullptr, n40);
    if (mirror_iq) {
        for (size_t i = 0; i < n40; i++) iq40[2 * i + 1] = int16_t(-iq40[2 * i + 1]);
    }

    std::vector<int16_t> iq3072;
    resample_40_to_3072(iq40, iq3072);

    uint32_t peak = 0;
    for (size_t i = 0; i < iq3072.size(); i += 32) {
        uint32_t a = uint32_t(std::abs(int(iq3072[i])));
        if (a > peak) peak = a;
    }
    uint32_t shift = iqp_pick_shift(IQP_FMT_IQ44_30M, peak, 99u);

    size_t n3072 = iq3072.size() / 2;
    const size_t FR = 32752;
    std::vector<uint8_t> packed(n3072 + 4);
    size_t n_packed = 0;
    for (size_t in = 0; in + FR <= n3072; in += FR) {
        n_packed += hdz_pack_iq44_30m_ref(iq3072.data() + 2 * in, FR, uint8_t(shift), packed.data() + n_packed);
    }

    hdz_frontend_t *fe = hdz_frontend_create(30720000u, 0.0, 8, band);
    hdz_resampler_t rs;
    if (!fe || hdz_resampler_init(&rs, 30720000u, 0.0, band) < 0) return 1;
    if (hdz_frontend_start_thread(fe) < 0) return 1;

    CheckCtx ctx;
    std::vector<hdz_cf_t> rs_out(hdz_resampler_capacity(&rs, FR));
    for (size_t off = 0; off < n_packed;) {
        size_t n = std::min<size_t>(FR, n_packed - off);
        size_t got = hdz_resampler_process_iq44(&rs, packed.data() + off, n, uint8_t(shift), rs_out.data());
        off += n;
        hdz_frontend_push_resampled(fe, rs_out.data(), got, on_frame_check, &ctx);
    }
    hdz_frontend_drain(fe);

    hdz_status_t st;
    hdz_frontend_status(fe, &st);
    const hdz_osd_t *osd = hdz_frontend_osd(fe);
    std::printf("[%s] shift=%u locked=%d conj=%d d=%d cp=%.2f hr=%.2f pil=%.2f mode=%s frames=%llu dropped=%llu evm=%.1fdB osd_pkts=%llu status=0x%02x bar_ok=%d/%d\n",
                label, shift, st.locked, st.conj, st.acq_d, st.acq_cp, st.acq_hole, st.acq_pil,
                st.mode ? st.mode->name : "?",
                (unsigned long long)st.frames, (unsigned long long)st.dropped, st.evm_db,
                (unsigned long long)osd->packets, osd->have_status ? osd->status[0] : 0,
                ctx.bar_checks_ok, ctx.frames);

    int pass = (st.locked && st.conj == (mirror_iq ? 1 : 0) && ctx.frames >= 5 && ctx.bar_checks_ok >= 5
                && osd->have_status && osd->status[0] == exp_status);
    hdz_resampler_free(&rs);
    hdz_frontend_destroy(fe);
    return pass ? 0 : 1;
}

/* Simulate Sparrow2 CP offload: 30.72 MS/s SHARERAM ring -> cp_hdz27_run() (27.00 MS/s IQ44) -> 1:1 bypass -> C11 decoder */
static int run_sparrow2_cp27_test(const char *label, const hdz::Mode &tx_mode, hdz_band_t band,
                                   uint8_t exp_status, double cfo_hz, bool mirror_iq = false) {
    kp::hdztx::Options opt;
    opt.mode = &tx_mode;
    opt.offset_hz = cfo_hz;
    opt.status = exp_status;
    kp::hdztx::Transmitter tx(opt);

    const size_t n40 = 10000000;
    std::vector<int16_t> iq40(n40 * 2);
    tx.next(iq40.data(), nullptr, n40);
    if (mirror_iq) {
        for (size_t i = 0; i < n40; i++) iq40[2 * i + 1] = int16_t(-iq40[2 * i + 1]);
    }

    std::vector<int16_t> iq3072;
    resample_40_to_3072(iq40, iq3072);

    uint32_t peak = 0;
    for (size_t i = 0; i < iq3072.size(); i += 32) {
        uint32_t a = uint32_t(std::abs(int(iq3072[i])));
        if (a > peak) peak = a;
    }
    uint32_t shift = iqp_pick_shift(IQP_FMT_IQ44_27M, peak, 99u);

    /* Lay out a realistic 737,280 B stride-2 SHARERAM ring so cp_hdz27_run() exercises ring wraps */
    const uint32_t RING_SAMPLES = 92160u;
    const uint32_t RING_BYTES = RING_SAMPLES * 8u;
    std::vector<uint32_t> ring(RING_SAMPLES * 2u, 0u);
    const size_t n3072 = iq3072.size() / 2;
    size_t in_cursor = 0;
    auto fill_ring_span = [&](uint32_t dst_byte_off, uint32_t bytes) {
        uint32_t words = bytes / 8u;
        uint32_t idx = dst_byte_off / 8u;
        for (uint32_t k = 0; k < words && in_cursor < n3072; k++, in_cursor++) {
            uint32_t w = (uint16_t)iq3072[2 * in_cursor] | ((uint32_t)(uint16_t)iq3072[2 * in_cursor + 1] << 16);
            ring[(idx * 2u) % (RING_SAMPLES * 2u)] = w;
            idx = (idx + 1u) % RING_SAMPLES;
        }
    };
    fill_ring_span(0u, RING_BYTES);

    cp_hdz27_t cp;
    cp_hdz27_reset(&cp);

    hdz_frontend_t *fe = hdz_frontend_create(27000000u, 0.0, 8, band);
    hdz_resampler_t rs;
    if (!fe || hdz_resampler_init(&rs, 27000000u, 0.0, band) < 0) return 1;
    if (hdz_frontend_start_thread(fe) < 0) return 1;

    CheckCtx ctx;
    const uint32_t FR27 = 16368u;
    std::vector<uint8_t> pkt(FR27);
    std::vector<hdz_cf_t> rs_out(hdz_resampler_capacity(&rs, FR27));
    uint32_t rd_bytes = 0u;
    while (in_cursor < n3072) {
        uint32_t prev_rd = rd_bytes;
        uint32_t pk = cp_hdz27_run(&cp, ring.data(), RING_BYTES, rd_bytes, FR27, shift, pkt.data(), &rd_bytes);
        (void)pk;
        uint32_t consumed = (rd_bytes >= prev_rd) ? (rd_bytes - prev_rd) : (RING_BYTES - prev_rd + rd_bytes);
        fill_ring_span(prev_rd, consumed);
        size_t got = hdz_resampler_process_iq44(&rs, pkt.data(), FR27, uint8_t(shift), rs_out.data());
        hdz_frontend_push_resampled(fe, rs_out.data(), got, on_frame_check, &ctx);
    }
    hdz_frontend_drain(fe);

    hdz_status_t st;
    hdz_frontend_status(fe, &st);
    const hdz_osd_t *osd = hdz_frontend_osd(fe);
    std::printf("[%s] shift=%u locked=%d conj=%d d=%d cp=%.2f hr=%.2f pil=%.2f mode=%s frames=%llu dropped=%llu evm=%.1fdB osd_pkts=%llu status=0x%02x bar_ok=%d/%d\n",
                label, shift, st.locked, st.conj, st.acq_d, st.acq_cp, st.acq_hole, st.acq_pil,
                st.mode ? st.mode->name : "?",
                (unsigned long long)st.frames, (unsigned long long)st.dropped, st.evm_db,
                (unsigned long long)osd->packets, osd->have_status ? osd->status[0] : 0,
                ctx.bar_checks_ok, ctx.frames);

    int pass = (st.locked && st.conj == (mirror_iq ? 1 : 0) && ctx.frames >= 5 && ctx.bar_checks_ok >= 5
                && osd->have_status && osd->status[0] == exp_status);
    hdz_resampler_free(&rs);
    hdz_frontend_destroy(fe);
    return pass ? 0 : 1;
}

/* Simulate Sparrow2 native RXDFE 27.000 MS/s hardware resampler (+500 kHz HW NCO centered -> residual VTX CFO only)
 * -> direct AP IQ44 pack -> 1:1 zero-resample direct_iq44 C11 decoder */
static int run_sparrow2_hw27_test(const char *label, const hdz::Mode &tx_mode, hdz_band_t band,
                                   uint8_t exp_status, double cfo_hz, bool mirror_iq = false) {
    kp::hdztx::Options opt;
    opt.mode = &tx_mode;
    opt.offset_hz = cfo_hz;
    opt.status = exp_status;
    kp::hdztx::Transmitter tx(opt);

    const size_t n40 = 10000000;
    std::vector<int16_t> iq40(n40 * 2);
    tx.next(iq40.data(), nullptr, n40);
    if (mirror_iq) {
        for (size_t i = 0; i < n40; i++) iq40[2 * i + 1] = int16_t(-iq40[2 * i + 1]);
    }

    std::vector<int16_t> iq27;
    resample_40_to_rate(iq40, 27.0, iq27);

    uint32_t peak = 0;
    for (size_t i = 0; i < iq27.size(); i += 32) {
        uint32_t a = uint32_t(std::abs(int(iq27[i])));
        if (a > peak) peak = a;
    }
    uint32_t shift = iqp_pick_shift(IQP_FMT_IQ44_27M, peak, 99u);

    const size_t n27 = iq27.size() / 2;
    const size_t FR = 16368u;
    std::vector<uint8_t> packed(n27 + 4);
    size_t n_packed = 0;
    for (size_t in = 0; in + FR <= n27; in += FR) {
        n_packed += hdz_pack_iq44_30m_ref(iq27.data() + 2 * in, FR, uint8_t(shift), packed.data() + n_packed);
    }

    hdz_frontend_t *fe = hdz_frontend_create(27000000u, 0.0, 8, band);
    hdz_resampler_t rs;
    if (!fe || hdz_resampler_init(&rs, 27000000u, 0.0, band) < 0) return 1;
    if (hdz_frontend_start_thread(fe) < 0) return 1;

    CheckCtx ctx;
    for (size_t off = 0; off < n_packed;) {
        size_t n = std::min<size_t>(FR, n_packed - off);
        hdz_frontend_push_iq44_direct(fe, &rs, packed.data() + off, n, uint8_t(shift), on_frame_check, &ctx);
        off += n;
    }
    hdz_frontend_drain(fe);

    hdz_status_t st;
    hdz_frontend_status(fe, &st);
    const hdz_osd_t *osd = hdz_frontend_osd(fe);
    std::printf("[%s] shift=%u locked=%d conj=%d d=%d cp=%.2f hr=%.2f pil=%.2f mode=%s frames=%llu dropped=%llu evm=%.1fdB osd_pkts=%llu status=0x%02x bar_ok=%d/%d\n",
                label, shift, st.locked, st.conj, st.acq_d, st.acq_cp, st.acq_hole, st.acq_pil,
                st.mode ? st.mode->name : "?",
                (unsigned long long)st.frames, (unsigned long long)st.dropped, st.evm_db,
                (unsigned long long)osd->packets, osd->have_status ? osd->status[0] : 0,
                ctx.bar_checks_ok, ctx.frames);

    int pass = (st.locked && st.conj == (mirror_iq ? 1 : 0) && std::abs(st.acq_d) <= 4 &&
                ctx.frames >= 5 && ctx.bar_checks_ok >= 5 &&
                osd->have_status && osd->status[0] == exp_status);
    hdz_resampler_free(&rs);
    hdz_frontend_destroy(fe);
    return pass ? 0 : 1;
}

/* Every channel we offer is one of HDZero's, at its frequency (L5-L8 were once 4 MHz low: ~240 bins, no lock),
 * and every one of HDZero's in the Sparrow2's range is offered. */
static int check_channels() {
    int fail = 0, in_range = 0;
    for (const auto &c : kp::kHdzChannels) {
        const int mhz = int(c.hz / 1e6);
        if (mhz < 5470 || mhz > 5969) continue;
        in_range++;
        const int i = hdz_ch_index(mhz);
        if (i < 0 || std::strcmp(HDZ_CH[i].label, c.name) != 0) { std::printf("channel %s %d MHz missing\n", c.name, mhz); fail = 1; }
    }
    if (in_range != HDZ_NUM_CH) { std::printf("channels: %d offered, %d of HDZero's in range\n", HDZ_NUM_CH, in_range); fail = 1; }
    std::printf("[channels] %s (%d)\n", fail ? "FAIL" : "ok", HDZ_NUM_CH);
    return fail;
}

int main() {
    hdz_blocks_init();
    int fail = check_channels();
    fail |= run_40m_test("40M 540p60 Narrow", hdz::k540p60, HDZ_BAND_NARROW, 0x33);
    fail |= run_40m_test("40M 720p60 Wide",   hdz::k720p60, HDZ_BAND_WIDE,   0x99);
    fail |= run_sparrow2_iq44_test("Sparrow2 20.48M 540p60",              hdz::k540p60, HDZ_BAND_NARROW, 0x33,     0.0, false);
    fail |= run_sparrow2_iq44_test("Sparrow2 20.48M 540p60 -15.5kHz CFO", hdz::k540p60, HDZ_BAND_NARROW, 0x33, -15500.0, false);
    fail |= run_sparrow2_iq44_test("Sparrow2 20.48M 540p60 Mirrored IQ",  hdz::k540p60, HDZ_BAND_NARROW, 0x33, -15500.0, true);
    fail |= run_sparrow2_iq44_test("Sparrow2 20.48M 540p60 receiver DC",  hdz::k540p60, HDZ_BAND_NARROW, 0x33, -15500.0, false, 1.0);
    /* as on the goggles: the equalizer on its own thread */
    fail |= run_sparrow2_iq44_test("Sparrow2 20.48M 540p60 two threads",  hdz::k540p60, HDZ_BAND_NARROW, 0x33, -15500.0, false, 1.0, true);
    /* fpvDROID #90: tries with no signal keep their sums; a VTX switched on locks as before, on an even and an odd try
     * (100 symbols = 127 200 input pairs later) */
    fail |= run_sparrow2_iq44_test("Sparrow2 20.48M 540p60 VTX on later", hdz::k540p60, HDZ_BAND_NARROW, 0x33, -15500.0, false, 0.0, false, 3000000);
    /* the radio's shift changes as the level moves: the samples must keep their scale across frames */
    fail |= run_sparrow2_iq44_test("Sparrow2 20.48M 540p60 fading, shift per frame", hdz::k540p60, HDZ_BAND_NARROW, 0x33, -15500.0, false, 0.0, false, 0, 12.0);
    /* one antenna, with its own phase, gain and receiver DC (the receiver now keeps one: view.c strongest_antenna) */
    fail |= run_sparrow2_iq44_test("Sparrow2 20.48M 540p60 one antenna", hdz::k540p60, HDZ_BAND_NARROW, 0x33, -15500.0, false, 0.0, false, 0, 0.0, 1);
    (void)run_sparrow2_iq44_test("Sparrow2 20.48M 720p60 one antenna (info)", hdz::k720p60, HDZ_BAND_WIDE, 0x99, -15500.0, false, 0.0, false, 0, 0.0, 1);
    /* two antennas, the radio changing between them every millisecond (RADIO_ALL): what the receiver did before */
    run_sparrow2_iq44_test("Sparrow2 20.48M 540p60 antennas hop 1ms (info)", hdz::k540p60, HDZ_BAND_NARROW, 0x33, -15500.0, false, 0.0, false, 0, 0.0, 2, 1.0);
    fail |= run_sparrow2_iq44_test("Sparrow2 20.48M 540p60 VTX on later+", hdz::k540p60, HDZ_BAND_NARROW, 0x33, -15500.0, false, 0.0, false, 3127200);
    /* Informational: check what 20.48 MS/s sees on Wideband 720p60 (23.4 MHz > 20.48 MHz Nyquist) */
    (void)run_sparrow2_iq44_test("Sparrow2 20.48M 720p60 Wide (info)",    hdz::k720p60, HDZ_BAND_WIDE,   0x99, -15500.0, false);
    /* Sparrow2 bw=5 tap=1 direct (30.72 MS/s IQ44): fits both Wideband 720p60 (27 MS/s) and Narrowband 540p60 */
    fail |= run_sparrow2_30m_test("Sparrow2 30.72M direct 720p60 Wide",   hdz::k720p60, HDZ_BAND_WIDE,   0x99, -15500.0);
    fail |= run_sparrow2_30m_test("Sparrow2 30.72M direct 540p60 Narrow", hdz::k540p60, HDZ_BAND_NARROW, 0x33, -15500.0);
    /* Sparrow2 X.5 MHz LO grid (-500 kHz offset + CFO) */
    fail |= run_sparrow2_30m_test("Sparrow2 30.72M direct 720p60 -500kHz LO", hdz::k720p60, HDZ_BAND_WIDE,   0x99, -515500.0);
    fail |= run_sparrow2_iq44_test("Sparrow2 20.48M 540p60 -500kHz LO",       hdz::k540p60, HDZ_BAND_NARROW, 0x33, -515500.0, false);
    /* Sparrow2 CP offload (30.72 MS/s -> 27.00 MS/s polyphase + 1:1 bypass) */
    fail |= run_sparrow2_cp27_test("Sparrow2 CP 27.0M 720p60 Wide",           hdz::k720p60, HDZ_BAND_WIDE,   0x99,  -15500.0);
    fail |= run_sparrow2_cp27_test("Sparrow2 CP 27.0M 720p60 -500kHz LO",     hdz::k720p60, HDZ_BAND_WIDE,   0x99, -515500.0);
    /* Sparrow2 native RXDFE 27.000 MS/s hardware resampler + +500 kHz HW NCO (centered at d ~ 0) */
    fail |= run_sparrow2_hw27_test("Sparrow2 HW 27.0M 720p60 Wide + NCO",     hdz::k720p60, HDZ_BAND_WIDE,   0x99,  -15500.0);
    fail |= run_sparrow2_hw27_test("Sparrow2 HW 27.0M 720p60 Mirrored + NCO", hdz::k720p60, HDZ_BAND_WIDE,   0x99,  -15500.0, true);
    fail |= run_sparrow2_hw27_test("Sparrow2 HW 27.0M 540p90 Wide + NCO",     hdz::k540p90, HDZ_BAND_WIDE,   0xEE,  +12000.0);
    std::printf("RESULT: %s\n", fail ? "FAIL" : "ALL PASS");
    return fail;
}
