/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * hdzero_view — HDZero 5.8 GHz digital FPV receiver & band scanner for DJI Goggles 3 (tinkerglass).
 *
 * Modes:
 *   hdzero_view -f <mhz> [--band narrow|wide] [--gain <db>] [--osd 0|1]
 *       Opens a full-screen VIDEO0 display immediately, loads the Sparrow2 receive hook,
 *       tunes to <mhz>, streams 20.48 MS/s IQ44, decodes HDZero OFDM to NV12, and listens
 *       to BACK (exit) and UP/DOWN (step HDZero channels live).
 *   hdzero_view scan [--gain <db>] [--out <scan-results.txt>]
 *       Sweeps every HDZero channel the Sparrow2 can tune (hdz_channels.h), measures RF power & HDZero
 *       OFDM cyclic-prefix correlation, and writes scan-results.txt.
 *   hdzero_view --replay <file.cs16 | HDZ_DUMP file> [--rate <hz>] [--band narrow|wide] [--offset <hz>] [--ppm <out.ppm>]
 *       A file of the radio's frames (HDZ_DUMP=<file> on a live run, or test_hdz_e2e's) goes the live path.
 *   hdzero_view load <hook.bin> | stock
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <sched.h>
#include <sys/file.h>
#include <sys/resource.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "tg_contract.h"
#include "tg_hdzero_contract.h"
#include "tg_status.h"

#include "hdz_blocks.h"
#include "hdz_channels.h"
#include "hdz_frontend.h"
#include "hdz_hud.h"
#include "hdz_iq.h"
#include "load.h"
#include "radio.h"
#include "screen.h"

static volatile int g_stop = 0;
static volatile int g_ch_delta = 0;

static void on_sig(int sig) {
    (void)sig;
    g_stop = 1;
}

static int screen_wait_cb(void) {
    return g_stop ? 0 : 1;
}

/* ---- Input thread: BACK exits, UP/DOWN steps HDZero channels ---- */
static pthread_t g_key_th;
static int g_key_started = 0;

static void *key_thread(void *arg) {
    (void)arg;
    char dev_b[64], dev_u[64];
    snprintf(dev_b, sizeof dev_b, "/dev/input/%s", TG_KEY_BACK_DEV);
    snprintf(dev_u, sizeof dev_u, "/dev/input/%s", TG_KEY_UP_DEV);
    int fd_b = open(dev_b, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    int fd_u = (strcmp(dev_b, dev_u) == 0) ? fd_b : open(dev_u, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    struct pollfd pfds[2];
    int nfds = 0;
    if (fd_b >= 0) { pfds[nfds].fd = fd_b; pfds[nfds].events = POLLIN; nfds++; }
    if (fd_u >= 0 && fd_u != fd_b) { pfds[nfds].fd = fd_u; pfds[nfds].events = POLLIN; nfds++; }

    while (!g_stop && nfds > 0) {
        if (poll(pfds, (nfds_t)nfds, 150) <= 0) continue;
        for (int k = 0; k < nfds; k++) {
            if (!(pfds[k].revents & POLLIN)) continue;
            struct input_event ev[16];
            ssize_t n = read(pfds[k].fd, ev, sizeof ev);
            for (ssize_t i = 0; i < n / (ssize_t)sizeof ev[0]; i++) {
                if (ev[i].type != EV_KEY || ev[i].value != 1) continue;
                if (ev[i].code == TG_KEY_BACK_CODE) { g_stop = 1; break; }
                if (ev[i].code == TG_KEY_UP_CODE)   __atomic_fetch_add(&g_ch_delta, -1, __ATOMIC_RELAXED);
                if (ev[i].code == TG_KEY_DOWN_CODE) __atomic_fetch_add(&g_ch_delta, +1, __ATOMIC_RELAXED);
            }
        }
    }
    if (fd_u >= 0 && fd_u != fd_b) close(fd_u);
    if (fd_b >= 0) close(fd_b);
    return NULL;
}

static void keys_start(void) {
    if (!g_key_started) g_key_started = (pthread_create(&g_key_th, NULL, key_thread, NULL) == 0);
}

static void keys_stop(void) {
    if (g_key_started) { pthread_join(g_key_th, NULL); g_key_started = 0; }
}

/* ---- Status file for tinkerglass console Home ---- */
static void write_home_status(const char *tone, const char *value, const char *detail,
                              const char *short_word, int level) {
    const char *run_dir = getenv("TG_RUN_DIR");
    if (!run_dir || !run_dir[0]) return;
    char path[256], body[512], self[64];
    snprintf(path, sizeof path, "%s/status", run_dir);
    tg_status_self(self, sizeof self);
    snprintf(body, sizeof body,
             "%stone=%s\nvalue=%s\ndetail=%s\nshort=%s\nlevel=%d\npill=signal %s - %d\n",
             self, tone, value, detail, short_word, level, tone, level);
    tg_status_store(path, body);
}

/* ---- Live screen helper ---- */
typedef struct {
    int      screen_w, screen_h;
    int      screen_ok;
    pthread_mutex_t screen_mu;
    int      show_osd;
    int      freq_mhz;
    hdz_band_t band;
    hdz_frontend_t *fe;             /* of the current tune; on_live_frame runs on its worker */
    uint64_t shown_frames;
    uint64_t last_frame_us;
    uint64_t tuned_us;
} live_ctx_t;

/* What the status screen shows besides its headline; NULL before the stream runs */
typedef struct {
    int      gain_db;
    uint32_t peak;
    int      sync, locked, video; /* acquisition steps reached */
    double   evm_db, cp;
} live_info_t;

static int link_bars(double evm_db) {
    return evm_db < -18.0 ? 4 : evm_db < -14.0 ? 3 : evm_db < -10.0 ? 2 : 1;
}

static hud_color_t bars_color(int bars) {
    return bars >= 3 ? HUD_GREEN : bars == 2 ? HUD_AMBER : HUD_RED;
}

/* Rough input level: same scale as the scan's estimate */
static int est_dbm(uint32_t peak, int gain_db) {
    return (int)(-95.0 + 20.0 * log10(peak > 1u ? (double)peak : 1.0) - (double)gain_db);
}

/* Caller must hold ctx->screen_mu. */
static void ensure_screen(live_ctx_t *ctx, int w, int h) {
    if (ctx->screen_ok && ctx->screen_w == w && ctx->screen_h == h) return;
    if (ctx->screen_ok) {
        if (screen_resize(w, h) == 0) {
            ctx->screen_w = w;
            ctx->screen_h = h;
        }
        return;
    }
    if (screen_open(w, h, screen_wait_cb) == 0) {
        ctx->screen_ok = 1;
        ctx->screen_w = w;
        ctx->screen_h = h;
    } else {
        ctx->screen_ok = 0;
    }
}

static void draw_link_bars(screen_buf_t *b, int w, int h, int x, int y, int bars, int unit) {
    for (int i = 0; i < 4; i++) {
        int bh = unit * (i + 2);
        hud_fill(b->y, b->uv, w, h, b->stride, x + i * unit * 2, y + unit * 5 - bh, unit + unit / 2, bh,
                 i < bars ? bars_color(bars) : HUD_LINE);
    }
}

/* Laid out like the HDZero goggles' own menu: a dark status bar, a grey panel with red rules left and right, and its
 * scan page's white progress bar with a green fill (here: how far the receiver got, RF -> SYNC -> LOCK -> VIDEO). */
static void draw_status_screen(live_ctx_t *ctx, const char *headline, hud_color_t tone,
                               const char *subline, const live_info_t *in) {
    pthread_mutex_lock(&ctx->screen_mu);
    if (!ctx->screen_ok) {
        const int dw = (ctx->band == HDZ_BAND_NARROW) ? 720 : 1280;
        const int dh = (ctx->band == HDZ_BAND_NARROW) ? 536 : 720;
        ensure_screen(ctx, dw, dh);
    }
    if (!ctx->screen_ok) { pthread_mutex_unlock(&ctx->screen_mu); return; }
    screen_buf_t *b = screen_get();
    if (!b) { pthread_mutex_unlock(&ctx->screen_mu); return; }
    const int W = ctx->screen_w, H = ctx->screen_h, S = b->stride;
    uint8_t *Y = b->y, *UV = b->uv;
    const int ch = hdz_ch_index(ctx->freq_mhz);
    const char *label = ch < 0 ? "CH" : HDZ_CH[ch].label;
    const int px = 24, pw = W - 2 * px, ix = px + 30, iw = pw - 60;
    char t[96];

    hud_fill(Y, UV, W, H, S, 0, 0, W, H, HUD_BG);

    /* status bar */
    hud_fill(Y, UV, W, H, S, 0, 0, W, 40, HUD_BAR);
    hud_text(Y, W, H, S, 14, 10, 3, "HDZERO", 235);
    snprintf(t, sizeof t, "RF: HDZERO %s", label);
    hud_text(Y, W, H, S, 170, 13, 2, t, 235);
    snprintf(t, sizeof t, "%s", ctx->band == HDZ_BAND_NARROW ? "540P60 NARROW" : "WIDE 27M");
    hud_text(Y, W, H, S, W - 14 - hud_text_w(t, 2), 13, 2, t, 235);

    /* panel and its red rules */
    hud_fill(Y, UV, W, H, S, px, 40, pw, H - 40, HUD_PANEL);
    hud_fill(Y, UV, W, H, S, px, 40, 2, H - 40, HUD_RED);
    hud_fill(Y, UV, W, H, S, px + pw - 2, 40, 2, H - 40, HUD_RED);

    /* the channel and its frequency */
    hud_text(Y, W, H, S, ix, 66, 8, label, 235);
    snprintf(t, sizeof t, "%d MHZ", ctx->freq_mhz);
    hud_text(Y, W, H, S, ix + hud_text_w(label, 8) + 28, 74, 3, t, 235);
    if (ch >= 0) hud_text(Y, W, H, S, ix + hud_text_w(label, 8) + 28, 108, 2, HDZ_CH[ch].band, 150);

    /* the progress bar, then the headline and what to do */
    int steps = 0;
    if (in) {
        const int rf = est_dbm(in->peak, in->gain_db) > -85;
        steps = in->video ? 4 : in->locked ? 3 : in->sync ? 2 : rf ? 1 : 0;
    }
    hud_fill(Y, UV, W, H, S, ix, 150, iw, 20, HUD_WHITE);
    if (steps) hud_fill(Y, UV, W, H, S, ix, 150, iw * steps / 4, 20, steps == 4 ? HUD_GREEN : HUD_DGREEN);
    static const char *const names[4] = { "RF", "SYNC", "LOCK", "VIDEO" };
    for (int i = 0; i < 4; i++) {
        const int sx = ix + iw * (i + 1) / 4;
        hud_text(Y, W, H, S, sx - hud_text_w(names[i], 2) - 6, 180, 2, names[i], i < steps ? 235 : 90);
    }
    hud_text_c(Y, UV, W, H, S, ix, 222, 3, headline, tone);
    if (subline) hud_text(Y, W, H, S, ix, 260, 2, subline, 235);

    if (in) {
        /* signal: the goggles' bars, and the numbers */
        const int dbm = est_dbm(in->peak, in->gain_db);
        const int lvl = dbm > -45 ? 5 : dbm > -55 ? 4 : dbm > -65 ? 3 : dbm > -75 ? 2 : dbm > -85 ? 1 : 0;
        hud_text(Y, W, H, S, ix, 318, 2, "SIGNAL", 150);
        for (int i = 0; i < 5; i++) {
            const int bh = 10 + i * 7;
            hud_fill(Y, UV, W, H, S, ix + 100 + i * 14, 340 - bh, 9, bh, i < lvl ? HUD_GREEN : HUD_LINE);
        }
        snprintf(t, sizeof t, "%d DBM", dbm);
        hud_text(Y, W, H, S, ix + 190, 318, 2, t, 235);

        if (in->locked) snprintf(t, sizeof t, "GAIN %d DB   EVM %.1f DB   CP %.2f", in->gain_db, in->evm_db, in->cp);
        else snprintf(t, sizeof t, "GAIN %d DB   CP %.2f", in->gain_db, in->cp);
        hud_text(Y, W, H, S, ix, 364, 2, t, 150);
    }

    /* the key line, at the panel's foot */
    hud_fill(Y, UV, W, H, S, ix, H - 58, iw, 2, HUD_LINE);
    hud_text(Y, W, H, S, ix, H - 40, 2, "UP/DOWN  CHANNEL      BACK  EXIT", 150);
    screen_push(b);
    pthread_mutex_unlock(&ctx->screen_mu);
}

/* The flight controller's OSD (MSP DisplayPort) in the 5x7 font: letters, digits and the few signs it has;
 * Betaflight's own symbols (arrows, battery, ...) are left out. */
static void draw_osd(screen_buf_t *b, const hdz_mode_t *mode, const hdz_osd_t *o) {
    if (o->cols <= 0 || o->rows <= 0) return;
    const int cw = mode->w / o->cols, chh = mode->h / o->rows;
    int scale = cw / 6 < chh / 8 ? cw / 6 : chh / 8;
    if (scale < 1) scale = 1;
    for (int r = 0; r < o->rows && r < HDZ_OSD_ROWS; r++) {
        for (int c = 0; c < o->cols && c < HDZ_OSD_COLS; c++) {
            const uint16_t v = o->cell[r][c];
            if (!((v >= '0' && v <= '9') || (v >= 'A' && v <= 'Z') || (v && strchr(".:-/%()+=", (int)v)))) continue;
            const char s[2] = { (char)v, 0 };
            hud_text_rim(b->y, mode->w, mode->h, b->stride, c * cw + (cw - 5 * scale) / 2,
                         r * chh + (chh - 7 * scale) / 2, scale, s, 235);
        }
    }
}

/* Picture decoding on its own thread: on the goggles' A55 it takes most of a core at 60 frames a second, and on the
 * decoder's thread it held up the symbols behind it until samples were dropped (2026-12-12). The decoder hands each
 * frame's cells over and goes on; a frame that comes while the last one is still drawn replaces the waiting one. */
typedef struct {
    uint8_t          *cells;
    size_t            n, cap;
    const hdz_mode_t *mode;
    hdz_osd_t         osd;
    int               bars;
} pic_frame_t;

typedef struct {
    pic_frame_t     f[2];         /* f[wait]: handed over, not yet taken; the other one is being drawn */
    int             wait, ready, stop;
    uint64_t        replaced;
    pthread_mutex_t mu;
    pthread_cond_t  cv;
    live_ctx_t     *lctx;
} pic_worker_t;

static void show_picture(live_ctx_t *ctx, const pic_frame_t *p) {
    const hdz_mode_t *mode = p->mode;
    pthread_mutex_lock(&ctx->screen_mu);
    ensure_screen(ctx, mode->w, mode->h);
    if (!ctx->screen_ok) { pthread_mutex_unlock(&ctx->screen_mu); return; }
    screen_buf_t *b = screen_get();
    if (!b) { pthread_mutex_unlock(&ctx->screen_mu); return; }
    hdz_decode_frame_nv12(mode, p->cells, p->n, b->y, b->uv, b->stride);
    if (ctx->show_osd) draw_osd(b, mode, &p->osd);

    /* badge: channel, mode and link bars for the first 4 s of a tune, then only while the link is weak (the OSD
     * uses the corners too) */
    if (now_us() - ctx->tuned_us < 4000000u || p->bars <= 2) {
        char badge[48];
        snprintf(badge, sizeof badge, "%s %s", hdz_ch_label(ctx->freq_mhz), mode->name);
        const int bw = hud_text_w(badge, 2) + 58;
        hud_fill(b->y, b->uv, mode->w, mode->h, b->stride, 10, 10, bw, 30, HUD_PANEL);
        hud_text(b->y, mode->w, mode->h, b->stride, 20, 18, 2, badge, 235);
        draw_link_bars(b, mode->w, mode->h, 20 + hud_text_w(badge, 2) + 12, 15, p->bars, 4);
    }
    screen_push(b);
    ctx->shown_frames++;
    ctx->last_frame_us = now_us();
    pthread_mutex_unlock(&ctx->screen_mu);
}

static void *pic_worker_fn(void *arg) {
    pic_worker_t *w = (pic_worker_t *)arg;
    const struct sched_param sp = { .sched_priority = 0 };   /* not the main thread's FIFO it was started with */
    pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);
    pthread_mutex_lock(&w->mu);
    for (;;) {
        while (!w->ready && !w->stop) pthread_cond_wait(&w->cv, &w->mu);
        if (w->stop) break;
        const int mine = w->wait;
        w->wait ^= 1;
        w->ready = 0;
        pthread_mutex_unlock(&w->mu);
        show_picture(w->lctx, &w->f[mine]);
        pthread_mutex_lock(&w->mu);
    }
    pthread_mutex_unlock(&w->mu);
    return NULL;
}

/* on the decoder's thread: the cells are only valid during the call */
static void on_live_frame(void *vctx, const uint8_t *cells, size_t n_cells, const hdz_mode_t *mode) {
    pic_worker_t *w = (pic_worker_t *)vctx;
    hdz_status_t st;
    hdz_frontend_status(w->lctx->fe, &st);
    pthread_mutex_lock(&w->mu);
    pic_frame_t *p = &w->f[w->wait];
    if (w->ready) w->replaced++;
    if (p->cap < n_cells) {
        uint8_t *c = (uint8_t *)realloc(p->cells, n_cells);
        if (!c) { pthread_mutex_unlock(&w->mu); return; }
        p->cells = c;
        p->cap = n_cells;
    }
    memcpy(p->cells, cells, n_cells);
    p->n = n_cells;
    p->mode = mode;
    p->osd = *hdz_frontend_osd(w->lctx->fe);
    p->bars = link_bars(st.evm_db);
    w->ready = 1;
    pthread_cond_signal(&w->cv);
    pthread_mutex_unlock(&w->mu);
}

/* ---- Replay ---- */
typedef struct { const char *ppm_path; int ppm_written; uint64_t frames; uint8_t *rgbx; } replay_ctx_t;

static void on_replay_frame(void *vctx, const uint8_t *cells, size_t n_cells, const hdz_mode_t *mode) {
    replay_ctx_t *ctx = (replay_ctx_t *)vctx;
    ctx->frames++;
    if (ctx->ppm_path) {
        if (!ctx->rgbx) ctx->rgbx = (uint8_t *)malloc((size_t)HDZ_MAX_W * (size_t)HDZ_MAX_H * 4u);
        if (!ctx->rgbx) return;
        hdz_decode_frame_rgbx(mode, cells, n_cells, ctx->rgbx);
        FILE *f = fopen(ctx->ppm_path, "wb");
        if (f) {
            uint8_t row[HDZ_MAX_W * 3u];
            fprintf(f, "P6\n%d %d\n255\n", mode->w, mode->h);
            for (int y = 0; y < mode->h; y++) {
                const uint8_t *src = ctx->rgbx + (size_t)y * (size_t)mode->w * 4u;
                for (int x = 0; x < mode->w; x++) {
                    row[3 * x]     = src[4 * x];
                    row[3 * x + 1] = src[4 * x + 1];
                    row[3 * x + 2] = src[4 * x + 2];
                }
                fwrite(row, 1, (size_t)mode->w * 3u, f);
            }
            fclose(f);
            ctx->ppm_written = 1;
        }
    }
}

/* ---- Band Scanner & Auto-Band Detector: cyclic-prefix correlation ---- */
static double cp_corr_score(const int16_t *iq, size_t pairs, double fs_mhz, int msps) {
    /* Delay = round(1024 * fs_mhz / msps): e.g. 1234 for 17 MS/s @ 20.48, 1165 for 27 MS/s @ 30.72 */
    size_t delay = (size_t)((1024.0 * fs_mhz) / (double)msps + 0.5);
    if (pairs <= delay + 2048u) return 0.0;
    double step = 3.0 * 64.0 * (double)msps / (1056.0 * fs_mhz);
    double re[64] = {0}, im[64] = {0}, pw[64] = {0}, sc[64] = {0};
    double ph = 0.0;
    for (size_t i = 0; i + delay < pairs; i += 3) {
        int b = (int)ph;
        double xr = iq[2 * i], xi = iq[2 * i + 1];
        double ur = iq[2 * (i + delay)], ui = iq[2 * (i + delay) + 1];
        re[b] += xr * ur + xi * ui;
        im[b] += xr * ui - xi * ur;
        pw[b] += xr * xr + xi * xi + ur * ur + ui * ui;
        ph += step;
        if (ph >= 64.0) ph -= 64.0;
    }
    for (int b = 0; b < 64; b++) if (pw[b] > 0.0) sc[b] = 2.0 * hypot(re[b], im[b]) / pw[b];
    for (int i = 1; i < 64; i++) {
        double v = sc[i]; int j = i - 1;
        while (j >= 0 && sc[j] > v) { sc[j + 1] = sc[j]; j--; }
        sc[j + 1] = v;
    }
    return sc[63] - sc[32];
}

static int run_replay(const char *path, uint32_t in_hz, int band_sel, double offset_hz, const char *ppm_path) {
    FILE *f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "hdzero: cannot open %s: %s\n", path, strerror(errno)); return 1; }
    replay_ctx_t rctx = { .ppm_path = ppm_path };
    uint32_t magic = 0;
    if (fread(&magic, sizeof magic, 1, f) == 1 && magic == IQP_MAGIC) {
        /* the radio's frames as HDZ_DUMP wrote them: the live path, frame by frame (resampler with each frame's
         * shift, the equalizer on its own thread), timed against the samples' own time */
        struct iqp_frame_hdr first_h;
        rewind(f);
        uint32_t rate = RADIO_RATE_HDZ20;
        if (fread(&first_h, sizeof first_h, 1, f) == 1) {
            const uint8_t ff = first_h.fmt & IQP_FMT_MASK;
            if (ff == IQP_FMT_IQ44_30M) rate = RADIO_RATE_HDZ30;
            else if (ff == IQP_FMT_IQ44_27M) rate = RADIO_RATE_HDZ27;
        }
        rewind(f);
        hdz_band_t band = (band_sel >= 0) ? (hdz_band_t)band_sel : HDZ_BAND_WIDE;
        if (band_sel < 0) {
            const size_t cap = 65536u;
            int16_t *iq = (int16_t *)malloc(cap * 2u * sizeof *iq);
            uint8_t *tmp = (uint8_t *)malloc(RADIO_FRAME_MAX);
            struct iqp_frame_hdr h;
            size_t got = 0;
            while (iq && tmp && got < cap && fread(&h, sizeof h, 1, f) == 1 && h.magic == IQP_MAGIC &&
                   h.n <= RADIO_FRAME_MAX && fread(tmp, 1, h.n, f) == h.n) {
                size_t take = (got + h.n <= cap) ? h.n : (cap - got);
                if (take > 0) {
                    hdz_unpack_iq44(tmp, take, h.shift, iq + 2u * got);
                    got += take;
                }
            }
            if (iq && got > 4096u) {
                double cp17 = cp_corr_score(iq, got, (double)rate / 1e6, 17);
                double cp27 = cp_corr_score(iq, got, (double)rate / 1e6, 27);
                band = (cp27 >= cp17) ? HDZ_BAND_WIDE : HDZ_BAND_NARROW;
                fprintf(stderr, "hdzero replay: auto-band -> %s (cp17=%.2f cp27=%.2f)\n",
                        hdz_band_name(band), cp17, cp27);
            }
            free(iq); free(tmp);
            rewind(f);
        }
        hdz_frontend_t *fe = hdz_frontend_create(in_hz, offset_hz, 8, band);
        hdz_resampler_t rs;
        if (!fe || hdz_resampler_init(&rs, rate, offset_hz, band) < 0 || hdz_frontend_start_thread(fe) < 0) {
            if (fe) hdz_frontend_destroy(fe);
            fclose(f);
            return 1;
        }
        radio_frame_t *fr = (radio_frame_t *)malloc(sizeof *fr);
        hdz_cf_t *y = (hdz_cf_t *)malloc(hdz_resampler_capacity(&rs, RADIO_FRAME_MAX) * sizeof *y);
        uint64_t pairs = 0, frames = 0, lock_at = 0, rs_us = 0, fe_us = 0;
        const uint64_t t0 = now_us();
        while (fr && y && fread(&fr->u.h, sizeof fr->u.h, 1, f) == 1 && fr->u.h.magic == IQP_MAGIC &&
               fr->u.h.n <= RADIO_FRAME_MAX - sizeof fr->u.h &&
               fread(fr->u.bytes + sizeof fr->u.h, 1, fr->u.h.n, f) == fr->u.h.n) {
            uint64_t ta = now_us(), tb;
            if (rs.up == 1 && rs.down == 1 && rs.cycles_per_sample == 0.0) {
                hdz_frontend_push_iq44_direct(fe, &rs, fr->u.bytes + sizeof fr->u.h, fr->u.h.n, fr->u.h.shift, on_replay_frame, &rctx);
                tb = ta;
            } else {
                size_t n = hdz_resampler_process_iq44(&rs, fr->u.bytes + sizeof fr->u.h, fr->u.h.n, fr->u.h.shift, y);
                tb = now_us();
                hdz_frontend_push_resampled(fe, y, n, on_replay_frame, &rctx);
            }
            uint64_t tc = now_us();
            rs_us += tb - ta;
            fe_us += tc - tb;
            pairs += fr->u.h.n;
            if (!lock_at && (++frames & 63) == 0) {
                hdz_status_t s1;
                hdz_frontend_status(fe, &s1);
                if (s1.locked) lock_at = pairs;
            }
        }
        uint64_t td0 = now_us();
        hdz_frontend_drain(fe);
        fe_us += now_us() - td0;
        const double secs = (double)(now_us() - t0) / 1e6, sig = (double)pairs / (double)rate;
        free(fr); free(y);
        hdz_resampler_free(&rs);
        hdz_status_t st;
        hdz_frontend_status(fe, &st);
        fprintf(stderr, "hdzero replay: %.2f s of radio frames in %.2f s (%.0f %% of real time; rs=%.2fs fe=%.2fs track=%.2fs eq=%.2fs wait=%.2fs), locked after %.0f ms\n",
                sig, secs, 100.0 * secs / (sig + 1e-9), (double)rs_us / 1e6, (double)fe_us / 1e6,
                (double)st.track_us / 1e6, (double)st.eq_us / 1e6, (double)st.wait_us / 1e6,
                lock_at ? 1e3 * (double)lock_at / (double)rate : -1.0);
        const hdz_osd_t *osd = hdz_frontend_osd(fe);
        fprintf(stderr, "hdzero replay: frames=%llu dropped=%llu locked=%d mode=%s evm=%.1fdB cp=%.2f hr=%.2f pil=%.2f osd_pkts=%llu status=0x%02x\n",
                (unsigned long long)st.frames, (unsigned long long)st.dropped, st.locked,
                st.mode ? st.mode->name : "?", st.evm_db, st.acq_cp, st.acq_hole, st.acq_pil,
                (unsigned long long)osd->packets, osd->have_status ? osd->status[0] : 0u);
        free(rctx.rgbx); hdz_frontend_destroy(fe); fclose(f);
        return st.frames > 0 ? 0 : 2;
    }
    rewind(f);
    hdz_band_t band = (band_sel >= 0) ? (hdz_band_t)band_sel : HDZ_BAND_WIDE;
    hdz_frontend_t *fe = hdz_frontend_create(in_hz, offset_hz, 8, band);
    if (!fe) { fclose(f); return 1; }
    int16_t *buf = (int16_t *)malloc(65536u * 2u * sizeof(int16_t));
    if (!buf) { hdz_frontend_destroy(fe); fclose(f); return 1; }
    for (;;) {
        size_t got = fread(buf, 2u * sizeof(int16_t), 65536u, f);
        if (got == 0) break;
        hdz_frontend_push(fe, buf, got, on_replay_frame, &rctx);
    }
    hdz_status_t st;
    hdz_frontend_status(fe, &st);
    fprintf(stderr, "hdzero replay: frames=%llu dropped=%llu locked=%d mode=%s evm=%.1fdB\n",
            (unsigned long long)st.frames, (unsigned long long)st.dropped, st.locked,
            st.mode ? st.mode->name : "?", st.evm_db);
    free(buf); free(rctx.rgbx); hdz_frontend_destroy(fe); fclose(f);
    return st.frames > 0 ? 0 : 2;
}

static int run_scan(int gain_db, const char *hook_path, const char *out_path) {
    int loaded_here = 0;
    if (!radio_hooked()) {
        if (radio_load(hook_path, &g_stop) < 0) return 1;
        loaded_here = 1;
        if (radio_park(8000, &g_stop) < 0) { radio_stock(1); return 1; }
    }
    if (radio_open() < 0) { if (loaded_here) radio_stock(1); return 1; }
    radio_gain(gain_db);

    const size_t cap = 65536u;
    int16_t *iq = (int16_t *)malloc(cap * 2u * sizeof(int16_t));
    if (!iq) { radio_close(); if (loaded_here) radio_stock(1); return 1; }

    char tmp[300];
    snprintf(tmp, sizeof tmp, "%s.tmp", out_path);
    FILE *f = fopen(tmp, "w");

    for (int i = 0; i < HDZ_NUM_CH && !g_stop; i++) {
        if (radio_tune(HDZ_CH[i].freq_mhz) < 0) continue;
        if (radio_start(RADIO_ALL, RADIO_FLAGS_HDZ20) < 0) continue;

        size_t got = 0;
        uint32_t peak_sum = 0, peak_n = 0;
        uint64_t t_start = now_us(), t_first = 0;
        while (!g_stop && got < cap) {
            uint64_t now = now_us();
            if (t_first == 0 && now - t_start > 1500000u) break;
            if (t_first != 0 && now - t_first > 250000u) break;
            radio_frame_t *fr = radio_next(200);
            if (!fr) continue;
            if (t_first == 0) t_first = now_us();
            uint16_t n = fr->u.h.n;
            uint8_t sh = fr->u.h.shift;
            peak_sum += fr->u.h.peak;
            peak_n++;
            size_t take = (got + n <= cap) ? n : (cap - got);
            if (take > 0) {
                hdz_unpack_iq44(fr->u.bytes + sizeof(struct iqp_frame_hdr), take, sh, iq + 2 * got);
                got += take;
            }
            radio_done();
        }
        radio_stop();

        double avg_pk = peak_n ? (double)peak_sum / (double)peak_n : 1.0;
        int est_dbm = (int)(-95.0 + 20.0 * log10(avg_pk > 1.0 ? avg_pk : 1.0) - (double)gain_db);
        double cp17 = cp_corr_score(iq, got, 20.48, 17);
        double cp27 = cp_corr_score(iq, got, 20.48, 27);
        int hit = (cp17 >= 0.18) ? 1 : (cp27 >= 0.18) ? 2 : 0;
        fprintf(stderr, "scan: %s %dMHz pk=%.0f est=%ddBm cp17=%.2f cp27=%.2f hit=%d\n",
                HDZ_CH[i].label, HDZ_CH[i].freq_mhz, avg_pk, est_dbm, cp17, cp27, hit);
        if (f) { fprintf(f, "%s %d %d %.2f %.2f %d\n", HDZ_CH[i].label, HDZ_CH[i].freq_mhz, est_dbm, cp17, cp27, hit); fflush(f); }  /* the picker shows it as it goes */
    }

    if (f) { fclose(f); rename(tmp, out_path); }
    free(iq);
    radio_close();
    if (loaded_here) radio_stock(1);
    return 0;
}

/* The antenna the radio picks as the strongest, over its first frames on this channel (the header's antenna, IQP_FMT
 * high nibble), or 2 (the hook's default). The stream then stays on it: with every antenna (RADIO_ALL) the hook
 * changes over as often as every millisecond, and each change is a step in the channel and in the receiver's DC that
 * the equalizer and the resampler's running mean are wrong about for milliseconds (fpvDROID dsp/hdz/select.h): the
 * prefix was found but the pilots never agreed and the empty centre carriers were full. */
/* Probe strongest antenna and optionally auto-detect Wide (27M) vs Narrow (17M) from cyclic prefix. */
static void probe_channel(int mhz, int auto_band, hdz_band_t fallback_band, int *out_ant, hdz_band_t *out_band) {
    int votes[4] = { 0 }, best = 2;
    const size_t cap = 65536u;
    int16_t *iq = auto_band ? (int16_t *)malloc(cap * 2u * sizeof *iq) : NULL;
    size_t got = 0;
    if (radio_start(RADIO_ALL, RADIO_FLAGS_HDZ20) >= 0) {
        for (int i = 0; i < 120 && !g_stop; i++) {
            radio_frame_t *f = radio_next(200);
            if (!f) break;
            if (i >= 20) votes[(f->u.h.fmt >> 4) & 3]++; /* the first frames: its pick is still settling */
            if (iq && i >= 10 && got < cap) {
                size_t take = (got + f->u.h.n <= cap) ? f->u.h.n : (cap - got);
                if (take > 0) {
                    hdz_unpack_iq44(f->u.bytes + sizeof(struct iqp_frame_hdr), take, f->u.h.shift, iq + 2u * got);
                    got += take;
                }
            }
            radio_done();
        }
        radio_stop();
    }
    for (int a = 0; a < 4; a++) if (votes[a] > votes[best]) best = a;
    *out_ant = best;
    hdz_band_t det = fallback_band;
    if (auto_band && iq && got > 4096u) {
        double cp17 = cp_corr_score(iq, got, 20.48, 17);
        double cp27 = cp_corr_score(iq, got, 20.48, 27);
        if (cp27 >= 0.18 && cp27 >= cp17) det = HDZ_BAND_WIDE;
        else if (cp17 >= 0.18 && cp17 > cp27) det = HDZ_BAND_NARROW;
        fprintf(stderr, "hdzero: probe %d MHz ant=%d cp17=%.2f cp27=%.2f -> %s\n",
                mhz, best, cp17, cp27, hdz_band_name(det));
    }
    *out_band = det;
    free(iq);
    radio_tune(mhz);
}

/* ---- Multi-threaded resampler -> OFDM frontend queue ---- */
#define FE_Q_SLOTS 32
typedef struct {
    hdz_cf_t       *buf[FE_Q_SLOTS];
    uint8_t        *iq_buf[FE_Q_SLOTS];
    uint8_t         iq_shift[FE_Q_SLOTS];
    size_t          len[FE_Q_SLOTS];
    size_t          cap;
    int             direct_iq44;
    hdz_resampler_t *rs;
    unsigned        wr, rd;
    int             stop;
    uint32_t        drops;
    pthread_mutex_t mu;
    pthread_cond_t  cv;
    hdz_frontend_t *fe;
    pic_worker_t   *pic;
} fe_worker_t;

/* Ahead of the goggles' other programs, as in the analog mod, below the radio's reader (10, radio.c): resampler 7,
 * tracker 6, equalizer 5, together about two cores at 540p60 (2026-12-12). The picture thread stays at normal
 * priority: when the cores are short it shows fewer frames instead of the decoder losing samples. */
static void first_in_line(int prio) {
    const struct sched_param sp = { .sched_priority = prio };
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) setpriority(PRIO_PROCESS, 0, -10);
}

static void *fe_worker_fn(void *arg) {
    fe_worker_t *w = (fe_worker_t *)arg;
    first_in_line(5);
    if (hdz_frontend_start_thread(w->fe) < 0) fprintf(stderr, "hdzero: no equalizer thread, decoding on one\n");
    first_in_line(6);           /* the equalizer thread keeps the 5 it was started with */
    for (;;) {
        pthread_mutex_lock(&w->mu);
        while (w->wr == w->rd && !w->stop) pthread_cond_wait(&w->cv, &w->mu);
        if (w->wr == w->rd && w->stop) { pthread_mutex_unlock(&w->mu); break; }
        unsigned idx = w->rd % FE_Q_SLOTS;
        hdz_cf_t *data = w->buf[idx];
        uint8_t *iq_data = w->iq_buf[idx];
        unsigned iq_sh = w->iq_shift[idx];
        size_t n = w->len[idx];
        pthread_mutex_unlock(&w->mu);

        if (w->direct_iq44) hdz_frontend_push_iq44_direct(w->fe, w->rs, iq_data, n, iq_sh, on_live_frame, w->pic);
        else hdz_frontend_push_resampled(w->fe, data, n, on_live_frame, w->pic);

        pthread_mutex_lock(&w->mu);
        w->rd++;
        pthread_mutex_unlock(&w->mu);
    }
    return NULL;
}

/* ---- Live receiver ---- */
enum { RF_BW_AUTO = 0, RF_BW_20 = 20, RF_BW_27_HW = 27, RF_BW_27_CP = 28, RF_BW_30 = 30 };

static int run_live(int freq_mhz, int band_sel, int rf_bw, int use_nco, int gain_db, int show_osd, const char *hook_path) {
    const int auto_band = (band_sel < 0);
    hdz_band_t band = auto_band ? HDZ_BAND_WIDE : (hdz_band_t)band_sel;
    const char *run_dir = getenv("TG_RUN_DIR");
    if (run_dir && run_dir[0] && !isatty(STDERR_FILENO)) {
        char logp[256];
        snprintf(logp, sizeof logp, "%s/%s", run_dir, TG_HDZERO_LOG_FILE);
        if (freopen(logp, "a", stderr)) setvbuf(stderr, NULL, _IOLBF, 0);
    }

    char lockp[256];
    snprintf(lockp, sizeof lockp, "%s/view.lock", (run_dir && run_dir[0]) ? run_dir : "/tmp");
    int lock_fd = open(lockp, O_CREAT | O_RDWR | O_CLOEXEC, 0666);
    if (lock_fd >= 0 && flock(lock_fd, LOCK_EX | LOCK_NB) < 0) {
        fprintf(stderr, "hdzero: another instance is already running\n");
        close(lock_fd);
        return 1;
    }

    live_ctx_t lctx = { .show_osd = show_osd, .freq_mhz = freq_mhz, .band = band };
    pthread_mutex_init(&lctx.screen_mu, NULL);
    keys_start();
    first_in_line(7);
    draw_status_screen(&lctx, "STARTING", HUD_WHITE, "LOADING THE SPARROW2 RECEIVE HOOK", NULL);
    if (!lctx.screen_ok) {
        fprintf(stderr, "hdzero: failed to open display\n");
        goto out_screen;
    }

    char detail[96];
    snprintf(detail, sizeof detail, "%s %d MHz (%s)", hdz_ch_label(freq_mhz), freq_mhz, hdz_band_name(band));
    write_home_status("amber", "Starting", detail, "Start", 0);

    int loaded_here = 0;
    if (!radio_hooked()) {
        fprintf(stderr, "hdzero: loading Sparrow2 receive hook from %s\n", hook_path);
        if (radio_load(hook_path, &g_stop) < 0) {
            fprintf(stderr, "hdzero: failed to load radio hook\n");
            draw_status_screen(&lctx, "RADIO HOOK FAILED", HUD_RED, "SEE HDZERO LOG", NULL);
            usleep(2000000);
            goto out_screen;
        }
        loaded_here = 1;
        draw_status_screen(&lctx, "STARTING", HUD_WHITE, "PARKING THE O4 RADIO", NULL);
        if (radio_park(8000, &g_stop) < 0) {
            fprintf(stderr, "hdzero: radio park timed out\n");
            draw_status_screen(&lctx, "RADIO DID NOT START", HUD_RED, "SEE HDZERO LOG", NULL);
            usleep(2000000);
            radio_stock(1);
            goto out_screen;
        }
    }

    if (radio_open() < 0) {
        fprintf(stderr, "hdzero: radio_open failed\n");
        draw_status_screen(&lctx, "NO RADIO", HUD_RED, "SEE HDZERO LOG", NULL);
        usleep(2000000);
        if (loaded_here) radio_stock(1);
        goto out_screen;
    }

    int ch_idx = hdz_ch_index(freq_mhz);
    if (ch_idx < 0) ch_idx = 0;
    int again = 0;          /* unlocked too long on this channel: the strongest antenna again */
    int cur_gain = gain_db; /* kept over a new antenna: the AGC took seconds to come back up */

    while (!g_stop) {
        lctx.freq_mhz = freq_mhz;
        lctx.tuned_us = now_us();
        snprintf(detail, sizeof detail, "%s %d MHz (%s)", hdz_ch_label(freq_mhz), freq_mhz, hdz_band_name(band));
        if (!again) {
            draw_status_screen(&lctx, "TUNING", HUD_WHITE, NULL, NULL);
            cur_gain = gain_db;
        }
        again = 0;
        radio_gain(cur_gain);
        if (radio_tune(freq_mhz) < 0) {
            fprintf(stderr, "hdzero: radio_tune(%d) failed\n", freq_mhz);
            draw_status_screen(&lctx, "TUNE FAILED", HUD_RED, "SEE HDZERO LOG", NULL);
            usleep(2000000);
            break;
        }
        int ant = 2;
        probe_channel(freq_mhz, auto_band, band, &ant, &band);
        lctx.band = band;
        snprintf(detail, sizeof detail, "%s %d MHz (%s)", hdz_ch_label(freq_mhz), freq_mhz, hdz_band_name(band));
        const int eff_bw = (rf_bw != RF_BW_AUTO) ? rf_bw : (band == HDZ_BAND_WIDE ? RF_BW_27_HW : RF_BW_20);
        uint32_t r_flags = (eff_bw == RF_BW_20)    ? RADIO_FLAGS_HDZ20 :
                           (eff_bw == RF_BW_30)    ? RADIO_FLAGS_HDZ30 :
                           (eff_bw == RF_BW_27_CP) ? RADIO_FLAGS_HDZ27_CP : RADIO_FLAGS_HDZ27_HW;
        if (!use_nco) r_flags &= ~IQP_F_NCO_500K;
        if (radio_start(1 << ant, r_flags) < 0) {
            fprintf(stderr, "hdzero: radio_start failed\n");
            draw_status_screen(&lctx, "STREAM FAILED", HUD_RED, "SEE HDZERO LOG", NULL);
            usleep(2000000);
            break;
        }

        radio_frame_t *first_f = NULL;
        for (int w = 0; w < 8 && !g_stop && !first_f; w++) {
            first_f = radio_next(250);
            if (!first_f) {
                radio_stats_t rst;
                radio_stats(&rst);
                if (rst.failed) break;
            }
        }
        if (!first_f) {
            radio_stop();
            if (g_stop) break;
            fprintf(stderr, "hdzero: radio stream failed before first frame\n");
            draw_status_screen(&lctx, "STREAM LOST", HUD_RED, "PRESS BACK AND START AGAIN", NULL);
            usleep(2000000);
            break;
        }
        const uint8_t first_fmt = first_f->u.h.fmt & IQP_FMT_MASK;
        radio_stats_t first_st;
        radio_stats(&first_st);
        const uint32_t r_rate = (first_fmt == IQP_FMT_IQ44_27M) ? RADIO_RATE_HDZ27 :
                                (first_fmt == IQP_FMT_IQ44_30M) ? RADIO_RATE_HDZ30 : RADIO_RATE_HDZ20;
        const char *bw_tag = (first_fmt == IQP_FMT_IQ44_27M) ? (first_st.hw27 ? "bw5-27M-hw" : "bw5-27M-cp") :
                             (first_fmt == IQP_FMT_IQ44_30M) ? "bw5-30M" : "bw5-20M";

        hdz_frontend_t *fe = hdz_frontend_create(r_rate, 0.0, 8, band);
        hdz_resampler_t rs;
        if (!fe || hdz_resampler_init(&rs, r_rate, 0.0, band) < 0) {
            if (fe) hdz_frontend_destroy(fe);
            radio_done();
            radio_stop();
            break;
        }
        lctx.fe = fe;
        lctx.last_frame_us = 0;

        fe_worker_t wk;
        memset(&wk, 0, sizeof wk);
        pthread_mutex_init(&wk.mu, NULL);
        pthread_cond_init(&wk.cv, NULL);
        wk.cap = hdz_resampler_capacity(&rs, RADIO_FRAME_MAX);
        pic_worker_t pic;
        memset(&pic, 0, sizeof pic);
        pthread_mutex_init(&pic.mu, NULL);
        pthread_cond_init(&pic.cv, NULL);
        pic.lctx = &lctx;
        pthread_t pic_th;
        pthread_create(&pic_th, NULL, pic_worker_fn, &pic);

        const int direct_iq44 = (rs.up == 1 && rs.down == 1 && rs.cycles_per_sample == 0.0);
        wk.direct_iq44 = direct_iq44;
        wk.rs = &rs;
        wk.fe = fe;
        wk.pic = &pic;
        for (int s = 0; s < FE_Q_SLOTS; s++) {
            if (direct_iq44) wk.iq_buf[s] = (uint8_t *)malloc(RADIO_FRAME_MAX);
            else wk.buf[s] = (hdz_cf_t *)malloc(wk.cap * sizeof(hdz_cf_t));
        }
        pthread_t fe_th;
        pthread_create(&fe_th, NULL, fe_worker_fn, &wk);

        uint64_t last_ui = 0, last_log = now_us(), last_agc = now_us();
        uint32_t last_peak = 0, usb_frames = 0, prev_usb = 0;
        write_home_status("amber", "Searching", detail, "Search", 0);
        uint64_t locked_us = now_us();
        static FILE *dump;
        static int dumped;
        if (!dumped && getenv("HDZ_DUMP")) { dump = fopen(getenv("HDZ_DUMP"), "wb"); dumped = 1; }
        fprintf(stderr, "hdzero: tuned %d MHz (%s, %.2f MS/s IQ44, %s, gain %d dB, antenna %d)\n",
                freq_mhz, hdz_band_name(band), (double)r_rate / 1e6, bw_tag, cur_gain, ant);

        while (!g_stop) {
            int delta = __atomic_exchange_n(&g_ch_delta, 0, __ATOMIC_RELAXED);
            if (delta != 0) {
                ch_idx = ((ch_idx + delta) % HDZ_NUM_CH + HDZ_NUM_CH) % HDZ_NUM_CH;
                freq_mhz = HDZ_CH[ch_idx].freq_mhz;
                break; /* retune */
            }
            radio_frame_t *f = first_f ? first_f : radio_next(250);
            first_f = NULL;
            if (!f) {
                radio_stats_t rst;
                radio_stats(&rst);
                if (rst.failed) {
                    fprintf(stderr, "hdzero: radio stream failed (frames=%u restarts=%u)\n", rst.frames, rst.restarts);
                    draw_status_screen(&lctx, "STREAM LOST", HUD_RED, "PRESS BACK AND START AGAIN", NULL);
                    usleep(2000000);
                    break;
                }
                continue;
            }
            uint16_t n = f->u.h.n;
            last_peak = f->u.h.peak;
            usb_frames++;
            if (dump && (ftell(dump) > 0 || f->u.h.peak >= 600u)) {   /* HDZ_DUMP=<file>: the radio's frames from the first
                                                                    strong one on, up to 16 MiB (development) */
                fwrite(f->u.bytes, 1, sizeof(struct iqp_frame_hdr) + n, dump);
                if (ftell(dump) > (16 << 20)) { fclose(dump); dump = NULL; fprintf(stderr, "hdzero: dump done\n"); }
            }

            pthread_mutex_lock(&wk.mu);
            int full = (wk.wr - wk.rd) >= FE_Q_SLOTS;
            unsigned slot = wk.wr % FE_Q_SLOTS;
            pthread_mutex_unlock(&wk.mu);
            if (!full) {
                if (direct_iq44) {
                    memcpy(wk.iq_buf[slot], f->u.bytes + sizeof(struct iqp_frame_hdr), n);
                    wk.len[slot] = n;
                    wk.iq_shift[slot] = f->u.h.shift;
                } else {
                    wk.len[slot] = hdz_resampler_process_iq44(&rs, f->u.bytes + sizeof(struct iqp_frame_hdr), n, f->u.h.shift, wk.buf[slot]);
                }
                radio_done();
                pthread_mutex_lock(&wk.mu);
                wk.wr++;
                pthread_cond_signal(&wk.cv);
                pthread_mutex_unlock(&wk.mu);
            } else {
                radio_done();
                wk.drops++;
            }

            uint64_t now = now_us();
            /* Simple AGC: prevent ADC clipping (pk=2047) on close VTX and boost weak signals */
            if (now - last_agc >= 500000u) {
                last_agc = now;
                int ng = cur_gain;
                hdz_status_t ast;
                hdz_frontend_status(fe, &ast);
                const int locked = ast.locked;
                /* locked: down only against clipping, each step is one the equalizer has to follow */
                if (last_peak > (locked ? 1500u : 1350u) && cur_gain > RADIO_GAIN_MIN) ng = cur_gain - 6;
                else if (!locked && last_peak < 180u && cur_gain < 35) ng = cur_gain + 6;
                if (locked) locked_us = now;
                else if (now - locked_us > 3000000u) { again = 1; break; }
                if (ng != cur_gain) { cur_gain = ng; radio_gain(cur_gain); }
            }
            if (now - last_ui >= 250000u && (now - lctx.last_frame_us >= 500000u)) {
                last_ui = now;
                hdz_status_t st;
                hdz_frontend_status(fe, &st);
                live_info_t in = { .gain_db = cur_gain, .peak = last_peak, .sync = st.acq_cp >= 0.5f,
                                   .locked = st.locked, .video = 0, .evm_db = st.evm_db, .cp = st.acq_cp };
                const int waited = now - lctx.tuned_us > 4000000u;
                const char *hint = st.locked ? "WAITING FOR A WHOLE FRAME"
                                 : !waited ? "LOOKING FOR AN HDZERO SIGNAL"
                                 : in.sync ? "SIGNAL SEEN, NO LOCK YET"
                                 : est_dbm(last_peak, cur_gain) > -85 ? (band == HDZ_BAND_WIDE ? "SIGNAL TOO WEAK OR UNSUPPORTED MODE" : "SET THE VTX TO 540P60 NARROWBAND")
                                 : "NO SIGNAL: CHECK VTX CHANNEL AND POWER";
                draw_status_screen(&lctx, lctx.shown_frames ? "PICTURE LOST" : st.locked ? "LOCKED" : "SEARCHING",
                                   lctx.shown_frames ? HUD_RED : st.locked ? HUD_GREEN : HUD_AMBER, hint, &in);
            }
            if (now - last_log >= 2000000u) {
                last_log = now;
                hdz_status_t st;
                hdz_frontend_status(fe, &st);
                radio_stats_t rst;
                radio_stats(&rst);
                uint32_t df = usb_frames - prev_usb; prev_usb = usb_frames;
                /* cyc: the hook's packer, core cycles a sample; its budget at 620 MHz and 20.48 MS/s is about 30 */
                fprintf(stderr, "hdzero: %dMHz usb/2s=%u ovr=%u rlost=%llu qdrop=%u cyc=%.1f g=%ddB pk=%u locked=%d conj=%d cp=%.2f hr=%.2f pil=%.2f d=%d mode=%s frames=%llu shown=%llu evm=%.1fdB\n",
                        freq_mhz, df, rst.overruns, (unsigned long long)rst.ring_lost, wk.drops,
                        rst.packed ? (double)rst.pack_cycles / (double)rst.packed : 0.0,
                        cur_gain, last_peak, st.locked, st.conj, st.acq_cp, st.acq_hole, st.acq_pil, st.acq_d,
                        st.mode ? st.mode->name : "?",
                        (unsigned long long)st.frames, (unsigned long long)lctx.shown_frames, st.evm_db);
                if (st.locked) {
                    char val[64];
                    snprintf(val, sizeof val, "%s %.0fdB", st.mode ? st.mode->name : "HDZ", -st.evm_db);
                    write_home_status("green", val, detail, "Live", link_bars(st.evm_db));
                } else {
                    write_home_status("amber", "Searching", detail, "Wait", 0);
                }
            }
        }
        pthread_mutex_lock(&wk.mu);
        wk.stop = 1;
        pthread_cond_signal(&wk.cv);
        pthread_mutex_unlock(&wk.mu);
        pthread_join(fe_th, NULL);
        pthread_mutex_lock(&pic.mu);
        pic.stop = 1;
        pthread_cond_signal(&pic.cv);
        pthread_mutex_unlock(&pic.mu);
        pthread_join(pic_th, NULL);
        free(pic.f[0].cells);
        free(pic.f[1].cells);
        pthread_mutex_destroy(&pic.mu);
        pthread_cond_destroy(&pic.cv);
        lctx.fe = NULL;
        lctx.shown_frames = 0;
        for (int s = 0; s < FE_Q_SLOTS; s++) { free(wk.buf[s]); free(wk.iq_buf[s]); }
        pthread_mutex_destroy(&wk.mu);
        pthread_cond_destroy(&wk.cv);
        hdz_resampler_free(&rs);
        hdz_frontend_destroy(fe);
        radio_stop();
        if (lctx.freq_mhz == freq_mhz && !again) break; /* exited due to stop or failure, not retune */
    }

    radio_close();
    if (loaded_here) {
        draw_status_screen(&lctx, "STOPPING", HUD_WHITE, "RESTORING THE O4 RADIO", NULL);
        fprintf(stderr, "hdzero: restoring stock O4 radio firmware\n");
        radio_stock(1);
    }

out_screen:
    if (lctx.screen_ok) screen_close();
    pthread_mutex_destroy(&lctx.screen_mu);
    keys_stop();
    write_home_status("grey", "Off", "Stock O4 restored", "Off", 0);
    if (lock_fd >= 0) close(lock_fd);
    return 0;
}

int main(int argc, char **argv) {
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    hdz_blocks_init();

    const char *hook_path = TG_PATH_CURRENT "/mods/hdzero/assets/radio_hook.bin";
    if (argc >= 2 && strcmp(argv[1], "stock") == 0) return radio_stock(1) == 0 ? 0 : 1;
    if (argc >= 3 && strcmp(argv[1], "load") == 0) return radio_load(argv[2], &g_stop) == 0 ? 0 : 1;

    if (argc >= 2 && strcmp(argv[1], "scan") == 0) {
        int gain_db = 12;
        const char *out_path = NULL;
        for (int i = 2; i < argc; i++) {
            if (strcmp(argv[i], "--gain") == 0 && i + 1 < argc) gain_db = atoi(argv[++i]);
            else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) out_path = argv[++i];
            else if (strcmp(argv[i], "--hook") == 0 && i + 1 < argc) hook_path = argv[++i];
        }
        char def_out[256];
        if (!out_path) {
            const char *dd = getenv("TG_DATA_DIR");
            snprintf(def_out, sizeof def_out, "%s/scan-results.txt", dd && *dd ? dd : "/tmp");
            out_path = def_out;
        }
        return run_scan(gain_db, hook_path, out_path);
    }

    int freq_mhz = TG_HDZERO_DEFAULT_FREQ;
    int gain_db = 12, show_osd = 1, rf_bw = RF_BW_AUTO, use_nco = 1;
    int band_sel = -1;
    const char *replay_path = NULL, *ppm_path = NULL;
    uint32_t replay_rate = 40000000u;
    double offset_hz = 0.0;

    for (int i = 1; i < argc; i++) {
        if ((strcmp(argv[i], "-f") == 0 || strcmp(argv[i], "--freq") == 0) && i + 1 < argc) freq_mhz = atoi(argv[++i]);
        else if (strcmp(argv[i], "--band") == 0 && i + 1 < argc) {
            const char *b = argv[++i];
            band_sel = (strcmp(b, "wide") == 0) ? HDZ_BAND_WIDE : (strcmp(b, "narrow") == 0) ? HDZ_BAND_NARROW : -1;
        }
        else if (strcmp(argv[i], "--bw") == 0 && i + 1 < argc) {
            const char *w = argv[++i];
            if (strcmp(w, "20") == 0) rf_bw = RF_BW_20;
            else if (strcmp(w, "27") == 0 || strcmp(w, "27hw") == 0) rf_bw = RF_BW_27_HW;
            else if (strcmp(w, "27cp") == 0) rf_bw = RF_BW_27_CP;
            else if (strcmp(w, "30") == 0) rf_bw = RF_BW_30;
            else rf_bw = -1;
        }
        else if (strcmp(argv[i], "--nco") == 0 && i + 1 < argc) use_nco = atoi(argv[++i]) != 0;
        else if (strcmp(argv[i], "--gain") == 0 && i + 1 < argc) gain_db = atoi(argv[++i]);
        else if (strcmp(argv[i], "--osd") == 0 && i + 1 < argc) show_osd = atoi(argv[++i]);
        else if (strcmp(argv[i], "--hook") == 0 && i + 1 < argc) hook_path = argv[++i];
        else if (strcmp(argv[i], "--replay") == 0 && i + 1 < argc) replay_path = argv[++i];
        else if (strcmp(argv[i], "--rate") == 0 && i + 1 < argc) replay_rate = (uint32_t)strtoul(argv[++i], NULL, 10);
        else if (strcmp(argv[i], "--offset") == 0 && i + 1 < argc) offset_hz = atof(argv[++i]);
        else if (strcmp(argv[i], "--ppm") == 0 && i + 1 < argc) ppm_path = argv[++i];
    }

    if (replay_path) return run_replay(replay_path, replay_rate, band_sel, offset_hz, ppm_path);
    if (rf_bw < 0) {
        fprintf(stderr, "hdzero: invalid --bw (expected 20, 27, 27cp, or 30)\n");
        return 1;
    }
    if (freq_mhz < TG_HDZERO_MIN_FREQ || freq_mhz > TG_HDZERO_MAX_FREQ) return 1;
    return run_live(freq_mhz, band_sel, rf_bw, use_nco, gain_db, show_osd, hook_path);
}
