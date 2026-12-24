/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * open_ofdm_view — OpenOFDM 5.8 GHz digital FPV receiver & band scanner for DJI Goggles 3 (tinkerglass).
 *
 * All RF/OFDM demodulation runs strictly on the Sparrow2 radio (AP + CP/L1C + clean-room CEVA-XC DSP),
 * streaming compact 480 B/symbol packets over USB 3.0 (1209:5332). The E3T host handles only thin frame
 * assembly, Viterbi OSD, row-streaming NEON IDCT + 16:9 upscale, 100 Hz beam-raced VIDEO0 display, and HUD.
 *
 * Modes:
 *   open_ofdm_view -f <mhz> [--band narrow|wide] [--gain <db>] [--osd 0|1]
 *   open_ofdm_view scan [--gain <db>] [--out <scan-results.txt>]
 *   open_ofdm_view live-eval -f <mhz> [--sec S] [--video0] [--save-best/mid/worst ...]
 *   open_ofdm_view demod-batch <file.iq> [--ant1|--ant2] [--live-fe] -o <out.s2sym|->
 *   open_ofdm_view --replay <file.s2sym|-> [--band narrow|wide] [--qa] [--video0] [--ppm <out.ppm>]
 *   open_ofdm_view dsp-test
 *   open_ofdm_view load-s2 <ap.bin> <cp.bin> | load-s2-lite <ap.bin> <l1c.bin> | stock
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
#include "tg_open_ofdm_contract.h"
#include "tg_status.h"

#include "beam.h"
#include "hud.h"
#include "later.h"
#include "load.h"
#include "ofdm_blocks.h"
#include "ofdm_channels.h"
#include "ofdm_frontend.h"
#include "ofdm_hud.h"
#include "ofdm_nv12_qa.h"
#include "picstream.h"
#include "rec_switch.h"
#include "s2_radio.h"
#include "screen.h"
#include "settings.h"
#include "upscale.h"
#include "../hook/dsp_offload.h"
#include "../hook/s2/s2_build_info.h"

#ifndef OPEN_OFDM_BUILD_ID
#define OPEN_OFDM_BUILD_ID S2_BUILD_ID
#endif

#define S2_RATE_WIDE   27000000u
#define S2_RATE_NARROW 17000000u

static volatile int g_stop = 0;
static volatile int g_keys_quit = 0;
static volatile int g_ch_delta = 0;

static void on_sig(int sig) {
    (void)sig;
    g_stop = 1;
}

static int screen_wait_cb(void) {
    return g_stop ? 0 : 1;
}

/* ---- Input thread: BACK exits, UP/DOWN steps OpenOFDM channels ---- */
static pthread_t g_key_th;
static int g_key_started = 0;

/* Ignore key presses while DJI menus, system panels, or a tinkerglass popup hold focus. */
static int buttons_taken(void) {
    const char *root = getenv("TG_RUN_ROOT");
    char p[256];
    if (!root || !*root) root = TG_PATH_RUN;
    snprintf(p, sizeof p, "%s/%s", root, TG_FILE_UI_BUSY);
    if (access(p, F_OK) == 0) return 1;
    snprintf(p, sizeof p, "%s/%s", root, TG_FILE_POPUP_LOCK);
    int fd = open(p, O_RDWR | O_CLOEXEC);
    if (fd < 0) return 0;
    int held = flock(fd, LOCK_SH | LOCK_NB) != 0;
    close(fd);
    return held;
}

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

    while (!g_stop && !g_keys_quit && nfds > 0) {
        if (poll(pfds, (nfds_t)nfds, 150) <= 0) continue;
        for (int k = 0; k < nfds; k++) {
            if (!(pfds[k].revents & POLLIN)) continue;
            struct input_event ev[16];
            ssize_t n = read(pfds[k].fd, ev, sizeof ev);
            for (ssize_t i = 0; i < n / (ssize_t)sizeof ev[0]; i++) {
                if (ev[i].type != EV_KEY || ev[i].value != 1) continue;
                if (buttons_taken()) continue;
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
    if (g_key_started) { g_keys_quit = 1; pthread_join(g_key_th, NULL); g_key_started = 0; g_keys_quit = 0; }
}

/* ---- Status file for tinkerglass console Home & DVR AUX switch ---- */
static int g_rec_by_osd = 0;                               /* setting: anybody's picture could carry the sign */
static rec_switch_t g_rec_switch = { -1, -1, 0 };          /* main thread: pilot's record switch (entry.c reads it) */

static void write_home_status(const char *tone, const char *value, const char *detail,
                              const char *short_word, int level) {
    const char *run_dir = getenv("TG_RUN_DIR");
    if (!run_dir || !run_dir[0]) return;
    char path[256], body[512], self[64];
    snprintf(path, sizeof path, "%s/status", run_dir);
    tg_status_self(self, sizeof self);
    snprintf(body, sizeof body,
             "%stone=%s\nvalue=%s\ndetail=%s\nshort=%s\nlevel=%d\npill=signal %s - %d\nhud_battery=%d\nrecord=%d\n",
             self, tone, value, detail, short_word, level, tone, level, hud_battery_known(), g_rec_switch.is);
    if (g_later.running) later(LATER_STATUS, path, body);
    else tg_status_store(path, body);
}

/* ---- Live screen helper ---- */
typedef struct {
    int              screen_w, screen_h;
    int              screen_ok;
    pthread_mutex_t  screen_mu;
    int              freq_mhz;
    ofdm_band_t      band;
    ofdm_frontend_t *fe;
    uint64_t         shown_frames;
    uint64_t         last_frame_us;
    uint64_t         tuned_us;
} live_ctx_t;

typedef struct {
    int      gain_db;
    uint32_t peak;
    int      sync, locked, video;
    double   evm_db, cp;
} live_info_t;

static int link_bars(double evm_db) {
    return evm_db < -16.5 ? 4 : evm_db < -13.5 ? 3 : evm_db < -10.5 ? 2 : 1;
}

static int est_dbm(uint32_t peak, int gain_db) {
    return (int)(-95.0 + 20.0 * log10(peak > 1u ? (double)peak : 1.0) - (double)gain_db);
}

/* Lock-free snapshot read every 200 ms by the HUD overlay thread. */
static uint64_t g_hud_word;   /* peak (0..15) | (gain+128)<<16 | ant_mask<<24 | locked<<28 | mode_id<<29 */
static int      g_hud_evm10;
static int      g_hud_ch_idx = -1;
static uint32_t g_hud_ant_pwr[4];
static uint32_t g_hud_ant_pkt[4]; /* packed S2_OFDM_PKT_TELEM words (0=R0, 1=R1, 2=A2, 3=A3) */
static int      g_hud_ant_fmt8;   /* 1 in 4-ant 8-bit packed mode (d[34] s=2 -> 1/4 of 12-bit: x12 vs x3) */

static void hud_reset_ant_telem(int fmt8) {
    __atomic_store_n(&g_hud_ant_fmt8, fmt8 ? 1 : 0, __ATOMIC_RELAXED);
    for (int a = 0; a < 4; a++) __atomic_store_n(&g_hud_ant_pkt[a], 0u, __ATOMIC_RELAXED);
}

static inline void hud_ingest_pkt_telem(uint32_t reserved) {
    if (S2_OFDM_PKT_TELEM_TAG_VALID(reserved)) {
        __atomic_store_n(&g_hud_ant_pkt[(reserved >> 28) & 3u], reserved, __ATOMIC_RELAXED);
    }
}

static int hud_ant_dbm_from_rms(uint32_t rms, int gain_db, int fmt8) {
    const uint32_t eq_pk = fmt8 ? (rms * 12u) : (rms * 3u);
    return est_dbm(eq_pk, gain_db);
}
static int      g_show_osd = 1;
static int      g_diversity = 1;
static int      g_aspect = 0;      /* 0 = 16:9 fullscreen (1920x1080), 1 = native 1:1 */
static int      g_early = 1;       /* hand pictures to the display before their last rows are written */
static int      g_div_changed = 0;

static int hud_mode_id(const ofdm_mode_t *mode) {
    if (!mode || !mode->name) return 0;
    if (!strncmp(mode->name, "720", 3)) return 2;
    if (!strncmp(mode->name, "540", 3)) return 1;
    if (!strncmp(mode->name, "1080", 4)) return 3;
    return 0;
}

static const char *hud_mode_tag(int id) {
    static const char *const T[4] = { "OFDM", "540P", "720P", "1080" };
    return T[id & 3];
}

static void hud_update_state(uint32_t peak, int gain_db, unsigned ant_mask, int locked, const ofdm_mode_t *mode,
                             double evm_db, int ch_idx) {
    const uint32_t pk = peak > 0xffffu ? 0xffffu : peak;
    int g = gain_db + 128;
    if (g < 0) g = 0;
    if (g > 255) g = 255;
    const uint64_t w = (uint64_t)pk
                     | ((uint64_t)(uint32_t)g << 16)
                     | ((uint64_t)(ant_mask & 0xfu) << 24)
                     | ((uint64_t)(locked ? 1u : 0u) << 28)
                     | ((uint64_t)(unsigned)hud_mode_id(mode) << 29);
    __atomic_store_n(&g_hud_evm10, (int)lrint(evm_db * 10.0), __ATOMIC_RELAXED);
    __atomic_store_n(&g_hud_ch_idx, ch_idx, __ATOMIC_RELAXED);
    __atomic_store_n(&g_hud_word, w, __ATOMIC_RELEASE);
}

static void hud_sample(hud_in_t *in) {
    const uint64_t w = __atomic_load_n(&g_hud_word, __ATOMIC_ACQUIRE);
    const uint32_t peak = (uint32_t)(w & 0xffffu);
    const int gain = (int)((w >> 16) & 0xffu) - 128;
    const unsigned ants = (unsigned)((w >> 24) & 0xfu);
    const int locked = (int)((w >> 28) & 1u);
    const int mode_id = (int)((w >> 29) & 3u);
    const int ch = __atomic_load_n(&g_hud_ch_idx, __ATOMIC_RELAXED);
    memset(in, 0, sizeof *in);
    in->ants = ants ? ants : (1u << 2);
    for (int a = 0; a < 4; a++) in->ant_pwr[a] = __atomic_load_n(&g_hud_ant_pwr[a], __ATOMIC_RELAXED);
    const int fmt8 = __atomic_load_n(&g_hud_ant_fmt8, __ATOMIC_RELAXED);
    int have_t = 0;
    unsigned live_ants = 0u;
    for (int a = 0; a < 4; a++) {
        const uint32_t tw = __atomic_load_n(&g_hud_ant_pkt[a], __ATOMIC_RELAXED);
        uint32_t ta = 0u, act = 0u, clp = 0u, sh = 0u, rms = 0u;
        int32_t gdb = 0;
        if (s2_ofdm_pkt_unpack_ant_telem(tw, &ta, &act, &clp, &sh, &gdb, &rms)) {
            have_t = 1;
            if (act) live_ants |= (1u << a);
            if (clp) in->clip_mask |= (1u << a);
            in->ant_share[a] = (uint8_t)sh;
            in->ant_db[a]    = hud_ant_dbm_from_rms(rms, (int)gdb, fmt8);
        }
    }
    if (have_t) {
        if (live_ants) in->ants = live_ants;
        in->have_ant_telem = 1;
    }
    in->locked = locked;
    in->video = locked;
    in->signal_db = est_dbm(peak, gain);
    in->evm_db_x10 = __atomic_load_n(&g_hud_evm10, __ATOMIC_RELAXED);
    snprintf(in->channel, sizeof in->channel, "%s", ch >= 0 && ch < OFDM_NUM_CH ? OFDM_CH[ch].label : "--");
    snprintf(in->mode_tag, sizeof in->mode_tag, "%s", locked ? hud_mode_tag(mode_id) : "OFDM");
}

static void on_hud_settings(const ofdm_settings_t *set) {
    __atomic_store_n(&g_show_osd, set->osd, __ATOMIC_RELAXED);
    const int old = __atomic_exchange_n(&g_diversity, set->diversity, __ATOMIC_RELAXED);
    __atomic_store_n(&g_aspect, set->aspect, __ATOMIC_RELAXED);
    __atomic_store_n(&g_early, set->early, __ATOMIC_RELAXED);
    __atomic_store_n(&g_rec_by_osd, set->rec_switch, __ATOMIC_RELAXED);
    if (old != set->diversity) __atomic_store_n(&g_div_changed, 1, __ATOMIC_RELAXED);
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

static void draw_status_screen(live_ctx_t *ctx, const char *headline, hud_color_t tone,
                               const char *subline, const live_info_t *in) {
    pthread_mutex_lock(&ctx->screen_mu);
    if (!ctx->screen_ok) {
        const int dw = (ctx->band == OFDM_BAND_NARROW) ? 720 : 1280;
        const int dh = (ctx->band == OFDM_BAND_NARROW) ? 536 : 720;
        ensure_screen(ctx, dw, dh);
    }
    if (!ctx->screen_ok) { pthread_mutex_unlock(&ctx->screen_mu); return; }
    screen_buf_t *b = screen_get();
    if (!b) { pthread_mutex_unlock(&ctx->screen_mu); return; }
    const int W = ctx->screen_w, H = ctx->screen_h, S = b->stride;
    uint8_t *Y = b->y, *UV = b->uv;
    const int ch = ofdm_ch_index(ctx->freq_mhz);
    const char *label = ch < 0 ? "CH" : OFDM_CH[ch].label;
    const int px = 24, pw = W - 2 * px, ix = px + 30, iw = pw - 60;
    char t[96];

    hud_fill(Y, UV, W, H, S, 0, 0, W, H, HUD_BG);

    hud_fill(Y, UV, W, H, S, 0, 0, W, 40, HUD_BAR);
    hud_text(Y, W, H, S, 14, 10, 3, "OPENOFDM", 235);
    snprintf(t, sizeof t, "RF: OPENOFDM %s", label);
    hud_text(Y, W, H, S, 184, 13, 2, t, 235);
    snprintf(t, sizeof t, "%s", ctx->band == OFDM_BAND_NARROW ? "540P60 NARROW" : "WIDE 27M");
    hud_text(Y, W, H, S, W - 14 - hud_text_w(t, 2), 13, 2, t, 235);

    hud_fill(Y, UV, W, H, S, px, 40, pw, H - 40, HUD_PANEL);
    hud_fill(Y, UV, W, H, S, px, 40, 2, H - 40, HUD_CYAN);
    hud_fill(Y, UV, W, H, S, px + pw - 2, 40, 2, H - 40, HUD_CYAN);

    hud_text(Y, W, H, S, ix, 66, 8, label, 235);
    snprintf(t, sizeof t, "%d MHZ", ctx->freq_mhz);
    hud_text(Y, W, H, S, ix + hud_text_w(label, 8) + 28, 74, 3, t, 235);
    if (ch >= 0) hud_text(Y, W, H, S, ix + hud_text_w(label, 8) + 28, 108, 2, OFDM_CH[ch].band, 150);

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

    hud_fill(Y, UV, W, H, S, ix, H - 58, iw, 2, HUD_LINE);
    hud_text(Y, W, H, S, ix, H - 40, 2, "UP/DOWN  CHANNEL      BACK  EXIT", 150);
    screen_push(b);
    pthread_mutex_unlock(&ctx->screen_mu);
}

/* The flight controller's OSD (MSP DisplayPort) in the 5x7 font. */
static int osd_shows(uint16_t v) {
    return (v >= '0' && v <= '9') || (v >= 'A' && v <= 'Z') || (v && v < 128 && strchr(".:-/%()+=", (int)v));
}

/* Only rows top..top+n of a w x h picture, y = the first of them; y NULL: is there anything to draw? */
static int draw_osd_rows(uint8_t *y, int stride, int w, int h, const ofdm_osd_t *o, int top, int n) {
    if (o->cols <= 0 || o->rows <= 0) return 0;
    const int cw = w / o->cols, chh = h / o->rows;
    int scale = cw / 6 < chh / 8 ? cw / 6 : chh / 8;
    if (scale < 1) scale = 1;
    for (int r = 0; r < o->rows && r < OFDM_OSD_ROWS; r++) {
        const int y0 = r * chh + (chh - 7 * scale) / 2 - top;
        if (y0 + 7 * scale + 1 <= 0 || y0 - 1 >= n) continue;
        for (int c = 0; c < o->cols && c < OFDM_OSD_COLS; c++) {
            const uint16_t v = o->cell[r][c];
            if (!osd_shows(v) || (c && __atomic_load_n(&g_rec_by_osd, __ATOMIC_RELAXED) && rec_switch_at(o, r, c - 1))) continue;
            if (!y) return 1;
            const char s[2] = { (char)v, 0 };
            hud_text_rim(y, w, n, stride, c * cw + (cw - 5 * scale) / 2, y0, scale, s, 235);
        }
    }
    return 0;
}

/* ---- Row-streaming picture worker + 100 Hz beam racing (picstream.h, beam.h) ---- */
typedef struct {
    pic_stream_t    ps;
    live_ctx_t     *lctx;
    pthread_mutex_t mu;
    uint32_t        n_pic, us_tail, us_tail_max, us_push, us_cpu, n_early, n_late, n_sync;
    int64_t         us_sync;
} pic_worker_t;

static void first_in_line(int prio) {
    const struct sched_param sp = { .sched_priority = prio };
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) setpriority(PRIO_PROCESS, 0, -10);
}

/* Debugging: while shot.req exists, the next picture is written as it goes to the panel (NV12, w x h in the name). */
#define SHOT_DIR "/data/tinkerglass/run/open_ofdm/"
static int g_shot = 0;

static void shot_write(const screen_buf_t *b, int w, int h) {
    char path[96];
    snprintf(path, sizeof path, SHOT_DIR "shot_%dx%d.nv12", w, h);
    FILE *f = fopen(path, "wb");
    if (!f) return;
    for (int y = 0; y < h; y++) fwrite(b->y + (size_t)y * (size_t)b->stride, 1, (size_t)w, f);
    for (int y = 0; y < h / 2; y++) fwrite(b->uv + (size_t)y * (size_t)b->stride, 1, (size_t)w, f);
    fclose(f);
}

static void finish_picture(live_ctx_t *ctx, screen_buf_t *b, const ofdm_mode_t *mode,
                           const ofdm_osd_t *osd) {
    if (osd && __atomic_load_n(&g_show_osd, __ATOMIC_RELAXED))
        draw_osd_rows(b->y, b->stride, mode->w, mode->h, osd, 0, mode->h);
    if (mode && __atomic_exchange_n(&g_shot, 0, __ATOMIC_RELAXED)) shot_write(b, mode->w, mode->h);
    pthread_mutex_lock(&ctx->screen_mu);
    screen_push(b);
    __atomic_fetch_add(&ctx->shown_frames, 1u, __ATOMIC_RELAXED);
    __atomic_store_n(&ctx->last_frame_us, now_us(), __ATOMIC_RELEASE);
    pthread_mutex_unlock(&ctx->screen_mu);
}

static void pin_core(int core) {
    const long n = sysconf(_SC_NPROCESSORS_ONLN);
    if (n < 4) return;
    cpu_set_t cs;
    CPU_ZERO(&cs);
    if (core >= 0 && core < n) {
        CPU_SET(core, &cs);
    } else {
        for (long c = 0; c < n && c < CPU_SETSIZE; c++) CPU_SET((int)c, &cs);
    }
    sched_setaffinity(0, sizeof cs, &cs);
}

static screen_buf_t *pic_screen(live_ctx_t *ctx, int w, int h) {
    screen_buf_t *b = NULL;
    for (int i = 0; i < 8 && !b; i++) {
        if (i) usleep(500);
        pthread_mutex_lock(&ctx->screen_mu);
        ensure_screen(ctx, w, h);
        const int ok = ctx->screen_ok && ctx->screen_w == w && ctx->screen_h == h;
        if (ok) b = screen_get();
        pthread_mutex_unlock(&ctx->screen_mu);
        if (!ok) break;
    }
    return b;
}

typedef struct { ofdm_osd_t osd; int w, h, on; } pic_osd_t;

static int pic_osd_rows(void *ctx, uint8_t *y, int stride, int top, int n) {
    const pic_osd_t *o = (const pic_osd_t *)ctx;
    return o->on ? draw_osd_rows(y, stride, o->w, o->h, &o->osd, top, n) : 0;
}

typedef struct {
    live_ctx_t   *ctx;
    screen_buf_t *b;
    int           on, rows, lh, row_us, pushed;
    uint64_t      sync;
} pic_early_t;

static void pic_row_done(void *vctx, int row) {
    pic_early_t *e = (pic_early_t *)vctx;
    if (!e->on) return;
    if (e->pushed) { screen_rows(e->b, row * e->lh, (row + 1) * e->lh); return; }
    const uint64_t now = now_us();
    beam_t bm;
    screen_beam(&bm);
    if (!beam_go(&bm, now, now + (uint64_t)((e->rows - 1 - row) * e->row_us))) return;
    e->sync = beam_next(&bm, now);
    e->pushed = 1;
    finish_picture(e->ctx, e->b, NULL, NULL);
}

static void *pic_worker_fn(void *arg) {
    pic_worker_t *w = (pic_worker_t *)arg;
    pin_core(-1);
    first_in_line(4);
    struct sched_param sp;
    int pol = SCHED_OTHER;
    pthread_getschedparam(pthread_self(), &pol, &sp);
    if (pol != SCHED_FIFO) fprintf(stderr, "open_ofdm: picture thread is not real-time, using two\n");
    const int sc_stride = (OFDM_MAX_W + 255) & ~255;
    uint8_t *sc_y = NULL, *sc_uv = NULL;
    pic_job_t job;
    pic_job_start(&job, pol != SCHED_FIFO);
    static pic_osd_t po;
    memset(&po, 0, sizeof po);
    job.over = pic_osd_rows;
    job.over_ctx = &po;
    pic_early_t early = { .ctx = w->lctx };
    job.row_done = pic_row_done;
    job.row_ctx = &early;
    job.hide = NULL;

    pic_slot_t *s;
    while ((s = ps_claim(&w->ps)) != NULL) {
        const ofdm_mode_t *mode = s->mode;
        int fill = __atomic_load_n(&g_aspect, __ATOMIC_RELAXED) == 0;
        const int bands = !fill || bands_ok(mode);
        if (!bands && !sc_y) {
            sc_y  = (uint8_t *)malloc((size_t)sc_stride * (size_t)OFDM_MAX_H);
            sc_uv = (uint8_t *)malloc((size_t)sc_stride * (size_t)(OFDM_MAX_H / 2));
            if (!sc_y || !sc_uv) { free(sc_y); free(sc_uv); sc_y = sc_uv = NULL; }
        }
        if (!bands && !sc_y) fill = 0;
        ofdm_mode_t shown_mode = *mode;
        if (fill) { shown_mode.w = 1920; shown_mode.h = 1080; }

        int ok = 0;
        uint32_t cpu = 0;
        screen_buf_t *cur = NULL;
        if (ps_wait(s, 0)) {
            cur = pic_screen(w->lctx, shown_mode.w, shown_mode.h);
            po.w = shown_mode.w; po.h = shown_mode.h;
            po.on = __atomic_load_n(&g_show_osd, __ATOMIC_RELAXED);
            early.b = cur;
            early.pushed = 0;
            early.rows = mode->rows;
            early.lh = 8 * 1080 / mode->h;
            early.row_us = (mode->frame - mode->picture_from) * (mode->band == OFDM_BAND_WIDE ? 40 : 63) / mode->rows + 1;
            early.on = fill && __atomic_load_n(&g_early, __ATOMIC_RELAXED) && !__atomic_load_n(&g_shot, __ATOMIC_RELAXED);
            if (cur && (bands || !fill)) {
                ok = pic_job_run(&job, s, cur->y, cur->uv, cur->stride, fill);
                cpu = __atomic_load_n(&job.cpu_us, __ATOMIC_RELAXED);
            } else if (cur && (ps_wait(s, 0xffff) & PS_DONE)) {
                ofdm_decode_frame_nv12(mode, s->cells, s->n_cells, sc_y, sc_uv, sc_stride);
                nv12_upscale(sc_y, sc_uv, sc_stride, mode->w, mode->h, cur->y, cur->uv, cur->stride, 1920, 1080);
                ok = 1;
            }
        }
        if (ok) {
            const uint64_t t_end = s->t_done, t_drawn = now_us();
            const int was_early = early.pushed && bands;
            if (!was_early) {
                beam_t bm;
                finish_picture(w->lctx, cur, &shown_mode, (bands || !fill) ? NULL : &s->osd);
                screen_beam(&bm);
                early.sync = beam_next(&bm, now_us());
            }
            const uint64_t t = now_us();
            const uint32_t tail = t > t_end ? (uint32_t)(t - t_end) : 0u;
            pthread_mutex_lock(&w->mu);
            w->n_pic++;
            w->n_early += (uint32_t)was_early;
            w->n_late += was_early && t_drawn > early.sync + BEAM_LAST;
            if (early.sync) { w->n_sync++; w->us_sync += (int64_t)early.sync - (int64_t)t_end; }
            w->us_tail += tail;
            w->us_push += (uint32_t)(t - t_drawn);
            w->us_cpu += cpu;
            if (tail > w->us_tail_max) w->us_tail_max = tail;
            pthread_mutex_unlock(&w->mu);
            po.osd = s->osd;
        } else if (cur && !(early.on && early.pushed)) {
            pthread_mutex_lock(&w->lctx->screen_mu);
            screen_put_back(cur);
            pthread_mutex_unlock(&w->lctx->screen_mu);
        }
        ps_release(&w->ps, !ok);
    }
    pic_job_stop(&job);
    free(sc_y);
    free(sc_uv);
    return NULL;
}

static void pic_times(pic_worker_t *w, char *out, size_t n) {
    pthread_mutex_lock(&w->mu);
    const double k = w->n_pic ? 1e-3 / w->n_pic : 0.0;
    snprintf(out, n, "pic/2s=%u tail=%.1f max=%.1f push=%.1f cpu=%.1fms ab=%llu", w->n_pic, w->us_tail * k,
             w->us_tail_max * 1e-3, w->us_push * k, w->us_cpu * k, (unsigned long long)w->ps.aborted);
    w->n_pic = w->us_tail = w->us_tail_max = w->us_push = w->us_cpu = 0;
    screen_stats_t ss;
    screen_stats(&ss);
    size_t at = strlen(out);
    beam_t bm;
    screen_beam(&bm);
    snprintf(out + at, n - at, " sync=%.1fms early=%u late=%u beam=%d/%.0f",
             w->n_sync ? (double)w->us_sync * 1e-3 / w->n_sync : 0.0,
             w->n_early, w->n_late, bm.steady, bm.period);
    w->n_sync = w->n_early = w->n_late = 0;
    w->us_sync = 0;
    at = strlen(out);
    snprintf(out + at, n - at, " flip=%.1f/%.1f/%.1fms", ss.flip_min * 1e-3,
             ss.flips ? ss.flip_sum * 1e-3 / ss.flips : 0.0, ss.flip_max * 1e-3);
    pthread_mutex_unlock(&w->mu);
}

static void on_live_row(void *vctx, int row, const uint8_t *cells, size_t n, const ofdm_mode_t *mode) {
    pic_worker_t *w = (pic_worker_t *)vctx;
    if (row < 0) ps_begin(&w->ps, mode);
    else ps_row(&w->ps, row, cells, n, mode);
}

static void on_live_frame(void *vctx, const uint8_t *cells, size_t n_cells, const ofdm_mode_t *mode) {
    pic_worker_t *w = (pic_worker_t *)vctx;
    if (mode) ps_end(&w->ps, cells, n_cells, mode, ofdm_frontend_osd(w->lctx->fe));
}

/* ---- Replay (.s2sym: 480 B/sym Sparrow2 demodulated packets) ---- */
typedef struct {
    const char    *ppm_path;
    int            ppm_written;
    int            save_at;
    int            bench_nv12;
    int            do_qa;
    int            do_video0;
    int            screen_ok;
    int            screen_w, screen_h;
    ofdm_nv12_qa_t qa;
    uint64_t       frames;
    uint64_t       idct_us;
    uint8_t       *rgbx;
    uint8_t       *nv12_y;
    uint8_t       *nv12_uv;
    int            nv12_stride;
} replay_ctx_t;

static void on_replay_frame(void *vctx, const uint8_t *cells, size_t n_cells, const ofdm_mode_t *mode) {
    replay_ctx_t *ctx = (replay_ctx_t *)vctx;
    const uint64_t fidx = ctx->frames++;
    if ((ctx->bench_nv12 || ctx->do_qa || ctx->do_video0) && mode) {
        if (ctx->do_video0) {
            if (!ctx->screen_ok) {
                if (screen_open(mode->w, mode->h, screen_wait_cb) == 0) {
                    ctx->screen_ok = 1;
                    ctx->screen_w = mode->w;
                    ctx->screen_h = mode->h;
                }
            } else if (ctx->screen_w != mode->w || ctx->screen_h != mode->h) {
                if (screen_resize(mode->w, mode->h) == 0) {
                    ctx->screen_w = mode->w;
                    ctx->screen_h = mode->h;
                }
            }
        }
        screen_buf_t *sb = (ctx->do_video0 && ctx->screen_ok) ? screen_get() : NULL;
        if (sb) {
            const uint64_t t0 = now_us();
            ofdm_decode_frame_nv12(mode, cells, n_cells, sb->y, sb->uv, sb->stride);
            ctx->idct_us += now_us() - t0;
            if (ctx->do_qa) {
                ofdm_nv12_qa_push(&ctx->qa, sb->y, sb->uv, (uint32_t)mode->w, (uint32_t)mode->h, (uint32_t)sb->stride);
            }
            screen_push(sb);
        } else {
            if (!ctx->nv12_y) {
                ctx->nv12_stride = (OFDM_MAX_W + 255) & ~255;
                ctx->nv12_y = (uint8_t *)malloc((size_t)ctx->nv12_stride * (size_t)OFDM_MAX_H);
                ctx->nv12_uv = (uint8_t *)malloc((size_t)ctx->nv12_stride * (size_t)(OFDM_MAX_H / 2));
            }
            if (ctx->nv12_y && ctx->nv12_uv) {
                const uint64_t t0 = now_us();
                ofdm_decode_frame_nv12(mode, cells, n_cells, ctx->nv12_y, ctx->nv12_uv, ctx->nv12_stride);
                ctx->idct_us += now_us() - t0;
                if (ctx->do_qa) {
                    ofdm_nv12_qa_push(&ctx->qa, ctx->nv12_y, ctx->nv12_uv,
                                      (uint32_t)mode->w, (uint32_t)mode->h, (uint32_t)ctx->nv12_stride);
                }
            }
        }
    }
    if (ctx->ppm_path && !ctx->ppm_written && (int)fidx >= ctx->save_at && mode) {
        if (!ctx->rgbx) ctx->rgbx = (uint8_t *)malloc((size_t)OFDM_MAX_W * (size_t)OFDM_MAX_H * 4u);
        if (!ctx->rgbx) return;
        ofdm_decode_frame_rgbx(mode, cells, n_cells, ctx->rgbx);
        FILE *f = fopen(ctx->ppm_path, "wb");
        if (f) {
            uint8_t row[OFDM_MAX_W * 3u];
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

/* ---- Band Scanner: cyclic-prefix correlation on Sparrow2 RXDFE IQ snapshot ---- */
static double cp_corr_score(const int16_t *iq, size_t pairs, double fs_mhz, int msps) {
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

static void print_qa_summary(ofdm_nv12_qa_t *qa, int print_timeline) {
    ofdm_nv12_qa_summary_t qs;
    ofdm_nv12_qa_finish(qa, &qs);
    if (qs.best_idx >= 0) {
        fprintf(stderr, "[video-qa] best=frame#%d score=%+.3f y_std=%.1f spat_r=%.3f uv_jit=%.2f\n",
                qs.best_idx, qs.best_score, qs.best_ys, qs.best_sr, qs.best_uv);
    }
    if (qs.worst_idx >= 0) {
        fprintf(stderr, "[video-qa] worst=frame#%d score=%+.3f y_std=%.1f spat_r=%.3f uv_jit=%.2f\n",
                qs.worst_idx, qs.worst_score, qs.worst_ys, qs.worst_sr, qs.worst_uv);
    }
    if (qs.mid_idx >= 0) {
        fprintf(stderr, "[video-qa] mid=frame#%d t=%.2fs y_std=%.1f spat_r=%.3f spat_rv=%.3f uv_jit=%.2f snow_tile=%.1f%%\n",
                qs.mid_idx, qs.mid_t_ms * 1e-3, qs.mid_ys, qs.mid_sr, qs.mid_srv, qs.mid_uv, qs.mid_snow_pct);
    }
    fprintf(stderr,
            "[video-qa] frames=%d splash=%d y_std=%.2f spat_r=%.3f uv_jit=%.2f "
            "inter_med=%.2f inter_mean=%.2f bad_vis=%d frozen=%d\n",
            qs.frames, qs.splash, qs.y_std, qs.spat_r, qs.uv_jit,
            qs.inter_med, qs.inter_mean, qs.bad_vis, qs.frozen);
    fprintf(stderr,
            "[video-qa-runs] clean=%d/%d snow=%d (blank=%d spat=%d uv=%d tile=%d flick=%d) "
            "spat_rv=%.3f snow_tile=%.1f%% longest_run=%d (%.2fs @ %.2f..%.2fs) "
            "runs=%d gaps=%d ttfc=%.0fms ttsl=%.0fms dur=%.2fs\n",
            qs.clean_frames, qs.frames, qs.bad_vis,
            qs.bad_blank, qs.bad_spat, qs.bad_uv, qs.bad_tile, qs.bad_flick,
            qs.spat_rv, qs.snow_tile_pct,
            qs.longest_run_frames, qs.longest_run_ms * 1e-3,
            qs.longest_run_start_ms * 1e-3, qs.longest_run_end_ms * 1e-3,
            qs.run_count, qs.drop_gaps, qs.ttfc_ms, qs.ttsl_ms, qs.dur_ms * 1e-3);
    if (print_timeline) {
        for (int s = 0; s < qs.n_secs && s < (int)OFDM_QA_MAX_SECS; s++) {
            const ofdm_nv12_qa_sec_t *b = &qa->secs[s];
            double avg_sr = b->total ? (b->sum_spat_r / (double)b->total) : 0.0;
            double avg_uv = b->total ? (b->sum_uv_jit / (double)b->total) : 0.0;
            double avg_st = b->total ? (b->sum_snow_tile / (double)b->total) : 0.0;
            double avg_ev = b->evm_n ? (b->sum_evm / (double)b->evm_n) : 0.0;
            fprintf(stderr,
                    "[video-qa-sec] t=%d..%ds clean=%d/%d snow=%d spat=%.3f uv=%.2f snow_t=%.1f%% gap=%.0fms evm=%.1fdB\n",
                    s, s + 1, b->clean, b->total, b->snow, avg_sr, avg_uv, avg_st, b->max_gap_ms, avg_ev);
        }
    }
}

static int run_replay(const char *path, int band_sel, const char *ppm_path,
                      const char *best_ppm, const char *worst_ppm,
                      int save_at, int bench_nv12, int do_qa, int do_video0) {
    const int is_stdin = (strcmp(path, "-") == 0);
    FILE *f = is_stdin ? stdin : fopen(path, "rb");
    if (!f) { fprintf(stderr, "open_ofdm: cannot open %s: %s\n", path, strerror(errno)); return 1; }
    replay_ctx_t rctx;
    memset(&rctx, 0, sizeof rctx);
    rctx.ppm_path   = ppm_path;
    rctx.save_at    = save_at;
    rctx.bench_nv12 = bench_nv12;
    rctx.do_qa      = do_qa;
    rctx.do_video0  = do_video0;
    ofdm_nv12_qa_init(&rctx.qa, 0);
    ofdm_nv12_qa_set_save_paths(&rctx.qa, best_ppm, worst_ppm);

    if (!is_stdin) {
        uint16_t magic = 0;
        if (fread(&magic, sizeof magic, 1, f) != 1 || magic != S2_OFDM_SYM_PKT_MAGIC) {
            fprintf(stderr, "open_ofdm replay: %s is not a Sparrow2 .s2sym symbol stream\n", path);
            ofdm_nv12_qa_free(&rctx.qa);
            fclose(f);
            return 1;
        }
        rewind(f);
    }

    ofdm_band_t band = (band_sel >= 0) ? (ofdm_band_t)band_sel : OFDM_BAND_WIDE;
    const uint32_t rate = (band == OFDM_BAND_NARROW) ? S2_RATE_NARROW : S2_RATE_WIDE;
    ofdm_frontend_t *fe = ofdm_frontend_create(band);
    if (!fe) { ofdm_nv12_qa_free(&rctx.qa); if (!is_stdin) fclose(f); return 1; }

    struct s2_ofdm_sym_pkt pkts[32];
    uint64_t syms = 0u;
    const uint64_t t0 = now_us();
    for (;;) {
        size_t got = fread(pkts, sizeof pkts[0], 32u, f);
        if (got == 0u) break;
        for (size_t i = 0; i < got; i++) {
            if (pkts[i].magic != S2_OFDM_SYM_PKT_MAGIC) continue;
            ofdm_frontend_push_s2_pkt(fe, pkts[i].sym_idx, pkts[i].ph, pkts[i].flags,
                                      pkts[i].inner_q15, pkts[i].evm_q15, pkts[i].band_pwr,
                                      pkts[i].dl_iq, pkts[i].nib, on_replay_frame, &rctx);
            syms++;
        }
    }
    const double secs = (double)(now_us() - t0) / 1e6;
    const double sig = (double)syms * 1056.0 / (double)rate;
    ofdm_status_t st;
    ofdm_frontend_status(fe, &st);
    const ofdm_osd_t *osd = ofdm_frontend_osd(fe);
    fprintf(stderr, "open_ofdm replay (s2sym): %llu syms (%.2f s) in %.3f s (%.1f%% RT, idct=%.2fs -> %.1f fps)\n",
            (unsigned long long)syms, sig, secs, 100.0 * secs / (sig + 1e-9),
            (double)rctx.idct_us / 1e6, (double)st.frames / (secs + 1e-9));
    fprintf(stderr, "open_ofdm replay (s2sym): frames=%llu dropped=%llu locked=%d mode=%s evm=%.2fdB osd_pkts=%llu osd_bad=%llu status=0x%02x\n",
            (unsigned long long)st.frames, (unsigned long long)st.dropped, st.locked,
            st.mode ? st.mode->name : "?", st.evm_db,
            (unsigned long long)osd->packets, (unsigned long long)osd->bad,
            osd->have_status ? osd->status[0] : 0u);
    if (do_qa) print_qa_summary(&rctx.qa, 0);
    if (rctx.screen_ok) screen_close();
    ofdm_nv12_qa_free(&rctx.qa);
    free(rctx.rgbx); free(rctx.nv12_y); free(rctx.nv12_uv); ofdm_frontend_destroy(fe);
    if (!is_stdin) fclose(f);
    return st.frames > 0 ? 0 : 2;
}

static int run_scan(int gain_db, const char *out_path,
                    const char *ap_path, const char *cp_path, const char *l1c_path,
                    const char *boot_path, const char *rpc_path) {
    int loaded_here = 0;
    if (!s2_radio_present()) {
        int lrc = l1c_path ? radio_load_s2_lite_cp(ap_path, l1c_path, cp_path, &g_stop)
                           : radio_load_s2(ap_path, cp_path, &g_stop);
        if (lrc < 0) return 1;
        loaded_here = 1;
    }
    if (s2_radio_open(boot_path, rpc_path) < 0) { if (loaded_here) radio_stock(1); return 1; }

    const size_t cap = 32768u;
    int16_t *iq = (int16_t *)malloc(cap * 2u * sizeof(int16_t));
    if (!iq) { s2_radio_close(); if (loaded_here) radio_stock(1); return 1; }

    char tmp[300];
    snprintf(tmp, sizeof tmp, "%s.tmp", out_path);
    FILE *f = fopen(tmp, "w");

    for (int i = 0; i < OFDM_NUM_CH && !g_stop; i++) {
        if (s2_radio_tune(OFDM_CH[i].freq_mhz, 0, 0, gain_db, 1, 0) < 0) continue;
        int got = s2_radio_iq_capture(2u, iq, cap);
        if (got <= 0) continue;
        uint32_t pk = 1u;
        for (int k = 0; k < got * 2; k++) {
            uint32_t a = (uint32_t)(iq[k] < 0 ? -iq[k] : iq[k]);
            if (a > pk) pk = a;
        }
        int est = est_dbm(pk, gain_db);
        double cp17 = cp_corr_score(iq, (size_t)got, 27.0, 17);
        double cp27 = cp_corr_score(iq, (size_t)got, 27.0, 27);
        int hit = (cp17 >= 0.18 && cp17 > cp27) ? 1 : (cp27 >= 0.18) ? 2 : 0;
        fprintf(stderr, "scan: %s %dMHz pk=%u est=%ddBm cp17=%.2f cp27=%.2f hit=%d\n",
                OFDM_CH[i].label, OFDM_CH[i].freq_mhz, pk, est, cp17, cp27, hit);
        if (f) { fprintf(f, "%s %d %d %.2f %.2f %d\n", OFDM_CH[i].label, OFDM_CH[i].freq_mhz, est, cp17, cp27, hit); fflush(f); }
    }

    if (f) { fclose(f); rename(tmp, out_path); }
    free(iq);
    s2_radio_close();
    if (loaded_here) radio_stock(1);
    return 0;
}

/* ---- Live receiver (Sparrow2 standalone demodulator: ap_ofdm + cp_ofdm/l1c_ofdm + CEVA-XC DSP) ---- */
static int run_live_s2(int freq_mhz, int band_sel, int use_nco, int gain_db, int show_osd,
                       const char *ap_path, const char *cp_path, const char *l1c_path,
                       const char *boot_path, const char *rpc_path) {
    ofdm_band_t band = (band_sel == OFDM_BAND_NARROW) ? OFDM_BAND_NARROW : OFDM_BAND_WIDE;
    const char *run_dir = getenv("TG_RUN_DIR");
    if (run_dir && run_dir[0] && !isatty(STDERR_FILENO)) {
        char logp[256];
        snprintf(logp, sizeof logp, "%s/%s", run_dir, TG_OPEN_OFDM_LOG_FILE);
        if (freopen(logp, "a", stderr)) setvbuf(stderr, NULL, _IOLBF, 0);
    }

    char lockp[256];
    snprintf(lockp, sizeof lockp, "%s/view.lock", (run_dir && run_dir[0]) ? run_dir : "/tmp");
    int lock_fd = open(lockp, O_CREAT | O_RDWR | O_CLOEXEC, 0666);
    if (lock_fd >= 0 && flock(lock_fd, LOCK_EX | LOCK_NB) < 0) {
        fprintf(stderr, "open_ofdm: another instance is already running\n");
        close(lock_fd);
        return 1;
    }

    ofdm_settings_t set;
    const char *cfg_path = TG_PATH_CONFIG "/" OFDM_SETTINGS_FILE;
    ofdm_settings_read(cfg_path, &set);
    __atomic_store_n(&g_show_osd, access(cfg_path, F_OK) == 0 ? set.osd : show_osd, __ATOMIC_RELAXED);
    __atomic_store_n(&g_diversity, access(cfg_path, F_OK) == 0 ? set.diversity : 1, __ATOMIC_RELAXED);
    __atomic_store_n(&g_aspect, access(cfg_path, F_OK) == 0 ? set.aspect : 0, __ATOMIC_RELAXED);
    __atomic_store_n(&g_early, access(cfg_path, F_OK) == 0 ? set.early : 1, __ATOMIC_RELAXED);
    __atomic_store_n(&g_rec_by_osd, set.rec_switch, __ATOMIC_RELAXED);

    live_ctx_t lctx = { .freq_mhz = freq_mhz, .band = band };
    pthread_mutex_init(&lctx.screen_mu, NULL);
    keys_start();
    later_start();
    first_in_line(6);
    draw_status_screen(&lctx, "STARTING", HUD_WHITE, "BOOTING SPARROW2 DEMODULATOR", NULL);
    if (!lctx.screen_ok) {
        fprintf(stderr, "open_ofdm: failed to open display\n");
        goto out_screen;
    }
    hud_start(hud_sample, cfg_path, on_hud_settings);

    char detail[96];
    snprintf(detail, sizeof detail, "%s %d MHz (%s S2)", ofdm_ch_label(freq_mhz), freq_mhz, ofdm_band_name(band));
    write_home_status("amber", "Starting", detail, "Start", 0);

    int loaded_here = 0;
    if (!s2_radio_present()) {
        int lrc;
        if (l1c_path) {
            fprintf(stderr, "open_ofdm: loading standalone L1C AMT Lite + CP MRC firmware (%s, %s, %s)\n",
                    ap_path, l1c_path, cp_path);
            lrc = radio_load_s2_lite_cp(ap_path, l1c_path, cp_path, &g_stop);
        } else {
            fprintf(stderr, "open_ofdm: loading standalone Sparrow2 firmware (%s, %s)\n", ap_path, cp_path);
            lrc = radio_load_s2(ap_path, cp_path, &g_stop);
        }
        if (lrc < 0) {
            fprintf(stderr, "open_ofdm: failed to boot standalone Sparrow2 firmware\n");
            draw_status_screen(&lctx, "RADIO BOOT FAILED", HUD_RED, "SEE OPENOFDM LOG", NULL);
            usleep(2000000);
            goto out_screen;
        }
        loaded_here = 1;
    }

    draw_status_screen(&lctx, "STARTING", HUD_WHITE, "INITIALIZING IPC AND CEVA-XC DSP", NULL);
    if (s2_radio_open(boot_path, rpc_path) < 0) {
        fprintf(stderr, "open_ofdm: s2_radio_open failed\n");
        draw_status_screen(&lctx, "RADIO INIT FAILED", HUD_RED, "SEE OPENOFDM LOG", NULL);
        usleep(2000000);
        if (loaded_here) radio_stock(1);
        goto out_screen;
    }

    int ch_idx = ofdm_ch_index(freq_mhz);
    if (ch_idx < 0) ch_idx = 0;

    while (!g_stop) {
        lctx.freq_mhz = freq_mhz;
        lctx.band = band;
        lctx.tuned_us = now_us();
        const int div_on = __atomic_load_n(&g_diversity, __ATOMIC_RELAXED) ? 1 : 0;
        const int ant_mode = !div_on ? 0 : (l1c_path ? 4 : 2);
        const unsigned ant_mask = (ant_mode == 4) ? 0x0fu : (ant_mode ? ((1u << 2) | (1u << 3)) : (1u << 2));
        __atomic_store_n(&g_div_changed, 0, __ATOMIC_RELAXED);
        hud_reset_ant_telem(ant_mode == 4);
        hud_update_state(0u, gain_db, ant_mask, 0, NULL, 0.0, ch_idx);
        snprintf(detail, sizeof detail, "%s %d MHz (%s %d-ant S2)",
                 ofdm_ch_label(freq_mhz), freq_mhz, ofdm_band_name(band), ant_mode ? ant_mode : 1);
        draw_status_screen(&lctx, "TUNING", HUD_WHITE, NULL, NULL);

        if (s2_radio_tune(freq_mhz, band == OFDM_BAND_NARROW, ant_mode, gain_db, use_nco, 1) < 0 ||
            s2_radio_start(ant_mode, 1) < 0) {
            fprintf(stderr, "open_ofdm: s2_radio tune/start failed at %d MHz\n", freq_mhz);
            draw_status_screen(&lctx, "TUNE FAILED", HUD_RED, "SEE OPENOFDM LOG", NULL);
            usleep(2000000);
            break;
        }
        hud_reset_ant_telem(ant_mode == 4 && !s2_radio_is_door2());

        ofdm_frontend_t *fe = ofdm_frontend_create(band);
        if (!fe) { s2_radio_stop(); break; }
        lctx.fe = fe;
        __atomic_store_n(&lctx.last_frame_us, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&lctx.shown_frames, 0u, __ATOMIC_RELAXED);

        pic_worker_t pic;
        memset(&pic, 0, sizeof pic);
        pthread_mutex_init(&pic.mu, NULL);
        pic.lctx = &lctx;
        ps_init(&pic.ps);
        pthread_t pic_th;
        pthread_create(&pic_th, NULL, pic_worker_fn, &pic);
        ofdm_frontend_set_row_cb(fe, on_live_row, &pic);

        static FILE *s2_dump;
        static int s2_dumped;
        static uint64_t s2_dump_bytes, s2_dump_limit;
        if (!s2_dumped && getenv("OFDM_DUMP")) {
            s2_dump = fopen(getenv("OFDM_DUMP"), "wb");
            s2_dumped = 1;
            long mb = getenv("OFDM_DUMP_MB") ? atol(getenv("OFDM_DUMP_MB")) : 16L;
            if (mb < 1L) mb = 1L;
            if (mb > 512L) mb = 512L;
            s2_dump_limit = (uint64_t)mb << 20;
        }

        write_home_status("amber", "Searching", detail, "Search", 0);
        uint64_t last_ui = 0u, last_hud = now_us(), last_log = last_hud;
        uint64_t prev_chunks = 0u;
        float last_bpwr = 0.0f;
        int div_restart = 0;

        while (!g_stop) {
            int delta = __atomic_exchange_n(&g_ch_delta, 0, __ATOMIC_RELAXED);
            if (delta != 0) {
                ch_idx = ((ch_idx + delta) % OFDM_NUM_CH + OFDM_NUM_CH) % OFDM_NUM_CH;
                freq_mhz = OFDM_CH[ch_idx].freq_mhz;
                break;
            }
            if (__atomic_exchange_n(&g_div_changed, 0, __ATOMIC_RELAXED)) { div_restart = 1; break; }

            size_t cnt = 0u;
            const struct s2_ofdm_sym_pkt *pkts = s2_radio_next(200, &cnt);
            if (!pkts) {
                s2_radio_stats_t rst;
                s2_radio_stats(&rst);
                if (rst.failed) {
                    fprintf(stderr, "open_ofdm (s2): USB 3.0 stream lost\n");
                    draw_status_screen(&lctx, "STREAM LOST", HUD_RED, "PRESS BACK AND START AGAIN", NULL);
                    usleep(2000000);
                    break;
                }
                continue;
            }

            if (s2_dump && cnt > 0u) {
                size_t bytes = cnt * sizeof pkts[0];
                if (fwrite(pkts, 1, bytes, s2_dump) == bytes) s2_dump_bytes += bytes;
                if (s2_dump_bytes >= s2_dump_limit) {
                    fclose(s2_dump);
                    s2_dump = NULL;
                    fprintf(stderr, "open_ofdm (s2): dump done (%llu MiB)\n", (unsigned long long)(s2_dump_bytes >> 20));
                }
            }

            for (size_t i = 0; i < cnt; i++) {
                if (pkts[i].magic != S2_OFDM_SYM_PKT_MAGIC) continue;
                last_bpwr = pkts[i].band_pwr;
                hud_ingest_pkt_telem(pkts[i].reserved);
                ofdm_frontend_push_s2_pkt(fe, pkts[i].sym_idx, pkts[i].ph, pkts[i].flags,
                                          pkts[i].inner_q15, pkts[i].evm_q15, pkts[i].band_pwr,
                                          pkts[i].dl_iq, pkts[i].nib, on_live_frame, &pic);
            }
            s2_radio_done();

            const uint64_t now = now_us();
            if (now - last_hud >= 150000u) {
                last_hud = now;
                ofdm_status_t ast;
                ofdm_frontend_status(fe, &ast);
                uint32_t pk_est = (last_bpwr > 1.0f) ? (uint32_t)sqrtf(last_bpwr) : 0u;
                if (pk_est > 2048u) pk_est = 2048u;
                hud_update_state(pk_est, gain_db, ant_mask, ast.locked, ast.mode, ast.evm_db, ch_idx);
                if (!__atomic_load_n(&g_rec_by_osd, __ATOMIC_RELAXED)) {
                    g_rec_switch = (rec_switch_t){ -1, -1, 0 };
                } else if (ast.locked && rec_switch_step(&g_rec_switch, rec_switch_read(ofdm_frontend_osd(fe)), 3)) {
                    fprintf(stderr, "open_ofdm: record switch %s\n", g_rec_switch.is ? "on" : "off");
                    last_log = 0;
                }
            }

            const uint64_t last_f = __atomic_load_n(&lctx.last_frame_us, __ATOMIC_ACQUIRE);
            const uint64_t shown_f = __atomic_load_n(&lctx.shown_frames, __ATOMIC_RELAXED);
            const uint64_t grace_us = shown_f ? 3500000u : 500000u;
            if (now - last_ui >= 250000u && (last_f == 0u || (now > last_f && now - last_f >= grace_us))) {
                last_ui = now;
                ofdm_status_t st;
                ofdm_frontend_status(fe, &st);
                uint32_t pk_est = (last_bpwr > 1.0f) ? (uint32_t)sqrtf(last_bpwr) : 0u;
                if (pk_est > 2048u) pk_est = 2048u;
                live_info_t in = { .gain_db = gain_db, .peak = pk_est, .sync = st.locked,
                                   .locked = st.locked, .video = 0, .evm_db = st.evm_db, .cp = st.acq_cp };
                const char *hint = st.locked ? "WAITING FOR A WHOLE FRAME"
                                 : (now - lctx.tuned_us > 4000000u) ? "NO SIGNAL: CHECK VTX CHANNEL AND POWER"
                                 : "SPARROW2 SEARCHING";
                draw_status_screen(&lctx, shown_f ? "PICTURE LOST" : st.locked ? "LOCKED" : "SEARCHING",
                                   shown_f ? HUD_RED : st.locked ? HUD_GREEN : HUD_AMBER, hint, &in);
            }

            if (now - last_log >= 2000000u) {
                last_log = now;
                if (access(SHOT_DIR "shot.req", F_OK) == 0) {
                    unlink(SHOT_DIR "shot.req");
                    __atomic_store_n(&g_shot, 1, __ATOMIC_RELAXED);
                }
                ofdm_status_t st;
                ofdm_frontend_status(fe, &st);
                s2_radio_stats_t rst;
                s2_radio_stats(&rst);
                uint64_t dc = rst.chunks - prev_chunks;
                prev_chunks = rst.chunks;
                const uint64_t log_shown = __atomic_load_n(&lctx.shown_frames, __ATOMIC_RELAXED);
                char pt[192], antbuf[160] = "", logline[800];
                pic_times(&pic, pt, sizeof pt);
                {
                    int any_t = 0;
                    unsigned cmask = 0u;
                    char *ap = antbuf;
                    size_t arem = sizeof antbuf;
                    const int fmt8 = (ant_mode == 4 && !s2_radio_is_door2());
                    for (int a = 0; a < 4; a++) {
                        uint32_t tw = __atomic_load_n(&g_hud_ant_pkt[a], __ATOMIC_RELAXED);
                        uint32_t act = 0u, clp = 0u, sh = 0u, rms = 0u;
                        int32_t gdb = 0;
                        if (s2_ofdm_pkt_unpack_ant_telem(tw, NULL, &act, &clp, &sh, &gdb, &rms) && act) {
                            if (!any_t) {
                                int n = snprintf(ap, arem, " | ant:");
                                if (n > 0 && (size_t)n < arem) { ap += n; arem -= (size_t)n; }
                                any_t = 1;
                            }
                            if (clp) cmask |= (1u << a);
                            const int adb = hud_ant_dbm_from_rms(rms, (int)gdb, fmt8);
                            const int pct = (int)((sh * 100u + 127u) / 255u);
                            int n = snprintf(ap, arem, " A%d=%ddBm(%+d,%u,%d%%)", a, adb, (int)gdb, rms, pct);
                            if (n > 0 && (size_t)n < arem) { ap += n; arem -= (size_t)n; }
                        }
                    }
                    if (any_t && cmask) {
                        snprintf(ap, arem, " clip=0x%x", cmask);
                    }
                }
                snprintf(logline, sizeof logline,
                         "open_ofdm (s2): %dMHz %d-ant chunks/2s=%llu rdrop=%u locked=%d mode=%s frames=%llu shown=%llu rep=%llu drop=%llu evm=%.1fdB%s | %s\n",
                         freq_mhz, ant_mode ? ant_mode : 1, (unsigned long long)dc, rst.ring_drops,
                         st.locked, st.mode ? st.mode->name : "?",
                         (unsigned long long)st.frames, (unsigned long long)log_shown,
                         (unsigned long long)__atomic_load_n(&pic.ps.replaced, __ATOMIC_RELAXED),
                         (unsigned long long)st.dropped, st.evm_db, antbuf, pt);
                if (g_later.running) later_to(LATER_LOG, "", logline, 0);
                else fputs(logline, stderr);
                if (st.locked) {
                    char val[64];
                    snprintf(val, sizeof val, "%s %.0fdB", st.mode ? st.mode->name : "OFDM", -st.evm_db);
                    write_home_status("green", val, detail, "Live", link_bars(st.evm_db));
                } else {
                    write_home_status("amber", "Searching", detail, "Wait", 0);
                }
            }
        }

        hud_update_state(0u, gain_db, ant_mask, 0, NULL, 0.0, ch_idx);
        s2_radio_stop();
        {
            s2_radio_stats_t fst;
            s2_radio_stats(&fst);
            fprintf(stderr, "open_ofdm (s2): stopped (chunks=%llu ap_ovr=%u ap_avg=%u us [dsp=%u ap=%u] max=%u us)\n",
                    (unsigned long long)fst.chunks, fst.ap_overruns, fst.ap_avg_proc_us,
                    fst.ap_avg_dsp_us, fst.ap_avg_ap_us, fst.ap_max_proc_us);
            struct s2_ofdm_telem tm;
            if (s2_radio_telem(&tm) == 0) {
                if (tm.ant_mask == 0x0fu) {
                    fprintf(stderr,
                            "open_ofdm (s2): telem state=%u A0=%+d(rms=%u pk=%u) A1=%+d(rms=%u pk=%u) "
                            "A2=%+d(rms=%u pk=%u) A3=%+d(rms=%u pk=%u) clip=0x%x share=%u/%u/%u/%u "
                            "cp=%uus(%u) nco=%+dHz cfo=%+dHz coh=%u/1024 slip=%+d(cnt=%u rev=%u) agc=%u ovr=%u\n",
                            tm.state,
                            tm.gain_a0, tm.rms_a0, tm.peak_a0, tm.gain_a1, tm.rms_a1, tm.peak_a1,
                            tm.gain_a2, tm.rms_a2, tm.peak_a2, tm.gain_a3, tm.rms_a3, tm.peak_a3,
                            tm.clip_mask,
                            (tm.share_q8 >> 0) & 0xffu, (tm.share_q8 >> 8) & 0xffu,
                            (tm.share_q8 >> 16) & 0xffu, (tm.share_q8 >> 24) & 0xffu,
                            tm.cp_build_us, tm.cp_builds,
                            tm.nco_hz, tm.cfo_resid_hz, tm.cp_coh_q10, tm.slip_total, tm.slip_count, tm.slip_rev,
                            tm.agc_updates, tm.overruns);
                } else {
                    fprintf(stderr,
                            "open_ofdm (s2): telem state=%u gA2=%+d(rms=%u pk=%u) gA3=%+d(rms=%u pk=%u) "
                            "nco=%+dHz cfo=%+dHz coh=%u/1024 slip=%+d(cnt=%u rev=%u) agc=%u ovr=%u\n",
                            tm.state, tm.gain_a2, tm.rms_a2, tm.peak_a2, tm.gain_a3, tm.rms_a3, tm.peak_a3,
                            tm.nco_hz, tm.cfo_resid_hz, tm.cp_coh_q10, tm.slip_total, tm.slip_count, tm.slip_rev,
                            tm.agc_updates, tm.overruns);
                }
            }
        }
        ps_stop(&pic.ps);
        pthread_join(pic_th, NULL);
        ps_free(&pic.ps);
        pthread_mutex_destroy(&pic.mu);
        ofdm_frontend_destroy(fe);
        lctx.fe = NULL;
        __atomic_store_n(&lctx.shown_frames, 0u, __ATOMIC_RELAXED);
        __atomic_store_n(&lctx.last_frame_us, 0u, __ATOMIC_RELEASE);
        if (lctx.freq_mhz == freq_mhz && !div_restart) break;
    }

    s2_radio_close();
    if (loaded_here) {
        draw_status_screen(&lctx, "STOPPING", HUD_WHITE, "RESTORING THE O4 RADIO", NULL);
        fprintf(stderr, "open_ofdm: restoring stock O4 radio firmware\n");
        radio_stock(1);
    }

out_screen:
    hud_stop();
    if (lctx.screen_ok) screen_close();
    pthread_mutex_destroy(&lctx.screen_mu);
    keys_stop();
    later_stop();
    write_home_status("grey", "Off", "Stock O4 restored", "Off", 0);
    if (lock_fd >= 0) close(lock_fd);
    return 0;
}

/* ---- Live OTA regression evaluator (Sparrow2 live RF -> NV12 Pixel QA & Continuous-Stretch Gate) ---- */
#define EVAL_PIC_SLOTS 4
typedef struct {
    uint8_t           *cells[EVAL_PIC_SLOTS];
    const ofdm_mode_t *mode[EVAL_PIC_SLOTS];
    size_t             n_cells[EVAL_PIC_SLOTS];
    double             t_ms[EVAL_PIC_SLOTS];
    double             evm_db[EVAL_PIC_SLOTS];
    unsigned           wr, rd;
    int                stop;
    uint64_t           replaced;
    pthread_mutex_t    mu;
    pthread_cond_t     cv;

    uint64_t           t_start_us;
    ofdm_frontend_t   *fe;
    ofdm_nv12_qa_t     qa;
    int                do_video0;
    int                screen_ok;
    int                screen_w, screen_h;
    uint8_t           *nv12_y;
    uint8_t           *nv12_uv;
    int                nv12_stride;
} live_eval_ctx_t;

static void *eval_pic_worker_fn(void *arg) {
    live_eval_ctx_t *w = (live_eval_ctx_t *)arg;
    pin_core(-1);
    for (;;) {
        pthread_mutex_lock(&w->mu);
        while (w->wr == w->rd && !w->stop) pthread_cond_wait(&w->cv, &w->mu);
        if (w->stop && w->wr == w->rd) {
            pthread_mutex_unlock(&w->mu);
            break;
        }
        const unsigned s = w->rd % EVAL_PIC_SLOTS;
        const ofdm_mode_t *mode = w->mode[s];
        const size_t nc = w->n_cells[s];
        const double t_ms = w->t_ms[s];
        const double evm_db = w->evm_db[s];
        pthread_mutex_unlock(&w->mu);

        if (mode) {
            screen_buf_t *sb = NULL;
            if (w->do_video0) {
                if (!w->screen_ok) {
                    if (screen_open(mode->w, mode->h, screen_wait_cb) == 0) {
                        w->screen_ok = 1;
                        w->screen_w = mode->w;
                        w->screen_h = mode->h;
                    }
                } else if (w->screen_w != mode->w || w->screen_h != mode->h) {
                    if (screen_resize(mode->w, mode->h) == 0) {
                        w->screen_w = mode->w;
                        w->screen_h = mode->h;
                    }
                }
                if (w->screen_ok) sb = screen_get();
            }
            if (sb) {
                ofdm_decode_frame_nv12(mode, w->cells[s], nc, sb->y, sb->uv, sb->stride);
                ofdm_nv12_qa_push_timed(&w->qa, sb->y, sb->uv,
                                        (uint32_t)mode->w, (uint32_t)mode->h, (uint32_t)sb->stride,
                                        t_ms, evm_db);
                screen_push(sb);
            } else {
                if (!w->nv12_y) {
                    w->nv12_stride = (OFDM_MAX_W + 255) & ~255;
                    w->nv12_y  = (uint8_t *)malloc((size_t)w->nv12_stride * (size_t)OFDM_MAX_H);
                    w->nv12_uv = (uint8_t *)malloc((size_t)w->nv12_stride * (size_t)(OFDM_MAX_H / 2));
                }
                if (w->nv12_y && w->nv12_uv) {
                    ofdm_decode_frame_nv12(mode, w->cells[s], nc, w->nv12_y, w->nv12_uv, w->nv12_stride);
                    ofdm_nv12_qa_push_timed(&w->qa, w->nv12_y, w->nv12_uv,
                                            (uint32_t)mode->w, (uint32_t)mode->h, (uint32_t)w->nv12_stride,
                                            t_ms, evm_db);
                }
            }
        }

        pthread_mutex_lock(&w->mu);
        w->rd++;
        pthread_mutex_unlock(&w->mu);
    }
    return NULL;
}

static void on_eval_frame(void *vctx, const uint8_t *cells, size_t n_cells, const ofdm_mode_t *mode) {
    live_eval_ctx_t *w = (live_eval_ctx_t *)vctx;
    if (!mode) return;
    const uint64_t now = now_us();
    const double t_ms = (now > w->t_start_us) ? ((double)(now - w->t_start_us) * 1e-3) : 0.0;
    ofdm_status_t st;
    ofdm_frontend_status(w->fe, &st);

    pthread_mutex_lock(&w->mu);
    if (w->wr - w->rd >= EVAL_PIC_SLOTS) {
        w->replaced++;
        w->wr--;
    }
    const unsigned s = w->wr % EVAL_PIC_SLOTS;
    if (w->cells[s]) {
        const size_t lim = n_cells < OFDM_MAX_STREAM ? n_cells : OFDM_MAX_STREAM;
        memcpy(w->cells[s], cells, lim);
        w->n_cells[s] = lim;
        w->mode[s]    = mode;
        w->t_ms[s]    = t_ms;
        w->evm_db[s]  = st.evm_db;
        w->wr++;
        pthread_cond_signal(&w->cv);
    }
    pthread_mutex_unlock(&w->mu);
}

static int run_live_eval_s2(int freq_mhz, ofdm_band_t band, int two_ant, int gain_db, int use_nco,
                            double dur_sec, int do_video0,
                            const char *best_ppm, const char *worst_ppm, const char *mid_ppm,
                            const char *dump_s2sym,
                            const char *ap_path, const char *cp_path, const char *l1c_path,
                            const char *boot_path, const char *rpc_path) {
    if (dur_sec <= 0.5) dur_sec = 8.0;
    if (dur_sec > 120.0) dur_sec = 120.0;

    int loaded_here = 0;
    if (!s2_radio_present()) {
        int lrc = l1c_path ? radio_load_s2_lite_cp(ap_path, l1c_path, cp_path, &g_stop)
                           : radio_load_s2(ap_path, cp_path, &g_stop);
        if (lrc < 0) {
            fprintf(stderr, "[live-eval] ERROR: failed to boot Sparrow2 firmware\n");
            return 1;
        }
        loaded_here = 1;
    }

    if (s2_radio_open(boot_path, rpc_path) < 0) {
        fprintf(stderr, "[live-eval] ERROR: s2_radio_open failed\n");
        if (loaded_here) radio_stock(1);
        return 1;
    }

    if (s2_radio_tune(freq_mhz, band == OFDM_BAND_NARROW, two_ant, gain_db, use_nco, 1) < 0 ||
        s2_radio_start(two_ant, 1) < 0) {
        fprintf(stderr, "[live-eval] ERROR: s2_radio tune/start failed at %d MHz\n", freq_mhz);
        s2_radio_close();
        if (loaded_here) radio_stock(1);
        return 1;
    }

    ofdm_frontend_t *fe = ofdm_frontend_create(band);
    if (!fe) {
        s2_radio_stop();
        s2_radio_close();
        if (loaded_here) radio_stock(1);
        return 1;
    }

    live_eval_ctx_t ectx;
    memset(&ectx, 0, sizeof ectx);
    pthread_mutex_init(&ectx.mu, NULL);
    pthread_cond_init(&ectx.cv, NULL);
    ectx.fe        = fe;
    ectx.do_video0 = do_video0;
    ofdm_nv12_qa_init(&ectx.qa, 0);
    ofdm_nv12_qa_set_save_paths(&ectx.qa, best_ppm, worst_ppm);
    ofdm_nv12_qa_set_mid_path(&ectx.qa, mid_ppm);
    for (int s = 0; s < EVAL_PIC_SLOTS; s++) ectx.cells[s] = (uint8_t *)malloc(OFDM_MAX_STREAM);

    FILE *dump_f = NULL;
    if (dump_s2sym && dump_s2sym[0]) dump_f = fopen(dump_s2sym, "wb");

    ectx.t_start_us = now_us();
    const uint64_t end_us = ectx.t_start_us + (uint64_t)(dur_sec * 1e6);

    pthread_t pic_th;
    pthread_create(&pic_th, NULL, eval_pic_worker_fn, &ectx);

    uint64_t syms = 0u, telem_tagged = 0u;
    uint32_t last_ant_pkt[4] = { 0u, 0u, 0u, 0u };
    while (!g_stop && now_us() < end_us) {
        size_t cnt = 0u;
        const struct s2_ofdm_sym_pkt *pkts = s2_radio_next(200, &cnt);
        if (!pkts) {
            s2_radio_stats_t rst;
            s2_radio_stats(&rst);
            if (rst.failed) {
                fprintf(stderr, "[live-eval] ERROR: USB 3.0 stream lost\n");
                break;
            }
            continue;
        }
        if (dump_f && cnt > 0u) (void)fwrite(pkts, sizeof pkts[0], cnt, dump_f);
        for (size_t i = 0; i < cnt; i++) {
            if (pkts[i].magic != S2_OFDM_SYM_PKT_MAGIC) continue;
            if (S2_OFDM_PKT_TELEM_TAG_VALID(pkts[i].reserved)) {
                last_ant_pkt[(pkts[i].reserved >> 28) & 3u] = pkts[i].reserved;
                telem_tagged++;
            }
            ofdm_frontend_push_s2_pkt(fe, pkts[i].sym_idx, pkts[i].ph, pkts[i].flags,
                                      pkts[i].inner_q15, pkts[i].evm_q15, pkts[i].band_pwr,
                                      pkts[i].dl_iq, pkts[i].nib, on_eval_frame, &ectx);
            syms++;
        }
        s2_radio_done();
    }

    const double elapsed_s = (double)(now_us() - ectx.t_start_us) * 1e-6;
    s2_radio_stop();
    fprintf(stderr, "[live-eval] CAPTURE_DONE (safe to power off VTX)\n");
    fflush(stderr);
    if (dump_f) fclose(dump_f);

    pthread_mutex_lock(&ectx.mu);
    ectx.stop = 1;
    pthread_cond_signal(&ectx.cv);
    pthread_mutex_unlock(&ectx.mu);
    pthread_join(pic_th, NULL);

    s2_radio_stats_t fst;
    s2_radio_stats(&fst);
    ofdm_status_t st;
    ofdm_frontend_status(fe, &st);
    const ofdm_osd_t *osd = ofdm_frontend_osd(fe);

    fprintf(stderr,
            "[live-eval] DONE: freq=%dMHz band=%s ants=%d dur=%.2fs syms=%llu chunks=%llu rdrop=%u "
            "ap_ovr=%u ap_avg=%u us [dsp=%u ap=%u] max=%u us\n",
            freq_mhz, ofdm_band_name(band), (two_ant == 4) ? 4 : (two_ant ? 2 : 1), elapsed_s,
            (unsigned long long)syms, (unsigned long long)fst.chunks, fst.ring_drops,
            fst.ap_overruns, fst.ap_avg_proc_us, fst.ap_avg_dsp_us, fst.ap_avg_ap_us, fst.ap_max_proc_us);
    fprintf(stderr,
            "[live-eval] decode: frames=%llu dropped=%llu held=%llu pic_rep=%llu locked=%d mode=%s "
            "evm=%.2fdB osd_pkts=%llu osd_bad=%llu\n",
            (unsigned long long)st.frames, (unsigned long long)st.dropped, (unsigned long long)st.held,
            (unsigned long long)ectx.replaced, st.locked, st.mode ? st.mode->name : "?", st.evm_db,
            (unsigned long long)osd->packets, (unsigned long long)osd->bad);
    if (telem_tagged > 0u) {
        const int fmt8 = (two_ant == 4 && !s2_radio_is_door2());
        fprintf(stderr, "[live-eval] pkt_telem (tagged=%llu/%llu):",
                (unsigned long long)telem_tagged, (unsigned long long)syms);
        for (int a = 0; a < 4; a++) {
            uint32_t act = 0u, clp = 0u, sh = 0u, rms = 0u;
            int32_t gdb = 0;
            if (s2_ofdm_pkt_unpack_ant_telem(last_ant_pkt[a], NULL, &act, &clp, &sh, &gdb, &rms)) {
                fprintf(stderr, " A%d[%s%s]=%ddBm(g=%+d,rms=%u,sh=%u)",
                        a, act ? "on" : "off", clp ? ",clip" : "",
                        hud_ant_dbm_from_rms(rms, (int)gdb, fmt8), (int)gdb, rms, sh);
            }
        }
        fprintf(stderr, "\n");
    }
    struct s2_ofdm_telem tm;
    if (s2_radio_telem(&tm) == 0) {
        if (tm.ant_mask == 0x0fu) {
            fprintf(stderr,
                    "[live-eval] telem: state=%u A0=%+ddB(rms=%u pk=%u) A1=%+ddB(rms=%u pk=%u) "
                    "A2=%+ddB(rms=%u pk=%u) A3=%+ddB(rms=%u pk=%u) clip=0x%x share=%u/%u/%u/%u "
                    "cp=%uus(%u) nco=%+dHz cfo=%+dHz coh=%u/1024 slip=%+d(cnt=%u rev=%u) agc=%u ovr=%u\n",
                    tm.state,
                    tm.gain_a0, tm.rms_a0, tm.peak_a0, tm.gain_a1, tm.rms_a1, tm.peak_a1,
                    tm.gain_a2, tm.rms_a2, tm.peak_a2, tm.gain_a3, tm.rms_a3, tm.peak_a3,
                    tm.clip_mask,
                    (tm.share_q8 >> 0) & 0xffu, (tm.share_q8 >> 8) & 0xffu,
                    (tm.share_q8 >> 16) & 0xffu, (tm.share_q8 >> 24) & 0xffu,
                    tm.cp_build_us, tm.cp_builds,
                    tm.nco_hz, tm.cfo_resid_hz, tm.cp_coh_q10, tm.slip_total, tm.slip_count, tm.slip_rev,
                    tm.agc_updates, tm.overruns);
        } else {
            fprintf(stderr,
                    "[live-eval] telem: state=%u gA2=%+d(rms=%u pk=%u) gA3=%+d(rms=%u pk=%u) "
                    "clip=0x%x cp=%uus(%u) nco=%+dHz cfo=%+dHz coh=%u/1024 slip=%+d(cnt=%u rev=%u) agc=%u ovr=%u\n",
                    tm.state, tm.gain_a2, tm.rms_a2, tm.peak_a2, tm.gain_a3, tm.rms_a3, tm.peak_a3,
                    tm.clip_mask, tm.cp_build_us, tm.cp_builds,
                    tm.nco_hz, tm.cfo_resid_hz, tm.cp_coh_q10, tm.slip_total, tm.slip_count, tm.slip_rev,
                    tm.agc_updates, tm.overruns);
        }
    }
    struct s2_csi_snap csi;
    if (s2_radio_csi_snap(&csi) == 0) {
        double h_rms[4] = { 0.0, 0.0, 0.0, 0.0 };
        for (int a = 0; a < 4; a++) {
            double acc = 0.0;
            for (int k = 0; k < 112; k++) {
                uint32_t hw = csi.h_comb_q15[a][k];
                double hr = (double)(int16_t)(hw & 0xffffu);
                double hi = (double)(int16_t)(hw >> 16);
                acc += hr * hr + hi * hi;
            }
            h_rms[a] = sqrt(acc / 112.0);
        }
        fprintf(stderr,
                "[live-eval] csi-snap: gen=%u sym=%u freq=%ukHz nco=%+dHz ants=%u sh=%d clip=0x%x h_rms=%.0f/%.0f/%.0f/%.0f\n",
                csi.w_gen, csi.sym_idx, csi.freq_khz, csi.nco_hz, csi.ants, csi.sh, csi.clip_mask,
                h_rms[0], h_rms[1], h_rms[2], h_rms[3]);
    }
    {
        uint32_t fr[10] = { 0 };
        if (s2_radio_read32(0x733f0200u, &fr[0]) == 0 && fr[0] == 0x53324652u) {
            for (int i = 1; i < 10; i++) (void)s2_radio_read32(0x733f0200u + (uint32_t)(i * 4), &fr[i]);
            if (fr[1] != 0xffffffffu) {
                const char *kind = (fr[3] & 0x80000000u) ? "lap_us" : ((fr[3] & 0x40000000u) ? "wait_lag" : "lag");
                fprintf(stderr, "[live-eval] ovr-diag: first_k=%u b=%u %s=%u rd=%u wr=%u gj=%u pi_slips=%u skips=%u restarts=%u\n",
                        fr[1], fr[2], kind, fr[3] & 0x3fffffffu, fr[4], fr[5], fr[6], fr[7], fr[8], fr[9]);
            } else {
                fprintf(stderr, "[live-eval] ovr-diag: none gj=%u pi_slips=%u skips=%u restarts=%u\n",
                        fr[6], fr[7], fr[8], fr[9]);
            }
        }
    }

    ofdm_nv12_qa_set_duration_ms(&ectx.qa, elapsed_s * 1000.0);
    print_qa_summary(&ectx.qa, 1);

    if (ectx.screen_ok) screen_close();
    ofdm_nv12_qa_free(&ectx.qa);
    free(ectx.nv12_y);
    free(ectx.nv12_uv);
    for (int s = 0; s < EVAL_PIC_SLOTS; s++) free(ectx.cells[s]);
    pthread_mutex_destroy(&ectx.mu);
    pthread_cond_destroy(&ectx.cv);
    ofdm_frontend_destroy(fe);

    s2_radio_close();
    if (loaded_here) radio_stock(1);
    return fst.failed ? 1 : 0;
}

static int run_dsp_test(const char *ap_path, const char *cp_path, const char *l1c_path,
                        const char *boot_path, const char *rpc_path) {
    int loaded_here = 0, rc = 1;
    if (!s2_radio_present()) {
        int lrc = l1c_path ? radio_load_s2_lite_cp(ap_path, l1c_path, cp_path, &g_stop)
                           : radio_load_s2(ap_path, cp_path, &g_stop);
        if (lrc < 0) return 1;
        loaded_here = 1;
    }
    if (s2_radio_open(boot_path, rpc_path) < 0) { if (loaded_here) radio_stock(1); return 1; }

    uint32_t noop_cyc = 0u, fft_cyc = 0u;
    if (s2_radio_dsp_call(DSP_OP_NOOP, 0u, 0u, 0u, &noop_cyc) < 0) {
        fprintf(stderr, "dsp-test: OP_NOOP failed\n");
        goto out;
    }

    int16_t in_iq[1024 * 2], out_iq[1024 * 2];
    const int k0 = 37;
    for (int n = 0; n < 1024; n++) {
        const double ang = 2.0 * M_PI * (double)(k0 * n) / 1024.0;
        in_iq[2 * n]     = (int16_t)lrint(1536.0 * cos(ang));
        in_iq[2 * n + 1] = (int16_t)lrint(1536.0 * sin(ang));
    }
    if (s2_radio_dsp_write(0x20000u, in_iq, sizeof in_iq) < 0 ||
        s2_radio_dsp_call(DSP_OP_FFT1024, 0x20000u, 0x22000u, 0x24000u, &fft_cyc) < 0 ||
        s2_radio_dsp_read(0x22000u, out_iq, sizeof out_iq) < 0) {
        fprintf(stderr, "dsp-test: OP_FFT1024 transfer/RPC failed\n");
        goto out;
    }
    int best_k = 0;
    double best_p = -1.0, max_spur = 0.0;
    for (int k = 0; k < 1024; k++) {
        const double re = (double)out_iq[2 * k], im = (double)out_iq[2 * k + 1];
        const double p = re * re + im * im;
        if (p > best_p) { best_p = p; best_k = k; }
    }
    for (int k = 0; k < 1024; k++) {
        if (k == best_k) continue;
        const double re = (double)out_iq[2 * k], im = (double)out_iq[2 * k + 1];
        const double p = re * re + im * im;
        if (p > max_spur) max_spur = p;
    }
    const double sfdr_db = 10.0 * log10(best_p / (max_spur > 1e-12 ? max_spur : 1e-12));
    int pass = (best_k == k0 && sfdr_db >= 65.0);

    /* Phase D Stage D1: verify OP_OFDM_UNPACK_4ANT (shift=4) + OP_OFDM_MRC4_COMBINE bit-exact. */
    uint32_t unp_cyc = 0u, mrc4_cyc = 0u;
    int unp_mis = 0, mrc4_mis = 0;
    {
        int8_t raw8[1024 * 8];
        int16_t out02[1024 * 4], out13[1024 * 4];
        uint32_t rng = 0xD14A4701u;
        for (int i = 0; i < 1024 * 8; i++) {
            rng = rng * 1664525u + 1013904223u;
            raw8[i] = (int8_t)(rng >> 24);
        }
        if (s2_radio_dsp_write(0x32000u, raw8, sizeof raw8) < 0 ||
            s2_radio_dsp_call(DSP_OP_OFDM_UNPACK_4ANT, 0x32000u, 0x2E000u, 4u, &unp_cyc) < 0 ||
            s2_radio_dsp_read(0x2E000u, out02, sizeof out02) < 0 ||
            s2_radio_dsp_read(0x30000u, out13, sizeof out13) < 0) {
            fprintf(stderr, "dsp-test: OP_OFDM_UNPACK_4ANT failed\n");
            goto out;
        }
        for (int n = 0; n < 1024; n++) {
            const int16_t e0i = (int16_t)((int)raw8[8 * n + 0] << 4);
            const int16_t e0q = (int16_t)((int)raw8[8 * n + 1] << 4);
            const int16_t e1i = (int16_t)((int)raw8[8 * n + 2] << 4);
            const int16_t e1q = (int16_t)((int)raw8[8 * n + 3] << 4);
            const int16_t e2i = (int16_t)((int)raw8[8 * n + 4] << 4);
            const int16_t e2q = (int16_t)((int)raw8[8 * n + 5] << 4);
            const int16_t e3i = (int16_t)((int)raw8[8 * n + 6] << 4);
            const int16_t e3q = (int16_t)((int)raw8[8 * n + 7] << 4);
            if (out02[4 * n + 0] != e0i || out02[4 * n + 1] != e0q ||
                out02[4 * n + 2] != e2i || out02[4 * n + 3] != e2q ||
                out13[4 * n + 0] != e1i || out13[4 * n + 1] != e1q ||
                out13[4 * n + 2] != e3i || out13[4 * n + 3] != e3q) {
                unp_mis++;
            }
        }
        /* Also test OP_OFDM_UNPACK_4ANT with non-zero pre-NCO DC subtraction (a3 = 0x2A000 | 4) */
        int16_t dc_buf[64];
        const int16_t dc02[4] = { 43, -19, -7, 112 };
        const int16_t dc13[4] = { -85, 64, 15, -31 };
        for (int m = 0; m < 8; m++) {
            for (int j = 0; j < 4; j++) {
                dc_buf[4 * m + j]      = dc02[j];
                dc_buf[32 + 4 * m + j] = dc13[j];
            }
        }
        if (s2_radio_dsp_write(0x2A000u, dc_buf, sizeof dc_buf) < 0 ||
            s2_radio_dsp_call(DSP_OP_OFDM_UNPACK_4ANT, 0x32000u, 0x2E000u, 0x2A004u, &unp_cyc) < 0 ||
            s2_radio_dsp_read(0x2E000u, out02, sizeof out02) < 0 ||
            s2_radio_dsp_read(0x30000u, out13, sizeof out13) < 0) {
            fprintf(stderr, "dsp-test: OP_OFDM_UNPACK_4ANT+DC failed\n");
            goto out;
        }
        for (int n = 0; n < 1024; n++) {
            const int16_t e0i = (int16_t)(((int)raw8[8 * n + 0] << 4) - dc02[0]);
            const int16_t e0q = (int16_t)(((int)raw8[8 * n + 1] << 4) - dc02[1]);
            const int16_t e2i = (int16_t)(((int)raw8[8 * n + 4] << 4) - dc02[2]);
            const int16_t e2q = (int16_t)(((int)raw8[8 * n + 5] << 4) - dc02[3]);
            const int16_t e1i = (int16_t)(((int)raw8[8 * n + 2] << 4) - dc13[0]);
            const int16_t e1q = (int16_t)(((int)raw8[8 * n + 3] << 4) - dc13[1]);
            const int16_t e3i = (int16_t)(((int)raw8[8 * n + 6] << 4) - dc13[2]);
            const int16_t e3q = (int16_t)(((int)raw8[8 * n + 7] << 4) - dc13[3]);
            if (out02[4 * n + 0] != e0i || out02[4 * n + 1] != e0q ||
                out02[4 * n + 2] != e2i || out02[4 * n + 3] != e2q ||
                out13[4 * n + 0] != e1i || out13[4 * n + 1] != e1q ||
                out13[4 * n + 2] != e3i || out13[4 * n + 3] != e3q) {
                unp_mis++;
            }
        }
        static int16_t w4[4 * 1024 * 2], y4[4 * 1024 * 2], z4[1024 * 2];
        for (int i = 0; i < 4 * 1024 * 2; i++) {
            rng = rng * 1664525u + 1013904223u;
            w4[i] = (int16_t)((int32_t)(rng >> 18) - 8192);
            rng = rng * 1664525u + 1013904223u;
            y4[i] = (int16_t)((int32_t)(rng >> 20) - 2048);
        }
        if (s2_radio_dsp_write(0x20000u, w4, sizeof w4) < 0 ||
            s2_radio_dsp_write(0x3C000u, y4, sizeof y4) < 0 ||
            s2_radio_dsp_call(DSP_OP_OFDM_MRC4_COMBINE, 0x3C000u, 0x20000u, 0x4C000u, &mrc4_cyc) < 0 ||
            s2_radio_dsp_read(0x4C000u, z4, sizeof z4) < 0) {
            fprintf(stderr, "dsp-test: OP_OFDM_MRC4_COMBINE failed\n");
            goto out;
        }
        for (int k = 0; k < 1024; k++) {
            int32_t zr = 0, zi = 0;
            for (int a = 0; a < 4; a++) {
                const int32_t wr = w4[(a * 1024 + k) * 2 + 0];
                const int32_t wi = w4[(a * 1024 + k) * 2 + 1];
                const int32_t yr = y4[(a * 1024 + k) * 2 + 0];
                const int32_t yi = y4[(a * 1024 + k) * 2 + 1];
                int32_t pr = (wr * yr + wi * yi) >> 15;
                int32_t pi = (wr * yi - wi * yr) >> 15;
                if (pr > 32767) pr = 32767; else if (pr < -32768) pr = -32768;
                if (pi > 32767) pi = 32767; else if (pi < -32768) pi = -32768;
                zr += pr;
                zi += pi;
                if (zr > 32767) zr = 32767; else if (zr < -32768) zr = -32768;
                if (zi > 32767) zi = 32767; else if (zi < -32768) zi = -32768;
            }
            if (z4[2 * k] != (int16_t)zr || z4[2 * k + 1] != (int16_t)zi) mrc4_mis++;
        }
        if (unp_mis != 0 || mrc4_mis != 0) pass = 0;
    }

    fprintf(stderr, "dsp-test: noop=%.2fus fft1024=%.2fus(peak=%d/%d sfdr=%.1fdB) "
                    "unpack4=%.2fus(mis=%d) mrc4=%.2fus(mis=%d) %s\n",
            (double)noop_cyc / 416.0, (double)fft_cyc / 416.0,
            best_k, k0, sfdr_db,
            (double)unp_cyc / 416.0, unp_mis,
            (double)mrc4_cyc / 416.0, mrc4_mis,
            pass ? "PASS" : "FAIL");
    rc = pass ? 0 : 1;
out:
    s2_radio_close();
    if (loaded_here) radio_stock(1);
    return rc;
}

int main(int argc, char **argv) {
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    fprintf(stderr, "open_ofdm: build %s\n", OPEN_OFDM_BUILD_ID);
    ofdm_blocks_init();

    const char *ap_path   = TG_PATH_CURRENT "/mods/open_ofdm/assets/ap_ofdm.bin";
    const char *cp_path   = TG_PATH_CURRENT "/mods/open_ofdm/assets/cp_ofdm.bin";
    const char *l1c_path  = TG_PATH_CURRENT "/mods/open_ofdm/assets/l1c_ofdm.bin";
    const char *boot_path = TG_PATH_CURRENT "/mods/open_ofdm/assets/dsp_boot.bin";
    const char *rpc_path  = TG_PATH_CURRENT "/mods/open_ofdm/assets/dsp_rpc.bin";
    if (argc >= 2 && strcmp(argv[1], "stock") == 0) return radio_stock(1) == 0 ? 0 : 1;
    if (argc >= 4 && strcmp(argv[1], "load-s2") == 0) return radio_load_s2(argv[2], argv[3], &g_stop) == 0 ? 0 : 1;
    if (argc >= 4 && strcmp(argv[1], "load-s2-lite") == 0) {
        const char *opt_cp = (argc >= 5) ? argv[4] : NULL;
        return radio_load_s2_lite_cp(argv[2], argv[3], opt_cp, &g_stop) == 0 ? 0 : 1;
    }

    if (argc >= 2 && strcmp(argv[1], "demod-batch") == 0) {
        s2_demod_batch_cfg_t cfg;
        memset(&cfg, 0, sizeof cfg);
        cfg.ants      = 2;
        cfg.offset_hz = -487000.0;
        cfg.boot_path = boot_path;
        cfg.rpc_path  = rpc_path;
        int batch_l1c_lite = 0;
        for (int i = 2; i < argc; i++) {
            if (strcmp(argv[i], "--ant1") == 0) cfg.ants = 1;
            else if (strcmp(argv[i], "--ant2") == 0) cfg.ants = 2;
            else if (strcmp(argv[i], "--ant4") == 0) cfg.ants = 4;
            else if (strcmp(argv[i], "--ants") == 0 && i + 1 < argc) cfg.ants = atoi(argv[++i]);
            else if (strcmp(argv[i], "--wrap") == 0) cfg.wrap_test = 1;
            else if (strcmp(argv[i], "--live-fe") == 0) cfg.live_fe = 1;
            else if (strcmp(argv[i], "--offset") == 0 && i + 1 < argc) cfg.offset_hz = atof(argv[++i]);
            else if (strcmp(argv[i], "--max-syms") == 0 && i + 1 < argc) cfg.max_syms = (uint32_t)strtoul(argv[++i], NULL, 0);
            else if (strcmp(argv[i], "--loop-syms") == 0 && i + 1 < argc) cfg.loop_syms = (uint32_t)strtoul(argv[++i], NULL, 0);
            else if (strcmp(argv[i], "--sec") == 0 && i + 1 < argc) cfg.dur_sec = atof(argv[++i]);
            else if (strcmp(argv[i], "--loop-sec") == 0 && i + 1 < argc) cfg.loop_sec = atof(argv[++i]);
            else if (strcmp(argv[i], "--cfo-hz") == 0 && i + 1 < argc) cfg.inj_cfo_hz = atof(argv[++i]);
            else if (strcmp(argv[i], "--drift-hz-s") == 0 && i + 1 < argc) cfg.drift_hz_s = atof(argv[++i]);
            else if (strcmp(argv[i], "--cp-off") == 0 && i + 1 < argc) cfg.cp_off = atoi(argv[++i]);
            else if ((strcmp(argv[i], "-o") == 0 || strcmp(argv[i], "--out") == 0) && i + 1 < argc) cfg.out_path = argv[++i];
            else if (strcmp(argv[i], "--ap") == 0 && i + 1 < argc) ap_path = argv[++i];
            else if (strcmp(argv[i], "--cp") == 0 && i + 1 < argc) cp_path = argv[++i];
            else if (strcmp(argv[i], "--l1c") == 0 && i + 1 < argc) { l1c_path = argv[++i]; batch_l1c_lite = 1; }
            else if (strcmp(argv[i], "--l1c-lite") == 0) batch_l1c_lite = 1;
            else if (strcmp(argv[i], "--boot") == 0 && i + 1 < argc) cfg.boot_path = argv[++i];
            else if (strcmp(argv[i], "--rpc") == 0 && i + 1 < argc) cfg.rpc_path = argv[++i];
            else if (argv[i][0] != '-') cfg.iq_path = argv[i];
            else { fprintf(stderr, "[demod-batch] unknown arg: %s\n", argv[i]); return 1; }
        }
        if (!cfg.iq_path || !cfg.out_path) {
            fprintf(stderr, "Usage: open_ofdm_view demod-batch <file.iq> [--ant1|--ant2|--ant4] [--offset HZ] [--live-fe] "
                            "[--loop-syms N] [--sec S|--max-syms N] [--cfo-hz HZ] [--drift-hz-s HZ/S] "
                            "[--cp-off SAMPS] [--l1c-lite] -o <out.s2sym|->\n");
            return 1;
        }
        int loaded_here = 0;
        if (!s2_radio_present()) {
            int lrc = batch_l1c_lite ? radio_load_s2_lite_cp(ap_path, l1c_path, cp_path, &g_stop)
                                     : radio_load_s2(ap_path, cp_path, &g_stop);
            if (lrc < 0) return 1;
            loaded_here = 1;
        }
        int rc = s2_radio_demod_batch(&cfg);
        if (loaded_here) radio_stock(1);
        return rc == 0 ? 0 : 1;
    }

    if (argc >= 2 && strcmp(argv[1], "live-eval") == 0) {
        int ev_freq = TG_OPEN_OFDM_DEFAULT_FREQ;
        ofdm_band_t ev_band = OFDM_BAND_WIDE;
        int ev_l1c_lite = (access(l1c_path, R_OK) == 0) ? 1 : 0;
        int ev_two_ant = ev_l1c_lite ? 4 : 2;
        int ev_ants_explicit = 0;
        int ev_gain = 12, ev_nco = 1, ev_video0 = 0;
        double ev_sec = 8.0;
        const char *ev_best = NULL, *ev_worst = NULL, *ev_mid = NULL, *ev_dump = NULL;
        s2_stream_opts_t ev_opts;
        s2_radio_get_opts(&ev_opts);
        for (int i = 2; i < argc; i++) {
            if ((strcmp(argv[i], "-f") == 0 || strcmp(argv[i], "--freq") == 0) && i + 1 < argc) ev_freq = atoi(argv[++i]);
            else if (strcmp(argv[i], "--band") == 0 && i + 1 < argc) {
                const char *b = argv[++i];
                ev_band = (strcmp(b, "narrow") == 0) ? OFDM_BAND_NARROW : OFDM_BAND_WIDE;
            }
            else if (strcmp(argv[i], "--ant1") == 0) { ev_two_ant = 0; ev_ants_explicit = 1; }
            else if (strcmp(argv[i], "--ant2") == 0) { ev_two_ant = 2; ev_ants_explicit = 1; }
            else if (strcmp(argv[i], "--ant4") == 0) { ev_two_ant = 4; ev_l1c_lite = 1; ev_ants_explicit = 1; }
            else if (strcmp(argv[i], "--ants") == 0 && i + 1 < argc) {
                int na = atoi(argv[++i]);
                ev_two_ant = (na == 4) ? 4 : ((na == 1) ? 0 : 2);
                if (na == 4) ev_l1c_lite = 1;
                ev_ants_explicit = 1;
            }
            else if (strcmp(argv[i], "--gain") == 0 && i + 1 < argc) ev_gain = atoi(argv[++i]);
            else if (strcmp(argv[i], "--nco") == 0 && i + 1 < argc) ev_nco = atoi(argv[++i]) ? 1 : 0;
            else if (strcmp(argv[i], "--iqmc") == 0 && i + 1 < argc) ev_opts.iqmc_mode = atoi(argv[++i]);
            else if (strcmp(argv[i], "--lo-offset-khz") == 0 && i + 1 < argc) (void)radio_set_s2_lo_khz(atoi(argv[++i]));
            else if (strcmp(argv[i], "--track") == 0 && i + 1 < argc) ev_opts.track = atoi(argv[++i]);
            else if (strcmp(argv[i], "--slip") == 0 && i + 1 < argc) ev_opts.slip = atoi(argv[++i]) ? 1 : 0;
            else if (strcmp(argv[i], "--level") == 0 && i + 1 < argc) ev_opts.level = atoi(argv[++i]) ? 1 : 0;
            else if (strcmp(argv[i], "--catchup") == 0 && i + 1 < argc) ev_opts.catchup = atoi(argv[++i]) ? 1 : 0;
            else if (strcmp(argv[i], "--keep-shift") == 0 && i + 1 < argc) ev_opts.keep_shift = atoi(argv[++i]) ? 1 : 0;
            else if (strcmp(argv[i], "--skip-ahead") == 0 && i + 1 < argc) ev_opts.skip_ahead = atoi(argv[++i]) ? 1 : 0;
            else if (strcmp(argv[i], "--agc-peaks") == 0 && i + 1 < argc) ev_opts.agc_peaks = atoi(argv[++i]) ? 1 : 0;
            else if (strcmp(argv[i], "--gain-hold") == 0 && i + 1 < argc) ev_opts.gain_hold_db = atoi(argv[++i]);
            else if (strcmp(argv[i], "--sec") == 0 && i + 1 < argc) ev_sec = atof(argv[++i]);
            else if (strcmp(argv[i], "--video0") == 0) ev_video0 = 1;
            else if (strcmp(argv[i], "--save-best") == 0 && i + 1 < argc) ev_best = argv[++i];
            else if (strcmp(argv[i], "--save-worst") == 0 && i + 1 < argc) ev_worst = argv[++i];
            else if (strcmp(argv[i], "--save-mid") == 0 && i + 1 < argc) ev_mid = argv[++i];
            else if (strcmp(argv[i], "--dump-s2sym") == 0 && i + 1 < argc) ev_dump = argv[++i];
            else if (strcmp(argv[i], "--ap") == 0 && i + 1 < argc) ap_path = argv[++i];
            else if (strcmp(argv[i], "--cp") == 0 && i + 1 < argc) cp_path = argv[++i];
            else if (strcmp(argv[i], "--l1c") == 0 && i + 1 < argc) { l1c_path = argv[++i]; ev_l1c_lite = 1; }
            else if (strcmp(argv[i], "--l1c-lite") == 0) ev_l1c_lite = 1;
            else if (strcmp(argv[i], "--stock-l1c") == 0) { ev_l1c_lite = 0; if (!ev_ants_explicit) ev_two_ant = 2; }
            else if (strcmp(argv[i], "--boot") == 0 && i + 1 < argc) boot_path = argv[++i];
            else if (strcmp(argv[i], "--rpc") == 0 && i + 1 < argc) rpc_path = argv[++i];
            else { fprintf(stderr, "[live-eval] unknown arg: %s\n", argv[i]); return 1; }
        }
        if (!ev_l1c_lite && ev_two_ant == 4) ev_two_ant = 2;
        s2_radio_set_opts(&ev_opts);
        return run_live_eval_s2(ev_freq, ev_band, ev_two_ant, ev_gain, ev_nco, ev_sec, ev_video0,
                                ev_best, ev_worst, ev_mid, ev_dump,
                                ap_path, cp_path, ev_l1c_lite ? l1c_path : NULL, boot_path, rpc_path);
    }

    if (argc >= 2 && strcmp(argv[1], "dsp-test") == 0) {
        int use_lite = (access(l1c_path, R_OK) == 0) ? 1 : 0;
        for (int i = 2; i < argc; i++) {
            if (strcmp(argv[i], "--ap") == 0 && i + 1 < argc) ap_path = argv[++i];
            else if (strcmp(argv[i], "--cp") == 0 && i + 1 < argc) cp_path = argv[++i];
            else if (strcmp(argv[i], "--l1c") == 0 && i + 1 < argc) { l1c_path = argv[++i]; use_lite = 1; }
            else if (strcmp(argv[i], "--l1c-lite") == 0) use_lite = 1;
            else if (strcmp(argv[i], "--stock-l1c") == 0) use_lite = 0;
            else if (strcmp(argv[i], "--boot") == 0 && i + 1 < argc) boot_path = argv[++i];
            else if (strcmp(argv[i], "--rpc") == 0 && i + 1 < argc) rpc_path = argv[++i];
        }
        return run_dsp_test(ap_path, cp_path, use_lite ? l1c_path : NULL, boot_path, rpc_path);
    }

    if (argc >= 2 && strcmp(argv[1], "scan") == 0) {
        int gain_db = 12, use_lite = (access(l1c_path, R_OK) == 0) ? 1 : 0;
        const char *out_path = NULL;
        for (int i = 2; i < argc; i++) {
            if (strcmp(argv[i], "--gain") == 0 && i + 1 < argc) gain_db = atoi(argv[++i]);
            else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) out_path = argv[++i];
            else if (strcmp(argv[i], "--ap") == 0 && i + 1 < argc) ap_path = argv[++i];
            else if (strcmp(argv[i], "--cp") == 0 && i + 1 < argc) cp_path = argv[++i];
            else if (strcmp(argv[i], "--l1c") == 0 && i + 1 < argc) { l1c_path = argv[++i]; use_lite = 1; }
            else if (strcmp(argv[i], "--l1c-lite") == 0) use_lite = 1;
            else if (strcmp(argv[i], "--stock-l1c") == 0) use_lite = 0;
            else if (strcmp(argv[i], "--boot") == 0 && i + 1 < argc) boot_path = argv[++i];
            else if (strcmp(argv[i], "--rpc") == 0 && i + 1 < argc) rpc_path = argv[++i];
        }
        char def_out[256];
        if (!out_path) {
            const char *dd = getenv("TG_DATA_DIR");
            snprintf(def_out, sizeof def_out, "%s/scan-results.txt", dd && *dd ? dd : "/tmp");
            out_path = def_out;
        }
        return run_scan(gain_db, out_path, ap_path, cp_path, use_lite ? l1c_path : NULL, boot_path, rpc_path);
    }

    int freq_mhz = TG_OPEN_OFDM_DEFAULT_FREQ;
    int gain_db = 12, show_osd = 1, use_nco = 1;
    int band_sel = -1;
    int use_l1c_lite = (access(l1c_path, R_OK) == 0) ? 1 : 0;
    const char *replay_path = NULL, *ppm_path = NULL, *best_ppm = NULL, *worst_ppm = NULL;
    int bench_nv12 = 0, do_qa = 0, do_video0 = 0, save_at = 0;
    s2_stream_opts_t s2_opts;
    s2_radio_get_opts(&s2_opts);
    if (getenv("OFDM_LO_OFFSET_KHZ")) (void)radio_set_s2_lo_khz(atoi(getenv("OFDM_LO_OFFSET_KHZ")));

    for (int i = 1; i < argc; i++) {
        if ((strcmp(argv[i], "-f") == 0 || strcmp(argv[i], "--freq") == 0) && i + 1 < argc) freq_mhz = atoi(argv[++i]);
        else if (strcmp(argv[i], "--band") == 0 && i + 1 < argc) {
            const char *b = argv[++i];
            band_sel = (strcmp(b, "wide") == 0) ? OFDM_BAND_WIDE : (strcmp(b, "narrow") == 0) ? OFDM_BAND_NARROW : -1;
        }
        else if (strcmp(argv[i], "--nco") == 0 && i + 1 < argc) use_nco = atoi(argv[++i]) ? 1 : 0;
        else if (strcmp(argv[i], "--iqmc") == 0 && i + 1 < argc) s2_opts.iqmc_mode = atoi(argv[++i]);
        else if (strcmp(argv[i], "--lo-offset-khz") == 0 && i + 1 < argc) (void)radio_set_s2_lo_khz(atoi(argv[++i]));
        else if (strcmp(argv[i], "--track") == 0 && i + 1 < argc) s2_opts.track = atoi(argv[++i]);
        else if (strcmp(argv[i], "--slip") == 0 && i + 1 < argc) s2_opts.slip = atoi(argv[++i]) ? 1 : 0;
        else if (strcmp(argv[i], "--level") == 0 && i + 1 < argc) s2_opts.level = atoi(argv[++i]) ? 1 : 0;
        else if (strcmp(argv[i], "--catchup") == 0 && i + 1 < argc) s2_opts.catchup = atoi(argv[++i]) ? 1 : 0;
        else if (strcmp(argv[i], "--keep-shift") == 0 && i + 1 < argc) s2_opts.keep_shift = atoi(argv[++i]) ? 1 : 0;
        else if (strcmp(argv[i], "--skip-ahead") == 0 && i + 1 < argc) s2_opts.skip_ahead = atoi(argv[++i]) ? 1 : 0;
        else if (strcmp(argv[i], "--agc-peaks") == 0 && i + 1 < argc) s2_opts.agc_peaks = atoi(argv[++i]) ? 1 : 0;
        else if (strcmp(argv[i], "--gain-hold") == 0 && i + 1 < argc) s2_opts.gain_hold_db = atoi(argv[++i]);
        else if (strcmp(argv[i], "--gain") == 0 && i + 1 < argc) gain_db = atoi(argv[++i]);
        else if (strcmp(argv[i], "--osd") == 0 && i + 1 < argc) show_osd = atoi(argv[++i]);
        else if (strcmp(argv[i], "--ap") == 0 && i + 1 < argc) ap_path = argv[++i];
        else if (strcmp(argv[i], "--cp") == 0 && i + 1 < argc) cp_path = argv[++i];
        else if (strcmp(argv[i], "--l1c") == 0 && i + 1 < argc) { l1c_path = argv[++i]; use_l1c_lite = 1; }
        else if (strcmp(argv[i], "--l1c-lite") == 0) use_l1c_lite = 1;
        else if (strcmp(argv[i], "--stock-l1c") == 0) use_l1c_lite = 0;
        else if (strcmp(argv[i], "--boot") == 0 && i + 1 < argc) boot_path = argv[++i];
        else if (strcmp(argv[i], "--rpc") == 0 && i + 1 < argc) rpc_path = argv[++i];
        else if (strcmp(argv[i], "--replay") == 0 && i + 1 < argc) replay_path = argv[++i];
        else if (strcmp(argv[i], "--ppm") == 0 && i + 1 < argc) ppm_path = argv[++i];
        else if (strcmp(argv[i], "--save-best") == 0 && i + 1 < argc) { best_ppm = argv[++i]; do_qa = 1; }
        else if (strcmp(argv[i], "--save-worst") == 0 && i + 1 < argc) { worst_ppm = argv[++i]; do_qa = 1; }
        else if (strcmp(argv[i], "--save-at") == 0 && i + 1 < argc) save_at = atoi(argv[++i]);
        else if (strcmp(argv[i], "--bench-nv12") == 0) bench_nv12 = 1;
        else if (strcmp(argv[i], "--qa") == 0) do_qa = 1;
        else if (strcmp(argv[i], "--video0") == 0) do_video0 = 1;
    }

    if (replay_path) return run_replay(replay_path, band_sel, ppm_path, best_ppm, worst_ppm,
                                       save_at, bench_nv12, do_qa, do_video0);
    s2_radio_set_opts(&s2_opts);
    if (freq_mhz < TG_OPEN_OFDM_MIN_FREQ || freq_mhz > TG_OPEN_OFDM_MAX_FREQ) return 1;

    return run_live_s2(freq_mhz, band_sel, use_nco, gain_db, show_osd,
                       ap_path, cp_path, use_l1c_lite ? l1c_path : NULL, boot_path, rpc_path);
}
