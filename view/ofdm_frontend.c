/* SPDX-License-Identifier: GPL-2.0-or-later */
/* OpenOFDM thin host frame/datalink assembler for Sparrow2-demodulated symbol packets
 * (ported from fpvDROID/kepyur mode.h, symbol_kind.h, and cell descrambling). */
#include "ofdm_frontend.h"
#include "ofdm_tables.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#if defined(__aarch64__)
#include <arm_neon.h>
#endif

#define FLY_MAX        180     /* ~3.0 s flywheel at 60 fps (keeps frame cadence across deep fades) */
#define BAD_SYM_INIT   0.080f  /* -11.0 dB EVM gate before first valid frame (rejects empty-channel noise) */
#define BAD_SYM        0.200f  /* -7.0 dB EVM snow-through gate without sequence lock */
#define BAD_SEQ        0.380f  /* -4.2 dB EVM snow-through gate when SEQ_SYNC/SEQ_FILL cadence is locked */
#define SEQ_KEEP       120000  /* keep sequence mode active for ~4.5 s after last confirmed SEQ_SYNC header */
#define S2_GAP_MOST    4096u
#define S2_LOCK_WINDOW 256u

/* Deterministic BPSK real-axis header/filler sign patterns across active carriers k=-444..+444
 * (bit j set => -1, clear => +1; SEQ_FILL = header 0,1,4..16 + mid-frame fillers, SEQ_SYNC = header sym 3).
 * Hard-sign correlation over ~744 data carriers gives +28 dB gain (<1e-11 false alarm at |r| >= 0.25). */
static const uint32_t SEQ_NEG[2][(OFDM_EQ_NB + 31) / 32] = {
    { 0x7faf0a14u, 0x9363d294u, 0x2b073e69u, 0x1162841du, 0x1b3372a0u, 0x11260c0du, 0xd3b373a3u,
      0xeddae0c0u, 0x69d7cbd7u, 0x1b77dab4u, 0x076ac187u, 0x64c8d0a0u, 0x84090303u, 0xdd1beec9u,
      0x956b870eu, 0x54ec9c69u, 0x844d8b03u, 0x975fefdau, 0x79976bc3u, 0xee98241du, 0x72e0b177u,
      0xf9f2e59au, 0x163861d7u, 0x7debe689u, 0x59e78f1eu, 0xe8906087u, 0x0d0a1377u, 0x0055ea84u },
    { 0x18102264u, 0xf9fbdd99u, 0x8d20e978u, 0x040a9d12u, 0x872effc7u, 0xa54ab7c7u, 0x78d3bfd7u,
      0x91bb562cu, 0x0cb9db1cu, 0xf37edf16u, 0x44a95838u, 0xeb7efd72u, 0xbd5285a1u, 0x1a7c140au,
      0xb95818b3u, 0xe160ebddu, 0x1c12af74u, 0x99b3441au, 0x9db9f958u, 0x951a9f16u, 0x7ec7264eu,
      0xd1a3c72eu, 0x95b9db3cu, 0x6ce1428fu, 0xf3e7cf36u, 0xd5a95a3cu, 0x128624ebu, 0x00abf548u }
};

#define BIN(k)         ((k) + 513)
#define CARRIER(j)     ((j) - 513)
#define B0             BIN(-444)

/* ---- Carrier descramble layout ---- */
typedef struct {
    uint8_t  band[OFDM_N];
    uint8_t  all_data[OFDM_N];
    int      n_all_data;
    uint8_t  gx[4][OFDM_N], gx_cell[4][OFDM_N];
    uint16_t cell[4][OFDM_N];
    int      n_cell[4];
#if defined(__aarch64__)
    uint16_t cell_base[4][64];
    uint8_t  cell_wide[4][64];
    uint8_t  cell_idx[4][64][16];
    int      cell_blks[4];
#endif
} layout_t;

static layout_t g_lay;
static int      g_lay_ready = 0;

static void layout_init(void) {
    if (g_lay_ready) return;
    memset(&g_lay, 0, sizeof g_lay);
    for (int j = 0; j < OFDM_N; j++) {
        const int k = CARRIER(j);
        g_lay.band[j] = (abs(k) <= 444) ? 1 : 0;
        g_lay.all_data[j] = OFDM_DATA_CELL[0][j] & OFDM_DATA_CELL[1][j] & OFDM_DATA_CELL[2][j] & OFDM_DATA_CELL[3][j];
        g_lay.n_all_data += g_lay.all_data[j];
    }
    for (int ph = 0; ph < 4; ph++) {
        for (int j = OFDM_N - 1; j >= 0; j--) {
            const int fi = OFDM_XOR_PATTERN[ph][j] >> 2;
            const int fq = OFDM_XOR_PATTERN[ph][j] & 3;
            g_lay.gx[ph][j] = (uint8_t)((fi >= 2) | ((fq >= 2) << 1)
                                        | ((fi == 0 || fi == 3) << 2)
                                        | ((fq == 0 || fq == 3) << 3));
            if (OFDM_DATA_CELL[ph][j] && g_lay.band[j])
                g_lay.cell[ph][g_lay.n_cell[ph]++] = (uint16_t)j;
        }
        for (int i = 0; i < g_lay.n_cell[ph]; i++)
            g_lay.gx_cell[ph][i] = g_lay.gx[ph][g_lay.cell[ph][i]];
#if defined(__aarch64__)
        int blks = g_lay.n_cell[ph] / 16;
        if (blks > 64) blks = 64;
        g_lay.cell_blks[ph] = blks;
        for (int b = 0; b < blks; b++) {
            uint16_t min_j = OFDM_N, max_j = 0;
            for (int k = 0; k < 16; k++) {
                const uint16_t j = g_lay.cell[ph][16 * b + k];
                if (j < min_j) min_j = j;
                if (j > max_j) max_j = j;
            }
            const int span = (int)max_j - (int)min_j;
            g_lay.cell_base[ph][b] = min_j;
            if (span < 32 && (int)min_j + 32 <= OFDM_N) g_lay.cell_wide[ph][b] = 0;
            else if (span < 64 && (int)min_j + 64 <= OFDM_N) g_lay.cell_wide[ph][b] = 1;
            else g_lay.cell_wide[ph][b] = 2;
            for (int k = 0; k < 16; k++)
                g_lay.cell_idx[ph][b][k] = (uint8_t)(g_lay.cell[ph][16 * b + k] - min_j);
        }
#endif
    }
    g_lay_ready = 1;
}

/* ---- SymbolKinds ---- */
#define SK_WIN       128
#define SK_EVERY     16
#define SK_CLEAN     0.258f
#define SK_MIN       0.1f
#define SK_MAX       0.3f
#define SK_NOISE      0.42f
#define SK_NOISE_SNOW 0.50f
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

static int sk_picture_cells(const sym_kinds_t *sk, uint64_t s, shares_t c, place_t at,
                            float (*own)(const void *), const void *arg) {
    if (c.axes < SK_AXES_QAM) return 1;
    if (at == PLACE_BEFORE && c.axes > SK_AXES_EDGE) return 0;
    const float loud = sk_loudness(sk, s);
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

/* ---- Mode tracking (ModeReader, ModeVote, VtxMode, PictureStart) ---- */
#define MR_SHORT_FROM 19
#define MR_SHORT_TO   26
#define MR_LONG_FROM  43
#define MR_LONG_TO    50
#define MODE_FIRST    3
#define MODE_CHANGE   60

typedef struct { int header_like, picture; } mode_reader_t;

static const ofdm_mode_t *mr_symbol(mode_reader_t *mr, int s, int picture) {
    if (s >= MR_SHORT_FROM && s <= MR_SHORT_TO && !picture) mr->header_like++;
    if (s == MR_SHORT_TO && mr->header_like < 5) return &OFDM_MODE_720P60;
    if (s >= MR_LONG_FROM && s <= MR_LONG_TO && picture) mr->picture++;
    if (s == MR_LONG_TO && mr->header_like >= 5) return mr->picture >= 4 ? &OFDM_MODE_1080P30 : &OFDM_MODE_540P90CROP;
    return NULL;
}

static int mr_tells(const ofdm_mode_t *m) {
    return m == &OFDM_MODE_720P60 || m == &OFDM_MODE_1080P30 || m == &OFDM_MODE_540P90CROP;
}

typedef struct {
    const ofdm_mode_t *mode;
    int                settled;
    int                agree;
    int                other[OFDM_NUM_MODES];
} mode_vote_t;

static int mv_told(mode_vote_t *mv, const ofdm_mode_t *m) {
    if (m == mv->mode) {
        for (int i = 0; i < OFDM_NUM_MODES; i++) if (mv->other[i] > 0) mv->other[i]--;
        if (!mv->settled && ++mv->agree >= MODE_FIRST) mv->settled = 1;
        return 0;
    }
    mv->agree = 0;
    int idx = 0;
    for (int i = 0; i < OFDM_NUM_MODES; i++) if (OFDM_MODES[i] == m) { idx = i; break; }
    if (++mv->other[idx] < (mv->settled ? MODE_CHANGE : MODE_FIRST)) return 0;
    mv->mode = m;
    mv->settled = 1;
    memset(mv->other, 0, sizeof mv->other);
    return 1;
}

typedef struct {
    mode_vote_t        vote;
    const ofdm_mode_t *told;
    mode_reader_t      reader;
    const ofdm_mode_t *said;
    int                agreed;
} vtx_mode_t;

static const ofdm_mode_t *vm_mode(const vtx_mode_t *vm) { return vm->told ? vm->told : vm->vote.mode; }

static int vm_told(vtx_mode_t *vm, const ofdm_mode_t *m) {
    const int other = (m != vm_mode(vm));
    vm->told = m;
    if (other) vm->said = NULL;
    return other;
}

static int vm_frame_begins(vtx_mode_t *vm, int header_seen, uint64_t gap) {
    const ofdm_mode_t *said = vm->said;
    vm->said = NULL;
    memset(&vm->reader, 0, sizeof vm->reader);
    if (!header_seen || !said || vm->told) return 0;
    const uint64_t frame = (uint64_t)said->frame;
    return (gap == frame || gap == frame + 1) && mv_told(&vm->vote, said);
}

static int vm_symbol(vtx_mode_t *vm, int s, int picture) {
    const ofdm_mode_t *said = mr_symbol(&vm->reader, s, picture);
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

static void ps_mode(pic_start_t *ps, const ofdm_mode_t *m) {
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

static const ofdm_status_mode_t *find_status_mode(uint8_t code) {
    for (size_t i = 0; i < sizeof(OFDM_STATUS_MODES) / sizeof(OFDM_STATUS_MODES[0]); i++)
        if (OFDM_STATUS_MODES[i].code == code) return &OFDM_STATUS_MODES[i];
    return NULL;
}

static int is_undecoded_mode(const ofdm_osd_t *o) {
    if (!o->have_status) return 0;
    const ofdm_status_mode_t *sm = find_status_mode(o->status[0]);
    if (!sm) return 0;
    for (int i = 0; i < OFDM_NUM_MODES; i++)
        if (strcmp(OFDM_MODES[i]->name, sm->name) == 0) return 0;
    return 1;
}

static const ofdm_mode_t *told_mode_from_osd(const ofdm_osd_t *o, ofdm_band_t band) {
    if (!o->have_status || o->status_repeats < 2) return NULL;
    const ofdm_status_mode_t *sm = find_status_mode(o->status[0]);
    if (!sm) return NULL;
    for (int i = 0; i < OFDM_NUM_MODES; i++)
        if (strcmp(OFDM_MODES[i]->name, sm->name) == 0 && OFDM_MODES[i]->band == band)
            return OFDM_MODES[i];
    return NULL;
}

/* ---- Frame timing math ---- */
typedef struct { int64_t n, longs; } frames_in_t;

static frames_in_t frames_in(const ofdm_mode_t *m, uint64_t gap) {
    const uint64_t cyc = (uint64_t)ofdm_mode_cycle(m);
    const int64_t n = (int64_t)((gap * (uint64_t)m->long_every + cyc / 2u) / cyc);
    const frames_in_t r = { n, (int64_t)gap - n * m->frame };
    return r;
}

static int whole_frames_mode(const ofdm_mode_t *m, uint64_t gap) {
    const frames_in_t f = frames_in(m, gap);
    return f.n >= 1 && f.longs >= 0 && f.longs <= f.n / m->long_every + 1;
}

static int whole_frames_band(uint64_t gap, ofdm_band_t band) {
    for (int i = 0; i < OFDM_NUM_MODES; i++)
        if (OFDM_MODES[i]->band == band && whole_frames_mode(OFDM_MODES[i], gap)) return 1;
    return 0;
}

static int late_header(const ofdm_mode_t *m, uint64_t gap) {
    const frames_in_t f = frames_in(m, gap);
    const int64_t late = f.longs - (f.n / m->long_every + 1);
    return f.n >= 1 && late > 0 && late <= m->picture_from - 16;
}

struct ofdm_frontend {
    ofdm_band_t        band;
    int                locked;
    int                bad;
    float              acq_cp, acq_hole, acq_pil;

    uint64_t           eq_sym_in;
    uint32_t           s2_idx;
    int                s2_have_idx;
    uint8_t            s2_good[S2_LOCK_WINDOW];
    unsigned           s2_good_at, s2_good_n;

    uint8_t            eq_qcode[OFDM_N];
    uint8_t           *cells;
    size_t             n_cells;
    int                rows_emitted;
    int                in_frame;
    int                special_run;
    int                seq_on;
    int                seq_run;
    int                seq_not;
    int                seq_left;
    uint64_t           sync_at;
    int                have_start;
    uint64_t           frame_start;
    unsigned           cycle;
    int                rhythm;
    int                fly;
    int                have_odd;
    uint64_t           odd_start;
    int                frame_sched;
    int                frame_syms;
    int                frame_bad;
    int                frame_noise;
    uint64_t           frames;
    uint64_t           dropped;
    uint64_t           held;
    double             evm_acc;

    sym_kinds_t        kinds;
    vtx_mode_t         vtx_mode;
    pic_start_t        picture;
    ofdm_datalink_t    dl;
    uint64_t           told_packets;
    const ofdm_mode_t *shown_mode;

    ofdm_row_cb_t      on_row;
    void              *row_ctx;
};

static void fe_mode_changed(ofdm_frontend_t *fe) {
    const ofdm_mode_t *m = vm_mode(&fe->vtx_mode);
    fe->cycle = (1u << m->long_every) - 1u;
    fe->shown_mode = m;
    ps_mode(&fe->picture, m);
}

static void fe_take_cells(ofdm_frontend_t *fe, int ph) {
    const uint16_t *at = g_lay.cell[ph];
    const uint8_t *gxc = g_lay.gx_cell[ph];
    const uint8_t *qc = fe->eq_qcode;
    const size_t max_stream = ofdm_mode_stream(vm_mode(&fe->vtx_mode));
    const size_t avail = max_stream > fe->n_cells ? max_stream - fe->n_cells : 0u;
    const size_t n = (size_t)g_lay.n_cell[ph] < avail ? (size_t)g_lay.n_cell[ph] : avail;
    uint8_t *restrict dst = fe->cells + fe->n_cells;
    size_t i = 0;
#if defined(__aarch64__)
    const int n_blks = g_lay.cell_blks[ph];
    for (int b = 0; (size_t)(b * 16 + 16) <= n && b < n_blks; b++, i += 16u) {
        const uint8_t w = g_lay.cell_wide[ph][b];
        const size_t base = g_lay.cell_base[ph][b];
        if (w == 0) {
            const uint8x16x2_t tbl2 = { { vld1q_u8(qc + base), vld1q_u8(qc + base + 16) } };
            const uint8x16_t v = vqtbl2q_u8(tbl2, vld1q_u8(g_lay.cell_idx[ph][b]));
            vst1q_u8(dst + i, veorq_u8(v, vld1q_u8(gxc + i)));
        } else if (w == 1) {
            const uint8x16x4_t tbl4 = { { vld1q_u8(qc + base), vld1q_u8(qc + base + 16),
                                          vld1q_u8(qc + base + 32), vld1q_u8(qc + base + 48) } };
            const uint8x16_t v = vqtbl4q_u8(tbl4, vld1q_u8(g_lay.cell_idx[ph][b]));
            vst1q_u8(dst + i, veorq_u8(v, vld1q_u8(gxc + i)));
        } else {
            for (size_t k = 0; k < 16u; k++) dst[i + k] = qc[at[i + k]] ^ gxc[i + k];
        }
    }
#endif
    for (; i + 4 <= n; i += 4) {
        dst[i]     = qc[at[i]]     ^ gxc[i];
        dst[i + 1] = qc[at[i + 1]] ^ gxc[i + 1];
        dst[i + 2] = qc[at[i + 2]] ^ gxc[i + 2];
        dst[i + 3] = qc[at[i + 3]] ^ gxc[i + 3];
    }
    for (; i < n; i++) dst[i] = qc[at[i]] ^ gxc[i];
    fe->n_cells += n;
}

static void fe_start_frame(ofdm_frontend_t *fe, uint64_t s, int picture) {
    fe->special_run = picture ? 0 : fe->special_run + 1;
    const ofdm_mode_t *m = vm_mode(&fe->vtx_mode);
    const int le = m->long_every, cyc = ofdm_mode_cycle(m);
    const uint64_t start = s >= 15 ? s - 15 : 0;
    const uint64_t gap = fe->have_start ? start - fe->frame_start : 0;
    int seen = (fe->special_run == 13 && s >= 15), sync_hdr = 0;
    if (fe->seq_left > 0) {
        sync_hdr = (s >= 15 && fe->sync_at == s - 11u);
        seen = sync_hdr;
    }
    const int long_hdr = (fe->vtx_mode.said == m && m->picture_from > MR_SHORT_TO);
    const uint64_t own_span = long_hdr ? (uint64_t)(m->frame - (m->picture_from - 16)) : (uint64_t)OFDM_HEADER_SPAN;
    if (seen && fe->have_start && gap < own_span) {
        if (gap == 1 && fe->in_frame && fe->frame_sched) { fe->frame_sched = 0; fe->fly = 0; }
        return;
    }
    const int fits = whole_frames_band(gap, fe->band);
    int moved = 0;
    if (seen && !sync_hdr && fe->rhythm && !fits && gap < 64ULL * (uint64_t)cyc) {
        if (late_header(m, gap)) {
            seen = 0;
        } else {
            seen = moved = (fe->have_odd && whole_frames_band(start - fe->odd_start, fe->band));
            fe->have_odd = 1; fe->odd_start = start;
        }
    }
    const int known = (fe->cycle & (fe->cycle - 1u)) == 0u;
    const int due = !seen && known && fe->vtx_mode.agreed && fe->fly < FLY_MAX
                    && s == fe->frame_start + (uint64_t)m->frame + (uint64_t)(fe->cycle == (1u << (le - 1))) + 15u;
    if (!seen && !due) return;

    if (vm_frame_begins(&fe->vtx_mode, seen, gap)) {
        fe_mode_changed(fe);
    } else {
        const frames_in_t fi = frames_in(m, gap);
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
    fe->rows_emitted = 0;
    if (fe->on_row) fe->on_row(fe->row_ctx, -1, NULL, 0, vm_mode(&fe->vtx_mode)); /* begins; the one before is over */
}

ofdm_frontend_t *ofdm_frontend_create(ofdm_band_t band) {
    layout_init();
    ofdm_frontend_t *fe = (ofdm_frontend_t *)calloc(1, sizeof *fe);
    if (!fe) return NULL;
    fe->band = band;
    fe->evm_acc = -1.0;
    {
        const char *env_seq = getenv("OFDM_SEQ");
        fe->seq_on = (!env_seq || atoi(env_seq) != 0) ? 1 : 0;
    }

    fe->cells = (uint8_t *)malloc(OFDM_MAX_STREAM);
    fe->kinds.came_n = 64u;
    fe->kinds.came = (came_t *)calloc(fe->kinds.came_n, sizeof(came_t));
    if (!fe->cells || !fe->kinds.came) {
        free(fe->cells);
        free(fe->kinds.came);
        free(fe);
        return NULL;
    }

    sk_reset(&fe->kinds);
    ofdm_datalink_init(&fe->dl);

    const ofdm_mode_t *def = (band == OFDM_BAND_NARROW) ? &OFDM_MODE_540P60 : &OFDM_MODE_720P60;
    fe->vtx_mode.vote.mode = def;
    fe->vtx_mode.told = (band == OFDM_BAND_NARROW) ? &OFDM_MODE_540P60 : NULL;
    fe_mode_changed(fe);
    return fe;
}

void ofdm_frontend_destroy(ofdm_frontend_t *fe) {
    if (!fe) return;
    free(fe->cells);
    free(fe->kinds.came);
    free(fe);
}

void ofdm_frontend_set_row_cb(ofdm_frontend_t *fe, ofdm_row_cb_t on_row, void *ctx) {
    if (!fe) return;
    fe->on_row = on_row;
    fe->row_ctx = ctx;
}

void ofdm_frontend_status(const ofdm_frontend_t *fe, ofdm_status_t *out) {
    memset(out, 0, sizeof *out);
    if (!fe) return;
    out->locked   = fe->locked;
    out->acq_cp   = fe->acq_cp;
    out->acq_hole = fe->acq_hole;
    out->acq_pil  = fe->acq_pil;
    out->frames   = __atomic_load_n(&fe->frames, __ATOMIC_RELAXED);
    out->dropped  = fe->dropped;
    out->held     = fe->held;
    out->mode     = fe->shown_mode;
    out->evm_db   = (fe->evm_acc > 0.0) ? (10.0 * log10(fe->evm_acc)) : 0.0;
}

const ofdm_osd_t *ofdm_frontend_osd(const ofdm_frontend_t *fe) {
    return &fe->dl.osd;
}

static float s2_own_const(const void *arg) {
    return *(const float *)arg;
}

void ofdm_frontend_push_s2_pkt(ofdm_frontend_t *fe, uint32_t sym_idx, uint8_t ph, uint8_t flags,
                               uint16_t inner_q15, uint16_t evm_q15, float band_pwr,
                               const int16_t dl_iq[6], const uint8_t nib[448],
                               ofdm_frame_cb_t on_frame, void *ctx) {
    if (!fe || !nib) return;

    if (flags & 4u) { /* S2_OFDM_SYM_FLAG_LOCK_RESET */
        fe->in_frame     = 0;
        fe->special_run  = 0;
        fe->seq_run      = 0;
        fe->seq_not      = 0;
        /* Preserve SEQ_SYNC/SEQ_FILL mode knowledge (capped at ~2 s grace) so post-relock
         * recovery locks on the very first SEQ_SYNC symbol instead of waiting for 12 SEQ_FILLs. */
        if (fe->seq_left > SEQ_KEEP / 2) fe->seq_left = SEQ_KEEP / 2;
        fe->sync_at      = 0;
        fe->have_start   = 0;
        fe->rhythm       = 0;
        fe->fly          = 0;
        fe->have_odd     = 0;
        fe->n_cells      = 0;
        fe->rows_emitted = 0;
        fe->frame_sched  = 0;
        fe->frame_syms   = fe->frame_bad = fe->frame_noise = 0;
        sk_reset(&fe->kinds);
        ofdm_datalink_reset(&fe->dl);
    } else if (fe->s2_have_idx && (sym_idx - fe->s2_idx - 1u) < S2_GAP_MOST) {
        /* Advance symbol counter across dropped USB chunks or catch-up/skip-ahead jumps */
        fe->eq_sym_in += (uint64_t)(sym_idx - fe->s2_idx - 1u);
    }
    fe->s2_idx      = sym_idx;
    fe->s2_have_idx = 1;

    const uint64_t s = fe->eq_sym_in++;
    const int good = (flags & 1u) != 0u; /* S2_OFDM_SYM_FLAG_GOOD */
    fe->bad = good ? 0 : (fe->bad + 1);
    /* Lock hysteresis over last 256 packets: lock >= 50%, unlock < 25% (rejects ~4% noise GOOD spikes) */
    const unsigned at = fe->s2_good_at++ % S2_LOCK_WINDOW;
    fe->s2_good_n += (unsigned)good - fe->s2_good[at];
    fe->s2_good[at] = (uint8_t)good;
    if (!fe->locked && fe->s2_good_n >= S2_LOCK_WINDOW / 2u) fe->locked = 1;
    else if (fe->locked && fe->s2_good_n < S2_LOCK_WINDOW / 4u) fe->locked = 0;
    fe->acq_cp   = fe->locked ? 0.95f : 0.0f;
    fe->acq_pil  = fe->locked ? 0.95f : 0.0f;
    fe->acq_hole = fe->locked ? 0.02f : 0.0f;

    /* Unpack 889 4-bit 16-QAM nibbles into fe->eq_qcode[B0..END_BIN-1], compute exact full-carrier
     * inner-ring share, and correlate I-axis hard signs against SEQ_FILL / SEQ_SYNC (~744 carriers). */
    uint32_t in_cnt = 0u;
    int32_t  seq0_acc = 0, seq1_acc = 0;
    for (int j = 0; j < OFDM_EQ_NB; j++) {
        const uint8_t b = (j & 1) ? (uint8_t)(nib[j >> 1] >> 4) : (uint8_t)(nib[j >> 1] & 0x0fu);
        const int idx = B0 + j;
        fe->eq_qcode[idx] = b;
        if (g_lay.all_data[idx]) {
            if ((b & 0x0cu) == 0u) in_cnt++;
            const uint32_t pos  = (uint32_t)(b & 1u);
            const uint32_t neg0 = (SEQ_NEG[0][j >> 5] >> (j & 31)) & 1u;
            const uint32_t neg1 = (SEQ_NEG[1][j >> 5] >> (j & 31)) & 1u;
            seq0_acc += ((pos ^ neg0) != 0u) ? 1 : -1;
            seq1_acc += ((pos ^ neg1) != 0u) ? 1 : -1;
        }
    }
    const float inner = (g_lay.n_all_data > 0)
                      ? ((float)in_cnt / (float)g_lay.n_all_data)
                      : ((flags & 32u) ? 0.25f : ((float)inner_q15 / 32768.0f));
    const float axes  = (flags & 32u) ? ((float)(int16_t)inner_q15 / 32767.0f) : 0.0f;

    if (dl_iq) {
        /* Soft-erasure weighting: attenuate OSD branch metrics on low-coherence (!good) symbols
         * so uncertain pilot phase doesn't poison the convolutional Viterbi path across fades. */
        const float dl_w = good ? (1.0f / 4096.0f) : (0.25f / 4096.0f);
        ofdm_cf_t dlc[3];
        for (int i = 0; i < 3; i++) {
            dlc[i].re = (float)dl_iq[2 * i]     * dl_w;
            dlc[i].im = (float)dl_iq[2 * i + 1] * dl_w;
        }
        ofdm_datalink_push(&fe->dl, dlc);
    }

    sk_came(&fe->kinds, s, band_pwr);
    const shares_t sh = { inner, axes };
    int picture = sk_picture(&fe->kinds, s, sh);
    const int seq_thr = g_lay.n_all_data / 4; /* |r| >= 0.25 over ~744 carriers (~6.8 sigma, <1e-11 FAR) */
    const int is_fill = (fe->seq_on && seq_thr > 0 && abs(seq0_acc) >= seq_thr) ? 1 : 0;
    const int is_sync = (fe->seq_on && seq_thr > 0 && abs(seq1_acc) >= seq_thr) ? 1 : 0;
    if (fe->seq_on) {
        fe->seq_run = is_fill ? (fe->seq_run + 1) : 0;
        if (is_sync) fe->sync_at = s + 1u;
        if (fe->seq_run == 12 && fe->sync_at == s - 11u) fe->seq_left = SEQ_KEEP;
        else if (fe->seq_left > 0) fe->seq_left--;
        fe->seq_not = (axes > 0.7f && !is_fill && !is_sync) ? (fe->seq_not + 1) : 0;
        if (fe->seq_not >= 4) fe->seq_left = 0;
        if (fe->seq_left > 0) picture = !(is_fill || is_sync);
    }
    const int weightless = (!good && !(flags & 32u) && evm_q15 == 0u);
    const double err = weightless ? 2.0 : ((double)evm_q15 / 32768.0);
    if (picture && good) {
        const double div = fe->frame_sched ? 256.0 : 64.0;
        fe->evm_acc = fe->evm_acc >= 0.0 ? fe->evm_acc + (err - fe->evm_acc) / div : err;
    }

    fe_start_frame(fe, s, picture);
    if (fe->in_frame && !fe->frame_sched && !vm_symbol(&fe->vtx_mode, (int)(s - fe->frame_start), picture)) {
        if (!fe->vtx_mode.told && !fe->vtx_mode.vote.settled) {
            fe->in_frame = 0;
            fe->dropped++;
        } else {
            /* Once mode is confirmed/settled, don't abort a snowy frame on noisy header symbols. */
            fe->vtx_mode.agreed = 1;
        }
    }

    const ofdm_mode_t *m = vm_mode(&fe->vtx_mode);
    int deliver = 0;
    if (fe->in_frame && s >= fe->frame_start + (uint64_t)m->picture_from) {
        const int have_video = (fe->frames > 0u) ? 1 : 0;
        const float noise_thr = have_video ? SK_NOISE_SNOW : SK_NOISE;
        const int noise = inner > noise_thr;
        fe->frame_syms++;
        const double bad_thr = (fe->seq_left > 0)
                             ? (have_video ? (double)BAD_SEQ : (double)BAD_SYM)
                             : (have_video ? (double)BAD_SYM : (double)BAD_SYM_INIT);
        if (fe->frame_sched && err > bad_thr) fe->frame_bad++;
        if (noise) fe->frame_noise++;
        ps_symbol(&fe->picture, (int)(s - fe->frame_start), picture, sk_quiet(&fe->kinds));
        const place_t at_p = (fe->picture.run < 3) ? PLACE_BEFORE
                           : (s + 2 < fe->frame_start + (uint64_t)m->frame) ? PLACE_INSIDE : PLACE_END;
        int take_cells;
        if (fe->seq_left > 0) {
            if (is_fill || is_sync || axes > 0.7f) take_cells = 0;
            else if (at_p != PLACE_BEFORE || fe->picture.run > 1 || m->picture_from <= MR_SHORT_TO) take_cells = 1;
            else take_cells = sk_picture_cells(&fe->kinds, s, sh, at_p, s2_own_const, &inner);
        } else if (have_video && fe->frame_sched && at_p == PLACE_INSIDE && axes <= SK_AXES_ON) {
            /* Keep macroblock cell alignment intact during flywheeled snowy frames */
            take_cells = 1;
        } else {
            take_cells = sk_picture_cells(&fe->kinds, s, sh, at_p, s2_own_const, &inner);
        }
        if (s >= fe->frame_start + (uint64_t)fe->picture.from && take_cells) {
            fe_take_cells(fe, (int)(ph & 3u));
        }

        if (fe->on_row && !is_undecoded_mode(&fe->dl.osd)) {
            const size_t rc = ofdm_mode_row_cells(m);
            while (fe->rows_emitted < m->rows && fe->n_cells >= (size_t)(fe->rows_emitted + 1) * rc) {
                fe->on_row(fe->row_ctx, fe->rows_emitted, fe->cells + (size_t)fe->rows_emitted * rc, rc, m);
                fe->rows_emitted++;
            }
        }

        if (fe->n_cells >= ofdm_mode_stream(m) || s == fe->frame_start + (uint64_t)m->frame + OFDM_TAIL_END + 1u) {
            fe->in_frame = 0;
            const int drop_bad   = (fe->frame_sched && 2 * fe->frame_bad > fe->frame_syms);
            const int drop_noise = ((fe->seq_left == 0 || !have_video) && (2 * fe->frame_noise > fe->frame_syms));
            if (drop_bad || drop_noise) {
                fe->dropped++;
            } else {
                __atomic_store_n(&fe->frames, fe->frames + 1u, __ATOMIC_RELAXED);
                deliver = 1;
            }
        }
    }

    if (fe->dl.osd.packets != fe->told_packets) {
        fe->told_packets = fe->dl.osd.packets;
        const ofdm_mode_t *tm = told_mode_from_osd(&fe->dl.osd, fe->band);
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
