// SPDX-License-Identifier: AGPL-3.0-or-later
#include "radio.h"
#include "tg_contract.h"
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/usbdevice_fs.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#define IFACE   10
#define MAGIC   0x494a444fu             /* every request and response of the hook */
enum { CMD_PING = 1, CMD_READ = 4, CMD_WRITE = 8, CMD_TUNE = 9 };

typedef struct { uint32_t magic, cmd, a[4]; } req_t;
typedef struct { uint32_t magic, cmd, status, len; } rsp_t;

/* The kernel keeps receiving into these while the thread is not scheduled (70 ms) */
#define PARK (2284u + 5633u - 5470u)    /* no analog channel, and away from O4's (5746 and 5200 MHz) */
#define URBS 128
#define CHUNK 64u                       /* frames per request, 34 ms; the next one is sent ahead */
#define APPLIED 8u                      /* frames after a gapless change's write by which its gain is in the samples (2 to 7 measured) */
#define RING 128u                       /* frames the decoder may lag behind */

static struct usbdevfs_urb g_out;
static struct {
    int fd, ep_in, ep_out;
    struct usbdevfs_urb in[URBS];
    req_t out_req;
    int queued, out_busy;
    unsigned head;                      /* next URB to complete */
    unsigned pos, len; int have;        /* the one being read is head - 1 */
    uint8_t *buf;

    pthread_t th; int running;
    int stop;                           /* atomic */
    req_t first;
    pthread_mutex_t mu; pthread_cond_t cv;
    radio_frame_t *ring; unsigned wr, rd;
    int gain_want, gain_now, gain_ok;
    uint32_t epoch, epoch_wait;         /* radio_frame_t.gain_epoch; frames until it counts the last change */
    int hasty;                          /* only looking: the stock firmware never answers */
    unsigned urb;                       /* bytes an IN transfer: the stream's frame size */
    uint32_t carry;                     /* samples dropped here, owed to the next frame's `lost` */
    uint64_t good_us;                   /* when the radio's last report came */
    radio_stats_t st;
} R = { .fd = -1, .mu = PTHREAD_MUTEX_INITIALIZER, .gain_want = RADIO_GAIN_NONE, .gain_now = RADIO_GAIN_NONE };

uint64_t now_us(void) {
    struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

/* ---- the device ---- */
static long sysfs_num(const char *dev, const char *file, int base) {
    char p[300], b[32];
    snprintf(p, sizeof p, TG_PATH_USB_SYSFS "/%s/%s", dev, file);
    int fd = open(p, O_RDONLY | O_CLOEXEC);
    ssize_t n = fd >= 0 ? read(fd, b, sizeof b - 1) : -1;
    if (fd >= 0) close(fd);
    if (n <= 0) return -1;
    b[n] = 0;
    return strtol(b, NULL, base);
}

static int bulk(int ep, void *data, unsigned len, unsigned ms) {
    struct usbdevfs_bulktransfer b = { .ep = (unsigned)ep, .len = len, .timeout = ms, .data = data };
    return ioctl(R.fd, USBDEVFS_BULK, &b);
}

static int command(uint32_t cmd, uint32_t a0, uint32_t *status) {
    req_t q = { MAGIC, cmd, { a0, 0, 0, 0 } };
    rsp_t r;
    uint8_t body[1024];
    if (bulk(R.ep_out, &q, sizeof q, R.hasty ? 150 : 1000) != (int)sizeof q) return -1;
    if (bulk(R.ep_in, body, sizeof body, R.hasty ? 150 : 3000) != (int)sizeof r) return -1;
    memcpy(&r, body, sizeof r);
    if (r.magic != MAGIC || r.cmd != cmd || r.len > sizeof body) return -1;
    for (uint32_t got = 0; got < r.len;) {
        int n = bulk(R.ep_in, body, sizeof body, 3000);
        if (n <= 0) return -1;
        got += (uint32_t)n;
    }
    if (status) *status = r.status;
    return 0;
}

static int read_word(uint32_t addr, uint32_t *v) {
    const req_t q = { MAGIC, CMD_READ, { addr, 4, 0, 0 } };
    uint8_t b[1024];
    if (bulk(R.ep_out, (void *)&q, sizeof q, 1000) != (int)sizeof q) return -1;
    if (bulk(R.ep_in, b, sizeof b, 3000) != (int)sizeof(rsp_t)) return -1;
    if (bulk(R.ep_in, b, sizeof b, 3000) != 4) return -1;
    memcpy(v, b, 4);
    return 0;
}

/* The bulk endpoints of interface 10, from the descriptors usbfs returns */
static int endpoints(void) {
    uint8_t d[4096];
    ssize_t n = pread(R.fd, d, sizeof d, 0);
    int ours = 0;
    R.ep_in = R.ep_out = 0;
    for (ssize_t i = 0; i + 2 <= n && d[i] >= 2 && i + d[i] <= n; i += d[i]) {
        if (d[i + 1] == 4 && d[i] >= 9) ours = d[i + 2] == IFACE && d[i + 3] == 0;
        if (d[i + 1] == 5 && d[i] >= 7 && ours && (d[i + 3] & 3) == 2) {
            if (d[i + 2] & 0x80) R.ep_in = d[i + 2]; else R.ep_out = d[i + 2];
        }
    }
    return R.ep_in && R.ep_out ? 0 : -1;
}

static int gain_known(void);
static int gain_set_idle(int db);

static int attach(int quiet) {
    DIR *dir = opendir(TG_PATH_USB_SYSFS);
    if (!dir) return -1;
    char path[64] = "";
    for (struct dirent *e; !path[0] && (e = readdir(dir));) {
        if (e->d_name[0] == '.' || strchr(e->d_name, ':')) continue;
        if (sysfs_num(e->d_name, "idVendor", 16) != 0x2ca3 || sysfs_num(e->d_name, "idProduct", 16) != 0x1020) continue;
        snprintf(path, sizeof path, TG_PATH_USB_NODES "/%03ld/%03ld", sysfs_num(e->d_name, "busnum", 10),
                 sysfs_num(e->d_name, "devnum", 10));
    }
    closedir(dir);
    const char *why = "not on USB";
    if (path[0] && (R.fd = open(path, O_RDWR | O_CLOEXEC)) < 0) why = strerror(errno);
    if (R.fd >= 0) {
        unsigned iface = IFACE;
        if (endpoints() < 0 || ioctl(R.fd, USBDEVFS_CLAIMINTERFACE, &iface) < 0) why = "its interface is taken";
        else if (command(CMD_PING, 0, NULL) < 0) why = "the receive hook does not answer";
        else return 0;
        close(R.fd);
        R.fd = -1;
    }
    if (!quiet) fprintf(stderr, "radio: %s\n", why);
    return -1;
}

int radio_hooked(void) {
    R.hasty = 1;
    const int ok = attach(1) == 0;
    R.hasty = 0;
    if (ok) close(R.fd);
    R.fd = -1;
    return ok;
}

/* The firmware fills in its search's channels about 0.3 s after the hook answers, passing through other values, and
 * starts to listen within 20 ms. An aircraft that is switched on is found in the first second; once linked, the
 * radio no longer follows these words. So they are changed the moment they are there. */
#define SCAN_CH    0x71286ab0u
#define SCAN_STOCK 0x00040a00u
#define TUNED      0x71248f7cu
int radio_park(int wait_ms, const volatile int *stop) {
    static const struct { req_t q; uint32_t w[4][2]; } m = { { MAGIC, CMD_WRITE, { 4, 0, 0, 0 } }, {
        { SCAN_CH, 0x00040000u | PARK }, { 0x71286ab8u, PARK << 16 | 1u }, { 0x71286ac4u, 0x00040000u | PARK }, { 0x71286ac8u, 0x00050000u | PARK } } };
    const uint64_t end = now_us() + (uint64_t)wait_ms * 1000u;
    int there = 0;
    while (!there && !(stop && *stop) && now_us() < end) {
        R.hasty = 1;
        const int ok = attach(1) == 0;
        R.hasty = 0;
        if (!ok) { usleep(5000); continue; }
        uint32_t v;
        while (!there && !(stop && *stop) && now_us() < end && read_word(SCAN_CH, &v) == 0) {
            rsp_t r;
            if (v == SCAN_STOCK && (bulk(R.ep_out, (void *)&m, sizeof m, 1000) != (int)sizeof m || bulk(R.ep_in, &r, sizeof r, 3000) != (int)sizeof r)) break;
            if (v == m.w[0][1] && read_word(TUNED, &v) == 0) there = (v & 0xffffu) == PARK;
            usleep(200);
        }
        close(R.fd);
        R.fd = -1;
    }
    return there ? 0 : -1;
}

int radio_ready(void) {
    R.hasty = 1;
    const int ok = attach(1) == 0;
    R.hasty = 0;
    const int ready = ok && gain_known();
    if (ok) close(R.fd);
    R.fd = -1;
    return ready;
}

static void release(void) {
    close(R.fd); R.fd = -1;             /* first: the kernel may still receive into buf */
    free(R.buf); free(R.ring);
    R.buf = NULL; R.ring = NULL;
}

static void cond_init(void) {
    pthread_condattr_t a;
    pthread_condattr_init(&a);
    pthread_condattr_setclock(&a, CLOCK_MONOTONIC);
    pthread_cond_init(&R.cv, &a);
    pthread_condattr_destroy(&a);
}

int radio_open(void) {
    static pthread_once_t once = PTHREAD_ONCE_INIT;         /* for all streams of the program */
    if (pthread_once(&once, cond_init) != 0 || attach(0) < 0) return -1;
    R.buf = malloc((size_t)URBS * RADIO_FRAME_MAX);
    R.urb = RADIO_FRAME;
    R.ring = malloc(RING * sizeof *R.ring);
    R.gain_ok = gain_known();
    if (!R.gain_ok) fprintf(stderr, "radio: unknown firmware, the gain stays automatic\n");
    else R.gain_want = 0;
    if (R.buf && R.ring) return 0;
    release();
    return -1;
}

int radio_tune(int mhz) {
    uint32_t st = 1;
    if (mhz < 5470 || mhz > 5969) return -1;
    if (R.gain_ok && gain_set_idle(R.gain_want) < 0) return -1;     /* tuning opens a window with it */
    R.gain_now = R.gain_want;
    /* just after the radio's start its search takes a second or two to begin */
    for (int i = 0; i < 5; i++) {
        if (command(CMD_TUNE, 2284u + (uint32_t)(mhz - 5470), &st) < 0) return -1;
        if (st == 0) return 0;
    }
    return -1;
}

/* ---- the stream ---- */
static int submit(struct usbdevfs_urb *u, int ep, void *data, int len) {
    memset(u, 0, sizeof *u);
    u->type = USBDEVFS_URB_TYPE_BULK;
    u->endpoint = (unsigned char)ep;
    u->buffer = data;
    u->buffer_length = len;
    return ioctl(R.fd, USBDEVFS_SUBMITURB, u);
}

static int submit_in(unsigned i) {
    if (submit(&R.in[i], R.ep_in, R.buf + (size_t)i * RADIO_FRAME_MAX, (int)R.urb) < 0) return -1;
    R.queued++;
    return 0;
}

static struct usbdevfs_urb *reap(int ms) {
    for (;;) {
        struct usbdevfs_urb *u = NULL;
        if (ioctl(R.fd, USBDEVFS_REAPURBNDELAY, &u) == 0) {
            if (u == &g_out) R.out_busy = 0; else R.queued--;
            return u;
        }
        if (errno != EAGAIN) return NULL;
        struct pollfd p = { .fd = R.fd, .events = POLLOUT };
        if (poll(&p, 1, ms) <= 0 || (p.revents & ~POLLOUT)) return NULL;
    }
}

static void queue_stop(void) {
    for (int i = 0; i < URBS; i++) ioctl(R.fd, USBDEVFS_DISCARDURB, &R.in[i]);
    if (R.out_busy) ioctl(R.fd, USBDEVFS_DISCARDURB, &g_out);
    while ((R.queued > 0 || R.out_busy) && reap(500)) { }
}

static int ask(const req_t *q) {
    if (R.out_busy) return -1;
    R.out_req = *q;
    if (submit(&g_out, R.ep_out, &R.out_req, sizeof R.out_req) < 0) return -1;
    R.out_busy = 1;
    return 0;
}

static int read_exact(void *dst, unsigned n) {
    uint8_t *o = dst;
    while (n) {
        if (R.have && R.pos < R.len) {
            unsigned c = R.len - R.pos < n ? R.len - R.pos : n;
            memcpy(o, R.buf + (size_t)((R.head + URBS - 1) % URBS) * RADIO_FRAME_MAX + R.pos, c);
            o += c; n -= c; R.pos += c;
            continue;
        }
        if (R.have) { R.have = 0; if (submit_in((R.head + URBS - 1) % URBS) < 0) return -1; }
        struct usbdevfs_urb *u = reap(1000);
        if (!u || u->status != 0) return -1;
        if (u == &g_out) continue;
        if (u != &R.in[R.head]) return -1;
        R.len = (unsigned)u->actual_length; R.pos = 0; R.have = 1;
        R.head = (R.head + 1) % URBS;
    }
    return 0;
}

static int take_frame(unsigned bytes) {
    static radio_frame_t spare;
    pthread_mutex_lock(&R.mu);
    const int full = R.wr - R.rd >= RING;
    pthread_mutex_unlock(&R.mu);
    radio_frame_t *f = full ? &spare : &R.ring[R.wr % RING];
    if (read_exact(f->u.bytes, bytes) < 0) return -1;
    if (f->u.h.magic != IQP_MAGIC || f->u.h.n + sizeof f->u.h > bytes) return -1;
    if (R.epoch_wait && --R.epoch_wait == 0) R.epoch++;
    f->gain_epoch = R.epoch;
    if (full) R.carry += f->u.h.n + f->u.h.lost;
    else { f->u.h.lost += R.carry; R.carry = 0; f->t_us = now_us(); }
    pthread_mutex_lock(&R.mu);
    R.st.frames++;
    if (full) R.st.overruns++;
    else { R.wr++; pthread_cond_signal(&R.cv); }
    pthread_mutex_unlock(&R.mu);
    return 0;
}

/* One request's answer: a header, its frames, the hook's statistics. With `next`, that request
 * goes out right away, so that the hook finds it waiting and leaves no gap between the two. */
static int chunk(const req_t *q, const req_t *next) {
    rsp_t r;
    struct iqp_stats st;
    if (read_exact(&r, sizeof r) < 0 || r.magic != MAGIC || r.cmd != CMD_IQ_STREAM_PACKED) return -1;
    const unsigned f = IQP_STATUS_FMT(r.status), n = IQP_STATUS_N(r.status), hw27 = IQP_STATUS_HW27(r.status);
    const unsigned bytes = (f == IQP_FMT_IQ8X4 ? n * 8u : f == IQP_FMT_PH8X2 ? n * 2u + IQP_PH8X2_PRELUDE : n) + (unsigned)sizeof(struct iqp_frame_hdr);
    if (bytes > RADIO_FRAME_MAX || (next && ask(next) < 0)) return -1;
    pthread_mutex_lock(&R.mu);
    R.st.hw27 = hw27;
    pthread_mutex_unlock(&R.mu);
    for (uint32_t i = 0; i < q->a[0]; i++) if (take_frame(bytes) < 0) return -1;
    if (read_exact(&st, sizeof st) < 0 || st.magic != IQP_STATS_MAGIC) return -1;
    pthread_mutex_lock(&R.mu);
    R.st.ring_lost += st.lost; R.st.paused += st.paused; R.st.pauses += st.pauses;
    R.st.pack_cycles += (uint64_t)st.pack_cycles_hi << 32 | st.pack_cycles_lo; R.st.packed += st.samples; R.st.usb_cycles += (uint64_t)st.usb_cycles_hi << 32 | st.usb_cycles_lo;
    pthread_mutex_unlock(&R.mu);
    R.good_us = now_us();
    return 0;
}

/* ---- gain ----
 * The O4 search listens with three gains in turn, taken from its gain-control tables when it opens
 * a receive window; holding the search keeps the window and with it the gain. So all three become
 * the gain we want, and a change needs a new window: the search runs for one request, then it is
 * held again. All of it is the radio's RAM; radio_close() puts the stock values back. */
#define SEARCH_WORD  0x7302a690u
#define SEARCH_STOCK 0xe027e146u
#define GAIN_TABLES  5u
static const struct { uint32_t addr, a, b; } GAIN[GAIN_TABLES] = {      /* a: .. .. g0 g1, b: g2 .. .. .. */
    { 0x71277468u, 0x0aec1900u, 0x06121e2du }, { 0x712775a4u, 0x0aec1900u, 0x06121e2du },
    { 0x712776e0u, 0x0aec1900u, 0x06121e2du }, { 0x7127781cu, 0x0aec1900u, 0x06121e28u },
    { 0x71277958u, 0x0aec1900u, 0x06121e2du },
};
/* Next to them, the receiver's calibration for our band, by antenna and for both bandwidths. Two of its bytes
 * switch the DC correction, which takes a signal's mean for an offset, and FM's mean over a short time is anything:
 *   0x01000000  a quick estimate when a window opens; with the other one too, every millisecond. Measured after it:
 *               14 % of the signal on average, up to 55 %, different for every antenna and window.
 *   0x00000100  slow tracking: 1-5 % (measured at 20 MHz).
 * Until the search has been on its second channel, the lowest bit is set too.
 * So only the slow one. What stays of that is taken out of the phases (offset.c). */
#define DC_WORDS 8u
#define DC_STOCK 0x01000100u
#define DC_TRACK 0x00000100u
static const uint32_t DC[DC_WORDS] = { 0x7120ebd4u, 0x7120ebf0u, 0x7120ec0cu, 0x7120ec28u,
                                       0x7120ec44u, 0x7120ec60u, 0x7120ec7cu, 0x7120ec98u };
typedef struct { req_t q; uint32_t w[2 * GAIN_TABLES + DC_WORDS + 1][2]; } gain_msg_t;

/* The message that sets a gain (RADIO_GAIN_NONE: the stock three) and lets the search run */
static void gain_msg(gain_msg_t *m, int db) {
    const uint32_t g = (uint8_t)(int8_t)db;
    unsigned n = 0;
    for (unsigned i = 0; i < GAIN_TABLES; i++) {
        const int stock = db == RADIO_GAIN_NONE;
        m->w[n][0] = GAIN[i].addr;     m->w[n++][1] = stock ? GAIN[i].a : (GAIN[i].a & 0xffffu) | g << 16 | g << 24;
        m->w[n][0] = GAIN[i].addr + 4; m->w[n++][1] = stock ? GAIN[i].b : (GAIN[i].b & ~0xffu) | g;
    }
    for (unsigned i = 0; i < DC_WORDS; i++) {
        const int stock = db == RADIO_GAIN_NONE;
        m->w[n][0] = DC[i]; m->w[n++][1] = stock ? DC_STOCK : DC_TRACK;
    }
    m->w[n][0] = SEARCH_WORD; m->w[n++][1] = SEARCH_STOCK;
    m->q = (req_t){ MAGIC, CMD_WRITE, { n, 0, 0, 0 } };
}

/* Is this the firmware the addresses are for? The gains themselves may be ours, from a run that
 * was killed. */
static int gain_known(void) {
    uint32_t v;
    for (unsigned i = 0; i < GAIN_TABLES; i++) {
        if (read_word(GAIN[i].addr, &v) < 0 || (v & 0xffffu) != (GAIN[i].a & 0xffffu)) return 0;
        if (read_word(GAIN[i].addr + 4, &v) < 0 || (v & ~0xffu) != (GAIN[i].b & ~0xffu)) return 0;
    }
    for (unsigned i = 0; i < DC_WORDS; i++)
        if (read_word(DC[i], &v) < 0 || (v & ~(DC_STOCK | 1u))) return 0;
    return 1;
}

static int gain_set_idle(int db) {
    gain_msg_t m;
    rsp_t r;
    gain_msg(&m, db);
    if (bulk(R.ep_out, &m, sizeof m, 1000) != (int)sizeof m || bulk(R.ep_in, &r, sizeof r, 3000) != (int)sizeof r) return -1;
    return r.magic == MAGIC && r.cmd == CMD_WRITE && r.status == m.q.a[0] ? 0 : -1;
}

static int write_streaming(gain_msg_t *pm) {
    static gain_msg_t m;
    rsp_t r;
    if (R.out_busy) return -1;
    m = *pm;
    if (submit(&g_out, R.ep_out, &m, (int)(sizeof m.q + m.q.a[0] * sizeof m.w[0])) < 0) return -1;
    R.out_busy = 1;
    return read_exact(&r, sizeof r) < 0 || r.magic != MAGIC || r.cmd != CMD_WRITE || r.status != m.q.a[0] || r.len ? -1 : 0;
}


/* Without a gap: the held search sent to its state 1, which opens a new window with the new gain (the AGC init copies
 * the presets) on the same channel, and is held again. 0 samples lost, a few lines. At 20 MHz with four receivers
 * (beyond the search's own limit of two) about one in 500-1000 of these stalls L1C into an assert and the radio
 * restarts (stress, 2026-12-09); flights change gain about once a minute, so that is one restart in 8-16 hours. */
#define SEARCH_STATE 0x71248f40u        /* the held search's state: 2 */
static int gain_set_gapless(int db) {
    gain_msg_t m;
    gain_msg(&m, db);
    m.w[m.q.a[0] - 1][0] = SEARCH_STATE;           /* instead of releasing the search */
    m.w[m.q.a[0] - 1][1] = 1u;
    return write_streaming(&m);
}

void radio_gain(int db) {
    db = db < RADIO_GAIN_MIN ? RADIO_GAIN_MIN : db > RADIO_GAIN_MAX ? RADIO_GAIN_MAX : db;
    if (R.gain_ok) __atomic_store_n(&R.gain_want, db, __ATOMIC_RELAXED);
}

static int stream(void) {
    R.head = R.pos = R.len = 0; R.have = R.queued = R.out_busy = 0;
    for (unsigned i = 0; i < URBS; i++) if (submit_in(i) < 0) return -1;
    req_t q = R.first, more = R.first, last = R.first;
    more.a[3] |= IQP_F_CONTINUE;
    last.a[0] = 1; last.a[3] = (last.a[3] | IQP_F_CONTINUE) & ~IQP_F_KEEP;
    if (ask(&q) < 0) return -1;
    while (!__atomic_load_n(&R.stop, __ATOMIC_ACQUIRE)) {
        const int want = __atomic_load_n(&R.gain_want, __ATOMIC_RELAXED);
        if (want == R.gain_now) {
            if (chunk(&q, &more) < 0) return -1;
            q = more;
            continue;
        }
        if (chunk(&q, NULL) < 0 || gain_set_gapless(want) < 0 || ask(&more) < 0) return -1;
        R.epoch_wait = APPLIED;
        R.gain_now = want;
        pthread_mutex_lock(&R.mu);
        R.st.gains++;
        pthread_mutex_unlock(&R.mu);
        q = more;
    }
    /* one request is still out; after it a last frame that stops the radio's buffer */
    return chunk(&q, &last) < 0 || chunk(&last, NULL) < 0 ? -1 : 0;
}

static void *reader(void *arg) {
    (void)arg;
    struct sched_param sp = { .sched_priority = 10 };
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    for (int tries = 0;; tries++) {
        const uint32_t before = R.st.frames;        /* only this thread writes it */
        const int r = stream();
        queue_stop();
        if (r == 0) break;
        if (R.st.frames - before > 500) tries = 0;
        const int over = __atomic_load_n(&R.stop, __ATOMIC_ACQUIRE) || tries >= 3;
        pthread_mutex_lock(&R.mu);
        if (over) R.st.failed = 1;
        else R.st.restarts++;
        R.st.silent_ms = (uint32_t)((now_us() - R.good_us) / 1000u);
        pthread_mutex_unlock(&R.mu);
        if (over) break;
        usleep(300000);                 /* the hook gives up on the broken transfer */
        uint8_t junk[16384];
        while (bulk(R.ep_in, junk, sizeof junk, 50) > 0) { }
    }
    pthread_mutex_lock(&R.mu);
    pthread_cond_signal(&R.cv);
    pthread_mutex_unlock(&R.mu);
    return NULL;
}

int radio_start(int antennas, uint32_t flags) {
    /* IQP_FMT_PH8X2: 2 bytes a sample in frames (and transfers) twice as long: as many samples a frame, so the hook's cost
     * per frame stays spread as thin (raw frames of a quarter of the samples took it to 50 core cycles a sample) */
    const int four = (flags & IQP_F_FOUR) && antennas == RADIO_ALL, raw = four || ((flags & IQP_F_COMBINE) && antennas == RADIO_ALL);
    const int hdz20 = (flags & IQP_F_HDZ20) != 0, hdz27 = (flags & (IQP_F_HDZ27_HW | IQP_F_HDZ27_CP)) != 0, hdz30 = (flags & IQP_F_HDZ30) != 0 && !hdz27;
    const unsigned hdr = (unsigned)sizeof(struct iqp_frame_hdr);
    R.urb = (four || hdz30) ? RADIO_FRAME_MAX : (raw || hdz20 || hdz27) ? RADIO_FRAME_2 : RADIO_FRAME;
    R.first = (req_t){ MAGIC, CMD_IQ_STREAM_PACKED, { CHUNK, (uint32_t)antennas,
        four ? (RADIO_FRAME_MAX - 1024u - hdr) / 8u : raw ? (RADIO_FRAME_2 - hdr - IQP_PH8X2_PRELUDE) / 2u :
        hdz30 ? (RADIO_FRAME_MAX - hdr) : (hdz20 || hdz27 ? RADIO_FRAME_2 : RADIO_FRAME) - hdr, flags | IQP_F_KEEP } };
    __atomic_store_n(&R.stop, 0, __ATOMIC_RELEASE); R.wr = R.rd = 0; R.carry = 0;
    memset(&R.st, 0, sizeof R.st);
    R.good_us = now_us();
    if (pthread_create(&R.th, NULL, reader, NULL) != 0) return -1;
    R.running = 1;
    return 0;
}

radio_frame_t *radio_next(int ms) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    t.tv_nsec += (long)(ms % 1000) * 1000000L; t.tv_sec += ms / 1000;
    if (t.tv_nsec >= 1000000000L) { t.tv_nsec -= 1000000000L; t.tv_sec++; }
    pthread_mutex_lock(&R.mu);
    while (R.wr == R.rd && !R.st.failed)
        if (pthread_cond_timedwait(&R.cv, &R.mu, &t) != 0) break;
    radio_frame_t *f = R.wr == R.rd ? NULL : &R.ring[R.rd % RING];
    pthread_mutex_unlock(&R.mu);
    return f;
}

void radio_done(void) {
    pthread_mutex_lock(&R.mu);
    R.rd++;
    pthread_mutex_unlock(&R.mu);
}

void radio_stats(radio_stats_t *s) { pthread_mutex_lock(&R.mu); *s = R.st; pthread_mutex_unlock(&R.mu); }

void radio_stop(void) {
    if (!R.running) return;
    __atomic_store_n(&R.stop, 1, __ATOMIC_RELEASE);
    pthread_join(R.th, NULL);
    R.running = 0;
}

void radio_close(void) {
    if (R.fd < 0) return;
    radio_stop();
    if (R.gain_ok && gain_set_idle(RADIO_GAIN_NONE) < 0) fprintf(stderr, "radio: the stock gains were not restored\n");
    /* not back to O4's channels: it would link with an aircraft. Leaving analog restarts the radio anyway. */
    if (command(CMD_TUNE, PARK, NULL) < 0) fprintf(stderr, "radio: its search did not leave the channel\n");
    release();
}
