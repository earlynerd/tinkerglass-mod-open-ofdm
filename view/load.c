// SPDX-License-Identifier: AGPL-3.0-or-later
// The way in is from OpenDJI's sdr/s2_ap_bringup.py, Copyright (c) 2026 LAP87, MIT (LICENSE.OpenDJI).
#include "load.h"
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/usbdevice_fs.h>
#include <poll.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/system_properties.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#include "tg_contract.h"

uint64_t now_us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

#define AGENT     "dji.sdrs_agent_service"      /* 1 / 0: init starts / stops the radio's stock service */
#define AGENT_SVC "init.svc.dji_sdrs_agent"
/* The stock service cuts the radio's power when the goggles save some (a video from the Album, for one), and a
 * new one does not know that it is off. Exported only once that has happened. In its order. */
#define POWER_1   TG_PATH_RADIO_POWER_1
#define POWER_2   TG_PATH_RADIO_POWER_2
#define RESET     TG_PATH_RADIO_RESET
#define CONSOLE   TG_PATH_RADIO_CONSOLE         /* the boot loader's */
#define FW        TG_PATH_RADIO_FIRMWARE "/"
#define CALI      TG_PATH_RADIO_CALIBRATION "/"
/* DJI's service keeps one set of radio images per aircraft type and copies the last aircraft's into FW, so FW
 * may hold any of them. Our addresses are the O4 Air Unit Pro's. CALI's cp_nvram is the current type's pairing,
 * and with another type's the radio searches where radio_park cannot move it: the set's own blank one is sent.
 * The stock service stays off while the hook runs, as it writes the radio's copy back over CALI's (measured). */
#define SET       TG_PATH_RADIO_FIRMWARE_SET "/"
#define DOWNLOAD  0x61128000u                   /* where the boot loader puts what it is sent */

static const volatile int *g_stop;
static int stopped(void) { return g_stop && *g_stop; }

static int fail(const char *f, ...) {
    va_list a;
    va_start(a, f);
    fprintf(stderr, "radio: ");
    vfprintf(stderr, f, a);
    fputc('\n', stderr);
    va_end(a);
    return -1;
}

/* ---- USB: the radio shows up as three devices in turn ---- */
static int usb_find(int vendor, int product, char path[64]) {
    DIR *d = opendir(TG_PATH_USB_SYSFS);
    path[0] = 0;
    for (struct dirent *e; d && !path[0] && (e = readdir(d));) {
        long v[4];
        static const char *const F[4] = { "idVendor", "idProduct", "busnum", "devnum" };
        if (e->d_name[0] == '.' || strchr(e->d_name, ':')) continue;
        for (int i = 0; i < 4; i++) {
            char p[300], b[16] = "";
            snprintf(p, sizeof p, TG_PATH_USB_SYSFS "/%s/%s", e->d_name, F[i]);
            int fd = open(p, O_RDONLY | O_CLOEXEC);
            ssize_t n = fd >= 0 ? read(fd, b, sizeof b - 1) : -1;
            if (fd >= 0) close(fd);
            v[i] = n > 0 ? strtol(b, NULL, i < 2 ? 16 : 10) : -1;
        }
        if (v[0] == vendor && v[1] == product) snprintf(path, 64, TG_PATH_USB_NODES "/%03ld/%03ld", v[2], v[3]);
    }
    if (d) closedir(d);
    return path[0] != 0;
}

static int usb_wait(int vendor, int product, int ms) {
    const uint64_t end = now_us() + (uint64_t)ms * 1000;
    do {
        char path[64];
        if (usb_find(vendor, product, path)) {
            int fd = open(path, O_RDWR | O_CLOEXEC);
            unsigned iface = 0;
            if (fd >= 0 && (product == 0x1020 || ioctl(fd, USBDEVFS_CLAIMINTERFACE, &iface) == 0)) return fd;
            if (fd >= 0) close(fd);
        }
        usleep(50000);
    } while (now_us() < end && !stopped());
    return -1;
}

static int bulk(int fd, int ep, const void *data, unsigned len, unsigned ms) {
    struct usbdevfs_bulktransfer b = { .ep = (unsigned)ep, .len = len, .timeout = ms, .data = (void *)data };
    return ioctl(fd, USBDEVFS_BULK, &b);
}

static uint8_t *slurp(const char *path, size_t max, size_t *len) {
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    uint8_t *b = fd >= 0 ? calloc(1, max + 4) : NULL;
    ssize_t n = 0;
    *len = 0;
    while (b && *len <= max && (n = read(fd, b + *len, max + 1 - *len)) > 0) *len += (size_t)n;
    if (fd >= 0) close(fd);
    if (b && n >= 0 && *len && *len <= max) return b;
    fail("cannot read %s", path);
    free(b);
    return NULL;
}

/* The chip's own loader takes the boot loader: a header with sums, then the image; it answers every
 * step with a letter. */
static int send_bootloader(int fd) {
    size_t n;
    uint8_t *b = slurp(FW "bootarea.img", 0x38000, &n), r[512];
    if (!b) return -1;
    uint32_t sum = 0, hello = 0x7c2a5260u, h[4] = { 0x7c2a5242u, (uint32_t)n };
    for (size_t i = 0; i + 3 < n; i += 4) { uint32_t w; memcpy(&w, b + i, 4); sum += w; }
    h[2] = sum; h[3] = h[0] + h[1] + sum;
    const int ok = bulk(fd, 0x01, &hello, 4, 2000) == 4 && bulk(fd, 0x81, r, sizeof r, 3000) > 0 && r[0] == 'D' &&
                   bulk(fd, 0x01, h, 16, 3000) == 16 && bulk(fd, 0x81, r, sizeof r, 3000) > 0 && r[0] == 'J' &&
                   bulk(fd, 0x01, b, (unsigned)n, 8000) == (int)n && bulk(fd, 0x81, r, sizeof r, 5000) > 0 && r[0] == 'I';
    free(b);
    return ok ? 0 : fail("the boot loader was not taken");
}

/* The boot loader speaks fastboot */
static int fastboot(int fd, const char *want, unsigned ms) {
    char r[513];
    for (int i = 0; i < 64; i++) {
        int n = bulk(fd, 0x81, r, sizeof r - 1, ms);
        if (n < 4) return -1;
        r[n] = 0;
        if (!strncmp(r, want, 4)) return 0;
        if (strncmp(r, "INFO", 4)) return fail("boot loader: %.60s", r);
    }
    return -1;
}

static int fb_send(int fd, const char *part, const uint8_t *b, size_t n) {
    char c[80];
    snprintf(c, sizeof c, "download:%08x", (unsigned)n);
    if (bulk(fd, 0x01, c, (unsigned)strlen(c), 3000) < 0 || fastboot(fd, "DATA", 5000) < 0) return -1;
    for (size_t o = 0; o < n;) {
        int k = bulk(fd, 0x01, b + o, n - o > 16384 ? 16384 : (unsigned)(n - o), 10000);
        if (k <= 0) return -1;
        o += (size_t)k;
    }
    if (fastboot(fd, "OKAY", 10000) < 0) return -1;
    if (!part) return 0;
    snprintf(c, sizeof c, "flash:%s", part);        /* its name; it goes to the radio's RAM */
    return bulk(fd, 0x01, c, (unsigned)strlen(c), 3000) < 0 ? -1 : fastboot(fd, "OKAY", 15000);
}

static int fb_file(int fd, const char *part, const char *file) {
    size_t n;
    uint8_t *b = slurp(file, 0xfffff, &n);
    const int r = b ? fb_send(fd, part, b, n) : -1;
    free(b);
    return r < 0 ? fail("%s was not taken", part) : 0;
}

/* ---- the boot loader's console ---- */
static int console_open(void) {
    int fd = open(CONSOLE, O_RDWR | O_NOCTTY | O_CLOEXEC | O_NONBLOCK);
    struct termios t;
    if (fd < 0 || tcgetattr(fd, &t) < 0) { if (fd >= 0) close(fd); return fail("%s: %s", CONSOLE, strerror(errno)); }
    cfmakeraw(&t);
    cfsetspeed(&t, B921600);
    t.c_cflag |= CLOCAL | CREAD;
    tcsetattr(fd, TCSANOW, &t);
    return fd;
}

/* Reads until the prompt comes back (after the echo of the command), or ms are over */
static int console_read(int fd, char *out, size_t max, int ms) {
    const uint64_t end = now_us() + (uint64_t)ms * 1000;
    size_t n = 0;
    while (now_us() < end) {
        struct pollfd p = { .fd = fd, .events = POLLIN };
        if (poll(&p, 1, 20) <= 0) {
            if (n >= 2 && !memcmp(out + n - 2, "] ", 2)) return 1;
            continue;
        }
        ssize_t k = read(fd, out + n, max - 1 - n);
        if (k > 0) n += (size_t)k;
        if (n > max - 256) { memmove(out, out + n - 256, 256); n = 256; }
        out[n] = 0;
    }
    return 0;
}

static int console(int fd, char *out, size_t max, const char *f, ...) {
    char c[80];
    va_list a;
    va_start(a, f);
    int n = vsnprintf(c, sizeof c - 1, f, a);
    va_end(a);
    c[n++] = '\r';
    tcflush(fd, TCIFLUSH);
    out[0] = 0;
    if (write(fd, c, (size_t)n) != n) return -1;
    return console_read(fd, out, max, 600) ? 0 : fail("the boot loader's console does not answer (%.*s)", n - 1, c);
}

static int word_at(int fd, uint32_t addr, uint32_t *v) {
    char o[1024], at[16], *p;
    if (console(fd, o, sizeof o, "dw 0x%x 4", addr) < 0) return -1;
    snprintf(at, sizeof at, "0x%08x:", addr);
    for (char *q = o; *q; q++) if (*q >= 'A' && *q <= 'F') *q += 32;
    if (!(p = strstr(o, at))) return -1;
    *v = (uint32_t)strtoul(p + strlen(at), NULL, 16);
    return 0;
}

static int word_is(int fd, uint32_t addr, uint32_t want) {
    uint32_t v;
    return word_at(fd, addr, &v) == 0 && v == want;
}

static int set_word(int fd, uint32_t addr, uint32_t v) {
    char o[512];
    return console(fd, o, sizeof o, "mw 0x%x 0x%08x", addr, v);
}

/* ---- */
/* The stock service; 0 once it runs or has stopped, -1 if not within ms */
static int agent(int on, int ms) {
    char v[PROP_VALUE_MAX];
    if (__system_property_set(AGENT, on ? "1" : "0") != 0) return fail("the stock service cannot be %s", on ? "started" : "stopped");
    for (int t = 0;; t += 50) {
        if (__system_property_get(AGENT_SVC, v) > 0 && !strcmp(v, on ? "running" : "stopped")) return 0;
        if (t >= ms) return -1;
        usleep(50000);
    }
}
#define AGENT_MS 3000

static int power_on(const char *pin) {
    char v = '1';
    int fd = open(pin, O_RDWR | O_CLOEXEC);
    if (fd < 0) return 0;
    const int off = pread(fd, &v, 1, 0) == 1 && v == '0';
    if (off && pwrite(fd, "1", 1, 0) != 1) fail("%s: %s", pin, strerror(errno));
    close(fd);
    return off;
}

static int reset(int ms) {
    int fd = open(RESET, O_WRONLY | O_CLOEXEC);
    if (fd < 0) return fail("%s: %s", RESET, strerror(errno));
    int ok = write(fd, "0", 1) == 1;
    if (power_on(POWER_1) | power_on(POWER_2)) fprintf(stderr, "radio: its power was off\n");
    usleep(20000);
    ok &= write(fd, "1", 1) == 1;
    close(fd);
    /* the kernel notices a little later; until then the old device is still listed */
    char path[64];
    for (int i = 0; i < ms / 20 && (usb_find(0x2ca3, 0x1020, path) || usb_find(0x1209, 0x5332, path)); i++) usleep(20000);
    return ok ? 0 : -1;
}

/* Without wait tgd is stopping us: of its 3 s the picture may have taken one, and the stock service must be asked to
 * start before they are over. */
int radio_stock(int wait) {
    g_stop = NULL;
    if (agent(0, wait ? AGENT_MS : 500) < 0) fail("the stock service does not stop, resetting all the same");
    /* Never beside a hooked radio: it would write the blank pairing over the current type's */
    if (reset(wait ? 2000 : 300) < 0) return -1;
    if (agent(1, wait ? AGENT_MS : 500) < 0) return fail("the stock service does not start");
    if (!wait) return 0;
    int fd = usb_wait(0x2ca3, 0x1020, 20000);
    if (fd < 0) return fail("it did not come back");
    close(fd);
    return 0;
}

/* ---- Standalone Sparrow2 Phase C boot (stock l1c.img + standalone cp_ofdm.bin + ap_ofdm.bin) ---- */
static const struct { const char *part, *file; } STAGE_S2[] = {
    { "modem-pub_key",        FW   "bootarea.img"   },
    { "modem-sparrow-scp",    SET  "scp.img"        },
    { "modem-sparrow-info",   SET  "share_info.bin" },
    { "modem-sparrow-amt",    CALI "amt.bin"        },
    { "modem-sparrow-pwr",    SET  "pwr.bin"        },
    { "modem-sparrow-cpnvram",SET  "cp_nvram.bin"   },
    { "modem-sparrow-rfnvram",CALI "rf_nvram.bin"   },
    { "modem-sparrow-ipc",    SET  "ipc.bin"        },
    { "modem-sparrow-l1c",    SET  "l1c.img"        },
};

/* Band 4 expansion with base_khz = 5470000 + LO offset (default -92 kHz = 5469908 kHz, placing
 * receiver DC leakage at K = -3.5 dead-center in the asymmetric empty DC hole [-8..+3]) so
 * NF = 0x08ec + (mhz - 5470) puts LO at mhz + offset. */
#define BAND_S2_BASE_AT 0x71047088u
static int g_s2_lo_khz = S2_LO_KHZ_DEFAULT;
static int g_s2_lo_khz_custom = 0;
int radio_set_s2_lo_khz(int khz) {
    if (khz < -500 || khz > 500) return -1;
    g_s2_lo_khz = khz;
    g_s2_lo_khz_custom = 1;
    return 0;
}
int radio_s2_lo_khz(void) { return g_s2_lo_khz; }
int radio_s2_lo_khz_for_band(int band_narrow) {
    if (g_s2_lo_khz_custom) return g_s2_lo_khz;
    return band_narrow ? S2_LO_KHZ_DEFAULT_NARROW : S2_LO_KHZ_DEFAULT;
}

static const struct { uint32_t addr, val; } BAND_S2[] = {
    { 0x71047078u, 0x00000000u },
    { 0x71047084u, 0x0adf08ecu },
    { BAND_S2_BASE_AT, 0x00537924u },
    { 0x71047090u, 0x00000000u },
    { 0x710493f4u, 0x00000888u },
    { 0x710493f8u, 0x000008ecu },
    { 0x71049408u, 0x01f40000u },
    { 0x7104940cu, 0x02270000u },
};

static uint32_t fnv1a_32(const uint8_t *buf, size_t n) {
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < n; i++) {
        h ^= buf[i];
        h *= 16777619u;
    }
    return h;
}

static void extract_build_tag(const uint8_t *buf, size_t n, char *out, size_t out_sz) {
    static const char k_pfx[8] = "S2BUILD:";
    snprintf(out, out_sz, "untagged");
    if (n < sizeof k_pfx) return;
    for (size_t i = 0; i + sizeof k_pfx <= n; i++) {
        if (buf[i] == 'S' && memcmp(buf + i, k_pfx, sizeof k_pfx) == 0) {
            size_t j = 0;
            const size_t start = i + sizeof k_pfx;
            while (start + j < n && j + 1u < out_sz) {
                uint8_t c = buf[start + j];
                if (c < 0x20u || c > 0x7eu) break;
                out[j++] = (char)c;
            }
            if (j > 0u) {
                out[j] = '\0';
                return;
            }
        }
    }
}

static int stage_ram_bin(int fd, int tty, const char *label, const uint8_t *buf, size_t n, uint32_t dst_addr) {
    char o[1024];
    char tag[112];
    uint32_t copy_sz = (uint32_t)((n + 0xfffu) & ~0xfffu);
    uint32_t vec[2] = { 0u, 0u };
    memcpy(vec, buf, sizeof vec);
    if (fb_send(fd, NULL, buf, n) < 0) return fail("%s download failed", label);
    if (console(tty, o, sizeof o, "mc 0x%x 0x%x 0x%x", DOWNLOAD, dst_addr, copy_sz) < 0)
        return fail("%s copy to 0x%08x failed", label, dst_addr);
    if (!word_is(tty, dst_addr, vec[0]) || !word_is(tty, dst_addr + 4u, vec[1]))
        return fail("%s vector verify failed at 0x%08x", label, dst_addr);
    extract_build_tag(buf, n, tag, sizeof tag);
    fprintf(stderr, "radio: staged %s (%zu B -> 0x%08x, sp=0x%08x pc=0x%08x, fnv=%08x, %s)\n",
            label, n, dst_addr, vec[0], vec[1], fnv1a_32(buf, n), tag);
    return 0;
}

static int start_s2(const uint8_t *ap, size_t ap_n, const uint8_t *cp, size_t cp_n) {
    char o[1024];
    int fd = usb_wait(0x2ca3, 0x0040, 8000);
    if (fd < 0) return fail("it did not come up after the reset");
    int r = send_bootloader(fd);
    close(fd);
    if (r < 0) return -1;
    if ((fd = usb_wait(0x18d1, 0xd00d, 8000)) < 0) return fail("its boot loader did not come up");
    const int tty = console_open();
    r = -1;
    if (tty < 0) goto out;
    for (int i = 0; i < 8 && r < 0; i++) {
        if (write(tty, "\r", 1) != 1) break;
        r = console_read(tty, o, sizeof o, 300) ? 0 : -1;
    }
    if (r < 0) { fail("no prompt from the boot loader"); goto out; }
    r = -1;

    /* Clear DSP staging header at 0x73200000 so stock L1C skips stale SHARERAM bytes cleanly. */
    if (set_word(tty, 0x73200000u, 0u) < 0 || set_word(tty, 0x73200004u, 0u) < 0) goto out;

    for (size_t i = 0; i < sizeof STAGE_S2 / sizeof *STAGE_S2; i++) {
        if (stopped() || fb_file(fd, STAGE_S2[i].part, STAGE_S2[i].file) < 0) goto out;
    }

    /* Install lock-free atomic RXDFE NCO hook at 0x7101685c..0x7101686b (reads step from 0x730689bc). */
    {
        uint32_t w5c = 0u, w68 = 0u;
        if (word_at(tty, 0x7101685cu, &w5c) == 0 && word_at(tty, 0x71016868u, &w68) == 0 &&
            w5c == 0x4628221fu && (w68 >> 16) == 0x6760u) {
            if (set_word(tty, 0x730689bcu, 0x00000000u) < 0 ||
                set_word(tty, 0x7101685cu, 0x10bcf648u) < 0 ||
                set_word(tty, 0x71016860u, 0x3006f2c7u) < 0 ||
                set_word(tty, 0x71016864u, 0xbf006800u) < 0 ||
                set_word(tty, 0x71016868u, 0x6760bf00u) < 0) goto out;
            fprintf(stderr, "radio: installed lock-free atomic RXDFE NCO hook\n");
        }
    }

    /* Expand L1C Band 4 to 5470+(lo_khz/1000)..5969+(lo_khz/1000) MHz (NF 0x08ec..0x0adf). */
    if (word_is(tty, 0x71047084u, 0x0a8009ebu)) {
        for (size_t i = 0; i < sizeof BAND_S2 / sizeof *BAND_S2; i++) {
            const uint32_t v = (BAND_S2[i].addr == BAND_S2_BASE_AT)
                             ? (uint32_t)(5470000 + g_s2_lo_khz)
                             : BAND_S2[i].val;
            if (set_word(tty, BAND_S2[i].addr, v) < 0) goto out;
        }
        fprintf(stderr, "radio: expanded L1C Band 4 (LO %+d kHz relative to channel)\n", g_s2_lo_khz);
    } else {
        fprintf(stderr, "radio: L1C Band 4 signature not matched, keeping stock table\n");
    }

    if (stopped()) goto out;
    if (stage_ram_bin(fd, tty, "cp_ofdm", cp, cp_n, 0x70000000u) < 0) goto out;

    /* Leave CP in reset here: ap_ofdm.c kicks CP once at startup. Kicking CP in LK
     * AND again in ap_ofdm causes stock L1C to open IPC ch20 on CP boot #1, after
     * which CP boot #2 clears g_ch20_desc.tx_open and deadlocks the IPC handshake. */
    if (stopped()) goto out;
    if (stage_ram_bin(fd, tty, "ap_ofdm", ap, ap_n, 0x00000400u) < 0) goto out;

    tcflush(tty, TCIFLUSH);
    if (write(tty, "chain 0x400\r", 12) != 12) {
        fail("chain 0x400 write failed");
        goto out;
    }
    fprintf(stderr, "radio: chained into standalone ap_ofdm @ 0x400\n");
    r = 0;
out:
    if (tty >= 0) close(tty);
    close(fd);
    return r;
}

int radio_load_s2(const char *ap_path, const char *cp_path, const volatile int *stop) {
    size_t ap_n = 0, cp_n = 0;
    uint8_t *ap = slurp(ap_path, 163840u, &ap_n);
    uint8_t *cp = ap ? slurp(cp_path, 65536u, &cp_n) : NULL;
    if (!ap || !cp) { free(ap); free(cp); return -1; }
    ap_n = (ap_n + 3u) & ~(size_t)3u;
    cp_n = (cp_n + 3u) & ~(size_t)3u;
    g_stop = stop;
    if (ap_n < 1024u || cp_n < 256u) {
        free(ap); free(cp);
        return fail("invalid ap_ofdm/cp_ofdm image sizes (%zu / %zu)", ap_n, cp_n);
    }
    if (agent(0, AGENT_MS) < 0) {
        free(ap); free(cp);
        return fail("the stock service does not stop");
    }
    int r = reset(2000) < 0 ? -1 : start_s2(ap, ap_n, cp, cp_n);
    free(ap);
    free(cp);
    if (r < 0 || stopped()) return -1;

    int fd = usb_wait(0x1209, 0x5332, 8000);
    if (fd < 0) return stopped() ? -1 : fail("standalone ap_ofdm USB 3.0 (1209:5332) did not enumerate");
    close(fd);
    fprintf(stderr, "radio: standalone Sparrow2 USB 3.0 (1209:5332) ready\n");
    return 0;
}

/* ---- WIP: Standalone L1C AMT Lite boot (bootarea + scp + l1c_ofdm.bin + ap_ofdm.bin, zero stock l1c/cp) ---- */
static const struct { const char *part, *file; } STAGE_S2_LITE[] = {
    { "modem-pub_key",     FW  "bootarea.img" },
    { "modem-sparrow-scp", SET "scp.img"      },
};

static int start_s2_lite(const uint8_t *ap, size_t ap_n,
                         const uint8_t *l1c, size_t l1c_n,
                         const uint8_t *cp, size_t cp_n) {
    char o[1024];
    int fd = usb_wait(0x2ca3, 0x0040, 8000);
    if (fd < 0) return fail("it did not come up after the reset");
    int r = send_bootloader(fd);
    close(fd);
    if (r < 0) return -1;
    if ((fd = usb_wait(0x18d1, 0xd00d, 8000)) < 0) return fail("its boot loader did not come up");
    const int tty = console_open();
    r = -1;
    if (tty < 0) goto out;
    for (int i = 0; i < 8 && r < 0; i++) {
        if (write(tty, "\r", 1) != 1) break;
        r = console_read(tty, o, sizeof o, 300) ? 0 : -1;
    }
    if (r < 0) { fail("no prompt from the boot loader"); goto out; }
    r = -1;

    for (size_t i = 0; i < sizeof STAGE_S2_LITE / sizeof *STAGE_S2_LITE; i++) {
        if (stopped() || fb_file(fd, STAGE_S2_LITE[i].part, STAGE_S2_LITE[i].file) < 0) goto out;
    }

    if (stopped()) goto out;
    if (stage_ram_bin(fd, tty, "l1c_ofdm", l1c, l1c_n, 0x71000000u) < 0) goto out;

    /* Release standalone L1C from reset via LK UART before chaining into AP
     * (S2_SYS_L1C_GATE0/1 = 0x4000107c/80, S2_MDM_L1C_RST_CLR/SET/STAT = 0x50013138/3c/40). */
    {
        uint32_t v = 0u;
        if (set_word(tty, 0x40001080u, 0u) < 0 ||
            word_at(tty, 0x50013140u, &v) < 0 ||
            set_word(tty, 0x50013138u, (~v) | (1u << 4)) < 0 ||
            word_at(tty, 0x50013140u, &v) < 0 ||
            set_word(tty, 0x5001313cu, v | (1u << 4)) < 0 ||
            set_word(tty, 0x4000107cu, 0u) < 0) {
            fail("L1C AMT Lite kickoff failed");
            goto out;
        }
    }

    /* Confirm standalone L1C AMT Lite mailbox magic, version, and advancing heartbeat. */
    {
        uint32_t magic = 0u, ver = 0u, hb0 = 0u, hb1 = 0u;
        int alive = 0;
        for (int i = 0; i < 20 && !stopped(); i++) {
            usleep(50000);
            if (word_at(tty, 0x71200000u, &magic) == 0 && magic == 0x5332414cu &&
                word_at(tty, 0x71200004u, &ver) == 0 && ver == 1u &&
                word_at(tty, 0x71200008u, &hb1) == 0) {
                if (hb0 == 0u) hb0 = hb1;
                else if (hb1 != hb0) { alive = 1; break; }
            }
        }
        if (!alive) {
            fail("L1C AMT Lite did not publish advancing heartbeat (magic=0x%08x ver=%u hb=%u)",
                 magic, ver, hb1);
            goto out;
        }
        fprintf(stderr, "radio: L1C AMT Lite alive (ver=%u hb=%u->%u)\n", ver, hb0, hb1);
    }

    if (stopped()) goto out;
    if (cp && cp_n >= 256u) {
        if (stage_ram_bin(fd, tty, "cp_ofdm", cp, cp_n, 0x70000000u) < 0) goto out;
    }
    if (stopped()) goto out;
    if (stage_ram_bin(fd, tty, "ap_ofdm", ap, ap_n, 0x00000400u) < 0) goto out;

    tcflush(tty, TCIFLUSH);
    if (write(tty, "chain 0x400\r", 12) != 12) {
        fail("chain 0x400 write failed");
        goto out;
    }
    fprintf(stderr, "radio: chained into standalone ap_ofdm @ 0x400 (L1C AMT Lite%s mode)\n",
            (cp && cp_n >= 256u) ? " + CP MRC" : "");
    r = 0;
out:
    if (tty >= 0) close(tty);
    close(fd);
    return r;
}

int radio_load_s2_lite_cp(const char *ap_path, const char *l1c_path, const char *cp_path,
                          const volatile int *stop) {
    size_t ap_n = 0, l1c_n = 0, cp_n = 0;
    uint8_t *ap = slurp(ap_path, 163840u, &ap_n);
    uint8_t *l1c = ap ? slurp(l1c_path, 65536u, &l1c_n) : NULL;
    uint8_t *cp = NULL;
    if (ap && l1c && cp_path && cp_path[0]) {
        cp = slurp(cp_path, 65536u, &cp_n);
    } else if (ap && l1c && ap_path) {
        /* Auto-discover sibling cp_ofdm.bin next to ap_ofdm.bin when available */
        const char *slash = strrchr(ap_path, '/');
        if (slash) {
            char sib[512];
            size_t dir_n = (size_t)(slash - ap_path);
            if (dir_n + 13u < sizeof sib) {
                memcpy(sib, ap_path, dir_n);
                memcpy(sib + dir_n, "/cp_ofdm.bin", 13u);
                if (access(sib, R_OK) == 0) cp = slurp(sib, 65536u, &cp_n);
            }
        }
    }
    if (!ap || !l1c) { free(ap); free(l1c); free(cp); return -1; }
    ap_n = (ap_n + 3u) & ~(size_t)3u;
    l1c_n = (l1c_n + 3u) & ~(size_t)3u;
    if (cp) cp_n = (cp_n + 3u) & ~(size_t)3u;
    g_stop = stop;
    if (ap_n < 1024u || l1c_n < 256u) {
        free(ap); free(l1c); free(cp);
        return fail("invalid ap_ofdm/l1c_ofdm image sizes (%zu / %zu)", ap_n, l1c_n);
    }
    if (agent(0, AGENT_MS) < 0) {
        free(ap); free(l1c); free(cp);
        return fail("the stock service does not stop");
    }
    int r = reset(2000) < 0 ? -1 : start_s2_lite(ap, ap_n, l1c, l1c_n, cp, cp_n);
    free(ap);
    free(l1c);
    free(cp);
    if (r < 0 || stopped()) return -1;

    int fd = usb_wait(0x1209, 0x5332, 8000);
    if (fd < 0) return stopped() ? -1 : fail("standalone ap_ofdm USB 3.0 (1209:5332) did not enumerate");
    close(fd);
    fprintf(stderr, "radio: standalone Sparrow2 L1C AMT Lite USB 3.0 (1209:5332) ready\n");
    return 0;
}

int radio_load_s2_lite(const char *ap_path, const char *l1c_path, const volatile int *stop) {
    return radio_load_s2_lite_cp(ap_path, l1c_path, NULL, stop);
}
