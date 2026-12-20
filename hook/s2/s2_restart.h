/* SPDX-License-Identifier: MIT */
/*
 * s2_restart.h — Standalone stream catch-up, skip-ahead, and keep-shift helpers.
 * Ported from lukdmine's Sparrow2 DSP tracking work.
 */
#ifndef S2_RESTART_H
#define S2_RESTART_H

#include <stdint.h>

/* Distance behind the writer left by catch-up skip, in banks of 4 symbols (8,448 samps = 313 us @ 27 MS/s). */
#define S2_CATCHUP_BANKS 2u

static inline uint32_t s2_catchup_skip(uint32_t lag, uint32_t bank)
{
    if (lag >= 32768u) return 0u; /* wrapped / rd ahead of wr: never skip into the future */
    const uint32_t keep = S2_CATCHUP_BANKS * bank;
    return lag >= keep + bank ? ((lag - keep) / bank) * bank : 0u;
}

struct s2_catchup {
    uint32_t on;        /* S2_DEMOD_CATCHUP */
    uint32_t armed;     /* a reset since the last decision */
};

static inline uint32_t s2_catchup_end(struct s2_catchup *c, int restarted, int ready, int lapped,
                                      uint32_t lag, uint32_t bank)
{
    if (!c->on) return 0u;
    if (restarted) {
        c->armed = 1u;
        return 0u;
    }
    if (!c->armed || !ready || lapped) return 0u;
    c->armed = 0u;
    return s2_catchup_skip(lag, bank);
}

/* S2_DEMOD_SKIP_AHEAD: when within one bank of the 4096-sample overrun guard, skip 2 banks (8 symbols)
 * instead of letting the ring lap and forcing a destructive restart. */
#define S2_AHEAD_BANKS 2u

static inline uint32_t s2_ahead_skip(uint32_t on, int restarted, int ready, int lapped,
                                     uint32_t lag, uint32_t ring, uint32_t bank)
{
    if (!on || restarted || !ready || lapped) return 0u;
    return (lag + 4096u + bank >= ring) ? (S2_AHEAD_BANKS * bank) : 0u;
}

/* S2_DEMOD_KEEP_SHIFT: keep carrier shift + DSP gather tables across restarts unless NCO moved > 4 kHz
 * or hit its limit, and verify the kept shift gets >= 16 good symbols on the next chunk. */
#define S2_KEEP_NCO_HZ  4000
#define S2_KEEP_GOOD    16u

struct s2_keep {
    uint32_t on;        /* S2_DEMOD_KEEP_SHIFT */
    uint32_t verified;  /* >= S2_KEEP_GOOD good symbols seen since shift was detected */
    uint32_t pending;   /* restart kept shift; next chunk confirms */
    int32_t  nco_at;    /* NCO frequency (Hz) when shift was detected */
};

static inline void s2_keep_detected(struct s2_keep *k, int32_t nco_hz)
{
    k->verified = 0u;
    k->pending  = 0u;
    k->nco_at   = nco_hz;
}

static inline int s2_keep_chunk(struct s2_keep *k, uint32_t good, int coherent)
{
    if (good >= S2_KEEP_GOOD) {
        k->verified = 1u;
        k->pending  = 0u;
        return 0;
    }
    if (!k->pending || !coherent) return 0;
    k->verified = 0u;
    k->pending  = 0u;
    return 1;
}

static inline int s2_keep_ok(struct s2_keep *k, int32_t moved_hz, int at_limit)
{
    const int ok = k->on && k->verified && moved_hz <= S2_KEEP_NCO_HZ && moved_hz >= -S2_KEEP_NCO_HZ && !at_limit;
    k->pending = ok ? 1u : 0u;
    return ok;
}

#endif /* S2_RESTART_H */
