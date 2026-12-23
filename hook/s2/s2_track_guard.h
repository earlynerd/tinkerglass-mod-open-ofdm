/* SPDX-License-Identifier: MIT */
/*
 * s2_track_guard.h — Overrun guard for aggressive tracking refresh profiles.
 * Ported from lukdmine's Sparrow2 DSP tracking work.
 */
#ifndef S2_TRACK_GUARD_H
#define S2_TRACK_GUARD_H

#include <stdint.h>
#include "s2_usb_proto.h"

#define S2_TRACK_GUARD_CHUNKS      256u /* 320 ms per window */
#define S2_TRACK_GUARD_OVR         4u   /* overruns per window */
#define S2_TRACK_GUARD_RECOVER_WIN 8u   /* 2.56 s of clean windows -> restore dropped refresh level */
#define S2_TRACK_HEAVY             (S2_DEMOD_TRACK_REFRESH)

struct s2_track_guard {
    uint32_t k0;
    uint32_t ovr0;
    uint32_t prev_bad;
    uint32_t orig_heavy;
    uint32_t clean_wins;
};

static inline uint32_t s2_track_guard(struct s2_track_guard *g, uint32_t k, uint32_t overruns, uint32_t track)
{
    if (k - g->k0 >= S2_TRACK_GUARD_CHUNKS) {
        const uint32_t n = (k - g->k0) / S2_TRACK_GUARD_CHUNKS;
        const uint32_t d_ovr = overruns - g->ovr0;
        g->prev_bad = (n == 1u) && (d_ovr >= S2_TRACK_GUARD_OVR);
        if (d_ovr == 0u) {
            g->clean_wins += n;
        } else {
            g->clean_wins = 0u;
        }
        g->k0  += n * S2_TRACK_GUARD_CHUNKS;
        g->ovr0 = overruns;
        /* Recover full refresh cadence after sustained clean operation (never stay permanently crippled
         * by a transient host/USB/noise hiccup). */
        if (g->orig_heavy != 0u && (track & S2_TRACK_HEAVY) == 0u &&
            g->clean_wins >= S2_TRACK_GUARD_RECOVER_WIN) {
            const uint32_t restored = track | g->orig_heavy;
            g->orig_heavy = 0u;
            g->clean_wins = 0u;
            return restored;
        }
    }
    if ((track & S2_TRACK_HEAVY) && g->prev_bad && (overruns - g->ovr0 >= S2_TRACK_GUARD_OVR)) {
        g->orig_heavy = track & S2_TRACK_HEAVY;
        g->clean_wins = 0u;
        return track & ~S2_TRACK_HEAVY;
    }
    return track;
}

#endif /* S2_TRACK_GUARD_H */
