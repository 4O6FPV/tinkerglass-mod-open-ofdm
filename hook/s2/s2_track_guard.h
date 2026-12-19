/* SPDX-License-Identifier: MIT */
/*
 * s2_track_guard.h — Overrun guard for aggressive tracking refresh profiles.
 * Ported from lukdmine/tinkerglass-hdzero (users/lukdmine/hdzero-dsp).
 */
#ifndef S2_TRACK_GUARD_H
#define S2_TRACK_GUARD_H

#include <stdint.h>
#include "s2_usb_proto.h"

#define S2_TRACK_GUARD_CHUNKS 256u    /* 320 ms per window */
#define S2_TRACK_GUARD_OVR    4u      /* overruns per window */
#define S2_TRACK_HEAVY        (S2_DEMOD_TRACK_REFRESH)

struct s2_track_guard {
    uint32_t k0;
    uint32_t ovr0;
    uint32_t prev_bad;
};

static inline uint32_t s2_track_guard(struct s2_track_guard *g, uint32_t k, uint32_t overruns, uint32_t track)
{
    if (k - g->k0 >= S2_TRACK_GUARD_CHUNKS) {
        const uint32_t n = (k - g->k0) / S2_TRACK_GUARD_CHUNKS;
        g->prev_bad = (n == 1u) && (overruns - g->ovr0 >= S2_TRACK_GUARD_OVR);
        g->k0      += n * S2_TRACK_GUARD_CHUNKS;
        g->ovr0     = overruns;
    }
    if ((track & S2_TRACK_HEAVY) && g->prev_bad && (overruns - g->ovr0 >= S2_TRACK_GUARD_OVR)) {
        return track & ~S2_TRACK_HEAVY;
    }
    return track;
}

#endif /* S2_TRACK_GUARD_H */
