/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* When the panel takes the next picture, from the times it let go of the ones before; and whether a picture that is
 * still being written can go to it already: the panel reads 1080 rows in 9.6 ms, so the last row is the one to watch. */
#ifndef OFDM_BEAM_H
#define OFDM_BEAM_H
#include <stdint.h>

#define BEAM_PERIOD  10000.0    /* us, the panel's native 100 Hz */
#define BEAM_LATCH   1500       /* handed over later than this before the sync, it waits for the next one (seen: 1.2 ms) */
#define BEAM_LAST    9500       /* from the sync until the panel reads the last band of rows */
#define BEAM_MARGIN  2500       /* for a writer that is held up */
#define BEAM_STEADY  20

typedef struct { double at, period; int steady; } beam_t;    /* at: a sync, us */

/* t: when a picture was let go of, which is at a sync or shortly after */
static inline void beam_seen(beam_t *b, uint64_t t) {
    if (b->period < 1.0) { b->period = BEAM_PERIOD; b->at = (double)t; b->steady = 0; return; }
    const double d = (double)t - b->at;
    if (d < 0.5 * b->period) return;
    const double n = (double)(int64_t)(d / b->period + 0.5), err = d - n * b->period;
    if (n > 200.0 || err > 1500.0 || err < -1500.0) {
        if (b->steady > 0 && n <= 200.0) { b->steady -= 5; return; }      /* one late message; several: start again */
        b->at = (double)t; b->period = BEAM_PERIOD; b->steady = 0;
        return;
    }
    const double k = err < 0.0 ? 0.3 : 0.05;       /* messages come late, never early: lean to the earliest */
    b->at += n * b->period + k * err;
    b->period += (err < 0.0 ? 0.02 : 0.02 * 0.05 / 0.3) * err / n;
    if (b->period < 0.99 * BEAM_PERIOD) b->period = 0.99 * BEAM_PERIOD;
    if (b->period > 1.01 * BEAM_PERIOD) b->period = 1.01 * BEAM_PERIOD;
    if (b->steady < 1000) b->steady++;
}

/* The first sync at least `ahead` us after now; 0: not known */
static inline uint64_t beam_sync(const beam_t *b, uint64_t now, int ahead) {
    if (b->steady < BEAM_STEADY) return 0;
    const double d = (double)now + ahead - b->at;
    if (d > 2e6) return 0;
    const double n = d <= 0.0 ? 0.0 : (double)((int64_t)(d / b->period) + 1);
    return (uint64_t)(b->at + n * b->period);
}

/* The sync at which a picture handed over at `now` goes on the panel; 0: not known */
static inline uint64_t beam_next(const beam_t *b, uint64_t now) { return beam_sync(b, now, BEAM_LATCH); }

/* Hand it over now, with its last row written at about `end`? Just before a sync it may or may not be taken yet: it has
 * to be in time for that one too. */
static inline int beam_go(const beam_t *b, uint64_t now, uint64_t end) {
    const uint64_t v = beam_sync(b, now, 0);
    return v && end + BEAM_MARGIN <= v + BEAM_LAST;
}
#endif /* OFDM_BEAM_H */
