// SPDX-License-Identifier: AGPL-3.0-or-later
/* The receive gain. FM carries nothing in its amplitude, so the gain only has to keep the signal between the
 * receiver's noise and clipping.
 *
 * A change takes 6 to 30 ms out of the picture, and the fields around it are torn. Close to the goggles a quad that moves
 * changes the level by 40 dB within a tenth of a second: one or two changes a second look terrible. So it keeps the
 * levels of the last second and asks how much of them each gain would have damaged, and changes only when another one
 * would have saved more than a change costs. Levels in dB (20 log10 of the peak) as if at a gain of 0.
 *
 * What counts as damage (simulated on a recording, and the grain of weak frames recorded at -16 and -24 dB):
 * - too little level, gradually: the picture's PSNR is the level less the noise, plus 4.5 dB. The noise is what the
 *   ADC adds whatever the gain, about 0.8 steps, and the receiver's own, which grows with the gain (a peak of 80 at
 *   +37 dB), so above some +10 dB more gain buys nothing. A peak of 27 is 32 dB, one of 7 is 20 dB.
 * - clipping, at once: nothing up to full scale, 26 dB at 3 dB over it, 19 dB at 6 dB. */
#ifndef ANALOG_GAIN_H
#define ANALOG_GAIN_H
#include <math.h>
#include <string.h>

#define GAIN_RATE    15360000
#define GAIN_LOOK    (GAIN_RATE / 40)           /* samples between two decisions: 25 ms */
#define GAIN_SETTLE  (GAIN_RATE / 8)            /* what is still in the ring, and the change itself */
#define GAIN_KEEP    0.975f                     /* from look to look: 1 s */
#define GAIN_COST    150.0f                     /* ms */
#define GAIN_UP      1.5f                       /* times as much to turn it up: a quad that turns away for a moment comes back */
#define GAIN_MIN     (-40)
#define GAIN_MAX     20                         /* more only amplifies the receiver's noise, and is far off when a near one comes on */
#define GAIN_MAX8    35                         /* with 8-bit samples: their rounding is 4.6 steps, the receiver's noise passes it
                                                   at about +26 dB; at +20 a weak signal lost about 4 dB to it */
#define GAIN_BINS    160                        /* 1 dB each, from -45 dB */
#define GAIN_BIN0    (-45)
#define GAIN_HIGH    64                         /* 1600: the peak is that of a few samples, some are higher */
#define GAIN_FULL    2040                       /* a peak that says "clipped", */
#define GAIN_CLIP    3.0f                       /* what clipping counts: it fills the whole picture, and does not pass like a fade */
#define GAIN_OVER    12                         /* and the dB over the limit it is taken for */
#define GAIN_ROOM    8                          /* dB left above the highest level kept, where gains are equally good */
#define GAIN_NOISE   0.8f                       /* steps, per component: the ADC's part */
#define GAIN_NOISE0  0.33f                      /* the receiver's part at a gain of 0 */
#define GAIN_FINE    32.0f                      /* dB PSNR: no damage above, */
#define GAIN_BAD     20.0f                      /* all of it below */
/* A change costs no picture any more (gapless, radio.c), but the second it remembers held a quad that came close at too
 * much gain, clipped, for 200 to 400 ms (simulated, as seen in a flight on 2026-12-10). So clipping turns it down at once: */
#define GAIN_FAST    (GAIN_RATE / 1000)         /* clipped samples in a look */
#define GAIN_FAST_DB 9                          /* down by this; again after GAIN_FAST_SETTLE if it still clips */
#define GAIN_FAST_SETTLE (GAIN_RATE / 64)       /* the change in the samples (radio.c APPLIED) and on its way here */
#define GAIN_FAST_KEEP 0.5f                     /* what is kept of the levels before */
#define GAIN_HOLD    (GAIN_RATE / 4)            /* and no turning up for this long */

typedef struct { float ms[GAIN_BINS], noise[GAIN_MAX8 - GAIN_MIN + 1]; int seen, out, lost, settle, max, clipped, hold; } gain_t;    /* ms: with this level; noise: dB at each gain; lost: looks in a row */

/* step: the samples' quantization in 16-bit steps: 1, or 16 for the dump engine's 8-bit I/Q of four antennas, whose
 * rounding (16 / sqrt 12 steps) then outweighs the ADC's (a peak of 30 left no picture at all, 2026-12-09) */
static inline void gain_init_step(gain_t *g, int step)
{
    memset(g, 0, sizeof *g);
    g->settle = GAIN_SETTLE;
    const float q = step > 1 ? (float)step / sqrtf(12.0f) : GAIN_NOISE;
    g->max = step > 1 ? GAIN_MAX8 : GAIN_MAX;
    for (int k = GAIN_MIN; k <= g->max; k++)
        g->noise[k - GAIN_MIN] = 10 * log10f(2 * (GAIN_NOISE0 * GAIN_NOISE0 * powf(10, (float)k / 10) + q * q));
}
static inline void gain_init(gain_t *g) { gain_init_step(g, 1); }

/* ms of what is kept that a gain would have damaged */
static inline float gain_damage(const gain_t *g, int gain)
{
    float d = 0;
    const float n = g->noise[gain - GAIN_MIN] - 4.5f;
    for (int i = 0; i < GAIN_BINS; i++) {
        if (g->ms[i] == 0) continue;
        const int x = i + GAIN_BIN0 + gain;
        const float w = (GAIN_FINE - ((float)x - n)) * (1 / (GAIN_FINE - GAIN_BAD));
        d += (x > GAIN_HIGH + 2 ? GAIN_CLIP : x > GAIN_HIGH ? GAIN_CLIP / 2 : w < 0 ? 0 : w > 1 ? 1 : w) * g->ms[i];
    }
    return d;
}

/* A frame of n samples whose peak is `peak`, received with `gain`. Returns the gain to have from now on */
static inline int gain_frame(gain_t *g, int n, int peak, int gain)
{
    if (n <= 0) return gain;
    if (g->hold > 0) g->hold -= n;
    if (g->settle > 0) { g->settle -= n; return gain; }
    /* how far over the limit a clipped one is, is unknown */
    int b = (int)lrintf(20 * log10f(peak < 1 ? 1 : (float)peak)) + (peak >= GAIN_FULL ? GAIN_OVER : 0) - gain - GAIN_BIN0;
    b = b < 0 ? 0 : b >= GAIN_BINS ? GAIN_BINS - 1 : b;
    g->ms[b] += (float)n * (1000.0f / GAIN_RATE);
    if (peak >= GAIN_FULL || peak < 3) g->out += n;
    if (peak >= GAIN_FULL && (g->clipped += n) >= GAIN_FAST && gain > GAIN_MIN) {
        for (int i = 0; i < GAIN_BINS; i++) g->ms[i] *= GAIN_FAST_KEEP;
        g->seen = g->out = g->clipped = 0;
        g->settle = GAIN_FAST_SETTLE;
        g->hold = GAIN_HOLD;
        return gain - GAIN_FAST_DB > GAIN_MIN ? gain - GAIN_FAST_DB : GAIN_MIN;
    }
    if ((g->seen += n) < GAIN_LOOK) return gain;
    g->clipped = 0;
    /* Nothing got through for 0.2 s: switched on right here, or far away at once. What was before says nothing about that */
    g->lost = g->out * 10 > g->seen * 9 ? g->lost + 1 : 0;
    if (g->lost == 8) memset(g->ms, 0, sizeof g->ms);
    g->seen = g->out = 0;
    const float now = gain_damage(g, gain);
    int to = gain;
    if (now > GAIN_COST) {
        /* of several as good, the one that leaves GAIN_ROOM above the highest level kept: fades go down further than peaks go up */
        int top = GAIN_BINS - 1;
        float acc = 0, best = 1e9f;
        for (; top > 0; top--) if ((acc += g->ms[top]) >= 5) break;
        const float aim = (float)(GAIN_HIGH - GAIN_ROOM - (top + GAIN_BIN0));
        for (int k = GAIN_MIN; k <= g->max; k++) {
            const float d = gain_damage(g, k) + 0.2f * fabsf((float)k - aim);
            if (d < best) { best = d; to = k; }
        }
        if (now - gain_damage(g, to) < (to > gain ? GAIN_UP * GAIN_COST : GAIN_COST) || (to > gain && g->hold > 0)) to = gain;
        if (to != gain) g->settle = GAIN_SETTLE;
    }
    for (int i = 0; i < GAIN_BINS; i++) g->ms[i] *= GAIN_KEEP;
    return to;
}
#endif
