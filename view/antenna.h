// SPDX-License-Identifier: AGPL-3.0-or-later
/* The best of the four antennas. All four receivers run at once, on the same clock and with the same gain, so the
 * strongest that does not clip has the least noise and changing over moves nothing in the picture. The hook decides every millisecond
 * (antenna_pick) from the receivers' own power meters and sends one; the program joins the pieces
 * (antenna_join). Freestanding: the hook has no C library. */
#ifndef ANALOG_ANTENNA_H
#define ANALOG_ANTENNA_H
#include <stdint.h>

#define ANTENNAS     4u
#define ANTENNA_STAY 5u         /* milliseconds before the next change; 3 while a fade can be followed */
#define ANTENNA_TURNS 1200u     /* of 2048 for one turn a ms on every antenna: more, and fading is too fast to follow */

/* hi, lo: the meter's reading of a level that is about to clip, and of one 3 dB under it (hi 0: not known, none counts
 * as clipping) */
typedef struct {
    uint32_t p[ANTENNAS], last[ANTENNAS], now, stay, started, turns, hi, lo;
    uint8_t way[ANTENNAS], fell[ANTENNAS], over[ANTENNAS];
} antenna_t;

/* x: the mean power of the last millisecond, 0 for a receiver that is off (24 bits at most).
 *
 * Over about 2 ms another one has to be 1.5 dB better; 6 dB in this millisecond alone are a fade. That is right for fast
 * fading (flight: a fade is over before a change takes effect, 2 to 3 ms after the millisecond it was decided on). A
 * quad that hovers or is carried fades slowly, 0.5 to 1.3 dB a ms, and there the changes came 7 ms after the two
 * antennas had crossed, 4 dB down (recorded). So while the levels turn round rarely, one that has fallen for two
 * milliseconds counts as what it will be 2 ms on, and 0.8 dB are enough. Simulated: 3 % of the time more than 3 dB
 * under the best instead of 10 % at 30 Hz of Doppler, as before from 70 Hz up.
 *
 * One that clips counts less than any that does not: close by, the four differ by many dB. */
static inline uint32_t antenna_pick(antenna_t *a, const uint32_t x[ANTENNAS])
{
    uint32_t s[ANTENNAS], t[ANTENNAS], best = 0u, peak = 0u, turned = 0u;
    for (uint32_t i = 0; i < ANTENNAS; i++) {
        const uint32_t was = a->last[i];
        const uint8_t way = !was || !x[i] ? 0u : x[i] / 16u * 16u + 15u < was / 16u * 15u ? 1u : x[i] / 16u * 15u > was / 16u * 16u + 15u ? 2u : 0u;  /* 0.28 dB */
        if (way && a->way[i] && way != a->way[i]) turned++;
        if (way) a->way[i] = way;
    }
    a->turns = a->turns - (a->turns >> 5) + (turned << 6);
    const uint32_t slow = a->turns < ANTENNA_TURNS;
    for (uint32_t i = 0; i < ANTENNAS; i++) {
        const uint32_t was = a->last[i];
        const uint8_t falls = was && x[i] && x[i] / 16u * 16u + 15u < was / 16u * 15u;
        a->p[i] = (a->started && x[i]) ? (a->p[i] + x[i]) / 2u : x[i];
        s[i] = slow ? x[i] : a->p[i];
        if (slow && falls && a->fell[i]) {
            /* x (x / was)^2 without 64 bits: the ratio in 1/256, a fall of 3 dB a ms at most */
            uint32_t r = was >= 65536u ? x[i] / (was >> 8) : (x[i] << 8) / was;
            r = r < 128u ? 128u : r > 256u ? 256u : r;
            s[i] = ((((x[i] >> 1) * r) >> 8) * r) >> 7;
            if (!s[i]) s[i] = 1u;
        }
        a->fell[i] = falls;
        a->last[i] = x[i];
        t[i] = x[i];
        a->over[i] = (uint8_t)(a->hi && x[i] > a->hi ? 1u : x[i] < a->lo ? 0u : a->over[i]);
        if (a->over[i]) { s[i] = (s[i] >> 14) + 1u; t[i] = (t[i] >> 14) + 1u; }
        if (s[i] > s[best]) best = i;
        if (t[i] > t[peak]) peak = i;
    }
    if (a->stay) a->stay--;
    uint32_t to = a->now;
    if (!x[0] && !x[1] && !x[2] && !x[3]) return to;    /* all are off for a moment: nothing to go by */
    if (!a->started) to = best;
    else if (t[peak] / 4u > t[a->now]) to = peak;
    else if (!a->stay && s[best] * 5u > s[a->now] * (slow ? 6u : 7u)) to = best;
    if (a->started && to != a->now) a->stay = slow ? 3u : ANTENNA_STAY;
    a->started = 1u;
    return a->now = to;
}

/* The antennas see the carrier at different angles, and a step in the phase is a dot in the picture. Turns
 * everything after a change so that the phase goes on as it did before it. */
typedef struct { int ant; uint8_t turn, last, step; } antenna_join_t;

static inline void antenna_join(antenna_join_t *j, uint8_t *ph, int n, int ant, int unbroken)
{
    if (n < 2) return;
    if (unbroken && ant != j->ant) j->turn = (uint8_t)(j->last + j->step - ph[0]);
    j->ant = ant;
    if (j->turn) for (int i = 0; i < n; i++) ph[i] = (uint8_t)(ph[i] + j->turn);
    j->last = ph[n - 1];
    j->step = (uint8_t)(ph[n - 1] - ph[n - 2]);
}
#endif
