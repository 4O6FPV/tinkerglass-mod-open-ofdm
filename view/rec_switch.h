/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * rec_switch — the pilot's record switch, out of the flight controller's OSD.
 *
 * Goggles with an ELRS backpack hear the radio's switch themselves; these have no such receiver. But Betaflight's OSD
 * element "AUX value" writes a channel's value on the screen, behind a sign of one's choice:
 *     set osd_aux_channel = <aux>    set osd_aux_scale = 9    set osd_aux_symbol = 38    ("&0" off .. "&9" on)
 * The two cells are found wherever they are, and not drawn.
 */
#ifndef OFDM_REC_SWITCH_H
#define OFDM_REC_SWITCH_H

#include "ofdm_datalink.h"

#define REC_SWITCH_SIGN '&'

/* Is cell r,c the sign of "&d", one digit and no more? */
static inline int rec_switch_at(const ofdm_osd_t *o, int r, int c) {
    const int cols = o->cols < OFDM_OSD_COLS ? o->cols : OFDM_OSD_COLS;
    if (c < 0 || c + 1 >= cols || o->cell[r][c] != REC_SWITCH_SIGN) return 0;
    const uint16_t d = o->cell[r][c + 1], after = c + 2 < cols ? o->cell[r][c + 2] : 0;
    return d >= '0' && d <= '9' && !(after >= '0' && after <= '9');
}

/* 1 on, 0 off, -1 not there (or twice) */
static inline int rec_switch_read(const ofdm_osd_t *o) {
    int is = -1;
    for (int r = 0; r < o->rows && r < OFDM_OSD_ROWS; r++)
        for (int c = 0; c < o->cols && c < OFDM_OSD_COLS; c++)
            if (rec_switch_at(o, r, c)) {
                if (is >= 0) return -1;
                is = o->cell[r][c + 1] >= '5';
            }
    return is;
}

/* The switch as it stands once it was read the same `need` times in a row; a screen without it changes nothing */
typedef struct { int is, next, n; } rec_switch_t;
static inline int rec_switch_step(rec_switch_t *s, int read, int need) {
    if (read < 0 || read == s->is) { s->n = 0; return 0; }
    s->n = read == s->next ? s->n + 1 : 1;
    s->next = read;
    if (s->n < need) return 0;
    s->is = read; s->n = 0;
    return 1;
}

#endif
