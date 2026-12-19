/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The pilot's record switch: read from the OSD, obeyed on a change only */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../view/rec_switch.h"
#include "../record.h"

static void put(ofdm_osd_t *o, int r, int c, const char *s) { for (; *s; s++) o->cell[r][c++] = (uint16_t)*s; }

int main(void)
{
    static ofdm_osd_t o;
    o.cols = 53; o.rows = 20;
    assert(rec_switch_read(&o) == -1);
    put(&o, 3, 10, "&9"); assert(rec_switch_read(&o) == 1);
    assert(rec_switch_at(&o, 3, 10) && !rec_switch_at(&o, 3, 11));
    put(&o, 3, 10, "&0"); assert(rec_switch_read(&o) == 0);
    put(&o, 3, 10, "&08"); assert(rec_switch_read(&o) == -1);          /* another scale: not ours */
    memset(o.cell, 0, sizeof o.cell);
    put(&o, 19, 51, "&8"); assert(rec_switch_read(&o) == 1);            /* the last corner */
    put(&o, 0, 0, "&0"); assert(rec_switch_read(&o) == -1);             /* twice */
    memset(o.cell, 0, sizeof o.cell); put(&o, 19, 52, "&"); assert(rec_switch_read(&o) == -1);

    rec_switch_t s = { -1, -1, 0 };
    assert(!rec_switch_step(&s, 1, 3) && !rec_switch_step(&s, 1, 3) && rec_switch_step(&s, 1, 3) && s.is == 1);
    for (int i = 0; i < 9; i++) assert(!rec_switch_step(&s, -1, 3));    /* link lost: stays */
    assert(s.is == 1 && !rec_switch_step(&s, 0, 3) && !rec_switch_step(&s, 1, 3) && !rec_switch_step(&s, 0, 3));
    assert(!rec_switch_step(&s, 0, 3) && rec_switch_step(&s, 0, 3) && s.is == 0);

    assert(ofdm_record_wanted(1, -1, 0) == 1 && ofdm_record_wanted(1, 0, 0) == 1);
    assert(ofdm_record_wanted(1, 1, 0) == -1);      /* stopped by the button: the switch, still on, does not start it again */
    assert(ofdm_record_wanted(1, 0, 1) == -1);
    assert(ofdm_record_wanted(0, 1, 1) == 0);
    assert(ofdm_record_wanted(0, -1, 1) == -1 && ofdm_record_wanted(0, 0, 1) == -1);    /* begun by the button */
    assert(ofdm_record_wanted(-1, 1, 1) == -1);
    puts("ok");
    return 0;
}
