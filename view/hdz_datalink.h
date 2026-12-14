/* SPDX-License-Identifier: GPL-2.0-or-later */
/* HDZero data link (Viterbi + CRC8 + MSP DisplayPort OSD, ported from fpvDROID native/dsp/hdz/datalink.*). */
#ifndef HDZ_DATALINK_H
#define HDZ_DATALINK_H

#include <stdint.h>
#include "hdz_resample.h"

#define HDZ_OSD_COLS 53
#define HDZ_OSD_ROWS 20
#define HDZ_DL_HIST  256
#define HDZ_DL_LAG   64

typedef struct {
    int      cols, rows;
    uint16_t cell[HDZ_OSD_ROWS][HDZ_OSD_COLS];
    uint8_t  status[15];
    int      have_status;
    uint32_t status_repeats;
    uint64_t packets, bad, serial;
} hdz_osd_t;

typedef struct {
    float     pm[64];
    uint64_t  hist[HDZ_DL_HIST];
    uint64_t  n;
    int       synced;
    int       pol;
    int       place;
    uint8_t   ring[1024];
    uint64_t  nb;
    uint8_t   blk[128];
    int       fill;
    int       bad_sync;
    uint8_t   buf[256];
    int       nbuf;
    hdz_osd_t osd;
} hdz_datalink_t;

void hdz_datalink_init(hdz_datalink_t *dl);
void hdz_datalink_reset(hdz_datalink_t *dl);
void hdz_datalink_push(hdz_datalink_t *dl, const hdz_cf_t c[3]);

#endif /* HDZ_DATALINK_H */
