/* SPDX-License-Identifier: GPL-2.0-or-later */
/* HDZero OFDM and block coding tables (ported from fpvDROID/kepyur native/dsp/hdz/tables.h). */
#ifndef HDZ_TABLES_H
#define HDZ_TABLES_H

#include <stdint.h>

typedef struct { int8_t L, w; } hdz_lw_t;
typedef struct { int8_t a, b; } hdz_ab_t;
typedef struct { uint8_t v, u; } hdz_vu_t;

#define HDZ_N  1024
#define HDZ_CP 32
#define HDZ_T  (HDZ_N + HDZ_CP)

#define HDZ_DC_STEP  128
#define HDZ_CDC_STEP 32

extern const hdz_lw_t HDZ_LUMA_TAB[64];
extern const hdz_ab_t HDZ_CFIELD[16];
extern const hdz_vu_t HDZ_ZIGZAG[64];
extern const int16_t  HDZ_PILOTS[24];
extern const int8_t   HDZ_PILOT_SIGNS[24];
extern const uint8_t  HDZ_XOR_PATTERN[4][HDZ_N];
extern const uint8_t  HDZ_DATA_CELL[4][HDZ_N];
extern const uint8_t  HDZ_DL_IDLE[8][16];
extern const uint8_t  HDZ_DL_PERM[120];

#endif /* HDZ_TABLES_H */
