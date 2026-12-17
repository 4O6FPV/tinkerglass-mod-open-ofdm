/* SPDX-License-Identifier: GPL-2.0-or-later */
/* OpenOFDM OFDM and block coding tables (ported from fpvDROID/kepyur native/dsp/hdz/tables.h). */
#ifndef OFDM_TABLES_H
#define OFDM_TABLES_H

#include <stdint.h>

typedef struct { int8_t L, w; } ofdm_lw_t;
typedef struct { int8_t a, b; } ofdm_ab_t;
typedef struct { uint8_t v, u; } ofdm_vu_t;

#define OFDM_N  1024
#define OFDM_CP 32
#define OFDM_T  (OFDM_N + OFDM_CP)

#define OFDM_DC_STEP  128
#define OFDM_CDC_STEP 32

extern const ofdm_lw_t OFDM_LUMA_TAB[64];
extern const ofdm_ab_t OFDM_CFIELD[16];
extern const ofdm_vu_t OFDM_ZIGZAG[64];
extern const int16_t  OFDM_PILOTS[24];
extern const int8_t   OFDM_PILOT_SIGNS[24];
extern const uint8_t  OFDM_XOR_PATTERN[4][OFDM_N];
extern const uint8_t  OFDM_DATA_CELL[4][OFDM_N];
extern const uint8_t  OFDM_DL_IDLE[8][16];
extern const uint8_t  OFDM_DL_PERM[120];

#endif /* OFDM_TABLES_H */
