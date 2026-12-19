/* SPDX-License-Identifier: GPL-2.0-or-later */
/* OpenOFDM macroblock bitstream parser & IDCT (ported from fpvDROID native/dsp/hdz/blocks.cpp).
 * Outputs either NV12 directly for DJI Goggles 3 VIDEO0 or RGBX for host testing. */
#ifndef OFDM_BLOCKS_H
#define OFDM_BLOCKS_H

#include <stddef.h>
#include <stdint.h>
#include "ofdm_mode.h"

void ofdm_blocks_init(void);

/* Decode a single macroblock row (8 lines) into an NV12 buffer (row_cells starts at row * row_cells_stride). */
void ofdm_decode_row_nv12(const ofdm_mode_t *mode, const uint8_t *row_cells, size_t n_cells,
                         int row, uint8_t *y_dst, uint8_t *uv_dst, int stride);

/* Hiding what was received badly (fpvDROID native/dsp/hdz/blocks.h Hide, GPL-2.0). The picture has no error
 * correction and every 8 x 8 block is coded alone, so a wrong bit spoils one block of one picture: it flashes. A block
 * whose doubted bits (ofdm_mode.h OFDM_DOUBT_*) are expected to move it by more than a limit is shown as it was last
 * shown, from the cells it was shown from then: luma for at most 2 pictures in a row (6 where nothing of it
 * would be left, 0.1 s), colour 4. */
typedef struct {
    uint8_t *mem;
    uint8_t *age;                /* 4 a unit: pictures in a row its two luma blocks, Cb, Cr were kept; 255: nothing yet */
    uint8_t *shown, *came;       /* a unit's cells each: as last shown; a kept colour block as it last came */
    float    limit, colour;      /* levels of damage expected: of a luma block with its unit's colour; of a colour block */
    int      units, ucells;      /* of the pictures it remembers */
} ofdm_hide_t;
int  ofdm_hide_init(ofdm_hide_t *h);                            /* < 0: no memory (then pass NULL below) */
void ofdm_hide_free(ofdm_hide_t *h);
void ofdm_hide_mode(ofdm_hide_t *h, const ofdm_mode_t *mode);   /* before each picture, by one thread */
/* ofdm_decode_row_nv12 for the picture's row `row`, written as row `to` of y_dst. row_cells NULL: it never came, all of
 * it is shown as before. hide NULL: as ofdm_decode_row_nv12. Different rows may be decoded at the same time. */
void ofdm_decode_row_nv12_hide(const ofdm_mode_t *mode, const uint8_t *row_cells, size_t n_cells, int row, int to,
                              uint8_t *y_dst, uint8_t *uv_dst, int stride, const ofdm_hide_t *hide);

/* Decode a frame's cell stream directly into an NV12 buffer (y: stride*h, uv: stride*(h/2), interleaved Cb,Cr). */
void ofdm_decode_frame_nv12(const ofdm_mode_t *mode, const uint8_t *cells, size_t n_cells,
                           uint8_t *y_dst, uint8_t *uv_dst, int stride);

/* Decode a frame's cell stream into an RGBX buffer (mode->w * mode->h * 4 bytes). */
void ofdm_decode_frame_rgbx(const ofdm_mode_t *mode, const uint8_t *cells, size_t n_cells,
                           uint8_t *rgbx);

#endif /* OFDM_BLOCKS_H */
