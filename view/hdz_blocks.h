/* SPDX-License-Identifier: GPL-2.0-or-later */
/* HDZero macroblock bitstream parser & IDCT (ported from fpvDROID native/dsp/hdz/blocks.cpp).
 * Outputs either NV12 directly for DJI Goggles 3 VIDEO0 or RGBX for host testing. */
#ifndef HDZ_BLOCKS_H
#define HDZ_BLOCKS_H

#include <stddef.h>
#include <stdint.h>
#include "hdz_mode.h"

void hdz_blocks_init(void);

/* Decode a single macroblock row (8 lines) into an NV12 buffer (row_cells starts at row * row_cells_stride). */
void hdz_decode_row_nv12(const hdz_mode_t *mode, const uint8_t *row_cells, size_t n_cells,
                         int row, uint8_t *y_dst, uint8_t *uv_dst, int stride);

/* Decode a frame's cell stream directly into an NV12 buffer (y: stride*h, uv: stride*(h/2), interleaved Cb,Cr). */
void hdz_decode_frame_nv12(const hdz_mode_t *mode, const uint8_t *cells, size_t n_cells,
                           uint8_t *y_dst, uint8_t *uv_dst, int stride);

/* Decode a frame's cell stream into an RGBX buffer (mode->w * mode->h * 4 bytes). */
void hdz_decode_frame_rgbx(const hdz_mode_t *mode, const uint8_t *cells, size_t n_cells,
                           uint8_t *rgbx);

#endif /* HDZ_BLOCKS_H */
