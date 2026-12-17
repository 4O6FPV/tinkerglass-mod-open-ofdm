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

/* Decode a frame's cell stream directly into an NV12 buffer (y: stride*h, uv: stride*(h/2), interleaved Cb,Cr). */
void ofdm_decode_frame_nv12(const ofdm_mode_t *mode, const uint8_t *cells, size_t n_cells,
                           uint8_t *y_dst, uint8_t *uv_dst, int stride);

/* Decode a frame's cell stream into an RGBX buffer (mode->w * mode->h * 4 bytes). */
void ofdm_decode_frame_rgbx(const ofdm_mode_t *mode, const uint8_t *cells, size_t n_cells,
                           uint8_t *rgbx);

#endif /* OFDM_BLOCKS_H */
