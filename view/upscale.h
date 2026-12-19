// SPDX-License-Identifier: AGPL-3.0-or-later
/* upscale.c: stretch a decoded NV12 picture onto the whole 1920x1080 panel.
 *
 * The Goggles 3 display controller has no plane scaler (PC Display's dispout.c: /proc/display/feature lists no
 * "scale" capability, plane_scale_set returns -1001), so a 960x720 picture (720p60) would sit 1:1 in the
 * middle of the panel, 4:3 and small. A 16:9 camera sends that picture squeezed to 960 wide and its own goggles
 * stretch it back; this does the same in software, nearest-neighbour. 960x720 -> 1920x1080 (x2, x1.5) has a NEON
 * fast path; other sizes go through a per-column lookup table. */
#ifndef OFDM_UPSCALE_H
#define OFDM_UPSCALE_H
#include <stdint.h>

/* Builds the column tables for sw -> dw; call it before several threads scale at that size. */
void nv12_upscale_prepare(int sw, int dw);

/* Never reads dy/duv: they may be display memory, where reads can be very slow. */
void nv12_upscale(const uint8_t *sy, const uint8_t *suv, int sstride, int sw, int sh,
                  uint8_t *dy, uint8_t *duv, int dstride, int dw, int dh);

/* One plane alone: luma (sy, dy) or chroma (suv, duv), the other pair NULL */
void nv12_upscale_planes(const uint8_t *sy, int sstride, int sw, int sh, uint8_t *dy, int dstride, int dw, int dh,
                         const uint8_t *suv, uint8_t *duv);

#endif
