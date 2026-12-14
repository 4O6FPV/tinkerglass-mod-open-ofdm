/* SPDX-License-Identifier: GPL-2.0-or-later */
/* 1024-point radix-4 Stockham FFT on split real/imag arrays (ported from fpvDROID/kepyur). */
#ifndef HDZ_FFT_H
#define HDZ_FFT_H

void hdz_fft_init(void);
void hdz_fft1024(float *re, float *im, float *tr, float *ti);
#if defined(__aarch64__)
#include <arm_neon.h>
#define HDZ_FFT_H_SCALE 16.0f
/* the same transform in half precision (ARMv8.2 FP16): x in, y out, x unchanged */
void hdz_fft1024_h(const float *xr, const float *xi, float *yr, float *yi);
/* native FP16 input/output variant: inputs pre-scaled by HDZ_FFT_H_SCALE, outputs remain scaled by HDZ_FFT_H_SCALE */
void hdz_fft1024_h_f16(const float16_t *xr, const float16_t *xi, float16_t *yr, float16_t *yi);
#endif

#endif /* HDZ_FFT_H */
