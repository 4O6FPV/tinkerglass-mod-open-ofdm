/* SPDX-License-Identifier: GPL-2.0-or-later */
/* 1024-point radix-4 Stockham FFT on split real/imag arrays (ported from fpvDROID/kepyur). */
#ifndef OFDM_FFT_H
#define OFDM_FFT_H

void ofdm_fft_init(void);
void ofdm_fft1024(float *re, float *im, float *tr, float *ti);
#if defined(__aarch64__)
#include <arm_neon.h>
#define OFDM_FFT_H_SCALE 16.0f
/* the same transform in half precision (ARMv8.2 FP16): x in, y out, x unchanged */
void ofdm_fft1024_h(const float *xr, const float *xi, float *yr, float *yi);
/* native FP16 input/output variant: inputs pre-scaled by OFDM_FFT_H_SCALE, outputs remain scaled by OFDM_FFT_H_SCALE */
void ofdm_fft1024_h_f16(const float16_t *xr, const float16_t *xi, float16_t *yr, float16_t *yi);
#endif

#endif /* OFDM_FFT_H */
