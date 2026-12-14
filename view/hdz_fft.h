/* SPDX-License-Identifier: GPL-2.0-or-later */
/* 1024-point radix-4 Stockham FFT on split real/imag arrays (ported from fpvDROID/kepyur). */
#ifndef HDZ_FFT_H
#define HDZ_FFT_H

void hdz_fft_init(void);
void hdz_fft1024(float *re, float *im, float *tr, float *ti);
#if defined(__aarch64__)
/* the same transform in half precision (ARMv8.2 FP16): x in, y out, x unchanged */
void hdz_fft1024_h(const float *xr, const float *xi, float *yr, float *yi);
#endif

#endif /* HDZ_FFT_H */
