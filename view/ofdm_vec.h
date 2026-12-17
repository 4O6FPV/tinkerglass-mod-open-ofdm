/* SPDX-License-Identifier: GPL-2.0-or-later */
/* 4-lane float SIMD helper for OpenOFDM DSP (ported from fpvDROID/kepyur native/dsp/hdz/vec.h). */
#ifndef OFDM_VEC_H
#define OFDM_VEC_H

#include <string.h>

typedef float ofdm_f4 __attribute__((vector_size(16)));

static inline ofdm_f4 ofdm_load4(const float *p) {
    ofdm_f4 v;
    __builtin_memcpy(&v, p, sizeof v);
    return v;
}

static inline void ofdm_store4(float *p, ofdm_f4 v) {
    __builtin_memcpy(p, &v, sizeof v);
}

static inline float ofdm_sum4(ofdm_f4 v) {
    return (v[0] + v[2]) + (v[1] + v[3]);
}

#endif /* OFDM_VEC_H */
