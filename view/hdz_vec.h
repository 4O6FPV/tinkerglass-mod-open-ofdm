/* SPDX-License-Identifier: GPL-2.0-or-later */
/* 4-lane float SIMD helper for HDZero DSP (ported from fpvDROID/kepyur native/dsp/hdz/vec.h). */
#ifndef HDZ_VEC_H
#define HDZ_VEC_H

#include <string.h>

typedef float hdz_f4 __attribute__((vector_size(16)));

static inline hdz_f4 hdz_load4(const float *p) {
    hdz_f4 v;
    __builtin_memcpy(&v, p, sizeof v);
    return v;
}

static inline void hdz_store4(float *p, hdz_f4 v) {
    __builtin_memcpy(p, &v, sizeof v);
}

static inline float hdz_sum4(hdz_f4 v) {
    return (v[0] + v[2]) + (v[1] + v[3]);
}

#endif /* HDZ_VEC_H */
