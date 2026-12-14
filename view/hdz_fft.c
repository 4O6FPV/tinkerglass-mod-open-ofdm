/* SPDX-License-Identifier: GPL-2.0-or-later */
/* 1024-point radix-4 Stockham FFT on split real/imag arrays (ported from fpvDROID/kepyur). */
#include "hdz_fft.h"
#include "hdz_vec.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define HDZ_FFT_N 1024

static float g_tw_r[3][256 + 64 + 16 + 4];
static float g_tw_i[3][256 + 64 + 16 + 4];
static int g_tw_ready = 0;

#if defined(__aarch64__)
#include <arm_neon.h>
static float16_t g_h_r[3][256 + 64 + 16 + 4];
static float16_t g_h_i[3][256 + 64 + 16 + 4];
static float16_t g_h4_r[3][256];
static float16_t g_h4_i[3][256];
#endif

void hdz_fft_init(void) {
    if (g_tw_ready) return;
    int at = 0;
    for (int n = HDZ_FFT_N; n >= 16; n /= 4) {
        for (int p = 0; p < n / 4; p++, at++) {
            for (int k = 0; k < 3; k++) {
                double a = -2.0 * M_PI * (k + 1) * p / n;
                g_tw_r[k][at] = (float)cos(a);
                g_tw_i[k][at] = (float)sin(a);
            }
        }
    }
#if defined(__aarch64__)
    for (int k = 0; k < 3; k++) {
        for (int i = 0; i < at; i++) { g_h_r[k][i] = (float16_t)g_tw_r[k][i]; g_h_i[k][i] = (float16_t)g_tw_i[k][i]; }
        for (int p = 0; p < 64; p++) {
            for (int q = 0; q < 4; q++) {
                g_h4_r[k][4 * p + q] = g_h_r[k][256 + p];
                g_h4_i[k][4 * p + q] = g_h_i[k][256 + p];
            }
        }
    }
#endif
    g_tw_ready = 1;
}

static inline void put4(float *y, hdz_f4 o0, hdz_f4 o1, hdz_f4 o2, hdz_f4 o3) {
    const hdz_f4 t0 = __builtin_shufflevector(o0, o1, 0, 4, 1, 5);
    const hdz_f4 t1 = __builtin_shufflevector(o2, o3, 0, 4, 1, 5);
    const hdz_f4 t2 = __builtin_shufflevector(o0, o1, 2, 6, 3, 7);
    const hdz_f4 t3 = __builtin_shufflevector(o2, o3, 2, 6, 3, 7);
    hdz_store4(y,      __builtin_shufflevector(t0, t1, 0, 1, 4, 5));
    hdz_store4(y + 4,  __builtin_shufflevector(t0, t1, 2, 3, 6, 7));
    hdz_store4(y + 8,  __builtin_shufflevector(t2, t3, 0, 1, 4, 5));
    hdz_store4(y + 12, __builtin_shufflevector(t2, t3, 2, 3, 6, 7));
}

static inline void pass_first(const float *restrict xr, const float *restrict xi,
                              float *restrict yr, float *restrict yi) {
    const int m = HDZ_FFT_N / 4;
    for (int p = 0; p < m; p += 4) {
        const hdz_f4 ar = hdz_load4(xr + p),         ai = hdz_load4(xi + p);
        const hdz_f4 br = hdz_load4(xr + p + m),     bi = hdz_load4(xi + p + m);
        const hdz_f4 cr = hdz_load4(xr + p + 2 * m), ci = hdz_load4(xi + p + 2 * m);
        const hdz_f4 dr = hdz_load4(xr + p + 3 * m), di = hdz_load4(xi + p + 3 * m);
        const hdz_f4 w1r = hdz_load4(&g_tw_r[0][p]), w1i = hdz_load4(&g_tw_i[0][p]);
        const hdz_f4 w2r = hdz_load4(&g_tw_r[1][p]), w2i = hdz_load4(&g_tw_i[1][p]);
        const hdz_f4 w3r = hdz_load4(&g_tw_r[2][p]), w3i = hdz_load4(&g_tw_i[2][p]);
        const hdz_f4 apcr = ar + cr, apci = ai + ci, amcr = ar - cr, amci = ai - ci;
        const hdz_f4 bpdr = br + dr, bpdi = bi + di, bmdr = br - dr, bmdi = bi - di;
        const hdz_f4 t1r = amcr + bmdi, t1i = amci - bmdr;
        const hdz_f4 t2r = apcr - bpdr, t2i = apci - bpdi;
        const hdz_f4 t3r = amcr - bmdi, t3i = amci + bmdr;
        put4(yr + 4 * p, apcr + bpdr, w1r * t1r - w1i * t1i, w2r * t2r - w2i * t2i, w3r * t3r - w3i * t3i);
        put4(yi + 4 * p, apci + bpdi, w1r * t1i + w1i * t1r, w2r * t2i + w2i * t2r, w3r * t3i + w3i * t3r);
    }
}

#define HDZ_PASS_FN(NAME, N_VAL, S_VAL)                                                                         \
static inline void NAME(const float *restrict xr, const float *restrict xi,                                     \
                        float *restrict yr, float *restrict yi, int tw) {                                       \
    const int m = (N_VAL) / 4;                                                                                  \
    for (int p = 0; p < m; p++) {                                                                               \
        const float w1r = g_tw_r[0][tw + p], w1i = g_tw_i[0][tw + p];                                           \
        const float w2r = g_tw_r[1][tw + p], w2i = g_tw_i[1][tw + p];                                           \
        const float w3r = g_tw_r[2][tw + p], w3i = g_tw_i[2][tw + p];                                           \
        for (int q = 0; q < (S_VAL); q += 4) {                                                                  \
            const int i = q + (S_VAL) * p, o = q + 4 * (S_VAL) * p;                                             \
            const hdz_f4 ar = hdz_load4(xr + i),             ai = hdz_load4(xi + i);                            \
            const hdz_f4 br = hdz_load4(xr + i + (S_VAL)*m), bi = hdz_load4(xi + i + (S_VAL)*m);                \
            const hdz_f4 cr = hdz_load4(xr + i + 2*(S_VAL)*m), ci = hdz_load4(xi + i + 2*(S_VAL)*m);            \
            const hdz_f4 dr = hdz_load4(xr + i + 3*(S_VAL)*m), di = hdz_load4(xi + i + 3*(S_VAL)*m);            \
            const hdz_f4 apcr = ar + cr, apci = ai + ci, amcr = ar - cr, amci = ai - ci;                        \
            const hdz_f4 bpdr = br + dr, bpdi = bi + di, bmdr = br - dr, bmdi = bi - di;                        \
            const hdz_f4 t1r = amcr + bmdi, t1i = amci - bmdr;                                                  \
            const hdz_f4 t2r = apcr - bpdr, t2i = apci - bpdi;                                                  \
            const hdz_f4 t3r = amcr - bmdi, t3i = amci + bmdr;                                                  \
            hdz_store4(yr + o, apcr + bpdr); hdz_store4(yi + o, apci + bpdi);                                   \
            if ((N_VAL) == 4) {                                                                                 \
                hdz_store4(yr + o + (S_VAL), t1r);     hdz_store4(yi + o + (S_VAL), t1i);                       \
                hdz_store4(yr + o + 2*(S_VAL), t2r);   hdz_store4(yi + o + 2*(S_VAL), t2i);                     \
                hdz_store4(yr + o + 3*(S_VAL), t3r);   hdz_store4(yi + o + 3*(S_VAL), t3i);                     \
            } else {                                                                                            \
                hdz_store4(yr + o + (S_VAL),   w1r*t1r - w1i*t1i); hdz_store4(yi + o + (S_VAL),   w1r*t1i + w1i*t1r); \
                hdz_store4(yr + o + 2*(S_VAL), w2r*t2r - w2i*t2i); hdz_store4(yi + o + 2*(S_VAL), w2r*t2i + w2i*t2r); \
                hdz_store4(yr + o + 3*(S_VAL), w3r*t3r - w3i*t3i); hdz_store4(yi + o + 3*(S_VAL), w3r*t3i + w3i*t3r); \
            }                                                                                                   \
        }                                                                                                       \
    }                                                                                                           \
}

HDZ_PASS_FN(pass_256_4, 256, 4)
HDZ_PASS_FN(pass_64_16, 64, 16)
HDZ_PASS_FN(pass_16_64, 16, 64)
HDZ_PASS_FN(pass_4_256, 4, 256)

void hdz_fft1024(float *re, float *im, float *tr, float *ti) {
    if (!g_tw_ready) hdz_fft_init();
    pass_first(re, im, tr, ti);
    pass_256_4(tr, ti, re, im, 256);
    pass_64_16(re, im, tr, ti, 256 + 64);
    pass_16_64(tr, ti, re, im, 256 + 64 + 16);
    pass_4_256(re, im, tr, ti, 0);
}

#if defined(__aarch64__)
/* The same FFT in half precision, 8 lanes to an instruction where floats get 4: on the goggles' A55 (ARMv8.2, FP16
 * arithmetic) it halves the FFT, which was half of the decoder's tracking thread (2026-12-12). Inputs are scaled
 * into half's range (outputs stay under 1024 times the largest input); its rounding, about -56 dB after the ten
 * butterfly levels, is far below the picture's own noise (-18 dB at best through the 4-bit link). */
#define FP16 __attribute__((target("fullfp16")))
#define H_SCALE HDZ_FFT_H_SCALE

typedef struct { float16x8_t r[4], i[4]; } h_quad_t;

FP16 static inline h_quad_t h_bfly(float16x8_t ar, float16x8_t ai, float16x8_t br, float16x8_t bi,
                                   float16x8_t cr, float16x8_t ci, float16x8_t dr, float16x8_t di) {
    const float16x8_t apcr = vaddq_f16(ar, cr), apci = vaddq_f16(ai, ci), amcr = vsubq_f16(ar, cr), amci = vsubq_f16(ai, ci);
    const float16x8_t bpdr = vaddq_f16(br, dr), bpdi = vaddq_f16(bi, di), bmdr = vsubq_f16(br, dr), bmdi = vsubq_f16(bi, di);
    h_quad_t o;
    o.r[0] = vaddq_f16(apcr, bpdr); o.i[0] = vaddq_f16(apci, bpdi);
    o.r[1] = vaddq_f16(amcr, bmdi); o.i[1] = vsubq_f16(amci, bmdr);
    o.r[2] = vsubq_f16(apcr, bpdr); o.i[2] = vsubq_f16(apci, bpdi);
    o.r[3] = vsubq_f16(amcr, bmdi); o.i[3] = vaddq_f16(amci, bmdr);
    return o;
}

/* o[k] *= w[k] for k = 1..3 */
FP16 static inline void h_twiddle(h_quad_t *o, const float16x8_t wr[3], const float16x8_t wi[3]) {
    for (int k = 1; k < 4; k++) {
        const float16x8_t r = o->r[k], i = o->i[k];
        o->r[k] = vfmsq_f16(vmulq_f16(wr[k - 1], r), wi[k - 1], i);
        o->i[k] = vfmaq_f16(vmulq_f16(wr[k - 1], i), wi[k - 1], r);
    }
}

FP16 static inline __attribute__((always_inline)) void h_pass_first(const float16_t *restrict xr, const float16_t *restrict xi,
                                                                   float16_t *restrict yr, float16_t *restrict yi) {
    const int m = HDZ_FFT_N / 4;
    for (int p = 0; p < m; p += 8) {
        h_quad_t o = h_bfly(vld1q_f16(xr + p), vld1q_f16(xi + p), vld1q_f16(xr + p + m), vld1q_f16(xi + p + m),
                            vld1q_f16(xr + p + 2 * m), vld1q_f16(xi + p + 2 * m),
                            vld1q_f16(xr + p + 3 * m), vld1q_f16(xi + p + 3 * m));
        float16x8_t wr[3], wi[3];
        for (int k = 0; k < 3; k++) { wr[k] = vld1q_f16(&g_h_r[k][p]); wi[k] = vld1q_f16(&g_h_i[k][p]); }
        h_twiddle(&o, wr, wi);
        float16x8x4_t vr = { { o.r[0], o.r[1], o.r[2], o.r[3] } }, vi = { { o.i[0], o.i[1], o.i[2], o.i[3] } };
        vst4q_f16(yr + 4 * p, vr);
        vst4q_f16(yi + 4 * p, vi);
    }
}

/* a pass with a stride of 4: two butterfly groups p, p + 1 in the two halves of the lanes */
FP16 static inline __attribute__((always_inline)) void h_pass_s4(const float16_t *restrict xr, const float16_t *restrict xi,
                                                                float16_t *restrict yr, float16_t *restrict yi) {
    const int S = 4, m = 256 / 4;
    for (int p = 0; p < m; p += 2) {
        const int i = S * p, st = S * m;
        h_quad_t o = h_bfly(vld1q_f16(xr + i), vld1q_f16(xi + i), vld1q_f16(xr + i + st), vld1q_f16(xi + i + st),
                            vld1q_f16(xr + i + 2 * st), vld1q_f16(xi + i + 2 * st),
                            vld1q_f16(xr + i + 3 * st), vld1q_f16(xi + i + 3 * st));
        float16x8_t wr[3], wi[3];
        for (int k = 0; k < 3; k++) {
            wr[k] = vld1q_f16(&g_h4_r[k][4 * p]);
            wi[k] = vld1q_f16(&g_h4_i[k][4 * p]);
        }
        h_twiddle(&o, wr, wi);
        for (int k = 0; k < 4; k++) {
            vst1_f16(yr + 4 * S * p + k * S, vget_low_f16(o.r[k]));
            vst1_f16(yi + 4 * S * p + k * S, vget_low_f16(o.i[k]));
            vst1_f16(yr + 4 * S * (p + 1) + k * S, vget_high_f16(o.r[k]));
            vst1_f16(yi + 4 * S * (p + 1) + k * S, vget_high_f16(o.i[k]));
        }
    }
}

/* a pass with a stride S of 8 or more (n = 1024 / S / ... as in HDZ_PASS_FN) */
FP16 static inline __attribute__((always_inline)) void h_pass(const float16_t *restrict xr, const float16_t *restrict xi,
                                                              float16_t *restrict yr, float16_t *restrict yi, int n, int S, int tw) {
    const int m = n / 4;
    for (int p = 0; p < m; p++) {
        float16x8_t wr[3], wi[3];
        for (int k = 0; k < 3; k++) {
            wr[k] = vdupq_n_f16(g_h_r[k][tw + p]);
            wi[k] = vdupq_n_f16(g_h_i[k][tw + p]);
        }
        for (int q = 0; q < S; q += 8) {
            const int i = q + S * p, o_ = q + 4 * S * p, st = S * m;
            h_quad_t o = h_bfly(vld1q_f16(xr + i), vld1q_f16(xi + i), vld1q_f16(xr + i + st), vld1q_f16(xi + i + st),
                                vld1q_f16(xr + i + 2 * st), vld1q_f16(xi + i + 2 * st),
                                vld1q_f16(xr + i + 3 * st), vld1q_f16(xi + i + 3 * st));
            h_twiddle(&o, wr, wi);
            for (int k = 0; k < 4; k++) {
                vst1q_f16(yr + o_ + k * S, o.r[k]);
                vst1q_f16(yi + o_ + k * S, o.i[k]);
            }
        }
    }
}

FP16 static inline __attribute__((always_inline)) void h_pass_last(const float16_t *restrict xr, const float16_t *restrict xi,
                                                                   float16_t *restrict yr, float16_t *restrict yi) {
    const int S = 256;
    for (int q = 0; q < S; q += 8) {
        h_quad_t o = h_bfly(vld1q_f16(xr + q), vld1q_f16(xi + q), vld1q_f16(xr + q + S), vld1q_f16(xi + q + S),
                            vld1q_f16(xr + q + 2 * S), vld1q_f16(xi + q + 2 * S),
                            vld1q_f16(xr + q + 3 * S), vld1q_f16(xi + q + 3 * S));
        for (int k = 0; k < 4; k++) {
            vst1q_f16(yr + q + k * S, o.r[k]);
            vst1q_f16(yi + q + k * S, o.i[k]);
        }
    }
}

FP16 void hdz_fft1024_h_f16(const float16_t *xr, const float16_t *xi, float16_t *yr, float16_t *yi) {
    if (!g_tw_ready) hdz_fft_init();
    float16_t ar[HDZ_FFT_N], ai[HDZ_FFT_N];
    h_pass_first(xr, xi, yr, yi);
    h_pass_s4(yr, yi, ar, ai);
    h_pass(ar, ai, yr, yi, 64, 16, 256 + 64);
    h_pass(yr, yi, ar, ai, 16, 64, 256 + 64 + 16);
    h_pass_last(ar, ai, yr, yi);
}

FP16 void hdz_fft1024_h(const float *xr, const float *xi, float *yr, float *yi) {
    if (!g_tw_ready) hdz_fft_init();
    float16_t ar[HDZ_FFT_N], ai[HDZ_FFT_N], br[HDZ_FFT_N], bi[HDZ_FFT_N];
    for (int i = 0; i < HDZ_FFT_N; i += 8) {
        vst1q_f16(ar + i, vcombine_f16(vcvt_f16_f32(vmulq_n_f32(vld1q_f32(xr + i), H_SCALE)),
                                       vcvt_f16_f32(vmulq_n_f32(vld1q_f32(xr + i + 4), H_SCALE))));
        vst1q_f16(ai + i, vcombine_f16(vcvt_f16_f32(vmulq_n_f32(vld1q_f32(xi + i), H_SCALE)),
                                       vcvt_f16_f32(vmulq_n_f32(vld1q_f32(xi + i + 4), H_SCALE))));
    }
    hdz_fft1024_h_f16(ar, ai, br, bi);
    for (int i = 0; i < HDZ_FFT_N; i += 8) {
        const float16x8_t r = vld1q_f16(br + i), q = vld1q_f16(bi + i);
        vst1q_f32(yr + i,     vmulq_n_f32(vcvt_f32_f16(vget_low_f16(r)), 1.0f / H_SCALE));
        vst1q_f32(yr + i + 4, vmulq_n_f32(vcvt_f32_f16(vget_high_f16(r)), 1.0f / H_SCALE));
        vst1q_f32(yi + i,     vmulq_n_f32(vcvt_f32_f16(vget_low_f16(q)), 1.0f / H_SCALE));
        vst1q_f32(yi + i + 4, vmulq_n_f32(vcvt_f32_f16(vget_high_f16(q)), 1.0f / H_SCALE));
    }
}
#endif
