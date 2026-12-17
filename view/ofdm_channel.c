/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Comb pilot channel estimation & interpolation (ported from fpvDROID native/dsp/hdz/channel.cpp). */
#include "ofdm_channel.h"
#include <math.h>
#include <string.h>
#if defined(__aarch64__)
#include <arm_neon.h>
#endif

typedef struct { float r, i; } turn_t;

static int dc_comb(float dc) {
    int n = (int)lroundf((dc + 444.0f) / 8.0f);
    return (n > 0 && n < 111 && fabsf((float)(-444 + 8 * n) - dc) <= 1.5f) ? n : -1;
}

static turn_t mean_turn(const float *ur, const float *ui) {
    float sr = 0.0f, si = 0.0f;
    for (int n = 16; n < 95; n++) {
        float ar = ur[n + 1] * ur[n] + ui[n + 1] * ui[n];
        float ai = ui[n + 1] * ur[n] - ur[n + 1] * ui[n];
        sr += ar * ar - ai * ai;
        si += 2.0f * ar * ai;
    }
    float m = sqrtf(sr * sr + si * si);
    float c = m > 0.0f ? sr / m : 1.0f;
    float p = (1.0f + c) * 0.5f, q = (1.0f - c) * 0.5f;
    turn_t t = { sqrtf(p > 0.0f ? p : 0.0f), copysignf(sqrtf(q > 0.0f ? q : 0.0f), si) };
    return t;
}

static void fill_from_neighbours(int n, turn_t t, float *amp, float *ur, float *ui) {
    int a = n - 1, b = n + 1;
    float tr = t.r, ti = t.i;
    float t2r = tr * tr - ti * ti, t2i = 2.0f * tr * ti;
    float dot = ur[b] * (ur[a] * t2r - ui[a] * t2i) + ui[b] * (ur[a] * t2i + ui[a] * t2r);
    float s = dot < 0.0f ? -1.0f : 1.0f;
    float rr = ur[a] * tr - ui[a] * ti + s * (ur[b] * tr + ui[b] * ti);
    float ri = ur[a] * ti + ui[a] * tr + s * (ui[b] * tr - ur[b] * ti);
    float m = sqrtf(rr * rr + ri * ri);
    if (m > 0.0f) { ur[n] = rr / m; ui[n] = ri / m; }
    amp[n] = (amp[a] + amp[b]) * 0.5f;
}

static void unwrap_half(float *ur, float *ui, int anchor, int lo, int hi, turn_t t) {
    float pr = ur[anchor], pi = ui[anchor], sign = 1.0f;
    for (int n = anchor - 1; n >= lo; n--) {
        float d = (ur[n] * pr + ui[n] * pi) * t.r - (ui[n] * pr - ur[n] * pi) * t.i;
        pr = ur[n]; pi = ui[n];
        if (d < 0.0f) sign = -sign;
        ur[n] *= sign;
        ui[n] *= sign;
    }
    pr = ur[anchor]; pi = ui[anchor]; sign = 1.0f;
    for (int n = anchor + 1; n <= hi; n++) {
        float d = (ur[n] * pr + ui[n] * pi) * t.r + (ui[n] * pr - ur[n] * pi) * t.i;
        pr = ur[n]; pi = ui[n];
        if (d < 0.0f) sign = -sign;
        ur[n] *= sign;
        ui[n] *= sign;
    }
}

static void unwrap_rot(float *ur, float *ui, turn_t t) {
    unwrap_half(ur, ui, 32, 0, 55, t);
    unwrap_half(ur, ui, 80, 56, 111, t);
}

#if defined(__aarch64__)
static inline float32x4_t neon_rcp1(float32x4_t x) {
    float32x4_t r = vrecpeq_f32(x);
    return vmulq_f32(r, vrecpsq_f32(x, r));
}
static inline float32x4_t neon_div1(float32x4_t a, float32x4_t b) {
    return vmulq_f32(a, neon_rcp1(b));
}
static inline float32x4_t neon_sqrt1(float32x4_t x) {
    const uint32x4_t nz = vcgtq_f32(x, vdupq_n_f32(0.0f));
    float32x4_t r = vrsqrteq_f32(x);
    r = vmulq_f32(r, vrsqrtsq_f32(vmulq_f32(x, r), r));
    return vreinterpretq_f32_u32(vandq_u32(vreinterpretq_u32_f32(vmulq_f32(x, r)), nz));
}
#endif

void ofdm_channel_gain(const float *h2r, const float *h2i, const float *cnt,
                      float dc, ofdm_band_t band, float noise_pw,
                      float *amp, float *ur, float *ui,
                      float *g_re, float *g_im, float *a2) {
#if defined(__aarch64__)
    const float32x4_t zero = vdupq_n_f32(0.0f), one = vdupq_n_f32(1.0f), half = vdupq_n_f32(0.5f);
    const uint32x4_t sgn_mask = vdupq_n_u32(0x80000000u);
    for (int n = 0; n < 112; n += 4) {
        const float32x4_t cv = vld1q_f32(cnt + n);
        const uint32x4_t pos = vcgtq_f32(cv, zero);
        const float32x4_t inv_c = neon_rcp1(vbslq_f32(pos, cv, one));
        const float32x4_t hrv = vld1q_f32(h2r + n), hiv = vld1q_f32(h2i + n);
        const float32x4_t hr = vbslq_f32(pos, vmulq_f32(hrv, inv_c), one);
        const float32x4_t hi = vbslq_f32(pos, vmulq_f32(hiv, inv_c), zero);
        const float32x4_t m2 = vfmaq_f32(vmulq_f32(hr, hr), hi, hi);
        const float32x4_t m = neon_sqrt1(m2);
        const float32x4_t c = vbslq_f32(vcgtq_f32(m, zero), neon_div1(hr, m), one);
        vst1q_f32(amp + n, neon_sqrt1(m));
        const float32x4_t p = vmaxq_f32(vmulq_f32(vaddq_f32(one, c), half), zero);
        const float32x4_t q = vmaxq_f32(vmulq_f32(vsubq_f32(one, c), half), zero);
        vst1q_f32(ur + n, neon_sqrt1(p));
        const uint32x4_t qsqrt = vreinterpretq_u32_f32(neon_sqrt1(q));
        vst1q_f32(ui + n, vreinterpretq_f32_u32(vorrq_u32(vbicq_u32(qsqrt, sgn_mask),
                                                          vandq_u32(vreinterpretq_u32_f32(hi), sgn_mask))));
    }
#else
    for (int n = 0; n < 112; n++) {
        float hr = cnt[n] > 0.0f ? h2r[n] / cnt[n] : 1.0f;
        float hi = cnt[n] > 0.0f ? h2i[n] / cnt[n] : 0.0f;
        float m = sqrtf(hr * hr + hi * hi);
        float c = m > 0.0f ? hr / m : 1.0f;
        amp[n] = sqrtf(m);
        float p = (1.0f + c) * 0.5f, q = (1.0f - c) * 0.5f;
        ur[n] = sqrtf(p > 0.0f ? p : 0.0f);
        ui[n] = copysignf(sqrtf(q > 0.0f ? q : 0.0f), hi);
    }
#endif

    (void)band;
    int fill = dc_comb(dc);
    turn_t turn = mean_turn(ur, ui);
    if (fill >= 0) fill_from_neighbours(fill, turn, amp, ur, ui);
    amp[112] = amp[111];
    unwrap_rot(ur, ui, turn);

    float sum_a = 0.0f;
    for (int n = 16; n < 96; n++) sum_a += amp[n];
    const float mean_amp = sum_a / 80.0f;
    const float reg_min = (0.025f * mean_amp) * (0.025f * mean_amp) + 1e-30f;
    const float reg_max = (0.15f * mean_amp) * (0.15f * mean_amp) + 1e-30f;
    float reg = (noise_pw > 0.0f) ? (0.5f * noise_pw) : reg_max;
    if (reg < reg_min) reg = reg_min;
    if (reg > reg_max) reg = reg_max;

    float sr[112], si[112];
    for (int n = 0; n < 111; n++) {
        sr[n] = ur[n + 1] * ur[n] + ui[n + 1] * ui[n];
        si[n] = ui[n + 1] * ur[n] - ur[n + 1] * ui[n];
    }
    sr[111] = 1.0f; si[111] = 0.0f;
#if defined(__aarch64__)
    for (int k = 0; k < 3; k++) {
        for (int n = 0; n < 112; n += 4) {
            const float32x4_t c = vld1q_f32(sr + n);
            const float32x4_t p = vmaxq_f32(vmulq_f32(vaddq_f32(one, c), half), zero);
            const float32x4_t q = vmaxq_f32(vmulq_f32(vsubq_f32(one, c), half), zero);
            vst1q_f32(sr + n, neon_sqrt1(p));
            const uint32x4_t qsqrt = vreinterpretq_u32_f32(neon_sqrt1(q));
            const uint32x4_t sisign = vandq_u32(vreinterpretq_u32_f32(vld1q_f32(si + n)), sgn_mask);
            vst1q_f32(si + n, vreinterpretq_f32_u32(vorrq_u32(vbicq_u32(qsqrt, sgn_mask), sisign)));
        }
    }

    const float32x4_t idx4 = { 0.0f, 1.0f, 2.0f, 3.0f }, reg_v = vdupq_n_f32(reg);
    for (int n = 0; n < 112; n++) {
        const float da = (amp[n + 1] - amp[n]) * 0.125f;
        const float s1r = sr[n], s1i = -si[n];
        const float s2r = s1r * s1r - s1i * s1i, s2i = 2.0f * s1r * s1i;
        const float s3r = s2r * s1r - s2i * s1i, s3i = s2r * s1i + s2i * s1r;
        const float s4r = s2r * s2r - s2i * s2i, s4i = 2.0f * s2r * s2i;
        const float u0r = ur[n], u0i = -ui[n];
        const float32x4_t kr = { 1.0f, s1r, s2r, s3r }, ki = { 0.0f, s1i, s2i, s3i };
        const float32x4_t pr = vfmsq_n_f32(vmulq_n_f32(kr, u0r), ki, u0i);
        const float32x4_t pi = vfmaq_n_f32(vmulq_n_f32(kr, u0i), ki, u0r);
        const float32x4_t qr = vfmsq_n_f32(vmulq_n_f32(pr, s4r), pi, s4i);
        const float32x4_t qi = vfmaq_n_f32(vmulq_n_f32(pr, s4i), pi, s4r);
        const float32x4_t a_lo = vfmaq_n_f32(vdupq_n_f32(amp[n]), idx4, da);
        const float32x4_t a_hi = vfmaq_n_f32(vdupq_n_f32(amp[n] + 4.0f * da), idx4, da);
        const float32x4_t inv_lo = neon_div1(a_lo, vfmaq_f32(reg_v, a_lo, a_lo));
        const float32x4_t inv_hi = neon_div1(a_hi, vfmaq_f32(reg_v, a_hi, a_hi));
        vst1q_f32(&g_re[8 * n],     vmulq_f32(pr, inv_lo));
        vst1q_f32(&g_re[8 * n + 4], vmulq_f32(qr, inv_hi));
        vst1q_f32(&g_im[8 * n],     vmulq_f32(pi, inv_lo));
        vst1q_f32(&g_im[8 * n + 4], vmulq_f32(qi, inv_hi));
        if (a2) {
            vst1q_f32(&a2[8 * n],     vmulq_f32(a_lo, a_lo));
            vst1q_f32(&a2[8 * n + 4], vmulq_f32(a_hi, a_hi));
        }
    }
#else
    for (int k = 0; k < 3; k++) {
        for (int n = 0; n < 112; n++) {
            float c = sr[n];
            float p = (1.0f + c) * 0.5f, q = (1.0f - c) * 0.5f;
            sr[n] = sqrtf(p > 0.0f ? p : 0.0f);
            si[n] = copysignf(sqrtf(q > 0.0f ? q : 0.0f), si[n]);
        }
    }

    float lo_r[448], lo_i[448], hi_r[448], hi_i[448];
    for (int n = 0; n < 112; n++) {
        float da = (amp[n + 1] - amp[n]) / 8.0f;
        float s1r = sr[n], s1i = -si[n];
        float s2r = s1r * s1r - s1i * s1i, s2i = 2.0f * s1r * s1i;
        float s4r = s2r * s2r - s2i * s2i, s4i = 2.0f * s2r * s2i;
        float pr = ur[n], pi = -ui[n];
        for (int i = 0; i < 4; i++) {
            float qr = pr * s4r - pi * s4i, qi = pr * s4i + pi * s4r;
            float a0   = amp[n] + da * (float)i;
            float a4   = amp[n] + da * (float)(i + 4);
            float inv  = a0 / (a0 * a0 + reg);
            float inv4 = a4 / (a4 * a4 + reg);
            lo_r[4 * n + i] = pr * inv;  lo_i[4 * n + i] = pi * inv;
            hi_r[4 * n + i] = qr * inv4; hi_i[4 * n + i] = qi * inv4;
            float t = pr * s1r - pi * s1i;
            pi = pr * s1i + pi * s1r;
            pr = t;
        }
    }
    for (int n = 0; n < 112; n++) {
        memcpy(&g_re[8 * n], &lo_r[4 * n], 4 * sizeof(float));
        memcpy(&g_re[8 * n + 4], &hi_r[4 * n], 4 * sizeof(float));
        memcpy(&g_im[8 * n], &lo_i[4 * n], 4 * sizeof(float));
        memcpy(&g_im[8 * n + 4], &hi_i[4 * n], 4 * sizeof(float));
    }
    if (a2) {
        for (int n = 0; n < 112; n++) {
            float da = (amp[n + 1] - amp[n]) / 8.0f;
            for (int i = 0; i < 8; i++) {
                float a = amp[n] + da * (float)i;
                a2[8 * n + i] = a * a;
            }
        }
    }
#endif
}
