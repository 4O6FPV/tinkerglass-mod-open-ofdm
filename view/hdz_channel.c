/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Comb pilot channel estimation & interpolation (ported from fpvDROID native/dsp/hdz/channel.cpp). */
#include "hdz_channel.h"
#include <math.h>
#include <string.h>

typedef struct { float r, i; } turn_t;

static int dc_comb(float dc) {
    int n = (int)lroundf((dc + 444.0f) / 8.0f);
    return (n > 0 && n < 111 && fabsf((float)(-444 + 8 * n) - dc) <= 1.5f) ? n : -1;
}

static turn_t mean_turn(const float *ur, const float *ui) {
    float sr = 0.0f, si = 0.0f;
    for (int n = 0; n < 111; n++) {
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

static void unwrap_rot(float *ur, float *ui, turn_t t) {
    float pr = ur[0], pi = ui[0], sign = 1.0f;
    for (int n = 1; n < 112; n++) {
        float d = (ur[n] * pr + ui[n] * pi) * t.r + (ui[n] * pr - ur[n] * pi) * t.i;
        pr = ur[n]; pi = ui[n];
        if (d < 0.0f) sign = -sign;
        ur[n] *= sign;
        ui[n] *= sign;
    }
}

void hdz_channel_gain(const float *h2r, const float *h2i, const float *cnt,
                      float dc, hdz_band_t band,
                      float *amp, float *ur, float *ui,
                      float *g_re, float *g_im, float *a2) {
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

    int fill = dc_comb(dc);
    int along = (band == HDZ_BAND_NARROW);
    turn_t no_turn = { 1.0f, 0.0f };
    turn_t turn = (along || fill >= 0) ? mean_turn(ur, ui) : no_turn;
    if (fill >= 0) fill_from_neighbours(fill, turn, amp, ur, ui);
    amp[112] = amp[111];
    unwrap_rot(ur, ui, along ? turn : no_turn);

    float sum_a = 0.0f;
    for (int n = 16; n < 96; n++) sum_a += amp[n];
    const float mean_amp = sum_a / 80.0f;
    const float reg = (0.15f * mean_amp) * (0.15f * mean_amp) + 1e-30f;

    float sr[112], si[112];
    for (int n = 0; n < 111; n++) {
        sr[n] = ur[n + 1] * ur[n] + ui[n + 1] * ui[n];
        si[n] = ui[n + 1] * ur[n] - ur[n + 1] * ui[n];
    }
    sr[111] = 1.0f; si[111] = 0.0f;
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
}
