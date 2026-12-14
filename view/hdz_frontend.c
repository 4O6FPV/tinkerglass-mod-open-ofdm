/* SPDX-License-Identifier: GPL-2.0-or-later */
/* HDZero OFDM FrontEnd (ported from fpvDROID/kepyur native/dsp/hdz/frontend.cpp, mode.h, symbol_kind.h). */
#include "hdz_frontend.h"
#include "hdz_channel.h"
#include "hdz_fft.h"
#include "hdz_tables.h"
#include <math.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#if defined(__aarch64__)
#include <arm_neon.h>
/* NEON for the per-carrier loops: on the goggles' in-order A55 their compares were branches it mispredicted, about
 * 20 cycles a carrier, and the decoder could not keep up with 16k symbols a second (2026-12-12) */
static inline float32x4_t f_and(uint32x4_t m, float32x4_t v) {
    return vreinterpretq_f32_u32(vandq_u32(m, vreinterpretq_u32_f32(v)));
}
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define RING_SZ      (1u << 19)
#define RING_MASK    (RING_SZ - 1u)
#define ACQ_SYMS     200
/* cp_start's line: the prefix is the CP places that agree to half the samples' power; and the line of a try for a
 * lock that looks first (fe_acq_prefix), a fiftieth under it */
#define PREFIX_LINE  0.5
#define LOOK_LINE    0.49
#define SEARCH_SYMS  64
#define HOLD_SYMS    512
#define BACK_SAMPLES 8
#define NO_FRAME_SYM 12800u
#define FLY_MAX      30
#define UNREAD_LIM   8
#define UNREAD_EVERY 64
#define MOVES_UNREAD 3u
#define GAIN_EVERY   4
#define BAD_SYM      0.016f
#define KP_LOOP      0.1
#define KI_LOOP      0.0025
#define KF_LOOP      0.02

#define BIN(k)     ((k) + 513)
#define CARRIER(j) ((j) - 513)
#define B0         BIN(-444)
#define MID_BIN    BIN(0)
#define END_BIN    (B0 + HDZ_EQ_NB)

/* ---- Carrier layout ---- */
typedef struct {
    int      pil[24];
    int      comb[112];
    uint8_t  data[HDZ_N], scale[HDZ_N], all_data[HDZ_N], band[HDZ_N];
    float    scale_f[HDZ_N], all_data_f[HDZ_N];
    int      occupied[HDZ_N], n_occupied;
    int      hole[16], n_hole;
    int      n_scale, n_all_data;
    uint8_t  gx[4][HDZ_N];
    uint16_t cell[4][HDZ_N];
    int      n_cell[4];
} layout_t;

static layout_t g_lay;
static int      g_lay_ready = 0;

static void layout_init(void) {
    if (g_lay_ready) return;
    memset(&g_lay, 0, sizeof g_lay);
    for (int i = 0; i < 24; i++) g_lay.pil[i] = BIN(HDZ_PILOTS[i]);
    int n_comb = 0;
    for (int j = 0; j < HDZ_N; j++) {
        int k = CARRIER(j);
        int is_pil = 0;
        for (int i = 0; i < 24; i++) if (HDZ_PILOTS[i] == k) { is_pil = 1; break; }
        g_lay.band[j] = (abs(k) <= 444) ? 1 : 0;
        if (g_lay.band[j] && (((k % 8) + 8) % 8) == 4) g_lay.comb[n_comb++] = j;
        g_lay.data[j]  = (g_lay.band[j] && abs(k) >= 12 && !is_pil) ? 1 : 0;
        g_lay.scale[j] = (g_lay.data[j] && (((k % 8) + 8) % 8) != 4) ? 1 : 0;
        g_lay.all_data[j] = HDZ_DATA_CELL[0][j] & HDZ_DATA_CELL[1][j] & HDZ_DATA_CELL[2][j] & HDZ_DATA_CELL[3][j];
        if (g_lay.band[j] && !(k >= -8 && k <= 3)) g_lay.occupied[g_lay.n_occupied++] = k;
        g_lay.n_scale += g_lay.scale[j];
        g_lay.n_all_data += g_lay.all_data[j];
        g_lay.scale_f[j] = (float)g_lay.scale[j];
        g_lay.all_data_f[j] = (float)g_lay.all_data[j];
        if (k >= -8 && k <= 3 && k != 0) g_lay.hole[g_lay.n_hole++] = k;
    }
    for (int ph = 0; ph < 4; ph++) {
        for (int j = HDZ_N - 1; j >= 0; j--) {
            int fi = HDZ_XOR_PATTERN[ph][j] >> 2;
            int fq = HDZ_XOR_PATTERN[ph][j] & 3;
            g_lay.gx[ph][j] = (uint8_t)((fi >= 2) | ((fq >= 2) << 1)
                                        | ((fi == 0 || fi == 3) << 2)
                                        | ((fq == 0 || fq == 3) << 3));
            if (HDZ_DATA_CELL[ph][j] && g_lay.band[j])
                g_lay.cell[ph][g_lay.n_cell[ph]++] = (uint16_t)j;
        }
    }
    g_lay_ready = 1;
}

/* ---- Fast math helpers ---- */
static inline double wrap_d(double a) {
    return a - 2.0 * M_PI * floor((a + M_PI) / (2.0 * M_PI));
}

static inline float atan2_fast(float y, float x) {
    float ax = fabsf(x), ay = fabsf(y);
    float mn = ax < ay ? ax : ay, mx = ax > ay ? ax : ay;
    float t = mn / (mx + 1e-30f), u = t * t;
    float r = t * (0.999999328f + u * (-0.333263745f + u * (0.198798722f
                + u * (-0.134804056f + u * (0.0837415565f + u * (-0.0368986292f + u * 0.00782548295f))))));
    if (ay > ax) r = (float)(M_PI * 0.5) - r;
    if (x < 0.0f) r = (float)M_PI - r;
    return copysignf(r, y);
}

static inline float wrap_fast(float a) {
    return a - (float)(2.0 * M_PI) * (float)((int)(a * (float)(1.0 / (2.0 * M_PI)) + (a < 0.0f ? -0.5f : 0.5f)));
}

static inline void sincos_fast(float a, float *sn, float *cs) {
    float h = a * 0.5f, u = h * h;
    float sh = h * (0.999999996f + u * (-0.16666658f + u * (0.00833305062f
                + u * (-0.000198090464f + u * 2.60516628e-06f))));
    float ch = 0.999999953f + u * (-0.499999051f + u * (0.0416635789f
                + u * (-0.00138536669f + u * 2.31531742e-05f)));
    *sn = 2.0f * sh * ch;
    *cs = 1.0f - 2.0f * sh * sh;
}

#if !defined(__aarch64__)
static void turn_c(const float *restrict x, const float *restrict cr, const float *restrict ci,
                   float *restrict yr, float *restrict yi, int n, int conj) {
    if (!conj) {
        for (int i = 0; i < n; i++) {
            yr[i] = x[2 * i] * cr[i] - x[2 * i + 1] * ci[i];
            yi[i] = x[2 * i] * ci[i] + x[2 * i + 1] * cr[i];
        }
    } else {
        for (int i = 0; i < n; i++) {
            float xr = x[2 * i], xi = -x[2 * i + 1];
            yr[i] = xr * cr[i] - xi * ci[i];
            yi[i] = xr * ci[i] + xi * cr[i];
        }
    }
}

static void turn_to(const float *restrict xr, const float *restrict xi,
                    const float *restrict cr, const float *restrict ci,
                    float *restrict y, int n) {
    for (int i = 0; i < n; i++) {
        y[2 * i]     = xr[i] * cr[i] - xi[i] * ci[i];
        y[2 * i + 1] = xr[i] * ci[i] + xi[i] * cr[i];
    }
}
#endif

static float corr_add(const float *restrict x, const float *restrict y,
                      float *restrict fr, float *restrict fi, int n) {
    float pw = 0.0f;
    for (int i = 0; i < n; i++) {
        float xr = x[2 * i], xi = x[2 * i + 1], yr = y[2 * i], yi = y[2 * i + 1];
        fr[i] += xr * yr + xi * yi;
        fi[i] += xi * yr - xr * yi;
        pw += xr * xr + xi * xi;
    }
    return pw;
}

#if defined(__aarch64__)
/* exp(i(a + b k)) for k = 0..7 in two vectors and the turn to k + 8: the rotations below make their oscillator as
 * they go, where a separate pass of hdz_ramp wrote and read back 8 KB a symbol (on the goggles it cost the tracker
 * as much as the rotations themselves). Chains of 128 steps: a float error of about 1e-5, far below the signal's. */
typedef struct { float32x4_t r[2], i[2]; float wr, wi; } osc8_t;

static osc8_t osc8(double a, double b) {
    osc8_t o;
    float r[8], q[8];
    double cr = cos(a), ci = sin(a);
    const double wr = cos(b), wi = sin(b);
    for (int k = 0; k < 8; k++) {
        r[k] = (float)cr; q[k] = (float)ci;
        const double t = cr * wr - ci * wi;
        ci = cr * wi + ci * wr; cr = t;
    }
    const double w2r = wr * wr - wi * wi, w2i = 2.0 * wr * wi;
    const double w4r = w2r * w2r - w2i * w2i, w4i = 2.0 * w2r * w2i;
    o.wr = (float)(w4r * w4r - w4i * w4i); o.wi = (float)(2.0 * w4r * w4i);
    o.r[0] = vld1q_f32(r); o.r[1] = vld1q_f32(r + 4);
    o.i[0] = vld1q_f32(q); o.i[1] = vld1q_f32(q + 4);
    return o;
}

static inline void osc8_step(osc8_t *o) {
    for (int h = 0; h < 2; h++) {
        const float32x4_t r = o->r[h], q = o->i[h];
        o->r[h] = vfmsq_n_f32(vmulq_n_f32(r, o->wr), q, o->wi);
        o->i[h] = vfmaq_n_f32(vmulq_n_f32(r, o->wi), q, o->wr);
    }
}

/* y = x (interleaved, conjugated when conj) * exp(i(a + b k)), into split arrays */
static void turn_c_ramp(const float *restrict x, float *restrict yr, float *restrict yi, int n, int conj, double a, double b) {
    osc8_t o = osc8(a, b);
    const float32x4_t sg = vdupq_n_f32(conj ? -1.0f : 1.0f);
    int k = 0;
    for (; k + 8 <= n; k += 8, osc8_step(&o)) {
        for (int h = 0; h < 2; h++) {
            const float32x4x2_t v = vld2q_f32(x + 2 * (k + 4 * h));
            const float32x4_t p = v.val[0], q = vmulq_f32(v.val[1], sg);
            vst1q_f32(yr + k + 4 * h, vfmsq_f32(vmulq_f32(p, o.r[h]), q, o.i[h]));
            vst1q_f32(yi + k + 4 * h, vfmaq_f32(vmulq_f32(p, o.i[h]), q, o.r[h]));
        }
    }
    float cr[8], ci[8];
    vst1q_f32(cr, o.r[0]); vst1q_f32(cr + 4, o.r[1]); vst1q_f32(ci, o.i[0]); vst1q_f32(ci + 4, o.i[1]);
    for (int t = 0; k < n; k++, t++) {
        const float p = x[2 * k], q = conj ? -x[2 * k + 1] : x[2 * k + 1];
        yr[k] = p * cr[t] - q * ci[t];
        yi[k] = p * ci[t] + q * cr[t];
    }
}

/* y (interleaved) = x (split) * exp(i(a + b k)) */
static void turn_to_ramp(const float *restrict xr, const float *restrict xi, float *restrict y, int n, double a, double b) {
    osc8_t o = osc8(a, b);
    int k = 0;
    for (; k + 8 <= n; k += 8, osc8_step(&o)) {
        for (int h = 0; h < 2; h++) {
            const float32x4_t p = vld1q_f32(xr + k + 4 * h), q = vld1q_f32(xi + k + 4 * h);
            float32x4x2_t v;
            v.val[0] = vfmsq_f32(vmulq_f32(p, o.r[h]), q, o.i[h]);
            v.val[1] = vfmaq_f32(vmulq_f32(p, o.i[h]), q, o.r[h]);
            vst2q_f32(y + 2 * (k + 4 * h), v);
        }
    }
    float cr[8], ci[8];
    vst1q_f32(cr, o.r[0]); vst1q_f32(cr + 4, o.r[1]); vst1q_f32(ci, o.i[0]); vst1q_f32(ci + 4, o.i[1]);
    for (int t = 0; k < n; k++, t++) {
        y[2 * k]     = xr[k] * cr[t] - xi[k] * ci[t];
        y[2 * k + 1] = xr[k] * ci[t] + xi[k] * cr[t];
    }
}
#endif

/* ---- SymbolKinds ---- */
#define SK_WIN       128
#define SK_EVERY     8
#define SK_CLEAN     0.258f
#define SK_MIN       0.1f
#define SK_MAX       0.3f
#define SK_NOISE     0.42f
#define SK_LOUD      1.08f
#define SK_QUIET     0.14f
#define SK_AXES_QAM  (-0.15f)
#define SK_AXES_KIND 0.2f
#define SK_AXES_ON   0.45f
#define SK_AXES_EDGE 0.25f
#define SK_NEAR      0.06f
#define SK_LOUD_AXES 1.07f
#define SK_LOUDER    1.12f
#define SK_FAR       0.12f
#define SK_NONE      (~0ULL)

/* what the equalizer measures of every symbol; the share by its own power, which sk_picture_cells alone weighs, is
 * worked out only when it asks (fe_own_share) */
typedef struct { float inner, axes; } shares_t;
typedef struct { uint64_t sym; float power; } came_t;
typedef enum { PLACE_BEFORE = 0, PLACE_INSIDE = 1, PLACE_END = 2 } place_t;

typedef struct {
    float   share[SK_WIN];
    float   mid;
    int     since;
    came_t *came;
    size_t  came_n;
} sym_kinds_t;

static void sk_reset(sym_kinds_t *sk) {
    for (int i = 0; i < SK_WIN; i++) sk->share[i] = SK_CLEAN;
    sk->mid = SK_CLEAN;
    sk->since = 0;
    for (size_t i = 0; i < sk->came_n; i++) { sk->came[i].sym = SK_NONE; sk->came[i].power = 0.0f; }
}

static void sk_came(sym_kinds_t *sk, uint64_t sym, float power) {
    sk->came[sym % sk->came_n].sym = sym;
    sk->came[sym % sk->came_n].power = power;
}

static float sk_power(const sym_kinds_t *sk, uint64_t sym) {
    const came_t *c = &sk->came[sym % sk->came_n];
    return c->sym == sym ? c->power : -1.0f;
}

static float sk_line(const sym_kinds_t *sk) {
    float v = 1.5f * sk->mid - SK_CLEAN;
    if (v < SK_MIN) return SK_MIN;
    if (v > SK_MAX) return SK_MAX;
    return v;
}

static int cmp_float(const void *a, const void *b) {
    float fa = *(const float *)a, fb = *(const float *)b;
    return (fa > fb) - (fa < fb);
}

static int sk_picture(sym_kinds_t *sk, uint64_t s, shares_t c) {
    sk->share[s % SK_WIN] = c.inner;
    if (sk->since < SK_WIN) sk->since++;
    if (s % SK_EVERY == 0) {
        float w[SK_WIN];
        memcpy(w, sk->share, sizeof w);
        qsort(w, SK_WIN, sizeof(float), cmp_float);
        sk->mid = w[SK_WIN / 2];
    }
    return c.axes < SK_AXES_QAM || (c.axes <= SK_AXES_KIND && c.inner >= sk_line(sk));
}

static float sk_loudness(const sym_kinds_t *sk, uint64_t s) {
    if (s < 2) return -1.0f;
    float a[4] = { sk_power(sk, s - 2), sk_power(sk, s - 1), sk_power(sk, s + 1), sk_power(sk, s + 2) };
    qsort(a, 4, sizeof(float), cmp_float);
    float me = sk_power(sk, s), mid = 0.5f * (a[1] + a[2]);
    return (me < 0.0f || a[0] < 0.0f || !(mid > 0.0f)) ? -1.0f : (me / mid);
}

/* own(arg): the share by the symbol's own power. Only the two rules that weigh how far over the line the share is ask
 * for it (points on the axes of a symbol that is not loud: NEAR; a LOUDER symbol: FAR), so it is worked out for those
 * symbols alone (fpvDROID #89) */
static int sk_picture_cells(const sym_kinds_t *sk, uint64_t s, shares_t c, place_t at,
                            float (*own)(const void *), const void *arg) {
    if (c.axes < SK_AXES_QAM) return 1;
    if (at == PLACE_BEFORE && c.axes > SK_AXES_EDGE) return 0;
    float loud = sk_loudness(sk, s);
    const int on_axes = c.axes > SK_AXES_ON;
    if (on_axes && loud >= SK_LOUD_AXES) return 0;
    if (on_axes || loud >= SK_LOUDER) {
        const float o = own(arg), mn = c.inner < o ? c.inner : o;
        if (mn - sk_line(sk) < (on_axes ? SK_NEAR : SK_FAR)) return 0;
    }
    if (c.inner >= sk_line(sk)) return 1;
    if (at == PLACE_INSIDE && c.inner >= SK_MIN && loud >= 0.0f && loud < SK_LOUD) return 1;
    return 0;
}

static inline int sk_quiet(const sym_kinds_t *sk) { return sk->since == SK_WIN && sk_line(sk) < SK_QUIET; }
static inline int sk_neither(shares_t c) { return c.axes >= SK_AXES_QAM && c.axes <= SK_AXES_ON; }

/* ---- Mode tracking (ModeReader, ModeVote, VtxMode, PictureStart) ---- */
#define MR_SHORT_FROM 19
#define MR_SHORT_TO   26
#define MR_LONG_FROM  43
#define MR_LONG_TO    50
#define MODE_FIRST    3
#define MODE_CHANGE   60

typedef struct { int header_like, picture; } mode_reader_t;

static const hdz_mode_t *mr_symbol(mode_reader_t *mr, int s, int picture) {
    if (s >= MR_SHORT_FROM && s <= MR_SHORT_TO && !picture) mr->header_like++;
    if (s == MR_SHORT_TO && mr->header_like < 5) return &HDZ_MODE_720P60;
    if (s >= MR_LONG_FROM && s <= MR_LONG_TO && picture) mr->picture++;
    if (s == MR_LONG_TO && mr->header_like >= 5) return mr->picture >= 4 ? &HDZ_MODE_1080P30 : &HDZ_MODE_540P90CROP;
    return NULL;
}

static int mr_tells(const hdz_mode_t *m) {
    return m == &HDZ_MODE_720P60 || m == &HDZ_MODE_1080P30 || m == &HDZ_MODE_540P90CROP;
}

typedef struct {
    const hdz_mode_t *mode;
    int               settled;
    int               agree;
    int               other[HDZ_NUM_MODES];
} mode_vote_t;

static int mv_told(mode_vote_t *mv, const hdz_mode_t *m) {
    if (m == mv->mode) {
        for (int i = 0; i < HDZ_NUM_MODES; i++) if (mv->other[i] > 0) mv->other[i]--;
        if (!mv->settled && ++mv->agree >= MODE_FIRST) mv->settled = 1;
        return 0;
    }
    mv->agree = 0;
    int idx = 0;
    for (int i = 0; i < HDZ_NUM_MODES; i++) if (HDZ_MODES[i] == m) { idx = i; break; }
    if (++mv->other[idx] < (mv->settled ? MODE_CHANGE : MODE_FIRST)) return 0;
    mv->mode = m;
    mv->settled = 1;
    memset(mv->other, 0, sizeof mv->other);
    return 1;
}

typedef struct {
    mode_vote_t       vote;
    const hdz_mode_t *told;
    mode_reader_t     reader;
    const hdz_mode_t *said;
    int               agreed;
} vtx_mode_t;

static const hdz_mode_t *vm_mode(const vtx_mode_t *vm) { return vm->told ? vm->told : vm->vote.mode; }

static int vm_told(vtx_mode_t *vm, const hdz_mode_t *m) {
    int other = (m != vm_mode(vm));
    vm->told = m;
    if (other) vm->said = NULL;
    return other;
}

static int vm_frame_begins(vtx_mode_t *vm, int header_seen, uint64_t gap) {
    const hdz_mode_t *said = vm->said;
    vm->said = NULL;
    memset(&vm->reader, 0, sizeof vm->reader);
    if (!header_seen || !said || vm->told) return 0;
    uint64_t frame = (uint64_t)said->frame;
    return (gap == frame || gap == frame + 1) && mv_told(&vm->vote, said);
}

static int vm_symbol(vtx_mode_t *vm, int s, int picture) {
    const hdz_mode_t *said = mr_symbol(&vm->reader, s, picture);
    if (!said) return 1;
    vm->said = said;
    vm->agreed = (said == vm_mode(vm)) || (vm->told && !mr_tells(vm->told));
    return vm->agreed;
}

typedef struct {
    uint16_t began[64];
    int      learn, header;
    int      first, from, run;
    unsigned n;
} pic_start_t;

static void ps_mode(pic_start_t *ps, const hdz_mode_t *m) {
    memset(ps->began, 0, sizeof ps->began);
    ps->first = ps->from = m->picture_from;
    ps->learn = !m->measured;
    ps->n = 0;
}

static void ps_symbol(pic_start_t *ps, int s, int picture, int quiet) {
    if (ps->run >= 3) return;
    ps->run = picture ? ps->run + 1 : 0;
    if (ps->run == 3 && ps->header && quiet && ps->learn) {
        int at = s - 2 - ps->first;
        if (at < 0) at = 0;
        if (at > 63) at = 63;
        ps->began[at]++;
        if (++ps->n == 4096u) {
            ps->n = 0;
            for (int i = 0; i < 64; i++) { ps->began[i] /= 2; ps->n += ps->began[i]; }
        }
        if (ps->n < 256u) return;
        unsigned least = ps->n / 256u;
        if (least < 2u) least = 2u;
        int i = 0;
        while (i < 63 && ps->began[i] < least) i++;
        if (ps->n == 256u || ps->first + i < ps->from || ps->began[ps->from - ps->first] < least / 2u)
            ps->from = ps->first + i;
    }
}

static const hdz_status_mode_t *find_status_mode(uint8_t code) {
    for (size_t i = 0; i < sizeof(HDZ_STATUS_MODES) / sizeof(HDZ_STATUS_MODES[0]); i++)
        if (HDZ_STATUS_MODES[i].code == code) return &HDZ_STATUS_MODES[i];
    return NULL;
}

static int is_undecoded_mode(const hdz_osd_t *o) {
    if (!o->have_status) return 0;
    const hdz_status_mode_t *sm = find_status_mode(o->status[0]);
    if (!sm) return 0;
    for (int i = 0; i < HDZ_NUM_MODES; i++)
        if (strcmp(HDZ_MODES[i]->name, sm->name) == 0) return 0;
    return 1;
}

static const hdz_mode_t *told_mode_from_osd(const hdz_osd_t *o, hdz_band_t band) {
    if (!o->have_status || o->status_repeats < 2) return NULL;
    const hdz_status_mode_t *sm = find_status_mode(o->status[0]);
    if (!sm) return NULL;
    for (int i = 0; i < HDZ_NUM_MODES; i++)
        if (strcmp(HDZ_MODES[i]->name, sm->name) == 0 && HDZ_MODES[i]->band == band)
            return HDZ_MODES[i];
    return NULL;
}

/* ---- Frame timing math ---- */
typedef struct { int64_t n, longs; } frames_in_t;

static frames_in_t frames_in(const hdz_mode_t *m, uint64_t gap) {
    uint64_t cyc = (uint64_t)hdz_mode_cycle(m);
    int64_t n = (int64_t)((gap * (uint64_t)m->long_every + cyc / 2u) / cyc);
    frames_in_t r = { n, (int64_t)gap - n * m->frame };
    return r;
}

static int whole_frames_mode(const hdz_mode_t *m, uint64_t gap) {
    frames_in_t f = frames_in(m, gap);
    return f.n >= 1 && f.longs >= 0 && f.longs <= f.n / m->long_every + 1;
}

static int whole_frames_band(uint64_t gap, hdz_band_t band) {
    for (int i = 0; i < HDZ_NUM_MODES; i++)
        if (HDZ_MODES[i]->band == band && whole_frames_mode(HDZ_MODES[i], gap)) return 1;
    return 0;
}

static int late_header(const hdz_mode_t *m, uint64_t gap) {
    frames_in_t f = frames_in(m, gap);
    int64_t late = f.longs - (f.n / m->long_every + 1);
    return f.n >= 1 && late > 0 && late <= m->picture_from - 16;
}

/* ---- EqIn & FrontEnd struct ---- */
typedef struct {
    uint8_t  ph;
    uint64_t sym;
    float    h2r[HDZ_EQ_NC], h2i[HDZ_EQ_NC], cnt[HDZ_EQ_NC];
    hdz_cf_t band[HDZ_EQ_NB];
    float    dc;
    uint32_t epoch;    /* the tracker's resets so far: a slot from before the last one is not this symbol's past */
} eq_in_t;

/* cp_start's sums (fe_prefix_sums) */
#define PS_NONE (~(uint64_t)0)
typedef struct {
    float    re[HDZ_T], im[HDZ_T];
    double   power;
    int      syms;
    uint64_t at;       /* PS_NONE: no samples */
} prefix_sums_t;

/* Tracker -> equalizer, in order: a symbol (its slot in `own`) or a reset of the equalizer's state */
enum { EQ_SYM = 0, EQ_RESET = 1 };
typedef struct {
    uint8_t  kind, is_lock, is_moved;
    uint32_t move_n;
    uint64_t slot;
} eq_msg_t;
#define EQ_Q 16u

typedef struct {
    float scale[2];
    float err;
    shares_t shares;
    float t_own;      /* the inner points' bound by the symbol's own power (fe_own_share) */
} equalized_t;

struct hdz_frontend {
    hdz_band_t band;
    double     fs, sp, offset_hz;
    int        avg, look;

    hdz_resampler_t rs;
    hdz_cf_t  *rs_out;
    size_t     rs_out_cap;
    hdz_cf_t  *ring;
    uint64_t   ny, acq_from;

    int        locked, conj, acq_d;
    float      acq_cp, acq_hole, acq_pil;
    double     sym_t, drift, cfo, nco_phase, nco_at, last_c, last_w;
    int        have_ref, bad;
    hdz_cf_t   pref[24];
    uint64_t   sym_in;

    eq_in_t   *own;
    hdz_cf_t  *sq;
    uint8_t   *win_ph;
    float      ph_votes[4];
    double     h2_sum_r[112], h2_sum_i[112];
    int        h2_cnt[112];
    float      noise;

    hdz_cf_t   fft_buf[HDZ_N], eq[HDZ_N];
    float      fr[HDZ_N], fi[HDZ_N], tr[HDZ_N], ti[HDZ_N];
    float      cr[HDZ_N], ci[HDZ_N];
    double     pow_bins[HDZ_N];
    double     pow_avg;

    uint64_t   last_frame_sym, seen_frames;

    sym_kinds_t kinds;
    int         special_run;
    int         gain_ok, in_frame, have_start, rhythm, have_odd, frame_sched;
    uint64_t    frame_start, odd_start;
    vtx_mode_t  vtx_mode;
    pic_start_t picture;
    unsigned    cycle;
    int         fly, frame_syms, frame_bad, frame_noise;
    uint64_t    told_packets;

    float       g_amp[113], g_ur[112], g_ui[112], g_re[896], g_im[896];
    uint8_t    *cells;
    size_t      n_cells;
    hdz_datalink_t dl;

    uint64_t   frames, dropped, held;
    double     evm_acc;
    float      signal;
    const hdz_mode_t *shown_mode;

    int        unread;
    uint32_t   prefix_asks, asks_seen, moves, lock_moves, eq_move, moves_read;
    int        read_run;
    uint64_t   unread_from;
    prefix_sums_t kept;   /* fe_acq_prefix: the last try's second half, when it found no prefix */

    /* The equalizer (fe_equalize_in on) can run on a thread of its own: on the goggles' A55 tracker and equalizer
     * together needed two cores (2026-12-12). The tracker reads only prefix_asks, moves_read and frames of its
     * state, a few symbols late; `own` holds the symbols it still reads besides those in the queue. */
    size_t           n_own;
    uint64_t         prod;
    uint32_t         epoch;
    eq_msg_t         q[EQ_Q];
    uint64_t         q_head, q_tail;
    int              threaded, eq_stop, eq_waits, tr_waits;
    pthread_t        eq_th;
    pthread_mutex_t  q_mu;
    pthread_cond_t   q_cv;
    hdz_frame_cb_t   on_frame;
    void            *on_ctx;
};

static inline double fe_carrier_hz(const hdz_frontend_t *fe) {
    return fe->offset_hz + fe->cfo + fe->sp;
}

static void fe_fresh_symbols(hdz_frontend_t *fe) {
    fe->have_ref = 0;
    memset(fe->ph_votes, 0, sizeof fe->ph_votes);
    fe->bad = 0;
    fe->sym_in = fe->last_frame_sym = 0;
    fe->seen_frames = __atomic_load_n(&fe->frames, __ATOMIC_RELAXED);
    memset(fe->h2_sum_r, 0, sizeof fe->h2_sum_r);
    memset(fe->h2_sum_i, 0, sizeof fe->h2_sum_i);
    memset(fe->h2_cnt, 0, sizeof fe->h2_cnt);
}

static void fe_eq_reset(hdz_frontend_t *fe, int is_lock, int is_moved, uint32_t move_n) {
    if (!is_lock && fe->in_frame) fe->dropped++;
    fe->in_frame = 0;
    fe->special_run = 0;
    fe->unread = 0;
    fe->have_start = fe->have_odd = fe->rhythm = 0;
    fe->cycle = (1u << vm_mode(&fe->vtx_mode)->long_every) - 1u;
    fe->fly = 0;
    sk_reset(&fe->kinds);
    fe->vtx_mode.vote.agree = 0;
    fe->vtx_mode.said = NULL;
    fe->vtx_mode.agreed = 0;
    fe->gain_ok = 0;
    hdz_datalink_reset(&fe->dl);
    if (is_lock) fe->signal = 0.0f;
    fe->unread_from = is_moved ? 0u : (uint64_t)(ACQ_SYMS / 2);
    fe->eq_move = move_n;
    fe->read_run = 0;
}

static void fe_equalize_in(hdz_frontend_t *fe, uint64_t slot);

static void eq_run(hdz_frontend_t *fe, const eq_msg_t *m) {
    if (m->kind == EQ_RESET) fe_eq_reset(fe, m->is_lock, m->is_moved, m->move_n);
    else fe_equalize_in(fe, m->slot);
}

/* on the tracker's side: hand a message over, or run it here when there is no equalizer thread */
static void eq_send(hdz_frontend_t *fe, eq_msg_t m) {
    if (!fe->threaded) { eq_run(fe, &m); return; }
    if (fe->q_head - __atomic_load_n(&fe->q_tail, __ATOMIC_ACQUIRE) >= EQ_Q) {
        pthread_mutex_lock(&fe->q_mu);
        __atomic_store_n(&fe->tr_waits, 1, __ATOMIC_SEQ_CST);
        while (fe->q_head - __atomic_load_n(&fe->q_tail, __ATOMIC_SEQ_CST) >= EQ_Q) pthread_cond_wait(&fe->q_cv, &fe->q_mu);
        __atomic_store_n(&fe->tr_waits, 0, __ATOMIC_RELAXED);
        pthread_mutex_unlock(&fe->q_mu);
    }
    fe->q[fe->q_head % EQ_Q] = m;
    __atomic_store_n(&fe->q_head, fe->q_head + 1, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&fe->eq_waits, __ATOMIC_SEQ_CST)) {
        pthread_mutex_lock(&fe->q_mu);
        pthread_cond_broadcast(&fe->q_cv);
        pthread_mutex_unlock(&fe->q_mu);
    }
}

static void eq_reset(hdz_frontend_t *fe, int is_lock, int is_moved, uint32_t move_n) {
    fe->epoch++;
    eq_msg_t m = { EQ_RESET, (uint8_t)is_lock, (uint8_t)is_moved, move_n, 0 };
    eq_send(fe, m);
}

static void *eq_thread(void *arg) {
    hdz_frontend_t *fe = (hdz_frontend_t *)arg;
    for (;;) {
        uint64_t t = fe->q_tail;
        if (t == __atomic_load_n(&fe->q_head, __ATOMIC_ACQUIRE)) {
            pthread_mutex_lock(&fe->q_mu);
            __atomic_store_n(&fe->eq_waits, 1, __ATOMIC_SEQ_CST);
            while (t == __atomic_load_n(&fe->q_head, __ATOMIC_SEQ_CST) && !fe->eq_stop) pthread_cond_wait(&fe->q_cv, &fe->q_mu);
            __atomic_store_n(&fe->eq_waits, 0, __ATOMIC_RELAXED);
            const int stop = fe->eq_stop && t == __atomic_load_n(&fe->q_head, __ATOMIC_SEQ_CST);
            pthread_mutex_unlock(&fe->q_mu);
            if (stop) break;
            continue;
        }
        eq_run(fe, &fe->q[t % EQ_Q]);
        __atomic_store_n(&fe->q_tail, t + 1, __ATOMIC_SEQ_CST);
        if (__atomic_load_n(&fe->tr_waits, __ATOMIC_SEQ_CST)) {
            pthread_mutex_lock(&fe->q_mu);
            pthread_cond_broadcast(&fe->q_cv);
            pthread_mutex_unlock(&fe->q_mu);
        }
    }
    return NULL;
}

static void fe_unlock(hdz_frontend_t *fe) {
    eq_reset(fe, 0, 0, 0);
    fe->locked = 0;
    fe->acq_from = fe->sym_t > 0.0 ? (uint64_t)fe->sym_t : 0u;
}

/* ofdm.cp_start's sums of `syms` symbols of samples from `at` on: per place in the symbol period, every sample against
 * the one N later, and the samples' power */
static void fe_prefix_sums(const hdz_frontend_t *fe, uint64_t at, int syms, prefix_sums_t *ps) {
    memset(ps->re, 0, sizeof ps->re);
    memset(ps->im, 0, sizeof ps->im);
    ps->power = 0.0;
    ps->syms = syms;
    ps->at = at;
    for (int s = 0; s < syms; s++) {
        for (int n = 0; n < HDZ_T;) {
            uint64_t i = (at + (uint64_t)s * HDZ_T + (uint64_t)n) & RING_MASK;
            uint64_t j = (i + HDZ_N) & RING_MASK;
            uint64_t mx = i > j ? i : j;
            uint64_t rem = RING_SZ - mx;
            int len = (int)((uint64_t)(HDZ_T - n) < rem ? (uint64_t)(HDZ_T - n) : rem);
            ps->power += corr_add((const float *)&fe->ring[i], (const float *)&fe->ring[j], ps->re + n, ps->im + n, len);
            n += len;
        }
    }
}

/* with the sums of the symbols after these: the sums of both */
static void ps_add(prefix_sums_t *ps, const prefix_sums_t *next) {
    for (int n = 0; n < HDZ_T; n++) { ps->re[n] += next->re[n]; ps->im[n] += next->im[n]; }
    ps->power += next->power;
    ps->syms += next->syms;
}

/* ofdm.cp_start's search: the place from which the CP places agree best; false when under `line` of the power */
static int ps_search(const prefix_sums_t *ps, double line, int *best_i, double *best_wr, double *best_wi, float *out_ratio) {
    const double power = ps->power / ((double)ps->syms * HDZ_T);
    double wr = 0.0, wi = 0.0, bwr = 0.0, bwi = 0.0, bmag2 = -1.0;
    int bi = 0;
    for (int m = 0; m < HDZ_CP; m++) { wr += ps->re[m]; wi += ps->im[m]; }
    for (int i = 0; i < HDZ_T; i++) {
        double m2 = wr * wr + wi * wi;
        if (m2 > bmag2) { bmag2 = m2; bwr = wr; bwi = wi; bi = i; }
        int j = (i + HDZ_CP) % HDZ_T;
        wr += (double)ps->re[j] - (double)ps->re[i];
        wi += (double)ps->im[j] - (double)ps->im[i];
    }
    *best_i = bi; *best_wr = bwr; *best_wi = bwi;
    double ratio = sqrt(bmag2) / ((double)HDZ_CP * (double)ps->syms * power + 1e-30);
    if (out_ratio) *out_ratio = (float)ratio;
    return ratio >= line;
}

static int fe_cp_start(const hdz_frontend_t *fe, uint64_t a, int syms,
                       int *best_i, double *best_wr, double *best_wi, float *out_ratio) {
    prefix_sums_t ps;
    fe_prefix_sums(fe, a, syms, &ps);
    return ps_search(&ps, PREFIX_LINE, best_i, best_wr, best_wi, out_ratio);
}

/* cp_start over acquire's 200 symbols at `a` (fpvDROID #90). With no signal the tries come 100 symbols apart, so
 * cp_start summed every sample twice; on the goggles that search kept the tracking thread busy, reading the ring
 * back from memory. A try that finds no prefix keeps its second half's sums, and the next try, whose first half that
 * is, sums its own second half alone and looks first, at LOOK_LINE: the two sums differ by rounding alone (0.65 % of
 * the line at the very most), so where cp_start would find the prefix the look does, and cp_start is then asked as
 * always: every lock is the one it was. */
static int fe_acq_prefix(hdz_frontend_t *fe, uint64_t a, int *best_i, double *best_wr, double *best_wi, float *out_ratio) {
    const uint64_t second = a + (uint64_t)(ACQ_SYMS / 2) * HDZ_T;
    if (fe->kept.at == a) {
        prefix_sums_t both = fe->kept;
        fe_prefix_sums(fe, second, ACQ_SYMS / 2, &fe->kept);
        ps_add(&both, &fe->kept);
        int at;
        double wr, wi;
        if (!ps_search(&both, LOOK_LINE, &at, &wr, &wi, out_ratio)) return 0;
    }
    if (fe_cp_start(fe, a, ACQ_SYMS, best_i, best_wr, best_wi, out_ratio)) {
        fe->kept.at = PS_NONE;
        return 1;
    }
    if (fe->kept.at != second) fe_prefix_sums(fe, second, ACQ_SYMS / 2, &fe->kept);
    return 0;
}

static double fe_fft_symbol(hdz_frontend_t *fe, double start) {
    double w = start + HDZ_CP - BACK_SAMPLES;
    uint64_t i = (uint64_t)floor(w);
    double frac = w - (double)i;
    fe->nco_phase = wrap_d(fe->nco_phase + 2.0 * M_PI * fe->cfo * ((double)i - fe->nco_at) / fe->fs);
    fe->nco_at = (double)i;
    uint64_t at0 = i & RING_MASK;
#if !defined(__aarch64__)
    hdz_ramp(fe->cr, fe->ci, HDZ_N, -fe->nco_phase, -2.0 * M_PI * fe->cfo / fe->fs);
#endif
    const hdz_cf_t *x = &fe->ring[at0];
    if (at0 + HDZ_N > RING_SZ) {
        size_t first = (size_t)(RING_SZ - at0);
        memcpy(fe->fft_buf, &fe->ring[at0], first * sizeof(hdz_cf_t));
        memcpy(fe->fft_buf + first, fe->ring, (HDZ_N - first) * sizeof(hdz_cf_t));
        x = fe->fft_buf;
    }
#if defined(__aarch64__)
    turn_c_ramp((const float *)x, fe->fr, fe->fi, HDZ_N, fe->conj, -fe->nco_phase, -2.0 * M_PI * fe->cfo / fe->fs);
#else
    turn_c((const float *)x, fe->cr, fe->ci, fe->fr, fe->fi, HDZ_N, fe->conj);
#endif
#if defined(__aarch64__)
    hdz_fft1024_h(fe->fr, fe->fi, fe->tr, fe->ti);
#else
    hdz_fft1024(fe->fr, fe->fi, fe->tr, fe->ti);
#endif
    return 2.0 * M_PI * (frac - BACK_SAMPLES) / HDZ_N;
}

static int fe_acquire(hdz_frontend_t *fe) {
    uint64_t need = (uint64_t)ACQ_SYMS * HDZ_T + HDZ_N + HDZ_CP;
    if (fe->ny > RING_SZ / 2 && fe->acq_from < fe->ny - RING_SZ / 2)
        fe->acq_from = fe->ny - RING_SZ / 2;
    if (fe->ny < fe->acq_from + need) return 0;

    uint64_t a = fe->acq_from;
    int best_i = 0;
    double bwr = 0.0, bwi = 0.0;
    float cp_ratio = 0.0f;
    if (!fe_acq_prefix(fe, a, &best_i, &bwr, &bwi, &cp_ratio)) {
        fe->acq_cp = cp_ratio;
        fe->acq_from += (uint64_t)(ACQ_SYMS / 2) * HDZ_T;
        return 0;
    }
    fe->acq_cp = cp_ratio;
    double fine = -atan2(bwi, bwr) / (2.0 * M_PI) * fe->fs / HDZ_N;
    memset(fe->pow_bins, 0, sizeof fe->pow_bins);
    float prev_r[HDZ_N], prev_i[HDZ_N];
    double coh_r[HDZ_N], coh_i[HDZ_N];
    memset(coh_r, 0, sizeof coh_r);
    memset(coh_i, 0, sizeof coh_i);

    double cfo_before = fe->cfo;
    int conj_before = fe->conj;
    fe->cfo = fine; fe->conj = 0; fe->nco_at = (double)a; fe->nco_phase = 0.0;
    for (int s = 0; s < SEARCH_SYMS; s++) {
        fe_fft_symbol(fe, (double)(a + (uint64_t)best_i + (uint64_t)s * HDZ_T));
        for (int n = 0; n < HDZ_N; n++) {
            double tr = fe->tr[n], ti = fe->ti[n];
            fe->pow_bins[n] += tr * tr + ti * ti;
            if (s > 0) {
                coh_r[n] += tr * prev_r[n] + ti * prev_i[n];
                coh_i[n] += ti * prev_r[n] - tr * prev_i[n];
            }
            prev_r[n] = (float)tr;
            prev_i[n] = (float)ti;
        }
    }
    fe->cfo = cfo_before;
    fe->conj = conj_before;

    /* Search integer bin offset d in [-8..+8] for BOTH normal (c=0) and mirrored/conjugated (c=1)
     * spectrum using both the asymmetric DC hole and the 24 asymmetric continual pilots' symbol-to-symbol
     * coherence (PDF Section 6). */
    int best_d = 0, best_conj = 0;
    double best_score = -1e300, best_hr = 1.0, best_pil = 0.0;
    for (int c = 0; c < 2; c++) {
        for (int d = -8; d <= 8; d++) {
            double o = 0.0, h = 0.0, pc = 0.0;
            for (int i = 0; i < g_lay.n_occupied; i++) {
                int idx = c ? (-(g_lay.occupied[i] + 1) + d) : (g_lay.occupied[i] + 1 + d);
                o += fe->pow_bins[idx & (HDZ_N - 1)];
            }
            for (int i = 0; i < g_lay.n_hole; i++) {
                int idx = c ? (-(g_lay.hole[i] + 1) + d) : (g_lay.hole[i] + 1 + d);
                h += fe->pow_bins[idx & (HDZ_N - 1)];
            }
            for (int i = 0; i < 24; i++) {
                int idx = (c ? (-(HDZ_PILOTS[i] + 1) + d) : (HDZ_PILOTS[i] + 1 + d)) & (HDZ_N - 1);
                pc += hypot(coh_r[idx], coh_i[idx]) / (fe->pow_bins[idx] + 1e-30);
            }
            o /= g_lay.n_occupied;
            h /= g_lay.n_hole;
            pc /= 24.0;
            double hr = h / (o + 1e-30);
            double score = pc + 0.5 * (1.0 - hr);
            if (score > best_score) {
                best_score = score; best_d = d; best_conj = c; best_hr = hr; best_pil = pc;
            }
        }
    }
    fe->acq_hole = (float)best_hr;
    fe->acq_pil  = (float)best_pil;
    fe->acq_d    = best_d;
    if (!(best_hr < 0.25 || (best_pil >= 0.45 && best_hr < 0.45))) {
        fe->acq_from += (uint64_t)(ACQ_SYMS / 2) * HDZ_T;
        return 0;
    }
    fe->locked = 1;
    fe->conj = best_conj;
    fe->cfo = best_conj ? (-fine - best_d * fe->sp) : (fine + best_d * fe->sp);
    fe->sym_t = (double)(a + (uint64_t)best_i);
    fe->drift = 0.0;
    fe->nco_at = (double)a;
    fe->nco_phase = 0.0;
    fe_fresh_symbols(fe);
    fe->noise = -1.0f;
    fe->lock_moves = fe->moves;
    eq_reset(fe, 1, 0, 0);
    return 1;
}

static equalized_t fe_equalize_symbol(hdz_frontend_t *fe, uint64_t s, const hdz_cf_t *band,
                                      const float *h2r, const float *h2i, const float *cnt, float dc) {
    int fresh = !fe->gain_ok || (s % GAIN_EVERY == 0);
    fe->gain_ok = 1;
    if (fresh) {
        hdz_channel_gain(h2r, h2i, cnt, dc, fe->band,
                         fe->g_amp, fe->g_ur, fe->g_ui, fe->g_re, fe->g_im, NULL);
        float p = 0.0f;
        for (int n = 0; n < 112; n++) p += fe->g_amp[n] * fe->g_amp[n];
        p /= 112.0f;
        fe->signal = fe->signal <= 0.0f ? p : fe->signal + (p - fe->signal) * (1.0f / 64.0f);
    }

    float pw = 0.0f;
    const float *x = (const float *)band;
    float *o = (float *)&fe->eq[B0];
    const float *sf = &g_lay.scale_f[B0];
    int j = 0;
#if defined(__aarch64__)
    {
        float32x4_t pwv = vdupq_n_f32(0.0f);
        for (; j + 4 <= HDZ_EQ_NB; j += 4) {
            const float32x4x2_t v = vld2q_f32(x + 2 * j);
            const float32x4_t gr = vld1q_f32(fe->g_re + j), gi = vld1q_f32(fe->g_im + j);
            float32x4x2_t e;
            e.val[0] = vfmsq_f32(vmulq_f32(v.val[0], gr), v.val[1], gi);
            e.val[1] = vfmaq_f32(vmulq_f32(v.val[0], gi), v.val[1], gr);
            vst2q_f32(o + 2 * j, e);
            pwv = vfmaq_f32(pwv, vld1q_f32(sf + j), vfmaq_f32(vmulq_f32(e.val[0], e.val[0]), e.val[1], e.val[1]));
        }
        pw = vaddvq_f32(pwv);
    }
#endif
    for (; j < HDZ_EQ_NB; j++) {
        float a = x[2 * j], b = x[2 * j + 1];
        float re = a * fe->g_re[j] - b * fe->g_im[j];
        float im = a * fe->g_im[j] + b * fe->g_re[j];
        o[2 * j] = re; o[2 * j + 1] = im;
        pw += sf[j] * (re * re + im * im);
    }

    int dl_n = (-12 + 444) / 8;
    float inv_dl = 1.0f / (fe->g_amp[dl_n] + 1e-30f);
    float hr = fe->g_ur[dl_n] * inv_dl, hi = -fe->g_ui[dl_n] * inv_dl;
    hdz_cf_t dl[3];
    for (int i = 0; i < 3; i++) {
        hdz_cf_t v = band[BIN(-9 - i) - B0];
        dl[i].re = v.re * hr - v.im * hi;
        dl[i].im = v.re * hi + v.im * hr;
    }

    pw /= (float)g_lay.n_scale;
    fe->pow_avg = (s == 0) ? (double)pw : fe->pow_avg + ((double)pw - fe->pow_avg) / 64.0;

    float sc[2];
    float inv_rms = (float)(1.0 / sqrt(fe->pow_avg + 1e-30));
    for (int half = 0; half < 2; half++) {
        int vote = 0;
        for (int i = half * 12; i < half * 12 + 12; i++)
            vote += HDZ_PILOT_SIGNS[i] * (fe->eq[g_lay.pil[i]].re > 0.0f ? 1 : -1);
        sc[half] = (vote < 0 ? -1.0f : 1.0f) * inv_rms;
    }

    hdz_cf_t dlc[3];
    for (int i = 0; i < 3; i++) { dlc[i].re = dl[i].re * sc[0]; dlc[i].im = dl[i].im * sc[0]; }
    hdz_datalink_push(&fe->dl, dlc);

    /* the inner points, re and im in (-0.67, 0.67], are the larger of |re| and |im| up to 0.67 but for a part at -0.67
     * itself: the same count from what `axes` needs anyway */
    float innerf = 0.0f, err = 0.0f, axesf = 0.0f;
    float t_own = 0.67f * sqrtf((float)(pw / (fe->pow_avg + 1e-30)));
    const float *z = (const float *)fe->eq;
    for (int half = 0; half < 2; half++) {
        float k = sc[half];
        int j0 = half ? MID_BIN : B0, j1 = half ? END_BIN : MID_BIN;
        int j = j0;
#if defined(__aarch64__)
        {
            const float32x4_t K = vdupq_n_f32(k), P = vdupq_n_f32(0.67f), N = vdupq_n_f32(-0.67f);
            const float32x4_t HI = vdupq_n_f32(0.894f), LO = vdupq_n_f32(0.447f);
            float32x4_t a_in = vdupq_n_f32(0.0f), a_ax = a_in, a_err = a_in;
            for (; j + 4 <= j1; j += 4) {
                const float32x4x2_t v = vld2q_f32(z + 2 * j);
                const float32x4_t re = vmulq_f32(v.val[0], K), im = vmulq_f32(v.val[1], K);
                const float32x4_t m = vld1q_f32(&g_lay.all_data_f[j]);
                const float32x4_t ar = vabsq_f32(re), ai = vabsq_f32(im);
                const float32x4_t hv = vmaxq_f32(ar, ai), lv = vminq_f32(ar, ai);
                const uint32x4_t in = vbicq_u32(vcleq_f32(hv, P), vceqq_f32(vminq_f32(re, im), N));
                a_in = vaddq_f32(a_in, f_and(in, m));
                a_ax = vaddq_f32(a_ax, f_and(vcltq_f32(lv, vmulq_n_f32(hv, 0.41421356f)), m));
                const float32x4_t er = vsubq_f32(ar, vbslq_f32(vcgtq_f32(ar, P), HI, LO));
                const float32x4_t ei = vsubq_f32(ai, vbslq_f32(vcgtq_f32(ai, P), HI, LO));
                a_err = vfmaq_f32(a_err, m, vfmaq_f32(vmulq_f32(er, er), ei, ei));
            }
            innerf += vaddvq_f32(a_in); axesf += vaddvq_f32(a_ax); err += vaddvq_f32(a_err);
        }
#endif
        for (; j < j1; j++) {
            float re = z[2 * j] * k, im = z[2 * j + 1] * k;
            float m = g_lay.all_data_f[j];
            float ar = fabsf(re), ai = fabsf(im);
            float hi_v = ar > ai ? ar : ai, lo_v = ar < ai ? ar : ai;
            if (hi_v <= 0.67f && (re < im ? re : im) != -0.67f) innerf += m;
            if (lo_v < 0.41421356f * hi_v) axesf += m;
            float er = ar - (ar > 0.67f ? 0.894f : 0.447f);
            float ei = ai - (ai > 0.67f ? 0.894f : 0.447f);
            err += m * (er * er + ei * ei);
        }
    }
    float nf = (float)g_lay.n_all_data;
    equalized_t res = { { sc[0], sc[1] }, err, { innerf / nf, 2.0f * axesf / nf - 1.0f }, t_own };
    return res;
}

/* The share of the cells every phase carries on the inner points by the symbol's own power, of the symbol
 * fe_equalize_symbol has just left in fe->eq (sk_picture_cells' own(), for few symbols) */
typedef struct { const hdz_frontend_t *fe; const equalized_t *e; } own_arg_t;

static float fe_own_share(const void *arg) {
    const own_arg_t *oa = (const own_arg_t *)arg;
    const float *z = (const float *)oa->fe->eq;
    int n = 0;
    for (int half = 0; half < 2; half++) {
        const float k = oa->e->scale[half];
        for (int j = half ? MID_BIN : B0; j < (half ? END_BIN : MID_BIN); j++) {
            const float ar = fabsf(z[2 * j] * k), ai = fabsf(z[2 * j + 1] * k);
            n += ((ar > ai ? ar : ai) <= oa->e->t_own) & g_lay.all_data[j];
        }
    }
    return (float)n / (float)g_lay.n_all_data;
}

static void fe_mode_changed(hdz_frontend_t *fe) {
    const hdz_mode_t *m = vm_mode(&fe->vtx_mode);
    fe->cycle = (1u << m->long_every) - 1u;
    fe->shown_mode = m;
    ps_mode(&fe->picture, m);
}

static void fe_take_cells(hdz_frontend_t *fe, int ph, const float scale[2]) {
    const float *z = (const float *)fe->eq;
    uint8_t c[HDZ_N];
    const uint8_t *gx = g_lay.gx[ph];
    for (int half = 0; half < 2; half++) {
        float k = scale[half];
        int j0 = half ? MID_BIN : B0, j1 = half ? END_BIN : MID_BIN;
        int j = j0;
#if defined(__aarch64__)
        {
            const float32x4_t K = vdupq_n_f32(k), P = vdupq_n_f32(0.67f), N = vdupq_n_f32(-0.67f), Z = vdupq_n_f32(0.0f);
            for (; j + 4 <= j1; j += 4) {
                const float32x4x2_t v = vld2q_f32(z + 2 * j);
                const float32x4_t re = vmulq_f32(v.val[0], K), im = vmulq_f32(v.val[1], K);
                uint32x4_t code = vandq_u32(vcgtq_f32(re, Z), vdupq_n_u32(1));
                code = vorrq_u32(code, vandq_u32(vcgtq_f32(im, Z), vdupq_n_u32(2)));
                code = vorrq_u32(code, vandq_u32(vorrq_u32(vcleq_f32(re, N), vcgtq_f32(re, P)), vdupq_n_u32(4)));
                code = vorrq_u32(code, vandq_u32(vorrq_u32(vcleq_f32(im, N), vcgtq_f32(im, P)), vdupq_n_u32(8)));
                const uint16x4_t c16 = vmovn_u32(code);
                uint32_t w = vget_lane_u32(vreinterpret_u32_u8(vmovn_u16(vcombine_u16(c16, c16))), 0), g;
                memcpy(&g, &gx[j], 4);
                w ^= g;
                memcpy(&c[j], &w, 4);
            }
        }
#endif
        for (; j < j1; j++) {
            float re = z[2 * j] * k, im = z[2 * j + 1] * k;
            c[j] = (uint8_t)((re > 0.0f) | ((im > 0.0f) << 1)
                             | (((re <= -0.67f) | (re > 0.67f)) << 2)
                             | (((im <= -0.67f) | (im > 0.67f)) << 3)) ^ gx[j];
        }
    }
    const uint16_t *at = g_lay.cell[ph];
    size_t max_stream = hdz_mode_stream(vm_mode(&fe->vtx_mode));
    size_t avail = max_stream > fe->n_cells ? max_stream - fe->n_cells : 0;
    size_t n = (size_t)g_lay.n_cell[ph] < avail ? (size_t)g_lay.n_cell[ph] : avail;
    uint8_t *restrict dst = fe->cells + fe->n_cells;   /* a local: byte stores through fe made it reload fe->cells */
    for (size_t i = 0; i < n; i++) dst[i] = c[at[i]];
    fe->n_cells += n;
}

static void fe_start_frame(hdz_frontend_t *fe, uint64_t s, int picture) {
    fe->special_run = picture ? 0 : fe->special_run + 1;
    const hdz_mode_t *m = vm_mode(&fe->vtx_mode);
    int le = m->long_every, cyc = hdz_mode_cycle(m);
    uint64_t start = s >= 15 ? s - 15 : 0;
    uint64_t gap = fe->have_start ? start - fe->frame_start : 0;
    int seen = (fe->special_run == 13 && s >= 15);
    int long_hdr = (fe->vtx_mode.said == m && m->picture_from > MR_SHORT_TO);
    uint64_t own_span = long_hdr ? (uint64_t)(m->frame - (m->picture_from - 16)) : (uint64_t)HDZ_HEADER_SPAN;
    if (seen && fe->have_start && gap < own_span) {
        if (gap == 1 && fe->in_frame && fe->frame_sched) { fe->frame_sched = 0; fe->fly = 0; }
        return;
    }
    int fits = whole_frames_band(gap, fe->band);
    int moved = 0;
    if (seen && fe->rhythm && !fits && gap < 64ULL * (uint64_t)cyc) {
        if (late_header(m, gap)) {
            seen = 0;
        } else {
            seen = moved = (fe->have_odd && whole_frames_band(start - fe->odd_start, fe->band));
            fe->have_odd = 1; fe->odd_start = start;
        }
    }
    int known = (fe->cycle & (fe->cycle - 1u)) == 0u;
    int due = !seen && known && fe->vtx_mode.agreed && fe->fly < FLY_MAX
              && s == fe->frame_start + (uint64_t)m->frame + (uint64_t)(fe->cycle == (1u << (le - 1))) + 15u;
    if (!seen && !due) return;

    if (vm_frame_begins(&fe->vtx_mode, seen, gap)) {
        fe_mode_changed(fe);
    } else {
        frames_in_t fi = frames_in(m, gap);
        unsigned next = 0;
        for (int c = 0; c < le; c++)
            if (((fe->cycle >> c) & 1u) && (c + fi.n) / le == fi.longs)
                next |= 1u << ((c + fi.n) % le);
        fe->cycle = (fe->have_start && gap < 64ULL * (uint64_t)cyc && next) ? next : ((1u << le) - 1u);
    }
    fe->have_odd = 0;
    if (!due) fe->rhythm = fits || moved;
    fe->fly = due ? fe->fly + 1 : 0;
    fe->frame_sched = due;
    fe->frame_syms = fe->frame_bad = fe->frame_noise = 0;
    fe->picture.run = 0;
    fe->picture.header = seen;
    if (fe->in_frame) fe->dropped++;
    fe->in_frame = 1;
    fe->have_start = 1;
    fe->frame_start = start;
    fe->n_cells = 0;
}

static void fe_equalize_in(hdz_frontend_t *fe, uint64_t slot) {
    const eq_in_t *in = &fe->own[slot % fe->n_own];
    hdz_frame_cb_t on_frame = fe->on_frame;
    void *ctx = fe->on_ctx;
    float bp = 0.0f;
    for (int j = 0; j < HDZ_EQ_NB; j++) bp += in->band[j].re * in->band[j].re + in->band[j].im * in->band[j].im;
    sk_came(&fe->kinds, in->sym, bp);
    if (in->sym < (uint64_t)fe->look) return;
    uint64_t s = in->sym - (uint64_t)fe->look;
    const eq_in_t *then = &fe->own[(slot - (uint64_t)fe->look) % fe->n_own];
    if (then->sym != s || then->epoch != in->epoch) return;
    {   /* the next symbol to equalize was stored `look` symbols ago and has left the cache since: fetch it now, while
         * this one and the next FFT run (on the goggles the equalizer otherwise waited on memory) */
        const char *nx = (const char *)&fe->own[(slot + 1u - (uint64_t)fe->look) % fe->n_own];
        for (size_t o = 0; o < sizeof(eq_in_t); o += 64) __builtin_prefetch(nx + o);
    }

    equalized_t e = fe_equalize_symbol(fe, s, then->band, in->h2r, in->h2i, in->cnt, in->dc);

    int unread = sk_neither(e.shares);
    fe->unread = (s >= fe->unread_from && unread) ? fe->unread + 1 : 0;
    if (fe->unread % UNREAD_EVERY == UNREAD_LIM) __atomic_fetch_add(&fe->prefix_asks, 1u, __ATOMIC_RELAXED);
    if (fe->eq_move) {
        fe->read_run = unread ? 0 : fe->read_run + 1;
        if (fe->read_run == UNREAD_LIM) { __atomic_store_n(&fe->moves_read, fe->eq_move, __ATOMIC_RELAXED); fe->eq_move = 0; }
    }

    int picture = sk_picture(&fe->kinds, s, e.shares);
    if (picture) {
        double err = (double)e.err / (double)g_lay.n_all_data;
        fe->evm_acc = fe->evm_acc >= 0.0 ? fe->evm_acc + (err - fe->evm_acc) / 256.0 : err;
    }

    fe_start_frame(fe, s, picture);
    if (fe->in_frame && !fe->frame_sched && !vm_symbol(&fe->vtx_mode, (int)(s - fe->frame_start), picture)) {
        fe->in_frame = 0; fe->dropped++;
    }

    const hdz_mode_t *m = vm_mode(&fe->vtx_mode);
    int deliver = 0;
    if (fe->in_frame && s >= fe->frame_start + (uint64_t)m->picture_from) {
        int noise = e.shares.inner > SK_NOISE;
        fe->frame_syms++;
        if (e.err > BAD_SYM * (float)g_lay.n_all_data) fe->frame_bad++;
        if (noise) fe->frame_noise++;
        ps_symbol(&fe->picture, (int)(s - fe->frame_start), picture, sk_quiet(&fe->kinds));
        place_t at = (fe->picture.run < 3) ? PLACE_BEFORE
                   : (s + 2 < fe->frame_start + (uint64_t)m->frame) ? PLACE_INSIDE : PLACE_END;
        if (s >= fe->frame_start + (uint64_t)fe->picture.from && sk_picture_cells(&fe->kinds, s, e.shares, at, fe_own_share, &(own_arg_t){ fe, &e }))
            fe_take_cells(fe, in->ph, e.scale);

        if (fe->n_cells >= hdz_mode_stream(m) || s == fe->frame_start + (uint64_t)m->frame + HDZ_TAIL_END + 1u) {
            fe->in_frame = 0;
            if ((fe->frame_sched && 2 * fe->frame_bad > fe->frame_syms) || 2 * fe->frame_noise > fe->frame_syms) {
                fe->dropped++;
            } else {
                __atomic_store_n(&fe->frames, fe->frames + 1u, __ATOMIC_RELAXED);
                deliver = 1;
            }
        }
    }

    if (fe->dl.osd.packets != fe->told_packets) {
        fe->told_packets = fe->dl.osd.packets;
        const hdz_mode_t *tm = told_mode_from_osd(&fe->dl.osd, fe->band);
        if (tm && vm_told(&fe->vtx_mode, tm)) {
            if (fe->in_frame) { fe->in_frame = 0; fe->dropped++; }
            fe_mode_changed(fe);
            return;
        }
    }

    if (deliver) {
        if (!is_undecoded_mode(&fe->dl.osd)) {
            if (on_frame) on_frame(ctx, fe->cells, fe->n_cells, m);
        } else {
            fe->held++;
        }
    }
}

static void fe_track(hdz_frontend_t *fe) {
    while (fe->locked) {
        double w = fe->sym_t + HDZ_CP - BACK_SAMPLES;
        if ((double)fe->ny < w + HDZ_N + 1.0) return;

        hdz_cf_t *sq = &fe->sq[(size_t)(fe->sym_in % (uint64_t)fe->avg) * 28u];
        if (fe->sym_in >= (uint64_t)fe->avg) {
            int ph = fe->win_ph[fe->sym_in % (uint64_t)fe->avg];
            for (int n = ph; n < 112; n += 4) {
                fe->h2_sum_r[n] -= sq[n / 4].re;
                fe->h2_sum_i[n] -= sq[n / 4].im;
                fe->h2_cnt[n]--;
            }
        }

        double wph = fe_fft_symbol(fe, fe->sym_t);

        float mg[24], phi[24];
        if (!fe->have_ref) {
            for (int i = 0; i < 24; i++) {
                int j = g_lay.pil[i], f = (j + HDZ_N / 2) & (HDZ_N - 1);
                float a = (float)(wph * (j - HDZ_N / 2));
                float cs = cosf(a), sn = sinf(a);
                fe->pref[i].re = fe->tr[f] * cs - fe->ti[f] * sn;
                fe->pref[i].im = fe->tr[f] * sn + fe->ti[f] * cs;
            }
            fe->have_ref = 1;
        }
        for (int i = 0; i < 24; i++) {
            int j = g_lay.pil[i], f = (j + HDZ_N / 2) & (HDZ_N - 1);
            float pr = fe->pref[i].re, pi = fe->pref[i].im;
            float zr = fe->tr[f] * pr + fe->ti[f] * pi;
            float zi = fe->ti[f] * pr - fe->tr[f] * pi;
            float pp = pr * pr + pi * pi;
            mg[i] = sqrtf(zr * zr + zi * zi) / (pp + 1e-30f);
            phi[i] = atan2_fast(zi, zr) + (float)wph * (float)(j - HDZ_N / 2);
        }
        float num = 0.0f;
        for (int i = 0; i < 23; i++) num += wrap_fast(phi[i + 1] - phi[i]);
        float g0 = num / (float)(HDZ_PILOTS[23] - HDZ_PILOTS[0]);
        float sre = 0.0f, sim = 0.0f, mag = 0.0f;
        for (int i = 0; i < 24; i++) {
            float sn, cs;
            phi[i] = wrap_fast(phi[i] - g0 * (float)HDZ_PILOTS[i]);
            sincos_fast(phi[i], &sn, &cs);
            sre += mg[i] * cs; sim += mg[i] * sn; mag += mg[i];
        }
        float c0 = atan2_fast(sim, sre);
        float coherence = sqrtf(sre * sre + sim * sim) / (mag + 1e-30f);
        float sk = 0.0f, sa = 0.0f, skk = 0.0f, ska = 0.0f;
        for (int i = 0; i < 24; i++) {
            float k = (float)HDZ_PILOTS[i], an = wrap_fast(phi[i] - c0);
            sk += k; sa += an; skk += k * k; ska += k * an;
        }
        float g1 = (24.0f * ska - sk * sa) / (24.0f * skk - sk * sk);
        float c1 = (sa - g1 * sk) / 24.0f;
        double c = (double)c0 + (double)c1;
        double g = (double)g0 + (double)g1;

        int good = (coherence >= 0.5f), was_good = (fe->bad == 0);
        fe->bad = good ? 0 : fe->bad + 1;
        uint32_t asks = __atomic_load_n(&fe->prefix_asks, __ATOMIC_RELAXED);
        int pilots_ask = (fe->bad >= 8 && fe->bad % 64 == 8);
        int eq_asks = (asks != fe->asks_seen && fe->sym_in >= 8);
        fe->asks_seen = asks;
        if (pilots_ask || eq_asks) {
            int at = 0; double bwr = 0.0, bwi = 0.0;
            uint64_t base = fe->sym_t >= 8.0 * HDZ_T ? (uint64_t)fe->sym_t - 8u * HDZ_T : 0u;
            if (fe_cp_start(fe, base, 8, &at, &bwr, &bwi, NULL)) {
                int move = (at <= HDZ_T / 2) ? at : (at - HDZ_T);
                if (abs(move) > (pilots_ask ? 8 : HDZ_CP)) {
                    const uint32_t mr = __atomic_load_n(&fe->moves_read, __ATOMIC_RELAXED);
                    uint32_t ref_m = fe->lock_moves > mr ? fe->lock_moves : mr;
                    if (fe->moves - ref_m < MOVES_UNREAD) {
                        fe->sym_t = floor(fe->sym_t) + (double)move;
                        fe_fresh_symbols(fe);
                        eq_reset(fe, 0, 1, ++fe->moves);
                        continue;
                    }
                    fe_unlock(fe);
                    return;
                }
                if (pilots_ask) fe->have_ref = 0;
            }
        }
        if (fe->bad >= HOLD_SYMS) { fe_unlock(fe); return; }

        const uint64_t slot = fe->prod++;
        eq_in_t *in = &fe->own[slot % fe->n_own];
        in->sym = fe->sym_in;
        in->epoch = fe->epoch;
        {
            int lo = HDZ_N / 2 - B0;
            double B = wph - g;
            double A = -wph * (HDZ_N / 2) - c - g * CARRIER(0);
            float *o = (float *)in->band;
#if defined(__aarch64__)
            turn_to_ramp(&fe->tr[HDZ_N - lo], &fe->ti[HDZ_N - lo], o, lo, A + B * B0, B);
            turn_to_ramp(fe->tr, fe->ti, o + 2 * lo, HDZ_EQ_NB - lo, A + B * (B0 + lo), B);
#else
            hdz_ramp(fe->cr, fe->ci, HDZ_EQ_NB, A + B * B0, B);
            turn_to(&fe->tr[HDZ_N - lo], &fe->ti[HDZ_N - lo], fe->cr, fe->ci, o, lo);
            turn_to(fe->tr, fe->ti, &fe->cr[lo], &fe->ci[lo], o + 2 * lo, HDZ_EQ_NB - lo);
#endif
        }
        if (good) {
            for (int i = 0; i < 24; i++) {
                hdz_cf_t v = in->band[g_lay.pil[i] - B0];
                fe->pref[i].re += (v.re - fe->pref[i].re) * (1.0f / 64.0f);
                fe->pref[i].im += (v.im - fe->pref[i].im) * (1.0f / 64.0f);
            }
        }
        {
            float pw = 0.0f;
            for (int i = 0; i < g_lay.n_hole; i++) {
                hdz_cf_t v = in->band[BIN(g_lay.hole[i]) - B0];
                pw += v.re * v.re + v.im * v.im;
            }
            pw /= (float)g_lay.n_hole;
            fe->noise = fe->noise < 0.0f ? pw : fe->noise + (pw - fe->noise) * (1.0f / 64.0f);
        }

        if (fe->sym_in > 0 && good && was_good)
            fe->cfo += KF_LOOP * wrap_d(c - fe->last_c - 2.0 * M_PI * (w - fe->last_w) / HDZ_N) / (2.0 * M_PI) * fe->fs / HDZ_T;
        if (good) { fe->last_c = c; fe->last_w = w; }

        double delta = good ? g * HDZ_N / (2.0 * M_PI) : 0.0;
        fe->drift -= KI_LOOP * delta;
        fe->sym_t += HDZ_T + fe->drift - KP_LOOP * delta;

        int ask = (fe->sym_in < 64u || fe->sym_in % 8u == 0u);
        int meas = 0;
        float best = -1.0f;
        for (int b = 0; ask && b < 4; b++) {
            float pw[28], med = 0.0f;
            for (int n = 0; n < 28; n++) {
                hdz_cf_t v = in->band[g_lay.comb[b + 4 * n] - B0];
                pw[n] = v.re * v.re + v.im * v.im;
            }
            for (int i = 0; i < 28; i++) {
                int rank = 0;
                for (int j = 0; j < 28; j++) if (pw[j] < pw[i]) rank++;
                if (rank == 13 || rank == 14) med += pw[i];
            }
            if (med > best) { best = med; meas = b; }
        }
        int off = (int)(((uint64_t)meas + fe->sym_in) % 4u);
        if (good && ask)
            for (int o = 0; o < 4; o++) fe->ph_votes[o] = fe->ph_votes[o] * 0.98f + (o == off ? 1.0f : 0.0f);
        int best_off = 0;
        for (int o = 1; o < 4; o++) if (fe->ph_votes[o] > fe->ph_votes[best_off]) best_off = o;
        int ph = (((best_off - (int)(fe->sym_in % 4u)) % 4) + 4) % 4;
        fe->win_ph[fe->sym_in % (uint64_t)fe->avg] = (uint8_t)ph;
        for (int n = ph; n < 112; n += 4) {
            hdz_cf_t v = in->band[g_lay.comb[n] - B0];
            hdz_cf_t sqv = { v.re * v.re - v.im * v.im, 2.0f * v.re * v.im };
            sq[n / 4] = sqv;
            fe->h2_sum_r[n] += sqv.re;
            fe->h2_sum_i[n] += sqv.im;
            fe->h2_cnt[n]++;
        }
        fe->sym_in++;

        uint64_t out = 0;
        if (fe->sym_in > (uint64_t)fe->look) {
            out = fe->sym_in - (uint64_t)fe->look;
            in->ph = fe->win_ph[(out - 1u) % (uint64_t)fe->avg];
            in->dc = (float)(-fe_carrier_hz(fe) / fe->sp);
            for (int n = 0; n < 112; n++) {
                in->h2r[n] = (float)fe->h2_sum_r[n];
                in->h2i[n] = (float)fe->h2_sum_i[n];
                in->cnt[n] = (float)fe->h2_cnt[n];
            }
        }
        eq_msg_t msg = { EQ_SYM, 0, 0, 0, slot };
        eq_send(fe, msg);

        const uint64_t frames = __atomic_load_n(&fe->frames, __ATOMIC_RELAXED);
        if (frames != fe->seen_frames) {
            fe->seen_frames = frames;
            fe->last_frame_sym = out ? out - 1u : 0u;
        }
        if (out > fe->last_frame_sym + NO_FRAME_SYM) {
            fe_unlock(fe);
            return;
        }
    }
}

hdz_frontend_t *hdz_frontend_create(uint32_t in_hz, double offset_hz, int avg_cycles, hdz_band_t band) {
    layout_init();
    hdz_fft_init();
    hdz_frontend_t *fe = (hdz_frontend_t *)calloc(1, sizeof *fe);
    if (!fe) return NULL;
    pthread_mutex_init(&fe->q_mu, NULL);
    pthread_cond_init(&fe->q_cv, NULL);
    fe->band = band;
    fe->fs = (double)hdz_band_msps(band) * 1e6;
    fe->sp = fe->fs / HDZ_N;
    fe->offset_hz = offset_hz;
    fe->avg = 4 * (avg_cycles < 1 ? 1 : avg_cycles);
    fe->look = fe->avg / 2 - 1;
    fe->evm_acc = -1.0;
    fe->kept.at = PS_NONE;

    if (hdz_resampler_init(&fe->rs, in_hz, offset_hz, band) < 0) { free(fe); return NULL; }
    fe->rs_out_cap = hdz_resampler_capacity(&fe->rs, 4096);
    fe->rs_out     = (hdz_cf_t *)malloc(fe->rs_out_cap * sizeof(hdz_cf_t));
    fe->ring       = (hdz_cf_t *)calloc(RING_SZ, sizeof(hdz_cf_t));
    fe->n_own      = (size_t)fe->look + 1u + EQ_Q;
    fe->own        = (eq_in_t *)calloc(fe->n_own, sizeof(eq_in_t));
    fe->sq         = (hdz_cf_t *)calloc((size_t)fe->avg * 28u, sizeof(hdz_cf_t));
    fe->win_ph     = (uint8_t *)calloc((size_t)fe->avg, 1);
    fe->kinds.came_n = (size_t)fe->look + 3u;
    fe->kinds.came = (came_t *)calloc(fe->kinds.came_n, sizeof(came_t));
    fe->cells      = (uint8_t *)malloc(HDZ_MAX_STREAM);
    if (!fe->rs_out || !fe->ring || !fe->own || !fe->sq || !fe->win_ph || !fe->kinds.came || !fe->cells) {
        hdz_frontend_destroy(fe);
        return NULL;
    }

    fe->vtx_mode.vote.mode = &HDZ_MODE_720P60;
    fe->vtx_mode.told = (band == HDZ_BAND_NARROW) ? &HDZ_MODE_540P60 : NULL;
    fe->shown_mode = vm_mode(&fe->vtx_mode);
    ps_mode(&fe->picture, fe->shown_mode);
    fe->cycle = (1u << fe->shown_mode->long_every) - 1u;
    sk_reset(&fe->kinds);
    hdz_datalink_init(&fe->dl);
    return fe;
}

int hdz_frontend_start_thread(hdz_frontend_t *fe) {
    if (fe->threaded) return 0;
    if (pthread_create(&fe->eq_th, NULL, eq_thread, fe) != 0) return -1;
    fe->threaded = 1;
    return 0;
}

void hdz_frontend_drain(hdz_frontend_t *fe) {
    if (!fe->threaded) return;
    pthread_mutex_lock(&fe->q_mu);
    __atomic_store_n(&fe->tr_waits, 1, __ATOMIC_SEQ_CST);
    while (__atomic_load_n(&fe->q_tail, __ATOMIC_SEQ_CST) != fe->q_head) pthread_cond_wait(&fe->q_cv, &fe->q_mu);
    __atomic_store_n(&fe->tr_waits, 0, __ATOMIC_RELAXED);
    pthread_mutex_unlock(&fe->q_mu);
}

void hdz_frontend_destroy(hdz_frontend_t *fe) {
    if (!fe) return;
    if (fe->threaded) {
        pthread_mutex_lock(&fe->q_mu);
        fe->eq_stop = 1;
        pthread_cond_broadcast(&fe->q_cv);
        pthread_mutex_unlock(&fe->q_mu);
        pthread_join(fe->eq_th, NULL);
    }
    pthread_mutex_destroy(&fe->q_mu);
    pthread_cond_destroy(&fe->q_cv);
    hdz_resampler_free(&fe->rs);
    free(fe->rs_out);
    free(fe->ring);
    free(fe->own);
    free(fe->sq);
    free(fe->win_ph);
    free(fe->kinds.came);
    free(fe->cells);
    free(fe);
}

void hdz_frontend_push_resampled(hdz_frontend_t *fe, const hdz_cf_t *y, size_t rem,
                                 hdz_frame_cb_t on_frame, void *ctx) {
    fe->on_frame = on_frame;    /* the equalizer calls it, on its thread when it has one */
    fe->on_ctx = ctx;
    while (rem > 0) {
        /* a couple of symbols at a time, so the FFT reads them from the cache they were just copied into (on the
         * goggles, larger steps left it waiting on memory for most of each symbol) */
        size_t m = rem < 2048u ? rem : 2048u;
        size_t at = (size_t)(fe->ny & RING_MASK);
        size_t first = m < (RING_SZ - at) ? m : (RING_SZ - at);
        memcpy(&fe->ring[at], y, first * sizeof(hdz_cf_t));
        if (m > first) memcpy(fe->ring, y + first, (m - first) * sizeof(hdz_cf_t));
        fe->ny += m; y += m; rem -= m;

        for (;;) {
            if (!fe->locked && !fe_acquire(fe)) break;
            if (fe->locked) {
                fe_track(fe);
                if (fe->locked) break;
            }
        }
    }
}

void hdz_frontend_push(hdz_frontend_t *fe, const int16_t *iq, size_t pairs,
                       hdz_frame_cb_t on_frame, void *ctx) {
    while (pairs > 0) {
        size_t n = pairs < 4096u ? pairs : 4096u;
        size_t got = hdz_resampler_process(&fe->rs, iq, n, fe->rs_out);
        iq += 2 * n;
        pairs -= n;
        hdz_frontend_push_resampled(fe, fe->rs_out, got, on_frame, ctx);
    }
}

void hdz_frontend_status(const hdz_frontend_t *fe, hdz_status_t *out) {
    out->locked     = fe->locked;
    out->conj       = fe->conj;
    out->acq_d      = fe->acq_d;
    out->acq_cp     = fe->acq_cp;
    out->acq_hole   = fe->acq_hole;
    out->acq_pil    = fe->acq_pil;
    out->carrier_hz = fe_carrier_hz(fe);
    out->clock_ppm  = fe->drift / HDZ_T * 1e6;
    out->evm_db     = fe->evm_acc >= 0.0 ? 10.0 * log10(fe->evm_acc) : 0.0;
    out->frames     = fe->frames;
    out->dropped    = fe->dropped;
    out->held       = fe->held;
    out->snr_db     = (fe->locked && fe->signal > 0.0f && fe->noise > 0.0f)
                    ? 10.0f * log10f(fe->signal / fe->noise) : 0.0f;
    out->mode       = fe->shown_mode;
}

const hdz_osd_t *hdz_frontend_osd(const hdz_frontend_t *fe) {
    return &fe->dl.osd;
}
