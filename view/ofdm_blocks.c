/* SPDX-License-Identifier: GPL-2.0-or-later */
/* OpenOFDM macroblock bitstream parser & IDCT (ported from fpvDROID native/dsp/hdz/blocks.cpp). */
#include "ofdm_blocks.h"
#include "ofdm_tables.h"
#include "ofdm_vec.h"
#include <math.h>
#include <string.h>
#if defined(__aarch64__)
#include <arm_neon.h>
#define OFDM_FP16 __attribute__((target("fullfp16")))
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

typedef struct {
    unsigned __int128 x;
} bits128_t;

static inline uint64_t bits_from(bits128_t b, int p) {
    return p < 128 ? (uint64_t)((b.x << p) >> 64) : 0ULL;
}

static inline int bits_at(bits128_t b, int i) {
    return (int)(bits_from(b, i) >> 63);
}

static inline int bits_num(bits128_t b, int a, int w) {
    if (w <= 0) return 0;
    return (int)((bits_from(b, a) >> 1) >> (63 - w));
}

static inline uint64_t halve64(uint64_t t) {
    t = (t | (t >> 6))  & 0x000f000f000f000fULL;
    t = (t | (t >> 12)) & 0x000000ff000000ffULL;
    return (t | (t >> 24)) & 0xffffULL;
}

static inline uint64_t gather8(const uint8_t *cells) {
    uint64_t w;
    __builtin_memcpy(&w, cells, 8);
    w = __builtin_bswap64(w);
    w = ((w & 0x0505050505050505ULL) << 1) | ((w >> 1) & 0x0505050505050505ULL);
    return halve64(w & 0x0303030303030303ULL) | (halve64((w >> 2) & 0x0303030303030303ULL) << 16);
}

static inline bits128_t block_bits(const uint8_t *cells, int n) {
    uint64_t s = 0, m = 0;
    if (n == 9) {
        const uint64_t g = gather8(cells);
        const uint32_t b = (((uint32_t)cells[8] & 0x05u) << 1) | (((uint32_t)cells[8] >> 1) & 0x05u);
        s = ((g & 0xffffULL) << 2) | (b & 3u);
        m = ((g >> 16) << 2) | ((b >> 2) & 3u);
    } else {
        for (int c = 0; c + 8 <= n; c += 8) {
            uint64_t g = gather8(cells + c);
            s = (s << 16) | (g & 0xffffULL);
            m = (m << 16) | (g >> 16);
        }
        if (n % 8 != 0) {
            int r = 2 * (n % 8);
            uint64_t mask = (1ULL << r) - 1ULL;
            uint64_t g = gather8(cells + n - 8);
            s = (s << r) | (g & mask);
            m = (m << r) | ((g >> 16) & mask);
        }
    }
    bits128_t res;
    res.x = ((((unsigned __int128)s) << (2 * n)) | (unsigned __int128)m) << (128 - 4 * n);
    return res;
}

typedef struct { int32_t plus, minus; } zero_t;

static inline int32_t dec_val(int neg, int32_t mag, int32_t step, zero_t z) {
    int32_t v = mag ? (mag * step) : (neg ? z.minus : z.plus);
    return neg ? -v : v;
}

static inline int win_at(uint64_t g, int o) { return (int)((g << o) >> 63); }
static inline int win_num(uint64_t g, int o, int w) { return w <= 0 ? 0 : (int)(((g << o) >> 1) >> (63 - w)); }

static inline int dec_head(bits128_t x, int s, ofdm_lw_t lw, int32_t mean_step, int32_t step, zero_t z, int32_t *out) {
    zero_t znone = { 0, 0 };
    const uint64_t g = bits_from(x, s);
    out[0] = dec_val(win_at(g, 0), win_num(g, 4, lw.L), mean_step, znone);
    for (int k = 0; k < 3; k++) {
        out[1 + k] = dec_val(win_at(g, 1 + k), win_num(g, 4 + lw.L + k * lw.w, lw.w), step, z);
    }
    return s + 4 + lw.L + 3 * lw.w;
}

static inline int dec_group(bits128_t x, int p, int32_t *out, int cnt, int a, int b, int32_t step, zero_t z) {
    if (a + b == 0) {
        memset(out, 0, (size_t)cnt * sizeof(int32_t));
        return p;
    }
    uint64_t g = bits_from(x, p);
    const int h = cnt / 2;
    uint64_t m = g << cnt;
    for (int k = 0; k < h; k++) {
        const int32_t mag = a > 0 ? (int32_t)((m >> 1) >> (63 - a)) : 0;
        out[k] = dec_val((int)((g >> (63 - k)) & 1ULL), mag, step, z);
        m <<= a;
    }
    for (int k = h; k < cnt; k++) {
        const int32_t mag = b > 0 ? (int32_t)((m >> 1) >> (63 - b)) : 0;
        out[k] = dec_val((int)((g >> (63 - k)) & 1ULL), mag, step, z);
        m <<= b;
    }
    return p + cnt + h * (a + b);
}

#define LOW_1    256
#define LOW      512
#define LOW_HIGH 768
#define CLOW     40

static inline int32_t step_8(int p)  { return p > 64 ? (LOW << 3) : (LOW << 2); }
static inline int32_t step_16(int p) { return p > 64 ? (LOW_HIGH << 2) : (p > 48 ? (LOW_HIGH << 1) : LOW_HIGH); }

static int dec_luma(bits128_t x, int32_t out[32]) {
    zero_t z1 = { LOW_1 * 3 / 2, LOW_1 * 2 };
    zero_t z  = { LOW * 3 / 2, LOW * 2 };
    zero_t z0 = { 0, 0 };
    const uint64_t g = bits_from(x, 0);
    int w4 = win_num(g, 6, 3), w12 = win_num(g, 13, 3), w16 = win_num(g, 16, 3), w24 = win_num(g, 19, 2);
    ofdm_ab_t w8 = OFDM_CFIELD[win_num(g, 9, 4)];
    const int max_k = w24 ? 32 : w16 ? 24 : w12 ? 16 : (w8.a + w8.b) ? 12 : w4 ? 8 : 4;
    int p = dec_head(x, 21, OFDM_LUMA_TAB[win_num(g, 0, 6)], OFDM_DC_STEP * 8, LOW_1 << 2, z1, out);
    if (max_k > 4)  p = dec_group(x, p, out + 4,  4, w4, w4,   LOW << 2,  z);
    if (max_k > 8)  p = dec_group(x, p, out + 8,  4, w8.a, w8.b, step_8(p), z);
    if (max_k > 12) p = dec_group(x, p, out + 12, 4, w12, w12, step_8(p), z);
    if (max_k > 16) p = dec_group(x, p, out + 16, 8, w16, w16, step_16(p), z0);
    if (max_k > 24) dec_group(x, p, out + 24, 8, w24, w24, LOW_HIGH, z0);
    return max_k;
}

static int dec_chroma(bits128_t x, int32_t out[16]) {
    zero_t cz1 = { CLOW * 3 / 2, CLOW * 2 };
    zero_t cz4 = { CLOW / 2, CLOW };
    zero_t z0  = { 0, 0 };
    const uint64_t g = bits_from(x, 0);
    int code = win_num(g, 0, 5), w4 = win_num(g, 5, 3), w8 = win_num(g, 8, 2);
    int colour = (code != 0);
    const int max_k = w8 ? 16 : (w4 ? 8 : 4);
    ofdm_lw_t lw_zero = { 0, 0 };
    int p = dec_head(x, 10, colour ? OFDM_LUMA_TAB[code] : lw_zero, OFDM_CDC_STEP * 8, CLOW << 2, colour ? cz1 : z0, out);
    if (max_k > 4) p = dec_group(x, colour ? p : 10, out + 4, 4, w4, w4, CLOW << 1, cz4);
    if (max_k > 8) dec_group(x, p, out + 8, 8, w8, w8, CLOW, z0);
    return max_k;
}

static float   g_dct_d[8][8];
static float   g_dct_d2[8][16];
static float   g_dct_ch[6][8];
static float   g_dct_cv[5][2];
static uint8_t g_dct_at[8][8];
#if defined(__aarch64__)
static float16_t g_dct_d_h[8][8];
static float16_t g_dct_ch_h[6][8];
static float16_t g_dct_cv_h[5][2];
#endif
static int     g_dct_ready = 0;

void ofdm_blocks_init(void) {
    if (g_dct_ready) return;
    for (int k = 0; k < 8; k++) {
        double norm = sqrt(2.0 / 8.0) / (k ? 1.0 : sqrt(2.0));
        for (int n = 0; n < 8; n++)
            g_dct_d[k][n] = (float)(norm * cos(M_PI * (n + 0.5) * k / 8.0));
        for (int m = 0; m < 16; m++)
            g_dct_d2[k][m] = (float)(norm * cos(M_PI * (((m - 0.5) / 2.0) + 0.5) * k / 8.0));
    }
    for (int u = 0; u <= 5; u++) {
        for (int x = 0; x < 8; x++)
            g_dct_ch[u][x] = 0.5f * (g_dct_d2[u][2 * x] + g_dct_d2[u][2 * x + 1]);
    }
    for (int v = 0; v <= 4; v++) {
        for (int i = 0; i < 2; i++)
            g_dct_cv[v][i] = 0.5f * (g_dct_d[v][2 * i] + g_dct_d[v][2 * i + 1]);
    }
#if defined(__aarch64__)
    for (int k = 0; k < 8; k++)
        for (int n = 0; n < 8; n++)
            g_dct_d_h[k][n] = (float16_t)g_dct_d[k][n];
    for (int u = 0; u <= 5; u++)
        for (int x = 0; x < 8; x++)
            g_dct_ch_h[u][x] = (float16_t)g_dct_ch[u][x];
    for (int v = 0; v <= 4; v++)
        for (int i = 0; i < 2; i++)
            g_dct_cv_h[v][i] = (float16_t)g_dct_cv[v][i];
#endif
    for (int k = 0; k < 64; k++)
        g_dct_at[OFDM_ZIGZAG[k].v][OFDM_ZIGZAG[k].u] = (uint8_t)k;
    g_dct_ready = 1;
}

static inline void idct_8x8(const int32_t *coef, float scale, float *o, ptrdiff_t stride) {
    float c[64];
    for (int k = 0; k < 32; k++) c[k] = (float)coef[k] * scale;
    for (int k = 32; k < 64; k++) c[k] = 0.0f;
    ofdm_f4 sum[7][2];
    const float *h = &g_dct_d[0][0];
    for (int v = 0; v <= 6; v++) {
        for (int n = 0; n < 2; n++) {
            ofdm_f4 acc = ofdm_load4(h + 4 * n) * c[g_dct_at[v][0]];
            for (int u = 1; u + v <= 7; u++)
                acc += ofdm_load4(h + u * 8 + 4 * n) * c[g_dct_at[v][u]];
            sum[v][n] = acc;
        }
    }
    for (int i = 0; i < 4; i++) {
        for (int n = 0; n < 2; n++) {
            ofdm_f4 even = sum[0][n] * g_dct_d[0][i] + sum[2][n] * g_dct_d[2][i]
                        + sum[4][n] * g_dct_d[4][i] + sum[6][n] * g_dct_d[6][i];
            ofdm_f4 odd  = sum[1][n] * g_dct_d[1][i] + sum[3][n] * g_dct_d[3][i]
                        + sum[5][n] * g_dct_d[5][i];
            ofdm_f4 top = even + odd, bot = even - odd;
            ofdm_store4(o + i * stride + 4 * n, top);
            ofdm_store4(o + (7 - i) * stride + 4 * n, bot);
        }
    }
}

static inline void idct_16x8(const int32_t *coef, float scale, float *o, ptrdiff_t stride) {
    float c[64];
    for (int k = 0; k < 16; k++) c[k] = (float)coef[k] * scale;
    for (int k = 16; k < 64; k++) c[k] = 0.0f;
    ofdm_f4 sum[5][4];
    const float *h = &g_dct_d2[0][0];
    for (int v = 0; v <= 4; v++) {
        for (int n = 0; n < 4; n++) {
            ofdm_f4 acc = ofdm_load4(h + 4 * n) * c[g_dct_at[v][0]];
            for (int u = 1; u + v <= 5; u++)
                acc += ofdm_load4(h + u * 16 + 4 * n) * c[g_dct_at[v][u]];
            sum[v][n] = acc;
        }
    }
    for (int i = 0; i < 4; i++) {
        for (int n = 0; n < 4; n++) {
            ofdm_f4 even = sum[0][n] * g_dct_d[0][i] + sum[2][n] * g_dct_d[2][i]
                        + sum[4][n] * g_dct_d[4][i];
            ofdm_f4 odd  = sum[1][n] * g_dct_d[1][i] + sum[3][n] * g_dct_d[3][i];
            ofdm_f4 top = even + odd, bot = even - odd;
            ofdm_store4(o + i * stride + 4 * n, top);
            ofdm_store4(o + (7 - i) * stride + 4 * n, bot);
        }
    }
}

static inline uint8_t clip_u8(float v) {
    if (v <= 0.0f) return 0;
    if (v >= 255.0f) return 255;
    return (uint8_t)v;
}

static void decode_row_ycbcr(const ofdm_mode_t *mode, const uint8_t *row_cells, size_t n_cells,
                             float Y[8][OFDM_MAX_W], float Cb[8][OFDM_MAX_W], float Cr[8][OFDM_MAX_W]) {
    int lc = mode->unit.luma, cc = mode->unit.chroma, ucells = ofdm_unit_cells(mode->unit);
    uint8_t pad[80];
    int32_t coef[32];
    for (int u = 0; u < mode->units; u++) {
        size_t at = (size_t)u * (size_t)ucells;
        const uint8_t *unit = row_cells + at;
        if (at + (size_t)ucells > n_cells) {
            memset(pad, 0, (size_t)ucells);
            if (at < n_cells) memcpy(pad, row_cells + at, n_cells - at);
            unit = pad;
        }
        for (int j = 0; j < 2; j++) {
            const int mk = dec_luma(block_bits(unit + lc * j, lc), coef);
            for (int k = mk; k < 32; k++) coef[k] = 0;
            idct_8x8(coef, 128.0f / 24576.0f, &Y[0][u * 16 + 8 * j], OFDM_MAX_W);
            const int mkc = dec_chroma(block_bits(unit + 2 * lc + cc * j, cc), coef);
            for (int k = mkc; k < 16; k++) coef[k] = 0;
            idct_16x8(coef, 127.0f / 1920.0f, j ? &Cr[0][u * 16] : &Cb[0][u * 16], OFDM_MAX_W);
        }
    }
}

#if !defined(__aarch64__)
static void nv12_store_row(int w, int r, float Y[8][OFDM_MAX_W], float Cb[8][OFDM_MAX_W], float Cr[8][OFDM_MAX_W],
                           uint8_t *y_dst, uint8_t *uv_dst, int stride) {
    for (int i = 0; i < 8; i++) {
        uint8_t *yp = y_dst + (size_t)(r * 8 + i) * (size_t)stride;
        for (int x = 0; x < w; x++) yp[x] = clip_u8(128.0f + Y[i][x]);
    }
    for (int i = 0; i < 8; i += 2) {
        uint8_t *uvp = uv_dst + (size_t)(r * 4 + i / 2) * (size_t)stride;
        for (int x = 0; x < w; x += 2) {
            float cb = 0.25f * (Cb[i][x] + Cb[i][x + 1] + Cb[i + 1][x] + Cb[i + 1][x + 1]);
            float cr = 0.25f * (Cr[i][x] + Cr[i][x + 1] + Cr[i + 1][x] + Cr[i + 1][x + 1]);
            uvp[x]     = clip_u8(128.0f + cb);
            uvp[x + 1] = clip_u8(128.0f + cr);
        }
    }
}
#endif

#if defined(__aarch64__)
OFDM_FP16 static inline float16x4_t coef4_to_f16(const int32_t *coef, float32x4_t sc) {
    return vcvt_f16_f32(vmulq_f32(vcvtq_f32_s32(vld1q_s32(coef)), sc));
}

OFDM_FP16 static inline float16x8_t coef8_to_f16(const int32_t *coef, float32x4_t sc) {
    return vcombine_f16(coef4_to_f16(coef, sc), coef4_to_f16(coef + 4, sc));
}

OFDM_FP16 static inline void idct_8x8_u8_f16(const int32_t *coef, int max_k, const float16x8_t dd[8],
                                            const float16x4_t drow[7], uint8_t *y_dst, int stride) {
    const float32x4_t sc = vdupq_n_f32(128.0f / 24576.0f);
    const float16x8_t off = vdupq_n_f16((float16_t)128.0f);

#define IDCT8_ROW3(I) do {                                                                                  \
        const float16x8_t even = vfmaq_lane_f16(vfmaq_lane_f16(off, s0, d0, I), s2, d2, I);                 \
        const float16x8_t odd  = vmulq_lane_f16(s1, d1, I);                                                 \
        vst1_u8(y_dst + (size_t)(I) * (size_t)stride, vqmovun_s16(vcvtq_s16_f16(vaddq_f16(even, odd))));    \
        vst1_u8(y_dst + (size_t)(7 - (I)) * (size_t)stride, vqmovun_s16(vcvtq_s16_f16(vsubq_f16(even, odd)))); \
    } while (0)

    if (max_k <= 4) {
        const float16x4_t c4 = coef4_to_f16(coef, sc);
        const float16x8_t s0 = vfmaq_lane_f16(vmulq_lane_f16(dd[0], c4, 0), dd[1], c4, 1);
        const float16x8_t s1 = vmulq_lane_f16(dd[0], c4, 2);
        const float16x8_t s2 = vmulq_lane_f16(dd[0], c4, 3);
        const float16x4_t d0 = drow[0], d1 = drow[1], d2 = drow[2];
        IDCT8_ROW3(0); IDCT8_ROW3(1); IDCT8_ROW3(2); IDCT8_ROW3(3);
        return;
    }

    const float16x8_t cv0 = coef8_to_f16(coef, sc);
    if (max_k <= 8) {
        /* Zigzag k = 0..7 only populates v = 0..2 with u + v <= 3. */
        float16x8_t s0 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv0, 0), dd[1], cv0, 1);
        s0 = vfmaq_laneq_f16(s0, dd[2], cv0, 5);
        s0 = vfmaq_laneq_f16(s0, dd[3], cv0, 6);
        float16x8_t s1 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv0, 2), dd[1], cv0, 4);
        s1 = vfmaq_laneq_f16(s1, dd[2], cv0, 7);
        const float16x8_t s2 = vmulq_laneq_f16(dd[0], cv0, 3);
        const float16x4_t d0 = drow[0], d1 = drow[1], d2 = drow[2];
        IDCT8_ROW3(0); IDCT8_ROW3(1); IDCT8_ROW3(2); IDCT8_ROW3(3);
        return;
    }
#undef IDCT8_ROW3

    const float16x8_t cv1 = (max_k <= 12)
                          ? vcombine_f16(coef4_to_f16(coef + 8, sc), vdup_n_f16((float16_t)0.0f))
                          : coef8_to_f16(coef + 8, sc);
    if (max_k <= 16) {
        float16x8_t s0 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv0, 0), dd[1], cv0, 1);
        s0 = vfmaq_laneq_f16(s0, dd[2], cv0, 5);
        s0 = vfmaq_laneq_f16(s0, dd[3], cv0, 6);
        s0 = vfmaq_laneq_f16(s0, dd[4], cv1, 6);
        s0 = vfmaq_laneq_f16(s0, dd[5], cv1, 7);

        float16x8_t s1 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv0, 2), dd[1], cv0, 4);
        s1 = vfmaq_laneq_f16(s1, dd[2], cv0, 7);
        s1 = vfmaq_laneq_f16(s1, dd[3], cv1, 5);

        float16x8_t s2 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv0, 3), dd[1], cv1, 0);
        s2 = vfmaq_laneq_f16(s2, dd[2], cv1, 4);

        const float16x8_t s3 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv1, 1), dd[1], cv1, 3);
        const float16x8_t s4 = vmulq_laneq_f16(dd[0], cv1, 2);

        const float16x4_t d0 = drow[0], d1 = drow[1], d2 = drow[2], d3 = drow[3], d4 = drow[4];
#define IDCT8_ROW5(I) do {                                                                                  \
            float16x8_t even = vfmaq_lane_f16(off, s0, d0, I);                                             \
            even = vfmaq_lane_f16(even, s2, d2, I);                                                        \
            even = vfmaq_lane_f16(even, s4, d4, I);                                                        \
            const float16x8_t odd = vfmaq_lane_f16(vmulq_lane_f16(s1, d1, I), s3, d3, I);                  \
            vst1_u8(y_dst + (size_t)(I) * (size_t)stride, vqmovun_s16(vcvtq_s16_f16(vaddq_f16(even, odd)))); \
            vst1_u8(y_dst + (size_t)(7 - (I)) * (size_t)stride, vqmovun_s16(vcvtq_s16_f16(vsubq_f16(even, odd)))); \
        } while (0)
        IDCT8_ROW5(0); IDCT8_ROW5(1); IDCT8_ROW5(2); IDCT8_ROW5(3);
#undef IDCT8_ROW5
        return;
    }

    const float16x8_t cv2 = coef8_to_f16(coef + 16, sc);
    float16x8_t s0 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv0, 0), dd[1], cv0, 1);
    s0 = vfmaq_laneq_f16(s0, dd[2], cv0, 5);
    s0 = vfmaq_laneq_f16(s0, dd[3], cv0, 6);
    s0 = vfmaq_laneq_f16(s0, dd[4], cv1, 6);
    s0 = vfmaq_laneq_f16(s0, dd[5], cv1, 7);

    float16x8_t s1 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv0, 2), dd[1], cv0, 4);
    s1 = vfmaq_laneq_f16(s1, dd[2], cv0, 7);
    s1 = vfmaq_laneq_f16(s1, dd[3], cv1, 5);
    s1 = vfmaq_laneq_f16(s1, dd[4], cv2, 0);

    float16x8_t s2 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv0, 3), dd[1], cv1, 0);
    s2 = vfmaq_laneq_f16(s2, dd[2], cv1, 4);
    s2 = vfmaq_laneq_f16(s2, dd[3], cv2, 1);

    float16x8_t s3 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv1, 1), dd[1], cv1, 3);
    s3 = vfmaq_laneq_f16(s3, dd[2], cv2, 2);

    float16x8_t s4 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv1, 2), dd[1], cv2, 3);
    s4 = vfmaq_laneq_f16(s4, dd[2], cv2, 7);

    const float16x8_t s5 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv2, 4), dd[1], cv2, 6);
    const float16x8_t s6 = vmulq_laneq_f16(dd[0], cv2, 5);

    if (max_k > 24) {
        const float16x8_t cv3 = coef8_to_f16(coef + 24, sc);
        s0 = vfmaq_laneq_f16(s0, dd[6], cv3, 3);
        s0 = vfmaq_laneq_f16(s0, dd[7], cv3, 4);
        s1 = vfmaq_laneq_f16(s1, dd[5], cv3, 2);
        s1 = vfmaq_laneq_f16(s1, dd[6], cv3, 5);
        s2 = vfmaq_laneq_f16(s2, dd[4], cv3, 1);
        s2 = vfmaq_laneq_f16(s2, dd[5], cv3, 6);
        s3 = vfmaq_laneq_f16(s3, dd[3], cv3, 0);
        s3 = vfmaq_laneq_f16(s3, dd[4], cv3, 7);
    }

    const float16x4_t d0 = drow[0], d1 = drow[1], d2 = drow[2], d3 = drow[3], d4 = drow[4], d5 = drow[5], d6 = drow[6];
#define IDCT8_ROW7(I) do {                                                                                  \
        float16x8_t even = vfmaq_lane_f16(off, s0, d0, I);                                                 \
        even = vfmaq_lane_f16(even, s2, d2, I);                                                            \
        even = vfmaq_lane_f16(even, s4, d4, I);                                                            \
        even = vfmaq_lane_f16(even, s6, d6, I);                                                            \
        float16x8_t odd = vmulq_lane_f16(s1, d1, I);                                                        \
        odd = vfmaq_lane_f16(odd, s3, d3, I);                                                              \
        odd = vfmaq_lane_f16(odd, s5, d5, I);                                                              \
        const uint8x8_t top = vqmovun_s16(vcvtq_s16_f16(vaddq_f16(even, odd)));                             \
        const uint8x8_t bot = vqmovun_s16(vcvtq_s16_f16(vsubq_f16(even, odd)));                             \
        vst1_u8(y_dst + (size_t)(I) * (size_t)stride, top);                                                 \
        vst1_u8(y_dst + (size_t)(7 - (I)) * (size_t)stride, bot);                                           \
    } while (0)
    IDCT8_ROW7(0); IDCT8_ROW7(1); IDCT8_ROW7(2); IDCT8_ROW7(3);
#undef IDCT8_ROW7
}

OFDM_FP16 static inline void idct_8x4_u8_f16(const int32_t *coef, int max_k, const float16x8_t dc[6],
                                            const float16x4_t cvh[5], uint8x8_t out_rows[4]) {
    const float32x4_t sc = vdupq_n_f32(127.0f / 1920.0f);
    const float16x8_t off = vdupq_n_f16((float16_t)128.0f);

#define IDCT4_ROW3(I) do {                                                                                  \
        const float16x8_t even = vfmaq_lane_f16(vfmaq_lane_f16(off, s0, cvh[0], I), s2, cvh[2], I);         \
        const float16x8_t odd  = vmulq_lane_f16(s1, cvh[1], I);                                             \
        out_rows[I]     = vqmovun_s16(vcvtq_s16_f16(vaddq_f16(even, odd)));                                \
        out_rows[3 - I] = vqmovun_s16(vcvtq_s16_f16(vsubq_f16(even, odd)));                                \
    } while (0)

    if (max_k <= 4) {
        const float16x4_t c4 = coef4_to_f16(coef, sc);
        const float16x8_t s0 = vfmaq_lane_f16(vmulq_lane_f16(dc[0], c4, 0), dc[1], c4, 1);
        const float16x8_t s1 = vmulq_lane_f16(dc[0], c4, 2);
        const float16x8_t s2 = vmulq_lane_f16(dc[0], c4, 3);
        IDCT4_ROW3(0); IDCT4_ROW3(1);
        return;
    }

    const float16x8_t cv0 = coef8_to_f16(coef, sc);
    if (max_k <= 8) {
        float16x8_t s0 = vfmaq_laneq_f16(vmulq_laneq_f16(dc[0], cv0, 0), dc[1], cv0, 1);
        s0 = vfmaq_laneq_f16(s0, dc[2], cv0, 5);
        s0 = vfmaq_laneq_f16(s0, dc[3], cv0, 6);
        float16x8_t s1 = vfmaq_laneq_f16(vmulq_laneq_f16(dc[0], cv0, 2), dc[1], cv0, 4);
        s1 = vfmaq_laneq_f16(s1, dc[2], cv0, 7);
        const float16x8_t s2 = vmulq_laneq_f16(dc[0], cv0, 3);
        IDCT4_ROW3(0); IDCT4_ROW3(1);
        return;
    }
#undef IDCT4_ROW3

    const float16x8_t cv1 = (max_k <= 12)
                          ? vcombine_f16(coef4_to_f16(coef + 8, sc), vdup_n_f16((float16_t)0.0f))
                          : coef8_to_f16(coef + 8, sc);
    float16x8_t s0 = vfmaq_laneq_f16(vmulq_laneq_f16(dc[0], cv0, 0), dc[1], cv0, 1);
    s0 = vfmaq_laneq_f16(s0, dc[2], cv0, 5);
    s0 = vfmaq_laneq_f16(s0, dc[3], cv0, 6);
    s0 = vfmaq_laneq_f16(s0, dc[4], cv1, 6);
    s0 = vfmaq_laneq_f16(s0, dc[5], cv1, 7);

    float16x8_t s1 = vfmaq_laneq_f16(vmulq_laneq_f16(dc[0], cv0, 2), dc[1], cv0, 4);
    s1 = vfmaq_laneq_f16(s1, dc[2], cv0, 7);
    s1 = vfmaq_laneq_f16(s1, dc[3], cv1, 5);

    float16x8_t s2 = vfmaq_laneq_f16(vmulq_laneq_f16(dc[0], cv0, 3), dc[1], cv1, 0);
    s2 = vfmaq_laneq_f16(s2, dc[2], cv1, 4);

    const float16x8_t s3 = vfmaq_laneq_f16(vmulq_laneq_f16(dc[0], cv1, 1), dc[1], cv1, 3);
    const float16x8_t s4 = vmulq_laneq_f16(dc[0], cv1, 2);

#define IDCT4_ROW5(I) do {                                                                                  \
        float16x8_t even = vfmaq_lane_f16(off, s0, cvh[0], I);                                              \
        even = vfmaq_lane_f16(even, s2, cvh[2], I);                                                         \
        even = vfmaq_lane_f16(even, s4, cvh[4], I);                                                         \
        const float16x8_t odd = vfmaq_lane_f16(vmulq_lane_f16(s1, cvh[1], I), s3, cvh[3], I);               \
        out_rows[I]     = vqmovun_s16(vcvtq_s16_f16(vaddq_f16(even, odd)));                                 \
        out_rows[3 - I] = vqmovun_s16(vcvtq_s16_f16(vsubq_f16(even, odd)));                                 \
    } while (0)
    IDCT4_ROW5(0); IDCT4_ROW5(1);
#undef IDCT4_ROW5
}

OFDM_FP16 void ofdm_decode_row_nv12(const ofdm_mode_t *mode, const uint8_t *row_cells, size_t n_cells,
                                  int row, uint8_t *y_dst, uint8_t *uv_dst, int stride) {
    if (!g_dct_ready) ofdm_blocks_init();
    if (row < 0 || row >= mode->rows) return;
    float16x8_t dd[8], dc[6];
    float16x4_t drow[7], cvh[5];
    for (int u = 0; u < 8; u++) dd[u] = vld1q_f16(g_dct_d_h[u]);
    for (int u = 0; u < 7; u++) drow[u] = vld1_f16(g_dct_d_h[u]);
    for (int u = 0; u < 6; u++) dc[u] = vld1q_f16(g_dct_ch_h[u]);
    for (int u = 0; u < 5; u++) {
        const float16_t tmp[4] = { g_dct_cv_h[u][0], g_dct_cv_h[u][1], 0, 0 };
        cvh[u] = vld1_f16(tmp);
    }
    const int lc = mode->unit.luma, cc = mode->unit.chroma, ucells = ofdm_unit_cells(mode->unit);
    uint8_t pad[80];
    int32_t coef[32];
    uint8_t *const y_row  = y_dst  + (size_t)(row * 8) * (size_t)stride;
    uint8_t *const uv_row = uv_dst + (size_t)(row * 4) * (size_t)stride;
    for (int u = 0; u < mode->units; u++) {
        const size_t at = (size_t)u * (size_t)ucells;
        const uint8_t *unit = row_cells + at;
        if (at + (size_t)ucells > n_cells) {
            memset(pad, 0, (size_t)ucells);
            if (at < n_cells) memcpy(pad, row_cells + at, n_cells - at);
            unit = pad;
        }
        for (int j = 0; j < 2; j++) {
            const int mk = dec_luma(block_bits(unit + lc * j, lc), coef);
            idct_8x8_u8_f16(coef, mk, dd, drow, y_row + (size_t)u * 16u + (size_t)j * 8u, stride);
        }
        uint8x8_t cb_rows[4], cr_rows[4];
        const int mk_cb = dec_chroma(block_bits(unit + 2 * lc, cc), coef);
        idct_8x4_u8_f16(coef, mk_cb, dc, cvh, cb_rows);
        const int mk_cr = dec_chroma(block_bits(unit + 2 * lc + cc, cc), coef);
        idct_8x4_u8_f16(coef, mk_cr, dc, cvh, cr_rows);
        for (int i = 0; i < 4; i++) {
            const uint8x8x2_t uv = { { cb_rows[i], cr_rows[i] } };
            vst2_u8(uv_row + (size_t)i * (size_t)stride + (size_t)u * 16u, uv);
        }
    }
}
#else
void ofdm_decode_row_nv12(const ofdm_mode_t *mode, const uint8_t *row_cells, size_t n_cells,
                         int row, uint8_t *y_dst, uint8_t *uv_dst, int stride) {
    if (!g_dct_ready) ofdm_blocks_init();
    if (row < 0 || row >= mode->rows) return;
    float Y[8][OFDM_MAX_W], Cb[8][OFDM_MAX_W], Cr[8][OFDM_MAX_W];
    decode_row_ycbcr(mode, row_cells, n_cells, Y, Cb, Cr);
    nv12_store_row(mode->w, row, Y, Cb, Cr, y_dst, uv_dst, stride);
}
#endif

void ofdm_decode_frame_nv12(const ofdm_mode_t *mode, const uint8_t *cells, size_t n_cells,
                           uint8_t *y_dst, uint8_t *uv_dst, int stride) {
    if (!g_dct_ready) ofdm_blocks_init();
    size_t max_c = ofdm_mode_stream(mode);
    if (n_cells > max_c) n_cells = max_c;
    const size_t rc = ofdm_mode_row_cells(mode);
    for (int r = 0; r < mode->rows; r++) {
        const size_t at = (size_t)r * rc;
        const size_t avail = at < n_cells ? n_cells - at : 0u;
        ofdm_decode_row_nv12(mode, cells + at, avail < rc ? avail : rc, r, y_dst, uv_dst, stride);
    }
}

void ofdm_decode_frame_rgbx(const ofdm_mode_t *mode, const uint8_t *cells, size_t n_cells,
                           uint8_t *rgbx) {
    if (!g_dct_ready) ofdm_blocks_init();
    size_t max_c = ofdm_mode_stream(mode);
    if (n_cells > max_c) n_cells = max_c;

    float Y[8][OFDM_MAX_W], Cb[8][OFDM_MAX_W], Cr[8][OFDM_MAX_W];
    int w = mode->w;
    const size_t rc = ofdm_mode_row_cells(mode);
    for (int r = 0; r < mode->rows; r++) {
        const size_t at = (size_t)r * rc;
        const size_t avail = at < n_cells ? n_cells - at : 0u;
        decode_row_ycbcr(mode, cells + at, avail < rc ? avail : rc, Y, Cb, Cr);
        for (int i = 0; i < 8; i++) {
            uint8_t *p = rgbx + (size_t)(r * 8 + i) * (size_t)w * 4u;
            for (int x = 0; x < w; x++) {
                float L = 128.0f + Y[i][x], cb = Cb[i][x], cr = Cr[i][x];
                uint32_t px = (uint32_t)clip_u8(L + 1.402f * cr)
                            | ((uint32_t)clip_u8(L - 0.344f * cb - 0.714f * cr) << 8)
                            | ((uint32_t)clip_u8(L + 1.772f * cb) << 16)
                            | (0xffu << 24);
                __builtin_memcpy(p + 4 * x, &px, 4);
            }
        }
    }
}
