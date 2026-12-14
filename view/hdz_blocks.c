/* SPDX-License-Identifier: GPL-2.0-or-later */
/* HDZero macroblock bitstream parser & IDCT (ported from fpvDROID native/dsp/hdz/blocks.cpp). */
#include "hdz_blocks.h"
#include "hdz_tables.h"
#include "hdz_vec.h"
#include <math.h>
#include <string.h>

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
    bits128_t res;
    res.x = ((((unsigned __int128)s) << (2 * n)) | (unsigned __int128)m) << (128 - 4 * n);
    return res;
}

typedef struct { int32_t plus, minus; } zero_t;

static inline int32_t dec_val(int neg, int32_t mag, int32_t step, zero_t z) {
    int32_t v = mag ? (mag * step) : (neg ? z.minus : z.plus);
    return neg ? -v : v;
}

static inline int dec_head(bits128_t x, int s, hdz_lw_t lw, int32_t mean_step, int32_t step, zero_t z, int32_t *out) {
    zero_t znone = { 0, 0 };
    out[0] = dec_val(bits_at(x, s), bits_num(x, s + 4, lw.L), mean_step, znone);
    for (int k = 0; k < 3; k++) {
        out[1 + k] = dec_val(bits_at(x, s + 1 + k), bits_num(x, s + 4 + lw.L + k * lw.w, lw.w), step, z);
    }
    return s + 4 + lw.L + 3 * lw.w;
}

static inline int dec_group(bits128_t x, int p, int32_t *out, int cnt, int a, int b, int32_t step, zero_t z) {
    int sent = (a + b) != 0;
    uint64_t g = bits_from(x, p);
    for (int k = 0, at = cnt; k < cnt; k++) {
        int w = (k < cnt / 2) ? a : b;
        int32_t mag = (w > 0) ? (int32_t)(((g << at) >> 1) >> (63 - w)) : 0;
        out[k] = sent ? dec_val((int)((g >> (63 - k)) & 1ULL), mag, step, z) : 0;
        at += w;
    }
    return sent ? p + cnt + (cnt / 2) * (a + b) : p;
}

#define LOW_1    256
#define LOW      512
#define LOW_HIGH 768
#define CLOW     40

static inline int32_t step_8(int p)  { return p > 64 ? (LOW << 3) : (LOW << 2); }
static inline int32_t step_16(int p) { return p > 64 ? (LOW_HIGH << 2) : (p > 48 ? (LOW_HIGH << 1) : LOW_HIGH); }

static void dec_luma(bits128_t x, int32_t out[32]) {
    zero_t z1 = { LOW_1 * 3 / 2, LOW_1 * 2 };
    zero_t z  = { LOW * 3 / 2, LOW * 2 };
    zero_t z0 = { 0, 0 };
    int w4 = bits_num(x, 6, 3), w12 = bits_num(x, 13, 3), w16 = bits_num(x, 16, 3), w24 = bits_num(x, 19, 2);
    hdz_ab_t w8 = HDZ_CFIELD[bits_num(x, 9, 4)];
    int p = dec_head(x, 21, HDZ_LUMA_TAB[bits_num(x, 0, 6)], HDZ_DC_STEP * 8, LOW_1 << 2, z1, out);
    p = dec_group(x, p, out + 4,  4, w4, w4,   LOW << 2,  z);
    p = dec_group(x, p, out + 8,  4, w8.a, w8.b, step_8(p), z);
    p = dec_group(x, p, out + 12, 4, w12, w12, step_8(p), z);
    p = dec_group(x, p, out + 16, 8, w16, w16, step_16(p), z0);
    dec_group(x, p, out + 24, 8, w24, w24, LOW_HIGH, z0);
}

static void dec_chroma(bits128_t x, int32_t out[16]) {
    zero_t cz1 = { CLOW * 3 / 2, CLOW * 2 };
    zero_t cz4 = { CLOW / 2, CLOW };
    zero_t z0  = { 0, 0 };
    int code = bits_num(x, 0, 5), w4 = bits_num(x, 5, 3), w8 = bits_num(x, 8, 2);
    int colour = (code != 0);
    hdz_lw_t lw_zero = { 0, 0 };
    int p = dec_head(x, 10, colour ? HDZ_LUMA_TAB[code] : lw_zero, HDZ_CDC_STEP * 8, CLOW << 2, colour ? cz1 : z0, out);
    p = dec_group(x, colour ? p : 10, out + 4, 4, w4, w4, CLOW << 1, cz4);
    dec_group(x, p, out + 8, 8, w8, w8, CLOW, z0);
}

static float   g_dct_d[8][8];
static float   g_dct_d2[8][16];
static uint8_t g_dct_at[8][8];
static int     g_dct_ready = 0;

void hdz_blocks_init(void) {
    if (g_dct_ready) return;
    for (int k = 0; k < 8; k++) {
        double norm = sqrt(2.0 / 8.0) / (k ? 1.0 : sqrt(2.0));
        for (int n = 0; n < 8; n++)
            g_dct_d[k][n] = (float)(norm * cos(M_PI * (n + 0.5) * k / 8.0));
        for (int m = 0; m < 16; m++)
            g_dct_d2[k][m] = (float)(norm * cos(M_PI * (((m - 0.5) / 2.0) + 0.5) * k / 8.0));
    }
    for (int k = 0; k < 64; k++)
        g_dct_at[HDZ_ZIGZAG[k].v][HDZ_ZIGZAG[k].u] = (uint8_t)k;
    g_dct_ready = 1;
}

static inline void idct_8x8(const int32_t *coef, float scale, float *o, ptrdiff_t stride) {
    float c[64];
    for (int k = 0; k < 32; k++) c[k] = (float)coef[k] * scale;
    for (int k = 32; k < 64; k++) c[k] = 0.0f;
    hdz_f4 sum[7][2];
    const float *h = &g_dct_d[0][0];
    for (int v = 0; v <= 6; v++) {
        for (int n = 0; n < 2; n++) {
            hdz_f4 acc = hdz_load4(h + 4 * n) * c[g_dct_at[v][0]];
            for (int u = 1; u + v <= 7; u++)
                acc += hdz_load4(h + u * 8 + 4 * n) * c[g_dct_at[v][u]];
            sum[v][n] = acc;
        }
    }
    for (int i = 0; i < 4; i++) {
        for (int n = 0; n < 2; n++) {
            hdz_f4 even = sum[0][n] * g_dct_d[0][i] + sum[2][n] * g_dct_d[2][i]
                        + sum[4][n] * g_dct_d[4][i] + sum[6][n] * g_dct_d[6][i];
            hdz_f4 odd  = sum[1][n] * g_dct_d[1][i] + sum[3][n] * g_dct_d[3][i]
                        + sum[5][n] * g_dct_d[5][i];
            hdz_f4 top = even + odd, bot = even - odd;
            hdz_store4(o + i * stride + 4 * n, top);
            hdz_store4(o + (7 - i) * stride + 4 * n, bot);
        }
    }
}

static inline void idct_16x8(const int32_t *coef, float scale, float *o, ptrdiff_t stride) {
    float c[64];
    for (int k = 0; k < 16; k++) c[k] = (float)coef[k] * scale;
    for (int k = 16; k < 64; k++) c[k] = 0.0f;
    hdz_f4 sum[5][4];
    const float *h = &g_dct_d2[0][0];
    for (int v = 0; v <= 4; v++) {
        for (int n = 0; n < 4; n++) {
            hdz_f4 acc = hdz_load4(h + 4 * n) * c[g_dct_at[v][0]];
            for (int u = 1; u + v <= 5; u++)
                acc += hdz_load4(h + u * 16 + 4 * n) * c[g_dct_at[v][u]];
            sum[v][n] = acc;
        }
    }
    for (int i = 0; i < 4; i++) {
        for (int n = 0; n < 4; n++) {
            hdz_f4 even = sum[0][n] * g_dct_d[0][i] + sum[2][n] * g_dct_d[2][i]
                        + sum[4][n] * g_dct_d[4][i];
            hdz_f4 odd  = sum[1][n] * g_dct_d[1][i] + sum[3][n] * g_dct_d[3][i];
            hdz_f4 top = even + odd, bot = even - odd;
            hdz_store4(o + i * stride + 4 * n, top);
            hdz_store4(o + (7 - i) * stride + 4 * n, bot);
        }
    }
}

static inline uint8_t clip_u8(float v) {
    if (v <= 0.0f) return 0;
    if (v >= 255.0f) return 255;
    return (uint8_t)v;
}

static void decode_row_ycbcr(const hdz_mode_t *mode, const uint8_t *cells, size_t n_cells, int r,
                             float Y[8][HDZ_MAX_W], float Cb[8][HDZ_MAX_W], float Cr[8][HDZ_MAX_W]) {
    int lc = mode->unit.luma, cc = mode->unit.chroma, ucells = hdz_unit_cells(mode->unit);
    uint8_t pad[80];
    int32_t coef[32];
    for (int u = 0; u < mode->units; u++) {
        size_t at = ((size_t)r * (size_t)mode->units + (size_t)u) * (size_t)ucells;
        const uint8_t *unit = cells + at;
        if (at + (size_t)ucells > n_cells) {
            memset(pad, 0, (size_t)ucells);
            if (at < n_cells) memcpy(pad, cells + at, n_cells - at);
            unit = pad;
        }
        for (int j = 0; j < 2; j++) {
            dec_luma(block_bits(unit + lc * j, lc), coef);
            idct_8x8(coef, 128.0f / 24576.0f, &Y[0][u * 16 + 8 * j], HDZ_MAX_W);
            dec_chroma(block_bits(unit + 2 * lc + cc * j, cc), coef);
            idct_16x8(coef, 127.0f / 1920.0f, j ? &Cr[0][u * 16] : &Cb[0][u * 16], HDZ_MAX_W);
        }
    }
}

void hdz_decode_frame_nv12(const hdz_mode_t *mode, const uint8_t *cells, size_t n_cells,
                           uint8_t *y_dst, uint8_t *uv_dst, int stride) {
    if (!g_dct_ready) hdz_blocks_init();
    size_t max_c = hdz_mode_stream(mode);
    if (n_cells > max_c) n_cells = max_c;

    float Y[8][HDZ_MAX_W], Cb[8][HDZ_MAX_W], Cr[8][HDZ_MAX_W];
    int w = mode->w;
    for (int r = 0; r < mode->rows; r++) {
        decode_row_ycbcr(mode, cells, n_cells, r, Y, Cb, Cr);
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
}

void hdz_decode_frame_rgbx(const hdz_mode_t *mode, const uint8_t *cells, size_t n_cells,
                           uint8_t *rgbx) {
    if (!g_dct_ready) hdz_blocks_init();
    size_t max_c = hdz_mode_stream(mode);
    if (n_cells > max_c) n_cells = max_c;

    float Y[8][HDZ_MAX_W], Cb[8][HDZ_MAX_W], Cr[8][HDZ_MAX_W];
    int w = mode->w;
    for (int r = 0; r < mode->rows; r++) {
        decode_row_ycbcr(mode, cells, n_cells, r, Y, Cb, Cr);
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
