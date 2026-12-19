// SPDX-License-Identifier: AGPL-3.0-or-later
#include "upscale.h"

#if defined(__aarch64__) || defined(__ARM_NEON)
#include <arm_neon.h>
#define HAVE_NEON 1
#endif

/* One luma row, every source pixel twice */
static void row_y_x2(const uint8_t *s, uint8_t *d, int sw) {
    int x = 0;
#ifdef HAVE_NEON
    for (; x + 16 <= sw; x += 16) {
        const uint8x16_t v = vld1q_u8(s + x);
        const uint8x16x2_t z = { { v, v } };
        vst2q_u8(d + 2 * x, z);
    }
#endif
    for (; x < sw; x++) d[2 * x] = d[2 * x + 1] = s[x];
}

/* One chroma row (interleaved U,V pairs), every pair twice */
static void row_uv_x2(const uint8_t *s, uint8_t *d, int pairs) {
    const uint16_t *s16 = (const uint16_t *)s;
    uint16_t *d16 = (uint16_t *)d;
    int x = 0;
#ifdef HAVE_NEON
    for (; x + 8 <= pairs; x += 8) {
        const uint16x8_t v = vld1q_u16(s16 + x);
        const uint16x8x2_t z = { { v, v } };
        vst2q_u16(d16 + 2 * x, z);
    }
#endif
    for (; x < pairs; x++) d16[2 * x] = d16[2 * x + 1] = s16[x];
}

/* Column maps for the general case, built once per size */
static int      g_map_sw, g_map_dw;
static uint16_t g_xmap[1920];       /* luma: destination x -> source x */
static uint16_t g_cmap[960];        /* chroma pairs: destination pair -> source pair */

static void build_maps(int sw, int dw) {
    if (g_map_sw == sw && g_map_dw == dw) return;
    for (int x = 0; x < dw && x < 1920; x++) g_xmap[x] = (uint16_t)((x * sw) / dw);
    for (int x = 0; x < dw / 2 && x < 960; x++) g_cmap[x] = (uint16_t)((x * (sw / 2)) / (dw / 2));
    g_map_sw = sw;
    g_map_dw = dw;
}

void nv12_upscale_prepare(int sw, int dw) {
    if (sw > 0 && dw > 0 && dw <= 1920 && dw != 2 * sw) build_maps(sw, dw);
}

void nv12_upscale(const uint8_t *sy, const uint8_t *suv, int sstride, int sw, int sh,
                  uint8_t *dy, uint8_t *duv, int dstride, int dw, int dh) {
    nv12_upscale_planes(sy, sstride, sw, sh, dy, dstride, dw, dh, suv, duv);
}

void nv12_upscale_planes(const uint8_t *sy, int sstride, int sw, int sh, uint8_t *dy, int dstride, int dw, int dh,
                         const uint8_t *suv, uint8_t *duv) {
    if (sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0 || dw > 1920) return;
    const int x2 = (dw == 2 * sw);
    if (!x2) build_maps(sw, dw);

    /* A repeated row is scaled again from the (cached) source instead of copied back out of display memory */
    for (int y = 0; dy && y < dh; y++) {
        const int src = (int)(((long)y * sh) / dh);
        uint8_t *d = dy + (long)y * dstride;
        const uint8_t *s = sy + (long)src * sstride;
        if (x2) row_y_x2(s, d, sw);
        else for (int x = 0; x < dw; x++) d[x] = s[g_xmap[x]];
    }

    /* Chroma: half the rows, same scheme on U,V pairs */
    const int sch = sh / 2, dch = dh / 2, spairs = sw / 2, dpairs = dw / 2;
    for (int y = 0; duv && y < dch; y++) {
        const int src = (int)(((long)y * sch) / dch);
        uint8_t *d = duv + (long)y * dstride;
        const uint8_t *s = suv + (long)src * sstride;
        if (x2) row_uv_x2(s, d, spairs);
        else {
            const uint16_t *s16 = (const uint16_t *)s;
            uint16_t *d16 = (uint16_t *)d;
            for (int x = 0; x < dpairs; x++) d16[x] = s16[g_cmap[x]];
        }
    }
}
