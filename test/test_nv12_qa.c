/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * test_nv12_qa.c — Host unit tests verifying ofdm_nv12_qa.h accepts continuous real video
 * and strictly rejects full snow, grayscale snow, partial snowy bands, solid/blank frames,
 * and gapped/choppy streams.
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../view/ofdm_nv12_qa.h"

#define W 1280u
#define H 720u
#define STRIDE 1280u

static uint32_t g_rng = 0x12345678u;
static inline uint32_t xorshift32(void)
{
    uint32_t x = g_rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    g_rng = x;
    return x;
}

static void gen_clean_frame(uint8_t *y, uint8_t *uv, int frame_idx)
{
    int shift = (frame_idx * 3) & 255;
    for (uint32_t r = 0; r < H; r++) {
        uint8_t *yr = y + (size_t)r * STRIDE;
        for (uint32_t c = 0; c < W; c++) {
            /* Smooth structured scene: sky gradient + ground + moving dark box + tiny sensor noise */
            int base = (r < 360u) ? (60 + (int)((r * 110u) / 360u)) : (180 - (int)(((r - 360u) * 80u) / 360u));
            int cx = (int)((c + (uint32_t)shift) % W);
            if (cx > 260 && cx < 540 && r > 220u && r < 520u) base = 42;
            else if (cx > 760 && cx < 1020 && r > 180u && r < 460u) base = 210;
            int n = (int)(xorshift32() & 3u) - 1;
            int v = base + n;
            yr[c] = ofdm_nv12_qa_clamp_u8(v);
        }
    }
    for (uint32_t r = 0; r < H / 2u; r++) {
        uint8_t *uvr = uv + (size_t)r * STRIDE;
        for (uint32_t c = 0; c < W; c += 2u) {
            uvr[c + 0u] = (uint8_t)(116 + (int)(r / 20u));
            uvr[c + 1u] = (uint8_t)(138 - (int)(r / 24u));
        }
    }
}

static void gen_full_snow(uint8_t *y, uint8_t *uv, int colorful)
{
    for (uint32_t r = 0; r < H; r++) {
        uint8_t *yr = y + (size_t)r * STRIDE;
        for (uint32_t c = 0; c < W; c++) {
            yr[c] = (uint8_t)(16u + (xorshift32() % 220u));
        }
    }
    for (uint32_t r = 0; r < H / 2u; r++) {
        uint8_t *uvr = uv + (size_t)r * STRIDE;
        for (uint32_t c = 0; c < W; c += 2u) {
            if (colorful) {
                uvr[c + 0u] = (uint8_t)(32u + (xorshift32() % 192u));
                uvr[c + 1u] = (uint8_t)(32u + (xorshift32() % 192u));
            } else {
                uvr[c + 0u] = 128u;
                uvr[c + 1u] = 128u;
            }
        }
    }
}

static void add_snow_band(uint8_t *y, uint8_t *uv, uint32_t r0, uint32_t r1)
{
    for (uint32_t r = r0; r < r1 && r < H; r++) {
        uint8_t *yr = y + (size_t)r * STRIDE;
        for (uint32_t c = 0; c < W; c++) {
            yr[c] = (uint8_t)(16u + (xorshift32() % 220u));
        }
    }
    for (uint32_t r = r0 / 2u; r < r1 / 2u && r < H / 2u; r++) {
        uint8_t *uvr = uv + (size_t)r * STRIDE;
        for (uint32_t c = 0; c < W; c += 2u) {
            uvr[c + 0u] = (uint8_t)(32u + (xorshift32() % 192u));
            uvr[c + 1u] = (uint8_t)(32u + (xorshift32() % 192u));
        }
    }
}

#define CHECK(cond, msg) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL [%s]: %s\n", test_name, msg); \
        return 1; \
    } \
} while (0)

int main(void)
{
    uint8_t *y  = (uint8_t *)malloc((size_t)STRIDE * H);
    uint8_t *uv = (uint8_t *)malloc((size_t)STRIDE * (H / 2u));
    if (!y || !uv) return 2;

    ofdm_nv12_qa_t qa;
    ofdm_nv12_qa_summary_t s;
    const char *test_name = "";

    /* 1. Continuous clean 720p60 stream */
    test_name = "clean_continuous_60fps";
    ofdm_nv12_qa_init(&qa, 1);
    for (int f = 0; f < 60; f++) {
        gen_clean_frame(y, uv, f);
        ofdm_nv12_qa_push_timed(&qa, y, uv, W, H, STRIDE, f * 16.667, -18.5);
    }
    ofdm_nv12_qa_finish(&qa, &s);
    ofdm_nv12_qa_free(&qa);
    printf("[%s] clean=%d/%d longest=%d (%.2fs) spat=%.3f/%.3f uv=%.2f snow_t=%.1f%% gaps=%d\n",
           test_name, s.clean_frames, s.frames, s.longest_run_frames, s.longest_run_ms * 1e-3,
           s.spat_r, s.spat_rv, s.uv_jit, s.snow_tile_pct, s.drop_gaps);
    CHECK(s.clean_frames == 60, "expected 60/60 clean");
    CHECK(s.bad_vis == 0, "expected 0 bad_vis");
    CHECK(s.longest_run_frames == 60, "expected longest_run=60");
    CHECK(s.run_count == 1 && s.drop_gaps == 0, "expected single unbroken run");
    CHECK(s.snow_tile_pct < 2.0, "expected near-zero snow tiles");
    CHECK(s.ttfc_ms == 0.0 && s.ttsl_ms == 0.0, "expected immediate TTFC/TTSL");

    /* 2. Full 720p60 colorful snow (must report 0 clean frames!) */
    test_name = "full_720p60_color_snow";
    ofdm_nv12_qa_init(&qa, 1);
    for (int f = 0; f < 60; f++) {
        gen_full_snow(y, uv, 1);
        ofdm_nv12_qa_push_timed(&qa, y, uv, W, H, STRIDE, f * 16.667, -6.5);
    }
    ofdm_nv12_qa_finish(&qa, &s);
    ofdm_nv12_qa_free(&qa);
    printf("[%s] clean=%d/%d longest=%d spat=%.3f/%.3f uv=%.2f snow_t=%.1f%% bad=%d\n",
           test_name, s.clean_frames, s.frames, s.longest_run_frames,
           s.spat_r, s.spat_rv, s.uv_jit, s.snow_tile_pct, s.bad_vis);
    CHECK(s.clean_frames == 0, "full snow must have 0 clean frames");
    CHECK(s.longest_run_frames == 0, "full snow must have longest_run=0");
    CHECK(s.snow_tile_pct > 95.0, "full snow must flag >95% snow tiles");
    CHECK(s.bad_vis == 60, "all 60 snow frames must be bad");

    /* 3. Grayscale luma-only snow */
    test_name = "grayscale_luma_snow";
    ofdm_nv12_qa_init(&qa, 1);
    for (int f = 0; f < 30; f++) {
        gen_full_snow(y, uv, 0);
        ofdm_nv12_qa_push_timed(&qa, y, uv, W, H, STRIDE, f * 16.667, -7.0);
    }
    ofdm_nv12_qa_finish(&qa, &s);
    ofdm_nv12_qa_free(&qa);
    printf("[%s] clean=%d/%d longest=%d spat=%.3f uv=%.2f snow_t=%.1f%%\n",
           test_name, s.clean_frames, s.frames, s.longest_run_frames, s.spat_r, s.uv_jit, s.snow_tile_pct);
    CHECK(s.clean_frames == 0 && s.longest_run_frames == 0, "grayscale snow must be rejected");
    CHECK(s.bad_spat == 30 && s.bad_tile == 30, "grayscale snow must fail spat & tile");

    /* 4. Partial-frame snow band (30% of screen is snow, 70% is clean!) */
    test_name = "partial_snow_band_30pct";
    ofdm_nv12_qa_init(&qa, 1);
    for (int f = 0; f < 30; f++) {
        gen_clean_frame(y, uv, f);
        add_snow_band(y, uv, 240u, 456u); /* ~33% of active height */
        ofdm_nv12_qa_push_timed(&qa, y, uv, W, H, STRIDE, f * 16.667, -10.5);
    }
    ofdm_nv12_qa_finish(&qa, &s);
    ofdm_nv12_qa_free(&qa);
    printf("[%s] clean=%d/%d longest=%d spat=%.3f uv=%.2f snow_t=%.1f%% bad_tile=%d\n",
           test_name, s.clean_frames, s.frames, s.longest_run_frames,
           s.spat_r, s.uv_jit, s.snow_tile_pct, s.bad_tile);
    CHECK(s.clean_frames == 0 && s.longest_run_frames == 0, "partial snowy band must be rejected");
    CHECK(s.snow_tile_pct >= 25.0 && s.bad_tile == 30, "tile detector must catch 30% snow band");

    /* 5. Choppy / gapped clean video: 25 clean, 120ms gap, 25 clean, 1 snow, 15 clean */
    test_name = "choppy_gapped_and_glitch";
    ofdm_nv12_qa_init(&qa, 1);
    double t = 500.0; /* 500ms acquisition delay */
    for (int f = 0; f < 25; f++, t += 16.667) {
        gen_clean_frame(y, uv, f);
        ofdm_nv12_qa_push_timed(&qa, y, uv, W, H, STRIDE, t, -16.0);
    }
    t += 120.0; /* drop gap! */
    for (int f = 25; f < 50; f++, t += 16.667) {
        gen_clean_frame(y, uv, f);
        ofdm_nv12_qa_push_timed(&qa, y, uv, W, H, STRIDE, t, -16.0);
    }
    gen_full_snow(y, uv, 1);
    ofdm_nv12_qa_push_timed(&qa, y, uv, W, H, STRIDE, t, -8.0);
    t += 16.667;
    for (int f = 51; f < 66; f++, t += 16.667) {
        gen_clean_frame(y, uv, f);
        ofdm_nv12_qa_push_timed(&qa, y, uv, W, H, STRIDE, t, -16.0);
    }
    ofdm_nv12_qa_finish(&qa, &s);
    ofdm_nv12_qa_free(&qa);
    printf("[%s] clean=%d/%d longest=%d runs=%d gaps=%d ttfc=%.0fms ttsl=%.0fms\n",
           test_name, s.clean_frames, s.frames, s.longest_run_frames, s.run_count, s.drop_gaps,
           s.ttfc_ms, s.ttsl_ms);
    CHECK(s.clean_frames == 65 && s.bad_vis == 1, "expected 65 clean, 1 snow");
    CHECK(s.longest_run_frames == 25, "gap/snow must break stretch -> longest_run=25");
    CHECK(s.run_count == 3, "expected 3 distinct clean runs");
    CHECK(s.drop_gaps == 1, "expected 1 drop gap");
    CHECK(s.ttfc_ms >= 499.0 && s.ttfc_ms <= 501.0, "expected TTFC=500ms");
    CHECK(s.ttsl_ms < 0.0, "expected TTSL=-1 (never hit 30 consecutive)");

    /* 6. Solid flat green frame (blank) */
    test_name = "solid_flat_blank";
    ofdm_nv12_qa_init(&qa, 1);
    memset(y, 120, (size_t)STRIDE * H);
    memset(uv, 64, (size_t)STRIDE * (H / 2u));
    for (int f = 0; f < 10; f++) {
        ofdm_nv12_qa_push_timed(&qa, y, uv, W, H, STRIDE, f * 16.667, -20.0);
    }
    ofdm_nv12_qa_finish(&qa, &s);
    ofdm_nv12_qa_free(&qa);
    printf("[%s] clean=%d/%d bad_blank=%d frozen=%d\n",
           test_name, s.clean_frames, s.frames, s.bad_blank, s.frozen);
    CHECK(s.clean_frames == 0 && s.bad_blank == 10, "solid flat frame must fail as blank");

    free(y);
    free(uv);
    printf("ALL NV12 QA UNIT TESTS PASSED!\n");
    return 0;
}
