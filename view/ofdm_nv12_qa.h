/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * ofdm_nv12_qa.h — Clean-room decoded NV12 pixel-quality & continuous-stretch analyzer.
 *
 * Evaluates actual decoded image quality on every NV12 video frame (excluding the top 16 px
 * and bottom 48 px HUD bar, and skipping uniform black splash screens):
 *   - y_std         : luma standard deviation (catches solid black/green/blank frames)
 *   - spat_r        : horizontal 2-px Pearson correlation (catches snow/static vs structured video)
 *   - spat_rv       : vertical 4-px Pearson correlation (catches line-tearing / horizontal stripe snow)
 *   - uv_jit        : horizontal chroma neighbor MAD (catches colorful snow / chroma blowout)
 *   - snow_tile_pct : percentage of 8x6 (48) screen tiles classified as snowy/corrupted
 *                     (catches partial-frame DCT snow bands / macroblock corruption)
 *   - inter_med     : median inter-frame luma MAD (catches uncorrelated snow flicker & frozen frames)
 *   - clean / runs  : unbroken continuous stretches of CLEAN (non-snow, non-blank, non-gapped) frames,
 *                     longest continuous stretch (frames & seconds), drop gaps, TTFC & TTSL,
 *                     and per-second timeline breakdown.
 *   - save_best / save_worst / save_mid : optionally saves best, worst, and mid-longest-stretch
 *                     frames as RGB P6 PPM for visual inspection.
 */
#ifndef OFDM_NV12_QA_H
#define OFDM_NV12_QA_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define OFDM_QA_TX        8u
#define OFDM_QA_TY        6u
#define OFDM_QA_NTILES    (OFDM_QA_TX * OFDM_QA_TY)
#define OFDM_QA_MAX_SECS  120u

typedef struct {
    int     total;
    int     clean;
    int     snow;
    double  sum_spat_r;
    double  sum_uv_jit;
    double  sum_snow_tile;
    double  sum_evm;
    int     evm_n;
    double  max_gap_ms;
} ofdm_nv12_qa_sec_t;

typedef struct {
    int     frames;
    int     splash;
    int     clean_frames;
    int     bad_vis;
    int     bad_blank;
    int     bad_spat;
    int     bad_uv;
    int     bad_tile;
    int     bad_flick;
    int     frozen;

    double  y_std;
    double  spat_r;
    double  spat_rv;
    double  uv_jit;
    double  snow_tile_pct;
    double  inter_med;
    double  inter_mean;

    /* Continuous non-snow stretch metrics */
    int     longest_run_frames;
    double  longest_run_ms;
    double  longest_run_start_ms;
    double  longest_run_end_ms;
    int     run_count;
    int     drop_gaps;
    double  ttfc_ms;        /* time to first clean frame (-1 if none) */
    double  ttsl_ms;        /* time to first sustained clean stretch >= 30 frames (-1 if none) */
    double  dur_ms;         /* span / configured duration (ms) */
    int     n_secs;

    int     best_idx;
    double  best_score;
    double  best_ys, best_sr, best_srv, best_uv, best_snow_pct;
    int     worst_idx;
    double  worst_score;
    double  worst_ys, worst_sr, worst_srv, worst_uv, worst_snow_pct;
    int     mid_idx;
    double  mid_t_ms;
    double  mid_ys, mid_sr, mid_srv, mid_uv, mid_snow_pct;
} ofdm_nv12_qa_summary_t;

typedef struct {
    uint8_t *prev_grid;
    size_t   prev_grid_n;
    uint32_t prev_w;
    uint32_t prev_h;

    double  *mads;
    size_t   mads_n;
    size_t   mads_cap;

    const char *save_best_path;
    const char *save_worst_path;
    const char *save_mid_path;
    uint8_t *best_y, *best_uv;
    size_t   best_cap;
    uint32_t best_w, best_h;
    uint8_t *worst_y, *worst_uv;
    size_t   worst_cap;
    uint32_t worst_w, worst_h;
    uint8_t *mid_y, *mid_uv;
    size_t   mid_cap;
    uint32_t mid_w, mid_h;

    int      best_idx, worst_idx, mid_idx;
    double   best_score, best_ys, best_sr, best_srv, best_uv_j, best_snow_pct;
    double   worst_score, worst_ys, worst_sr, worst_srv, worst_uv_j, worst_snow_pct;
    double   mid_t_ms, mid_ys, mid_sr, mid_srv, mid_uv_j, mid_snow_pct;

    /* Per-frame classification thresholds (populated with sane defaults in init) */
    double   min_y_std;
    double   min_spat_r;
    double   min_spat_rv;
    double   max_uv_jit;
    double   max_snow_tile_pct;
    double   max_inter_flick;
    double   max_gap_ms;        /* 0 = auto (28 ms for 60/90fps, 60 ms for 1080p30) */
    int      sustained_frames;  /* default 30 frames (~0.5 s @ 60fps) for TTSL */

    int      frames;
    int      splash;
    int      clean_frames;
    int      bad_vis;
    int      bad_blank;
    int      bad_spat;
    int      bad_uv;
    int      bad_tile;
    int      bad_flick;
    int      frozen;
    int      quiet;

    double   sum_y_std;
    double   sum_spat_r;
    double   sum_spat_rv;
    double   sum_uv_jit;
    double   sum_snow_tile;
    double   sum_inter;

    /* Continuous stretch state */
    int      have_frame_t;
    double   last_frame_t_ms;
    int      prev_was_clean;
    int      seen_clean;
    double   ttfc_ms;
    double   ttsl_ms;
    int      cur_run_frames;
    double   cur_run_start_ms;
    double   cur_run_last_ms;
    int      longest_run_frames;
    double   longest_run_ms;
    double   longest_run_start_ms;
    double   longest_run_end_ms;
    int      run_count;
    int      drop_gaps;
    double   max_t_ms;
    double   forced_dur_ms;

    ofdm_nv12_qa_sec_t secs[OFDM_QA_MAX_SECS];
    int      max_sec_idx;
} ofdm_nv12_qa_t;

static inline int ofdm_nv12_qa_cmp_dbl(const void *a, const void *b)
{
    double da = *(const double *)a, db = *(const double *)b;
    return (da < db) ? -1 : ((da > db) ? 1 : 0);
}

static inline uint8_t ofdm_nv12_qa_clamp_u8(int v)
{
    if (v < 0) return 0u;
    if (v > 255) return 255u;
    return (uint8_t)v;
}

static inline void ofdm_nv12_qa_save_ppm(const char *path,
                                         const uint8_t *y, const uint8_t *uv,
                                         uint32_t w, uint32_t h)
{
    FILE *fo = fopen(path, "wb");
    if (!fo) return;
    fprintf(fo, "P6\n%u %u\n255\n", w, h);
    uint8_t *row = (uint8_t *)malloc((size_t)w * 3u);
    if (!row) { fclose(fo); return; }
    for (uint32_t r = 0u; r < h; r++) {
        const uint8_t *yr  = y + (size_t)r * w;
        const uint8_t *uvr = uv + (size_t)(r >> 1) * w;
        for (uint32_t c = 0u; c < w; c++) {
            int yv = (int)yr[c] - 16;
            int u  = (int)uvr[(c & ~1u) + 0u] - 128;
            int v  = (int)uvr[(c & ~1u) + 1u] - 128;
            int c298 = 298 * yv;
            row[3u * c + 0u] = ofdm_nv12_qa_clamp_u8((c298 + 409 * v + 128) >> 8);
            row[3u * c + 1u] = ofdm_nv12_qa_clamp_u8((c298 - 100 * u - 208 * v + 128) >> 8);
            row[3u * c + 2u] = ofdm_nv12_qa_clamp_u8((c298 + 516 * u + 128) >> 8);
        }
        (void)fwrite(row, 1u, (size_t)w * 3u, fo);
    }
    free(row);
    fclose(fo);
}

static inline void ofdm_nv12_qa_init(ofdm_nv12_qa_t *qa, int quiet)
{
    memset(qa, 0, sizeof *qa);
    qa->quiet             = quiet;
    qa->best_idx          = -1;
    qa->worst_idx         = -1;
    qa->mid_idx           = -1;
    qa->best_score        = -1e9;
    qa->worst_score       = +1e9;
    qa->ttfc_ms           = -1.0;
    qa->ttsl_ms           = -1.0;
    qa->max_sec_idx       = -1;
    /* Anti-snow clean-frame classification defaults */
    qa->min_y_std         = 14.0;
    qa->min_spat_r        = 0.72;
    qa->min_spat_rv       = 0.65;
    qa->max_uv_jit        = 12.0;
    qa->max_snow_tile_pct = 15.0;
    qa->max_inter_flick   = 35.0;
    qa->max_gap_ms        = 0.0;  /* auto: 28 ms (<= 60fps), 60 ms (1080p30) */
    qa->sustained_frames  = 30;
}

static inline void ofdm_nv12_qa_set_save_paths(ofdm_nv12_qa_t *qa,
                                               const char *best_ppm,
                                               const char *worst_ppm)
{
    qa->save_best_path  = best_ppm;
    qa->save_worst_path = worst_ppm;
}

static inline void ofdm_nv12_qa_set_mid_path(ofdm_nv12_qa_t *qa, const char *mid_ppm)
{
    qa->save_mid_path = mid_ppm;
}

static inline void ofdm_nv12_qa_set_duration_ms(ofdm_nv12_qa_t *qa, double dur_ms)
{
    qa->forced_dur_ms = dur_ms;
}

static inline void ofdm_nv12_qa_free(ofdm_nv12_qa_t *qa)
{
    free(qa->prev_grid);
    free(qa->mads);
    free(qa->best_y);
    free(qa->worst_y);
    free(qa->mid_y);
    qa->prev_grid = NULL;
    qa->mads      = NULL;
    qa->best_y    = NULL;
    qa->best_uv   = NULL;
    qa->worst_y   = NULL;
    qa->worst_uv  = NULL;
    qa->mid_y     = NULL;
    qa->mid_uv    = NULL;
}

static inline void ofdm_nv12_qa_copy_tight(uint8_t **dst_buf, uint8_t **dst_uv, size_t *dst_cap,
                                           uint32_t *dst_w, uint32_t *dst_h,
                                           const uint8_t *y_buf, const uint8_t *uv_buf,
                                           uint32_t w, uint32_t h, uint32_t stride)
{
    size_t y_sz = (size_t)w * h;
    size_t uv_sz = y_sz / 2u;
    size_t tot = y_sz + uv_sz;
    if (tot > *dst_cap) {
        uint8_t *nb = (uint8_t *)realloc(*dst_buf, tot);
        if (!nb) return;
        *dst_buf = nb;
        *dst_cap = tot;
    }
    uint8_t *dy = *dst_buf;
    uint8_t *duv = dy + y_sz;
    for (uint32_t r = 0u; r < h; r++) {
        memcpy(dy + (size_t)r * w, y_buf + (size_t)r * stride, w);
    }
    for (uint32_t r = 0u; r < h / 2u; r++) {
        memcpy(duv + (size_t)r * w, uv_buf + (size_t)r * stride, w);
    }
    *dst_uv = duv;
    *dst_w  = w;
    *dst_h  = h;
}

static inline void ofdm_nv12_qa_push_timed(ofdm_nv12_qa_t *qa,
                                           const uint8_t *y_buf, const uint8_t *uv_buf,
                                           uint32_t w, uint32_t h, uint32_t stride,
                                           double t_ms, double evm_db)
{
    if (!y_buf || !uv_buf || w < 64u || h < 64u || stride < w) return;

    /* Sample active image excluding top 16 px & bottom 48 px HUD bar (4x4 stride) */
    uint32_t r_start = 16u;
    uint32_t r_end   = (h > 64u) ? (h - 48u) : h;
    uint32_t c_start = 16u;
    uint32_t c_end   = (w > 36u) ? (w - 18u) : w;
    uint32_t r_span  = (r_end > r_start) ? (r_end - r_start) : 1u;
    uint32_t c_span  = (c_end > c_start) ? (c_end - c_start) : 1u;

    size_t grid_cap = ((size_t)h / 4u + 1u) * ((size_t)w / 4u + 1u);
    uint8_t *cur_grid = (uint8_t *)malloc(grid_cap);
    if (!cur_grid) return;

    double sx = 0.0, sy = 0.0, sxx = 0.0, syy = 0.0, sxy = 0.0;
    double vsx = 0.0, vsy = 0.0, vsxx = 0.0, vsyy = 0.0, vsxy = 0.0;
    size_t cnt = 0u, vcnt = 0u, bg16_cnt = 0u;

    double t_sx[OFDM_QA_NTILES] = {0}, t_sy[OFDM_QA_NTILES] = {0};
    double t_sxx[OFDM_QA_NTILES] = {0}, t_syy[OFDM_QA_NTILES] = {0}, t_sxy[OFDM_QA_NTILES] = {0};
    uint32_t t_cnt[OFDM_QA_NTILES] = {0};

    for (uint32_t r = r_start; r < r_end; r += 4u) {
        const uint8_t *row = y_buf + (size_t)r * stride;
        const uint8_t *row_dn = (r + 2u < r_end) ? (y_buf + (size_t)(r + 2u) * stride) : NULL;
        uint32_t ty = ((r - r_start) * OFDM_QA_TY) / r_span;
        if (ty >= OFDM_QA_TY) ty = OFDM_QA_TY - 1u;
        uint32_t tbase = ty * OFDM_QA_TX;
        for (uint32_t c = c_start; c < c_end; c += 4u) {
            uint8_t pa = row[c], pb = row[c + 2u];
            if (pa == 16u) bg16_cnt++;
            double a = (double)pa, b = (double)pb;
            sx += a; sy += b;
            sxx += a * a; syy += b * b; sxy += a * b;
            cur_grid[cnt++] = pa;

            uint32_t tx = ((c - c_start) * OFDM_QA_TX) / c_span;
            if (tx >= OFDM_QA_TX) tx = OFDM_QA_TX - 1u;
            uint32_t ti = tbase + tx;
            t_sx[ti]  += a;     t_sy[ti]  += b;
            t_sxx[ti] += a * a; t_syy[ti] += b * b; t_sxy[ti] += a * b;
            t_cnt[ti]++;

            if (row_dn) {
                double d = (double)row_dn[c];
                vsx += a; vsy += d;
                vsxx += a * a; vsyy += d * d; vsxy += a * d;
                vcnt++;
            }
        }
    }

    double uv_sum = 0.0;
    size_t uv_cnt = 0u;
    double t_uv_sum[OFDM_QA_NTILES] = {0};
    uint32_t t_uv_cnt[OFDM_QA_NTILES] = {0};
    uint32_t hh = h / 2u;
    uint32_t ur_start = 8u;
    uint32_t ur_end = (hh > 32u) ? (hh - 24u) : hh;
    uint32_t ur_span = (ur_end > ur_start) ? (ur_end - ur_start) : 1u;
    uint32_t uc_end = (w > 21u) ? (w - 16u) : w;
    uint32_t uc_span = (uc_end > 16u) ? (uc_end - 16u) : 1u;
    for (uint32_t r = ur_start; r < ur_end; r += 2u) {
        const uint8_t *uv = uv_buf + (size_t)r * stride;
        uint32_t ty = ((r - ur_start) * OFDM_QA_TY) / ur_span;
        if (ty >= OFDM_QA_TY) ty = OFDM_QA_TY - 1u;
        uint32_t tbase = ty * OFDM_QA_TX;
        for (uint32_t c = 16u; c + 5u < uc_end; c += 4u) {
            int du = (int)uv[c + 4u] - (int)uv[c + 0u];
            int dv = (int)uv[c + 5u] - (int)uv[c + 1u];
            double j = (double)(du < 0 ? -du : du) + (double)(dv < 0 ? -dv : dv);
            uv_sum += j;
            uv_cnt += 2u;

            uint32_t tx = ((c - 16u) * OFDM_QA_TX) / uc_span;
            if (tx >= OFDM_QA_TX) tx = OFDM_QA_TX - 1u;
            uint32_t ti = tbase + tx;
            t_uv_sum[ti] += j;
            t_uv_cnt[ti] += 2u;
        }
    }
    double uv_jit = (uv_cnt > 0u) ? (uv_sum / (double)uv_cnt) : 0.0;

    /* Skip uniform black splash screens (>= 92% exact Y=16 and flat UV=128) */
    if (cnt > 0u && (double)bg16_cnt / (double)cnt >= 0.92 && uv_jit < 0.01) {
        qa->splash++;
        free(cur_grid);
        return;
    }

    double mx = sx / (double)cnt, my = sy / (double)cnt;
    double vx = sxx / (double)cnt - mx * mx; if (vx < 0.0) vx = 0.0;
    double vy = syy / (double)cnt - my * my; if (vy < 0.0) vy = 0.0;
    double cov = sxy / (double)cnt - mx * my;
    double y_std = sqrt(vx);
    double spat_r = (vx > 1e-6 && vy > 1e-6) ? (cov / sqrt(vx * vy)) : 0.0;

    double spat_rv = spat_r;
    if (vcnt > 0u) {
        double vmx = vsx / (double)vcnt, vmy = vsy / (double)vcnt;
        double vvx = vsxx / (double)vcnt - vmx * vmx; if (vvx < 0.0) vvx = 0.0;
        double vvy = vsyy / (double)vcnt - vmy * vmy; if (vvy < 0.0) vvy = 0.0;
        double vcov = vsxy / (double)vcnt - vmx * vmy;
        spat_rv = (vvx > 1e-6 && vvy > 1e-6) ? (vcov / sqrt(vvx * vvy)) : 0.0;
    }

    /* Tile-level snow detection: catches partial-frame snowy bands & corrupted DCT blocks */
    uint32_t active_tiles = 0u, snowy_tiles = 0u;
    for (uint32_t ti = 0u; ti < OFDM_QA_NTILES; ti++) {
        if (t_cnt[ti] < 16u) continue;
        active_tiles++;
        double tn = (double)t_cnt[ti];
        double tmx = t_sx[ti] / tn, tmy = t_sy[ti] / tn;
        double tvx = t_sxx[ti] / tn - tmx * tmx; if (tvx < 0.0) tvx = 0.0;
        double tvy = t_syy[ti] / tn - tmy * tmy; if (tvy < 0.0) tvy = 0.0;
        double tcov = t_sxy[ti] / tn - tmx * tmy;
        double t_sr = (tvx > 1e-6 && tvy > 1e-6) ? (tcov / sqrt(tvx * tvy)) : 1.0;
        double t_uv = (t_uv_cnt[ti] > 0u) ? (t_uv_sum[ti] / (double)t_uv_cnt[ti]) : 0.0;
        if (t_uv > 14.0 || (tvx > 144.0 && t_sr < 0.50)) {
            snowy_tiles++;
        }
    }
    double snow_tile_pct = active_tiles ? (100.0 * (double)snowy_tiles / (double)active_tiles) : 0.0;

    /* Inter-frame luma MAD */
    int have_mad = 0;
    double inter_mad = 0.0;
    if (qa->prev_grid && qa->prev_w == w && qa->prev_h == h && qa->prev_grid_n == cnt) {
        double mad = 0.0;
        for (size_t i = 0u; i < cnt; i++) {
            int d = (int)cur_grid[i] - (int)qa->prev_grid[i];
            mad += (double)(d < 0 ? -d : d);
        }
        mad /= (double)cnt;
        inter_mad = mad;
        have_mad = 1;
        qa->sum_inter += mad;
        if (qa->mads_n >= qa->mads_cap) {
            qa->mads_cap = qa->mads_cap ? (qa->mads_cap * 2u) : 128u;
            qa->mads = (double *)realloc(qa->mads, qa->mads_cap * sizeof(double));
        }
        if (qa->mads) qa->mads[qa->mads_n++] = mad;
        if (mad < 0.05) qa->frozen++;
    }
    free(qa->prev_grid);
    qa->prev_grid   = cur_grid;
    qa->prev_grid_n = cnt;
    qa->prev_w      = w;
    qa->prev_h      = h;

    /* Timing & gap check */
    double gap_lim = (qa->max_gap_ms > 0.0) ? qa->max_gap_ms : ((h >= 1000u) ? 60.0 : 28.0);
    double dt_ms = qa->have_frame_t ? (t_ms - qa->last_frame_t_ms) : 0.0;
    if (dt_ms < 0.0) dt_ms = 0.0;
    int is_gap = (qa->have_frame_t && dt_ms > gap_lim);
    if (t_ms > qa->max_t_ms) qa->max_t_ms = t_ms;

    /* Per-frame clean vs snow classification */
    int f_blank = (y_std < qa->min_y_std);
    int f_spat  = (spat_r < qa->min_spat_r || spat_rv < qa->min_spat_rv);
    int f_uv    = (uv_jit > qa->max_uv_jit);
    int f_tile  = (snow_tile_pct > qa->max_snow_tile_pct);
    int f_flick = (have_mad && qa->prev_was_clean && !is_gap && inter_mad > qa->max_inter_flick);
    int is_clean = !(f_blank || f_spat || f_uv || f_tile || f_flick);

    qa->sum_y_std     += y_std;
    qa->sum_spat_r    += spat_r;
    qa->sum_spat_rv   += spat_rv;
    qa->sum_uv_jit    += uv_jit;
    qa->sum_snow_tile += snow_tile_pct;

    if (!is_clean) {
        if (f_blank) qa->bad_blank++;
        if (f_spat)  qa->bad_spat++;
        if (f_uv)    qa->bad_uv++;
        if (f_tile)  qa->bad_tile++;
        if (f_flick) qa->bad_flick++;
        if (!qa->quiet && qa->bad_vis < 8) {
            fprintf(stderr,
                    "[video-qa] BAD frame=%d t=%.2fs y_std=%.1f spat_r=%.3f spat_rv=%.3f "
                    "uv_jit=%.2f snow_tile=%.1f%% inter=%.1f\n",
                    qa->frames, t_ms * 1e-3, y_std, spat_r, spat_rv, uv_jit, snow_tile_pct, inter_mad);
        }
        qa->bad_vis++;
        qa->cur_run_frames = 0;
        qa->prev_was_clean = 0;
    } else {
        qa->clean_frames++;
        if (!qa->seen_clean) {
            qa->seen_clean = 1;
            qa->ttfc_ms = t_ms;
        }
        if (qa->cur_run_frames == 0 || is_gap) {
            if (is_gap && qa->cur_run_frames > 0) qa->drop_gaps++;
            qa->run_count++;
            qa->cur_run_frames   = 1;
            qa->cur_run_start_ms = t_ms;
            qa->cur_run_last_ms  = t_ms;
        } else {
            qa->cur_run_frames++;
            qa->cur_run_last_ms = t_ms;
        }
        if (qa->ttsl_ms < 0.0 && qa->cur_run_frames >= qa->sustained_frames) {
            qa->ttsl_ms = qa->cur_run_start_ms;
        }
        if (qa->cur_run_frames > qa->longest_run_frames) {
            qa->longest_run_frames   = qa->cur_run_frames;
            qa->longest_run_start_ms = qa->cur_run_start_ms;
            qa->longest_run_end_ms   = qa->cur_run_last_ms;
            /* Span includes one frame period (~16.67ms @ 60fps, ~33.33ms @ 30fps) */
            double fper = (h >= 1000u) ? 33.333 : 16.667;
            qa->longest_run_ms = (qa->cur_run_last_ms - qa->cur_run_start_ms) + fper;

            /* Snapshot a representative frame from inside the longest clean stretch */
            if (qa->mid_idx < 0 || qa->cur_run_frames == 15 ||
                (qa->cur_run_frames >= 30 && (qa->cur_run_frames % 30) == 15)) {
                qa->mid_idx      = qa->frames;
                qa->mid_t_ms     = t_ms;
                qa->mid_ys       = y_std;
                qa->mid_sr       = spat_r;
                qa->mid_srv      = spat_rv;
                qa->mid_uv_j     = uv_jit;
                qa->mid_snow_pct = snow_tile_pct;
                if (qa->save_mid_path) {
                    ofdm_nv12_qa_copy_tight(&qa->mid_y, &qa->mid_uv, &qa->mid_cap,
                                            &qa->mid_w, &qa->mid_h, y_buf, uv_buf, w, h, stride);
                }
            }
        }
        qa->prev_was_clean = 1;
    }

    if (qa->seen_clean && is_gap && !is_clean) {
        qa->drop_gaps++;
    }
    qa->have_frame_t    = 1;
    qa->last_frame_t_ms = t_ms;

    /* Per-second timeline bucket */
    int sidx = (int)(t_ms / 1000.0);
    if (sidx < 0) sidx = 0;
    if (sidx >= (int)OFDM_QA_MAX_SECS) sidx = (int)OFDM_QA_MAX_SECS - 1;
    if (sidx > qa->max_sec_idx) qa->max_sec_idx = sidx;
    ofdm_nv12_qa_sec_t *sb = &qa->secs[sidx];
    sb->total++;
    if (is_clean) sb->clean++;
    else sb->snow++;
    sb->sum_spat_r    += spat_r;
    sb->sum_uv_jit    += uv_jit;
    sb->sum_snow_tile += snow_tile_pct;
    if (evm_db < -0.01) {
        sb->sum_evm += evm_db;
        sb->evm_n++;
    }
    if (dt_ms > sb->max_gap_ms) sb->max_gap_ms = dt_ms;

    /* Best / worst visual quality score */
    double score = 0.5 * (spat_r + spat_rv) - 0.03 * uv_jit - 0.015 * snow_tile_pct
                 - ((y_std < 15.0) ? ((15.0 - y_std) * 0.08) : 0.0);
    if (score > qa->best_score) {
        qa->best_score    = score;
        qa->best_idx      = qa->frames;
        qa->best_ys       = y_std;
        qa->best_sr       = spat_r;
        qa->best_srv      = spat_rv;
        qa->best_uv_j     = uv_jit;
        qa->best_snow_pct = snow_tile_pct;
        if (qa->save_best_path) {
            ofdm_nv12_qa_copy_tight(&qa->best_y, &qa->best_uv, &qa->best_cap,
                                    &qa->best_w, &qa->best_h, y_buf, uv_buf, w, h, stride);
        }
    }
    if (score < qa->worst_score) {
        qa->worst_score    = score;
        qa->worst_idx      = qa->frames;
        qa->worst_ys       = y_std;
        qa->worst_sr       = spat_r;
        qa->worst_srv      = spat_rv;
        qa->worst_uv_j     = uv_jit;
        qa->worst_snow_pct = snow_tile_pct;
        if (qa->save_worst_path) {
            ofdm_nv12_qa_copy_tight(&qa->worst_y, &qa->worst_uv, &qa->worst_cap,
                                    &qa->worst_w, &qa->worst_h, y_buf, uv_buf, w, h, stride);
        }
    }
    qa->frames++;
}

static inline void ofdm_nv12_qa_push(ofdm_nv12_qa_t *qa,
                                     const uint8_t *y_buf, const uint8_t *uv_buf,
                                     uint32_t w, uint32_t h, uint32_t stride)
{
    double fper = (h >= 1000u) ? 33.3333 : 16.6667;
    ofdm_nv12_qa_push_timed(qa, y_buf, uv_buf, w, h, stride, (double)qa->frames * fper, 0.0);
}

static inline void ofdm_nv12_qa_finish(ofdm_nv12_qa_t *qa, ofdm_nv12_qa_summary_t *out)
{
    if (qa->save_best_path && qa->best_y && qa->best_w > 0u && qa->best_h > 0u) {
        ofdm_nv12_qa_save_ppm(qa->save_best_path, qa->best_y, qa->best_uv, qa->best_w, qa->best_h);
    }
    if (qa->save_worst_path && qa->worst_y && qa->worst_w > 0u && qa->worst_h > 0u) {
        ofdm_nv12_qa_save_ppm(qa->save_worst_path, qa->worst_y, qa->worst_uv, qa->worst_w, qa->worst_h);
    }
    if (qa->save_mid_path && qa->mid_y && qa->mid_w > 0u && qa->mid_h > 0u) {
        ofdm_nv12_qa_save_ppm(qa->save_mid_path, qa->mid_y, qa->mid_uv, qa->mid_w, qa->mid_h);
    }
    double inter_mean = (qa->mads_n > 0u) ? (qa->sum_inter / (double)qa->mads_n) : 0.0;
    double inter_med  = 0.0;
    if (qa->mads_n > 0u && qa->mads) {
        qsort(qa->mads, qa->mads_n, sizeof(double), ofdm_nv12_qa_cmp_dbl);
        inter_med = qa->mads[qa->mads_n / 2u];
    }
    double dur_ms = (qa->forced_dur_ms > 0.0) ? qa->forced_dur_ms : qa->max_t_ms;
    int n_secs = qa->max_sec_idx + 1;
    if (qa->forced_dur_ms > 0.0) {
        int fsecs = (int)ceil(qa->forced_dur_ms / 1000.0);
        if (fsecs > (int)OFDM_QA_MAX_SECS) fsecs = (int)OFDM_QA_MAX_SECS;
        if (fsecs > n_secs) n_secs = fsecs;
    }
    if (out) {
        out->frames               = qa->frames;
        out->splash               = qa->splash;
        out->clean_frames         = qa->clean_frames;
        out->bad_vis              = qa->bad_vis;
        out->bad_blank            = qa->bad_blank;
        out->bad_spat             = qa->bad_spat;
        out->bad_uv               = qa->bad_uv;
        out->bad_tile             = qa->bad_tile;
        out->bad_flick            = qa->bad_flick;
        out->frozen               = qa->frozen;
        out->y_std                = qa->frames ? (qa->sum_y_std     / (double)qa->frames) : 0.0;
        out->spat_r               = qa->frames ? (qa->sum_spat_r    / (double)qa->frames) : 0.0;
        out->spat_rv              = qa->frames ? (qa->sum_spat_rv   / (double)qa->frames) : 0.0;
        out->uv_jit               = qa->frames ? (qa->sum_uv_jit    / (double)qa->frames) : 0.0;
        out->snow_tile_pct        = qa->frames ? (qa->sum_snow_tile / (double)qa->frames) : 0.0;
        out->inter_med            = inter_med;
        out->inter_mean           = inter_mean;
        out->longest_run_frames   = qa->longest_run_frames;
        out->longest_run_ms       = qa->longest_run_ms;
        out->longest_run_start_ms = qa->longest_run_start_ms;
        out->longest_run_end_ms   = qa->longest_run_end_ms;
        out->run_count            = qa->run_count;
        out->drop_gaps            = qa->drop_gaps;
        out->ttfc_ms              = qa->ttfc_ms;
        out->ttsl_ms              = qa->ttsl_ms;
        out->dur_ms               = dur_ms;
        out->n_secs               = n_secs;
        out->best_idx             = qa->best_idx;
        out->best_score           = qa->best_score;
        out->best_ys              = qa->best_ys;
        out->best_sr              = qa->best_sr;
        out->best_srv             = qa->best_srv;
        out->best_uv              = qa->best_uv_j;
        out->best_snow_pct        = qa->best_snow_pct;
        out->worst_idx            = qa->worst_idx;
        out->worst_score          = qa->worst_score;
        out->worst_ys             = qa->worst_ys;
        out->worst_sr             = qa->worst_sr;
        out->worst_srv            = qa->worst_srv;
        out->worst_uv             = qa->worst_uv_j;
        out->worst_snow_pct       = qa->worst_snow_pct;
        out->mid_idx              = qa->mid_idx;
        out->mid_t_ms             = qa->mid_t_ms;
        out->mid_ys               = qa->mid_ys;
        out->mid_sr               = qa->mid_sr;
        out->mid_srv              = qa->mid_srv;
        out->mid_uv               = qa->mid_uv_j;
        out->mid_snow_pct         = qa->mid_snow_pct;
    }
}

#endif /* OFDM_NV12_QA_H */
