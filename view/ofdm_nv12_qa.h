/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * ofdm_nv12_qa.h — Clean-room decoded NV12 pixel-quality analyzer.
 *
 * Evaluates actual decoded image quality on every NV12 video frame (excluding the bottom 48 px
 * HUD bar and skipping uniform black splash screens):
 *   - y_std     : luma standard deviation (catches solid black/green/blank frames)
 *   - spat_r    : horizontal 2-px Pearson correlation (catches snow/static vs structured video)
 *   - uv_jit    : horizontal chroma neighbor MAD (catches colorful snow / chroma blowout)
 *   - inter_med : median inter-frame luma MAD (catches uncorrelated snow & frozen frames)
 *   - bad_vis   : count of individual decoded frames failing visual checks
 *   - save_best / save_worst : optionally saves highest & lowest visual-score frames as RGB PPM
 */
#ifndef OFDM_NV12_QA_H
#define OFDM_NV12_QA_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    int     frames;
    int     splash;
    int     bad_vis;
    int     frozen;
    double  y_std;
    double  spat_r;
    double  uv_jit;
    double  inter_med;
    double  inter_mean;
    int     best_idx;
    double  best_score;
    double  best_ys, best_sr, best_uv;
    int     worst_idx;
    double  worst_score;
    double  worst_ys, worst_sr, worst_uv;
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
    uint8_t *best_y, *best_uv;
    size_t   best_cap;
    uint32_t best_w, best_h;
    uint8_t *worst_y, *worst_uv;
    size_t   worst_cap;
    uint32_t worst_w, worst_h;
    int      best_idx, worst_idx;
    double   best_score, best_ys, best_sr, best_uv_j;
    double   worst_score, worst_ys, worst_sr, worst_uv_j;

    int      frames;
    int      splash;
    int      bad_vis;
    int      frozen;
    int      quiet;
    double   sum_y_std;
    double   sum_spat_r;
    double   sum_uv_jit;
    double   sum_inter;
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
    qa->quiet       = quiet;
    qa->best_idx    = -1;
    qa->worst_idx   = -1;
    qa->best_score  = -1e9;
    qa->worst_score = +1e9;
}

static inline void ofdm_nv12_qa_set_save_paths(ofdm_nv12_qa_t *qa,
                                               const char *best_ppm,
                                               const char *worst_ppm)
{
    qa->save_best_path  = best_ppm;
    qa->save_worst_path = worst_ppm;
}

static inline void ofdm_nv12_qa_free(ofdm_nv12_qa_t *qa)
{
    free(qa->prev_grid);
    free(qa->mads);
    free(qa->best_y);
    free(qa->worst_y);
    qa->prev_grid = NULL;
    qa->mads      = NULL;
    qa->best_y    = NULL;
    qa->best_uv   = NULL;
    qa->worst_y   = NULL;
    qa->worst_uv  = NULL;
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

static inline void ofdm_nv12_qa_push(ofdm_nv12_qa_t *qa,
                                     const uint8_t *y_buf, const uint8_t *uv_buf,
                                     uint32_t w, uint32_t h, uint32_t stride)
{
    if (!y_buf || !uv_buf || w < 64u || h < 64u || stride < w) return;

    /* Sample active image excluding top 16 px & bottom 48 px HUD bar (4x4 stride) */
    uint32_t r_end = (h > 64u) ? (h - 48u) : h;
    uint32_t c_end = (w > 36u) ? (w - 18u) : w;
    size_t grid_cap = ((size_t)h / 4u + 1u) * ((size_t)w / 4u + 1u);
    uint8_t *cur_grid = (uint8_t *)malloc(grid_cap);
    if (!cur_grid) return;

    double sx = 0.0, sy = 0.0, sxx = 0.0, syy = 0.0, sxy = 0.0;
    size_t cnt = 0u, bg16_cnt = 0u;
    for (uint32_t r = 16u; r < r_end; r += 4u) {
        const uint8_t *row = y_buf + (size_t)r * stride;
        for (uint32_t c = 16u; c < c_end; c += 4u) {
            uint8_t pa = row[c], pb = row[c + 2u];
            if (pa == 16u) bg16_cnt++;
            double a = (double)pa, b = (double)pb;
            sx += a; sy += b;
            sxx += a * a; syy += b * b; sxy += a * b;
            cur_grid[cnt++] = pa;
        }
    }

    double uv_sum = 0.0;
    size_t uv_cnt = 0u;
    uint32_t hh = h / 2u;
    uint32_t ur_end = (hh > 32u) ? (hh - 24u) : hh;
    for (uint32_t r = 8u; r < ur_end; r += 2u) {
        const uint8_t *uv = uv_buf + (size_t)r * stride;
        for (uint32_t c = 16u; c + 5u < w - 16u; c += 4u) {
            int du = (int)uv[c + 4u] - (int)uv[c + 0u];
            int dv = (int)uv[c + 5u] - (int)uv[c + 1u];
            uv_sum += (double)(du < 0 ? -du : du) + (double)(dv < 0 ? -dv : dv);
            uv_cnt += 2u;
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

    if (qa->prev_grid && qa->prev_w == w && qa->prev_h == h && qa->prev_grid_n == cnt) {
        double mad = 0.0;
        for (size_t i = 0u; i < cnt; i++) {
            int d = (int)cur_grid[i] - (int)qa->prev_grid[i];
            mad += (double)(d < 0 ? -d : d);
        }
        mad /= (double)cnt;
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

    qa->sum_y_std  += y_std;
    qa->sum_spat_r += spat_r;
    qa->sum_uv_jit += uv_jit;
    if (y_std < 12.0 || spat_r < 0.55 || uv_jit > 16.0) {
        if (!qa->quiet && qa->bad_vis < 8) {
            fprintf(stderr, "[video-qa] BAD frame=%d y_std=%.1f spat_r=%.3f uv_jit=%.2f\n",
                    qa->frames, y_std, spat_r, uv_jit);
        }
        qa->bad_vis++;
    }
    double score = spat_r - 0.03 * uv_jit - ((y_std < 15.0) ? ((15.0 - y_std) * 0.08) : 0.0);
    if (score > qa->best_score) {
        qa->best_score = score;
        qa->best_idx   = qa->frames;
        qa->best_ys    = y_std;
        qa->best_sr    = spat_r;
        qa->best_uv_j  = uv_jit;
        if (qa->save_best_path) {
            ofdm_nv12_qa_copy_tight(&qa->best_y, &qa->best_uv, &qa->best_cap,
                                    &qa->best_w, &qa->best_h, y_buf, uv_buf, w, h, stride);
        }
    }
    if (score < qa->worst_score) {
        qa->worst_score = score;
        qa->worst_idx   = qa->frames;
        qa->worst_ys    = y_std;
        qa->worst_sr    = spat_r;
        qa->worst_uv_j  = uv_jit;
        if (qa->save_worst_path) {
            ofdm_nv12_qa_copy_tight(&qa->worst_y, &qa->worst_uv, &qa->worst_cap,
                                    &qa->worst_w, &qa->worst_h, y_buf, uv_buf, w, h, stride);
        }
    }
    qa->frames++;
}

static inline void ofdm_nv12_qa_finish(ofdm_nv12_qa_t *qa, ofdm_nv12_qa_summary_t *out)
{
    if (qa->save_best_path && qa->best_y && qa->best_w > 0u && qa->best_h > 0u) {
        ofdm_nv12_qa_save_ppm(qa->save_best_path, qa->best_y, qa->best_uv, qa->best_w, qa->best_h);
    }
    if (qa->save_worst_path && qa->worst_y && qa->worst_w > 0u && qa->worst_h > 0u) {
        ofdm_nv12_qa_save_ppm(qa->save_worst_path, qa->worst_y, qa->worst_uv, qa->worst_w, qa->worst_h);
    }
    double inter_mean = (qa->mads_n > 0u) ? (qa->sum_inter / (double)qa->mads_n) : 0.0;
    double inter_med  = 0.0;
    if (qa->mads_n > 0u && qa->mads) {
        qsort(qa->mads, qa->mads_n, sizeof(double), ofdm_nv12_qa_cmp_dbl);
        inter_med = qa->mads[qa->mads_n / 2u];
    }
    if (out) {
        out->frames      = qa->frames;
        out->splash      = qa->splash;
        out->bad_vis     = qa->bad_vis;
        out->frozen      = qa->frozen;
        out->y_std       = qa->frames ? (qa->sum_y_std  / (double)qa->frames) : 0.0;
        out->spat_r      = qa->frames ? (qa->sum_spat_r / (double)qa->frames) : 0.0;
        out->uv_jit      = qa->frames ? (qa->sum_uv_jit / (double)qa->frames) : 0.0;
        out->inter_med   = inter_med;
        out->inter_mean  = inter_mean;
        out->best_idx    = qa->best_idx;
        out->best_score  = qa->best_score;
        out->best_ys     = qa->best_ys;
        out->best_sr     = qa->best_sr;
        out->best_uv     = qa->best_uv_j;
        out->worst_idx   = qa->worst_idx;
        out->worst_score = qa->worst_score;
        out->worst_ys    = qa->worst_ys;
        out->worst_sr    = qa->worst_sr;
        out->worst_uv    = qa->worst_uv_j;
    }
}

#endif /* OFDM_NV12_QA_H */
