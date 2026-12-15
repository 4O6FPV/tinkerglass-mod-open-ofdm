/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Rational polyphase resampler + DC canceller + mixer (ported from fpvDROID native/dsp/hdz/resample.*).
 * Generalized to support Sparrow2 20.48 MS/s, 30.72 MS/s, and RTL8812BU/hdz_tx 40 MS/s inputs. */
#ifndef HDZ_RESAMPLE_H
#define HDZ_RESAMPLE_H

#include <stddef.h>
#include <stdint.h>
#include "hdz_mode.h"

#define HDZ_RS_TAPS  4
#define HDZ_RS_BLOCK 4096

#if defined(__aarch64__)
#include <arm_neon.h>
#define HDZ_RING_F16_SCALE 16.0f
typedef struct { float16_t re, im; } hdz_cf16_t;
#endif

typedef struct { float re, im; } hdz_cf_t;

typedef struct {
    int      up, down;
    double   in_hz;
    double   cycles_per_sample;
    float   *h;        /* up * HDZ_RS_TAPS */
    float    re[HDZ_RS_TAPS - 1 + HDZ_RS_BLOCK];
    float    im[HDZ_RS_TAPS - 1 + HDZ_RS_BLOCK];
    float    osc_r[HDZ_RS_BLOCK];
    float    osc_i[HDZ_RS_BLOCK];
    int      fill;
    int64_t  t;
    uint64_t n;
    int32_t  sum_i, sum_q;
    double   mean_i, mean_q;
    int      dc_blocks;
    /* IQ44 path: output j of a period of `up` uses phase (j*down)%up at input offset (j*down)/up; jof: j of a phase.
     * s_off and hs (that phase's taps) run 3 outputs into the next period, so 4 outputs go at once across its end */
    uint16_t *s_ph, *s_off, *jof;
    float    *hs;
} hdz_resampler_t;

void   hdz_ramp(float *cr, float *ci, int n, double a, double b);
int    hdz_resampler_init(hdz_resampler_t *rs, uint32_t in_hz, double offset_hz, hdz_band_t band);
void   hdz_resampler_free(hdz_resampler_t *rs);
void   hdz_resampler_reset_dc(hdz_resampler_t *rs);
size_t hdz_resampler_capacity(const hdz_resampler_t *rs, size_t pairs);
size_t hdz_resampler_process(hdz_resampler_t *rs, const int16_t *iq, size_t pairs, hdz_cf_t *out);
/* iq44/iq66/iq88: one radio frame's bytes; shift: its header's (iqp_frame_hdr.shift) */
size_t hdz_resampler_process_iq44(hdz_resampler_t *rs, const uint8_t *iq44, size_t pairs, unsigned shift, hdz_cf_t *out);
size_t hdz_resampler_process_iq66(hdz_resampler_t *rs, const uint8_t *iq66, size_t pairs, unsigned shift, hdz_cf_t *out);
size_t hdz_resampler_process_iq88(hdz_resampler_t *rs, const uint8_t *iq88, size_t pairs, unsigned shift, hdz_cf_t *out);
#if defined(__aarch64__)
size_t hdz_resampler_process_iq44_f16(hdz_resampler_t *rs, const uint8_t *iq44, size_t pairs, unsigned shift, hdz_cf16_t *out);
size_t hdz_resampler_process_iq66_f16(hdz_resampler_t *rs, const uint8_t *iq66, size_t pairs, unsigned shift, hdz_cf16_t *out);
size_t hdz_resampler_process_iq88_f16(hdz_resampler_t *rs, const uint8_t *iq88, size_t pairs, unsigned shift, hdz_cf16_t *out);
#endif

#endif /* HDZ_RESAMPLE_H */
