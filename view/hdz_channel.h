/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Comb pilot channel estimation & interpolation (ported from fpvDROID native/dsp/hdz/channel.cpp). */
#ifndef HDZ_CHANNEL_H
#define HDZ_CHANNEL_H

#include "hdz_mode.h"

void hdz_channel_gain(const float *h2r, const float *h2i, const float *cnt,
                      float dc, hdz_band_t band, float noise_pw,
                      float *amp, float *ur, float *ui,
                      float *g_re, float *g_im, float *a2);

#endif /* HDZ_CHANNEL_H */
