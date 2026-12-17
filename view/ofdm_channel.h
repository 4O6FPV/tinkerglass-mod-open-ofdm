/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Comb pilot channel estimation & interpolation (ported from fpvDROID native/dsp/hdz/channel.cpp). */
#ifndef OFDM_CHANNEL_H
#define OFDM_CHANNEL_H

#include "ofdm_mode.h"

void ofdm_channel_gain(const float *h2r, const float *h2i, const float *cnt,
                      float dc, ofdm_band_t band, float noise_pw,
                      float *amp, float *ur, float *ui,
                      float *g_re, float *g_im, float *a2);

#endif /* OFDM_CHANNEL_H */
