/* SPDX-License-Identifier: GPL-2.0-or-later */
/* OpenOFDM OFDM FrontEnd (ported from fpvDROID/kepyur native/dsp/hdz/frontend.*). */
#ifndef OFDM_FRONTEND_H
#define OFDM_FRONTEND_H

#include <stddef.h>
#include <stdint.h>
#include "ofdm_datalink.h"
#include "ofdm_mode.h"
#include "ofdm_resample.h"

#define OFDM_EQ_NB 889
#define OFDM_EQ_NC 112

typedef struct {
    int               locked;
    int               conj;
    int               acq_d;
    float             acq_cp;
    float             acq_hole;
    float             acq_pil;
    double            carrier_hz;
    double            clock_ppm;
    double            evm_db;
    uint64_t          frames;
    uint64_t          dropped;
    uint64_t          held;
    float             snr_db;
    const ofdm_mode_t *mode;
    uint64_t          track_us, rot_us, eq_us, wait_us;
} ofdm_status_t;

typedef void (*ofdm_frame_cb_t)(void *ctx, const uint8_t *cells, size_t n_cells, const ofdm_mode_t *mode);
typedef void (*ofdm_row_cb_t)(void *ctx, int row, const uint8_t *row_cells, size_t n_cells, const ofdm_mode_t *mode);

typedef struct ofdm_frontend ofdm_frontend_t;

ofdm_frontend_t *ofdm_frontend_create(uint32_t in_hz, double offset_hz, int avg_cycles, ofdm_band_t band);
void            ofdm_frontend_destroy(ofdm_frontend_t *fe);
void            ofdm_frontend_push(ofdm_frontend_t *fe, const int16_t *iq, size_t pairs,
                                  ofdm_frame_cb_t on_frame, void *ctx);
void            ofdm_frontend_push_resampled(ofdm_frontend_t *fe, const ofdm_cf_t *y, size_t n,
                                            ofdm_frame_cb_t on_frame, void *ctx);
#if defined(__aarch64__)
void            ofdm_frontend_push_resampled_f16(ofdm_frontend_t *fe, const ofdm_cf16_t *y, size_t n,
                                                ofdm_frame_cb_t on_frame, void *ctx);
#endif
void            ofdm_frontend_push_iq44_direct(ofdm_frontend_t *fe, ofdm_resampler_t *rs,
                                              const uint8_t *iq44, size_t pairs, unsigned shift,
                                              ofdm_frame_cb_t on_frame, void *ctx);
void            ofdm_frontend_push_iq88_direct(ofdm_frontend_t *fe, ofdm_resampler_t *rs,
                                              const uint8_t *iq88, size_t pairs, unsigned shift,
                                              ofdm_frame_cb_t on_frame, void *ctx);
void            ofdm_frontend_push_iq66_direct(ofdm_frontend_t *fe, ofdm_resampler_t *rs,
                                              const uint8_t *iq66, size_t pairs, unsigned shift,
                                              ofdm_frame_cb_t on_frame, void *ctx);
/* Feed a pre-demodulated 480-byte Sparrow2 Phase C symbol packet directly into frame timing,
 * Viterbi OSD datalink, and 16-QAM cell descrambling (bypassing host resampler/FFT/equalizer). */
void            ofdm_frontend_push_s2_pkt(ofdm_frontend_t *fe, uint32_t sym_idx, uint8_t ph, uint8_t flags,
                                         uint16_t inner_q15, uint16_t evm_q15, float band_pwr,
                                         const int16_t dl_iq[6], const uint8_t nib[448],
                                         ofdm_frame_cb_t on_frame, void *ctx);
/* Optional streaming per-row callback fired from the equalizer thread as each macroblock row completes. */
void            ofdm_frontend_set_row_cb(ofdm_frontend_t *fe, ofdm_row_cb_t on_row, void *ctx);
/* The equalizer on a thread of its own (frames are then delivered on it); drain waits until it has caught up. */
int             ofdm_frontend_start_thread(ofdm_frontend_t *fe);
void            ofdm_frontend_drain(ofdm_frontend_t *fe);
void            ofdm_frontend_antenna_changed(ofdm_frontend_t *fe);
void            ofdm_frontend_status(const ofdm_frontend_t *fe, ofdm_status_t *out);
const ofdm_osd_t *ofdm_frontend_osd(const ofdm_frontend_t *fe);

#endif /* OFDM_FRONTEND_H */
