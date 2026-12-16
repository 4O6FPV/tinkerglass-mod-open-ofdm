/* SPDX-License-Identifier: GPL-2.0-or-later */
/* HDZero OFDM FrontEnd (ported from fpvDROID/kepyur native/dsp/hdz/frontend.*). */
#ifndef HDZ_FRONTEND_H
#define HDZ_FRONTEND_H

#include <stddef.h>
#include <stdint.h>
#include "hdz_datalink.h"
#include "hdz_mode.h"
#include "hdz_resample.h"

#define HDZ_EQ_NB 889
#define HDZ_EQ_NC 112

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
    const hdz_mode_t *mode;
    uint64_t          track_us, rot_us, eq_us, wait_us;
} hdz_status_t;

typedef void (*hdz_frame_cb_t)(void *ctx, const uint8_t *cells, size_t n_cells, const hdz_mode_t *mode);
typedef void (*hdz_row_cb_t)(void *ctx, int row, const uint8_t *row_cells, size_t n_cells, const hdz_mode_t *mode);

typedef struct hdz_frontend hdz_frontend_t;

hdz_frontend_t *hdz_frontend_create(uint32_t in_hz, double offset_hz, int avg_cycles, hdz_band_t band);
void            hdz_frontend_destroy(hdz_frontend_t *fe);
void            hdz_frontend_push(hdz_frontend_t *fe, const int16_t *iq, size_t pairs,
                                  hdz_frame_cb_t on_frame, void *ctx);
void            hdz_frontend_push_resampled(hdz_frontend_t *fe, const hdz_cf_t *y, size_t n,
                                            hdz_frame_cb_t on_frame, void *ctx);
#if defined(__aarch64__)
void            hdz_frontend_push_resampled_f16(hdz_frontend_t *fe, const hdz_cf16_t *y, size_t n,
                                                hdz_frame_cb_t on_frame, void *ctx);
#endif
void            hdz_frontend_push_iq44_direct(hdz_frontend_t *fe, hdz_resampler_t *rs,
                                              const uint8_t *iq44, size_t pairs, unsigned shift,
                                              hdz_frame_cb_t on_frame, void *ctx);
void            hdz_frontend_push_iq88_direct(hdz_frontend_t *fe, hdz_resampler_t *rs,
                                              const uint8_t *iq88, size_t pairs, unsigned shift,
                                              hdz_frame_cb_t on_frame, void *ctx);
void            hdz_frontend_push_iq66_direct(hdz_frontend_t *fe, hdz_resampler_t *rs,
                                              const uint8_t *iq66, size_t pairs, unsigned shift,
                                              hdz_frame_cb_t on_frame, void *ctx);
/* Feed a pre-demodulated 480-byte Sparrow2 Phase C symbol packet directly into frame timing,
 * Viterbi OSD datalink, and 16-QAM cell descrambling (bypassing host resampler/FFT/equalizer). */
void            hdz_frontend_push_s2_pkt(hdz_frontend_t *fe, uint32_t sym_idx, uint8_t ph, uint8_t flags,
                                         uint16_t inner_q15, uint16_t evm_q15, float band_pwr,
                                         const int16_t dl_iq[6], const uint8_t nib[448],
                                         hdz_frame_cb_t on_frame, void *ctx);
/* Optional streaming per-row callback fired from the equalizer thread as each macroblock row completes. */
void            hdz_frontend_set_row_cb(hdz_frontend_t *fe, hdz_row_cb_t on_row, void *ctx);
/* The equalizer on a thread of its own (frames are then delivered on it); drain waits until it has caught up. */
int             hdz_frontend_start_thread(hdz_frontend_t *fe);
void            hdz_frontend_drain(hdz_frontend_t *fe);
void            hdz_frontend_antenna_changed(hdz_frontend_t *fe);
void            hdz_frontend_status(const hdz_frontend_t *fe, hdz_status_t *out);
const hdz_osd_t *hdz_frontend_osd(const hdz_frontend_t *fe);

#endif /* HDZ_FRONTEND_H */
