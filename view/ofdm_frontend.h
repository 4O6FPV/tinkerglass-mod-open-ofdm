/* SPDX-License-Identifier: GPL-2.0-or-later */
/* OpenOFDM thin host frame/datalink assembler for Sparrow2-demodulated symbol packets
 * (frame timing, mode tracking, Viterbi OSD, and 16-QAM cell descrambling — zero host RF demodulation). */
#ifndef OFDM_FRONTEND_H
#define OFDM_FRONTEND_H

#include <stddef.h>
#include <stdint.h>
#include "ofdm_datalink.h"
#include "ofdm_mode.h"

#define OFDM_EQ_NB 889
#define OFDM_EQ_NC 112

typedef struct {
    int                locked;
    float              acq_cp;
    float              acq_hole;
    float              acq_pil;
    double             evm_db;
    uint64_t           frames;
    uint64_t           dropped;
    uint64_t           held;
    const ofdm_mode_t *mode;
} ofdm_status_t;

typedef void (*ofdm_frame_cb_t)(void *ctx, const uint8_t *cells, size_t n_cells, const ofdm_mode_t *mode);
/* row -1: a picture begins (and one that has had no on_frame is given up) */
typedef void (*ofdm_row_cb_t)(void *ctx, int row, const uint8_t *row_cells, size_t n_cells, const ofdm_mode_t *mode);

typedef struct ofdm_frontend ofdm_frontend_t;

ofdm_frontend_t  *ofdm_frontend_create(ofdm_band_t band);
void              ofdm_frontend_destroy(ofdm_frontend_t *fe);
/* Feed a pre-demodulated 480-byte Sparrow2 symbol packet into frame timing, Viterbi OSD, and 16-QAM descrambling. */
void              ofdm_frontend_push_s2_pkt(ofdm_frontend_t *fe, uint32_t sym_idx, uint8_t ph, uint8_t flags,
                                            uint16_t inner_q15, uint16_t evm_q15, float band_pwr,
                                            const int16_t dl_iq[6], const uint8_t nib[448],
                                            ofdm_frame_cb_t on_frame, void *ctx);
/* Optional streaming per-row callback fired as each macroblock row completes (and row == -1 on frame begin). */
void              ofdm_frontend_set_row_cb(ofdm_frontend_t *fe, ofdm_row_cb_t on_row, void *ctx);
void              ofdm_frontend_status(const ofdm_frontend_t *fe, ofdm_status_t *out);
const ofdm_osd_t *ofdm_frontend_osd(const ofdm_frontend_t *fe);

#endif /* OFDM_FRONTEND_H */
