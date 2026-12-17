/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Unpack Sparrow2 IQ44 / IQ44_20M stream bytes to int16 I/Q pairs. */
#ifndef OFDM_IQ_H
#define OFDM_IQ_H

#include <stddef.h>
#include <stdint.h>

/* Unpack n IQ44 bytes ((I4 << 4) | Q4, signed two's complement nibbles shifted right by `shift`)
 * into n int16 I/Q pairs (2*n int16_t values), scaled to full-range int16 for the OpenOFDM resampler. */
void ofdm_unpack_iq44(const uint8_t *src, size_t n, uint8_t shift, int16_t *dst);

/* Unpack n IQ88 samples (2*n bytes: [int8_t I, int8_t Q] pairs) into n int16 I/Q pairs. */
void ofdm_unpack_iq88(const uint8_t *src, size_t n, uint8_t shift, int16_t *dst);

/* Unpack n IQ66 samples (3 bytes per 2 samples, 6+6-bit packed) into n int16 I/Q pairs. */
void ofdm_unpack_iq66(const uint8_t *src, size_t n, uint8_t shift, int16_t *dst);

/* Host reference of the Cortex-M7 3:2 decimation + IQ44 packer (30.72 MS/s -> 20.48 MS/s).
 * Returns number of packed bytes written (2 * (n_in / 3)). */
size_t ofdm_pack_iq44_20m_ref(const int16_t *iq_in, size_t n_in, uint8_t shift, uint8_t *out);

/* Host reference of the Cortex-M7 direct IQ44 packer (bw=5 tap=1, 30.72 MS/s).
 * Returns number of packed bytes written (n_in). */
size_t ofdm_pack_iq44_30m_ref(const int16_t *iq_in, size_t n_in, uint8_t shift, uint8_t *out);

/* Host reference of the Cortex-M7 direct IQ66 packer (native RXDFE 27.000 MS/s, 3 bytes / 2 samples).
 * Returns number of samples packed (n_in & ~1u); writes (n_out / 2) * 3 bytes to out. */
size_t ofdm_pack_iq66_27m_ref(const int16_t *iq_in, size_t n_in, uint8_t shift, uint8_t *out);

#endif /* OFDM_IQ_H */
