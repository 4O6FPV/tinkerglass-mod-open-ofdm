/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Unpack Sparrow2 IQ44 / IQ44_20M stream bytes to int16 I/Q pairs. */
#include "hdz_iq.h"
#include "iq_pack.h"

void hdz_unpack_iq44(const uint8_t *src, size_t n, uint8_t shift, int16_t *dst) {
    /* Reconstruct cell center (2*q + 1) scaled into int16 headroom. Using fixed scale << 10
     * keeps signal amplitude normalized across shift changes (like AGC) while preserving sign. */
    (void)shift;
    for (size_t i = 0; i < n; i++) {
        uint8_t b = src[i];
        int32_t iv = (int32_t)(int8_t)(b & 0xf0u) >> 4;        /* -8 .. +7 */
        int32_t qv = (int32_t)(int8_t)((b & 0x0fu) << 4) >> 4; /* -8 .. +7 */
        dst[2 * i]     = (int16_t)((2 * iv + 1) * 1024);
        dst[2 * i + 1] = (int16_t)((2 * qv + 1) * 1024);
    }
}

size_t hdz_pack_iq44_20m_ref(const int16_t *iq_in, size_t n_in, uint8_t shift, uint8_t *out) {
    size_t n_out = 0;
    for (size_t i = 0; i + 2 < n_in; i += 3) {
        uint32_t s0 = ((uint32_t)(uint16_t)iq_in[2 * i])     | ((uint32_t)(uint16_t)iq_in[2 * i + 1] << 16);
        uint32_t s1 = ((uint32_t)(uint16_t)iq_in[2 * i + 2]) | ((uint32_t)(uint16_t)iq_in[2 * i + 3] << 16);
        uint32_t s2 = ((uint32_t)(uint16_t)iq_in[2 * i + 4]) | ((uint32_t)(uint16_t)iq_in[2 * i + 5] << 16);
        uint32_t o0 = iqp_shadd16(s0, iqp_shadd16(s0, s1));
        uint32_t o1 = iqp_shadd16(s2, iqp_shadd16(s1, s2));
        out[n_out++] = (uint8_t)iqp_b44_sat(o0, shift);
        out[n_out++] = (uint8_t)iqp_b44_sat(o1, shift);
    }
    return n_out;
}

size_t hdz_pack_iq44_30m_ref(const int16_t *iq_in, size_t n_in, uint8_t shift, uint8_t *out) {
    for (size_t i = 0; i < n_in; i++) {
        uint32_t s = ((uint32_t)(uint16_t)iq_in[2 * i]) | ((uint32_t)(uint16_t)iq_in[2 * i + 1] << 16);
        out[i] = (uint8_t)iqp_b44_sat(s, shift);
    }
    return n_in;
}
