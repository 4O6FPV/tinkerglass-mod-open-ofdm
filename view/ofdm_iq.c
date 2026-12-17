/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Unpack Sparrow2 IQ44 / IQ44_20M stream bytes to int16 I/Q pairs. */
#include "ofdm_iq.h"
#include "iq_pack.h"

void ofdm_unpack_iq44(const uint8_t *src, size_t n, uint8_t shift, int16_t *dst) {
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

void ofdm_unpack_iq88(const uint8_t *src, size_t n, uint8_t shift, int16_t *dst) {
    /* Reconstruct cell center (2*v + 1) * 64 into int16 headroom (max 255*64 = 16320). */
    (void)shift;
    for (size_t i = 0; i < n; i++) {
        int32_t iv = (int32_t)(int8_t)src[2u * i];
        int32_t qv = (int32_t)(int8_t)src[2u * i + 1u];
        dst[2u * i]      = (int16_t)((2 * iv + 1) * 64);
        dst[2u * i + 1u] = (int16_t)((2 * qv + 1) * 64);
    }
}

void ofdm_unpack_iq66(const uint8_t *src, size_t n, uint8_t shift, int16_t *dst) {
    /* Reconstruct cell center (2*v + 1) * 256 into int16 headroom (max 63*256 = 16128). */
    (void)shift;
    size_t i = 0;
    for (; i + 1 < n; i += 2) {
        const uint8_t *p = src + (i >> 1) * 3u;
        const uint32_t w = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
        const int32_t i0 = (int32_t)(int8_t)((w & 0x3fu) << 2) >> 2;
        const int32_t q0 = (int32_t)(int8_t)(((w >> 6) & 0x3fu) << 2) >> 2;
        const int32_t i1 = (int32_t)(int8_t)(((w >> 12) & 0x3fu) << 2) >> 2;
        const int32_t q1 = (int32_t)(int8_t)(((w >> 18) & 0x3fu) << 2) >> 2;
        dst[2u * i]      = (int16_t)((2 * i0 + 1) * 256);
        dst[2u * i + 1u] = (int16_t)((2 * q0 + 1) * 256);
        dst[2u * i + 2u] = (int16_t)((2 * i1 + 1) * 256);
        dst[2u * i + 3u] = (int16_t)((2 * q1 + 1) * 256);
    }
    if (i < n) {
        const uint8_t *p = src + (i >> 1) * 3u;
        const uint32_t w = (uint32_t)p[0] | ((uint32_t)p[1] << 8);
        const int32_t i0 = (int32_t)(int8_t)((w & 0x3fu) << 2) >> 2;
        const int32_t q0 = (int32_t)(int8_t)(((w >> 6) & 0x3fu) << 2) >> 2;
        dst[2u * i]      = (int16_t)((2 * i0 + 1) * 256);
        dst[2u * i + 1u] = (int16_t)((2 * q0 + 1) * 256);
    }
}

size_t ofdm_pack_iq44_20m_ref(const int16_t *iq_in, size_t n_in, uint8_t shift, uint8_t *out) {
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

size_t ofdm_pack_iq44_30m_ref(const int16_t *iq_in, size_t n_in, uint8_t shift, uint8_t *out) {
    for (size_t i = 0; i < n_in; i++) {
        uint32_t s = ((uint32_t)(uint16_t)iq_in[2 * i]) | ((uint32_t)(uint16_t)iq_in[2 * i + 1] << 16);
        out[i] = (uint8_t)iqp_b44_sat(s, shift);
    }
    return n_in;
}

size_t ofdm_pack_iq66_27m_ref(const int16_t *iq_in, size_t n_in, uint8_t shift, uint8_t *out) {
    const size_t n_even = n_in & ~(size_t)1u;
    uint8_t *d = out;
    for (size_t i = 0; i < n_even; i += 2) {
        const uint32_t s0 = ((uint32_t)(uint16_t)iq_in[2u * i])      | ((uint32_t)(uint16_t)iq_in[2u * i + 1u] << 16);
        const uint32_t s1 = ((uint32_t)(uint16_t)iq_in[2u * i + 2u]) | ((uint32_t)(uint16_t)iq_in[2u * i + 3u] << 16);
        const uint32_t v  = iqp_b66_sat(s0, shift) | (iqp_b66_sat(s1, shift) << 12);
        d[0] = (uint8_t)(v & 0xffu);
        d[1] = (uint8_t)((v >> 8) & 0xffu);
        d[2] = (uint8_t)((v >> 16) & 0xffu);
        d += 3;
    }
    return n_even;
}
