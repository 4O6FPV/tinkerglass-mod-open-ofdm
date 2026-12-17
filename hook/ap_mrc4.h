// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * ap_mrc4.h — Sparrow2 AP/CP 4-antenna coherent Maximal-Ratio Combining (MRC4)
 *
 * Reads RXDFE 4-antenna 8-bit I/Q records ({ I0, Q0, I1, Q1, I2, Q2, I3, Q3 } as int8,
 * 8 bytes per 30.72 MS/s sample when all 4 antennas are armed with pk_cal_align()) and writes
 * combined 16-bit I/Q ([Q:i16 | I:i16], 4 bytes per sample, full 16-bit sum scale) to linear
 * LK SRAM for CP offload.
 *
 * Pure integer + Thumb-2 SIMD: zero floating point, zero libc, bit-identical host fallback.
 */
#ifndef TG_OPEN_OFDM_AP_MRC4_H
#define TG_OPEN_OFDM_AP_MRC4_H

#ifndef IQP_NO_STDINT
#include <stdint.h>
#endif
#include "../view/iq_pack.h"

typedef struct {
    /* First 6 words loaded via ldmia in ap_mrc4_combine_w_span — keep order & alignment! */
    uint32_t wr01, wr23;      /* packed int16 [wr1 | wr0], [wr3 | wr2] */
    uint32_t wi01, wi23;      /* packed int16 [wi1 | wi0], [wi3 | wi2] */
    uint32_t nwi01, nwi23;    /* packed int16 [-wi1 | -wi0], [-wi3 | -wi2] */
    int32_t  cr[4], ci[4];    /* smoothed cross-correlation with ref */
    uint32_t p[4];            /* smoothed signal power */
    int16_t  wr[4], wi[4];    /* Q7 complex weights: |w| <= 127, sum(|wr|+|wi|) <= 254 */
    uint32_t have;
    uint32_t ref;
    uint32_t rf_peak;         /* max(|I|, |Q|) across all 4 chains on 12-bit (int8 << 4) scale */
} ap_mrc4_t;

static inline void ap_mrc4_pack_weights(ap_mrc4_t *m)
{
    m->wr01  = ((uint32_t)(uint16_t)m->wr[0]) | ((uint32_t)(uint16_t)m->wr[1] << 16);
    m->wr23  = ((uint32_t)(uint16_t)m->wr[2]) | ((uint32_t)(uint16_t)m->wr[3] << 16);
    m->wi01  = ((uint32_t)(uint16_t)m->wi[0]) | ((uint32_t)(uint16_t)m->wi[1] << 16);
    m->wi23  = ((uint32_t)(uint16_t)m->wi[2]) | ((uint32_t)(uint16_t)m->wi[3] << 16);
    m->nwi01 = ((uint32_t)(uint16_t)(-m->wi[0])) | ((uint32_t)(uint16_t)(-m->wi[1]) << 16);
    m->nwi23 = ((uint32_t)(uint16_t)(-m->wi[2])) | ((uint32_t)(uint16_t)(-m->wi[3]) << 16);
}

static inline void ap_mrc4_reset(ap_mrc4_t *m)
{
    for (uint32_t a = 0u; a < 4u; a++) {
        m->cr[a] = 0;
        m->ci[a] = 0;
        m->p[a]  = 0u;
        m->wr[a] = (a == 2u) ? 127 : 0;
        m->wi[a] = 0;
    }
    m->have    = 0u;
    m->ref     = 2u;
    m->rf_peak = 0u;
    ap_mrc4_pack_weights(m);
}

static inline uint32_t ap_mrc4_sample_stats(const uint32_t *ring_base, uint32_t ring_len,
                                            uint32_t rd_bytes, uint32_t n_in, uint32_t ref,
                                            uint32_t p_out[4], int32_t cr_out[4], int32_t ci_out[4],
                                            uint32_t clip_out[4])
{
    uint32_t pk8 = 0u;
    for (uint32_t a = 0u; a < 4u; a++) {
        p_out[a] = 0u;
        cr_out[a] = 0;
        ci_out[a] = 0;
        clip_out[a] = 0u;
    }
    const uint32_t stride_bytes = 367u * 8u; /* coprime stride, 64 samples across frame (~320 Hz) */
    uint32_t off = rd_bytes;
    uint32_t sampled = 0u;
    for (uint32_t k = 0u; k < n_in && sampled < 64u; k += 367u, sampled++) {
        const uint32_t w0 = ring_base[off >> 2];
        const uint32_t w1 = ring_base[(off >> 2) + 1u];
        int32_t si[4], sq[4];
        si[0] = (int8_t)(w0 & 0xffu);
        sq[0] = (int8_t)((w0 >> 8) & 0xffu);
        si[1] = (int8_t)((w0 >> 16) & 0xffu);
        sq[1] = (int8_t)(w0 >> 24);
        si[2] = (int8_t)(w1 & 0xffu);
        sq[2] = (int8_t)((w1 >> 8) & 0xffu);
        si[3] = (int8_t)((w1 >> 16) & 0xffu);
        sq[3] = (int8_t)(w1 >> 24);
        const int32_t ri = si[ref], rq = sq[ref];
        for (uint32_t a = 0u; a < 4u; a++) {
            const int32_t i = si[a], q = sq[a];
            const uint32_t ai = (uint32_t)(i < 0 ? -i : i);
            const uint32_t aq = (uint32_t)(q < 0 ? -q : q);
            if (ai > pk8) pk8 = ai;
            if (aq > pk8) pk8 = aq;
            if (ai >= 118u || aq >= 118u) clip_out[a]++;
            p_out[a]  += (uint32_t)(i * i + q * q);
            cr_out[a] += i * ri + q * rq;
            ci_out[a] += q * ri - i * rq;
        }
        off += stride_bytes;
        while (off >= ring_len) off -= ring_len;
    }
    return pk8 << 4;
}

static inline void ap_mrc4_update(ap_mrc4_t *m, const uint32_t *ring_base, uint32_t ring_len,
                                  uint32_t rd_bytes, uint32_t n_in)
{
    if (n_in == 0u || ring_len == 0u) return;

    uint32_t clip[4];
    for (int pass = 0; pass < 2; pass++) {
        uint32_t p_new[4];
        int32_t cr_new[4], ci_new[4];
        m->rf_peak = ap_mrc4_sample_stats(ring_base, ring_len, rd_bytes, n_in, m->ref, p_new, cr_new, ci_new, clip);
        if (!m->have) {
            for (uint32_t a = 0u; a < 4u; a++) {
                m->p[a]  = p_new[a];
                m->cr[a] = cr_new[a];
                m->ci[a] = ci_new[a];
            }
            m->have = 1u;
        } else {
            for (uint32_t a = 0u; a < 4u; a++) {
                m->p[a]  = (m->p[a] * 3u + p_new[a]) >> 2;
                m->cr[a] = (m->cr[a] * 3 + cr_new[a]) >> 2;
                m->ci[a] = (m->ci[a] * 3 + ci_new[a]) >> 2;
            }
        }

        uint32_t best = m->ref;
        uint32_t best_clean = 4u;
        for (uint32_t a = 0u; a < 4u; a++) {
            if (m->p[a] > m->p[best]) best = a;
            if (clip[a] < 2u && (best_clean == 4u || m->p[a] > m->p[best_clean])) best_clean = a;
        }

        const uint32_t cur = m->ref;
        uint32_t next_ref = cur;
        if (clip[cur] >= 2u && best_clean < 4u && m->p[best_clean] >= 1400u && m->p[best_clean] >= m->p[cur] / 64u) {
            next_ref = best_clean;
        } else {
            const uint32_t cand = (best_clean < 4u && m->p[best_clean] >= 1400u && m->p[best_clean] >= m->p[best] / 64u) ? best_clean : best;
            if (cand != cur && m->p[cand] > m->p[cur] * 4u) next_ref = cand;
        }
        if (next_ref == cur) break;
        m->ref = next_ref;
        m->have = 0u;
    }

    int32_t ca_r[4], ca_i[4];
    uint32_t any_clean = 0u, max_clean_p = 0u;
    for (uint32_t a = 0u; a < 4u; a++) {
        if (clip[a] < 2u) {
            any_clean = 1u;
            if (m->p[a] > max_clean_p) max_clean_p = m->p[a];
        }
    }

    uint32_t s_sum = 0u, s_top = 0u;
    for (uint32_t a = 0u; a < 4u; a++) {
        if (any_clean && clip[a] >= 2u && max_clean_p >= 1400u && max_clean_p >= m->p[a] / 64u) {
            ca_r[a] = 0;
            ca_i[a] = 0;
        } else {
            ca_r[a] = m->cr[a];
            ca_i[a] = -m->ci[a];
        }
        const uint32_t ar = (uint32_t)(ca_r[a] < 0 ? -ca_r[a] : ca_r[a]);
        const uint32_t ai = (uint32_t)(ca_i[a] < 0 ? -ca_i[a] : ca_i[a]);
        s_sum += ar + ai;
        if (ar > s_top) s_top = ar;
        if (ai > s_top) s_top = ai;
    }

    if (s_sum == 0u || s_top == 0u) {
        for (uint32_t a = 0u; a < 4u; a++) {
            m->wr[a] = (a == m->ref) ? 127 : 0;
            m->wi[a] = 0;
        }
        ap_mrc4_pack_weights(m);
        return;
    }

    const uint32_t bits = 32u - (uint32_t)__builtin_clz(s_sum);
    if (bits > 15u) {
        const uint32_t sh = bits - 15u;
        s_sum = 0u;
        s_top = 0u;
        for (uint32_t a = 0u; a < 4u; a++) {
            ca_r[a] >>= sh;
            ca_i[a] >>= sh;
            const uint32_t ar = (uint32_t)(ca_r[a] < 0 ? -ca_r[a] : ca_r[a]);
            const uint32_t ai = (uint32_t)(ca_i[a] < 0 ? -ca_i[a] : ca_i[a]);
            s_sum += ar + ai;
            if (ar > s_top) s_top = ar;
            if (ai > s_top) s_top = ai;
        }
    }

    if (s_sum == 0u || s_top == 0u) {
        for (uint32_t a = 0u; a < 4u; a++) {
            m->wr[a] = (a == m->ref) ? 127 : 0;
            m->wi[a] = 0;
        }
        ap_mrc4_pack_weights(m);
        return;
    }

    const uint32_t d1 = (254u * 65536u) / s_sum;
    const uint32_t d2 = (127u * 65536u) / s_top;
    const int32_t g16 = (int32_t)(d1 < d2 ? d1 : d2);
    for (uint32_t a = 0u; a < 4u; a++) {
        m->wr[a] = (int16_t)((ca_r[a] * g16) / 65536);
        m->wi[a] = (int16_t)((ca_i[a] * g16) / 65536);
    }
    ap_mrc4_pack_weights(m);
}

#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
__attribute__((noinline, naked))
static void ap_mrc4_combine_w_span(const uint32_t *src __attribute__((unused)),
                                   uint32_t *dst __attribute__((unused)),
                                   uint32_t n __attribute__((unused)),
                                   const uint32_t *w __attribute__((unused)))
{
    __asm__ volatile(
        "push    {r4-r11, lr}\n\t"
        "bic     r12, r2, #1\n\t"
        "add     r12, r1, r12, lsl #2\n\t"
        "push    {r2, r12}\n\t"
        "ldmia   r3, {r4, r5, r6, r7, r8, r9}\n\t"
        "cmp     r1, r12\n\t"
        "bhs     2f\n\t"
        "1:\n\t"
        "pld     [r0, #160]\n\t"
        "ldrd    r3, r10, [r0], #8\n\t"
        "sxtb16  r11, r3\n\t"
        "sxtb16  r12, r3, ror #8\n\t"
        "smuad   r3, r11, r4\n\t"
        "smuad   lr, r12, r4\n\t"
        "smlad   lr, r11, r6, lr\n\t"
        "sxtb16  r11, r10\n\t"
        "smlad   r3, r12, r8, r3\n\t"
        "sxtb16  r12, r10, ror #8\n\t"
        "smlad   r3, r11, r5, r3\n\t"
        "smlad   lr, r12, r5, lr\n\t"
        "smlad   lr, r11, r7, lr\n\t"
        "smlad   r3, r12, r9, r3\n\t"
        "pkhbt   r2, r3, lr, lsl #16\n\t"
        "ldrd    r3, r10, [r0], #8\n\t"
        "sxtb16  r11, r3\n\t"
        "sxtb16  r12, r3, ror #8\n\t"
        "smuad   r3, r11, r4\n\t"
        "smuad   lr, r12, r4\n\t"
        "smlad   lr, r11, r6, lr\n\t"
        "sxtb16  r11, r10\n\t"
        "smlad   r3, r12, r8, r3\n\t"
        "sxtb16  r12, r10, ror #8\n\t"
        "smlad   r3, r11, r5, r3\n\t"
        "smlad   lr, r12, r5, lr\n\t"
        "smlad   lr, r11, r7, lr\n\t"
        "smlad   r3, r12, r9, r3\n\t"
        "pkhbt   r3, r3, lr, lsl #16\n\t"
        "ldr     r10, [sp, #4]\n\t"
        "strd    r2, r3, [r1], #8\n\t"
        "cmp     r1, r10\n\t"
        "blo     1b\n\t"
        "2:\n\t"
        "ldr     r2, [sp, #0]\n\t"
        "tst     r2, #1\n\t"
        "beq     3f\n\t"
        "ldrd    r3, r10, [r0], #8\n\t"
        "sxtb16  r11, r3\n\t"
        "sxtb16  r12, r3, ror #8\n\t"
        "smuad   r3, r11, r4\n\t"
        "smuad   lr, r12, r4\n\t"
        "smlad   lr, r11, r6, lr\n\t"
        "sxtb16  r11, r10\n\t"
        "smlad   r3, r12, r8, r3\n\t"
        "sxtb16  r12, r10, ror #8\n\t"
        "smlad   r3, r11, r5, r3\n\t"
        "smlad   lr, r12, r5, lr\n\t"
        "smlad   lr, r11, r7, lr\n\t"
        "smlad   r3, r12, r9, r3\n\t"
        "pkhbt   r3, r3, lr, lsl #16\n\t"
        "str     r3, [r1], #4\n\t"
        "3:\n\t"
        "add     sp, sp, #8\n\t"
        "pop     {r4-r11, pc}\n\t"
    );
}
#else
static inline void ap_mrc4_combine_w_span(const uint32_t *src, uint32_t *dst, uint32_t n, const uint32_t w[6])
{
    const int32_t wr0 = (int16_t)(w[0] & 0xffffu), wr1 = (int16_t)(w[0] >> 16);
    const int32_t wr2 = (int16_t)(w[1] & 0xffffu), wr3 = (int16_t)(w[1] >> 16);
    const int32_t wi0 = (int16_t)(w[2] & 0xffffu), wi1 = (int16_t)(w[2] >> 16);
    const int32_t wi2 = (int16_t)(w[3] & 0xffffu), wi3 = (int16_t)(w[3] >> 16);
    for (uint32_t k = 0u; k < n; k++) {
        const uint32_t w0 = src[2u * k];
        const uint32_t w1 = src[2u * k + 1u];
        const int32_t i0 = (int8_t)(w0 & 0xffu),        q0 = (int8_t)((w0 >> 8) & 0xffu);
        const int32_t i1 = (int8_t)((w0 >> 16) & 0xffu), q1 = (int8_t)(w0 >> 24);
        const int32_t i2 = (int8_t)(w1 & 0xffu),        q2 = (int8_t)((w1 >> 8) & 0xffu);
        const int32_t i3 = (int8_t)((w1 >> 16) & 0xffu), q3 = (int8_t)(w1 >> 24);
        const int32_t oi = wr0 * i0 + wr1 * i1 + wr2 * i2 + wr3 * i3 - wi0 * q0 - wi1 * q1 - wi2 * q2 - wi3 * q3;
        const int32_t oq = wr0 * q0 + wr1 * q1 + wr2 * q2 + wr3 * q3 + wi0 * i0 + wi1 * i1 + wi2 * i2 + wi3 * i3;
        dst[k] = ((uint32_t)(uint16_t)(int16_t)oi) | ((uint32_t)(uint16_t)(int16_t)oq << 16);
    }
}
#endif

static inline void ap_mrc4_combine_span_ring(const uint32_t *w, const uint32_t *ring_base, uint32_t ring_len,
                                             uint32_t rd_bytes, uint32_t n_in, uint32_t *dst_linear)
{
    uint32_t off = rd_bytes;
    uint32_t rem = n_in;
    uint32_t *dst = dst_linear;
    while (rem > 0u) {
        uint32_t span = (ring_len - off) >> 3;
        if (span == 0u) { off = 0u; continue; }
        if (span > rem) span = rem;
        ap_mrc4_combine_w_span(ring_base + (off >> 2), dst, span, w);
        dst += span;
        rem -= span;
        off += span << 3;
        if (off >= ring_len) off = 0u;
    }
}

static inline uint32_t ap_mrc4_combine_packed(const uint32_t *w, const uint32_t *ring_base, uint32_t ring_len,
                                                uint32_t rd_bytes, uint32_t n_in, uint32_t *dst_linear)
{
    ap_mrc4_combine_span_ring(w, ring_base, ring_len, rd_bytes, n_in, dst_linear);
    uint32_t pk = 0u;
    for (uint32_t i = 0u; i < n_in; i += 64u) {
        const uint32_t x = dst_linear[i];
        IQP_PEAK_UPDATE(pk, x);
    }
    return pk >> 4;
}

static inline uint32_t ap_mrc4_combine(const ap_mrc4_t *m, const uint32_t *ring_base, uint32_t ring_len,
                                         uint32_t rd_bytes, uint32_t n_in, uint32_t *dst_linear)
{
    return ap_mrc4_combine_packed(&m->wr01, ring_base, ring_len, rd_bytes, n_in, dst_linear);
}

#endif /* TG_OPEN_OFDM_AP_MRC4_H */
