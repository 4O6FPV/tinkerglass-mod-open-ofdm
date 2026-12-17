/* SPDX-License-Identifier: MIT */
/* 225-phase 4-tap Kaiser-sinc (beta=2.5, fc=12.9 MHz) Q14 polyphase resampler: 30.72 MS/s -> 27.00 MS/s IQ88 / IQ44. */
#ifndef TG_OPEN_OFDM_CP_OFDM27_H
#define TG_OPEN_OFDM_CP_OFDM27_H

#ifndef IQP_NO_STDINT
#include <stdint.h>
#endif
#include "../view/iq_pack.h"

#if defined(__clang__)
#define CP_OFDM27_OPT_SIZE __attribute__((minsize))
#else
#define CP_OFDM27_OPT_SIZE __attribute__((optimize("Os")))
#endif

/* Auto-generated exact Q14 phases matching ofdm_resample.c (up=225, down=256, beta=2.5, fc=12.9 MHz, each phase sums to 16384) */
static const uint32_t g_ofdm27_taps[225][2] = {
    {0x33cb0744u, 0xfd780779u}, {0x33d20711u, 0xfd6d07b0u}, {0x33da06deu, 0xfd6107e7u}, {0x33e006abu, 0xfd56081fu},
    {0x33e50679u, 0xfd4b0857u}, {0x33ea0647u, 0xfd40088fu}, {0x33ef0615u, 0xfd3408c8u}, {0x33f305e3u, 0xfd290901u},
    {0x33f605b2u, 0xfd1d093bu}, {0x33f70582u, 0xfd120975u}, {0x33f80551u, 0xfd0709b0u}, {0x33f90521u, 0xfcfb09ebu},
    {0x33f804f2u, 0xfcf00a26u}, {0x33f804c2u, 0xfce40a62u}, {0x33f60493u, 0xfcd90a9eu}, {0x33f30465u, 0xfccd0adbu},
    {0x33f00436u, 0xfcc20b18u}, {0x33eb0409u, 0xfcb60b56u}, {0x33e703dbu, 0xfcab0b93u}, {0x33e103aeu, 0xfc9f0bd2u},
    {0x33db0381u, 0xfc940c10u}, {0x33d40355u, 0xfc880c4fu}, {0x33cb0329u, 0xfc7d0c8fu}, {0x33c402fdu, 0xfc710cceu},
    {0x33b902d2u, 0xfc660d0fu}, {0x33b002a7u, 0xfc5a0d4fu}, {0x33a4027du, 0xfc4f0d90u}, {0x33980253u, 0xfc440dd1u},
    {0x338c0229u, 0xfc380e13u}, {0x337e0200u, 0xfc2d0e55u}, {0x336f01d8u, 0xfc220e97u}, {0x336201afu, 0xfc160ed9u},
    {0x33520187u, 0xfc0b0f1cu}, {0x33410160u, 0xfc000f5fu}, {0x33300138u, 0xfbf50fa3u}, {0x331d0112u, 0xfbea0fe7u},
    {0x330b00ebu, 0xfbdf102bu}, {0x32f700c6u, 0xfbd4106fu}, {0x32e300a0u, 0xfbc910b4u}, {0x32cd007bu, 0xfbbf10f9u},
    {0x32b80056u, 0xfbb4113eu}, {0x32a10032u, 0xfba91184u}, {0x328a000eu, 0xfb9f11c9u}, {0x3271ffebu, 0xfb941210u},
    {0x3258ffc8u, 0xfb8a1256u}, {0x323effa6u, 0xfb80129cu}, {0x3223ff84u, 0xfb7612e3u}, {0x3208ff62u, 0xfb6c132au},
    {0x31ecff41u, 0xfb621371u}, {0x31cfff20u, 0xfb5813b9u}, {0x31b2ff00u, 0xfb4e1400u}, {0x3193fee0u, 0xfb451448u},
    {0x3174fec1u, 0xfb3b1490u}, {0x3154fea2u, 0xfb3214d8u}, {0x3134fe83u, 0xfb291520u}, {0x3112fe65u, 0xfb201569u},
    {0x30f1fe47u, 0xfb1715b1u}, {0x30cefe2au, 0xfb0e15fau}, {0x30abfe0du, 0xfb051643u}, {0x3086fdf1u, 0xfafd168cu},
    {0x3061fdd5u, 0xfaf516d5u}, {0x303bfdbau, 0xfaec171fu}, {0x3015fd9fu, 0xfae41768u}, {0x2fedfd84u, 0xfadd17b2u},
    {0x2fc6fd6au, 0xfad517fbu}, {0x2f9cfd51u, 0xface1845u}, {0x2f74fd37u, 0xfac6188fu}, {0x2f4afd1fu, 0xfabf18d8u},
    {0x2f20fd06u, 0xfab81922u}, {0x2ef3fcefu, 0xfab2196cu}, {0x2ec8fcd7u, 0xfaab19b6u}, {0x2e9bfcc0u, 0xfaa51a00u},
    {0x2e6dfcaau, 0xfa9f1a4au}, {0x2e3ffc94u, 0xfa991a94u}, {0x2e11fc7eu, 0xfa931adeu}, {0x2de1fc69u, 0xfa8e1b28u},
    {0x2db2fc54u, 0xfa881b72u}, {0x2d81fc40u, 0xfa831bbcu}, {0x2d4ffc2cu, 0xfa7f1c06u}, {0x2d1efc19u, 0xfa7a1c4fu},
    {0x2cebfc06u, 0xfa761c99u}, {0x2cb8fbf3u, 0xfa721ce3u}, {0x2c84fbe1u, 0xfa6e1d2du}, {0x2c51fbcfu, 0xfa6a1d76u},
    {0x2c1bfbbeu, 0xfa671dc0u}, {0x2be6fbadu, 0xfa641e09u}, {0x2bb0fb9du, 0xfa611e52u}, {0x2b79fb8du, 0xfa5f1e9bu},
    {0x2b42fb7du, 0xfa5d1ee4u}, {0x2b0afb6eu, 0xfa5b1f2du}, {0x2ad1fb60u, 0xfa591f76u}, {0x2a98fb52u, 0xfa581fbeu},
    {0x2a5efb44u, 0xfa572007u}, {0x2a25fb36u, 0xfa56204fu}, {0x29ebfb29u, 0xfa552097u}, {0x29affb1du, 0xfa5520dfu},
    {0x2974fb11u, 0xfa552126u}, {0x2937fb05u, 0xfa56216eu}, {0x28fcfaf9u, 0xfa5621b5u}, {0x28bdfaefu, 0xfa5821fcu},
    {0x2881fae4u, 0xfa592242u}, {0x2842fadau, 0xfa5b2289u}, {0x2804fad0u, 0xfa5d22cfu}, {0x27c5fac7u, 0xfa5f2315u},
    {0x2786fabeu, 0xfa62235au}, {0x2746fab5u, 0xfa6523a0u}, {0x2706faadu, 0xfa6823e5u}, {0x26c6faa5u, 0xfa6c2429u},
    {0x2684fa9eu, 0xfa70246eu}, {0x2642fa97u, 0xfa7524b2u}, {0x2601fa90u, 0xfa7924f6u}, {0x25befa8au, 0xfa7f2539u},
    {0x257cfa84u, 0xfa84257cu}, {0x2539fa7fu, 0xfa8a25beu}, {0x24f6fa79u, 0xfa902601u}, {0x24b2fa75u, 0xfa972642u},
    {0x246efa70u, 0xfa9e2684u}, {0x2429fa6cu, 0xfaa526c6u}, {0x23e5fa68u, 0xfaad2706u}, {0x23a0fa65u, 0xfab52746u},
    {0x235afa62u, 0xfabe2786u}, {0x2315fa5fu, 0xfac727c5u}, {0x22cffa5du, 0xfad02804u}, {0x2289fa5bu, 0xfada2842u},
    {0x2242fa59u, 0xfae42881u}, {0x21fcfa58u, 0xfaef28bdu}, {0x21b5fa56u, 0xfaf928fcu}, {0x216efa56u, 0xfb052937u},
    {0x2126fa55u, 0xfb112974u}, {0x20dffa55u, 0xfb1d29afu}, {0x2097fa55u, 0xfb2929ebu}, {0x204ffa56u, 0xfb362a25u},
    {0x2007fa57u, 0xfb442a5eu}, {0x1fbefa58u, 0xfb522a98u}, {0x1f76fa59u, 0xfb602ad1u}, {0x1f2dfa5bu, 0xfb6e2b0au},
    {0x1ee4fa5du, 0xfb7d2b42u}, {0x1e9bfa5fu, 0xfb8d2b79u}, {0x1e52fa61u, 0xfb9d2bb0u}, {0x1e09fa64u, 0xfbad2be6u},
    {0x1dc0fa67u, 0xfbbe2c1bu}, {0x1d76fa6au, 0xfbcf2c51u}, {0x1d2dfa6eu, 0xfbe12c84u}, {0x1ce3fa72u, 0xfbf32cb8u},
    {0x1c99fa76u, 0xfc062cebu}, {0x1c4ffa7au, 0xfc192d1eu}, {0x1c06fa7fu, 0xfc2c2d4fu}, {0x1bbcfa83u, 0xfc402d81u},
    {0x1b72fa88u, 0xfc542db2u}, {0x1b28fa8eu, 0xfc692de1u}, {0x1adefa93u, 0xfc7e2e11u}, {0x1a94fa99u, 0xfc942e3fu},
    {0x1a4afa9fu, 0xfcaa2e6du}, {0x1a00faa5u, 0xfcc02e9bu}, {0x19b6faabu, 0xfcd72ec8u}, {0x196cfab2u, 0xfcef2ef3u},
    {0x1922fab8u, 0xfd062f20u}, {0x18d8fabfu, 0xfd1f2f4au}, {0x188ffac6u, 0xfd372f74u}, {0x1845faceu, 0xfd512f9cu},
    {0x17fbfad5u, 0xfd6a2fc6u}, {0x17b2faddu, 0xfd842fedu}, {0x1768fae4u, 0xfd9f3015u}, {0x171ffaecu, 0xfdba303bu},
    {0x16d5faf5u, 0xfdd53061u}, {0x168cfafdu, 0xfdf13086u}, {0x1643fb05u, 0xfe0d30abu}, {0x15fafb0eu, 0xfe2a30ceu},
    {0x15b1fb17u, 0xfe4730f1u}, {0x1569fb20u, 0xfe653112u}, {0x1520fb29u, 0xfe833134u}, {0x14d8fb32u, 0xfea23154u},
    {0x1490fb3bu, 0xfec13174u}, {0x1448fb45u, 0xfee03193u}, {0x1400fb4eu, 0xff0031b2u}, {0x13b9fb58u, 0xff2031cfu},
    {0x1371fb62u, 0xff4131ecu}, {0x132afb6cu, 0xff623208u}, {0x12e3fb76u, 0xff843223u}, {0x129cfb80u, 0xffa6323eu},
    {0x1256fb8au, 0xffc83258u}, {0x1210fb94u, 0xffeb3271u}, {0x11c9fb9fu, 0x000e328au}, {0x1184fba9u, 0x003232a1u},
    {0x113efbb4u, 0x005632b8u}, {0x10f9fbbfu, 0x007b32cdu}, {0x10b4fbc9u, 0x00a032e3u}, {0x106ffbd4u, 0x00c632f7u},
    {0x102bfbdfu, 0x00eb330bu}, {0x0fe7fbeau, 0x0112331du}, {0x0fa3fbf5u, 0x01383330u}, {0x0f5ffc00u, 0x01603341u},
    {0x0f1cfc0bu, 0x01873352u}, {0x0ed9fc16u, 0x01af3362u}, {0x0e97fc22u, 0x01d8336fu}, {0x0e55fc2du, 0x0200337eu},
    {0x0e13fc38u, 0x0229338cu}, {0x0dd1fc44u, 0x02533398u}, {0x0d90fc4fu, 0x027d33a4u}, {0x0d4ffc5au, 0x02a733b0u},
    {0x0d0ffc66u, 0x02d233b9u}, {0x0ccefc71u, 0x02fd33c4u}, {0x0c8ffc7du, 0x032933cbu}, {0x0c4ffc88u, 0x035533d4u},
    {0x0c10fc94u, 0x038133dbu}, {0x0bd2fc9fu, 0x03ae33e1u}, {0x0b93fcabu, 0x03db33e7u}, {0x0b56fcb6u, 0x040933ebu},
    {0x0b18fcc2u, 0x043633f0u}, {0x0adbfccdu, 0x046533f3u}, {0x0a9efcd9u, 0x049333f6u}, {0x0a62fce4u, 0x04c233f8u},
    {0x0a26fcf0u, 0x04f233f8u}, {0x09ebfcfbu, 0x052133f9u}, {0x09b0fd07u, 0x055133f8u}, {0x0975fd12u, 0x058233f7u},
    {0x093bfd1du, 0x05b233f6u}, {0x0901fd29u, 0x05e333f3u}, {0x08c8fd34u, 0x061533efu}, {0x088ffd40u, 0x064733eau},
    {0x0857fd4bu, 0x067933e5u}, {0x081ffd56u, 0x06ab33e0u}, {0x07e7fd61u, 0x06de33dau}, {0x07b0fd6du, 0x071133d2u},
    {0x0779fd78u, 0x074433cbu}
};

typedef struct {
    uint32_t ph;
    uint32_t h0, h1, h2;
    uint32_t have_hist;
} cp_ofdm27_t;

static inline void cp_ofdm27_reset(cp_ofdm27_t *st)
{
    st->ph = 0u;
    st->h0 = st->h1 = st->h2 = 0u;
    st->have_hist = 0u;
}

static inline __attribute__((always_inline)) uint32_t cp_ofdm27_sample(
    uint32_t w0, uint32_t w1, uint32_t w2, uint32_t w3,
    uint32_t t01, uint32_t t23, uint32_t sh)
{
#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
    int32_t ai, aq, si, sq;
    __asm__(
        "smulbb %[ai], %[w0], %[t01]\n\t"
        "smlabt %[ai], %[w1], %[t01], %[ai]\n\t"
        "smlabb %[ai], %[w2], %[t23], %[ai]\n\t"
        "smlabt %[ai], %[w3], %[t23], %[ai]\n\t"
        "asr    %[ai], %[ai], %[sh]\n\t"
        "ssat   %[si], #4, %[ai]\n\t"
        "smultb %[aq], %[w0], %[t01]\n\t"
        "smlatt %[aq], %[w1], %[t01], %[aq]\n\t"
        "smlatb %[aq], %[w2], %[t23], %[aq]\n\t"
        "smlatt %[aq], %[w3], %[t23], %[aq]\n\t"
        "asr    %[aq], %[aq], %[sh]\n\t"
        "ssat   %[sq], #4, %[aq]"
        : [ai] "=&r"(ai), [aq] "=&r"(aq), [si] "=&r"(si), [sq] "=r"(sq)
        : [w0] "r"(w0), [w1] "r"(w1), [w2] "r"(w2), [w3] "r"(w3),
          [t01] "r"(t01), [t23] "r"(t23), [sh] "r"(sh)
    );
    return (((uint32_t)si & 15u) << 4) | ((uint32_t)sq & 15u);
#else
    const int32_t c0 = (int16_t)(t01 & 0xffffu), c1 = (int16_t)(t01 >> 16);
    const int32_t c2 = (int16_t)(t23 & 0xffffu), c3 = (int16_t)(t23 >> 16);
    const int32_t ai = ((int32_t)(int16_t)(w0 & 0xffffu) * c0 +
                        (int32_t)(int16_t)(w1 & 0xffffu) * c1 +
                        (int32_t)(int16_t)(w2 & 0xffffu) * c2 +
                        (int32_t)(int16_t)(w3 & 0xffffu) * c3) >> sh;
    const int32_t aq = ((int32_t)(int16_t)(w0 >> 16) * c0 +
                        (int32_t)(int16_t)(w1 >> 16) * c1 +
                        (int32_t)(int16_t)(w2 >> 16) * c2 +
                        (int32_t)(int16_t)(w3 >> 16) * c3) >> sh;
    return (iqp_sat4(ai) << 4) | iqp_sat4(aq);
#endif
}

static inline __attribute__((always_inline)) uint16_t cp_ofdm27_sample_iq88(
    uint32_t w0, uint32_t w1, uint32_t w2, uint32_t w3,
    uint32_t t01, uint32_t t23, uint32_t sh)
{
#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
    int32_t ai, aq, si, sq;
    __asm__(
        "smulbb %[ai], %[w0], %[t01]\n\t"
        "smlabt %[ai], %[w1], %[t01], %[ai]\n\t"
        "smlabb %[ai], %[w2], %[t23], %[ai]\n\t"
        "smlabt %[ai], %[w3], %[t23], %[ai]\n\t"
        "asr    %[ai], %[ai], %[sh]\n\t"
        "ssat   %[si], #8, %[ai]\n\t"
        "smultb %[aq], %[w0], %[t01]\n\t"
        "smlatt %[aq], %[w1], %[t01], %[aq]\n\t"
        "smlatb %[aq], %[w2], %[t23], %[aq]\n\t"
        "smlatt %[aq], %[w3], %[t23], %[aq]\n\t"
        "asr    %[aq], %[aq], %[sh]\n\t"
        "ssat   %[sq], #8, %[aq]"
        : [ai] "=&r"(ai), [aq] "=&r"(aq), [si] "=&r"(si), [sq] "=r"(sq)
        : [w0] "r"(w0), [w1] "r"(w1), [w2] "r"(w2), [w3] "r"(w3),
          [t01] "r"(t01), [t23] "r"(t23), [sh] "r"(sh)
    );
    return (uint16_t)(((uint32_t)si & 0xffu) | (((uint32_t)sq & 0xffu) << 8));
#else
    const int32_t c0 = (int16_t)(t01 & 0xffffu), c1 = (int16_t)(t01 >> 16);
    const int32_t c2 = (int16_t)(t23 & 0xffffu), c3 = (int16_t)(t23 >> 16);
    const int32_t ai = ((int32_t)(int16_t)(w0 & 0xffffu) * c0 +
                        (int32_t)(int16_t)(w1 & 0xffffu) * c1 +
                        (int32_t)(int16_t)(w2 & 0xffffu) * c2 +
                        (int32_t)(int16_t)(w3 & 0xffffu) * c3) >> sh;
    const int32_t aq = ((int32_t)(int16_t)(w0 >> 16) * c0 +
                        (int32_t)(int16_t)(w1 >> 16) * c1 +
                        (int32_t)(int16_t)(w2 >> 16) * c2 +
                        (int32_t)(int16_t)(w3 >> 16) * c3) >> sh;
    return (uint16_t)(iqp_sat8(ai) | (iqp_sat8(aq) << 8));
#endif
}

static inline __attribute__((always_inline)) uint32_t cp_ofdm27_sample_iq66(
    uint32_t w0, uint32_t w1, uint32_t w2, uint32_t w3,
    uint32_t t01, uint32_t t23, uint32_t sh)
{
#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
    int32_t ai, aq, si, sq;
    __asm__(
        "smulbb %[ai], %[w0], %[t01]\n\t"
        "smlabt %[ai], %[w1], %[t01], %[ai]\n\t"
        "smlabb %[ai], %[w2], %[t23], %[ai]\n\t"
        "smlabt %[ai], %[w3], %[t23], %[ai]\n\t"
        "asr    %[ai], %[ai], %[sh]\n\t"
        "ssat   %[si], #6, %[ai]\n\t"
        "smultb %[aq], %[w0], %[t01]\n\t"
        "smlatt %[aq], %[w1], %[t01], %[aq]\n\t"
        "smlatb %[aq], %[w2], %[t23], %[aq]\n\t"
        "smlatt %[aq], %[w3], %[t23], %[aq]\n\t"
        "asr    %[aq], %[aq], %[sh]\n\t"
        "ssat   %[sq], #6, %[aq]"
        : [ai] "=&r"(ai), [aq] "=&r"(aq), [si] "=&r"(si), [sq] "=r"(sq)
        : [w0] "r"(w0), [w1] "r"(w1), [w2] "r"(w2), [w3] "r"(w3),
          [t01] "r"(t01), [t23] "r"(t23), [sh] "r"(sh)
    );
    return ((uint32_t)si & 63u) | (((uint32_t)sq & 63u) << 6);
#else
    const int32_t c0 = (int16_t)(t01 & 0xffffu), c1 = (int16_t)(t01 >> 16);
    const int32_t c2 = (int16_t)(t23 & 0xffffu), c3 = (int16_t)(t23 >> 16);
    const int32_t ai = ((int32_t)(int16_t)(w0 & 0xffffu) * c0 +
                        (int32_t)(int16_t)(w1 & 0xffffu) * c1 +
                        (int32_t)(int16_t)(w2 & 0xffffu) * c2 +
                        (int32_t)(int16_t)(w3 & 0xffffu) * c3) >> sh;
    const int32_t aq = ((int32_t)(int16_t)(w0 >> 16) * c0 +
                        (int32_t)(int16_t)(w1 >> 16) * c1 +
                        (int32_t)(int16_t)(w2 >> 16) * c2 +
                        (int32_t)(int16_t)(w3 >> 16) * c3) >> sh;
    return iqp_sat6(ai) | (iqp_sat6(aq) << 6);
#endif
}

#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
typedef struct {
    const uint32_t *rp;       /* +0x00 -> r0 */
    uint32_t        i01;      /* +0x04 -> r4: state0=[I1|I0], state1=[I1|I2] */
    uint32_t        i23;      /* +0x08 -> r5: state0=[I3|I2], state1=[I3|I4] */
    uint32_t        q01;      /* +0x0c -> r6: state0=[Q1|Q0], state1=[Q1|Q2] */
    uint32_t        ph_bytes; /* +0x10 -> r7: ph * 8 (0, 8, ..., 1792) */
    uint32_t        q23;      /* +0x14 -> r8: state0=[Q3|Q2], state1=[Q3|Q4] */
    uint32_t        state;    /* +0x18 -> written on exit: 0=state0, 1=state1 */
} cp_ofdm27_ctx_t;

#define CP_OFDM27_STR_(x) #x
#define CP_OFDM27_STR(x)  CP_OFDM27_STR_(x)

#ifdef CP_OFDM27_NEED_S8
/* IQ66 4-state dual-MAC assembly loop (S0_even, S1_odd, S0_odd, S1_even):
 * packs 2 samples (12 bits each) per 3 little-endian bytes via unaligned str [r1], #3.
 * Caller passes shift_bits = (14 + shift) in ctx->state, guarantees entry at state 0,
 * even m >= 2, and end = dst + (m / 2) * 3; on return ctx->state holds exit state 0/1. */
#define CP_OFDM27_IQ66_ASM_FN(NAME, INC_BYTES)                                  \
__attribute__((noinline, naked))                                               \
static void NAME(cp_ofdm27_ctx_t *ctx __attribute__((unused)),                  \
                 uint8_t *dst __attribute__((unused)),                         \
                 uint8_t *end __attribute__((unused)),                         \
                 const uint32_t (*taps)[2] __attribute__((unused)))            \
{                                                                              \
    __asm__ volatile(                                                          \
        "push    {r4-r11, lr}\n\t"                                             \
        "ldr     r4, [r0, #24]\n\t"                                            \
        "push    {r0, r2, r4}\n\t"                                             \
        "mov     r12, r0\n\t"                                                  \
        "ldmia   r12, {r0, r4, r5, r6, r7, r8}\n\t"                            \
        "cmp     r1, r2\n\t"                                                   \
        "bhs     9f\n\t"                                                       \
        "1:\n\t" /* S0_even */                                                 \
        "pld     [r0, #128]\n\t"                                               \
        "add     r11, r3, r7\n\t"                                              \
        "ldr     r2, [r0], #" CP_OFDM27_STR(INC_BYTES) "\n\t"                   \
        "ldrd    r9, r10, [r11]\n\t"                                           \
        "adds    r7, r7, #248\n\t"                                             \
        "cmp     r7, #1800\n\t"                                                \
        "smuad   r11, r4, r9\n\t"                                              \
        "smuad   r12, r6, r9\n\t"                                              \
        "smlad   r11, r5, r10, r11\n\t"                                        \
        "pkhbt   r4, r5, r4\n\t"                                               \
        "smlad   r12, r8, r10, r12\n\t"                                        \
        "pkhbt   r6, r8, r6\n\t"                                               \
        "pkhbt   r5, r2, r5\n\t"                                               \
        "pkhtb   r8, r8, r2, asr #16\n\t"                                      \
        "ldr     r2, [sp, #8]\n\t"                                             \
        "asr.w   r11, r11, r2\n\t"                                             \
        "ssat    r11, #6, r11\n\t"                                             \
        "asr.w   r12, r12, r2\n\t"                                             \
        "ssat    r12, #6, r12\n\t"                                             \
        "bfi     r11, r12, #6, #6\n\t"                                         \
        "ubfx    lr, r11, #0, #12\n\t"                                         \
        "bge     2f\n\t"                                                       \
        "3:\n\t" /* S1_odd */                                                  \
        "add     r11, r3, r7\n\t"                                              \
        "ldr     r2, [r0], #" CP_OFDM27_STR(INC_BYTES) "\n\t"                   \
        "ldrd    r9, r10, [r11]\n\t"                                           \
        "adds    r7, r7, #248\n\t"                                             \
        "cmp     r7, #1800\n\t"                                                \
        "smuadx  r11, r4, r9\n\t"                                              \
        "smuadx  r12, r6, r9\n\t"                                              \
        "smladx  r11, r5, r10, r11\n\t"                                        \
        "pkhbt   r4, r4, r5\n\t"                                               \
        "smladx  r12, r8, r10, r12\n\t"                                        \
        "pkhbt   r6, r6, r8\n\t"                                               \
        "pkhbt   r5, r5, r2, lsl #16\n\t"                                      \
        "pkhbt   r8, r8, r2\n\t"                                               \
        "ldr     r2, [sp, #8]\n\t"                                             \
        "asr.w   r11, r11, r2\n\t"                                             \
        "ssat    r11, #6, r11\n\t"                                             \
        "asr.w   r12, r12, r2\n\t"                                             \
        "ssat    r12, #6, r12\n\t"                                             \
        "bfi     r11, r12, #6, #6\n\t"                                         \
        "orr     r11, lr, r11, lsl #12\n\t"                                    \
        "str     r11, [r1], #3\n\t"                                            \
        "bge     4f\n\t"                                                       \
        "ldr     r2, [sp, #4]\n\t"                                             \
        "cmp     r1, r2\n\t"                                                   \
        "blo     1b\n\t"                                                       \
        "9:\n\t"                                                               \
        "movs    r2, #0\n\t"                                                   \
        "b       7f\n\t"                                                       \
        "5:\n\t" /* S0_odd */                                                  \
        "add     r11, r3, r7\n\t"                                              \
        "ldr     r2, [r0], #" CP_OFDM27_STR(INC_BYTES) "\n\t"                   \
        "ldrd    r9, r10, [r11]\n\t"                                           \
        "adds    r7, r7, #248\n\t"                                             \
        "cmp     r7, #1800\n\t"                                                \
        "smuad   r11, r4, r9\n\t"                                              \
        "smuad   r12, r6, r9\n\t"                                              \
        "smlad   r11, r5, r10, r11\n\t"                                        \
        "pkhbt   r4, r5, r4\n\t"                                               \
        "smlad   r12, r8, r10, r12\n\t"                                        \
        "pkhbt   r6, r8, r6\n\t"                                               \
        "pkhbt   r5, r2, r5\n\t"                                               \
        "pkhtb   r8, r8, r2, asr #16\n\t"                                      \
        "ldr     r2, [sp, #8]\n\t"                                             \
        "asr.w   r11, r11, r2\n\t"                                             \
        "ssat    r11, #6, r11\n\t"                                             \
        "asr.w   r12, r12, r2\n\t"                                             \
        "ssat    r12, #6, r12\n\t"                                             \
        "bfi     r11, r12, #6, #6\n\t"                                         \
        "orr     r11, lr, r11, lsl #12\n\t"                                    \
        "str     r11, [r1], #3\n\t"                                            \
        "bge     20f\n\t"                                                      \
        "ldr     r2, [sp, #4]\n\t"                                             \
        "cmp     r1, r2\n\t"                                                   \
        "bhs     8f\n\t"                                                       \
        "6:\n\t" /* S1_even */                                                 \
        "pld     [r0, #128]\n\t"                                               \
        "add     r11, r3, r7\n\t"                                              \
        "ldr     r2, [r0], #" CP_OFDM27_STR(INC_BYTES) "\n\t"                   \
        "ldrd    r9, r10, [r11]\n\t"                                           \
        "adds    r7, r7, #248\n\t"                                             \
        "cmp     r7, #1800\n\t"                                                \
        "smuadx  r11, r4, r9\n\t"                                              \
        "smuadx  r12, r6, r9\n\t"                                              \
        "smladx  r11, r5, r10, r11\n\t"                                        \
        "pkhbt   r4, r4, r5\n\t"                                               \
        "smladx  r12, r8, r10, r12\n\t"                                        \
        "pkhbt   r6, r6, r8\n\t"                                               \
        "pkhbt   r5, r5, r2, lsl #16\n\t"                                      \
        "pkhbt   r8, r8, r2\n\t"                                               \
        "ldr     r2, [sp, #8]\n\t"                                             \
        "asr.w   r11, r11, r2\n\t"                                             \
        "ssat    r11, #6, r11\n\t"                                             \
        "asr.w   r12, r12, r2\n\t"                                             \
        "ssat    r12, #6, r12\n\t"                                             \
        "bfi     r11, r12, #6, #6\n\t"                                         \
        "ubfx    lr, r11, #0, #12\n\t"                                         \
        "bge     40f\n\t"                                                      \
        "b       5b\n\t"                                                       \
        "8:\n\t"                                                               \
        "movs    r2, #1\n\t"                                                   \
        "7:\n\t"                                                               \
        "ldr     r12, [sp, #0]\n\t"                                            \
        "stmia   r12, {r0, r4, r5, r6, r7, r8}\n\t"                            \
        "str     r2, [r12, #24]\n\t"                                           \
        "add     sp, sp, #12\n\t"                                              \
        "pop     {r4-r11, pc}\n\t"                                             \
        "2:\n\t" /* wrap after S0_even -> advance to S0_odd */                 \
        "sub     r7, r7, #1800\n\t"                                            \
        "ldr     r9, [r0], #" CP_OFDM27_STR(INC_BYTES) "\n\t"                   \
        "pkhbt   r4, r4, r5\n\t"                                               \
        "pkhbt   r5, r5, r9, lsl #16\n\t"                                      \
        "pkhbt   r6, r6, r8\n\t"                                               \
        "pkhbt   r8, r8, r9\n\t"                                               \
        "b       5b\n\t"                                                       \
        "20:\n\t" /* wrap after S0_odd -> advance to S0_even or exit_s0 */     \
        "sub     r7, r7, #1800\n\t"                                            \
        "ldr     r9, [r0], #" CP_OFDM27_STR(INC_BYTES) "\n\t"                   \
        "pkhbt   r4, r4, r5\n\t"                                               \
        "pkhbt   r5, r5, r9, lsl #16\n\t"                                      \
        "pkhbt   r6, r6, r8\n\t"                                               \
        "pkhbt   r8, r8, r9\n\t"                                               \
        "ldr     r2, [sp, #4]\n\t"                                             \
        "cmp     r1, r2\n\t"                                                   \
        "blo     1b\n\t"                                                       \
        "b       9b\n\t"                                                       \
        "4:\n\t" /* wrap after S1_odd -> advance to S1_even or exit_s1 */      \
        "sub     r7, r7, #1800\n\t"                                            \
        "ldr     r9, [r0], #" CP_OFDM27_STR(INC_BYTES) "\n\t"                   \
        "pkhbt   r4, r5, r4\n\t"                                               \
        "pkhbt   r5, r9, r5\n\t"                                               \
        "pkhbt   r6, r8, r6\n\t"                                               \
        "pkhtb   r8, r8, r9, asr #16\n\t"                                      \
        "ldr     r2, [sp, #4]\n\t"                                             \
        "cmp     r1, r2\n\t"                                                   \
        "blo     6b\n\t"                                                       \
        "b       8b\n\t"                                                       \
        "40:\n\t" /* wrap after S1_even -> advance to S1_odd */                \
        "sub     r7, r7, #1800\n\t"                                            \
        "ldr     r9, [r0], #" CP_OFDM27_STR(INC_BYTES) "\n\t"                   \
        "pkhbt   r4, r5, r4\n\t"                                               \
        "pkhbt   r5, r9, r5\n\t"                                               \
        "pkhbt   r6, r8, r6\n\t"                                               \
        "pkhtb   r8, r8, r9, asr #16\n\t"                                      \
        "b       3b\n\t"                                                       \
    );                                                                         \
}

CP_OFDM27_IQ66_ASM_FN(cp_ofdm27_iq66_s8_asm, 8)
#endif

/* Immediate-shift 4-byte-stride IQ66 assembly loop for hot DTCM / L1D tiles:
 * fused ssat #6, asr #SH (no variable shift load, no SHARERAM pld). */
#define CP_OFDM27_IQ66_S4_SH_ASM(NAME, SH)                                      \
__attribute__((noinline, naked))                                               \
static void NAME(cp_ofdm27_ctx_t *ctx __attribute__((unused)),                  \
                 uint8_t *dst __attribute__((unused)),                         \
                 uint8_t *end __attribute__((unused)),                         \
                 const uint32_t (*taps)[2] __attribute__((unused)))            \
{                                                                              \
    __asm__ volatile(                                                          \
        "push    {r4-r11, lr}\n\t"                                             \
        "push    {r0, r2}\n\t"                                                 \
        "mov     r12, r0\n\t"                                                  \
        "ldmia   r12, {r0, r4, r5, r6, r7, r8}\n\t"                            \
        "cmp     r1, r2\n\t"                                                   \
        "bhs     9f\n\t"                                                       \
        "1:\n\t" /* S0_even */                                                 \
        "add     r11, r3, r7\n\t"                                              \
        "ldr     r2, [r0], #4\n\t"                                             \
        "ldrd    r9, r10, [r11]\n\t"                                           \
        "adds    r7, r7, #248\n\t"                                             \
        "cmp     r7, #1800\n\t"                                                \
        "smuad   r11, r4, r9\n\t"                                              \
        "smuad   r12, r6, r9\n\t"                                              \
        "smlad   r11, r5, r10, r11\n\t"                                        \
        "pkhbt   r4, r5, r4\n\t"                                               \
        "smlad   r12, r8, r10, r12\n\t"                                        \
        "pkhbt   r6, r8, r6\n\t"                                               \
        "ssat    r11, #6, r11, asr #" CP_OFDM27_STR(SH) "\n\t"                  \
        "pkhbt   r5, r2, r5\n\t"                                               \
        "ssat    r12, #6, r12, asr #" CP_OFDM27_STR(SH) "\n\t"                  \
        "pkhtb   r8, r8, r2, asr #16\n\t"                                      \
        "bfi     r11, r12, #6, #6\n\t"                                         \
        "ubfx    lr, r11, #0, #12\n\t"                                         \
        "bge     2f\n\t"                                                       \
        "3:\n\t" /* S1_odd */                                                  \
        "add     r11, r3, r7\n\t"                                              \
        "ldr     r2, [r0], #4\n\t"                                             \
        "ldrd    r9, r10, [r11]\n\t"                                           \
        "adds    r7, r7, #248\n\t"                                             \
        "cmp     r7, #1800\n\t"                                                \
        "smuadx  r11, r4, r9\n\t"                                              \
        "smuadx  r12, r6, r9\n\t"                                              \
        "smladx  r11, r5, r10, r11\n\t"                                        \
        "pkhbt   r4, r4, r5\n\t"                                               \
        "smladx  r12, r8, r10, r12\n\t"                                        \
        "pkhbt   r6, r6, r8\n\t"                                               \
        "ssat    r11, #6, r11, asr #" CP_OFDM27_STR(SH) "\n\t"                  \
        "pkhbt   r5, r5, r2, lsl #16\n\t"                                      \
        "ssat    r12, #6, r12, asr #" CP_OFDM27_STR(SH) "\n\t"                  \
        "pkhbt   r8, r8, r2\n\t"                                               \
        "ldr     r2, [sp, #4]\n\t"                                             \
        "bfi     r11, r12, #6, #6\n\t"                                         \
        "orr     r11, lr, r11, lsl #12\n\t"                                    \
        "str     r11, [r1], #3\n\t"                                            \
        "bge     4f\n\t"                                                       \
        "cmp     r1, r2\n\t"                                                   \
        "blo     1b\n\t"                                                       \
        "9:\n\t"                                                               \
        "movs    r2, #0\n\t"                                                   \
        "b       7f\n\t"                                                       \
        "5:\n\t" /* S0_odd */                                                  \
        "add     r11, r3, r7\n\t"                                              \
        "ldr     r2, [r0], #4\n\t"                                             \
        "ldrd    r9, r10, [r11]\n\t"                                           \
        "adds    r7, r7, #248\n\t"                                             \
        "cmp     r7, #1800\n\t"                                                \
        "smuad   r11, r4, r9\n\t"                                              \
        "smuad   r12, r6, r9\n\t"                                              \
        "smlad   r11, r5, r10, r11\n\t"                                        \
        "pkhbt   r4, r5, r4\n\t"                                               \
        "smlad   r12, r8, r10, r12\n\t"                                        \
        "pkhbt   r6, r8, r6\n\t"                                               \
        "ssat    r11, #6, r11, asr #" CP_OFDM27_STR(SH) "\n\t"                  \
        "pkhbt   r5, r2, r5\n\t"                                               \
        "ssat    r12, #6, r12, asr #" CP_OFDM27_STR(SH) "\n\t"                  \
        "pkhtb   r8, r8, r2, asr #16\n\t"                                      \
        "ldr     r2, [sp, #4]\n\t"                                             \
        "bfi     r11, r12, #6, #6\n\t"                                         \
        "orr     r11, lr, r11, lsl #12\n\t"                                    \
        "str     r11, [r1], #3\n\t"                                            \
        "bge     20f\n\t"                                                      \
        "cmp     r1, r2\n\t"                                                   \
        "bhs     8f\n\t"                                                       \
        "6:\n\t" /* S1_even */                                                 \
        "add     r11, r3, r7\n\t"                                              \
        "ldr     r2, [r0], #4\n\t"                                             \
        "ldrd    r9, r10, [r11]\n\t"                                           \
        "adds    r7, r7, #248\n\t"                                             \
        "cmp     r7, #1800\n\t"                                                \
        "smuadx  r11, r4, r9\n\t"                                              \
        "smuadx  r12, r6, r9\n\t"                                              \
        "smladx  r11, r5, r10, r11\n\t"                                        \
        "pkhbt   r4, r4, r5\n\t"                                               \
        "smladx  r12, r8, r10, r12\n\t"                                        \
        "pkhbt   r6, r6, r8\n\t"                                               \
        "ssat    r11, #6, r11, asr #" CP_OFDM27_STR(SH) "\n\t"                  \
        "pkhbt   r5, r5, r2, lsl #16\n\t"                                      \
        "ssat    r12, #6, r12, asr #" CP_OFDM27_STR(SH) "\n\t"                  \
        "pkhbt   r8, r8, r2\n\t"                                               \
        "bfi     r11, r12, #6, #6\n\t"                                         \
        "ubfx    lr, r11, #0, #12\n\t"                                         \
        "bge     40f\n\t"                                                      \
        "b       5b\n\t"                                                       \
        "8:\n\t"                                                               \
        "movs    r2, #1\n\t"                                                   \
        "7:\n\t"                                                               \
        "ldr     r12, [sp, #0]\n\t"                                            \
        "stmia   r12, {r0, r4, r5, r6, r7, r8}\n\t"                            \
        "str     r2, [r12, #24]\n\t"                                           \
        "add     sp, sp, #8\n\t"                                               \
        "pop     {r4-r11, pc}\n\t"                                             \
        "2:\n\t" /* wrap after S0_even -> advance to S0_odd */                 \
        "sub     r7, r7, #1800\n\t"                                            \
        "ldr     r9, [r0], #4\n\t"                                             \
        "pkhbt   r4, r4, r5\n\t"                                               \
        "pkhbt   r5, r5, r9, lsl #16\n\t"                                      \
        "pkhbt   r6, r6, r8\n\t"                                               \
        "pkhbt   r8, r8, r9\n\t"                                               \
        "b       5b\n\t"                                                       \
        "20:\n\t" /* wrap after S0_odd -> advance to S0_even or exit_s0 */     \
        "sub     r7, r7, #1800\n\t"                                            \
        "ldr     r9, [r0], #4\n\t"                                             \
        "pkhbt   r4, r4, r5\n\t"                                               \
        "pkhbt   r5, r5, r9, lsl #16\n\t"                                      \
        "pkhbt   r6, r6, r8\n\t"                                               \
        "pkhbt   r8, r8, r9\n\t"                                               \
        "cmp     r1, r2\n\t"                                                   \
        "blo     1b\n\t"                                                       \
        "b       9b\n\t"                                                       \
        "4:\n\t" /* wrap after S1_odd -> advance to S1_even or exit_s1 */      \
        "sub     r7, r7, #1800\n\t"                                            \
        "ldr     r9, [r0], #4\n\t"                                             \
        "pkhbt   r4, r5, r4\n\t"                                               \
        "pkhbt   r5, r9, r5\n\t"                                               \
        "pkhbt   r6, r8, r6\n\t"                                               \
        "pkhtb   r8, r8, r9, asr #16\n\t"                                      \
        "cmp     r1, r2\n\t"                                                   \
        "blo     6b\n\t"                                                       \
        "b       8b\n\t"                                                       \
        "40:\n\t" /* wrap after S1_even -> advance to S1_odd */                \
        "sub     r7, r7, #1800\n\t"                                            \
        "ldr     r9, [r0], #4\n\t"                                             \
        "pkhbt   r4, r5, r4\n\t"                                               \
        "pkhbt   r5, r9, r5\n\t"                                               \
        "pkhbt   r6, r8, r6\n\t"                                               \
        "pkhtb   r8, r8, r9, asr #16\n\t"                                      \
        "b       3b\n\t"                                                       \
    );                                                                         \
}

CP_OFDM27_IQ66_S4_SH_ASM(cp_ofdm27_iq66_s4_sh20_asm, 20)
CP_OFDM27_IQ66_S4_SH_ASM(cp_ofdm27_iq66_s4_sh21_asm, 21)
CP_OFDM27_IQ66_S4_SH_ASM(cp_ofdm27_iq66_s4_sh22_asm, 22)
CP_OFDM27_IQ66_S4_SH_ASM(cp_ofdm27_iq66_s4_sh23_asm, 23)
CP_OFDM27_IQ66_S4_SH_ASM(cp_ofdm27_iq66_s4_sh24_asm, 24)

__attribute__((noinline, naked))
static void cp_copy16_asm(const uint32_t *src __attribute__((unused)),
                          uint32_t *dst __attribute__((unused)),
                          uint32_t n_bytes __attribute__((unused)))
{
    __asm__ volatile(
        "push    {r4, r5}\n\t"
        "add     r2, r0, r2\n\t"
        "1:\n\t"
        "ldmia   r0!, {r3, r4, r5, r12}\n\t"
        "stmia   r1!, {r3, r4, r5, r12}\n\t"
        "cmp     r0, r2\n\t"
        "blo     1b\n\t"
        "pop     {r4, r5}\n\t"
        "bx      lr\n\t"
    );
}
#endif

#ifdef CP_OFDM27_NEED_S8
#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
static inline CP_OFDM27_OPT_SIZE uint32_t cp_ofdm27_run_iq66_taps(
#else
static inline uint32_t cp_ofdm27_run_iq66_taps(
#endif
                                               cp_ofdm27_t *st, const uint32_t *ring_base, uint32_t ring_len_bytes,
                                               uint32_t rd_bytes, uint32_t n_out, uint32_t shift,
                                               uint8_t *dst, uint32_t *out_rd_bytes,
                                               const uint32_t (*taps)[2])
{
    if (shift > IQP_SHIFT_MAX_IQ66) shift = IQP_SHIFT_MAX_IQ66;
    const uint32_t sh = 14u + shift;
    uint32_t off = rd_bytes;
    uint32_t w0, w1, w2;
    if (!st->have_hist) {
        w0 = ring_base[off >> 2]; off += 8u; if (off >= ring_len_bytes) off = 0u;
        w1 = ring_base[off >> 2]; off += 8u; if (off >= ring_len_bytes) off = 0u;
        w2 = ring_base[off >> 2]; off += 8u; if (off >= ring_len_bytes) off = 0u;
        st->have_hist = 1u;
    } else {
        w0 = st->h0; w1 = st->h1; w2 = st->h2;
    }

    uint32_t ph = st->ph;
    uint32_t pk = 0u, k = 0u;

    while (k < n_out) {
#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
        const uint32_t rem_in = (ring_len_bytes - off) >> 3;
        if (rem_in >= 8u && (k & 1u) == 0u) {
            uint32_t m = ((rem_in - 4u) * 225u) >> 8;
            if (m > n_out - k) m = n_out - k;
            m &= ~1u;
            if (m >= 2u) {
                const uint32_t w3 = ring_base[off >> 2];
                cp_ofdm27_ctx_t ctx = {
                    (const uint32_t *)((const uint8_t *)ring_base + off + 8u),
                    (w0 & 0xffffu) | ((w1 & 0xffffu) << 16),
                    (w2 & 0xffffu) | ((w3 & 0xffffu) << 16),
                    (w0 >> 16) | (w1 & 0xffff0000u),
                    ph * 8u,
                    (w2 >> 16) | (w3 & 0xffff0000u),
                    sh
                };
                uint8_t *const d0 = dst + (k >> 1) * 3u;
                uint8_t *const d1 = d0 + (m >> 1) * 3u;
                cp_ofdm27_iq66_s8_asm(&ctx, d0, d1, taps);
                off = (uint32_t)((const uint8_t *)ctx.rp - (const uint8_t *)ring_base) - 8u;
                if (off >= ring_len_bytes) off = 0u;
                if (ctx.state == 0u) {
                    w0 = (ctx.i01 & 0xffffu) | ((ctx.q01 & 0xffffu) << 16);
                    w1 = (ctx.i01 >> 16) | (ctx.q01 & 0xffff0000u);
                    w2 = (ctx.i23 & 0xffffu) | ((ctx.q23 & 0xffffu) << 16);
                } else {
                    w0 = (ctx.i01 >> 16) | (ctx.q01 & 0xffff0000u);
                    w1 = (ctx.i01 & 0xffffu) | ((ctx.q01 & 0xffffu) << 16);
                    w2 = (ctx.i23 >> 16) | (ctx.q23 & 0xffff0000u);
                }
                ph = ctx.ph_bytes >> 3;
                k += m;
                continue;
            }
        }
#endif
        const uint32_t w3 = ring_base[off >> 2];
        off += 8u; if (off >= ring_len_bytes) off = 0u;
        const uint32_t t01 = taps[ph][0], t23 = taps[ph][1];
        const uint32_t s0 = cp_ofdm27_sample_iq66(w0, w1, w2, w3, t01, t23, sh);
        ph += 31u;
        if (ph < 225u) { w0 = w1; w1 = w2; w2 = w3; }
        else { ph -= 225u; w0 = w2; w1 = w3; w2 = ring_base[off >> 2]; off += 8u; if (off >= ring_len_bytes) off = 0u; }

        uint32_t s1 = 0u;
        if (k + 1u < n_out) {
            const uint32_t w3b = ring_base[off >> 2];
            off += 8u; if (off >= ring_len_bytes) off = 0u;
            const uint32_t t01b = taps[ph][0], t23b = taps[ph][1];
            s1 = cp_ofdm27_sample_iq66(w0, w1, w2, w3b, t01b, t23b, sh);
            ph += 31u;
            if (ph < 225u) { w0 = w1; w1 = w2; w2 = w3b; }
            else { ph -= 225u; w0 = w2; w1 = w3b; w2 = ring_base[off >> 2]; off += 8u; if (off >= ring_len_bytes) off = 0u; }
            k += 2u;
        } else {
            k += 1u;
        }
        uint8_t *const p3 = dst + ((k - 1u) >> 1) * 3u;
        const uint32_t v = s0 | (s1 << 12);
        p3[0] = (uint8_t)(v & 0xffu);
        p3[1] = (uint8_t)((v >> 8) & 0xffu);
        p3[2] = (uint8_t)((v >> 16) & 0xffu);
    }

    uint32_t off_pk = rd_bytes;
    for (uint32_t i = 0u; i < n_out; i += 128u) {
        const uint32_t w = ring_base[off_pk >> 2];
        IQP_PEAK_UPDATE(pk, w);
        off_pk += 1024u;
        while (off_pk >= ring_len_bytes) off_pk -= ring_len_bytes;
    }

    st->ph = ph;
    st->h0 = w0; st->h1 = w1; st->h2 = w2;
    *out_rd_bytes = off;
    return pk;
}

static inline uint32_t cp_ofdm27_run_iq66(cp_ofdm27_t *st, const uint32_t *ring_base, uint32_t ring_len_bytes,
                                          uint32_t rd_bytes, uint32_t n_out, uint32_t shift,
                                          uint8_t *dst, uint32_t *out_rd_bytes)
{
    return cp_ofdm27_run_iq66_taps(st, ring_base, ring_len_bytes, rd_bytes, n_out, shift, dst, out_rd_bytes,
                                  g_ofdm27_taps);
}
#endif /* CP_OFDM27_NEED_S8 */

/* Linear 4-byte-stride [Q:i16|I:i16] -> IQ66 27.00 MS/s resampler (for hot MRC4 tiles). */
static inline uint32_t cp_ofdm27_run_iq66_s4_taps(cp_ofdm27_t *st, const uint32_t *src_linear,
                                                  uint32_t n_out, uint32_t shift,
                                                  uint8_t *dst, const uint32_t (*taps)[2])
{
    if (shift > IQP_SHIFT_MAX_IQ66) shift = IQP_SHIFT_MAX_IQ66;
    uint32_t sh = 14u + shift;
    uint32_t off = 0u;
    uint32_t w0, w1, w2;
    if (!st->have_hist) {
        w0 = src_linear[off++];
        w1 = src_linear[off++];
        w2 = src_linear[off++];
        st->have_hist = 1u;
    } else {
        w0 = st->h0; w1 = st->h1; w2 = st->h2;
    }

    uint32_t ph = st->ph;

#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
    if (n_out >= 2u) {
        if (sh < 20u) sh = 20u;
        else if (sh > 24u) sh = 24u;
        const uint32_t m = n_out & ~1u;
        const uint32_t w3 = src_linear[off];
        cp_ofdm27_ctx_t ctx = {
            src_linear + off + 1u,
            (w0 & 0xffffu) | ((w1 & 0xffffu) << 16),
            (w2 & 0xffffu) | ((w3 & 0xffffu) << 16),
            (w0 >> 16) | (w1 & 0xffff0000u),
            ph * 8u,
            (w2 >> 16) | (w3 & 0xffff0000u),
            sh
        };
        uint8_t *const d0 = dst;
        uint8_t *const d1 = d0 + (m >> 1) * 3u;
        switch (sh) {
        case 20u: cp_ofdm27_iq66_s4_sh20_asm(&ctx, d0, d1, taps); break;
        case 21u: cp_ofdm27_iq66_s4_sh21_asm(&ctx, d0, d1, taps); break;
        case 22u: cp_ofdm27_iq66_s4_sh22_asm(&ctx, d0, d1, taps); break;
        case 23u: cp_ofdm27_iq66_s4_sh23_asm(&ctx, d0, d1, taps); break;
        default:  cp_ofdm27_iq66_s4_sh24_asm(&ctx, d0, d1, taps); break;
        }
        if (ctx.state == 0u) {
            w0 = (ctx.i01 & 0xffffu) | ((ctx.q01 & 0xffffu) << 16);
            w1 = (ctx.i01 >> 16) | (ctx.q01 & 0xffff0000u);
            w2 = (ctx.i23 & 0xffffu) | ((ctx.q23 & 0xffffu) << 16);
        } else {
            w0 = (ctx.i01 >> 16) | (ctx.q01 & 0xffff0000u);
            w1 = (ctx.i01 & 0xffffu) | ((ctx.q01 & 0xffffu) << 16);
            w2 = (ctx.i23 >> 16) | (ctx.q23 & 0xffff0000u);
        }
        ph = ctx.ph_bytes >> 3;
    }
#else
    uint32_t k = 0u;
    while (k < n_out) {
        const uint32_t w3 = src_linear[off++];
        const uint32_t t01 = taps[ph][0], t23 = taps[ph][1];
        const uint32_t s0 = cp_ofdm27_sample_iq66(w0, w1, w2, w3, t01, t23, sh);
        ph += 31u;
        if (ph < 225u) { w0 = w1; w1 = w2; w2 = w3; }
        else { ph -= 225u; w0 = w2; w1 = w3; w2 = src_linear[off++]; }

        uint32_t s1 = 0u;
        if (k + 1u < n_out) {
            const uint32_t w3b = src_linear[off++];
            const uint32_t t01b = taps[ph][0], t23b = taps[ph][1];
            s1 = cp_ofdm27_sample_iq66(w0, w1, w2, w3b, t01b, t23b, sh);
            ph += 31u;
            if (ph < 225u) { w0 = w1; w1 = w2; w2 = w3b; }
            else { ph -= 225u; w0 = w2; w1 = w3b; w2 = src_linear[off++]; }
            k += 2u;
        } else {
            k += 1u;
        }
        uint8_t *const p3 = dst + ((k - 1u) >> 1) * 3u;
        const uint32_t v = s0 | (s1 << 12);
        p3[0] = (uint8_t)(v & 0xffu);
        p3[1] = (uint8_t)((v >> 8) & 0xffu);
        p3[2] = (uint8_t)((v >> 16) & 0xffu);
    }
#endif

    st->ph = ph;
    st->h0 = w0; st->h1 = w1; st->h2 = w2;
    return 0u;
}

static inline uint32_t cp_ofdm27_run_iq66_s4(cp_ofdm27_t *st, const uint32_t *src_linear,
                                             uint32_t n_out, uint32_t shift, uint8_t *dst)
{
    return cp_ofdm27_run_iq66_s4_taps(st, src_linear, n_out, shift, dst, g_ofdm27_taps);
}

#ifdef TG_OPEN_OFDM_AP_MRC4_H
/* Tiled 4-antenna MRC4 + 27 MS/s IQ66 resampler shared identically by AP and CP.
 * Processes <=256 output samples (<=296 input samples) per tile in DTCM/L1D-hot SRAM
 * so no intermediate LK SRAM buffer is ever touched. Returns 12-bit peak (pk >> 4). */
#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
static inline CP_OFDM27_OPT_SIZE uint32_t cp_ofdm27_mrc4_iq66_tiled(
#else
static inline uint32_t cp_ofdm27_mrc4_iq66_tiled(
#endif
    const uint32_t *w, const uint32_t *ring_base, uint32_t ring_len,
    uint32_t rd_bytes, uint32_t ph0, uint32_t n_out, uint32_t shift_s4,
    uint8_t *dst, uint32_t *tile, uint32_t *out_tile)
{
    cp_ofdm27_t st;
    st.ph        = ph0;
    st.have_hist = 0u;
    st.h0 = st.h1 = st.h2 = 0u;

#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
    typedef void (*cp_s4_fn_t)(cp_ofdm27_ctx_t *, uint8_t *, uint8_t *, const uint32_t (*)[2]);
    static const cp_s4_fn_t s4_fns[5] = {
        cp_ofdm27_iq66_s4_sh20_asm,
        cp_ofdm27_iq66_s4_sh21_asm,
        cp_ofdm27_iq66_s4_sh22_asm,
        cp_ofdm27_iq66_s4_sh23_asm,
        cp_ofdm27_iq66_s4_sh24_asm
    };
    uint32_t sh = 14u + (shift_s4 > IQP_SHIFT_MAX_IQ66 ? IQP_SHIFT_MAX_IQ66 : shift_s4);
    if (sh < 20u) sh = 20u;
    else if (sh > 24u) sh = 24u;
    const cp_s4_fn_t s4_fn = s4_fns[sh - 20u];
#endif

    uint32_t off = rd_bytes;
    uint32_t rem = n_out;
    uint32_t pk  = 0u;

    while (rem > 0u) {
        const uint32_t m    = (rem > 256u) ? 256u : rem;
        const uint32_t adv  = m + (st.ph + 31u * m) / 225u;
        const uint32_t hist = st.have_hist ? 0u : 3u;
        const uint32_t need = hist + adv + 1u;

        ap_mrc4_combine_span_ring(w, ring_base, ring_len, off, need, tile);
        {
            const uint32_t x = tile[hist];
            IQP_PEAK_UPDATE(pk, x);
        }
        const uint32_t out_bytes = (m >> 1) * 3u;

#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
        uint32_t w0, w1, w2, soff = 0u;
        if (!st.have_hist) {
            w0 = tile[0]; w1 = tile[1]; w2 = tile[2];
            soff = 3u;
            st.have_hist = 1u;
        } else {
            w0 = st.h0; w1 = st.h1; w2 = st.h2;
        }
        const uint32_t w3 = tile[soff];
        cp_ofdm27_ctx_t ctx = {
            tile + soff + 1u,
            (w0 & 0xffffu) | ((w1 & 0xffffu) << 16),
            (w2 & 0xffffu) | ((w3 & 0xffffu) << 16),
            (w0 >> 16) | (w1 & 0xffff0000u),
            st.ph * 8u,
            (w2 >> 16) | (w3 & 0xffff0000u),
            sh
        };
        uint8_t *const od0 = out_tile ? (uint8_t *)out_tile : dst;
        s4_fn(&ctx, od0, od0 + out_bytes, g_ofdm27_taps);
        if (ctx.state == 0u) {
            st.h0 = (ctx.i01 & 0xffffu) | ((ctx.q01 & 0xffffu) << 16);
            st.h1 = (ctx.i01 >> 16) | (ctx.q01 & 0xffff0000u);
            st.h2 = (ctx.i23 & 0xffffu) | ((ctx.q23 & 0xffffu) << 16);
        } else {
            st.h0 = (ctx.i01 >> 16) | (ctx.q01 & 0xffff0000u);
            st.h1 = (ctx.i01 & 0xffffu) | ((ctx.q01 & 0xffffu) << 16);
            st.h2 = (ctx.i23 >> 16) | (ctx.q23 & 0xffff0000u);
        }
        st.ph = ctx.ph_bytes >> 3;

        if (out_tile) {
            if ((out_bytes & 15u) == 0u && ((uintptr_t)dst & 3u) == 0u) {
                cp_copy16_asm(out_tile, (uint32_t *)(void *)dst, out_bytes);
            } else {
                const uint8_t *const s = (const uint8_t *)out_tile;
                for (uint32_t i = 0u; i < out_bytes; i++) dst[i] = s[i];
            }
        }
#else
        uint8_t *const od0 = out_tile ? (uint8_t *)out_tile : dst;
        (void)cp_ofdm27_run_iq66_s4(&st, tile, m, shift_s4, od0);
        if (out_tile) {
            if ((out_bytes & 7u) == 0u && ((uintptr_t)dst & 3u) == 0u) {
                uint32_t *const d = (uint32_t *)(void *)dst;
                const uint32_t nw = out_bytes >> 2;
                for (uint32_t i = 0u; i < nw; i += 2u) {
                    d[i]      = out_tile[i];
                    d[i + 1u] = out_tile[i + 1u];
                }
            } else {
                const uint8_t *const s = (const uint8_t *)out_tile;
                for (uint32_t i = 0u; i < out_bytes; i++) dst[i] = s[i];
            }
        }
#endif

        dst += out_bytes;
        rem -= m;
        off += (hist + adv) << 3;
        while (off >= ring_len) off -= ring_len;
    }
    return pk >> 4;
}
#endif /* TG_OPEN_OFDM_AP_MRC4_H */

/* Host IQ88 C reference */
static inline uint32_t cp_ofdm27_run_iq88_taps(cp_ofdm27_t *st, const uint32_t *ring_base, uint32_t ring_len_bytes,
                                               uint32_t rd_bytes, uint32_t n_out, uint32_t shift,
                                               uint8_t *dst, uint32_t *out_rd_bytes,
                                               const uint32_t (*taps)[2])
{
    if (shift > IQP_SHIFT_MAX_IQ88) shift = IQP_SHIFT_MAX_IQ88;
    const uint32_t sh = 14u + shift;
    uint32_t off = rd_bytes;
    uint32_t w0, w1, w2;
    if (!st->have_hist) {
        w0 = ring_base[off >> 2]; off += 8u; if (off >= ring_len_bytes) off = 0u;
        w1 = ring_base[off >> 2]; off += 8u; if (off >= ring_len_bytes) off = 0u;
        w2 = ring_base[off >> 2]; off += 8u; if (off >= ring_len_bytes) off = 0u;
        st->have_hist = 1u;
    } else {
        w0 = st->h0; w1 = st->h1; w2 = st->h2;
    }

    uint32_t ph = st->ph;
    uint32_t pk = 0u, k = 0u;
    while (k < n_out) {
        const uint32_t w3 = ring_base[off >> 2];
        off += 8u; if (off >= ring_len_bytes) off = 0u;
        const uint32_t t01 = taps[ph][0], t23 = taps[ph][1];
        const uint16_t v = cp_ofdm27_sample_iq88(w0, w1, w2, w3, t01, t23, sh);
        dst[2u * k]      = (uint8_t)(v & 0xffu);
        dst[2u * k + 1u] = (uint8_t)(v >> 8);
        k++;
        ph += 31u;
        if (ph < 225u) { w0 = w1; w1 = w2; w2 = w3; }
        else { ph -= 225u; w0 = w2; w1 = w3; w2 = ring_base[off >> 2]; off += 8u; if (off >= ring_len_bytes) off = 0u; }
    }

    uint32_t off_pk = rd_bytes;
    for (uint32_t i = 0u; i < n_out; i += 32u) {
        const uint32_t w = ring_base[off_pk >> 2];
        IQP_PEAK_UPDATE(pk, w);
        off_pk += 256u;
        while (off_pk >= ring_len_bytes) off_pk -= ring_len_bytes;
    }

    st->ph = ph;
    st->h0 = w0; st->h1 = w1; st->h2 = w2;
    *out_rd_bytes = off;
    return pk;
}

static inline uint32_t cp_ofdm27_run_iq88(cp_ofdm27_t *st, const uint32_t *ring_base, uint32_t ring_len_bytes,
                                          uint32_t rd_bytes, uint32_t n_out, uint32_t shift,
                                          uint8_t *dst, uint32_t *out_rd_bytes)
{
    return cp_ofdm27_run_iq88_taps(st, ring_base, ring_len_bytes, rd_bytes, n_out, shift, dst, out_rd_bytes,
                                  g_ofdm27_taps);
}

/* Host reference / legacy IQ44 27.00 MS/s CP resampler */
static inline uint32_t cp_ofdm27_run_taps(cp_ofdm27_t *st, const uint32_t *ring_base, uint32_t ring_len_bytes,
                                         uint32_t rd_bytes, uint32_t n_out, uint32_t shift,
                                         uint8_t *dst, uint32_t *out_rd_bytes,
                                         const uint32_t (*taps)[2])
{
    if (shift > IQP_SHIFT_MAX_IQ44) shift = IQP_SHIFT_MAX_IQ44;
    const uint32_t sh = 14u + shift;
    uint32_t off = rd_bytes;
    uint32_t w0, w1, w2;
    if (!st->have_hist) {
        w0 = ring_base[off >> 2]; off += 8u; if (off >= ring_len_bytes) off = 0u;
        w1 = ring_base[off >> 2]; off += 8u; if (off >= ring_len_bytes) off = 0u;
        w2 = ring_base[off >> 2]; off += 8u; if (off >= ring_len_bytes) off = 0u;
        st->have_hist = 1u;
    } else {
        w0 = st->h0; w1 = st->h1; w2 = st->h2;
    }

    uint32_t ph = st->ph;
    uint32_t pk = 0u, k = 0u;
    while (k < n_out) {
        const uint32_t w3 = ring_base[off >> 2];
        off += 8u; if (off >= ring_len_bytes) off = 0u;
        const uint32_t t01 = taps[ph][0], t23 = taps[ph][1];
        dst[k++] = (uint8_t)cp_ofdm27_sample(w0, w1, w2, w3, t01, t23, sh);
        ph += 31u;
        if (ph < 225u) {
            w0 = w1; w1 = w2; w2 = w3;
        } else {
            ph -= 225u;
            w0 = w2; w1 = w3;
            w2 = ring_base[off >> 2];
            off += 8u; if (off >= ring_len_bytes) off = 0u;
        }
    }

    uint32_t off_pk = rd_bytes;
    for (uint32_t i = 0u; i < n_out; i += 32u) {
        const uint32_t w = ring_base[off_pk >> 2];
        IQP_PEAK_UPDATE(pk, w);
        off_pk += 256u;
        while (off_pk >= ring_len_bytes) off_pk -= ring_len_bytes;
    }

    st->ph = ph;
    st->h0 = w0; st->h1 = w1; st->h2 = w2;
    *out_rd_bytes = off;
    return pk;
}

static inline uint32_t cp_ofdm27_run(cp_ofdm27_t *st, const uint32_t *ring_base, uint32_t ring_len_bytes,
                                    uint32_t rd_bytes, uint32_t n_out, uint32_t shift,
                                    uint8_t *dst, uint32_t *out_rd_bytes)
{
    return cp_ofdm27_run_taps(st, ring_base, ring_len_bytes, rd_bytes, n_out, shift, dst, out_rd_bytes,
                             g_ofdm27_taps);
}

#endif /* TG_OPEN_OFDM_CP_OFDM27_H */
