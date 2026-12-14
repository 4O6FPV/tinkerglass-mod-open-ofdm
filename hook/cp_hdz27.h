/* SPDX-License-Identifier: MIT */
/* 225-phase 4-tap Kaiser-sinc (beta=2.5, fc=12.9 MHz) Q14 polyphase resampler: 30.72 MS/s -> 27.00 MS/s IQ44. */
#ifndef TG_HDZERO_CP_HDZ27_H
#define TG_HDZERO_CP_HDZ27_H

#ifndef IQP_NO_STDINT
#include <stdint.h>
#endif
#include "../view/iq_pack.h"

/* Auto-generated exact Q14 phases matching hdz_resample.c (up=225, down=256, each phase sums to 16384) */
static const uint32_t g_hdz27_taps[225][2] = {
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
} cp_hdz27_t;

static inline void cp_hdz27_reset(cp_hdz27_t *st)
{
    st->ph = 0u;
    st->h0 = st->h1 = st->h2 = 0u;
    st->have_hist = 0u;
}

static inline __attribute__((always_inline)) uint32_t cp_hdz27_sample(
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

#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
typedef struct {
    const uint32_t *rp;       /* +0x00 -> r0 */
    uint32_t        i01;      /* +0x04 -> r4: state0=[I1|I0], state1=[I1|I2] */
    uint32_t        i23;      /* +0x08 -> r5: state0=[I3|I2], state1=[I3|I4] */
    uint32_t        q01;      /* +0x0c -> r6: state0=[Q1|Q0], state1=[Q1|Q2] */
    uint32_t        ph_bytes; /* +0x10 -> r7: ph * 8 (0, 8, ..., 1792) */
    uint32_t        q23;      /* +0x14 -> r8: state0=[Q3|Q2], state1=[Q3|Q4] */
    uint32_t        state;    /* +0x18 -> written on exit: 0=state0, 1=state1 */
} cp_hdz27_ctx_t;

#define CP_HDZ27_STR_(x) #x
#define CP_HDZ27_STR(x)  CP_HDZ27_STR_(x)

#define CP_HDZ27_ASM_FN(NAME, SH)                                              \
__attribute__((noinline, naked))                                               \
static void NAME(cp_hdz27_ctx_t *ctx __attribute__((unused)),                  \
                 uint8_t *dst __attribute__((unused)),                         \
                 uint8_t *end __attribute__((unused)),                         \
                 const uint32_t (*taps)[2] __attribute__((unused)))            \
{                                                                              \
    __asm__ volatile(                                                          \
        "push    {r0, r4-r11, lr}\n\t"                                         \
        "mov     lr, r2\n\t"                                                   \
        "mov     r12, r0\n\t"                                                  \
        "ldmia   r12, {r0, r4, r5, r6, r7, r8}\n\t"                            \
        "cmp     r1, lr\n\t"                                                   \
        "bhs     9f\n\t"                                                       \
        "1:\n\t"                                                               \
        "pld     [r0, #128]\n\t"                                               \
        "add     r11, r3, r7\n\t"                                              \
        "ldr     r2, [r0], #8\n\t"                                             \
        "ldrd    r9, r10, [r11]\n\t"                                           \
        "adds    r7, r7, #248\n\t"                                             \
        "cmp     r7, #1800\n\t"                                                \
        "smuad   r11, r4, r9\n\t"                                              \
        "smuad   r12, r6, r9\n\t"                                              \
        "smlad   r11, r5, r10, r11\n\t"                                        \
        "pkhbt   r4, r5, r4\n\t"                                               \
        "smlad   r12, r8, r10, r12\n\t"                                        \
        "pkhbt   r6, r8, r6\n\t"                                               \
        "ssat    r11, #4, r11, asr #" CP_HDZ27_STR(SH) "\n\t"                  \
        "pkhbt   r5, r2, r5\n\t"                                               \
        "ssat    r12, #4, r12, asr #" CP_HDZ27_STR(SH) "\n\t"                  \
        "pkhtb   r8, r8, r2, asr #16\n\t"                                      \
        "bfi     r12, r11, #4, #4\n\t"                                         \
        "strb    r12, [r1], #1\n\t"                                            \
        "bge     2f\n\t"                                                       \
        "cmp     r1, lr\n\t"                                                   \
        "bhs     8f\n\t"                                                       \
        "3:\n\t"                                                               \
        "add     r11, r3, r7\n\t"                                              \
        "ldr     r2, [r0], #8\n\t"                                             \
        "ldrd    r9, r10, [r11]\n\t"                                           \
        "adds    r7, r7, #248\n\t"                                             \
        "cmp     r7, #1800\n\t"                                                \
        "smuadx  r11, r4, r9\n\t"                                              \
        "smuadx  r12, r6, r9\n\t"                                              \
        "smladx  r11, r5, r10, r11\n\t"                                        \
        "pkhbt   r4, r4, r5\n\t"                                               \
        "smladx  r12, r8, r10, r12\n\t"                                        \
        "pkhbt   r6, r6, r8\n\t"                                               \
        "ssat    r11, #4, r11, asr #" CP_HDZ27_STR(SH) "\n\t"                  \
        "pkhbt   r5, r5, r2, lsl #16\n\t"                                      \
        "ssat    r12, #4, r12, asr #" CP_HDZ27_STR(SH) "\n\t"                  \
        "pkhbt   r8, r8, r2\n\t"                                               \
        "bfi     r12, r11, #4, #4\n\t"                                         \
        "strb    r12, [r1], #1\n\t"                                            \
        "bge     4f\n\t"                                                       \
        "cmp     r1, lr\n\t"                                                   \
        "blo     1b\n\t"                                                       \
        "9:\n\t"                                                               \
        "movs    r2, #0\n\t"                                                   \
        "b       7f\n\t"                                                       \
        "8:\n\t"                                                               \
        "movs    r2, #1\n\t"                                                   \
        "7:\n\t"                                                               \
        "ldr     r12, [sp, #0]\n\t"                                            \
        "stmia   r12, {r0, r4, r5, r6, r7, r8}\n\t"                            \
        "str     r2, [r12, #24]\n\t"                                           \
        "add     sp, sp, #4\n\t"                                               \
        "pop     {r4-r11, pc}\n\t"                                             \
        "2:\n\t"                                                               \
        "sub     r7, r7, #1800\n\t"                                            \
        "ldr     r9, [r0], #8\n\t"                                             \
        "pkhbt   r4, r4, r5\n\t"                                               \
        "pkhbt   r5, r5, r9, lsl #16\n\t"                                      \
        "pkhbt   r6, r6, r8\n\t"                                               \
        "pkhbt   r8, r8, r9\n\t"                                               \
        "cmp     r1, lr\n\t"                                                   \
        "blo     1b\n\t"                                                       \
        "b       9b\n\t"                                                       \
        "4:\n\t"                                                               \
        "sub     r7, r7, #1800\n\t"                                            \
        "ldr     r9, [r0], #8\n\t"                                             \
        "pkhbt   r4, r5, r4\n\t"                                               \
        "pkhbt   r5, r9, r5\n\t"                                               \
        "pkhbt   r6, r8, r6\n\t"                                               \
        "pkhtb   r8, r8, r9, asr #16\n\t"                                      \
        "cmp     r1, lr\n\t"                                                   \
        "blo     3b\n\t"                                                       \
        "b       8b\n\t"                                                       \
    );                                                                         \
}

CP_HDZ27_ASM_FN(cp_hdz27_asm_14, 14)
CP_HDZ27_ASM_FN(cp_hdz27_asm_15, 15)
CP_HDZ27_ASM_FN(cp_hdz27_asm_16, 16)
CP_HDZ27_ASM_FN(cp_hdz27_asm_17, 17)
CP_HDZ27_ASM_FN(cp_hdz27_asm_18, 18)
CP_HDZ27_ASM_FN(cp_hdz27_asm_19, 19)
CP_HDZ27_ASM_FN(cp_hdz27_asm_20, 20)
CP_HDZ27_ASM_FN(cp_hdz27_asm_21, 21)
CP_HDZ27_ASM_FN(cp_hdz27_asm_22, 22)
CP_HDZ27_ASM_FN(cp_hdz27_asm_23, 23)
CP_HDZ27_ASM_FN(cp_hdz27_asm_24, 24)
CP_HDZ27_ASM_FN(cp_hdz27_asm_25, 25)
#endif

/* Resample `n_out` 27.00 MS/s IQ44 samples from stride-2 30.72 MS/s SHARERAM ring starting at `rd_bytes`,
 * using the supplied tap table (may reside in L1D-cached RAM).
 * Returns max(|I|, |Q|) scanned every 256th sample; writes updated ring byte offset to `*out_rd_bytes`. */
static inline uint32_t cp_hdz27_run_taps(cp_hdz27_t *st, const uint32_t *ring_base, uint32_t ring_len_bytes,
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
#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
        const uint32_t rem_in = (ring_len_bytes - off) >> 3;
        if (rem_in >= 8u && shift <= 11u) {
            uint32_t m = ((rem_in - 4u) * 225u) >> 8;
            if (m > n_out - k) m = n_out - k;
            if (m >= 2u) {
                const uint32_t w3 = ring_base[off >> 2];
                cp_hdz27_ctx_t ctx = {
                    (const uint32_t *)((const uint8_t *)ring_base + off + 8u),
                    (w0 & 0xffffu) | ((w1 & 0xffffu) << 16),
                    (w2 & 0xffffu) | ((w3 & 0xffffu) << 16),
                    (w0 >> 16) | (w1 & 0xffff0000u),
                    ph * 8u,
                    (w2 >> 16) | (w3 & 0xffff0000u),
                    0u
                };
                uint8_t *const d0 = dst + k;
                uint8_t *const d1 = d0 + m;
                switch (shift) {
                    case 0u:  cp_hdz27_asm_14(&ctx, d0, d1, taps); break;
                    case 1u:  cp_hdz27_asm_15(&ctx, d0, d1, taps); break;
                    case 2u:  cp_hdz27_asm_16(&ctx, d0, d1, taps); break;
                    case 3u:  cp_hdz27_asm_17(&ctx, d0, d1, taps); break;
                    case 4u:  cp_hdz27_asm_18(&ctx, d0, d1, taps); break;
                    case 5u:  cp_hdz27_asm_19(&ctx, d0, d1, taps); break;
                    case 6u:  cp_hdz27_asm_20(&ctx, d0, d1, taps); break;
                    case 7u:  cp_hdz27_asm_21(&ctx, d0, d1, taps); break;
                    case 8u:  cp_hdz27_asm_22(&ctx, d0, d1, taps); break;
                    case 9u:  cp_hdz27_asm_23(&ctx, d0, d1, taps); break;
                    case 10u: cp_hdz27_asm_24(&ctx, d0, d1, taps); break;
                    case 11u: cp_hdz27_asm_25(&ctx, d0, d1, taps); break;
                    default:  break;
                }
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
        dst[k++] = (uint8_t)cp_hdz27_sample(w0, w1, w2, w3, t01, t23, sh);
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
    for (uint32_t i = 0u; i < n_out; i += 256u) {
        const uint32_t w = ring_base[off_pk >> 2];
        IQP_PEAK_UPDATE(pk, w);
        off_pk += 2048u;
        while (off_pk >= ring_len_bytes) off_pk -= ring_len_bytes;
    }

    st->ph = ph;
    st->h0 = w0; st->h1 = w1; st->h2 = w2;
    *out_rd_bytes = off;
    return pk;
}

static inline uint32_t cp_hdz27_run(cp_hdz27_t *st, const uint32_t *ring_base, uint32_t ring_len_bytes,
                                    uint32_t rd_bytes, uint32_t n_out, uint32_t shift,
                                    uint8_t *dst, uint32_t *out_rd_bytes)
{
    return cp_hdz27_run_taps(st, ring_base, ring_len_bytes, rd_bytes, n_out, shift, dst, out_rd_bytes,
                             g_hdz27_taps);
}

#endif /* TG_HDZERO_CP_HDZ27_H */
