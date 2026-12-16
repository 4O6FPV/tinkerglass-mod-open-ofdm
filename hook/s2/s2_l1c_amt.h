/* SPDX-License-Identifier: MIT */
/*
 * s2_l1c_amt.h — Strictly receive-only L1C AMT control builders for Goggles 3 stock L1C.
 *
 * Allows standalone compiled CP firmware (cp_sdr) to drive stock l1c.img directly over
 * IPC ch 19 (CP -> L1C) with zero stock cp.img or ap.img required:
 *   - msg 0x01 (mode=5): enter AMT mode (halts O4 idle search, sets amt_active=1)
 *   - msg 0x12 (role=1, mode=1, submode=0): strictly RX-only RFIC + RXDFE tune
 *     preserving stock L1C RXDFE digital filter & AGC tables (0x7120eb50, 0x71200824)
 */
#ifndef S2_L1C_AMT_H
#define S2_L1C_AMT_H

#include <stdint.h>
#include "s2_hw.h"
#include "s2_cm7.h"
#include "s2_ipc.h"

/* Verified Goggles 3 L1C DTCM addresses (global view 0x712xxxxx) */
#define S2_L1C_DUMP_BASE_PTR   0x71202780u
#define S2_L1C_RX_GAIN_CTL     0x712035d4u  /* bit 7 = built-in manual RX gain override */
#define S2_L1C_RX_GAIN_VAL     0x71203600u  /* int16 fixed gain in dB (-45..+45) */
#define S2_L1C_RXDFE_DUMP_CTL  0x71203634u
#define S2_L1C_RXDFE_COEF_A    0x7120eb50u  /* 28 B/chain filter/scale table */
#define S2_L1C_RXDFE_COEF_B    0x71200824u  /* 72 B AGC shift/threshold table */
#define S2_L1C_AMT_GAIN_BASE   0x712360d4u  /* 8 x int16 per-antenna live AMT RX gain */
#define S2_L1C_AMT_GAIN_EN     0x712361aeu  /* u16 enable for AMT per-antenna gain */
#define S2_L1C_RF_TICKS        0x71248f44u
#define S2_L1C_RF_CUR_NF       0x71248f7cu  /* cur_bw << 16 | cur_nf */
#define S2_L1C_RF_MODE_BLK     0x71248d90u
#define S2_L1C_LINK0_STATE     0x712796f0u  /* +0x00=amt_active, +0x0e=link_mode */
#define S2_L1C_CFG4_ADDR       0x71279728u  /* must be 0 or 2 before msg 0x12 */
#define S2_L1C_ROLE_BASE       0x71286028u
#define S2_L1C_ROLE_IDX_ADDR   0x71286035u

/* Band 4 NF bounds (stock vs LK-expanded 5470.5..5969.5 MHz, Goggles 3) */
#define S2_L1C_BAND4_CHECK_ADDR 0x71047084u
#define S2_L1C_BAND4_STOCK_VAL  0x0a8009ebu
#define S2_L1C_BAND4_EXP_VAL    0x0adf08ecu
#define S2_BAND4_NF_MIN_STOCK   0x09ebu /* 5725.5 MHz */
#define S2_BAND4_NF_MAX_STOCK   0x0a80u /* 5874.5 MHz */
#define S2_BAND4_NF_MIN_EXP     0x08ecu /* 5470.5 MHz */
#define S2_BAND4_NF_MAX_EXP     0x0adfu /* 5969.5 MHz */

/* Verified G3 Goggles 3 L1C AMT UAV slot-scheduler trampoline (SHARERAM, AMT-only:
 * stock L1C segment @ 0x73053f54 is ONLY invoked when amt_active==1 && role==1 && link_mode in {2,3};
 * installed while dormant [amt_active==0] and restored byte-for-byte after AMT exit):
 *   CTL = 0x00 : fall through to stock 0x73053f54 (bw=5 emits 6 slots w/ 0x97 TDD gaps on SF2/6)
 *   CTL = 0x99 : emit 1x 0x99 RX data slot per call -> gapless 10/10 subframes for bw=5/6 (no 6-slot merge overflow)
 *   CTL = 0xac : bw<=4 RFIC RX-ON + SPI gain-latch slot (bit 14 set in stock L1C segment @ 0x7302fb90)
 *   CTL = 0xad : bw<=4 16/16 gapless 14-symbol continuous RX slot
 *   CTL = 0xae : bw<=4 RFIC RX-STOP slot (bit 15 set, cleanly closes search session) */
#define S2_L1C_AMT_SCHED_HOOK   0x73053f54u
#define S2_L1C_AMT_SCHED_ORIG   0x47ffe92du /* push.w {r0..sl, lr} */
#define S2_L1C_AMT_SCHED_BR     0xbd14f014u /* b.w #0x73068980 */
#define S2_L1C_AMT_TRAMP_BASE   0x73068980u
#define S2_L1C_AMT_TRAMP_CTL    0x730689b0u
#define S2_L1C_AMT_TRAMP_SHOTS  0x730689b4u /* incremented every time one-shot 0x000100ac fires */
#define S2_L1C_NCO_STEP_ADDR    0x730689bcu /* atomic 32-bit RXDFE NCO step read by LK-patched 0x7101685c */
#define S2_L1C_AMT_CTL_ONESHOT_AC 0x000100acu /* emit 0xac ONCE on next L1C tick, auto-switch -> 0xad */
#define S2_L1C_ASSERT_FLAG      0x71205090u /* stock L1C firmware @ 0x44a56: set to 1 if L1C asserts */

static inline int s2_l1c_band4_is_expanded(void)
{
    return S2_REG32(S2_L1C_BAND4_CHECK_ADDR) == S2_L1C_BAND4_EXP_VAL;
}

static inline int s2_l1c_tramp_install(void)
{
    if (S2_REG8(S2_L1C_LINK0_STATE + 0x00u) != 0u) return 0; /* only install while dormant */
    if (S2_REG32(S2_L1C_AMT_SCHED_HOOK) == S2_L1C_AMT_SCHED_BR) return 1;
    if (S2_REG32(S2_L1C_AMT_SCHED_HOOK) != S2_L1C_AMT_SCHED_ORIG) return 0;

    /* 14-word self-clearing one-shot trampoline @ 0x73068980..0x730689b7 (verified via Capstone):
     *   - CTL == 0:          falls through untouched to original push.w + b.w #0x73053f58
     *   - CTL in 1..0xffff:  sticky emit (0x99/0xac/0xad/0xae)
     *   - CTL == 0x000100ac: emits 0x00ac ONCE on next L1C tick, auto-writes 0x000000ad back to
     *                        0x730689b0, and increments 32-bit one-shot counter at 0x730689b4 */
    static const uint32_t tramp[14] = {
        0x2b004b0bu, /* 0x80: ldr  r3, [pc, #0x2c] (0x730689b0); cmp  r3, #0 */
        0x8013d00eu, /* 0x84: beq  #0x730689a4;                 strh r3, [r2] */
        0xd0050c1bu, /* 0x88: lsrs r3, r3, #16;                 beq  #0x73068998 */
        0x20ada108u, /* 0x8c: adr  r1, #0x20 (0x730689b0);      movs r0, #0xad */
        0x68486008u, /* 0x90: str  r0, [r1];                    ldr  r0, [r1, #4] */
        0x60483001u, /* 0x94: adds r0, #1;                      str  r0, [r1, #4] */
        0x73282001u, /* 0x98: movs r0, #1;                      strb r0, [r5, #0xc] */
        0xbf004770u, /* 0x9c: bx   lr;                          nop */
        0xbf00bf00u, /* 0xa0: nop;                              nop */
        0x47ffe92du, /* 0xa4: push.w {r0..sl, lr} (displaced original insn) */
        0xbad6f7ebu, /* 0xa8: b.w  #0x73053f58 */
        0x00000000u, /* 0xac: pad */
        0x00000000u, /* 0xb0: S2_L1C_AMT_TRAMP_CTL */
        0x00000000u, /* 0xb4: S2_L1C_AMT_TRAMP_SHOTS */
    };
    for (uint32_t i = 0u; i < 14u; i++) {
        S2_REG32(S2_L1C_AMT_TRAMP_BASE + i * 4u) = tramp[i];
    }
    cm7_dsb(); cm7_isb();
    S2_REG32(S2_L1C_AMT_SCHED_HOOK) = S2_L1C_AMT_SCHED_BR;
    cm7_dsb(); cm7_isb();
    return 1;
}

static inline void s2_l1c_tramp_uninstall(void)
{
    if (S2_REG8(S2_L1C_LINK0_STATE + 0x00u) != 0u) return; /* only restore while dormant */
    if (S2_REG32(S2_L1C_AMT_SCHED_HOOK) == S2_L1C_AMT_SCHED_BR) {
        S2_REG32(S2_L1C_AMT_SCHED_HOOK) = S2_L1C_AMT_SCHED_ORIG;
        cm7_dsb(); cm7_isb();
    }
    for (uint32_t i = 0u; i < 14u; i++) {
        S2_REG32(S2_L1C_AMT_TRAMP_BASE + i * 4u) = 0u;
    }
    cm7_dsb(); cm7_isb();
}

static inline void s2_l1c_tramp_set_ctl(uint32_t ctl)
{
    S2_REG32(S2_L1C_AMT_TRAMP_CTL) = ctl;
    cm7_dsb();
}

/* Set live per-antenna RFIC RX gain in dB (-45..+45) via 0x712360d4..e3 (8 x int16).
 * ant_mask: bit k selects antenna k (0..7); 0 or 0xff updates all 8 antenna slots. */
static inline void s2_l1c_set_ant_gain_db(uint32_t ant_mask, int16_t gain_db)
{
    if (gain_db < -45) gain_db = -45;
    if (gain_db >  45) gain_db =  45;
    if (ant_mask == 0u) ant_mask = 0xffu;

    uint16_t u16 = (uint16_t)gain_db;
    for (uint32_t k = 0u; k < 8u; k++) {
        if (ant_mask & (1u << k)) {
            S2_REG16(S2_L1C_AMT_GAIN_BASE + k * 2u) = u16;
        }
    }
    S2_REG16(S2_L1C_AMT_GAIN_EN) = 1u;
    uint32_t v = S2_REG32(S2_L1C_RX_GAIN_VAL);
    S2_REG32(S2_L1C_RX_GAIN_VAL) = (v & 0xffff0000u) | (uint32_t)u16;
    S2_REG32(S2_L1C_RX_GAIN_CTL) |= 0x80u;
    cm7_dsb();
}

static inline int16_t s2_l1c_read_ant_gain_db(uint32_t ant_idx)
{
    if (ant_idx >= 8u) return 0;
    return (int16_t)S2_REG16(S2_L1C_AMT_GAIN_BASE + ant_idx * 2u);
}

static inline void s2_l1c_clear_rx_gain(void)
{
    S2_REG16(S2_L1C_AMT_GAIN_EN) = 0u;
    S2_REG32(S2_L1C_RX_GAIN_CTL) &= ~0x80u;
    S2_REG32(S2_L1C_RX_GAIN_VAL) &= 0xffff0000u;
    cm7_dsb();
}

static inline uint8_t s2_l1c_read_role_byte(void)
{
    uint8_t idx = S2_REG8(S2_L1C_ROLE_IDX_ADDR);
    if (idx > 1u) return 0xffu;
    return S2_REG8(S2_L1C_ROLE_BASE + 1u + (uint32_t)idx * 6u);
}

static inline uint8_t s2_l1c_amt_active(void)
{
    return S2_REG8(S2_L1C_LINK0_STATE + 0x00u);
}

static inline uint8_t s2_l1c_link_mode(void)
{
    return S2_REG8(S2_L1C_LINK0_STATE + 0x0eu);
}

/* Mandatory TX-safety gate before any AMT RX tune message.
 * Note: fp[0] (0x71286028 + 1 + idx*6) holds cfg4 mode: 0 = DATA, 2 = SEARCH (RX-safe),
 * while 9 = TX CW (submode 1/2/3/7, FORBIDDEN). */
static inline int s2_l1c_is_rx_safe(void)
{
    uint8_t mode_byte = s2_l1c_read_role_byte();
    if (mode_byte != 0u && mode_byte != 2u) return 0;
    uint8_t cfg4 = S2_REG8(S2_L1C_CFG4_ADDR);
    if (cfg4 != 0u && cfg4 != 2u) return 0;
    return 1;
}

/* Build 8-byte CP -> L1C msg 0x05 (register/activate link 0 in L1C's 1 ms frame scheduler,
 * verified in stock L1C segment @ 0x73045e36 -> stock L1C firmware @ 0x0389dc + 0x02c710 [ind 0x0517]). */
static inline uint32_t s2_l1c_build_msg_0x05_link_add(uint8_t out[8], uint8_t link_id)
{
    struct s2_cp2l1c_hdr *h = (struct s2_cp2l1c_hdr *)out;
    h->total_len = 8u;
    h->sub_flag  = 0u;
    h->link_id   = link_id;
    h->msg_id    = 0x0005u;
    return 8u;
}

/* Build 14-byte CP -> L1C msg 0x01 (mode=5 enter AMT, mode=1 exit AMT).
 * cfg4 (out[12] -> 0x71279728 per stock L1C segment @ 0x7305354a):
 *   0 = DATA mode (fp[2]=0, 6-slot 0x99/0x97)
 *   2 = SEARCH mode (fp[2]=1, 1-slot 0xac/0xad, supports bw=3..6 per 0x73054478). */
static inline uint32_t s2_l1c_build_msg_0x01_amt_cfg(uint8_t out[14], int enable_amt, uint8_t cfg4)
{
    for (uint32_t i = 0u; i < 14u; i++) out[i] = 0u;
    struct s2_cp2l1c_hdr *h = (struct s2_cp2l1c_hdr *)out;
    h->total_len = 14u;
    h->sub_flag  = 0u;
    h->link_id   = 0u;
    h->msg_id    = S2_L1C_MSG_MODE;
    out[8]  = enable_amt ? 5u : 1u; /* stock CP firmware @ 0x69ec (enter=5) / 0x17560 (exit=1) */
    out[12] = enable_amt ? cfg4 : 0u;
    return 14u;
}

static inline uint32_t s2_l1c_build_msg_0x01_amt(uint8_t out[14], int enable_amt)
{
    return s2_l1c_build_msg_0x01_amt_cfg(out, enable_amt, 0u);
}

/* Build 292-byte (8 + 0x11c) strictly RX-only CP -> L1C msg 0x12 (equivalent to hlc_amt 0x603
 * with role=1, mode=1, submode=0 -> commits RX stages 0x1b/0x1c only, NEVER TX 0x1d).
 * Copies stock L1C RXDFE digital filter & AGC tables from live L1C DTCM. */
static inline uint32_t s2_l1c_build_msg_0x12_rx_tune(uint8_t out[292],
                                                     uint16_t nf, uint8_t bw,
                                                     uint8_t ant_mask, int16_t gain_db,
                                                     const uint8_t *saved_ca,
                                                     const uint8_t *saved_cb)
{
    for (uint32_t i = 0u; i < 292u; i++) out[i] = 0u;
    struct s2_cp2l1c_hdr *h = (struct s2_cp2l1c_hdr *)out;
    h->total_len = 292u; /* 8 + 284 (0x11c) */
    h->sub_flag  = 0u;
    h->link_id   = 0u;
    h->msg_id    = S2_L1C_MSG_AMT_603;

    uint8_t *b = &out[8];
    b[0x00u] = 1u; /* mode=1 (UAV RX-only) */
    b[0x01u] = 1u; /* role=1 (UAV) */
    b[0x02u] = bw;
    b[0x03u] = 0u; /* submode=0 (NEVER TX!) */
    b[0x08u] = (uint8_t)(nf & 0xffu);
    b[0x09u] = (uint8_t)((nf >> 8) & 0xffu);
    b[0x0au] = (uint8_t)(ant_mask & 0x0fu);
    b[0x0bu] = 0u;

    if (gain_db < -45) gain_db = -45;
    if (gain_db >  45) gain_db =  45;
    for (uint32_t k = 0u; k < 8u; k++) {
        b[0x0cu + k * 2u]      = (uint8_t)((uint16_t)gain_db & 0xffu);
        b[0x0cu + k * 2u + 1u] = (uint8_t)(((uint16_t)gain_db >> 8) & 0xffu);
    }

    const volatile uint8_t *ca = saved_ca ? (const volatile uint8_t *)saved_ca
                                          : (const volatile uint8_t *)(uintptr_t)S2_L1C_RXDFE_COEF_A;
    const volatile uint8_t *cb = saved_cb ? (const volatile uint8_t *)saved_cb
                                          : (const volatile uint8_t *)(uintptr_t)S2_L1C_RXDFE_COEF_B;

    b[0x90u] = ca[0x00u]; b[0x91u] = ca[0x01u]; b[0x92u] = ca[0x02u];
    for (uint32_t k = 0u; k < 10u; k++) b[0x94u + k] = ca[0x04u + k];
    b[0x9eu] = ca[0x0eu];
    for (uint32_t k = 0u; k < 12u; k++) b[0xa0u + k] = ca[0x10u + k];

    b[0xb4u] = cb[0x00u];
    b[0xb5u] = cb[0x04u]; b[0xb6u] = cb[0x05u]; b[0xb7u] = cb[0x06u];
    b[0xb8u] = cb[0x40u]; b[0xb9u] = cb[0x41u]; b[0xbau] = cb[0x42u];
    for (uint32_t k = 0u; k < 6u; k++) b[0xbcu + k] = cb[0x10u + k];
    for (uint32_t k = 0u; k < 6u; k++) b[0xc2u + k] = cb[0x28u + k];
    return 292u;
}

/*
 * Strictly RX-only volatile wideband filter override for bw=5 (30.72 MSPS) in L1C ITCM (Goggles 3):
 *   Door 1 (RFIC analog baseband LPF): stock L1C firmware @ 0x710127c8 (ip=4 branch taken by bw=5)
 *     Literal pool word at 0x710129c0 (stock 0x0002127f) computes the factory RC-calibrated
 *     RX-only cap code r7 = -9 + ((mult * (rc_cal[chip] + 34)) >> 15) written to RFIC
 *     page 4 reg 0x77 (0x783c, 0x7c04, 0x7700|r7) inside the [r1,#2]==1 RX SPI branch.
 *     NEVER touches TX LPF r6 (computed via shifts/adds at 0x127e2..0x127ee) or any TX register.
 *     Smaller mult -> smaller cap code r7 -> wider analog LPF cutoff (fc ~ 1950 / r7 MHz):
 *       0x0002127f (stock bw=5): r7 ~ 194..210 -> fc ~ +/-10.1 MHz (~20 MHz RF BW)
 *       0x00016800:              r7 ~ 128..140 -> fc ~ +/-15.0 MHz (~30 MHz RF BW)
 *       0x00014000:              r7 ~ 113..123 -> fc ~ +/-16.5 MHz (~33 MHz RF BW)
 *       0x000107f1 (stock ip=6): r7 ~  92..100 -> fc ~ +/-20.0 MHz (~40 MHz RF BW)
 *     Also disables the freq_same && bw_same cache-skip at 0x710129e0 (movs r0,#0 -> #1) so
 *     L1C always re-emits the updated 0x7700|r7 SPI write even when re-tuning at the same freq/bw.
 *   Door 2 (RXDFE digital channel filter): stock L1C firmware @ 0x71015d44 (`bic #8` -> `orr #8`)
 *     Sets bit 3 of RXDFE descriptor offset +0x18, bypassing the 1:1 LTE +/-9.5 MHz Channel FIR
 *     while preserving exact 30.72 MSPS (/8 HBF) decimation and 100% gapless 236.11 MB/s DMA.
 */
#define S2_L1C_RFIC_RC_CAL_ADDR    0x7120109eu /* uint16_t rc_cal[2] */
#define S2_L1C_RFIC_LPF_MULT_STOCK 0x0002127fu /* stock bw=5 (ip=4, ~20 MHz RF BW, fc=+/-10.1 MHz) */
#define S2_L1C_RFIC_LPF_MULT_30M   0x00016800u /* ~30 MHz RF BW (fc~+/-15 MHz, sharp 30.72 MSPS AAF) */
#define S2_L1C_RFIC_LPF_MULT_33M   0x00014000u /* ~33 MHz RF BW (fc~+/-16.5 MHz) */
#define S2_L1C_RFIC_LPF_MULT_40M   0x000107f1u /* stock ip=6 (~40 MHz RF BW, fc~+/-20 MHz) */

#define S2_RXDFE_FILT_BYPASS_CHFIR (1u << 0)
#define S2_RXDFE_FILT_ENABLE_DCOC  (1u << 1) /* clear desc[+0x18] bit 22 (RXDFE hw DCOC on) */
#define S2_RXDFE_FILT_BW5_2ANT     (1u << 2) /* lift stock L1C segment bw==5 SEARCH 1-ant cap -> 2-ant (ANT2+ANT3) */

static inline int s2_l1c_set_rx_filter(uint32_t rfic_lpf_mult, uint32_t rxdfe_flags,
                                       uint32_t *out_r7_pair, uint32_t *out_rc_pair)
{
    uint32_t w_rc_ptr   = S2_REG32(0x710129bcu); /* 0x2000109e (adjacent to 0x710129c0!) */
    uint32_t w_lpf_next = S2_REG32(0x710129c4u); /* 0x0001c2f0 (adjacent to 0x710129c0!) */
    uint32_t w_lpf_skip = S2_REG32(0x710129e0u); /* low16=0x2000/0x2001, high16=0xf8b1 */
    uint32_t w_fir      = S2_REG32(0x71015d44u); /* 0x0008f020 (bic #8) or 0x0008f040 (orr #8) */

    /* Signature-verify fixed adjacent words for Goggles 3 before any ITCM write */
    if (w_rc_ptr != 0x2000109eu || w_lpf_next != 0x0001c2f0u ||
        (w_lpf_skip >> 16) != 0xf8b1u || (w_fir >> 16) != 0x0008u) {
        return 0;
    }

    uint32_t mult = (rfic_lpf_mult == 0u) ? S2_L1C_RFIC_LPF_MULT_STOCK : rfic_lpf_mult;
    /* Read live RFIC RC-calibration words and enforce safe r7 in [48..255] to avoid analog saturation */
    uint32_t rc_word = S2_REG32(S2_L1C_RFIC_RC_CAL_ADDR & ~3u);      /* 0x7120109c */
    uint32_t rc_hi   = S2_REG32((S2_L1C_RFIC_RC_CAL_ADDR & ~3u) + 4u); /* 0x712010a0 */
    uint16_t rc0     = (uint16_t)(rc_word >> 16);
    uint16_t rc1     = (uint16_t)(rc_hi & 0xffffu);
    int32_t  r7_0    = -9 + (int32_t)(((uint64_t)mult * ((uint32_t)rc0 + 34u)) >> 15);
    int32_t  r7_1    = -9 + (int32_t)(((uint64_t)mult * ((uint32_t)rc1 + 34u)) >> 15);
    if (out_rc_pair) *out_rc_pair = ((uint32_t)rc1 << 16) | (uint32_t)rc0;
    if (out_r7_pair) *out_r7_pair = (((uint32_t)(r7_1 & 0xffff)) << 16) | (uint32_t)(r7_0 & 0xffff);
    if (r7_0 < 48 || r7_0 > 255 || r7_1 < 48 || r7_1 > 255) {
        return -1;
    }

    /* Door 1: RX-only RFIC analog LPF literal pool word + disable freq_same&&bw_same skip */
    S2_REG32(0x710129c0u) = mult;
    uint16_t skip_hw = (rfic_lpf_mult == 0u) ? 0x2000u : 0x2001u;
    S2_REG32(0x710129e0u) = (w_lpf_skip & 0xffff0000u) | (uint32_t)skip_hw;

    /* Door 2: RXDFE Channel FIR bypass (bit 3 of [r4,#0x18] @ 0x71015d44) */
    S2_REG32(0x71015d44u) = (rxdfe_flags & S2_RXDFE_FILT_BYPASS_CHFIR) ? 0x0008f040u : 0x0008f020u;

    /* Door 3: Hardware RXDFE DCOC enable — clear bit 22 (0x00400000) of desc[+0x18]:
     *   - stock L1C firmware @ 0x7101564e: ldrb r3,[r3,#0x14] (0x7d1b6d4b) -> movs r3,#0 (0x23006d4b) [ITCM!]
     *   - stock L1C firmware @ 0x710157b8: mov.w r3,#0x400000 (0x0380f44f) -> mov.w r3,#0 (0x0300f04f)
     *   - stock L1C firmware @ 0x710159b4: lit 0x3ff78001                  -> 0x3fb78001
     *   - stock L1C segment @ 0x730197a8: orr r4,r7,#0x400000(0x0480f447) -> bic r4,r7,#0x400000 (0x0480f427)
     *   - stock L1C segment @ 0x73019870: ldrb r6,[r6,#0x14] (0xf3667d36) -> movs r6,#0          (0xf3662600)
     *   - stock L1C segment @ 0x730199c8: orr r0,r0,#0x400000(0x0080f440) -> bic r0,r0,#0x400000 (0x0080f420) */
    if ((S2_REG32(0x7101564cu) & 0xffffu) == 0x6d4bu && S2_REG32(0x71015650u) == 0x5496f363u) {
        S2_REG32(0x7101564cu) = (rxdfe_flags & S2_RXDFE_FILT_ENABLE_DCOC) ? 0x23006d4bu : 0x7d1b6d4bu;
    }
    if (S2_REG32(0x710157b4u) == 0x604a600au && S2_REG32(0x710157bcu) == 0x4614608au) {
        S2_REG32(0x710157b8u) = (rxdfe_flags & S2_RXDFE_FILT_ENABLE_DCOC) ? 0x0300f04fu : 0x0380f44fu;
    }
    if (S2_REG32(0x710159b0u) == 0x78000020u && S2_REG32(0x710159b8u) == 0x80000400u) {
        S2_REG32(0x710159b4u) = (rxdfe_flags & S2_RXDFE_FILT_ENABLE_DCOC) ? 0x3fb78001u : 0x3ff78001u;
    }
    if (S2_REG32(0x730197a4u) == 0x69d36716u && S2_REG32(0x730197acu) == 0x4480f024u) {
        S2_REG32(0x730197a8u) = (rxdfe_flags & S2_RXDFE_FILT_ENABLE_DCOC) ? 0x0480f427u : 0x0480f447u;
    }
    uint32_t w_dcoc      = S2_REG32(0x73019870u);
    uint32_t w_dcoc_next = S2_REG32(0x73019874u);
    if ((w_dcoc >> 16) == 0xf366u && w_dcoc_next == 0x61945496u) {
        S2_REG32(0x73019870u) = (rxdfe_flags & S2_RXDFE_FILT_ENABLE_DCOC) ? 0xf3662600u : 0xf3667d36u;
    }
    if (S2_REG32(0x730199c4u) == 0x1098f8d4u && S2_REG32(0x730199ccu) == 0x0000f420u) {
        S2_REG32(0x730199c8u) = (rxdfe_flags & S2_RXDFE_FILT_ENABLE_DCOC) ? 0x0080f420u : 0x0080f440u;
    }

    /* Door 4: Lift bw==5 SEARCH 1-antenna clamp (stock L1C segment @ 0x7302f9d2: movs r0,#1 -> movs r0,#2)
     * Enables full 2-antenna (ANT2 + ANT3) gapless 0xad RX at bw=5 (27.000 / 30.72 MSPS). */
    uint32_t w_ant      = S2_REG32(0x7302f9d0u);
    uint32_t w_ant_next = S2_REG32(0x7302f9d4u);
    if ((w_ant & 0xffffu) == 0xe000u && w_ant_next == 0x00e1f884u) {
        S2_REG32(0x7302f9d0u) = (rxdfe_flags & S2_RXDFE_FILT_BW5_2ANT) ? 0x2002e000u : 0x2001e000u;
    }

    cm7_dsb(); cm7_isb();
    return 1;
}

#endif /* S2_L1C_AMT_H */
