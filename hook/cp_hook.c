// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * cp_hook.c — Volatile Sparrow2 CP (624 MHz Cortex-M7) offload hook for OpenOFDM
 * 30.72 MS/s -> 27.00 MS/s polyphase resampling + IQ44 packing.
 *
 * Loaded into free CP ITCM (0x0006e500, 6,912 B) by view/load.c via a 1-word branch patch in CP
 * FreeRTOS Idle (0x00004118). 100% volatile RAM; exiting open_ofdm reloads stock firmware.
 */
#include <stdint.h>
#include <stddef.h>
#include "cp_offload.h"
#include "ap_mrc4.h"
#define CP_OFDM27_NEED_S8
#include "cp_ofdm27.h"

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

#define SCB_DCCISW    0xe000ef74u
#define MPU_RNR       0xe000ed98u
#define MPU_RBAR      0xe000ed9cu
#define MPU_RASR      0xe000eda0u
#define COREDEBUG_DEM 0xe000edfcu
#define DWT_CTRL      0xe0001000u
#define DWT_CYCCNT    0xe0001004u
#define DWT_LAR       0xe0001fb0u

static cp_ofdm27_t g_ofdm27 __attribute__((aligned(32)));
static uint32_t   g_cp_tile[304] __attribute__((aligned(32)));

/* Clean+invalidate entire 8 KiB L1D (64 sets x 4 ways = 256 ops) */
static __attribute__((noinline)) CP_OFDM27_OPT_SIZE void cp_dcache_flush_all(void)
{
    __asm__ volatile("dsb sy" ::: "memory");
    for (uint32_t w = 0u; w < 4u; w++)
        for (uint32_t s = 0u; s < 64u; s++)
            REG32(SCB_DCCISW) = (w << 30) | (s << 5);
    __asm__ volatile("dsb sy\n\tisb sy" ::: "memory");
}

static __attribute__((noinline)) CP_OFDM27_OPT_SIZE void cp_mpu_r10_set(int enable)
{
    REG32(MPU_RNR) = 10u;
    if (enable) {
        REG32(MPU_RBAR) = 0x73200000u | 0x10u | 10u;
        REG32(MPU_RASR) = 0x13028329u;  /* 2 MiB, SRD=0x83 -> caches ONLY 0x73280000..0x733bffff */
    } else {
        REG32(MPU_RASR) = 0u;
    }
    __asm__ volatile("dsb sy\n\tisb sy" ::: "memory");
}

static __attribute__((noinline)) CP_OFDM27_OPT_SIZE void cp_init_mpu_dwt(void)
{
    cp_dcache_flush_all();
    cp_mpu_r10_set(0);

    /* R12: 0x61180000..0x611fffff (512 KiB) -> L1 D-Cached Write-Back No-WA (CP .bss + CP_OUT_ADDR) */
    REG32(MPU_RNR)  = 12u;
    REG32(MPU_RBAR) = 0x61180000u | 0x10u | 12u;
    REG32(MPU_RASR) = 0x03030025u;

    /* R13 (overrides R12): 0x611ff000..0x611fffff (4 KiB cp_ctrl_t) -> Strictly Non-Cacheable */
    REG32(MPU_RNR)  = 13u;
    REG32(MPU_RBAR) = (CP_CTRL_ADDR & ~0xfffu) | 0x10u | 13u;
    REG32(MPU_RASR) = 0x13080017u;

    __asm__ volatile("dsb sy\n\tisb sy" ::: "memory");

    REG32(COREDEBUG_DEM) |= (1u << 24);
    REG32(DWT_LAR)        = 0xc5acce55u;
    REG32(DWT_CTRL)      |= 1u;
}

__attribute__((section(".text.entry"), noreturn, used)) CP_OFDM27_OPT_SIZE
void cp_hook_idle(void)
{
    extern uint32_t __cp_bss_start, __cp_bss_end;
    for (uint32_t *p = &__cp_bss_start; p < &__cp_bss_end; p++) *p = 0u;

    cp_init_mpu_dwt();
    cp_ofdm27_reset(&g_ofdm27);

    cp_ctrl_t *const c = (cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR;
    c->done_seq     = 0u;
    c->last_cycles  = 0u;
    c->out_peak     = 0u;
    c->out_rd       = 0u;
    c->cp_heartbeat = 1u;
    __asm__ volatile("dsb sy" ::: "memory");
    c->cp_ready     = CP_READY_MAGIC;

    uint32_t last_done = 0u;
    uint32_t idle_spins = 0u;

    for (;;) {
        if (c->magic == CP_CTRL_MAGIC) {
            const uint32_t req = c->req_seq;
            if (req != last_done) {
                __asm__ volatile("dmb sy" ::: "memory");
                const uint32_t t0 = REG32(DWT_CYCCNT);
                const uint32_t op = c->op;
                if (op == CP_OP_RESET) {
                    cp_ofdm27_reset(&g_ofdm27);
                } else if (op == CP_OP_OFDM27_IQ66) {
                    const uint32_t *ring_base = (const uint32_t *)(uintptr_t)c->ring_base;
                    uint8_t *dst              = (uint8_t *)(uintptr_t)c->dst_addr;
                    const uint32_t ring_len   = c->ring_len;
                    const uint32_t n_out      = c->n_out;
                    if (ring_base && dst && ring_len > 0u && n_out > 0u) {
                        uint32_t out_rd = c->in_rd;
                        cp_mpu_r10_set(1);
                        const uint32_t pk = cp_ofdm27_run_iq66(&g_ofdm27, ring_base, ring_len, c->in_rd, n_out,
                                                              c->shift, dst, &out_rd);
                        cp_mpu_r10_set(0);
                        /* Clean dirty Write-Back dst lines to LK SRAM + invalidate R10 for next frame */
                        cp_dcache_flush_all();
                        c->out_peak = pk;
                        c->out_rd   = out_rd;
                    }
                } else if (op == CP_OP_OFDM27_MRC4_IQ66) {
                    const uint32_t *const ring_base = (const uint32_t *)(uintptr_t)c->ring_base;
                    uint8_t *const dst              = (uint8_t *)(uintptr_t)c->dst_addr;
                    const uint32_t ring_len         = c->ring_len;
                    const uint32_t n_out            = c->n_out;
                    if (ring_base && dst && ring_len > 0u && n_out > 0u) {
                        uint32_t w[6];
                        for (uint32_t i = 0u; i < 6u; i++) w[i] = c->mrc_w[i];
                        uint32_t touch = 0u;
                        for (uint32_t i = 0u; i < 304u; i += 8u) touch ^= g_cp_tile[i];
                        __asm__ volatile("" :: "r"(touch));
                        cp_mpu_r10_set(1);
                        const uint32_t pk = cp_ofdm27_mrc4_iq66_tiled(w, ring_base, ring_len, c->in_rd,
                                                                     c->mrc_ph, n_out, c->shift, dst,
                                                                     g_cp_tile, (uint32_t *)0);
                        cp_mpu_r10_set(0);
                        /* Clean dirty Write-Back dst lines to LK SRAM + invalidate R12/R10 lines */
                        cp_dcache_flush_all();
                        c->out_peak = pk;
                        c->out_rd   = 0u;
                    }
                }
                c->last_cycles = REG32(DWT_CYCCNT) - t0;
                c->cp_heartbeat++;
                __asm__ volatile("dsb sy" ::: "memory");
                last_done   = req;
                c->done_seq = req;
                idle_spins  = 0u;
                continue;
            }
            if (c->active_hint && idle_spins < 200000u) {
                idle_spins++;
                __asm__ volatile("nop" ::: "memory");
                continue;
            }
        }
        c->cp_heartbeat++;
        __asm__ volatile("wfi" ::: "memory");
        idle_spins = 0u;
    }
}
