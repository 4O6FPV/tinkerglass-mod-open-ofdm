/* SPDX-License-Identifier: MIT */
/*
 * s2_dsp.h — Sparrow2 Radio DSP (CEVA-family vector DSP) boot, reset, and container interface.
 *
 * Static evidence from Goggles 3 plaintext dumps:
 *   - stock L1C firmware @ 0x7101c150..0x7101c22c: exact DSP bootstrap loader & reset kickoff!
 *   - Sparrow2 DSP image container: 65-section container with
 *     32-byte section headers terminated by 32 zero bytes:
 *       type == 1 : Program Memory (PMEM), 0x00000000..0x0002b980 + bootstrap @ 0x73340000 (0x520 B)
 *       type == 2 : Data Memory (DMEM),    0x00000000..0x0007ffff + SHARERAM @ 0x733ef000
 *   - stock AP firmware @ 0x375e4 (MPU R7): 0x72000000 (512 KiB) maps the DSP bus window.
 *
 * ISA & hardware notes (Goggles 3 static/silicon evidence + CEVA-XC architecture):
 *   - Sparrow2's radio DSP is a CEVA-XC/X family dual-unit vector DSP (version = 0x4500131F,
 *     16-bit VLIW cells packed into 128-bit little-endian fetch lines: reverse 8 x u16 per
 *     16 B line for execution order; 1-cell self-branch halt = 0x3007).
 *   - Unified bus map (stock DSP DMEM @ 0x4c2c): local 0x00000000..0x0007ffff (512 KiB DMEM)
 *     is visible to ARM cores at 0x72000000; DSP shares global SHARERAM (0x73000000),
 *     IPC SRAM (0x61000000), GIC-400 (0x50080000: dist 0x50081000 / CPU 0x50082000, secure
 *     DSP accesses routing IRQs to PMEM 0x80; SQ.trap3 enters PMEM 0x2c0), and PHY MMIO.
 *   - Hardware hazards:
 *       1. Scalar store saturation is ON after reset; disable with `S.mov #0x1B,modg`
 *          (0x8DE2 0x001B). The 3x 0xBFF5 words in bootstrap configure vector `VB.vlbf`
 *          (vsatmod/vrndx/vrndv), NOT scalar modg.
 *       2. DDMA bus-stall hazard: reading radio-side bus registers while a DDMA is in
 *          flight stalls the DSP — poll CPM 0x24 bit 29 until clear first.
 *       3. CPM 0x250 sleep trap: setting bits [1:0] = 3 without an enabled wake source
 *          wedges the DSP until full reset.
 *       4. No usable DSP cycle counter: profiler CPM regs 0x308/0x30C read 0; time DSP
 *          kernels from AP's Cortex-M7 DWT (`cm7_cycles()`).
 *   - See dsp/ceva_asm.py (72/72 byte-exact stock checks + 16-wide vector/loop ISA)
 *     and dsp/ceva_sim.py (timing-checked scalar + vector simulator).
 */
#ifndef S2_DSP_H
#define S2_DSP_H

#include <stdint.h>
#include "s2_hw.h"

/* DSP core identity, vector addresses, and interrupt controller (GIC-400, secure DSP access) */
#define S2_DSP_CORE_VERSION    0x4500131Fu            /* SC.mov version,rN */
#define S2_DSP_HALT_CELL       0x3007u                /* 1-cell self-branch halt */
#define S2_DSP_IRQ_VEC_PMEM    0x00000080u            /* GIC-400 IRQ entry in DSP PMEM */
#define S2_DSP_TRAP3_VEC_PMEM  0x000002c0u            /* SQ.trap3 entry in DSP PMEM */
#define S2_DSP_GIC_BASE        0x50080000u            /* ARM GIC-400 (288 IDs, 1 CPU IF) */
#define S2_DSP_GICD_BASE       (S2_DSP_GIC_BASE + 0x1000u)
#define S2_DSP_GICC_BASE       (S2_DSP_GIC_BASE + 0x2000u)

/* DSP-internal CPM register offsets (accessed via SC.in/SC.out {dw,cpm}) */
#define S2_DSP_CPM_PDMA_SRC    0x0008u                /* Program DMA ext source */
#define S2_DSP_CPM_PDMA_DST    0x000cu                /* Program DMA PMEM dest */
#define S2_DSP_CPM_PDMA_CTL    0x0010u                /* Size/start; bit 29 = busy */
#define S2_DSP_CPM_DDMA_EXT    0x001cu                /* Data DMA ext address */
#define S2_DSP_CPM_DDMA_INT    0x0020u                /* Data DMA local DMEM address */
#define S2_DSP_CPM_DDMA_CTL    0x0024u                /* 0x1C000000=IN, 0x5C000000=OUT; bit 29=busy */
#define S2_DSP_CPM_DDMA_IN     0x1c000000u
#define S2_DSP_CPM_DDMA_OUT    0x5c000000u
#define S2_DSP_CPM_DDMA_BUSY   (1u << 29)             /* Poll bit 29; NEVER read bus MMIO mid-DMA */
#define S2_DSP_CPM_PWR_MODE    0x0250u                /* WARNING: bits[1:0]=3 wedges DSP w/o wake */
#define S2_DSP_CPM_PROF_FRCC   0x0308u                /* Reads 0 on silicon (use AP DWT instead) */
#define S2_DSP_CPM_PROF_WAIT   0x030cu                /* Reads 0 on silicon */

/* DSP boot / stall / interrupt control block (verified in stock L1C firmware @ 0x7101c1d8..0x7101c206) */
#define S2_DSP_CTL_BASE        0x500d0000u
#define S2_DSP_BOOT_VEC_REG    (S2_DSP_CTL_BASE + 0x04u) /* Reset/boot PC (stock: 0x73340000) */
#define S2_DSP_STALL_REG       (S2_DSP_CTL_BASE + 0x08u) /* 1 = stall/hold, 0 = run */
#define S2_DSP_KICK_REG        (S2_DSP_CTL_BASE + 0x0cu) /* Write 0x20 to trigger boot/start */

/* Modem reset controller offsets used by L1C around DSP bring-up (base = 0x50013000) */
#define S2_MDM_DSP_RST_ASSERT0 (S2_MDM_RST_BASE + 0x18u) /* Write 0x40 */
#define S2_MDM_DSP_RST_ASSERT1 (S2_MDM_RST_BASE + 0x1cu) /* Write 0x40 */
#define S2_MDM_DSP_RST_REL0    (S2_MDM_RST_BASE + 0x90u) /* Write 0x03 */
#define S2_MDM_DSP_RST_REL1    (S2_MDM_RST_BASE + 0x94u) /* Write 0x03 */

/* PMU unlock & PLL/clock/divider registers verified in Sparrow2 SCP, stock L1C firmware & stock L1C segment */
#define S2_PMU_UNLOCK_REG      (S2_PMU_BASE + 0x008u) /* Write 0x00736867 to unlock, 0 to relock */
#define S2_PMU_UNLOCK_MAGIC    0x00736867u
#define S2_PMU_SYS_PLL_CTRL    (S2_PMU_BASE + 0x018u) /* SYS_PLL (52 MHz XO -> 1248/1482/494 MHz) */
#define S2_PMU_DSP_PLL_CTRL    (S2_PMU_BASE + 0x020u) /* [11:0]=mult, bit24=en, bit31=lock */
#define S2_PMU_BB_PLL_CTRL     (S2_PMU_BASE + 0x028u) /* BB/AFE PLL (enabled after 0x48058000 init) */
#define S2_PMU_DSP_CLK_SEL     (S2_PMU_BASE + 0x0fcu)
#define S2_PMU_DSP_CLK_DIV     (S2_PMU_BASE + 0x114u)
#define S2_PMU_RX_CLK_DIV      (S2_PMU_BASE + 0x118u)
#define S2_AFE_BASE            0x48058000u            /* On-die AFE PLL (0x100..0x184) + 4xADC/DAC */

/* 32-byte section header inside decrypted stock DSP image @ 0x73200000 */
#define S2_DSP_SEC_PMEM        1u
#define S2_DSP_SEC_DMEM        2u

struct __attribute__((packed)) s2_dsp_sec_hdr {
    uint32_t type;             /* 1=PMEM, 2=DMEM, 0=end terminator */
    uint32_t size;             /* Payload length in bytes immediately following header */
    uint32_t dst_addr;         /* Local PMEM/DMEM address or SHARERAM address (0x73340000) */
    uint32_t rsv[5];           /* Zero in all observed builds */
};

static inline void s2_dsp_spin(uint32_t n)
{
    for (volatile uint32_t i = 0; i < n; i++) {
        __asm__ volatile("nop");
    }
}

/*
 * Configure PMU DSP PLL, clock divider, and mux matching stock L1C firmware @ 0x1c100 & stock L1C segment @ 0x7302634a/0x7302642c.
 * Unlocks PMU via 0x40004008 = 0x00736867, enables DSP_PLL (0x40004020 bit 24) and waits for lock
 * (bit 31) before switching the DSP clock mux (0x400040fc = 0x00c00080), then relocks.
 * mode: 0 -> 0xf000 (slowest), 1 -> 0x7000, 2 -> 0x3000, 3 -> 0x1000 (stock boot default).
 */
static inline void s2_dsp_clk_init(uint32_t mode)
{
    uint32_t div_val = (mode == 0u) ? 0xf000u :
                       (mode == 1u) ? 0x7000u :
                       (mode == 2u) ? 0x3000u : 0x1000u;

    S2_REG32(S2_PMU_UNLOCK_REG)  = S2_PMU_UNLOCK_MAGIC;
    S2_REG32(S2_PMU_DSP_PLL_CTRL) |= (1u << 24);
    for (uint32_t i = 0u; i < 200000u; i++) {
        if ((S2_REG32(S2_PMU_DSP_PLL_CTRL) & 0x80000000u) != 0u) {
            break;
        }
        __asm__ volatile("nop");
    }
    S2_REG32(S2_PMU_DSP_CLK_DIV) = 0xf0000000u | div_val;
    S2_REG32(S2_PMU_DSP_CLK_SEL) = 0x00c00000u | 0x0080u;
    S2_REG32(S2_PMU_UNLOCK_REG)  = 0u;
}

/* Copy a 128-bit-swizzled CEVA bootstrap payload to S2_DSP_BOOT_ADDR (0x73340000). */
static inline void s2_dsp_stage_boot(const uint8_t *code, uint32_t len)
{
    volatile uint8_t *dst = (volatile uint8_t *)(uintptr_t)S2_DSP_BOOT_ADDR;
    for (uint32_t i = 0u; i < len; i++) {
        dst[i] = code[i];
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

/* Copy a Sparrow2 DSP section container to S2_DSP_STAGE_ADDR (0x73200000) for bootstrap loading. */
static inline void s2_dsp_stage_container(const uint8_t *blob, uint32_t len)
{
    volatile uint8_t *dst = (volatile uint8_t *)(uintptr_t)S2_DSP_STAGE_ADDR;
    for (uint32_t i = 0u; i < len; i++) {
        dst[i] = blob[i];
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

/* Put Sparrow2's CEVA DSP cleanly into stall/reset (no live RF/TX side effects). */
static inline void s2_dsp_halt(void)
{
    S2_REG32(S2_DSP_STALL_REG)       = 1u;
    S2_REG32(S2_MDM_DSP_RST_ASSERT0) = 0x40u;
    s2_dsp_spin(200u);
    S2_REG32(S2_MDM_DSP_RST_ASSERT1) = 0x40u;
    s2_dsp_spin(200u);
}

/*
 * Release Sparrow2's CEVA DSP at a given boot vector address (typically S2_DSP_BOOT_ADDR
 * 0x73340000 after staging either clean-room DSP bootstrap or a custom CEVA bootstrap stub).
 * Mirrors stock L1C firmware @ 0x7101c1d8..0x7101c206.
 */
static inline void s2_dsp_boot_at(uint32_t boot_vec_addr)
{
    S2_REG32(S2_DSP_BOOT_VEC_REG) = boot_vec_addr;
    S2_REG32(S2_DSP_STALL_REG)    = 1u;
    s2_dsp_spin(200u);
    S2_REG32(S2_MDM_DSP_RST_REL0) = 3u;
    s2_dsp_spin(200u);
    S2_REG32(S2_MDM_DSP_RST_REL1) = 3u;
    s2_dsp_spin(200u);
    S2_REG32(S2_DSP_STALL_REG)    = 0u;
    s2_dsp_spin(200u);
    S2_REG32(S2_DSP_KICK_REG)     = 0x20u;
}

#endif /* S2_DSP_H */
