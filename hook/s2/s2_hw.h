/* SPDX-License-Identifier: MIT */
/*
 * s2_hw.h — Sparrow2 ("pigeon") SoC memory map, reset/kickoff registers, and safety guards.
 *
 * All addresses below are static evidence from Goggles 3 (01.00.1500) plaintext dumps
 * (Sparrow2 LK, stock AP firmware, stock CP firmware, stock L1C firmware, stock L1C segment.bin) and live bench
 * measurements documented in review/sparrow2_load_map_2026-11-20.md and
 * review/sparrow2_cp_architecture_and_control_2026-12-11.md.
 */
#ifndef S2_HW_H
#define S2_HW_H

#include <stdint.h>

#define S2_REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))
#define S2_REG16(addr) (*(volatile uint16_t *)(uintptr_t)(addr))
#define S2_REG8(addr)  (*(volatile uint8_t  *)(uintptr_t)(addr))

/* ---- Core local & global bus memory windows ---------------------------- */

/* Local TCM addresses (identical from each Cortex-M7 core's own bus view) */
#define S2_LOCAL_ITCM_BASE     0x00000000u
#define S2_LOCAL_DTCM_BASE     0x20000000u

/* AP (Cortex-M7) */
#define S2_AP_ITCM_LOAD_BASE   0x00000400u  /* LK chain-load entry / VTOR */
#define S2_AP_ITCM_END         0x00057000u  /* BLFA starts at 0x00057000 */
#define S2_AP_DTCM_STACK_TOP   0x2006e500u  /* Stock stock AP firmware initial SP */

/* CP (Cortex-M7) global bus view (from LK / AP / L1C) */
#define S2_CP_ITCM_GLOBAL      0x70000000u  /* Local 0x00000000, stock stock CP firmware = 451,728 B */
#define S2_CP_DTCM_GLOBAL      0x70200000u  /* Local 0x20000000, 1 MiB MPU window */
#define S2_CP_DTCM_STACK_TOP   0x2006de50u  /* Stock stock CP firmware initial SP */

/* L1C (Cortex-M7) global bus view */
#define S2_L1C_ITCM_GLOBAL     0x71000000u  /* Local 0x00000000, stock stock L1C firmware = 313,984 B */
#define S2_L1C_DTCM_GLOBAL     0x71200000u  /* Local 0x20000000, 1 MiB MPU window */
#define S2_L1C_DTCM_STACK_TOP  0x2008fa48u  /* Stock stock L1C firmware initial SP */

/* SCP (Cortex-M0-class) global bus view */
#define S2_SCP_RAM_GLOBAL      0x62000000u  /* Stock Sparrow2 SCP = 46,188 B */

/* Radio DSP (CEVA-family vector DSP) global bus view */
#define S2_DSP_MEM_GLOBAL      0x72000000u  /* Stock AP MPU R7: 512 KiB window */
#define S2_DSP_MEM_SIZE        0x00080000u

/* LK / IPC / NVRAM SRAM (2 MiB window, stock AP MPU R4) */
#define S2_SRAM_BASE           0x61000000u
#define S2_SRAM_SIZE           0x00200000u
#define S2_IPC_TABLE_ADDR      0x61000000u  /* ipc.bin destination */
#define S2_CP_NVRAM_ADDR       0x61000800u  /* cp_nvram.bin destination */
#define S2_LK_BASE             0x61100000u  /* Sparrow2 LK load address */
#define S2_LK_TBB_BASE         0x6110bcc8u  /* LK fastboot completion jump table (Goggles 3) */
#define S2_LK_FB_BUF           0x61128000u  /* LK fastboot download staging buffer */
#define S2_SDK_SCRATCH_SRAM    0x61180000u  /* Unused former LK SRAM (256 KiB) */

/* SHARERAM (4 MiB window) */
#define S2_SHARERAM_BASE       0x73000000u
#define S2_SHARERAM_SIZE       0x00400000u
#define S2_PWR_TABLE_ADDR      0x73000000u  /* pwr.bin (8 KiB active bank) */
#define S2_RF_NVRAM_ADDR       0x73002800u  /* rf_nvram.bin (10 KiB) */
#define S2_L1C_OVERLAY_ADDR    0x73018000u  /* Sparrow2 stock L1C segment.bin */
#define S2_DSP_STAGE_ADDR      0x73350000u  /* LK decrypts dsp.img here; later reused by L1P RX */
#define S2_IQ_RING_SAFE_BASE   0x73280000u  /* Collision-free 1,248 KiB RXDFE I/Q ring window */
#define S2_IQ_RING_SAFE_SIZE   0x00138000u
#define S2_DSP_BOOT_ADDR       0x73340000u  /* DSP bootstrap bootstrap loader copy destination */
#define S2_CP_OVERLAY_ADDR     0x733ca000u  /* Sparrow2 cp_seg1.bin */
#define S2_SHARERAM_TAIL_ADDR  0x733ec000u  /* 16 KiB tail window (AP MPU R8) */

/* ---- Peripheral MMIO bases --------------------------------------------- */
#define S2_PERIPH_BASE         0x40000000u
#define S2_SYS_CTRL_BASE       0x40001000u
#define S2_PMU_BASE            0x40004000u
#define S2_UART0_BASE          0x48020000u  /* Console UART -> E3T /dev/ttyS1 (52 MHz, shift=2) */
#define S2_UART1_BASE          0x48021000u  /* Auxiliary UART (52 MHz, shift=2) */
#define S2_GPIO0_BASE          0x48028000u
#define S2_GPIO1_BASE          0x48029000u
#define S2_GPIO2_BASE          0x4802a000u
#define S2_BOOT_MAGIC_REG      0x48040024u  /* LK writes 0x00736867 before chaining AP */

/* Modem subsystem clock / reset / kickoff controller (Sparrow2 LK & stock L1C firmware) */
#define S2_MDM_RST_BASE        0x50013000u
#define S2_MDM_L1C_RST_CLR     0x50013138u  /* Bit 4 toggled by LK tbb[7] (kick off l1c) */
#define S2_MDM_L1C_RST_SET     0x5001313cu
#define S2_MDM_L1C_RST_STAT    0x50013140u
#define S2_MDM_CP_RST_CLR      0x50013150u  /* Bit 4 toggled by LK tbb[0] (kick off cp) */
#define S2_MDM_CP_RST_SET      0x50013154u
#define S2_MDM_CP_RST_STAT     0x50013158u

#define S2_SYS_CP_GATE0        0x40001064u  /* Cleared to 0 by LK kick off cp */
#define S2_SYS_CP_GATE1        0x40001068u  /* Cleared to 0 by LK kick off cp */
#define S2_SYS_L1C_GATE0       0x4000107cu  /* Cleared to 0 by LK kick off l1c */
#define S2_SYS_L1C_GATE1       0x40001080u  /* Cleared to 0 by LK kick off l1c */
#define S2_PMU_SCP_KICK0       0x4000406cu  /* Written 2 by LK kick off scp */
#define S2_PMU_SCP_KICK1       0x40004070u  /* Written 2 by LK kick off scp */

/* Digital front-end blocks */
#define S2_RXDFE_BASE          0x52040000u
#define S2_TXDFE_BASE          0x52080000u  /* FORBIDDEN: transmit hardware block */
#define S2_TXDFE_END           0x5209ffffu

/* ---- Receive-only hardware safety guard -------------------------------- */
static inline int s2_addr_is_tx_forbidden(uint32_t addr)
{
    return (addr >= S2_TXDFE_BASE && addr <= S2_TXDFE_END);
}

/*
 * Kick CP out of reset using the exact sequence verified in Sparrow2 LK @ 0x6110bd0a.
 * Only call when CP ITCM (0x70000000) holds a valid Cortex-M7 vector table!
 */
static inline void s2_kick_cp_from_reset(void)
{
    S2_REG32(S2_SYS_CP_GATE1) = 0u;
    uint32_t v = S2_REG32(S2_MDM_CP_RST_STAT);
    S2_REG32(S2_MDM_CP_RST_CLR) = (~v) | (1u << 4);
    v = S2_REG32(S2_MDM_CP_RST_STAT);
    S2_REG32(S2_MDM_CP_RST_SET) = v | (1u << 4);
    S2_REG32(S2_SYS_CP_GATE0) = 0u;
}

/*
 * Shared mailbox layout placed at the base of CP DTCM (CP 0x20000000 / AP 0x70200000)
 * by standalone SDK targets (cp_hello / ap_hello) for lock-free cross-core verification.
 */
#define S2_CP_MAILBOX_MAGIC    0x53324350u  /* "S2CP" */
#define S2_CP_MAILBOX_LOCAL    0x20000000u
#define S2_CP_MAILBOX_GLOBAL   S2_CP_DTCM_GLOBAL

struct s2_cp_mailbox {
    volatile uint32_t magic;         /* S2_CP_MAILBOX_MAGIC once CP crt0 -> main() reached */
    volatile uint32_t version;       /* SDK mailbox ABI version (2) */
    volatile uint32_t heartbeat;     /* Incremented continuously by CP main loop */
    volatile uint32_t dwt_cyccnt;    /* Latest CP Cortex-M7 cycle counter sample */
    volatile uint32_t cmd_seq;       /* Written by AP/host after populating cmd_op/args */
    volatile uint32_t cmd_op;        /* See S2_CP_CMD_* */
    volatile uint32_t cmd_arg0;
    volatile uint32_t cmd_arg1;
    volatile uint32_t cmd_arg2;
    volatile uint32_t cmd_arg3;
    volatile uint32_t rsp_seq;       /* Updated by CP to match cmd_seq upon completion */
    volatile uint32_t rsp_status;    /* 0=OK, non-zero=error */
    volatile uint32_t rsp_val0;
    volatile uint32_t rsp_val1;
    volatile uint32_t rsp_val2;
    volatile uint32_t rsp_val3;
    volatile uint32_t ipc_ready;     /* 1 once ch19 & ch20 handshake with stock L1C completes */
    volatile uint32_t ch19_tx_msgs;  /* Total CP->L1C messages pushed on ch19 */
    volatile uint32_t ch20_rx_msgs;  /* Total L1C->CP indications drained from ch20 */
    volatile uint32_t ch20_last_id;  /* Last msg_id observed on ch20 (e.g. 0x542) */
    volatile uint32_t fault_code;    /* Non-zero if CP hit an unexpected exception */
    volatile uint32_t fault_pc;
    volatile uint32_t rsv[2];
};

#define S2_CP_CMD_NOP          0u
#define S2_CP_CMD_PING         1u
#define S2_CP_CMD_ECHO_XOR     2u
#define S2_CP_CMD_READ32       3u
#define S2_CP_CMD_AMT_MODE     4u  /* arg0: 1=enter AMT (msg 0x01 mode 5), 0=exit (mode 1) */
#define S2_CP_CMD_AMT_RX_TUNE  5u  /* arg0=nf, arg1=bw(3..5), arg2=ant_mask, arg3=gain_db */
#define S2_CP_CMD_RXDFE_CAP    6u  /* arg0=ant_mask (0x04), arg1=tap (1), arg2=ring_len */
#define S2_CP_CMD_SET_GAIN     7u  /* arg0=ant_mask (0=all, 0x04=ANT2, 0x08=ANT3), arg1=(int32_t)gain_db */
#define S2_CP_CMD_SET_RX_FILTER 8u /* arg0=rfic_lpf_mult (0=stock 0x8547), arg1=rxdfe_flags (bits 0..2) */

#endif /* S2_HW_H */
