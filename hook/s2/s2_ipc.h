/* SPDX-License-Identifier: MIT */
/*
 * s2_ipc.h — Sparrow2 inter-core IPC ring buffers and hardware mailbox doorbell driver.
 *
 * Verified statically from stock L1C firmware (@ 0x71044de4..0x71045a56) & stock CP firmware
 * (@ 0x5884, 0x7060, 0x7f74, 0x1d2c8), and live-verified on Goggles 3 Goggles 3
 * against [l1c-mbox @ 0x71202698] and [ch19 @ 0x712439a8].
 */
#ifndef S2_IPC_H
#define S2_IPC_H

#include <stdint.h>
#include "s2_hw.h"
#include "s2_cm7.h"

/* Core IDs encoded in ipc.bin and struct s2_ipc_desc */
#define S2_CORE_AP             0x00u
#define S2_CORE_CP             0x20u
#define S2_CORE_L1C            0x40u
#define S2_CORE_DSP            0x60u

/* Key verified IPC channels (ipc.bin @ 0x61000000, 25 rows) */
#define S2_IPC_CH_CP2AP_CTL    10u  /* Type 2, 1 x 4096 B: local_cmd responses */
#define S2_IPC_CH_AP2CP_CTL    11u  /* Type 3, 1 x 1024 B: local_cmd requests (0xfeedface) */
#define S2_IPC_CH_CP2AP_LOG    12u  /* Type 2, 1 x 2048 B: CP logs / telemetry */
#define S2_IPC_CH_AP2L1C_DIAG  15u  /* Type 3, 1 x 1024 B: L1C diag request */
#define S2_IPC_CH_L1C2AP_DIAG  16u  /* Type 2, 1 x   64 B: DAFL1C */
#define S2_IPC_CH_AP2DSP_DIAG  17u  /* Type 3, 1 x 1024 B: DSP diag request */
#define S2_IPC_CH_DSP2AP_DIAG  18u  /* Type 2, 1 x   64 B: DAFDSP */
#define S2_IPC_CH_CP2L1C_PHY   19u  /* Type 3, 1 x 4096 B: sole stock PHY command queue */
#define S2_IPC_CH_L1C2CP_IND   20u  /* Type 3, 1 x 1024 B: L1C indications & 0x542 dump done */
#define S2_IPC_CH_L1C_DSP_A    21u  /* Type 2, 1 x 1024 B: L1C -> DSP internal IPC */
#define S2_IPC_CH_L1C_DSP_B    22u  /* Type 3, 1 x 1024 B: DSP -> L1C internal IPC */

#define S2_IPC_TABLE_MAGIC     0xdeadbeefu
#define S2_IPC_DESC_MAGIC      0xdeadu

/* ---- Hardware Mailbox / Doorbell Controller (live-verified @ 0x48112000) ---- */
#define S2_MBOX_BASE           0x48112000u

/* Mailbox slot indices (live-verified from L1C table @ 0x71202698):
 *   entry[0] L1C <-> AP  : L1C=9  (RX), AP=3  (TX)
 *   entry[1] L1C <-> CP  : L1C=10 (RX), CP=7  (TX) -> L1C IRQ 0x6f
 *   entry[2] L1C <-> DSP : L1C=11 (RX), DSP=14(TX) -> L1C IRQ 0x70 */
#define S2_MBOX_SLOT_AP_L1C    3u
#define S2_MBOX_SLOT_CP_L1C    7u
#define S2_MBOX_SLOT_L1C_AP    9u
#define S2_MBOX_SLOT_L1C_CP    10u
#define S2_MBOX_SLOT_L1C_DSP   11u
#define S2_MBOX_SLOT_DSP_L1C   14u

#define S2_MBOX_SLOT_OFF(slot)     ((uint32_t)(slot) << 6)
#define S2_MBOX_SRC_REG(slot)      (S2_MBOX_BASE + S2_MBOX_SLOT_OFF(slot) + 0x00u)
#define S2_MBOX_DST_REG(slot)      (S2_MBOX_BASE + S2_MBOX_SLOT_OFF(slot) + 0x04u)
#define S2_MBOX_IRQEN_REG(slot)    (S2_MBOX_BASE + S2_MBOX_SLOT_OFF(slot) + 0x14u)
#define S2_MBOX_CTRL_REG(slot)     (S2_MBOX_BASE + S2_MBOX_SLOT_OFF(slot) + 0x20u)
#define S2_MBOX_DATA_REG(slot, i)  (S2_MBOX_BASE + S2_MBOX_SLOT_OFF(slot) + 0x24u + ((i) << 2))
#define S2_MBOX_STAT_REG(slot)     (S2_MBOX_BASE + 0x800u + ((uint32_t)(slot) << 3))

/* Configure a hardware mailbox slot (src_slot -> dst_slot) matching stock L1C firmware @ 0x71044fb0. */
static inline void s2_mbox_init_slot(uint32_t tx_slot, uint32_t local_slot, uint32_t peer_slot)
{
    S2_REG32(S2_MBOX_SRC_REG(tx_slot))   = (1u << local_slot);
    S2_REG32(S2_MBOX_DST_REG(tx_slot))   = (1u << peer_slot);
    S2_REG32(S2_MBOX_IRQEN_REG(tx_slot)) = (1u << local_slot) | (1u << peer_slot);
    cm7_dsb();
}

/* Ring a peer core's hardware mailbox doorbell (matches stock L1C firmware @ 0x71045148..0x71045176). */
static inline void s2_mbox_ring(uint32_t dst_slot, uint32_t dst_id, uint32_t ch_id)
{
    uint32_t ctrl = S2_MBOX_CTRL_REG(dst_slot);
    for (uint32_t spins = 0u; spins < 1000u; spins++) {
        if ((S2_REG32(ctrl) & 1u) == 0u) break;
        cm7_nop();
    }
    S2_REG32(ctrl) = 0u;
    S2_REG32(S2_MBOX_DATA_REG(dst_slot, 0u)) = dst_id;
    S2_REG32(S2_MBOX_DATA_REG(dst_slot, 1u)) = ch_id;
    S2_REG32(S2_MBOX_DATA_REG(dst_slot, 2u)) = 0u;
    S2_REG32(S2_MBOX_DATA_REG(dst_slot, 3u)) = 0u;
    cm7_dsb();
    S2_REG32(ctrl) = 1u;
    cm7_dsb();
}

/* Acknowledge any pending incoming doorbell on local_slot (matches stock L1C firmware @ 0x71045068..0x710450bc). */
static inline void s2_mbox_ack_rx(uint32_t local_slot, uint32_t peer_slot)
{
    uint32_t st = S2_REG32(S2_MBOX_STAT_REG(local_slot));
    if (st & (1u << peer_slot)) {
        S2_REG32(S2_MBOX_CTRL_REG(peer_slot)) = 0u;
    }
    if (st & (1u << local_slot)) {
        S2_REG32(S2_MBOX_CTRL_REG(local_slot)) = 2u;
    }
    cm7_dsb();
}

/* ---- ipc.bin SRAM table (@ 0x61000000) & 44-byte channel descriptor ---- */

/* Row i lives at 0x61000008 + i * 20; desc_ptr lives at +0x10 (i.e. 0x61000000 + i*20 + 0x18). */
static inline uint32_t s2_ipc_row_addr(uint32_t ch)
{
    return S2_IPC_TABLE_ADDR + 8u + ch * 20u;
}

static inline uint32_t s2_ipc_desc_ptr_reg(uint32_t ch)
{
    return s2_ipc_row_addr(ch) + 16u;
}

/* Translate a core's local DTCM pointer (0x200xxxxx) into global bus address. */
static inline uint32_t s2_ipc_dtcm_to_global(uint32_t owner_core, uint32_t local_addr)
{
    if ((local_addr & 0xff000000u) != 0x20000000u) {
        return local_addr;
    }
    if (owner_core == S2_CORE_CP)  return S2_CP_DTCM_GLOBAL  + (local_addr & 0x00ffffffu);
    if (owner_core == S2_CORE_L1C) return S2_L1C_DTCM_GLOBAL + (local_addr & 0x00ffffffu);
    return local_addr;
}

/* Live-verified 44-byte shared IPC descriptor (matches [ch19 @ 0x712439a8]). */
struct __attribute__((packed)) s2_ipc_desc {
    uint16_t magic;            /* +0x00: 0xdead */
    uint8_t  src_core;         /* +0x02: S2_CORE_* */
    uint8_t  dst_core;         /* +0x03: S2_CORE_* */
    uint8_t  channel_id;       /* +0x04: 0..24 */
    uint8_t  mode;             /* +0x05: 1 = byte-stream ring */
    uint8_t  channel_type;     /* +0x06: 3 = dst-owned byte ring */
    uint8_t  pad;              /* +0x07: 0 */
    uint32_t ring_size;        /* +0x08: ring buffer bytes (4096 for ch19, 1024 for ch20) */
    uint32_t item_size;        /* +0x0c: same as ring_size for mode=1 */
    uint8_t  src_slot;         /* +0x10: mailbox slot of src */
    uint8_t  src_notify;       /* +0x11: 1 = ring src on consume */
    uint8_t  dst_slot;         /* +0x12: mailbox slot of dst */
    uint8_t  dst_notify;       /* +0x13: 1 = ring dst on produce */
    uint32_t owner_core;       /* +0x14: S2_CORE_* owning this descriptor & buffer */
    volatile uint32_t tx_open; /* +0x18: set to 1 by producer core */
    volatile uint32_t rx_open; /* +0x1c: set to 1 by consumer core */
    volatile uint32_t prod;    /* +0x20: monotonic byte producer counter */
    volatile uint32_t cons;    /* +0x24: monotonic byte consumer counter */
    uint32_t buf_local;        /* +0x28: ring buffer address in owner_core's local view */
};

/* Write `len` bytes into a byte-stream IPC ring (matches stock L1C firmware @ 0x710459f4..0x71045a54).
 * Returns 0 on success, -1 if channel not ready or insufficient free space. */
static inline int s2_ipc_ring_write(volatile struct s2_ipc_desc *d,
                                    uint32_t ring_global,
                                    const uint8_t *src, uint32_t len,
                                    int ring_doorbell)
{
    if (!d || d->tx_open != 1u || d->rx_open != 1u) return -1;
    uint32_t rsz = d->ring_size;
    if (rsz == 0u || len == 0u || len > rsz) return -1;

    uint32_t prod = d->prod;
    uint32_t cons = d->cons;
    uint32_t used = prod - cons;
    if (used > rsz || (rsz - used) < len) return -1;

    uint32_t off = prod % rsz;
    uint32_t first = rsz - off;
    if (first > len) first = len;

    volatile uint8_t *ring = (volatile uint8_t *)(uintptr_t)ring_global;
    for (uint32_t i = 0u; i < first; i++) {
        ring[off + i] = src[i];
    }
    for (uint32_t i = 0u; i < (len - first); i++) {
        ring[i] = src[first + i];
    }

    cm7_dsb();
    d->prod = prod + len;
    cm7_dsb();

    if (ring_doorbell && d->dst_notify) {
        s2_mbox_ring(d->dst_slot, d->dst_slot, d->channel_id);
    }
    return 0;
}

/* Read up to `max_len` bytes from a byte-stream IPC ring without blocking.
 * Returns number of bytes read (0 if empty). */
static inline uint32_t s2_ipc_ring_read(volatile struct s2_ipc_desc *d,
                                        uint32_t ring_global,
                                        uint8_t *dst, uint32_t max_len)
{
    if (!d || d->ring_size == 0u) return 0u;
    uint32_t rsz = d->ring_size;
    uint32_t prod = d->prod;
    uint32_t cons = d->cons;
    uint32_t avail = prod - cons;
    if (avail == 0u) return 0u;
    if (avail > rsz) avail = rsz;

    uint32_t take = (avail < max_len) ? avail : max_len;
    uint32_t off = cons % rsz;
    uint32_t first = rsz - off;
    if (first > take) first = take;

    const volatile uint8_t *ring = (const volatile uint8_t *)(uintptr_t)ring_global;
    for (uint32_t i = 0u; i < first; i++) {
        dst[i] = ring[off + i];
    }
    for (uint32_t i = 0u; i < (take - first); i++) {
        dst[first + i] = ring[i];
    }

    cm7_dsb();
    d->cons = cons + take;
    cm7_dsb();
    return take;
}

/* ---- Framed CP -> L1C message header (ch 19, verified in stock CP firmware @ 0x7f74 & 0x8260) ---- */
struct __attribute__((packed)) s2_cp2l1c_hdr {
    uint16_t total_len;        /* 8 + payload_len (even-padded per stock CP firmware @ 0x7f82) */
    uint8_t  sub_flag;         /* 0 */
    uint8_t  link_id;          /* 0 */
    uint32_t msg_id;           /* 0x01, 0x11, 0x12, 0x18, ... */
};

#define S2_L1C_MSG_MODE        0x0001u
#define S2_L1C_MSG_DUMPCFG     0x0011u
#define S2_L1C_MSG_AMT_603     0x0012u
#define S2_L1C_MSG_AMT_605     0x0018u
#define S2_L1C_IND_DUMP_DONE   0x0542u

#endif /* S2_IPC_H */
