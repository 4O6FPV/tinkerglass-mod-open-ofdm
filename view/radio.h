// SPDX-License-Identifier: AGPL-3.0-or-later
/* radio.c: samples from the Sparrow2 radio (its receive hook on USB bulk interface 10). A thread
 * of its own keeps reading, so a late decoder never holds up the radio, which can only buffer
 * a few milliseconds. */
#ifndef ANALOG_RADIO_H
#define ANALOG_RADIO_H
#include <stdint.h>
#include "iq_pack.h"

#define RADIO_RATE      15360000u
#define RADIO_FRAME_2   16384u          /* two antennas (IQP_FMT_PH8X2): 8182 samples, 0.53 ms like a phase frame */
#define RADIO_FRAME_24K 24576u          /* legacy OpenOFDM 27 MS/s IQ66 frame size */
#define RADIO_FRAME_31K 31744u          /* OpenOFDM 27 MS/s IQ66 CP offload frame: 21152 samples, 0.783 ms (< 32 KiB pool node) */
#define RADIO_FRAME_MAX 32768u          /* four antennas (IQP_FMT_IQ8X4): 3966 samples */
#define RADIO_FRAME     8192u           /* header + samples, 0.53 ms; with half of it the goggles' cores are too busy to be on time */
#define RADIO_FLAGS     (IQP_F_CACHED | IQP_F_HOLD | IQP_F_BW(4))
/* 20 MHz: the ring has twice the words, every fourth is a sample's (iq_pack.h, hook.c) */
#define RADIO_FLAGS_20  (IQP_F_CACHED | IQP_F_HOLD | IQP_F_BW(5) | IQP_F_STRIDE(4))
/* OpenOFDM narrowband (540p60, 17 MS/s): bw=5 (30.72 MS/s) 3:2 decimated -> 20.48 MS/s IQ44 + HW +500 kHz NCO */
#define RADIO_RATE_OFDM20  20480000u
#define RADIO_FLAGS_OFDM20 (IQP_F_CACHED | IQP_F_HOLD | IQP_F_BW(5) | IQP_F_OFDM20 | IQP_F_NCO_500K)
/* OpenOFDM wideband (27 MS/s): RX-only wideband RF (33 MHz LPF + ChFIR bypass) + HW +500 kHz NCO.
 * OFDM27_HW uses Sparrow2's native RXDFE 27.000 MS/s fractional resampler (0% CP load, IQ66) on single-antenna
 * streams, falling back to CP polyphase (OFDM27_CP) or 30.72 MS/s direct (OFDM30) automatically; with IQP_F_FOUR
 * (quad MRC4) the hook keeps the 30.72 MS/s ring for ap_mrc4 + CP offload. */
#define RADIO_RATE_OFDM30     30720000u
#define RADIO_FLAGS_OFDM30    (IQP_F_CACHED | IQP_F_HOLD | IQP_F_BW(5) | IQP_F_OFDM30 | IQP_F_WIDE_RF | IQP_F_NCO_500K)
#define RADIO_RATE_OFDM27     27000000u
#define RADIO_FLAGS_OFDM27_CP (IQP_F_CACHED | IQP_F_HOLD | IQP_F_BW(5) | IQP_F_OFDM30 | IQP_F_OFDM27_CP | IQP_F_WIDE_RF | IQP_F_NCO_500K)
#define RADIO_FLAGS_OFDM27_HW (RADIO_FLAGS_OFDM27_CP | IQP_F_OFDM27_HW)

typedef struct {
    uint64_t t_us;                      /* when it had arrived */
    uint32_t gain_epoch;                /* changes of gain that have reached the samples: from the first frame with the next
                                           number on, the samples are at the new gain */
    union { struct iqp_frame_hdr h; uint8_t bytes[RADIO_FRAME_MAX]; } u;
} radio_frame_t;

typedef struct {
    uint32_t frames, overruns, restarts; int failed;
    /* from the radio's reports: samples lost to its ring and to its pauses, pauses, gain changes, the packer's
     * cycles, and how long the stream had been silent when it last broke */
    uint64_t ring_lost, paused, pack_cycles, packed, usb_cycles, cp_cycles;
    uint32_t pauses, gains, silent_ms, hw27;
    uint32_t ant_pwr[4];
} radio_stats_t;

int  radio_open(void);                  /* 0, or -1: no radio, or no hook in it */
int  radio_hooked(void);                /* only looks */
int  radio_park(int wait_ms, const volatile int *stop);     /* just after its start: its search away from O4's channels */
int  radio_ready(void);                 /* the hook, and the firmware's tables are filled in */
int  radio_tune(int mhz);               /* only while not streaming */
#define RADIO_ALL       0x0f            /* the radio sends the best antenna, millisecond by millisecond (IQP_FMT_ANT) */
int  radio_start(int antennas, uint32_t flags);     /* RADIO_ALL, or 1, 2, 4 or 8 for one of them */
/* Receive gain in dB on the radio's own scale. While streaming a change costs no samples (a few lines); at 20 MHz about
 * one in 500-1000 stalls the radio, which then restarts (radio.c) */
#define RADIO_GAIN_MIN  (-40)
#define RADIO_GAIN_MAX  40
#define RADIO_GAIN_NONE 1000
void radio_gain(int db);
/* The oldest frame not taken yet (NULL after timeout_ms); valid until radio_done(). */
radio_frame_t *radio_next(int timeout_ms);
void radio_done(void);
void radio_stats(radio_stats_t *s);
void radio_stop(void);                  /* stream off, the O4 search runs again */
void radio_close(void);                 /* stop, and the stock channels back */
/* Clean-room CEVA-XC DSP offload (available while radio is open & not streaming) */
int  radio_dsp_load(const char *boot_path, const char *rpc_path, uint32_t *boot_cyc);
int  radio_dsp_write(uint32_t dmem_off, const void *buf, uint32_t len);
int  radio_dsp_read(uint32_t dmem_off, void *buf, uint32_t len);
int  radio_dsp_rpc(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3, uint32_t a4,
                   uint32_t *exec_cyc, uint32_t *out_a4);
int  radio_dsp_halt(void);
uint64_t now_us(void);
#endif
