# OpenOFDM (`open_ofdm`)

> [!CAUTION]
> **DISCLAIMER — EXPERIMENTAL SOFTWARE, CLEAN-ROOM RESEARCH & NO AFFILIATION**
>
> - **Experimental / Work in Progress (Alpha):** This repository contains early, unstable work-in-progress software provided **"as is" without warranty of any kind**. Use entirely at your own risk — do **not** rely on it for flight. While individual Sparrow2 radio/DSP components and synthetic end-to-end pipelines have been tested, **live 5.8 GHz OFDM VTX reception has not yet been validated end-to-end on physical Goggles 3 hardware**.
> - **Strictly Receive-Only & RAM-Only:** All firmware runs exclusively in volatile RAM with no persistent flash writes, and all transmit paths remain disabled. Exiting the mod or rebooting the goggles restores stock O4 operation. Even so, you are solely responsible for hardware safety and local RF compliance.
> - **Independent Research — No Affiliation:** This is an independent community research project and is **not affiliated with, endorsed by, or supported by DJI or any commercial FPV video system manufacturer**. All product names and trademarks belong to their respective owners.
> - **Clean-Room Reverse Engineering — Zero Proprietary Binaries Distributed:** Every source file, Cortex-M7 firmware image (`ap_ofdm.bin`, `cp_ofdm.bin`, `l1c_ofdm.bin`, `radio_hook.bin`, `cp_hook.bin`), CEVA-XC DSP toolchain and bytecode image (`dsp_boot.bin`, `dsp_rpc.bin`), host decoder, and UI graphic in this repository is built from original or open-source clean-room code. **This repository contains and distributes zero proprietary third-party firmware binaries, blobs, cryptographic keys, or artwork.** Where the default runtime path interoperates with the stock `l1c.img`, it loads only the binary already stored on the user's own goggles into volatile RAM; the opt-in WIP `--l1c-lite` (`l1c_ofdm.bin`) driver is an ongoing effort to replace even that runtime dependency.

OpenOFDM 5.8 GHz digital FPV receiver for **DJI Goggles 3** (`fw 01.00.1600`), built on the **tinkerglass** mod platform using the goggles' onboard **Sparrow2 O4 radio** (no external receiver module).

```text
OpenOFDM VTX ))) Sparrow2 O4 radio (wideband 33 MHz RX LPF + ChFIR bypass + HW DCOC + HW +500 kHz NCO + HW IQMC)
                 ├─ [Default: Phase C standalone] ap_ofdm.bin + cp_ofdm.bin (or WIP --l1c-lite l1c_ofdm.bin)
                 │    + clean-room CEVA-XC DSP (dsp_boot.bin, dsp_rpc.bin)
                 │    └─ 2-ant MRC FFT1024 + tracking + EQ + 16-QAM slicing on Sparrow2
                 │         └─ USB 3.0 (1209:5332, 12.27 MB/s, 480 B/sym) ─► open_ofdm_view (framing + OSD + NV12 IDCT) ─► VIDEO0
                 └─ [Legacy fallback: --engine hook] radio_hook.bin + cp_hook.bin (IQ66/IQ44 raw stream ─► host OFDM)
```

Status: **alpha / WIP** — host-tested end-to-end against `fpvDROID`'s synthetic OpenOFDM transmitter (`720p60`, `540p90`, `540p60`), with Sparrow2 wideband filter and clean-room CEVA-XC DSP kernels verified on Goggles 3 silicon, but **not yet validated with a live OpenOFDM VTX on physical Goggles 3 hardware**.

## Architecture & How Reception Works

### 1. 1024-Point OFDM Physical Layer

Based on `Auburn/fpvDROID` and `gilankpam/kepyur`:

- **OFDM framing:** 1024-point OFDM (`N = 1024`, cyclic prefix `CP = 32`, symbol length `T = 1056`) over 889 active subcarriers (`K = -444..+444`, DC hole `-8..+3`), 24 continual pilots for timing/carrier PI tracking, 112 comb/scattered pilots for channel equalization, and 16-QAM data cells XOR-scrambled per 4-symbol pilot cycle.
- **Wideband (`720p60`, `960x720p60`, `540p90`, `540p90 crop`, `1080p30`):** **27 MS/s** OFDM sample rate (**23.41 MHz** occupied bandwidth).
- **Narrowband (`540p60`):** **17 MS/s** OFDM sample rate (**14.74 MHz** occupied bandwidth).
- **Data link & OSD:** 3 subcarriers (`K = -9..-11`) carry a rate-1/2 Viterbi-coded stream with CRC8 packets for VTX status (`0xFF`) and Betaflight MSP DisplayPort OSD (`50×18` / `53×20` grid).
- **Video coding:** Variable-length DCT macroblocks (`16×8` pixels: two `8×8` luma + two `8×8` chroma halves), decoded directly to **NV12** for the Goggles 3 `VIDEO0` display plane.

### 2. Sparrow2 Radio Front-End & Demodulation Engines

#### Default: Phase C On-Chip Standalone Receiver (`--engine auto` / `--engine s2`)

When `ap_ofdm.bin`, `cp_ofdm.bin` (or `l1c_ofdm.bin` with `--l1c-lite`), `dsp_boot.bin`, and `dsp_rpc.bin` are present, `open_ofdm_view` moves the entire OFDM front-end, pilot tracking, and 2-antenna MRC demodulation onto Sparrow2 — leaving the Goggles 3 Cortex-A55 host doing only lightweight frame assembly, Viterbi OSD, and NV12 IDCT:

- **Standalone bare-metal AP + CP firmware** (`hook/ap_ofdm.c`, `hook/cp_ofdm.c`, `hook/s2/*.h`): replaces stock `ap.img`, `cp.img`, and `dsp.img` in volatile RAM (strictly receive-only, zero flash writes, stock O4 cleanly restored on exit). Configures the wideband 33 MHz RX analog LPF, RXDFE Channel FIR bypass, hardware DCOC/IQMC, lock-free atomic `+500 kHz` RXDFE NCO, native 27.000 MS/s RXDFE rate, and Band 4 expansion (`5470.5–5969.5 MHz`).
- **2-bank overlapped AP + CEVA-XC DSP demodulator** (`hook/s2/s2_ofdm_demod.h`): runs fused 2-antenna `OP_OFDM_FFT1024_2ANT`, subcarrier gather, 16-wide Q15 MRC combining (`OP_OFDM_MRC_COMBINE`), and linear phase-slope derotation + 16-QAM slicing (`OP_OFDM_ROT_SLICE`) directly on Sparrow2's CEVA-XC DSP while AP concurrently executes pilot tracking, autonomous AGC/CP/NCO (`hook/s2/s2_auto_fe.h`), and incremental MRC weight updates.
- **Zero-copy USB 3.0 SuperSpeed streaming** (`hook/s2/s2_dwc3.h`, `view/s2_radio.c`, `1209:5332`): streams compact `480 B/symbol` `struct s2_ofdm_sym_pkt` chunks (`15,360 B` = 32 symbols = `12.27 MB/s @ 27 MS/s`) directly into `ofdm_frontend_push_s2_pkt()` → `ofdm_decode_frame_nv12()` → `VIDEO0`.
- **WIP standalone L1C AMT Lite (`--l1c-lite`, `hook/l1c_ofdm.c`, `hook/l1c/*`):** opt-in clean-room Band 4 receive-only AFE/PLL/RFIC/RXDFE driver replacing stock `l1c.img` + `cp.img` entirely (5.8 GHz FEM RX LNA sequencer, Bank 2/9 shared RX bias with TX strictly disabled, 33 MHz analog LPF `cap=0x74`, 44-step Band 4 gain table, exact 27.000 MS/s RXDFE ring). Stock `l1c.img` + `cp_ofdm.bin` remains the default while live OpenOFDM VTX testing is completed.

#### Legacy Fallback: Raw-IQ Hook (`--engine hook` or explicit `--bw`)

Passing `--engine hook` (or any explicit `--bw 20|27|27cp|30`) falls back to the original `radio_hook.bin` + `cp_hook.bin` raw-IQ streaming path with OFDM demodulation on the Cortex-A55 host:

- **Wideband (`720p60`, `540p90`, `1080p30`):** `hook/hook.c` dynamically unlocks the strictly RX-only wideband path in L1C ITCM (`fw 01.00.1600`, signature-verified with `rc_cal` bounds checks and restored to stock on exit):
  - **Door 1 (RFIC analog baseband LPF):** widens RX-only `bw=5` multiplier (`0x0002127f` → `0x00014000`, `fc ≈ ±16.5 MHz`, ~33 MHz passband, `-0.87 dB` at `±11.72 MHz`).
  - **Door 2 (RXDFE Channel FIR bypass):** sets `desc[+0x18]` bit 3 (`+38.8 dB` at `±11.72 MHz`) while keeping the `/8` Half-Band Decimators.
  - **Hardware `+500 kHz` NCO** (`--nco 1`, default): shifts the `X.5 MHz` Band 4 LO onto integer-MHz OpenOFDM channels.
  - **Native `27.000 MS/s` RXDFE resampler** (`--bw 27`): packs `IQP_FMT_IQ66_27M` (`40.5 MB/s`, 0% CP load); quad diversity uses 4-antenna `MRC4` + CP polyphase offload (`--bw 27cp` forces CP offload on single-antenna; `--bw 30` selects 30.72 MS/s direct `IQ44`).
- **Narrowband (`540p60`):** keeps stock analog LPF + ChFIR selectivity and streams 3:2 decimated `IQ44` (`20.48 MS/s = 20.48 MB/s`).

### 3. Clean-Room CEVA-XC DSP Toolchain (`dsp/`)

`dsp/` contains a 100% clean-room Python CEVA-XC macro-assembler (`ceva_asm.py`), strict-timing scalar+vector simulator (`ceva_sim.py`), and kernel builder (`build_dsp.py`) that reproducibly generates `assets/dsp_boot.bin` (`576 B`) and `assets/dsp_rpc.bin` (`47,104 B`) with zero proprietary firmware inputs:

- **25 persistent DMEM-mailbox RPC opcodes** (`hook/dsp_offload.h`): 16-wide SIMD Radix-4 FFT `64..2048` (`fft1024`: `8.34 µs`, `78.8 dB` tone SFDR, `61.2 dB` OFDM SQNR on Goggles 3 silicon), `IFFT1024`, 128-bit hardware `DDMA_IN`/`DDMA_OUT`, `CMUL_CONJ`, `CP_PROD`, `POWER`, `VAVG`, `CONJ`, `VSHL3_16`, `VADD16`, `DEINT_W0`/`2ANT`, plus Phase C OpenOFDM kernels (`OFDM_GATHER`, `OFDM_MRC_COMBINE`, `OFDM_ROT_SLICE`, `EXEC_BATCH`, `OFDM_FFT1024_2ANT`, and phase-continuous 2-antenna Q15 complex NCO `OFDM_NCO_MIX_2ANT` at `~1.37 µs/sym` with 0° ANT2–ANT3 skew).
- **L1C-safe quiet SHARERAM staging:** stages bootstrap at `0x73340000` and container at `0x73350000` (inside the quiet window `0x732f0000..0x733bffff`, disjoint from L1C's `0x73200000..0x732effff` RXDMA). Once booted (`~400 µs`), the DSP runs entirely from internal PMEM/DMEM (`0x72000000`) and never reads SHARERAM staging again.

## Using It

1. **Choose your band mode:** In mod settings, **RF Band** defaults to **Auto** (detects Wide `720p60`/`540p90`/`1080p30` at 27 MS/s vs Narrow `540p60` at 17 MS/s), or can be locked to **Wide** or **Narrow**.
2. **Open the channel picker:** Go to **Apps → OpenOFDM** (or the experimental **OPENOFDM** row in **Select Aircraft**). The picker shows a sidebar with **Scan Now**, **Raceband**, and **Lowband**, and the channel grid (`R1–R4 | R5–R8 | E1 F1 F2 F4`, or `L1–L4 | L5–L8`) with signal bars and detected narrow/wide status marks. `L1–L3` are below Sparrow2's 5470 MHz lower bound and appear dimmed.
3. **Controls & HUD:**
   - **UP / DOWN** steps channels live; **BACK** exits and restores the stock O4 radio.
   - Before video locks, the status screen displays acquisition progress (**RF → SYNC → LOCK → VIDEO**), signal level, and diagnostic hints.
   - Over video: flight controller **MSP DisplayPort OSD** (alphanumeric characters and basic punctuation; custom Betaflight glyph icons are not yet drawn) plus a configurable reception HUD strip (active antenna, channel, signal level, mode, link bars, and goggles battery).

## Troubleshooting & Logs

`open_ofdm.log` (Home → OpenOFDM log, or `./tg logs --mod=open_ofdm`) writes a status line every 2 seconds.

### Phase C Standalone Engine (`open_ofdm (s2): ...`)

| Field | Meaning | Look for |
|---|---|---|
| `chunks/2s` | 32-symbol demodulated chunks received in 2 s | ~1600 at 27 MS/s (~1000 at 17 MS/s); `0` = USB stream stalled |
| `rdrop` | Host USB ring drops | Should stay `0` |
| `locked`, `mode` | Demod lock state and detected OpenOFDM mode | `locked=1`, e.g. `720p60`, `540p90`, `540p60` |
| `frames`, `shown` | Frames decoded vs displayed on `VIDEO0` | `shown` close to `frames`; `rep` counts skipped slots if picture decode lags |
| `drop`, `evm` | Dropped frames and error vector magnitude | `evm` below `-14 dB` is clean; `-10 dB` is blocky |
| `ap_ovr`, `ap_avg` (on stop) | Sparrow2 AP/DSP timing summary | `ap_ovr=0`; `ap_avg` well under symbol budget (`39.1 µs` @ 27 MS/s) |

### Legacy Raw-IQ Hook (`--engine hook`)

| Field | Meaning | Look for |
|---|---|---|
| `usb/2s` | Raw IQ USB frames in 2 s | ~2500; `0` = hook not streaming |
| `ovr`, `rlost`, `qdrop` | USB overruns, hook ring loss, decoder queue drops | Growing rapidly = hook or host CPU is falling behind |
| `cyc` | Hook packer core cycles/sample | Must stay within M7 core cycle budget |
| `pk`, `g` | Input peak (of 2047) and gain (dB) | AGC targets `pk` in `180..1650` |
| `cp` | Cyclic-prefix correlation (`0..1`) | `≥ 0.5` indicates an OpenOFDM-shaped OFDM signal |
| `hr`, `pil`, `d`, `conj` | DC-gap ratio, pilot coherence, bin offset, mirrored spectrum | Lock expects `hr < 0.25` (or `pil ≥ 0.45` and `hr < 0.45`) |
| `locked`, `frames`, `evm`, `shown` | Lock, decoded frames, EVM, displayed frames | `evm` below `-14 dB` is clean |

> [!NOTE]
> **Host CPU load:** Under the legacy `--engine hook` path, running OFDM tracking, equalization, and picture decode on the goggles' four 1.2 GHz Cortex-A55 cores is tight (~0.2 radio + 0.4 unpack/resample + 0.8 tracker + 0.85 equalizer + 0.85 picture at 540p60; wideband 27 MS/s exceeds comfortable real-time headroom). The default **Phase C (`--engine s2`)** path offloads FFT, tracking, 2-antenna MRC, and 16-QAM slicing onto Sparrow2's AP + CEVA-XC DSP to eliminate this host bottleneck.

## Build, CLI & Testing

### Build and RAM-install with Tinkerglass

```sh
# Build the tinkerglass bundle with open_ofdm (aarch64 binaries + Cortex-M7 firmware images)
./tg dev build --only=open_ofdm

# RAM-install on connected Goggles 3 (reboot undoes it; alpha mods require --experimental)
./tg dev push open_ofdm --experimental
```

### Direct `open_ofdm_view` CLI Examples

```sh
# Default Phase C standalone receiver (auto-selects s2 when assets are present)
open_ofdm_view -f 5740 --band wide --gain 12

# Opt-in WIP standalone L1C AMT Lite (no stock l1c.img or cp.img)
open_ofdm_view -f 5740 --engine s2 --l1c-lite

# Legacy raw-IQ hook fallback (native 27 MS/s IQ66, CP offload, or 20.48 MS/s narrowband)
open_ofdm_view -f 5740 --engine hook --bw 27 --nco 1

# Channel scan / manual stock O4 restore
open_ofdm_view scan --gain 12
open_ofdm_view stock
```

### Clean-Room DSP & Hard-Float AP Verification

```sh
# Rebuild & verify all 25 DSP kernels in CevaSim (strict-timing) and confirm reproducible assets
python3 dsp/ceva_asm.py selftest
python3 dsp/ceva_sim.py selftest
python3 dsp/dsp_ofdm_kernels.py
python3 dsp/build_dsp.py --check

# Rebuild/verify hard-float FPv5-SP assets/ap_ofdm.bin (temporary bridge while tinkerglass
# build.images hardcodes -mfloat-abi=soft; re-run whenever hook/ap_ofdm.c changes)
python3 hook/build_ap_ofdm.py --check

# Live Goggles 3 silicon check (stages assets/dsp_boot.bin + dsp_rpc.bin, runs OP_NOOP + OP_FFT1024)
open_ofdm_view dsp-test
```

### Zero-VTX Silicon Replay & Pixel-QA Regression Gate

Feed a saved 2-antenna 27 MS/s IQ capture through real Sparrow2 AP + CEVA-XC DSP silicon (`demod-batch --live-fe`) and pipe directly into the host decoder + NV12 pixel-QA analyzer (`--replay - --qa`, catching solid color, snow, chroma blowout, and frozen frames without needing a live VTX):

```sh
# Run the 4-scenario regression gate over ADB (baseline_static, thermal_ramp_clean, cp_offset_anchor, endurance_loop_ramp)
python3 test/ofdm_replay_eval.py --local-iq path/to/capture.iq
python3 test/ofdm_replay_eval.py --quick --video0      # also display decoded NV12 frames on VIDEO0 OLED
python3 test/ofdm_replay_eval.py --l1c-lite            # exercise opt-in standalone l1c_ofdm.bin

# Direct on-device pipe example
open_ofdm_view demod-batch /data/local/tmp/open_ofdm_replay.iq --ant2 --live-fe --sec 0.35 --cfo-hz 4500 --drift-hz-s 3000 -o - \
  | open_ofdm_view --replay - --qa
```

### Host End-to-End Test

Requires a checkout of [Auburn/fpvDROID](https://github.com/Auburn/fpvDROID) (for its synthetic OpenOFDM transmitter and reference channel table):

```sh
FP=path/to/fpvDROID/native; mkdir -p /tmp/ofdm
for f in view/ofdm_*.c; do cc -std=c11 -O2 -ffast-math -c -Iview -Igen "$f" -o /tmp/ofdm/$(basename "$f" .c).o; done
for f in tables fft; do c++ -std=c++20 -O2 -w -c -I"$FP/dsp/hdz" "$FP/dsp/hdz/$f.cpp" -o /tmp/ofdm/fp_$f.o; done
c++ -std=c++20 -O2 -w -Iview -I"$FP/tools" -I"$FP/dsp" -I"$FP" -I"$FP/dsp/hdz" test/test_ofdm_e2e.cpp /tmp/ofdm/*.o -o /tmp/ofdm/e2e && /tmp/ofdm/e2e
```

### Offline Capture & Replay

```sh
# Capture Phase C s2_ofdm_sym_pkt stream and replay through host framing/OSD/IDCT
OFDM_DUMP=/tmp/cap.s2sym open_ofdm_view --engine s2 -f 5740
open_ofdm_view --replay /tmp/cap.s2sym

# Capture legacy raw-IQ dump (16 MiB to RAM) or replay a .cs16 recording
OFDM_DUMP=/tmp/r.bin open_ofdm_view --engine hook -f 5658 --band narrow --gain 0 --osd 0
open_ofdm_view --replay /tmp/r.bin --band narrow
open_ofdm_view --replay recording.cs16 --rate 40000000 --band narrow --ppm frame0.ppm
```

## OPENOFDM in Select Aircraft

Like the Analog mod's `ANALOG` row, `aircraft.c` adds an **OPENOFDM** row to the stock Select Aircraft menu (`fw 01.00.1600` only). Selecting it closes the menus and opens this mod's channel list while passing through to existing menu wrappers so stock rows and other mods continue to work. Both mods share the radio; if Analog is active, pressing OPENOFDM only closes the menus. The row currently has no icon and has not yet been tested on physical goggles.

## Credits & License

- **OpenOFDM OFDM / DataLink / Block decoder & synthetic TX:** [Auburn/fpvDROID](https://github.com/Auburn/fpvDROID) and [gilankpam/kepyur](https://github.com/gilankpam/kepyur) (`GPL-2.0`).
- **Tinkerglass mod platform, original Sparrow2 hook & Goggles 3 display:** [earlynerd/tinkerglass-mod-open-ofdm](https://github.com/earlynerd/tinkerglass-mod-open-ofdm), [tinkerglass](https://github.com/tinkerglass-org/tinkerglass) (`mods/analog`), and [OpenDJI](https://github.com/LAP87/OpenDJI).
- **License:** `AGPL-3.0-or-later` (see `mod.json`).
