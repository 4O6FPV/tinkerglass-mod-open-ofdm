# OpenOFDM Development Plan (`open_ofdm`)

This document is the **active canonical roadmap** for OpenOFDM (`earlynerd/tinkerglass-mod-open-ofdm`), covering Sparrow2 firmware (`hook/`), clean-room CEVA-XC DSP kernels (`dsp/`), and the Goggles 3 host viewer/UI/DVR (`view/`, `entry.c`, `record.c`).

- **Scope boundary:** Strictly volatile RAM-only, strictly receive-only, and 100% clean-room source (zero proprietary third-party firmware binaries, keys, or artwork).
- **Evidence conventions:** Keep live hardware measurements, `CevaSim(strict_timing=True)` simulation numbers, host E2E tests, and open hypotheses explicitly distinguished.

---

## 1. Current State (`2026-12-19` — Phase C Complete)

### What Is Built & Verified

1. **Sparrow2-Resident 2-Antenna Phase C PHY (`ANT2 + ANT3`):**
   - Standalone bare-metal AP (`hook/ap_ofdm.c`, hard-float FPv5-SP `assets/ap_ofdm.bin` via `hook/build_ap_ofdm.py`) + CP (`hook/cp_ofdm.c`) + opt-in standalone L1C AMT Lite (`hook/l1c_ofdm.c`, `--l1c-lite`).
   - Hard-float FPv5-SP compilation eliminates the ~4.2 ms soft-float AP stall that occurred under `-mfloat-abi=soft`.
   - Autonomous on-chip front-end (`hook/s2/s2_auto_fe.h`) and 2-antenna per-subcarrier MRC demodulator (`hook/s2/s2_ofdm_demod.h`), streaming compact `480 B/symbol` (`12.27 MB/s` @ 27 MS/s) packets over zero-copy USB 3.0 (`1209:5332`).
   - Phase C tracking/recovery/restart controls (`hook/s2/s2_restart.h`, `hook/s2/s2_track_guard.h`, `hook/s2/s2_usb_proto.h` `S2_DEMOD_*` flags, neutral IQMC default `--iqmc 2`, configurable `--lo-offset-khz`), `sym_idx` gap advancing + 256-packet lock hysteresis (`view/ofdm_frontend.c`), and USB ZLP `bulk_in` / DSP boot retries (`view/s2_radio.c`).
   - Earlier single-issue Phase C baseline was verified on Goggles 3 silicon at `1,016 µs / 1,251.6 µs` (`81.2%` RT, `overruns = 0`, `12.26 MB/s`) and `27/27` decoded 720p60 loopback frames (`0` dropped).

2. **100% Clean-Room VLIW CEVA-XC DSP Engine (`dsp/`, `assets/dsp_rpc.bin` = `50,976 B`, 25 ops):**
   - Reproducible Python assembler (`dsp/ceva_asm.py`), strict-timing simulator (`dsp/ceva_sim.py`), and kernel builders (`dsp/dsp_kernels.py`, `dsp/dsp_ofdm_kernels.py`, `dsp/build_dsp.py`) with VLIW multi-issue packing and `VB.vtransdw` / `VB.vshiftw` optimizations.
   - `CevaSim(strict_timing=True)` timings vs earlier single-issue baseline:

     | Kernel | Earlier Single-Issue | Current VLIW (`CevaSim`) | Speedup |
     |---|---:|---:|---:|
     | `OP_OFDM_FFT1024_2ANT` (2× FFT1024) | `15.75 µs` | **`3,864 pkts`** (`~4.95 µs` @ 780 MHz / `~6.19 µs` @ 624 MHz) | ~2.5–3.2× |
     | `OP_OFDM_ROT_SLICE` (889 bins → 448 B) | `6.06–7.80 µs` | **`2,109 pkts`** (`~2.70 / 3.38 µs`) | ~2.2× |
     | `OP_OFDM_MRC_COMBINE` (2-ant, 1024 bins) | `1.44 µs` | **`388 pkts`** (`~0.50 / 0.62 µs`) | ~2.3–2.9× |
     | `OP_OFDM_GATHER` (64 / 152 bins) | `1.11 / 1.61 µs` | **`233 / 453 pkts`** (`~0.30–0.58 µs` @ 780 MHz) | ~2.8–3.7× |
     | `OP_OFDM_NCO_MIX_2ANT` (2× 1024 samps) | `1.37 µs` | **`502–657 pkts`** (`~0.64–0.84 µs` @ 780 MHz) | ~1.6–2.1× |
     | `OP_VSHL3_16` (1024 bins) | `0.55 µs` | **`246 pkts`** (`~0.32 / 0.39 µs`) | ~1.7× |

   - **Architectural consequence:** Estimated full **4-antenna per-subcarrier frequency-domain MRC** on CEVA-XC (`4× FFT1024` + 4-ant NCO + 4-ant per-subcarrier MRC + 4-ant pilot gather + `1× ROT_SLICE` + DDMA) drops to **`~21–26 µs/sym`** (@ 780 MHz) or **`~26–31 µs/sym`** (@ 624 MHz) against the **`39.11 µs/sym`** (`1,251.6 µs` / 32-symbol) 27 MS/s budget — fitting directly on the DSP with margin. *(Live Goggles 3 silicon timing verification of the VLIW build is Stage D0.1 below.)*

3. **Verification & QA Harnesses (`test/`):**
   - Zero-VTX silicon replay & NV12 pixel-QA gate (`test/ofdm_replay_eval.py`).
   - Live OTA continuous-stretch pixel-QA gate (`test/ofdm_live_eval.py`, `view/ofdm_nv12_qa.h`, `test/test_nv12_qa.c`) gating on unbroken clean stretches, horizontal/vertical spatial correlation, chroma jitter, snowy tiles, EVM, and real-time `ap_ovr`/`rdrop`.

4. **External Community Fork (`fpvdangy`, forked from `b24f479`) — Host/UX Port Completed:**
   - Ported `fpvdangy`'s orthogonal host display, latency, DVR, and UX upgrades (`view/picstream.h`, `view/beam.h`, `view/upscale.c/.h`, aarch64 NEON `view/ofdm_blocks.c`, `view/screen.c/.h`, `record.c/.h`, `view/rec_switch.h` wired into `run_live_s2()`, and `at_start` auto-open).
   - **Architectural decision:** Deleted the entire legacy E3T raw-IQ demodulation pathway (`--engine hook`, `radio_hook.bin`, `cp_hook.bin`, `view/radio.c`, `view/ofdm_fft.c`, `view/ofdm_channel.c`, `view/ofdm_resample.c`, `view/ofdm_iq.c`, `run_live()`, and any host fallback). All RF/OFDM demodulation lives strictly on Sparrow2 (AP + CP/L1C + clean-room CEVA-XC DSP); `view/ofdm_frontend.c` is now a thin 444-line S2 packet/OSD/frame assembler, and `scan` / `dsp-test` run natively on `ap_ofdm.bin`.

---

## 2. Phase D Plan — 4-Antenna Per-Subcarrier CEVA-XC MRC + `fpvdangy` Host Port

```text
[5.8 GHz ANT0 + ANT1 + ANT2 + ANT3]
   -> Sparrow2 RFIC + RXDFE (native 27.000 MS/s 4-ant 0x0f, 33 MHz LPF, HW DCOC + IQMC + NCO)
   -> Sparrow2 CEVA-XC DSP  (VLIW: 4-ant DDMA/unpack -> 4-ant NCO -> 4x FFT1024 -> 4-ant per-subcarrier MRC -> 16-QAM slice)
   -> Sparrow2 AP (+ CP*)   (local <1.25 ms 4-chain AGC + clip exclusion, symbol-slip, CFO/NCO, 4-ant weights, USB 3.0 framing)
   ======== USB 3.0 (12.27 MB/s packed 4-bit cells + MSP OSD + 4-ant telemetry) ========
   -> E3T Host (open_ofdm_view): NEON row-streaming IDCT + 16:9 upscale + 100 Hz beam-racing VIDEO0 + OSD + goggles DVR
   (* CP 624 MHz Cortex-M7 is idle during streaming and available for 4-ant weight/tracking offload if Stage D0.3 requires it.)
```

### Stage D0 — Evaluate & Resolve Unknowns (Pre-Flight Gates)

Resolve all four open hardware/compute unknowns with targeted measurements **before** committing to full Stage D1 firmware changes.

#### D0.1 — Record 2-Antenna VLIW Silicon Headroom Budget
- **Unknown:** Exact live `dsp` vs `ap` vs DDMA/`EXEC_BATCH` split (`dsp_us`, `ap_us`, `ap_avg`, `max`) of the hardware-tested VLIW `assets/dsp_rpc.bin` under 2-antenna `demod-stream`, establishing the measured µs headroom available out of `1,251.6 µs` before adding chains 2 & 3.
- **Experiment:** Run `python3 test/ofdm_live_eval.py` (or `ofdm_replay_eval.py`) on 2-ant with the current VLIW `dsp_rpc.bin` + hard-float `ap_ofdm.bin` and log `ap_avg [dsp=.. ap=..] max=..`.
- **Exit gate & decision rule:**
  - Confirmed 2-ant `dsp <= 600 µs` (`<= 48%` of `1,251.6 µs`), leaving `>= 650 µs` DSP headroom for the 2nd antenna pair + 4-ant MRC.
  - If `dsp > 650 µs`, profile DDMA vs batch dispatch vs FFT and optimize before Stage D1.

#### D0.2 — 4-Antenna (`0x0f`) RXDFE `27.000 MS/s` Capture, Packing & Dynamic-Range Evaluation
- **Unknowns:**
  1. Can stock `l1c.img` (`cp_ofdm.bin`) and/or standalone `l1c_ofdm.bin` capture all four chains (`ANT0..3`, `0x0f`) gaplessly at **native `27.000 MS/s`**, or only at `30.72 MS/s`?
  2. Which sample width sustains `0` overruns: **8-bit/ant** (`8 B/sample` = `216 MB/s`, identical DMA footprint to current 2-ant 16-bit) vs **16-bit/ant** (`16 B/sample` = `432 MB/s`)?
  3. What are the per-chain noise floor, gain symmetry, DCOC/IQMC behavior, inter-chain sample alignment (`0`-sample skew), and physical antenna-to-RXDFE mapping (`ANT0/1` corners vs `ANT2/3` forehead)?
  4. What is the real-OTA EVM / clipping penalty of 8-bit/ant vs 16-bit/ant under joint AGC?
- **Experiment:**
  - Prototype a `0x0f` 4-antenna capture test referencing Sparrow2's 8-bit 4-antenna RXDFE DMA packing (`hook/l1c/rxdfe.c`, `hook/s2/s2_rxdfe.h`) and `fpvdangy`/git history `pk_cal_align` notes.
  - Capture room thermal noise (`-15..+45 dB`) and a short live 5.8 GHz OpenOFDM burst across all 4 chains; verify `0%` duplicate samples, inter-chain alignment, RMS symmetry, and run offline float 4-ant per-subcarrier MRC decode comparing 8-bit quantized vs 16-bit input.
- **Exit gate & decision rule:**
  - **Preferred:** Gapless native `27.000 MS/s` `0x0f` with `0`-sample inter-chain skew and `<= 0.5 dB` EVM delta for 8-bit/ant (or `0`-overrun 16-bit/ant).
  - **Fallback (if stock L1C only exposes 4-ant at `30.72 MS/s`):** Unlock native `27.000 MS/s` 4-ant directly in `hook/l1c_ofdm.c`, or use idle 624 MHz CP for `30.72 → 27.000 MS/s` 4-ant resampling prior to DSP ingest.

#### D0.3 — AP (416 MHz M7) 4-Antenna Tracking/Weight Budget & CEVA-XC DMEM Map
- **Unknown:** Hard-float AP took `~830 µs / 1,251.6 µs` for 2-antenna tracking/weight updates in Phase C; doubling comb-pilot channel estimation and MRC weight updates to 4 antennas could exceed AP's budget even while CEVA-XC has plenty of headroom. Also verify the 4-antenna double-buffered DMEM map (`Y0..Y3`, `W0..W3`, raw/scratch) inside CEVA-XC's `~380 KiB` usable DMEM (`0x20000..0x7EFFF`).
- **Experiment:** Measure AP cycles for 4-chain incremental weight updates + pilot tracking (`hook/s2/s2_ofdm_demod.h`) and validate the 4-ant DMEM memory map in `CevaSim`.
- **Exit gate & decision rule:**
  - If AP `ap <= 1,000 µs` (`<= 80%` RT): keep 4-chain tracking on AP.
  - If AP `ap > 1,000 µs`: offload 4-chain comb-pilot accumulation/weight calculation either to a small **CEVA-XC VLIW kernel** (preferred — works identically under both stock L1C and CP-free `--l1c-lite`) or to the **idle 624 MHz CP core** (under stock L1C).

#### D0.4 — Comb-Pilot Viterbi Sign Unwrapping (`unwrap_pilots`) & Gap Guard (`MOVE_MAX`) Evaluation
- **Unknown:** `fpvdangy`'s 2-state Viterbi comb-pilot unwrapper and `MOVE_MAX = 6.0` timing-jump rejection fixed real-world multipath notch 180° flips and post-gap lock-offs on its host decoder. Does Phase C (`hook/s2/s2_ofdm_demod.h`) show measurable EVM / stretch improvement from adopting them?
- **Experiment:** Replay multipath/fade OTA captures through Phase C offline/replay with and without Viterbi comb unwrapping and `MOVE_MAX` gating; compare EVM, `snow_tile`, and relock latency.
- **Exit gate:** Document the measured delta and decide whether to include Viterbi comb unwrapping in Stage D1's 4-ant weight estimator.

---

### Stage D1 — 4-Antenna Per-Subcarrier CEVA-XC MRC Implementation

1. **CEVA-XC VLIW 4-Antenna Kernels (`dsp/`):**
   - Add 4-antenna ingest/unpack kernel (`OP_OFDM_UNPACK_4ANT` / fused 8-bit→16-bit shift if D0.2 selects 8-bit/ant; or dual-pair DDMA if 16-bit/ant).
   - Run `2× OP_OFDM_FFT1024_2ANT` + `2× OP_OFDM_NCO_MIX_2ANT` (identical phasors across all 4 chains, `0°` inter-antenna skew).
   - Add `OP_OFDM_MRC4_COMBINE`: fused 4-antenna per-subcarrier Q15 MRC (`Z[k] = sat16(sum_{a=0..3} Y_a[k] * conj(W_a[k]) >> 15)`) in `~750–800 pkts` (`~1.0–1.3 µs/sym`) with zero intermediate buffers, plus 4-ant pilot gather and existing `OP_OFDM_ROT_SLICE`.
   - Verify all kernels bit-for-bit in `dsp/ceva_sim.py` (`strict_timing=True`) and `open_ofdm_view dsp-test`, and keep `python3 dsp/build_dsp.py --check` passing.
2. **AP (+ DSP/CP offload per D0.3) 4-Antenna Tracking, AGC & Clipping Guard (`hook/ap_ofdm.c`, `hook/s2/`):**
   - Extend `s2_ofdm_demod.h` for 4-chain comb-pilot channel estimation and per-subcarrier MRC weights (plus `unwrap_pilots` / `MOVE_MAX` if validated in D0.4).
   - Add **per-antenna clipping exclusion with hysteresis** (adapted from `fpvdangy`'s `ap_mrc4.h`: exclude a chain at `>= 50%` clipping when another chain has `>= 1/64` power, re-admit `< 25%`) so a single saturated close-range chain cannot corrupt the 4-ant MRC sum.
   - Extend `s2_ofdm_telem` and `view/s2_radio.c` / `test/ofdm_live_eval.py` with 4-chain RMS/peak/gain/excluded-mask telemetry for a 4-bar HUD.
3. **Stage D1 Exit Gate:**
   - Zero-VTX 4-ant silicon loopback passes `test/ofdm_replay_eval.py` with `0` dropped frames and bit-exact EVM match vs float reference.
   - Live Goggles 3 4-ant streaming sustains `ap_ovr = 0`, `rdrop = 0`, `ap_avg <= 1,064 µs` (`<= 85%` of `1,251.6 µs`), `12.27 MB/s` USB 3.0.
   - Live OTA A/B (`test/ofdm_live_eval.py`, 4-ant vs 2-ant on identical bench multipath) demonstrates equal or better EVM and continuous clean stretch.

---

### Stage D2 — Port Applicable `fpvdangy` Fork Improvements *(Completed `2026-12-19`)*

All RF/OFDM demodulation runs strictly on Sparrow2 (`ap_ofdm` + `cp_ofdm`/`l1c_ofdm` + CEVA-XC DSP). The legacy E3T raw-IQ demodulation pathway (`--engine hook`, `radio_hook.bin`, `cp_hook.bin`, host FFT/resampler/channel/equalizer, and `execv` fallback) has been **deleted from the repository**.

1. **D2.1 — Low-Latency Streaming Decode, 100 Hz Beam Racing & 16:9 NEON Upscale *(Done)*:**
   - Ported `view/picstream.h` (futex row-streaming decode, `SCHED_FIFO` prio 4 worker, `on_row(-1)` frame-begin/abort in `view/ofdm_frontend.c`).
   - Ported `view/beam.h` + `view/screen.c/.h` (100 Hz OLED VSYNC phase tracking in `on_pop()`, early `screen_push()` ahead of scanout with `screen_rows()` flush, panel-sized `1920×1080` ION buffers, `pic_times` flip/sync/early/late logging).
   - Ported `view/upscale.c/.h` (aarch64 NEON 2× & mapped `1920×1080` 16:9 upscale) and aarch64 NEON `dec_luma_neon` / `dec_chroma_neon` in `view/ofdm_blocks.c` (preserving our scalar `win_at`/`win_num` speedup).
   - Ported `g_keys_quit` thread cleanup in `view/view.c` and migrated `scan` + `dsp-test` directly onto `s2_radio` (`ap_ofdm.bin`).
2. **D2.2 — Goggles Native DVR Recording & Auto-Open UX *(Done)*:**
   - Ported `record.c/.h`, `view/rec_switch.h`, `test/rec_switch_test.c`, `test/rec_switch.test.ts`, and `stock_ui.c` hooks (`RecordManager`, `GlassCoolie::handleRecordCaptureKeyEvent`, `DuOSDRecordIndicators_hideBothRec`) for `DJI_nnnn.MOV` recording via Record button, shortcut bar, and Betaflight OSD `&0..&9` AUX switch (wired directly into `run_live_s2()`, off by default).
   - Ported `at_start` (`boot_id`-gated auto-open last channel once per power-on, respecting Analog lock) in `entry.c`, `channels.c`, `aircraft.c/.h`, and `mod.json`.
3. **D2.3 — Retired (No E3T Demodulation Path):**
   - Legacy `--engine hook` fallback removed entirely. Relevant PHY ideas from `fpvdangy` (`unwrap_pilots`, `MOVE_MAX`, and per-antenna clipping exclusion with hysteresis) are tracked directly in Stage D0.4 and Stage D1 for Sparrow2 on-chip firmware.

---

### Stage D3 — Integrated Phase D Acceptance Gate (Live OTA on Physical Goggles 3)

- Sustained **60+ s live real-RF 720p60** run on physical Goggles 3 with **4-antenna per-subcarrier CEVA-XC MRC** + beam-raced 16:9 OLED + Betaflight OSD + active DVR:
  - `python3 test/ofdm_live_eval.py` **PASS** (`ap_ovr = 0`, `rdrop = 0`, `EVM <= -20 dB` indoors, continuous unbroken non-snow stretch, `<= 1` dropped frame/min).
  - `beam.h` `late = 0` (`< 10–15 ms` glass-to-glass latency target), `< 35%` E3T CPU.
  - Playable `DJI_nnnn.MOV` via both Record button and Betaflight AUX switch, and clean stock O4 restore on exit.

---

## 3. Phase E — Standalone `l1c_ofdm.bin` Convergence, Multi-Mode & Release

- Extend standalone receive-only `hook/l1c_ofdm.c` (`--l1c-lite`) to 4-antenna `0x0f` `27.000 MS/s` (eliminating stock `l1c.img` ~16 s `mod=0x250` halts and removing the stock L1C runtime dependency) and promote it to default once 60+ s live 4-ant OTA passes.
- Validate narrowband `540p60` (17 MS/s), `540p90`, and `1080p30` live on physical VTXs.
- Remove the temporary `hook/build_ap_ofdm.py` / prebuilt `assets/ap_ofdm.bin` bridge once tinkerglass `build.images` supports `-mfloat-abi=hard`.
- Polish 4-antenna HUD bars, Raceband/Lowband auto-scan, and reproducible release packaging.
