# Hardware Debug Log

## 2026-12-19 — Diagonal blockies (DC/LO spur at bin +19) & missing ANT3 HUD bar

- **Observed on bench:** Live Goggles 3 run at 5917 MHz (`2-ant`, `720p60`, `pic/2s=120`, `early=120`, `late=0`, `evm=-22.6 dB`) showed mild diagonal blocky striping and the HUD only reported receive strength on ANT2 (ANT3 showed 0 bars).
- **Root causes:**
  1. `view/load.h:16` defaulted `S2_LO_KHZ_DEFAULT` to `500` and `view/s2_radio.c:596` only set `S2_DEMOD_DC_HOLE` when `radio_s2_lo_khz() != S2_LO_KHZ_DEFAULT`. Live logs confirmed `LO +500 kHz`, `NCO=+500000 Hz`, `dc_hole=0`, placing the receiver DC/LO leakage spur at subcarrier `K = +19` (inside the active data band, adjacent to comb bin `K = +20`) instead of bin `0` (empty DC hole `K = -8..+3`).
  2. `view/view.c:935,1030,1091` hardcoded `ant = 2` in `hud_update_state()`, so `hud_sample()` set `in->ants = 1u << 2` and `view/hud.c:139-158` left `G3H_A3` at 0 bars despite live telemetry showing both antennas receiving (`gA2=-15(rms=278)`, `gA3=-15(rms=300)`).
- **Fix applied (`v0.5.0-dev-90f9dfc-6e6fabc1`):**
  1. Changed `S2_LO_KHZ_DEFAULT` from `500` to `0` (`view/load.h:16`, `view/load.c:292`) and enabled `dc_hole` whenever `radio_s2_lo_khz() < 250` (`view/s2_radio.c:596`).
  2. Updated `hud_update_state()` / `hud_sample()` (`view/view.c:181-235,936,1031,1092`) to carry a 4-bit active-antenna mask (`two_ant ? 0x0cu : 0x04u`).
- **Verification:** Rebuilt via `tg dev pack`, installed persistently to `/vendor` (`v0.5.0-dev-90f9dfc-6e6fabc1`, healthy, 5/5 modules loaded). Awaiting user bench confirmation on whether diagonal blockies clear completely or if Stage D0.4 Viterbi comb unwrapping (`unwrap_pilots`) is also needed.
