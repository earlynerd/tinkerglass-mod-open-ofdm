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

## 2026-12-19 — Phase D Stage D3 4-antenna live OTA & offline silicon replay stabilization

- **Observed on bench & silicon replay:**
  1. `4-ant -> 2-ant` transition left stale RXDFE lanes active (`54 MS/s` double-rate DMA, `ap_ovr=89`).
  2. CP `build_weights` stalled AP `poll_cb` during 4-ant rebuilds (`max=2,002 µs`, `ap_avg=1,123 µs`).
  3. 4-ant AGC overdrove RFIC (`+40 dB`), DC bias inflated zero-VTX CP coherence (`coh=951/1024`), and high-SNR bench VTX hit `coh=986/1024 > 960` cap (3 s lock delay).
  4. `+500 kHz` LO offset caused diagonal sparkle lines (`bin=+19` spur); moving to `0 Hz` LO offset left faint `k = [-16..+18]` sidelobes from unsubtracted RFIC DC shifted `-0.43` bins by `NCO_MIX_2ANT`.
  5. Synchronous `wb = 0..1` warm-start (`2.36 ms`) lapped the `2.43 ms` RXDFE ring on startup/relock (`restarts=25`, `0/118` clean).
  6. Offline 2-ant silicon replay caught `cp_offset_anchor` corrupting 2 frames (`bad_vis=2`) due to `S2_USB_OP_DEMOD_BATCH` shifting AP `g_ofdm_dem` without syncing `S2_CP_MRC_REQ_SHIFT_REF` to CP (and CP not aborting in-flight pre-shift builds).
  7. Offline 4-ant silicon replay caught `bpwr_est` spectral-tilt mismatch (12 lower-half bins vs 28 full-band bins) and `s2_ofdm_demod_detect_shift` picking `sh=-1` when `dc_skip=0` with finite-sample DC residual at `f=0`.
- **Fixes applied:**
  - `hook/l1c/rxdfe.c`: Hardware-reset all 4 RXDFE lanes + dump DMA on stop and inactive lanes on start; raised `QUEUE_TARGET = 4u`.
  - `hook/s2/s2_cp_mrc.h`, `hook/cp_ofdm.c`: Added ~50 µs cooperative `poll_cb` cadence inside `s2_cp_mrc_engine_build_weights` and `g_mrc_abort_build = 1u` on `S2_CP_MRC_REQ_SHIFT_REF`.
  - `hook/l1c_ofdm.c`, `view/s2_radio.c`, `hook/s2/s2_auto_fe.h`: Tuned AMT Lite PLL directly to `center_khz + lo_off_khz` (default `0 kHz`, `dc_hole=1`), added DC-free RMS/CP correlation + coprime stride (`step != 33`), 4-ant linear AGC scaling (`20x/24x`, panic `60/74`), raised high-SNR `coh` cap to `1022/1024`, and added smoothed Q4 DC offset tracking (`fe->dc_q4`).
  - `dsp/dsp_ofdm_kernels.py`: Added pre-NCO Q15 DC subtraction to `OP_OFDM_UNPACK_4ANT` (`a3 = (dc_dmem & ~0xf) | (shift & 0xf)`).
  - `hook/ap_ofdm.c`, `hook/s2/s2_restart.h`, `hook/s2/s2_ofdm_demod.h`: Removed blocking `wb = 0..1` warm-start (zero-stall async entry), synced `s2_cp_mrc_send_shift_ref()` + `!active_build` guard on `cp_anchor`, replaced `bpwr_est` fast-path loop with full-band 40-carrier post-MRC `(pw_q8 / pow_avg) * bpwr_ref`, and enabled `dc_skip` + Q4 DC subtraction in 4-ant `demod-batch --live-fe`.
  - `view/s2_radio.{h,c}`, `view/view.c`, `test/ofdm_live_eval.py`: Added `s2_radio_read32`, `ovr-diag` / `csi-snap` telemetry, `dsp-test` `UNPACK_4ANT+DC` check, and firmware path override flags.
- **Verification (VTX currently offline; all offline + zero-VTX silicon gates green):**
  - Reproducible builds: `dsp/build_dsp.py --check` PASS, `hook/build_ap_ofdm.py --check --target all` PASS (`ap_ofdm.bin` `131,544 B`, `cp_ofdm.bin` `32,936 B`), `l1c_ofdm.c` (`7,268 B`) & `view/*.c` clean compile.
  - Device tests: `dsp-test` PASS (`unpack4=3.13us mis=0`, `mrc4=1.90us mis=0`), `test_ofdm_e2e` ALL PASS (2-ant + 4-ant + clip exclusion + CSI snap), `test_nv12_qa` ALL PASS.
  - Zero-VTX live streaming: 4-ant `ap_ovr=0`, `ap_avg=1,012 µs [dsp=1,006 ap=722]`, `max=1,168 µs (< 1,251.6 µs RT)`, `restarts=0`; immediate `4-ant -> 2-ant` `ap_ovr=0`, `ap_avg=627 µs`, `max=927 µs`.
  - Offline silicon replay (`ofdm_replay_eval.py`): 2-ant `ota_r8_2ant_lin.iq` **4/4 PASS** (`-22.45..-22.57 dB`, `cp_offset_anchor` `bad_vis=0`, `NCO_ERR=+0 Hz`); 4-ant `synth_4ant.iq8` (`-22.89..-23.49 dB`, `57.1-59.0 fps`, `0` bad frames on all 3 single-pass scenarios, `endurance_loop_ramp` PASS). Awaiting replacement VTX for final 8 s / 60 s live OTA `ofdm_live_eval.py` sign-off.
