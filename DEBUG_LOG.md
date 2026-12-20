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

## 2026-12-20 — Motion & head-angle reception dropouts (`661d3ca` vs `fpvdangy/main`)

- **Observed on bench & silicon replay:** Live user feedback (`fpvdangy`) reported `661d3ca` dropped out under motion and changing head angle. Reproduced 100% offline on Sparrow2 silicon with synthetic differential-Doppler + sweeping-notch + polarization-swap + brief-null + LNA-step captures (`headturn`: `73 Hz` diff Doppler, `-18 dB` notch `2π/22 ms`, `16 dB` pol swap; `hardturn`: `110 Hz` diff Doppler, `-22 dB` notch `2π/15 ms`, `0.8 ms` null, `-8 dB/+90°` LNA step): `661d3ca` decoded **`0/60` frames** (`ht2 -5.39 dB`, `ht4 -8.25 dB`, `hd2 -5.21 dB`, `hd4 -7.26 dB`).
- **Root causes:**
  1. **Stale equalizer refresh & comb window (`view/s2_radio.c:606`, `hook/s2/s2_cp_mrc.h:505`):** Default `refresh = 0` rebuilt weights only every `128` symbols (`5.00 ms`, 16× slower than `fpvdangy`'s 8-sym `0.31 ms` cadence) over a `32`-symbol (`1.25 ms`) smeared window; `s0` also didn't consistently anchor to the exact latest `S2_DEMOD_FAST_AVG = 8` symbols.
  2. **Time-misaligned Viterbi & half-band `agree` anchor (`hook/s2/s2_cp_mrc.h:550,615`):** CP anchored Viterbi and `agree` to AP's slow `τ = 2.5 ms` `pref` EMA (`alpha = 1/4` every 16 syms) rather than continual pilots time-aligned to the exact comb window (`pil_sum`), causing 180° polarity flips under differential Doppler.
  3. **Premature `LOCK_RESET` on brief nulls (`hook/s2/s2_ofdm_demod.h:1780`, `hook/ap_ofdm.c:3098`):** `bad_streak >= 16` (`0.625 ms`) triggered `s2_auto_cp_acquire` + `s2_stream_restart` instead of re-seeding `pref` in-place after 8 bad symbols and only declaring loss after `96` bad symbols (`3.75 ms`).
  4. **2-bank `GPRE` pipeline stall under fast CP refresh (`hook/ap_ofdm.c:633`):** `s2_demod_kick_bank_async(cur_b)` waited on `GPRE[cur_b]` submitted only `36 µs` earlier (vs `50 µs` CP ingest), adding `+280 µs/chunk` on 4-ant (`ap_avg = 1,287 µs`).
  5. **`S2_DEMOD_LEVEL` `wm / w_mean_last` scale bug (`hook/s2/s2_cp_mrc.h:785`, `hook/s2/s2_ofdm_demod.h:1209`):** When `ref_mag == 3 * mean_mag` (deep notch), `wm = sc * mean_mag = 28672/3` became constant, setting `last_w_ratio = 1.0` and leaving 16-sym `sc` jitter uncancelled in `pow_avg` (`-4.4 dB` static OTA EVM loss on `ota_r8_2ant_lin.iq`!).
- **Fixes applied:**
  - `hook/s2/s2_cp_mrc.h`, `hook/cp_ofdm.c`: Triple-buffered `GPRE[0..2]` inside the existing 64 KiB WB-WA SHARERAM region (`0x73310000..0x7331FFFF`, `0x260` ant stride); antenna-outer continuous comb + even-symbol continual-pilot ingest (`pil_re/im`) rotated on `SHIFT_REF`; time-aligned `pil_sum` anchoring Viterbi + `agree`; division-free exact polar 8th-root `H_conj` interpolation (`0.000 dB` chord error at large CP offsets); ~25 µs cooperative `poll_cb` cadence; throttled `s2_csi_snap` (1/4 builds after gen 2); restored exact `sc / last_w_sc` `pow_avg` rescaling.
  - `hook/s2/s2_ofdm_demod.h`, `hook/ap_ofdm.c`: 4× faster `pref` EMA (`alpha = 1/4` every 4 syms via 2-`sincosf` recurrence); in-place `pref` re-seed at 8 bad syms + 2-good-symbol hysteresis fade-recovery CP rebuild + `96`-sym `lost_ref`/relock gate; AGC-step immediate `pref` re-seed & rebuild; `!active_build` guard on scheduled CP builds; fixed `DEMOD_BATCH` `s2_demod_moved(pi_slip)` and `s2_cp_mrc_send_shift_ref()` stale-gen discard.
  - `view/s2_radio.c`: Enabled `refresh = 3` (`16` syms / `0.625 ms` target, `cp_busy`-throttled on 4-ant) by default in `s2_radio_start()` and `s2_radio_demod_batch(--live-fe)` + `S2_DEMOD_SLIP | S2_DEMOD_LEVEL` and `OFDM_TRACK`/`OFDM_SLIP` overrides in `demod-batch`.
- **Verification (real Goggles 3 Sparrow2 silicon, zero external VTX):**
  - Motion benchmarks (`661d3ca` → fixed):
    - `ht2` (2-ant headturn): `0/15 (-5.39 dB)` → **`15/15` CLEAN**, `0` dropped, **`-13.31 dB` (+7.92 dB)**, OSD `94/3`, worst `spat_r = 0.989`.
    - `ht4` (4-ant headturn): `0/15 (-8.25 dB)` → **`15/15` CLEAN**, `0` dropped, **`-16.93 dB` (+8.68 dB)**, OSD `100/0`, worst `spat_r = 0.999`, `0.0%` snow tiles.
    - `hd2` (2-ant hardturn): `0/15 (-5.21 dB)` → **`13/15`** frames (`4/13` clean), **`-9.29 dB` (+4.08 dB)**, OSD `76/9`.
    - `hd4` (4-ant hardturn): `0/15 (-7.26 dB)` → **`15/15`** frames (`0` dropped, `10/15` clean), **`-14.39 dB` (+7.13 dB)**, OSD `97/1`, best `spat_r = 1.000`.
  - Real OTA 4-scenario replay (`test/ofdm_replay_eval.py` on `ota_r8_2ant_lin.iq`): **4/4 PASS** (`-21.20..-21.22 dB`, `cp_offset_anchor` `CP=+8(4)` `bad_vis=0`, `endurance_loop_ramp` `-19.50 dB` PASS).
  - Zero-VTX live streaming RT headroom: 4-ant **`ap_ovr=0`, `ap_avg=984 µs [dsp=978 ap=760]`, `max=995 µs`, `skips=0`, `restarts=0`**; 2-ant **`ap_ovr=0`, `ap_avg=653 µs [dsp=647 ap=606]`, `max=682 µs`, `skips=0`, `restarts=0`**.
  - Builds & unit checks: `hook/build_ap_ofdm.py --check --target all` PASS (`ap_ofdm.bin` `138,972 B`, `cp_ofdm.bin` `40,108 B`), `dsp/build_dsp.py --check` PASS, `test_ofdm_e2e` ALL PASS (6/6). Stock O4 restored cleanly.

## 2026-12-20 — Phase E2/E3: Live 4-ant HUD telemetry, per-port `MEASURE_RC`, factory `amt.bin` trims & analog DCOC audit

- **Observed on bench (first silicon run of `MEASURE_RC` & `CAL_DCOC`):**
  1. Initial `S2_AMT_LITE_MEASURE_RC(2, 0, 0)` returned saturated `rc0=31, rc1=31` (max 5-bit value, which would narrow the 33 MHz analog LPF by ~30% to `cap=0x99`).
  2. Initial 4-ant 8-bit `CAL_DCOC` had a false positive `valid=0x2` on random noise (`span >= 8` in Q4), while 2-ant 16-bit showed raw pre-digital-DCOC DC offset `before=[0,0,0,1]` LSB out of 32,768.
- **Root causes (confirmed from stock L1C SRAM `0x7301a918` / `0x7301cffa` & ITCM `0x7100e904`):**
  1. `hook/l1c/rfic.c:260` cleared bank-1 `0x54=0x00` in `rfic_cold_init()` and omitted stock `0x2918` (`0x7c01, 0x471f, 0x541f, 0x5627, 0x5800, 0x7c00`), leaving the RFIC reference/clock LDOs off during RC calibration (and polled with ~5 µs `nop` loop instead of stock `delay_us(10)`).
  2. Stock L1C leaves RFIC banks 5/6 `0x4e..0x51 = 0x08` during `AMT_TUNE` (verified via live `S2_USB_OP_RFIC_DUMP` on stock L1C); raw 16-bit pre-digital DC offset is already `<= 1 LSB`, and the `~11..16 Q4` mean in 4-ant 8-bit mode is the `-0.5 LSB` floor-truncation bias of `int16 >> 8` (already cancelled by DSP `OP_OFDM_UNPACK_4ANT`).
- **Fixes applied:**
  - `hook/l1c/rfic.c`, `hook/l1c/rxdfe.{h,c}`, `hook/l1c_ofdm.c`, `hook/s2/s2_l1c_amt_lite.h`, `view/s2_radio.c`: Enabled bank-1 `0x47/0x54=0x1f` + `0x5627/0x5800` + `delay_us(10)` in `s2_amt_lite_measure_rc()`, added per-port `rc_code_port[2]` + per-port LPF cap calculation, added read-only `/cali/sdr/nvram/amt.bin` Band 4 flatness trim loading (`+0x50 + 0x608 + ant*30` indexed from `5725 MHz`) via `S2_AMT_LITE_SET_RX_TRIM`, and raised `CAL_DCOC` noise guard to `span >= 32`.
  - `hook/s2/s2_usb_proto.h`, `hook/ap_ofdm.c`, `view/hud.{h,c}`, `view/view.c`: Multiplexed live per-antenna AGC gain, RMS, MRC share, active bit, and `clip_mask` into `s2_ofdm_sym_pkt.reserved` (`0x8..0xB` tag, 0 extra USB bytes, backward compatible with `reserved == 0`) to drive independent 4-antenna HUD bars (`R0/R1/A2/A3`) and clipping dimming.
- **Verification (real Goggles 3 silicon, zero external VTX):**
  - Live per-port `MEASURE_RC(both)`: **`rc0=19` (RFIC0, `cap=0x7b`), `rc1=16` (RFIC1, `cap=0x74` — exact match to stock 5917 MHz capture `0x7774`)**.
  - Factory `amt.bin` Band 4 trims @ 5917 MHz: **`[-2, +0, +0, +0]` steps** (+4 dB on ANT0).
  - Analog DCOC audit: `valid=0x0` (zero false positives, `0x08` preserved), 2-ant 16-bit `before=[0,0,1,0]`, 4-ant 8-bit `before=[7,10,14,13]` Q4.
  - Zero-VTX live streaming: 4-ant **`ap_ovr=0, ap_avg=984 µs [dsp=978 ap=770], max=996 µs, skips=0`**, `pkt_telem tagged=37088/37088`; 2-ant **`ap_ovr=0, ap_avg=662 µs [dsp=656 ap=618], max=689 µs, skips=0`**, `pkt_telem tagged=37088/37088`.
  - Unit & regression checks: `test_hud_4ant` PASS, `test_ofdm_e2e` ALL PASS (6/6), `ofdm_replay_eval.py` **4/4 PASS** (`-21.20..-21.22 dB`, `cp_offset_anchor CP=+8(4) bad_vis=0`), `build_ap_ofdm.py --check --target all` PASS (`ap_ofdm.bin` `139,464 B`, `cp_ofdm.bin` `40,108 B`), `dsp/build_dsp.py --check` PASS, `l1c_ofdm.bin` `21,008 / 65,536 B`. Stock O4 restored cleanly.
