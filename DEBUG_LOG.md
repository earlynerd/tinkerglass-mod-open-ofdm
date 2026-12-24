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

## 2026-12-21 — CP `cpw` stall (`bd6bf91`) & no-signal 4-ant AP overrun / false-lock fix

- **Observed on bench (`fpvdangy` Goggles 3 ground test on R5 5806 MHz, 20 s no-signal soak then quad 1–2 m away):**
  1. Channel estimation (`cpw`) regressed ~17× (`13 → 217 µs` 2-ant, `48 → 145 µs` 4-ant) after the 8-tap Wiener comb interpolator (`67d9f44`). Fixed in `bd6bf91` (`CP ~940 µs` no-signal vs `~2,280 µs`, `cpw 12–16 µs`).
  2. With `bd6bf91` + `7d250a6` R5 RF tuning, 20 s no-signal soak still overran the AP (`~45/2 s`, `RT ~70%`), triggering the tracking overrun guard; reproduced identically on our Goggles 3 (`G3SDADB`, 10 s live-eval @ 5806 MHz: `ap_ovr=221` = `44.2/2 s`, `RT=73.7%`, `cp=938 µs`, `first_k=7 lap_us=6030`, `restarts=6`).
- **Root causes:**
  1. `hook/s2/s2_auto_fe.h:1010` (`s2_auto_cp_acquire`) scanned `528` even offsets × `16` symbols (`8,448` pairs × up to 4 uncached 32-bit SHARERAM reads = `33,792` AXI reads = **`6.03 ms`** on Cortex-M7, 2.5× the `2.43 ms` RXDFE ring depth!) every `32` chunks (`40 ms` → `~45/2 s`) via `hook/ap_ofdm.c:3321`, without refreshing `last_bank_cyc` on miss (`acq_ok == 0`). With `7d250a6` R5 RFIC tuning raising R5 noise floor (`rms=3..7`), all 4 antennas stayed in `cp_mask`, turning every scan into a 6 ms ring-lap stall.
  2. Unweighted 16-symbol `s2_auto_cp_acquire` sum false-locked on brief 5.8 GHz Wi-Fi bursts on Ch 161 (`5806 MHz`) when one symbol dominated total energy (`restarts=1..6`, `h_rms` 4.5× above thermal floor).
  3. `S2_AGC_8B_RMS_MUL = 12` (`DEAD_HI = 37.5` LSB) allowed close-range 8-bit soft-clipping, and `s2_agc_ch_tick_peaks_dt` waited for `panic_streak`/`settle_hold` even under sustained rail saturation (`ov_hi >= 16`) when a close VTX powered on after a `+45 dB` no-signal soak.
- **Fixes applied:**
  - `hook/s2/s2_auto_fe.h`: Rewrote `s2_auto_cp_acquire()` as a 2-stage coarse-to-fine scan using 64-bit `LDRD` SHARERAM loads (`s2_auto_cp_sample_pair`): Stage 1 stride-8 × 8 syms (`1,056` pairs) + Stage 2 stride-2 `±8` samples × 16 syms (`384` pairs, 5.9× fewer pairs / ~12× fewer AXI transactions), with half-split (`h0`/`h1`) energy stationarity (`<=4×`), positive phase dot-product, and per-half coherence (`>= acq_thr/2`) to reject transient Wi-Fi/switching bursts; raised `S2_CP_COH_ACQ_Q10` to `350` (`420`/`480` for 2/1-ant); restored `S2_AGC_8B_RMS_MUL = 16` (`target ~17.5`, `DEAD_HI = 28` LSB) and added immediate rail-saturation escape (`ov_hi >= 16`) in `s2_agc_ch_tick_peaks_dt()`.
  - `hook/ap_ofdm.c`: Changed unlocked `fe.acq_cd` from `32u` to `64u` (`80 ms`), tracked `did_acq`, refreshed `last_bank_cyc` after acquire, and guarded `rd_samp` resync strictly to `ring_lapped || lag > ring_samps - 8192u` (preventing false sample-discard RT drops).
  - `test/ofdm_replay_eval.py`: Added `NoSignalScenario` + `DEFAULT_NOSIG_SUITE` (`nosig_4ant_soak` 20 s R5 `skip_ahead=1, catchup=1` and `nosig_4ant_noskip` 6 s R5 `skip_ahead=0, catchup=0`) enforcing `ap_ovr==0`, `rdrop==0`, `RT>=97%`, `max_proc<=1450 µs`, `restarts==0`.
- **Verification (DJI Goggles 3 `G3SDADB`, zero external VTX):**
  - Reproducible builds: `python hook/build_ap_ofdm.py --check` PASS (`ap_ofdm.bin` `158,928 / 163,840 B`, `cp_ofdm.bin` `46,848 / 65,536 B`).
  - Host tests: `test_ofdm_e2e.cpp` **8/8 PASS** (including `Edge -1dB/ant + Relock 4A`); synthetic `s2_auto_cp_acquire` test **5/5 PASS** (`0/20` noise+CW false locks, `+21 dB` 1-sym Wi-Fi burst rejected `coh=4`, `-1 dB/ant` 4-ant + CW locked exact offset `374/374`, `+20 dB` 4-ant `812/812`, `0 dB/ant` 2-ant 16-bit `158/158`).
  - Full on-goggles regression (`test/ofdm_replay_eval.py`, 6/6 scenarios **OVERALL: PASS**):
    - 4 IQ replay scenarios (`ota_r8_2ant_lin.iq`): `baseline_static` `-21.67 dB`, `thermal_ramp_clean` `-21.71 dB`, `cp_offset_anchor` `-21.68 dB` (`bad_vis=0`), `endurance_loop_ramp` `-16.76 dB` (`295/5` DL).
    - `nosig_4ant_soak` (20.0 s R5 4-ant): **`RT=99.7%`, `OVR=0`, `RDROP=0`, `AVG=981 µs`, `MAX=1,004 µs`, `CP=939 µs`, `SKIPS=0`, `RST=0`**.
    - `nosig_4ant_noskip` (6.0 s R5 4-ant, `skip_ahead=0, catchup=0`): **`RT=99.2%`, `OVR=0`, `RDROP=0`, `AVG=981 µs`, `MAX=1,001 µs`, `CP=938 µs`, `SKIPS=0`, `RST=0`**.
  - Restored Goggles 3 cleanly to `stock` O4 mode.

## 2026-12-22 — Flight-log post-drop relock death loop & no-signal NCO runaway fixes

- **Observed on flight logs (`D:\openofdm_flights_2026-12-22\earlynerd`, 4 flights `A_base`/`B_faster`/`C_watchdog`/`D_base_again`, Goggles 3 on R5 5806 MHz vs HDZero Goggle 2):**
  1. After brief video drops, the receiver entered a `6–28 s` stuck relock death loop even at strong `+2.2..+4.8 dB` signal: every 2-s log line showed `restarts=4` (exact 500 ms `max_low_cp`), `coh=136..144/1024` (off symbol boundary), `evm=-6..-8 dB`, `bad=99.5%`, `cp=146/2285us` (a 2.285 ms stall per restart), and `cfo_max ≈ -nco` (`+6..+8.2 kHz` vs `nco = -6..-8.2 kHz`, proving `s2_auto_cp_acquire()` DID lock the real VTX & CFO every 500 ms!).
  2. During `16–30 s` no-signal waits before quad power-on, DSP NCO drifted to **`-43.6 kHz` (`A_base`), `-78.9 kHz` (`B_faster`), `+31.3 kHz` (`C_watchdog`), `+75.9 kHz` (`D_base_again`)** (~1.2–3.0 full subcarriers), delaying initial power-on lock by up to 18 s (`D_base_again`).
- **Root causes (all confirmed present in `87dfa7f`):**
  1. `hook/ap_ofdm.c:1243` (`s2_demod_drain` called from `s2_demod_restart` right AFTER `s2_auto_cp_acquire` sets `rd_samp` to the exact `mod-1056` boundary): passed `allow_sync_wait = 1` to `s2_demod_ap_process_bank`, causing up to `1.84–2.28 ms` synchronous wait on CP to finish a weight build that `s2_demod_reset_weights_state()` immediately discarded. Combined with RXDFE DMA advance, `lag` crossed `ring_samps - 2048` (`63,488`) or wrapped (`65,536 % 1056 = 64 > CP=32`), causing `hook/ap_ofdm.c:3346` to overwrite `rd_samp` with an unaligned DMA offset (`32/1056 = 3.0%` random chance of landing inside CP → ~16.5 s expected escape time, matching the 6–28 s flight logs).
  2. `hook/s2/s2_auto_fe.h:1174` (`s2_auto_cp_acquire`): checked `lag < (ring_mask >> 1)` (`32,767`) before advancing `locked` by multiples of `1056`. Because `fe_base` is `18 * 1056 = 19,008` samples behind `wr_s_fe`, any acquire taking `>510 µs` (`>13,760` samples) yielded `lag >= 32,768` and silently skipped catch-up, leaving `rd_samp` `~1.25 ms` behind `wr_now` before `s2_demod_restart()` even started.
  3. `hook/cp_ofdm.c:714-845` & `hook/s2/s2_cp_mrc.h:551-1230`: `cp_mrc_poll_ingest()` set `g_mrc_abort_build = 1` on `S2_CP_MRC_REQ_RESET` / `SHIFT_REF` / `FLUSH_RING`, but `s2_cp_mrc_engine_build_weights()` / `s2_cp_mrc_fit_carriers()` ignored `poll_cb` return values and kept running for the full ~1.84 ms on zeroed/stale state before checking `g_mrc_abort_build` at the end.
  4. `hook/ap_ofdm.c:3227`: closed-loop DSP NCO integrated `g_ofdm_dem.cfo_hz` whenever `locked && bad_streak == 0 && sym_in >= 32` without requiring `good_k >= 4` or `fe.cp_coh_q10 >= cp_lock_thr`, so isolated noise `good=1` hits walked NCO up to `±78.9 kHz`.
- **Fixes applied:**
  - `hook/s2/s2_cp_mrc.h` + `hook/cp_ofdm.c`: Changed `s2_cp_mrc_poll_fn` and `s2_cp_mrc_fit_carriers()` to return `int`; `cp_mrc_poll_ingest()` returns `(int)g_mrc_abort_build` and every `poll_cb` checkpoint inside `s2_cp_mrc_engine_build_weights()` / `s2_cp_mrc_fit_carriers()` returns immediately (<30 µs abort), plus `cp_mrc_service()` re-checks abort before publishing `w_gen`.
  - `hook/s2/s2_auto_fe.h`: Widened `s2_auto_cp_acquire()` `mod-1056` catch-up window from `lag < (ring_mask >> 1)` to `lag < (ring_mask + 1u) - 2048u`.
  - `hook/ap_ofdm.c`: Changed `s2_demod_drain()` to pass `allow_sync_wait = 0`; gated closed-loop DSP NCO updates on `good_k >= 4u && (!do_auto_fe || fe.cp_coh_q10 >= cp_lock_thr)`; on full `s2_auto_cp_acquire()` relock, always force fresh `detect_shift` (`keep = 0`, `kp.verified = kp.pending = 0`), track `dt_us = (cm7_cycles() - t_acq_done) / 416u` to preserve exact `mod-1056` boundary or immediately re-arm acquire (`relock_cd = 0, fe.acq_cd = 0, low_cp_chunks = 400`) if a catastrophic wrap ever occurs, and tightened `relock_cd` from `200u` (`250 ms`) to `120u` (`150 ms`).
  - `test/ofdm_replay_eval.py`: Added `nco=` telemetry parsing and `max_abs_nco_hz = 1000` assertion to `NoSignalScenario` to catch no-signal NCO runaway.
- **Verification (DJI Goggles 3 `G3SDADB`, zero external VTX):**
  - Reproducible builds: `python hook/build_ap_ofdm.py --check` PASS (`ap_ofdm.bin` `159,004 / 163,840 B`, `cp_ofdm.bin` `47,336 / 65,536 B`).
  - Host unit test (`test_relock_fixes.c`): PASS (`full_polls=90`, immediate abort on poll `2` and inside `s2_cp_mrc_fit_carriers` on poll `6` with `weights_valid=0`, exact `mod-1056` lag advance verified across `lag in [4*1056+1..63487]`).
  - Full on-goggles regression (`test/ofdm_replay_eval.py`, 6/6 scenarios **OVERALL: PASS**):
    - 4 IQ replay scenarios (`ota_r8_2ant_lin.iq`): `baseline_static` `-21.67 dB`, `thermal_ramp_clean` `-21.71 dB`, `cp_offset_anchor` `-21.68 dB` (`bad_vis=0`, `CP=+6(3)`), `endurance_loop_ramp` `-16.76 dB` (`295/5` DL, `NCO_ERR=-50 Hz`).
    - `nosig_4ant_soak` (20.0 s R5 4-ant): **`RT=99.7%`, `OVR=0`, `RDROP=0`, `AVG=981 µs`, `MAX=1,003 µs`, `CP=954 µs`, `NCO_HZ=+0`, `SKIPS=0`, `RST=0`**.

## 2026-12-23 — Sparrow2 RXDFE +12 dB 4-ant hardware shift (`d[34][19:16]=2`), `CAL_DCOC` noise guard & ACQ NCO-drift fix

- **Observed on flight log & bench silicon verification:**
  1. 4-ant 8-bit `DUMP_DMA` (`0x30`, `d[34][19:16]=0`) shifted post-resampler 14-bit samples right by 6 bits (`x_14 >> 6`), crushing the `+45 dB` room noise floor to `rms = 1.7–2.1 LSB` (`-95..-105 dBm` HUD vs `-83..-87 dBm` 2-ant) and forcing `S2_AGC_8B_RMS_MUL = 16` to drive the RFIC +12 dB hotter than 2-ant (`1,120` vs `280` LSB).
  2. After enabling `d[34][19:16] = 2` (+12 dB saturating hardware left-shift, `net x_14 >> 4`), initial live Goggles 3 testing at `5917 MHz --gain 45 --ant4` caught two latent bugs exposed by the 4× higher 8-bit noise floor (`rms = 7–10 LSB`):
     - `s2_amt_lite_cal_dcoc` (`hook/l1c/rfic.c:820`, 256-sample avg, `span >= 32` Q4) false-triggered on `+45 dB` thermal noise (`valid=0xf`, `after=[26,80,33,43]`), perturbing RFIC bank 6 `0x4e..0x51` on A1 into `rms=83, pk=128`.
     - `nosig_4ant_soak` drifted NCO by `+1,331 Hz` (`-92000 -> -90669 Hz`) with `restarts=0`: failed `s2_auto_cp_acquire()` scans (`fe.state == 1`) wrote their max-of-528-offsets noise peak (`~250/1024 >= cp_lock_thr=240`) into `fe.cp_coh_q10`, passing `hook/ap_ofdm.c:3274` without checking `fe.state == 2u`.
- **Fixes applied:**
  - `hook/l1c/rxdfe.c`: Replaced verbatim `k_desc_template` with clean-room symbolic fields (documented in `docs/SPARROW2_RXDFE.md`), renamed `RXDFE_D6_ENABLE_CORE` → `RXDFE_D6_BYPASS_WINRAM`, enabled `RXDFE_D34_GAIN_SH(2u)` (+12 dB) in 3/4-ant 8-bit mode (`0u` in 1/2-ant 16-bit mode), and increased `s2_amt_lite_rxdfe_measure_dc()` averaging from `256` to `1024` samples.
  - `hook/l1c/rfic.c`: Added full 68-register `rfic_init_iomux()` (`0x400050d0..0x400051dc`); raised `CAL_DCOC` sensitivity guard to `span >= 128` (>22σ above `+45 dB` floor) with per-antenna rollback to `0x08` if residual DC does not strictly decrease.
  - `hook/ap_ofdm.c`: Gated closed-loop DSP NCO updates on `fe.state == 2u && fe.cp_coh_q10 >= cp_lock_thr`.
  - `hook/s2/s2_auto_fe.h`: Updated comments documenting `d[34][19:16] = 2` 1:1 alignment with `S2_AGC_8B_RMS_MUL = 16u`.
- **Verification (DJI Goggles 3 `G3SDADB`, zero external VTX):**
  - Reproducible builds: `hook/build_ap_ofdm.py --check --target all` PASS (`ap_ofdm.bin` `162,164 B`, `cp_ofdm.bin` `47,824 B`), `l1c_ofdm.bin` `25,164 / 65,536 B` (0 warnings).
  - Live `5917 MHz +45 dB` parity: 2-ant `A2=-87dBm(rms=146) A3=-83dBm(rms=224)`; 4-ant `A0=-85dBm(rms=10) A1=-88dBm(rms=7) A2=-85dBm(rms=9) A3=-85dBm(rms=10)`, `clip=0x0`, `CAL_DCOC valid=0x0`, `ap_ovr=0`, `ap_avg=872 µs`, `max=1,009 µs`, `nco=-92000 Hz`, `restarts=0`.
  - Full `test/ofdm_replay_eval.py` (**7/7 OVERALL: PASS**): 5/5 IQ replay scenarios (`-21.68..-21.72 dB`, `0` bad_vis), `nosig_4ant_soak` (20 s R5: **`RT=99.7%`, `OVR=0`, `RDROP=0`, `AVG=868 µs`, `MAX=1,013 µs`, `NCO_HZ=-92000`, `SKIPS=0`, `RST=0`**), `nosig_4ant_noskip` (6 s: **`RT=99.1%`, `OVR=0`, `NCO_HZ=-92000`, `RST=0`**). Stock O4 restored cleanly.
    - `nosig_4ant_noskip` (6.0 s R5 4-ant, `skip_ahead=0, catchup=0`): **`RT=99.2%`, `OVR=0`, `RDROP=0`, `AVG=981 µs`, `MAX=1,003 µs`, `CP=958 µs`, `NCO_HZ=+0`, `SKIPS=0`, `RST=0`**.
  - Restored Goggles 3 cleanly to `stock` O4 mode.

## 2026-12-24 — Door 2 (`0x52110000`) latchup (`+0x1c=0x08`) after repeated stop/start cycles

- **Observation:** During live Goggles 3 testing of the Door 2 4-ant planar 16-bit backport, after 8 successful `live-eval` stop/start runs (`4s`, `2s`, and 6 fixed-gain runs), Door 2 stopped advancing (`0x521100e4` frozen at `0x1a845890`, `0x5211001c=0x08`, `0x52110020=0`, `0x521100d0=0`), causing `CAL_DCOC` timeout and `DEMOD_STREAM start failed st=0xe0000008`, while `OFDM_NO_DOOR2=1` (`DUMP_DMA`) still functioned immediately.
- **Root cause:** `hook/l1c/rxdfe.c:623-639` (`s2_amt_lite_rxdfe_stop()`) called `door2_stop()` (`+0xd0=0, +0x24=0, +0xd8=1, +0xdc=1`) *before* disabling (`lane+0xa0=0`) and hardware-resetting (`MDM_RST+0xf0=0x1e`) the 4 RXDFE lanes, cutting Door 2 off while RXDFE was still streaming 432 MB/s bursts into it. When that race landed mid-burst, Door 2 latched error bit `+0x1c=0x08` across subsequent re-arms.
- **Fix:** Reordered `s2_amt_lite_rxdfe_stop()` in `hook/l1c/rxdfe.c` to halt all 4 RXDFE lanes (`lane+0xa0=0`) and pulse RXDFE/DUMP_DMA resets (`MDM_RST+0xf0/+0xf4=0x1e`, `+0x120/+0x124=3`) first, then execute `door2_stop()` and W1C `DOOR2+0x18=0x0f`. Verified 12/12 consecutive stop/start cycles (`+45..-33 dB`), `Door 2 <-> 8-bit <-> 2-ant` mode switches, and a 10 s 4-ant Door 2 soak (`ap_ovr=0`, `rdrop=0`, `ap_avg=1170 us`, `max=1181 us`).
- **Class:** dma-stop-order-race
- **Recently-touched?** yes
