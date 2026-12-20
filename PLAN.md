# OpenOFDM Development Plan (`open_ofdm`)

This document is the **active canonical roadmap** for OpenOFDM (`earlynerd/tinkerglass-mod-open-ofdm`), covering Sparrow2 firmware (`hook/`), clean-room CEVA-XC DSP kernels (`dsp/`), and the Goggles 3 host viewer/UI/DVR (`view/`, `entry.c`, `record.c`).

- **Scope boundary:** Strictly volatile RAM-only, receive-only in normal operation (no over-the-air TX; internal TX paths remain unused today, though gated internal TX loopback / self-calibration such as RX IQMC is permitted if needed), and 100% clean-room source (zero proprietary third-party firmware binaries, keys, or artwork).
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

#### D0.1 — Record 2-Antenna VLIW Silicon Headroom Budget *(PASSED `2026-12-19`)*
- **Hardware verification (`dsp_pll=0x8524203f`, VLIW `assets/dsp_rpc.bin`, hard-float `assets/ap_ofdm.bin`):**
  - `open_ofdm_view dsp-test`: `noop = 0.34 µs`, `fft1024 = 3.44 µs`, `sfdr = 67.8 dB` (`PASS`).
  - **Unmasked pure-DSP individual silicon timings (avg of 50 via `OP_EXEC_BATCH`):**
    - `OP_OFDM_FFT1024_2ANT`: **`5.55 µs`** net | `OP_OFDM_ROT_SLICE`: **`2.92 µs`** | `OP_OFDM_NCO_MIX_2ANT`: **`0.92 µs`** | `OP_OFDM_MRC_COMBINE`: **`0.62 µs`**
    - `OP_OFDM_GATHER` (64 / 68 / 152 bins): **`0.46 / 0.46 / 0.77 µs`** | `OP_VSHL3_16` / `OP_CMUL_CONJ`: **`0.46 µs`**
    - `OP_DDMA_IN` `33,792 B` (4-sym 2-ant 16b / 4-ant 8b): **`15.08 µs`** (~2.24 GB/s) | `67,584 B` (4-sym 4-ant 16b): **`29.85 µs`** (~2.26 GB/s) | `8,192 B` (W0+W1): **`3.89 µs`** | `1,408 B` (batch): **`0.78 µs`**
    - `OP_DDMA_OUT` `5,120 B` (GPRE) / `1,280 B` (GPST) / `448 B` (nib): **`1.75 / 0.62 / 0.31 µs`**
  - **Full 4-symbol steady-state `OP_EXEC_BATCH` (×8 = 32-symbol budget `1,251.6 µs`):**
    - **2-ant steady (`fast64`, NCO OFF / ON):** **`529.8 µs`** (`42.3%` RT, `721.8 µs` headroom) / **`562.8 µs`** (`45.0%` RT, **`688.7 µs` headroom**) — **PASSES `<= 600 µs` (`>= 650 µs` headroom) gate!**
    - **2-ant worst bank (`full152`, NCO ON, `+8 KiB` W DDMA):** **`610.0 µs`** (`48.7%` RT).
    - **4-ant silicon proxy (`2×` NCO/FFT/gather/MRC2, `1×` ROT_SLICE):** **`845.5 µs`** (`67.6%` RT, `406.1 µs` headroom) at 8-bit/ant (`33.8 KiB` raw); **`1,065.5 µs`** (`85.1%` RT, `186.1 µs` headroom) at 16-bit/ant worst-case (`67.6 KiB` raw + `16 KiB` W DDMA).
  - **Live `demod-stream` overlap finding (key input for D0.3):** A 10-min live 2-ant session (`chunks=491,492`) ran with `ap_ovr=0`, `ap_avg=908 µs` (`72.5%` RT), reported `[dsp=902 ap=866]` (`max=2,553 µs`), and locked `demod-batch` measured `ap32=741–766 µs` steady (`1,082 µs` on weight-rebuild banks). Because `ap_ofdm.c` runs `s2_demod_ap_process_bank()` *inside* the `td0..dsp_wait` bracket, reported `dsp` equals `max(DSP, AP)` — proving **CEVA-XC DSP (`530–563 µs`) is already completely hidden behind AP (`741–866 µs`)**, making AP (Stage D0.3) the primary compute bottleneck when scaling to 4 antennas.

#### D0.2 — 4-Antenna (`0x0f`) RXDFE `27.000 MS/s` Capture, Packing & Dynamic-Range Evaluation *(PASSED `2026-12-19` on Live 5.8 GHz VTX in `l1c_ofdm.bin`)*
- **Hardware findings (live Goggles 3 silicon on updated clean-room `hook/l1c_ofdm.c` / `hook/l1c/rfic.c` / `hook/l1c/rxdfe.c`):**
  1. **Native `27.000 MS/s` 4-antenna (`0x0f`) works directly in clean-room `l1c_ofdm.bin`** — no stock `l1c.img` patches or 30.72→27 MS/s resampling needed:
     - **RFIC Port 0 (`0x52008800`)** drives `ANT0 + ANT1`, **RFIC Port 1 (`0x52009000`)** drives `ANT2 + ANT3` (identical RFIC die, both lock to `5917.5 MHz` with `0x316489cb`).
     - **External 5.8 GHz FEM RX LNA GPIOs** (verified from live stock O4 4-ant timed buffer `0x5200e04c..50`): Bank 1 (`0x5200c814`) = `0xd8` (`ANT0=0x10`, `ANT1=0x80`, `ANT2=0x08`, `ANT3=0x40`), Bank 2 (`0x5200c818`) = `0x03` (`ANT0/1=0x02`, `ANT2/3=0x01`).
     - **RXDFE Lanes 0–3** (`0x52041000..0x52044000`) use identical 40-word descriptors and `(ant_mask << 18)` sequencer start mask.
  2. **Hardware 4×8-bit packing (`8 B/sample` = `216.0 MB/s`, identical DMA footprint to 2-ant 16-bit):**
     - Selected directly via RXDFE descriptor word `d[39]` low byte: **`0x31`/`0x39`** = post-ChFIR 16-bit mode (1–2 ants), **`0x30`/`0x34`/`0x38`/`0x3c`** = post-ChFIR 8-bit packed mode (`{I0, Q0, I1, Q1, I2, Q2, I3, Q3}` as signed `int8_t` = `int16 >> 4`).
     - Measured on-chip DMA rate: **`216.02 MB/s`** (`2-ant 0x0c`) and **`215.11 MB/s`** (`4-ant 0x0f`, `20` wraps / `50 ms`, `0.006%` consecutive duplicate records at `+45 dB`).
  3. **Per-chain isolation, symmetry & HW DCOC:**
     - Solo `+45 dB` gain isolation confirmed exact 1-to-1 mapping (`A0..A3` → bytes `0..1, 2..3, 4..5, 6..7`).
     - All 4 chains at `+45 dB` thermal noise are symmetric within `±2 dB` (`A0=3.29, A1=2.55, A2=4.01, A3=2.66` LSB, `pk=7..9`) with identical `dc = -0.5` LSB truncation bias (HW DCOC active across all 4 lanes).
  4. **Live 5.8 GHz OpenOFDM VTX 4-antenna capture (`5917 MHz`, `gain=+43 dB`, `262,144 B` = `31` OFDM symbols, `0.000%` clipping):**
     - All 4 chains locked to the **exact same symbol offset (`sym_off = 637`)** and CFO (`+11.2–11.4 kHz` with `reference_trim=0`): `ANT0` (`rms=10.36`, `CP_coh=0.856`), `ANT1` (`rms=11.96`, `CP_coh=0.770`), `ANT2` (`rms=6.56`, `CP_coh=0.804`), `ANT3` (`rms=24.08`, `CP_coh=0.689`).
     - **Exact `0`-sample inter-chain skew across ALL 6 pairs and BOTH RFIC chips (`RFIC0` ↔ `RFIC1`):** `best_lag = 0` on all 6 pairs (`|r(0)| = 0.663..0.877`, e.g. `ANT1↔ANT2 = 0.8769`, `ANT0↔ANT3 = 0.8521`).
  5. **8-bit vs 16-bit 4-ant MRC EVM delta (1024-pt 889-carrier 16-QAM OFDM sim, 6 dB inter-antenna spread):**
     - At AGC target RMS `24–32` LSB in 8-bit (`0.000%` clipping): **`+0.03 dB`** at `-19.1 dB` EVM, **`+0.07–0.13 dB`** at `-24.1 dB` EVM, **`+0.19–0.37 dB`** at `-29.0 dB` EVM — easily passing `<= 0.5 dB`!

#### D0.3 — AP (416 MHz M7) 4-Antenna Tracking/Weight Budget & CEVA-XC DMEM Map
- **Unknown:** Hard-float AP took `~830 µs / 1,251.6 µs` for 2-antenna tracking/weight updates in Phase C; doubling comb-pilot channel estimation and MRC weight updates to 4 antennas could exceed AP's budget even while CEVA-XC has plenty of headroom. Also verify the 4-antenna double-buffered DMEM map (`Y0..Y3`, `W0..W3`, raw/scratch) inside CEVA-XC's `~380 KiB` usable DMEM (`0x20000..0x7EFFF`).
- **Experiment:** Measure AP cycles for 4-chain incremental weight updates + pilot tracking (`hook/s2/s2_ofdm_demod.h`) and validate the 4-ant DMEM memory map in `CevaSim`.
- **Exit gate & decision rule:**
  - If AP `ap <= 1,000 µs` (`<= 80%` RT): keep 4-chain tracking on AP.
  - If AP `ap > 1,000 µs` *(expected from D0.1: 2-ant AP is already `741–866 µs`)*: split work cleanly across Sparrow2's processors (mirroring O4's division of labor: CEVA-XC DSP for vector PHY, **idle 624 MHz CP Cortex-M7** for 4-chain comb-pilot estimation / MRC weight synthesis, and AP for USB 3.0 + AGC/control) — or offload comb-pilot accumulation to a small CEVA-XC VLIW kernel. Note: CP (`cp_ofdm.bin`) can run alongside both stock L1C and `--l1c-lite`.

#### D0.4 — Comb-Pilot Viterbi Sign Unwrapping (`unwrap_pilots`) & Gap Guard (`MOVE_MAX`) Evaluation
- **Unknown:** `fpvdangy`'s 2-state Viterbi comb-pilot unwrapper and `MOVE_MAX = 6.0` timing-jump rejection fixed real-world multipath notch 180° flips and post-gap lock-offs on its host decoder. Does Phase C (`hook/s2/s2_ofdm_demod.h`) show measurable EVM / stretch improvement from adopting them?
- **Experiment:** Replay multipath/fade OTA captures through Phase C offline/replay with and without Viterbi comb unwrapping and `MOVE_MAX` gating; compare EVM, `snow_tile`, and relock latency.
- **Exit gate:** Document the measured delta and decide whether to include Viterbi comb unwrapping in Stage D1's 4-ant weight estimator.

#### D0.5 — Systematic Mapping of RXDFE Descriptor (`k_desc_template[0..39]`) & Factory Cal (`rf_nvram.bin`)
- **Rationale:** Discovering that `d[39]`'s low byte is actually the hardware dump-mux / 8-bit vs 16-bit packing control (`0x30/0x34/0x38/0x3c` vs `0x31/0x39`) proved that the remaining ~34 opaque words in `hook/l1c/rxdfe.c` (`k_desc_template[0..39]`) hold first-class hardware levers, not low-priority boilerplate.
- **Scope:** Map the remaining RXDFE descriptor words—specifically pre-`int8` digital scaling/right-shift (critical for `int8` SQNR and clipping margin), IQMC & 4-tap fractional-delay filter taps, digital AGC/clipper/notch controls, and native per-lane 16-bit output DMA fields—alongside `rf_nvram.bin` (`0x73002800`: factory XO `reference_trim` and per-chain/per-frequency RX gain trims).
- **Exit gate:** Documented field map for `k_desc_template[0..39]` and `rf_nvram.bin` offsets ready to feed directly into Stage D1 (`int8` scaling/alignment) and Stage E2 (`l1c_ofdm.bin` calibration & FEM LNA bypass).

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

## 3. Phase E — Standalone `l1c_ofdm.bin` Convergence, RF Calibration, Front-End Hardening & Release

### E1 — Standalone 4-Antenna `l1c_ofdm.bin` Bring-Up & Default Promotion
- Extend `hook/l1c_ofdm.c` + `hook/l1c/{rfic.c,rxdfe.c}` (`--l1c-lite`) to all 4 chains (`ANT0..3`, `0x0f`: RFIC Port 0 + Port 1, FEM `0xd8`/`0x03`, ADCs `0..3`, RXDFE lanes `0..3`) at native `27.000 MS/s` (plus `17.000 MS/s` narrowband), eliminating stock `l1c.img` ~16 s `mod=0x250` halts and removing the stock L1C runtime dependency.
- Promote `l1c_ofdm.bin` to default once 60+ s live 4-ant OTA passes.

### E2 — RF Calibration & Front-End Hardening (Real Hardware & Cross-Unit Fixes)
- **Full RXDFE descriptor (`k_desc_template[0..39]`) & factory `rf_nvram.bin` (`0x73002800`) integration (from D0.5):** Replace opaque snapshot constants in `hook/l1c/rxdfe.c` with named fields (including pre-`int8` digital scaling/shift, IQMC/delay taps, digital clippers/notches, and native per-lane 16-bit RXDMA fallback), and load factory XO/crystal `reference_trim` (eliminating ±30–80 kHz unit-to-unit LO offset at 5.8 GHz) plus per-antenna/per-frequency RX gain flatness offsets across 5.47–5.97 GHz.
- **External 5.8 GHz FEM LNA bypass (`0x5200c818` bits `0x14`):** Switch external FEMs into LNA bypass per chain when AGC hits the `-15 dB` RFIC gain floor with high RMS/clipping — directly fixing close-range VTX saturation/video dropouts while preserving weak-signal noise figure.
- **Per-port RFIC RC calibration (`MEASURE_RC`):** Replace the hardcoded `reference_trim=0, rc_code=16` placeholder in `view/s2_radio.c` with live `s2_amt_lite_measure_rc(0)` and `s2_amt_lite_measure_rc(1)` (storing independent `rc_code` per RFIC port in `s2_amt_lite_mailbox`) so each chip's 33 MHz analog LPF cutoff is accurately trimmed.
- **Analog RFIC DCOC (pre-ADC DC offset trim):** Map and run per-chain RFIC TIA/mixer analog DC offset calibration (replacing static defaults in `rfic_cold_init`) so high-gain analog DC offset does not eat ADC / `int8` headroom or drive LO/DC spurs before digital RXDFE DCOC runs.
- **Internal TX→RX loopback self-calibration (IQMC + 4-tap fractional delay):** Permitted under the updated scope boundary (`DECISIONS.md`) — map and implement gated internal loopback calibration (matching stock `msg 0xc492` / `L1C_CAL_RESULT`, zero over-the-air TX) to calibrate per-chain I/Q imbalance and align 4-antenna fractional path delays (`±0.025` samples).
- **AFE ADC & thermal audit:** Verify AFE ADC dynamic calibration and VCO/gain thermal stability over long soak.

### E3 — Multi-Mode Validation, Build Cleanup & Release
- Validate narrowband `540p60` (`17.000 MS/s`), `540p90`, and `1080p30` live on physical VTXs.
- Remove the temporary `hook/build_ap_ofdm.py` / prebuilt `assets/ap_ofdm.bin` bridge once tinkerglass `build.images` supports `-mfloat-abi=hard`.
- Polish 4-antenna HUD bars, Raceband/Lowband auto-scan, and reproducible release packaging.
