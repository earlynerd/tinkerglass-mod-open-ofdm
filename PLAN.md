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
   -> Sparrow2 AP + CP      (AP: USB 3.0, AGC/clip exclusion, continual pilots, slip/NCO; CP: async 4-ant Viterbi comb/MRC weights)
   ======== USB 3.0 (12.27 MB/s packed 4-bit cells + MSP OSD + 4-ant telemetry) ========
   -> E3T Host (open_ofdm_view): NEON row-streaming IDCT + 16:9 upscale + 100 Hz beam-racing VIDEO0 + OSD + goggles DVR
   (* Both AP and CP are 416 MHz Cortex-M7 cores with FPv5-SP FPU and WB-WA D-Cache on 0x73310000; CP runs under both stock L1C and --l1c-lite.)
```

### Stage D0 — Evaluate & Resolve Unknowns (Pre-Flight Gates) *(ALL PASSED `2026-12-19`)*

All five pre-flight hardware/compute gates (D0.1–D0.5) are resolved and verified on live Goggles 3 silicon and real OTA captures, locking the Stage D1 implementation design.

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

#### D0.3 — AP (416 MHz M7) vs CP (416 MHz M7) Work Split & CEVA-XC DMEM Map *(PASSED `2026-12-19`)*
- **Live silicon clock & hardware audit (`open_ofdm_view load-s2` + `d03_cp_clk` on Goggles 3):**
  - **AP DWT clock:** **`416.06 MHz`** (Cortex-M7, FPv5-SP hard-float, WB-WA L1 D-Cache on `0x73310000` 64 KiB).
  - **CP DWT clock:** **`416.13 MHz`** (identical 416.0 MHz Cortex-M7 — *not* 624 MHz as previously estimated; FPv5-SP enabled in `s2_crt0.h`, **`440 KiB` ITCM** @ `0x70000000`, **`440 KiB` DTCM** @ `0x70200000`, supports identical WB-WA L1 D-Cache on `0x73310000`).
  - **100% idle during streaming:** Under `load-s2`, CP sits idle polling `cm7_delay_cycles(4000)`; under `--l1c-lite`, `start_s2_lite()` leaves CP in reset (staging `cp_ofdm.bin` at `0x70000000` is a single `stage_ram_bin()` call, and `cp_ofdm` can check `s2_amt_lite_active()` to skip stock L1C IPC).
- **Decision (O4-style 4-processor work split — triggered by D0.1's AP bottleneck finding):**
  - Phase C 2-ant AP already consumes `741–866 µs` steady (`1,082 µs` on weight-rebuild chunks, ~`330 µs`/rebuild). Adding 4-ant comb accumulation (`+120–180 µs`) and 4-ant weight synthesis (`~660 µs`/rebuild) on AP alone would reach **`~1,200–1,450 µs` (`> 1,251.6 µs` RT budget)**.
  - **Adopted split (zero-lock, single-writer cache ownership across 4 cores):**
    - **L1C (`l1c_ofdm.bin`):** RFIC0+1 (`ANT0..3`), FEM, ADCs `0..3`, 27 MS/s RXDFE 4×8-bit ring (`216 MB/s`), atomic NCO & gain latches.
    - **CEVA-XC DSP (`dsp_rpc.bin`, 780 MHz):** `DDMA_IN(33.8 KiB)` → `UNPACK_4ANT` → `2× NCO_MIX_2ANT` → `2× FFT1024_2ANT` → `4× GATHER(GPRE)` → `MRC4_COMBINE` → `GATHER(GPST)` → `ROT_SLICE` → `DDMA_OUT` (**`~850–890 µs` / 32 syms, `68–71%` RT**, `~360–400 µs` headroom).
    - **AP (`ap_ofdm.bin`, 416 MHz M7):** RXDMA ring pacing, DSP `OP_EXEC_BATCH` kick, fast continual-pilot tracking (`24` pilots × 4 ants → `c, g, good, slip`), antenna-count-independent `prep_slice_dg` (`68` bins), 4-chain AGC + NCO loop, USB 3.0 TX (`12.27 MB/s`) (**`~540–580 µs` / 32 syms, `43–46%` RT**, `~670 µs` headroom).
    - **CP (`cp_ofdm.bin`, 416 MHz M7, FPv5-SP + D-Cache):** Dedicated async 4-ant channel estimator & MRC weight engine — reads `GPRE(b)` (read-only cache invalidate), accumulates `sq[4][32][28]` + `sx[3][32][28]` + `noise[4]` (`~80–110 µs` / 32 syms), runs 4-ant channel estimation + clipping-aware MRC synthesis into double-buffered `W_BUF[0..1]` (`16 KiB` WB-WA, `dcache_clean`, **`~620–660 µs`/rebuild**, `~55%` CP load at 32-sym refresh, **zero AP/DSP stall**), and publishes atomic `(w_gen, w_slot)` in uncached CP DTCM (`0x70200100`).
- **Validated 4-Antenna Double-Buffered Memory Maps (zero overlap, 64 B / 4 KiB aligned):**
  - **CEVA-XC DMEM (`0x20000..0x7EFFF` = `380 KiB` usable; FFT tables end at `0x1C440`, `SP=0x7EFFC`):**
    - `0x20000..0x23FFF` (`16 KiB`): `W0..W3` | `0x24000..0x25FFF` (`8 KiB`): `ROTSCR` | `0x26000..0x29FFF` (`16 KiB`): shared `FFT2ANT_SCR`
    - `0x2A000..0x2BFFF` (`8 KiB`): `GTBLS` (`2 KiB`) + `BATCH` (`2 KiB`, up to 64 cmds) + params (`4 KiB`) | `0x2C000..0x2DFFF` (`8 KiB`): `SLIP_RAMP[0..1]`
    - `0x2E000..0x31FFF` (`16 KiB`): 1-sym `UNPACK_PAIR01` (`8 KiB`) + `UNPACK_PAIR23` (`8 KiB`) | `0x32000..0x3BFFF` (`40 KiB`): shared `RAW` (`33,792 B` 4×8-bit)
    - `0x3C000..0x4BFFF` (`64 KiB`): `Y_BOOT` (4 syms × 4 ants for cold-start; steady-state consumes per-sym into `BANK_Z`)
    - `0x4C000..0x53FFF` (`32 KiB`): **Bank 0** (`Z=16K, GPRE=10K, GPST=2K, NIB=2K`) | `0x54000..0x5BFFF` (`32 KiB`): **Bank 1** (`32 KiB`)
    - `0x5C000..0x7EFFF`: **`140 KiB` FREE** (`240 KiB` used / `380 KiB` usable).
  - **SHARERAM WB-WA cacheable window (`0x73310000..0x7331FFFF`, `64 KiB` shared by AP + CP):** `GPRE[0..1]` (`20 KiB`) + `GPST[0..1]` (`4 KiB`) + `NIB[0..1]` (`4 KiB`) + `W_BUF[0..1]` (`32 KiB`) = **`60 KiB <= 64 KiB`** (strict single-writer per buffer, zero cache ping-pong).

#### D0.4 — Comb-Pilot Viterbi Sign Unwrapping (`unwrap_pilots`) & Gap Guard (`MOVE_MAX`) Evaluation *(PASSED `2026-12-19` — ADOPT BOTH)*
- **A/B benchmark (`scratch/d04_viterbi_eval.cpp` against real `hook/s2/s2_ofdm_demod.h`):**
  1. **2-state Viterbi `unwrap_pilots` + `mean_turn` (anchored to `pref[a] * OFDM_PILOT_SIGNS` — zero extra per-symbol accumulation!) vs Phase C greedy chain (`+ XSIGN`):**
     - **Real Goggles 3 OTA (`ota_r8_2ant.iq`, 2,066 syms, closed-loop CFO):**
       - 1-ant: EVM **`-15.02 → -16.53 dB` (`-1.50 dB`)**, `badEVM 63 → 36`, `osd 1/1 → 2/0`.
       - 2-ant: EVM **`-15.26 → -16.14 dB` (`-0.89 dB`, per-ant Viterbi)** / `-15.66 dB` (`-0.41 dB`, joint XS+Viterbi), `badEVM 33 → 27`, `osd 1/0 → 2/0`.
     - **Real Goggles 3 OTA (`ota_r8_2ant_lin.iq`, 2,066 syms, closed-loop CFO):**
       - 1-ant: EVM **`-17.02 → -17.36 dB` (`-0.34 dB`)**, `badEVM 31 → 20`, `osd 2/1 → 4/0`.
       - 2-ant: EVM **`-15.24 → -15.48 dB` (per-ant) / `-16.16 dB` (`-0.92 dB`, joint XS+Viterbi)**, decoded frames **`2 → 3`**.
     - **Controlled multipath notch suite (`test/ofdm_tx.h`, ground-truth 16-QAM NER):**
       - `1ant_notch_-18dB_d3`: **`-2.87 dB` EVM** | `1ant_3ray_deep_d2_d7`: **`-2.12 dB` EVM, `-4.00%` NER** (`14.42% → 10.42%`).
       - `2ant_indep_notch_-26dB`: **`-2.26 dB` EVM, `-1.65%` NER** | **`2ant_shared_notch_-26dB`**: **`-2.40 dB` EVM, `-18.48%` NER** (`32.87% → 14.39%` — eliminates post-notch 180° half-band flips!).
  2. **Post-gap timing-jump guard (`MOVE_MAX = 6.0` samples coupled with CP re-anchor):**
     - Synthetic `gap = +10 samps`: Base accepted `good = 1517/1518` at the stale `+10`-sample offset (`+9.2 dB` EVM loss, `-27.6 → -18.4 dB`).
     - Real OTA `ota_r8_2ant.iq` `gap = +10 samps`: Base degraded to `EVM = -14.46 dB, osd = 0/1`; **`MOVE_MAX = 6.0` + CP re-anchor** recovered in 1 re-anchor to **`EVM = -15.37 dB` (`-0.91 dB`), `osd = 2/0`**.
- **Decision:** Adopt **both** in Stage D1 on CP (`< 15 µs/ant`, `< 60 µs` total for 4 ants, zero extra `sx` ring needed for per-ant Viterbi, or optional joint XS+Viterbi with amplitude-weighted anchor) and gate `good` with `MOVE_MAX = 6.0` feeding `s2_auto_fe.h`'s CP re-anchor.

#### D0.5 — Systematic Mapping of RXDFE Descriptor (`k_desc_template[0..39]`) & Factory Cal (`rf_nvram.bin` / `amt.bin`) *(PASSED `2026-12-19`)*
- **Verified from live decrypted stock L1C ITCM (`0x71014800..0x71018800`) + SHARERAM (`0x73018000..0x73068980`) + `/cali/sdr/nvram/{rf_nvram.bin,amt.bin}` vs `/vendor/` defaults:**
  1. **Complete `k_desc_template[0..39]` RXDFE descriptor field map (`hook/l1c/rxdfe.c`):**
     - **`d[0..5]` (`+0x00..+0x14`):** 3× OFDM symbol-window segment pairs (`d[0]=0x0140e090`: `cp0[12:0]=144`, `fft[16:13]=7 (2048)`, `cp1[29:17]=160`; `d[1]=0x100e0000`: `n_syms[25:16]=14`, `en[31:28]=1`).
     - **`d[6]` (`+0x18`, `0x2ab79f89`):** Pipeline bypass/control — `bits[12:6]=0b1111110` & `bit 13=0` (half-band decimator bypass mask, ÷4 active), `bit 19=0` (NCO active), **`bits[21:20]=3` (HW IQMC/delay bypass — clear in E2 to enable `d[10..13]`!)**, `bit 22=0` (ChFIR control).
     - **`d[7]` (`+0x1c`, `0xe146900c`):** Pipeline stage right-shifts & HW DCOC — `sh0[15:12]=max(0, 9-gsh)` (`9`), `sh1[19:16]=6`, `sh2[23:20]=4`, `sh3[27:24]=1`, `dcoc_en[31:28]=0xe`, `bits[3:2]=0xc` (enable/bypass).
     - **`d[8..9]` (`+0x20..+0x24`, `0xc013c410, 0xf0000000`):** Capture window length (`len[19:0]=246,800` ticks, `n_rep[29:20]=1`) & DCOC/AGC `log2` window (`bits[31:28]=15`).
     - **`d[10..13]` (`+0x28..+0x34`, `0x01ff0000, 0x00000000, 0x0000b504, 0x80000800`):** **HW IQMC & 4-tap fractional-delay FIR** — `d[10]`=`tap2[25:16]=0x1ff` / `tap3[9:0]=0`; `d[11]`=`tap1[25:16]=0` / `tap0[9:0]=0`; `d[12]`=`iqmc_shift[2:0]=4` | `sqrt2_scale[15:5]=0x5a8 (1448)` | `phase_skew[29:16]=0`; `d[13]`=`q_gain[13:0]=0x0800` | `dc_cross[27:16]=0` | `en[31]=1`.
     - **`d[17..24]` (`+0x44..+0x60`):** **Digital AGC, Q10 Digital Gain & Pre-`int8` Right-Shift** — `d[17]` (`0x00117001`): `agc_en[0]=1, sh[14:11]=14, div[16:15]=2, win[31:17]=8`; `d[18]` (`0x00800000`): `agc_ref[23:0]`; **`d[19..22]`** (`0x04000000 / 0x04000400`): Q10 digital gain multipliers (`0x0400 >> gsh = 1.0`); **`d[24]`** (`0x88080800`): output right-shifts `shA[27:24] / shB[19:16] / shC[11:8] = max(0, 8-gsh)` (directly tunes pre-`int8` SQNR/headroom!).
     - **`d[25]` (`+0x64`, `0x3a000000`):** Digital clipper/limiter (`bit 31=enable` [0=OFF], `bits[29:27]=7`, `thr[26:0]=0x02000000`).
     - **`d[26..28]` (`+0x68..+0x70`):** 3× programmable digital spur notch filters (`bits[11:0]=coeffA`, `bits[15:12]=bw`, `bits[27:16]=coeffB`, `bit 30=enable` [all 0=OFF]).
     - **`d[29..30]` (`+0x74..+0x78`):** 32-bit signed NCO step & initial phase.
     - **`d[32..35]` (`+0x80..+0x8c`):** Fractional resampler step (`d[32]=0x2497b425` @ `27.000 MS/s`), resampler output log2 shift (`d[33]=0x8d100000`, `bits[27:24]=13`), decimation/pack factor (`d[35]=0x0000000f`: `n[5:0]=15`, `chfir_mode[13:11]=0`).
     - **`d[37..38]` (`+0x94..+0x98`):** DMA/FIFO burst thresholds (`0x13001d0b, 0x00010136`).
     - **`d[39]` (`+0x9c`, `0x78000000 | ...`):** Confirmed bit-for-bit against `0x710159c0`: `seq[15:8]`, `dump_en[5]`, `tap[4]` (`1`=post-ChFIR), `slot/lane[3:2]`, `width16[1:0]` (`1`=16-bit for `<=2` ants, `0`=4×8-bit for `3–4` ants — confirming 64-bit dump DMA natively supports max 2×16-bit or 4×8-bit per cycle).
  2. **Factory calibration (`rf_nvram.bin` @ `0x73002800` & `amt.bin` @ `0x73005000`):**
     - **`rf_nvram.bin` (`10,336 B`, `0x50`-byte `SDRH` header → `0x73002800`):** Contains ONLY three non-zero blocks: (a) per-band/per-antenna RX offset `0x7300280c + band*8 + ant` (`int8_t`, Band 4 @ `0x7300282c` = **`[+8, +8, +14, +14]`** on this unit — explaining the RFIC0 vs RFIC1 analog gain offset!), (b) static RFIC RX gain LUTs `0x73002b54..0x73003c14` (Band 4 @ `0x73002e34`, 44 steps `0x16..0x80`), and (c) 16-bit CRC at `+0x27fe`.
     - **`amt.bin` (`428,128 B`, `0x50`-byte `SDRH` header → `0x73005000`):** Holds Band 4 gain step size (`0x7300507c = 0x14 = 2.0 dB`), factory cal temperature (`0x7300509c..0x730050ea`), and per-unit, per-antenna, per-frequency **RX gain flatness trims (`int8_t`, `-6..+4` dB steps at `+0x280`, `+0x600`, `+0x870`)** indexed in `l1c_sram.bin @ 0x73035996` (with separate LNA-high vs LNA-bypass offsets!).
     - **XO `reference_trim`:** Stock L1C (`0x7301a4e8 → 0x7301a38c`) passes `reference_trim = 0` directly (`10,000,000 Hz` nominal); Sparrow2's TCXO is already within `±2 ppm` (`+11.2 kHz` at `5917 MHz` in D0.2), so `reference_trim = 0` is stock-accurate (and still field-trimmable via `mailbox.reference_trim` if any unit exhibits larger XO drift).

---

### Stage D1 — 4-Antenna Per-Subcarrier CEVA-XC MRC Implementation

1. **CEVA-XC VLIW 4-Antenna Kernels (`dsp/`):**
   - Add `OP_OFDM_UNPACK_4ANT`: fused 4×8-bit (`{I0,Q0,I1,Q1,I2,Q2,I3,Q3}`) → dual 16-bit interleaved pair (`PAIR01` + `PAIR23`) unpack + programmable shift, feeding the validated `240 KiB` double-buffered DMEM map (`140 KiB` free).
   - Run `2× OP_OFDM_NCO_MIX_2ANT` + `2× OP_OFDM_FFT1024_2ANT` (identical phasors across all 4 chains, `0`-sample inter-antenna skew verified in D0.2).
   - Add `OP_OFDM_MRC4_COMBINE`: fused 4-antenna per-subcarrier Q15 MRC (`Z[k] = sat16(sum_{a=0..3} Y_a[k] * conj(W_a[k]) >> 15)`) in `~750–800 pkts` (`~1.0–1.3 µs/sym`) with zero intermediate buffers, plus `4× OP_OFDM_GATHER` (`GPRE`), `OP_OFDM_GATHER` (`GPST`), and existing `OP_OFDM_ROT_SLICE`.
   - Verify all kernels bit-for-bit in `dsp/ceva_sim.py` (`strict_timing=True`) and `open_ofdm_view dsp-test`, and keep `python3 dsp/build_dsp.py --check` passing.
2. **AP + CP 4-Core Split (`hook/ap_ofdm.c`, `hook/cp_ofdm.c`, `hook/s2/`, `view/load.c`):**
   - Stage `cp_ofdm.bin` at `0x70000000` in `start_s2_lite()` as well as `start_s2()`; enable CP WB-WA L1 D-Cache on `0x73310000` (64 KiB) and skip stock L1C IPC when `s2_amt_lite_active()`.
   - Run async 4-antenna comb-pilot accumulation (`sq[4][32][28]`, `noise[4]`), 2-state Viterbi `unwrap_pilots` + `mean_turn` (anchored to `pref[a] * OFDM_PILOT_SIGNS`, validated in D0.4), and double-buffered `W_BUF[0..1]` (`16 KiB`) synthesis on **CP** (zero-lock atomic `(w_gen, w_slot)` handshake in uncached CP DTCM `0x70200100`). On each full weight rebuild, CP also publishes a seqlock-stamped `s2_csi_snap` block (`~1.85 KiB` at fixed uncached CP DTCM `0x70201000`, containing `{w_gen, sym_idx, freq_khz, nco_hz, gain_db[4], noise[4], rms[4], clip_mask, h_comb_q15[4][112]}`) so future host tools can read live 4-antenna unweighted comb-pilot CSI via `S2_USB_OP_MEM_READ` with zero AP or DSP overhead.
   - Keep RXDMA ring pacing, DSP `OP_EXEC_BATCH` kick, 4-ant continual-pilot tracking + `MOVE_MAX = 6.0` gap guard (coupled to `s2_auto_fe.h` CP re-anchor), `prep_slice_dg`, 4-chain AGC + **per-antenna clipping exclusion with hysteresis** (exclude `>= 50%` clipping when another chain has `>= 1/64` power, re-admit `< 25%`), and USB 3.0 TX on **AP**.
   - Tune RXDFE `d[24]`/`d[7]` pre-`int8` right-shift (mapped in D0.5) if needed to hold target `24–32` LSB RMS in 8-bit mode (`0%` clipping).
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

### E1 — Standalone 4-Antenna `l1c_ofdm.bin` Convergence & Default Promotion
- Core 4-antenna (`0x0f`, `ANT0..3`) `27.000 MS/s` 4×8-bit bring-up in `hook/l1c_ofdm.c` + `hook/l1c/{rfic.c,rxdfe.c}` is **done and live-verified on VTX (D0.2)**; add `17.000 MS/s` narrowband support and promote `l1c_ofdm.bin` to default once 60+ s live 4-ant OTA passes (eliminating stock `l1c.img` ~16 s `mod=0x250` halts and the stock L1C runtime dependency).

### E2 — RF Calibration & Front-End Hardening (Real Hardware & Cross-Unit Fixes)
- **Per-port RFIC RC calibration (`MEASURE_RC`) *(Done `2026-12-20`)*:** Replaced hardcoded `rc_code=16` in `view/s2_radio.c` with live `S2_AMT_LITE_MEASURE_RC(2, 0, 0)` calibrating both RFIC0 and RFIC1 independently (storing `rc_code_port[0..1]` in `s2_amt_lite_mailbox` and enabling bank-1 ref/LDO buffers `0x47/0x54=0x1f` matching stock `0x7301cffa`/`0x2918`). Live-verified on Goggles 3 silicon: **`rc0=19` (RFIC0, `cap=0x7b`)**, **`rc1=16` (RFIC1, `cap=0x74`, exact match to stock 5917 MHz capture `0x7774`)**.
- **Factory `amt.bin` Band 4 per-antenna gain trims *(Done `2026-12-20`, RXDFE descriptor naming still open)*:** Disassembled stock L1C ITCM `0x7100e904` + SRAM `0x73035a36` and wired read-only `/cali/sdr/nvram/amt.bin` Band 4 flatness trim loading (`+0x50 + 0x608 + ant*30`, step `+0x7c + ant`, indexed from `5725 MHz`) via `S2_AMT_LITE_SET_RX_TRIM` into `gain_db_to_rfic_idx()` (`clamp((45 - gain_db)/2 + trim, 0, 43)`). Live-verified on Goggles 3: **`[-2, +0, +0, +0]` steps** (+4 dB factory trim on ANT0). Remaining: replace opaque snapshot constants in `hook/l1c/rxdfe.c` (`k_desc_template[0..39]`) with named fields (`d[6]` IQMC bypass, `d[7]`/`d[17..24]` digital gain & pre-`int8` shifts, `d[10..13]` IQMC/delay taps, `d[25]` digital clipper, `d[26..28]` 3× spur notches). *(Note: D0.5 verified stock L1C uses `reference_trim = 0` on Sparrow2's ±2 ppm TCXO; `mailbox.reference_trim` remains available for field trim if needed.)*
- **Pre-ADC analog RFIC DCOC probe (`S2_AMT_LITE_CAL_DCOC`) *(Audited `2026-12-20`)*:** Added self-verifying closed-loop `S2_AMT_LITE_CAL_DCOC` (temporarily bypassing RXDFE digital DCOC via `d[6]` bit 22 + glitchless boundary strobe, sweeping RFIC banks 5/6 `0x4e..0x51` with `span >= 32` guard and automatic `0x08` restore). Live silicon confirmed stock L1C leaves `0x4e..0x51 = 0x08` during `AMT_TUNE`, raw pre-digital-DCOC offset is already `<= 1 LSB` in 16-bit (`before=[0,0,1,0]`) and `< 1 LSB` (within 8-bit `-0.5 LSB` floor-truncation bias compensated by DSP `OP_OFDM_UNPACK_4ANT`) in 4-ant 8-bit.
- **External 5.8 GHz FEM LNA bypass (`0x5200c818` bits `0x14`):** Switch external FEMs into LNA bypass per chain when AGC hits the `-15 dB` RFIC gain floor with high RMS/clipping — directly fixing close-range VTX saturation/video dropouts while preserving weak-signal noise figure.
- **Internal TX→RX loopback self-calibration (IQMC + 4-tap fractional delay):** Permitted under the updated scope boundary (`DECISIONS.md`) — map and implement gated internal loopback calibration (matching stock `msg 0xc492` / `L1C_CAL_RESULT`, zero over-the-air TX) to calibrate per-chain I/Q imbalance and align 4-antenna fractional path delays (`±0.025` samples).
- **AFE ADC & thermal audit:** Verify AFE ADC dynamic calibration and VCO/gain thermal stability over long soak.

### E2.5 — Low-Signal & Fade-Recovery Optimizations
- **Implemented (verified 7/7 PASS on Goggles 3 `test/ofdm_replay_eval.py` + 12/12 host `test_ofdm_e2e.cpp`):** Signed LO DC-hole centering via DSP NCO (`-92 kHz` wide / `-58 kHz` narrow with RXDFE `d[29]=0` so HW DCOC crushes RFIC LO leakage at `0 Hz`, and phase-continuous CEVA-XC `OP_OFDM_NCO_MIX_2ANT` shifts signal to `0 Hz` and moves both the cancelled LO spur + HW DCOC notch to `K ≈ -3.5`), CW-tone-proof CP acquire/track (`sqrt(E_tot^2 - P_tone^2)` + mid-symbol `delta=+512` body reference), host snow-through & fast `LOCK_RESET` recovery (`view/ofdm_frontend.c`, `view/view.c`), shadow-candidate `pref` probe (`hook/s2/s2_ofdm_demod.h`), softened PHY `-8 dB` relock cliff + 8-symbol `LDRD` on-time CP tracking (`hook/ap_ofdm.c`, `hook/s2/s2_auto_fe.h`), OSD soft-erasure & Hamming-tolerant sync (`view/ofdm_frontend.c`, `view/ofdm_datalink.c`), and asymmetric `20 ms` AGC step-down settle hold (`hook/s2/s2_auto_fe.h`).
- **Remaining for future implementation:**
  1. **CP background probe-before-relock (`S2_CP_MRC_REQ_PROBE`):** During fades (`bad_streak >= 16`), CP load drops to ~16% (>1,000 µs/chunk free) with direct AXI access to `0x73280000` and 380 KiB free DTCM. Add an async `S2_CP_MRC_REQ_PROBE` command over `s2_cp_mrc_ctrl` (`0x70200100`) running a cooperative 2-stage 16-symbol `LDRD` CP acquire (~450 µs split with `cp_mrc_poll_ingest()` checkpoints, `0 µs` AP/DSP overhead, works in both 2-ant stock L1C and 4-ant `--l1c-lite`). AP only snaps `rd_samp` / resets DSP NCO when CP confirms a high-confidence new timing/CFO candidate — eliminating blind relocks and the `240..350` CP-coherence hysteresis dead-zone.
  2. **Soft-decision 16-QAM doubt bits → NEON `ofdm_hide_t` block concealment:** The NEON temporal block concealer is already ported in `view/ofdm_blocks.c` (`job.hide = NULL` in `view/view.c:515`). Extend CEVA-XC `sub_ofdm_rot_slice` to pack 2 soft-doubt bits/cell (`OFDM_DOUBT_SIGN`, `OFDM_DOUBT_LEVEL`; ~`+112 B/pkt` ≈ `+2.8 MB/s`, well inside USB 3.0 headroom) and wire `ofdm_hide_t` in `view/view.c` to conceal isolated corrupted macroblocks with the previous clean frame's luma/chroma while letting flyable snow pass through.

### E3 — Multi-Mode Validation, Build Cleanup & Release
- **4-Antenna HUD Bars & Live Per-Antenna Telemetry *(Done `2026-12-20`)*:** Multiplexed live per-antenna AGC `gain_db`, `rms`, MRC `share_q6`, `active`, and `clip_mask` into `s2_ofdm_sym_pkt.reserved` (`0x8..0xB` tag, 0 extra USB bytes, 100% backward compatible with `reserved == 0` `.s2sym` files); updated `view/hud.{h,c}` and `view/view.c` to drive independent 0..4 signal bars for all 4 physical antennas (`R0=ANT0`, `R1=ANT1`, `A2=ANT2`, `A3=ANT3`), live AGC+RMS dBm, dimmed clipping-excluded rows, and 2-second status logs. Verified via unit tests (`test_hud_4ant`) and live Goggles 3 streaming (`tagged=37088/37088`, `ap_ovr=0`, `ap_avg=984 µs` 4-ant / `662 µs` 2-ant).
- Validate narrowband `540p60` (`17.000 MS/s`), `540p90`, and `1080p30` live on physical VTXs.
- Remove the temporary `hook/build_ap_ofdm.py` / prebuilt `assets/ap_ofdm.bin` bridge once tinkerglass `build.images` supports `-mfloat-abi=hard`.
- Polish Raceband/Lowband auto-scan and reproducible release packaging.
