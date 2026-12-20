# OpenOFDM (`open_ofdm`)

> [!CAUTION]
> **DISCLAIMER — EXPERIMENTAL SOFTWARE, CLEAN-ROOM RESEARCH & NO AFFILIATION**
>
> - **Experimental / Work in Progress (Alpha):** This repository contains early, unstable work-in-progress software provided **"as is" without warranty of any kind**. Use entirely at your own risk — do **not** rely on it for flight. While individual Sparrow2 radio/DSP components and synthetic end-to-end pipelines have been tested, **live 5.8 GHz OFDM VTX reception has not yet been validated end-to-end on physical Goggles 3 hardware**.
> - **Receive-Only Operation & RAM-Only:** All firmware runs exclusively in volatile RAM with no persistent flash writes. Normal operation is receive-only with no over-the-air transmission (TX paths remain unused today; internal TX loopback/self-calibration is permitted if needed in the future). Exiting the mod or rebooting the goggles restores stock O4 operation. Even so, you are solely responsible for hardware safety and local RF compliance.
> - **Independent Research — No Affiliation:** This is an independent community research project and is **not affiliated with, endorsed by, or supported by DJI or any commercial FPV video system manufacturer**. All product names and trademarks belong to their respective owners.
> - **Clean-Room Reverse Engineering — Zero Proprietary Binaries Distributed:** Every source file, Cortex-M7 firmware image (`ap_ofdm.bin`, `cp_ofdm.bin`, `l1c_ofdm.bin`), CEVA-XC DSP toolchain and bytecode image (`dsp_boot.bin`, `dsp_rpc.bin`), host decoder, and UI graphic in this repository is built from original or open-source clean-room code. **This repository contains and distributes zero proprietary third-party firmware binaries, blobs, cryptographic keys, or artwork.** Where the default runtime path interoperates with the stock `l1c.img`, it loads only the binary already stored on the user's own goggles into volatile RAM; the opt-in WIP `--l1c-lite` (`l1c_ofdm.bin`) driver is an ongoing effort to replace even that runtime dependency.

OpenOFDM 5.8 GHz digital FPV receiver for **DJI Goggles 3** (`fw 01.00.1600`), built on the **tinkerglass** mod platform using the goggles' onboard **Sparrow2 O4 radio** (no external receiver module).

```text
OpenOFDM VTX ))) Sparrow2 O4 radio (wideband 33 MHz RX LPF + ChFIR bypass + HW DCOC + HW +500 kHz NCO + HW IQMC)
                 └─ Standalone ap_ofdm.bin + cp_ofdm.bin (or WIP --l1c-lite l1c_ofdm.bin)
                      + clean-room VLIW CEVA-XC DSP (dsp_boot.bin, dsp_rpc.bin)
                      └─ On-chip MRC FFT1024 + tracking + EQ + 16-QAM slicing on Sparrow2
                           └─ USB 3.0 (1209:5332, 12.27 MB/s, 480 B/sym)
                                ─► open_ofdm_view (framing + OSD + row-streamed NEON IDCT + 16:9 upscale + 100 Hz beam racing)
                                ─► VIDEO0 + native goggles DVR
```

Status: **alpha / WIP (Phase C + Stage D2 complete — Stage D0/D1 4-ant MRC next)** — Sparrow2-resident on-chip demodulation (`ap_ofdm.bin` hard-float FPv5-SP + clean-room VLIW CEVA-XC DSP + `lukdmine` tracking/restart controls) combined with `fpvdangy`'s row-streamed 100 Hz beam-raced 16:9 display, NEON block decode, native goggles DVR (Record button + Betaflight AUX switch), and `at_start` auto-open. Legacy E3T raw-IQ host demodulation (`--engine hook`) has been removed completely. See [PLAN.md](PLAN.md) for the active **Phase D** roadmap (evaluating 4-ant unknowns and implementing **4-antenna per-subcarrier CEVA-XC MRC**).

## Architecture & How Reception Works

### 1. 1024-Point OFDM Physical Layer

Based on `Auburn/fpvDROID` and `gilankpam/kepyur`:

- **OFDM framing:** 1024-point OFDM (`N = 1024`, cyclic prefix `CP = 32`, symbol length `T = 1056`) over 889 active subcarriers (`K = -444..+444`, DC hole `-8..+3`), 24 continual pilots for timing/carrier PI tracking, 112 comb/scattered pilots for channel equalization, and 16-QAM data cells XOR-scrambled per 4-symbol pilot cycle.
- **Wideband (`720p60`, `960x720p60`, `540p90`, `540p90 crop`, `1080p30`):** **27 MS/s** OFDM sample rate (**23.41 MHz** occupied bandwidth).
- **Narrowband (`540p60`):** **17 MS/s** OFDM sample rate (**14.74 MHz** occupied bandwidth).
- **Data link & OSD:** 3 subcarriers (`K = -9..-11`) carry a rate-1/2 Viterbi-coded stream with CRC8 packets for VTX status (`0xFF`) and Betaflight MSP DisplayPort OSD (`50×18` / `53×20` grid).
- **Video coding:** Variable-length DCT macroblocks (`16×8` pixels: two `8×8` luma + two `8×8` chroma halves), decoded directly to **NV12** for the Goggles 3 `VIDEO0` display plane.

### 2. Sparrow2 On-Chip Demodulation Engine & Low-Latency E3T Display

All RF/OFDM demodulation runs strictly on Sparrow2 (`ap_ofdm.bin` + `cp_ofdm.bin` / `--l1c-lite` `l1c_ofdm.bin` + `dsp_boot.bin` / `dsp_rpc.bin`) — leaving the Goggles 3 Cortex-A55 host doing only thin frame assembly, Viterbi OSD, row-streamed NEON IDCT + 16:9 upscale, 100 Hz beam-raced `VIDEO0` display, and native goggles DVR:

- **Standalone bare-metal AP + CP firmware** (`hook/ap_ofdm.c`, `hook/cp_ofdm.c`, `hook/s2/*.h`): replaces stock `ap.img`, `cp.img`, and `dsp.img` in volatile RAM (strictly receive-only, zero flash writes, stock O4 cleanly restored on exit). Configures the wideband 33 MHz RX analog LPF, RXDFE Channel FIR bypass, hardware DCOC/IQMC, lock-free atomic `+500 kHz` RXDFE NCO, native 27.000 MS/s RXDFE rate, and Band 4 expansion (`5470.5–5969.5 MHz`).
- **2-bank overlapped AP + CEVA-XC DSP demodulator** (`hook/s2/s2_ofdm_demod.h`): runs fused 2-antenna `OP_OFDM_FFT1024_2ANT`, subcarrier gather, 16-wide Q15 MRC combining (`OP_OFDM_MRC_COMBINE`), and linear phase-slope derotation + 16-QAM slicing (`OP_OFDM_ROT_SLICE`) directly on Sparrow2's CEVA-XC DSP while AP concurrently executes pilot tracking, autonomous AGC/CP/NCO (`hook/s2/s2_auto_fe.h`), and incremental MRC weight updates.
- **Zero-copy USB 3.0 SuperSpeed streaming** (`hook/s2/s2_dwc3.h`, `view/s2_radio.c`, `1209:5332`): streams compact `480 B/symbol` `struct s2_ofdm_sym_pkt` chunks (`15,360 B` = 32 symbols = `12.27 MB/s @ 27 MS/s`) directly into `ofdm_frontend_push_s2_pkt()` → `view/picstream.h` (futex row-streaming NEON IDCT + `view/upscale.c` 16:9 fullscreen) → `view/beam.h` (100 Hz OLED VSYNC-paced early `screen_push()` + `screen_rows()`) → `VIDEO0`.
- **Native Goggles DVR & Auto-Open** (`record.c`, `stock_ui.c`, `view/rec_switch.h`, `entry.c`, `channels.c`): records `DJI_nnnn.MOV` via the goggles' Record button, shortcut bar, or Betaflight OSD `&0..&9` AUX switch (off by default), plus optional `at_start` (`boot_id`-gated auto-open of the last watched channel once per power-on).
- **WIP standalone L1C AMT Lite (`--l1c-lite`, `hook/l1c_ofdm.c`, `hook/l1c/*`):** opt-in clean-room Band 4 receive-only AFE/PLL/RFIC/RXDFE driver replacing stock `l1c.img` + `cp.img` entirely (5.8 GHz FEM RX LNA sequencer, Bank 2/9 shared RX bias with TX strictly disabled, 33 MHz analog LPF `cap=0x74`, 44-step Band 4 gain table, exact 27.000 MS/s RXDFE ring). Stock `l1c.img` + `cp_ofdm.bin` remains the default while live OpenOFDM VTX testing is completed.

### 3. Clean-Room VLIW CEVA-XC DSP Toolchain (`dsp/`)

`dsp/` contains a 100% clean-room Python CEVA-XC VLIW macro-assembler (`ceva_asm.py`), strict-timing scalar+vector simulator (`ceva_sim.py`), and kernel builder (`build_dsp.py`) that reproducibly generates `assets/dsp_boot.bin` (`576 B`) and `assets/dsp_rpc.bin` (`50,976 B`) with zero proprietary firmware inputs:

- **25 persistent DMEM-mailbox RPC opcodes** (`hook/dsp_offload.h`): 16-wide SIMD VLIW Radix-4 FFT `64..2048`, `IFFT1024`, 128-bit hardware `DDMA_IN`/`DDMA_OUT`, `CMUL_CONJ`, `CP_PROD`, `POWER`, `VAVG`, `CONJ`, `VSHL3_16` (`246 pkts` via `VB.vshiftw`), `VADD16`, `DEINT_W0`/`2ANT`, plus Phase C VLIW OpenOFDM kernels (`CevaSim(strict_timing=True)`: `OFDM_FFT1024_2ANT` = `3,864 pkts` / `~4.95–6.19 µs`, `OFDM_ROT_SLICE` = `2,109 pkts` / `~2.70–3.38 µs` via `VB.vtransdw`, `OFDM_MRC_COMBINE` = `388 pkts` / `~0.50–0.62 µs`, `OFDM_GATHER` = `233/453 pkts`, `EXEC_BATCH`, and phase-continuous 2-antenna Q15 NCO `OFDM_NCO_MIX_2ANT` = `502–657 pkts` with 0° ANT2–ANT3 skew).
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
| `ap_ovr`, `ap_avg` (on stop) | Sparrow2 AP/DSP timing summary | `ap_ovr=0`; `ap_avg` well under `1,251.6 µs` 32-sym budget (`39.1 µs/sym` @ 27 MS/s) |
| `pic/2s`, `sync`, `early`, `late` | Row-streamed picture decode & 100 Hz beam-racing stats | `late=0`, `tail` ~1–2 ms, `beam` steady at ~10000 µs |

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
# Sparrow2 standalone receiver
open_ofdm_view -f 5740 --band wide --gain 12

# Opt-in WIP standalone L1C AMT Lite (no stock l1c.img or cp.img)
open_ofdm_view -f 5740 --l1c-lite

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

### Live OTA & Zero-VTX Silicon Replay Pixel-QA Gates

Run either a short live OTA capture (`ofdm_live_eval.py`) or a zero-VTX IQ replay (`ofdm_replay_eval.py`) through real Sparrow2 AP + CEVA-XC DSP silicon and evaluate decoded NV12 frames (continuous clean stretch, horizontal/vertical spatial correlation, chroma jitter, snowy tiles, EVM, `ap_ovr`/`rdrop`). Both scripts automatically pull decoded PNGs (`test/live_qa_frames/live_{best,mid_stretch,worst}.png` and `test/qa_frames/{best,worst,worst_clean}.png`) for visual confirmation:

```sh
# Live OTA pixel-QA & continuous-stretch regression gate over ADB
python3 test/ofdm_live_eval.py --freq 5917 --sec 8 --video0

# Zero-VTX 4-scenario silicon replay gate over ADB (baseline_static, thermal_ramp_clean, cp_offset_anchor, endurance_loop_ramp)
python3 test/ofdm_replay_eval.py --local-iq path/to/capture.iq
python3 test/ofdm_replay_eval.py --quick --video0      # also display decoded NV12 frames on VIDEO0 OLED
python3 test/ofdm_replay_eval.py --l1c-lite            # exercise opt-in standalone l1c_ofdm.bin

# Direct on-device pipe example
open_ofdm_view demod-batch /data/local/tmp/open_ofdm_replay.iq --ant2 --live-fe --sec 0.35 --cfo-hz 4500 --drift-hz-s 3000 -o - \
  | open_ofdm_view --replay - --qa
```

### Host End-to-End Test

Fully self-contained (uses the in-repo clean-room synthetic OpenOFDM transmitter in `test/ofdm_tx.h`, no external repository checkout required):

```sh
mkdir -p /tmp/ofdm
for f in view/ofdm_*.c; do cc -std=c11 -O2 -ffast-math -c -Iview -Igen "$f" -o /tmp/ofdm/$(basename "$f" .c).o; done
c++ -std=c++17 -O2 -Iview -Igen -Itest test/test_ofdm_e2e.cpp /tmp/ofdm/*.o -o /tmp/ofdm/e2e -lm && /tmp/ofdm/e2e
cc -std=c11 -O2 -Iview test/test_nv12_qa.c -o /tmp/ofdm/test_nv12_qa -lm && /tmp/ofdm/test_nv12_qa
```

### Offline Capture & Replay

```sh
# Capture Sparrow2 s2_ofdm_sym_pkt stream and replay through host framing/OSD/IDCT
OFDM_DUMP=/tmp/cap.s2sym open_ofdm_view -f 5740
open_ofdm_view --replay /tmp/cap.s2sym --qa
```

## OPENOFDM in Select Aircraft

Like the Analog mod's `ANALOG` row, `aircraft.c` adds an **OPENOFDM** row to the stock Select Aircraft menu (`fw 01.00.1600` only). Selecting it closes the menus and opens this mod's channel list while passing through to existing menu wrappers so stock rows and other mods continue to work. Both mods share the radio; if Analog is active, pressing OPENOFDM only closes the menus. The row currently has no icon and has not yet been tested on physical goggles.

## Credits & License

- **OpenOFDM OFDM / DataLink / Block decoder:** [Auburn/fpvDROID](https://github.com/Auburn/fpvDROID) and [gilankpam/kepyur](https://github.com/gilankpam/kepyur) (`GPL-2.0`).
- **Tinkerglass mod platform, Sparrow2 loader & Goggles 3 display:** [earlynerd/tinkerglass-mod-open-ofdm](https://github.com/earlynerd/tinkerglass-mod-open-ofdm), [fpvdangy/dji-goggles-3-dangy-ofdm](https://github.com/fpvdangy/dji-goggles-3-dangy-ofdm) (row-streaming `picstream`, 100 Hz beam racing, NEON 16:9 upscale & block decoder, native goggles DVR / Betaflight AUX switch, `at_start`), [tinkerglass](https://github.com/tinkerglass-org/tinkerglass) (`mods/analog`), and [OpenDJI](https://github.com/LAP87/OpenDJI).
- **License:** `AGPL-3.0-or-later` (see `mod.json`).
