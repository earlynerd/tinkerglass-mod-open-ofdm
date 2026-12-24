# Decision Log

Forward-facing, append-only record of architectural and behavioral decisions for this project. Search this file when structural history can affect the task; newer applicable decisions supersede conflicting older statements.

When a decision is reversed or superseded, append a new entry rather than rewriting the old one.

## 2026-12-19 — Relax absolute TX prohibition for internal loopback and self-calibration

- **Decision:** Normal operation remains receive-only (no over-the-air RF transmission) and volatile RAM-only, and TX paths remain unused today; however, internal TX hardware (e.g., RFIC/TXDFE loopback for boot-time RX IQMC self-calibration) is no longer categorically forbidden.
- **Why:** Stock Sparrow2 RX IQMC calibration uses an internal TX→RX loopback. Keeping TX off-limits for over-the-air use while allowing gated internal loopback/self-calibration preserves safety without blocking hardware calibration paths if needed later.
- **Supersedes:** (initial) prior "strictly receive-only / TX forbidden" scope boundary
- **Affects:** `PLAN.md`, `README.md`, `hook/s2/s2_hw.h` (`s2_addr_is_tx_forbidden`, kept active while TX is unused), `hook/s2/s2_l1c_amt.h`, `hook/l1c/`

## 2026-12-19 — 4-antenna Sparrow2 4-core work split (L1C + CEVA-XC + AP + 416 MHz CP)

- **Decision:** Split 4-antenna OpenOFDM PHY across all four Sparrow2 processors (mirroring stock O4): L1C (`l1c_ofdm.bin`) owns RFIC0+1 and native 27 MS/s 4×8-bit RXDFE capture; CEVA-XC DSP owns 4-ant unpack/NCO/FFT/MRC4/rot-slice; AP (416 MHz M7) owns RXDMA pacing, continual-pilot tracking, post-MRC slicing prep, 4-chain AGC/clip exclusion, and USB 3.0; CP (416 MHz M7, FPv5-SP + WB-WA D-Cache on `0x73310000`) runs async 4-ant comb-pilot accumulation, 2-state Viterbi `unwrap_pilots`, and double-buffered `W_BUF[0..1]` MRC weight synthesis under both stock L1C and `--l1c-lite`.
- **Why:** Live D0.1/D0.3 profiling proved CEVA-XC VLIW DSP (`530–563 µs` 2-ant; `~850–890 µs` 4-ant) has ample headroom while AP (`741–866 µs` steady, `1,082 µs` on rebuilds) would exceed the `1,251.6 µs` RT budget if 4-ant weight estimation stayed on AP; CP is an identical 416 MHz hard-float M7 sitting idle.
- **Supersedes:** (initial) AP-only Phase C tracking/weight architecture
- **Affects:** `PLAN.md`, `hook/ap_ofdm.c`, `hook/cp_ofdm.c`, `hook/s2/s2_ofdm_demod.h`, `hook/s2/s2_cm7.h`, `view/load.c`, `dsp/`

## 2026-12-19 — Native 27 MS/s 4×8-bit RXDFE capture + Viterbi `unwrap_pilots` & `MOVE_MAX = 6.0`

- **Decision:** Use native 4×8-bit packed RXDFE output (`d[39]` low byte `0x30/0x34/0x38/0x3c`, `216 MB/s`, `0`-sample inter-RFIC skew) directly in standalone `l1c_ofdm.bin`, and adopt `fpvdangy`'s 2-state Viterbi `unwrap_pilots` (anchored to `pref[a] * OFDM_PILOT_SIGNS`) plus `MOVE_MAX = 6.0` timing-jump rejection coupled to `s2_auto_fe.h`'s CP re-anchor.
- **Why:** D0.5 confirmed the 64-bit RXDFE dump DMA natively caps 16-bit mode at 2 lanes and packs 3–4 lanes as 4×8-bit (`<= +0.37 dB` EVM delta at 24–32 LSB RMS in D0.2); D0.4 measured `-0.89` to `-1.50 dB` real-OTA EVM gain and `-18.48%` shared-notch NER reduction from Viterbi unwrapping, plus `-0.91 dB` / OSD recovery on `+10`-sample post-gap jumps with `MOVE_MAX = 6.0`.
- **Supersedes:** (initial) Phase C greedy comb-pilot sign chain and coherence-only `good` gate
- **Affects:** `PLAN.md`, `hook/l1c/rxdfe.c`, `hook/s2/s2_ofdm_demod.h`, `hook/s2/s2_auto_fe.h`, `dsp/`

## 2026-12-19 — Fixed uncached CP DTCM `s2_csi_snap` (`0x70201000`) & hard-float `assets/cp_ofdm.bin`

- **Decision:** Publish a generation-stamped seqlock `struct s2_csi_snap` (~1.85 KiB, unweighted 4×112 comb-pilot CSI + RF metadata) at fixed uncached CP DTCM `0x70201000` (`0x20001000` CP local), updated by CP on every full weight rebuild and readable by host tools via `S2_USB_OP_MEM_READ` with zero AP/DSP overhead. Build `assets/cp_ofdm.bin` with hard-float FPv5-SP via `hook/build_ap_ofdm.py --target all` alongside `assets/ap_ofdm.bin` and ship it in `mod.json`'s `assets` list.
- **Why:** Keeping CSI export inside CP's already-idle 5 ms rebuild budget avoids touching AP or CEVA-XC DSP real-time cycles, and hard-float FPv5-SP keeps CP's full 4-antenna Viterbi + MRC weight build at `~1.5 ms` (30% of the 128-symbol refresh window).
- **Supersedes:** (initial) soft-float `cp_ofdm.bin` in `mod.json` `build.images`
- **Affects:** `PLAN.md`, `hook/s2/s2_cp_mrc.h`, `hook/cp_ofdm.c`, `hook/cp_ofdm.ld`, `hook/ap_ofdm.c`, `hook/build_ap_ofdm.py`, `mod.json`, `view/s2_radio.c`, `view/load.c`

## 2026-12-23 — Full 68-reg RF IOMUX, clean-room symbolic RXDFE, and +12 dB (`d[34][19:16]=2`) 4-ant 8-bit scaling

- **Decision:** Replace the verbatim 40-word RXDFE descriptor template in `hook/l1c/rxdfe.c` with clean-room symbolic bitfield definitions documented in `docs/SPARROW2_RXDFE.md`, initialize all 68 stock RF IOMUX registers (`0x400050d0..0x400051dc`) in `hook/l1c/rfic.c` while removing the unused external parallel-dump pinmux (`0x4000504c..0x400050b4`), and enable RXDFE's silicon-verified `d[34][19:16] = 2` (+12 dB saturating hardware left-shift) in 3/4-antenna 8-bit `DUMP_DMA` mode (`sat8((x_14 << 2) >> 6) = sat8(x_14 >> 4)`), while keeping 1/2-antenna 16-bit mode at `d[34][19:16] = 0`.
- **Why:** Exhaustive RXDFE disassembly and live Goggles 3 silicon sweeps proved `0x30` 8-bit `DUMP_DMA` unconditionally shifts `x_14 >> 6` (forcing the RFIC +12 dB hotter under `S2_AGC_8B_RMS_MUL = 16` and crushing the `+45 dB` room noise floor to `1.7–2.1 LSB`), whereas `d[34][19:16] = 2` linearly scales by exact `4.0×` with symmetric saturation at `[-128..+127]`, aligning 4-ant 8-bit 1:1 with `S2_AGC_8B_RMS_MUL = 16`, restoring +12 dB analog P1dB/blocker headroom, and matching 2-ant HUD dBm (`-85..-88 dBm`). Migrating to Door 2 (`0x52110000`) planar 16-bit circular DMA is documented in `docs/SPARROW2_RXDFE.md` as a future upgrade.
- **Supersedes:** (initial) `d[34][19:16] = 0` (`x_14 >> 6`) 4-ant 8-bit capture and opaque `k_desc_template` in `hook/l1c/rxdfe.c`
- **Affects:** `hook/l1c/rxdfe.c`, `hook/l1c/rfic.c`, `hook/s2/s2_auto_fe.h`, `hook/ap_ofdm.c`, `docs/SPARROW2_RXDFE.md`

## 2026-12-24 — Stock Goggles 3 FEM Bank 1 (`0x4b`/`0xd8`), fold-out Bank 2 (`0x02`), and `-33..+45 dB` external LNA bypass

- **Decision:** Adopt the exact stock Goggles 3 Band 4 (5.8 GHz) RF GPIO maps in `hook/l1c/rfic.c` and `hook/l1c/rxdfe.c`: FEM Bank 1 (`0x5200c814`) LNA ON = `0x01/0x02/0x08/0x40` (4-ant `0x4b`, 2-ant `0x48`) and bypass = `0x00/0x00/0x18/0xc0` (all bypassed `0xd8`), Bank 2 (`0x5200c818`) fold-out antennas = `0x02` (single-pin sequencer words `0x21000001` pin 16 LOW, `0x21030001` pin 17 HIGH). Enable live per-antenna external FEM bypass (`<= -1 dB` bypass, `>= +9 dB` ON, +18 dB RFIC index compensation) and align `s2_auto_fe.h` two-regime AGC hysteresis (`-33..+45 dB`) 1:1 with `rfic.c`.
- **Why:** Disassembly of stock G3 L1C (`l1c_bllk.bin @ 0x710142c4`, `l1c_l1c2.bin @ 0x730359a4..0x73035a7c`, `0x73036ff2..0x73037066`, DTCM `0x20000130..0x2000018f` and `0x20000628/0x20000630`) proved `0x4b` = all 4 external LNAs ON and `0xd8` = all 4 bypassed (`+18 dB` higher RFIC gain). Previous 4-ant `0xd8` bypassed all 4 LNAs and previous sequencer emitted `0x2103` twice.
- **Supersedes:** (initial) 4-ant `0xd8` FEM Bank 1 map, duplicate `0x2103` sequencer write, and `-15..+45 dB` / `+8<->+9 dB` AGC LNA window
- **Affects:** `hook/l1c/rfic.h`, `hook/l1c/rfic.c`, `hook/l1c/rxdfe.c`, `hook/l1c_ofdm.c`, `hook/s2/s2_auto_fe.h`, `docs/SPARROW2_RXDFE.md`

## 2026-12-24 — Default Door 2 (`0x52110000`) 4-antenna planar 16-bit DMA + `OP_OFDM_ZIP_4ANT`

- **Decision:** Enable Door 2 (`0x52110000`) 4-antenna planar 16-bit Raw Time-Domain DMA by default for 4-antenna standalone `l1c_ofdm.bin` (`4 × 256 KiB` at `0x73200000..0x732fffff`, `65,536` complex 12-bit samples/lane, `& 0xffff` wrap, `d[34]` `s=0` exact 12-bit scale, `d[1]` 62.85M samples/desc, `d[5]=0x4000`, `d[28]|=1<<29` NCO continuity), with `S2_AMT_LITE_CFG_NO_DOOR2` (`OFDM_NO_DOOR2=1`) opt-out back to 4×8-bit `DUMP_DMA`. Add `OP_OFDM_ZIP_4ANT` (OP 28) on CEVA-XC DSP to zip 4 planar 16-bit lanes staged at `0x5c000..0x6cfff` into `{ANT0,ANT2}`/`{ANT1,ANT3}` for the existing `NCO_MIX_2ANT`/`FFT1024_2ANT`/`MRC4_COMBINE` pipeline, and advertise Door 2 via `S2_DEMOD_RSP2_DOOR2` so host HUD dBm uses 12-bit scaling.
- **Why:** Backported from verified `tinkerglass-mod-fpvos` Door 2 support; eliminates 8-bit `DUMP_DMA` quantization (+24 dB SQNR), matches 2-ant 16-bit AGC/RMS scale 1:1, preserves 2.43 ms ring depth, and keeps 128-bit DDMA alignment across ±2 sample slips via 4-sample alignment padding.
- **Supersedes:** `2026-12-23` 4-ant `DUMP_DMA` 8-bit `d[34][19:16]=2` default (retained for stock L1C and `OFDM_NO_DOOR2=1` fallback)
- **Affects:** `hook/s2/s2_l1c_amt_lite.h`, `hook/s2/s2_rxdfe.h`, `hook/s2/s2_dsp_rpc.h`, `hook/s2/s2_usb_proto.h`, `hook/s2/s2_auto_fe.h`, `hook/l1c/rxdfe.{h,c}`, `hook/l1c_ofdm.c`, `hook/ap_ofdm.c`, `dsp/dsp_ofdm_kernels.py`, `dsp/build_dsp.py`, `view/s2_radio.{h,c}`, `view/view.c`
