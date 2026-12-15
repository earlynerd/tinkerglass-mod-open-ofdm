# HDZero FPV (`hdzero`)

> [!WARNING]
> **Development / Experimental (Alpha):** This is an early work-in-progress repository published so contributors can help test, debug, and extend HDZero reception on Tinkerglass. It is tested on the host against synthetic HDZero signals and has **not yet been validated with a live HDZero VTX on physical Goggles 3 hardware**.

HDZero 5.8 GHz digital FPV receiver for **DJI Goggles 3** (`fw 01.00.1600`), built on the **tinkerglass** mod platform using the goggles' own onboard **Sparrow2 O4 radio** (no external receiver module).

```
HDZero VTX ))) Sparrow2 O4 radio (bw=5, 20 MHz, 30.72 MS/s)
                 └─ Cortex-M7 hook (3:2 shadd16 + saturating IQ44 -> 20.48 MS/s, 20.48 MB/s)
                      └─ USB bulk ─► hdzero_view (C11 OFDM + Viterbi OSD + DCT -> NV12) ─► VIDEO0
```

Status: **alpha** (host-tested end-to-end against `fpvDROID`'s synthetic HDZero transmitter; **not yet validated on physical Goggles 3 hardware**).

## How HDZero reception works

1. **OFDM physical layer** (from `Auburn/fpvDROID` / `kepyur`):
   - 1024-point OFDM (`N=1024`, cyclic prefix `CP=32`, symbol length `T=1056`) over 889 subcarriers (`K=-444..+444`, DC hole `-8..+3`), 24 continual pilots for timing/carrier PI tracking, 112 comb/scattered pilots for channel equalization, and 16-QAM data cells XOR-scrambled per 4-symbol pilot cycle.
   - **Narrowband (`540p60`)**: **17 MS/s** OFDM sample rate (**14.74 MHz** occupied bandwidth).
   - **Wideband (`720p60`, `960x720p60`, `540p90`, `540p90 crop`, `1080p30`)**: **27 MS/s** OFDM sample rate (**23.41 MHz** occupied bandwidth).
   - **Data link & OSD**: 3 carriers (`K=-9..-11`) carry a rate-1/2 Viterbi-coded stream with CRC8 packets for VTX status (`0xFF`) and Betaflight MSP DisplayPort OSD (50×18 / 53×20 grid).
   - **Video coding**: Variable-length DCT macroblocks (16×8 pixels: two 8×8 luma + two 8×8 chroma halves), decoded directly to **NV12** for the Goggles 3 `VIDEO0` display plane.

2. **Sparrow2 radio & USB link** (from `mods/analog` / `OpenDJI`):
   - Stock Sparrow2 `bw=5` captures **20 MHz** RF at **30.72 MS/s** (RFIC analog baseband LPF at `±10.1 MHz` and RXDFE digital Channel FIR at `±9.5 MHz`, `-39.9 dB` at `±11.72 MHz`), while widening `usb0bulk10` buffers in LK SRAM (`usb_pool_widen`) raises USB bulk throughput from ~25–31 MB/s to ~94 MB/s.
   - **Narrowband (`540p60`, `17 MS/s`)**: `hook/hook.c` keeps stock ChFIR enabled as an anti-aliasing filter and runs `IQP_FMT_IQ44_20M` (`IQP_F_HDZ20`), a phase-symmetric 3:2 `shadd16` decimator + saturating 4+4-bit I/Q packer outputting **20.48 MS/s = 20.48 MB/s**.
   - **Wideband (`720p60`, `540p90`, `1080p30`, `27 MS/s`)**: `hook/hook.c` maps L1C ITCM (`0x71000000`) via unused MPU region `R14` and applies signature-verified, receive-only volatile overrides for `fw 01.00.1600`:
     - Opens the RX-only RFIC analog baseband LPF (`0x710129c0` → `~33 MHz` / `fc ≈ ±16.5 MHz`, bounds-checked against live `rc_cal`) and bypasses the `±9.5 MHz` RXDFE Channel FIR (`0x71015d44`, `+38.8 dB` at `±11.72 MHz`).
     - Configures RXDFE's native hardware fractional resampler (`0x71015dbc` → `27000000 Hz`) to deliver exact **27.000 MS/s** straight from hardware (`IQP_F_HDZ27_HW`, zero CP/AP resampling cost), falling back automatically to CP polyphase offload (`IQP_F_HDZ27_CP`) or `30.72 MS/s` (`IQP_F_HDZ30`) if firmware signatures do not match.
     - Enables RXDFE's hardware `+500 kHz` NCO (`0x71016862`) to center Sparrow2's `X.5 MHz` LO grid onto integer-MHz HDZero channels in hardware (`--nco 0` disables; `--bw 20|27|27cp|30` selects the RF mode for A/B testing).

## Using it

1. **Set the VTX to 540p60 Narrowband.** HDZero's default modes (720p60, 540p90, 1080p30) are 27 MS/s wideband and
   do not fit the Sparrow2's 20 MHz filter: the goggles may lock on them but the picture is noise.
2. Apps > HDZero FPV opens a picker laid out like the HDZero goggles' menu (our own drawing; none of HDZero's
   images): a sidebar with **Scan Now**, **Raceband** and **Lowband**, and the band's channel grid as the goggles
   show it (R1–R4 | R5–R8 | E1 F1 F2 F4, or L1–L4 | L5–L8), each channel with a status mark (green: HDZero 540p60
   narrow, amber: wideband) and signal bars. Scan Now fills the progress bar channel by channel and lands on the
   strongest HDZero signal; OK on a channel starts the picture. L1–L3 are below the radio's 5470 MHz and shown dimmed.
3. While it runs: UP/DOWN steps channels, BACK exits and restores the stock O4 radio. Until there is a picture the
   screen shows how far the receiver got, **RF → SYNC → LOCK → VIDEO**, the input level and what to check. Over
   the picture: the flight controller's OSD (letters, digits and signs; Betaflight's symbols are not drawn) and, for
   4 s after a tune or while the link is weak, the channel and link bars.

## When it does not receive

`hdzero.log` (Home > HDZero log, or `./tg logs --mod=hdzero`) has a line every 2 s:

| Field | Meaning | Look for |
|---|---|---|
| `usb/2s` | radio frames in 2 s | ~2500; 0 = the hook is not streaming |
| `ovr`, `rlost` | USB overruns, samples the hook's ring lost | growing fast: the hook or the goggles' CPU is behind |
| `qdrop` | radio frames the decoder had no room for | a few at the start; growing: the decoder is behind (wideband) |
| `cyc` | hook packer core cycles a sample | budget ≈30 (620 MHz / 20.48 MS/s); above that it cannot keep up |
| `pk`, `g` | input peak (of 2047) and gain | AGC keeps `pk` 180..1650 |
| `cp` | cyclic-prefix match, 0..1 | ≥0.5 means an HDZero-shaped signal; low with high `pk`: VTX not in narrowband, or another signal |
| `hr`, `pil`, `d`, `conj` | DC-gap ratio, pilot coherence, whole-bin offset, mirrored spectrum | lock needs `hr`<0.25 (or `pil`≥0.45 and `hr`<0.45) |
| `locked`, `frames`, `evm` | lock, pictures decoded, error vector | `evm` below −14 dB is a clean picture; −10 dB is blocky |
| `shown` | pictures on the panels | below `frames`: the picture thread is short of CPU and skips some |

### CPU

The goggles' four Cortex-A55 cores at 1.2 GHz are in-order, run 128-bit NEON at about one instruction every two
cycles, and have about 512 KB of cache between them; DJI's own programs use about 0.9 of a core. The receiver is
split into threads so that none needs a whole core, at the analog mod's priorities (SCHED_FIFO, under the radio
reader). Measured at 540p60 on the goggles from a recorded signal (`frames` decoded, every symbol):

| Thread | Work | Priority | CPU |
|---|---|---|---|
| radio reader | USB frames into the ring (`radio.c`) | FIFO 10 | 0.2 core |
| main | 4-bit unpack, DC removal, resampling to 17 MS/s (NEON) | FIFO 7 | 0.4 |
| tracker | timing, CFO, FFT (half precision, 8 lanes), pilots | FIFO 6 | 0.8 (0.6 while searching) |
| equalizer | channel estimate, cells, data link, frame assembly | FIFO 5 | 0.85 |
| picture | cells to NV12, OSD, badge | normal | 0.85 at 60 fps; skips frames when short |

Before these changes one thread did tracker, equalizer and picture: about 4 cores of work, so half the samples were
dropped and no lock held. Wideband (27 MS/s) needs about 1.6 times as much and does not keep up when locked.

Fixed 2026-12-12 (host-tested, **not yet validated on hardware**):

- Lowband L5–L8 were 4 MHz low (5506/5543/5580/5617 instead of 5510/5547/5584/5621): about 240 OFDM bins off, far
  outside the ±8 bin search, so they could never lock. L4 (5473) was missing. One table now, `view/hdz_channels.h`,
  checked against fpvDROID's by the host test.
- The 4-bit quantizer sat 1–2 octaves too low (frame peak 4–12 steps instead of ~14): −15 dB EVM on a clean
  simulated signal, as low as −11 dB with no colour; now −18.5 dB (`iq_pack.h`).
- The hook could get stuck in front of a receiver pause (every gain change): its 24-byte reads never reached a
  pause marked on a 16-byte grid, so it sent empty frames until the ring overran and lost milliseconds of samples.
- The channel search ran at 0 dB gain whatever the setting, and then started the loudest channel even with no
  HDZero signal anywhere. It also counts only hits within 12 dB of the strongest: a VTX close by leaks into the
  other channels.
- The 4-bit path never removed the receiver's DC offset (its LO leakage), which sits in the carriers around the
  centre that acquisition needs empty: no lock (host test `receiver DC`).
- The receiver needed about 4 cores of the goggles' CPU (see CPU above). On hardware since: no USB overruns and
  no decoder drops while running (before: ~700 overruns and ~500 drops every 2 s). A lock on a live VTX with
  these changes: **not yet tested** (no transmitter on during the runs).
- One antenna at a time: the stream used to take every antenna (the hook changes to the strongest as often as every
  millisecond), and each change was a step in the channel and the receiver's DC that the decoder never caught up with
  (live: the prefix found, cp 0.9, but the pilots at 0.2 and the empty centre carriers full). Now the strongest is
  picked on tuning and kept; with no lock for 3 s it is picked again (the gain kept). The AGC holds while locked but
  for clipping, and the resampler takes each frame's shift (the radio rescales its 4-bit samples as the level moves).
- From fpvDROID (2026-12-12, #89 and #90, ported to C): with no signal a try for a lock sums only its 100 new
  symbols and keeps the other 100 from the try before (every lock as it was; host test `VTX on later`), and the
  equalizer works out a symbol's share by its own power only for the few symbols whose cells are weighed by it.
  On the goggles, searching wideband: the tracker 1.04 -> 0.62 of a core.

Not changed, but limits: the hook's 3:2 decimator is linear interpolation (cheap enough for the M7 core, with some
distortion at the band edges), and 4-bit samples cap EVM near −18 dB, so LP bits (fine detail) fail before HP
bits (blocks, DC) as the link weakens.

## Build and test

```sh
# Build the tinkerglass bundle with hdzero (aarch64 + Cortex-M7 radio_hook.bin)
./tg dev build --only=hdzero

# RAM-install on connected Goggles 3 (reboot undoes it; alpha mods need --experimental)
./tg dev push hdzero --experimental
```

### Host test

Needs a checkout of [fpvDROID](https://github.com/Auburn/fpvDROID) (its synthetic transmitter and channel table):

```sh
FP=path/to/fpvDROID/native; mkdir -p /tmp/hdz
for f in view/hdz_*.c; do cc -std=c11 -O2 -ffast-math -c -Iview -Igen $f -o /tmp/hdz/$(basename $f .c).o; done
for f in tables fft; do c++ -std=c++20 -O2 -w -c -I$FP/dsp/hdz $FP/dsp/hdz/$f.cpp -o /tmp/hdz/fp_$f.o; done
c++ -std=c++20 -O2 -w -Iview -I$FP/tools -I$FP/dsp -I$FP -I$FP/dsp/hdz test/test_hdz_e2e.cpp /tmp/hdz/*.o -o /tmp/hdz/e2e && /tmp/hdz/e2e
```

### Offline replay

```sh
hdzero_view --replay recording.cs16 --rate 40000000 --band narrow --ppm frame0.ppm
```

The radio's own frames go the live path (each frame's shift, the equalizer on its own thread) and the replay says how
long it took against the samples' time and when it locked:

```sh
# on the goggles, with a signal on: the frames from the first strong one on, 16 MiB (0.8 s), to RAM
HDZ_DUMP=/tmp/r.bin hdzero_view -f 5658 --band narrow --gain 0 --osd 0
hdzero_view --replay /tmp/r.bin --band narrow      # then rm /tmp/r.bin: /tmp is 32 MiB
```

`HDZ_E2E_DUMPS=<dir>` makes the host test write every case as such a file, for a replay on the goggles' own CPU
(2026-12-12: one antenna and a VTX switched on later lock as on the host; antennas changing every millisecond never
lock; two empty-channel recordings from the goggles lock on nothing).

## Credits

- **HDZero OFDM / DataLink / Block decoder & synthetic TX**: [Auburn/fpvDROID](https://github.com/Auburn/fpvDROID) and [gilankpam/kepyur](https://github.com/gilankpam/kepyur) (GPL-2.0).
- **Sparrow2 Cortex-M7 receive hook, radio loader & Goggles 3 display**: [tinkerglass](https://github.com/tinkerglass-org/tinkerglass) (`mods/analog`) and [OpenDJI](https://github.com/LAP87/OpenDJI).
