#!/usr/bin/env python3
"""
ofdm_live_eval.py — Live OTA Pixel-QA & Continuous-Stretch Regression Gate for DJI Goggles 3.

Runs ONE short, fixed-duration live capture through the REAL Sparrow2 Phase C receive pipeline
(`open_ofdm_view live-eval`: RFIC + RXDFE + AP + CEVA-XC DSP + USB 3.0 + host NV12 decoder),
immediately prints a banner when RF capture finishes so you can unplug a hot VTX right away,
then evaluates the ACTUAL decoded NV12 video frames — rejecting full snow, partial snowy bands,
blank/frozen frames, and choppy dropouts, and gating on continuous unbroken non-snow stretches
rather than peak framerate.

Usage:
  python3 test/ofdm_live_eval.py --freq 5917 --sec 8
  python3 test/ofdm_live_eval.py --freq 5917 --sec 8 --video0
  python3 test/ofdm_live_eval.py --freq 5917 --sec 8 --dump-s2sym /data/local/tmp/live_r8.s2sym
"""
from __future__ import annotations

import argparse
import re
import subprocess
import sys
from pathlib import Path

from ofdm_replay_eval import ppm_to_png

CANDIDATE_VIEW_BINS = (
    "/vendor/tinkerglass/current/mods/open_ofdm/bin/open_ofdm_view",
    "/data/tinkerglass/current/mods/open_ofdm/bin/open_ofdm_view",
)
DEFAULT_FRAMES_DIR = Path(__file__).resolve().parent / "live_qa_frames"


def adb_cmd(serial: str | None, args: list[str]) -> list[str]:
    return ["adb"] + (["-s", serial] if serial else []) + args


def adb_run(serial: str | None, args: list[str], check: bool = False) -> subprocess.CompletedProcess[str]:
    return subprocess.run(adb_cmd(serial, args), text=True, capture_output=True, check=check)


def detect_view_bin(serial: str | None, explicit: str | None) -> str:
    if explicit:
        return explicit
    for path in CANDIDATE_VIEW_BINS:
        r = adb_run(serial, ["shell", f"test -x {path} && echo OK"])
        if r.returncode == 0 and "OK" in (r.stdout or ""):
            return path
    return CANDIDATE_VIEW_BINS[0]


def expected_fps_for_mode(mode: str) -> float:
    m = mode.lower()
    if "1080" in m:
        return 30.0
    if "90" in m:
        return 90.0
    return 60.0


def parse_live_output(out: str) -> dict[str, object]:
    m: dict[str, object] = {}

    m_done = re.search(
        r"\[live-eval\] DONE: freq=(\d+)MHz band=(\S+) ants=(\d+) dur=([0-9.]+)s "
        r"syms=(\d+) chunks=(\d+) rdrop=(\d+) ap_ovr=(\d+) ap_avg=(\d+) us "
        r"\[dsp=(\d+) ap=(\d+)\] max=(\d+) us",
        out,
    )
    if m_done:
        m.update({
            "freq_mhz": int(m_done.group(1)),
            "band": m_done.group(2),
            "ants": int(m_done.group(3)),
            "dur_s": float(m_done.group(4)),
            "syms": int(m_done.group(5)),
            "chunks": int(m_done.group(6)),
            "rdrop": int(m_done.group(7)),
            "ap_ovr": int(m_done.group(8)),
            "ap_avg_us": int(m_done.group(9)),
            "ap_dsp_us": int(m_done.group(10)),
            "ap_cpu_us": int(m_done.group(11)),
            "ap_max_us": int(m_done.group(12)),
        })

    m_dec = re.search(
        r"\[live-eval\] decode: frames=(\d+) dropped=(\d+) held=(\d+) pic_rep=(\d+) "
        r"locked=(\d+) mode=(\S+) evm=([+-]?[0-9.]+)dB osd_pkts=(\d+) osd_bad=(\d+)",
        out,
    )
    if m_dec:
        m.update({
            "dec_frames": int(m_dec.group(1)),
            "dec_dropped": int(m_dec.group(2)),
            "dec_held": int(m_dec.group(3)),
            "pic_rep": int(m_dec.group(4)),
            "locked": int(m_dec.group(5)),
            "mode": m_dec.group(6),
            "evm_db": float(m_dec.group(7)),
            "osd_pkts": int(m_dec.group(8)),
            "osd_bad": int(m_dec.group(9)),
        })

    m_tm4 = re.search(
        r"\[live-eval\] telem: state=(\d+) "
        r"A0=([+-]?\d+)dB\(rms=(\d+) pk=(\d+)\) A1=([+-]?\d+)dB\(rms=(\d+) pk=(\d+)\) "
        r"A2=([+-]?\d+)dB\(rms=(\d+) pk=(\d+)\) A3=([+-]?\d+)dB\(rms=(\d+) pk=(\d+)\) "
        r"clip=(0x[0-9a-fA-F]+) share=(\d+)/(\d+)/(\d+)/(\d+) cp=(\d+)us\((\d+)\) "
        r"nco=([+-]?\d+)Hz cfo=([+-]?\d+)Hz coh=(\d+)/1024 slip=([+-]?\d+)\(cnt=(\d+) rev=(\d+)\) "
        r"agc=(\d+) ovr=(\d+)",
        out,
    )
    if m_tm4:
        m["telem"] = {
            "ants": 4,
            "state": int(m_tm4.group(1)),
            "gA0": int(m_tm4.group(2)), "rms_a0": int(m_tm4.group(3)), "pk_a0": int(m_tm4.group(4)),
            "gA1": int(m_tm4.group(5)), "rms_a1": int(m_tm4.group(6)), "pk_a1": int(m_tm4.group(7)),
            "gA2": int(m_tm4.group(8)), "rms_a2": int(m_tm4.group(9)), "pk_a2": int(m_tm4.group(10)),
            "gA3": int(m_tm4.group(11)), "rms_a3": int(m_tm4.group(12)), "pk_a3": int(m_tm4.group(13)),
            "clip_mask": int(m_tm4.group(14), 16),
            "share": (int(m_tm4.group(15)), int(m_tm4.group(16)), int(m_tm4.group(17)), int(m_tm4.group(18))),
            "cp_us": int(m_tm4.group(19)),
            "cp_builds": int(m_tm4.group(20)),
            "nco_hz": int(m_tm4.group(21)),
            "cfo_hz": int(m_tm4.group(22)),
            "coh": int(m_tm4.group(23)),
            "slip": int(m_tm4.group(24)),
            "slip_cnt": int(m_tm4.group(25)),
            "slip_rev": int(m_tm4.group(26)),
            "agc": int(m_tm4.group(27)),
            "ovr": int(m_tm4.group(28)),
        }
    else:
        m_tm = re.search(
            r"\[live-eval\] telem: state=(\d+) gA2=([+-]?\d+)\(rms=(\d+) pk=(\d+)\) "
            r"gA3=([+-]?\d+)\(rms=(\d+) pk=(\d+)\)(?: clip=0x[0-9a-fA-F]+ cp=\d+us\(\d+\))? "
            r"nco=([+-]?\d+)Hz cfo=([+-]?\d+)Hz "
            r"coh=(\d+)/1024 slip=([+-]?\d+)\(cnt=(\d+) rev=(\d+)\) agc=(\d+) ovr=(\d+)",
            out,
        )
        if m_tm:
            m["telem"] = {
                "ants": 2,
                "state": int(m_tm.group(1)),
                "gA2": int(m_tm.group(2)),
                "rms_a2": int(m_tm.group(3)),
                "pk_a2": int(m_tm.group(4)),
                "gA3": int(m_tm.group(5)),
                "rms_a3": int(m_tm.group(6)),
                "pk_a3": int(m_tm.group(7)),
                "nco_hz": int(m_tm.group(8)),
                "cfo_hz": int(m_tm.group(9)),
                "coh": int(m_tm.group(10)),
                "slip": int(m_tm.group(11)),
                "slip_cnt": int(m_tm.group(12)),
                "slip_rev": int(m_tm.group(13)),
                "agc": int(m_tm.group(14)),
                "ovr": int(m_tm.group(15)),
            }

    m_qa = re.search(
        r"\[video-qa\] frames=(\d+) splash=(\d+) y_std=([0-9.]+) spat_r=([+-]?[0-9.]+) "
        r"uv_jit=([0-9.]+) inter_med=([0-9.]+) inter_mean=([0-9.]+) bad_vis=(\d+) frozen=(\d+)",
        out,
    )
    if m_qa:
        m.update({
            "qa_frames": int(m_qa.group(1)),
            "splash": int(m_qa.group(2)),
            "y_std": float(m_qa.group(3)),
            "spat_r": float(m_qa.group(4)),
            "uv_jit": float(m_qa.group(5)),
            "inter_med": float(m_qa.group(6)),
            "inter_mean": float(m_qa.group(7)),
            "bad_vis": int(m_qa.group(8)),
            "frozen": int(m_qa.group(9)),
        })

    m_runs = re.search(
        r"\[video-qa-runs\] clean=(\d+)/(\d+) snow=(\d+) "
        r"\(blank=(\d+) spat=(\d+) uv=(\d+) tile=(\d+) flick=(\d+)\) "
        r"spat_rv=([+-]?[0-9.]+) snow_tile=([0-9.]+)% "
        r"longest_run=(\d+) \(([0-9.]+)s @ ([0-9.]+)\.\.([0-9.]+)s\) "
        r"runs=(\d+) gaps=(\d+) ttfc=([+-]?[0-9.]+)ms ttsl=([+-]?[0-9.]+)ms dur=([0-9.]+)s",
        out,
    )
    if m_runs:
        m.update({
            "clean_frames": int(m_runs.group(1)),
            "runs_total_frames": int(m_runs.group(2)),
            "snow_frames": int(m_runs.group(3)),
            "bad_blank": int(m_runs.group(4)),
            "bad_spat": int(m_runs.group(5)),
            "bad_uv": int(m_runs.group(6)),
            "bad_tile": int(m_runs.group(7)),
            "bad_flick": int(m_runs.group(8)),
            "spat_rv": float(m_runs.group(9)),
            "snow_tile_pct": float(m_runs.group(10)),
            "longest_run_frames": int(m_runs.group(11)),
            "longest_run_s": float(m_runs.group(12)),
            "longest_run_start_s": float(m_runs.group(13)),
            "longest_run_end_s": float(m_runs.group(14)),
            "run_count": int(m_runs.group(15)),
            "drop_gaps": int(m_runs.group(16)),
            "ttfc_ms": float(m_runs.group(17)),
            "ttsl_ms": float(m_runs.group(18)),
            "qa_dur_s": float(m_runs.group(19)),
        })

    for kind in ("best", "worst"):
        mk = re.search(
            rf"\[video-qa\] {kind}=frame#(\d+) score=([+-]?[0-9.]+) y_std=([0-9.]+) "
            r"spat_r=([+-]?[0-9.]+) uv_jit=([0-9.]+)",
            out,
        )
        if mk:
            m[kind] = {
                "frame": int(mk.group(1)),
                "score": float(mk.group(2)),
                "y_std": float(mk.group(3)),
                "spat_r": float(mk.group(4)),
                "uv_jit": float(mk.group(5)),
            }

    m_mid = re.search(
        r"\[video-qa\] mid=frame#(\d+) t=([0-9.]+)s y_std=([0-9.]+) "
        r"spat_r=([+-]?[0-9.]+) spat_rv=([+-]?[0-9.]+) uv_jit=([0-9.]+) snow_tile=([0-9.]+)%",
        out,
    )
    if m_mid:
        m["mid"] = {
            "frame": int(m_mid.group(1)),
            "t_s": float(m_mid.group(2)),
            "y_std": float(m_mid.group(3)),
            "spat_r": float(m_mid.group(4)),
            "spat_rv": float(m_mid.group(5)),
            "uv_jit": float(m_mid.group(6)),
            "snow_tile_pct": float(m_mid.group(7)),
        }

    m_csi = re.search(r"\[live-eval\] csi-snap: (.+)", out)
    if m_csi:
        m["csi_line"] = m_csi.group(1).strip()
    m_ovr = re.search(r"\[live-eval\] ovr-diag: (.+)", out)
    if m_ovr:
        m["ovr_line"] = m_ovr.group(1).strip()

    secs = []
    for ms in re.finditer(
        r"\[video-qa-sec\] t=(\d+)\.\.(\d+)s clean=(\d+)/(\d+) snow=(\d+) "
        r"spat=([+-]?[0-9.]+) uv=([0-9.]+) snow_t=([0-9.]+)% gap=([0-9.]+)ms evm=([+-]?[0-9.]+)dB",
        out,
    ):
        secs.append({
            "t0": int(ms.group(1)),
            "t1": int(ms.group(2)),
            "clean": int(ms.group(3)),
            "total": int(ms.group(4)),
            "snow": int(ms.group(5)),
            "spat_r": float(ms.group(6)),
            "uv_jit": float(ms.group(7)),
            "snow_tile_pct": float(ms.group(8)),
            "max_gap_ms": float(ms.group(9)),
            "evm_db": float(ms.group(10)),
        })
    m["secs"] = secs
    return m


def evaluate(m: dict[str, object], args: argparse.Namespace) -> tuple[bool, list[str], dict[str, float]]:
    reasons: list[str] = []
    derived: dict[str, float] = {}

    if "dur_s" not in m or "qa_frames" not in m or "clean_frames" not in m:
        reasons.append("incomplete capture output (missing live-eval / video-qa-runs summary)")
        return False, reasons, derived

    dur_s = float(m["dur_s"])
    mode = str(m.get("mode", "?"))
    exp_fps = expected_fps_for_mode(mode)
    qa_frames = int(m["qa_frames"])
    clean_frames = int(m["clean_frames"])
    snow_frames = int(m["snow_frames"])
    longest_run_s = float(m["longest_run_s"])
    longest_run_frames = int(m["longest_run_frames"])
    ttfc_ms = float(m["ttfc_ms"])
    ttsl_ms = float(m["ttsl_ms"])
    y_std = float(m["y_std"])
    spat_r = float(m["spat_r"])
    spat_rv = float(m["spat_rv"])
    uv_jit = float(m["uv_jit"])
    snow_tile_pct = float(m["snow_tile_pct"])
    frozen = int(m["frozen"])
    rdrop = int(m["rdrop"])
    ap_ovr = int(m["ap_ovr"])
    ap_avg_us = int(m["ap_avg_us"])
    pic_rep = int(m.get("pic_rep", 0))
    evm_db = float(m.get("evm_db", 0.0))

    steady_s = max(0.5, dur_s - (ttfc_ms * 1e-3 if ttfc_ms >= 0.0 else 0.0))
    steady_exp = max(1.0, steady_s * exp_fps)
    steady_clean_pct = 100.0 * clean_frames / steady_exp
    snow_pct = (100.0 * snow_frames / qa_frames) if qa_frames > 0 else 100.0
    clean_fps_overall = clean_frames / max(dur_s, 1e-6)

    derived = {
        "exp_fps": exp_fps,
        "steady_s": steady_s,
        "steady_clean_pct": steady_clean_pct,
        "snow_pct": snow_pct,
        "clean_fps_overall": clean_fps_overall,
    }

    min_run_s = args.min_run_sec if args.min_run_sec is not None else min(4.0, max(2.0, 0.50 * dur_s))

    # 1. Continuous non-snow stretch gates (primary acceptance criteria)
    if clean_frames == 0:
        reasons.append(f"ZERO clean non-snow frames decoded (total={qa_frames}, snow={snow_frames})")
    if longest_run_s < min_run_s:
        reasons.append(
            f"longest continuous clean stretch {longest_run_s:.2f}s ({longest_run_frames}f) < {min_run_s:.2f}s"
        )
    if ttsl_ms < 0.0:
        reasons.append("never achieved sustained clean lock (>=30 consecutive clean frames)")
    elif ttsl_ms > args.max_ttsl_ms:
        reasons.append(f"time to sustained lock {ttsl_ms:.0f}ms > {args.max_ttsl_ms:.0f}ms")
    if steady_clean_pct < args.min_steady_clean_pct:
        reasons.append(
            f"steady-state clean yield {steady_clean_pct:.1f}% < {args.min_steady_clean_pct:.1f}% "
            f"({clean_frames} clean over {steady_s:.2f}s @ {exp_fps:.0f}fps)"
        )
    if snow_pct > args.max_snow_pct:
        reasons.append(
            f"snow/corrupt frame ratio {snow_pct:.1f}% ({snow_frames}/{qa_frames}) > {args.max_snow_pct:.1f}%"
        )

    # 2. Decoded pixel quality gates
    if qa_frames > 0:
        if y_std < args.min_y_std:
            reasons.append(f"y_std {y_std:.1f} < {args.min_y_std:.1f} (blank/solid image)")
        if spat_r < args.min_spat_r:
            reasons.append(f"spat_r {spat_r:.3f} < {args.min_spat_r:.2f} (horizontal snow/static)")
        if spat_rv < args.min_spat_rv:
            reasons.append(f"spat_rv {spat_rv:.3f} < {args.min_spat_rv:.2f} (vertical tearing/snow)")
        if uv_jit > args.max_uv_jit:
            reasons.append(f"uv_jit {uv_jit:.2f} > {args.max_uv_jit:.1f} (chroma snow)")
        if snow_tile_pct > args.max_snow_tile_pct:
            reasons.append(f"snow_tile {snow_tile_pct:.1f}% > {args.max_snow_tile_pct:.1f}% (snowy bands/blocks)")
        if clean_frames >= 10 and frozen >= clean_frames // 2:
            reasons.append(f"frozen={frozen}/{clean_frames} (stuck frame buffer)")

    # 3. Real-time Sparrow2 RF/DSP health gates
    if rdrop > 0:
        reasons.append(f"USB ring drops rdrop={rdrop} > 0")
    if ap_ovr > 0:
        reasons.append(f"Sparrow2 RXDFE overruns ap_ovr={ap_ovr} > 0")
    if ap_avg_us > args.max_ap_avg_us:
        reasons.append(f"ap_avg {ap_avg_us} us > {args.max_ap_avg_us} us (exceeds real-time budget)")
    if evm_db == 0.0 or evm_db > args.max_evm_db:
        reasons.append(f"EVM {evm_db:.2f} dB > {args.max_evm_db:.2f} dB")
    if pic_rep > max(2, int(dur_s)):
        reasons.append(f"host NV12 pic_rep={pic_rep} (decoder fell behind)")

    return (len(reasons) == 0), reasons, derived


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Live OTA Sparrow2 pixel-QA & continuous non-snow stretch regression gate."
    )
    ap.add_argument("--serial", default=None, help="Optional ADB device serial.")
    ap.add_argument("--view-bin", default=None, help="Device path to open_ofdm_view (auto-detected if omitted).")
    ap.add_argument("-f", "--freq", type=int, default=5917, help="Channel frequency in MHz (default: 5917 = R8).")
    ap.add_argument("--band", choices=("wide", "narrow"), default="wide", help="OFDM band (default: wide).")
    ap.add_argument("--ant", type=int, choices=(1, 2, 4), default=2, help="Number of RX antennas (default: 2; 4 implies --l1c-lite).")
    ap.add_argument("--gain", type=int, default=12, help="Initial RF gain dB (default: 12).")
    ap.add_argument("--nco", type=int, choices=(0, 1), default=1, help="Enable +500 kHz RXDFE NCO (default: 1).")
    ap.add_argument("--iqmc", type=int, choices=(0, 1, 2), default=None, help="IQMC mode: 0=off, 1=AUTO_IQMC, 2=neutral (default: view default = 2).")
    ap.add_argument("--lo-offset-khz", type=int, default=None, help="Sparrow2 LO offset kHz (-500..500; default: -92 wide / -58 narrow).")
    ap.add_argument("--track", type=int, default=None, help="Demod tracking bitmask (default: auto = 12 for 2-ant, 10 for 1-ant).")
    ap.add_argument("--gain-hold", type=int, default=None, help="Hold RF gain fixed at dB (-15..45) for bench A/B tests.")
    ap.add_argument("--slip", type=int, choices=(0, 1), default=None, help="Toggle S2_DEMOD_SLIP (default: 1).")
    ap.add_argument("--level", type=int, choices=(0, 1), default=None, help="Toggle S2_DEMOD_LEVEL (default: 1).")
    ap.add_argument("--agc-peaks", type=int, choices=(0, 1), default=None, help="Toggle glitch-filtered peak AGC (default: 1).")
    ap.add_argument("--sec", type=float, default=8.0, help="Live capture duration in seconds (default: 8.0).")
    ap.add_argument("--video0", action="store_true", help="Also render live decoded NV12 video on goggles OLED.")
    ap.add_argument("--l1c-lite", action="store_true", help="Test WIP standalone l1c_ofdm.bin instead of stock L1C.")
    ap.add_argument("--ap", default=None, help="Optional device path to ap_ofdm.bin.")
    ap.add_argument("--cp", default=None, help="Optional device path to cp_ofdm.bin.")
    ap.add_argument("--l1c", default=None, help="Optional device path to l1c_ofdm.bin (implies --l1c-lite).")
    ap.add_argument("--boot", default=None, help="Optional device path to dsp_boot.bin.")
    ap.add_argument("--rpc", default=None, help="Optional device path to dsp_rpc.bin.")
    ap.add_argument("--dump-s2sym", default=None, help="Optional device path to save live .s2sym for offline replay.")
    ap.add_argument("--frames-dir", type=Path, default=DEFAULT_FRAMES_DIR, help="Local dir for best/mid/worst PNGs.")
    ap.add_argument("--no-save-frames", action="store_true", help="Skip pulling best/mid/worst frames.")
    # Gate thresholds
    ap.add_argument("--min-run-sec", type=float, default=None, help="Min unbroken clean stretch (s). Default: min(4.0, 0.5*sec).")
    ap.add_argument("--max-ttsl-ms", type=float, default=2500.0, help="Max time to sustained lock (ms, default: 2500).")
    ap.add_argument("--min-steady-clean-pct", type=float, default=80.0, help="Min clean frame yield after lock (%, default: 80).")
    ap.add_argument("--max-snow-pct", type=float, default=5.0, help="Max snow/corrupt decoded frame % (default: 5.0).")
    ap.add_argument("--max-evm-db", type=float, default=-13.0, help="Max allowed average EVM dB (default: -13.0).")
    ap.add_argument("--max-ap-avg-us", type=int, default=1250, help="Max Sparrow2 32-sym avg us (default: 1250).")
    ap.add_argument("--min-y-std", type=float, default=15.0, help="Min luma std (default: 15.0).")
    ap.add_argument("--min-spat-r", type=float, default=0.78, help="Min horizontal spatial corr (default: 0.78).")
    ap.add_argument("--min-spat-rv", type=float, default=0.65, help="Min vertical spatial corr (default: 0.65).")
    ap.add_argument("--max-uv-jit", type=float, default=10.0, help="Max chroma neighbor jitter (default: 10.0).")
    ap.add_argument("--max-snow-tile-pct", type=float, default=8.0, help="Max mean snowy tile % (default: 8.0).")
    args = ap.parse_args()

    view_bin = detect_view_bin(args.serial, args.view_bin)
    frames_dir = None if args.no_save_frames else args.frames_dir
    rem_best = "/data/local/tmp/open_ofdm_live_best.ppm"
    rem_mid = "/data/local/tmp/open_ofdm_live_mid.ppm"
    rem_worst = "/data/local/tmp/open_ofdm_live_worst.ppm"

    parts = [
        view_bin,
        "live-eval",
        f"--freq {args.freq}",
        f"--band {args.band}",
        "--ant4" if args.ant == 4 else ("--ant2" if args.ant == 2 else "--ant1"),
        f"--gain {args.gain}",
        f"--nco {args.nco}",
        f"--sec {args.sec:.2f}",
    ]
    if args.video0:
        parts.append("--video0")
    if args.l1c_lite:
        parts.append("--l1c-lite")
    if args.ap:
        parts.append(f"--ap {args.ap}")
    if args.cp:
        parts.append(f"--cp {args.cp}")
    if args.l1c:
        parts.append(f"--l1c {args.l1c}")
    if args.boot:
        parts.append(f"--boot {args.boot}")
    if args.rpc:
        parts.append(f"--rpc {args.rpc}")
    if args.iqmc is not None:
        parts.append(f"--iqmc {args.iqmc}")
    if args.lo_offset_khz is not None:
        parts.append(f"--lo-offset-khz {args.lo_offset_khz}")
    if args.track is not None:
        parts.append(f"--track {args.track}")
    if args.gain_hold is not None:
        parts.append(f"--gain-hold {args.gain_hold}")
    if args.slip is not None:
        parts.append(f"--slip {args.slip}")
    if args.level is not None:
        parts.append(f"--level {args.level}")
    if args.agc_peaks is not None:
        parts.append(f"--agc-peaks {args.agc_peaks}")
    if args.dump_s2sym:
        parts.append(f"--dump-s2sym {args.dump_s2sym}")
    if frames_dir is not None:
        parts.append(f"--save-best {rem_best} --save-mid {rem_mid} --save-worst {rem_worst}")

    shell_cmd = " ".join(parts)
    print(f"[live-eval] starting {args.sec:.1f}s live OTA capture on {args.freq} MHz ({args.band}, {args.ant}-ant)...", flush=True)

    proc = subprocess.Popen(
        adb_cmd(args.serial, ["shell", shell_cmd]),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
    )
    lines: list[str] = []
    announced_unplug = False
    assert proc.stdout is not None
    for line in proc.stdout:
        lines.append(line)
        if not announced_unplug and "CAPTURE_DONE" in line:
            announced_unplug = True
            print("\n" + "=" * 72, flush=True)
            print(">>> RF CAPTURE COMPLETE — SAFE TO UNPLUG WHOOP / VTX NOW <<<", flush=True)
            print("=" * 72 + "\n", flush=True)
    rc = proc.wait()
    if not announced_unplug:
        print("\n" + "=" * 72, flush=True)
        print(">>> LIVE RUN ENDED — SAFE TO UNPLUG WHOOP / VTX NOW <<<", flush=True)
        print("=" * 72 + "\n", flush=True)

    out = "".join(lines)
    m = parse_live_output(out)
    ok, reasons, d = evaluate(m, args)

    # Pull best / mid / worst PNGs offline (whoop already off!)
    saved_pngs: list[tuple[str, Path, str]] = []
    if frames_dir is not None:
        frames_dir.mkdir(parents=True, exist_ok=True)
        for kind, rem, out_name in (
            ("best", rem_best, "live_best.png"),
            ("mid", rem_mid, "live_mid_stretch.png"),
            ("worst", rem_worst, "live_worst.png"),
        ):
            tmp_ppm = frames_dir / f"{kind}.ppm"
            out_png = frames_dir / out_name
            pr = adb_run(args.serial, ["pull", rem, str(tmp_ppm)])
            if pr.returncode == 0 and tmp_ppm.is_file() and tmp_ppm.stat().st_size > 1000:
                ppm_to_png(tmp_ppm, out_png)
                tmp_ppm.unlink(missing_ok=True)
                info = ""
                if kind in m and isinstance(m[kind], dict):
                    item = m[kind]
                    assert isinstance(item, dict)
                    if kind == "mid":
                        info = (
                            f"frame#{item['frame']} t={item['t_s']:.2f}s y_std={item['y_std']:.1f} "
                            f"spat={item['spat_r']:.3f}/{item['spat_rv']:.3f} uv={item['uv_jit']:.2f} "
                            f"snow_t={item['snow_tile_pct']:.1f}%"
                        )
                    else:
                        info = (
                            f"frame#{item['frame']} score={item['score']:+.3f} y_std={item['y_std']:.1f} "
                            f"spat={item['spat_r']:.3f} uv={item['uv_jit']:.2f}"
                        )
                saved_pngs.append((kind.upper(), out_png, info))
        adb_run(args.serial, ["shell", f"rm -f {rem_best} {rem_mid} {rem_worst}"])

    # Pretty summary
    if "dur_s" in m:
        print(
            f"[RF/DSP]  {m['freq_mhz']}MHz {m['band']} {m['ants']}-ant | dur={m['dur_s']:.2f}s | "
            f"mode={m.get('mode', '?')} evm={m.get('evm_db', 0.0):.2f}dB | "
            f"ap_avg={m['ap_avg_us']}us (dsp={m['ap_dsp_us']} ap={m['ap_cpu_us']} max={m['ap_max_us']}) | "
            f"rdrop={m['rdrop']} ovr={m['ap_ovr']} pic_rep={m.get('pic_rep', 0)} "
            f"osd={m.get('osd_pkts', 0)}/{m.get('osd_bad', 0)}"
        )
    if "telem" in m and isinstance(m["telem"], dict):
        tm = m["telem"]
        if tm.get("ants") == 4:
            sh = tm["share"]
            print(
                f"[TELEM]   state={tm['state']} "
                f"A0={tm['gA0']:+d}dB(rms={tm['rms_a0']} pk={tm['pk_a0']}) "
                f"A1={tm['gA1']:+d}dB(rms={tm['rms_a1']} pk={tm['pk_a1']}) "
                f"A2={tm['gA2']:+d}dB(rms={tm['rms_a2']} pk={tm['pk_a2']}) "
                f"A3={tm['gA3']:+d}dB(rms={tm['rms_a3']} pk={tm['pk_a3']}) | "
                f"clip=0x{tm['clip_mask']:x} share={sh[0]}/{sh[1]}/{sh[2]}/{sh[3]} "
                f"cp={tm['cp_us']}us({tm['cp_builds']}) | "
                f"nco={tm['nco_hz']:+d}Hz cfo={tm['cfo_hz']:+d}Hz coh={tm['coh']}/1024 "
                f"slip={tm['slip']:+d}(cnt={tm['slip_cnt']} rev={tm['slip_rev']}) agc={tm['agc']}"
            )
        else:
            print(
                f"[TELEM]   state={tm['state']} gA2={tm['gA2']:+d}dB(rms={tm['rms_a2']} pk={tm['pk_a2']}) "
                f"gA3={tm['gA3']:+d}dB(rms={tm['rms_a3']} pk={tm['pk_a3']}) | "
                f"nco={tm['nco_hz']:+d}Hz cfo={tm['cfo_hz']:+d}Hz coh={tm['coh']}/1024 "
                f"slip={tm['slip']:+d}(cnt={tm['slip_cnt']} rev={tm['slip_rev']}) agc={tm['agc']}"
            )
    if "csi_line" in m:
        print(f"[CSI]     {m['csi_line']}")
    if "ovr_line" in m:
        print(f"[DIAG]    {m['ovr_line']}")
    if "clean_frames" in m:
        print(
            f"[STRETCH] longest_clean={m['longest_run_s']:.2f}s ({m['longest_run_frames']} frames @ "
            f"{m['longest_run_start_s']:.2f}..{m['longest_run_end_s']:.2f}s) | "
            f"runs={m['run_count']} gaps={m['drop_gaps']} | "
            f"ttfc={m['ttfc_ms']:.0f}ms ttsl={m['ttsl_ms']:.0f}ms"
        )
        print(
            f"[FRAMES]  clean={m['clean_frames']}/{m['qa_frames']} "
            f"(steady_yield={d.get('steady_clean_pct', 0.0):.1f}% @ {d.get('exp_fps', 60.0):.0f}fps, "
            f"snow={m['snow_frames']} [{d.get('snow_pct', 0.0):.1f}%]: "
            f"blank={m['bad_blank']} spat={m['bad_spat']} uv={m['bad_uv']} "
            f"tile={m['bad_tile']} flick={m['bad_flick']}) | "
            f"dropped={m.get('dec_dropped', 0)} frozen={m['frozen']}"
        )
        print(
            f"[PIXELS]  y_std={m['y_std']:.1f} spat_r={m['spat_r']:.3f} spat_rv={m['spat_rv']:.3f} "
            f"uv_jit={m['uv_jit']:.2f} snow_tile={m['snow_tile_pct']:.1f}% inter_med={m['inter_med']:.2f}"
        )

    secs = m.get("secs", [])
    if isinstance(secs, list) and secs:
        print("\nPER-SECOND TIMELINE:")
        print(f"  {'SEC':<7} {'CLEAN/TOT':>10} {'SNOW':>5} {'SPAT_R':>7} {'UV_JIT':>7} {'SNOW_T':>7} {'MAXGAP':>7} {'EVM':>8}")
        print("  " + "-" * 66)
        for s in secs:
            print(
                f"  {s['t0']:>2d}..{s['t1']:<2d}s {s['clean']:>4d}/{s['total']:<5d} "
                f"{s['snow']:>5d} {s['spat_r']:>7.3f} {s['uv_jit']:>7.2f} "
                f"{s['snow_tile_pct']:>6.1f}% {s['max_gap_ms']:>5.0f}ms {s['evm_db']:>6.1f}dB"
            )

    if saved_pngs:
        print("\nSAVED DECODED FRAMES:")
        for label, p, info in saved_pngs:
            print(f"  [{label:<5}] {p}  ({info})")

    print()
    if rc != 0:
        reasons.append(f"device live-eval returned rc={rc}")
        ok = False
    if not ok:
        print("[ofdm_live_eval] FAIL:")
        for r in reasons:
            print(f"  - {r}")
        if "dur_s" not in m:
            print("\n--- raw device output ---")
            print(out.strip())
    else:
        print("[ofdm_live_eval] OVERALL: PASS")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
