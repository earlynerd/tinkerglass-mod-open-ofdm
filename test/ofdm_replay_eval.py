#!/usr/bin/env python3
"""
ofdm_replay_eval.py — Zero-VTX Silicon Replay & Pixel-QA Regression Gate for DJI Goggles 3.

Feeds a saved 2-antenna 27 MS/s OpenOFDM IQ capture (clean 0.35 s gapless loop window) through
REAL Sparrow2 AP (Cortex-M7) + CEVA-XC DSP silicon via `open_ofdm_view demod-batch --live-fe`,
decodes every frame to NV12 pixels via `open_ofdm_view --replay - --qa` (or live to VIDEO0 OLED
via `--video0`), enforces BOTH RF/PHY AND actual decoded pixel quality criteria (rejecting solid
color, snow, chroma noise, and frozen/corrupt frames), and optionally pulls the best/worst decoded
frames as PNGs for visual inspection.

Usage:
  python3 test/ofdm_replay_eval.py --local-iq path/to/capture.iq
  python3 test/ofdm_replay_eval.py --quick
  python3 test/ofdm_replay_eval.py --sec 3.5 --video0
  python3 test/ofdm_replay_eval.py --l1c-lite
"""
from __future__ import annotations

import argparse
import dataclasses
import re
import shutil
import struct
import subprocess
import zlib
from pathlib import Path


CANDIDATE_VIEW_BINS = (
    "/vendor/tinkerglass/current/mods/open_ofdm/bin/open_ofdm_view",
    "/data/tinkerglass/current/mods/open_ofdm/bin/open_ofdm_view",
)
DEFAULT_REMOTE_IQ = "/data/local/tmp/open_ofdm_replay.iq"
DEFAULT_LOOP_SYMS = 8949  # Exact 3 x 2983 = 21 720p60 frames (0.3500 s)
DEFAULT_FRAMES_DIR = Path(__file__).resolve().parent / "qa_frames"


def ppm_to_png(ppm_path: Path, png_path: Path) -> None:
    """Convert binary RGB P6 PPM to PNG using Python stdlib only."""
    raw = ppm_path.read_bytes()
    if not raw.startswith(b"P6"):
        raise ValueError(f"Unsupported PPM format in {ppm_path}")
    i = 2
    tokens: list[bytes] = []
    n = len(raw)
    while len(tokens) < 3 and i < n:
        while i < n and raw[i] in b" \t\r\n":
            i += 1
        if i < n and raw[i] == ord("#"):
            while i < n and raw[i] != ord("\n"):
                i += 1
            continue
        j = i
        while j < n and raw[j] not in b" \t\r\n":
            j += 1
        tokens.append(raw[i:j])
        i = j
    while i < n and raw[i] in b" \t\r\n":
        i += 1
    w, h, _maxv = int(tokens[0]), int(tokens[1]), int(tokens[2])
    rgb = raw[i : i + w * h * 3]
    stride = w * 3
    scanlines = bytearray()
    for y in range(h):
        scanlines.append(0)  # PNG filter type 0 (None)
        scanlines.extend(rgb[y * stride : (y + 1) * stride])

    def _chunk(tag: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    ihdr = struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)
    idat = zlib.compress(bytes(scanlines), level=4)
    png_path.write_bytes(b"\x89PNG\r\n\x1a\n" + _chunk(b"IHDR", ihdr) + _chunk(b"IDAT", idat) + _chunk(b"IEND", b""))


@dataclasses.dataclass
class Scenario:
    name: str
    sec: float
    cfo_hz: float = 0.0
    drift_hz_s: float = 0.0
    cp_off: int = 0
    # RF/PHY & Compute thresholds
    max_evm_db: float = -19.5
    min_fps: float = 55.0
    max_dl_bad: int = 0
    require_dl_pkts: bool = True
    max_dsp32_us: float = 1200.0
    max_avg32_us: float = 1460.0  # Includes ~320 us/32-sym batch-end flush (live stream is ~1062 us)
    max_nco_rel_err_hz: float | None = 250.0
    expect_cp_anchor_sign: int = 0  # +1 expect positive slip, -1 expect negative slip, 0 ignore
    # Decoded NV12 Pixel Quality thresholds (rejects solid color, snow, chroma blowout, corrupt frames)
    min_y_std: float = 15.0        # Rejects solid black/green/blank frames
    min_spat_r: float = 0.75       # Rejects snow/static (snow ~ 0.0..0.25, real video ~ 0.90..0.99)
    max_uv_jit: float = 10.0       # Rejects colorful snow (snow ~ 30..70, real video ~ 1.5..6.0)
    max_inter_med: float = 12.0    # Rejects temporally uncorrelated frame-to-frame snow (snow ~ 50..80)
    max_bad_vis: int = 0           # Individual decoded frames failing visual QA


DEFAULT_SUITE = [
    Scenario(
        name="baseline_static",
        sec=0.349,  # Zero-seam single pass (< loop_syms=8949 = 0.3500 s)
        cfo_hz=0.0,
        drift_hz_s=0.0,
        cp_off=0,
        max_evm_db=-20.0,
        min_fps=55.0,
        max_dl_bad=0,
        max_nco_rel_err_hz=None,  # Measures capture's natural end-of-loop drift
        max_bad_vis=0,
    ),
    Scenario(
        name="thermal_ramp_clean",
        sec=0.349,  # Zero-seam single pass: +4.5 kHz -> +5.55 kHz @ +3,000 Hz/s (2x hot VTX drift)
        cfo_hz=+4500.0,
        drift_hz_s=+3000.0,
        cp_off=0,
        max_evm_db=-20.0,
        min_fps=55.0,
        max_dl_bad=0,
        max_nco_rel_err_hz=200.0,
        max_bad_vis=0,
    ),
    Scenario(
        name="cp_offset_anchor",
        sec=0.349,  # Zero-seam single pass
        cfo_hz=-3000.0,
        drift_hz_s=0.0,
        cp_off=-8,
        max_evm_db=-20.0,
        min_fps=55.0,
        max_dl_bad=0,
        max_nco_rel_err_hz=150.0,
        expect_cp_anchor_sign=+1,
        max_bad_vis=0,
    ),
    Scenario(
        name="dsp_nco_92k_dc_hole",
        sec=0.349,  # Zero-seam single pass: LO=-92 kHz (d[29]=0) -> +92 kHz + +3.5 kHz VTX CFO in DSP NCO
        cfo_hz=+95500.0,
        drift_hz_s=+2000.0,
        cp_off=0,
        max_evm_db=-20.0,
        min_fps=55.0,
        max_dl_bad=0,
        max_nco_rel_err_hz=250.0,
        max_bad_vis=0,
    ),
    Scenario(
        name="endurance_loop_ramp",
        sec=2.10,  # 6x exact 21-frame loops -> +4.5 kHz to +12.9 kHz + 5 seam recoveries
        cfo_hz=+4500.0,
        drift_hz_s=+4000.0,
        cp_off=0,
        max_evm_db=-16.5,
        min_fps=50.0,
        max_dl_bad=20,
        max_nco_rel_err_hz=300.0,
        max_bad_vis=10,  # <= 1-2 seam-transition frames per 21-frame wrap
    ),
]


def adb_run(serial: str | None, args: list[str], check: bool = True) -> subprocess.CompletedProcess[str]:
    cmd = ["adb"] + (["-s", serial] if serial else []) + args
    return subprocess.run(cmd, text=True, capture_output=True, check=check)


def detect_view_bin(serial: str | None, explicit: str | None) -> str:
    if explicit:
        return explicit
    for path in CANDIDATE_VIEW_BINS:
        r = adb_run(serial, ["shell", f"test -x {path} && echo OK"], check=False)
        if r.returncode == 0 and "OK" in (r.stdout or ""):
            return path
    return CANDIDATE_VIEW_BINS[0]


def ensure_remote_iq(serial: str | None, remote_iq: str, local_iq: Path | None) -> None:
    res = adb_run(serial, ["shell", f"test -s {remote_iq} && stat -c %s {remote_iq}"], check=False)
    if res.returncode == 0 and res.stdout.strip().isdigit() and int(res.stdout.strip()) > 1_000_000:
        print(f"[replay] using cached device IQ: {remote_iq} ({int(res.stdout.strip()) / 1e6:.2f} MB)")
        return
    if local_iq is None or not local_iq.is_file():
        raise SystemExit(
            f"[replay] ERROR: {remote_iq} not found on device and --local-iq not provided/found."
        )
    print(f"[replay] pushing {local_iq} ({local_iq.stat().st_size / 1e6:.2f} MB) -> {remote_iq} ...")
    adb_run(serial, ["push", str(local_iq), remote_iq], check=True)


def run_scenario(
    serial: str | None,
    view_bin: str,
    remote_iq: str,
    sc: Scenario,
    offset_hz: float,
    loop_syms: int,
    video0: bool,
    l1c_lite: bool,
    base_nco_hz: float | None,
    frames_dir: Path | None = None,
    boot_path: str | None = None,
    rpc_path: str | None = None,
    ants: int = 2,
    ap_path: str | None = None,
    cp_path: str | None = None,
    l1c_path: str | None = None,
) -> tuple[bool, dict[str, object], str]:
    loop_arg = f"--loop-syms {loop_syms}" if loop_syms > 0 else ""
    lite_arg = "--l1c-lite" if (l1c_lite or l1c_path) else ""
    ant_arg = "--ant4" if ants == 4 else ("--ant1" if ants == 1 else "--ant2")
    ap_arg = f"--ap {ap_path}" if ap_path else ""
    cp_arg = f"--cp {cp_path}" if cp_path else ""
    l1c_arg = f"--l1c {l1c_path}" if l1c_path else ""
    boot_arg = f"--boot {boot_path}" if boot_path else ""
    rpc_arg = f"--rpc {rpc_path}" if rpc_path else ""
    rem_best = "/data/local/tmp/open_ofdm_qa_best.ppm"
    rem_worst = "/data/local/tmp/open_ofdm_qa_worst.ppm"
    qa_save = f"--save-best {rem_best} --save-worst {rem_worst}" if frames_dir is not None else ""
    batch_cmd = (
        f"{view_bin} demod-batch {remote_iq} {ant_arg} --offset {offset_hz:.1f} --live-fe "
        f"{lite_arg} {ap_arg} {cp_arg} {l1c_arg} {boot_arg} {rpc_arg} {loop_arg} --sec {sc.sec:.3f} "
        f"--cfo-hz {sc.cfo_hz:.1f} --drift-hz-s {sc.drift_hz_s:.1f} --cp-off {sc.cp_off} -o -"
    )
    replay_flags = f"--replay - --qa {qa_save}" + (" --video0" if video0 else "")
    pipe_cmd = f"{batch_cmd} | {view_bin} {replay_flags}"

    res = adb_run(serial, ["shell", pipe_cmd], check=False)
    out = (res.stdout or "") + "\n" + (res.stderr or "")

    m_batch = re.search(
        r"\[demod-batch\] DONE: syms=(\d+) \(([0-9.]+)s, loops=(\d+)\) in ([0-9.]+)s \| "
        r"32-sym avg=([0-9.]+) us \(([0-9.]+)% RT\) \[DSP=([0-9.]+) us\] max=([0-9.]+) us \| "
        r"slips=([+-]?\d+) relocks=(\d+) \| nco=([+-]?[0-9.]+) Hz cfo=([+-]?[0-9.]+) Hz "
        r"cp_anchor=([+-]?\d+)\(cnt=(\d+)\)",
        out,
    )
    m_dec_time = re.search(
        r"open_ofdm replay \(s2sym\): (\d+) syms \(([0-9.]+) s\) in ([0-9.]+) s",
        out,
    )
    m_dec = re.search(
        r"open_ofdm replay \(s2sym\): frames=(\d+) dropped=(\d+) locked=(\d+) mode=(\S+) "
        r"evm=([+-]?[0-9.]+)dB osd_pkts=(\d+) osd_bad=(\d+)",
        out,
    )
    m_qa = re.search(
        r"\[video-qa\] frames=(\d+) splash=(\d+) y_std=([0-9.]+) spat_r=([+-]?[0-9.]+) uv_jit=([0-9.]+) "
        r"inter_med=([0-9.]+) inter_mean=([0-9.]+) bad_vis=(\d+) frozen=(\d+)",
        out,
    )
    m_best = re.search(
        r"\[video-qa\] best=frame#(\d+) score=([+-]?[0-9.]+) y_std=([0-9.]+) spat_r=([+-]?[0-9.]+) uv_jit=([0-9.]+)",
        out,
    )
    m_worst = re.search(
        r"\[video-qa\] worst=frame#(\d+) score=([+-]?[0-9.]+) y_std=([0-9.]+) spat_r=([+-]?[0-9.]+) uv_jit=([0-9.]+)",
        out,
    )

    metrics: dict[str, object] = {}
    reasons: list[str] = []

    if res.returncode != 0 or not m_batch or not m_dec_time or not m_dec or not m_qa:
        reasons.append(f"command/parse failure (rc={res.returncode})")
        return False, metrics, "; ".join(reasons) + "\n" + out.strip()

    sim_sec = float(m_dec_time.group(2))
    frames = int(m_dec.group(1))
    dropped = int(m_dec.group(2))
    fps = frames / max(sim_sec, 1e-6)
    evm_db = float(m_dec.group(5))
    dl_ok = int(m_dec.group(6))
    dl_bad = int(m_dec.group(7))
    loops = int(m_batch.group(3))
    avg32_us = float(m_batch.group(5))
    dsp32_us = float(m_batch.group(7))
    nco_hz = float(m_batch.group(11))
    cfo_hz = float(m_batch.group(12))
    cp_tot = int(m_batch.group(13))
    cp_cnt = int(m_batch.group(14))

    qa_frames = int(m_qa.group(1))
    y_std = float(m_qa.group(3))
    spat_r = float(m_qa.group(4))
    uv_jit = float(m_qa.group(5))
    inter_med = float(m_qa.group(6))
    inter_mean = float(m_qa.group(7))
    bad_vis = int(m_qa.group(8))
    frozen = int(m_qa.group(9))

    nat_end_hz = base_nco_hz if base_nco_hz is not None else 0.0
    target_end_hz = nat_end_hz + sc.cfo_hz + sc.drift_hz_s * sim_sec
    nco_err_hz = nco_hz - target_end_hz

    metrics = {
        "sim_sec": sim_sec,
        "loops": loops,
        "frames": frames,
        "dropped": dropped,
        "fps": fps,
        "evm_db": evm_db,
        "dl_ok": dl_ok,
        "dl_bad": dl_bad,
        "avg32_us": avg32_us,
        "dsp32_us": dsp32_us,
        "nco_hz": nco_hz,
        "target_hz": target_end_hz,
        "nco_err_hz": nco_err_hz,
        "cfo_hz": cfo_hz,
        "cp_tot": cp_tot,
        "cp_cnt": cp_cnt,
        "qa_frames": qa_frames,
        "y_std": y_std,
        "spat_r": spat_r,
        "uv_jit": uv_jit,
        "inter_med": inter_med,
        "inter_mean": inter_mean,
        "bad_vis": bad_vis,
        "frozen": frozen,
    }
    if m_best:
        metrics["best"] = {
            "scenario": sc.name,
            "frame": int(m_best.group(1)),
            "score": float(m_best.group(2)),
            "y_std": float(m_best.group(3)),
            "spat_r": float(m_best.group(4)),
            "uv_jit": float(m_best.group(5)),
        }
    if m_worst:
        metrics["worst"] = {
            "scenario": sc.name,
            "frame": int(m_worst.group(1)),
            "score": float(m_worst.group(2)),
            "y_std": float(m_worst.group(3)),
            "spat_r": float(m_worst.group(4)),
            "uv_jit": float(m_worst.group(5)),
        }
    if frames_dir is not None and (m_best or m_worst):
        frames_dir.mkdir(parents=True, exist_ok=True)
        for kind, rem in (("best", rem_best), ("worst", rem_worst)):
            if kind not in metrics:
                continue
            tmp_ppm = frames_dir / f"{sc.name}_{kind}.ppm"
            out_png = frames_dir / f"{sc.name}_{kind}.png"
            pr = adb_run(serial, ["pull", rem, str(tmp_ppm)], check=False)
            if pr.returncode == 0 and tmp_ppm.is_file() and tmp_ppm.stat().st_size > 1000:
                ppm_to_png(tmp_ppm, out_png)
                tmp_ppm.unlink(missing_ok=True)
                metrics[kind]["png"] = out_png  # type: ignore[index]
        adb_run(serial, ["shell", f"rm -f {rem_best} {rem_worst}"], check=False)

    if evm_db > sc.max_evm_db:
        reasons.append(f"EVM {evm_db:.2f} dB > {sc.max_evm_db:.2f} dB")
    if fps < sc.min_fps:
        reasons.append(f"FPS {fps:.1f} < {sc.min_fps:.1f}")
    if sc.require_dl_pkts and dl_ok == 0:
        reasons.append("datalink packets=0")
    if dl_bad > sc.max_dl_bad:
        reasons.append(f"datalink bad={dl_bad} > {sc.max_dl_bad}")
    if dsp32_us > sc.max_dsp32_us:
        reasons.append(f"dsp32 {dsp32_us:.1f} us > {sc.max_dsp32_us:.1f} us")
    if avg32_us > sc.max_avg32_us:
        reasons.append(f"avg32 {avg32_us:.1f} us > {sc.max_avg32_us:.1f} us")
    if sc.max_nco_rel_err_hz is not None and abs(nco_err_hz) > sc.max_nco_rel_err_hz:
        reasons.append(f"|nco_err| {abs(nco_err_hz):.1f} Hz > {sc.max_nco_rel_err_hz:.1f} Hz")
    if sc.expect_cp_anchor_sign > 0 and cp_tot <= 0:
        reasons.append(f"cp_anchor={cp_tot:+d} expected > 0")
    elif sc.expect_cp_anchor_sign < 0 and cp_tot >= 0:
        reasons.append(f"cp_anchor={cp_tot:+d} expected < 0")
    if y_std < sc.min_y_std:
        reasons.append(f"y_std {y_std:.1f} < {sc.min_y_std:.1f} (solid/blank frame)")
    if spat_r < sc.min_spat_r:
        reasons.append(f"spat_r {spat_r:.3f} < {sc.min_spat_r:.2f} (snow/unstructured)")
    if uv_jit > sc.max_uv_jit:
        reasons.append(f"uv_jit {uv_jit:.2f} > {sc.max_uv_jit:.1f} (colorful snow)")
    if qa_frames >= 2 and inter_med > sc.max_inter_med:
        reasons.append(f"inter_med {inter_med:.2f} > {sc.max_inter_med:.1f} (unstable/noisy frames)")
    if qa_frames >= 3 and frozen >= qa_frames - 1:
        reasons.append(f"frozen={frozen}/{qa_frames - 1} (stuck frame)")
    if bad_vis > sc.max_bad_vis:
        reasons.append(f"bad_vis={bad_vis} > {sc.max_bad_vis}")

    return (len(reasons) == 0), metrics, "; ".join(reasons)


@dataclasses.dataclass
class NoSignalScenario:
    name: str
    sec: float
    freq_mhz: int = 5806  # R5 (wide 27 MS/s)
    ants: int = 4
    skip_ahead: bool = True
    catchup: bool = True
    max_ap_ovr: int = 0
    max_rdrop: int = 0
    min_rt_pct: float = 97.0
    max_proc_us: float = 1450.0
    max_restarts: int = 0
    max_abs_nco_hz: int = 1000


DEFAULT_NOSIG_SUITE = [
    NoSignalScenario(
        name="nosig_4ant_soak",
        sec=20.0,
        freq_mhz=5806,
        ants=4,
        skip_ahead=True,
        catchup=True,
    ),
    NoSignalScenario(
        name="nosig_4ant_noskip",
        sec=6.0,
        freq_mhz=5806,
        ants=4,
        skip_ahead=False,
        catchup=False,
    ),
]


def run_no_signal_scenario(
    serial: str | None,
    view_bin: str,
    sc: NoSignalScenario,
    l1c_lite: bool,
    boot_path: str | None = None,
    rpc_path: str | None = None,
    ap_path: str | None = None,
    cp_path: str | None = None,
    l1c_path: str | None = None,
) -> tuple[bool, dict[str, object], str]:
    lite_arg = "--l1c-lite" if (l1c_lite or l1c_path) else ""
    ant_arg = "--ant4" if sc.ants == 4 else ("--ant1" if sc.ants == 1 else "--ant2")
    ap_arg = f"--ap {ap_path}" if ap_path else ""
    cp_arg = f"--cp {cp_path}" if cp_path else ""
    l1c_arg = f"--l1c {l1c_path}" if l1c_path else ""
    boot_arg = f"--boot {boot_path}" if boot_path else ""
    rpc_arg = f"--rpc {rpc_path}" if rpc_path else ""
    cmd = (
        f"{view_bin} live-eval -f {sc.freq_mhz} {ant_arg} --sec {sc.sec:.1f} "
        f"--skip-ahead {1 if sc.skip_ahead else 0} --catchup {1 if sc.catchup else 0} "
        f"{lite_arg} {ap_arg} {cp_arg} {l1c_arg} {boot_arg} {rpc_arg}"
    )
    res = adb_run(serial, ["shell", cmd], check=False)
    out = (res.stdout or "") + "\n" + (res.stderr or "")

    m_done = re.search(
        r"\[live-eval\] DONE: freq=(\d+)MHz band=(\S+) ants=(\d+) dur=([0-9.]+)s "
        r"syms=(\d+) chunks=(\d+) rdrop=(\d+) ap_ovr=(\d+) ap_avg=(\d+) us "
        r"\[dsp=(\d+) ap=(\d+)\] max=(\d+) us",
        out,
    )
    m_telem = re.search(
        r"\[live-eval\] telem:.*cp=(\d+)us\((\d+)\)\s+nco=([+-]?\d+)Hz.*coh=(\d+)/1024.*ovr=(\d+)",
        out,
    )
    m_ovr = re.search(
        r"\[live-eval\] ovr-diag:.*skips=(\d+) restarts=(\d+)",
        out,
    )
    m_tuned = re.search(
        r"s2_radio: AMT Lite tuned (\d+) MHz \(lo=(\d+) kHz,",
        out,
    )
    expected_nco_hz = (int(m_tuned.group(2)) - int(m_tuned.group(1)) * 1000) * 1000 if m_tuned else 0

    metrics: dict[str, object] = {}
    reasons: list[str] = []
    if res.returncode != 0 or not m_done:
        reasons.append(f"command/parse failure (rc={res.returncode})")
        return False, metrics, "; ".join(reasons) + "\n" + out.strip()

    dur_s = float(m_done.group(4))
    chunks = int(m_done.group(6))
    rdrop = int(m_done.group(7))
    ap_ovr = int(m_done.group(8))
    ap_avg_us = int(m_done.group(9))
    dsp_avg_us = int(m_done.group(10))
    max_proc_us = int(m_done.group(12))
    expected_chunks = dur_s * (27.0e6 / (32.0 * 1056.0))
    rt_pct = 100.0 * chunks / max(expected_chunks, 1.0)
    cp_us = int(m_telem.group(1)) if m_telem else 0
    cp_cnt = int(m_telem.group(2)) if m_telem else 0
    nco_hz = int(m_telem.group(3)) if m_telem else 0
    skips = int(m_ovr.group(1)) if m_ovr else 0
    restarts = int(m_ovr.group(2)) if m_ovr else 0

    metrics = {
        "dur_s": dur_s,
        "chunks": chunks,
        "rt_pct": rt_pct,
        "rdrop": rdrop,
        "ap_ovr": ap_ovr,
        "ap_avg_us": ap_avg_us,
        "dsp_avg_us": dsp_avg_us,
        "max_proc_us": max_proc_us,
        "cp_us": cp_us,
        "cp_cnt": cp_cnt,
        "nco_hz": nco_hz,
        "skips": skips,
        "restarts": restarts,
    }

    if ap_ovr > sc.max_ap_ovr:
        reasons.append(f"ap_ovr={ap_ovr} > {sc.max_ap_ovr}")
    if rdrop > sc.max_rdrop:
        reasons.append(f"rdrop={rdrop} > {sc.max_rdrop}")
    if rt_pct < sc.min_rt_pct:
        reasons.append(f"RT {rt_pct:.1f}% < {sc.min_rt_pct:.1f}%")
    if max_proc_us > sc.max_proc_us:
        reasons.append(f"max_proc {max_proc_us} us > {sc.max_proc_us:.0f} us")
    if restarts > sc.max_restarts:
        reasons.append(f"false_restarts={restarts} > {sc.max_restarts}")
    nco_drift_hz = nco_hz - expected_nco_hz
    if abs(nco_drift_hz) > sc.max_abs_nco_hz:
        reasons.append(f"|nco_drift| {abs(nco_drift_hz)} Hz > {sc.max_abs_nco_hz} Hz (nco={nco_hz}, base={expected_nco_hz})")

    return (len(reasons) == 0), metrics, "; ".join(reasons)


def main() -> int:
    ap = argparse.ArgumentParser(description="Zero-VTX Sparrow2 silicon replay + pixel-QA regression gate.")
    ap.add_argument("--serial", default=None, help="Optional ADB device serial.")
    ap.add_argument("--view-bin", default=None, help="Device path to open_ofdm_view (auto-detects /vendor vs /data if omitted).")
    ap.add_argument("--ants", type=int, choices=(1, 2, 4), default=2, help="Antenna count (1, 2, or 4; default: 2).")
    ap.add_argument("--ap", default=None, help="Optional device path to ap_ofdm.bin.")
    ap.add_argument("--cp", default=None, help="Optional device path to cp_ofdm.bin.")
    ap.add_argument("--l1c", default=None, help="Optional device path to l1c_ofdm.bin.")
    ap.add_argument("--boot", default=None, help="Optional device path to dsp_boot.bin.")
    ap.add_argument("--rpc", default=None, help="Optional device path to dsp_rpc.bin.")
    ap.add_argument("--remote-iq", default=DEFAULT_REMOTE_IQ, help="Device path for cached 2-ant IQ capture.")
    ap.add_argument("--local-iq", type=Path, default=None, help="Host IQ file to push if missing on device.")
    ap.add_argument("--offset", type=float, default=-487000.0, help="Coarse capture LO offset Hz.")
    ap.add_argument("--loop-syms", type=int, default=DEFAULT_LOOP_SYMS, help="Exact symbol count per loop wrap (default: 8949 = 21 720p60 frames).")
    ap.add_argument("--l1c-lite", action="store_true", help="Boot standalone l1c_ofdm.bin if Sparrow2 is not already in 1209:5332 mode.")
    ap.add_argument("--quick", action="store_true", help="Run only baseline_static + thermal_ramp_clean.")
    ap.add_argument("--sec", type=float, default=None, help="Override duration (s) for all scenarios.")
    ap.add_argument("--video0", action="store_true", help="Display decoded NV12 frames live on goggles VIDEO0 OLED.")
    ap.add_argument("--frames-dir", type=Path, default=DEFAULT_FRAMES_DIR, help="Local directory to save best/worst decoded PNG frames.")
    ap.add_argument("--no-save-frames", action="store_true", help="Skip pulling best/worst decoded frames from device.")
    ap.add_argument("--no-signal-sec", type=float, default=None, help="Override no-VTX live soak duration in seconds (default: 20s, or 8s with --quick).")
    ap.add_argument("--no-signal-freq", type=int, default=5806, help="Channel frequency (MHz) for no-VTX live soak (default: 5806 = R5).")
    ap.add_argument("--skip-no-signal", action="store_true", help="Skip live no-VTX soak regression tests.")
    ap.add_argument("--no-signal-only", action="store_true", help="Run only the live no-VTX soak regression tests (skip IQ replay).")
    args = ap.parse_args()

    frames_dir = None if args.no_save_frames else args.frames_dir
    view_bin = detect_view_bin(args.serial, args.view_bin)
    if not args.no_signal_only:
        ensure_remote_iq(args.serial, args.remote_iq, args.local_iq)

    all_ok = True
    best_overall: dict[str, object] | None = None
    worst_overall: dict[str, object] | None = None
    worst_clean: dict[str, object] | None = None

    if not args.no_signal_only:
        suite = list(DEFAULT_SUITE[:2] if args.quick else DEFAULT_SUITE)
        if args.sec is not None:
            loop_s = (args.loop_syms * 1056.0 / 27.0e6) if args.loop_syms > 0 else 0.35
            nloops = max(1, int(args.sec / max(loop_s, 0.1)))
            suite = [
                dataclasses.replace(
                    s,
                    sec=args.sec,
                    max_dl_bad=max(s.max_dl_bad, nloops * 4),
                    max_bad_vis=max(s.max_bad_vis, nloops * 2),
                )
                for s in suite
            ]

        print(
            f"{'SCENARIO':<20} {'RES':<4} {'EVM':>8} {'FPS':>5} {'DL':>7} "
            f"{'YSTD':>5} {'SPAT':>6} {'UVJ':>5} {'dFRM':>5} {'BVIS':>4} "
            f"{'NCO_ERR':>8} {'CP':>6}"
        )
        print("-" * 102)

        base_nco_hz: float | None = None
        for sc in suite:
            ok, m, msg = run_scenario(
                args.serial, view_bin, args.remote_iq, sc, args.offset,
                args.loop_syms, args.video0, args.l1c_lite, base_nco_hz, frames_dir,
                args.boot, args.rpc, args.ants, args.ap, args.cp, args.l1c,
            )
            if sc.name == "baseline_static" and m:
                base_nco_hz = float(m["nco_hz"])
            if not ok:
                all_ok = False
            if m:
                if "best" in m:
                    b = m["best"]
                    assert isinstance(b, dict)
                    if best_overall is None or float(b["score"]) > float(best_overall["score"]):
                        best_overall = b
                if "worst" in m:
                    w = m["worst"]
                    assert isinstance(w, dict)
                    if worst_overall is None or float(w["score"]) < float(worst_overall["score"]):
                        worst_overall = w
                    if int(m.get("loops", 0)) <= 1 and (
                        worst_clean is None or float(w["score"]) < float(worst_clean["score"])
                    ):
                        worst_clean = w
                dl_s = f"{m['dl_ok']}/{m['dl_bad']}"
                err_s = "base" if sc.max_nco_rel_err_hz is None else f"{m['nco_err_hz']:+.0f}Hz"
                cp_s = f"{m['cp_tot']:+d}({m['cp_cnt']})"
                print(
                    f"{sc.name:<20} {'PASS' if ok else 'FAIL':<4} "
                    f"{m['evm_db']:>6.2f}dB {m['fps']:>5.1f} {dl_s:>7} "
                    f"{m['y_std']:>5.1f} {m['spat_r']:>6.3f} {m['uv_jit']:>5.2f} "
                    f"{m['inter_med']:>5.2f} {m['bad_vis']:>4d} "
                    f"{err_s:>8} {cp_s:>6}"
                )
                if not ok:
                    print(f"   -> {msg}")
            else:
                print(f"{sc.name:<20} FAIL {msg}")

        print("-" * 102)

    if not args.skip_no_signal:
        nosig_suite = [
            dataclasses.replace(
                s,
                freq_mhz=args.no_signal_freq,
                sec=(
                    args.no_signal_sec
                    if (args.no_signal_sec is not None and s.name == "nosig_4ant_soak")
                    else (8.0 if (args.quick and s.name == "nosig_4ant_soak") else s.sec)
                ),
            )
            for s in DEFAULT_NOSIG_SUITE
        ]
        print(
            f"{'NO-SIGNAL LIVE':<20} {'RES':<4} {'DUR':>6} {'RT%':>6} {'OVR':>4} "
            f"{'RDROP':>5} {'AVG_US':>7} {'DSP_US':>7} {'MAX_US':>7} {'CP_US':>7} "
            f"{'NCO_HZ':>7} {'SKIPS':>5} {'RST':>4}"
        )
        print("-" * 110)
        for nsc in nosig_suite:
            ok, m, msg = run_no_signal_scenario(
                args.serial, view_bin, nsc, args.l1c_lite,
                args.boot, args.rpc, args.ap, args.cp, args.l1c,
            )
            if not ok:
                all_ok = False
            if m:
                print(
                    f"{nsc.name:<20} {'PASS' if ok else 'FAIL':<4} "
                    f"{m['dur_s']:>5.1f}s {m['rt_pct']:>5.1f}% {m['ap_ovr']:>4d} "
                    f"{m['rdrop']:>5d} {m['ap_avg_us']:>6d}u {m['dsp_avg_us']:>6d}u "
                    f"{m['max_proc_us']:>6d}u {m['cp_us']:>6d}u "
                    f"{m['nco_hz']:>+6d} {m['skips']:>5d} {m['restarts']:>4d}"
                )
                if not ok:
                    print(f"   -> {msg}")
            else:
                print(f"{nsc.name:<20} FAIL {msg}")
        print("-" * 110)
    if frames_dir is not None:
        for label, item, fname in (
            ("BEST", best_overall, "best.png"),
            ("WORST", worst_overall, "worst.png"),
            ("WORST_CLEAN", worst_clean, "worst_clean.png"),
        ):
            if item and "png" in item:
                dst = frames_dir / fname
                shutil.copy2(Path(item["png"]), dst)
                print(
                    f"[frames] {label:<11}: {dst}  "
                    f"({item['scenario']} frame#{item['frame']} score={item['score']:+.3f} "
                    f"y_std={item['y_std']:.1f} spat_r={item['spat_r']:.3f} uv_jit={item['uv_jit']:.2f})"
                )
    print(f"[ofdm_replay_eval] OVERALL: {'PASS' if all_ok else 'FAIL'}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
