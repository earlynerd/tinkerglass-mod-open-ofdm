#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""
build_ap_ofdm.py — Reproducible hard-float (FPv5-SP) builder for assets/ap_ofdm.bin.

Temporary bridge while tinkerglass's `build.images` compiles Cortex-M7 images with
`-mfloat-abi=soft` hardcoded. Under soft-float ABI, every single-precision float op
in `hook/s2/s2_ofdm_demod.h` becomes a branch into `s2_vfp_aeabi.h` (~3.7x slower than
the 1,251.6 us live 27 MS/s real-time budget). Compiling `hook/ap_ofdm.c` with
hardware FPv5-SP (`-mfloat-abi=hard -mfpu=fpv5-sp-d16`) emits inline 1-cycle FPU
instructions (FPU is enabled in `hook/s2/s2_crt0.h` via `SCB->CPACR |= 0x00f00000`).

Once tinkerglass supports hard-float flags on `build.images`, delete `assets/ap_ofdm.bin`
and move `ap_ofdm.bin` back into `mod.json`'s `build.images`.

Usage:
  python3 hook/build_ap_ofdm.py             # build assets/ap_ofdm.bin
  python3 hook/build_ap_ofdm.py --check     # rebuild and verify byte-exact match
  python3 hook/build_ap_ofdm.py --verify    # inspect committed assets/ap_ofdm.bin only
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import shutil
import struct
import subprocess
import sys
import tempfile

REPO = Path(__file__).resolve().parent.parent

TARGETS = {
    "ap": {
        "src": REPO / "hook" / "ap_ofdm.c",
        "ld": REPO / "hook" / "ap_ofdm.ld",
        "out": REPO / "assets" / "ap_ofdm.bin",
        "max_bytes": 163840,
        "expect_sp": 0x2006E500,
        "vtor_base": 0x00000400,
    },
    "cp": {
        "src": REPO / "hook" / "cp_ofdm.c",
        "ld": REPO / "hook" / "cp_ofdm.ld",
        "out": REPO / "assets" / "cp_ofdm.bin",
        "max_bytes": 65536,
        "expect_sp": 0x2006DE50,
        "vtor_base": 0x00000000,
    },
}


def find_ndk() -> Path | None:
    for env_key in ("ANDROID_NDK_HOME", "ANDROID_NDK_LATEST_HOME", "ANDROID_NDK_ROOT"):
        val = os.environ.get(env_key)
        if val and Path(val).is_dir():
            return Path(val)
    home = Path.home()
    bases = [home / "Android" / "Sdk" / "ndk", home / "Library" / "Android" / "sdk" / "ndk"]
    local_app = os.environ.get("LOCALAPPDATA")
    if local_app:
        bases.append(Path(local_app) / "Android" / "Sdk" / "ndk")
    for base in bases:
        if not base.is_dir():
            continue
        versions = sorted(
            [p for p in base.iterdir() if p.is_dir() and p.name[0].isdigit()],
            key=lambda p: [int(x) if x.isdigit() else x for x in p.name.split(".")],
        )
        for v in reversed(versions):
            try:
                if int(v.name.split(".", 1)[0]) >= 25:
                    return v
            except ValueError:
                continue
    return None


def ndk_toolchain(ndk: Path) -> tuple[Path, Path, Path] | None:
    sys_name = platform.system().lower()
    host = {"darwin": "darwin-x86_64", "windows": "windows-x86_64"}.get(sys_name, "linux-x86_64")
    exe = ".exe" if sys_name == "windows" else ""
    bin_dir = ndk / "toolchains" / "llvm" / "prebuilt" / host / "bin"
    cc = bin_dir / f"clang{exe}"
    lld = bin_dir / f"ld.lld{exe}"
    objcopy = bin_dir / f"llvm-objcopy{exe}"
    if cc.is_file() and lld.is_file() and objcopy.is_file():
        return cc, lld, objcopy
    return None


def detect_toolchain(choice: str, zig_path: str | None) -> tuple[str, object]:
    if choice in ("auto", "zig"):
        cand = zig_path or os.environ.get("ZIG") or shutil.which("zig")
        if cand and Path(cand).is_file():
            return "zig", Path(cand)
        if choice == "zig":
            raise SystemExit("ERROR: zig not found (pass --zig or set ZIG)")

    if choice in ("auto", "ndk"):
        ndk = find_ndk()
        if ndk is not None:
            tc = ndk_toolchain(ndk)
            if tc is not None:
                return "ndk", tc
        if choice == "ndk":
            raise SystemExit("ERROR: Android NDK (r25+) not found (set ANDROID_NDK_HOME)")

    if choice in ("auto", "gcc"):
        gcc = shutil.which("arm-none-eabi-gcc")
        objcopy = shutil.which("arm-none-eabi-objcopy")
        if gcc and objcopy:
            return "gcc", (Path(gcc), Path(objcopy))
        if choice == "gcc":
            raise SystemExit("ERROR: arm-none-eabi-gcc / arm-none-eabi-objcopy not found in PATH")

    raise SystemExit(
        "ERROR: no Cortex-M7 hard-float compiler found. Install zig, Android NDK (r25+), "
        "or arm-none-eabi-gcc (or pass --zig / set ANDROID_NDK_HOME)."
    )


def elf32_symbols(elf_bytes: bytes) -> list[str]:
    """Read ELF32 SHT_SYMTAB symbol names using stdlib struct only."""
    if len(elf_bytes) < 52 or elf_bytes[:4] != b"\x7fELF" or elf_bytes[4] != 1:
        return []
    e_shoff, = struct.unpack_from("<I", elf_bytes, 32)
    e_shentsize, e_shnum = struct.unpack_from("<HH", elf_bytes, 46)
    sections = []
    for i in range(e_shnum):
        off = e_shoff + i * e_shentsize
        sections.append(struct.unpack_from("<IIIIIIIIII", elf_bytes, off))
    names: list[str] = []
    for sh in sections:
        sh_type, sh_offset, sh_size, sh_link, sh_entsize = sh[1], sh[4], sh[5], sh[6], sh[9]
        if sh_type != 2 or sh_entsize < 16 or sh_link >= len(sections):
            continue
        str_sh = sections[sh_link]
        strtab = elf_bytes[str_sh[4]:str_sh[4] + str_sh[5]]
        for off in range(sh_offset, sh_offset + sh_size, sh_entsize):
            st_name, = struct.unpack_from("<I", elf_bytes, off)
            if st_name < len(strtab):
                end = strtab.find(b"\x00", st_name)
                if end > st_name:
                    names.append(strtab[st_name:end].decode("ascii", errors="ignore"))
    return names


def verify_binary(raw: bytes, cfg: dict, elf_bytes: bytes | None = None) -> None:
    name = cfg["out"].name
    max_bytes = cfg["max_bytes"]
    expect_sp = cfg["expect_sp"]
    vtor_base = cfg["vtor_base"]
    size = len(raw)
    if not (64 <= size <= max_bytes):
        raise SystemExit(f"ERROR: {name} size out of range: {size} B (max {max_bytes} B)")
    sp, pc = struct.unpack_from("<II", raw, 0)
    if sp != expect_sp:
        raise SystemExit(f"ERROR: {name} unexpected initial SP 0x{sp:08x} (expected 0x{expect_sp:08x})")
    if (pc & 1) != 1 or not (vtor_base <= (pc & ~1) < vtor_base + size):
        raise SystemExit(f"ERROR: {name} unexpected Reset_Handler 0x{pc:08x}")
    if elf_bytes is not None:
        syms = elf32_symbols(elf_bytes)
        soft_fp = sorted(s for s in syms if s.startswith("__aeabi_f") or s.startswith("__aeabi_cf"))
        if soft_fp:
            raise SystemExit(f"ERROR: software-float helper symbols present in {name} ELF: {soft_fp}")
    sha = hashlib.sha256(raw).hexdigest()[:16]
    print(f"[ok] {name} = {size} / {max_bytes} B ({100.0 * size / max_bytes:.1f}%) "
          f"sp=0x{sp:08x} pc=0x{pc:08x} sha256={sha}...")


def compile_image(kind: str, tool: object, cfg: dict) -> tuple[bytes, bytes]:
    src: Path = cfg["src"]
    ld: Path = cfg["ld"]
    with tempfile.TemporaryDirectory(prefix="s2_cm7_build_") as tmp:
        td = Path(tmp)
        obj = td / "img.o"
        elf = td / "img.elf"
        bin_path = td / "img.bin"

        if kind == "zig":
            zig = tool
            assert isinstance(zig, Path)
            env = os.environ.copy()
            env.setdefault("ZIG_GLOBAL_CACHE_DIR", str(td / "zig_global"))
            env.setdefault("ZIG_LOCAL_CACHE_DIR", str(td / "zig_local"))
            subprocess.run([
                str(zig), "cc",
                "-target", "thumb-freestanding-eabihf",
                "-mcpu=cortex_m7+fp_armv8d16sp", "-mthumb",
                "-O3", "-fomit-frame-pointer", "-ffp-contract=off",
                "-ffreestanding", "-fno-builtin", "-std=gnu11",
                "-Wall", "-Wextra", "-Werror",
                "-c", str(src), "-o", str(obj),
            ], check=True, env=env)
            subprocess.run([str(zig), "ld.lld", "-T", str(ld), "-o", str(elf), str(obj)], check=True, env=env)
            subprocess.run([str(zig), "objcopy", "-O", "binary", str(elf), str(bin_path)], check=True, env=env)
        elif kind == "ndk":
            cc, lld, objcopy = tool  # type: ignore[misc]
            subprocess.run([
                str(cc),
                "--target=armv7em-none-eabihf",
                "-mcpu=cortex-m7", "-mthumb",
                "-mfpu=fpv5-sp-d16", "-mfloat-abi=hard",
                "-O3", "-fomit-frame-pointer", "-ffp-contract=off",
                "-ffreestanding", "-fno-builtin", "-std=gnu11",
                "-Wall", "-Wextra", "-Werror",
                "-c", str(src), "-o", str(obj),
            ], check=True)
            subprocess.run([str(lld), "-T", str(ld), "-o", str(elf), str(obj)], check=True)
            subprocess.run([str(objcopy), "-O", "binary", str(elf), str(bin_path)], check=True)
        elif kind == "gcc":
            gcc, objcopy = tool  # type: ignore[misc]
            subprocess.run([
                str(gcc),
                "-mcpu=cortex-m7", "-mthumb",
                "-mfpu=fpv5-sp-d16", "-mfloat-abi=hard",
                "-O3", "-fomit-frame-pointer", "-ffp-contract=off",
                "-ffreestanding", "-fno-builtin", "-nostdlib", "-std=gnu11",
                "-Wall", "-Wextra", "-Werror",
                "-T", str(ld), str(src), "-o", str(elf),
            ], check=True)
            subprocess.run([str(objcopy), "-O", "binary", str(elf), str(bin_path)], check=True)
        else:
            raise AssertionError(kind)

        return bin_path.read_bytes(), elf.read_bytes()


BUILD_INFO_H = REPO / "hook" / "s2" / "s2_build_info.h"


def _git_out(args: list[str], default: str) -> str:
    try:
        r = subprocess.run(["git", *args], cwd=REPO, capture_output=True, text=True, check=True)
        out = r.stdout.strip()
        return out if out else default
    except Exception:
        return default


def _source_digest() -> str:
    h = hashlib.sha256()
    paths: list[Path] = []
    for sub in ("hook", "view"):
        base = REPO / sub
        if base.is_dir():
            for p in sorted(base.rglob("*")):
                if p.is_file() and p.suffix in (".c", ".h", ".ld") and p.resolve() != BUILD_INFO_H.resolve():
                    paths.append(p)
    mod_json = REPO / "mod.json"
    if mod_json.is_file():
        paths.append(mod_json)
    for p in paths:
        rel = p.relative_to(REPO).as_posix()
        h.update(rel.encode("utf-8"))
        h.update(b"\x00")
        h.update(p.read_bytes().replace(b"\r\n", b"\n"))
        h.update(b"\x00")
    return h.hexdigest()[:8]


def _repo_slug() -> str:
    mod_json = REPO / "mod.json"
    url = ""
    if mod_json.is_file():
        try:
            data = json.loads(mod_json.read_text(encoding="utf-8"))
            url = str(data.get("links", {}).get("source", ""))
        except Exception:
            url = ""
    if not url:
        url = _git_out(["remote", "get-url", "origin"], "")
    m = re.search(r"github\.com[:/]([^/\s]+/[^/\s.]+)", url)
    if m:
        return m.group(1)
    return url.rstrip("/") or "unknown-repo"


def _mod_version() -> str:
    mod_json = REPO / "mod.json"
    if mod_json.is_file():
        try:
            data = json.loads(mod_json.read_text(encoding="utf-8"))
            v = str(data.get("version", "")).strip()
            if v:
                return v
        except Exception:
            pass
    return "0.0.0"


def stamp_build_info() -> None:
    repo = _repo_slug().replace('"', "")
    ver = _mod_version().replace('"', "")
    branch = _git_out(["rev-parse", "--abbrev-ref", "HEAD"], "detached").replace('"', "")
    git_sha = _git_out(["rev-parse", "--short", "HEAD"], "nogit").replace('"', "")
    src_hash = _source_digest()
    content = (
        "/* SPDX-License-Identifier: MIT */\n"
        "/* Auto-generated by hook/build_ap_ofdm.py — build and fork provenance stamp. */\n"
        "#ifndef S2_BUILD_INFO_H\n"
        "#define S2_BUILD_INFO_H\n\n"
        f'#define S2_BUILD_REPO   "{repo}"\n'
        f'#define S2_BUILD_VER    "{ver}"\n'
        f'#define S2_BUILD_BRANCH "{branch}"\n'
        f'#define S2_BUILD_GIT    "{git_sha}"\n'
        f'#define S2_BUILD_SRC    "{src_hash}"\n'
        '#define S2_BUILD_ID     S2_BUILD_REPO "@" S2_BUILD_GIT " src=" S2_BUILD_SRC " (" S2_BUILD_BRANCH " v" S2_BUILD_VER ")"\n\n'
        "#endif /* S2_BUILD_INFO_H */\n"
    )
    if not BUILD_INFO_H.is_file() or BUILD_INFO_H.read_text(encoding="utf-8") != content:
        BUILD_INFO_H.write_text(content, encoding="utf-8", newline="\n")
        print(f"[stamp] {BUILD_INFO_H.relative_to(REPO)} -> {repo}@{git_sha} src={src_hash} ({branch} v{ver})")


def main() -> int:
    ap = argparse.ArgumentParser(description="Build or verify hard-float assets/{ap,cp}_ofdm.bin")
    ap.add_argument("--target", choices=("ap", "cp", "all"), default="all",
                    help="Which Cortex-M7 image(s) to build (default: all)")
    ap.add_argument("--toolchain", choices=("auto", "zig", "ndk", "gcc"), default="auto")
    ap.add_argument("--zig", default=None, help="Path to zig executable")
    ap.add_argument("--check", action="store_true",
                    help="Rebuild and verify byte-exact match against committed assets")
    ap.add_argument("--verify", action="store_true",
                    help="Inspect committed assets header/size without compiling")
    args = ap.parse_args()

    keys = ["ap", "cp"] if args.target == "all" else [args.target]

    if args.verify:
        for k in keys:
            cfg = TARGETS[k]
            out: Path = cfg["out"]
            if not out.is_file():
                raise SystemExit(f"ERROR: {out} not found")
            verify_binary(out.read_bytes(), cfg)
        return 0

    if not args.check:
        stamp_build_info()

    kind, tool = detect_toolchain(args.toolchain, args.zig)
    for k in keys:
        cfg = TARGETS[k]
        out = cfg["out"]
        print(f"[build] target={k} toolchain={kind} src={cfg['src'].relative_to(REPO)}")
        raw, elf = compile_image(kind, tool, cfg)
        verify_binary(raw, cfg, elf)

        if args.check:
            if not out.is_file():
                raise SystemExit(f"ERROR: {out} missing (run without --check to generate)")
            existing = out.read_bytes()
            if existing != raw:
                raise SystemExit(
                    f"ERROR: {out.relative_to(REPO)} differs from rebuilt output "
                    f"(committed {len(existing)} B vs rebuilt {len(raw)} B). "
                    "Re-run build_ap_ofdm.py with the pinned toolchain if firmware changed."
                )
            print(f"[check] {out.relative_to(REPO)} matches byte-for-byte ({len(raw)} B)")
        else:
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_bytes(raw)
            print(f"[write] {out.relative_to(REPO)} ({len(raw)} B)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
