#!/usr/bin/env python3
"""depth_from_focus 与真实 HALCON 20.11 的逐像素对照 + 交替计时。

默认跑 HALCON 自带的 5 个用例；指定 --filter（可再配 --dir/--glob/--limit）
则对任意图片目录跑单个用例，例如：

    python compare/compare_dff_with_halcon.py --dir img/2 --glob "*.bmp" \
        --limit 10 --filter highpass --selection local --repeat 2

计时为两进程交替运行、各取多次最小值（进程内 --repeat N 的平均）。
"""
from __future__ import annotations

import argparse
import os
import re
import struct
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUR_EXE = ROOT / "build" / "Release" / "dff_tools.exe"
REF_EXE = Path(
    r"D:\Repos\ThirdParty\rea\_work\photometric_stereo\halcon_ref\halcon_dff_ref.exe"
)
HALCON_BIN = Path(r"D:\Program Files\MVTec\HALCON-20.11-Steady\bin\x64-win64")
DEFAULT_DIR = Path(
    r"C:\Users\Public\Documents\MVTec\HALCON-20.11-Steady\examples\images\dff"
)
DEFAULT_IMAGES = [DEFAULT_DIR / f"focus_{i:02d}.png" for i in range(1, 11)]
OUT = ROOT / "out" / "compare"
ENV = dict(os.environ)
ENV["PATH"] = str(HALCON_BIN) + os.pathsep + ENV.get("PATH", "")


def read_psr1(path: Path) -> np.ndarray:
    b = path.read_bytes()
    if b[:4] != b"PSR1":
        raise ValueError(f"bad PSR1: {path}")
    w, h, c = struct.unpack("<3i", b[4:16])
    return np.frombuffer(b[16:], dtype=np.float32).reshape(h, w, c)[:, :, 0]


def ref_cmd(images, filter_name, selection, mask, repeat, depth, conf):
    cmd = [
        str(REF_EXE), "--kind", "dff", "--images", *map(str, images),
        "--filter", filter_name, "--selection", selection,
        "--repeat", str(repeat), "--depth-out", str(depth), "--conf-out", str(conf),
    ]
    if mask:
        cmd += ["--mask", str(mask[0]), str(mask[1])]
    return cmd


def our_cmd(images, filter_name, selection, mask, repeat, depth, conf):
    cmd = [
        str(OUR_EXE), "--images", *map(str, images),
        "--filter", filter_name, "--selection", selection,
        "--repeat", str(repeat), "--depth-out", str(depth), "--conf-out", str(conf),
    ]
    if mask:
        cmd += ["--mask", str(mask[0]), str(mask[1])]
    return cmd


def timed(cmd, pattern):
    p = subprocess.run(cmd, env=ENV, check=True, capture_output=True, text=True)
    m = re.search(pattern, p.stdout)
    if not m:
        print(p.stdout, p.stderr, file=sys.stderr)
        raise RuntimeError("no timing in output")
    return float(m.group(1))


def run_case(images, filt, sel, mask, repeat, runs, tag):
    rd = OUT / f"ref_{tag}_d.bin"
    rc = OUT / f"ref_{tag}_c.bin"
    od = OUT / f"our_{tag}_d.bin"
    oc = OUT / f"our_{tag}_c.bin"
    ours, ref = [], []
    for _ in range(runs):
        ours.append(timed(our_cmd(images, filt, sel, mask, repeat, od, oc),
                          r"TIME total=([0-9.]+)ms"))
        ref.append(timed(ref_cmd(images, filt, sel, mask, repeat, rd, rc),
                         r"TIME\s+([0-9.]+)\s*ms"))
    a, b = read_psr1(rd), read_psr1(od)
    ac, bc = read_psr1(rc), read_psr1(oc)
    dn = 100.0 * np.count_nonzero(a != b) / a.size
    cn = 100.0 * np.count_nonzero(ac != bc) / ac.size
    cm = float(np.abs(ac - bc).max())
    to, tr = min(ours), min(ref)
    print(f"{tag:34s} {dn:8.3f}% {cn:8.3f}% {cm:8.0f} {tr:10.3f} {to:9.3f} "
          f"{to / tr:7.2f}")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", default=str(DEFAULT_DIR))
    ap.add_argument("--glob", default="focus_[0-9][0-9].png")
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--filter", default="")
    ap.add_argument("--selection", default="local")
    ap.add_argument("--mask", default="")
    ap.add_argument("--repeat", type=int, default=5)
    ap.add_argument("--runs", type=int, default=1)
    args = ap.parse_args()

    if not OUR_EXE.exists() or not REF_EXE.exists():
        print("missing exe", file=sys.stderr)
        return 1
    OUT.mkdir(parents=True, exist_ok=True)

    mask = None
    if args.mask:
        mw, mh = args.mask.split("x")
        mask = (int(mw), int(mh))

    if args.filter:
        images = sorted(Path(args.dir).glob(args.glob))
        if args.limit:
            images = images[: args.limit]
        if not images:
            print("no images", file=sys.stderr)
            return 1
        tag = f"{args.filter}/{args.selection}" + (
            f"/{mask[0]}x{mask[1]}" if mask else "")
        print(f"{'case':34s} {'depth!=%':>9s} {'conf!=%':>9s} {'confMax':>8s} "
              f"{'HALCON ms':>10s} {'ours ms':>9s} {'ratio':>7s}")
        run_case(images, args.filter, args.selection, mask, args.repeat,
                 args.runs, tag.replace("/", "_"))
        return 0

    if not DEFAULT_IMAGES[0].exists():
        print("missing HALCON dff example images", file=sys.stderr)
        return 1
    cases = [
        ("highpass", "local", None),
        ("bandpass", "local", None),
        ("highpass", "local", (7, 7)),
        ("highpass_compass", "local", None),
        ("highpass", "next_maximum", None),
    ]
    print(f"{'case':34s} {'depth!=%':>9s} {'conf!=%':>9s} {'confMax':>8s} "
          f"{'HALCON ms':>10s} {'ours ms':>9s} {'ratio':>7s}")
    for filt, sel, m in cases:
        tag = f"{filt}_{sel}" + (f"_{m[0]}x{m[1]}" if m else "")
        run_case(DEFAULT_IMAGES, filt, sel, m, args.repeat, args.runs, tag)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
