#!/usr/bin/env python3
"""select_grayvalues_from_channels 与真实 HALCON 20.11 的对照 + 交替计时。

索引图由脚本生成（tiles/bands/random/zero），或用 depth_from_focus 的深度图
（--depth-index path.psr1）。同一个原始 byte 索引文件同时喂给两个程序。

示例：
    python compare/compare_select_with_halcon.py --dir img/2 --glob "*.bmp" \
        --limit 10 --index tiles --repeat 3 --runs 2
    python compare/compare_select_with_halcon.py --dir img/2 --glob "*.bmp" \
        --limit 10 --depth-index out/big/depth.psr1 --repeat 3 --runs 2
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
OUT = ROOT / "out" / "select"
ENV = dict(os.environ)
ENV["PATH"] = str(HALCON_BIN) + os.pathsep + ENV.get("PATH", "")


def image_size(path: Path) -> tuple[int, int]:
    b = path.read_bytes()[:32]
    if b[:8] == b"\x89PNG\r\n\x1a\n":
        return struct.unpack(">II", b[16:24])
    if b[:2] == b"BM":
        w, h = struct.unpack("<ii", b[18:26])
        return w, abs(h)
    raise ValueError(f"unsupported image: {path}")


def read_psr1(path: Path) -> np.ndarray:
    b = path.read_bytes()
    if b[:4] != b"PSR1":
        raise ValueError(f"bad PSR1: {path}")
    w, h, c = struct.unpack("<3i", b[4:16])
    return np.frombuffer(b[16:], dtype=np.float32).reshape(h, w, c)[:, :, 0]


def make_index(w: int, h: int, mode: str, nch: int, depth: Path | None) -> np.ndarray:
    if depth is not None:
        d = read_psr1(depth)
        assert d.shape == (h, w), (d.shape, (h, w))
        return np.clip(np.rint(d), 0, nch - 1).astype(np.uint8)
    if mode == "zero":
        return np.zeros((h, w), np.uint8)
    if mode == "bands":
        row = (np.arange(w, dtype=np.int64) * nch // w).astype(np.uint8)
        return np.tile(row, (h, 1))
    if mode == "tiles":
        g = 8
        xg = np.arange(w, dtype=np.int64)[None, :] * g // w
        yg = np.arange(h, dtype=np.int64)[:, None] * g // h
        return ((xg + yg * g) % nch).astype(np.uint8)
    if mode == "random":
        rng = np.random.default_rng(12345)
        return rng.integers(0, nch, size=(h, w), dtype=np.uint8)
    raise ValueError(mode)


def timed(cmd: list[str], pattern: str) -> float:
    p = subprocess.run(cmd, env=ENV, check=True, capture_output=True, text=True)
    m = re.search(pattern, p.stdout)
    if not m:
        print(p.stdout, p.stderr, file=sys.stderr)
        raise RuntimeError("no timing in output")
    return float(m.group(1))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", default=str(ROOT / "img" / "2"))
    ap.add_argument("--glob", default="*.bmp")
    ap.add_argument("--limit", type=int, default=10)
    ap.add_argument("--index", default="tiles",
                    choices=["tiles", "bands", "random", "zero"])
    ap.add_argument("--depth-index", default="")
    ap.add_argument("--repeat", type=int, default=3)
    ap.add_argument("--runs", type=int, default=2)
    args = ap.parse_args()

    images = sorted(Path(args.dir).glob(args.glob))[: args.limit]
    if not images:
        print("no images", file=sys.stderr)
        return 1
    if not OUR_EXE.exists() or not REF_EXE.exists():
        print("missing exe", file=sys.stderr)
        return 1
    OUT.mkdir(parents=True, exist_ok=True)

    w, h = image_size(images[0])
    depth = Path(args.depth_index) if args.depth_index else None
    idx = make_index(w, h, args.index, len(images), depth)
    idx_path = OUT / "index.raw"
    idx_path.write_bytes(idx.tobytes())
    tag = depth.name if depth else args.index

    ours_cmd = [
        str(OUR_EXE), "--images", *map(str, images), "--index-file", str(idx_path),
        "--select-out", str(OUT / "o.bin"), "--repeat", str(args.repeat),
    ]
    ref_cmd = [
        str(REF_EXE), "--kind", "select", "--images", *map(str, images),
        "--index-file", str(idx_path), "--out", str(OUT / "r.bin"),
        "--repeat", str(args.repeat),
    ]

    ours, ref = [], []
    for _ in range(args.runs):
        ours.append(timed(ours_cmd, r"TIME select=([0-9.]+)ms"))
        ref.append(timed(ref_cmd, r"select ([0-9.]+)ms"))
    a, b = read_psr1(OUT / "r.bin"), read_psr1(OUT / "o.bin")
    dn = 100.0 * np.count_nonzero(a != b) / a.size
    mx = float(np.abs(a - b).max())
    to, tr = min(ours), min(ref)
    print(f"select_grayvalues_from_channels  images={len(images)} "
          f"size={w}x{h} index={tag}")
    print(f"  diff={dn:.4f}%  maxdiff={mx:.0f}  HALCON={tr:.3f} ms  "
          f"ours={to:.3f} ms  ratio={to / tr:.2f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
