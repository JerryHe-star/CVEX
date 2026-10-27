# -*- coding: utf-8 -*-
"""C++ 实现 vs 真实 HALCON 20.11 的逐像素对照。

用法（在 photometric_stereo 目录下）：
    python compare/compare_with_halcon.py
    python compare/compare_with_halcon.py --only blister
    python compare/compare_with_halcon.py --halcon-ref <path/to/halcon_ref.exe>

前提：HALCON 20.11 license 有效；halcon_ref.exe 已构建。
"""
import argparse
import glob
import os
import re
import subprocess
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUR_EXE = os.path.join(ROOT, "build", "Release", "photometric_stereo.exe")
DEFAULT_REF = r"D:\Repos\ThirdParty\rea\_work\photometric_stereo\halcon_ref\halcon_ref.exe"
IMG_DIR = r"C:\Users\Public\Documents\MVTec\HALCON-20.11-Steady\examples\images\photometric_stereo"

STD_SLANTS = [41.4, 42.6, 41.7, 40.9]
STD_TILTS = [6.1, 95.0, -176.1, -86.8]
FLOOR_SLANTS = [39.4, 40.5, 39.5, 38.4]
FLOOR_TILTS = [-6.0, 83.7, 172.9, -98.2]

CASES = [
    dict(id="blister_poisson", pattern="blister_back_0{}.png", slants=STD_SLANTS,
         tilts=STD_TILTS, method="poisson", result=["all"]),
    dict(id="blister_fft_cyclic", pattern="blister_back_0{}.png", slants=STD_SLANTS,
         tilts=STD_TILTS, method="fft_cyclic", result=["all"]),
    dict(id="blister_rft_cyclic", pattern="blister_back_0{}.png", slants=STD_SLANTS,
         tilts=STD_TILTS, method="rft_cyclic", result=["all"]),
    dict(id="blister_fft_mirrored", pattern="blister_back_0{}.png", slants=STD_SLANTS,
         tilts=STD_TILTS, method="fft_mirrored", result=["all"]),
    dict(id="blister_rft_mirrored", pattern="blister_back_0{}.png", slants=STD_SLANTS,
         tilts=STD_TILTS, method="rft_mirrored", result=["all"]),
    dict(id="blister_gradonly", pattern="blister_back_0{}.png", slants=STD_SLANTS,
         tilts=STD_TILTS, method="poisson", result=["gradient", "albedo"]),
    dict(id="blister_norm", pattern="blister_back_0{}.png", slants=STD_SLANTS,
         tilts=STD_TILTS, method="poisson", result=["normalized_gradient", "albedo"]),
    dict(id="blister_same", pattern="blister_back_0{}.png", slants=STD_SLANTS,
         tilts=STD_TILTS, method="poisson",
         result=["normalized_gradient", "height_field"], domain="same,256,256,180"),
    dict(id="blister_distinct", pattern="blister_back_0{}.png", slants=STD_SLANTS,
         tilts=STD_TILTS, method="poisson",
         result=["normalized_gradient", "height_field"], domain="distinct,256,256,180"),
    dict(id="flooring_poisson", pattern="flooring_1_0{}.png", slants=FLOOR_SLANTS,
         tilts=FLOOR_TILTS, method="poisson", result=["all"]),
    dict(id="flooring_fft_cyclic", pattern="flooring_1_0{}.png", slants=FLOOR_SLANTS,
         tilts=FLOOR_TILTS, method="fft_cyclic", result=["all"]),
    dict(id="flooring_fft_mirrored", pattern="flooring_1_0{}.png", slants=FLOOR_SLANTS,
         tilts=FLOOR_TILTS, method="fft_mirrored", result=["all"]),
    dict(id="braille_poisson", pattern="braille_0{}.png", slants=STD_SLANTS,
         tilts=STD_TILTS, method="poisson", result=["all"]),
    dict(id="embossed5_poisson", pattern="embossed_0{}.png",
         slants=STD_SLANTS + [41.0], tilts=STD_TILTS + [180.0],
         method="poisson", result=["all"]),
]


def load_psr1(path):
    with open(path, "rb") as f:
        b = f.read()
    assert b[:4] == b"PSR1", path
    w, h, c = np.frombuffer(b[4:16], np.int32)
    return np.frombuffer(b[16:], np.float32).reshape(c, h, w).copy()


def paths_for(case):
    return [os.path.join(IMG_DIR, case["pattern"].format(i))
            for i in range(1, len(case["slants"]) + 1)]


def run(exe, case, paths, outdir, prefix, is_ref):
    os.makedirs(outdir, exist_ok=True)
    cmd = [exe, "--images", *paths,
           "--slants", *[str(v) for v in case["slants"]],
           "--tilts", *[str(v) for v in case["tilts"]],
           "--result", *case["result"], "--method", case["method"],
           "--repeat", "3", "--out", outdir, "--prefix", prefix]
    if case.get("domain"):
        cmd += ["--domain", case["domain"]]
    proc = subprocess.run(cmd, capture_output=True, text=True)
    out = proc.stdout + proc.stderr
    if proc.returncode != 0:
        return None, out
    if is_ref:
        ms = re.findall(r"TIME op=([\d.]+)ms", proc.stdout)
    else:
        ms = re.findall(r"total=([\d.]+)ms", proc.stdout)
    return (float(ms[-1]) if ms else float("nan")), out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--halcon-ref", default=DEFAULT_REF)
    ap.add_argument("--only", default=None)
    args = ap.parse_args()
    if not os.path.isfile(OUR_EXE):
        print(f"missing {OUR_EXE}; run build.bat first")
        return 2
    if not os.path.isfile(args.halcon_ref):
        print(f"missing halcon_ref.exe: {args.halcon_ref}")
        return 2

    cases = [c for c in CASES if not args.only or c["id"].startswith(args.only)]
    print(f"{'case':24s} {'h max':>9s} {'row max':>9s} {'col max':>9s} {'alb max':>9s} "
          f"{'HALCON':>8s} {'C++':>7s}")
    for c in cases:
        paths = paths_for(c)
        if not all(os.path.isfile(p) for p in paths):
            print(f"[skip] {c['id']}")
            continue
        refdir = os.path.join(ROOT, "ref_out", c["id"])
        ourdir = os.path.join(ROOT, "out", c["id"])
        t_ref, out_ref = run(args.halcon_ref, c, paths, refdir, c["id"], True)
        t_our, out_our = run(OUR_EXE, c, paths, ourdir, c["id"], False)
        if t_ref is None:
            print(f"[FAIL] {c['id']} halcon_ref:\n{out_ref[-400:]}")
            continue
        if t_our is None:
            print(f"[FAIL] {c['id']} cpp:\n{out_our[-400:]}")
            continue

        def load_pair(suffix):
            r = os.path.join(refdir, c["id"] + suffix)
            o = os.path.join(ourdir, c["id"] + suffix)
            return (load_psr1(r)[0], load_psr1(o)[0]) if os.path.isfile(r) and os.path.isfile(o) else None

        hp = load_pair("_height.bin")
        rp = load_pair("_grad0.bin")  # Row
        cp = load_pair("_grad1.bin")  # Col
        ap_ = load_pair("_albedo.bin")

        def mx(pair):
            return np.abs(pair[0] - pair[1]).max() if pair else float("nan")

        print(f"{c['id']:24s} {mx(hp):9.2g} {mx(rp):9.2g} {mx(cp):9.2g} {mx(ap_):9.2g} "
              f"{t_ref:8.1f} {t_our:7.1f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
