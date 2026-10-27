#!/usr/bin/env python3
"""deriv_tools 与真实 HALCON 20.11 的速度对照。"""
from __future__ import annotations

import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUR_EXE = ROOT / "build" / "Release" / "deriv_tools.exe"
REF_EXE = Path(
    r"D:\Repos\ThirdParty\rea\_work\photometric_stereo\halcon_ref\halcon_deriv_ref.exe"
)
HALCON_BIN = Path(r"D:\Program Files\MVTec\HALCON-20.11-Steady\bin\x64-win64")
IMAGE = Path(
    r"C:\Users\Public\Documents\MVTec\HALCON-20.11-Steady\examples\images"
    r"\photometric_stereo\blister_back_01.png"
)
GRAD_ROW = Path(
    r"D:\Repos\ThirdParty\rea\_work\photometric_stereo\ref_out\blister_poisson"
    r"\blister_poisson_grad0.bin"
)
GRAD_COL = Path(
    r"D:\Repos\ThirdParty\rea\_work\photometric_stereo\ref_out\blister_poisson"
    r"\blister_poisson_grad1.bin"
)
OUT = ROOT / "out" / "deriv_bench"
ENV = dict(os.environ)
ENV["PATH"] = str(HALCON_BIN) + os.pathsep + ENV.get("PATH", "")


def time_ref(cmd: list[str], repeat: int = 3) -> float:
    best = 1e30
    for _ in range(repeat):
        p = subprocess.run(cmd, env=ENV, check=True, capture_output=True, text=True)
        m = re.search(r"TIME\s+([0-9.]+)\s*ms", p.stdout)
        if m:
            best = min(best, float(m.group(1)))
    return best


def time_ours(cmd: list[str], repeat: int = 10) -> float:
    p = subprocess.run(cmd + ["--repeat", str(repeat)], env=ENV, check=True,
                       capture_output=True, text=True)
    m = re.search(r"TIME total=([0-9.]+)ms", p.stdout)
    return float(m.group(1)) if m else float("nan")


def main() -> int:
    if not (OUR_EXE.exists() and REF_EXE.exists()):
        print("missing exe", file=sys.stderr)
        return 1
    OUT.mkdir(parents=True, exist_ok=True)

    rows = []
    if IMAGE.exists():
        for sigma in ["1.0", "5.0"]:
            for comp in ["none", "x", "mean_curvature"]:
                ref_cmd = [str(REF_EXE), "--kind", "dg", "--image", str(IMAGE),
                           "--sigma", sigma, "--component", comp,
                           "--out", str(OUT / "ref.bin")]
                our_cmd = [str(OUR_EXE), "dg", "--image", str(IMAGE),
                           "--sigma", sigma, "--component", comp,
                           "--out", str(OUT / "our.bin")]
                rows.append((f"dg {comp} s={sigma}", time_ref(ref_cmd),
                             time_ours(our_cmd)))

    if GRAD_ROW.exists() and GRAD_COL.exists():
        for comp in ["curl", "mean_curvature", "gauss_curvature"]:
            ref_cmd = [str(REF_EXE), "--kind", "dvf", "--row-bin", str(GRAD_ROW),
                       "--col-bin", str(GRAD_COL), "--sigma", "1.0",
                       "--component", comp, "--out", str(OUT / "ref.bin")]
            our_cmd = [str(OUR_EXE), "dvf", "--row-bin", str(GRAD_ROW),
                       "--col-bin", str(GRAD_COL), "--sigma", "1.0",
                       "--component", comp, "--out", str(OUT / "our.bin")]
            rows.append((f"dvf {comp}", time_ref(ref_cmd), time_ours(our_cmd)))

    print(f"{'case':24s} {'HALCON(ms)':>11s} {'ours(ms)':>9s} {'ratio':>7s}")
    for name, ref, ours in rows:
        print(f"{name:24s} {ref:11.3f} {ours:9.3f} {ours / ref:7.2f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
