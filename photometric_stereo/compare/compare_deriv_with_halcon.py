#!/usr/bin/env python3
"""对比 deriv_tools 与真实 HALCON 20.11 的 derivate_gauss / derivate_vector_field。

用法：
    python compare/compare_deriv_with_halcon.py

依赖：
  * build/Release/deriv_tools.exe（build.bat 构建）
  * D:/Repos/ThirdParty/rea/_work/photometric_stereo/halcon_ref/halcon_deriv_ref.exe
  * 真实 HALCON 20.11（PATH 需要 bin/x64-win64，脚本会自动加）
"""
from __future__ import annotations

import os
import struct
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUR_EXE = ROOT / "build" / "Release" / "deriv_tools.exe"
REF_EXE = Path(
    r"D:\Repos\ThirdParty\rea\_work\photometric_stereo\halcon_ref\halcon_deriv_ref.exe"
)
HALCON_BIN = Path(r"D:\Program Files\MVTec\HALCON-20.11-Steady\bin\x64-win64")
OUT = ROOT / "out" / "deriv_cmp"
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

ENV = dict(os.environ)
ENV["PATH"] = str(HALCON_BIN) + os.pathsep + ENV.get("PATH", "")


def load_psr1(path: Path) -> np.ndarray:
    b = path.read_bytes()
    assert b[:4] == b"PSR1", path
    w, h, c = struct.unpack("<iii", b[4:16])
    assert c == 1
    return np.frombuffer(b[16:], dtype="<f4").reshape(h, w)


def run(cmd: list[str]) -> None:
    subprocess.run(cmd, env=ENV, check=True, stdout=subprocess.DEVNULL)


def compare(name: str, ref: np.ndarray, ours: np.ndarray, angle: bool = False) -> None:
    if angle:
        diff = np.abs((ref - ours + np.pi) % (2 * np.pi) - np.pi)
        if name == "eigenvec_dir":
            diff = np.abs((ref - ours + np.pi / 2) % np.pi - np.pi / 2)
    else:
        diff = np.abs(ref - ours)
    print(f"{name:30s} max={diff.max():.3e}  mean={diff.mean():.3e}")


def test_derivate_gauss() -> None:
    print("== derivate_gauss ==")
    components = [
        "none", "x", "y", "xx", "xy", "yy", "xxx", "gradient",
        "gradient_dir", "laplace", "det", "eigenvalue1", "eigenvalue2",
        "eigenvec_dir", "mean_curvature", "gauss_curvature", "area",
        "2nd_ddg", "kitchen_rosenfeld", "zuniga_haralick",
        "de_saint_venant", "curvature", "main1_curvature", "main2_curvature",
    ]

    print("-- synthetic quad, sigma=1, 129x129")
    for comp in components:
        ref_path = OUT / f"dg_quad_ref_{comp}.bin"
        our_path = OUT / f"dg_quad_our_{comp}.bin"
        run([str(REF_EXE), "--kind", "dg", "--synth", "quad", "--size", "129",
             "--sigma", "1.0", "--component", comp, "--out", str(ref_path)])
        run([str(OUR_EXE), "dg", "--synth", "quad", "--size", "129",
             "--sigma", "1.0", "--component", comp, "--out", str(our_path)])
        compare(comp, load_psr1(ref_path), load_psr1(our_path),
                angle=comp in ("gradient_dir", "eigenvec_dir"))

    if not IMAGE.exists():
        print(f"skip real image (not found: {IMAGE})")
        return
    print(f"-- real image, sigma=1.0, {IMAGE.name}")
    for comp in ["none", "x", "y", "mean_curvature", "gauss_curvature",
                 "gradient", "laplace"]:
        ref_path = OUT / f"dg_img_ref_{comp}.bin"
        our_path = OUT / f"dg_img_our_{comp}.bin"
        run([str(REF_EXE), "--kind", "dg", "--image", str(IMAGE),
             "--sigma", "1.0", "--component", comp, "--out", str(ref_path)])
        run([str(OUR_EXE), "dg", "--image", str(IMAGE),
             "--sigma", "1.0", "--component", comp, "--out", str(our_path)])
        compare(comp, load_psr1(ref_path), load_psr1(our_path))


def test_derivate_vector_field() -> None:
    print("== derivate_vector_field ==")
    components = ["curl", "divergence", "mean_curvature", "gauss_curvature"]

    for synth in ["linear", "quad", "shear"]:
        print(f"-- synthetic {synth}, sigma=1, 129x129")
        for comp in components:
            ref_path = OUT / f"dv_{synth}_ref_{comp}.bin"
            our_path = OUT / f"dv_{synth}_our_{comp}.bin"
            run([str(REF_EXE), "--kind", "dvf", "--synth", synth, "--size",
                 "129", "--sigma", "1.0", "--component", comp, "--out",
                 str(ref_path)])
            run([str(OUR_EXE), "dvf", "--synth", synth, "--size", "129",
                 "--sigma", "1.0", "--component", comp, "--out", str(our_path)])
            compare(f"{synth}/{comp}", load_psr1(ref_path), load_psr1(our_path))

    if not (GRAD_ROW.exists() and GRAD_COL.exists()):
        print(f"skip real gradient field (not found: {GRAD_ROW})")
        return

    print("-- real photometric_stereo gradient field, sigma=1.0")
    for comp in components:
        ref_path = OUT / f"dv_real_ref_{comp}.bin"
        our_path = OUT / f"dv_real_our_{comp}.bin"
        run([str(REF_EXE), "--kind", "dvf", "--row-bin", str(GRAD_ROW),
             "--col-bin", str(GRAD_COL), "--sigma", "1.0", "--component", comp,
             "--out", str(ref_path)])
        run([str(OUR_EXE), "dvf", "--row-bin", str(GRAD_ROW), "--col-bin",
             str(GRAD_COL), "--sigma", "1.0", "--component", comp,
             "--out", str(our_path)])
        compare(comp, load_psr1(ref_path), load_psr1(our_path))


def main() -> int:
    if not OUR_EXE.exists():
        print(f"missing {OUR_EXE}; run build.bat first", file=sys.stderr)
        return 1
    if not REF_EXE.exists():
        print(f"missing {REF_EXE}", file=sys.stderr)
        return 1
    OUT.mkdir(parents=True, exist_ok=True)
    test_derivate_gauss()
    print()
    test_derivate_vector_field()
    print("\nRESULT ok")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
