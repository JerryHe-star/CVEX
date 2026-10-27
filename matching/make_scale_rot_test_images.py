# -*- coding: utf-8 -*-
"""生成“缩放 + 旋转 / 不同比例 + 旋转”的合成测试图。

为什么不用真实场景：case2 / 瓶盖在尺度-角度联合搜索时曲面会出现多个局部峰，
HALCON 与本实现可能落在不同峰上，不适合作为尺度精度的硬性回归。这里用一个
强不对称的 F 形 + 圆点模板，尺度和角度都有唯一解。

变换约定与 shapeMatch 一致：先按 (ScaleRow, ScaleColumn) 缩放，再绕模板
中心旋转（HALCON 的 create_aniso_shape_model 文档顺序）。

用法（在仓库根目录）：
    python matching/make_scale_rot_test_images.py

输出到 test/test_scale_rot/（该目录在 .gitignore 里，不会入库）：
    asym_template.png                 128x128 模板
    asym_s090_r30.png                 均匀 0.90 + 30°
    asym_s110_r-20.png                均匀 1.10 + -20°
    asym_a110_090_r30.png             行 1.10 / 列 0.90 + 30°
    asym_a090_110_r-20.png            行 0.90 / 列 1.10 + -20°
    asym_multi.png                    上面 4 个目标同框（480x640）
每张单目标图都会打印真实中心（Row, Column）、尺度和角度。
"""
import math
import os

import cv2
import numpy as np


ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
OUT = os.path.join(ROOT, "test", "test_scale_rot")
TEMPLATE_SIZE = 128
SCENE_W, SCENE_H = 640, 480


def make_template():
    """强不对称模板：F 形 + 右上圆点，尺度和角度都唯一。"""
    img = np.zeros((TEMPLATE_SIZE, TEMPLATE_SIZE), np.uint8)
    # F 的竖干 + 上横 + 中横（故意让横竖比例不同）
    cv2.rectangle(img, (24, 22), (44, 108), 255, -1, cv2.LINE_AA)
    cv2.rectangle(img, (44, 22), (104, 42), 255, -1, cv2.LINE_AA)
    cv2.rectangle(img, (44, 60), (88, 78), 255, -1, cv2.LINE_AA)
    # 右上圆点：进一步打破旋转/镜像对称
    cv2.circle(img, (95, 95), 10, 255, -1, cv2.LINE_AA)
    return cv2.GaussianBlur(img, (3, 3), 0.9)


def transformed_patch(templ, sr, sc, angle_deg):
    """R(angle) · S(sr, sc) 作用于模板，输出足够大的画布和有效像素掩码。"""
    h, w = templ.shape[:2]
    cx, cy = (w - 1) * 0.5, (h - 1) * 0.5
    a = math.radians(angle_deg)
    ca, sa = math.cos(a), math.sin(a)
    R = np.array([[ca, sa, 0.0], [-sa, ca, 0.0], [0.0, 0.0, 1.0]])
    S = np.diag([sc, sr, 1.0])
    T = np.array([[1.0, 0.0, cx], [0.0, 1.0, cy], [0.0, 0.0, 1.0]])
    Ti = np.array([[1.0, 0.0, -cx], [0.0, 1.0, -cy], [0.0, 0.0, 1.0]])
    M = T @ R @ S @ Ti

    # 输出画布放大，避免 1.1 倍 + 旋转时被裁掉
    out_w, out_h = int(w * 1.6), int(h * 1.6)
    M[0, 2] += (out_w - w) * 0.5
    M[1, 2] += (out_h - h) * 0.5
    patch = cv2.warpAffine(templ, M[:2], (out_w, out_h), flags=cv2.INTER_LINEAR,
                           borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    mask = cv2.warpAffine(np.full_like(templ, 255), M[:2], (out_w, out_h),
                          flags=cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT,
                          borderValue=0)
    return patch, mask


def paste(scene, templ, sr, sc, angle_deg, row, col):
    patch, mask = transformed_patch(templ, sr, sc, angle_deg)
    ph, pw = patch.shape[:2]
    r0 = int(round(row - (ph - 1) * 0.5))
    c0 = int(round(col - (pw - 1) * 0.5))
    roi = scene[r0:r0 + ph, c0:c0 + pw]
    roi[mask > 0] = patch[mask > 0]


def finish(scene, name, seed=1234):
    rng = np.random.default_rng(seed)
    noise = rng.normal(0.0, 3.0, scene.shape).astype(np.float32)
    out = np.clip(scene.astype(np.float32) + noise, 0, 255).astype(np.uint8)
    dst = os.path.join(OUT, name)
    cv2.imwrite(dst, out)
    print("wrote %s" % os.path.relpath(dst, ROOT))


def single(name, templ, sr, sc, ang, row, col):
    scene = np.zeros((SCENE_H, SCENE_W), np.uint8)
    paste(scene, templ, sr, sc, ang, row, col)
    finish(scene, name)
    print("  truth: row=%.1f col=%.1f scaleRow=%.3f scaleCol=%.3f angle=%.1f"
          % (row, col, sr, sc, ang))


def main():
    os.makedirs(OUT, exist_ok=True)
    templ = make_template()
    dst = os.path.join(OUT, "asym_template.png")
    cv2.imwrite(dst, templ)
    print("wrote %s" % os.path.relpath(dst, ROOT))

    single("asym_s090_r30.png", templ, 0.90, 0.90, 30.0, 210, 190)
    single("asym_s110_r-20.png", templ, 1.10, 1.10, -20.0, 270, 450)
    single("asym_a110_090_r30.png", templ, 1.10, 0.90, 30.0, 240, 320)
    single("asym_a090_110_r-20.png", templ, 0.90, 1.10, -20.0, 240, 320)

    # 同框 4 目标：UI 可一次 Execute 验证多个尺度/角度
    scene = np.zeros((SCENE_H, SCENE_W), np.uint8)
    targets = [
        (0.90, 0.90, 30.0, 140, 160),
        (1.10, 1.10, -20.0, 140, 480),
        (1.10, 0.90, 15.0, 340, 160),
        (0.90, 1.10, -35.0, 340, 480),
    ]
    for sr, sc, ang, row, col in targets:
        paste(scene, templ, sr, sc, ang, row, col)
    finish(scene, "asym_multi.png")
    for sr, sc, ang, row, col in targets:
        print("  truth: row=%d col=%d scaleRow=%.2f scaleCol=%.2f angle=%.0f"
              % (row, col, sr, sc, ang))


if __name__ == "__main__":
    main()
