# -*- coding: utf-8 -*-
"""生成 scaled / aniso 回归用的已知缩放场景。

与 shapeMatch 的变换约定一致：先在模型坐标系按 (ScaleRow, ScaleColumn)
缩放，再绕图像中心旋转，最后写回同样大小的画布。

用法（在仓库根目录）：
    python matching/make_scale_test_images.py

输出到 test/test_scale/（该目录在 .gitignore 里，不会入库）。
"""
import math
import os

import cv2
import numpy as np


ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
OUT = os.path.join(ROOT, "test", "test_scale")


def scale_rotate(img, scale_row, scale_col, angle_deg):
    """返回 R(angle) · S(scale_row, scale_col) 作用于 img 的结果（绕中心）。"""
    h, w = img.shape[:2]
    cx, cy = (w - 1) * 0.5, (h - 1) * 0.5
    a = math.radians(angle_deg)
    ca, sa = math.cos(a), math.sin(a)
    # 矩阵作用在 (x=col, y=row) 上：
    #   col' =  ca·(sc·col) + sa·(sr·row)
    #   row' = -sa·(sc·col) + ca·(sr·row)
    R = np.array([[ca, sa, 0.0], [-sa, ca, 0.0], [0.0, 0.0, 1.0]])
    S = np.diag([scale_col, scale_row, 1.0])
    T = np.array([[1.0, 0.0, cx], [0.0, 1.0, cy], [0.0, 0.0, 1.0]])
    Ti = np.array([[1.0, 0.0, -cx], [0.0, 1.0, -cy], [0.0, 0.0, 1.0]])
    M = T @ R @ S @ Ti
    return cv2.warpAffine(img, M[:2], (w, h), flags=cv2.INTER_LINEAR,
                          borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0))


def save(name, img, sr, sc, ang=0.0):
    dst = os.path.join(OUT, name)
    cv2.imwrite(dst, scale_rotate(img, sr, sc, ang))
    print("wrote", os.path.relpath(dst, ROOT))


def main():
    os.makedirs(OUT, exist_ok=True)

    case2 = cv2.imread(os.path.join(ROOT, "test", "case2", "test.png"))
    if case2 is not None:
        # 纯缩放（旋转 0），用于把“尺度”和“角度”分开验证
        save("scene_s090.png", case2, 0.90, 0.90)
        save("scene_s110.png", case2, 1.10, 1.10)
        # 缩放 + 旋转：均匀尺度
        save("scene_s090_r30.png", case2, 0.90, 0.90, 30.0)
        save("scene_s110_r-20.png", case2, 1.10, 1.10, -20.0)
        # 不同比例 + 旋转：行/列独立
        save("scene_a110_090.png", case2, 1.10, 0.90)
        save("scene_a090_110_r10.png", case2, 0.90, 1.10, 10.0)
        save("scene_a110_090_r30.png", case2, 1.10, 0.90, 30.0)
        save("scene_a090_110_r-20.png", case2, 0.90, 1.10, -20.0)
    else:
        print("skip case2 scenes: test/case2/test.png not found")

    cap = cv2.imread(os.path.join(ROOT, "test", "test_angle",
                                  "cap_illumination_01.png"))
    if cap is not None:
        save("cap_s090.png", cap, 0.90, 0.90)
        save("cap_a110_090.png", cap, 1.10, 0.90)
        save("cap_s090_r25.png", cap, 0.90, 0.90, 25.0)
        save("cap_a110_090_r25.png", cap, 1.10, 0.90, 25.0)
    else:
        print("skip cap scenes: test/test_angle/cap_illumination_01.png not found")


if __name__ == "__main__":
    main()
