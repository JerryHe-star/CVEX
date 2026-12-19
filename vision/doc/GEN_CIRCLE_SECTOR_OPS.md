# gen_circle_sector 批次（2026-12-19，1 个圆形区域生成算子）

本批新增 1 个 Regions/Creation 算子：

- `gen_circle_sector`

实现：`src/region/region_sector.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_gen_circle_sector.cpp`  
golden：`tests/data/halcon_gen_circle_sector_golden.txt`

### 半径与圆心

- 半径先向下量化为 0.5 的整数倍：
  `k = floor(2R)`，有效半径 `r = k/2`；
- 若 `k` 为偶数（整数半径），圆心自适应到最接近的**小数部分为 0.5**
  的坐标；整数坐标并列时取较小的 .5 值（如 10 → 9.5）；
- 若 `k` 为奇数（半整数半径），圆心自适应到最接近的整数；
- 圆盘按整数像素中心生成。

### 角度与裁剪

- 探针表明：
  - 圆盘栅格使用自适应后的圆心（R=5、输入圆心 10 时为 9.5）；
  - 角度扇区判定使用**输入原始圆心**（10,10）；
- 角度为数学正方向（行向上），像素 `(r,c)` 相对原始圆心的角度为
  `atan2(-(r-row), c-col)`，归一化到 `[0,2π)`；
- 起始/结束角按 `2π` 取模；`StartAngle == EndAngle`（包括
  `0` 与 `rad(360)`）时返回空区域（探针 full5/full45 均为空）；
- `EndAngle < StartAngle` 时按跨越 `2π` 的区间处理：探针
  `rev(start=π/2,end=0)` 得到 270° 补扇区，输出 65 个像素；
- 边界射线上的像素被包含（quarter5 中角度 0°/90° 的像素均在）；
- 区域按传入的图像 width/height 裁剪。

### 探针覆盖

- 圆心 (10,10)；
- 半径 5（整数，偶数直径圆心自适应 9.5）与 4.5（半整数，奇数直径
  圆心 10）；
- 角度：0..2π（空）、0..π/2（四分之一）、0..π（半圆）、
  π/2..0（反向跨越）；
- 6 组 20×20 掩膜逐像素一致。

## Ops 参数

- `row`（默认 100）
- `col`（默认 100）
- `radius`（默认 50）
- `start_angle`（默认 0）
- `end_angle`（默认 6.283185307179586）

输入图像只用于提供裁剪尺寸。目前仅支持标量参数（一个圆扇形）。

## 测试

- 新增 `vision_tests gencirclesector`
  （`tests/gen_circle_sector_test.cpp`）：
  - 6 checks，0 failure。
- `ctest -C Release`：**75/75**。
- `vision_ops selftest`：**421 个已注册算子全部 PASS**。

## 限制与未实现

- 未实现参数数组（一次生成多个圆扇形）。
- 非整数圆心/半径的自适应规则只按文档与探针推导实现；仅探针
  整数/半整数半径与整数圆心。
- 负起始角在 HALCON 探针中报错，本实现则归一化到 `[0,2π)`；两者
  边界行为未统一。
- 未模拟 `set_system('clip_region')` 的全局开关；当前始终按传入
  图像尺寸裁剪。
- `gen_ellipse_sector`、`gen_random_region(s)` 等其它圆形/随机区域
  生成算子尚未实现。
- 角度极接近 0/2π 或边界像素的浮点舍入未专门构造区分用例。

## 当前统计

- 注册 421 / 有实现 421 / 未实现 1795；2D/应用相关 855。
