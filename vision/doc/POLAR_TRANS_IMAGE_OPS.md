# polar_trans_image_ext / polar_trans_image_inv 批次（2026-12-19，2 个极坐标图像变换算子）

本批新增 2 个 Filters / Geometric Transformations 算子：

- `polar_trans_image_ext`
- `polar_trans_image_inv`

实现：`src/filter/polar_image.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_polar_image.cpp`  
golden：`tests/data/halcon_polar_image_golden.txt`

### polar_trans_image_ext

输入图像 `(row, col)`，输出尺寸 `Width × Height`。

- 输出行 `i`（0..Height-1）映射半径：
  `radius = RadiusStart + i/(Height-1) * (RadiusEnd-RadiusStart)`
- 输出列 `j`（0..Width-1）映射角度：
  `angle = AngleStart + j/(Width-1) * (AngleEnd-AngleStart)`
- 源坐标（HALCON 数学正方向，角度0沿正列方向）：
  - `srcRow = Row - radius * sin(angle)`
  - `srcCol = Column + radius * cos(angle)`
- 半径/角度均为闭区间端点；角度差为 2π 时首末列相同。
- `AngleStart > AngleEnd` 或 `RadiusStart > RadiusEnd` 时按线性参数
  反向映射，探针 `ext desc` 确认。
- 插值：
  - `nearest_neighbor`：
    - 源坐标域为 `src ∈ [-0.5, size-0.5)`；
    - 取整 `floor(src+0.5)`（半值向上），并做边界容差处理。
  - `bilinear`：
    - 源坐标域为 `row ∈ [0,h-1)`、`col ∈ [0,w-1)`；
    - 四邻点双线性，边界外直接输出0；
    - 整数输出 `floor(v+0.5)`。
- 探针覆盖：
  - 常规弧 `0..π/2`、半径 `1..4`，nearest/bilinear；
  - 完整 2π 环，nearest；
  - 半径超出图像边界（中心 `(2,2)`，半径 `0..5`），
    nearest/bilinear，确认域外为0；
  - 角度反向（`2π→0`），nearest。

### polar_trans_image_inv

输入极坐标图 `PolarImage`（宽 `PW`、高 `PH`），输出笛卡尔图
`Width × Height`。

- 对输出像素 `(r,c)`：
  - `dx = c - Column`、`dy = r - Row`
  - `radius = hypot(dx, dy)`
  - `angle = atan2(-dy, dx)`，并平移到指定角区间
    `[min(AngleStart,AngleEnd), max(AngleStart,AngleEnd)]`；
  - 极坐标：
    - `pr = (radius-RadiusStart)/(RadiusEnd-RadiusStart)*(PH-1)`
    - `pc = (angle-AngleStart)/(AngleEnd-AngleStart)*(PW-1)`
- 区间外的角度输出0；完整圆（\|span\|≈2π）不限制角度。
- 插值：
  - `nearest_neighbor`：
    - `pr/pc` 按 `floor(x+0.5)` 取整（半值向上），索引须在图像内；
    - 完整圆时若取整列落在最后一列（`PW-1`），映射到第 0 列
      （探针中 `(5,7)`、`(5,8)` 的极坐标取整列7 → 列0 值）；
    - 半开源坐标的边界行为与 ext 相同。
  - `bilinear`：
    - 要求 `pr ∈ [0,PH-1)`、`pc ∈ [0,PW-1)`；
    - 四邻点双线性，结果 `floor(v+0.5)`。
- 探针使用极坐标图 `8×5`（值 `row*10+col`），在 `9×9` 输出上
  检查完整圆环，nearest/bilinear 均逐值一致。

## Ops 参数

- `polar_trans_image_ext` / `polar_trans_image_inv`：
  - `row`、`column`
  - `angle_start`、`angle_end`
  - `radius_start`、`radius_end`
  - `width`、`height`
  - `interpolation=nearest_neighbor|bilinear`

## 测试

- 新增 `vision_tests polarimage`（`tests/polar_image_test.cpp`）：
  - 8 checks，0 failure。
- `ctest -C Release`：**55/55**。
- `vision_ops selftest`：**392 个已注册算子全部 PASS**。

## 限制与未实现

- 插值仅支持 `nearest_neighbor` / `bilinear`；探针只覆盖 byte，
  虽然实现支持 int2/uint2/real，但未逐类型对拍。
- 部分弧的 inverse、跨 0 角度的弧、负半径/反向半径的 inverse、
  Width/Height=1 等退化情况未探针。
- 探针只覆盖完整圆环的最近邻最后一列回绕到第0列；部分角区间下
  的最后一列行为未探针。
- 浮点半值取整采用 `floor(x+0.5)` 加 `1e-9` 容差；极端接近半值的
  角度/半径依赖探针已有用例。

## 当前统计

- 注册 392 / 有实现 392 / 未实现 1824；2D/应用相关 884。
