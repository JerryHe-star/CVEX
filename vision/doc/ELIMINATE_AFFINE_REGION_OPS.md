# eliminate_runs / affine_trans_region 批次（2026-12-19，2 个区域算子）

本批新增 2 个 Regions 算子：

- `eliminate_runs`
- `affine_trans_region`

实现：`src/region/region_more_ops.h/.cpp`。

## HALCON 探针确认的语义

探针：

- `apps/probe/probe_eliminate_runs.cpp`
- `apps/probe/probe_affine_region.cpp`

golden：

- `tests/data/halcon_eliminate_runs_golden.txt`
- `tests/data/halcon_affine_region_golden.txt`

### eliminate_runs

- 直接过滤 region 的游程编码 runs：
  - 删除长度 `< ElimShorter` 的 run；
  - 删除长度 `> ElimLonger` 的 run；
  - 其余 run 原样保留（行、列范围不变）。
- 探针 region 在一行上包含长度为 1、2、3、4、5 的五个 run：
  - `ElimShorter=3, ElimLonger=4` → 只保留长度 3、4；
  - `1,1000` → 全部保留；
  - `4,1000` → 保留 4、5；
  - `1,3` → 保留 1、2、3。
- 本实现校验 `ElimShorter>=1`；`ElimShorter>ElimLonger` 时结果为空。

### affine_trans_region

- HomMat2D 为 6 元组 `[a,b,Tx,c,d,Ty]`，坐标约定
  `x=Row, y=Column`。
- 本批实现 `Interpolate='nearest_neighbor'`：
  - 对输出区域候选像素 `(r,c)`，用 `affine_trans_pixel` 的
    `(r+0.5,c+0.5) -> 逆矩阵 -> -0.5` 规则得到源像素坐标；
  - 源像素按 `floor(x+0.5)` 取整；
  - 源像素在输入 region 内则保留该输出像素；
  - 输出只扫描非负坐标（负坐标结果丢弃）。
- 探针使用 `rows1..2, cols1..3` 区域、当前图像 `20×20`：
  - identity → 原区域；
  - translate(1,2) → rows2..3, cols3..5；
  - scale2 → rows2..5, cols2..7（面积 6→24）；
  - rot90（绕原点）→ 空（负坐标被丢弃）；
  - rot45 → 两个像素 `(0,2),(0,3)`，与逆映射取整一致。
- 输出区域不做图像尺寸裁剪（扫描只跳过负坐标）；本批探针中的
  正坐标结果均在 20×20 内。
- `Interpolate='constant'` 未实现，调用会抛错；探针显示 rot45 的
  constant 结果与 nearest 不同（constant 为空），需单独反推。

## Ops 参数

- `eliminate_runs`：`elim_shorter`（默认3）、`elim_longer`（默认1000）
- `affine_trans_region`：`matrix`（6 元组）、
  `interpolate=nearest_neighbor|constant`

## 测试

- 新增 `vision_tests regionmore2`
  （`tests/region_more2_test.cpp`）：
  - affine_trans_region 5 组 + constant 未实现抛错检查 1 项；
  - eliminate_runs 4 组；
  - 合计 **10 checks，0 failure**。
- `ctest -C Release`：**59/59**。
- `vision_ops selftest`：**401 个已注册算子全部 PASS**。

## 限制与未实现

- `affine_trans_region` 的 `constant` 插值未实现；仅支持
  `nearest_neighbor`。
- `affine_trans_region` 输出负坐标丢弃、正坐标超出当前图像仍保留
  的行为来自镜像/区域变换探针；本批未额外探针巨大正坐标。
- 扫描输出 bbox 仅用于候选范围，带 2 像素余量；极端矩阵/缩放
  导致的范围精度未专门探针。
- 浮点数半值取整使用 `floor(x+0.5)`；未探针精确 `.5` 源坐标。
- 未实现 `projective_trans_region`、`polar_trans_region`、
  `polar_trans_region_inv`；区域测试类 `test_equal_region`、
  `test_subset_region` 等仍未实现。

## 当前统计

- 注册 401 / 有实现 401 / 未实现 1815；2D/应用相关 875。
