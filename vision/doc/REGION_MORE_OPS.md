# zoom_region / remove_noise_region / test_region_point 批次（2026-12-19，3 个区域算子）

本批新增 3 个 Regions 算子：

- `zoom_region`
- `remove_noise_region`
- `test_region_point`

实现：`src/region/region_more_ops.h/.cpp`。

## HALCON 探针确认的语义

探针：

- `apps/probe/probe_region_more.cpp`
- `apps/probe/probe_zoom_edge.cpp`

golden：`tests/data/halcon_region_more_golden.txt`

### zoom_region

- 缩放映射为“输出像素反查源像素”：
  `srcRow = floor(outRow / ScaleHeight)`、
  `srcCol = floor(outCol / ScaleWidth)`；
  源像素在输入 region 内则保留。
- 等价地，源 run `[r, cb..ce]` 映射到：
  - 输出行 `ceil(r*ScaleHeight) .. ceil((r+1)*ScaleHeight)-1`
  - 输出列 `ceil(cb*ScaleWidth) .. ceil((ce+1)*ScaleWidth)-1`
- 要求 `ScaleWidth>0`、`ScaleHeight>0`。
- 探针使用 `rows1..2, cols1..3` 区域和缩放组合
  `0.5/1.5/2.0`：
  - `0.5×0.5` → 单像素 `(1,1)`；
  - `0.5×1.5` → `rows2..4, col1`；
  - `1.5×0.5` → `row1, cols2..5`；
  - `1.5×1.5` → `rows2..4, cols2..5`；
  - `2×2` → `rows2..5, cols2..7`。
- 不做图像尺寸裁剪：探针 `zoom_edge` 将 `rows8..9,cols8..9`
  放大2倍，输出到 `rows16..19,cols16..19`（超出10×10图像）。
- 输出保持 region 坐标非负范围；输入为空返回空。

### remove_noise_region

- 对输入 region 保留“在指定结构元素方向上有邻居”的像素：
  - `n_4`：上下左右四邻域；
  - `n_8`：四个对角邻域；
  - `n_48`：全部八邻域。
- 探针 noisy 区域：
  - `n_4` 保留全部像素；
  - `n_8` 去掉只在四邻域连通、无对角邻居的 `(3,2)`；
  - `n_48` 保留全部像素。
- 输出为输入像素的子集，坐标与输入相同。

### test_region_point

- 对给定的测试点数组与区域数组，若任意测试点落在任意输入
  region 内返回 `true`，否则 `false`。
- 实数坐标在内部取整（探针 `1.6→2`、`2.4→2`）。
- 探针：base `rows1..2, cols1..3`：
  - `(1.0,2.0)`、`(1.6,2.0)`、`(2.4,2.0)` 均返回真；
  - `(100,100)` 返回假。
- HALCON 文档描述的是“多区域 × 单点”或“单区域 × 多点”；
  本实现统一对任意点/任意区域做 OR。

## Ops 参数

- `zoom_region`：`scale_width`、`scale_height`
- `remove_noise_region`：`type=n_4|n_8|n_48`
- `test_region_point`：`row`、`column`（支持逗号分隔数组）

## 测试

- 新增 `vision_tests regionmore`
  （`tests/region_more_test.cpp`）：
  - zoom 9 组 + zoom_edge 1 组 + noise 3 组 + 点测试 4 组，
    共 **17 checks，0 failure**。
- `ctest -C Release`：**58/58**。
- `vision_ops selftest`：**399 个已注册算子全部 PASS**。

## 限制与未实现

- `zoom_region` 只探针了正比例 0.5/1.5/2.0；非整数比例、极大
  缩放、输入含负坐标、补集区域未逐项探针。
- `zoom_region` 不按图像格式裁剪；与显式 `clip_region` 可组合使用。
- `remove_noise_region` 只支持 n_4/n_8/n_48；探针覆盖的噪声模式较少，
  空 region、补集 region 未专门探针。
- `test_region_point` 的实数半值取整采用 `floor(x+0.5)`；探针未覆盖
  精确 .5 边界。
- 未实现 `test_equal_region`、`test_subset_region` 等区域测试算子。

## 当前统计

- 注册 399 / 有实现 399 / 未实现 1817；2D/应用相关 877。
