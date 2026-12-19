# 亚像素灰度访问批次（2026-12-19，2 个算子）

本批新增 2 个 Image/Access 算子：

- `get_grayval_interpolated`
- `get_grayval_contour_xld`

实现：`src/filter/image_interpolation.h/.cpp`；分类“图像”。

## HALCON 探针确认的语义

探针：`apps/probe/probe_grayval_interpolated.cpp`
golden：`tests/data/halcon_grayval_interpolated_golden.txt`

探针图像为 8×8 byte 图：

```
v(r,c) = (r*37 + c*17 + 5) mod 256
```

采样点：内部、四角和边界附近共 12 个坐标。

### get_grayval_interpolated

- 坐标限制与文档一致：`-0.5 <= Row < height-0.5`、
  `-0.5 <= Column < width-0.5`；越界报错。
- 输出为实数序列；不处理图像 domain。
- `bilinear`：4 邻域双线性。
- `bicubic`：16 邻域 Keys 三次卷积，`a = -0.5`。
- 边界：探针确认使用**边缘复制（clamp）**；例如
  (7.4,0.2) 与 (0.2,7.4) 的 bicubic 结果和 clamp 公式一致，
  而与 reflect-101 不一致。
- `bicubic_clipped`：与 bicubic 相同，但结果裁剪到输入图像类型的
  表示范围；探针中 (7.4,0.2) 的 bicubic 为 -5.75091068857，
  bicubic_clipped 为 0。
- Direction/Cyclic 图像按 byte 处理；Complex 图像本实现暂不支持。
- 探针确认的典型值（8×8 测试图）：
  - (1.3,2.7)：bilinear 98.9999990463，bicubic 98.9999990463；
  - (3.8,4.2)：bilinear 216.999994993，bicubic 234.432572571；
  - (5.1,5.9)：bilinear 37.9999980927，bicubic 27.212102406；
  - (7.4,0.2)：bicubic -5.75091068857，clipped 0。

### get_grayval_contour_xld

- 对每个 contour/polygon 的每个点用同一插值方法取灰度值；
- 探针 5 点轮廓输出 5 个值，顺序与轮廓点顺序一致；
- 三个插值模式（bilinear/bicubic/bicubic_clipped）与同一坐标的
  `get_grayval_interpolated` 结果一致。

## GUI/CLI 参数

- `get_grayval_interpolated`：`rows`、`columns`（逗号分隔实数）和
  `interpolation`（bilinear/bicubic/bicubic_clipped）。
- `get_grayval_contour_xld`：`interpolation`，使用当前轮廓；
  当前图像同时作为灰度来源。
- 该 ops 注册为 Contour 输入类型，selftest 会为它构造测试轮廓。

## 测试

- 新增 `vision_tests grayval`（`tests/grayval_interpolation_test.cpp`）：
  - 12 个采样点 × 3 种插值模式；
  - 5 点轮廓 × 3 种插值模式；
  - 共 57 个数值检查；
  - 结果：**57 checks，0 failure**。
- `ctest -C Release`：**33/33**。
- `vision_ops selftest`：**353 个已注册算子全部 PASS**。

## 限制与未实现

- Complex 图像未实现；Direction/Cyclic 按 byte 处理。
- `bicubic_clipped` 的探针只实际触发下界裁剪（负值→0）；
  上界裁剪按文档实现并用单元测试公式侧覆盖，但未单独取得 HALCON
  上界裁剪探针值。
- `get_grayval_contour_xld` 的 contour 数组、闭合轮廓和零长度轮廓
  未逐项对拍；当前实现按所有点顺序返回。
- 本批未实现其余 Image/Access 算子：
  `paint_xld`、`get_image_pointer1`、`get_image_pointer1_rect`、
  `get_image_pointer3`、`get_image_time`。

## 当前统计

- 注册 353 / 有实现 353 / 未实现 1863；2D/应用相关 923。
