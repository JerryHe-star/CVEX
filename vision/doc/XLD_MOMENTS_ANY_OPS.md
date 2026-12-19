# XLD 任意阶矩批次（2026-12-19，2 个算子）

本批新增 2 个 Image/Features 算子：

- `moments_any_xld`
- `moments_any_points_xld`

实现：`src/region/xld_moments_any.h/.cpp`；分类“特征”。

## HALCON 探针确认的语义

探针：`apps/probe/probe_moments_any.cpp`
golden：`tests/data/halcon_moments_any_golden.txt`

探针使用：

- 10×10 正方形轮廓（点序为负，面积 100，质心 (5,5)）
- 4×10 矩形轮廓（点序为负，面积 40，质心 (2,5)）
- 同一轮廓上的 4 个点云（闭合重复末点被排除）

### 矩的定义

- 面积矩：`M(p,q) = ∬ row^p * col^q dA`
- 点云矩：`M(p,q) = Σ row^p * col^q`
- `P` 是行的指数、`Q` 是列的指数；输出按输入的 `(P,Q)` 对顺序
  逐个排列，多个轮廓时按轮廓顺序拼接。
- 点云版本在轮廓首尾相同时**不计算重复的末尾点**。

### Mode

- `unnormalized`：原始矩。
- `unnormalized_central`：绕指定中心 `(CenterRow,CenterCol)` 的矩。
- `normalized`：原始矩 / `Area`。
- `central`：中心矩 / `Area`。
- 探针的 4 种 Mode × 面积/点云 × 方形/矩形均逐值对齐。

探针示例（正方形，Area=100，Center=(5,5)）：

- `P=[0,1,2,0,1,2]`、`Q=[0,0,0,1,1,1]`
  - unnormalized：`[100,500,3333.3333,500,2500,16666.6667]`
  - unnormalized_central：`[100,0,833.3333,0,0,0]`
  - normalized：`[1,5,33.3333,5,25,166.6667]`
  - central：`[1,0,8.3333,0,0,0]`
- 对应点云（Area=4，4 个点）：
  - unnormalized：`[4,20,200,20,100,1000]`
  - central：`[1,0,25,0,0,0]`

矩形验证了行列指数方向：`M(1,0)=80` 对应行方向，
`M(0,1)=200` 对应列方向。

### 面积矩计算

- 面积矩通过 Green 定理沿多边形边做积分，不显式栅格化区域；
  支持任意非负整数指数。
- 面积/质心/点序在 HALCON 中由调用者传入（通常来自
  `area_center_xld` / `area_center_points_xld`）。
- 本批 ops 接口自动调用对应的 `area_center_*` 计算这些值。
- 面积矩的点序符号按 `area_center_xld` 返回的 `pointOrder` 修正，
  探针中“negative”点序得到正面积矩。

## Ops 参数

- 输入类型：`Contour`（当前轮廓数组）。
- `mode`：`unnormalized` / `unnormalized_central` / `normalized` /
  `central`。
- `p`、`q`：逗号分隔的非负整数列表，长度必须相同。
- 输出文本：`contour[i].M[p][q] = value`。

## 测试

- 新增 `vision_tests xldmoments`（`tests/xld_moments_any_test.cpp`）：
  - 正方形 4 种 Mode 的面积矩与点云矩；
  - 矩形 3 种面积矩 + 3 种点云矩；
  - 结果：**14 checks，0 failure**。
- `ctest -C Release`：**41/41**。
- `vision_ops selftest`：**370 个已注册算子全部 PASS**。

## 限制与未实现

- ops 接口不暴露 HALCON 的 `Area`、`CenterRow`、`CenterCol`、
  `PointOrder` 输入参数，而是从当前轮廓自动计算；若调用者需要传入
  自定义值（或非真实质心），当前 GUI/CLI 参数无法表达。
- 仅用方形、矩形和 4 点点云探针验证；其他轮廓形状、交错轮廓、
  P/Q 较大指数等未逐项对拍。
- 开放轮廓的面积矩由 Green 定理自动闭合并按给定点序计算；退化轮廓
  和面积为 0 且归一化模式的行为未系统探针，归一化时会抛异常。
- 本批未实现其余 XLD 特征算子：`rectangularity_xld`、
  `dist_ellipse_contour_points_xld`、`dist_ellipse_contour_xld`、
  `local_max_contours_xld`、`max_parallels_xld`、`info_parallels_xld` 等。

## 当前统计

- 注册 370 / 有实现 370 / 未实现 1846；2D/应用相关 906。
