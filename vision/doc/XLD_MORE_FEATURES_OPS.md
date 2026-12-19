# XLD 额外特征批次（2026-12-19，3 个算子）

本批新增 3 个 XLD 特征/几何算子：

- `get_contour_angle_xld`
- `get_regress_params_xld`
- `dist_rectangle2_contour_points_xld`

实现：`src/region/xld_more_features.h/.cpp`。

## HALCON 探针

- `apps/probe/probe_xld_more_features.cpp`：切向角与旋转矩形距离。
- `apps/probe/probe_xld_regress.cpp`：回归线参数（先调用
  `regress_contours_xld` 生成回归属性）。
- golden：`tests/data/halcon_xld_more_features_golden.txt`。

## get_contour_angle_xld

探针使用 16 点 U 形轮廓（XLD 坐标 x=col、y=row）。

- 绝对角度定义为
  `atan2(-(row2-row1), col2-col1)`，归一化到 `[0, 2π)`。
- 当前点 i、Lookaround=L 的窗口：
  - `end = min(n-1, i+L)`
  - `start = max(0, end - 2*L)`
  - 轮廓点数必须满足 `n >= 2*L+2`。
- `CalcMode='range'`：窗口首点到末点的线段方向。
- `CalcMode='mean'`：窗口内各相邻点方向角的算术平均。各段角先取
  `(-π, π]`，并在窗口内**按连续性解缠**（相邻段差不超过 π）后再
  平均；最后归一化到 `[0, 2π)`。
- `CalcMode='regress'`：对窗口内点做总体最小二乘直线拟合，方向符号
  由窗口首点→末点的弦方向确定。
- `AngleMode='rel'`：先求 abs 角序列，再返回相对前一点的差并归一化
  到 `(-π, π]`；第 0 点为 0。
- 探针的 2 种 AngleMode × 3 种 CalcMode × 2 种 Lookaround 共 12 组、
  每组 16 个角度逐值对齐。

## get_regress_params_xld

- HALCON 20.11 的该算子要求先调用 `regress_contours_xld` 写入回归
  属性，否则报 #3261“Contour attribute not defined”。
- 本实现直接对轮廓点做最小二乘（TLS）回归，等价于
  `regress_contours_xld(..., 'no', ...)` 后的参数；未实现
  `regress_contours_xld` 的 `drop/gauss/median` 稳健模式。
- 参数语义（探针确认）：
  - 轮廓点按 x=col、y=row 计算；
  - 法向量 `(Nx,Ny)` 从原点指向直线，`Dist >= 0`；
  - `Fp`/`Lp` 是轮廓首/末点投影到回归线后的 `(x,y)`；
  - `Mean` 为点到回归线的平均距离；
  - `Deviation` 为距离的**样本标准差**（除以 n-1）。
- 探针：矩形区域轮廓（27 点）与 L 形区域轮廓（32 点）：
  - 矩形 `Nx=0.0396346785, Ny=0.999214232, Dist=3.1482234,
    Mean=1.70647407, Deviation=0.584499359`；
  - L 形 `Nx=0.459672332, Ny=0.888088584, Dist=5.51670599,
    Mean=1.80193663, Deviation=1.13090253`。
- 测试使用本库的 `gen_contour_region_xld('center')` 生成同形区域轮廓，
  回归参数逐值对齐。

## dist_rectangle2_contour_points_xld

- 计算轮廓点到**旋转矩形边界**的欧氏距离，不是到矩形内部的距离：
  矩形内部的点也有到最近边界的正距离。
- 局部坐标（探针反推）：
  - `dx=col-Column, dy=row-Row`
  - `u=dx*cos(Phi) - dy*sin(Phi)`
  - `v=dx*sin(Phi) + dy*cos(Phi)`
  - 半边长分别为 `Length1`（u 轴）与 `Length2`（v 轴）。
- 距离：
  - 在矩形内：`min(Length1-|u|, Length2-|v|)`；
  - 两侧均在外部：到角点的欧氏距离；
  - 仅一侧在外：到对应边的距离。
- `ClippingEndPoints` 丢弃轮廓首尾各若干点，输出长度为
  `n - 2*ClippingEndPoints`。
- 探针：clip=0/1/2、Phi=0/π/2/π/4 全部逐值对齐。

## Ops 参数

- `get_contour_angle_xld`：输入 Contour；`AngleMode=abs|rel`、
  `CalcMode=range|mean|regress`、`Lookaround`。
- `get_regress_params_xld`：输入 Contour；无参数。
- `dist_rectangle2_contour_points_xld`：输入 Contour；
  `ClippingEndPoints`、`Row`、`Column`、`Phi`、`Length1`、`Length2`。

## 测试

- 新增 `vision_tests xldmore`（`tests/xld_more_features_test.cpp`）：
  - 12 组切向角、6 组矩形距离、2 组回归参数；
  - 结果：**22 checks，0 failure**。
- `ctest -C Release`：**40/40**。
- `vision_ops selftest`：**368 个已注册算子全部 PASS**。

## 限制与未实现

- 未实现 `regress_contours_xld`；`get_regress_params_xld` 只提供全点
  TLS，不支持稳健回归模式/属性接口。
- 切向角的零长度窗口、首尾同点且弦为零、isotropic 窗口等退化情形
  未专门探针；当前采用回退方向。
- 矩形距离的 `ClippingEndPoints > n/2`、负/零半边长等错误输入未
  逐项对拍；当前分别返回空数组/抛异常。
- 未实现其余 XLD 特征算子：`rectangularity_xld`、
  `dist_ellipse_contour_points_xld`、`dist_ellipse_contour_xld`、
  `moments_any_xld`、`moments_any_points_xld`、`local_max_contours_xld`、
  `max_parallels_xld`、`info_parallels_xld` 等。

## 当前统计

- 注册 368 / 有实现 368 / 未实现 1848；2D/应用相关 908。
