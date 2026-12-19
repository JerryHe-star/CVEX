# XLD 形状特征批次（2026-12-19，10 个算子）

本批新增 10 个 XLD 形状特征算子：

- 点云特征：`elliptic_axis_points_xld`、`orientation_points_xld`、
  `eccentricity_points_xld`
- 面积/轮廓特征：`elliptic_axis_xld`、`eccentricity_xld`、
  `height_width_ratio_xld`、`convexity_xld`、`smallest_circle_xld`、
  `diameter_xld`
- 自交检测：`test_self_intersection_xld`

实现：`src/region/xld_shape_features.h/.cpp`；注册分类“特征”，输入类型
`Contour`。

## 探针与公式

探针：`apps/probe/probe_xld_features2.cpp`（HALCON 20.11；open/closed/circle/
nonconvex 四条轮廓，外加 bowtie 自交轮廓）。

- `elliptic_axis_points_xld(XLD, Ra, Rb, Phi)`：
  - 对点云（闭合时去掉重复末点）计算归一化二阶中心矩
    `mu_xx, mu_yy, mu_xy`；
  - `Ra = 2*sqrt(lambda_max)`，`Rb = 2*sqrt(lambda_min)`；
  - `Phi = normalizeHalfPi(-0.5*atan2(2*mu_xy, mu_xx-mu_yy))`；
  - 探针对 open/closed/circle/nonconvex 逐值一致（circle 的 Phi 在
    1e-4 容差内）。
- `orientation_points_xld(XLD, Phi)`：
  - 同上的点云 `Phi`；
  - 取离点云质心最远的点 `p_m`，若 `p_m-c` 与 Phi 主轴方向
    `(cos(phi), -sin(phi))` 的点积小于 0，则 Phi 加 pi；
  - 两点轮廓按 HALCON 文档取首点到第二点的方向；
  - 探针对 open/closed/nonconvex/circle 结果一致。
- `eccentricity_points_xld(XLD, Anisometry)`：`Anisometry = Ra/Rb`。
- `elliptic_axis_xld(XLD, Ra, Rb, Phi)`：
  - 自动闭合开放轮廓，用面积二阶中心矩计算；
  - 与 `elliptic_axis_points_xld` 相同的特征值/Phi 约定；
  - 探针 open/closed/nonconvex 逐值一致，circle 的 Phi 容差 1e-4。
- `eccentricity_xld(XLD, Anisometry, Bulkiness, StructureFactor)`：
  - `Anisometry = Ra/Rb`；
  - `Bulkiness = pi*Ra*Rb/A`；
  - `StructureFactor = Anisometry*Bulkiness - 1`；
  - 探针四条轮廓逐值一致。
- `height_width_ratio_xld(XLD, Height, Width, Ratio)`：
  - Height = RowMax-RowMin，Width = ColMax-ColMin；
  - Ratio = Height/Width；探针逐值一致。
- `convexity_xld(XLD, Convexity)`：
  - `Convexity = 轮廓面积 / 凸包面积`；
  - 开放轮廓自动闭合；非凸探针得到 0.928571429。
- `smallest_circle_xld(XLD, Row, Column, Radius)`：
  - 最小包围圆（随机增量算法，固定随机种子）；探针四条轮廓中心/半径一致
    （1e-4 容差）。
- `diameter_xld(XLD, Row1, Column1, Row2, Column2, Diameter)`：
  - 点集最大距离及端点；端点按列升序、再按行升序输出（HALCON 探针）：
    open/closed/nonconvex 逐端点一致；
  - circle 存在多对距离仅差 1e-7 的近似直径，HALCON 与逐对枚举可能选到不同
    的一对，因此测试对 circle 只比较 Diameter 值，仍校验其余三条轮廓端点。
- `test_self_intersection_xld(XLD, CloseXLD, DoesIntersect)`：
  - CloseXLD=true 时用首尾连线闭合开放轮廓；
  - 检测非相邻线段相交/接触（相邻段共享端点不算）；
  - 探针四个普通轮廓均为 0；bowtie 在 CloseXLD=false 时为 0、true 时为 1，
    本实现一致。

## 探针数据与测试

- 输入点集：复用 `tests/data/halcon_xld_open/closed/circle.points.txt`；
  nonconvex 与 bowtie 点集在测试代码中重建。
- Golden：`tests/data/xld_shape_golden.txt`（42 行：4 条轮廓 × 10 个特征 +
  bowtie 两个 CloseXLD 结果）。
- 新增 `vision_tests xldshape`（`tests/xld_shape_test.cpp`）：
  - 逐行解析 golden，比较全部浮点特征/端点顺序/自交布尔；
  - 结果：**42 checks，0 failure**。
- `ctest -C Release`：**19/19**。
- `vision_ops selftest`：**239 个已注册算子全部 PASS**。

## 本批未实现

- `rectangularity_xld`（需要与输入同阶矩的矩等价矩形及面积差归一化）。
- `moments_xld`、`moments_points_xld`、`moments_any_*`、`get_regress_params_xld`、
  `local_max_contours_xld`、`max_parallels_xld`、`info_parallels_xld`、
  `get_contour_angle_xld`、`test_xld_point`、`select_xld_point`、
  `dist_*_xld` 等 XLD/Features。
- `elliptic_axis_points_xld` 的 Phi 在近圆点集上数值敏感，测试容差为 1e-4。
- `smallest_circle_xld` 使用固定种子随机增量算法；对退化/共线点集的
  HALCON 特殊行为未逐项覆盖。
- 本库 `test_self_intersection_xld` 不输出修改后的轮廓，只输出布尔结果。

## 当前统计

- 注册 239 / 有实现 239 / 未实现 1977；2D/应用相关 1037。
