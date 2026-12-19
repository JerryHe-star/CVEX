# Tools/Geometry 批次（2026-12-19，14 个算子）

本批新增 14 个点/线/线段/椭圆几何算子：

- 角度/直线：`angle_lx`、`angle_ll`、`line_orientation`、`line_position`
- 距离/投影：`distance_pp`、`distance_pl`、`distance_ps`、`distance_ss`、
  `distance_sl`、`projection_pl`
- 交点：`intersection_lines`、`intersection_segments`、
  `intersection_segment_line`
- 椭圆参数点：`get_points_ellipse`

实现：`src/common/geometry.h/.cpp`；Ops 分类“几何”。

## HALCON 探针确认的语义

探针：

- `apps/probe/probe_geometry_ops.cpp`
- `apps/probe/probe_geometry_details.cpp`
- golden：`tests/data/halcon_geometry_golden.txt`（81 行）

约定与公式：

- `angle_lx = atan2(-(row2-row1), col2-col1)`（数学正方向，图像行向下）。
- `angle_ll` 为从第一条线向量逆时针转到第二条线的角度
  `atan2(cross,dot)`，范围与 HALCON 一致。
- `line_orientation` 为 `(-pi/2, pi/2]` 范围内的直线朝向（无向直线）。
- `line_position` = {中心行/列, 欧氏长度, line_orientation}。
- `distance_pp` = 欧氏距离；`distance_pl` = 点到无限直线的正交距离。
- `distance_ps`：
  - `DistanceMin` = 点到线段的最小距离（投影在线段内取垂距，否则取最近端点）；
  - `DistanceMax` = 点到两个端点的最大距离。
- `distance_ss`：
  - `DistanceMin` = 两线段最小距离（相交/接触为 0）；
  - `DistanceMax` = 四个端点对的最大距离。
- `distance_sl`：线段到无限直线的正交距离范围。
- `projection_pl`：点在无限直线上的正交投影。
- `intersection_lines`：
  - 非平行：返回 1 个交点；
  - 相同直线：无点，`IsOverlapping=1`；
  - 平行不同直线：无点，`IsOverlapping=0`。
- `intersection_segments`：
  - 相交：1 个点，overlap=0；
  - 共线重叠：2 个端点（沿第一线段顺序），overlap=1；
  - 仅端点接触：1 个点，overlap=0；
  - 分离/平行：无点，overlap=0。
- `intersection_segment_line`：
  - 相交：1 点，overlap=0；
  - 线段在直线上：线段两端点，overlap=1；
  - 平行不同线：无点，overlap=0。
- `get_points_ellipse`：
  - 局部点 `dr=-Radius2*sin(a)`、`dc=Radius1*cos(a)`；
  - 再按 `Phi` 旋转：`row'=dr*cos(Phi)-dc*sin(Phi)`、
    `col'=dr*sin(Phi)+dc*cos(Phi)`；
  - 加上中心 `(Row,Column)`。

## 测试

- 新增 `vision_tests geometryops`（`tests/geometry_test.cpp`）：
  - 覆盖 14 个算子的基本/边界/重叠场景；
  - 点椭圆、两条线/线段交点、重叠端点数组与 overlap 标志；
  - 结果：**43 checks，0 failure**。
- `ctest -C Release`：**23/23**。
- `vision_ops selftest`：**296 个已注册算子全部 PASS**。

## 限制与未实现

- ops 使用 `InputKind::Image` 占位输入，几何算子本身不读取图像。
- 退化直线/线段只在部分入口处抛异常，未完整复刻 HALCON 的所有异常码。
- 未实现：Region 输入的 `distance_lr`/`distance_pr`/`distance_sr`，
  轮廓输入的 `distance_cc`/`distance_pc`/`distance_lc`/`distance_sc`/
  `distance_contours_xld`，圆/椭圆/轮廓交点系列，`area_intersection_rectangle2`，
  以及 XLD 距离变换家族（create/apply/serialize/read/get param 等）。
- 交点算子的数值使用 double 计算；golden 容差为 1e-5（相对/绝对混合）。

## 当前统计

- 注册 296 / 有实现 296 / 未实现 1920；2D/应用相关 980。
