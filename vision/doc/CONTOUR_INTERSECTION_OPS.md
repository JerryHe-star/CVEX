# XLD 轮廓求交批次（2026-12-19，3 个算子）

本批新增 3 个 Tools/XLD 交集算子：

- `intersection_line_contour_xld`
- `intersection_segment_contour_xld`
- `intersection_circle_contour_xld`

实现：`src/region/contour_intersections.h/.cpp`；分类“几何”。

## HALCON 探针确认的语义

探针：`apps/probe/probe_contour_intersections.cpp`
golden：`tests/data/halcon_contour_intersections_golden.txt`

探针使用开放折线、闭合折线、线段、完整/部分圆，以及开放/闭合轮廓。

- 输入轮廓的每一段都与直线、线段或圆弧求交。
- 交点输出顺序按 **Column 升序，其次 Row 升序**：
  - 闭合轮廓被 row=5 水平线穿过：输出 (5,0)、(5,10)；
  - 被 col=5 竖直线穿过：输出 (0,5)、(10,5)；
  - 圆与闭合轮廓：输出 (5,0)、(0,5)。
- 直线/线段与轮廓有共线部分时 `is_overlapping = 1`，并输出
  重叠部分的端点：
  - 直线 row=0 与折线顶部重叠：输出 (0,0)、(0,10)；
  - 线段 (0,2)-(0,8)：输出 (0,2)、(0,8)。
- 线段与轮廓无重叠且无交点时返回空。
- 圆弧版本（circle-contour）按 StartPhi/EndPhi/PointOrder 过滤；
  探针中完整圆与 0..π/2 圆弧均与轮廓交点一致。
- 重复的顶点交点会去重。

## Ops 参数

- 输入类型均为 `InputKind::Contour`（当前轮廓数组）。
- `intersection_line_contour_xld`：`line_row1`、`line_col1`、
  `line_row2`、`line_col2`。
- `intersection_segment_contour_xld`：`segment_row1`、`segment_col1`、
  `segment_row2`、`segment_col2`。
- `intersection_circle_contour_xld`：`circle_row`、`circle_col`、
  `circle_radius`、`circle_start_phi`、`circle_end_phi`、
  `circle_point_order`。
- 输出文本包含 `row = [...]`、`column = [...]`；line/segment 版另有
  `is_overlapping = 0/1`。

## 测试

- 新增 `vision_tests contourint`（`tests/contour_intersections_test.cpp`）：
  - 覆盖 6 组 line-contour、3 组 segment-contour、3 组 circle-contour；
  - 结果：**12 checks，0 failure**。
- `ctest -C Release`：**37/37**。
- `vision_ops selftest`：**360 个已注册算子全部 PASS**。

## 限制与未实现

- 退化直线（两端点相同）在 HALCON 探针中返回轮廓顶点并标记
  `is_overlapping=1`；本实现对此抛异常，不保证该退化行为。
- 多个轮廓/多段重叠的端点顺序未充分探针；当前实现全局按
  Column/Row 排序并在 1e-9 内去重。
- 轮廓顶点恰好落在直线上时的去重、零长度段、闭合标志与实际首尾点
  不一致等边界情形未逐项对拍。
- 本批未实现其余 Tools/XLD 交集与距离算子：
  `intersection_contours_xld`、`distance_cc*`、`distance_rr_min*`、
  XLD 距离变换等。

## 当前统计

- 注册 360 / 有实现 360 / 未实现 1856；2D/应用相关 916。
