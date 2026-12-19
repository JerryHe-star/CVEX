# Region/Contour 几何距离批次（2026-12-19，6 个算子）

本批新增 6 个 Region/Contour 距离算子：

- Region 输入：`distance_pr`、`distance_lr`、`distance_sr`
- Contour 输入：`distance_pc`、`distance_lc`、`distance_sc`

实现：`src/region/region_contour_distance.h/.cpp`；分类“几何”。

## HALCON 探针确认的语义

探针：`apps/probe/probe_distance_rc.cpp`
golden：`tests/data/halcon_distance_rc_golden.txt`（17 行，按 min/max 成对）

探针区域为 rows10..20、cols20..30，轮廓为对应的矩形闭合折线。

- `distance_pr`：
  - `DistanceMin/Max` = 点到区域内所有像素中心的最小/最大欧氏距离；
  - 若点位于区域内，`DistanceMin=0`（探针点 (15,25) → min 0、max 7.0710678）。
- `distance_lr`：
  - 区域内所有像素到无限直线的正交距离范围；
  - 直线穿过区域时最小值为 0。
- `distance_sr`：
  - `DistanceMin` = 区域像素到线段（含端点裁剪）的最小距离；
  - `DistanceMax` = 区域像素到线段上点的最大距离（在线段端点取得；
    探针上方平行线段 max 33.5410197）。
- `distance_pc`：
  - 每个测试点返回一组 `{DistanceMin,DistanceMax}`；
  - min 为点到轮廓各线段的最小距离，max 为点到轮廓线段上点的最大距离；
  - 多个测试点按点顺序返回多个 min/max（探针 two_points 返回两组）。
- `distance_lc`：
  - 轮廓各点/线段到无限直线的正交距离范围；
  - 直线穿越轮廓边时 min 为 0（探针 row15 直线 → min 0、max 5）。
- `distance_sc`：
  - 线段与轮廓各线段的距离范围（线段-线段）：
  - 上方平行探针 max 33.5410194；穿越轮廓 min 0；轮廓内侧短线段
    min 4、max 7.8102498。
- 轮廓处理按连续点构成线段；若 XLD `closed` 且首尾不同，会补最后一段。

## 测试

- 新增 `vision_tests distancerc`（`tests/region_contour_distance_test.cpp`）：
  - 覆盖 6 个算子的 17 组结果；
  - 包括 `distance_pc` 多测试点输出顺序；
  - 结果：**17 checks，0 failure**。
- `ctest -C Release`：**26/26**。
- `vision_ops selftest`：**318 个已注册算子全部 PASS**。

## 限制与未实现

- `distance_pr/lr/sr` 当前 ops 输入使用单个 `Region`；未支持 HALCON 的
  多区域数组对每个区域输出结果。
- Region 运算逐像素遍历，未使用距离变换加速；大区域性能非最优。
- 点到区域的最小距离在“点位于区域内”时按 `Region::contains` 置 0；
  对非整数坐标的边界情况未逐项与 HALCON 对拍。
- 本批未实现：
  - `distance_cc`、`distance_cc_min`、`distance_cc_min_points`、
    `distance_contours_xld`；
  - `distance_rr_min`、`distance_rr_min_dil`；
  - 轮廓/圆/椭圆交点系列（`intersection_line_contour_xld`、
    `intersection_segment_contour_xld`、`intersection_line_circle`、
    `intersection_segment_circle`、`intersection_circles`、
    `intersection_contours_xld`）；
  - `area_intersection_rectangle2`；
  - XLD 距离变换家族（create/apply/read/write/serialize/get/set param）。
- 本批 golden 使用单个 contour 与单个 region；未见多 contour/多 region
  的 HALCON 输出对拍。

## 当前统计

- 注册 318 / 有实现 318 / 未实现 1898；2D/应用相关 958。
