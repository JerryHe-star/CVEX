# Tools/Geometry 圆/线段/矩形交集批次（2026-12-19，4 个算子）

本批新增 4 个 Tools/Geometry 算子：

- `intersection_line_circle`
- `intersection_segment_circle`
- `intersection_circles`
- `area_intersection_rectangle2`

实现：`src/common/geometry.h/.cpp`；ops 注册在 `apps/ops/ops_registry.cpp`，
分类“几何”。

## HALCON 探针确认的语义

探针：`apps/probe/probe_geometry_intersections.cpp`
golden：`tests/data/halcon_geometry_intersections_golden.txt`

### intersection_line_circle / intersection_segment_circle

- 直线由点 1、点 2 定义；Segment 版本还要求交点位于线段参数区间内。
- 圆弧：StartPhi/EndPhi（弧度）、PointOrder=`positive`/`negative`；
  角度 0 指向 +Column，正角方向在图像坐标系中为逆时针。
- 输出点顺序（探针）：
  - 直线/线段上先给出垂直投影点沿 `u=(P2-P1)/|P2-P1|` 正方向
    偏移 `+h` 的交点，再给出 `-h` 的交点；
  - 可用 `foot ± u*h` 复现，不依赖线段参数顺序。
- 完整圆弧 `StartPhi=0, EndPhi=2π, PointOrder=positive` 可用；
  弧过滤包括端点。
- 探针确认的边界行为：
  - 水平线 row=0 与半径 10 的圆交于 (0,10)、(0,-10)；
  - 弧 0..π/2 只保留 (-5,8.66025404)；
  - 负向弧按 StartPhi=π/2→EndPhi=0 或 StartPhi=π→EndPhi=0
    以及 0→π 均逐点匹配；
  - `StartPhi=0, EndPhi=2π, PointOrder=negative` 在
    line_circle/segment_circle 中退化为起点单点（探针返回 1 个交点），
    本实现保持该行为。

### intersection_circles

- 两圆不重合时使用标准圆-圆交点公式，并按两圆的圆弧范围过滤。
- 输出顺序与探针一致：以两圆心差 `d=(Δrow,Δcol)`，交点基点为
  `base = C1 + d*(a/dist)`，垂直向量 `perp = (-Δcol, Δrow)*(h/dist)`，
  先输出 `base+perp`，再输出 `base-perp`（过滤后保留顺序）。
- `IsOverlapping=1` 当且仅当两圆同心同半径，且两段圆弧有正长度的
  共同弧段；此时输出共同弧的两个端点。
  - 完全包含或相同弧：端点按逆时针顺序输出；
  - 部分重叠（两弧各有一个端点落在对方内部）：端点顺序相反
    （探针 `circles_overlap_partial`/`partial2`）；
  - 探针覆盖：相同整圆（输出同一点两次）、整圆与 0..π/2 弧、
    部分重叠、完全不重叠、两个整圆负向弧、两个不同位置的整圆。
- 同为整圆负向弧时，本操作按整圆处理（与 HALCON 探针一致）；
  该退化边界与 line_circle/segment_circle 的负向整圆行为不同。

### area_intersection_rectangle2

- 两个 rectangle2 由中心、Phi、两个半边长定义；
  Length1 沿 `(-sin(phi), cos(phi))`，Length2 沿
  `(cos(phi), sin(phi))`（row,column 坐标）。
- 使用精确凸多边形裁剪求交集面积。
- 探针结果：
  - 相同矩形：200；
  - 沿 row 平移 5：100；沿 column 平移 5：150；
  - 旋转 90°：100；旋转 45°：136.396103；不相交：0。

## 测试

- 新增 `vision_tests geomintersect`（`tests/geometry_intersections_test.cpp`）：
  - 覆盖 line/segment-circle 的正向/负向弧、整圆、无交点；
  - 覆盖两圆相交、同心同弧、部分重叠与不重叠、负向整圆；
  - 覆盖矩形交集 6 组面积；
  - 结果：**29 checks，0 failure**。
- `ctest -C Release`：**32/32**。
- `vision_ops selftest`：**351 个已注册算子全部 PASS**。

## 限制与未实现

- ops 接口每次只处理一组标量圆/线段/矩形参数，HALCON 的多值元组
  批处理形式未支持。
- `intersection_circles` 的共同弧当前针对单个共同弧段对拍；两段长弧
  产生多个共同弧段时的输出顺序未充分探测。
- 负向整圆在 line/segment-circle 与 circle-circle 中的退化行为不一致，
  已按探针分别复刻；其他极端角度（跨 2π、负角）未逐组合对拍。
- `area_intersection_rectangle2` 对零/负半边长的行为仅按返回 0 处理，
  未与 HALCON 报错语义对拍。
- 本批未实现其余 Tools/Geometry 算子：
  `intersection_line_contour_xld`、`intersection_segment_contour_xld`、
  `intersection_circle_contour_xld`、`intersection_contours_xld`、
  `distance_cc*`、`distance_rr_min*`、XLD 距离变换、Hough 系列、
  Grid Rectification、Mosaicking、scattered data interpolator 等。

## 当前统计

- 注册 351 / 有实现 351 / 未实现 1865；2D/应用相关 925。
