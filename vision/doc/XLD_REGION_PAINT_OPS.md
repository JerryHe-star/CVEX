# XLD 圆生成、XLD→区域、区域凸包与 paint 批次（2026-12-19，6 个算子）

本批新增 6 个 HALCON 算子：

- XLD Creation：`gen_circle_contour_xld`
- Regions Creation：`gen_region_contour_xld`、`gen_region_polygon_xld`
- Regions Access：`get_region_convex`
- Image Manipulation：`paint_region`、`overpaint_region`

实现：

- `src/region/xld_creation.*`（圆轮廓）
- `src/region/region_creation.*`（XLD→region）
- `src/region/region_primitives.*`（`regionConvexHullVertices`）
- `src/filter/image_ops.*`（`paintRegion`）
- `apps/ops/ops_registry.cpp`（注册/调度）

## 按 HALCON 探针确认的语义

探针：

- `apps/probe/probe_xld_circle_ellipse.cpp`（圆轮廓采样）
- `apps/probe/probe_region_xld_convert.cpp`（XLD→region、get_region_convex）
- `apps/probe/probe_region_line.cpp`（`gen_region_line` 对照）
- `apps/probe/probe_paint_region.cpp`（paint 行为）

### gen_circle_contour_xld

- 采样角步长：`step = 2*asin(Resolution/(2*Radius))`（弦长 ≤ Resolution）；
- 有效方向上的跨度 `span`：positive 时若 `EndPhi<StartPhi` 则把 EndPhi 加 2π；
  negative 时若 `EndPhi>StartPhi` 则把 EndPhi 减 2π；
- 点数：`N=ceil(span/step)` 个步进点 + 最终 EndPhi 点；
- `PointOrder='negative'` 从 Start 向负方向走，完整圆（`0..2π`）得到 1 个
  闭合点（与 HALCON 20.11 探针一致）；
- 坐标：`row = Row - Radius*sin(angle)`，`col = Column + Radius*cos(angle)`；
- 完整圆（首末点相等）设置为闭合。探针覆盖 positive/negative、完整圆/
  半圆/任意弧、非整数半径 ('c_frac')，点数、闭合、逐点一致。

### gen_region_contour_xld / gen_region_polygon_xld

- **gen_region_contour_xld**：轮廓点坐标四舍五入到整数，开放轮廓先闭合，
  `mode='filled'` 按行填充，`'margin'` 仅边缘；与 HALCON 的圆轮廓转 region
  探针（12×10 mask）逐像素一致。
- **gen_region_polygon_xld**：HALCON 使用亚像素 XLD 多边形边界做 Bresenham
  采样（不是先圆整顶点再走整数线）。本实现按边：
  - 取较长坐标轴为步进轴，在 `round(start)`..`round(end)` 的整数坐标上
    线性插值另一个坐标并四舍五入，得到边缘像素；
  - 开放多边形自动加首尾边；
  - `filled` 再填充每行的边缘间隙。
  - 探针对照：四边形 polygon（12×10 filled/margin）以及坐标含 0.5 的
    正方形填充 mask 逐像素一致；`gen_region_polygon`（非 XLD 版本）的整数
    线对照说明了两者的差别。
- 两个算子都只支持 `mode`，未暴露 `set_system('neighborhood')`。

### get_region_convex

- 输出凸包顶点，HALCON 的遍历方向与本库内部凸包相反；HALCON 从**最上行的
  最右顶点**开始，最后重复首点。
- 本库 `regionConvexHullVertices` 已按此反向/起点规则输出（不含重复首点）；
  ops 文本会追加首点。
- 探针对照：XLD 四边形 filled region 的 7 点输出、矩形 region 的 5 点输出
  逐值/逐序一致。
- 探针中的 HALCON `gen_circle` 区域凸包未用于 golden（该 `gen_circle`
  栅格化是既有实现，与本批无关）。

### paint_region / overpaint_region

- 输入图像背景保留，仅把区域像素写成 Grayval；`Type='fill'` 用整个区域，
  `'margin'` 用 region 的 inner 边界。
- 探针：byte 图 Grayval=100.7 写入后为 101（四舍五入），fill 与 margin
  逐像素一致；overpaint 与 paint 输出相同（本库图像无 domain，且写时用
  副本，不原地修改传入图像）。
- `paintRegion` 支持 Byte/Int1/Int2/UInt2/Int4/Float；整数四舍五入后饱和，
  Float 直接写；Direction/Cyclic 等特殊类型暂不支持。

## 测试

- 新增 `vision_tests xldregion`（`tests/xld_region_paint_test.cpp`）：
  - 圆轮廓 6 组参数逐点/闭合对照；
  - 圆轮廓→region filled/margin；
  - XLD 多边形→region filled/margin；
  - 含 0.5 顶点正方形圆整；
  - get_region_convex 四边形、矩形；
  - paint/overpaint fill/margin；
  - 结果：**17 checks，0 failure**。
- CTest：新增 `xldregion`，`ctest -C Release` **20/20**。
- `vision_ops selftest`：**245 个已注册算子全部 PASS**。

## 本批未实现 / 限制

- `gen_ellipse_contour_xld` 未实现（椭圆参数步长/点数公式尚未闭环）。
- `gen_region_hline`、`gen_region_histo`、`gen_circle_sector`/
  `gen_ellipse_sector`、`gen_random_region(s)` 仍缺失；`get_region_polygon`
  仍未实现。
- `gen_region_contour_xld` 通用亚像素轮廓未穷举探针；当前按文档的坐标四舍五入
  + Bresenham 实现。
- `get_region_convex` 不输出修改后的轮廓；孔洞不影响外壳凸包。
- paint 算子单区域、单灰度值、单通道；未支持 region 数组和 Grayval 元组；
  Direction/Cyclic 值域处理未实现。
- `overpaint_region` 在 HALCON 中修改输入图像，本库返回新图像（ops 层无法
  改变只读输入）。

## 当前统计

- 注册 245 / 有实现 245 / 未实现 1971；2D/应用相关 1031。
