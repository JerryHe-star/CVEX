# sort_contours_xld / clip_contours_xld 批次（2026-12-19，2 个 XLD 变换算子）

本批新增 2 个 XLD Transformations 算子：

- `sort_contours_xld`
- `clip_contours_xld`

实现：`src/region/xld_transform_ops.*`。

## HALCON 探针确认的语义

探针：

- `apps/probe/probe_sort_contours.cpp`
- `apps/probe/probe_clip_contours.cpp`

golden：

- `tests/data/halcon_sort_contours_golden.txt`
- `tests/data/halcon_clip_contours_golden.txt`

### sort_contours_xld

- 对每个轮廓用轴平行包围矩形求位置，`SortMode` 选择参考角：
  - `upper_left`：`(minRow, minCol)`
  - `upper_right`：`(minRow, maxCol)`
  - `lower_left`：`(maxRow, minCol)`
  - `lower_right`：`(maxRow, maxCol)`
- `RowOrCol='row'`：先按参考行、再按参考列排序；
  `RowOrCol='column'`：先按参考列、再按参考行排序。
- `Order='true'` 递增，`false` 递减。
- 探针用两组共 10 个矩形轮廓，覆盖 4 个参考角 ×
  row/column × `Order` 的组合共 20 组，全部逐值一致。
- 限制：`SortMode='character'`（按行跨度合并的同线排序）尚未实现，
  当前调用会抛错；默认及四个角模式已完整实现。

### clip_contours_xld

- 以整数矩形 `Row1, Column1, Row2, Column2` 指定的**区域**裁剪：
  矩形对应坐标范围为
  `row ∈ [Row1-0.5, Row2+0.5)`、
  `col ∈ [Column1-0.5, Column2+0.5)`
  （下界含、上界不含；由 1.5/2/2.5/5/5.5 边界探针确认）。
- 只保留落在矩形内的轮廓点；连续的内点组成一个输出轮廓。
- 不进行边界插值：
  - 完全在内的线段保留；
  - 跨越矩形的线段丢弃；
  - 孤立内点保留为单点轮廓；
  - 所有点都在外的输入轮廓输出为空。
- 输入轮廓的坐标与顺序原样保留；闭合轮廓在其全部点都在内时保留
  重复端点。
- 探针覆盖：水平线、对角线、折线、边界半像素、闭合在内、闭合全在
  外共 6 组，全部一致。

## Ops 参数

- `sort_contours_xld`：
  - `sort_mode=upper_left|upper_right|lower_left|lower_right|character`
  - `order=true|false`
  - `row_or_col=row|column`
- `clip_contours_xld`：
  - `row1`, `column1`, `row2`, `column2`

## 测试

- 新增 `vision_tests sortcontours`（`tests/sort_contours_test.cpp`）：
  - 20 checks，0 failure。
- 新增 `vision_tests clipcontours`（`tests/clip_contours_test.cpp`）：
  - 6 checks，0 failure。
- 另外，本轮为两个**既有**算子补充了探针回归：
  - `zero-crossing`：13 checks；
  - `clip-region`：14 checks；
  - 这两个算子此前已注册，故注册数不增加。
- `ctest -C Release`：**53/53**。
- `vision_ops selftest`：**388 个已注册算子全部 PASS**。

## 限制与未实现

- `sort_contours_xld` 的 `character` 模式未实现；其余四角模式与
  row/column/order 已探针对拍。
- `clip_contours_xld` 未处理闭合轮廓跨越边界时首尾内点应否在闭合处
  合并的细节（本轮探针未覆盖该组合）；也不复制边界交点。
- 轮廓点属性（point attributes）在输出中由公共 helper 保留，但本轮
  探针仅比较坐标。
- `crop_contours_xld` 已在后续第 43 批实现（见
  [`CROP_CONTOURS_OPS.md`](CROP_CONTOURS_OPS.md)）；
  仍未实现的相关 XLD Transformations：`merge_cont_line_scan_xld`、
  `segment_contour_attrib_xld`、`segment_contours_xld`、
  `split_contours_xld`、`union_adjacent_contours_xld` 等。

## 当前统计

- 注册 388 / 有实现 388 / 未实现 1828；2D/应用相关 888。
