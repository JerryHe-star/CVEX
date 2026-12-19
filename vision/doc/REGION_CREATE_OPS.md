# Regions/Creation + Access 批次（2026-12-19，7 个算子）

本批新增 7 个 HALCON Regions 算子：

- Creation：`gen_empty_region`、`gen_checker_region`、`gen_grid_region`、
  `gen_region_runs`、`label_to_region`
- Access：`get_region_points`、`get_region_runs`

实现：`src/region/region_creation.h/.cpp`；注册到 `vision_ops`/GUI 的
“区域生成”与“区域”分类。

## 按 HALCON 探针确认的语义

探针：`apps/probe/probe_region_create.cpp`（输出见
`tests/data/halcon_regcreate_*`）。

- `gen_empty_region`：产生一个空 region（count=1，area=0）。
- `gen_checker_region(WidthRegion, HeightRegion, WidthPattern, HeightPattern)`：
  - 从 (0,0) 开始，**左上字段为白色**（不属于 region），黑格按
    `(row/HeightPattern + col/WidthPattern)` 奇偶交替；
  - 结果被 `WidthRegion×HeightRegion` 裁剪，返回单个 region。
  - 12×10、pattern 4×3 的探针 mask 逐像素一致。
- `gen_grid_region(RowSteps, ColumnSteps, Type, Width, Height)`：
  - 网格坐标从 0 开始取步长倍数；`lines` 为整行/整列线，`points` 为交点；
  - 返回单个 region；
  - `lines` 模式下 RowSteps 或 ColumnSteps 可为 0（只生成行/列），
    非 0 步长与 `points` 模式必须 > 1；
  - 12×10、steps 3/4 的 lines/points/rows-only/cols-only 探针 mask 一致。
- `gen_region_runs(Row, ColumnBegin, ColumnEnd)`：直接由 run 元组构造
  region；元组长度必须一致，列尾必须 >= 列首；探针 12×6 mask 一致。
- `label_to_region(LabelImage, Regions)`：
  - 每个出现过的灰度值生成一个 region，输出顺序按灰度值**升序**；
  - 值为 0 的像素也形成一个 region（背景）；不保证连通；
  - 支持单通道数值类型；探针 int2 6×4 图（标签 0..3）的 4 个 region
    逐 mask 一致。
- `get_region_points`：按行优先顺序返回全部像素坐标
  （`rows = [r0,r0,...]`, `columns = [c0,c1,...]`）；探针按行排序一致。
- `get_region_runs`：返回归一化后的 runs
  （row、columnBegin、columnEnd，按行/列升序）；与 HALCON `GetRegionRuns`
  探针一致。

## 对拍与测试

- 探针输出复制为：
  - `tests/data/halcon_regcreate_checker.txt`
  - `halcon_regcreate_grid_lines/points/rows/cols.txt`
  - `halcon_regcreate_runs.txt`、`_runs_runs.txt`、`_runs_points.txt`
  - `halcon_regcreate_label_0..3.txt`
- 新增 `tests/region_create_test.cpp`（命令 `vision_tests regioncreate`）：
  - 用 `Region::toMask` 与 HALCON mask 逐像素比较；
  - 直接比较 runs 与 get_region_points 顺序；
  - 覆盖 label_to_region 输出数量/顺序、参数约束与异常；
  - 结果：**21 checks，0 failure**。
- `ctest -C Release`：**15/15**。
- `vision_ops selftest`：**204 个已注册算子全部 PASS**。

## 本批未实现的 Regions Creation/Access 算子

- `gen_circle_sector`、`gen_ellipse_sector`：HALCON 对半径按 0.5 取整、
  圆心按奇偶直径规则调整，并受当前图像格式裁剪，需专门探针。
- `gen_region_hline`：Hesse 法线形式的线栅格化/当前图像范围。
- `gen_region_polygon_xld`、`gen_region_contour_xld`、`get_region_convex`
  已在后续批次实现（见 `doc/XLD_REGION_PAINT_OPS.md`）。
- `gen_region_histo`、`gen_random_region(s)`。
- `get_region_polygon`。
- 本库 region 不携带 domain；所有生成的 region 按完整平面运行。

## 其他限制

- `label_to_region` 仅支持单通道数值图像；未实现 HALCON 的系统参数
  `max_outp_obj_par` 限制。
- `vision_ops` 对 `get_region_points`/`get_region_runs` 的文本输出按前 256 项
  截断（库 API 返回完整数据），避免 UI 文本过大。

## 当前统计

- 注册 204 / 有实现 204 / 未实现 2012；2D/应用相关 1072。
