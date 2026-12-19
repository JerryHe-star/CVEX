# XLD 点/矩特征批次（2026-12-19，4 个算子）

本批新增 4 个 XLD/Features 算子：

- `moments_xld`
- `moments_points_xld`
- `test_xld_point`
- `select_xld_point`

实现：

- 面积/点云矩：`src/region/xld_shape_features.h/.cpp`
- 点在轮廓内/选择轮廓：`src/region/xld_features.h/.cpp`
- 分类“特征”。

## HALCON 探针确认的语义

探针：`apps/probe/probe_xld_features3.cpp`
golden：`tests/data/halcon_xld_point_moments_golden.txt`（21 行）

### moments_xld

- 使用 Green 定理由轮廓顶点直接计算围成区域的面积二阶矩；
- 输出顺序为 `M11, M20, M02`：
  - `M20 = ∫(r-r')² dA`；
  - `M02 = ∫(c-c')² dA`；
  - `M11 = ∫(r-r')(c-c') dA`。
- 探针：
  - 10×10 矩形（面积 100）→ `M20=M02=833.3333333`；
  - 10×20 矩形（面积 200）→ `M20=1666.6666667`、`M02=6666.6666667`。
- 开放轮廓按首尾连线虚拟闭合；XLD 的 float 点坐标转 double 计算。

### moments_points_xld

- 点云二阶矩为**非归一化**求和：
  - `M20=Σ(r-r')²`、`M02=Σ(c-c')²`、`M11=Σ(r-r')(c-c')`；
- 闭合轮廓（末点=首点）时末点不重复计权；
- 探针：
  - 4 个不同点的 10×10 矩形 → `M20=M02=100`；
  - 10×20 矩形 → `M20=100`、`M02=400`。

### test_xld_point / select_xld_point

- 输入轮廓可为开放；开放轮廓按首尾直线虚拟闭合。
- 分类采用偶奇（even-odd）射线法，**边界点不做统一的 inside 特判**：
  - 探针矩形 top 边 (10,25) → 1；
  - 左上顶点 (10,20) → 1；
  - 左下顶点 (20,20) → 0。
- `test_xld_point` 输出规则：
  - 1 条轮廓 + n 个点 → n 个结果（逐点）；
  - n 条轮廓 + 1 个点 → n 个结果（逐轮廓）；
  - n 条轮廓 + n 个点 → n 个结果，点 i 对轮廓 i；
  - 轮廓数与点数均大于 1 且不相等时报错。
- `select_xld_point`：返回包含测试点的所有轮廓；无命中时返回空轮廓集合。
- 探针：
  - 矩形多测试点 → `1 0 1 1 0`；
  - 两条矩形轮廓单点 → `1 0`；
  - 两条轮廓两个对应点 → `1 1`；
  - 单点 selection count = 1。

## 测试

- 新增 `vision_tests xldpoint`（`tests/xld_point_moments_test.cpp`）：
  - 覆盖 4 个算子、含多轮廓/多点的输出顺序与 selection 内容检查；
  - 结果：**22 checks，0 failure**。
- `ctest -C Release`：**27/27**。
- `vision_ops selftest`：**322 个已注册算子全部 PASS**。

## 限制与未实现

- 自相交轮廓仅按偶奇射线法处理，未逐项与 HALCON 对拍；HALCON 对
  自相交轮廓的填充语义可能不同。
- `test_xld_point` 多点/多轮廓等长配对已按文档实现，但未对
  “点数/轮廓数不相等”的 HALCON 异常码做探针。
- 未实现其余 11 个 XLD/Features 算子：
  `moments_any_xld`、`moments_any_points_xld`、`get_contour_angle_xld`、
  `rectangularity_xld`、`dist_ellipse_contour_xld`、
  `dist_ellipse_contour_points_xld`、`dist_rectangle2_contour_points_xld`、
  `get_regress_params_xld`、`info_parallels_xld`、`local_max_contours_xld`、
  `max_parallels_xld`。
- `select_xld_point` 当前 ops 只接受单个测试点（Row/Column 标量）；
  多测试点的 HALCON 行为未实现。

## 当前统计

- 注册 322 / 有实现 322 / 未实现 1894；2D/应用相关 954。
