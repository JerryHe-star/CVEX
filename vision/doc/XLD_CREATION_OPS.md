# XLD Creation + 属性访问批次（2026-12-19，7 个算子）

本批新增：

- XLD Creation：`gen_contour_polygon_xld`、`gen_cross_contour_xld`、
  `gen_rectangle2_contour_xld`
- 属性访问：`query_contour_attribs_xld`、
  `query_contour_global_attribs_xld`、`get_contour_attrib_xld`、
  `get_contour_global_attrib_xld`

实现：`src/region/xld_creation.h/.cpp`（Creation）与
`src/region/xld_access.h/.cpp`（属性访问）；注册分类“特征”。

## 探针对拍与语义

探针：`apps/probe/probe_xld_create.cpp`、`apps/probe/probe_xld_attrib.cpp`。

### Creation

- `gen_contour_polygon_xld`：按给定 row/col 顺序生成开放 XLD 轮廓，
  不再额外闭合；探针 4 点逐点一致。
- `gen_cross_contour_xld`：返回 5 点单一开放轮廓，点序：
  - `c + v1`, `c - v1`, `c`, `c + v2`, `c - v2`
  - `v1 = (row=-sin(angle)*Size/2, col=cos(angle)*Size/2)`
  - `v2 = (row=cos(angle)*Size/2, col=sin(angle)*Size/2)`
  - 探针 angle=0/0.5/1.0、Size=4、中心(10,10) 逐点一致。
- `gen_rectangle2_contour_xld`：返回 5 点闭合轮廓，点序：
  - `(+L1,-L2), (-L1,-L2), (-L1,+L2), (+L1,+L2), 首点重复`
  - 在 (col,row) 平面按 **-Phi** 旋转；探针 Phi=0/0.5/1.0、
    Length1=5、Length2=3 逐点一致；closed=1。

### 属性访问

- `query_contour_attribs_xld`：返回该轮廓已定义的 point attribute 名称，
  顺序与内部保存顺序一致。
- `query_contour_global_attribs_xld`：返回 global attribute 名称。
- `get_contour_attrib_xld(Contour, Name)`：返回每个轮廓点的属性值数组；
  缺失属性时抛出异常（对应 HALCON 错误）。
- `get_contour_global_attrib_xld(Contour, Name)`：返回该全局属性的值元组。
- HALCON 探针对 `edges_sub_pix('sobel')` 生成的轮廓验证：
  - point attrs 名称顺序为 `angle`、`response`、`edge_direction`；
  - 该轮廓有 101 个点，三个属性的长度均为 101；
  - 该轮廓的 global attrs 为空。
- HALCON 20.11 的 `get_contour_attrib_xld` 对多轮廓输入只返回该属性的
  整体元组；本库 API 按单轮廓提供，ops 文本按轮廓分开展示。

## 测试

- 输入点/属性 dump：
  - `tests/data/halcon_xld_cross0..2.points.txt`
  - `halcon_xld_rect0..2.points.txt`
  - `halcon_xld_poly.points.txt`
  - `halcon_xld_attr_pts.txt`、
    `halcon_xld_attr_angle/response/edge_direction.txt`
- 新增 `vision_tests xldcreate`（`tests/xld_creation_test.cpp`）：
  - 重建 HALCON 探针轮廓并逐点比较；
  - 重建 HALCON `edges_sub_pix` 点集与三个 point attribute，校验
    query/get 名称、顺序和逐值结果；
  - 用合成 global attribute 校验 query/get 与缺失属性异常；
  - 结果：**16 checks，0 failure**。
- `ctest -C Release`：**17/17**。
- `vision_ops selftest`：**218 个已注册算子全部 PASS**。

## 本批未实现

- `gen_circle_contour_xld` 已在后续批次实现（见
  `doc/XLD_REGION_PAINT_OPS.md`）；`gen_ellipse_contour_xld` 仍未实现
  （椭圆参数步长/点数规则尚未闭环）。
- `gen_contour_polygon_rounded_xld`、`gen_contour_nurbs_xld`、
  `gen_nurbs_interp`、`gen_parallels_xld`、`mod_parallels_xld`。
- `orientation_points_xld`/`elliptic_axis_points_xld` 已在后续批次实现；
  属性写入、XLD Transformations/Sets/更多特征仍未实现。
- XLD 属性在 ops selftest 中通过人工给测试轮廓附加 `angle` 与
  `regr_norm_row` 来覆盖。

## 当前统计

- 注册 218 / 有实现 218 / 未实现 1998；2D/应用相关 1058。
