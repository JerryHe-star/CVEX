# Image/Features + Image/Creation 批次（2026-12-19，11 个算子）

本批新增 11 个灰度特征与图像生成算子：

- Image/Features：
  - `gray_histo_abs`
  - `gray_histo_range`
  - `gray_projections`
  - `area_center_gray`
  - `elliptic_axis_gray`
  - `entropy_gray`
  - `moments_gray_plane`
  - `plane_deviation`
- Image/Creation：
  - `gen_image_surface_first_order`
  - `gen_image_surface_second_order`
  - `region_to_mean`

实现：`src/filter/image_ops.h/.cpp`；特征算子分类“特征”，图像生成/填充分类“图像”。

## HALCON 探针确认的语义

探针：`apps/probe/probe_image_features.cpp`
golden：`tests/data/halcon_image_features_golden.txt`（24 行）

探针使用 16×16 确定性 byte/real 图像与一个 L 形区域，输出全部直方图、
投影、灰度矩和生成图像像素。

### 灰度直方图

- `gray_histo_abs`（byte/int1/int2/uint2）：
  - 支持量化 `Quantization >= 1`；
  - 输出桶数 `ceil(domain / Quantization)`；
  - 桶索引 `floor((g - MIN) / Quantization)`；
  - 例如 byte、q=1 → 256 桶；q=5 → 52 桶；q=2.5 → 103 桶。
- `gray_histo_range`：
  - 整数图像：`Min`/`Max` 向下取整，桶宽
    `(Max - Min + 1) / NumBins`；
  - real 图像：`Min`/`Max` 不取整，桶宽
    `(Max - Min) / NumBins`；
  - 范围外像素不计数；桶索引 `floor((g-Min)/BinSize)`，端点归入最后一桶。
  - 输出 `Histo` 与 `BinSize`。

### 投影与灰度矩

- `gray_projections`（本批实现 `Mode='simple'`）：
  - HorizontalProjection = 区域包围盒每行的区域像素灰度均值；
  - VerticalProjection = 区域包围盒每列的区域像素灰度均值；
  - 某行/列没有区域像素时输出 `-1`（HALCON 探针确认）。
- `area_center_gray`：
  - `Area = Σ g(r,c)`；
  - `Row = Σ r*g / Area`，`Column = Σ c*g / Area`；
  - `Area == 0` 时中心为 0。
- `elliptic_axis_gray`：使用灰度加权中心矩，公式与区域
  `elliptic_axis` 相同；输出 `Ra,Rb,Phi`。
- `entropy_gray`（byte）：
  - `Entropy = -Σ rel[i]*log2(rel[i])`；
  - `k` = 累积相对频率首次 ≥ 0.5 的灰度值；
  - `Anisotropy = Σ_{i=0..k} rel[i]*log2(rel[i]) / Entropy`。
- `moments_gray_plane`：
  - `F` 为区域面积，`(r',c')` 为区域中心，`Mean` 为区域平均灰度；
  - `MRow = Σ(r-r')(g-Mean)/F²`；
  - `MCol = Σ(c-c')(g-Mean)/F²`；
  - `Alpha/Beta` 按区域中心矩求解最小二乘平面
    `g ≈ Alpha*(r-r') + Beta*(c-c') + Mean`；
  - 输出 `{MRow,MCol,Alpha,Beta,Mean}`。
- `plane_deviation`：
  - 用上述平面拟合，`Deviation = sqrt(Σ(plane-g)²/F)`。

### 图像生成 / 填充

- `gen_image_surface_first_order`：
  - `Image(r,c) = Alpha*(r-Row) + Beta*(c-Column) + Gamma`；
  - Type 支持 `byte/uint2/real`，整型四舍五入并截断。
- `gen_image_surface_second_order`：
  - `Image(r,c) = Alpha*(r-Row)² + Beta*(c-Column)²
    + Gamma*(r-Row)(c-Column) + Delta*(r-Row)
    + Epsilon*(c-Column) + Zeta`；
  - Type 支持 `byte/uint2/real`。
- `region_to_mean`：
  - 仅支持 byte/uint2；
  - 输出同尺寸同类型、区域外为 0 的新图；
  - 每个区域用其平均灰度四舍五入后填充（探针 0.5→1）；
  - 支持 Regions 数组，后绘制区域覆盖先绘制区域。

## 测试

- 新增 `vision_tests imagefeatures`（`tests/image_features_test.cpp`）：
  - 覆盖 11 个算子的直方图/投影/矩/曲面像素/区域均值填充；
  - golden 对比 24 组；
  - 结果：**24 checks，0 failure**。
- `ctest -C Release`：**24/24**。
- `vision_ops selftest`：**307 个已注册算子全部 PASS**。

## 限制与未实现

- `gray_projections` 的 `Mode='rectangle'` 尚未实现（当前调用会报错）；
  simple 模式已与 HALCON 对拍。
- 本批未实现 Image/Features 其余算子：
  `fit_surface_first_order`、`fit_surface_second_order`、`gray_features`、
  `select_gray`、`cooc_*`、`gen_cooc_matrix`、`histo_2dim`、
  `fuzzy_entropy`、`fuzzy_perimeter`、`shape_histo_all`、
  `shape_histo_point`。
- 未实现 `get_grayval_interpolated`（bilinear/bicubic/bicubic_clipped）。
- `gray_histo_abs` 的 signed/int2 映射已按 HALCON 文档实现，但本批 golden
  仅对拍 byte；`entropy_gray` 仅支持 byte。
- 空区域/无像素行等边界情况按本库约定处理，未逐项复刻 HALCON
  `set_system('empty_region_result',...)` 行为。
- `gen_image_surface_*` 与 `region_to_mean` 仅支持 HALCON 文档允许的类型。

## 当前统计

- 注册 307 / 有实现 307 / 未实现 1909；2D/应用相关 969。
