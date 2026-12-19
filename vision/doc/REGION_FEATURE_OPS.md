# 独立区域特征算子批次（2026-12-19，19 个算子）

本批把 HALCON 中已由 `region_features.*` 内部实现、但尚未作为独立算子注册的
区域特征算子接入 `vision_ops`/GUI：

| 算子 | 输出顺序 |
|---|---|
| `area_holes` | AreaHoles |
| `circularity` | Circularity |
| `compactness` | Compactness |
| `connect_and_holes` | NumConnected, NumHoles |
| `contlength` | ContLength |
| `convexity` | Convexity |
| `eccentricity` | Anisometry, Bulkiness, StructureFactor |
| `euler_number` | EulerNumber |
| `height_width_ratio` | Height, Width, Ratio |
| `moments_region_2nd` | M11, M20, M02, Ia, Ib |
| `moments_region_2nd_invar` | M11, M20, M02 |
| `moments_region_2nd_rel_invar` | PHI1, PHI2 |
| `moments_region_3rd` | M21, M12, M03, M30 |
| `moments_region_3rd_invar` | M21, M12, M03, M30 |
| `moments_region_central` | I1, I2, I3, I4 |
| `moments_region_central_invar` | PSI1, PSI2, PSI3, PSI4 |
| `orientation_region` | Phi |
| `rectangularity` | Rectangularity |
| `roundness` | Distance, Sigma, Roundness, Sides |

实现：

- `src/region/region_features.*` 新增
  `regionFeatureOperator(region, op)` 与 `isRegionFeatureOperator(op)`；
  它们把独立算子映射到既有的 `regionFeature` 名称并返回与 HALCON 参数顺序
  一致的数值序列。
- `apps/ops/ops_registry.cpp` 新增 19 个 `InputKind::Regions` 算子（支持区域
  数组，按输入顺序逐区域输出）。

## HALCON 探针

探针：`apps/probe/probe_region_feature_ops.cpp`。

- 构造三个区域：
  - `rect`：矩形 rows10..60、cols20..80；
  - `recthole`：矩形 rows10..60、cols10..60 减去 rows25..45、cols25..45；
  - `lshape`：两个矩形的并集（非凸 L 形）。
- 对每个区域调用以上 19 个 HALCON 算子，输出值保存在
  `tests/data/halcon_region_feature_ops.txt`（57 行）。
- 测试重建相同区域（`Region::rectangle`、`differenceRegion`、`union1`），
  用 `regionFeatureOperator` 逐行比较；结果：**57 checks，0 failure**。
- `ctest -C Release`：**21/21**。
- `vision_ops selftest`：**264 个已注册算子全部 PASS**。

## 语义说明

- 这些算子的数值定义直接复用已有 `regionFeature` 实现，例如：
  - `circularity = min(1, F/(pi*max^2))`；
  - `compactness = max(1, L^2/(4*pi*F))`；
  - `convexity = F/F_hull`；
  - `eccentricity` 的 `Anisometry=R a/Rb`、`Bulkiness=pi*Ra*Rb/F`、
    `StructureFactor=Anisometry*Bulkiness-1`；
  - `height_width_ratio` 的 Height/Width 为包围盒行列跨度；
  - `orientation_region` 为区域主轴带最远点消歧的朝向；
  - `roundness` 返回距离均值/标准差、圆度和边数。
- 区域数组按输入顺序计算；输出文本对每个区域列出数值，字段顺序见上表。

## 本批未实现

- `diameter_region`（需要额外输出直径两端点；当前内部只返回最大直径值）。
- `get_region_thickness`、`runlength_distribution`、`runlength_features`。
- 多区域关系：`find_neighbors`、`get_region_index`、`hamming_distance`、
  `hamming_distance_norm`、`select_region_point`、`select_region_spatial`、
  `spatial_relation`。
- 本批不处理 `set_system('neighborhood')` 的 4/8 邻域切换；沿用已有
  region_features 默认实现。
- 空区域/非法区域的 HALCON 系统行为（无结果、异常模式）未逐项覆盖。

## 当前统计

- 注册 264 / 有实现 264 / 未实现 1952；2D/应用相关 1012。
