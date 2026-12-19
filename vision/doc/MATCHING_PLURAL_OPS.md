# Matching 多模型查找批次（2026-12-19，4 个算子）

本批新增 4 个 Matching 多模型查找算子：

- `find_shape_models`
- `find_scaled_shape_models`
- `find_aniso_shape_models`
- `find_ncc_models`

实现：`apps/ops/ops_registry.cpp` 中的 `runOpAuxPluralMatching`；返回结构与
单模型 find 相同（`match[i].row/column/angle/score`），额外带
`match[i].model_index` 与 `match[i].handle`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_find_models.cpp`
原始输出：`tests/data/halcon_matching_plural_probe.txt`

探针用两个不同方向亮条模板 A/B，及含两个目标的搜索图：

- `NumMatches` 是**所有模型合计**的匹配数，而不是每个模型各自的上限：
  - `NumMatches=1` 且有两个模型时只返回 1 条；
  - `NumMatches=2` 时返回 2 条。
- 输出 `Model` 是 **ModelIDs 元组中的下标（0 起始）**，不是模型句柄：
  - 交换 ModelIDs 顺序后，同一目标的 `Model` 值随之从 1→0；
  - 解析时 `id=1` 对应第二个模型，`id=0` 对应第一个模型。
- 两个输出匹配分数同为 1 时，探针按 `ModelIDs` 中较后的模型先返回
  （可理解为探针环境下等分时按模型句柄降序）；本实现采用
  “score 降序、再按句柄降序”的稳定排序，然后按全局 `NumMatches` 截断。
- 对单模型调用、参数传递和位置结果，复用了已验证的
  `find_shape_model` / `find_scaled_shape_model` /
  `find_aniso_shape_model` / `find_ncc_model` 匹配引擎。

本实现额外支持：

- `handles` 参数可填逗号分隔的模型句柄列表；
- 句柄 `0` 表示当前模型（基本/尺度/各向异性/NCC 分别映射到其
  “最近创建”模型）；`handles="0"` 且当前模型不存在时返回
  `models = 0, matches = 0`（selftest 友好），不抛异常；
- 输出除 HALCON 的下标外，额外输出实际 `handle` 便于调试。

## 参数

- 通用：`handles`、`angle_start`、`angle_extent`、`min_score`、
  `num_matches`、`max_overlap`、`sub_pixel`、`num_levels`、`greediness`；
- `find_scaled_shape_models` 增加 `scale_min`、`scale_max`；
- `find_aniso_shape_models` 增加 `scale_row_min`/`scale_row_max`、
  `scale_col_min`/`scale_col_max`；
- 本批所有参数都是**标量并应用于全部模型**；HALCON 允许给每个模型
  单独传参数的元组形式尚未支持。

## 测试

- 扩展 `vision_ops_model_test`（`tests/ops_model_manage_test.cpp`）：
  - 为基本/尺度/各向异性形状模型和 NCC 模型各创建两个模型；
  - 验证 `models = 2`；
  - 验证全局 `NumMatches=1` 只返回 1 条、`NumMatches=2` 返回 2 条；
  - 验证两个匹配的 `model_index` 互不相同且落在 0/1；
  - 结果：**49 checks，0 failure**（原 29 项 + 本批 20 项）。
- `ctest -C Release`：**30/30**。
- `vision_ops selftest`：**343 个已注册算子全部 PASS**。

## 限制与未实现

- 不支持 HALCON 的逐模型参数元组；`NumMatches`、角度、尺度、分数
  等均为全局标量。
- 未严格校验 `handles` 中每个模型的具体类型（基本/尺度/各向异性），
  仅校验句柄存在；类型不匹配时底层匹配引擎可能抛异常。
- 等分排序采用“句柄降序”近似；HALCON 未在文档中明确等分排序规则，
  探针只覆盖了两模型分数同为 1 的场景。
- `sub_pixel` 默认值按引擎使用 `least_squares`（形状）和
  `interpolation`（NCC）；未对全部取值逐一与 HALCON 对拍。
- 本批未实现匹配模型其余缺失算子：
  `get_shape_model_contours`、`set_shape_model_param`、
  `set_shape_model_metric`、`get_shape_model_clutter`/
  `set_shape_model_clutter`、`create_xld_*_shape_model`、
  `read/write/serialize/deserialize_shape_model`、
  `inspect_shape_model`、`determine_shape_model_params`、deformable/
  descriptor 模型系列等。

## 当前统计

- 注册 343 / 有实现 343 / 未实现 1873；2D/应用相关 933。
