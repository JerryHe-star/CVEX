# Matching 模型管理层批次（2026-12-19，11 个算子）

本批新增 11 个与 2D Matching 模型句柄管理相关的 HALCON 算子：

- Shape-Based model：`get_shape_model_origin`、`set_shape_model_origin`、
  `get_shape_model_params`、`clear_shape_model`
- NCC-Based model：`get_ncc_model_origin`、`set_ncc_model_origin`、
  `get_ncc_model_params`、`clear_ncc_model`
- Deformable model：`get_deformable_model_origin`、
  `set_deformable_model_origin`、`clear_deformable_model`

实现位于 `apps/ops/ops_registry.cpp` 的进程内模型 store（与
`create_*`/`find_*` 共用同一句柄）；分类“匹配”。`handle=0` 表示最近创建的
对应类型模型（CLI/GUI 的通用简写）。

## HALCON 探针确认的语义

探针：`apps/probe/probe_match_manage.cpp`（HALCON 20.11；128×128 模板，
显式参数 `NumLevels=3, AngleStart=0, AngleExtent=0.5, AngleStep=0.1,
Metric=use_polarity, MinContrast=5`）。

- `get_shape_model_origin` / `get_ncc_model_origin`：
  - 原点是**相对模板图像 domain 质心**的偏移；变量默认 `(0,0)`；
  - 探针默认 origin = `(0,0)`，`Set*Origin(10,20)` 后为 `(10,20)`；
  - 对完整矩形模板，domain 质心即图像中心；本库无 domain 元数据，按完整
    矩形模板图中心记录（每个模型句柄创建时保存），因此对整图模板与 HALCON
    一致。
- `clear_shape_model` / `clear_ncc_model` / `clear_deformable_model`：
  - 释放句柄；之后同一句柄的 getter 返回 HALCON 错误
    （探针：`HALCON error #2454: HALCON handle was already cleared`）。
- `get_shape_model_params`：探针输出 `NumLevels=3, AngleStart=0,
  AngleExtent=0.5, AngleStep=0.1, ScaleMin=1, ScaleMax=1, ScaleStep=0,
  Metric=use_polarity, MinContrast=5`。
- `get_ncc_model_params`：探针输出 `NumLevels=3, AngleStart=0,
  AngleExtent=0.5, AngleStep=0.1, Metric=use_polarity`。
- 对 aniso 形状模型，本库额外输出 `aniso_scale_min/max/step`；HALCON 的
  `get_shape_model_params` 在 aniso 模型上的 Scale 字段表达方式未纳入本批
  探针，文档中保留限制。

## 对拍与测试

- 探针输出保存在：
  - `tests/data/halcon_match_shape_params.txt`
  - `tests/data/halcon_match_shape_origin0.txt` / `_origin1.txt`
  - `tests/data/halcon_match_ncc_params.txt`
  - `tests/data/halcon_match_ncc_origin0.txt` / `_origin1.txt`
- 新增测试可执行文件 `vision_ops_model_test`
  （`tests/ops_model_manage_test.cpp`，链接 `vision_ops_core`，走与
  CLI/GUI 相同的 `runOp` 调用路径）：
  - 构造 128×128 模板图并创建 shape/NCC 模型；
  - 验证默认 origin 为 `(0,0)`，SetOrigin 后 GetOrigin 等于给定值；
  - 验证 shape/NCC 参数输出包含与 HALCON 探针一致的 NumLevels、AngleStart、
    AngleExtent、AngleStep、ScaleMin/Max/Step、Metric；
  - 验证 clear 后 getter 失败；
  - 结果：**29 checks，0 failure**。
- CTest：新增 `ops_model_manage`，`ctest -C Release` **18/18**。
- `vision_ops selftest`：**229 个已注册算子全部 PASS**。
- `ops_model_manage` 不创建 planar 可变形模型（该族在 ops selftest 中已覆盖
  get/set/clear origin；create/find 逻辑为已有实现）。

## 本批未实现

- `get_deformable_model_params`（HALCON 按 `GenParamName` 查询，字段多且
  需单独探针）、`set_deformable_model_param`、`set_shape_model_param`、
  `set_ncc_model_param`。
- `get_shape_model_contours`、`get_ncc_model_region`。
- 模型 read/write/serialize/deserialize、find_*_models 复数形式、
  determine_*_params、inspect_shape_model、模型 clutter/metric 设置等。
- 本库不保存图像 domain；origin 的 domain 质心按模板图矩形中心处理。

## 当前统计

- 注册 229 / 有实现 229 / 未实现 1987；2D/应用相关 1047。
