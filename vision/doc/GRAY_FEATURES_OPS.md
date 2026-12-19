# gray_features / select_gray 批次（2026-12-19，2 个算子 + min_max_gray 修正）

本批新增 2 个 Image/Features 算子：

- `gray_features`
- `select_gray`

实现：`src/filter/gray_region_features.h/.cpp`；分类“特征”。

同时修正共享原语 `min_max_gray`（`src/filter/image_ops.cpp`）在
Percent=50、奇数像素区域上的中心秩取值。

## HALCON 探针

探针：

- `apps/probe/probe_gray_features.cpp`
- `apps/probe/probe_minmax_trim.cpp`

golden：`tests/data/halcon_gray_features_golden.txt`

探针使用 10×10 byte 图像 `g(r,c)=r*10+c`；两个区域：

- R1 = rows 1..3 / cols 1..3（9 像素）
- R2 = rows 5..7 / cols 5..7（9 像素）
- 额外 R4 = rows 1..2 / cols 1..2（4 像素，`median=17`）

### gray_features

- 特征值按**区域优先、特征次之**输出；例如
  `Features={mean,max,min}`、两个区域时，探针输出
  `[22,33,11, 66,77,55]`。
- 探针确认的 18 个特征：
  `area,row,column,ra,rb,phi,min,max,median,mean,deviation,
  plane_deviation,anisotropy,entropy,moments_row,moments_column,alpha,beta`。
- 各特征复用现有 HALCON 对齐实现：
  `area_center_gray`、`elliptic_axis_gray`、`min_max_gray`、
  `intensity`、`plane_deviation`、`entropy_gray`、
  `moments_gray_plane`。
- 探针示例：R1 的 `area=198`、`row=2.30303030303`、
  `column=2.0303030303`、`min=max=11/33`、`mean=22`、
  `deviation=8.20568908339`、`anisotropy=-0.555555555556`、
  `entropy=3.16992500144`、`moments_row=0.740740740741`、
  `alpha=10`、`beta=1`；两区域逐值对齐。
- `median` 使用 `min_max_gray(Percent=50)` 的结果。

### select_gray

- 每个区域计算给定特征，按 `Operation='and'`（全部满足）或
  `'or'`（任一满足）筛选；上下限均**包含端点**。
- `Min`/`Max` 必须与 `Features` 等长（探针中两特征配单值上下限时
  HALCON 报 #1403，本实现同样要求一一对应）。
- `Min='min'`、`Max='max'` 等字符串边界可用；`'min'` 表示下界取
  `-inf`，`'max'` 表示上界取 `+inf`。
- 探针用例全部对齐：
  - `mean[20,60]` 只选 R1；
  - `mean[20,70]` 选 R1、R2；
  - `mean[22,22]` 与 `mean[22,23]` 选 R1；
  - 多特征 `mean,max` 的 and/or 组合；
  - `Min='min', Max='max'` 选全部。

### min_max_gray 修正

探针 `probe_minmax_trim` 覆盖 n=3..20、Percent=5/10/12.5/25/50。
确认语义：

- `trim = round(n * Percent/100)`；
- 若 `2*trim < n`：`Min=rank(trim)`，`Max=rank(n-1-trim)`；
- 否则进入中心秩分支，第二个秩应为 **`n-trim`**，不是 `trim`。

例如 n=9、Percent=50 时 `trim=5`，两个中心秩都应是 4（对应灰度
22），此前实现取 rank 4 与 rank 5 得到 23。修正后既恢复了 n=9/50
的 HALCON 值 22，也保持原有 n=100、n=36 等 golden 不变
（通过现有 `region` 自测验证）。

## Ops 参数

- 输入类型为 `InputKind::Regions`（当前 Regions 数组）+ 当前图像。
- `gray_features`：`features`（逗号分隔特征名，默认 `mean`）。
- `select_gray`：`features`、`operation=and|or`、
  `min`（逗号分隔数值或 `min`）、`max`（逗号分隔数值或 `max`）。
- `gray_features` 输出文本 `values = [...]`（区域优先、特征顺序）；
  `select_gray` 输出选中的 Regions 及区域统计文本。

## 测试

- 新增 `vision_tests grayfeatures`（`tests/gray_features_test.cpp`）：
  - 18 个特征 × 2 区域 + 多特征顺序 + R4 中位数 + 11 组 select；
  - 结果：**32 checks，0 failure**。
- 现有 `vision_tests region` 通过，验证 `min_max_gray` 旧 golden 未回归。
- `ctest -C Release`：**38/38**。
- `vision_ops selftest`：**362 个已注册算子全部 PASS**。

## 限制与未实现

- `fuzzy_entropy`、`fuzzy_perimeter` 特征未实现；调用会显式抛异常。
- `entropy` / `anisotropy` 当前只支持 byte 图像（内部 `entropy_gray`
  限制）；其他图像类型调用会抛异常。
- 空区域、区域越出图像、非 byte 的 entropy 等边界未逐项探针。
- `gray_features` 仅回写数值文本；无直接数值 tuple 输出接口。
- 本批未实现其余 Image/Features 算子：
  `cooc_feature_image`、`cooc_feature_matrix`、`gen_cooc_matrix`、
  `histo_2dim`、`fuzzy_entropy`（独立算子）、
  `fuzzy_perimeter`（独立算子）、`shape_histo_*` 等。

## 当前统计

- 注册 362 / 有实现 362 / 未实现 1854；2D/应用相关 914。
