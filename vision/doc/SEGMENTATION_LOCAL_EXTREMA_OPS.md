# Segmentation/Thresholding 局部极值批次（2026-12-19，7 个算子）

本批新增 7 个 Segmentation/Thresholding 算子：

- `local_max`
- `local_min`
- `plateaus`
- `plateaus_center`
- `lowlands`
- `lowlands_center`
- `zero_crossing`

实现：`src/region/segmentation_ops.h/.cpp`；新分类“分割”。

## HALCON 探针确认的语义

探针：`apps/probe/probe_threshold_ops.cpp`
golden：`tests/data/halcon_segmentation_ops_golden.txt`（31 行，region runs 编码）

### 局部极值

- `local_max` / `local_min`：
  - 判断当前像素是否严格大于/小于所有存在的 8 邻域像素；
  - 图像边界像素也参与判断（探针 4×4 图像左上角 (0,0)=5 →
    `local_max` 包含 (0,0)）；
  - 每个输入图像返回一个 region。
- `plateaus` / `lowlands`：
  - 候选像素要求**完整的 8 邻域**都在图像内（边界像素不参与）；
  - 当前像素 `>=` 所有 8 邻域（plateaus）或 `<=` 所有 8 邻域
    （lowlands）；
  - 候选像素按 **8 邻域连通**分组成多个 region；
  - 探针中 5×5 图像内 3×4 的亮块只返回 3×3（右边界列被排除）；
  - 对角两个候选像素 (1,1)、(2,2) 属于同一个 plateau；
  - 无候选时 HALCON 返回“一个空 region”（count=1），本实现保持该行为。
- `plateaus_center` / `lowlands_center`：
  - 对每个 plateau/lowland 求质心；
  - 返回质心四舍五入（half away from zero）所在的单像素 region；
  - 探针 2×2 plateau（质心 2.5,2.5）→ 像素 (3,3)；
  - 3×3 plateau（质心 2,2）→ 像素 (2,2)。

### zero_crossing

- 输入类型 HALCON 文档为 int1/int2/int4/real；本实现额外接受其他
  基本数值类型。
- 像素被接受当且仅当：
  - 自身灰度值为 0；或
  - 4 邻域中存在**符号相反**的像素（正值 vs 负值）；
  - 邻域为零时不算“符号相反”（探针：被零环绕的正像素中心不入选）；
  - 图像边界只检查存在的 4 邻域。
- 探针：
  - 零环绕中心正像素图像 → 只输出 8 个零像素组成的环；
  - 正 3×3 块 + 负边框 → 输出符号边界上的像素（边界角点不输出）。

## 测试

- 新增 `vision_tests segmentation`（`tests/segmentation_ops_test.cpp`）：
  - 覆盖 7 个算子和 13 个 region-array 探针；
  - 验证 plateaus 边界排除、连通分组、重心单像素和空结果 count=1；
  - 结果：**31 checks，0 failure**。
- `ctest -C Release`：**29/29**。
- `vision_ops selftest`：**334 个已注册算子全部 PASS**。

## 限制与未实现

- 本批不处理图像 domain；`set_system('neighborhood', 4)` 的 4 邻域
  模式未实现，local_max/min 固定按 8 邻域。
- `plateaus_center` / `lowlands_center` 的质心舍入仅在 3×3 与 2×2
  plateau 上对拍。
- `zero_crossing` 的 float/极小数符号行为未逐类型对拍。
- 本批未实现其余 Segmentation/Thresholding 算子：
  `var_threshold`、`local_threshold`、`dual_threshold`、
  `nonmax_suppression_amp`、`nonmax_suppression_dir`、
  `auto_threshold`、`histo_to_thresh`、`char_threshold`、
  `threshold_sub_pix`、`local_max_sub_pix`、`local_min_sub_pix`、
  `watersheds`/`watersheds_marker` 系列、`regiongrowing*`、
  `expand_gray*`、MSER/分类器相关算子等。

## 当前统计

- 注册 334 / 有实现 334 / 未实现 1882；2D/应用相关 942。
