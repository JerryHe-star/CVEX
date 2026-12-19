# fit_surface_first_order / fit_surface_second_order 批次（2026-12-19，2 个算子）

本批新增 2 个 Image/Features 算子：

- `fit_surface_first_order`
- `fit_surface_second_order`

实现：`src/filter/fit_surface.h/.cpp`；分类“特征”。

## HALCON 探针确认的语义

探针：`apps/probe/probe_fit_surface.cpp`
golden：`tests/data/halcon_fit_surface_golden.txt`（12 行）

探针区域为 7×7 图像中的 rows 1..5 / cols 1..5，几何中心 (3,3)。

### 参数含义

- 一阶：
  `g ≈ Alpha*(r-r0) + Beta*(c-c0) + Gamma`；
  探针线性场 `g=2*dr+3*dc+10` 输出 `Alpha=2, Beta=3, Gamma=10`。
- 二阶（探针确认的参数顺序）：
  `g ≈ Alpha*dr² + Beta*dc² + Gamma*dr*dc + Delta*dr + Epsilon*dc + Zeta`；
  探针二次场 `g=2*dr²+4*dr*dc+5*dc²+7*dr+11*dc+13` 输出
  `(2, 5, 4, 7, 11, 13)`。
- 区域中心为 `Regions ∩ image domain` 的几何中心；实现先裁剪区域再求中心。
- 图像类型按文档支持 byte/uint2/direction/cyclic/real；实现还接受
  int2/int4 作为扩展。

### Algorithm

- `regression`：普通最小二乘。
- `huber` / `tukey`：IRLS 稳健加权；使用
  `sigma = 1.4826 * median(|residuals|)`、`c = ClippingFactor * sigma`：
  - Huber：`weight = 1`（`|r| <= c`），否则 `c/|r|`；
  - Tukey：`weight = (1-(r/c)²)²`（`|r| < c`），否则 0。
- `Iterations` 为最大重加权次数；`ClippingFactor > 0`。
- 探针同时覆盖干净场与中心污染（值 10000）两种输入：
  - 干净场三种算法都恢复精确参数；
  - 污染场：regression 被拉偏，huber 部分抑制，tukey 完全剔除离群点；
  - 探针输出与实现的差异在 1e-3 容差内（干净场与 regression 为
    数值一致）。
- `region` 的几何中心与图像裁剪、参数顺序、Huber/Tukey 权重顺序均由
  探针确认。

## Ops 参数与输出

- 输入类型为 `InputKind::Regions`（当前 Regions 数组），同时使用当前图像。
- 参数：`algorithm`（regression/huber/tukey，默认 regression）、
  `iterations`（默认 5）、`clipping_factor`（默认 2）。
- 输出文本形式：
  - 一阶：`region[i].alpha/beta/gamma`；
  - 二阶：`region[i].alpha/beta/gamma/delta/epsilon/zeta`。

## 测试

- 新增 `vision_tests fitsurface`（`tests/fit_surface_test.cpp`）：
  - 一阶/二阶 × 干净/离群 × regression/huber/tukey 共 12 组；
  - 结果：**12 checks，0 failure**。
- `ctest -C Release`：**36/36**。
- `vision_ops selftest`：**357 个已注册算子全部 PASS**。

## 限制与未实现

- 稳健迭代在探针上与 HALCON 几乎一致（最大差异约 3e-5 量级），
  测试使用 1e-3 相对/绝对容差；其他区域形状和离群分布的逐位精确性
  未完全证明。
- 区域越出图像时的裁剪语义未单独探针；实现按“区域∩图像”处理。
- 输入类型扩展了 int2/int4，HALCON 文档只列出 byte/uint2/direction/
  cyclic/real。
- 本批未实现其余 Image/Features 算子：
  `select_gray`、`gray_features`、`cooc_feature_image`、
  `cooc_feature_matrix`、`gen_cooc_matrix`、`histo_2dim`、
  `fuzzy_entropy`、`fuzzy_perimeter`、`shape_histo_*` 等。

## 当前统计

- 注册 357 / 有实现 357 / 未实现 1859；2D/应用相关 919。
