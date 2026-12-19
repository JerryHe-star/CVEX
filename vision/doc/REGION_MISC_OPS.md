# Regions/Features 剩余批次（2026-12-19，5 个算子）

本批新增 5 个 Regions 相关算子：

- 区域数组查询：`get_region_index`、`select_region_point`
- 游程编码特征：`runlength_distribution`、`runlength_features`
- 边界最大距离：`diameter_region`

实现：

- `get_region_index` / `select_region_point`：`src/region/region_ops.*`
- `runlength_*` / `diameter_region`：`src/region/region_features.*`
- 分类：region index/select 为“区域”，其余为“特征”。

## HALCON 探针确认的语义

探针：`apps/probe/probe_region_misc.cpp`
golden：`tests/data/halcon_region_misc_golden.txt`（35 行）

探针区域：

- A：rows10..20、cols20..30；
- B：rows15..25、cols25..35；
- C：A 减去 hole rows13..17、cols23..27；
- L：rows0..5 cols0..20 与 rows5..15 cols0..6 的并；
- D：rows0..10、cols0..20；
- tri：三角形 (0,0)/(10,0)/(0,15)；
- Dv：rows0..10、cols0..0；
- p1..p4：1 像素/单行 5 像素/2×2/同行两个间隔像素。

### 区域索引/选择

- `get_region_index` 返回 1-based 下标；点位于多个区域时按输入顺序返回多个。
  - A 内一点 → `[1]`；
  - A、B 重叠内一点 → `[1,2]`；
  - 无区域内 → 空元组。
- `select_region_point` 返回这些区域本身；探针重叠点 → 2 个区域。

### runlength_distribution

- Foreground：区域内各 run 的长度频率；元组首项为 0；
  - 长度 = 最大 run 长度 + 1；
  - A（11 行、每行一个长度 11 的 run）→ 长度 12，索引 11 处为 11。
- Background：同一行内相邻前景 run 之间的间隙频率；首项为 0；
  - 行首/行尾与无限背景不计；
  - 无间隙时 HALCON 实际返回 `[0]`（与文档“空元组”字面描述不同，
    本实现按探针返回 `[0]`）；
  - C 的 5 行孔洞 → 长度 6，索引 5 处为 5。

### runlength_features

- `NumRuns` = run 个数；
- `KFactor = NumRuns / sqrt(Area)`；
- `LFactor = NumRuns / 出现 run 的行数`；
- `MeanLength = Area / NumRuns`；
- `Bytes = 6*NumRuns + 288`（探针：1 run=294、2 runs=300、
  11 runs=354、16 runs=384）。

### diameter_region

- 返回区域边界最大距离及两个端点；
- 端点按“列号升序，列相同则行号升序”规范化；
- 等距候选时取规范端点对字典序最小者（探针方形 A 取
  (10,20)–(20,30)）；
- 探针：
  - A/C：diameter = 14.1421356237；
  - D：22.360679775；
  - tri：18.0277563773，端点 (10,0)–(0,15)；
  - L：25，端点 (15,0)–(0,20)；
  - Dv：10，端点 (0,0)–(10,0)。

## 测试

- 新增 `vision_tests regionmisc`（`tests/region_misc_test.cpp`）：
  - 覆盖 5 个算子、区域索引多命中、游程直方图、游程特征与 6 种
    diameter 探针；
  - 结果：**35 checks，0 failure**。
- `ctest -C Release`：**28/28**。
- `vision_ops selftest`：**327 个已注册算子全部 PASS**。

## 限制与未实现

- 未实现其余 Regions/Features 算子：
  `find_neighbors`、`get_region_thickness`、`hamming_distance`、
  `hamming_distance_norm`、`select_region_spatial`、`spatial_relation`。
- `runlength_distribution` / `runlength_features` 未对拍空区域；
  当前空区域返回空/零结果，Bytes 公式对空区域未验证。
- `diameter_region` 等距候选的端点选择使用了基于探针的规范化规则；
  更多退化/对称形状的 tie-break 未逐项验证。
- `diameter_region` 通过凸包顶点两两求距离实现，未做旋转卡壳优化。
- `get_region_index` / `select_region_point` 仅使用当前 `Regions` 数组；
  像素坐标按整数行/列处理。

## 当前统计

- 注册 327 / 有实现 327 / 未实现 1889；2D/应用相关 949。
