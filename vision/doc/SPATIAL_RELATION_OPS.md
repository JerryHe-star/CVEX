# spatial_relation 批次（2026-12-19，1 个区域方位关系算子）

本批新增 1 个 Regions/Features 算子：

- `spatial_relation`

实现：`src/region/region_spatial.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_spatial_relation.cpp`  
golden：`tests/data/halcon_spatial_relation_golden.txt`

- 对每对区域 `(Regions1[i], Regions2[j])`，以第一区域的外接矩形
  边界（`minRow/maxRow/minCol/maxCol`）为基准，统计第二区域落在
  边界之外的面积：
  - left：`col < minCol1`；
  - right：`col > maxCol1`；
  - above：`row < minRow1`；
  - below：`row > maxRow1`。
- 若左右两侧中较大者满足
  `count*100 >= Percent*area(Region2)`，输出水平关系：
  - 较大者一侧为 `left` / `right`；
  - 两侧相等时取 `right`（探针 `Percent=0` 时 A-C 水平同为 0，
    输出 `right`）。
- 若上下两侧中较大者满足同一阈值，输出垂直关系：
  - 较大者一侧为 `above` / `below`；
  - 两侧相等时取 `below`（探针 `Percent=0` 时 A-B 垂直同为 0，
    输出 `below`）。
- 输出顺序/字段经探针确认为：
  - 第 3 个字段（`Relation1`）实际为垂直关系 `above/below/""`；
  - 第 4 个字段（`Relation2`）实际为水平关系 `left/right/""`；
  - 这与文档参数字段的 “Relation1 horizontal / Relation2 vertical”
    文字描述相反，本实现以 HALCON 20.11 探针输出为准。
- 只要水平或垂直关系至少一个非空，该对就出现在输出索引中。
- 索引为 **1-based**，区域对顺序与 `find_neighbors` 一致：
  - `Regions1` 为空：`i < j` 全排列；
  - 单区域：与 `Regions2` 全量比较；
  - 数量相同：逐位置比较。

### 探针数据

区域：A=(10..14,10..14)、B=(10..14,20..24)、
C=(20..24,10..14)。

- `Percent=50`：
  - (1,2) → rel1='' / rel2='right'；
  - (1,3) → rel1='below' / rel2=''；
  - (2,3) → rel1='below' / rel2='left'。
- `Percent=0`：三对均同时给出水平与垂直关系：
  - (1,2) → below / right；
  - (1,3) → below / right；
  - (2,3) → below / left。
- `Percent=100`：与 50 相同，因这些矩形均在边界外 100%。
- `singleA`（Regions1=[A]，Regions2=[A,B]，Percent=50）：
  只输出 `(1,2) rel1='' rel2='right'`；
- `singleB`（Regions1=[B]，Regions2=[A,B]，Percent=50）：
  只输出 `(1,1) rel1='' rel2='left'`。

5 组输出逐项一致。

## Ops 参数

- `percent`（默认 50，范围 0..100）

输入为 `InputKind::Regions`。当前 Ops 层对应 `Regions1` 为空：在当前
区域数组内比较所有 `i < j` 对，输出文本索引及关系字符串。库函数
`hv::spatialRelation(regions1, regions2, percent)` 支持三种 Regions1
状态。

## 测试

- 新增 `vision_tests spatialrelation`
  （`tests/spatial_relation_test.cpp`）：
  - 5 checks，0 failure。
- `ctest -C Release`：**72/72**。
- `vision_ops selftest`：**417 个已注册算子全部 PASS**。

## 限制与未实现

- Ops/GUI 只暴露 Regions1 为空的全排列模式；单区域/同数量逐位置
  模式仅库函数与测试覆盖。
- 不支持两个独立 Regions1/Regions2 对象数组的 GUI 输入。
- 当前以区域外接矩形边界和像素面积实现；未探针带孔区域、重叠区域、
  旋转矩形/复杂边界的情况。
- Percent=0 的并列阈值规则按探针（水平取 right、垂直取 below）；
  文档参数说明与实际 HALCON 输出字段顺序的差异已按探针纠正。
- 未探针 Percent 超界/空区域；Percent 超 0..100 抛错。

## 当前统计

- 注册 417 / 有实现 417 / 未实现 1799；2D/应用相关 859。
