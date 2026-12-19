# select_region_spatial 批次（2026-12-19，1 个区域方位筛选算子）

本批新增 1 个 Regions/Features 算子：

- `select_region_spatial`

实现：`src/region/region_spatial.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_select_region_spatial.cpp`  
golden：`tests/data/halcon_select_region_spatial_golden.txt`

- 通过区域**面积中心**（centroid）连线判断方向；
- 以第一区域中心为原点，第二区域中心方向角按半开扇区划分：
  - `right`：角度 `[-45°, 45°)`；
  - `below`：`[45°, 135°)`；
  - `left`：`[135°, 225°)`；
  - `above`：`[225°, 315°)`；
- 探针使用区域 A=(10..14,10..14)、B=(10..14,20..24)、
  C=(20..24,10..14)、D=(20..24,20..24)，中心分别为
  (12,12)/(12,22)/(22,12)/(22,22)：
  - A-D 为 +45° 对角线，输出归入 `below` 而不是 `right`；
  - B-C 为 135° 对角线，输出归入 `left` 而不是 `below`；
  - 这两个边界用例确认了半开区间；
- 两个区域中心完全相同时不产生方向关系（探针 singleA 与自身
  未输出 `(1,1)`）；
- 输出为 **1-based** `(RegionIndex1, RegionIndex2)` 对；
- Regions1 三种模式：
  1. 为空：对 Regions2 做所有 `i < j` 排列；
  2. 单区域：与 Regions2 全量比较；
  3. 与 Regions2 数量相同：逐位置比较。

### 探针输出

- `empty left`：`(2,3)`；
- `empty right`：`(1,2),(3,4)`；
- `empty above`：空；
- `empty below`：`(1,3),(1,4),(2,4)`；
- `singleA right`：`(1,2)`；
- `singleA left/above/below`：空。

8 组输出逐项一致。

## Ops 参数

- `direction`（默认 `left`；`left/right/above/below`）

输入为 `InputKind::Regions`。当前 Ops 层对应 Regions1 为空：在当前区域
数组内比较所有 `i < j` 对，按方向筛出并文本输出索引对。库函数
`hv::selectRegionSpatial(regions1, regions2, direction)` 支持三种
Regions1 状态。

## 测试

- 新增 `vision_tests selectregionspatial`
  （`tests/select_region_spatial_test.cpp`）：
  - 8 checks，0 failure。
- `ctest -C Release`：**73/73**。
- `vision_ops selftest`：**418 个已注册算子全部 PASS**。

## 限制与未实现

- Ops/GUI 只暴露 Regions1 为空的全排列模式；单区域/同数量逐位置
  模式仅库函数与测试覆盖。
- 不支持两个独立 Regions1/Regions2 对象数组的 GUI 输入。
- 角度扇区边界按探针（45° 归 below、135° 归 left 等半开规则）实现；
  极小角度/浮点中心接近边界时的舍入行为未专门探针。
- 区域为空/中心为无效值、Direction 非法等边界未专门探针；当前
  非法 Direction 抛错。
- 仅按质心方向筛选，不检查区域是否重叠或是否真的位于边界之外；
  与 `spatial_relation` 的面积判据不同。

## 当前统计

- 注册 418 / 有实现 418 / 未实现 1798；2D/应用相关 858。
