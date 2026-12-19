# find_neighbors 批次（2026-12-19，1 个区域特征算子）

本批新增 1 个 Regions/Features 算子：

- `find_neighbors`

实现：`src/region/region_neighbors.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_find_neighbors.cpp`  
golden：`tests/data/halcon_find_neighbors_golden.txt`

- 相邻判据为两个区域的**棋盘距离**（Chebyshev distance）
  `max(|dr|,|dc|) <= MaxDistance`；
- 输出索引为 **1-based** 的 `(RegionIndex1, RegionIndex2)` 对；
- `Regions1` 三种状态：
  1. 为空：对 `Regions2` 做所有 `i < j` 排列比较；
  2. 只有一个区域：与 `Regions2` 所有区域比较（包括自身）；
  3. 与 `Regions2` 数量相同：按位置逐对比较（包括自身）。
- 探针区域：A=(1,1)、B=(1,2)、C=(2,2)、D=(8,8)；
  - `empty_max1` / `empty_max2`：输出 `(1,2),(1,3),(2,3)`；
  - `single_max1`：A 与全部区域输出 `(1,1),(1,2),(1,3)`；
    A 与 C 的对角距离也是 1，但没有跨对角配对的空模式输出
    `(1,3)` 正好对应 A-C；
  - `samecount_max1`：Regions1=[A,B,C,D]，
    Regions2=[A,C,D,B]，输出 `(1,1),(2,2)`，确认逐位置对齐。
- 共 4 组输出逐项一致。

## Ops 参数

- `max_distance`（默认 1）

输入为 `InputKind::Regions`。当前 Ops 层对应 `Regions1` 为空的情况：
在当前区域数组内部查找所有 `i<j` 的相邻对，并以文本输出索引对。
库函数 `hv::findNeighbors(regions1, regions2, maxDistance)` 支持上述
三种 Regions1 状态。

## 测试

- 新增 `vision_tests findneighbors`
  （`tests/find_neighbors_test.cpp`）：
  - 4 checks，0 failure。
- `ctest -C Release`：**71/71**。
- `vision_ops selftest`：**416 个已注册算子全部 PASS**。

## 限制与未实现

- Ops/GUI 只暴露 Regions1 为空的全排列模式；单区域/同数量逐位置模式
  仅库函数与测试覆盖。
- 输入图像/区域数组通常来自单个图像的分割结果；不直接支持独立
  Regions1/Regions2 对象数组作为两个 GUI 输入。
- 极大区域/大 MaxDistance 的性能未优化；当前对较小区域像素做方形
  邻域 `contains` 查询。
- 非棋盘距离、空区域、MaxDistance=0、超出文档 255 的阈值等未专门探针；
  当前 MaxDistance<0 抛错。

## 当前统计

- 注册 416 / 有实现 416 / 未实现 1800；2D/应用相关 860。
