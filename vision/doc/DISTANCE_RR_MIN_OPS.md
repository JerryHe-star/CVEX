# distance_rr_min 批次（2026-12-19，1 个区域几何距离算子）

本批新增 1 个 Tools/Geometry 算子：

- `distance_rr_min`

实现：`src/region/region_distance.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_distance_rr_min.cpp`  
golden：`tests/data/halcon_distance_rr_min_golden.txt`

- 比较两个区域的**轮廓像素**（`get_region_contour` 语义）之间的
  最小 Euclidean 距离；
- 不检查包含关系；一个区域完全包含于另一个时仍返回轮廓间距离
  （通常 >0）；
- 洞被忽略；
- 返回最小距离以及对应轮廓点坐标 `(Row1,Col1)`、`(Row2,Col2)`；
- 探针：
  - 矩形 `(2,2)-(4,4)` 与 `(2,6)-(4,8)`：距离2，
    点 `(2,4)` 与 `(2,6)`；
  - 矩形 `(2,2)-(4,4)` 与单点 `(3,3)`：距离1，
    点 `(3,4)` 与 `(3,3)`（验证并列时优先右侧先遇到的轮廓点）；
  - 圆 `GenCircle(10,10,5)` 与 `GenCircle(10,17,4)`：距离1，
    点 `(7,13)` 与 `(8,13)`；
  - 3 组距离与坐标一致。
- 实现：
  - 由 `getRegionChain` 的链码从起点重建轮廓像素序列（起点为最上
    行最右列，顺时针）；
  - 对所有轮廓点对做欧氏距离平方比较，严格小于时才更新，从而在
    并列时保留先遇到的点对；
  - 输出距离再开平方。

## Ops 参数

- `second_file`：第二区域 mask 图像路径；空 = 整幅当前图像（区域）

输入为 `InputKind::Region`：当前 Region 作为第一区域；`second_file`
mask 图像通过 `regionFileOrFullFromParams` 载入为第二区域。输出文本
`min_distance`、`row1/col1/row2/col2`。

## 测试

- 新增 `vision_tests distancerrmin`
  （`tests/distance_rr_min_test.cpp`）：
  - 3 checks，0 failure。
- `ctest -C Release`：**87/87**。
- `vision_ops selftest`：**438 个已注册算子全部 PASS**。

## 限制与未实现

- Ops/GUI 第二个区域只能通过 mask 图像文件或“整幅图像”提供；
  不能直接传入另一个 Region 对象/数组。
- 轮廓像素序列由 `getRegionChain` 重建；带孔/多连通分量/复杂轮廓
  的轮廓语义未逐项验证；HALCON 文档称洞被忽略。
- 仅探针矩形/圆/单点；重叠、相同轮廓、完全包含但共享点、空区域、
  并列点等边界未穷举。
- 暴力 O(P1×P2) 距离比较，大轮廓性能未优化。
- 未实现 `distance_rr_min_dil` 等 dilating 变体。

## 当前统计

- 注册 438 / 有实现 438 / 未实现 1778；2D/应用相关 838。
