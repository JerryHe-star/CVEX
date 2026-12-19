# get_region_polygon 批次（2026-12-19，1 个区域访问算子）

本批新增 1 个 Regions/Access 算子：

- `get_region_polygon`

实现：`src/region/region_polygon.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_get_region_polygon.cpp`  
golden：`tests/data/halcon_get_region_polygon_golden.txt`

- 输入 region，沿边界提取闭合顶点链（复用 `regionContour`）；
- 对链做 Ramer-Douglas-Peucker 折线简化：
  - 闭合链以首点的最远点为初始切分点，对两段分别递归；
  - 距离大于 `Tolerance` 的点保留，否则合并；
  - 输出点为整数坐标，首点与末点重复以闭合；
  - 矩形样例：
    - tol=0/1：保留 4 角 + 闭合点，`[(2,7),(5,7),(5,3),(2,3),(2,7)]`；
    - tol=5：合并为三角形 `[(2,7),(5,3),(2,7)]`；
  - 圆样例（GenCircle(10,10,5)）：
    - tol=0：21 点；
    - tol=2：5 点；
    - tol=5：3 点；
  - 矩形与圆共 6 组输出逐值一致。
- 注意：测试中圆区域由本库 `genCircle(9.5,9.5,5)` 构造以匹配
  HALCON `GenCircle(10,10,5)` 的像素中心约定（详见
  `tests/region_test.cpp` 中的说明）。
- 椭圆区域未纳入本批测试：本库 `genEllipse` 与 HALCON 探针的
  `GenEllipse(10,10,0,5,3)` 像素区域本身存在差异，导致多边形
  输入域不同；`get_region_polygon` 的简化逻辑与矩形/圆一致。

## Ops 参数

- `tolerance`（默认 5.0）

输入为 `InputKind::Region`；输出为文本形式（`row`/`column` 数组），
不生成新的 region 图标对象。

## 测试

- 新增 `vision_tests getregionpolygon`
  （`tests/get_region_polygon_test.cpp`）：
  - 6 checks，0 failure。
- `ctest -C Release`：**69/69**。
- `vision_ops selftest`：**414 个已注册算子全部 PASS**。

## 限制与未实现

- 孔洞未专门处理；`regionContour` 对带孔区域的输出行为未逐项
  探针，当前不保证孔洞被忽略或正确嵌套。
- 多连通分量区域未专门探针；当前按 `regionContour` 生成的链处理。
- 椭圆区域输入域受本库既有 `genEllipse` 像素栅格差异影响，未纳入
  本批对拍；该栅格差异属于前置算子问题。
- `Tolerance` 极大/0 边界、单像素区域、空区域、带孔区域等极端
  情况未单独探针。
- 输出为文本，不能直接把多边形作为新 region/XLD 对象回传。

## 当前统计

- 注册 414 / 有实现 414 / 未实现 1802；2D/应用相关 862。
