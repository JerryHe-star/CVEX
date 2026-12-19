# get_region_chain 批次（2026-12-19，1 个 Legacy 区域访问算子）

本批新增 1 个 Legacy/Regions 算子：

- `get_region_chain`

实现：`src/region/region_chain.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_get_region_chain.cpp`  
golden：`tests/data/halcon_get_region_chain_golden.txt`

- 返回区域轮廓的起点 `(Row, Column)` 与 8 方向链码；
- 起点为最小行号，在该行中取最大列号（区域内最上、最右的像素）；
- 轮廓按顺时针方向旋转；
- 方向码定义：

```
3 2 1
4 * 0
5 6 7
```

- HALCON 区域洞被忽略；
- 探针：
  - 矩形 `GenRectangle1(2,3,5,7)`：起点 (2,7)，链码
    `66644442220000`（3×南、4×西、3×北、4×东，共 14 步）；
  - 圆 `GenCircle(10,10,5)`：起点 (5,11)，链码
    `7067666564544434232221201000`（28 步）；
  - 空区域：起点 (0,0)，链码为空。
- 实现复用 `regionContour` 的边界顶点链，将相邻顶点间段展开为
  8 方向单位链码；矩形/圆/空区域 3 组与 HALCON 一致。

## Ops 输出

实现为 `InputKind::Region`；输出文本包含 `row`、`column`、
`chain` 与 `chain_length`。不产生新的图像/区域图标对象。

## 测试

- 新增 `vision_tests getregionchain`
  （`tests/get_region_chain_test.cpp`）：
  - 3 checks，0 failure。
- `ctest -C Release`：**82/82**。
- `vision_ops selftest`：**429 个已注册算子全部 PASS**。

## 限制与未实现

- 带孔/多连通分量区域未专门探针；`regionContour` 对多分量的输出
  行为未在本批逐项验证。
- 仅探针矩形、圆与空区域；复杂自交/细长轮廓未逐项验证。
- 链码展开算法对非单位/非45°直线段按“对角优先后分解”处理，未
  单独探针这种非常规顶点序列。
- 空区域行为：文档称起点0/0、空链；HALCON 对某些空对象数组返回
  空 tuple，本实现用 `Region()` 返回0/0空链。
- 未实现旧式 `get_region_chain` 之外的 legacy 轮廓/链码算子。

## 当前统计

- 注册 429 / 有实现 429 / 未实现 1787；2D/应用相关 847。
