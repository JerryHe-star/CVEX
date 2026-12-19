# test_equal_region / test_subset_region 批次（2026-12-19，2 个区域测试算子）

本批新增 2 个 Regions / Tests 算子：

- `test_equal_region`
- `test_subset_region`

实现：`src/region/region_more_ops.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_region_tests.cpp`  
golden：`tests/data/halcon_region_tests_golden.txt`

探针区域：

- A：`rows1..2, cols1..3`（面积 6）
- C：`rows1..2, cols2..4`（面积 6，与 A 部分重叠）
- D：`row1, cols1..2`（A 的子集）
- E：空区域

结果：

| 调用 | 结果 |
| --- | --- |
| `test_equal_region(A,A)` | 1 |
| `test_equal_region(A,C)` | 0 |
| `test_equal_region(E,E)` | 1 |
| `test_equal_region(E,A)` | 0 |
| `test_subset_region(A,A)` | 1 |
| `test_subset_region(D,A)` | 1 |
| `test_subset_region(A,D)` | 0 |
| `test_subset_region(E,A)` | 1 |
| `test_subset_region(A,E)` | 0 |
| `test_subset_region(E,E)` | 1 |

实现：

- 相等：双向差集面积均为 0；
- 子集：`Region1 \ Region2` 面积为 0；
- 空区域按集合语义处理（空集是任意集合的子集、两个空集相等）。

## Ops 参数

两个算子均为 `InputKind::Regions`，参数：

- `second_file`：第二个操作数 mask 图路径；留空时使用输入图像全图
  domain（沿用 union2/intersection/difference 的约定）。

当前 Ops 层只对**单个当前区域**与第二个区域做比较；
`currentRegions` 数量不为 1 时结果为 0（selftest 的 2 个区域即走此分支）。
HALCON 的区域数组逐元素比较语义未在 Ops 层暴露。

## 测试

- 新增 `vision_tests regiontests`
  （`tests/region_tests_test.cpp`）：
  - 10 checks（4 组相等 + 6 组子集），0 failure。
- `ctest -C Release`：**60/60**。
- `vision_ops selftest`：**403 个已注册算子全部 PASS**。

## 限制与未实现

- Ops 层不支持区域数组逐元素比较；第二操作数统一由
  `second_file` mask 图或输入全图提供。
- 补集区域的真假语义未专门探针。
- 未实现 `hamming_distance`、`hamming_distance_norm` 等距离类区域
  测试算子。

## 当前统计

- 注册 403 / 有实现 403 / 未实现 1813；2D/应用相关 873。
