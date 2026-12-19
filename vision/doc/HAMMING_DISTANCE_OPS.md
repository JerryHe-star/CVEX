# hamming_distance / hamming_distance_norm 批次（2026-12-19，2 个区域距离算子）

本批新增 2 个 Regions 算子：

- `hamming_distance`
- `hamming_distance_norm`

实现：`src/region/region_more_ops.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_hamming_distance.cpp`  
golden：`tests/data/halcon_hamming_distance_golden.txt`

探针区域：

- A：`rows1..2, cols1..3`（面积 6）
- C：`rows1..2, cols2..4`（面积 6）
- D：`row1, cols1..2`（面积 2）
- E：空区域
- A2：A 向下一平移 2 行
- B：`rows2..3, cols1..2`（中心与 A 差 row+1、col-0.5）
- B2：`rows2..4, cols1..2`（中心差 row+1.5、col-0.5）

### hamming_distance

- `Distance` = 两个区域相等像素差异数，即对称差面积。
- `Similarity = 1 - Distance / (Area1 + Area2)`；两者均为空时置 0。
- 探针结果：
  - A/A：distance 0，similarity 1；
  - A/C：distance 4，similarity 0.666666666667；
  - A/D：distance 4，similarity 0.5；
  - A/E：distance 6，similarity 0；
  - E/E：distance 0，similarity 0。

### hamming_distance_norm

- 当前实现 `Norm='center'`：
  1. 计算两个区域的重心 `(Row,Column)`；
  2. 把 Region1 平移 `round(Center2 - Center1)`，取整使用
     `floor(delta+0.5)`；
  3. 对平移后的 Region1 与 Region2 计算汉明距离/相似度。
- 任一区域为空时不平移，直接计算。
- 探针结果：
  - A/C（中心差 col+1）→ distance 0, similarity 1；
  - A/A2（中心差 row+2）→ distance 0, similarity 1；
  - A/B（中心差 row+1, col-0.5）→ 平移 row+1,col0，
    distance 2, similarity 0.8；
  - A/B2（中心差 row+1.5, col-0.5）→ 平移 row+2,col0，
    distance 4, similarity 0.666666666667；
  - A/E → distance 6, similarity 0；
  - E/E → distance 0, similarity 0。

## Ops 参数

两个算子均为 `InputKind::Regions`：

- `second_file`：第二操作数 mask 图；空 = 输入图像全图 domain。
- `hamming_distance_norm` 额外参数 `norm=center`。

当前 Ops 层只对单个当前区域与第二区域计算；`currentRegions`
数量不为 1 时输出 distance=0、similarity=0。HALCON 的区域数组逐元素
输出语义未在 Ops 层暴露。

## 测试

- 新增 `vision_tests hammingdistance`
  （`tests/hamming_distance_test.cpp`）：
  - 5 组普通汉明距离 + 7 组中心归一化，共 **12 checks，0 failure**。
- `ctest -C Release`：**61/61**。
- `vision_ops selftest`：**405 个已注册算子全部 PASS**。

## 限制与未实现

- 仅实现 `Norm='center'`；其他归一化方式未支持。
- 重心平移采用 `floor(delta+0.5)`；精确负半值/补集区域的取整和
  裁剪行为未专门探针。
- Ops 层不支持区域数组逐元素输出。
- 未实现其它区域距离/测试类算子。

## 当前统计

- 注册 405 / 有实现 405 / 未实现 1811；2D/应用相关 871。
