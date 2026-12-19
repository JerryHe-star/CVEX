# distance_rr_min_dil 批次（2026-12-19，1 个区域几何距离算子）

本批新增 1 个 Tools/Geometry 算子：

- `distance_rr_min_dil`

实现：`src/region/region_distance.h/.cpp`。

## HALCON 探针确认的语义

探针：

- `apps/probe/probe_distance_rr_min_dil.cpp`
- `apps/probe/probe_distance_rr_min_dil2.cpp`

golden：`tests/data/halcon_distance_rr_min_dil_golden.txt`

- 文档语义为对两个区域反复做 Golay `'h'` 膨胀直到相交，结果为
  `迭代次数 * 2 - 1`；
- 探针确认其等价于两个区域像素集合的**最大度量（棋盘）最小距离 D**
  的如下映射：
  - D=0（区域重叠）→ `-1`；
  - D=1 → `1`；
  - D=2 → `1`；
  - D=3 → `3`；
  - D=4 → `3`；
  - D=5 → `5`；
  - D=6 → `5`；
  - 即 `2 * ceil(D / 2) - 1`。
- 探针数据：
  - 单点相同：-1；
  - 水平/竖直/对角相邻或间隔2：1；
  - 两个相距2列的矩形：`2,2..4,4` vs `2,6..4,8` → 1；
  - 单点间隔 3/4/5/6 → 3/3/5/5；
  - 11 组结果一致。
- 实现先求两区域像素集合的最小棋盘距离 D；若 D=0 直接返回 -1，
  否则输出 `2*((D+1)/2)-1`。

## Ops 参数

- `second_file`：第二区域 mask 图像路径；空 = 整幅当前图像

输入为 `InputKind::Region`；第一区域为当前 Region，第二区域通过
mask 图像或整幅图像提供。输出文本 `min_distance = ...`。

## 测试

- 新增 `vision_tests distancerrrmindil`
  （`tests/distance_rr_min_dil_test.cpp`）：
  - 11 checks，0 failure。
- `ctest -C Release`：**88/88**。
- `vision_ops selftest`：**439 个已注册算子全部 PASS**。

## 限制与未实现

- Ops/GUI 第二区域只能通过 mask 图像文件或整幅图像提供，不能
  直接传入另一个 Region 对象/数组。
- 用棋盘距离公式替代了显式 Golay `'h'` 膨胀迭代；公式由单点/矩形
  探针推导，未对复杂区域/带洞区域逐项验证。
- 仅探针单点、轴对齐矩形；带孔、多连通分量、重叠区域、空区域、
  极大距离、非对称轮廓等未穷举。
- 距离计算为朴素“较小区域像素 × 另一区域 runs”扫描，巨大区域
  性能未优化。
- 未实现 `distance_cc` 等轮廓距离变体。

## 当前统计

- 注册 439 / 有实现 439 / 未实现 1777；2D/应用相关 837。
