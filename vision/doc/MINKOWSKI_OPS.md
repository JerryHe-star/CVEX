# Minkowski 批次（2026-12-19，4 个区域形态学算子）

本批新增 4 个 Morphology/Region 算子：

- `minkowski_add1`
- `minkowski_sub1`
- `minkowski_add2`
- `minkowski_sub2`

实现：`src/region/region_morph_ops.h/.cpp`。

## HALCON 探针确认的语义

探针：

- `apps/probe/probe_minkowski.cpp`
- `apps/probe/probe_minkowski2.cpp`

golden：`tests/data/halcon_minkowski_golden.txt`

- `minkowski_add1` / `minkowski_sub1`：位移向量基于结构元
  **重心**（center of gravity）；探针中结构元 `(0,0)-(1,2)`
  面积为 6、重心 (0.5,1)，参考点取整为 `(1,1)`；
- `minkowski_add2` / `minkowski_sub2`：参考点由 `(Row,Column)`
  显式指定；
- Minkowski 加法不做镜像（与 `dilation1` 镜像 SE 不同）；
  Minkowski 减法在实现中对应腐蚀方向的结构；
- 探针基础区域 `(2,2)-(5,6)`，结构元 `(0,0)-(1,2)`：
  - `madd1` 面积35、bbox `(1,1)-(5,7)`；
  - `msub1` 面积9、bbox `(2,3)-(4,5)`；
  - `madd2(Row=0,Col=0)` 面积35、bbox `(2,2)-(6,8)`；
  - `msub2(Row=0,Col=0)` 面积9、bbox `(3,4)-(5,6)`；
  - 4 组完整 10×10 掩膜逐像素一致。
- 实现：
  - `minkowskiAdd2`：SE 平移 `(-row,-col)` 后调用 `DilationSE`；
  - `minkowskiSub2`：平移后再做坐标反射，调用 `ErosionSE`；
  - `minkowskiAdd1`：将重心坐标四舍五入后按 add2 处理；
  - `minkowskiSub1`：将重心坐标四舍五入后按 sub2 处理；
  - 这组符号/反射规则已由探针确认。

## Ops 参数

- 四个算子共同：`struct_element`、`width`、`height`、`radius`、
  `iterations`；
- `minkowski_add2` / `minkowski_sub2` 额外：`row`、`col`（默认0）。

输入为 `InputKind::Region`；Ops 层与其它形态学算子一致使用参数化
结构元，参考点按结构元内部坐标解释。

## 测试

- 新增 `vision_tests minkowski`
  （`tests/minkowski_test.cpp`）：
  - 4 checks，0 failure。
- `ctest -C Release`：**84/84**。
- `vision_ops selftest`：**435 个已注册算子全部 PASS**。

## 限制与未实现

- 仅探针一个 2×3 矩形 SE、一个基础矩形、Iterations=1；
- 重心取整只在 row=0.5 的半值边界上确认（按四舍五入到1）；
  其它重心坐标/负坐标/SE 位于非 (0,0) 的行为未单独探针；
- 非矩形/复杂/非对称 SE 的 Minkowski 关系未穷举；
- Ops 层只能通过 `struct_element/width/height/radius` 构造 SE，
  不能直接传任意 SE region；
- 未探针空 SE、极端参考点、多轮迭代等边界。

## 当前统计

- 注册 435 / 有实现 435 / 未实现 1781；2D/应用相关 841。
