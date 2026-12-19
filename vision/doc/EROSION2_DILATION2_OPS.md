# erosion2 / dilation2 批次（2026-12-19，2 个区域形态学算子）

本批新增 2 个 Morphology/Region 算子：

- `erosion2`
- `dilation2`

实现：`src/region/region_morph_ops.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_erosion2.cpp`  
golden：`tests/data/halcon_erosion2_golden.txt`

- 与 `erosion1` / `dilation1` 类似，但结构元参考点 `(Row, Column)` 可任意指定；
- 探针：
  - 输入区域为矩形 `(2,2)-(6,6)`；
  - 结构元为 `(0,0)-(2,2)` 的 3×3 矩形；
  - 参考点遍历 `row,col ∈ {0,1,2}`，Iterations=1；
  - 输出面积恒为 9（腐蚀）/49（膨胀），外接框随参考点平移：
    - `ref=(0,0)` erosion bbox `(2,2)-(4,4)`，dilation bbox `(0,0)-(6,6)`；
    - `ref=(1,1)` erosion bbox `(3,3)-(5,5)`，dilation bbox `(1,1)-(7,7)`；
    - `ref=(2,2)` erosion bbox `(4,4)-(6,6)`，dilation bbox `(2,2)-(8,8)`；
  - 9 参考点 × 2 算子共 18 组面积/外接框全部一致。
- 实现：
  - 腐蚀：将 SE 平移 `(-row, -col)` 后调用现有 `ErosionSE`；
  - 膨胀：在平移后的 SE 上再做坐标取反（反射），因为内部
    `DilationSE` 的偏移方向与 HALCON 参考点约定相反；
  - 这使所有 18 组探针与 HALCON 对齐。

## Ops 参数

- `struct_element`（square/rectangle/cross/circle）
- `width`（默认 3）
- `height`（默认 3）
- `radius`（默认 1）
- `row`（默认 0）
- `col`（默认 0）
- `iterations`（默认 1）

输入为 `InputKind::Region`；Ops 层使用与 `erosion1`/`dilation1` 相同的
参数化结构元（由 `makeStructElement` 生成，位于左上坐标 0..w-1,
0..h-1）。参考点按结构元内部坐标解释。

## 测试

- 新增 `vision_tests erosion2`
  （`tests/erosion2_test.cpp`）：
  - 18 checks，0 failure。
- `ctest -C Release`：**83/83**。
- `vision_ops selftest`：**431 个已注册算子全部 PASS**。

## 限制与未实现

- 仅探针 3×3 矩形 SE、SE 位于 (0,0)、参考点 0..2、Iterations=1；
- 非方形/非矩形/复杂 SE、参考点越界/负值、多轮迭代未单独探针；
- Ops 层 SE 只能通过 `struct_element/width/height/radius` 构造，不能
  直接传任意 SE region；
- 参考点坐标按 SE 内部坐标处理；若 SE 区域左上角不在 (0,0)，HALCON
  的绝对/相对约定未单独探针；
- 内部膨胀反射规则由探针推导，未覆盖所有非对称 SE 形状组合。

## 当前统计

- 注册 431 / 有实现 431 / 未实现 1785；2D/应用相关 845。
