# top_hat / bottom_hat 批次（2026-12-19，2 个区域形态学算子）

本批新增 2 个 Morphology/Region 算子：

- `top_hat`
- `bottom_hat`

实现：`src/region/region_morph_ops.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_top_bottom_hat.cpp`  
golden：`tests/data/halcon_top_bottom_hat_golden.txt`

- `top_hat(Region, StructElement)`：
  `Region \ opening(Region, StructElement)`
  - 计算开运算后相对于原区域被移除的部分；
- `bottom_hat(Region, StructElement)`：
  `closing(Region, StructElement) \ Region`
  - 计算闭运算后新增/填补的部分；
- 位置对结果无影响（开/闭运算对结构元参考点位置不变；本实现复用
  现有 `opening`/`closing` 的居中结构元参考点规则）。

### 探针区域与结果

- 结构元：3×3 矩形 `GenRectangle1(0,0,2,2)`；
- 区域 A = `GenRectangle1(2,2,8,8)` ∪
  `GenRectangle1(9,4,10,6)`（底部有 3×2 突起）；
- 区域 B = `GenRectangle1(2,2,8,8)` \
  `GenRectangle1(4,4,5,5)`（内部有 2×2 孔）；
- 输出：
  - `top_A`：空；
  - `bottom_A`：空；
  - `top_B`：孔周围被开运算移除的 12 个像素（具体 mask 见
    golden）；
  - `bottom_B`：被闭运算填回的 2×2 孔（4 个像素）；
- 4 组掩膜逐像素一致。

## Ops 参数

- `struct_element`：`square` / `rectangle` / `cross` / `circle`
- `width`（默认 3）
- `height`（默认 3）
- `radius`（默认 1）

输入为 `InputKind::Region`。当前 Ops 层与既有 `opening`/`closing`
一致，用参数化结构元构造 SE；库函数
`hv::topHat(region, se)` / `hv::bottomHat(region, se)` 接受任意
region 作为结构元。

## 测试

- 新增 `vision_tests topbottomhat`
  （`tests/top_bottom_hat_test.cpp`）：
  - 4 checks，0 failure。
- `ctest -C Release`：**74/74**。
- `vision_ops selftest`：**420 个已注册算子全部 PASS**。

## 限制与未实现

- Ops/GUI 未暴露任意图像/区域 SE，仅与既有 `opening`/`closing`
  一样提供参数化结构元（square/rectangle/cross/circle）；任意 SE 可
  通过库函数调用。
- 探针仅使用 3×3 矩形 SE 与两个合成区域；其它 SE 形状、带多个孔/
  多连通分量的输入、空区域未单独探针。
- 结构元参考点按现有 `opening`/`closing` 的 bbox 中心规则；未另行
  研究 HALCON 对“结构元位置无关”的全部内部实现细节。
- 探针脚本中的 `n=` 打印受变量覆盖影响为 1，但实际 golden 掩膜
  为完整 15×15；不影响本批结果。

## 当前统计

- 注册 420 / 有实现 420 / 未实现 1796；2D/应用相关 856。
