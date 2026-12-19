# dual_rank 批次（2026-12-19，1 个滤镜算子）

本批新增 1 个 Filters/Rank 算子：

- `dual_rank`

实现：`src/filter/dual_rank.h/.cpp`（复用现有 `rank_image`）。

## HALCON 探针确认的语义

探针：

- `apps/probe/probe_dual_rank3.cpp`（ModePercent→秩映射）
- `apps/probe/probe_dual_rank2.cpp`（7×7 输出图像）

golden：`tests/data/halcon_dual_rank_golden.txt`

- 文档语义：对图像连续做两次 `rank_image`：
  - 第一次按 `ModePercent` 取秩；
  - 第二次按 `100 - ModePercent` 取秩；
- 探针确认 rank 映射（方框半径1，面积 A=9）：
  - ModePercent=0 → (rank1,rank9)；
  - ModePercent=10 → (rank2,rank8)；
  - ModePercent=50 → (rank5,rank5)；
  - ModePercent=100 → (rank9,rank1)；
  - 即 `rank1 = 1 + round((A-1) * ModePercent / 100)`，
    第二次 `rank2 = A + 1 - rank1`；
- 在 7×7 灰度图（`(r*7+c)*3%200`）上：
  - `dual_rank(..., "square", 1, 0, "mirrored")`、
    ModePercent=50、100 三组 49 像素输出与 HALCON 完全一致；
- 实现构造 `(2*radius+1)^2` 的 square mask Region，按上述秩映射
  调用两次现有 `rankImage`。

## Ops 参数

- `mask_type`：当前仅 `square`
- `radius`（默认1）
- `mode_percent`（默认10）
- `margin`（默认 mirrored）

输入为 `InputKind::Image`；输出经过两次秩滤波的图像。

## 测试

- 新增 `vision_tests dualrank`
  （`tests/dual_rank_test.cpp`）：
  - 3 checks，0 failure。
- `ctest -C Release`：**92/92**。
- `vision_ops selftest`：**446 个已注册算子全部 PASS**。

## 限制与未实现

- 仅实现 `MaskType='square'`；文档支持的 `circle` 未实现（当前
  会抛错）。探针中 circle 半径1的候选 mask 与 square 一致/不一致
  行为尚未完全解释，因此没有纳入实现。
- 仅探针 square、Radius=1、ModePercent=0/10/50/100 的秩映射与
  0/50/100 的完整图像；其它半径、ModePercent 浮点/任意整数未逐项
  探针。
- 仅探针 `Margin='mirrored'`；`continued`/`cyclic`/常数边界未逐项
  验证。
- 仅 byte 单通道图像（复用 rank_image 的现有支持范围）。
- 未实现 circle mask 的边界/中心语义。

## 当前统计

- 注册 446 / 有实现 446 / 未实现 1770；2D/应用相关 830。
