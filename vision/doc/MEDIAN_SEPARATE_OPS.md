# median_separate 批次（2026-12-19，1 个图像滤镜算子）

本批新增 1 个 Filters/Smoothing 算子：

- `median_separate`

实现：`src/filter/median_separate.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_median_separate.cpp`  
golden：`tests/data/halcon_median_separate_golden.txt`

- 生成两张中间图：
  1. 先水平中值（高 1、宽 MaskWidth），再竖直中值（高 MaskHeight、宽 1）；
  2. 先竖直中值，再水平中值；
- 输出为两张中间图逐像素平均：
  - 整数类型向零截断（与探针 3×3 结果一致）；
  - real 类型保留实数平均。
- 一维中值秩按 `(n-1)/2 + 1`（1-based）取；
- 边界处理：`mirrored`（reflect-101）、`continued`、`cyclic`、
  数值常量；
- 探针 5×5 byte 图像 + 3×3 掩膜：
  - `mirrored` 与 `cyclic` 在该图上结果相同；
  - 4 种边界输出与 HALCON 逐像素一致。

## Ops 参数

- `mask_width`（默认 25）
- `mask_height`（默认 25）
- `margin`（默认 `mirrored`；`mirrored/continued/cyclic` 或数值常量）

当前实现只支持**奇数** MaskWidth/MaskHeight；偶数掩膜抛错（HALCON
20.11 探针显示 HALCON 能接受偶数，但本实现尚未复刻其偶数窗口语义）。

## 测试

- 新增 `vision_tests medianseparate`
  （`tests/median_separate_test.cpp`）：
  - 4 checks，0 failure。
- `ctest -C Release`：**80/80**。
- `vision_ops selftest`：**427 个已注册算子全部 PASS**。

## 限制与未实现

- 偶数 MaskWidth/MaskHeight 不支持（抛错）；HALCON 能接受偶数，本实现
  未复刻其窗口/秩语义。
- 仅探针 3×3 奇数掩膜；更大掩膜、非方形掩膜未单独探针。
- 仅 byte 类型探针；int2/uint2/int4/real 按同一公式实现，未单独探针。
- 朴素排序实现；大图像/大掩膜性能未优化。
- 未探针多通道、空图像、极大掩膜、常量边界越界裁剪等极端情况。

## 当前统计

- 注册 427 / 有实现 427 / 未实现 1789；2D/应用相关 849。
