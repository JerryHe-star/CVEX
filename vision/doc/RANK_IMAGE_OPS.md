# rank_image 批次（2026-12-19，1 个图像滤镜算子）

本批新增 1 个 Filters/Smoothing 算子：

- `rank_image`

实现：`src/filter/rank_image.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_rank_image.cpp`  
golden：`tests/data/halcon_rank_image_golden.txt`

- 掩膜 region 作为任意形状 rank 掩膜；对每个像素将其覆盖的 `F`
  个灰度值升序排序；
- `Rank` 为 **1-based** 秩：
  - Rank=1 → 最小值；
  - Rank=9（F=9）→ 最大值；
  - Rank=5 → 中间值；
- 掩膜参考点取外接矩形中心（3×3 矩形中心为 (1,1)）；
- 边界处理：`mirrored`（reflect-101）、`continued`、`cyclic`、
  数值常量；
- 探针 5×5 byte 图像 + 3×3 矩形掩膜：
  - Rank=1/5/9，Margin=mirrored/continued/cyclic 共 9 组；
  - 9 组输出逐值一致。
- 输出类型与输入相同；排序选出的像素值不做额外舍入。

## Ops 参数

- `rank`（默认 5）
- `margin`（默认 `mirrored`）

输入为 `InputKind::ImageAndRegion`：当前 Region 作为掩膜。掩膜为空、
`Rank < 1` 或 `Rank > F` 时抛错。

## 测试

- 新增 `vision_tests rankimage`
  （`tests/rank_image_test.cpp`）：
  - 9 checks，0 failure。
- `ctest -C Release`：**81/81**。
- `vision_ops selftest`：**428 个已注册算子全部 PASS**。

## 限制与未实现

- Ops/GUI 掩膜只能来自当前 Region，不支持从文件加载掩膜。
- 掩膜参考点为外接矩形中心（整数除法）；非对称/偶数尺寸掩膜未
  专门探针。
- 仅探针 byte 类型；int2/uint2/int4/real 按同一公式实现，未单独探针。
- 探针未成功覆盖数值常量边界（传入字符串 `0` 时脚本中断）；库函数
  当前支持解析数值字符串，但该模式未对拍。
- 朴素逐像素排序实现；大图像/大掩膜性能未优化（selftest 96×96、
  阈值区域掩膜约 843 ms）。
- 多通道、空图像、大 Rank、常量边界越界裁剪等未专门探针。

## 当前统计

- 注册 428 / 有实现 428 / 未实现 1788；2D/应用相关 848。
