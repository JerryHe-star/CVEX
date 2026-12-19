# trimmed_mean 批次（2026-12-19，1 个图像滤镜算子）

本批新增 1 个 Filters/Smoothing 算子：

- `trimmed_mean`

实现：`src/filter/trimmed_mean.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_trimmed_mean.cpp`  
golden：`tests/data/halcon_trimmed_mean_golden.txt`

- 掩膜 region 的面积为 `F`；对每个像素把掩膜内 `F` 个灰度值升序排序；
- 忽略前 `(F - Number) / 2` 个值，取接下来的 `Number` 个值求和并除以
  `Number`；
- 掩膜参考点取掩膜外接矩形中心（3×3 矩形中心为 (1,1)）；
- 边界处理 `Margin`：`mirrored`、`continued`、`cyclic`、数值常量；
- 探针 5×5 byte 图像 + 3×3 矩形掩膜、Number=5：
  - 4 种边界模式输出互不相同（与 midrange_image 不同）；
  - 计算 `average = sum/5` 后按 `round` 取整（探针与 HALCON 一致）；
  - 4 组掩膜逐项一致。
- 实数输出保持 `sum/Number` 实数结果；整数输出用
  `round`（半值远离 0）。

## Ops 参数

- `number`（默认 5）
- `margin`（默认 `mirrored`；`mirrored/continued/cyclic` 或数值常量）

输入为 `InputKind::ImageAndRegion`：当前 Region 作为掩膜。掩膜为空或
`Number < 1` / `Number > F` 时抛错。当前实现按
`(F - Number) / 2` 的整数除法选择起始位置；未单独探针 `F-Number`
为奇数时的 HALCON 行为。

## 测试

- 新增 `vision_tests trimmedmean`
  （`tests/trimmed_mean_test.cpp`）：
  - 4 种 Margin 模式，4 checks，0 failure。
- `ctest -C Release`：**77/77**。
- `vision_ops selftest`：**423 个已注册算子全部 PASS**。

## 限制与未实现

- Ops/GUI 只能通过“当前 Region”指定掩膜，不支持从文件加载掩膜。
- 掩膜参考点为外接矩形中心（整数除法）；非对称/偶数尺寸掩膜未专门
  探针。
- 非 byte 类型（uint2/int2/int4/real）按同一公式实现，未单独探针；
  负数半值舍入未单独探针。
- 朴素逐像素排序实现；大图像/大掩膜性能未优化（selftest 96×96、
  阈值区域掩膜约 916 ms）。
- `F-Number` 为奇数、多通道、空掩膜、极大 Number、常量边界越界裁剪
  等边界未专门探针。

## 当前统计

- 注册 423 / 有实现 423 / 未实现 1793；2D/应用相关 853。
