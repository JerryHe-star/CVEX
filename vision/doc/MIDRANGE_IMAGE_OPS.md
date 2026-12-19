# midrange_image 批次（2026-12-19，1 个图像滤镜算子）

本批新增 1 个 Filters/Smoothing 算子：

- `midrange_image`

实现：`src/filter/midrange_image.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_midrange_image.cpp`  
golden：`tests/data/halcon_midrange_image_golden.txt`

- 用掩膜 region 覆盖图像，对每个像素求掩膜内图像灰度的
  `min` 与 `max`，输出 `(min + max) / 2`；
- 掩膜参考点取掩膜外接矩形的中心（3×3 矩形掩膜中心为 (1,1)）；
- 边界处理 `Margin`：
  - `mirrored`：reflect-101；
  - `continued`：边界值延续（clamp）；
  - `cyclic`：循环；
  - 数值常量：边界外取该常量；
- 探针 5×5 byte 图像 + 3×3 矩形掩膜：
  - `mirrored` 与 `continued` 在该图上结果相同；
  - `cyclic` 与 `zero` 与前者不同，四组掩膜均与 HALCON 一致；
- 整数输出：`(min+max)/2` 向零截断（byte 图中 4.5 → 4，探针
  左上角输出 4）；
- 实数输出保持 `(min+max)/2` 实数结果。

## Ops 参数

- `margin`（默认 `mirrored`；`mirrored/continued/cyclic` 或数值常量）

输入为 `InputKind::ImageAndRegion`：当前 Region 作为掩膜 region。
若没有提供 Region，则由调用方约定使用的区域（selftest 使用阈值
区域作为当前 Region）。掩膜为空时抛错。

## 测试

- 新增 `vision_tests midrangeimage`
  （`tests/midrange_image_test.cpp`）：
  - 4 种 Margin 模式，4 checks，0 failure。
- `ctest -C Release`：**76/76**。
- `vision_ops selftest`：**422 个已注册算子全部 PASS**。

## 限制与未实现

- Ops/GUI 只能通过“当前 Region”指定掩膜，不支持从文件加载掩膜。
- 非对称/偶数尺寸掩膜的参考点取外接矩形中心（整数除法），未专门
  探针其舍入规则；探针仅用 3×3 矩形。
- 非 byte 类型（uint2/int2/int4/real）按同一公式实现，未单独探针。
- 当前为朴素逐像素 × 掩膜像素实现；大图像/大掩膜性能未优化
  （selftest 96×96、阈值区域掩膜约 411 ms）。
- 多通道/图像数组、空掩膜/极大常量边界等未专门探针；整数类型
  输出范围裁剪未单独探针。
- 未探针 `Margin` 数值常量超过图像类型范围时的裁剪行为。

## 当前统计

- 注册 422 / 有实现 422 / 未实现 1794；2D/应用相关 854。
