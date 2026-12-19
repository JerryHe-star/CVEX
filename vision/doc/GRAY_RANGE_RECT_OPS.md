# gray_range_rect 批次（2026-12-19，1 个图像滤镜算子）

本批新增 1 个 Filters/Enhancement 算子：

- `gray_range_rect`

实现：`src/filter/gray_range.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_gray_range_rect.cpp`  
golden：`tests/data/halcon_gray_range_rect_golden.txt`

- 对每个像素计算矩形窗口内最大灰度与最小灰度之差；
- 掩膜尺寸为偶数时自动减 1 变为下一个较小奇数：
  - 4×4 与 3×3 输出相同；
  - 2×2 自动变为 1×1，输出全 0；
- 1×1 窗口输出恒为 0；
- 边界按 `mirrored` 处理（当前实现使用 reflect-101）；
- 本次探针图像上 reflect-101 / 边界重复 / clamp 的结果一致，未单独构造
  区分用例；
- 探针 5 组：3×3、4×4、5×3、2×2、1×1，5×5 byte 图像逐像素一致。

## Ops 参数

- `mask_height`（默认 5）
- `mask_width`（默认 5）

输入/输出类型：byte、uint2、int2、int4、real；输出与输入同类型。

## 测试

- 新增 `vision_tests grayrangerect`
  （`tests/gray_range_rect_test.cpp`）：
  - 5 checks，0 failure。
- `ctest -C Release`：**70/70**。
- `vision_ops selftest`：**415 个已注册算子全部 PASS**。

## 限制与未实现

- `cyclic` 图像类型未支持（本库 Image 无 cyclic 类型）。
- 非 byte 类型（uint2/int2/int4/real）仅按相同公式实现，未单独探针。
- 大掩膜/图像边界外区域未单独探针；当前按 reflect-101 索引。
- 溢出/裁剪行为未单独探针；当前对整数类型做类型范围裁剪。

## 当前统计

- 注册 415 / 有实现 415 / 未实现 1801；2D/应用相关 861。
