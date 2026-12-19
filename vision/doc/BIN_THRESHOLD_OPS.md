# bin_threshold 批次（2026-12-19，1 个 Legacy 分割算子）

本批新增 1 个 Legacy/Segmentation 算子：

- `bin_threshold`

实现：`src/region/binary_threshold.h/.cpp`（复用现有
`binaryThreshold` 的 `smooth_histo`/`dark` 路径）。

## HALCON 探针确认的语义

探针：`apps/probe/probe_bin_threshold.cpp`  
golden：`tests/data/halcon_bin_threshold_golden.txt`

- 文档：先统计相对直方图，按 `auto_threshold` 的方式做高斯平滑，
  扩大平滑核直到只剩一个极小值；输出从 0 到该极小值的暗区域
  （实数图像从最小值开始）；
- 探针对拍：对同一 byte 图像同时调用 HALCON `BinThreshold` 与
  `BinaryThreshold(img, Region, "smooth_histo", "dark", UsedThreshold)`，
  在三个合成图像上使用 `TestEqualRegion` 比较，结果完全相等；
  - 10×10 背景200 + 3×3 暗块20：两算子区域均9像素，内部
    UsedThreshold=110；
  - 5×5 值0..24渐变图：均25像素，UsedThreshold=127；
  - 10×10 渐变图（值0,2,...,198）：均64像素，UsedThreshold=127；
- 因此 `bin_threshold` 在本实现中直接包装
  `binaryThreshold(image, "smooth_histo", "dark").region`；
- 3 组区域面积/外接框一致。

## Ops 参数

无参数。输入为 `InputKind::Image`；输出一个暗区域并给出区域统计
文本。

## 测试

- 新增 `vision_tests binthreshold`
  （`tests/bin_threshold_test.cpp`）：
  - 3 checks，0 failure。
- `ctest -C Release`：**90/90**。
- `vision_ops selftest`：**441 个已注册算子全部 PASS**。

## 限制与未实现

- 文档允许 byte/uint2/real 图像；本实现继承现有
  `binary_threshold`，仅支持 byte 图像。
- 与 `binary_threshold('smooth_histo','dark')` 的等价性只在上面的
  3 个合成 byte 图像上做了 HALCON 对拍，未覆盖所有图像类型/分布。
- `bin_threshold` 没有显式阈值输出；内部 `UsedThreshold` 仅用于
  探针验证，不作为该 Ops 的输出。
- 直方图平滑/极小值抽取复用现有实现，边界情况（空图、全同值、
  多峰/平台等）未单独探针。
- 未实现 uint2/real 版本。

## 当前统计

- 注册 441 / 有实现 441 / 未实现 1775；2D/应用相关 835。
