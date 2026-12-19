# char_threshold 批次（2026-12-19，1 个图像分割算子）

本批新增 1 个 Segmentation/Threshold 算子：

- `char_threshold`

实现：`src/region/binary_threshold.h/.cpp`（复用已有直方图高斯平滑
和阈值区域辅助函数）。

## HALCON 探针确认的语义

探针：

- `apps/probe/probe_char_threshold.cpp`（5×5 渐变图，最大值并列）
- `apps/probe/probe_char_threshold2.cpp`（10×10 亮背景 200 + 暗块 20）

golden：`tests/data/halcon_char_threshold_golden.txt`

- 输入 byte 图像与 `HistoRegion`：只在 HistoRegion 内统计
  0..255 直方图；
- 用 `Sigma` 对直方图做高斯平滑（复用库内已有
  `gaussSmoothAbsHisto`，与 `binary_threshold` 的 `smooth_histo`
  平滑实现同源）；
- 取平滑直方图最大值（并列时取第一个）；
- 从最大值左侧向低灰度方向搜索第一个满足
  `hist[thr] * 100 < hist[max] * (100 - Percent)` 的 bin，作为
  threshold；
- 若整个左侧都找不到，则 threshold=127（渐变图探针确认）；
- 输出 Characters 为整幅图像中 `gray <= threshold` 的暗区域。

### 探针结果

- 暗图（背景200、内部20）：
  - Sigma=0：Percent=50/95 均 threshold=199；
  - Sigma=2：Percent=50 → threshold=197；Percent=95 →
    threshold=195；
  - 各情况输出均为 3×3 暗块 `(2,2)-(4,4)`、面积9；
- 5×5 渐变图（0..24 各出现一次）：
  - Sigma=0/2、Percent=50/95 均 threshold=127，输出整幅 25 像素；
- 8 组 threshold/面积/外接框全部一致。

## Ops 参数

- `sigma`（默认 2.0）
- `percent`（默认 95.0）

输入为 `InputKind::ImageAndRegion`：当前 Region 作为 HistoRegion。
Ops 输出一个区域，并在文本中报告 `threshold`。

## 测试

- 新增 `vision_tests charthreshold`
  （`tests/char_threshold_test.cpp`）：
  - 8 checks，0 failure。
- `ctest -C Release`：**85/85**。
- `vision_ops selftest`：**436 个已注册算子全部 PASS**。

## 限制与未实现

- 仅支持 byte 图像；灰度直方图平滑复用现有 `gaussSmoothAbsHisto`
  的权重/边界实现，仅在 Sigma=0/2 探针上验证。
- 只在完整 HistoRegion/简单暗块图像上探针；部分 Region、图像
  domain、输出是否限制在 HistoRegion 内等未逐项验证。
- 最大值并列时取“第一个最大值”和找不到阈值时回退127，均由渐变
  图探针间接推断，未覆盖所有并列/空直方图组合。
- 输出为整幅图像 `gray <= threshold`；未模拟 HALCON 的 domain
  限制。
- 仅探针整数 Percent 50/95；浮点 Percent、Percent=0/100、极大
  Sigma 等边界未单独探针。

## 当前统计

- 注册 436 / 有实现 436 / 未实现 1780；2D/应用相关 840。
