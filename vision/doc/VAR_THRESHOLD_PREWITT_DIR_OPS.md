# var_threshold 与 prewitt_dir 批次（2026-12-19，2 个新算子 + 1 项修正）

本批新增 2 个算子：

- `var_threshold`（Segmentation/Thresholding）
- `prewitt_dir`（Filters/Edges）

并修正一项上一批遗留问题：

- `highpass_image` 的 uint2 偏移量由 +128 修正为 **+32767**。

实现：

- `src/region/var_threshold.h/.cpp`
- `src/filter/fixed_edge_filters.h/.cpp`（新增 `prewittDir`）
- `src/filter/image_stat_filters.cpp`（highpass uint2 偏移修正）

## var_threshold

探针：`apps/probe/probe_threshold_segmentation.cpp`
golden：`tests/data/halcon_var_threshold_golden.txt`（8 个 region 用例）

探针确认的语义：

- 对每个像素，在 `MaskWidth × MaskHeight` 掩膜内计算局部均值 m 与
  **总体标准差** d；边界为 reflect-101；偶数宽高自动增大到下一个奇数。
- 非负 `StdDevScale`：`v = max(AbsThreshold, StdDevScale * d)`；
  负 `StdDevScale`：`v = min(AbsThreshold, StdDevScale * d)`。
- `light`：`g - m > v`；`dark`：`m - g > v`；
  `equal`：既非 light 也非 dark；`not_equal`：light 或 dark。
- 探针覆盖 `light/dark/equal/not_equal`、负 StdDevScale、
  StdDevScale=0 / AbsThreshold=0、4×4 偶数掩膜、AbsThreshold=100
  等 8 组；与实现逐游程一致。
- 图像类型按文档支持 byte / int2 / uint2 / int4 / real；测试使用 byte。

限制：负 `StdDevScale` 与 `dark/equal/not_equal` 的组合未逐项探针；
当前按“先算 light/dark 再合并”的文档语义实现。

## prewitt_dir

探针：`apps/probe/probe_edge_ops.cpp`（8×8 结构图，byte/int2/uint2）
golden：`tests/data/halcon_prewitt_dir_golden.txt`（6 行，64 值/行）

- 幅度输出与 `prewitt_amp` 完全一致（同一分母 2、同一类型裁剪规则）。
- 方向输出为 byte 型 `direction` 图像：
  - A = 顶行和 − 底行和，B = 左列和 − 右列和（与 `prewitt_amp` 相同）；
  - A=B=0 时方向为 255；
  - 否则 `dir = floor((deg(atan2(B,A)) mod 360 + 0.3) / 2)`。
- 探针的 8×8 × 3 种输入类型中，幅度与方向逐值一致。
- 方向图在 ops 层输出为第二张图像（先幅度、后方向）。

限制：HALCON 文档只说明“方向存为 x/2”；实现中的 0.3 度小偏置是
用于复刻探针中 HALCON 整数角度量化/`atan2` 近似的最小经验修正，
尚未在其他图像/系统上进一步验证。

## highpass_image uint2 修正

上一批 `highpass_image` 对所有类型都加 128；探针
`build/edgeprobe_*_highpass.txt` 显示 uint2 的偏移量应为 **32767**：

- 8×8 结构图、5×5、byte：左上角输出 118；
- 同图、5×5、uint2：左上角输出 32757；
- 推导：`original - mean_image(5x5) + offset`，
  byte offset=128，uint2 offset=32767。

本批已修正并在 `tests/edge_direction` 中加入 byte/uint2 两组 64 值测试。
`doc/IMAGE_STAT_FILTER_OPS.md` 已同步修订。

## 测试

- 新增 `vision_tests varthreshold`：**8 checks，0 failure**。
- 新增 `vision_tests prewittdir`：`prewitt_dir` 6 组 + highpass
  byte/uint2 2 组，共 **8 checks，0 failure**。
- `ctest -C Release`：**35/35**。
- `vision_ops selftest`：**355 个已注册算子全部 PASS**。

## 限制与未实现

- `dual_threshold` 的负区域输出行为在探针中表现为：同一图像的
  正/负分量同时存在时只观察到一类输出；该算子尚未实现，需进一步
  探查 HALCON 的 region-array 返回语义。
- `prewitt_dir` 以外的 Direction 版固定核边缘算子
  （`kirsch_dir`、`frei_dir`、`robinson_dir`、`sobel_dir`）
  以及 `frei_amp`、`robinson_amp`、`laplace_of_gauss` 等仍未实现；
  其中 Kirsch 方向编码/边界和 Frei/Robinson 边界仍待专门探针。
- `var_threshold` 仅按文档支持负 StdDevScale 的组合语义；
  各输入类型的逐值对拍只覆盖 byte。
- 其余 Segmentation/Thresholding 与 Filters/Edges 缺失算子仍未实现。

## 当前统计

- 注册 355 / 有实现 355 / 未实现 1861；2D/应用相关 921。
