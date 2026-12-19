# local_threshold 批次（2026-12-19，1 个图像分割算子）

本批新增 1 个 Segmentation/Threshold 算子：

- `local_threshold`

实现：`src/region/segmentation_ops.h/.cpp`。

## HALCON 探针确认的语义

探针：

- `apps/probe/probe_local_threshold.cpp`
- `apps/probe/probe_local_threshold2.cpp`
- `apps/probe/probe_local_threshold3.cpp`
- `apps/probe/probe_local_threshold4.cpp`

golden：`tests/data/halcon_local_threshold_golden.txt`

### 方法

当前实现 `Method='adapted_std_deviation'`（Sauvola 自适应局部阈值）：

- 窗口 `mask_size × mask_size`；若为偶数则改为下一个更大的奇数；
- 边界使用 **reflect-101** 镜像（探针随机 5×5 图可区分边界模式）；
- 局部均值 `μ`、**总体标准差** `σ`（除以窗口像素数）；
- 局部阈值：

  `T(r,c) = μ * (1 + scale * (σ / range - 1))`

- `LightDark='dark'`：选择 `value(r,c) < T(r,c)` 的像素；
- `LightDark='light'`：用 `maxGray - value` 反转后按 dark 规则处理
  （byte 的 `maxGray=255`，uint2 为 65535）。

### 默认参数（HALCON 文档）

- `mask_size = 15`（偶数改下一个更大奇数）
- `scale = 0.2`
- `range = 128`（byte 图像默认）；uint2 文档默认 `32767.5`
- `LightDark='dark'`

### 探针

共覆盖 4 组图像、每组 dark/light 两种：

1. 7×7 中心十字暗纹（mask 3）；
2. 7×7 四角/边缘暗点（mask 3）；
3. 5×5 公式图案（mask 3）；
4. 5×5 随机灰度（mask 3，用于区分边界模式与标准差除子）。

8 组输出掩膜全部与 HALCON 一致。

## Ops 参数

- `method=adapted_std_deviation`
- `light_dark=dark|light`
- `mask_size`（默认15）
- `scale`（默认0.2）
- `range`（默认128）

## 测试

- 新增 `vision_tests localthreshold`
  （`tests/local_threshold_test.cpp`）：
  - 4 组图像 × dark/light = **8 checks，0 failure**。
- `ctest -C Release`：**63/63**。
- `vision_ops selftest`：**408 个已注册算子全部 PASS**。

## 限制与未实现

- 仅实现 `Method='adapted_std_deviation'`；其它分割方法（当前 HALCON
  该算子仅此一种）未扩展。
- 仅支持 byte/uint2 单通道图像；域/多通道语义未处理。
- Op 的 `range` 固定默认 128；uint2 按 HALCON 文档默认应使用
  32767.5，用户需显式修改；库函数在 range<=0 时按类型自动取值。
- `mask_size` 大于图像尺寸时的 HALCON 边界行为未专门探针。
- 局部均值和标准差使用总体方差；探针已验证该除子，但极端小图/
  偶数 mask_size 的 HALCON 行为未逐项探针。

## 当前统计

- 注册 408 / 有实现 408 / 未实现 1808；2D/应用相关 868。
