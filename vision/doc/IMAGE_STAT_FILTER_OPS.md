# 图像统计/增强滤波批次（2026-12-19，4 个算子）

本批新增 4 个 Filters 算子：

- `highpass_image`
- `deviation_image`
- `entropy_image`
- `lut_trans`

实现：`src/filter/image_stat_filters.h/.cpp`；分类为“滤波器”和“纹理”
（`deviation_image` / `entropy_image`）。

## HALCON 探针确认的语义

探针：`apps/probe/probe_enhancement_filters.cpp`、
`apps/probe/probe_entropy_patterns.cpp`

golden：

- `tests/data/halcon_enhancement_filters_golden.txt`（5×5 斜坡图上的
  highpass/deviation/entropy/lut 输出）
- `tests/data/halcon_entropy_patterns_golden.txt`（10 种 3×3 局部灰度
  分布的熵输出）

### highpass_image

- 输入 byte/uint2，输出同类型；Width/Height 必须为奇数且 ≥3；
  边界使用 reflect-101 镜像。
- 探针证明实际计算为：
  `out = original - mean_image(Width,Height) + offset`，
  再按 byte/uint2 范围裁剪；offset 为 **byte 128、uint2 32767**
  （uint2 偏移曾误用 128，已在后续批次修正并用 edgeprobe 对拍）。
  - 5×5 斜坡图 `v=r*5+c`、3×3 时，左上角 (0,0) 输出 124，
    中心 (2,2) 输出 128，右下角 (4,4) 输出 132；
    与 `original - mean + 128` 一致。
  - uint2 的 8×8 结构图、5×5 探针：左上角输出 32757。
- 均值按 mean_image 的“最近整数”规则取整。

### deviation_image

- 支持 byte/int2/uint2/int4/real；输出与输入同类型。
- 偶数 Width/Height 自动增大到下一个奇数（探针 4×4 → 5×5）。
- 使用**总体标准差**（除以 n），再乘以 2；
  整数类型输出四舍五入到整数，real 输出浮点。
  - 5×5 斜坡图、3×3 和 4×4 的全图输出与 golden 逐值一致；
    4×4 探针确认了总体标准差和四舍五入语义。
- 边界 reflect-101 镜像。

### entropy_image

- 输入 byte，输出 byte；Width/Height 偶数自动增大到下一个奇数；
  reflect-101 边界。
- 在窗口直方图上计算以 2 为底的 Shannon 熵 `H`，输出为
  `clamp(round(H*32) - 1, 0, 255)`。
- 探针：常数窗口输出 0；9 个不同灰度输出 100；
  8 个不同值（一个重复）输出 93；
  二值分布 8:1、7:2、6:3、5:4 分别输出 15、23、28、31；
  3 值 3:3:3 输出 50 等，全部与公式一致。
- 5×5 斜坡图的中心、边界与角点输出也全部匹配。

### lut_trans

- 输入 byte/int2/uint2，输出同类型；LUT 为整数序列。
- 规则：
  - byte：LUT 必须恰好 256 项；
  - int2：LUT 长度 256..32768 时只映射正灰度 0..len-1，其余为 0；
    长度等于 65536 时映射整个 -32768..32767；
  - uint2：LUT 长度 256..65536，映射 0..len-1，范围外为 0。
- 输出值按目标类型范围裁剪。
- GUI/CLI 的 `lut` 参数接受 `"identity"`（256 项恒等）或逗号分隔的
  整数序列。
- 探针使用 256 项反相 LUT：`lut[i]=255-i`，5×5 斜坡图输出逐值匹配。

## 测试

- 新增 `vision_tests imagestat`（`tests/image_stat_filters_test.cpp`）：
  - 比较 5×5 斜坡图上 4 个算子的 25 个输出值；
  - 覆盖 deviation 的 3×3 与 4×4 窗口；
  - 覆盖 10 种熵分布模式；
  - 结果：**15 checks，0 failure**。
- `ctest -C Release`：**31/31**。
- `vision_ops selftest`：**347 个已注册算子全部 PASS**。

## 限制与未实现

- highpass_image 的 uint2 与 byte 分支均已在
  `doc/VAR_THRESHOLD_PREWITT_DIR_OPS.md` 中通过 edgeprobe 逐值对拍。
- deviation_image 的 int2/uint2/int4/real 四舍五入与类型裁剪未逐类型
  用探针对拍；golden 只覆盖 byte。
- entropy_image 的熵公式在 10 种窗口分布和 5×5 斜坡图上对拍，
  但 `round(H*32)-1` 在恰好半整数处的舍入行为未专门探测。
- lut_trans 只对拍 byte 反相 LUT；int2/uint2 的正/全范围映射和越界
  裁剪仅按文档实现。
- 本批未实现其余增强/纹理滤波算子：
  `anisotropic_diffusion`、`bilateral_filter`、`guided_filter`、
  `mean_n`、`deviation_n`、`median_separate`、`median_weighted`、
  `midrange_image`、`rank_image`、`trimmed_mean`、`coherence_enhancing_diff`、
  `mean_curvature_flow`、`shock_filter`、`laplace_of_gauss`、
  `fill_interlace`、`eliminate_min_max` 等。

## 当前统计

- 注册 347 / 有实现 347 / 未实现 1869；2D/应用相关 929。
