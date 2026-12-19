# Filters/Smoothing 批次（2026-12-19，5 个矩形核算子）

本批新增 5 个矩形窗平滑算子：

- `median_rect`
- `rank_rect`
- `sigma_image`
- `mean_sp`
- `eliminate_sp`

实现：`src/filter/smoothing_ops.h/.cpp`；分类“滤波器”。

## HALCON 探针确认的语义

探针：`apps/probe/probe_smoothing_ops.cpp`
golden：`tests/data/halcon_smoothing_golden.txt`（11 行，36/25/9 像素数组）

### 边界与通用行为

- 本批算子的边界处理均经探针确认是 **mirror-101**：
  `i<0 -> -i`，`i>=n -> 2n-2-i`。
- 整数结果按四舍五入（half away from zero）+ 类型范围截断写入。
- 本批 mask 尺寸只接受奇数；HALCON 对偶数 mask 会自动提升到下一个奇数，
  当前实现对偶数 mask 抛错（限制，见下）。

### rank / median

- `median_rect(Image, MaskWidth, MaskHeight)`：byte；
  `Rank = (MaskWidth*MaskHeight - 1)/2 + 1`。
- `rank_rect(Image, MaskWidth, MaskHeight, Rank)`：byte；
  Rank 1 为最小值、Rank=面积 为最大值；Rank 超范围报错。
- 实现按每个像素窗口内 256 桶直方图选择第 Rank 个值。

### sigma_image

- 支持 byte/int1/int2/uint2/int4/real。
- 对窗口内全部 `n` 个像素计算均值与**样本标准差**
  `sqrt(Σ(v-mean)²/(n-1))`（探针确认不是总体标准差）。
- 仅将满足 `|v - 中心值| < Sigma * 标准差` 的像素纳入平均；
  若没有像素入选则输出中心值。
- 输出类型与输入相同。

### mean_sp / eliminate_sp

- 支持 byte/uint2。
- `mean_sp`：只平均灰度值在 `[MinThresh, MaxThresh]` 内的窗口像素；
  若窗口内无入选像素，输出中心值。
- `eliminate_sp`：
  - 中心值在区间内时原样输出；
  - 中心值在区间外时，用窗口内落在区间内的像素均值替换；
  - 若没有这样的像素，输出原中心值。
  - **HALCON 探针的数值怪癖**：替换值实际为 `floor(mean) + 1`
    后再写入输出（即使均值为整数也 +1）。例如 8 邻域全为 100 时输出
    101；5×5 探针中邻居集合均值 34.75 输出 35；边界窗口均值 65 输出 66。
    本实现按探针结果复刻该行为，而不是普通四舍五入。

## 测试

- 新增 `vision_tests smoothing`（`tests/smoothing_test.cpp`）：
  - 覆盖 median_rect、rank_rect(r=1/5/9)、sigma_image(s=1/2)、
    mean_sp、eliminate_sp；
  - 追加 3 个 eliminate_sp 专项探针（均值/中值消歧、边界窗口、整均值+1）；
  - 结果：**11 checks，0 failure**。
- `ctest -C Release`：**25/25**。
- `vision_ops selftest`：**312 个已注册算子全部 PASS**。

## 限制与未实现

- 未实现其余 Smoothing 算子：
  `anisotropic_diffusion`、`bilateral_filter`、`eliminate_min_max`、
  `fill_interlace`、`guided_filter`、`info_smooth`、`isotropic_diffusion`、
  `mean_n`、`median_separate`、`median_weighted`、`midrange_image`、
  `rank_image`、`rank_n`、`trimmed_mean`。
- 本批未实现 `midrange_image` / `rank_image` 的任意 region Mask 与
  continued/cyclic/constant Margin；也未实现 `eliminate_min_max`
  （含 Mode 1/2/3）。
- 偶数 mask 尺寸未按 HALCON 自动提升到奇数，当前会抛异常。
- `sigma_image` / `mean_sp` / `eliminate_sp` 在图像缩域（reduced domain）
  下的 HALCON 行为未复刻（当前按整幅图处理）。
- `sigma_image` 的 int1/int2/int4/uint2/real 类型未逐类型补 golden；
  本批 golden 为 byte。

## 当前统计

- 注册 312 / 有实现 312 / 未实现 1904；2D/应用相关 964。
