# 第二批滤波/边缘算子：median_image / laplace / diff_of_gauss / edges_image / points_foerstner

> 2026-12-13。源码 `src/filter/image_filters2.*`，探针
> `apps/probe/probe_filters2.cpp`。本批中 `median_image`、`laplace`
> 与 HALCON 20.11 逐值对齐；`diff_of_gauss`、`edges_image`、
> `points_foerstner` 为同族近似实现，差异见文末。

## 1. median_image

`median_image(Image : ImageMedian : MaskType, Radius, Margin)`

- `MaskType=square`：`(2r+1)×(2r+1)`。
- `MaskType=circle`（HALCON 20.11 探针确认）：
  - `r=1`：5 点十字 `dr²+dc² <= 1`；
  - `r>=2`：`dr²+dc² <= r²+r`（等价于 HALCON `HRLCircle`/`GenCircle`
    以半径 `r+0.5` 量化后的像素集合；并非 `dr²+dc² <= r²`）。
- `Margin`：`mirrored`（reflect-101）、`cyclic`、`continued`（边界钳位）。
- 尺寸校验与 HALCON `#1302` 一致：`W < 2r+1 || H < 2r+1` 抛
  `std::invalid_argument`。
- 取排序后的**上中位**（`n/2`）；byte/uint2/int2/real 输入，输出同类型。
  整数输出直接还原中值（**int2 负值不再 +0.5 后向零截断而抬 1**）。
- byte 性能路径：
  - `r=1`：AVX2 32 像素/块；square 3×3 用 19 组比较器，circle 5 点十字用
    7 组比较器。
  - `r=2`：AVX2 HALCON `IPBMedian5x5AVX2` 网络（32 像素/块、174 条
    `vpminub/vpmaxub`，见 `doc/MEDIAN_AVX2.md`）：square 直接取 25 点；
    circle 取 21 点（5×5 去掉 4 个角），4 个角用 2 个 `0x00` + 2 个
    `0xFF` 哨兵填充，使 25 值网络的第 13 个值等于 21 点中值。
  - `r>=3`：256 桶滑窗直方图 + 中值桶指针增量移动（HALCON `IPRank` 思路），
    O(窗口行数)/像素。
  - 边框不拷贝整图：首/末块（及可能的补齐块）构造 5×36 B 条带并按
    `Margin` 映射，中间块直接读源行；`W<32` 时写栈临时区再拷回 W 字节。
- 非 byte：逐像素 `nth_element` 参考路径（float 精确表示 16 位整数）。
- 探针 `apps/probe/probe_median_cases.cpp` 对 HALCON 20.11：
  接受规则 0 差异；132 组 byte mask/radius/size/margin、1188 组宽度扫描
  （W=3..70、r=1..3）、1024² 24 组（r=1..5 × 两种掩膜 × 三种 Margin）、
  int2/uint2 全部逐位一致。

验证：5×5 图中心单点 200，`circle/mirrored, Radius=1` → 全部 0。

## 2. laplace

`laplace(Image : ImageLaplace : ResultType, MaskSize, FilterMask)`

- `FilterMask=n_4`：核 `[[0,1,0],[1,-4,1],[0,1,0]]`；
  `n_8`：核 `[[0.5,0.5,0.5],[0.5,-4,0.5],[0.5,0.5,0.5]]`
  （HALCON 探针：中心 -400、邻域 50）。
- `ResultType=absolute` 输出 byte（`|lap|` 截断 0..255）；
  `signed` 输出 int2。
- `MaskSize=3` 与 HALCON 逐值一致；>3 时先用高斯平滑再 3×3 拉普拉斯
  （近似，未逐值对拍）。

验证（中心 100 的 5×5 冲激）：

| 参数 | 中心 | 4 邻域 |
|---|---:|---:|
| absolute n_4 | 255 | 100 |
| signed n_4 | -400 | 100 |
| signed n_8 | -400 | 50 |

## 3. diff_of_gauss

`diff_of_gauss(Image : DiffOfGauss : Sigma, SigFactor)`

- `G2 - G1`，`G1=gauss(Sigma)`、`G2=gauss(Sigma*SigFactor)`，reflect-101，
  输出 int2、四舍五入远离 0。
- **与 HALCON 的幅度尺度不同**：同一阶跃（Sigma=1, SigFactor=1.6）
  HALCON 输出 ±10，本实现输出 ±7（约 1/1.43）。符号已对齐。
  做阈值分割时需按比例调整阈值；后续可按 HALCON 的归一化因子校准。

验证：9×3 阶跃 0→100，`(1.0,1.6)` → 边缘两侧约 `+7/-7`。

## 4. edges_image

`edges_image(Image : ImaAmp, ImaDir : Filter, Alpha, NMS, Low, High)`

- 支持 `canny/deriche1/deriche2/lanser1/lanser2/shen/mshen/sobel/sobel_fast`；
  非 sobel 分支先做 Gaussian(`Alpha`) 平滑，再 3×3 Sobel（÷4）。
- `ImaAmp` 为 byte（幅值截断 0..255）；`ImaDir` 为 direction
  （角度映射到 16 位 `[0,2π)`）。
- `NMS=none`：不抑制、不滞后；`nms/inms/hvnms`：4 方向非极大抑制，
  再按 `Low/High` 做 8 邻域滞后。
- 与 HALCON 的 Canny/Deriche 精确幅值不保证逐值一致；`sobel_fast`
  目前按普通 sobel 处理。

验证：9×5 阶跃图 `canny, alpha=1, nms=none` 在边缘列产生非零幅值。

## 5. points_foerstner

`points_foerstner(Image : : SigmaGrad, SigmaInt, SigmaPoints,
ThreshInhom, ThreshShape, Smoothing, EliminateDoublets :
RowJunctions, ColumnJunctions, ..., RowArea, ColumnArea, ...)`

- 计算 Sobel 梯度 → 结构张量 `gxx/gyy/gxy` → Gaussian 平滑；
- 角点响应 `det/tr`，阈值 `ThreshShape * max`，3×3 非极大抑制；
- 输出交点与区域点（`FoerstnerResult` 的 4 个数组）。
- **像素级、简化版**：HALCON 对 20×20 方块给出 4 个亚像素角点
  `(4.658,4.658)`，本实现给出角点附近像素（通常 4 个）。
  `SigmaPoints`、`ThreshInhom`、`EliminateDoublets` 目前未使用。

验证：20×20 黑底白方块 → 至少 4 个交点。

## 6. 算子与测试

注册：`median_image`、`laplace`、`diff_of_gauss`、`edges_image`、
`points_foerstner`（图像输入）。

`vision_tests region` 的 `filterOps2Test()`：

```
PASS filter.median
PASS filter.median.circle.random
PASS filter.median.square.random
PASS filter.median.avx2.small
PASS filter.median.histogram
PASS filter.median.sizecheck
PASS filter.median.int2.negative
PASS filter.median.uint2
PASS filter.laplace
PASS filter.diff_of_gauss
PASS filter.edges_image
PASS filter.points_foerstner
```
