# Filters/Enhancement + 固定核边缘 + mirror（2026-12-19，8 个算子）

本批新增 8 个完全未实现的 HALCON 算子：

- Filters/Enhancement：`scale_image_max`、`equ_histo_image`、`emphasize`、`illuminate`
- 图像镜像：`mirror_image`
- Filters/Edges（固定 3×3 核）：`prewitt_amp`、`kirsch_amp`、`roberts`

实现：

- `src/filter/image_enhancement.h/.cpp`
- `src/filter/fixed_edge_filters.h/.cpp`
- 注册到 `vision_ops`/GUI：增强类进“滤波器”，边缘类进“边缘”，`mirror_image` 进“图像”。

## 语义与类型（HALCON 20.11 probe 逐值确认）

### scale_image_max

- 支持 byte/int2/uint2/int4/real，输出 **byte**；int1 报错（探针一致）。
- `g' = round((g - min) * 255 / (max - min))`，半值向 +∞ 取整，裁剪 [0,255]。
- 常量图（min==max）输出全部 **128**（探针确认）。
- byte/real 与探针一致；int2/uint2/int4 因 HALCON 类型相关的整数定点/舍入路径，
  个别像素最多相差 1。

### equ_histo_image

- 仅 byte/uint2；输出同类型。
- 公式：`f(g) = round(cdf(g) * maxVal / N)`，`cdf(g)` 包含当前亮度；
  byte `maxVal=255`，uint2 `maxVal=65535`（16 位显著位；本库不存在图像显著位
  元数据，统一按 16 位处理）。
- 探针图像 64 点全部逐值一致。

### emphasize

- byte/int2/uint2；先按 `mean_image` 语义（镜像 reflect-101 边界，偶数 mask
  尺寸按 +1）得到整数低通 `mean`；`res = orig + round((orig-mean)*Factor)`，
  按类型范围裁剪。
- 3×3/Factor=1.5 探针对 byte/int2/uint2 逐值一致。

### illuminate

- byte/int2/uint2；`mean` 同 `mean_image`。
- `val` 的实测结论（与文档字面“median”不同）：
  - byte：**128**（常量图 50→93、100→115、110→120 可验证；127 会给出 119）；
  - int2/uint2：**全图灰度均值，四舍五入取整**（文档写 median，但 8×8 探针
    均值 108.125、中位数 94，实测输出对应 val≈108；另用 median≠mean 的图像
    再次确认 val=mean）。
- `res = orig + round((val-mean)*Factor)`，裁剪。
- HALCON 对 0.55 的乘法使用内部定点/浮点路径，本实现 double + round-half-up，
  探针范围内最多相差 1。

### mirror_image

- 支持 byte/int2/uint2/int4/real；int1 报错。
- `row`：上下翻转；`column`：左右翻转；`diagonal`：沿主对角线转置
  （非方阵交换宽高）；输出同类型。

### prewitt_amp / kirsch_amp / roberts

- 输入仅支持 byte/int2/uint2（int1/int4/real 报错）；输出同类型。
- 边界为 reflect-101（镜像且不重复边缘像素）。
- `prewitt_amp`：A=[[1,1,1],[0,0,0],[-1,-1,-1]]，B=[[1,0,-1],[1,0,-1],[1,0,-1]]；
  输出 `floor(max(|A|,|B|)/2)`，按类型范围裁剪。
- `kirsch_amp`：8 个 Kirsch 3×3 掩膜（HALCON 手册排列），
  输出 `floor(max|response|/2)`，裁剪。
- `roberts`：FilterType ∈ `roberts_max`/`gradient_max`/`gradient_sum`；
  结果存于 2×2 块的 D 像素（`max(|A-D|,|B-C|)` 等），裁剪。
- 这三类算子的探针（byte/int2/uint2 × 8×8 含冲激/边缘图）**全部逐值一致**。

## 探针与测试

- `apps/probe/probe_enhance_ops.cpp`：8×8 结构图 × 6 类型 × 8 个算子；
  `probe_enhance_const.cpp` 验证常量图、illuminate 的 val 与 scale_image_max
  的常量行为；`probe_edge_ops.cpp`：8×8 结构图 × 6 类型 × 固定核边缘。
- Golden：
  - `tests/data/enhance_ops_golden.txt`：28 条（每条 64 值）；
  - `tests/data/edge_ops_golden.txt`：15 条（每条 64 值）。
- 测试 `vision_tests enhance`：
  - 43 golden rows，57 checks，0 failure；
  - scale_image_max/illuminate 允许整数 ±1（探针范围的已知差异），其余逐值精确；
  - 额外检查类型约束、常量图、非方阵 diagonal 转置。
- `ctest -C Release`：**13/13**。
- `vision_ops selftest`：**186 个已注册算子全部 PASS**。

## 尚未纳入本批的内容

- Direction 版边缘算子（`prewitt_dir`、`kirsch_dir`、`frei_dir`、`sobel_dir`）与
  `frei_amp`、`robinson_amp`：探针显示其边界/幅度归一化细节需进一步确认
  （Frei/Robinson 与 mirror-101 边界仍有差异），暂不注册。
- `highpass_image`：公式已基本确认（orig - mean + offset，byte 128 /
  uint2 32767），但 Width/Height 参数顺序和非对称 mask 还需专门探针，下一批处理。
- Direction 图像类型在 `vision_ops` 输出中的类型标记仍未保留（当前仅以
  CV_8U 平面呈现）。

## 当前统计

- 注册 186 / 有实现 186 / 未实现 2030；2D/应用相关 1090。
