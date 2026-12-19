# 灰度共生矩阵批次（2026-12-19，3 个算子）

本批新增 3 个 Image/Features（纹理）算子：

- `gen_cooc_matrix`
- `cooc_feature_image`
- `cooc_feature_matrix`

实现：`src/filter/cooc.h/.cpp`；分类“纹理”。

## HALCON 探针确认的语义

探针：`apps/probe/probe_cooc.cpp`
golden：`tests/data/halcon_cooc_golden.txt`（26 条）

探针使用 byte 图像、LdGray=2（矩阵 4×4）以及多组方向/量化/多区域用例。

### gen_cooc_matrix

- `LdGray` 是**位深**，输出矩阵尺寸为 `2^LdGray × 2^LdGray`；
  LdGray=2 时矩阵为 4×4。
- 灰度量化取 byte 的高 LdGray 位：
  `class = gray >> (8 - LdGray)`。
  探针：`63→0, 64→1, 127→1, 128→2, 191→2, 192→3, 255→3`。
- 方向偏移（row, col）：
  - `0` → `(0,+1)`（水平向右）
  - `45` → `(+1,-1)`（下左）
  - `90` → `(+1,0)`（垂直向下）
  - `135` → `(+1,+1)`（下右）
- 对每个**位于区域内的像素**，检查图像中对应方向的邻居；
  **邻居不要求仍在区域内，只需仍在图像内**。
  该行为由双区域探针确认：区域的右边界像素仍会与区域外但仍在图像内的
  像素形成共生对。
- 每对 `(a,b)` 同时累加到 `M[a,b]` 与 `M[b,a]`，最终矩阵总和为 1
  （除以 2×有效对数）。
- 每个输入区域输出一张 real 矩阵图像；两个区域时 `CountObj(Matrix)=2`。
- 探针示例（4×4 渐变图，LdGray=2）：
  - 方向 0/45/135：`(0,1),(1,0),(1,2),(2,1),(2,3),(3,2)` 各 1/6；
  - 方向 90：对角线 `(0,0),(1,1),(2,2),(3,3)` 各 1/4。

### cooc_feature_image

- 在一个区域上生成指定方向的共生矩阵（或 `Direction='mean'`
  时四个方向各生成一次后**对四个特征分别取平均**）。
- 输出长度等于输入区域数；每区域输出
  `Energy, Correlation, Homogeneity, Contrast`。
- 公式为标准 GLCM 公式：
  - `Energy = Σ P(i,j)²`
  - `Correlation = cov(i,j) / sqrt(var(i)var(j))`；方差为 0 时探针
    返回 0（常数图：`E=1, Corr=0, Hom=1, Contrast=0`）
  - `Homogeneity = Σ P(i,j)/(1+|i-j|)`
  - `Contrast = Σ (i-j)² P(i,j)`
- 探针示例（4×4 渐变图）：
  - 方向 0：`[0.166666677, 0.454545455, 0.500000015, 1.00000003]`
  - 方向 90：`[0.25, 1, 1, 0]`
  - `mean`：`[0.187500007, 0.590909091, 0.625000011, 0.750000022]`。
- 双区域探针确认：输出按区域顺序，且相邻像素跨出区域边界仍计入。

### cooc_feature_matrix

- 输入单张 real 共生矩阵（当前图像），计算与 `cooc_feature_image`
  相同的四个特征。
- 探针中与 `cooc_feature_image` 的对应方向结果一致，包括常矩阵和
  双矩阵逐张计算。

## Ops 参数

- `gen_cooc_matrix`：输入 `Regions`；参数 `LdGray`（默认 6）、
  `Direction`（0/45/90/135）；输出矩阵图像数组。
- `cooc_feature_image`：输入 `Regions`；参数 `LdGray`（默认 6）、
  `Direction`（0/45/90/135/mean）；输出每区域四特征文本。
- `cooc_feature_matrix`：输入 `Image`（当前矩阵图像）；输出四特征文本。

## 测试

- 新增 `vision_tests cooc`（`tests/cooc_test.cpp`）：**31 checks，0 failure**；
  - 覆盖 4 个方向的渐变图矩阵、4 个方向的 2×2 矩阵、7 组量化、
    常数图、双区域矩阵/特征及 `mean` 特征。
- `ctest -C Release`：**39/39**。
- `vision_ops selftest`：**365 个已注册算子全部 PASS**。

## 限制与未实现

- 仅支持 byte 图像（与 HALCON 文档一致）；非 byte 会抛异常。
- `cooc_feature_matrix` 的 ops 接口只接受单张矩阵图像，不支持
  HALCON 的矩阵数组批量输入。
- 空区域、无有效邻居的矩阵行为未探针；实现返回全零矩阵。
- `gen_cooc_matrix` 方向仅支持文档列出的 0/45/90/135；
  `cooc_feature_image` 支持 `mean`。
- 本批未实现其余纹理/共生相关算子：
  `cooc_feature_image`/`cooc_feature_matrix` 之外的其他纹理特征，
  以及 Gabor、Laws 纹理滤波等。

## 当前统计

- 注册 365 / 有实现 365 / 未实现 1851；2D/应用相关 911。
