# projective_trans_image / projective_trans_image_size 批次（2026-12-19，2 个图像投影变换算子）

本批新增 2 个 Filters / Geometric Transformations 算子：

- `projective_trans_image`
- `projective_trans_image_size`

实现：`src/filter/projective_image.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_projective_image.cpp`  
golden：`tests/data/halcon_projective_image_golden.txt`

探针使用 4×4 byte 图像（灰度 0..15），矩阵为 9 元组
`[h00,h01,h02,h10,h11,h12,h20,h21,h22]`，坐标对应
`x=Row, y=Column`：
`x' = (h00*x+h01*y+h02)/(h20*x+h21*y+h22)`、
`y' = (h10*x+h11*y+h12)/(h20*x+h21*y+h22)`。

### 坐标映射

- 对输出像素中心 `(r+0.5, c+0.5, 1)` 应用矩阵逆；
- 齐次除法后减 0.5，得到源像素索引坐标 `(sr, sc)`；
- 矩阵奇异或齐次值为 0 的输出像素为 0。

### 插值/域行为

- `nearest_neighbor`：
  - 源坐标域为
    `sr ∈ [-0.5, h-0.5)`、`sc ∈ [-0.5, w-0.5)`；
  - 最近邻索引按 `ceil(sr-0.5)`/`ceil(sc-0.5)` 取整
    （半像素时向下取整），并裁剪到图像范围。
- `bilinear`：
  - 源坐标域为 `sr ∈ [0, h-1]`、`sc ∈ [0, w-1]`
    （与最近邻不同，边界外直接为 0）；
  - 四邻点用 clamp 方式取像素；
  - 整数输出按 `ceil(v-0.5)` 取整（半值向下），再裁剪到类型范围。
  - 这一域/取整差异由 scale2、warp_row、warp_off 的 bilinear/nearest
    探针直接区分；`warp_row` 中恰好出现 `7.5`/`11.500000000000002`
    的半值情况也逐值一致。
- 仅支持 `TransformDomain=false`；`true` 会抛错（本库暂未支持
  图像 domain 的投影变换）。
- `AdaptImageSize=true`：对输入域边角
  `x(row) ∈ [-0.5,h-0.5]`、`y(col) ∈ [-0.5,w-0.5]` 做正向投影，
  输出高=`floor(max row')+1`、宽=`floor(max col')+1`
  （负坐标侧按原左侧裁剪，最小为 1）。
- `projective_trans_image_size`：映射、插值、域规则相同，输出尺寸由
  `Width/Height` 显式给定。

### 探针覆盖

- 矩阵：identity、行平移 1、列平移 1、scale2、`warp_row`
  （`h20=0.1`）、`warp_off`（`h01=0.1,h21=0.05`）；
- 每种矩阵 × nearest/bilinear × AdaptImageSize false/true 共 24 组；
- `projective_trans_image_size`：id 5×4、row1 5×4、scale2 8×8、
  scale2 6×6 × nearest/bilinear 共 8 组；
- 合计 32 组，全部逐值一致。

## Ops 参数

- `projective_trans_image`：
  - `matrix`（9 元组，默认 identity）
  - `interpolation=nearest_neighbor|bilinear`
  - `adapt_image_size`
  - `transform_domain`（仅支持 false）
- `projective_trans_image_size`：
  - `matrix`、`interpolation`、`width`、`height`、`transform_domain`

## 测试

- 新增 `vision_tests projectiveimage`
  （`tests/projective_image_test.cpp`）：
  - 32 checks，0 failure。
- `ctest -C Release`：**54/54**。
- `vision_ops selftest`：**390 个已注册算子全部 PASS**。

## 限制与未实现

- `TransformDomain=true` 未实现（图像 domain 投影变换）。
- 插值仅支持 `nearest_neighbor`/`bilinear`；探针只覆盖 byte 图，
  `uint2`/`real` 输出类型未逐类型探针。
- `AdaptImageSize` 公式按四角正向投影 + `floor(max)+1` 实现；极值出现
  在边内部（分母变号等）或投影到负无穷的奇异情形未探针。
- 未实现 `projective_trans_image` 的 domain（`TransformDomain=true`）
  和 `projective_trans_image_size` 的 domain 版本。

## 当前统计

- 注册 390 / 有实现 390 / 未实现 1826；2D/应用相关 886。
