# affine_trans_image / affine_trans_image_size 批次（2026-12-19，2 个图像变换算子）

本批新增 2 个 Geometric Transformations 算子：

- `affine_trans_image`
- `affine_trans_image_size`

实现：`src/filter/affine_image.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_affine_image.cpp`  
golden：`tests/data/halcon_affine_image_golden.txt`

探针使用 4×4 byte 图（灰度 0..15），矩阵采用 HALCON 6 元组
`[a,b,Tx,c,d,Ty]`，坐标 `x=Row, y=Column`：
`q_row=a*r+b*c+Tx`、`q_col=c*r+d*c+Ty`。

- 恒等矩阵、行平移、列平移、半像素平移、2 倍缩放、绕原点
  90° 旋转，AdaptImageSize=false/true，以及
  `affine_trans_image_size` 的显式尺寸用例。
- 坐标映射：
  - 对输出像素中心 `(r+0.5, c+0.5)` 应用逆矩阵；
  - 再减 0.5 得到源像素索引坐标 `(sr,sc)`；
  - 源域为 `sr ∈ [-0.5, h-0.5)`、`sc ∈ [-0.5, w-0.5)`
    （下界包含、上界不包含；由半像素平移探针确认）；
  - 域外输出 0。
- 插值：
  - `nearest_neighbor`：`floor(source + 0.5)`；
  - `bilinear` 与 `constant`：双线性，像素索引 clamp 到图像范围；
  - byte 输出用 `floor(v+0.5)` 后裁剪。
- AdaptImageSize：
  - 输入域边角 `[-0.5,h-0.5] × [-0.5,w-0.5]` 做正向变换；
  - 宽度=`floor(max transformed column)+1`，
    高度=`floor(max transformed row)+1`；
  - 左/上侧按原坐标裁掉，右/下侧扩展。
  - 探针：行平移 1 → 4×5（顶部空行）；列平移 1 → 5×4；
    半像素行平移 → 4×5；2 倍缩放 → 8×8。
- `affine_trans_image_size`：
  - 使用显式 `Width/Height`，映射与域规则同上；
  - 探针：恒等 5×4 多出的列为 0；行平移后 5×4；缩放 2 倍后
    6×6 为 8×8 输出的左上区域。
- 探针覆盖 25 组输出，包含 adapt=false/true、最近邻/双线性、
  平移/缩放/半像素/90° 旋转，全部逐值对齐。

## Ops 参数

- `affine_trans_image`：`matrix`（6 元组）、
  `interpolation=nearest_neighbor|bilinear|constant`、
  `adapt_image_size`。
- `affine_trans_image_size`：`matrix`、`interpolation`、`width`、
  `height`。

## 测试

- 新增 `vision_tests affineimage`（`tests/affine_image_test.cpp`）：
  - `affine_trans_image` 15 组 + `affine_trans_image_size` 10 组；
  - 结果：**25 checks，0 failure**。
- `ctest -C Release`：**46/46**。
- `vision_ops selftest`：**383 个已注册算子全部 PASS**。

## 限制与未实现

- 仅支持 `nearest_neighbor`、`bilinear`、`constant`；
  `bicubic`、`weighted` 未实现。
- `constant` 在缩小（scale<1）时 HALCON 使用的抗锯齿均值滤波未实现，
  当前按 bilinear 处理；探针只覆盖 scale≥1 的 constant。
- `AdaptImageSize` 的公式由平移/缩放/半像素探针确认；绕原点 90°
  旋转等导致负坐标/极小目标尺寸时 HALCON 可能报 #3121，本实现
  不会复刻该错误，而是返回按公式得到的图像。
- 仅用 byte 图像验证；int2/uint2/real 的舍入/裁剪未逐类型探针。
- `affine_trans_image` 的域边界采用上界不包含的半开区间；该细节
  来自半像素平移探针，未在其他矩阵上系统验证。

## 当前统计

- 注册 383 / 有实现 383 / 未实现 1833；2D/应用相关 893。
