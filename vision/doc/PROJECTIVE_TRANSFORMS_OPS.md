# 投影变换批次（2026-12-19，3 个算子）

本批新增 3 个 Transformations/2D 算子：

- `vector_to_proj_hom_mat2d`
- `projective_trans_point_2d`
- `projective_trans_pixel`

实现：`src/common/projective_transforms.h/.cpp`；分类“变换”。

## 矩阵约定

- 投影矩阵为 9 元组 `[h0,h1,h2,h3,h4,h5,h6,h7,h8]`，
  按行优先存储：
  ```
  [h0 h1 h2]
  [h3 h4 h5]
  [h6 h7 h8]
  ```
- 输入坐标 `x=Row, y=Column, w`；输出：
  - `qx = h0*x + h1*y + h2*w`
  - `qy = h3*x + h4*y + h5*w`
  - `qw = h6*x + h7*y + h8*w`
- `projective_trans_point_2d` 返回未除 `qw` 的齐次坐标；
  `projective_trans_pixel` 在输入各自加 0.5、输出各自减 0.5。

## HALCON 探针确认的语义

探针：

- `apps/probe/probe_projective.cpp`
- `apps/probe/probe_proj_sign.cpp`

golden：`tests/data/halcon_projective_golden.txt`

### vector_to_proj_hom_mat2d

- 至少 4 对点对应；8 个独立约束由 SVD/齐次 DLT 求解。
- `Method='dlt'`：
  - 直接对原始点构建 DLT 矩阵，取最小奇异向量；
  - 输出矩阵按 Frobenius 范数归一化为 1；
  - 符号选择使 `h8 >= 0`。
  - 探针 H1/H2/H3/H4/H5 均匹配（H2/H4 等验证了符号选择）。
- `Method='normalized_dlt'`：
  - 对两组点分别做 Hartley 标准化：
    平移质心、缩放使平均到质心距离为 `sqrt(2)`；
  - 在标准化坐标上求解 DLT，再反标准化；
  - 不做 Frobenius 归一化；符号选择使 `h8 <= 0`。
  - 探针 H1 输出
    `[-0.566291147,-0.113258229,-0.566291147,-0.0283145574,-0.566291147,-0.169887344,-0.000566291147,-0.00113258229,-0.566291147]`，
    与按标准化/反标准化计算的 H（约 true H 的 0.566291 倍）一致。
- 探针使用了 5 组 4 点精确对应，分别覆盖 h8 正/负、无投影项、
  整体负号、整体缩放等情况。
- `Method='gold_standard'` 未实现；ops 仅提供 `dlt` /
  `normalized_dlt`。

### projective_trans_point_2d

对每个输入齐次点直接做矩阵乘法，不除以 `qw`：

- 探针矩阵 H1、输入 `(x,y,w)=(1,2,1)` 时输出
  `Qx=2.4, Qy=2.35, Qw=1.005`；
- 全部 3 个点的 Qx/Qy/Qw 与 golden 逐值对齐。

### projective_trans_pixel

- 输入 `(Row,Col)` 先加 0.5，进行投影，再各减 0.5。
- 探针 H1、`(Row,Col)=(1,2)`：
  `RowTrans=2.48062593145, ColTrans=2.3564331843`；
  `(2,3)` 时输出同样逐值对齐。

## Ops 参数

- `vector_to_proj_hom_mat2d`：
  - `px`、`py`、`qx`、`qy`：逗号分隔等长列表；
  - `method`：`normalized_dlt` / `dlt`，默认 `normalized_dlt`。
- `projective_trans_point_2d`：`matrix`（9 元组），`px`、`py`、`pw`
  逗号分隔列表。
- `projective_trans_pixel`：`matrix`（9 元组），`row`、`col`
  逗号分隔列表。
- 输出文本为矩阵 9 元组或 `qx/qy/qw`、`row_trans/col_trans` 列表。

## 测试

- 新增 `vision_tests projective`（`tests/projective_transforms_test.cpp`）：
  - 5 组投影 × 2 种 Method 的矩阵；
  - 3 个齐次点、2 个像素的投影；
  - 结果：**15 checks，0 failure**。
- `ctest -C Release`：**43/43**。
- `vision_ops selftest`：**377 个已注册算子全部 PASS**。

## 限制与未实现

- 未实现 `vector_to_proj_hom_mat2d` 的 `gold_standard` 方法，也未实现
  协方差输入/输出的不确定性传播；ops 接口不暴露协方差参数。
- 未实现 `hom_vector_to_proj_hom_mat2d`、`projective_trans_image*`、
  `projective_trans_contour_xld` 之外的图像/轮廓投影扩展。
- 仅在 4 点精确对应下探针了 DLT 归一化/符号约定；超定（>4 点）、
  共线点、`h8=0`、退化点集等情形未逐项对拍。
- 探针 H1-H5 覆盖了正负 h8 和整体缩放；算法在更大点集下的数值
  稳定性未系统测试。

## 当前统计

- 注册 377 / 有实现 377 / 未实现 1839；2D/应用相关 899。
