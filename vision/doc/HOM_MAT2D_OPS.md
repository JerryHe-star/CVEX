# Transformations/2D 批次（2026-12-19，18 个算子）

本批新增 18 个 2D 齐次变换（hom_mat2d）算子：

- 构造/组合：`hom_mat2d_identity`、`hom_mat2d_translate`、
  `hom_mat2d_translate_local`、`hom_mat2d_rotate`、
  `hom_mat2d_rotate_local`、`hom_mat2d_scale`、
  `hom_mat2d_scale_local`、`hom_mat2d_slant`、
  `hom_mat2d_slant_local`、`hom_mat2d_reflect`、
  `hom_mat2d_reflect_local`、`hom_mat2d_compose`
- 分析：`hom_mat2d_invert`、`hom_mat2d_transpose`、
  `hom_mat2d_determinant`、`hom_mat2d_to_affine_par`
- 点/像素变换：`affine_trans_point_2d`、`affine_trans_pixel`

实现：`src/common/hom_mat2d.h/.cpp`；ops 分类“变换”。

## 矩阵约定（HALCON 探针确认）

6 元组按 `[a, b, Tx, c, d, Ty]` 存储：

```
[ a b Tx ]
[ c d Ty ]
[ 0 0 1  ]
```

点坐标变换：

```
Qx = a*Px + b*Py + Tx
Qy = c*Px + d*Py + Ty
```

- `hom_mat2d_compose(Left, Right) = Left * Right`；
- global 版本变换矩阵左乘（`op * base`），local 版本右乘
  （`base * op`）；
- `hom_mat2d_rotate`/`scale`/`slant` 的 global 版本围绕给定点
  `(Px,Py)` 构造 `T(P)*op*T(-P)`；
- `hom_mat2d_slant(Theta,'x')` 的剪切矩阵为
  `[[cos,0],[sin,1]]`，`'y'` 为 `[[1,-sin],[0,cos]]`；
- `hom_mat2d_reflect(Px,Py,Qx,Qy)` 关于过两点的直线反射；
  `hom_mat2d_reflect_local(Px,Py)` 关于局部原点与 `(Px,Py)` 的轴反射；
- `hom_mat2d_transpose` 按 HALCON 行为返回完整 3x3 的 **9 元组**；
- `hom_mat2d_determinant` 为 3x3 行列式；
- `hom_mat2d_to_affine_par` 按
  `T * R(Phi) * Shear(Theta) * Scale(Sx,Sy)` 分解，返回
  `Sx,Sy,Phi,Theta,Tx,Ty`；反射时 `|Theta|>π/2`，本实现按 HALCON 把
  `Theta` 报告为 `-π`；
- `affine_trans_pixel` 先把像素坐标变为 `(row+0.5,column+0.5)`，变换后
  再减 0.5。

探针：

- `apps/probe/probe_hom_mat2d.cpp`（运算/矩阵约定）
- `apps/probe/probe_hom_mat2d_golden.cpp`（40 个 golden 调用）
- golden：`tests/data/halcon_hom_mat2d_golden.txt`

测试：

- 新增 `vision_tests transforms`（`tests/hom_mat2d_test.cpp`）：
  - 覆盖 18 个算子的矩阵结果、行列式、仿射参数分解、点/像素变换；
  - 退化反射轴异常；
  - 结果：**40 checks，0 failure**。
- `ctest -C Release`：**22/22**。
- `vision_ops selftest`：**282 个已注册算子全部 PASS**。

## 限制与未实现

- 本批 ops 使用 `InputKind::Image` 作为占位输入（框架尚无“无输入”类型），
  矩阵算子本身不使用图像；GUI/CLI 当前需要提供图像才能运行。
- 矩阵通过 6 个逗号分隔值输入/输出文本；`hom_mat2d_transpose` 的 9 元组
  结果可再次用于 transpose/determinant，但其他仿射算子只接受 6 元组。
- 未实现 `projective_trans_point_2d`/`projective_trans_pixel`、
  `hom_vector_to_proj_hom_mat2d`、`hom_mat3d_project`、
  `vector_*` 点对拟合系列、`serialize_*`/`deserialize_*`、
  `point_line_to_hom_mat2d`、`vector_field_to_hom_mat2d` 等。
- `hom_mat2d_to_affine_par` 对退化矩阵（Sx/Sy=0）未专门处理。
- 数值为 double 计算后输出约 12 位有效数字；golden 对比容差 1e-7（相对）。

## 当前统计

- 注册 282 / 有实现 282 / 未实现 1934；2D/应用相关 994。
