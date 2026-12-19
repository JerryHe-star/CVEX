# vector_* 变换矩阵批次（2026-12-19，4 个算子）

本批新增 4 个 Transformations/2D 算子：

- `vector_angle_to_rigid`
- `vector_to_rigid`
- `vector_to_similarity`
- `vector_to_hom_mat2d`

实现：`src/common/vector_transforms.h/.cpp`；分类“变换”。

## 矩阵约定

- 输出为 HALCON 6 元组 `[a,b,Tx,c,d,Ty]`，映射：
  `q_x = a*p_x + b*p_y + Tx`，`q_y = c*p_x + d*p_y + Ty`。
- `vector_angle_to_rigid` 的 `Row/Column` 在矩阵中对应
  `p_x=Row, p_y=Column`（由平移与旋转探针确认）。
- `vector_to_*` 的 `Px/Py` 直接作为矩阵的 `p_x/p_y`。

## HALCON 探针

探针：`apps/probe/probe_vector_transforms.cpp`
golden：`tests/data/halcon_vector_transforms_golden.txt`

探针覆盖恒等、平移、旋转 90°、一般旋转、2/3 点刚体、相似变换、
3/5 点仿射，以及一个 `vector_to_aniso` 参照（未实现）。

### vector_angle_to_rigid

- 旋转角为 `Angle2-Angle1`：
  `R = [[cos,-sin],[sin,cos]]`。
- 平移 `t = p2 - R*p1`。
- 探针：
  - 平移 `Row2=10, Column2=20` → `[1,0,10,0,1,20]`；
  - 旋转 90° → `[0,-1,0,1,0,0]`；
  - 一般 `(1,2,0.3)->(4,5,0.8)` → `[0.877582562,-0.479425539,4.08126852,0.479425539,0.877582562,2.76540934]`。

### vector_to_rigid

- 先求质心，再求旋转：
  `a = Σ(px' qx' + py' qy')`，`b = Σ(px' qy' - py' qx')`，
  `θ = atan2(b,a)`；
  `R = [[cos,-sin],[sin,cos]]`，`t = Qbar - R*Pbar`。
- 不支持镜像（探针只确认了旋转+平移）。
- 探针 3 点结果：
  `[-0.152057184254,-0.988371697651,1.38014296063,0.988371697651,-0.152057184254,3.3878951622]`。

### vector_to_similarity

- 旋转部分同 rigid。
- 均匀缩放采用最小二乘解：
  `s = (a*cosθ + b*sinθ) / Σ|p0|²`。
- 矩阵为 `s*R`，`t = Qbar - s*R*Pbar`。
- 探针 3 点结果：
  `[-0.5,-3.25,2.25,3.25,-0.5,2.75]`；
  scale 2 用例结果：
  `[2,0,1,0,2,2]`。

### vector_to_hom_mat2d

- 对至少 3 个点对应求 6 个仿射参数的普通最小二乘解
  （分别解 x/y 两个 3×3 正规方程）。
- 探针：
  - 3 点 → `[2,-2,3,2,-5,4]`；
  - 5 点超定 `x'=2x+y+3, y'=4x-5y+6` → `[2,1,3,4,-5,6]`。

## Ops 参数

- 输入类型默认 `Image`（与 hom_mat2d 族一致，本身不需要图像）。
- `vector_angle_to_rigid`：`row1`、`column1`、`angle1`、
  `row2`、`column2`、`angle2`。
- `vector_to_rigid` / `vector_to_similarity` / `vector_to_hom_mat2d`：
  `px`、`py`、`qx`、`qy`，逗号分隔的等长列表。
- 输出文本：`hom_mat2d = [a,b,Tx,c,d,Ty]`。

## 测试

- 新增 `vision_tests vectortrans`（`tests/vector_transforms_test.cpp`）：
  - 4 组 vector_angle、3 组 rigid、2 组 similarity、2 组 affine；
  - 结果：**11 checks，0 failure**。
- `ctest -C Release`：**42/42**。
- `vision_ops selftest`：**374 个已注册算子全部 PASS**。

## 限制与未实现

- 未实现 `vector_to_aniso`（各向异性相似变换），也未实现
  `vector_to_proj_hom_mat2d`、`vector_to_proj_hom_mat2d_distortion`、
  `vector_to_hom_mat2d` 之外的投影/向量场变换。
- 刚体/相似变换对镜像对应、共线点、退化点集的 HALCON 具体做法
  未探针；当前对退化源点抛异常，仿射最小二乘对奇异点抛异常。
- 仅用少数 2/3/5 点用例验证；更大规模噪声输入、数值病态情形的
  逐位一致性未系统对拍。
- `vector_to_similarity` 的缩放采用最小二乘闭式解；探针值与实现
  一致，但 HALCON 内部算法细节未从文档确认。

## 当前统计

- 注册 374 / 有实现 374 / 未实现 1842；2D/应用相关 902。
