# hom_mat3d_project 批次（2026-12-19，1 个 2D 变换算子）

本批新增 1 个 Transformations / 2D Transformations 算子：

- `hom_mat3d_project`

实现：`src/common/hom_mat3d_project.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_hom_mat3d_project.cpp`  
golden：`tests/data/halcon_hom_mat3d_project_golden.txt`

### 数学定义（文档截图与 8 组探针一致）

输入为 12 元组 3×4 仿射 3D 矩阵 `H`（最后一行隐含
`[0,0,0,1]`），主点 `(PrincipalPointRow, PrincipalPointCol) = (r,c)`，
焦距 `f=Focus`。输出 3×3 射影矩阵 `HomMat2D`（9 元组，行优先）：

1. 4×4 矩阵 `H4` 追加最后一行 `[0,0,0,1]`；
2. `K = [[f,0,c],[0,f,r],[0,0,1]]`；
3. `T = [[1,0,0,-c],[0,1,0,-r],[0,0,1,0]]`；
4. `Q = K * T * H4`（3×4）；
5. `R = Q * [[1,0,0],[0,1,0],[0,0,f],[0,0,1]]`（3×3）；
6. `J = [[0,1,0],[1,0,0],[0,0,1]]`；
7. `P = J * R * J`，输出 `P` 的 9 个元素（行优先）。

注意结果**不归一化**为末元素 1；单位 3D 矩阵输入时输出为 `f*I`
（例如 `f=100` → `[100,0,0, 0,100,0, 0,0,100]`），这与 HALCON
探针一致，且作为齐次矩阵仍表示 2D 单位变换。

### 探针覆盖

- `id`：单位矩阵、`f=100` → `100*I`
- `id_pp`：单位矩阵、`pp=(100,200), f=50` → `50*I`
- `id_f1`：单位矩阵、`pp=(100,200), f=1` → `I`
- `tx10`：3D x 方向平移 10 → 2D 第二行平移 500（未归一化）
- `ty10`：3D y 方向平移 10 → 2D 第一行平移 500
- `tz10`：3D z 方向平移 10 → 透视缩放（分母 60）
- `s2`：x/y 缩放 2 → `[[200,0,0],[0,200,0],[0,0,100]]`
- `rot`：x/y 旋转 → 对应 2D 旋转矩阵

8 组结果逐值一致（测试容差 1e-8 相对误差）。

## Ops 参数

- `hom_mat3d`：12 个逗号分隔实数，默认单位矩阵
- `principal_point_row`、`principal_point_col`
- `focus`（默认 1；要求 >0）

输入图像不参与计算，但沿用 `InputKind::Image` 作为无对象输入算子的
承载方式；当前图像仅保证 `vision_ops` 的运行上下文有效。

## 测试

- 新增 `vision_tests hommat3dproject`
  （`tests/hom_mat3d_project_test.cpp`）：
  - 8 checks，0 failure。
- `ctest -C Release`：**64/64**。
- `vision_ops selftest`：**409 个已注册算子全部 PASS**。

## 限制与未实现

- 仅实现 `hom_mat3d_project`；`hom_mat3d_identity`、`hom_mat3d_rotate`
  等其余 3D Transformations 仍未实现。
- 未验证输入矩阵最后一行是否隐含为 `[0,0,0,1]` 之外的形式；
  HALCON 的 3×4 affine 接口本身不携带最后一行。
- 未单独探针负焦距/零焦距的错误行为；本实现要求 `focus>0`。
- 输出按 HALCON 原始齐次尺度（不归一化）；调用方若需要规范矩阵
  应自行按末元素缩放。

## 当前统计

- 注册 409 / 有实现 409 / 未实现 1807；2D/应用相关 867。
