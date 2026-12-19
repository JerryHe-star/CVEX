# zoom_image_size / rotate_image 批次（2026-12-19，2 个图像变换算子）

本批新增 2 个 Geometric Transformations 算子：

- `zoom_image_size`
- `rotate_image`

实现：`zoom_image_size` 位于 `src/filter/zoom_image.*`，
`rotate_image` 位于 `src/filter/image_rotate.*`。

## HALCON 探针

探针：`apps/probe/probe_image_transforms.cpp`
golden：`tests/data/halcon_image_transforms_golden.txt`

探针使用 4×4 byte 图（灰度 0..15），覆盖：

- `zoom_image_size`：4×4→8×8（三种支持的插值）、4×4→2×2 bilinear；
- `rotate_image`：90/180/270 的 nearest，45° 的 bilinear/constant。

### zoom_image_size

- 按目标 `Width/Height` 缩放；内部复用
  `zoom_image_factor` 的坐标映射和插值。
- 支持 `nearest_neighbor`、`bilinear`、`constant`。
- 探针：
  - 2 倍放大时三种插值输出逐值符合 HALCON；
  - 4×4→2×2 bilinear 与 HALCON 的 0.5 降采样特殊路径一致
    （取偶数行列）。
- 已知差异：非二进制比例（例如 4×4→7×5，scale=1.75/1.25）的
  bilinear/constant 在个别像素上与 HALCON 有 ±1 差异；这是复用
  `zoom_image_factor` 当前定点权重模型带来的已知限制，因此该尺寸
  未纳入回归 golden。

### rotate_image

- 角度处理：
  - 0/90/180/270（模 360）走整数像素精确重排，90/270 交换宽高；
  - 其他角度绕图像中心 `((w-1)/2, (h-1)/2)` 旋转，输出尺寸不变。
- 一般角度的实现：
  - 对输出像素中心逆旋转得到源坐标；
  - 输出域限制为旋转后输入矩形与输出矩形的交集，域外输出 0；
  - `nearest_neighbor` 使用最近邻；`bilinear`/`constant` 使用双线性
    插值，四邻居越出输入图像时按 0 计。
- 探针：
  - 90/180/270 的 nearest 逐值一致；
  - 45° 的 bilinear 与 constant 逐值一致。
- 限制：45° nearest 在逆坐标恰为半像素的像素上，探针与实现有
  2/16 像素的取整差异（HALCON 的具体 tie-breaking 未完全复刻）；
  当前测试未包含 45° nearest golden。

## Ops 参数

- `zoom_image_size`：`width`、`height`、
  `interpolation=nearest_neighbor|bilinear|constant`。
- `rotate_image`：`phi`（角度）、
  `interpolation=nearest_neighbor|bilinear|constant`。

## 测试

- 新增 `vision_tests imgtransforms`（`tests/image_transforms_test.cpp`）：
  - zoom：8×8 三种插值 + 2×2 bilinear，共 4 组；
  - rotate：90/180/270 nearest + 45° bilinear/constant，共 5 组；
  - 结果：**9 checks，0 failure**。
- `ctest -C Release`：**45/45**。
- `vision_ops selftest`：**381 个已注册算子全部 PASS**。

## 限制与未实现

- `zoom_image_size` 继承 `zoom_image_factor` 的定点精度限制：非二进制
  缩放比例下 bilinear/constant 可能出现 ±1 灰度差；未实现
  `bicubic`、`weighted` 插值。
- `rotate_image` 未实现 `bicubic`、`weighted`；`nearest_neighbor`
  在半像素边界上的取整与 HALCON 存在已知 tie 差异；负角度/超过
  360° 以及非整数角度只做了基本归一化，未逐一探针。
- 更大图像、非方形图像的 90/270 尺寸交换按文档实现，未专门探针。
- 其余 Geometric Transformations 算子仍未实现：`affine_trans_image`、
  `affine_trans_image_size`、`map_image`、`polar_trans_image_ext/inv`、
  `projective_trans_image*`、`serialize_hom_mat2d` 等。

## 当前统计

- 注册 381 / 有实现 381 / 未实现 1835；2D/应用相关 895。
