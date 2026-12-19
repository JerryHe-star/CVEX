# gray_*_shape 批次（2026-12-19，4 个灰度形状形态学算子）

本批新增 4 个 Morphology/Gray Values 算子：

- `gray_erosion_shape`
- `gray_dilation_shape`
- `gray_opening_shape`
- `gray_closing_shape`

实现：`src/morphology/gray_morphology.h/.cpp`（新增
`makeShapeSe` 与四个算子入口，复用现有灰度形态学内核）。

## HALCON 探针确认的语义

探针：`apps/probe/probe_gray_shape_ops.cpp`  
golden：`tests/data/halcon_gray_shape_ops_golden.txt`

- 形状结构元为平坦结构元（offset=0），支持
  `rectangle` / `rhombus` / `octagon`；
- 整数 `MaskHeight`/`MaskWidth` 为偶数时改为下一个更大的奇数
  （例如 4→5）；
- 文档规定 `rhombus`/`octagon` 时高宽必须相等；
- 探针用 7×7 byte 图像（`(r*37+c*17+50)%200+10`）测试：
  - `rectangle`：MaskWidth=7、MaskHeight=5（完整 7×5 矩形）；
  - `rhombus` 5×5：`|dr|+|dc| <= 2`；
  - `octagon` 5×5：方框内 `|dr|+|dc| <= 3`（切角八边形）；
- 4 个算子 × 3 种形状 = 12 组，每组 7×7=49 个输出值全部与
  HALCON 一致；
- 边界镜像由现有灰度形态学内核（reflect-101）处理；
- 实现中 `makeShapeSe` 构造 `GraySe`（值为0、domain 为形状、
  锚点 `(height/2,width/2)`），然后调用现有
  `grayErosion`/`grayDilation`/`grayOpening`/`grayClosing`。

## Ops 参数

四个算子共同参数：

- `mask_height`（默认11）
- `mask_width`（默认11）
- `mask_shape`：`octagon/rectangle/rhombus`（默认octagon）

输入为 `InputKind::Image`；输出为处理后的图像。

## 测试

- 新增 `vision_tests grayshapeops`
  （`tests/gray_shape_ops_test.cpp`）：
  - 12 checks，0 failure。
- `ctest -C Release`：**91/91**。
- `vision_ops selftest`：**445 个已注册算子全部 PASS**。

## 限制与未实现

- 仅实现整数 MaskHeight/MaskWidth；文档中“至少一个参数为 float
  时在相邻奇尺寸之间插值”的行为未实现。
- 仅探针 byte 图像、3 种形状、7×5/5×5 尺寸；uint2/real、更多
  尺寸/长宽组合未逐项验证。
- `rhombus`/`octagon` 高宽不等时本实现抛错；HALCON 的具体报错/
  行为未逐项探针。
- 八边形公式由 5×5/7×7 掩膜探针归纳，未对所有尺寸验证；
  `rectangle` 复用现有灰度形态学通用路径。
- 未实现其它 MaskShape（如 `gen_struct_elements` 的更多形状）及
  浮点掩膜尺寸插值。

## 当前统计

- 注册 445 / 有实现 445 / 未实现 1771；2D/应用相关 831。
