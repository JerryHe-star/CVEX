# paint_gray / overpaint_gray 批次（2026-12-19，2 个图像绘制算子）

本批新增 2 个 Image/Manipulation 算子：

- `paint_gray`
- `overpaint_gray`

实现：`src/filter/image_paint.h/.cpp`（`paintGray` 函数）。

## HALCON 探针确认的语义

探针：`apps/probe/probe_paint_gray.cpp`  
golden：`tests/data/halcon_paint_gray_golden.txt`

- `paint_gray(ImageSource, ImageDestination) -> MixedImage`：只把
  ImageSource 的 **domain** 内的灰度值复制到 ImageDestination 中，
  返回新图像；
- `overpaint_gray(ImageDestination, ImageSource)`：把 ImageSource
  domain 内的灰度值原地覆盖到 ImageDestination；像素结果与
  paint_gray 相同；
- 探针：5×5 source 值100..124、destination 值10..34，source domain
  为矩形 `(1,1)-(3,3)`；
  - 输出内部 3×3 为 source 灰度 106..118，其余保持 destination
    灰度10..34；
  - paint_gray 与 overpaint_gray 的5×5结果一致；
- 实现：`paintGray(source, destination, sourceDomain)` 返回
  destination 的副本，并只在 sourceDomain 内复制 source 像素；
  两个算子共享该功能（overpaint 的原地修改语义由调用方在 Ops 层
  以输出图像等价体现）。

## Ops 参数

- `second_file`：ImageSource 图像路径；空 = 当前图像

输入为 `InputKind::ImageAndRegion`：当前图像作为 ImageDestination，
当前 Region 作为 ImageSource 的 domain，`second_file` 作为
ImageSource。输出混合图像。

## 测试

- 新增 `vision_tests paintgray`
  （`tests/paint_gray_test.cpp`）：
  - 2 checks，0 failure。
- `ctest -C Release`：**99/99**。
- `vision_ops selftest`：**454 个已注册算子全部 PASS**。

## 限制与未实现

- Ops 层 ImageSource 只能通过文件或复用当前图像提供；ImageSource
  的 domain 用当前 Region 表示；不能同时传两个独立 domain。
- 实现要求 source/destination 尺寸和类型相同；不同尺寸/类型时抛错，
  HALCON 行为未单独探针。
- 库内支持 Byte/Int1/Int2/UInt2/Int4/Float；仅 byte 探针。
- 未实现 complex/vector_field 等其它像素类型及多通道语义。
- overpaint_gray 的原地修改副作用没有在库层单独暴露，只提供了
  函数式结果。
- 未单独探针 source domain 为空/越界、source 域外灰度、类型转换等
  边界。

## 当前统计

- 注册 454 / 有实现 454 / 未实现 1762；2D/应用相关 822。
