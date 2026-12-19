# read_gray_se 批次（2026-12-19，1 个灰度结构元读取算子）

本批新增 1 个 Morphology/Gray Values 算子：

- `read_gray_se`

实现：`src/morphology/gray_se_io.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_read_gray_se.cpp`  
数据：`tests/data/test_se.gse`  
golden：`tests/data/halcon_read_gray_se_golden.txt`

- `.gse` 文件格式：
  - 第一行像素类型（byte/uint2/real）；
  - 宽度、高度；
  - chord 数量；
  - 每行 chord：`L CB CE`（行、列起、列止）；
  - 随后是 width*height 个像素值（即使不在 chord/domain 内也要写）；
- 文件名可省略 `.gse` 后缀，读取时自动追加；
- 结构元输出图像尺寸为 width×height，domain 为所有 chord 的并集，
  非 domain 像素值仍保留在图像中；
- 参考点为 `(height/2, width/2)`；
- 探针：5×5 byte 文件，3 条 chord（行1..3、列1..3），
  输出图像 5×5 byte、domain area=9、bbox=(1,1)-(3,3)、
  图像全部25个像素值为1..25，与 HALCON 一致；
- 实现解析文件头/chord/像素值，返回 `GraySe`（values、domain、
  anchor）；测试1组全部检查。

## Ops 参数

- `file_name`：gse 文件路径（可省略 `.gse`）；空 = 内置 3×3 零 SE
  （这是 Ops 层的便捷回退，不是 HALCON 行为）。

输入为 `InputKind::Image`，但读取算子不使用输入图像内容；输出结构元
图像与 domain Region。

## 测试

- 新增 `vision_tests readgrayse`
  （`tests/read_gray_se_test.cpp`）：
  - 1 check，0 failure。
- `ctest -C Release`：**96/96**。
- `vision_ops selftest`：**450 个已注册算子全部 PASS**。

## 限制与未实现

- 仅用 byte 文件探针；解析器也支持 uint2/real，但未与 HALCON 对拍。
- 仅支持文档中的主格式（type/width/height/chords/values）；没有
  处理注释、复杂空白差异外的格式变体。
- 文件不存在时直接抛错；Ops 的“空 file_name → 3×3 零 SE”是
  便利行为，与 HALCON 的空文件报错不同。
- 未实现 `write_gray_se` 的对应写回/往返验证。
- 未实现多通道/多结构元数组的读取。

## 当前统计

- 注册 450 / 有实现 450 / 未实现 1766；2D/应用相关 826。
