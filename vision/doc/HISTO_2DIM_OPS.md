# histo_2dim 批次（2026-12-19，1 个图像统计算子）

本批新增 1 个 Image/统计算子：

- `histo_2dim`

实现：`src/region/histo_2dim.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_histo_2dim.cpp`  
golden：`tests/data/halcon_histo_2dim_golden.txt`

- 输入两个 byte 图像 `ImageCol`、`ImageRow` 与区域 `Regions`；
- 在每个区域像素处读取 `(g1=ImageCol, g2=ImageRow)`，输出
  256×256 的 `int4` 图像，`Histo2Dim[g1,g2]` 为出现次数
  （输出行索引 = ImageCol 灰度，列索引 = ImageRow 灰度）；
- 探针：3×3 图像，ImageCol 值1..9、ImageRow 值9..1，区域全图，
  输出 256×256 int4；非零项为
  `[1,9]=1,[2,8]=1,...,[9,1]=1`，总计9；
- 实现按区域 run 遍历像素并累加计数；输出 `PixelType::Int4`、
  256×256、零初始化。

## Ops 参数

- `second_file`：ImageRow 图像路径；空 = 当前图像

输入为 `InputKind::ImageAndRegion`：当前图像作为 ImageCol，当前
Region 作为 Regions，`second_file` 作为 ImageRow。输出一幅 256×256
int4 直方图图像及统计文本。

## 测试

- 新增 `vision_tests histo2dim`
  （`tests/histo_2dim_test.cpp`）：
  - 1 check，0 failure。
- `ctest -C Release`：**93/93**。
- `vision_ops selftest`：**447 个已注册算子全部 PASS**。

## 限制与未实现

- 仅支持 byte 图像（文档还允许 direction/cyclic/int1 输入）；
- 仅实现单通道输入；文档的多通道广播/对应行为未实现；
- 输出固定为 256×256 int4；直方图 bin 范围仅覆盖0..255；
- 区域越界像素被忽略；空区域输出全零；未单独探针这些边界；
- Ops 第二图像只能通过文件或复用当前图像提供，不能直接传入内存
  中的第二个图像对象；
- 测试使用探针中确认的9个非零 bin 与总数断言，golden 文件为记录
  用。

## 当前统计

- 注册 447 / 有实现 447 / 未实现 1769；2D/应用相关 829。
