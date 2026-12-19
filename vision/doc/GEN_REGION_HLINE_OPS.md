# gen_region_hline 批次（2026-12-19，1 个区域生成算子）

本批新增 1 个 Regions/Creation 算子：

- `gen_region_hline`

实现：`src/region/region_primitives.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_gen_region_hline.cpp`  
golden：`tests/data/halcon_gen_region_hline_golden.txt`

### 直线方程与裁剪

- Hesse 范式直线：
  `col*cos(Orientation) + row*sin(Orientation) = Distance`
  - Orientation=0 时为竖直线；
  - Orientation=π/2 时为水平线。
- 直线与当前最大图像格式对应的矩形
  `[0,width-1] × [0,height-1]` 求交，得到线段端点；
- 端点取整后使用与 `gen_region_line` 相同的 Bresenham 光栅化
  生成单像素宽直线区域；
- 与矩形无交时返回空区域；
- 探针使用 `set_system('width',20)` / `set_system('height',20)`
  将最大格式固定为 20×20。

### 探针覆盖（13 组）

- `v0` / `v0_0`：竖直线，距离 10 / 0；
- `h90` / `h90_0`：水平线；
- `d45` / `d45_0` / `d-45`：±45° 对角线；
- `v7`：竖直线、距离 7.5（端点取整）；
- `a03` / `a10` / `a13` / `a22`：非特殊角 0.3/1.0/1.3/2.2 rad；
- `a03_55`：0.3 rad、距离 5.5；
- 13 组像素掩膜逐项一致，说明“边界求交 + 端点取整 +
  `gen_region_line` Bresenham”与 HALCON 完全同源。

## Ops 参数

- `orientation`：法向角（弧度），逗号分隔数组
- `distance`：到原点距离，数组长度须与 orientation 一致

输入图像不参与几何计算，只用于提供当前宽度/高度。若数组长度为 n，
输出 n 个区域。

## 测试

- 新增 `vision_tests genregionhline`
  （`tests/gen_region_hline_test.cpp`）：
  - 13 checks，0 failure。
- `ctest -C Release`：**68/68**。
- `vision_ops selftest`：**413 个已注册算子全部 PASS**。

## 限制与未实现

- HALCON 使用进程全局“最大图像格式”；本库没有全局系统状态，
  当前实现以传入/当前图像尺寸（width,height）作为裁剪矩形。
  若用户希望模拟 HALCON 最大格式，应传入相应尺寸或直接调用
  `genRegionHline(..., width, height)`。
- 未探针无交/仅相切/直线完全在边界上/极大距离等极端情况；
  按端点求交 + gen_region_line 参数处理。
- Orientation/Distance 数组允许任意长度；长度不一致时抛错。
- 输出区域按直线顺序逐个生成，不做并列裁剪。

## 当前统计

- 注册 413 / 有实现 413 / 未实现 1803；2D/应用相关 863。
