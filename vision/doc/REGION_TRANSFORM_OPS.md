# mirror_region / move_region / transpose_region 批次（2026-12-19，3 个区域几何变换算子）

本批新增 3 个 Regions / Geometric Transformations 算子：

- `mirror_region`
- `move_region`
- `transpose_region`

实现：`src/region/region_transforms_ops.h/.cpp`。

## HALCON 探针确认的语义

探针：

- `apps/probe/probe_region_transforms.cpp`
- `apps/probe/probe_region_transforms_masks.cpp`

golden：`tests/data/halcon_region_transforms_golden.txt`

探针使用区域 `rows 1..3, cols 1..4`、当前图像格式 `8×6`，并用
`HRegion` 掩膜逐像素比对。

### mirror_region

- `Mode='row'`：`row' = WidthHeight - 1 - row`，列不变。
- `Mode='column'`：`col' = WidthHeight - 1 - col`，行不变。
- `Mode='diagonal'`：交换 `(row,col)`；`WidthHeight` 不使用。
- `WidthHeight` 表示对称轴坐标的 2 倍语义；探针：
  - 原区域 `rows1..3`，`WidthHeight=6` → `rows2..4`；
  - `WidthHeight=5` → `rows1..3`；`WidthHeight=7` → `rows3..5`；
  - 列同理；
  - 对角 `rows1..3, cols1..4` → `rows1..4, cols1..3`。
- 负坐标结果被丢弃（HALCON 区域输出保持非负坐标）。
- `WidthHeight` 对 row/column 模式必须 >0。

### move_region

- 平移：`row' = row + Row`、`col' = col + Column`。
- 平移后按**当前图像格式**裁剪到
  `[0,imageHeight-1] × [0,imageWidth-1]`。
- 探针（图像 `8×6`）：
  - `move(2,3)`：`rows3..5, cols4..7`；
  - `move(2,-2)`：左边越界部分被裁掉，列范围 `0..2`，面积减少；
  - `move(-1,-2)`：同理。
- 本实现支持区域数组（HALCON `region(-array)`）。

### transpose_region

- 绕参考点 `(Row,Column)` 中心反射：
  - `row' = 2*Row - row`
  - `col' = 2*Column - col`
- 负坐标结果被丢弃；正坐标即使超过当前图像尺寸也保留
  （与 `move_region` 不同，探针 `transpose_big` 输出到
  `rows5..7, cols6..9`）。
- 探针覆盖参考点 `(0..4, 0..5)` 共 16 组，含部分负坐标截断与
  全空输出（如参考原点把整块区域映到负坐标）。

## Ops 参数

- `mirror_region`：`mode=row|column|diagonal`、`width_height`
- `move_region`：`row`、`column`
- `transpose_region`：`row`、`column`

## 测试

- 新增 `vision_tests regiontransforms`
  （`tests/region_transforms_test.cpp`）：
  - 27 checks（mirror 7 组、move 4 组、transpose 16 组），
    0 failure。
- `ctest -C Release`：**57/57**。
- `vision_ops selftest`：**396 个已注册算子全部 PASS**。

## 限制与未实现

- `mirror_region` 的 row/column 模式、`transpose_region` 的输出
  负坐标按丢弃处理；输入区域带负坐标或补集区域未专门探针。
- `move_region` 使用当前图像尺寸裁剪；图像尺寸为空或 0 时退回
  无裁剪平移。
- `transpose_region` 不按图像尺寸裁剪（仅丢弃负坐标）；对超出
  图像范围的坐标保留，探针已确认。
- `zoom_region` 已在第 45 批实现，`affine_trans_region` 已在第 46
  批实现；仍未实现的相关区域变换：`projective_trans_region`、
  `polar_trans_region`、`polar_trans_region_inv`。
- 区域数组元素个数/顺序支持为逐个变换，空数组返回空数组。

## 当前统计

- 注册 396 / 有实现 396 / 未实现 1820；2D/应用相关 880。
