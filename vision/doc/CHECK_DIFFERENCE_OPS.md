# check_difference 批次（2026-12-19，1 个图像差异检查算子）

本批新增 1 个 Segmentation/Threshold 算子：

- `check_difference`

实现：`src/region/segmentation_ops.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_check_difference.cpp`  
golden：`tests/data/halcon_check_difference_golden.txt`

- 输入 `Image`、`Pattern` 均为 byte 单通道图像；
- Pattern 按 `(AddRow, AddCol)` 平移后与 Image 比较；
  对 Image 像素 `(r,c)`，当 `(r-AddRow, c-AddCol)` 落在 Pattern
  范围内时取 `g_p = Pattern(r-AddRow, c-AddCol)`；
- 灰度差：`diff = g_Image - g_Pattern - GrayOffset`；
- `Mode='diff_inside'`：`DiffLowerBound <= diff <= DiffUpperBound`
  （区间闭，探针在差值 2、4、6 且区间 `[2,6]` 时选中 3 个像素）；
- `Mode='diff_outside'`：`diff < DiffLowerBound` 或
  `diff > DiffUpperBound`；
- 只在 Image 域与平移后 Pattern 域的交集内测试；两者大小可不同；
- 平移探针：
  - `AddRow=1,AddCol=2` → Pattern 3×3 覆盖 Image 的
    `rows1..3, cols2..4`，输出 9 个像素；
  - `AddRow=-1,AddCol=0` → 覆盖 `rows0..1, cols0..2`；
- 偏移探针：`GrayOffset=5` 时差值 0 的区间 `[0,0]` 不命中；
- `diff_diff_bounds_inside/outside` 两者互补（域交集内）。

## Ops 参数

- `second_file`：第二幅图路径；空 = 使用当前输入图
- `mode=diff_inside|diff_outside`（默认 `diff_outside`）
- `diff_lower_bound`（默认 -5）
- `diff_upper_bound`（默认 5）
- `gray_offset`（默认 0）
- `add_row`（默认 0）
- `add_col`（默认 0）

## 测试

- 新增 `vision_tests checkdifference`
  （`tests/check_difference_test.cpp`）：
  - 5 组用例（平移、闭区间、outside、GrayOffset、负平移），
    0 failure。
- `ctest -C Release`：**66/66**。
- `vision_ops selftest`：**411 个已注册算子全部 PASS**。

## 限制与未实现

- 仅支持 byte 单通道 Image/Pattern；与 HALCON 文档一致，其它类型
  未扩展。
- 输入图像 domain 未建模；当前按整幅图像与 Pattern 范围交集处理。
- 未专门探针 Pattern 与 Image 尺寸相同、极大平移、空域相交、
  上下界相等/反序等边界行为。
- Ops 层 `second_file` 为空时退回当前图（与其它二图算子约定一致）；
  HALCON 的 Pattern 始终为独立输入对象。

## 当前统计

- 注册 411 / 有实现 411 / 未实现 1805；2D/应用相关 865。
