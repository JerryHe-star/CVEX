# polar_trans_contour_xld 批次（2026-12-19，1 个 XLD 变换算子）

本批新增 1 个 XLD/Geometric Transformations 算子：

- `polar_trans_contour_xld`

实现：`src/region/polar_contour.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_polar_contour.cpp`  
golden：`tests/data/halcon_polar_contour_golden.txt`

- 将轮廓点按极坐标参数映射到 Width×Height 的虚拟图像；
- 中心 `(Row,Column)`，半径区间 `[RadiusStart,RadiusEnd]`、角度区间
  `[AngleStart,AngleEnd]`；
- 探针确认映射公式：
  - `row_out = (radius - RadiusStart)/(RadiusEnd-RadiusStart) * (Height-1)`；
  - `col_out = (angle - AngleStart)/(AngleEnd-AngleStart) * (Width-1)`；
  - `angle = atan2(Row - row, col - Column)`（数学正向，图像行向下）；
  - 坐标 `(0,0)` 对应 `(RadiusStart,AngleStart)`，右下角对应
    `(RadiusEnd,AngleEnd)`；
- 探针：轮廓点 (row10,col0) 与 (row0,col10)，中心(0,0)，
  AngleStart=-π/2、AngleEnd=0，RadiusStart=5、RadiusEnd=15，
  Width=101、Height=101：
  - 输出2个点：`(50, ~0)` 与 `(50, 100)`；
  - 2点输出与 HALCON 一致（浮点容差内）；
- 实现逐点映射，保留 closed 标志；缺少点切割/裁剪逻辑。

## Ops 参数

- `row`、`column`：极坐标中心
- `angle_start`、`angle_end`
- `radius_start`、`radius_end`
- `width`、`height`

输入为 `InputKind::Contour`；输出极坐标轮廓。

## 测试

- 新增 `vision_tests polarcontour`
  （`tests/polar_contour_test.cpp`）：
  - 1 check，0 failure。
- `ctest -C Release`：**97/97**。
- `vision_ops selftest`：**451 个已注册算子全部 PASS**。

## 限制与未实现

- 未实现轮廓在虚拟图像边界处的裁剪、在 AngleStart/AngleEnd 处的
  切分、角度区间跨越多个 2π 周期的处理；本实现仅逐点映射且不裁剪。
- 未实现 `polar_trans_contour_xld_inv`。
- 仅探针一个两点轮廓；闭合轮廓、带属性轮廓、复杂曲线/折线未逐项
  对拍。
- 半径或角度范围为零时本实现抛错；HALCON 行为未单独探针。
- 轮廓点属性表/全局属性在变换后未做专门保留或变换验证。
- 未实现多点/多轮廓输出的分裂语义（一个输入轮廓可能产生多个输出）。

## 当前统计

- 注册 451 / 有实现 451 / 未实现 1765；2D/应用相关 825。
