# polar_trans_contour_xld_inv 批次（2026-12-19，1 个 XLD 变换算子）

本批新增 1 个 XLD/Geometric Transformations 算子：

- `polar_trans_contour_xld_inv`

实现：`src/region/polar_contour.h/.cpp`（新增
`polarTransContourXldInv`）。

## HALCON 探针确认的语义

探针：`apps/probe/probe_polar_contour_inv.cpp`  
golden：`tests/data/halcon_polar_contour_inv_golden.txt`

- 将极坐标换虚拟图像中的轮廓点转换回以 `(Row,Column)` 为圆心的
  笛卡尔坐标；
- 探针确认映射公式：
  - `radius = RadiusStart + row/(HeightIn-1) * (RadiusEnd-RadiusStart)`；
  - `angle = AngleStart + col/(WidthIn-1) * (AngleEnd-AngleStart)`；
  - `row_out = Row - radius * sin(angle)`；
  - `col_out = Column + radius * cos(angle)`；
- 探针：极坐标轮廓点 (row50,col0)、(row50,col100)，中心(0,0)，
  AngleStart=-π/2、AngleEnd=0，RadiusStart=5、RadiusEnd=15，
  WidthIn=101、HeightIn=101，Width=512、Height=512：
  - 输出2个点：`(10, ~0)` 与 `(0, 10)`；
  - 与 HALCON 一致（浮点容差内）；
- 实现逐点逆映射，保留 closed 标志；
- `Width`/`Height` 参数在本实现中不参与坐标映射（探针未体现裁剪
  作用）。

## Ops 参数

- `row`、`column`
- `angle_start`、`angle_end`
- `radius_start`、`radius_end`
- `width_in`、`height_in`
- `width`、`height`

输入为 `InputKind::Contour`；输出笛卡尔坐标轮廓。

## 测试

- 新增 `vision_tests polarcontourinv`
  （`tests/polar_contour_inv_test.cpp`）：
  - 1 check，0 failure。
- `ctest -C Release`：**98/98**。
- `vision_ops selftest`：**452 个已注册算子全部 PASS**。

## 限制与未实现

- 仅探针两点轮廓；复杂曲线、闭合轮廓、带属性轮廓未逐项对拍。
- `Width`/`Height` 未用于裁剪；HALCON 对输出图像边界裁剪的具体
  行为未实现/未探针。
- 未实现角度区间跨越多个 2π 周期、边界裁剪、轮廓分裂等语义。
- 半径或角度范围为零时本实现抛错；HALCON 行为未单独探针。
- 未验证轮廓属性表/全局属性在逆变换后的保留语义。
- 与正变换的往返只在简单两点例上间接验证，未覆盖一般轮廓。

## 当前统计

- 注册 452 / 有实现 452 / 未实现 1764；2D/应用相关 824。
