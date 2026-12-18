# XLD 特征算子：area_center / length / orientation / smallest_rectangle2 / select_shape

> 2026-12-13。源码 `src/region/xld_features.*`，HALCON 20.11 探针
> `apps/probe/probe_xld_features.cpp`。

## 1. area_center_xld

`area_center_xld(Contours : : : Area, Row, Column, PointOrder)`

- 闭合轮廓：多边形有向面积 `A = 1/2 Σ(x_i y_{i+1} - x_{i+1} y_i)`，
  `Area = |A|`；质心用多边形面积一阶矩；`PointOrder`：`A>0` 为
  `negative`，否则 `positive`（HALCON 的 y 向上约定）。
- 开放轮廓：HALCON 返回 `Area=0, Row=0, Column=0, PointOrder=positive`，
  本实现一致。
- 闭合判定：`XldCont::closed()` 或首末点距离 < 1e-6。

验证（矩形 (10,20)-(60,120)，顺时针）：`Area=5000, Row=35,
Column=70, PointOrder=negative`。

## 2. length_xld

`length_xld(Contours : : : Length)`：相邻点欧氏距离之和，**不自动加闭合边**
（HALCON 行为；闭合轮廓通常在末尾重复首点）。
矩形 100×50 逆时针 4 点 → 200；5 点（重复首点）→ 300。

## 3. orientation_xld

`orientation_xld(Contours : : : Phi)`：闭合轮廓面积二阶矩的主轴方向，
图像坐标、范围 `(-π/2, π/2]`；开放轮廓返回 0。
旋转矩形示例（几何 φ=+0.4）→ `-0.4`（与 HALCON 一致）；
轴对齐矩形的主轴方向为 0（HALCON 返回 -π，相差 π，方向等价）。

## 4. smallest_rectangle2_xld

`smallest_rectangle2_xld(Contours : : : Row, Column, Phi, Length1,
Length2)`：凸包 + 旋转卡壳求最小面积外接矩形，`Length1/2` 为半长，
`Length1 >= Length2`；`Phi` 与 `rectangle2` 同约定（y 向上）。
矩形 160×60、几何 φ=0.4 → `Phi=-0.4, Length1=80, Length2=30`。

## 5. select_shape_xld

`select_shape_xld(Contours : : Features, Operation, Min, Max :
SelectedContours)`

已实现特征：

| 特征 | 含义 |
|---|---|
| `area` | 闭合面积（开放轮廓 0） |
| `row` / `column` | 质心（开放轮廓 0） |
| `width` / `height` | 最小外接矩形两倍半长 |
| `contlength` | 轮廓长度 |
| `phi` | 主轴方向 |
| `circularity` | `4π·area / length²` |

`Features` 支持逗号分隔多个；`Operation` 为 `and` / `or`。
未实现特征抛 `std::invalid_argument`。

## 6. 算子与测试

注册：`area_center_xld`、`length_xld`、`orientation_xld`、
`smallest_rectangle2_xld`、`select_shape_xld`（均为 Contour 输入）。

`vision_tests region` 的 `xldFeatureTest()`：

```
PASS xld.area_center
PASS xld.length
PASS xld.orientation.axis
PASS xld.smallest_rectangle2.axis
PASS xld.smallest_rectangle2.rot
PASS xld.orientation.rot
PASS xld.area_center.open
PASS xld.length.open
PASS xld.select.area
PASS xld.select.width
```
