# rectangularity_xld / dist_ellipse_contour_points_xld 批次（2026-12-19，2 个 XLD 特征/几何算子）

本批新增 2 个 XLD 算子：

- `rectangularity_xld`
- `dist_ellipse_contour_points_xld`

实现：

- `rectangularity_xld`：`src/region/xld_shape_features.*`
- `dist_ellipse_contour_points_xld`：`src/region/xld_more_features.*`
- 通用多边形交集：`src/common/geometry.*`（`areaIntersectionPolygon`）

## rectangularity_xld

探针：`apps/probe/probe_rectangularity.cpp`，以及既有
`apps/probe/probe_xld_features2.cpp` 的 `rectangularity_xld` 输出。
golden：`tests/data/halcon_rectangularity_xld_golden.txt`。

### HALCON 语义

- 对闭合/开放轮廓按填充多边形计算面积、质心和二阶中心矩。
- 由面积二阶矩得到等效椭圆轴 `Ra/Rb/Phi`。
- 等效矩形：
  - 中心为轮廓面积质心；
  - 长/短半轴为 `a = 0.866 * Ra`、`b = 0.866 * Rb`；
  - 方向为椭圆的 `Phi`。
- 矩形与输入多边形的对称差面积：
  `diff = areaPolygon + areaRect - 2 * areaIntersection`。
- 矩形度：`1 - diff / areaRect`，并裁剪到 `[0,1]`。
- 当 `Ra/Rb >= 0.95`（近似圆）时，HALCON 会搜索更优的矩形方向：
  从 `Phi + pi/8` 开始、步长 `pi/4`，共 3 轮、每轮步长减半，取
  对称差最小的方向。本实现复刻该 hill-climb。
- 关键探针结论：HALCON 20.11 的 XLD 版本使用 **0.866** 作为
  “二阶矩半轴到等效矩形半轴”系数，而不是 `sqrt(3)/2 =
  0.8660254`。矩形/圆探针可区分二者；使用 `sqrt(3)/2` 会得到
  约 `5.9e-5` 的矩形度偏差。

### 探针结果

| 形状 | HALCON | 本实现 | 误差 |
|---|---:|---:|---:|
| 10×5 矩形 | 0.999941290486 | 0.999941329891 | 3.94e-8 |
| 10×10 正方形 | 0.999941290485 | 0.999941329891 | 3.94e-8 |
| 半径 5 的 64 边形（自定义） | 0.805582978423 | 0.805585818193 | 2.84e-6 |
| 三角形 | 0.601775926466 | 0.601776021016 | 9.46e-8 |
| L 形 | 0.572700618008 | 0.572700605925 | 1.21e-8 |
| 细 L 形 | 0.349318851983 | 0.349318860540 | 8.56e-9 |
| probe open | 0.658071317 | 0.658071310929 | 6.07e-9 |
| probe closed | 0.824665005 | 0.824665028683 | 2.37e-8 |
| probe circle | 0.805630707 | 0.805630682833 | 2.42e-8 |
| probe nonconvex | 0.762250648 | 0.762250666975 | 1.90e-8 |

说明：自定义圆轮廓在 HALCON 探针中为 double 坐标，库内 `XldCont`
存 float；当二阶矩各向同性时，`Phi` 由极小的数值差决定，导致最后一个
圆周测试出现 `2.84e-6` 的偏差。其余形状均在 `1e-7` 量级。

## dist_ellipse_contour_points_xld

探针：`apps/probe/probe_ellipse_dist.cpp`
golden：`tests/data/halcon_ellipse_dist_golden.txt`

### HALCON 语义

- 计算轮廓点到椭圆的**几何（正交）距离**。
- `DistanceMode='unsigned'`：正值；
- `DistanceMode='signed'`：椭圆外为正、内为负。
- `ClippingEndPoints`：忽略轮廓首尾各 k 个点。
- 椭圆由中心 `(Row,Column)`、主轴角 `Phi`、大/小半轴
  `Radius1/Radius2` 定义；坐标变换使用与 XLD 椭圆轴一致的
  `(u,v)` 旋转约定。
- 点→椭圆最近点通过周期采样（360 点）找出所有局部极小值，再用
  黄金分割精化，取全局最小；符号由点是否在椭圆内部决定。
- 退化椭圆 `Radius2=0` 按到长轴线段距离处理；有符号符号语义未
  单独探针。

### 探针结果

- 未旋转椭圆、9 点轮廓：
  - unsigned：`0 1 3 3 0 1 0.7222257606 3.22509447158 0`
  - signed：`0 1 -3 -3 0 1 -0.7222257606 3.22509447158 0`
- 旋转椭圆（Phi=0.5）两组 unsigned/signed 距离；
- 6 组用例、最大绝对误差 **2.51e-12**。

## 测试

- 新增 `vision_tests rectxld`（`tests/rectangularity_xld_test.cpp`）：
  - 10 checks，0 failure；容差 `1e-5`（含上述 float/Phi 精度说明）。
- 新增 `vision_tests ellipsedist`（`tests/ellipse_dist_test.cpp`）：
  - 6 checks，0 failure；容差 `1e-6`，实测最大误差 `2.51e-12`。
- `ctest -C Release`：**48/48**。
- `vision_ops selftest`：**385 个已注册算子全部 PASS**。

## Ops 参数

- `rectangularity_xld`：无参数，输入轮廓。
- `dist_ellipse_contour_points_xld`：`mode=unsigned|signed`、
  `clipping_end_points`、`row`、`column`、`phi`、`radius1`、
  `radius2`。

## 限制与未实现

- `rectangularity_xld` 的 0.866 系数根据探针反推；近似圆方向搜索
  使用与区域矩形度相同的 3 轮 hill-climb，极少数各向同性/近各向同性
  轮廓的 `Phi` 可能因数值差异产生 `1e-6` 量级误差。
- `rectangularity_xld` 只处理面积二阶矩的等效矩形；不提供其它
  矩形度定义。
- `dist_ellipse_contour_points_xld` 只实现几何距离；未实现
  `dist_ellipse_contour_xld` 的 algebraic/focpoints/bisec 模式。
- `ClippingEndPoints` 大于轮廓长度一半时本实现返回空；HALCON 的
  具体错误/空结果行为未逐值探针。
- `Radius2=0` 的 signed 距离未探针。
- `dist_ellipse_contour_xld` 已在后续第 39 批实现（见
  [`DIST_ELLIPSE_CONTOUR_OPS.md`](DIST_ELLIPSE_CONTOUR_OPS.md)）；
  仍未实现的 XLD Features：`info_parallels_xld`、
  `local_max_contours_xld`、`max_parallels_xld`。

## 当前统计

- 注册 385 / 有实现 385 / 未实现 1831；2D/应用相关 891。
