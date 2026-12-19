# dist_ellipse_contour_xld 批次（2026-12-19，1 个 XLD 几何算子）

本批新增 1 个 XLD 几何算子：

- `dist_ellipse_contour_xld`

实现：`src/region/xld_more_features.*`（与
`dist_ellipse_contour_points_xld` 共用椭圆最近点/几何距离实现）。

## HALCON 探针确认的语义

探针：`apps/probe/probe_ellipse_contour.cpp`  
golden：`tests/data/halcon_ellipse_contour_golden.txt`

### 四种距离模式

对轮廓点 P，先将坐标变换到椭圆局部系
`(u,v)`（`u` 为长轴、`v` 为短轴），再计算绝对距离：

- `geometric`：点到椭圆的几何（正交）距离；使用周期采样 +
  黄金分割求最近点。
- `algebraic`：`|(u/a)^2 + (v/b)^2 - 1| * b`（`a=Radius1,b=Radius2`）。
- `focpoints`：两焦点 `F1/F2=(±c,0)`，`c=sqrt(a^2-b^2)`；
  `| |P-F1| + |P-F2| - 2a |`。
- `bisec`：过点 P 与两焦点的两条直线，取它们的两条角平分线；
  求每条平分线与椭圆的交点，取所有交点中到 P 的最小绝对距离。
  - 当点到焦点的距离为零或两条平分线重合等退化情形时，退回
    几何距离。

### 点数/端点参数

- `ClippingEndPoints`：先忽略轮廓首尾各 k 点。
- `MaxNumPoints`：
  - `-1` 或大于等于剩余点数：使用全部点；
  - 否则在裁剪后的轮廓上均匀取 `m=maxNumPoints` 个点，
    索引为
    `round(k*(n-1)/(m-1))`（k=0..m-1，四舍五入）；
  - 该行为由探针的 `maxn=3/4/5/6` 及 `clip=1/2` 组合确认：
    先裁剪，再均匀取点。
- 统计量：
  - `MinDist`、`MaxDist`、`AvgDist`；
  - `SigmaDist` 为**样本标准差**（分母 n-1），由探针确认。
- 返回值为各点的绝对距离统计，四种模式均如此。

## 探针结果

- 9 点轮廓、四种模式全部逐值匹配：
  - geometric：`min=0 max=3.22509447158 avg=1.3274800258 sigma=1.37217962699`
  - algebraic：`min=0 max=8.33333333333 avg=2.13037037037 sigma=2.62662248506`
  - focpoints：`min=0 max=5.39464965458 avg=1.5061528565 sigma=1.70033253402`
  - bisec：`min=0 max=3.26247260377 avg=1.33174080419 sigma=1.37862865935`
- 第二个 9 点轮廓覆盖 `MaxNumPoints=-1,3,4,5,6`、
  `ClippingEndPoints=0,1,2` 及 `maxn=5,clip=1/2`。
- 14 组结果全部通过；最大绝对误差 `4.31e-12`，测试容差 `1e-6`。

## Ops 参数

`dist_ellipse_contour_xld`：

- `mode=geometric|algebraic|focpoints|bisec`
- `max_num_points`（默认 -1）
- `clipping_end_points`（默认 0）
- `row`、`column`、`phi`、`radius1`、`radius2`

## 测试

- 新增 `vision_tests ellipsecontourdist`
  （`tests/ellipse_contour_dist_test.cpp`）：
  - 14 checks，0 failure。
- `ctest -C Release`：**49/49**。
- `vision_ops selftest`：**386 个已注册算子全部 PASS**。

## 限制与未实现

- `MaxNumPoints` 的均匀取点复刻为索引空间四舍五入；本批未覆盖所有
  奇偶/平局组合，若出现 .5 索引的取整差异需再补探针。
- `ClippingEndPoints` 过大（删除后少于 1 点）时本实现返回零统计；
  HALCON 的具体错误行为未探针。
- 焦点的 `bisec` 退化分支退回几何距离；HALCON 在该处可能报错或
  采用其它定义，未探针。
- 圆退化为 `Radius1=Radius2` 且 `mode=bisec` 时的行为未专门探针。
- 仍未实现的 XLD Features：`info_parallels_xld`、
  `local_max_contours_xld`、`max_parallels_xld`。

## 当前统计

- 注册 386 / 有实现 386 / 未实现 1830；2D/应用相关 890。
