# XLD 拟合算子：fit_line / fit_circle / fit_ellipse / fit_rectangle2

> 2026-12-12。HALCON 20.11 对照实现，源码 `src/region/fit_xld.*`，
> 探针 `apps/probe/probe_fit_xld.cpp`（HALCON 语义）与
> `apps/probe/probe_fit_compare.cpp`（同进程 HALCON vs 本库）。

## 1. 接口

| 算子 | 参数（HALCON 名） | 输出 |
|---|---|---|
| `fit_line_contour_xld` | `Algorithm`（regression/huber/tukey）、`MaxNumPoints`、`ClippingEndPoints`、`Iterations`、`ClippingFactor` | `RowBegin/ColBegin/RowEnd/ColEnd/Nr/Nc/Dist` |
| `fit_circle_contour_xld` | `Algorithm`（algebraic/ahuber/atukey/geometric/geohuber/geotukey）、`MaxNumPoints`、`MaxClosureDist`、`ClippingEndPoints`、`Iterations`、`ClippingFactor` | `Row/Column/Radius/StartPhi/EndPhi/PointOrder` |
| `fit_ellipse_contour_xld` | `Algorithm`（fitzgibbon/fhuber/ftukey/geometric/geohuber/geotukey/voss/focpoints）、`MaxNumPoints`、`MaxClosureDist`、`ClippingEndPoints`、`VossTabSize`、`Iterations`、`ClippingFactor` | `Row/Column/Phi/Radius1/Radius2/StartPhi/EndPhi/PointOrder` |
| `fit_rectangle2_contour_xld` | `Algorithm`（regression/huber/tukey）、`MaxNumPoints`、`MaxClosureDist`、`ClippingEndPoints`、`Iterations`、`ClippingFactor` | `Row/Column/Phi/Length1/Length2/PointOrder` |

默认值与 HALCON 一致：line `tukey,-1,0,5,2.0`；circle
`algebraic,-1,0.0,0,3,2.0`；ellipse `fitzgibbon,-1,0.0,0,200,3,2.0`；
rectangle `tukey,-1,0.0,0,5,2.0`。

公共预处理（【探针】确认）：

- `ClippingEndPoints`：从两端各去掉 k 个点后再拟合，但端点是**原始轮廓**
  首末点投影到拟合结果上的点（与 HALCON 完全一致）。
- `MaxNumPoints`：均匀抽样，包含首尾两点，第 k 个索引为
  `round(k*(n-1)/(MaxNumPoints-1))`（与 HALCON 逐值一致）。
- `MaxClosureDist`：轮廓首末点距离 ≤ 该值视为闭合（整圆/整椭圆）。

## 2. 算法

### fit_line_contour_xld

- `regression`：加权总最小二乘（2×2 协方差主特征向量），
  方向 → 法向 `(Nr,Nc) = (dx,-dy)/|d|`，`Dist = Nr*row + Nc*col`，
  若 `Dist<0` 整体取反（与 HALCON 一致）。
- `huber` / `tukey`：对法向残差做 IRLS，尺度用
  `1.4826*MAD`；Huber 权重 `min(1, c/|r|)`，Tukey 权重
  `(1-(r/c)^2)^2`（|r|<c，否则 0），`c = ClippingFactor*σ`，迭代
  `Iterations` 次。
- 端点：把轮廓首/末点投影到直线上。

### fit_circle_contour_xld

- `algebraic`：Kåsa 代数圆拟合（加权 3×3 正规方程）。
- `geometric` / `geo*`：代数初值 + Gauss–Newton（残差 `dist-radius`，
  雅可比 `(-dx/d,-dy/d,-1)`）。
- `*huber` / `*tukey`：径向残差 IRLS（同 line 的权重公式）。
- 角度：HALCON 以 **y 向上**为正，`StartPhi/EndPhi` 由首末点相对圆心
  的 `atan2(-(row-cy), col-cx)` 得到；闭合圆返回 `0..2π`。
- `PointOrder`：有向面积（图像坐标）取反后判断，与 HALCON 一致。

### fit_ellipse_contour_xld

- 二次曲线拟合：坐标归一化后令 `F=-1` 解 5 个系数（加权最小二乘），
  再转成 `(Row,Column,Phi,Radius1,Radius2)`；`Phi` 以 y 向上为正，
  且 `Radius1 ≥ Radius2`。
- `*huber` / `*tukey`：代数残差 IRLS 重新解二次曲线。
- `voss` / `focpoints` 目前与 `fitzgibbon` 同路径（HALCON 的 Voss 表/
  焦点法输出略有差异，见 §4）。
- 角度：在椭圆局部坐标 `(u/r1, v/r2)` 上取 `atan2`，闭合返回 `0..2π`。

### fit_rectangle2_contour_xld

- 方向：点集协方差主方向（`Length1` 轴）。
- 在 `(u,v)` 坐标系内把点分配到最近边，边位置取加权均值并迭代；
  `regression` 首次用 min/max 投影，`huber`/`tukey` 按边距残差 IRLS。
- `Phi` 采用 HALCON 约定（与 `gen_rectangle2_contour_xld` 的 +φ 输入
  会得到 −φ，和 HALCON 一致）；`Length1/2` 是半长。
- 开口矩形：某条边没有点时 HALCON 报 #3266；本实现目前按已有边
  求最小外接矩形，不保证与 HALCON 的 “missing side” 行为一致。

## 3. 验证

`probe_fit_compare.exe`（同一进程、同一轮廓）：

| 用例 | 结果 |
|---|---|
| line regression/huber/tukey（含离群点） | 端点/法向/Dist **逐值一致**（≤1e-8） |
| line MaxNumPoints=50、ClippingEndPoints=10 | **逐值一致** |
| circle 弧/整圆/负向，6 种算法 | 圆心/半径/角度/PointOrder **≤1e-9** |
| ellipse 弧/整圆，fitzgibbon/fhuber/geometric | 中心/φ/r1/r2 **≤1e-7**；角度 ≤1e-6 |
| rectangle 整矩形 regression | 中心/φ/半长 **≤5e-6**（受 `hv::XldCont` float 精度限制） |

`vision_tests region` 新增 `fit.line.*` / `fit.circle.arc` /
`fit.ellipse.arc` / `fit.rectangle` / `fit.line.batch`，全部 PASS。
（golden 值来自 HALCON 探针；容差 1e-2–1e-3，覆盖 float 输入误差。）

## 4. 已知差异

1. **XLD 坐标是 float**（`hv::XldCont` 与 HALCON 的 double 不同），
   干净形状的拟合结果通常有 1e-6–1e-5 的量化误差；上表容差已覆盖。
2. **稳健拟合**在噪声/离群点下的权重尺度与 HALCON 同族但不保证逐位：
   `fhuber` 中心可能差 1e-2 量级；`ftukey/geotukey` 在小样本上可能
   比 HALCON 更“干净”。干净数据一致。
3. `voss` / `focpoints` 为别名路径；HALCON 的 Voss 输出半径略小、
   `focpoints` 在整椭圆上会退化为 `Radius2=0`，本实现不复刻这两个
   数值退化。
4. 开口矩形/某边无点的行为未完全复刻（HALCON 报 #3266）。

## 5. 算子/GUI 用法

四个算子都是 `InputKind::Contour`：

```bat
rem 先产生轮廓，再拟合（contours.csv 由上一步输出）
vision_ops run --op edges_sub_pix --input x.png --out-dir out/e
vision_ops run --op fit_circle_contour_xld --input x.png ^
    --contours out/e/contours.csv --out-dir out/f
```

GUI：先运行 `edges_sub_pix`/`lines_gauss` 等，再选拟合算子；拟合算子
默认使用**上一次输出的轮廓**。CLI `script` 同样把上一步的轮廓传给
下一步；`--contours` 可显式指定 CSV。
