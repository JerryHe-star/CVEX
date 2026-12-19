# XLD 几何变换/闭合/端点裁剪批次（2026-12-19，5 个算子）

本批新增 5 个 XLD 变换算子：

- `affine_trans_contour_xld`
- `affine_trans_polygon_xld`
- `projective_trans_contour_xld`
- `close_contours_xld`
- `clip_end_points_contours_xld`

实现：`src/region/xld_transform_ops.h/.cpp`；分类“变换”。

## HALCON 探针确认的语义

探针：`apps/probe/probe_xld_transform_ops.cpp`
golden：`tests/data/halcon_xld_transform_golden.txt`（15 行，折线点坐标）

### affine_trans_contour_xld / affine_trans_polygon_xld

- 6 元组矩阵 `[a,b,Tx,c,d,Ty]`；本实现也接受 9 元组并取前两行。
- **像素坐标规则**：先将 XLD 点 `(r,c)` 视为
  `(r+0.5, c+0.5)` 应用矩阵，再减去 0.5。
  - 探针 M = `rotate(0.3)` 再平移 `(5,7)`，输入 (0,0) →
    (4.82991,7.12543)，而不是 (5,7)，与 ±0.5 规则一致。
- 闭合与点属性保持；`affine_trans_polygon_xld` 与 contour 使用同一
  变换公式（本库 XldCont 不区分 contour/polygon 类型）。
- 探针：
  - 开放折线 (0,0)(0,10)(0,20)(0,30)(0,40) 同时覆盖 open/closed 输入；
  - 2 点多边形 (0,0)(0,40) 覆盖 polygon 输入。

### projective_trans_contour_xld

- 9 元组 3×3 齐次矩阵 `[a,b,tx,c,d,ty,g,h,i]`；也接受 6 元组
  （视为 `g=h=0,i=1`）。
- 变换：
  - `w = g*(r+0.5) + h*(c+0.5) + i`
  - `row' = (a*(r+0.5)+b*(c+0.5)+tx)/w - 0.5`
  - `col' = (c*(r+0.5)+d*(c+0.5)+ty)/w - 0.5`
- 探针输入 (0,0) 配 9 值矩阵 → (5.0665,6.88916) 等，
  与上述公式一致。
- `w≈0` 的点抛异常（point at infinity）。

### close_contours_xld

- 开放轮廓：复制并在末尾追加首点；
- 已经闭合（首尾点相等）：不重复追加；
- 输出闭合标志为 true；探针对已闭合轮廓二次调用结果不变。

### clip_end_points_contours_xld

- `Mode='num_points'`：从两端各删除 Length 个点；
  - 若 `2*Length >= 点数`，不输出该轮廓；
  - 探针 5 点折线：Length=1 → 3 点；2 → 1 点；3 → 0 条轮廓。
- `Mode='length'`：沿折线累计欧氏长度，从两端保留距离两端均
  `>= Length` 的点；不插值；
  - 5 点折线（间距 10）：Length=5/10 → 保留点 10,20,30；
    Length=15/20 → 仅保留点 20。
- 输出 Points 少于原轮廓，轮廓数可能减少。
- 裁剪后的闭合标志按首尾点是否相等设置；点/全局属性按保留点截取。

## 测试

- 新增 `vision_tests xldtransform`（`tests/xld_transform_test.cpp`）：
  - 覆盖 5 个算子、open/closed、仿射/投影、二次 close 和
    num_points/length 多种裁剪；
  - 另外检查 num_points=3 返回 0 条轮廓；
  - 结果：**15 checks，0 failure**。
- `ctest -C Release`：**30/30**。
- `vision_ops selftest`：**339 个已注册算子全部 PASS**。

## 限制与未实现

- 本库 XldCont 不记录 contour/polygon 类型，因此
  `affine_trans_polygon_xld` 对任意 XldCont 都执行变换，未复刻
  HALCON 对错误 XLD 类型的报错。
- `close_contours_xld` 的几何约定以“首尾点相等”为主；未针对
  closed 标志为 true 但无重复端点的构造做专项对拍。
- `clip_end_points_contours_xld` 的 length 模式按折线累计长度处理；
  对已闭合轮廓是否沿闭环长度裁剪未对拍。
- 仿射/投影变换只修改坐标；未变换角度等点属性（本批测试也不含属性）。
- 本批未实现其余 XLD 几何/变换算子：
  `gen_parallel_contour_xld`、`polar_trans_contour_xld(_inv)`、
  `crop_contours_xld`、`clip_contours_xld`、`sort_contours_xld`、
  `split_contours_xld`、`union_*` 系列、`regress_contours_xld`、
  `shape_trans_xld`、`segment_contours_xld`、XLD closed-set 集合运算等。

## 当前统计

- 注册 339 / 有实现 339 / 未实现 1877；2D/应用相关 937。
