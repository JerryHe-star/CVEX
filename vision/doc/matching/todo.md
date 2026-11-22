1. educeHalfHalcon 可以使用simd ,或者等价于 cv::resize(src, dst, Size(w/2,h/2), 0, 0, INTER_AREA) ？
2. HalconNoiseEstimate estimateNoiseHalcon(const cv::Mat& gray)  先把 方法抽出成 estimate_noise(Image : : Method, Percent : Sigma) 方式
   （已完成：`match::shapeMatch::EstimateNoise` 公开 API；least_squares/mean
   已按 CIPNoise.c 的选区规则近似实现，least_squares 探针误差 <2%，
   mean 仍有偏差，见 `doc/todo.md` §A5）
3. 删掉 4098-4101 的 gradients()（纯死代码，零风险）
   （已完成 2026-11-18：`createShapeModelImpl` 层循环里的 `gradients(levelImg,...)`
   已删除；改调 `genContoursSkeletonXld` 后行号有变化。）


实现  local_max_sub_pix  edges_sub_pix  local_min_sub_pix threshold_sub_pix lines_gauss

状态（2026-11-18）：

- `threshold_sub_pix`：已完成（`src/region/threshold_sub_pix.*`），
  阶跃 12 点直线 + 高斯斑 25 点闭合轮廓逐点一致。
- `local_max_sub_pix` / `local_min_sub_pix`：已完成
  （`src/region/local_extrema.*`），BLOB 单点位置 facet < 1e-2 px、
  gauss < 2e-3 px。
- `edges_sub_pix`：全部 8 个 Filter 名称均可调用
  （`src/filter/edges_sub_pix.*`）；阶跃图 12 点直线中
  sobel/shen/mshen 逐点一致，canny/deriche1/deriche2/lanser1/lanser2
  偏差 <5e-3 px。BLOB 的复杂链尚未逐链对拍（sobel 仍有碎片化差异）。
- `lines_gauss`：脊线检测与属性已落地（`src/filter/lines_gauss.*`）。
  BLOB 上 HALCON 的 44 个点全部落在 0.5px 内（44/44）；`angle/response/
  width_left/width_right/asymmetry/contrast` 均已写入 XLD 点属性，
  18 组 GAU 剖面的 width/contrast 相对误差 <1e-6。三张 41×21×8 模型表
  （`183BD6BA8/183BDD748/183BE42E8`）已导出为
  `src/filter/line_model_tables.inc`。检测层按 HALCON 的“种子 + 方向连续
  追踪”（`sub_1810B9440`/`sub_1810CA720`）重写：响应取 |特征值| 较大
  的一支（`sub_1810B765B`，light 时取负）、种子为响应 > High 的像素，
  方向表 0x1836F0020/0x1836F0024、每步 3 候选、方向差 ≤π/6，链在
  已访问交叉点处收尾。亚像素坐标按 `sub_1810B765B` 的 Newton 步
  `t=(Ix·s+Iy·c)/(Ixx·s²+2Ixy·s·c+Iyy·c²)` 计算，BLOB 上 36/44 个点与
  HALCON 逐值一致（<1e-4），其余 8 个各向异性点偏差 <0.01px。
  剩余差异：链的分裂位置（10 链/42 点 vs HALCON 44 点，按相邻性还原为 12 条链）。
  另有 2D 响应数值差异：45° 阶跃条上 HALCON 的 response=22.8128，而
  我们按 Hessian 算出的 -λ1=22.4382（1.7%）；同一图上我们与
  `derivate_gauss` 的 xx/xy/yy 逐值一致（≤4e-6），说明 lines_gauss
  内部导数滤波器与 `derivate_gauss` 不同（方向性 mask/离散化差异），
  尚未定位。该差异也是 BLOB 上部分点 response 偏差（最大 20%）与
  追踪种子/分类边界的来源。
