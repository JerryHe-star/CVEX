# vision 项目交接文档（HALCON 20.11 算子复刻）

> 最后更新：2026-12-19（库内已有算子注册 54/54 完成 + 2D 核心迭代至第 86 批；当前状态见文末 §12；逐轮证据链见 doc/todo.md 「接手入口」与 COMPARE_REPORT/FINAL_REPORT）
> 2026-12-18：`vision_ops`/GUI 注册 94→148，分五批把库内已有但未注册的
> 54 个算子全部接入。第 1 批 27 个：灰度/区域形态学、区域裁剪/分区/秩、
> 区域特征与轮廓、XLD 生成/筛选/平滑/多边形；第 2 批 4 个：`union1`、
> `sort_region`、`expand_region`、`interjacent`，新增 `InputKind::Regions`，
> CLI script 与 GUI 均保留区域数组并供下一步使用；第 3 批 9 个匹配算子：
> `create/find_shape_model`、`create/find_scaled_shape_model`、
> `create/find_aniso_shape_model`、`create/find_ncc_model`、
> `adapt_shape_model_high_noise`；第 4 批 4 个平面可变形匹配算子：
> `create/find_planar_uncalib_deformable_model`、
> `create/find_planar_calib_deformable_model`；第 5 批 10 个：
> `union2`/`intersection`/`difference`/`symm_difference`/`complement`、
> `select_shape_proto`、`depth_from_focus`、`select_grayvalues_from_channels`、
> `photometric_stereo`、`derivate_vector_field`。
> 匹配/平面模型均使用进程内 store（handle），支持 `template_file`（模板图/
> 搜索图可分离；CLI `run` 单次进程无状态，需用 `script` 模式 create→find，
> GUI 跨点击保持 store）；二元区域算子通过 `second_file`、Pattern 通过
> `pattern_file` 提供第二区域（空 = 输入图像全图）；3D/多图算子通过逗号分隔
> 的 `images` 文件列表输入（空 = 当前输入图，photometric 会复制 3 份）。
> 另修正 `gray_opening/gray_closing` 包装的平坦圆盘 SE domain（圆外 0 值偏移
> 必须保留，与 HALCON 探针 `flatse5.png` 一致），`gray_erosion`/`gray_dilation`
> 新包装同口径，与 HALCON probe7 逐像素 0 差异。全量缺口见
> doc/HALCON_OPS_GAP.md（当前 454 注册 / 454 有实现 / 1762 未实现）。
> 2026-12-18（2D 核心第 1 批）：新增 Filters/Bit 的 8 个算子
> （`bit_and`、`bit_or`、`bit_xor`、`bit_not`、`bit_lshift`、`bit_rshift`、
> `bit_mask`、`bit_slice`），实现见 `doc/BIT_OPS.md`；`vision_tests bitwise`
> 对 HALCON probe_bit_ops 的 164 条 golden（byte/int1/int2/uint2/int4）全部
> 通过，171 checks 0 failure。
> 2026-12-18（2D 核心第 2/3 批）：Filters/Arithmetic 全部 22 个算子接入。
> 第 1 组 15 个：abs/invert/sqrt/min/max/exp/log/pow/sin/cos/tan/asin/acos/
> atan/atan2；第 2 组 7 个：add/sub/mult/div/abs_diff/scale/gamma。
> 实现见 `doc/ARITH_OPS.md`；`vision_tests arithmetic` 覆盖 148 条 ops golden
> + 8 条 AddImage 混合类型 golden，全部通过（148 ops rows / 8 mix rows /
> 169 checks / 0 failure）；byte 输出精确，非 byte 整数舍入最多 ±1，
> real 输出 1e-5 相对容差。
> 2026-12-19（2D 核心第 4 批）：新增 Filters/Enhancement 4 个
> （scale_image_max/equ_histo_image/emphasize/illuminate）、mirror_image、
> 固定核边缘 3 个（prewitt_amp/kirsch_amp/roberts）；实现见
> `doc/FILTER_ENHANCE_EDGE.md`；`vision_tests enhance` 43 条 golden
> （enhance 28 + edge 15），57 checks，0 failure。
> 2026-12-19（2D 核心第 5 批）：新增 Image/Creation、Access、Format 11 个
> （copy_image/get_image_size/get_image_type/gen_image_const/gen_image_proto/
> gen_image_gray_ramp/change_format/crop_part/get_grayval/set_grayval/
> region_to_label）；实现见 `doc/IMAGE_ACCESS_OPS.md`；`vision_tests imageops`
> 43 checks，0 failure。
> 2026-12-19（2D 核心第 6 批）：新增 Regions/Creation + Access 7 个算子
> （gen_empty_region/gen_checker_region/gen_grid_region/gen_region_runs/
> label_to_region/get_region_points/get_region_runs）；实现见
> `doc/REGION_CREATE_OPS.md`；`vision_tests regioncreate` 21 checks，0 failure。
> 2026-12-19（2D 核心第 7 批）：新增 XLD Access/点云特征 7 个
> （get_contour_xld/contour_point_num_xld/test_closed_xld/
> smallest_rectangle1_xld/area_center_points_xld/circularity_xld/
> compactness_xld）；实现见 `doc/XLD_ACCESS_OPS.md`；`vision_tests xldaccess`
> 20 checks，0 failure。
> 2026-12-19（2D 核心第 8 批）：新增 XLD Creation 3 个
> （gen_contour_polygon_xld/gen_cross_contour_xld/gen_rectangle2_contour_xld）
> 与属性访问 4 个（query_contour_attribs_xld/
> query_contour_global_attribs_xld/get_contour_attrib_xld/
> get_contour_global_attrib_xld）；实现见 `doc/XLD_CREATION_OPS.md`；
> `vision_tests xldcreate` 16 checks，0 failure。
> 2026-12-19（2D 核心第 9 批）：新增 Matching 模型管理层 11 个算子
> （shape/NCC 的 get/set origin 与 get params、clear，
> deformable 的 get/set origin 与 clear）；origin 按 HALCON 语义相对模板
> domain 质心（本库按整图模板中心记录）；`clear` 后句柄失效；详见
> `doc/MATCH_MODEL_MANAGE_OPS.md`；新增 `vision_ops_model_test`
> （`ops_model_manage`）29 checks，0 failure。
> 2026-12-19（2D 核心第 10 批）：新增 XLD 形状特征 10 个
> （elliptic_axis_points_xld/orientation_points_xld/
> eccentricity_points_xld/elliptic_axis_xld/eccentricity_xld/
> height_width_ratio_xld/convexity_xld/smallest_circle_xld/diameter_xld/
> test_self_intersection_xld）；实现见 `doc/XLD_SHAPE_OPS.md`；
> `vision_tests xldshape` 42 checks，0 failure；近圆 diameter 端点存在等价
> 2026-12-19（2D 核心第 11 批）：新增 6 个算子：gen_circle_contour_xld、
> gen_region_contour_xld/gen_region_polygon_xld、get_region_convex、
> paint_region/overpaint_region。圆轮廓采样按弦长步长与方向跨度；
> XLD 多边形转 region 使用亚像素边采样后按行填充；paint 的 margin 用
> inner 边界、Grayval 四舍五入。详见 doc/XLD_REGION_PAINT_OPS.md；
> `vision_tests xldregion` 17 checks，0 failure。
> 2026-12-19（2D 核心第 12 批）：新增 19 个独立区域特征算子
> （area_holes/circularity/compactness/connect_and_holes/contlength/
> convexity/eccentricity/euler_number/height_width_ratio/
> moments_region_2nd*、orientation_region/rectangularity/roundness）。
> region_features 新增 regionFeatureOperator 输出序列；详见
> doc/REGION_FEATURE_OPS.md；`vision_tests regionfeature` 57 checks，
> 2026-12-19（2D 核心第 13 批）：新增 18 个 Transformations/2D
> hom_mat2d 算子（identity/translate/rotate/scale/slant/reflect
> 的 global+local、compose/invert/transpose/determinant/
> to_affine_par、affine_trans_point_2d/pixel）；矩阵按
> [a,b,Tx,c,d,Ty] 存储，transpose 与 HALCON 一样返回 9 元组；
> 详见 doc/HOM_MAT2D_OPS.md；`vision_tests transforms` 40 checks，0 failure。
> 2026-12-19（2D 核心第 14 批）：新增 14 个 Tools/Geometry 算子
> （angle_lx/angle_ll、line_orientation/line_position、
> distance_pp/pl/ps/ss/sl、projection_pl、intersection_lines/
> segments/segment_line、get_points_ellipse）；详见
> doc/GEOMETRY_OPS.md；`vision_tests geometryops` 43 checks，0 failure。
> 2026-12-19（2D 核心第 15 批）：新增 11 个 Image/Features +
> Image/Creation 算子（gray_histo_abs/month_range、gray_projections、
> area_center_gray、elliptic_axis_gray、entropy_gray、
> moments_gray_plane、plane_deviation、gen_image_surface_first/
> second_order、region_to_mean）；详见 doc/IMAGE_FEATURE_OPS.md；
> `vision_tests imagefeatures` 24 checks，0 failure。
> 2026-12-19（2D 核心第 16 批）：新增 5 个 Filters/Smoothing
> 矩形核算子（median_rect、rank_rect、sigma_image、mean_sp、
> eliminate_sp）；探针确认镜像边界、sigma 样本标准差，以及
> eliminate_sp 替换值为 floor(mean)+1 的 HALCON 数值怪癖；
> 详见 doc/SMOOTHING_OPS.md；`vision_tests smoothing` 11 checks，0 failure。
> 2026-12-19（2D 核心第 17 批）：新增 6 个 Region/Contour 几何距离
> 算子（distance_pr/lr/sr、distance_pc/lc/sc）；探针确认到区域
> 像素距离、到线段/轮廓最小最大距离及多测试点输出顺序；详见
> doc/REGION_CONTOUR_DISTANCE_OPS.md；`vision_tests distancerc`
> 17 checks，0 failure。
> 0 failure；区域探针为矩形/带孔矩形/L 形（57 行 golden）。
> 多解，测试对 circle 仅比较 Diameter 值。
> 注意：HALCON 的 `thinning` 是独立 Golay 算子，不是 `skeleton` 的内部
> IPThinning；此前把 `thinning` 计为已实现是误记，现仍列缺口。
> 本轮验证：ctest 99/99、`vision_ops selftest` 全 PASS（454 算子）、
> `vision_tests simple` 55/55、region 全 PASS；script `threshold→connection→
> sort_region→union1` 冒烟通过（分组 45 个，并集后 1 个）；匹配 script
> 分离模板/搜索图测试通过（shape score 0.99894；scaled 在 truth 210,190,
> 0.90,30° 的图上找到 209.82,189.40,0.8996,0.52346 rad，score 0.99645）；
> planar uncalib script 在 truth 210,190,0.90,0.90,30° 的图上得到 homography
> 原点 (209.60,190.26)，score 0.99354；第 5 批 mask 文件/多图/向量场文件
> 输入脚本均 0 failure（complement 补集渲染已按图像范围取反）。
> 2026-12-13（第二批）：`median_image`、`laplace`、`diff_of_gauss`、
> `edges_image`、`points_foerstner`、`erosion1`、`dilation1`、`opening`、
> `closing`、`hit_or_miss`、`auto_threshold`、`fast_threshold`、
> `hysteresis_threshold`、`area_center_xld`、`length_xld`、
> `orientation_xld`、`smallest_rectangle2_xld`、`select_shape_xld`
> 已接入 `vision_ops`/GUI。算子注册表 76→94。`median_image`/`laplace`
> 与 HALCON 逐值对齐；DoG/edges_image/Foerstner 为同族近似，差异见
> doc/FILTER_OPS2.md；形态/阈值见 doc/MORPH_THRESHOLD_OPS.md，XLD 特征见
> doc/XLD_FEATURES.md；速度对比见 doc/BATCH2_SPEED.md（单核绑定：
> median circle 比 HALCON 快约 10×、square 0.80×；laplace 0.98×）。
> median 全掩膜/半径已对齐：circle r=1 十字、r≥2 d²≤r²+r；r=1/2 AVX2、
> r≥3 滑窗直方图；尺寸 < 2r+1 与 HALCON 同样抛异常；内核与掩膜证据见
> doc/MEDIAN_AVX2.md。
> 2026-12-12：XLD 拟合 4 算子（`fit_line_contour_xld` /
> `fit_circle_contour_xld` / `fit_ellipse_contour_xld` /
> `fit_rectangle2_contour_xld`）已实现并接入 `vision_ops`/GUI。
> 新增 `InputKind::Contour`：CLI 用 `--contours contours.csv`，GUI/script
> 自动使用上一次输出的轮廓。line 与 HALCON 逐值一致（含 MaxNumPoints /
> ClippingEndPoints）；circle ≤1e-9；ellipse ≤1e-7；rectangle ≤5e-6
> （XLD float 精度）。算子注册表 67→71；说明见 doc/FIT_XLD.md，测试见
> `vision_tests region` 的 fitXldTest。
> 2026-12-11：骨架算子族（`skeleton` / `gray_skeleton` /
> `junctions_skeleton` / `split_skeleton_lines` / `split_skeleton_region`）
> 已实现并接入 `vision_ops`/GUI。`skeleton` 复用已验证的 IPThinning；
> `gray_skeleton` 按“一次局部判定 + 8 项连通性表”复刻，22 张 HALCON
> 探针图逐像素 0 差；`junctions_skeleton` 用 256 项邻域查表，40 张随机
> 骨架 543 端点/1403 分叉点 0 FP/FN；`split_skeleton_*` 用 L1 距离递归
> 切分，直线（端点无序）/干净 L 形与 HALCON 一致（阶梯拐点允许 1 px 差异）。
> 算子注册表 62→67；说明见 doc/SKELETON_OPS.md，测试见
> `vision_tests region` 的 skeletonOpsTest；速度见 doc/SKELETON_SPEED.md
> （9344×3000：gray_skeleton 293 ms vs HALCON 5059 ms，junctions 6.1 vs
> 8.5 ms，skeleton 251 vs 152 ms；split 单条分支反超 1.2–1.9×，1411 条
> 小分支逐个调用约慢 3×，已提供批量 API）。
> 2026-12-10：HALCON 1D 测量 + 模糊测量算子（`gen_measure_rectangle2` /
> `measure_pos` / `measure_pairs` / `close_measure` / `set_fuzzy_measure*` /
> `reset_fuzzy_measure` / `fuzzy_measure_pos` / `fuzzy_measure_pairs` /
> `fuzzy_measure_pairing`）已实现，语义与 tuple 长度/符号/配对按 HALCON
> 20.11 探针对齐；`E:\test\measure\sample\1.png` 的 4 根粗黑线用
> `fuzzy_measure_pairs`（size 模糊函数）得到 4 对（宽度
> 15.10/14.38/14.13/15.41 px），与 HALCON 一致。算子注册表 52→62；
> 说明见 doc/METROLOGY.md §3.5/§3.6，测试见 `vision_tests metrology` 的
> measureOpsTest / fuzzyMeasureTest；速度对比见 doc/MEASURE_SPEED.md
> （单张流程快 7–80 倍；稳态轴向/近轴 0.6–0.7× HALCON 耗时，旋转 ~1.1×；
> 近轴角度自动吸附、任意角度第 2 次 measure 起用懒加载采样表）。
> 2026-12-08：2D Metrology 10 个算子（metrology model / 四种形状 add /
> apply / get_result / get_result_contour）已实现并纳入
> `vision_tests metrology`（4 个形状 HALCON golden），算子注册表 42→62；
> 实现说明见 doc/METROLOGY.md。
> 2026-12-08：25 个简单算子（zoom/crop/reduce、mean_image、灰度形态学、
> binary_threshold、gen_*、圆形态学、smallest_*、area_center）已实现并纳入
> `vision_tests simple`（55 项 HALCON golden），算子注册表 19→42；
> 详见 doc/todo.md「2026-12-07 任务：简单算子批次」。
> Shen-Castan 递归指数滤波 + facet 选点，随机图 golden 纳入测试；
> 详见 §11 与 doc/todo.md §F）
> 代码根目录：`D:\Repos\ThirdParty\shape_based_matching\vision`
> 反编译/探针资产：`D:\Repos\ThirdParty\rea\_work\`
>
> 给下一个接手的人/AI：先读 §1–§3，再按 §8 选任务。所有数值结论都以
> HALCON 20.11 golden 对拍为准，不要凭经验改默认值。

---

## 0. 项目目标与硬性约束

**目标**：把 HALCON 20.11 的 region 算子逐值/逐 run 复刻到一个不链接
HALCON 的 C++ 库 `vision_core` 中，并用真实 HALCON 输出做 golden 对拍。

**硬性约束**：

1. 永远用中文回复用户。
2. **不要修改 `shape_based_matching/matching/`**（用户明确要求“matching 先不动”）。
3. 不许猜参数。默认值、取整、边界、坐标约定必须先查反编译或探针。
4. 保持 HALCON 的数值行为，不做“更精确”的替换。
5. 行为改动必须过 golden：`vision_tests region` + `ctest` 全绿。
6. 代码修改总结按 `CLAUDE.md` 的格式：先列文件，再按文件列功能+可点击行号。

---

## 1. 快速上手

### 1.1 构建

```bat
cmd /c "D:\Repos\ThirdParty\shape_based_matching\vision\build.bat"
```

等价手工命令（VS2022 x64 + OpenCV 4.13）：

```bat
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 ^
      -DOpenCV_DIR="D:/Repos/Projects/CVEX/ThirdParty/opencv/opencv-4.13.0/build"
cmake --build build --config Release --target vision_tests
rem 匹配族（可选，单独一个库 + 三个对照程序）
cmake --build build --config Release --target vision_matching
cmake --build build --config Release --target matchTest planarDeformTest morphTest
```

产物：

- `build\lib\Release\vision_core.lib`
- `build\lib\Release\vision_matching.lib`（匹配族）
- `build\bin\Release\vision_tests.exe`
- `build\bin\Release\matchTest.exe` / `planarDeformTest.exe` / `morphTest.exe`

MFC 界面 `match_tool` 也在 vision 的 CMake 里（源码仍留在仓库根目录
`MatchTool/`，`vision/MatchTool/CMakeLists.txt` 只做接线）。它需要 MFC
组件 + 能识别 `Visual Studio 18 2026` 生成器的 CMake，所以单独用
`vision/build_matchtool.bat`（会挑装了 atlmfc 的工具集、用 VS 自带的 CMake）：

```bat
D:\Repos\ThirdParty\shape_based_matching\vision\build_matchtool.bat
rem 等价：
rem   cmake -S vision -B vision\build-mfc -G "Visual Studio 18 2026" -A x64
rem   cmake --build vision\build-mfc --config Release --target match_tool
```

产物 `vision\build-mfc\bin\Release\match_tool.exe`。VS2022 Community 没有
atlmfc，用 `build.bat` 配置时只会打印「跳过 match_tool」，不影响
`vision_core` / `vision_tests`。

> Git Bash 里 `cmd //c` 必须给 bat 的**绝对路径**；相对路径偶尔会报
> “不是内部或外部命令”。shell 的 cwd 在多次调用之间可能被重置到
> `D:\Repos\ThirdParty\rea`，命令里最好显式 `cd` 或写绝对路径。

### 1.2 测试

```bat
build\bin\Release\vision_tests.exe region
build\bin\Release\matchTest.exe --selftest
build\bin\Release\morphTest.exe --selftest
ctest --test-dir build -C Release
```

`region` 子命令会跑（2026-11-15 实测 stdout 摘要，与 `tests/data/` 的
golden 文件一一对应）：

```text
inner_circle golden: 260 shapes, worst |err|=0
convex golden: 260 shapes
rect2 golden: 408 shapes
select_shape golden: 38 regions, 226 cases
region ops/proto golden: conn=36 union=7 u2=3 cont=18 val=882 sel=210
region fuzz golden: cont=2000 cout=2000 dist=2021
region ops2 golden: 6926 ops, 6 threshold errors
region contour golden: 300 shapes, 2110 digests
golden shapes: 37, features/shape: 64, exact(1e-6): 2368/2368
REGION PASS all
```

展开说明：

- 64 特征 ×37 区域 = **2368/2368**（1e-6）
- `select_shape` 38 区域 ×226 组
- `inner_circle` 260、`convex` 260、`gen_rectangle2` 408
- `select_shape_proto` 882 个值 + 210 组筛选
- `connection` 36 组、`union1` 7 组、`union2` 3 组
- `contlength` 18 个形状 + 若干退化边界
- 随机 fuzz：2000 区域（CONT 2000、外轮廓 COUT 2000、DIST 2021）
- 新算子 golden：300 区域 ×6926 组
  `intersection/difference/symm_difference/complement/fill_up/fill_up_shape/
  boundary/skeleton/threshold`
- 轮廓 golden：300 区域 `get_region_contour`（18 238 点）/
  `gen_contour_region_xld` 三种模式 + 2110 组生成/裁剪
- `distance_transform` golden：`tests/data/ops4_golden.txt` 的 `DT_RUN` 段
  （24×16，3 metric × 2 `Foreground` = 2304 值）+ 9×9 单种子表 + fg 全幅
- `dyn_threshold` golden：`tests/data/filters_golden.txt` 的 `DYN2` 段
  （12×6，4 种 LightDark × Offset ∈ {−5,0,5} = 12 组）
- `binomial_filter` golden：同一文件的 `BINOMIAL` 段
  （9×9 冲激响应，k=3..15 共 6 组）

`vision_tests region` 当前共 **291 条 `PASS`**，末尾为
`REGION PASS all`。2026-11 新增的 golden 包括：
`smooth_image` deriche2 随机图（3 个 Alpha 逐字节）、
`deriche2_amp_golden.txt`（幅值 2897/4096 逐值）、
`lines_attrs_golden.txt`（width/contrast/asymmetry/response）、
`lines_gauss` 位置/覆盖与 dark 路径（暗线 1×16 点、位置 7.5290）、
以及 `noise2_golden.txt`
（UNI/GAU/LOW × 四方法 × P10/25/50）。

### 1.3 基准

```bat
cd /d D:\Repos\ThirdParty\rea\_work\rt_probe
set HALCON_SINGLE_THREAD=1
bench_vision.exe bench_shapes.txt 5 > bvA.txt
bench_halcon.exe bench_shapes.txt 5 > bhA.txt
bench_vision.exe bench_shapes.txt 5 > bvB.txt
bench_halcon.exe bench_shapes.txt 5 > bhB.txt
bench_vision.exe bench_shapes.txt 5 > bvC.txt
bench_halcon.exe bench_shapes.txt 5 > bhC.txt
python agg_best.py          rem 每轮 best-of-5，再跨 3 轮取 best
```

- `bench_shapes.txt`：300 个大区域 / 11.1M 像素。
- 小区域集用 `sel_shapes.txt`（38 个形状，SHAPE/RUN 格式）。
- 输出格式：`VISION|HALCON  <op>  <总时间 ms>  <每区域 µs>`
  （`threshold_4MP` 的第二列/第三列是整幅图的 ms）。
- **机器负载会让结果波动 2–4×**。HALCON 和本库要交替跑、取 best-of-5
  × 3 轮，不要拿单次数字下结论。
- `agg_best.py` 会打印 `op / vision µs / halcon µs / 倍率`，可直接贴到
  §2.3 的表格。


### 1.4 重新生成 golden

以 `select_shape_proto` / `connection` / `contlength` 为例：

```bat
cd /d D:\Repos\ThirdParty\rea\_work\rt_probe
ssp_probe.exe
copy ssp_golden.txt D:\Repos\ThirdParty\shape_based_matching\vision\tests\data\
```

- `ssp_shapes.txt`：18 个确定性形状（矩形、圆盘、环、L、十字、棋盘、
  斜链、双分量、随机 blob 等）。
- `ssp_golden.txt`：`UNION / CONNN / CONN / U2N / U2 / CONT / VAL / SEL`
  七类记录。
- 探针源码：`rt_probe\ssp_probe.cpp`；构建脚本模式见 `build_ssp.bat`。

随机模糊回归（contlength / 外轮廓 / distance_contour）：

```bat
cd /d D:\Repos\ThirdParty\rea\_work\rt_probe
region_fuzz_probe.exe region_fuzz_golden.txt
copy region_fuzz_golden.txt D:\Repos\ThirdParty\shape_based_matching\vision\tests\data\
```

- 固定种子 `20261115`，2000 个区域（10 类构型：矩形并集、椭圆、
  噪声、8 连通游走、棋盘、斜台阶、环、孔内孤岛、线段、缺口条带；
  含负坐标与 ±1200 的大坐标）。
- `CONT` = HALCON `contlength`；`COUT` = `get_region_contour` 去重像素集
  的 count + FNV-1a(64)；`DIST` = 轮廓点集上的 double `sqrt(minSq)`
  （不要用 `distance_rr_min` 的 float 输出当 golden）。
- 探针源码：`rt_probe\region_fuzz_probe.cpp`（`build_region_fuzz.bat`）。

新算子（集合/fill_up/boundary/skeleton/threshold）golden：

```bat
cd /d D:\Repos\ThirdParty\rea\_work\rt_probe
region_ops2_probe.exe region_fuzz_golden.txt region_ops2_golden.txt
copy region_ops2_golden.txt D:\Repos\ThirdParty\shape_based_matching\vision\tests\data\
```

- 以 `region_fuzz_golden.txt` 的前 300 个区域为输入；每个输出记录
  runs count + FNV-1a 哈希 + area，threshold 的图像以 `IMG/PX` 记录。
- `sem_probe.cpp` 是语义探针（boundary 三种模式、fill_up 孔洞、补集、
  阈值截断/NaN/多通道/domain），不是 golden 生成器。
- 探针源码：`region_ops2_probe.cpp`（`build_ops2.bat`）、
  `sem_probe.cpp`（`build_sem.bat`）。

区域轮廓/生成/裁剪 golden：

```bat
cd /d D:\Repos\ThirdParty\rea\_work\rt_probe
region_contour_probe.exe region_fuzz_golden.txt region_contour_golden.txt
copy region_contour_golden.txt D:\Repos\ThirdParty\shape_based_matching\vision\tests\data\
```

- 轮廓：300 区域逐点记录 `get_region_contour` 与 XLD center/border/border_holes；
  生成/裁剪：`PT/LINE/POLY/CLIP/CLIPREL` 记录 runs count + FNV。
- 语义探针：`cont_gen_probe.cpp`（`build_cont_gen.bat`），含 border/
  holes/单像素/多边形填充等人工小例。
- 源码：`region_contour_probe.cpp`（`build_region_contour.bat`）。

---

## 2. 当前完成度（2026-11-15 复核）

### 2.0 复核记录

| 检查 | 命令 | 结果 |
|---|---|---|
| 构建 | `build.bat` | Release 构建成功（`vswhere` 提示可忽略） |
| region 全量回归 | `vision_tests.exe region` | **REGION PASS all**（166 条 PASS） |
| CTest | `ctest --test-dir build -C Release` | **3/3**（morphology / core_types / region） |
| 性能 | `bench_vision` / `bench_halcon` 交替 3 轮（每轮 best-of-5） | 见 §2.3 |

本轮原始输出：`rea\_work\rt_probe\region_selftest_latest.txt`、
`bv{A,B,C}.txt`（本库）、`bh{A,B,C}.txt`（HALCON）、
汇总脚本 `agg_best.py`（每轮取 best，再跨轮取 best）。

### 2.1 已实现算子清单

**Region 分类（本轮全量回归覆盖）**

| 组 | HALCON 算子 | 本库 API | 对拍结果 |
|---|---|---|---|
| 特征 | `region_features`（64 个） | `regionFeature` / `regionFeatures` / `regionFeatureNames` | 37 区域 ×64 = **2368/2368**（1e-6） |
| 筛选 | `select_shape` | `selectShape` | 38 区域 ×226 组，下标全等 |
| 筛选 | `select_shape_proto`（7 关系特征） | `selectShapeProto` / `selectShapeProtoValue` | **882** 值 + **210** 组筛选全等 |
| 变换 | `shape_trans`（9 模式） | `shapeTrans` | Oracle 对拍 + doc §3；3 处已知差见 §6 第 5 条 |
| 几何 | `smallest_circle` / `inner_circle` / `smallest_rectangle2` / `inner_rectangle1` / `elliptic_axis` / `orientation_region` / `area_center` / `border` | `smallestCircle` / `innerCircle` / `smallestRectangle` / `innerRectangle1` / `ellipseAxis` / `orientationRegion` / `areaCenter` / `border` | `inner_circle` 260/260 逐值（worst \|err\|=0）；其余经 2368 特征值间接覆盖 |
| 凸包 | `convex` | `convexHullRegion` / `convexHullPoints` | 260/260 逐 run |
| 连通 | `connection`（4/8） | `connection` / `connectedComponents` | 36/36 组逐 run |
| 集合 | `union1` / `union2` | `union1` / `union2` / `unionRegions` | 7/7、3/3 逐 run |
| 集合 | `intersection` / `difference` / `symm_difference` / `complement` | `intersection` / `difference` / `symmDifference` / `complement` | 300 对 + 60 组补集结合律 + tuple/满平面 API |
| 填充 | `fill_up` / `fill_up_shape` | `fillUp` / `fillUpShape` | 300 / **4320** 组（9 特征 × 多范围 × 120 形状） |
| 边界 | `boundary`（inner/outer/inner_filled） | `boundary` | **900** 组逐 run |
| 骨架 | `skeleton` | `skeleton` / `thinRegion`（共用 `regionMorph::Thinning`） | 300 组逐 run |
| 阈值 | `threshold`（byte/int1/int2/uint2/int4/real） | `threshold` | 7 种图像 ×44 组 + 6 组 3100 错误分支 |
| 轮廓 | `get_region_contour` | `regionContour` | 300 区域 **18 238 点**逐点 |
| XLD | `gen_contour_region_xld`（center/border/border_holes） | `genContourRegionXld` | 300×3 逐点 |
| 生成 | `gen_region_points` / `gen_region_line` / `gen_region_polygon` | `genRegionPoints` / `genRegionLine` / `genRegionPolygon` | 60 / 400 / 150 组逐 run |
| 裁剪 | `clip_region` / `clip_region_rel` | `clipRegion` / `clipRegionRel` | 300 + 600 组逐 run |
| 绘制原语 | `gen_circle` / `gen_rectangle1` / `gen_rectangle2` / `gen_ellipse` | `genCircle` / `genRectangle1` / `genRectangle2` / `genEllipse` | `gen_rectangle2` 408/408；其余由 shape_trans 覆盖 |

**Morphology / Filters / 3D Reconstruction（早期完成，本轮未重跑）**

| 分类 | 已实现算子 | 状态 |
|---|---|---|
| Morphology | `erosion_circle`、`dilation_circle`、`opening_circle`、`closing_circle`、`erosion_rectangle1`、`dilation_rectangle1`、`opening_rectangle1`、`closing_rectangle1`（HALCON `thinning` 是独立 Golay 算子，仍未实现） | `morphology_selftest` 通过 |
| Filters | `derivate_gauss`、`derivate_vector_field` | 既有分析文档 + 示例 |
| 3D Reconstruction | `photometric_stereo`；`depth_from_focus`、`select_grayvalues_from_channels` | 既有分析文档 + 示例 |

**尚未实现**（不要误认为已完成）：HALCON `thinning`（独立 Golay 算子，与
`skeleton` 内部 IPThinning 不同）；`region_features` 的 `neighborhood=4` 口径；
`sort_region` 的并列键顺序（`'character'` 已实现，见 §11.7）；
`select_shape_std` 的 `'rectangle2'`；`select_contours_xld` 的
`maximum_extent`；XLD 侧 `split_contours_xld`；`zoom_image_factor` 非二进制
比例（0.7/1.3 等）的定点权重细节（±1 gray）；HALCON `gen_disc_se` 的椭球
SE 值公式（本库 `gray_opening/gray_closing` 接收 SE 图像，GUI 用平坦圆盘）；
Metrology 的 `get_metrology_object_measures`/`get_metrology_object_model_contour`/
`align_metrology_model`/序列化、世界坐标（camera_param/plane_pose）、
`instances_outside_measure_regions` 完整校验、圆弧结果轮廓。

**已实现**（同批，见 §11）：`sort_region`（6 点模式）、`rank_region`、
`partition_rectangle`、`select_shape_std`（2 模式）、
`select_contours_xld('contour_length')`、`smooth_contours_xld`、
`gen_polygons_xld('ramer')`、`length_xld`。

### 2.2 精度对拍口径

- region 结果按 **run（`row/cb/ce`）逐条**、轮廓按**逐点顺序**、
  浮点特征按 **1e-6 相对误差**比较；**没有“差不多”的容差档**。
- `region_features` 的唯一非零误差来自浮点累加顺序，仍在 1e-6 内。
- 已知非逐值一致项集中在 `shape_trans`（`inner_center` 差 1 px、
  `ellipse` 面积 129 vs 121、极小圆 2×2 vs 2×1），见 §6 第 5 条与
  doc §6.2。
- 生成 golden 时必须保持 §4.3 的 `distance_contour` double 口径，否则会
  出现“差 1 个像素”的假失败。

### 2.3 性能现状（300 大区域，与 HALCON 交替，best-of-5 × 3 轮）

测试条件：本机、Release x64、`bench_shapes.txt`（300 区域 / 11.1M 像素）；
每个进程 `passes=5`，`bench_vision` / `bench_halcon` 交替跑 3 轮
（V→H→V→H→V→H），下表取“每轮 best-of-5 再跨轮 best”，括号内是三轮
极差；HALCON 20.11 标准版，口径 `set HALCON_SINGLE_THREAD=1`。
**机器负载会让单次结果波动 2–4×**，不要拿单次数字下结论。
HALCON XL 的公平基线见 §2.4（两版速度基本相同）。
单位：µs/区域（`threshold` 为每幅 4 MP 图像的 ms）。

| 操作 | 本库 | HALCON 20.11 | 倍率（本库/HALCON） |
|---|---:|---:|---:|
| 64 特征一次扫描 | 878 (878–885) | 10731 (10731–10810) | **0.08×（约 12× 更快）** |
| 5 特征一次扫描 | 15.8 (15.8–15.9) | 22.1 (22.1–22.3) | **0.71×（本轮 contlength/compactness 提速）** |
| contlength | 14.7 (14.7–14.9) | 21.3 (21.3–21.7) | **0.69×（本轮：翻转流扫 + 无孔免填）** |
| compactness | 15.1 (15.1–15.2) | 21.6 (21.6–21.7) | **0.70×** |
| convexity | 7.1–7.3 | 4.8 (4.8–6.4) | **1.28×（本轮：流式栅格化 + 单 vector 凸包顶点）** |
| rectangularity | 11.0–11.7 | 11.6 (11.6–12.4) | **1.01×（本轮：genRectangle2 去中间缓冲）** |
| roundness / dist_mean | 10.4 | 12.6 | **0.83×（本轮：按列区间 sqrt，去掉 hypot）** |
| rect2_len1 | 6.5 | 4.9 | **1.34×** |
| max_diameter | 5.4 | 4.5 | **1.22×** |
| inner_radius | 495 (旧 620) | 451 | **1.10×（腐蚀缓冲复用）** |
| inner_width | 283 | 4350 | **0.07×（本库快约 15×）** |
| moments_i1 / psi4 | 1.9 | 113 | **0.02×（本库快约 60×）** |
| connect_num | 1.6 | 3.2 | **0.50×** |
| euler_number | 11.4 | 19.3 | **0.59×** |
| connection（逐区域） | 3.2 | 2.0 | 1.62× |
| union1（300 个） | 1.19 | 1.0 | **1.19×（本轮：乒乓缓冲按线程复用，消除 2×588 KB 缺页）** |
| union2（前后两半） | 2.9 | 5.3 | **0.54×** |
| intersection / difference | 2.2 / 2.6 | 2.6 / 2.8 | **0.81× / 0.88×（本轮去冗余 normalize）** |
| symm_difference | 6.2 | 5.2 | **1.15×（本轮单遍按行 XOR）** |
| fill_up / fill_up_shape(area) | 8.8 / 9.5 | 8.3 / 11.4 | 1.06× / **0.83×** |
| boundary inner / outer | 3.1 / 4.9 | 6.2 / 6.9 | **0.50× / 0.71×（本轮更快）** |
| boundary inner_filled | 107–123 | 96–119 | **0.9–1.2×（本轮位图构造）** |
| skeleton | 357–372 (旧 520–585) | 272–274 | **1.3×（本轮偏移候选 + 分支判定）** |
| get_region_contour | 21–26 (旧 148–160) | 23–37 | **0.6–0.95×（本轮更快：east/west 整段走 + 共享输出）** |
| clip_region（半 bbox） | 3.1–3.6 | 2.4–3.0 | 1.1–1.4× |
| threshold 4 MP（ms/幅） | 3.66–3.72 (旧 8.8–9.1) | 3.4–6.7 | **1.0–1.1×（本轮翻转位提取 + tzcnt + 行缓冲）** |
| proto covers / fits / distance_dilate | 67.9 / 44.6 / 17.5 | 49.6 / 39.9 / 11.5 | 1.37× / 1.12× / 1.52× |
| select_shape（area+circularity） | 1.14 | 0.50 | 2.27× |
| 小区域 64 特征（`sel_shapes.txt`） | 24.8 | 31.4 | **0.79×（更快）** |

换算到每批 300 个区域：`features64` 约 **0.26 s vs 3.2 s**；
`contlength` 约 **4.4 ms vs 6.4 ms**。

**关键认知（2026-11-15 用 `halconxl.dll` 实测修正）**：HALCON 标准版是
6 字节 int16 游程、XL 是 12 字节 int32 游程（§2.4 有二进制证据），但
**XL 与标准版速度基本相同，有些算子 XL 更快**。所以“本库用 12 B 游程
所以慢”的旧结论**不成立**，剩余差距全部是算法/代码生成（HALCON 的关键
热循环是 AVX2 向量化的——但要逐算子确认：`threshold` 的掩码确实用 AVX2，
`skeleton` 的 AVX2 只出现在网格初始化，判定仍是标量（见 §2.4 / §4.7）。

**本轮性能小结**（倍率按 `halconxl.dll` 公平基线）：

- 已经**快于** HALCON XL 的项目：64 特征整扫（11×）、`inner_width`（15×）、
  矩不变量（60×）、`connect_num`/`euler`、`union2`、`fill_up_shape`、
  `boundary inner/outer`（2× / 1.4×）、`get_region_contour`（1.1×）、
  `contlength`/`compactness`（0.77×）、`roundness`/`dist_mean`（0.81×）、
  5 特征（0.78×）、`intersection`（0.81×）、`difference`（0.88×）、
  `rectangularity`（1.01×）、`threshold`（1.06×）、小区域 64 特征。
- **同量级（≤1.5×）**：`inner_radius`（1.10×）、fill_up、boundary
  inner_filled、clip_region、proto covers/fits、distance_dilate、
  `symm_difference`（1.15×）、`max_diameter`（1.22×）、
  `convexity`（1.28×）、`rect2_len1`（1.34×）、`skeleton`（1.35×）。
- 仍明显偏慢、值得继续优化：`select_shape` 2.8×（绝对值 1 µs）、
  `skeleton` 的清理趟、`fill_up` 1.1×、`rect2_len1` 1.34×。

### 2.4 HALCON XL 对照（2026-11-15，二进制级证据）

本机装的是完整 HALCON 20.11，同时带 XL 变体：
`bin\x64-win64\halconxl.dll`（64.4 MB）、`halconcppxl.dll`、
`halconxl.lib`、`halconcppxl.lib`、`hdevelopxl.exe`。XL 不是标准版的
license 开关，而是**一套独立 DLL**，导出表与标准版完全一致（3977 个）。

**怎么跑起来**（本轮新增，可复现）：

```bat
cd /d D:\Repos\ThirdParty\rea\_work\rt_probe
build_xl_probe.bat          rem 输出 xl_probe_xl.exe（链接 halconxl.lib）
xl_probe_xl.exe             rem -> halcon_xl=true，version=20.11
build_bench_halconxl.bat    rem 输出 bench_halconxl.exe
bench_halconxl.exe bench_shapes.txt 5
```

**RL 头部与游程宽度（反汇编 `HRLMergePacked`）**：

| | 标准版 | XL |
|---|---|---|
| 游程数 | `[rl+4]` int32 | `[rl+8]` int64 |
| 游程数组 | `[rl+0x118]` | `[rl+0x130]` |
| 每游程步长 | `3*count*2` → **6 B** | `3*count*4` → **12 B** |
| RL 结构大小 | 0x120 | 0x138 |
| 坐标打包掩码 | `0xffff7fff` | `0xbfffffff` |

**同一份源码**：`HRLUnion` 在两个 DLL 里逐指令相同（只有 `call` 目标
地址不同），改的只是 `HRLMergePacked` 等底层按 6 B/12 B 取游程。
`HLRRegion` 的字段整体后移 0x18 字节，正好是“count 变 8 字节 + 对齐”。

**性能对照（同一台机器，300 区域/11.1M px，best-of-5）**：

| 操作（µs/区域） | 本库 | HALCON XL | HALCON 标准版 |
|---|---:|---:|---:|
| 64 特征整扫 | 876 | 9946 | 10731 |
| contlength | 14.9 | 19.3 | 21.3 |
| compactness | 15.2 | 19.8 | 21.6 |
| roundness / dist_mean | 10.4 | 12.8 | 12.6 |
| convexity | 7.3 | 5.6 | 4.8 |
| rectangularity | 11.7 | 11.5 | 11.6 |
| intersection / difference | 2.2 / 2.6 | 2.7 / 2.9 | 2.6 / 2.8 |
| symm_difference | 6.2 | 5.4 | 5.2 |
| connection | 3.2 | 2.2 | 2.0 |
| union1 | 1.19 | 1.0 | 1.0 |
| union2 | 3.2 | 4.7 | 5.3 |
| fill_up | 9.2 | 8.3 | 8.3 |
| skeleton | 374 | 277 | 283 |
| get_region_contour | 21–26 | 24–37 | 31–33 |
| threshold 4 MP（ms） | 3.66–3.72 | 3.45–3.48 | 3.1–3.6 |

结论：**12 B 游程不是差距来源**。`IPThinning` 入口按 CPU 特性在 3 个
实现间分派，但 `sub_1827DE540` 里的 `vmovdqu ymm1` / `xmm6..xmm15`
只用于**网格初始化/常量填充**（疑似早期把这段当成判定内核，是误判）；
细化判定本身是标量分支树。本库按同一数据布局重写后 skeleton 从
1.9–2.1× 降到 **1.3×**（见 §2.3 / §4.7）。

### 2.5 四个新算子：精度/速度（2026-11-17）

`edges_sub_pix` / `distance_transform` / `gen_contours_skeleton_xld` /
`estimate_noise` 的 HALCON 侧基线与 golden 见
`doc/halcon_edges_noise_dist_skeleton_trans.md` §8。要点：

| 算子 | 实现 | 精度 | 速度（4.2 MP，单线程 vs XL 默认线程） |
|---|---|---|---|
| `distance_transform` | `hv::distanceTransform`（`src/region/distance_transform.*`） | 3 metric × 2 `Foreground` 共 **2304/2304** 值 + 9×9 单种子 **81/81** | city-block 14.3 vs 11.0 ms（**1.30×**）；chessboard 15.4 vs 12.9（**1.19×**）；octagonal 17.5 vs 16.7（**1.04×**） |
| `estimate_noise` | `vision_matching` 的 `match::shapeMatch::EstimateNoise` | 四方法均已实现：`foerstner` 逐值；`immerkaer` 结构图/UNI/LOW 逐值（GAU 差 0.31%）；`least_squares` 结构带 P10 逐值、P25/P50 rel≤0.001（内部 worker 逐位验证；仅剩 amp 最后 3.7% 的 ±1）、纯噪声 ≤0.005；**`mean` 已逐值闭环（结构图 P10/25/50 rel=0.000，UNI/GAU/LOW 0.000–0.004）**：byte CD 表（45°=4/3）+ 导数轴递推/prologue + 选区 1px 裁剪 | foerstner 50.3 vs 49.7 ms（**1.01×**）；immerkaer 14.0 vs 5.1（**2.72×**） |
| `edges_sub_pix` | `hv::edgesSubPix`（`src/filter/edges_sub_pix.*`），8 个 Filter 名称均可调用（2026-11-29：'shen' 已改用 Shen-Castan 递归指数滤波 g[d]=sign(d)E^(|d|-1)、s[d]=(1-E)²/(1+E)E^|d| + facet 选点，随机图 golden 4/4 为 1 链/16 点，位置误差 <=2.2e-2 px；'sobel_fast' 随机图 4/4 链数/点数/逐点坐标 <=2e-6 一致，仅开链方向归一到遍历歧义） | STEP 12 点：sobel/shen/mshen 逐点，其余 <5e-3 px；BLOB shen 1 链/21 点（同一圆环，循环对齐 <0.05 px）；随机图 shen 4 例 1 链/16 点（<=3e-2 px，含开口链方向归一化）；BLOB sobel_fast 1 链/13 点逐点逐序（<=2e-6）；BLOB plain sobel 的 facet 精确路径（20 链/68 点）未实现 | 只有 XL：canny 34.4、sobel 22.0、deriche2 45.6、lanser2 48.2、shen 40.7 ms |
| `gen_contours_skeleton_xld` | `hv::genContoursSkeletonXld`（`src/region/contour_skeleton.*`） | T 形 3 条/32 点、`Length` 过滤；大/小 T 与 ops4 SKEL 逐点 | 未做 4.2 MP 计时；XL 3.77 ms（len=1） |

`distance_transform` 的 octagonal 权重本轮已反推闭环（4 邻域 1、对角 2、
马步 2，前向/后向两遍），不再是未闭环项。

### 2.6 视角缓存（views 跨 find 复用，2026-11-18）

问题：`views`/`viewBuilt` 原来是 find 的局部对象，同一个模型反复 find 时
每次重建同样的视角。整圈模型（188×120 模板，nA=344/172/86/43）实测
**每次 find 建 135 个视角**。

实现（`shapeMatch.cpp`）：

- `ShapeModel::viewCache`（`mutable shared_ptr<ViewCache>`，[shapeMatch.h:153](D:/Repos/ThirdParty/shape_based_matching/vision/src/matching/shapeMatch.h#L153)）；
- `ViewCache` 键 = **(层, 角度, 行尺度, 列尺度)**（精确 double），
  `std::map` + 互斥量，上限 20000 条；构建在锁外，插入在锁内；
- find 内仍保留 `views[l][idx]` + `viewReady` 的**无锁读**（per-find 去重），
  只是 miss 时先查全局缓存；
- `SBM_NO_VIEW_CACHE=1` 可退回“只在本次 find 内复用”（A/B 用）。

实测（`_work/rt_probe/bench_views.cpp`，752×480 搜索图，360° 模型，5 次 find）：

| | 第 1 次 | 稳态 4 次 | 每次建视角 |
|---|---:|---:|---:|
| 缓存关闭 | 2.9 ms | 1.8–2.0 ms | 155–179 |
| 缓存开启 | 3.9 ms（含首次建缓存） | **1.4–1.9 ms** | **0**（`mcnt=0`） |

稳态快 **约 13%**；`view` 计时在多线程下是各线程墙钟之和（偏大），
单线程 `OMP_NUM_THREADS=1` 时缓存命中后 `view=0.0 ms`、`build=0.0 ms`。

**本轮据此做的改动**：

1. `get_region_contour`：位图 → run 行索引 + 4 邻域状态机（160 → 64–129 µs）；
   本轮再改 4 条：每步方向判定压成 64 项 LUT（`d` × 4 邻域位）、
   east/west 整段走（一次跨完一段水平裂缝）、`pairBits` 返回 2 个位、
   所有分量直接追加到同一个输出 vector 并按 bbox 周长预分配。
   **64–129 → 21–26 µs（HALCON XL 28–37，已反超）**。
2. `threshold`：**按 `IPBRLThresh` 反编译重写 byte/int1 路径**（RVA
   0x2997F20，运行时按 CPU 分派到 AVX2 `sub_1829C6C80` / SSE
   `sub_1829C2700` / 标量 `sub_182999000`）。现在：SSE2
   `min(lo,v)==lo && max(hi,v)==hi` 出 16 位掩码拼 64 位 → 每行
   256 B 位图 → 64 位 `bsf` 两两配对产 run（跨字 carry），不再建掩膜、
   不再有两遍扫描。8.8–9.1 → **6.1–7.0 ms**（同进程 A/B 比旧路径快 25%；
   HALCON XL 4.1–6.7 ms，XL 自身波动大，约 1.0–1.4×）。
3. `skeleton`：候选缓冲改成 **int32 网格偏移**（HALCON `sub_1827DE540`
   的 `v20` 就是 `int32 offset` 数组），主判定改回**分支树**
   （`CIPSkel.c LABEL_48` 原链，含早退），清理两趟保留 3^8 LUT；
   候选仍由相邻两行 run 区间求交产生，cells/输出整字跳零。
   520–585 → **357–372 µs**（vs XL 272–274，约 1.3×）。
4. 正确性：基准集 300 个形状上 `get_region_contour` 与 HALCON
   **逐点哈希 300/300 一致**；`fromMask` 在 20×20×11 组随机尺寸/密度
   掩膜上往返逐像素一致（`bench_threshold.exe`）。
5. 凸包：`rowExtremePoints` 本来就按 `(row,col)` 有序，去掉 `std::sort`
   改用“y 主序”单调链（300 个基准形状顶点集 0 差异）→
   `rect2_len1` 18.4 → 6.6 µs、`max_diameter` 17.3 → 5.5 µs。
6. `boundary` inner/outer：输出直接写 `vector<Run>` 并以
   `assumeNormalized=true` 构造，删掉逐 run `addRun` 和末尾的
   `normalize()`（它对已排序输出仍会整块排序）；3 元素排序手写。
   inner 9.3 → 3.1 µs、outer 12.5 → 4.9 µs（**均快于 HALCON**）。
   `inner_filled` 改 bbox 位图 + 整字跳零扫行，107–123 µs
   （HALCON 96–119，基本持平）。
7. 形态学 `erodeSE` / `dilateSE`：每个 SE 行原来各建一个 `Region`
   （vector 分配 + 通用 union/intersect），改成**三块预分配缓冲**上
   原地做行腐蚀/膨胀 + 行交/并（HALCON `HRLMinkowskiSub2` 也是
   预分配 RL 后逐行原地求交）。`inner_radius`（9.6 次腐蚀 × ~100 SE 行）
   615 → **497 µs**（HALCON XL 445，**1.12×**）；`opening/closing_circle`
   同样受益（无单独基准，由 `morph --selftest` 覆盖）。
8. `contlength`：原来每对相邻行把两行游程的 4×N 个事件列 `std::sort` +
   `unique`，再对每个事件做 4 次二分查找。改成 **`HRLContDist` 式的
   翻转流**：每游程只产生 2 个状态翻转（cb→1、ce+1→0），两行归并后在
   翻转列上做 2×2 顶点判定，段内按「列数 × (a≠b)」一次累加；同时
   每行仅单游程时跳过 `filledRegion`（孔必须来自行内两段前景）。
   33.7 → **14.7 µs**（XL 19.3，**0.76×**），300 形状逐值 0 差异、
   fuzz 2000/2000 一致。`compactness` 同步 15.1 µs。
9. `roundness`/`dist_mean`：按 `HRLContDist`（RVA 0x2857DA0）反编译，
   HALCON 逐轮廓像素做 `trunc(centroid-row/col)` 后累加 Σd、Σd²
   （没有 `hypot`）。去掉 `std::hypot`、按列区间成批累加（行内 dy 恒定），
   21.5 → **10.4 µs**（XL 12.9，**0.81×**）；golden 37 形状 2368/2368
   特征全部 1e-6 内一致（改前反而是 2240/2368）。
10. `convexity`：`HRLConvexity`（RVA 0x28630A0）→ `HRLConvex`
   （0x27FB5C0）→ `HConvexHull` + `HRLInterpol` 栅格化成立 region 再取面积。
   我们的语义已一致（convex golden 260 形状），纯常数问题：
   `interpolSlots` 的列主导分支原来为每条边分配 `lo`/`hi` 两个按行数组，
   改成**流式逐行 min/max 归并**（dc<0 时反转该子区间）；槽直接写入
   左/右链（去掉中间 `slots` + `insert`）；凸包顶点从 pr/pc/out 三个
   vector 合并为一个；输出用 `Region(vector<Run>, assumeNormalized=true)`
   直接构造。10.4 → **7.1 µs**（XL 5.55，**1.28×**）。
   `genRectangle2` 用同一套写法（rectangularity 每次要调 1–6 次），
   `rectangularity` 15.6 → **11.0–11.7 µs**（XL 11.5，**1.01×**）。
11. 集合算子：`differenceRegionPlain` / `intersectRegionPlain` 末尾原来都调
    `Region::normalize()`，而输出天然已按 (row,cb) 升序、同行已合并——
   等于每次多一次 `std::sort` + 整表拷贝 + 分配，已删。
    `symm_difference` 从"(A\B) ∪ (B\A)"（3 遍 + 3 次分配）改成
    **单遍按行 XOR**：逐行扫两边边界翻转，只在 `a xor b` 的 0→1/1→0
    处开合游程；补集输入仍走原 `(A\B) ∪ (B\A)` 分支。
    intersection 3.3 → **2.2**、difference 4.1 → **2.6**、
    symm_difference 10.2 → **6.2**（XL 5.4，**1.15×**）。
12. `threshold`：`IPBRLThresh` 的 run 提取改成**翻转位掩码**
    `t = w ^ (w<<1)`（bit i 表示 w[i]≠w[i-1]），每个 run 一次循环迭代：
    成对取两次最低置位（开, 闭），字首的 bit0 只在“跨字延续”时清掉；
    最低置位改用 `_tzcnt_u64`（编码是 `rep bsf`，无 BMI1 的老 CPU 退化为
    `bsf`，非零输入结果相同），去掉 `~(w>>s)` 与变长掩码。行内先写进
    bbox 宽的本地 `vector<Run>`（裸指针写，无容量检查），整行一次
    `insert`——对应 HALCON 直接写预分配 RL 指针。
    5.6–7.0 → **3.66–3.72 ms**（XL 3.45，**1.06×**）；同进程自检
    `fused threshold selfcheck bad=0/3584`。
    踩坑：新写法“开启”只记 `openCb`、闭合时才 append，字首闭合那条
    路径漏了落盘，会改写上一条 run 的 `ce`（65×1 单行用例暴露）。


---

## 3. 代码结构地图

```text
vision/
├── src/
│   ├── core/hv_types.h/.cpp        Region（int32 run）、Image、XldCont
│   ├── common/vision_io.*          读图 / PSR1 输出
│   ├── 3d_reconstruction/
│   │   ├── ps_core.*               photometric_stereo
│   │   └── dff_core.*              depth_from_focus、select_grayvalues_from_channels
│   ├── filter/deriv_core.*         derivate_gauss、derivate_vector_field
│   ├── filter/binomial_filter.*    binomial_filter（3×3 反复 + 镜像边界，byte）
│   ├── morphology/
│   │   ├── regionMorphology.*      8 个形态学 + Thinning + 任意 SE
│   │   ├── region_bridge.*         hv::Region <-> regionMorph::Region
│   │   └── morph_core.*            阈值/掩膜/形态学 CLI 分发
│   └── region/
│       ├── region_primitives.*     HRL* 原语、集合运算、contLength、距离
│       ├── region_ops.*            connection/union1/union2/集合运算
│       ├── fill_up.*               fill_up / fill_up_shape
│       ├── boundary.*              boundary inner/outer/inner_filled
│       ├── contour.*               get_region_contour / XLD 3 模式
│       │                           + contour_border_table.h（运行时 dump 的偏移表）
│       ├── skeleton.*              skeleton（IPThinning）
│       ├── threshold.*             threshold（IP*RLThresh）
│       ├── distance_transform.*    distance_transform（CIPDistTrans；int4 输出）
│       ├── dyn_threshold.*         dyn_threshold（light/dark/equal/not_equal）
│       ├── region_features.*       64 特征 + RegionFeatureContext 惰性缓存
│       ├── select_shape.*          select_shape
│       ├── select_shape_proto.*    select_shape_proto 7 关系特征
│       ├── shape_trans.*           9 种 shape_trans 模式
│       └── matching/               vision_matching 库（= matching/ 的副本）
│           ├── templateMask.*      模板 domain 的 RLE
│           ├── shapeMatch.*        create/find_shape_model（scale/aniso）
│           ├── nccMatch.*          create/find_ncc_model
│           └── planarDeformMatch.* create/find_planar_(un)calib_deformable_model
├── MatchTool/
│   └── CMakeLists.txt              只接线：vision_legacy + match_tool（MFC GUI），
│                                   源码仍在仓库根目录 MatchTool/
├── tests/
│   ├── region_test.cpp             region 子命令全部 golden/边界测试
│   ├── region_ops2_test.cpp        新算子 golden + API 断言
│   ├── region_contour_test.cpp     轮廓/生成/裁剪 golden
│   ├── matching/                   匹配族独立对照程序（原 matching/ 的三个）
│   │   ├── matchTest.cpp           matchTest --selftest / <tpl> <img>
│   │   ├── planarDeformTest.cpp
│   │   ├── morphTest.cpp           morphTest --selftest
│   │   └── make_scale*_images.py   测试图生成脚本
│   └── data/
│       ├── region_features_golden.txt  2368 个特征值
│       ├── inner_circle_golden.txt
│       ├── convex_golden.txt
│       ├── rect2_golden.txt
│       ├── select_shape_golden.txt
│       ├── ssp_shapes.txt               18 个形状输入
│       ├── ssp_golden.txt               connection/union/proto/contlength
│       ├── region_fuzz_golden.txt       2000 个随机构型 + CONT/COUT/DIST
│       ├── region_ops2_golden.txt       300 区域 ×6926 组新算子 + 图像
│       └── region_contour_golden.txt    300 区域轮廓 + 生成/裁剪
├── doc/
│   ├── halcon_region_features_shape_trans.md  ★ 主要证据文档
│   ├── halcon_edges_noise_dist_skeleton_trans.md
│   │                                          ★ edges_sub_pix / distance_transform /
│   │                                            gen_contours_skeleton_xld / estimate_noise
│   ├── halcon_basic_types.md
│   ├── halcon_architecture.md
│   ├── hv_types.md
│   └── matching/                     匹配族文档（= matching/ 下 .md 的副本，
│       │                             链接前缀已改到 ../../src/matching/）
│       ├── README.md / HANDOVER.md
│       ├── SHAPEMATCH_ALGORITHM.md / NCCMATCH_ALGORITHM.md
│       ├── HALCON_VS_OURS.md / HALCON_GAP_AND_SPEEDUP.md
│       └── HALCON_CANDIDATES_NMS.md / todo.md
├── README.md
└── build.bat
```

**`matching/` 的整理规则**（2026-11-17）：仓库根目录的 `matching/` **原样保留**
（顶层 CMake 的 `SBM_SOURCES` 仍指向它），`vision/` 下是**逐字节复制**：
源码 → `src/matching/`、对照程序与脚本 → `tests/matching/`、
文档 → `doc/matching/`。新增的只有两个 `CMakeLists.txt`：
`src/matching/` 编成 `vision_matching` 静态库（PUBLIC 链接 `vision_core`，
因为 `shapeMatch.cpp` 用 `regionMorphology.h` 的 IPThinning），
`tests/matching/` 编出 `matchTest` / `planarDeformTest` / `morphTest` 三个 exe。

**MatchTool 的接线**（同日）：GUI 源码仍留在仓库根目录 `MatchTool/`
（不复制），`vision/MatchTool/CMakeLists.txt` 里：
`vision_legacy` = 根目录的旧引擎（`shape_model*.cpp` / `line2Dup.cpp` /
`cuda_icp` CPU 路径 / `ncc/*.cpp`），`match_tool` = MFC 界面，链接
`vision_matching` + `vision_legacy`。`MatchToolDlg.h` 里匹配族的两个 include
已改成 `../vision/src/matching/*.h`，所以 GUI 编的就是 vision 这一份源码。
构建入口是**仓库根目录的 `build_matchtool.bat`**（它挑装了 MFC 的 VS、
用 VS 自带 CMake 配置 `vision\build-mfc`），不再 msbuild 根目录
`build-mfc\MatchTool\match_tool.vcxproj`。根目录那套 CMake/MatchTool 目标
仍可构建（同一份 GUI 源码 + 根目录 `matching/` 的库）。

**先读**：`doc/halcon_region_features_shape_trans.md`
（§7.8 contlength、§9 select_shape_proto、§10 connection/union1/union2、
§10.4 性能差异分析）。

---

## 4. 关键实现与 HALCON 证据（摘要）

### 4.1 Region 表示

- `hv::Run{row, cb, ce}` 是 **int32 三元组（12 B）**，闭区间，按
  `(row,cb)` 升序、同行相邻/重叠已合并。
- `Region` 有惰性 normalize/bbox/area 缓存；`convexPrimitive` 对应
  HALCON 的“凸原始 region”标志。
- 坐标范围 ±2^30（HALCON XL），越界抛异常。

### 4.2 主要 RVA

| 内容 | 位置 |
|---|---|
| `region_features` CIP | RVA 0x27D7C40 |
| `select_shape` CIP | RVA 0x27D49A0 |
| `select_shape_proto` CIP | RVA 0x27DA800 |
| proto 分派（SSE/AVX） | RVA 0x27DAD13 / 0x27DB6B2 |
| `connection` CChSeg | RVA 0x27EF940 |
| `HRLConnectedComponents` | RVA 0x27F86A0 |
| connection 并查集 | RVA 0x27F8E80 |
| `union1` CUnion1 | RVA 0x27DCB40 |
| `union2` CUnion2 | RVA 0x27DD180 |
| `HRLUnion` | RVA 0x286A020 |
| `HRLMergePacked` | RVA 0x286BD00 |
| `HRLRegionFits/FitsB` | RVA 0x2858A60 / 0x2858900 |
| `HRLRegionOverlapsRel/Abs` | RVA 0x2859A40 / 0x2859BC0 |
| `HRLDistance1/2` | RVA 0x2858C80 / 0x28051C0 |
| `HRLToCont` | RVA 0x2DF00A0 |
| `HContLength` | RVA 0x287DE40 |
| `shape_trans` CIP | RVA 0x27EB560 |

反编译树：`rea\_work\halcon_decomp\final\source\hlib\region\`。
查找：`bash tools/lookup.sh func|rva|str|op <key>`。

### 4.3 select_shape_proto（易错点）

- Feature **不是** `select_shape` 的 64 个形状特征，只有 7 个：
  `covers / fits / overlaps_abs / overlaps_rel / distance_center /
  distance_contour / distance_dilate`。
- `Pattern` 是 region 元组，**先整体求并**，再逐个与 `Regions` 比较。
- 闭区间 `min <= value <= max`；**NaN 不通过**（与 select_shape 相反）。
- `fits` 完全忽略 Min/Max。
- `distance_dilate`：`d = min 像素对 Chebyshev 距离`；
  相交→`-1`，否则 `d` 奇数取 `d`、偶数取 `d-1`。
  注意列距是**像素列差**，不是中间背景像素个数（曾因此差 2）。
- `distance_contour`：内部比较的是 **double** `sqrt(minSq)`；
  但公开算子 `distance_rr_min` 的 HTuple 输出会经过 float 转换。
  生成 golden 时必须用 `get_region_contour` 的点集自己复算 double，
  否则边界测试会错（`Min=Max=sqrt(74)` 选中，`float32(sqrt(74))` 不选中）。
  随机 fuzz（`region_fuzz_probe.cpp` 的 `DIST`）同样按此口径：在 HALCON
  轮廓点集上算 `sqrt(minSq)`，再与 `hv::distanceContour` 对拍。

### 4.4 contlength（易错点）

HALCON 按 **8 连通分量分别**求外轮廓再求和：

- 孔洞不计；
- 嵌套在别的分量孔洞里的孤岛要单独算（7×7 环 + 孔内单像素 = 25）；
- 孤立单像素分量贡献 1；
- 链长 = 轴向步 + 对角步·√2，可用 2×2 网格顶点计数：
  - 1 个前景像素（凸角）→ 0
  - 3 个前景像素（凹角）→ 1 对角步
  - 2 个边相邻前景 → 1 轴向步
  - 2 个对角前景 → 2 对角步

实现：`region_primitives.cpp` 的 `filledRegion` + `contLengthComponent` +
公开 `contLength`（按分量拆分；单分量有 O(R) 快速判定）。
**不要**用全局填孔替代逐分量处理，否则岛中岛会少算。
随机 fuzz：2000 个构型（含随机噪声、棋盘、环中岛、±1200 大坐标）
CONT 2000/2000、外轮廓像素集 2000/2000、distance_contour 2021/2021。

### 4.5 connection / union1 / union2

- `connection`：只合并**相邻行**；8 连通列容差 1、4 连通容差 0；
  根取最小游程下标；输出按各分量首个游程的行优先顺序；游程原样复制。
- `union1`：HALCON 是**两两配对的锦标赛**（`ceil(n/2)` 个临时 RL，
  每轮减半），不是 k 路归并。
- `union2`：先并 **全部 Region2** 成一个 U2，再逐个 `union(R1[i], U2)`；
  输出个数 `== |Region1|`，不具交换性。Region2 为空时本库输出
  Region1 的副本（HALCON 默认 `no_object_result` 行为未在本库建模）。

### 4.6 性能经验（重要）

1. **不要在每个输出游程上调用 `Run(int,int,int)`**：
   它会对 row/cb/ce 做越界检查和空段检查。热路径直接写字段，
   或用仅用于临时缓冲的 POD `PackedRun`。这是 union1 从 1.2 ms
   降到 0.55 ms 的主要原因。
2. 归并缓冲区用 `new PackedRun[n]`（POD 默认不初始化），
   不要用 `std::vector<Run>(n)`（会初始化整块内存）。
3. `connection` 用两遍重建：先按根统计游程数、精确 `reserve`，
   再填充；不要用会增长的 `vector<vector<Run>>`。
4. 基准要在 HALCON 与本库之间交替跑；单次数字在负载下不可信。
5. HALCON 标准版是 6 B int16 游程，本库是 12 B int32；比较时要把
   这一点算进去。

### 4.7 fill_up / boundary / 集合 / threshold / skeleton（2026-11-15）

- **集合算子**：`hv::intersection/difference/symmDifference/complement`
  支持 HALCON RL 头部补集标志（`Region::isComplement()`）。分派规则：
  `~A∩B=B\A`、`~A\B=~(A∪B)`、`A\~B=A∩B`、`~A∪~B=~(A∩B)`；
  `HRLComplement` 只翻转标志、不动 runs。补集 `area()/area_center`
  返回负面积（探针 −16）。
- **元组语义**：`intersection/difference/symm_difference` 的第二个输入
  是 object tuple 时，先 `union1` 成一个 RL，再逐个与 Region1 运算；
  输出个数恒为 `|Region1|`。空 region 对象=空集。
- **fill_up**：bbox 外扩 1 → `rect \ region` → 背景 **4 连通**
  （neighborhood=8 时）分段；第一段是外部背景，`rect \ 外部背景`
  即填掉全部孔。runs<4 直接复制；补集输入返回空。
- **fill_up_shape**：外部背景无条件保留；孔只有 Feature 值**不**在
  `[Min,Max]` 时才保留。等价于 `region ∪ 匹配的孔`；Min>Max 返回原
  region。Feature 只接受 area/compactness/convexity/anisometry/phi/
  ra/rb/inner_radius/outer_radius（其它 1301）。
- **boundary**：`inner = region \ erode(3×3 全结构元)`；
  `outer = dilate(3×3 全结构元) \ region`；
  `inner_filled = outerContourPixels(region)` 的 1 像素 run（孔不计，
  孔内孤岛单独取环）。三个模式在 900 组 fuzz 上逐 run 一致。
  2026-11-15 优化：输出直接写 `vector<Run>` 后以 `assumeNormalized`
  构造（跳过逐 run `addRun` 校验与末尾 `normalize()` 的整块排序），
  3 元素排序改为手写；inner 9.3 → 3.1 µs、outer 12.5 → 4.9 µs，
  **均快于 HALCON XL**（6.2 / 6.9 µs）。`inner_filled` 的点集不是按行
  有序的，改为 bbox 位图 + 整字跳零扫行后直接产 run，省掉 3400 点排序。
- **skeleton**：公开算子就是 `IPThinning(0x27DE500)`，直接复用
  `regionMorph::Thinning`；300 组 fuzz 逐 run 一致。2026-11-15 性能优化：
  候选改成 **int32 网格偏移**（HALCON `sub_1827DE540` 的候选缓冲 `v20`
  就是 int32 offset，邻域全用 `p[±1]/p[±w]`，省掉每次 `r*w+c`）、主判定
  用**分支树**（`CIPSkel.c LABEL_48` 原链，多数候选早退）、清理两趟用
  3^8 LUT（`thinCleanup1Pure/2Pure`）、初始候选用相邻行 run 区间求交、
  迭代缓冲复用、cells/输出整字跳零；520–585 → **357–372 µs/区域**
  （HALCON XL 272–274 µs，约 1.3×）。注意 `sub_1827DE540` 里的 AVX2
  只用于**网格初始化/常量填充**（`vpbroadcastb` + `vmovdqu`），
  判定循环本身是标量。
- **threshold**：整数类型先把 Min/Max **钳位 + 向零截断**成该类型整数
  （byte `[0.5,254.5]→[0,254]`、`[100.9,100.1]→[100,100]`），再检查
  Min<=Max，非法→3100；real 边界转 float32，NaN 边界→空；
  多通道只用 **ch0**；domain 可选。
  byte/int1 的**实现按 HALCON 反编译重写**（2026-11-15）：
  `IPBRLThresh`（RVA 0x2997F20）在 stride≥32 时走 AVX2
  `sub_1829C6C80`（内核 `sub_1829C79A0`）、stride≥16 走 SSE
  `sub_1829C2700`、否则标量 `sub_182999000`（4 张 256 项类表 +
  4 像素 nibble 的 32 分支 switch）。三者共同点：**单遍**扫描、
  掩码 → 位图 → 64 位 bsf 配对产 run，输出容量上界
  `ceil(width/2)*height`（`HXAllocRLNumLocal` 一次分配）。
  本库用 SSE2 `min/max/cmpeq` 出掩码 + 每行 64 位位图 + 64 位 bsf
  配对（跨字 carry），**不再用 `cv::inRange` + `Region::fromMask`**。
  其余类型（int2/uint2/int4/real）仍走 `inRange + fromMask`。
- **性能**：集合/fill/boundary/`get_region_contour` 已与 HALCON 同量级
  或更快；`threshold` 经过上述重写从 1.9× 降到 **1.0–1.4×**；`skeleton`
  从 1.9–2.1× 降到 **1.3×**（int32 偏移候选 + 分支树判定）。

### 4.8 区域轮廓 / 生成 / 裁剪（2026-11-15）

- **get_region_contour**：HRLToCont 的 crack 环像素链。每个 8 连通
  分量从**第一个 run 最右像素的左上角**向东走，区域保持在行进方向
  右侧；每条单位 crack 边记录右侧前景像素，连续去重。鞍点（两个对角
  前景）选“右侧像素不同于上一条边”的分支。单像素分量输出两个相同点；
  孔洞不计，孔内孤岛单独成链。
- **gen_contour_region_xld**：`center` 用像素链（x=col,y=row）；
  单像素退化为 `(col-0.5,row-0.5)`。`border`/`border_holes` 用
  `HCCFromCont` 方向码 + `HContourToBorder` 的 8×8 偏移表（RVA
  0x3C61120，运行时 dump 到 `contour_border_table.h`）；border_holes
  用 `fill_up(region)\region` 按 8 连通拆孔递归。`center_holes` 非法。
- **gen_region_points**：取整是 `(int)(v+0.5)`（C 截断，负数半值向
  +∞，如 -25.5→-25），**不是** gen_region_line/polygon 的
  round-half-away。
- **gen_region_line**：端点 round-half-away；同行一条 run；否则调用
  两次 `interpolSlots`（a8=0/1）合成每行 [cb,ce]（列主导时行宽可 2）。
- **gen_region_polygon**：逐边 HRLLine 后求并，**首尾不自动闭合**。
- **clip_region**：与 [Row1..Row2]×[Col1..Col2] 求交，端点反序→空。
  **clip_region_rel**：`row1+Top .. row2-Bottom`、
  `col1+Left .. col2-Right`（相对自身 bbox，负值扩张）。
- 验证：300 区域轮廓 18 238 点逐点一致；XLD center/border/
  border_holes 各 300/300；生成/裁剪 2110/2110 digest 一致。
- 性能（2026-11-15 优化）：`get_region_contour` 从 148–160 µs 降到
  21–26 µs/区域（vs HALCON XL 28–37 µs，**已反超**）。实现要点：
  1. 不再按 bbox 建位图，改为“每行 run 下标区间 + 4 邻域状态机”的 crack
     行走；每条边只需 A=(r,c) B=(r,c-1) C=(r-1,c) D=(r-1,c-1) 四个状态，
     east=A&&!C、south=B&&!A、west=D&&!B、north=C&&!D。
  2. 方向判定压成 64 项 LUT：`(上一方向 d, 4 邻域位)` 完全决定下一步；
     鞍点规则等价于“上一条边的右侧像素（E→B、S→D、W→C、N→A）不等于
     候选边的右侧像素（E→A、S→B、W→D、N→C）”，也只依赖 d。
  3. east/west **整段走**：只要“本行前景 && 相邻行背景”连续成立，该处
     唯一可走方向就是 east；west 只要求“D 前景 && B 背景”，所以还要被
     “本行左侧最近前景 + 1”夹住（漏这条会跨过本行的其它 run，已踩过）。
     每段一次产出全部点，南/北仍逐点（需要列方向游程）。
  4. 所有分量直接追加到同一个输出 vector，按 bbox 周长预分配；不再
     每分量一个临时 vector + `insert` 拷贝（1M 点级别省 2–3 ms）。
  5. 行内 run 多时 `pairBits`/span 查询用二分（一行几十个 run 的复杂形状）。
  基准集 300 个形状与 HALCON **逐点哈希 301/301 一致**
  （`bench_cont_probe` vs `bench_cont_vision`，行/列 FNV）。
- 尚未实现：`gen_region_polygon_filled`；`expand_region('region')` 重叠拆分；
  `interjacent('mixed')`；
  `sort_region` 的并列键顺序；`select_shape_std('rectangle2')`。
- **已实现**（曾误记为未实现，别再重复做）：XLD `border`、`border_holes`、
  `gen_contour_region_xld` 三种模式全部已闭环。

---

## 5. 踩过的坑（按血泪程度排序）

1. **HALCON 探针必须 `SetSystem("clip_region","false")`**，
   否则负坐标区域会被裁到 0，所有 golden 都错。
2. **`select_shape_proto` 不是形状特征筛选**。第一版误以为是 64 特征
   的距离版，查文档后才发现只有 7 个关系特征。
3. **`union2` 不是逐元素配对**。先 union 全部 Region2 再逐个合并。
4. **`distance_contour` 的 float/double 精度陷阱**（见 §4.3）。
5. **`distance_dilate` 列距 off-by-one**：`cb - ce` 而不是 `cb - ce - 1`。
6. **contlength 的嵌套分量**：全局填孔会把孔内孤岛吞掉，必须按
   8 连通分量分别处理。
7. **`Run` 构造函数校验**是隐藏性能杀手（见 §4.6）。
8. **HALCON 空 region 探针**：`store_empty_region=true` 下对空 region
   调 `union2` 可能让 HALCON 内部崩溃（0xC0000409）；不要用 HALCON
   验证空 region 的 union2，库内语义按文档自行定义。
9. **HALCON 探针进程缺 DLL**：用 `cl` 编译后直接在 Git Bash 运行可能
   报 exit 127；用绝对路径 + 正确的 cwd，或 Python `subprocess` 看
   真实返回码。
10. **`.pdata` 的 size 不可信**（ICF 折叠）；用 `flow.py`/capstone/IDA
    重新界定函数边界。
11. **`halcon_xl` 是字符串**（`"true"/"false"`），不是整数；`HTuple::L()`
    取它会报错/崩溃。用 `S()`。
12. **HALCON `neighborhood` 是全局参数**（默认 8）。本库的
    `connection` 接受 connectivity 参数；`region_features` 的
    `contlength/connect_num` 固定按 8 连通实现，未建模全局参数。
13. **bench 用错输入文件**：`bench_vision_small.txt` 是输出日志不是
    形状文件；小区域集用 `sel_shapes.txt`。输入为空时 bench 会崩。
14. **`convex` / `gen_rectangle2` 的槽填充**：相邻边共享槽位时后写
    覆盖前写；照抄 HALCON 的 `dst.back() = slots.front()`。
15. **select_shape 与 select_shape_proto 的 Min/Max 语义不同**：
    前者整数特征 ceil/floor、NaN 通过、min>max 惰性报错；后者闭区间、
    NaN 不通过、无 min>max 检查。
16. **`get_region_contour` 是闭合链不是像素集合**：首点会在末尾重复，
    凹角处的像素也可能重复出现（例如 L 形 `(1,0)`、`(2,1)` 各两次）。
    做外轮廓像素集合/哈希比较前必须去重；孔洞不计，多分量按 8 连通
    分量分别走环后拼接。
17. **threshold 的整数边界是“截断”不是四舍五入**：byte `[100.9,100.1]`
    先变 `[100,100]` 所以合法且选中 100；`[-1,-1]` 先变 `[0,-1]` 所以
    报 3100。NaN 边界在整数类型上会落进 3100，在 real 上是空 region，
    不要统一处理。
18. **boundary 的 inner/outer 用 3×3 全结构元**，不是十字。用十字会把
    3×3 方块的角去掉（inner 只给 4 个像素），与 HALCON 差 4 个像素。
    `inner_filled` 是外轮廓点集（HRLToCont），不是 inner 的“填孔版”。
19. **fill_up/fill_up_shape 的背景分段第一段是外部背景**：fill_up 用
    `rect \ 外部` 填全部孔；fill_up_shape 无条件保留外部，只对后续孔
    做特征判断。Min>Max 时一个孔都不填，返回原 region（不报错）。
20. **三个生成算子的取整不同**：`gen_region_points` 是 `(int)(v+0.5)`
    （C 截断，负数半值向 +∞），`gen_region_line/polygon` 是
    round-half-away。混用会让 -0.5/-25.5 这类点差 1。
21. **`clip_region_rel` 的加减方向**：Top/Left 加到 bbox 起点，
    Bottom/Right 从 bbox 终点减；负值向外扩。写成“减 Top/加 Bottom”
    会让 474/600 组 golden 失败。
22. **轮廓链不是边界像素集合**：crack 环在凹角会产生重复像素
    （例如 L 形 `(2,1)` 两次），单像素分量输出两个相同点；XLD center
    的单像素又是 `(col-0.5,row-0.5)`。用集合/排序去重会破坏顺序与长度。

---

## 6. 已知差异与限制

1. **表示层**：本库 int32 / HALCON 标准版 int16。XL 语义是本项目的
   设计选择，不要为了跑分改成 int16。**2026-11-15 已用 `halconxl.dll`
   证伪旧结论**：XL（12 B int32 游程）与标准版速度基本相同，有些算子
   （`get_region_contour`）XL 反而更快（22.9 vs 31.5 µs）。所以剩余差距
   不是表示层造成的，见 §2.4。
2. **contlength** 仍比 HALCON 慢约 1.4–1.5×（逐分量 fill + 顶点扫描）。
3. **convexity** 约 1.8×、**roundness/dist_mean** 约 1.6×、
   **rect2_len1** 约 1.3×、**max_diameter** 约 1.2×、
   **select_shape** 小数据约 2.8×（绝对值 ~1 µs）。
4. **union1** 约 1.3–1.8×（每 region 的 Region 对象管理 + 归并缓冲）；
   归并内核微基准已与 HALCON 同级（0.30 ms vs 0.33 ms）。
5. **shape_trans**：
   - `inner_center` 在 L 形上与 HALCON 差 1 像素（HALCON 用
     `IPThinning(mode=0)`，本库用的是 `skeleton` 同款 Thinning）；
   - `ellipse` 栅格化：HALCON 走 XLD 采样，本库走解析二次方程，
     L 形面积 129 vs 121（几何参数一致）；
   - 半径 1.0、圆心 .5 的极小圆有 2×2 vs 2×1 的退化差异。
   均记录在 doc §6.2。
6. **空输入/空 region 的全局语义**（`no_object_result`、
   `empty_region_result`、`store_empty_region`）未完整建模；本库
   按各 API 注释返回空/抛异常。
7. **`max_connection`**（connection 的分量数上限）未实现。
8. **`distance_*` 遇到空 region/pattern** 抛 `std::invalid_argument`
   （对应 HALCON 3111）；covers/fits/overlaps 对空输入返回 0/false。
9. **新算子性能差距**（2026-11-15 最新）：`skeleton` 1.3×、`threshold`
   1.0–1.4×、`get_region_contour` 0.6–0.9×（已反超）；集合/fill_up/
   boundary 1–2×，`boundary inner/outer` 已反超。剩余 1.9× 量级的
   还有 `symm_difference`、`union1`、`convexity`。
10. **补集 region 只用于集合运算**：`bbox/width/height/contour/
    region_features` 等几何查询未针对无限补集建模；`area()/area_center`
   已按 HALCON 返回负面积。
11. **`threshold` 的图像类型**：支持 byte/int1/int2/uint2/int4/real
   （含 direction/cyclic 按 byte）；complex/vector_field/int8 抛异常。
   多通道只处理 ch0（与 HALCON 探针一致）。
12. **`boundary` 默认参数**：HALCON 20.11 的 `boundary` 需要一个
   BoundaryType 字符串；本库默认 `"inner"`。补集 region 返回空。
13. **`get_region_contour` 约 2.6×**（64–129 vs 23–25 µs/区域）：
   已从 bbox 位图改成 run 行索引 + 4 邻域状态机；后续可再按 HALCON
   的“逐行 run 起点/终点数组”重写，把 walking 也降成 O(run)。
14. **轮廓/生成未实现部分**：`gen_region_polygon_filled`；
    `expand_region` 的 Mode='region' 重叠拆分；
    `interjacent('mixed')`；`sort_region` 的并列键顺序；
    `select_shape_std('rectangle2')`；`split_contours_xld`。

---

## 7. 资产地图

| 资产 | 路径 |
|---|---|
| 本库 | `D:\Repos\ThirdParty\shape_based_matching\vision` |
| HALCON 20.11 | `D:\Program Files\MVTec\HALCON-20.11-Steady` |
| HALCON XL | 同目录 `bin\x64-win64\halconxl.dll`、`halconcppxl.dll`、`lib\x64-win64\halconxl.lib`、`halconcppxl.lib` |
| halcon.dll / IDA | `rea\test2\halcon.dll`、`rea\_work\halcon.dll.i64` |
| 反编译树 | `rea\_work\halcon_decomp\final\source\hlib\` |
| 索引 | `rea\_work\halcon_decomp\final\index_lines.tsv`、`INDEX.md` |
| 快速查找 | `rea\_work\halcon_decomp\final\tools\lookup.sh` |
| 探针/基准 | `rea\_work\rt_probe\` |
| 技能说明 | `rea\.claude\skills\halcon-reverse-engineering\SKILL.md` |

常用探针：

- `ssp_probe.exe`：proto/connection/union/contlength golden 生成；
- `region_fuzz_probe.exe`：2000 区域随机 fuzz golden（CONT/COUT/DIST）；
- `region_ops2_probe.exe`：新算子 golden（300 区域 ×6926 组）；
- `region_contour_probe.exe`：轮廓/生成/裁剪 golden（300 区域 + 2110 组）；
- `border_table.exe` / `chain_probe.exe`：dump HContourToBorder 的 8×8
  偏移表与 HCCFromCont 方向码（border 模式）；
- `cont_gen_probe.exe`：轮廓/生成/裁剪语义小例（含 border/holes/填充）；
- `sem_probe.exe`：boundary/fill_up/阈值/补集语义探针；
- `cont_probe.exe`：contlength 轮廓与规则；
- `dist_probe.exe`：distance 精度（double vs float）；
- `merge_bench.exe`：归并内核 int32/int16 微基准；
- `lib_union_bench.exe`：库内 union1 vs 本地内核；
- `union_fast_probe.exe`：rect 快速路径；
- `xl_probe.exe`：标准版 `get_system('halcon_xl')`；
- `xl_probe_xl.exe`（`build_xl_probe.bat`）：XL 版同一探针，输出
  `halcon_xl=true`；
- `bench_vision.exe` / `bench_halcon.exe` / `bench_halconxl.exe`
  （`build_bench_halconxl.bat`）：性能对比，HALCON 列请以 XL 为准；
- `xl_func.py`：按导出名同时反汇编标准版/XL 的函数，对比游程步长与
  结构偏移（只需 `python xl_func.py HRLMergePacked 70`）；
- `bench_cont_probe.exe` / `bench_cont_vision.exe`：在 `bench_shapes.txt`
  上逐点比对 `get_region_contour`（点数 + 行/列 FNV）；
- `bench_detail.exe`（`build_bench_detail.bat`）：把 contour / connection /
  Thinning 分段计时，定位热点；
- `bench_threshold.exe`（`build_bench_threshold.bat`）：`inRange` 与
  `fromMask` 分段计时 + 20×20×11 组随机掩膜往返自检；
- `bench_hull2.exe`（`build_bench_hull2.bat`）：验证“凸包免排序”与
  x 主序结果逐顶点相同，并对比耗时；
- `agg_best.py` / `agg_xl.py` / `agg_final.py` / `agg_final2.py` /
  `agg_j.py`：基准结果汇总。

---

## 8. 后续工作清单（建议顺序）

### P0：收尾/稳态（2026-11-15 已完成）

1. [x] 重跑 `bench_vision`/`bench_halcon`，README §5 与 §2.3 已固定为
   “区间 + 测试条件”（300 区域/11.1M px、best-of-5 × 3 轮交替、
   `HALCON_SINGLE_THREAD=1` 口径）。本轮复核：135 条 PASS、ctest 3/3。
2. [x] `contlength` 随机形状 fuzz：`region_fuzz_probe.cpp` 生成 2000 个
   区域，`CONT` 2000/2000 与 HALCON `Contlength` 一致。
3. [x] `outerContourPixels`/`distanceContour` 随机 fuzz：同一 golden 里
   `COUT`（`get_region_contour` 去重像素集 count+FNV 哈希）2000/2000、
   `DIST`（double `sqrt(minSq)`）2021/2021 一致。
   数据：`tests/data/region_fuzz_golden.txt`。

### P1：性能

4. `inner_radius`：[x] 2026-11-15 已完成：`erodeSE`/`dilateSE` 改成
   三块预分配缓冲上原地行腐蚀/膨胀 + 行交/并（HALCON
   `HRLMinkowskiSub2` 同样是预分配 RL 后逐行原地求交）。
   620 → **495 µs**（XL 451，1.10×）。下一步若要再压，可看
   `HRLMinkowskiSub2` 的提前退出条件（我们目前是"某 SE 行结果为空即
   返回"，HALCON 按最宽行优先，顺序已一致）。
4b. 集合算子：[x] 2026-11-17 删除 `differenceRegionPlain` /
   `intersectRegionPlain` 末尾冗余的 `normalize()`（输出本就已归一化，
   等于每次多一次 sort + 整表拷贝）；`symmDifferenceRegion` 非补集路径改
   **单遍按行 XOR**（补集仍走 (A\B)∪(B\A)）。intersection 3.3 → 2.2、
   difference 4.1 → 2.6、symm_difference 10.2 → 6.2（XL 5.4，1.15×）。
   集合算子的 6926 组 golden + 60 对补集结合律仍全通过。
5. `contlength`：[x] 2026-11-17 已完成：每游程只保留 2 个状态翻转
   （cb→1、ce+1→0），两行翻转流归并后在翻转列做 2×2 顶点判定，
   段内按「列数 × (a≠b)」一次累加（原实现每行对 `std::sort` 4N 个事件
   再逐事件二分）。每行单游程时跳过 `filledRegion`（无孔）。
   33.7 → **14.7 µs**（XL 19.3，**0.76×**），300 形状逐值 0 差异、
   fuzz CONT 2000/2000。下一步若要再压：`filledRegion` 的间隙流化
   （目前仍对全 bbox 背景建并查集，8.9 µs 中约 8.6 属它）。
6. `union1`：[x] 2026-11-17 定位到剩余 1.8× 不是归并内核（`merge_bench`
  用同样锦标赛、预分配缓冲是 0.30 ms，与 HALCON 的 0.33 ms 持平），
  而是**每次重新分配 2×total×12 B** 的大块（300 区域 48 997 游程 =
  2×588 KB）反复触发缺页。改成 `thread_local` 乒乓缓冲按需增长并复用
  （>1M 游程时不缓存、退回临时分配），对应 HALCON `HXAllocRLNumTmp`
  的临时 RL 池。1.84 → **1.19 µs/区域**（XL 1.0，1.19×）。
  验证：882/36/7/3 组 golden + 随机形状仍逐 run 一致。
   注意：缓存只按“游程数”增长、不缩容，单线程长期驻留 ≤24 MB。
6. `convexity` / `roundness/dist` / `rect2_len1` / `max_diameter`：
   [x] `rect2_len1` / `max_diameter` 已通过“凸包免排序”降到 1.34× /
   1.22×；[x] 2026-11-17 `roundness/dist` 去掉 `hypot` + 按列区间累加
   → 10.4 µs（XL 12.9，**0.81×**）；[x] `convexity` 流式栅格化 +
   单 vector 凸包 → 7.1–7.3 µs（XL 5.6，**1.28×**）；[x] `genRectangle2`
   同款改造 → `rectangularity` 11.0–11.7 µs（XL 11.5，**1.01×**）。
   剩余主要是 `HConvexHull` 的 `(dy<<15)/dx` 整数除法与 `rect2` 的
   O(h²) 旋转卡壳（若要再压需改成增量卡壳，注意保持 tie-break 不变）。
   [x] 试过 `hull()` 改 reserve+push_back（省 2n 点零初始化）：
   反而更慢（6.4→6.9），已回退。 
7. `skeleton`：[x] 2026-11-15 最后一轮：候选缓冲改 **int32 网格偏移**
   （HALCON `sub_1827DE540` 的 `v20` 就是这个布局）、主判定改**分支树**
   （`CIPSkel.c LABEL_48` 原链，早退快于 3^8 LUT）、清理两趟保留 LUT。
   520–585 → **357–374 µs**（vs XL 277，约 **1.35×**）。
   已确认 `sub_1827DE540` 的 AVX2 只用于初始化常量填充，判定是标量；
   剩余差距主要在清理趟（~61 µs）与每候选 ~20 cycle 的标量判定。
   下一步可选：把主判定与清理合并成单遍扫描。
8. `threshold`：[x] 计数遍 SSE2 popcount；[x] 填充遍 16 字节位图 +
   `ctz` 产出 run（8.8 → 6.5–6.9 ms）。[x] 试过“融合直扫”（两遍读灰度）：
   同进程 A/B **7.05 vs 6.45 ms**，已回退。[x] 照 HALCON 反编译重写：
   `IPBRLThresh` 分派到 AVX2/SSE/标量三版，共同点是单遍“掩码→位图→
   64 位 bsf 配对”，输出按 `ceil(w/2)*h` 一次分配。
   [x] 2026-11-17 再按 AVX2 内核的**翻转位**结构重写 run 提取：
   `t = w ^ (w<<1)`、每 run 一次成对取位、`_tzcnt_u64`、行内裸指针写
   本地缓冲 + 整行 `insert`。6.1–7.0 → **3.66–3.72 ms**
   （HALCON XL 3.45–3.48，**1.06×**）。
   踩坑 1：`_BitScanForward64` 对 0 的索引是**未定义**；踩坑 2：新写法
   把“开启”延后到闭合时落盘，字首闭合路径必须显式落盘，否则会改写
   上一条 run 的 `ce`（65×1 用例暴露）。
   进一步优化空间：掩码换 AVX2 一次 32 像素（需 /arch:AVX2，本轮
   0.6 ms 掩码已只占 ~16%）。
9. `get_region_contour`：[x] 已完成三轮：bbox 位图 → run 行索引 +
   4 邻域状态机（160 → 64–129 µs）→ 本轮 64 项方向 LUT + east/west
   整段走 + 共享输出 vector（**21–26 µs，HALCON XL 24–37 µs，已反超**）。
   踩坑记录：west 整段走必须额外用“本行左侧最近前景 + 1”夹住（west 只
   要求 D 前景 && B 背景，不要求 A 前景）；试过“run 游标”缓存反而更慢
   （行内 run 只有 1–4 个时分支更贵），已回退。下一步可选：南/北也用
   列方向游程整段走（需要按列建 run 索引，收益待评估）。

### P2：功能

10. [x] `intersection` / `difference` / `symm_difference` / `complement` /
    `fill_up` / `fill_up_shape` / `boundary` / `skeleton` / `threshold`
    （2026-11-15 完成，见 §4.7 与 doc §11）。
11. [x] `get_region_contour` / `gen_contour_region_xld` 3 模式 /
    `gen_region_points` / `gen_region_line` / `gen_region_polygon` /
    `clip_region` / `clip_region_rel`（2026-11-15，见 §4.8 与 doc §12）。
11a. [x] `distance_transform`（3 metric × `Foreground`，int4 输出）
    2026-11-17：golden 2304+81 值全等、145 条 PASS；AVX2 两段式后
    4 MP 上 city-block 1.30×、chessboard 1.19×、octagonal 1.04×（§2.5）。
11b. [x] `edges_sub_pix`：已实现 `src/filter/edges_sub_pix.*`，8 个
    Filter 名称均可调用；STEP 12 点 sobel/shen/mshen 逐点、其余
    <5e-3 px，BLOB shen 逐点。`'shen'` 2026-11-29 已改为真实的
    Shen-Castan 递归指数滤波（IPFFVShEFilter/IPFFVShSFilter，
    xdest_fsize(3,mode) 权重；g/s 核经探针逐点拟合），随机图 golden
    （tests/data/edges_rand_golden.txt）4/4 为 1 链/16 点、位置误差
    <=2.2e-2 px；残差为振幅 uint2 量化的 ±1 与开链点序（测试对两方向
    取较小误差）。`'sobel_fast'` 已完整复刻
    （整数 Sobel÷4 → IPB3SobelXYNMS → IPThinning → HRLSeg 段级
    High 过滤 → sub_180EB85A0 的 3×3 Newton 亚像素），BLOB 1 链/13 点
    逐点逐序 <=2e-6；随机图 golden 4/4 链数/点数/逐点坐标 <=2e-6
    （开链方向归一到遍历歧义）。剩余：plain `'sobel'` 的
    `IPEdgesSubPix + IPEdgesFacet` 精确路径（BLOB 20 链/68 点）。
11c. [x] `gen_contours_skeleton_xld` 公开算子：已搬到
    `src/region/contour_skeleton.*`，shapeMatch 改为调用
    `hv::genContoursSkeletonXld`；ops4 SKEL 逐点。
11d. [x] `estimate_noise` 的 `least_squares` / `mean`（mode 2/3）：
    `least_squares` 已按 `sub_18111A220` 逐指令复刻（3×3 平面拟合 +
    m1b 选区 `amp<=round(low)` + 1px 裁剪），结构带 P10 逐值、
    P25/P50 rel≤0.001；**`mean` 已逐值闭环**：
    byte 图走 `IPFBVDEAmpPhi` 的 CD 表（flag≠0，45°=4/3）与导数轴
    递推（`F/B` 状态 + αk<π 截断 prologue），选区在腐蚀前裁剪 1px；
    结构图 P10/25/50 与 UNI/GAU/LOW 全部 rel≤0.004（多数 0.000）。
12. 继续常用区域算子：`gen_region_polygon_filled`、`interjacent`、
    `expand_region('region')`；XLD `split_contours_xld`
    （`sort_region`/`rank_region`/`partition_rectangle`/`select_shape_std`/
    `gen_polygons_xld`/`select_contours_xld`/`smooth_contours_xld`
    已实现）。
13. `max_connection`、`neighborhood=4` 对 `region_features` 的影响
    （目前固定 8）。
14. 空输入/空 region 的全局系统参数语义（可选）。

### P3：文档

15. 每次行为改动后同步更新：
    - `doc/halcon_region_features_shape_trans.md` 对应章节；
    - `doc/halcon_edges_noise_dist_skeleton_trans.md`（`edges_sub_pix` /
      `distance_transform` / `gen_contours_skeleton_xld` / `estimate_noise`）；
    - `README.md` 的算子表/测试/性能；
    - 本 `HANDOVER.md` 的“现状”和“后续”。

---

## 9. 交接检查清单

接手后先做：

- [x] `build.bat` 能构建，`vision_tests region` 输出 `REGION PASS all`
      （含 `region_fuzz.*`、`region_ops2.operators/threshold_errors`、
      `region_contour.*`、`distance_transform.*`）——2026-11-17 复核
      145 条 PASS
- [x] `ctest --test-dir build -C Release` 3/3
- [x] 跑一次 `bench_vision.exe bench_shapes.txt 3` 确认基准可运行
      （本轮 5 passes × 3 轮交替，结果见 §2.3）
- [ ] 读 `doc/halcon_region_features_shape_trans.md` §7.8/§9/§10/§11/§12
- [ ] 确认 `matching/` 没有被修改
- [ ] 任何新算子先写探针/golden，再写实现，最后跑全量回归

**提交/交付前**：

- [ ] `git diff` 只包含预期文件（本仓库可能不是 git repo，按实际检查）
- [ ] 删除临时日志/损坏的探针文件
- [ ] golden 数据与探针源码保持一致（重新生成后要 copy 到 `tests/data/`）

---

## 10. 2026-11-23 追加：HALCON 算子逐值进展

### 已闭环（本轮/近期）
- `estimate_noise`：`foerstner`/`immerkaer` 全部 golden 逐值（1e-6
  断言）。关键修正：mode 0/1 先按灰度直方图选带（端箱计数比 >2 内移）
  再 3×3 腐蚀；GAU 图带 [14,243]、N=3832 → immerkaer 37.692092614
  = golden；foerstner seed 同区域。`least_squares`/`mean` 的 3×3
  平面拟合、byte CD 表、导数轴递推、选区 1px 裁剪均已逐指令复刻，
  剩余 ≤0.5% 仅来自 deriche2 amp 的内部滤波。
- `smooth_image('deriche2')`：byte 随机图 0 失配；real 路径逐值
  ≤1.53e-5（含首/末 2 行 +3.4% 边界增益）。
- `smooth_image` real 扩展（2026-11-23）：`gauss` real 用未量化 double
  高斯核，逐值 ≤1.53e-5；`deriche1` real 最大差 7.3e-3（~5e-5 相对，
  集中在边界）；`deriche2` real 逐值 ≤1.53e-5。golden：
  `tests/data/smooth_real_{gauss,der1,der2}_golden.txt`。
- `edges_sub_pix('sobel_fast')` BLOB：1 链/13 点逐点逐序 ≤2e-6。
- plain `sobel` facet 的点公式：44 个唯一点逐值（max 6.7e-7）；
  但当前管线输出只覆盖其中 **32 个**（骨架链过滤漏掉 12 个分支点，
  2026-11-28 实测），这是链化残余的量化。

### 未闭环（按阻塞点）
1. **内部 `IPFBVDEAmpPhi`**：hook 发现其入参 a2/a3 是预计算的 float
   平面；**a3 = 我们的 gx（转置）逐值一致**，a2 仍未识别。该层阻塞
   deriche2 amp 的 197/4096 ±1 → `least_squares`/`mean` 的最后残差。
2. **链化时序**：`lines_gauss` 的 walk 使用 3 候选移动表（已确认与
   我们的 kSteps 完全一致）+ 12 方向 owner/successor 表（0x36EFFA0，
   已 dump）；golden BLOB 为 **14 链/44 点**（successor-map 原型可达
   14 链/41 点，链长仍差）。需完整移植 `sub_1810CD600` 的
   owner/rank/交点拼接（LABEL_229 的链拼接、短链剪枝）。
3. **D 的 plain sobel 链化**：golden 20 链/68 点已完全分解为
   12 段外弧 + 4 内侧边 + 4 对角臂；12 方向表在 theta=atan2(a,b)+
   197.5° 偏移下覆盖全部 48 条 golden 边，但多出 34 条，需 walk 裁剪。
4. `edges_sub_pix` 其余 filter（canny/deriche1/deriche2/lanser1/
   lanser2）为近似，复杂图未逐链对拍。

## 11. 2026-11-26 追加：sobel_amp / intensity / 性能 / lines_gauss float 复刻

### 11.1 sobel_amp（`src/filter/sobel_amp.{h,cpp}`）
- **支持输入**：byte / int2 / uint2 / real（HALCON 对 int1/int4 报 error
  9001，本实现抛 invalid_argument）。输出类型：byte 的 x/y → int1、
  其余 byte；int2/uint2 的 x/y → int2（gx>>2 饱和 [-32768,32767]）、
  其余与输入同类型；real → real。
- **Size 3**：gx/gy = 3×3 Sobel（mirror-101）。
  - byte：x/y=(gx>>2) 饱和；sum_abs=(|gx|+|gy|)>>2；sum_sqrt=
    `(int)(hypot+0.5)>>2`（2026-11-25 修正，旧实现 trunc(hypot/4) 只在
    8 宽探针下无区分度）；thin_* = 可分 NMS（|gx| 沿列、|gy| 沿行），
    比较/取值用原始幅值，输出 >>2。
  - int2/uint2：x/y=(gx>>2) 饱和；sum_abs=(|gx|+|gy|)>>2；sum_sqrt=
    `(int)(hypot+0.5)>>2`；thin_* 用 q(v)=(v+3)>>2 量化后做 NMS。
  - real：x/y = 原始 gx/gy（**不除 4**）；sum_abs=(|gx|+|gy|)/4；
    sum_sqrt=hypot/4；thin 用 |gx|/4 比较与输出。
- **Size 5/7/9/11/13**（2026-11-25 闭环）：HALCON 参考手册的等价管线
  `G=gauss_image(I,Size-2); E=sobel_amp(2G,FilterType,3)`。gauss_image 的
  1D 整数核（分母 2 的幂）：
  3:[247,530,247]/1024、5:[11,62,110,62,11]/256、
  7:[19,57,111,138,111,57,19]/512、
  9:[140,340,635,920,1050,…]/5120、
  11:[420,900,1620,2440,3140,3440,…]/20480。
  byte 走整幅 2D 求和后一次 floor(s/D²+0.5)；int2/uint2 走纵向+横向
  两遍、每遍 floor(s/D+0.5)。整数类型把 ×2 折进宽中间量：
  x/y=(2gx)>>2、sum_abs=(2|gx|+2|gy|)>>2、sum_sqrt=round(hypot(gx,gy))>>1、
  thin 用 (2v)>>2（byte）/ ((2v+3)>>2)（16 位）；real 的 x/y 不乘 2、
  幅度类乘 2（sum_abs=(|gx|+|gy|)/2）。
- **golden**：`tests/data/sobel_types_golden.txt`（byte/int2/uint2/real ×
  6 种 FilterType × Size 3/5/7/9/11/13 × 8×8/16×16/32×32）。整型全部
  逐值；real+Size>3 为 float32 末位（≤2.5e-5 相对，测试容差 5e-5）。
  已知残余：thin_* 的首/末行 HALCON 依赖越界读（UB），本实现 mirror-101，
  golden 断言第 1..h-2 行。
- 性能（9344×7000 byte，16 线程）：x/y/sum_abs/sum_sqrt 10–11 ms、
  thin 12–13 ms（HALCON 17–94 ms）；实现要点：可分两阶段（每源行只做
  一次横向预计算）、线程本地行缓冲、AVX2、`hv::Image` 输出缓冲池
  （`src/core/buffer_pool.*`，默认 256MB，`HV_NO_BUFFER_POOL=1` 关闭）。
- **注意**：byte sum_sqrt 的 SIMD 路径曾漏掉 `_mm256_packs_epi32` 的
  lane 重排（0xD8），宽度 ≥16 时输出错位；已在 2026-11-25 修正。

### 11.2 intensity（`src/region/intensity.{h,cpp}`）
- Mean=Σv/n；Deviation=√(max(0,(Σv²−Σv·Mean)/n))（总体标准差）；n=0 →
  (0,0)；多通道按通道。区域可越界（裁到图像域）。
- 单通道快路径（免 `k % channels`），byte 用 AVX2（sad_epu8 求 Σv、
  madd_epi16 求 Σv²）；新增多区域重载 `intensity(regions, image)`
  （按区域并行，顺序与输入一致）。9344×7000 上 100 个矩形一次调用
  2.9 ms（HALCON 7.3 ms）。
- golden：`tests/data/sobel_intensity_golden.txt` 的 INTENSITY 段（含
  越界/单点/空集），与 HALCON 差 ≤1e-12。

### 11.3 基准工具
`vision_tests bench [--w --h --iters --op all|sobel|intensity|file|alloc|
copy|copy2|par] [--input 图片]`；`--op file` 在真实图上跑 6 种 sobel 与
10×10=100 个矩形的 intensity（一次多区域调用 + 逐个循环对照）。
`BENCH_THREADS` 可设线程数。HALCON 侧对照探针见
`_work/rt_probe/gauss_probe/probe_bench_file.cpp`。

### 11.4 lines_gauss 的 float 复刻（2026-11-26）
- 扫描 `scanResponse` 的 3×3 模板改为 HALCON 的 **float 分组求和**
  （`((top-mid)-mid+bot)` 等），特征向量旋转（q/w/s/inv/cr/cc2、h1/h2
  更新）改为 float；8 ulp 内的 h1/h2 视为相等；亚微米 Newton 步归零。
  效果：对称交叉点 (4,4) 中心样本的投影距离现在精确为 0（与 HALCON
  一致），其余 42/44 点的位置/属性不变。
- 剩余：BLOB 的 2 个属性点（(4,4)/(2.97,4.05)，width 2.451 vs 0.9379）
  仍差；根因是 HALCON 在这两点的 d± 直接命中模型表 x≈2.15，而本实现的
  d±=0 被 completeRuns 用邻居补齐。闭环需响应平面 a5 与 HALCON 逐位
  一致（内部导数滤波器的 float 次序，尚未复刻）。

### 11.5 partition_rectangle（2026-11-26）
`hv::partitionRectangle`（`src/region/partition.{h,cpp}`，接入
`vision_tests region` 的 `partition.*` golden）：
- 以 region 包围盒为基准，**逐轴**判断：extent < 1.5·Size → 该轴不切；
  否则 n = (int)(extent/Size + 0.5)；
- 分界点 = 包围盒起点 + (int)(k·extent/n + 0.5)，末段终点取包围盒终点；
- 每个网格单元与 region 求交，**空单元也输出**，行优先；
- golden：`tests/data/partition_golden.txt`（L 形/正方形/偏移/单行 6 种
  region × 23 组尺寸，逐 patch 逐 run 0 差异）。

### 11.6 select_shape_std（部分，2026-11-26）
`hv::selectShapeStd`（`src/region/select_shape_std.{h,cpp}`）：
- `'max_area'`：返回面积最大者，并列取输入顺序第一个；
- `'rectangle1'`：`100·area/rect > Percent`（严格；等号排除——fill=0.5 在
  P=50、0.8 在 P=80、1.0 在 P=100 均排除），rect 为 smallest_rectangle1
  面积；空 bbox 不通过；
- `'rectangle2'`：未复刻（HALCON 内部的 rect2 与非凸区域的公开
  smallest_rectangle2 不同，L 形内部等效面积 386 vs 公开栅格化 361），
  抛 invalid_argument；
- golden：`tests/data/select_shape_std_golden.txt`（5 种 region × 12 个
  Percent × 2 模式 + 空 region，逐 run 0 差异）。

### 11.7 sort_region（部分，2026-11-26）
`hv::sortRegion`（`src/region/sort_region.{h,cpp}`）：
- 参考点：first_point=(row1, 首个游程 cb)、last_point=(row2, **最后游程
  cb**——实测列排序用 cb 而非文档所说的最高列 ce；5×101 块 + (1,50)
  单点的列序按 cb 0<50 而非 ce 100>50)、upper_left/right/lower_left/right
  = bbox 四角；
- 'row' 先 row 后 col、'column' 先 col 后 row；'true' 递增、'false' 两个键
  同时递减；空 region 剔除；golden 24 组合逐 run 0 差异（region 集无并列键）；
- **'character'（2026-11-27 已实现）**：按“文本行”排序——'row' 下若两
  region 的**行区间重叠 ≥2 像素**（min(row2)−max(row1)+1≥2）视为同一行，
  比较首点 cb，否则比较 row1；'column' 对称（列重叠≥2 → 比 row1，否则
  比 cb）；相等则稳定保持输入顺序。探针 `probe_sortchar2.cpp` 的 d 扫描
  （3 行高：d=1 按列、d≥2 按行；9 行 vs 3 行容差 7）验证该阈值。
  golden `tests/data/sort_region_character_golden.txt`（8 组布局整体平移
  去重 → 32 region × 4 组合逐 run 0 差异）。
- 残余：并列键顺序（HALCON 内部不稳定排序，全等键 n=2..9 的置换不规则，
  需移植 HSort）；'character' 的 golden 已用平移布局规避并列键。

### 11.8 rank_region（2026-11-26）
`hv::rankRegion`（`src/region/rank_region.{h,cpp}`）：
- Width/Height 规整：<3 → 3，偶数 → +1（探针 1/0/-1→3、2→3、4→5）；
- 对平面上每个 (r,c≥0)：cnt = Height×Width 窗口内输入 region 像素数，
  cnt ≥ Number 入选；Number ∈ [1, W·H]（越界 HALCON error 1303）；
- 输出可含输入 region 外的像素（3×3、N=1 即 Chebyshev 膨胀），但坐标
  裁剪到 ≥0（贴边 2×2 的 9×9 输出 bbox 从 (0,0) 起）；空 region → 空；
- 实现：纵向滑窗（按行游程增量）+ 横向滑窗，纯整数；golden
  `tests/data/rank_region_golden.txt`（7 region × 15 组参数，105 项逐 run
  0 差异）。

### 11.9 select_contours_xld（部分，2026-11-26）
`hv::selectContoursXld`（`src/region/select_contours_xld.{h,cpp}`）：
- 仅 `'contour_length'`：长度 = Σ 相邻点欧氏距离（`XldCont::length()`，
  闭合含末→首），条件 `Min1 ≤ L ≤ Max1`（含端点）；Min1>Max1 抛异常
  （对应 HALCON error 1303）；
- golden `tests/data/select_contours_xld_golden.txt`（6 条轮廓 × 38 组区间
  + 长度，44 项 0 差异）。
- 2026-11-28：**direction / curvature / closed / open 已复刻**
  （`select_contours_xld_features_golden.txt`，15 组 0 差异）：
  direction = π−θ_TLS，dir/dir+π 任一落入窗口（端点包含、支持跨 2π）；
  curvature mean=Σ|d|/n、std 为 |d| 的样本标准差，0/0 表示判据失效；
  closed 首尾距≤Max1、open 首尾距>Min1，闭合轮廓首尾距按 0；
  闭合轮廓回归追加首点。仅 maximum_extent 未复刻。
- 同轮调研（未实现，已记 todo）：`gen_region_polygon_filled` 取整规则未解。
- **`interjacent('border'/'medial_axis')`（2026-11-27 已实现）**：见 §11.16。
- **`expand_region('image')`（2026-11-28）**：见 §11.15。

### 11.10 length_xld / maximum_extent 调研（2026-11-26）
- `hv::lengthXld`（`src/region/xld_features.{h,cpp}`）：逐轮廓弧长，与
  `select_contours_xld('contour_length')` 同源，golden 逐项 ≤1e-9。
- `maximum_extent` 调研：反编译 `HXLDSelectCont`（sub_182CECBD1，
  CIPXLDCont.c:16993+）显示它维护 8 个极值索引 R13[0..7]，极值比较用
  **截断整数坐标**（vcvttss2si）且严格越界才更新，最后对 R13[i] 与
  R13[(i+3)%8] 调 euklid 取最大（Haralick 8 极值点）。但随机 11 点轮廓
  的 HALCON 实测 3.064639 既不等于全点两两最大 3.639966，也不等于截断
  极值两两最大 3.491481，R13 的更新语义未解出（反例已记 todo）。

### 11.11 smooth_contours_xld（2026-11-26，已实现）
`hv::smoothContoursXld`（`src/region/xld_features.{h,cpp}`）：
- NumRegrPoints 必须为奇数且 ≥3（1/2/4 → error 1301）；
- 半径 r=(k-1)/2；开轮廓窗口 [max(0,i-r), min(n-1,i+r)]；闭合轮廓按 n
  取模环绕且 r 上限 (n-1)/2（n=4 的 k=5 与 k=3 输出相同、n=5/6 的
  k=7 与 k=5 相同）；闭合输出末尾重复首点（n→n+1）；
- 窗口内正交最小二乘拟合（θ=½·atan2(2Σuv, Σ(u²−v²))，均值 m），当前点
  投影到过 m 的直线；
- golden `tests/data/smooth_contours_xld_golden.txt`（7 种轮廓 × k=3/5/7，
  17 项逐点 ≤1e-6；随机 10 条轮廓 × k=3/5/7 = 30 项另存
  `smooth_contours_xld_random_golden.txt`，全过）。

### 11.12 gen_polygons_xld('ramer')（2026-11-26，已实现）
`hv::genPolygonsXld`（`src/region/xld_features.{h,cpp}`）：
- Alpha 必须 > 0（0/-1 → error 1302）；距离为**到线段**的距离（投影落在
  端点外时取端点距离；backtrack 探针 α=2.05 保留、2.3 合并）；
- 每次取"首次达到最大距离"的点切分（并列取先出现的，tie/pentagon 探针）；
  开放轮廓端点固定；1/2 点轮廓原样返回；
- 闭合轮廓：先以首点 p0 的最远点（并列取先）作初始切分点，再对两段链
  分别 RDP；输出点列以 p0 结尾（对应 HALCON npts=nseg+1）；
- 实现注意：第二段链的 keep 数组按 x2 的绝对下标（0..n）索引，
  rdpMark 写入绝对下标（早期按段内下标会漏点并越界）；
- golden `tests/data/gen_polygons_xld_golden.txt`（生成器
  `_work/rt_probe/gauss_probe/gen_polyapprox_golden.cpp`；10 种轮廓 ×
  23 组 α，点数与点列逐项 ≤1e-6，23 项全 PASS）。

### 11.13 facet 链化（2026-11-27 架构已解码）与 split_contours_xld（2026-11-26 调研）
- **filter 映射**：`edges_sub_pix` 的 'sobel' 内部值 = **4**（facet 精确
  路径），'sobel_fast' = **21**（fast 路径）；`create_shape_model` 的
  `IPMatchShape.c:51613` 用 `IPEdgesSubPix(...,4,1.0,1.0,1.0,...)`
  → 建模链路必经 facet。剩余缺口只在链化 `sub_180EA9FC0`（0x3ca0）。
- **内部调用基建**：`HPGetComp` + `HPGetImage` 取内部图像结构
  （低 32 位=type，[1]=data）；`DBFetchDRegion` 取内部 HrlRegion
  （nRuns@+4、runs@+280）；`sub_181067680` 可按 RVA 调用成功（rc=2）
  并 dump 5 平面。输入须为 real 图、区域先内缩 2px。探针
  `_work/rt_probe/gauss_probe/probe_facet_planes.cpp`。
- **链化常量表**（RVA 0x36E1ED0）：0.5/1/3/-1/FLT_MAX/9/π/2π/255/
  65535/1.27324/π/2/π/6/0.6，与 |Δθ|<π/6、0.6 阈值一致。
- **链化架构（2026-11-27）**：本机 CPU 掩码不全，走非 AVX2 的
  `sub_180EC7660`（RVA 0xEC7660；钩子实测 0xEC3640 从未被调用）。
  `sub_180EA9FC0` 先建分量表并排序，链化主体在 7660：
  1) 分量 region 膨胀 7 + 裁剪，`IPFRLThresh(H, DBL_MAX)` 后
     `HRLConnectedComponents`（8 连通）；
  2) 每像素 24 字节记录 {r16,c16,double H,flag}，按 H 降序 `HQSort`
     （comparator sub_180E96D20），写 4/8 字节 rank 映射；
  3) 按 H 降序取种子；θ = atan2(o3,o2) 折叠 [0,π)；
  4) 种子用 4 方向表（0x36E1D00，8 项 2 候选）连两端，
     条件 |Δθ| < π/6；
  5) 续走用 8 方向表（0x36E1D80，8 码 × 3 候选，主方向 45° 步进，
     从 (1,0) 起逆时针）；code=round(4θ/π)∈0..4，按上一步方向重映到
     0..7（0↔4、1↔5、2↔6、3↔7）；打分=距离+折叠角差，取最小；
  6) 输出 `HAllocXLDCont` + row/col 4 字节拷贝，附 "angle"（θ+π/2
     归一到 [0,2π)）与 "response" 属性；
  7) 链尾对被链上点 3×3~5×5 邻域（reflect-101）清 H/rank。
  未定：链缓冲的逐点追加在伪代码中不可见（只见 index 0 与反转/拷贝）、
  `sub_180E96D20` 比较器、7660 的 a20 结构体（hook 实测
  [0]=轮廓数组指针、[1]/[3] 含容量 100）。钩子探针
  `_work/rt_probe/gauss_probe/probe_hook_chain.cpp` 首次调用参数正确
  （a13/a14=12，a15/a16/a18=20/40/3 为 double），但 trampoline 对
  首 12 字节含 RIP 相对指令的函数不可靠（后续重入参数为垃圾），
  需要改用 VEH/硬件断点才能稳定取中间状态。
- **split_contours_xld 阻塞**：HALCON 20.11 仅提供 legacy 原型，
  C++ legacy 调用在本机无限挂起（probe_split.cpp，需 taskkill），
  HDevEngine 路线 exit 127；语义无法取得，暂不复刻。

### 11.15 expand_region（Mode='image'，2026-11-28）
`hv::expandRegion`（`src/region/expand_region.{h,cpp}`）：
- 域 = 所有输入 region ∪ ForbiddenArea 的 [0..maxRow2] × [0..maxCol2]
  （探针：仅 2x2 区域时只向上/左扩张、右/下被域边界截断；加一面
  (0,8)-(20,9) 的禁区墙后，向下可扩到 maxRow2=20）。
- 每个输出 region_i = 域内、不在禁区、与 region_i 的 4 连通 BFS 距离
  ≤ Iterations 的像素；冲突取距离更小者，距离相同取**下标更小**者
  （tie3/vert2 探针）；BFS 不能穿过禁区（墙后像素不分配）。
- Iterations=0 原样返回；负数 error 1301；'maximal' 迭代到收敛（域内全分配）；
  空 region → 空输出且不参与域。
- Mode='region'：官方文档明确“不扩张，只拆分重叠 region”。不重叠时输出=
  输入（已实现）；重叠时抛异常。2026-11-28 调研：单步规则「独占部分 ∪
  邻接独占部分的重叠像素（多 region 取小下标），其余丢弃」可解释
  h1..h5/v1..v3/c1..c4，但随机用例 r6 的 4 个重叠像素全部被丢弃，
  规则仍缺条件，未实现。
- golden：`tests/data/expand_region_golden.txt`（8 组输入 × 23 CASE，含
  maximal 与 region 无重叠）+ `tests/data/expand_region_random_golden.txt`
  （随机 12 组，含重叠/禁区/2-4 个 region），生成器
  `_work/rt_probe/gauss_probe/gen_expand_golden.cpp`、`gen_expand_rand.cpp`。
- 2026-11-28：改为 HALCON 的**全局波前模型**（标签平面 i+1/-1 →
  重叠释放为自由 → 行优先入队 → 下/左/右/上 先到先得、不覆盖），固定
  23 组 + 随机 12 组共 35 组 golden 全部逐 run 一致。

### 11.16 interjacent('border' / 'medial_axis')（2026-11-27）
`hv::interjacent`（`src/region/interjacent.{h,cpp}`）：
- HALCON 20.11 实测与文档不一致：n=1 时输出 = boundary(region,'inner')；
  n≥2 时**只处理前 n-1 个**输入 region（最后一个被忽略），输出 =
  skeleton(union1(boundary(r_i,'inner')))（5×5 方块各 12 像素，n=2/3/4
  面积 12/24/36）。
- 'medial_axis'：skeleton(complement(union1(Regions)))，complement 相对
  **128×128 的 full 域** (0,0)-(127,127)；4 组探针面积/bbox 完全一致
  （88/115/133/98/94）。该模式没有 n-1 现象（所有 region 都参与 union）。
- 'mixed'：文档管线（erosion1 cross → union1 → complement → skeleton）
  实测面积 108，而 interjacent('mixed') = 83，内部实现与文档不符，
  未复刻，抛异常。
- golden `tests/data/interjacent_golden.txt`（7 组输入 × border/medial_axis，
  14 项）+ `interjacent_random_golden.txt`（10 组随机 × 2 模式，20 项），
  共 34 项逐 run 0 差异；生成器
  `_work/rt_probe/gauss_probe/gen_interj_golden.cpp`、`gen_interj_rand.cpp`。

### 11.14 回归状态
`vision_tests region` PASS all（含 sobel/intensity/lines/edges 全部
golden）；`matchTest --selftest` PASS；`ctest` 5/5。

### 11.17 edges_sub_pix('sobel') facet 链化闭环（2026-11-29）
- `src/filter/facet_chain.{h,cpp}` 新增 `buildFacetChains`：完整复刻
  sub_180EC7660 的 HQSort 选种（0x7F8610）、T8/T4 方向表 + remap、
  float32 代价、owner 标记、端点连接（精确 row 匹配 / 最近点复制 /
  记录）与两臂反转拼接，最后用 `sliceFacetChainsByRecords` 切分。
- `src/filter/edges_sub_pix.cpp` 的 sobel 分支改为构造 5 个 float32
  facet 平面（方向用 sub_180EA8F40 的半角闭式：
  t=0.5*(p4-p2)/p3, r=sign(t)(sqrt(1+t²)-|t|), mask=|p2-p3r|>|p4+p3r|,
  (o2,o3)=mask?(1,-r):(r,1)），不再用骨架链。
- 12×12 BLOB：`edges_sub_pix('sobel',1,20,40)` = 20 链 / 68 点，与
  esf2_out.txt 逐链逐点 ≤1e-6；STEP sobel 12 点不变。
- 新 golden `tests/data/facet_walk_blob_golden.txt`（5 平面 + 20 链）；
  新测试 `facet_chain.walk.*`、`edges_sub_pix.blob.sobel.*`。
- 回归：`vision_tests region` PASS all、`matchTest --selftest` PASS、
  `ctest` 5/5。

#### 11.17.1 sobel_fast 开链方向（同日）
- 证据：`check_fast_dir` 对 edges_rand_golden 的 18 条 sobel_fast 开链，
  不按梯度反转时 18/18 与 HALCON 同向；按梯度反转 5 条反向。
- 修改：fast 路径 `revFast=false`（方向 = 骨架链固有方向）；
  `edgesSubPixRandomGoldenTest` 的 sobel_fast 改为逐点逐序断言。

#### 11.17.2 其余精确滤波入口（同日探针）
- probe_ipedges：shen→IPEdges filter=3；deriche1/lanser1→1（a10=0/1）；
  deriche2/lanser2→2（a10=0/1）；canny 不调用 IPEdges。
- 链路 amp 是 float32 `sqrt(gx²+gy²)`（deriche2 64×64 上差 0.014 mean /
  0.063 max），不是整数度 sec 表；残差来自导数轴递推，待逐值复刻。
- facet/滤波 worker 均走标量分支（CPU 掩码=1）。

#### 11.17.3 facet 链语义最终修正（同日）
- 标量 HQSort 0x7F96E0 的 median-of-3 为三次比较交换（旧两次版在
  deriche2 的相等幅值组排列不同）；facet_chain.cpp/lines_gauss.cpp 已修。
- T4 标记改到 append/owner 检查之前；臂 1 回种子闭环时跳过臂 2；
  记录门限改为 amp>=High。三处均由 deriche2 BLOB 的探针对拍证实。
- 修正后 deriche2 离线模型与 HALCON 的 5 个种子/5 条原始链一致
  （13 点环链逐点相同）；残余为内部 DS 滤波 float32 递推差（~2e-4），
  需逐位复刻后才能闭环其余滤波。

#### 11.17.4 内部 DS 滤波 byte/real 路径差异（同日晚）
- probe_edges_real：real 输入 edges_image('deriche2') 的 real amp 与
  自算 float32 hypot 在 4096/4096 像素上 ≤1e-5（公开 real 路径已逐位）。
- 但 edges_sub_pix(byte) 的链路 amp 与该 hypot 差 mean 0.014/max 0.063
  （相对 ~1e-3，随角度增大），说明 byte 输入走 byte 专用 DS 实现；
  这是其余滤波（及 mean 分位）残差的根因，下一步按
  sub_181864760 的 byte 分支逐位复刻。

#### 11.17.5 byte AmpPhi 精确获取（同日晚）
- 直接调用导出 IPEdges（0x1444600）：a11=1 输出 gx/gy，a11=0 输出
  byte AmpPhi 的 amp；后者与 edges_sub_pix 链路 a4 逐位相同。
- 自算导数（double→float32）与内部 gx/gy 全部 4096 像素差 ≤9.2e-6。
- byte amp 不是 hypot：与 sqrt(gx²+gy²) 差 ±2e-3 且非 r 单值；
  标量 sub_18183AA40 预生成 0..135° sec 表，逐像素合成待解码。
- 新 golden：tests/data/deriche2_byte_amp_golden.txt（INPUT/GX/GY/AMP）。

#### 11.17.6 AmpPhi 公式解出；deriche1/2、lanser1/2 接入（2026-11-29 夜）
- **推翻 11.17.5 的“sec 表/非 hypot 待解”结论**：amp 合成是
  `φ=atan2(gx,gy)` 折到 [0,π]、`idx=trunc(φ·1000)`、查 3143 项
  毫弧度表，按 φ∈[π/4,3π/4] 选 gx 或 gy 相乘（float32 存储）。
  表由 `a=i·π/3142`、`1/cos`/`1/sin`/`−1/cos` 三分段生成，与 dump
  逐位相同；lanser 标志选第二张表（`amp_phi_lanser_table.inc`）。
- deriche2 byte AmpPhi 验收：HALCON float32 梯度重放 3552/4096 逐位、
  其余 ≤1 ulp；自算 double 梯度端到端 max 1.14e-5。
- **deriche2/lanser2 进入 facet 链**：BLOB 8 链/28 点（1.16e-5）、
  9 链/29 点（3.73e-5）；STEP 1.1e-3 / 4.4e-4。
- **deriche1/lanser1 幅值**：`deriche1Gradients/deriche1Amplitude`
  （平滑 `(1+α|k|)E^{|k|}`、导数 `kE^{|k|}` 奇核递推），STEP 4.6e-5；
  BLOB deriche1 1 链/21 点，逐点最大 3.3e-3（对角步进插入 L 角像素
  (4,3) 等的 facet 位置；见 §G.7 的 2026-11-30 补记）；lanser1 的链
  lanser1 走 16 像素（跳过 4 个内角像素），已按环序输出：17 点、
  maxd 7.8e-3（`edges_sub_pix.lanser1.blob.*`）。
- **探针 bug**：`probe_ipedges_blob` 对纯数字输入误跳 10 字符，12×12
  结果错位；修正后内部/公开 amp 逐点一致（≤0.05），旧“双峰/排列”
  观察作废。
- 新测试：`deriche2.byteamp.*`、`deriche1.amplitude`、
  `edges_sub_pix.deriche2/lanser2/deriche1.blob.*`；golden
  `deriche2_byte_amp_golden.txt`、`deriche1_amp_golden.txt`、
  `der2_lanser2_blob_edges_golden.txt`。

#### 11.17.7 随机噪声图回归与 facet 平面核验（2026-11-30 夜）
- 新增 `edges_rand2_golden.txt`（5 滤波 × 4 例 16×16 噪声图）与
  `edgesSubPixRand2GoldenTest`：deriche2/lanser2 链数/点数 4/4 一致、
  点差 1.4e-2～3.5e-2；sobel 3/4 结构一致、1 例缺一条低对比水平段；
  deriche1/lanser1 的 HRLSeg 段级分裂未复刻（仅记录）。
- `probe_chain_case0`（hook 0xEC7660）取到 sobel case0 的 HALCON 输入
  平面：valid/dir/row/col 覆盖**两列（2 像素宽带）**，我们的
  Hessian+Newton 只有 1 像素脊；amp 疑似由调用方另算、种子列表经
  a4 传入。行走语义本身在 BLOB 上已对齐，差在平面生成。
- deriche1/lanser1 闭合环路径：deriche1 21 点（3.3e-3）、lanser1
  17 点（7.8e-3），已纳入断言。

#### 11.17.8 facet 链化三修正；五类滤波噪声图闭环（2026-12-01）
- **0.6 阈值**：facet worker 的 |t·a|/|t·b| 上限由 case0 的 HALCON
  平面反推（接受 0.5894/拒绝 0.6149）。
- **按 8 连通分量建种子**：记录 = 分量内 amp>=High、行优先 + HQSort；
  无 [2,h-3] 内缩（STEP 记录含首末行；case0 水平弱边各自成链）。
- **开链端点退出前补一次 T4 标记**（避免 STEP 端点旁的 2 点伪链）。
- 结果：随机噪声图上 sobel/deriche2/lanser2 点差 ≤6e-6，
  deriche1/lanser1 ≤2e-4（链数/点数 4/4 一致）；canny 仍为近似。
- deriche1/lanser1：闭合环走环序路径，开放边改走同一 facet 管线
  （probe_chain_bp2_d1 证明其 BLOB 也调用 7660）。

#### 11.17.9 canny/mshen（2026-12-01 续）
- canny 映射 Filter→4，仍走 7660（probe_chain_case5_canny）；
  实现改为 gauss+Sobel÷4+facet（补上漏掉的 ÷4），随机图 4/4 结构一致、
  点差 1.6–3.2e-2；HALCON 的 Gaussian 导数滤波器仍未复刻。
- mshen = shen + 'm' 标志（v9=1/a10=1）：gx/gy 与 shen 相同，仅幅值
  修正；拟合 amp_m = amp_s·(1+sin(2θ_q)/3)（θ_q 为 shen 的量化方向角），
  残差 ~2%，随机图 3/4 结构一致，mshen 幅值表未 dump。

#### 11.17.10 合并模式：shen/mshen/canny 闭环（2026-12-01 续）
- hook 7660 对照确认记录有两类语义：float 路径（sobel/deriche2/
  lanser2/canny）flag=1 → 切分且保留 attach 链；uint2 路径
  （shen/deriche1/lanser1）flag=0 → 只用主链、attach 链并入。
- `FacetChainResult` 增加 `merged`；shen 改走 facet 链 + 合并模式：
  BLOB 0.14→0.0107 px，随机图 4/4 结构一致；mshen 4/4 结构一致
  （点差 ≤7e-2）；canny 4/4 结构一致（≤3.2e-2）。
- 7 类滤波的随机噪声图 golden 全部纳入断言。

#### 11.17.11 canny 幅值闭环（2026-12-01 续）
- canny amp = 2·hypot(derivate_gauss x/y, sigma=Alpha)：derivate_gauss
  的阶跃峰值为 Δ/2，×2 后与 HALCON 一致；随机噪声图 4/4 例结构一致、
  点差 ≤5.7e-5，STEP 0。edges_sub_pix 的 canny 已是精确路径（仅
  derivate_gauss 的 float32 末位差）。

#### 11.17.12 shen/mshen 幅值公式解码（2026-12-01 夜）
- IPShCorrection（0x1878840）生成 181 项表：shen T=1/max(|cos|,|sin|)，
  mshen T45=1.87086（dump 于 shcorr_mshen_0.txt），与 alpha 无关。
- 逐像素 deg 用 3 张 atan 表（比例 64/8/1，阈值 2.15/7.12/95.5），
  分量选择 46..134；probe 重放 shen 144/144 逐值。
- 但我们的 gx/gy 与 HALCON double 差 ~1e-4，查表量化放大后 BLOB
  点差反而变差，故保持 hypot（0.0107）与 mshen 拟合式（≤7e-2）；
  剩余需先逐位复刻 ShS 滤波。

#### 11.17.13 shen/mshen 闭环（2026-12-01 夜，续）
- 关键更正：facet 输入 amp 是**未量化 float32**（内部 IPEdges 的
  float 输出）；`edges_image` 的公开 Amp 才是 uint2。取消 uint2 取整
  后随机图点差从 1e-2 降到 1e-4 级。
- ShS/ShE 递推（`E=exp(-α)`、prologue 截断 `floor(9.21034/α)`、
  reflect-101，见 `edges_sub_pix.cpp` 头部注释）用 double 实现；
  gx/gy 输出按 float32 取整。
- `shsAmplitude` 按 IPShEAmpPhi 公式（x0=gy、x1=gx、三张 atan 表
  截断查表、46..134 分量选择、IPShCorrection 表）计算幅值。
- 验收：STEP shen/mshen 3.8e-6；BLOB shen 对齐 2e-6；随机 shen
  ≤4.8e-4；mshen 4 例 ≤6.8e-3。测试容差收紧（STEP 1e-5、
  BLOB ring 1e-5、随机 shen 1e-3、rand2 mshen 1e-2）。
- 残余：边框 ~9 px 内的 amp 受递推 prologue 的 worker 内部处理影响，
  与 HALCON 差至 0.05，导致随机图点差 ~5e-4。（该结论已被 §11.17.14
  取代：amp 实际已逐像素一致。）

#### 11.17.14 shen/mshen 幅值与 facet 位置的最终解码（2026-12-01 深夜）
- 用 probe_hook_she（hook 0x187F8E0 AVX amp worker）确认：a2=−smx^T、
  a3=gx^T；worker 逐列用 a2 做 ShE 递推得 gy（与我们差 ≤1e-4）。
- 幅值门限：run 起点（图像 row=h−1）用单门限 |gy|<0.5→|gx|；主循环
  用双门限 |gx|<0.5→|gy|、|gy|<0.5→|gx|，否则 r=gx/gy 查表。
- atan 表由 probe_sh_tables dump（`src/filter/sh_atan_tables.inc`）；
  1x 表 i=36..38 为 89（解析 round 为 88），必须用 dump 表。
- 重放 HALCON 的 facet amp 平面：256/256 逐值一致（≤1e-5）。
- 验收：STEP 3.8e-6、BLOB shen 1e-6、随机 shen ≤7.8e-5、rand2 mshen
  ≤2.5e-5；容差收紧为 STEP 1e-5 / BLOB ring 2e-6 / 随机 shen 1e-4 /
  rand2 mshen 1e-4。
- 唯一残差：随机 shen (3,8) 点 7.8e-5（golden row=3.0，特征向量
  Newton 给 2.99992）。近垂直法向（p3=−0.0088、λ 差 60.8）使半角
  r=sqrt(1+t²)−|t|（t≈3450）对平面末位极敏感：HALCON 的平面
  （p3=0xbc1063ff/p4=0xc279d5ae）使 r 下溢为 0，我们 double 求和取整
  差 1/4 ulp → r=2.44e-4。sub_181067680 用 FMA/rcpps；本轮已把方向
  平面改为 double 求和后取 float（与 HALCON 差从 5 ulp 缩到 1–4 ulp）。
  要压到 1e-6 需逐位复刻其 FMA/rcpps 平面次序。

#### 11.17.15 deriche1/lanser1 BLOB 残差定位（2026-12-02 凌晨）
- `HV_DER1_NORING=1` + `HV_DER1_U2=1`（uint2 幅值走 runFacet）：
  deriche1 得到 1 链/21 点，maxd=3.33e-3，与环序路径相同；lanser1
  仍需环序路径的 4 个内角跳过（17 点）。
- 结论：BLOB 的 3.3e-3/7.8e-3 不是环序走法造成的，而是内部 DS
  幅值与 HALCON 的 uint2 amp 差（mean 0.0037 / max 0.031），量化后
  个别像素差 1，facet 平面随之偏移。闭环需先复刻 IPFFVDSFilter 的
  float32 递推/prologue。
- 本轮把 deriche1Line 改为精确 prologue（xdest_fsize(1,0) 权重
  w[k]=(1+αk)E^k，镜像卷积初始化状态），替换 pad-32 近似：mean 仍为
  0.003715（改前 0.00371526），内区 0.00390 > 边界 0.00240——证明
  误差在内部 float32 累加，不在边界。闭环需复刻 DS worker 的 float32
  运算次序。

#### 11.17.16 DS/VDE worker 挂钩（2026-12-02）
- probe_hook_vds（hook sub_181864760）在 deriche1 BLOB 上命中 16 次，
  a2 输入平面内容不是灰度图，来源未解。
- probe_hook_vde_amp（VEH 钩 IPFFVDEAmpPhi）dump 到幅值 worker 的
  a2≈−24…、a3≈0.02… 两个中间平面；我们的 gx 与公开 uint2 amp row0
  一致，说明 VDE worker 消费的是 DS 滤波自己的中间平面（非 gx/gy）。
- 公开 real ampf_deriche1 == ampf_lanser1，而 uint2 两者不同（lanser
  表只影响 uint2）；facet a4 平面与公开 real amp 差 mean 0.0218。
- 下一步：解出这两个中间平面的构造（DS 滤波输出归一化），再拟合
  float32 递推次序。
- VDE worker 输出平面 a8 与公开 float amp 在有效像素一致（0/8.99/
  19.515…），即 a2/a3 是真实输入。最佳比例拟合 scale=1.00002883、
  缩放后残差不变（0.00375 vs 0.00371）——排除归一化系数问题，误差
  为分布式 ~3e-4 相对，来自递推形式/prologue。
- 新增 BLOB uint2 amp golden（`der1lan1_blob_amp_golden.txt`）与
  测试：deriche1 exact 132/144、max 1；lanser1 exact 44/144、max 14。
  HALCON 的 lanser1 amp 比 deriche1 大 0–15.6%，而我们的
  `amp_phi_lanser_table.inc` 修正反而小于 sec——lanser AmpPhi 的
  索引/用法需重新解码。
- 隐含系数（amp_lan/|comp|）：φ=45° 为 1.5816（sec 1.4142，+11.8%）、
  33.2° 为 1.3476（sec 1.1945）、12.5° 为 1.0532（sec 1.0243）、
  90° 为 1.0。dump 表 idx785=1.3327 小于 sec，无法解释；lanser1 的
  差异很可能来自不同的梯度滤波（Lanser 递推），需实现/验证
  sub_181864760 的 lanser 分支。
- **更正**：dump 内部 facet amp 平面（probe_chain_bp2_d1/lan1）后
  发现 lanser1 的内部 amp **小于** deriche1（0.943 比值），与我们的
  lanser 表一致——公开 uint2 amp_lanser1 是另一条计算，不是 facet
  输入；lanser 表对内部路径正确，无需单独的 Lanser 递推。新增
  `der1lan1_blob_facetamp_golden.txt` 与断言：deriche1 mean
  0.0112/max 0.0274、lanser1 mean 0.0106/max 0.0243。

#### 11.17.17 facet 边界与 lines_gauss 交点残差（2026-12-02）
- facet 平面边界：用 shen 的平面 dump 在 (0,5) 验证，5 个平面与
  **reflect-101** 逐值一致（diff 0），零边界差 18.8——facet 平面边界
  规则即 reflect-101，本实现正确（G.1 的“border=0”顾虑不适用于平面）。
- lines_gauss 仅剩的两点（44 点中）：d=1.39e-3，沿法线方向，位于
  链交叉点；按 sub_1810B765B 的 float32 半角+Newton 重写后位置完全
  不变且覆盖率略降（已回退）——残差来自导数平面（derivate_gauss vs
  内部 IPFGauss，~1e-6..4e-6），需先定位内部导数滤波器的 CPU mask。

#### 11.17.18 sobel_amp sum_sqrt 性能优化（2026-12-02）
- byte sum_sqrt 的 AVX2 内核改用 `vpmaddwd` 精确计算 gx²+gy²
  （unpack 交错 + madd_epi16 → int32 平方和，再 cvt+sqrt），去掉 4 次
  float 乘法和一次 permute。单线程 1024² 0.497→0.36 ms（-27%），
  16 线程 0.131→0.123 ms；全部 sobel golden 与回归保持通过。

#### 11.17.19 facet 五平面精确 float32 序列（2026-12-02，shen 闭环）
- **方法**：`probe_facet_lab`（gauss_probe）以 inline hook 截获
  `sub_181067680`（RVA 0x1067680），调用前用哨兵 −12345 预填 5 个
  输出平面；函数只写 region 内像素，未写位置保持哨兵 → 得到精确的
  “已计算”掩膜（shen 16×16 上 136 个像素）。用 PATTERN 环境变量替换
  输入 amp 平面做受控脉冲/随机实验。
- **反推结果**（全部 float32 顺序，见 `edges_sub_pix.cpp` `runFacet`）：
  - `Ir = ((a20−a00)+(a21−a01)+(a22−a02))·(1/6f)`；
  - `Ic = (colR−colL)·(1/6f)`，`colX=(top+mid)+bottom`；
  - `p2 = ((q0+q1)+q2)·(1/3f)`，`q=(top−2·mid)+bottom`；
  - `p3 = ((a00−a20)−(a02−a22))·k4f`，
    `k4f = nextafter(0.25f,0) = 0.2499999850988388f`；
  - `p4 = ((colL−colC)+(colR−colC))·(1/3f)`。
- **验证**：Ir/Ic/p2/p3 在 136 个已计算像素上逐值 136/136 一致；
  p4 119/136（其余 1–2 ulp），(3,8) 与全部链点点精确。
- **位置**：同一 float32 半角方向（`nrm` 一次 Newton 精化，
  mask 分支 `(a,b)=(nrm,−r·nrm)` 否则 `(r·nrm,nrm)`）+ Newton 步
  `H=(p2a+2p3b)a+p4b²`、`L=Ir·a+Ic·b`、`t=L/H`、
  `row=r−t·a, col=c−t·b`。近垂直边上 `r` 在 float32 下溢为 0，
  随机 shen 的 (3,8) 由 2.99992 变为精确 3.0。
- **效果**：STEP shen 3.8e-6→**4.3e-7**；随机 shen 7.8e-5→**≤8e-6**；
  BLOB shen 2e-6；sobel/deriche2/lanser2 随机图 ≤2e-6。全量回归
  1435 PASS、matchTest --selftest PASS、ctest 5/5。

#### 11.17.20 estimate_noise mean/least_squares：byte amp 表闭环（2026-12-02）
- **根因**：`IPEdge.c sub_181448BC0` 按输入像素类型分派 amp worker——
  byte 图（`*a2==1`）走 `IPFBVDEAmpPhi`（sub_181839160），real 图走
  `IPFFBVDEAmpPhi`。前者用 `IPCDCorrection` 的 91 项整度修正表
  `T[deg]`（45°=4/3、0°/90°=1），后者用 3143 项毫弧度 sec 表。
- **解码**（IPRecFilter.c 11776–11796）：`ratio=min/max` → 字节表 →
  `T[d]`，`d=round(φ·180/π)` 折到 [0°,90°]，`comp` 按
  φ∈[45°,135°] 取 gx 否则 gy；`amp=trunc(|comp·coef|+0.5)`。
- **验证**：64×64 结构图上，T 路径与 HALCON byte amp 逐值
  **3962/4096**（±1 共 133、±2 共 1），thr=24/39/63 的选区只差
  1–2 像素。mean P10/P25 逐位一致（35.793792/36.969760）、P50
  49.135674（rel 3.2e-6）；least_squares P25/P50 rel ≤1.1e-3；
  noise2 UNI 全逐值。
- **实现**：`deriche2Amplitude(..., cdByteTable=true)` 选择 T 表；
  `selectHomogeneous` 改用它；`edges_sub_pix` 的 facet 链路仍用
  sec 表（a4 golden 不变）。
- **结果**：matchTest --selftest 0 失败（此前 7 项）、
  vision_tests region PASS all、ctest 5/5。

#### 11.17.21 interjacent('mixed') 复刻（2026-12-03）
- 反编译 CIPInterjacent（sub_1827EEC40，CIPTransRegs.c:1060-1102）：
  管线与文档一致（erosion1(cross,1) → union1 → complement(128×128) →
  skeleton），差异在两点：**只处理前 n-1 个输入**（最后一个忽略），
  且 erosion1 以结构元 bbox 中心 (1,1) 对齐当前像素（偏移应为
  (-1,0),(0,-1..1),(1,0)）。早期实测面积 108 vs 83 即由此而来。
- n=1 时并集为空 → skeleton(full 128×128) = 中心 2 像素。
- 新增 golden：`interjacent_mixed_golden.txt`（7 组固定，含
  touch/overlap/dot）+ `interjacent_mixed_random_golden.txt`（10 组随机），
  17 项逐 run 0 差异。测试 `vision_tests region` 全绿。

#### 11.17.22 edges_sub_pix('sobel') BLOB 链集合闭环（2026-12-03）
- 本实现与 HALCON 20.11（probe_esf2）在 12×12 BLOB 上均为 **20 链/68 点**；
  按“无序链集合 + 允许反向”逐点比较：68 点 max 1e-6，链长分布完全相同。
  （此前 doc 记录的“1 链/21 点、近似”已过时。）
- 唯一残余：20 条链的**输出顺序**（HALCON 的 HRLSort/连接记录顺序）尚未
  复刻；测试 `edges_sub_pix.multi.BLOB.sobel.*` 按集合断言，golden 追加
  `EDGESUBMULTI` 段到 `tests/data/subpix_golden.txt`（来源 probe_esf2）。
- 顺带：interjacent('mixed') 同日闭环（见 §11.17.21）。

#### 11.17.23 edges_sub_pix 吞吐：热点 getenv 与阶段剖析（2026-12-03）
- 新增 `vision_tests bench --op edges`（与 HALCON 侧
  `probe_bench_edges.cpp` 同图同参）。
- 剖析（512×512 blister_albedo，单线程）：pre(灰度+Sobel) 2–3ms、
  amp 滤波器 6–7ms、facet 五平面 13–14ms、**链构建 44–62ms**、
  XldCont 构造 4–6ms（修复后）。
- **主因不是 SIMD**：`runFacet` 的每条链、`buildFacetChains` 的每个
  8 连通分量都在调用 `std::getenv("HV_FACET_DEBUG"/"HV_FACET_TRACE")`，
  密集图上有 2 万+ 条链/分量，MSVC 的 getenv 每次扫描环境块 →
  占总时间 40–60%。改为每次调用只读一次后：sobel 135.8→61.9ms、
  deriche2 149.6→86.6ms、lanser2 167.1→65.4ms、shen 90.1→65.6ms、
  deriche1 93.2→83.1ms。
- 同时删除 deriche1/deriche2/lanser2/canny 路径里未被使用的
  smoothImage+Sobel+magnitude 预处理（结果不变，测试全绿）。
- 现状（512² 真实图，默认线程）：我们 62–87ms vs HALCON 17–35ms；
  单线程对齐后为 HALCON 的 1.0–1.35×（deriche1 约 2.1×）。
  剩余瓶颈是串行链构建与未并行化；HALCON 的多线程带来 1.7–2.4×。

#### 11.17.24 edges_sub_pix 并行化与再提速（2026-12-04）
- 相对本轮开始（同一 512×512 真实图、默认线程）：
  sobel 135.8→39.7ms、shen 90.1→20.4、deriche2 149.6→26.2、
  deriche1 93.2→27.8、lanser2 167.1→27.6ms（3.4–6.1×）。
- 与 HALCON 20.11 默认线程（32.2/22.6/30.2/15.8/28.4ms）：
  shen 0.90×、deriche2 0.87×、lanser2 0.97×（我们更快），
  sobel 1.23×、deriche1 1.76×。
- 改动：
  1. facet 五平面、sel 阈值、shen 幅值合成、deriche1 量化、通用 NMS
     全部加 OpenMP（逐像素互不依赖）；
  2. 链化按 **8 连通分量并行**（分量 owner 不相交、链/记录局部化后按
     分量顺序合并，输出顺序与串行一致）；
  3. 分量像素改为单缓冲 + begin/end 区间，去掉数万个小 vector；
  4. 去掉 st.on（直接用 planes.valid）、并行 raw 转换与按记录切分、
     result.raw 改为 move；
  5. deriche1 复用同一次梯度的幅值合成（原先重复两次 TF 递推）。
- 阶段（sobel，512²）：facet 3ms、链 prep ~7ms、并行行走+合并 ~2ms、
  raw 2.5ms、slice 4ms、XldCont ~5ms；HALCON 同级总耗时 32ms。

#### 11.17.25 9344×7000 大图基准与内存/缓冲优化（2026-12-04）
- 输入 `E:\test\fusion_result_20261122_220635.bmp`（9344×7000 = 65.4 MPix，
  24bpp → 灰度），Alpha=1、Low=20、High=40。
- 我们（默认线程）：sobel 1.94s / shen 3.68s / deriche2 3.12s /
  deriche1 6.58s / lanser2 3.19s。
- HALCON 20.11 默认：0.98 / 1.70 / 1.50 / 1.44 / 1.37s（1.9–4.6× 于我们）；
  HALCON `thread_num=1`：2.08 / 4.01 / 4.74 / 4.34 / 4.52s
  → 我们单线程等价下除 deriche1（1.5×）外均更快（0.66–0.93×）。
- 说明：大图上 HALCON 的收益主要来自 **float32 平面 + AVX2（一次 4 条线）
  + 多线程**；我们的递推是 double + 标量（每线串行），在 65 MPix 上受
  内存带宽限制，默认线程下被其 2–3× 并行度拉开。
- 本轮改动：
  1. `deriche2Line` 的 F/B 改为线程局部缓冲复用，去掉逐行分配/清零；
  2. `deriche2DerivAxis` 去掉逐行 `assign(0)`（用到的下标本行都会重写）；
  3. 平滑/求导改为逐轴“平滑→求导→释放”，峰值为 3 张全尺寸 double 平面
     （原 5 张，省 ~1GB@65MP），结果逐位不变。
- 负结果（已回退）：为列方向递归先做 `cv::transpose` 再按行处理——65 MPix
  的 double 转置各约 1.2s，净变慢（deriche2 3.0→5.9s），已还原。

#### 11.17.26 大图再提速：deriche1 重复梯度与缓冲复用（2026-12-04）
- 发现 deriche1/lanser1 的非闭合 facet 路径在 `runFacet(...)` 参数里
  再次调用 `deriche1Amplitude(src)`——内部又跑一遍平滑+求导（65 MPix
  上约 2.5s）。改为复用前面已算好的 gx/gy
  （`deriche1AmplitudeFromGradients`），大图 deriche1 6.58→4.18s。
- `deriche1Line` 的 y/z 状态改为线程局部复用、W 按 alpha 缓存（原先
  每行 2 次分配 + 每行 20 次 `std::pow`）；4.18→3.92s。
- 现状（9344×7000，默认线程）：sobel 1.75s / shen 3.57s / deriche2
  3.06s / deriche1 3.92s / lanser2 3.17s；HALCON 默认
  0.98/1.70/1.50/1.44/1.37s（1.8–2.7×），HALCON 单线程
  2.08/4.01/4.74/4.34/4.52s（我们 0.65–0.90×）。
- 512² 真实图（20 次中位）：sobel 41.3 / shen 23.2 / deriche2 28.3 /
  deriche1 23.8 / lanser2 28.8ms；HALCON 32.2/22.6/30.2/15.8/28.4
  → shen/deriche2/lanser2 持平或更快，sobel 1.28×、deriche1 1.51×。
- 并行缩放（大图）：我们 OMP 1.2–2.5×，HALCON ~2.0–3.0×；差距来自
  HALCON 的 float32 平面 + AVX2 跨线向量化。

#### 11.17.27 列方向按 8 列分块 gather（2026-12-04）
- 大图上真正的带宽瓶颈是**列方向递归的跨步访问**：每个 8B 元素独占一条
  64B cache line。把列方向（S_x/S_y、D_y 等 axis=0）改成按 8 列一组：
  每行读 8 个连续 double（整条 cache line 用满）→ gather 成 8 条连续行
  → 原有单线递归 → 散回。算术与单线版本逐位相同。
- 应用范围：`deriche2DerivAxis`、`deriche2Amplitude::smoothLineAxis`、
  `deriche1DerivAxis`、`deriche1Gradients::smoothAxis`、
  `shsSmoothAxis`/`shsDerivAxis`（shen/mshen）。deriche2Line 去掉逐行清零；
  deriche1Gradients 也改为逐轴“平滑→求导→释放”。
- sobel 路径：不再生成 gx*0.25/gy*0.25 两张中间图，幅值循环内直接
  `fabs(g*0.25)`（2 的幂缩放逐位相同）并加 OMP。
- 9344×7000 结果（默认线程）：sobel 1.45s、shen 2.26s、deriche2 2.22s、
  deriche1 3.19s、lanser2 2.34s；HALCON 默认 0.98/1.70/1.50/1.44/1.37
  （1.33–2.21×），HALCON 单线程 2.08/4.01/4.74/4.34/4.52（我们
  0.47–0.73×，即单线程等价下快 1.4–2.1×）。
- 512²：37.9/21.0/28.1/24.3/26.1ms；shen/deriche2/lanser2 已快于
  HALCON 默认（0.92–0.93×），sobel 1.18×、deriche1 1.54×。

注（2026-12-04 复测）：65 MPix 连续多次运行后机器负载/热量会显著影响
绝对耗时（同一二进制 ±10–20%）。建议用**同一时间窗内的 A/B** 对比。
最近一次 512² 交替测量（各 20 次）：sobel 43.8 vs HALCON 37.5ms（1.17×）、
shen 24.1 vs 26.9（0.90×）、deriche2 34.3 vs 35.6（0.96×）、
deriche1 30.7 vs 20.5（1.50×）、lanser2 34.2 vs 38.0（0.90×）。

#### 11.17.28 平滑轴直读 byte 源（2026-12-04）
- `deriche2Amplitude`/`deriche1Gradients` 原先先把 byte 源整幅 `convertTo`
  成 CV_64F（65 MPix 上 523MB 写 + 两遍读），平滑轴再读这张图。改为平滑
  轴直接从 byte 源逐像素转 double（与 convertTo 逐位相同），删掉整张
  src64：省一次全图转换与约 1GB 读流量。
- 分块大小 kG 做过 8/16/32 扫描：差异在运行噪声内（本机连续大图运行
  会使绝对耗时波动 10–20%），保留 8。
- golden 数值不变（3899/4096、1783/4096、deriche1.blobfacet 均值/最大
  与之前一致）。

## 12. 2026-12-06 当前状态（自动 A/B 与近期闭环）

### 12.1 一句话状态

19 个已实现算子的自动 A/B（20 组 / 50 case，`vision_compare`）：

| 图 | 在容差内 | 剩余 DIFF |
|---|---|---|
| blister 512² | **42/50** | 8 项 |
| focus_conf 640×480 | **43/50** | 7 项 |

`ctest -C Release` 30/30、`vision_tests region` 全部 PASS、
`vision_tests simple` 55/55、`vision_tests bitwise` 171 checks 0 失败、
`vision_tests arithmetic` 148 ops rows + 8 mix rows / 169 checks 0 失败、
`vision_tests enhance` 43 golden rows / 57 checks 0 失败、
`vision_tests imageops` 43 checks 0 失败、
`vision_tests regioncreate` 21 checks 0 失败、
`vision_tests xldaccess` 20 checks 0 失败、
`vision_tests xldcreate` 16 checks 0 失败、
`ops_model_manage` 29 checks 0 失败、
`vision_tests xldshape` 42 checks 0 失败、
`vision_tests xldregion` 17 checks 0 失败、
`vision_tests regionfeature` 57 checks 0 失败、
`vision_tests transforms` 40 checks 0 失败、
`vision_tests geometryops` 43 checks 0 失败、
`vision_tests imagefeatures` 24 checks 0 失败、
`vision_tests smoothing` 11 checks 0 失败、
`vision_tests distancerc` 17 checks 0 失败、
> 2026-12-19（2D 核心第 18 批）：新增 4 个 XLD 点/矩特征算子
> （moments_xld、moments_points_xld、test_xld_point、
> select_xld_point）；探针确认面积/点云矩缩放、偶奇射线法及
> 边界点/多轮廓多点输出规则；详见 doc/XLD_POINT_MOMENT_OPS.md；
> `vision_tests xldpoint` 22 checks，0 failure。
> 2026-12-19（2D 核心第 19 批）：新增 5 个 Regions 相关算子
> （get_region_index、select_region_point、runlength_distribution、
> runlength_features、diameter_region）；探针确认 1-based 索引、
> 游程直方图、Bytes=6*NumRuns+288 与直径端点规范化；详见
> doc/REGION_MISC_OPS.md；`vision_tests regionmisc` 35 checks，0 failure。
> 2026-12-19（2D 核心第 20 批）：新增 7 个 Segmentation/Thresholding
> 局部极值算子（local_max/local_min、plateaus(_center)、
> lowlands(_center)、zero_crossing）；探针确认完整 8 邻域边界排除、
> 8 邻域连通分组、质心 half-away 单像素及零交叉符号规则；详见
> doc/SEGMENTATION_LOCAL_EXTREMA_OPS.md；`vision_tests segmentation`
> 31 checks，0 failure。
`vision_tests xldpoint` 22 checks 0 失败、
`vision_tests regionmisc` 35 checks 0 失败、
`vision_tests segmentation` 31 checks 0 失败、
> 2026-12-19（2D 核心第 21 批）：新增 5 个 XLD 几何变换/闭合/
> 端点裁剪算子（affine_trans_contour/polygon_xld、
> projective_trans_contour_xld、close_contours_xld、
> clip_end_points_contours_xld）；探针确认仿射/投影的 ±0.5 像素
> 坐标规则、close 追加首点、clip 的长度/点数边界；详见
> doc/XLD_TRANSFORM_OPS.md；`vision_tests xldtransform` 15 checks，0 failure。
> 2026-12-19（2D 核心第 22 批）：新增 4 个 Matching 多模型查找算子
> （find_shape_models/find_scaled_shape_models/
> find_aniso_shape_models/find_ncc_models）；探针确认 NumMatches
> 为全局合计、Model 为 ModelIDs 下标；基本/尺度/各向异性/NCC
> 各建两个模型验证全局截断与 model_index；详见
> doc/MATCHING_PLURAL_OPS.md；`ops_model_manage` 49 checks，0 failure。
`vision_tests xldtransform` 15 checks 0 失败、
`vision_ops_model_test` 49 checks 0 失败、
> 2026-12-19（2D 核心第 23 批）：新增 4 个 Filters 算子
> （highpass_image、deviation_image、entropy_image、lut_trans）；
> 探针确认 highpass 的 original-mean+128、deviation 的总体标准差/
> 四舍五入与偶数窗口扩展、entropy 的 round(H*32)-1、lut 的
> 索引/越界规则；新增“纹理”分类；详见
> doc/IMAGE_STAT_FILTER_OPS.md；`vision_tests imagestat` 15 checks，
> 2026-12-19（2D 核心第 24 批）：新增 4 个 Tools/Geometry 交集算子
> （intersection_line_circle/segment_circle/circles、
> area_intersection_rectangle2）；探针确认线/线段交点顺序、圆弧
> 正负向与端点过滤、圆-圆共同弧 IsOverlapping 以及矩形多边形
> 交集面积；详见 doc/GEOMETRY_INTERSECTION_OPS.md；
> `vision_tests geomintersect` 29 checks，0 failure。
> 2026-12-19（2D 核心第 25 批）：新增 2 个亚像素灰度访问算子
> （get_grayval_interpolated、get_grayval_contour_xld）；探针确认
> 4/16 邻域插值、clamp 边界、Keys a=-0.5 bicubic、clipped 类型
> 范围裁剪以及轮廓逐点取值；详见
> doc/GRAYVAL_INTERPOLATION_OPS.md；`vision_tests grayval` 57 checks，
> 2026-12-19（2D 核心第 26 批）：新增 var_threshold、prewitt_dir；
> var_threshold 探针确认局部总体标准差、镜像边界与 light/dark/
> equal/not_equal 条件；prewitt_dir 幅度复用 prewitt_amp、方向为
> atan2(B,A) 的 HALCON 量化（含 0.3 度经验偏置）；同时修正
> highpass_image uint2 偏移为 32767（edgeprobe 对拍）。详见
> doc/VAR_THRESHOLD_PREWITT_DIR_OPS.md；varthreshold 8 checks、
> prewittdir 8 checks，均 0 failure。
> 0 failure。
> 0 failure。
`vision_tests imagestat` 15 checks 0 失败、
`vision_tests geomintersect` 29 checks 0 失败、
`vision_tests grayval` 57 checks 0 失败、
`vision_tests varthreshold` 8 checks 0 失败、
`vision_tests prewittdir` 8 checks 0 失败、
> 2026-12-19（2D 核心第 27 批）：新增 fit_surface_first_order/
> second_order；探针确认一阶 alpha/beta/gamma、二阶 alpha/beta/
> gamma/delta/epsilon/zeta 参数顺序及 regression/huber/tukey
> 的 MAD 重加权；干净/离群 12 组探针对拍；详见
> doc/FIT_SURFACE_OPS.md；`vision_tests fitsurface` 12 checks，0 failure。
> 2026-12-19（2D 核心第 28 批）：新增 3 个 XLD 轮廓求交算子
> （intersection_line/segment/circle_contour_xld）；探针确认
> 按 Column/Row 升序输出、共线重叠 IsOverlapping 端点以及圆弧
> 过滤；详见 doc/CONTOUR_INTERSECTION_OPS.md；
> `vision_tests contourint` 12 checks，0 failure。
> 2026-12-19（2D 核心第 29 批）：新增 gray_features、select_gray；
> 探针确认 18 个灰度特征、区域优先/特征次之的输出顺序、select 的
> and/or 与 limits 等长约束及包含边界语义；并修正 min_max_gray 在
> Percent=50 奇数像素时的中心秩（n-trim）；详见
> doc/GRAY_FEATURES_OPS.md；`vision_tests grayfeatures` 32 checks，
> 2026-12-19（2D 核心第 30 批）：新增 gen_cooc_matrix、
> cooc_feature_image、cooc_feature_matrix；探针确认 LdGray 为位深
> （矩阵 2^LdGray）、灰度取高 LdGray 位、方向 0/45/90/135 的
> (row,col) 偏移、邻居可跨出区域但须在图像内、矩阵对称归一化及
> 四特征公式；详见 doc/COOC_OPS.md；vision_tests cooc 31 checks，
> 2026-12-19（2D 核心第 31 批）：新增 get_contour_angle_xld、
> get_regress_params_xld、dist_rectangle2_contour_points_xld；
> 探针确认切线角窗口/解缠平均/回归、回归线法向/投影/样本标准差、
> 旋转矩形边界距离与端点裁剪；详见 doc/XLD_MORE_FEATURES_OPS.md；
> `vision_tests xldmore` 22 checks，0 failure。
> 2026-12-19（2D 核心第 32 批）：新增 moments_any_xld、
> moments_any_points_xld；探针确认 P=行指数/Q=列指数、点云排除
> 重复末点、四种 Mode 的归一化/中心化规则与 Green 定理面积矩；
> 详见 doc/XLD_MOMENTS_ANY_OPS.md；`vision_tests xldmoments`
> 14 checks，0 failure。
> 0 failure。
> 0 failure。
`vision_tests fitsurface` 12 checks 0 失败、
`vision_tests contourint` 12 checks 0 失败、
`vision_tests grayfeatures` 32 checks 0 失败、
`vision_tests cooc` 31 checks 0 失败、
`vision_tests xldmore` 22 checks 0 失败、
`vision_tests xldmoments` 14 checks 0 失败、
> 2026-12-19（2D 核心第 33 批）：新增 vector_angle_to_rigid、
> vector_to_rigid、vector_to_similarity、vector_to_hom_mat2d；
> 探针确认 HomMat2D 6 元组约定、角度差/平移、刚体与相似 Procrustes
> 拟合、仿射最小二乘及超定 5 点结果；详见
> doc/VECTOR_TRANSFORMS_OPS.md；`vision_tests vectortrans` 11 checks，
> 2026-12-19（2D 核心第 34 批）：新增 vector_to_proj_hom_mat2d、
> projective_trans_point_2d、projective_trans_pixel；探针确认 9 元
> 组投影矩阵、dlt/normalized_dlt 的归一化与 h8 符号规则、齐次点
> 乘法以及像素 +0.5/-0.5 约定；详见
> doc/PROJECTIVE_TRANSFORMS_OPS.md；`vision_tests projective`
> 15 checks，0 failure。
> 0 failure。
`vision_tests vectortrans` 11 checks 0 失败、
`vision_tests projective` 15 checks 0 失败、
> 2026-12-19（2D 核心第 35 批）：新增 fill_interlace、
> bandpass_image；探针确认 fill_interlace 五种 Mode 的行插值/
> 删除/交换规则与向下取整、bandpass_image 的 5×5 lines 核与
> reflect-101 边界；eliminate_min_max 因 Mode=3 探针行为未完全
> 复刻，暂不注册；详见 doc/FILL_BANDPASS_OPS.md；
> `vision_tests simplefilters` 14 checks，0 failure。
> 2026-12-19（2D 核心第 36 批）：新增 zoom_image_size、
> rotate_image；zoom 复用 zoom_image_factor（已知非二进制比例
> ±1），rotate 支持 90° 倍数精确重排及一般角度最近邻/双线性，
> 输出域为旋转矩形交集；45° nearest 在边界 tie 上有已知差异；
> 详见 doc/IMAGE_ZOOM_ROTATE_OPS.md；`vision_tests imgtransforms`
> 9 checks，0 failure。
`vision_tests simplefilters` 14 checks 0 失败、
`vision_tests imgtransforms` 9 checks 0 失败、
> 2026-12-19（2D 核心第 37 批）：新增 affine_trans_image、
> affine_trans_image_size；探针确认 6 元组 HomMat2D、像素中心
> 逆映射、半开源域、nearest/bilinear 插值、AdaptImageSize 与显式
> 尺寸语义；25 组用例逐值对齐。详见 doc/AFFINE_TRANS_IMAGE_OPS.md；
> `vision_tests affineimage` 25 checks，0 failure。
> 2026-12-19（2D 核心第 38 批）：新增 rectangularity_xld、
> dist_ellipse_contour_points_xld；矩形度采用 HALCON 实际
> 0.866 等效矩形系数与近圆方向搜索，椭圆点距离实现几何距离
> unsigned/signed 与端点裁剪；详见 doc/XLD_RECT_ELLIPSE_OPS.md；
> `vision_tests rectxld` 10 checks、`ellipsedist` 6 checks，
> 0 failure。
`vision_tests affineimage` 25 checks 0 失败、
`vision_tests rectxld` 10 checks 0 失败、
`vision_tests ellipsedist` 6 checks 0 失败、
> 2026-12-19（2D 核心第 39 批）：新增 dist_ellipse_contour_xld；
> 实现 geometric/algebraic/focpoints/bisec 四种距离、裁剪后均匀
> MaxNumPoints 采样和样本标准差统计；详见
> doc/DIST_ELLIPSE_CONTOUR_OPS.md；
> `vision_tests ellipsecontourdist` 14 checks，0 failure。
> 2026-12-19（2D 核心第 40 批）：新增 sort_contours_xld、
> clip_contours_xld；四角排序位置与 row/column/order 探针对拍，
> character 模式未实现；clip_contours_xld 保留矩形内点、按连续
> 内点分段、不插值。另补充既有 zero_crossing/clip_region 探针
> 回归（13/14 checks）。详见 doc/XLD_SORT_CLIP_OPS.md；
> `vision_tests sortcontours` 20 checks、`clipcontours` 6 checks，
> 0 failure。
`vision_tests ellipsecontourdist` 14 checks 0 失败、
`vision_tests sortcontours` 20 checks 0 失败、
`vision_tests clipcontours` 6 checks 0 失败、
> 2026-12-19（2D 核心第 41 批）：新增 projective_trans_image、
> projective_trans_image_size；探针确认 9 元组同源矩阵逆映射、
> nearest 半开域/向下半值取整、bilinear 像素中心闭域/向下半值
> 取整、AdaptImageSize 正向域角公式及显式尺寸版本；
> TransformDomain=true 暂不支持。详见 doc/PROJECTIVE_TRANS_IMAGE_OPS.md；
> `vision_tests projectiveimage` 32 checks，0 failure。
> 2026-12-19（2D 核心第 42 批）：新增 polar_trans_image_ext、
> polar_trans_image_inv；探针确认极坐标半径/角度端点映射、
> nearest 半开域/半值向上、bilinear 上界开区间、反变换极坐标
> 索引域与完整圆最后一列回绕；8 组用例逐值一致。详见
> doc/POLAR_TRANS_IMAGE_OPS.md；`vision_tests polarimage` 8 checks，
> 2026-12-19（2D 核心第 43 批）：新增 crop_contours_xld；探针
> 确认连续矩形精确求交、交点插入、切点单点轮廓、闭合输入首尾
> 段循环合并与 CloseContours 矩形边界闭合（含包围矩形返回
> 矩形边界）；19 组用例逐值一致。详见 doc/CROP_CONTOURS_OPS.md；
> `vision_tests cropcontours` 19 checks，0 failure。
> 2026-12-19（2D 核心第 44 批）：新增 mirror_region、
> move_region、transpose_region；探针确认镜像轴公式、平移后
> 按当前图像格式裁剪、transpose 绕点反射与负坐标丢弃；27 组
> 用例逐值一致。详见 doc/REGION_TRANSFORM_OPS.md；
> `vision_tests regiontransforms` 27 checks，0 failure。
> 2026-12-19（2D 核心第 45 批）：新增 zoom_region、
> remove_noise_region、test_region_point；探针确认反向 floor
> 缩放映射且不按图像裁剪、n_4/n_8/n_48 邻居保留规则、点测试
> 内部取整；17 组用例逐值一致。详见 doc/REGION_MORE_OPS.md；
> `vision_tests regionmore` 17 checks，0 failure。
> 2026-12-19（2D 核心第 46 批）：新增 eliminate_runs、
> affine_trans_region；探针确认按 run 长度过滤边界，以及
> nearest_neighbor 反向像素中心映射/取整、负输出丢弃；
> constant 插值当前抛错。详见 doc/ELIMINATE_AFFINE_REGION_OPS.md；
> `vision_tests regionmore2` 10 checks，0 failure。
> 2026-12-19（2D 核心第 47 批）：新增 test_equal_region、
> test_subset_region；探针确认相等/子集/空集语义；Ops 层
> 通过 second_file 指定第二操作数，当前仅支持单区域比较。
> 详见 doc/REGION_TEST_OPS.md；`vision_tests regiontests`
> 10 checks，0 failure。
> 0 failure。
`vision_tests projectiveimage` 32 checks 0 失败、
`vision_tests polarimage` 8 checks 0 失败、
`vision_tests cropcontours` 19 checks 0 失败、
`vision_tests regiontransforms` 27 checks 0 失败、
`vision_tests regionmore` 17 checks 0 失败、
`vision_tests regionmore2` 10 checks 0 失败、
`vision_tests regiontests` 10 checks 0 失败、
> 2026-12-19（2D 核心第 48 批）：新增 hamming_distance、
> hamming_distance_norm；探针确认对称差距离、
> similarity=1-d/(area1+area2) 与中心归一化取整规则；
> 详见 doc/HAMMING_DISTANCE_OPS.md；
> `vision_tests hammingdistance` 12 checks，0 failure。
> 2026-12-19（2D 核心第 49 批）：新增 get_polygon_xld、
> get_lines_xld；探针确认逐点长度与 [0,π) 方向角归一化、
> 闭合重复端点线段计数；详见 doc/XLD_ACCESS_OPS.md；
> `vision_tests getpolygonxld` 20 checks，0 failure。
> 2026-12-19（2D 核心第 50 批）：新增 local_threshold；探针确认
> Sauvola 自适应阈值、reflect-101 边界、总体标准差、dark/light
> 反转语义；详见 doc/LOCAL_THRESHOLD_OPS.md；
> `vision_tests localthreshold` 8 checks，0 failure。
> 2026-12-19（2D 核心第 51 批）：新增 hom_mat3d_project；探针
> 确认 3x4 仿射矩阵经内参 K/T 投影并交换行列得到 9 元组
> HomMat2D，结果不归一化；详见 doc/HOM_MAT3D_PROJECT.md；
> `vision_tests hommat3dproject` 8 checks，0 failure。
> 2026-12-19（2D 核心第 52 批）：新增 dual_threshold；探针确认
> 正/负阈值包含边界、8 邻域连通分量、area>MinSize 与
> maxAbsGray>=MinGray 过滤、正前负后且各分量独立输出；
> 详见 doc/DUAL_THRESHOLD_OPS.md；`vision_tests dualthreshold`
> 12 checks，0 failure。
`vision_tests hammingdistance` 12 checks 0 失败、
`vision_tests getpolygonxld` 20 checks 0 失败、
`vision_tests localthreshold` 8 checks 0 失败、
`vision_tests hommat3dproject` 8 checks 0 失败、
`vision_tests dualthreshold` 12 checks 0 失败、
> 2026-12-19（2D 核心第 53 批）：新增 check_difference；探针
> 确认 Pattern 平移、GrayOffset、闭区间内/外选择以及域交集；
> 详见 doc/CHECK_DIFFERENCE_OPS.md；
> `vision_tests checkdifference` 5 checks，0 failure。
> 2026-12-19（2D 核心第 54 批）：新增 convol_image；探针确认
> 相关不翻转核、非零权重中心参考点、reflect-101/continued/
> cyclic/常量边界、内置 sobel/laplace4/lowpas_3_3 核及半值
> 舍入裁剪；详见 doc/CONVOL_IMAGE_OPS.md；
> `vision_tests convolimage` 14 checks，0 failure。
> 2026-12-19（2D 核心第 55 批）：新增 gen_region_hline；探针确认
> Hesse 直线与最大矩形求交、端点取整并复用 gen_region_line
> Bresenham 光栅化；详见 doc/GEN_REGION_HLINE_OPS.md；
> `vision_tests genregionhline` 13 checks，0 failure。
> 2026-12-19（2D 核心第 56 批）：新增 get_region_polygon；探针
> 确认 regionContour 边界链 + RDP（闭合首点最远点切分）简化；
> 矩形/圆 6 组逐值一致；椭圆输入域因既有 genEllipse 栅格差异
> 未纳入。详见 doc/GET_REGION_POLYGON_OPS.md；
> `vision_tests getregionpolygon` 6 checks，0 failure。
> 2026-12-19（2D 核心第 57 批）：新增 gray_range_rect；探针确认
> 局部 max-min、偶数掩膜降为较小奇数、1x1 输出0、mirrored
> 边界；详见 doc/GRAY_RANGE_RECT_OPS.md；
> `vision_tests grayrangerect` 5 checks，0 failure。
> 2026-12-19（2D 核心第 58 批）：新增 find_neighbors；探针确认
> 棋盘距离、1-based 索引、空/单区域/同数量三种模式；Ops 层
> 暴露 Regions1 为空的全排列模式；详见 doc/FIND_NEIGHBORS_OPS.md；
> `vision_tests findneighbors` 4 checks，0 failure。
> 2026-12-19（2D 核心第 59 批）：新增 spatial_relation；探针确认
> 外接矩形边界外面积百分比、左右/上下并列取 right/below、
> Relation1 实际为垂直、Relation2 实际为水平；详见
> doc/SPATIAL_RELATION_OPS.md；`vision_tests spatialrelation`
> 5 checks，0 failure。
`vision_tests checkdifference` 5 checks 0 失败、
`vision_tests convolimage` 14 checks 0 失败、
`vision_tests genregionhline` 13 checks 0 失败、
`vision_tests getregionpolygon` 6 checks 0 失败、
`vision_tests grayrangerect` 5 checks 0 失败、
`vision_tests findneighbors` 4 checks 0 失败、
`vision_tests spatialrelation` 5 checks 0 失败、
> 2026-12-19（2D 核心第 60 批）：新增 select_region_spatial；
> 探针确认按面积中心角度与 ±45° 半开扇区（45°→below、
> 135°→left 等），1-based 索引，空/单区域/同数量三模式；
> 详见 doc/SELECT_REGION_SPATIAL_OPS.md；
> `vision_tests selectregionspatial` 8 checks，0 failure。
> 2026-12-19（2D 核心第 61 批）：新增 top_hat/bottom_hat；探针
> 确认 Region\opening 与 closing\Region、3x3 矩形 SE 下的
> 突起/孔洞结果；详见 doc/REGION_MORPH_HAT_OPS.md；
> `vision_tests topbottomhat` 4 checks，0 failure。
> 2026-12-19（2D 核心第 62 批）：新增 gen_circle_sector；探针
> 确认半径 0.5 量化、偶数直径圆心 .5 自适应、圆盘用自适应
> 圆心而角度用原始圆心、Start==End 空、反向角跨越 2π；详见
> doc/GEN_CIRCLE_SECTOR_OPS.md；`vision_tests gencirclesector`
> 6 checks，0 failure。
`vision_tests selectregionspatial` 8 checks 0 失败、
`vision_tests topbottomhat` 4 checks 0 失败、
`vision_tests gencirclesector` 6 checks 0 失败、
> 2026-12-19（2D 核心第 63 批）：新增 midrange_image；探针确认
> 以当前 Region 为掩膜取 min/max 平均、镜像/延续/循环/常量
> 边界、整数向零截断；详见 doc/MIDRANGE_IMAGE_OPS.md；
> `vision_tests midrangeimage` 4 checks，0 failure。
> 2026-12-19（2D 核心第 64 批）：新增 trimmed_mean；探针确认
> 当前 Region 掩膜内排序取中间 Number 个值平均、4 种边界、
> 整数结果 round；详见 doc/TRIMMED_MEAN_OPS.md；
> `vision_tests trimmedmean` 4 checks，0 failure。
> 2026-12-19（2D 核心第 65 批）：新增 eliminate_min_max；探针
> 确认极值判定、Mode1/2/3，Mode2/3 使用 reflect-101 镜像
> 边界；Mode1 实测与文档不符已按探针实现；详见
> doc/ELIMINATE_MIN_MAX_OPS.md；
> `vision_tests eliminateminmax` 6 checks，0 failure。
> 2026-12-19（2D 核心第 66 批）：新增 gray_tophat/gray_bothat；
> 探针确认白/黑帽公式与 3x3 全0平 SE 结果；SE 经 second_file
> 加载（空=默认 3x3 零 SE）；详见 doc/GRAY_HAT_OPS.md；
> `vision_tests grayhat` 2 checks，0 failure。
> 2026-12-19（2D 核心第 67 批）：新增 median_separate；探针
> 确认水平/竖直中值两种顺序的平均、4 种边界、整数截断；
> 详见 doc/MEDIAN_SEPARATE_OPS.md；
> `vision_tests medianseparate` 4 checks，0 failure。
> 2026-12-19（2D 核心第 68 批）：新增 rank_image；探针确认
> 当前 Region 掩膜、Rank 1-based 升序（1=min, F=max）、
> mirrored/continued/cyclic 边界；详见 doc/RANK_IMAGE_OPS.md；
> `vision_tests rankimage` 9 checks，0 failure。
> 2026-12-19（2D 核心第 69 批）：新增 get_region_chain；探针
> 确认最上最右起点、顺时针8方向链码、矩形/圆/空区域；
> 详见 doc/GET_REGION_CHAIN_OPS.md；
> `vision_tests getregionchain` 3 checks，0 failure。
> 2026-12-19（2D 核心第 70 批）：新增 erosion2/dilation2；探针
> 确认任意 SE 参考点 Row/Column 的平移、膨胀时的反射规则与
> 9 参考点×2 算子输出；详见 doc/EROSION2_DILATION2_OPS.md；
> `vision_tests erosion2` 18 checks，0 failure。
> 2026-12-19（2D 核心第 71 批）：新增 minkowski_add1/sub1/
> add2/sub2；探针确认重心参考点、加法不镜像、减法反射与
> 4组掩膜；详见 doc/MINKOWSKI_OPS.md；
> `vision_tests minkowski` 4 checks，0 failure。
> 2026-12-19（2D 核心第 72 批）：新增 char_threshold；探针确认
> HistoRegion 直方图、Sigma 高斯平滑、Percent 阈值搜索、
> 并列最大/回退127与暗区域输出；详见
> doc/CHAR_THRESHOLD_OPS.md；`vision_tests charthreshold`
> 8 checks，0 failure。
`vision_tests midrangeimage` 4 checks 0 失败、
`vision_tests trimmedmean` 4 checks 0 失败、
`vision_tests eliminateminmax` 6 checks 0 失败、
`vision_tests grayhat` 2 checks 0 失败、
`vision_tests medianseparate` 4 checks 0 失败、
`vision_tests rankimage` 9 checks 0 失败、
`vision_tests getregionchain` 3 checks 0 失败、
`vision_tests erosion2` 18 checks 0 失败、
`vision_tests minkowski` 4 checks 0 失败、
`vision_tests charthreshold` 8 checks 0 失败、
> 2026-12-19（2D 核心第 73 批）：新增 histo_to_thresh；探针
> 确认256值直方图、Sigma平滑、极小值抽取及 Min/MaxThresh
> 区间数组；详见 doc/HISTO_TO_THRESH_OPS.md；
> `vision_tests histotothresh` 4 checks，0 failure。
> 2026-12-19（2D 核心第 74 批）：新增 distance_rr_min；探针
> 确认轮廓像素欧氏距离、坐标对与并列先到规则；详见
> doc/DISTANCE_RR_MIN_OPS.md；`vision_tests distancerrmin`
> 3 checks，0 failure。
`vision_tests histotothresh` 4 checks 0 失败、
`vision_tests distancerrmin` 3 checks 0 失败、
> 2026-12-19（2D 核心第 75 批）：新增 distance_rr_min_dil；探针
> 确认棋盘最小距离 D 到 2*ceil(D/2)-1 的映射与重叠 -1；
> 详见 doc/DISTANCE_RR_MIN_DIL_OPS.md；
> `vision_tests distancerrrmindil` 11 checks，0 failure。
> 2026-12-19（2D 核心第 76 批）：新增 info_smooth；探针确认
> deriche1/deriche2/gauss/shen 的 Size 与 gauss 半核 Coefficients，
> 4滤波器×4 alpha 共16组；详见 doc/INFO_SMOOTH_OPS.md；
> `vision_tests infosmooth` 16 checks，0 failure。
> 2026-12-19（2D 核心第 77 批）：新增 bin_threshold；探针确认
> 三个合成图像上与 binary_threshold(smooth_histo,dark) 区域
> 完全相同；详见 doc/BIN_THRESHOLD_OPS.md；
> `vision_tests binthreshold` 3 checks，0 failure。
> 2026-12-19（2D 核心第 78 批）：新增 gray_erosion_shape/
> gray_dilation_shape/gray_opening_shape/gray_closing_shape；
> 探针确认 rectangle/rhombus/octagon 平坦SE 与12组49像素输出；
> 详见 doc/GRAY_SHAPE_OPS.md；`vision_tests grayshapeops`
> 12 checks，0 failure。
`vision_tests distancerrrmindil` 11 checks 0 失败、
`vision_tests infosmooth` 16 checks 0 失败、
`vision_tests binthreshold` 3 checks 0 失败、
`vision_tests grayshapeops` 12 checks 0 失败、
> 2026-12-19（2D 核心第 79 批）：新增 dual_rank；探针确认
> ModePercent 到 rank_image 两次秩的映射及 square 7x7 输出；
> 详见 doc/DUAL_RANK_OPS.md；`vision_tests dualrank` 3 checks，
> 2026-12-19（2D 核心第 80 批）：新增 histo_2dim；探针确认
> ImageCol→行/ImageRow→列、256×256 int4 输出与9个非零bin；
> 详见 doc/HISTO_2DIM_OPS.md；`vision_tests histo2dim` 1 check，
> 2026-12-19（2D 核心第 81 批）：新增 expand_domain_gray；探针
> 确认竖直后水平扩张 domain 边界灰度、矩形 range1/2 与 L形
> range1 的 area/bbox/49像素值；详见
> doc/EXPAND_DOMAIN_GRAY_OPS.md；`vision_tests expanddomaingray`
> 3 checks，0 failure。
> 0 failure。
> 0 failure；circle mask 暂未实现。
`vision_tests dualrank` 3 checks 0 失败、
`vision_tests histo2dim` 1 check 0 失败、
`vision_tests expanddomaingray` 3 checks 0 失败、
> 2026-12-19（2D 核心第 82 批）：新增 monotony；探针确认内部8邻域
> 严格较小计数与输出同类型；HALCON边界输出未初始化/未定义，
> 本实现边界置0且测试仅对内部；详见 doc/MONOTONY_OPS.md；
> `vision_tests monotony` 1 check，0 failure。
> 2026-12-19（2D 核心第 83 批）：新增 read_gray_se；探针确认
> .gse 文件格式、chord domain、5x5/area9/1..25 像素值；
> 详见 doc/READ_GRAY_SE_OPS.md；`vision_tests readgrayse`
> 1 check，0 failure。
`vision_tests monotony` 1 check 0 失败、
`vision_tests readgrayse` 1 check 0 失败、
> 2026-12-19（2D 核心第 84 批）：新增 polar_trans_contour_xld；
> 探针确认极坐标逐点映射公式与两点轮廓输出；详见
> doc/POLAR_TRANS_CONTOUR_XLD_OPS.md；`vision_tests polarcontour`
> 1 check，0 failure；未实现裁剪/切分/逆变换。
`vision_tests polarcontour` 1 check 0 失败、
> 2026-12-19（2D 核心第 85 批）：新增 polar_trans_contour_xld_inv；
> 探针确认极坐标→笛卡尔逆映射公式与两点输出；详见
> doc/POLAR_TRANS_CONTOUR_XLD_INV_OPS.md；
> `vision_tests polarcontourinv` 1 check，0 failure。
> 2026-12-19（2D 核心第 86 批）：新增 paint_gray/overpaint_gray；
> 探针确认按 source domain 复制灰度、两个算子的5×5结果一致；
> 详见 doc/PAINT_GRAY_OPS.md；`vision_tests paintgray` 2 checks，
> 0 failure。
`vision_tests polarcontourinv` 1 check 0 失败、
`vision_tests paintgray` 2 checks 0 失败、
`vision_tests zerocrossing` 13 checks 0 失败、
`vision_tests clipregion` 14 checks 0 失败、
`vision_tests metrology` 0 失败、`matchTest --selftest` PASS、
`vision_ops`/`vision_gui` selftest 0 失败、算子注册表 454 个。

### 12.2 剩余 DIFF（全部是结构性缺口，证据见 doc/todo.md §G）

| 组 | 行数 | 现状 | 关键证据 |
|---|---|---|---|
| `edges_sub_pix` | 5（两张图） | 点集基本对齐（deriche2/lanser2 的 near mean ~1e-7），**链数偏多** | HALCON live raw 链 94.6% 与我们逐点相同（§G.62/§G.63）；缺口是「5535 条 ≤1 点链被丢弃 + records flag 作废」的组装规则 |
| `lines_gauss` | 1+1 | 点 65%/73% | 去掉 NMS 后 near mean 1.06→0.54（§G.75）⇒ 支持集不是 NMS 细化的；需解 `sub_1810B765B` 的精确 ridge/分类公式 |
| `threshold_sub_pix` | 1+1 | blister 点集近同（near mean 0.0017，链 4325/3306）；focus 低对比差异大 | 链切分规则 + focus 低梯度亚像素 |
| `estimate_noise('mean')` | 1（blister） | σ rel 0.31% | 选区已逐像素对齐（§G.54）；残差是 byte amp 的 region 递推差异 |

### 12.3 近期闭环（第 44–61 轮，摘要）
- **判定口径校准**：`derivate_gauss` 5 分量改 1e-4（§4.29）；`edges_image`
  Amp 改对照 HALCON「real 输入 → real amp」float 链路（§4.44，+4 case）；
  `smooth_image` byte 输出允许 max|Δ|<=1（量化边界，§4.45，+2 case）。
- **性能**：`boundary` inner_filled 2.9×→1.3×（位图 BFS 外部背景，§4.37）、
  inner 2.2×→1.8×、outer 3.3×→2.3×（§4.39）；`distance_transform` focus
  1.1–1.5→0.38–0.48 ms（背景稀疏 run 路径，§4.40）；修掉 `deriche1` 的一次
  getenv 热循环回归（§4.38）。
- **HALCON 内部链路定性**（影响后续判定）：`edges_image(byte)` 走独立
  **byte amp worker**（16×32 行条带、byte 饱和、a3=转置 gx，§4.41–§4.43、
  §G.70–§G.72）；新增探针 `probe_dt`、`probe_amp_float`、`probe_hook_amp`。
- **estimate_noise**：统计区域 R 修正（§G.54）后 least/mean 残差
  +7.4%/+10.6% → +0.098%/+0.31%。

**2026-12-08 2D Metrology 批次**：

- 新增 `src/metrology/metrology.*`：metrology model / 四种形状测量区域 /
  1D 剖面 + 高斯导数 + 抛物线亚像素 / RANSAC + 最小二乘 /
  结果参数与结果轮廓。
- 关键行为：HALCON 的 `gen_measure_rectangle2` 把测量中心取整到像素网格，
  但 `get_metrology_object_measures` 返回未取整矩形；复刻取整后圆/矩形
  结果与 HALCON 差 0.1–0.2 px，直线 <0.001 px，椭圆 0.017 px。
- 结果轮廓采样：圆/直线/矩形均匀；椭圆先 64 等分再按 `resolution`
  递归细分，点数与 HALCON 完全一致（86/45/131/117）。
- 回归 `vision_tests metrology`（`tests/data/metrology_golden.txt`）；
  `vision_ops script` 支持同一进程连续执行 create→add→apply→get。

### 12.4 重新生成当前对比表

```bat
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --iters 15 --out doc\compare_blister.md
build\bin\Release\vision_compare.exe --input out\focus_conf.png --iters 15 --out doc\compare_focus.md
```

（耗时受机器负载影响 ~±20%，比值请在同一时间窗内比较；HALCON 对重复调用同一
region 的算子有内部缓存，focus 上 <0.1 ms 的行需用 probe 复核，见 §G.69。）

### 12.5 下一步入口

按 doc/todo.md 顶部「接手入口」的剩余列表推进；优先级：
①`edges_sub_pix` 链组装规则（5 行，最大缺口）；②`lines_gauss` 精确 ridge/
分类公式；③`threshold_sub_pix` 切分；④`estimate_noise('mean')` 的 byte amp
region 递推。

### 第一百一十六轮状态（2026-12-06）

- A/B 复核：blister **42/50**、focus_conf **43/50**（默认行为，门禁全绿）。
- 剩余 DIFF：edges_sub_pix ×5（两图）、lines_gauss（两图）、threshold_sub_pix（两图）、
  estimate_noise('mean')（blister）。
- 本阶段主攻 estimate_noise region amp（HALCON region 版 byte amp）：
  - byte amp 精确公式已复刻（99.994%）；amp worker 两输入平面身份：
    a2 = −D[1]·(S_x I)ᵀ、a3 = gxᵀ；
  - worker 组合方式：gx = a3ᵀ、gy = −K·∂_y(a2ᵀ)（均 R²=1）；
  - Python 重建 region amp 96.8% 逐值、选区 49632/119553（HALCON 49641/119535）；
  - C++ 首版（env `HV_AMP_WORKER`）91.0%，差异定位为 **a3 需 region 版本**；
  - region a3 与全图 gx 掩膜内 mean 0.04/max 53.6，17% 像素 >0.01；
  - 调度器 sub_181446C40 已 hook（op=2 平滑），a3 由未 hook 路径写出。
- 下一步：内存写断点定位 a3 写出函数 → 复刻其 region 行为 → worker amp 精确
  → estimate_noise least/mean 两行关闭。

### 第一百一十九轮状态（2026-12-06 收尾）

- A/B（默认行为，iters=3）：blister **42/50**、focus_conf **43/50**。
- 门禁：ctest -C Release 8/8、vision_tests region PASS all、matchTest/vision_ops
  selftest PASS、GUI ops 19/0、链接 496/179（无新增缺失）。
- 剩余 DIFF：edges_sub_pix ×5（两图）、lines_gauss（两图）、threshold_sub_pix
  （两图）、estimate_noise('mean')（blister）。
- estimate_noise region amp 攻坚进度（本阶段 30+ 轮）：
  - byte amp 公式精确复刻（99.994%）；
  - worker 输入平面：a2 = −D[1]·(S_x I)ᵀ、a3 = gxᵀ（全图逐值验证）；
  - worker 组合：gx = a3ᵀ、gy = −K·∂_y(a2ᵀ)（R²=1）；
  - Python 重建 region amp：96.8% 逐值、选区 49632/119553
    （HALCON 49641/119535；全图 amp 为 49650/119629）；
  - C++ 首版（env HV_AMP_WORKER）：91.0%，差在 a3 需 region 版本；
  - region a3 与全图 gx：掩膜内 mean|Δ| 0.04 / max 53.6（17% 像素 >0.01）；
  - 两级窗口模型生成 gx_region 失败（mean 1.3，比全图 gx 更差）；
  - 调度器 sub_181446C40 已 hook（op=2 平滑），a3 由未 hook 路径写出；
  - 直接调用 stage 函数（IPBFHDSFilter/IPBFHDEFilter）SEH 崩溃（需 IPEdges
    内部转置 region/上下文）。
- 下一步建议：用「IPEdges + 定制 region」间接推断 stage 的 region 语义，
  解出 a3 的 region 构成后替换 worker 全图 gx，再迭代到选区 49641/119535 精确。

### 第一百二十五轮状态（2026-12-07）

- A/B（默认行为）：blister **42/50**、focus_conf **43/50**；门禁全绿
  （ctest 8/8、region PASS、matchTest/vision_ops PASS、GUI ops 19/0）。
- estimate_noise region amp 攻坚（本阶段约 40 轮）最新结论：
  - exact byte amp 公式（HV_AMP_CD_EXACT=1）+ 全图 amp → **64×64 goldens 0 失败**，
    但 blister 41/50（least/mean DIFF）；
  - worker 端点修正模型（gx=全图、gy=全图+run 两端 N 像素窗口覆盖）→
    **blister 43/50**（estimate_noise 四方法全 PASS），但 2 个 small-image
    goldens 失败（noise2.UNI/GAU mean.10）；
  - worker 全局窗口模型 → 43/50 但 7 个 goldens 失败；
  - 按 run 长度自适应（MINLEN）扫描无重叠区：M≥65 时 goldens 0 失败但
    blister 41/50；M≤20 时 blister 43/50 但 goldens 2 失败。
- 结论：HALCON worker 的真实 region 语义（逐 run 递推 prologue，xdest_fsize(2,1)
  个样本 + 段内递推）尚未精确复刻；现有近似无法同时满足 A/B 与 goldens。
- 下一步：打印 noise2.UNI/GAU mean.10 两例的 run 长度分布与 amp 差异热点，
  或按反编译精确实现 worker prologue（替代零初值近似）。

### 第一百四十三轮阶段总结与路线（2026-12-07）

**一、当前状态**

- A/B（默认行为）：blister **42/50**、focus_conf **43/50**。
- 门禁：ctest 8/8、vision_tests region PASS all、matchTest/vision_ops selftest
  PASS、GUI ops 19/0。
- 剩余 DIFF：edges_sub_pix ×5（两图）、lines_gauss（两图）、threshold_sub_pix
  （两图）、estimate_noise('mean')（blister）。

**二、estimate_noise region amp 攻坚（累计 ~60 轮）已确认事实**

1. byte amp 公式精确复刻（99.994%）；exact 公式 + 全图 amp 通过 64×64
   goldens（0 失败）。
2. worker 两输入平面：a2 = −D[1]·(S_x I)ᵀ、a3 = gxᵀ（全图逐值）。
3. worker 组合：gx = a3ᵀ、gy = −K·∂_y(a2ᵀ)（R²=1）。
4. Python 重建 region amp 96.8% 逐值、选区 49632/119553
   （HALCON 49641/119535）。
5. worker 端点修正模型（env）：blister 43/50（四方法全 PASS），但 2 个
   small-image goldens 失败（noise2.UNI/GAU mean.10）。
6. **单 run region 实验**：worker a3 与全图 a3 段内 mean|Δ| **13.77**、max 53.3，
   沿 run 全域变化（非仅端点）⇒ region 滤波以 run 为边界条件。
7. 已否决的模型：行/列 run 重启（导数/平滑、零/镜像/真实样本 prologue）、
   中间平面掩膜、按 run 长度自适应（无重叠区）、全程窗口重启（goldens 不过）。
8. 反编译事实：IPEdges byte deriche2 = 平滑线程体(sub_181439E9F) +
   导数线程体(sub_18143999F)；region 按**行条带**分给线程（4×128 行）；
   rsi 安全 stub hook 已验证；threadBodies 仅在公共 EdgesSubPix + 并行时出现。

**三、下一步路线（按优先级）**

1. **单 run case 的 worker 中间值 dump**：在 IPBFHDSFilter/IPBFHDEFilter
   调用前后 dump a2/a3 平面（单 run region），拿到真实中间值后拟合边界
   填充规则（不再猜流水线）。
2. 反编译 worker 的 prologue 重建代码（`xdest_fsize(2,1)` + 段外样本），
   精确实现 region 版 gy/gx。
3. 双验证集闭环：64×64 goldens（0 失败）+ blister A/B（43/50）同时满足后，
   把 worker amp 设为默认并更新 compare 文档（iters 15）。
4. 之后按 todo 接手入口继续其它 DIFF 行（edges_sub_pix/lines_gauss/
   threshold_sub_pix）。

