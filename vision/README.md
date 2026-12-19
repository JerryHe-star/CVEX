# vision — HALCON 20.11 算子复刻视觉库

工程分成两部分：

- **vision_core**：视觉库（静态库）。所有算子实现集中在库里，内部按
  HALCON 分类放在 `src/<分类>/`，但只编译成一个库目标。
- **vision_tests**：测试工程。只链接 `vision_core`，提供 `ps / dff /
  deriv / morph` 子命令，从磁盘读图片、输出结果。

所有工具都**不链接 HALCON**，只依赖 OpenCV 做图像 I/O。算法实现（位深、
结构元、边界、坐标约定）依据 HALCON 20.11 反编译与真实 HALCON 对照得到，
详细证据见各分类的 analysis 文档（见 §5）。

> **接手/继续开发先读 [`HANDOVER.md`](HANDOVER.md)**：包含快速上手、
> 当前完成度、性能现状、关键坑与后续工作清单。
>
> **2026-12-18**：`vision_ops` 注册数 94→148，分五批把库内已有但未注册的
> 54 个 HALCON 算子全部接入（灰度/区域形态学、区域裁剪/分区/秩、XLD 生成/
> 筛选/平滑/多边形、区域特征与轮廓访问、区域数组/集合运算、shape/NCC/planar
> 可变形匹配、3D 重建与向量场导数）；新增 `InputKind::Regions`，GUI/CLI
> script 会保留区域数组供下一步使用；匹配/平面模型使用进程内 store（`handle`）
> 并支持 `template_file`；3D/多图算子通过逗号分隔的 `images` 文件列表输入。
> HALCON 20.11 全量缺口统计与逐类别名单见
> [`doc/HALCON_OPS_GAP.md`](doc/HALCON_OPS_GAP.md) 与
> `doc/HALCON_OPS_GAP_ALL.tsv`。
>
> **2026-12-18（2D 核心第 1 批）**：新增 Filters/Bit 的 8 个算子
> （`bit_and`、`bit_or`、`bit_xor`、`bit_not`、`bit_lshift`、`bit_rshift`、
> `bit_mask`、`bit_slice`），注册数 148→156；实现与探针说明见
> [`doc/BIT_OPS.md`](doc/BIT_OPS.md)。
>
> **2026-12-18（2D 核心第 2 批）**：新增 Filters/Arithmetic 第 1 组 15 个算子
> （`abs_image`、`invert_image`、`sqrt_image`、`min_image`、`max_image`、
> `exp_image`、`log_image`、`pow_image`、`sin_image`、`cos_image`、
> `tan_image`、`asin_image`、`acos_image`、`atan_image`、`atan2_image`），
> 注册数 156→171；实现与探针对拍见 [`doc/ARITH_OPS.md`](doc/ARITH_OPS.md)。
>
> **2026-12-18（2D 核心第 3 批）**：补齐 Filters/Arithmetic 第 2 组 7 个算子
> （`add_image`、`sub_image`、`mult_image`、`div_image`、`abs_diff_image`、
> `scale_image`、`gamma_image`），注册数 171→178；Arithmetic 22 个全部接入。
> 整数舍入说明与 golden 统计见 [`doc/ARITH_OPS.md`](doc/ARITH_OPS.md)。
>
> **2026-12-19（2D 核心第 4 批）**：新增 Filters/Enhancement 4 个
> （`scale_image_max`、`equ_histo_image`、`emphasize`、`illuminate`）、
> `mirror_image`、固定核边缘 3 个（`prewitt_amp`、`kirsch_amp`、`roberts`），
> 注册数 178→186；探针、golden 与已知差异见
> [`doc/FILTER_ENHANCE_EDGE.md`](doc/FILTER_ENHANCE_EDGE.md)。
>
> **2026-12-19（2D 核心第 5 批）**：新增 Image/Creation、Access、Format 共 11 个
> 算子（`copy_image`、`get_image_size`、`get_image_type`、`gen_image_const`、
> `gen_image_proto`、`gen_image_gray_ramp`、`change_format`、`crop_part`、
> `get_grayval`、`set_grayval`、`region_to_label`），注册数 186→197；
> 探针与限制见 [`doc/IMAGE_ACCESS_OPS.md`](doc/IMAGE_ACCESS_OPS.md)。
>
> **2026-12-19（2D 核心第 6 批）**：新增 Regions/Creation + Access 7 个算子
> （`gen_empty_region`、`gen_checker_region`、`gen_grid_region`、
> `gen_region_runs`、`label_to_region`、`get_region_points`、
> `get_region_runs`），注册数 197→204；探针与限制见
> [`doc/REGION_CREATE_OPS.md`](doc/REGION_CREATE_OPS.md)。
>
> **2026-12-19（2D 核心第 7 批）**：新增 XLD Access/点云特征 7 个算子
> （`get_contour_xld`、`contour_point_num_xld`、`test_closed_xld`、
> `smallest_rectangle1_xld`、`area_center_points_xld`、`circularity_xld`、
> `compactness_xld`），注册数 204→211；探针与公式见
> [`doc/XLD_ACCESS_OPS.md`](doc/XLD_ACCESS_OPS.md)。
>
> **2026-12-19（2D 核心第 8 批）**：新增 XLD Creation 3 个
> （`gen_contour_polygon_xld`、`gen_cross_contour_xld`、
> `gen_rectangle2_contour_xld`）与属性访问 4 个
> （`query_contour_attribs_xld`、`query_contour_global_attribs_xld`、
> `get_contour_attrib_xld`、`get_contour_global_attrib_xld`），注册数 211→218；
> 详见 [`doc/XLD_CREATION_OPS.md`](doc/XLD_CREATION_OPS.md)。
>
> **2026-12-19（2D 核心第 9 批）**：新增 Matching 模型管理层 11 个算子
> （shape/NCC/deformable 的 get/set origin、clear，以及 shape/NCC 的
> get params），注册数 218→229；详见
> [`doc/MATCH_MODEL_MANAGE_OPS.md`](doc/MATCH_MODEL_MANAGE_OPS.md)。
>
> **2026-12-19（2D 核心第 10 批）**：新增 XLD 形状特征 10 个算子
> （`elliptic_axis_points_xld`、`orientation_points_xld`、
> `eccentricity_points_xld`、`elliptic_axis_xld`、`eccentricity_xld`、
> `height_width_ratio_xld`、`convexity_xld`、`smallest_circle_xld`、
> `diameter_xld`、`test_self_intersection_xld`），注册数 229→239；详见
> [`doc/XLD_SHAPE_OPS.md`](doc/XLD_SHAPE_OPS.md)。
>
> **2026-12-19（2D 核心第 11 批）**：新增 6 个算子：
> `gen_circle_contour_xld`、`gen_region_contour_xld`、
> `gen_region_polygon_xld`、`get_region_convex`、`paint_region`、
> `overpaint_region`，注册数 239→245；探针/公式见
> [`doc/XLD_REGION_PAINT_OPS.md`](doc/XLD_REGION_PAINT_OPS.md)。
>
> **2026-12-19（2D 核心第 12 批）**：新增 19 个独立区域特征算子
> （`area_holes`、`circularity`、`compactness`、`connect_and_holes`、
> `contlength`、`convexity`、`eccentricity`、`euler_number`、
> `height_width_ratio`、`moments_region_2nd` / `_2nd_invar` /
> `_2nd_rel_invar` / `_3rd` / `_3rd_invar` / `_central` /
> `_central_invar`、`orientation_region`、`rectangularity`、`roundness`），
> 注册数 245→264；详见
> [`doc/REGION_FEATURE_OPS.md`](doc/REGION_FEATURE_OPS.md)。
>
> **2026-12-19（2D 核心第 13 批）**：新增 18 个 Transformations/2D
> hom_mat2d 算子（identity/translate/rotate/scale/slant/reflect 的 global 与
> local 版本、compose/invert/transpose/determinant/to_affine_par、
> affine_trans_point_2d/pixel），注册数 264→282；详见
> [`doc/HOM_MAT2D_OPS.md`](doc/HOM_MAT2D_OPS.md)。
>
> **2026-12-19（2D 核心第 14 批）**：新增 14 个 Tools/Geometry 算子
> （`angle_lx`、`angle_ll`、`line_orientation`、`line_position`、
> `distance_pp`、`distance_pl`、`distance_ps`、`distance_ss`、
> `distance_sl`、`projection_pl`、`intersection_lines`、
> `intersection_segments`、`intersection_segment_line`、
> `get_points_ellipse`），注册数 282→296；详见
> [`doc/GEOMETRY_OPS.md`](doc/GEOMETRY_OPS.md)。
>
> **2026-12-19（2D 核心第 15 批）**：新增 11 个 Image/Features 与
> Image/Creation 算子（`gray_histo_abs`、`gray_histo_range`、
> `gray_projections`、`area_center_gray`、`elliptic_axis_gray`、
> `entropy_gray`、`moments_gray_plane`、`plane_deviation`、
> `gen_image_surface_first_order`、`gen_image_surface_second_order`、
> `region_to_mean`），注册数 296→307；详见
> [`doc/IMAGE_FEATURE_OPS.md`](doc/IMAGE_FEATURE_OPS.md)。
>
> **2026-12-19（2D 核心第 16 批）**：新增 5 个 Filters/Smoothing 矩形核算子
> （`median_rect`、`rank_rect`、`sigma_image`、`mean_sp`、
> `eliminate_sp`），注册数 307→312；详见
> [`doc/SMOOTHING_OPS.md`](doc/SMOOTHING_OPS.md)。
>
> **2026-12-19（2D 核心第 17 批）**：新增 6 个 Region/Contour 几何距离算子
> （`distance_pr`、`distance_lr`、`distance_sr`、`distance_pc`、
> `distance_lc`、`distance_sc`），注册数 312→318；详见
> [`doc/REGION_CONTOUR_DISTANCE_OPS.md`](doc/REGION_CONTOUR_DISTANCE_OPS.md)。
>
> **2026-12-19（2D 核心第 18 批）**：新增 4 个 XLD 点/矩特征算子
> （`moments_xld`、`moments_points_xld`、`test_xld_point`、
> `select_xld_point`），注册数 318→322；详见
> [`doc/XLD_POINT_MOMENT_OPS.md`](doc/XLD_POINT_MOMENT_OPS.md)。
>
> **2026-12-19（2D 核心第 19 批）**：新增 5 个 Regions 相关算子
> （`get_region_index`、`select_region_point`、`runlength_distribution`、
> `runlength_features`、`diameter_region`），注册数 322→327；详见
> [`doc/REGION_MISC_OPS.md`](doc/REGION_MISC_OPS.md)。
>
> **2026-12-19（2D 核心第 20 批）**：新增 7 个 Segmentation/Thresholding
> 局部极值算子（`local_max`、`local_min`、`plateaus`、
> `plateaus_center`、`lowlands`、`lowlands_center`、`zero_crossing`），
> 注册数 327→334；详见
> [`doc/SEGMENTATION_LOCAL_EXTREMA_OPS.md`](doc/SEGMENTATION_LOCAL_EXTREMA_OPS.md)。
>
> **2026-12-19（2D 核心第 21 批）**：新增 5 个 XLD 几何变换/闭合/端点
> 裁剪算子（`affine_trans_contour_xld`、`affine_trans_polygon_xld`、
> `projective_trans_contour_xld`、`close_contours_xld`、
> `clip_end_points_contours_xld`），注册数 334→339；详见
> [`doc/XLD_TRANSFORM_OPS.md`](doc/XLD_TRANSFORM_OPS.md)。
>
> **2026-12-19（2D 核心第 22 批）**：新增 4 个 Matching 多模型查找算子
> （`find_shape_models`、`find_scaled_shape_models`、
> `find_aniso_shape_models`、`find_ncc_models`），注册数 339→343；
> 探针确认 NumMatches 为全局合计、Model 为 ModelIDs 下标；详见
> [`doc/MATCHING_PLURAL_OPS.md`](doc/MATCHING_PLURAL_OPS.md)。
>
> **2026-12-19（2D 核心第 23 批）**：新增 4 个 Filters 算子
> （`highpass_image`、`deviation_image`、`entropy_image`、`lut_trans`），
> 注册数 343→347；新增“纹理”分类；详见
> [`doc/IMAGE_STAT_FILTER_OPS.md`](doc/IMAGE_STAT_FILTER_OPS.md)。
>
> **2026-12-19（2D 核心第 24 批）**：新增 4 个 Tools/Geometry 交集算子
> （`intersection_line_circle`、`intersection_segment_circle`、
> `intersection_circles`、`area_intersection_rectangle2`），注册数
> 347→351；详见
> [`doc/GEOMETRY_INTERSECTION_OPS.md`](doc/GEOMETRY_INTERSECTION_OPS.md)。
>
> **2026-12-19（2D 核心第 25 批）**：新增 2 个亚像素灰度访问算子
> （`get_grayval_interpolated`、`get_grayval_contour_xld`），注册数
> 351→353；详见
> [`doc/GRAYVAL_INTERPOLATION_OPS.md`](doc/GRAYVAL_INTERPOLATION_OPS.md)。
>
> **2026-12-19（2D 核心第 26 批）**：新增 `var_threshold`、`prewitt_dir`
> 两个算子，并修正 `highpass_image` 的 uint2 偏移量为 32767；注册数
> 353→355；详见
> [`doc/VAR_THRESHOLD_PREWITT_DIR_OPS.md`](doc/VAR_THRESHOLD_PREWITT_DIR_OPS.md)。
>
> **2026-12-19（2D 核心第 27 批）**：新增 2 个曲面拟合算子
> （`fit_surface_first_order`、`fit_surface_second_order`），支持
> regression/huber/tukey；注册数 355→357；详见
> [`doc/FIT_SURFACE_OPS.md`](doc/FIT_SURFACE_OPS.md)。
>
> **2026-12-19（2D 核心第 28 批）**：新增 3 个 XLD 轮廓求交算子
> （`intersection_line_contour_xld`、
> `intersection_segment_contour_xld`、
> `intersection_circle_contour_xld`），注册数 357→360；详见
> [`doc/CONTOUR_INTERSECTION_OPS.md`](doc/CONTOUR_INTERSECTION_OPS.md)。
>
> **2026-12-19（2D 核心第 29 批）**：新增 `gray_features`、`select_gray`
> 2 个算子，并修正共享原语 `min_max_gray` 在 Percent=50、奇数像素区域
> 的中心秩取值；注册数 360→362；详见
> [`doc/GRAY_FEATURES_OPS.md`](doc/GRAY_FEATURES_OPS.md)。
>
> **2026-12-19（2D 核心第 30 批）**：新增 3 个共生矩阵/纹理算子
> （`gen_cooc_matrix`、`cooc_feature_image`、
> `cooc_feature_matrix`），注册数 362→365；详见
> [`doc/COOC_OPS.md`](doc/COOC_OPS.md)。
>
> **2026-12-19（2D 核心第 31 批）**：新增
> `get_contour_angle_xld`、`get_regress_params_xld`、
> `dist_rectangle2_contour_points_xld` 3 个 XLD 特征/几何算子；注册数
> 365→368；详见
> [`doc/XLD_MORE_FEATURES_OPS.md`](doc/XLD_MORE_FEATURES_OPS.md)。
>
> **2026-12-19（2D 核心第 32 批）**：新增 `moments_any_xld`、
> `moments_any_points_xld` 2 个任意阶矩算子；注册数 368→370；详见
> [`doc/XLD_MOMENTS_ANY_OPS.md`](doc/XLD_MOMENTS_ANY_OPS.md)。
>
> **2026-12-19（2D 核心第 33 批）**：新增 4 个 `vector_*` 变换矩阵
> 算子（`vector_angle_to_rigid`、`vector_to_rigid`、
> `vector_to_similarity`、`vector_to_hom_mat2d`）；注册数 370→374；
> 详见 [`doc/VECTOR_TRANSFORMS_OPS.md`](doc/VECTOR_TRANSFORMS_OPS.md)。
>
> **2026-12-19（2D 核心第 34 批）**：新增 3 个投影变换算子
> （`vector_to_proj_hom_mat2d`、`projective_trans_point_2d`、
> `projective_trans_pixel`），注册数 374→377；详见
> [`doc/PROJECTIVE_TRANSFORMS_OPS.md`](doc/PROJECTIVE_TRANSFORMS_OPS.md)。
>
> **2026-12-19（2D 核心第 35 批）**：新增 `fill_interlace`、
> `bandpass_image` 2 个滤波器算子；注册数 377→379；详见
> [`doc/FILL_BANDPASS_OPS.md`](doc/FILL_BANDPASS_OPS.md)。
>
> **2026-12-19（2D 核心第 36 批）**：新增 `zoom_image_size`、
> `rotate_image` 2 个图像变换算子；注册数 379→381；详见
> [`doc/IMAGE_ZOOM_ROTATE_OPS.md`](doc/IMAGE_ZOOM_ROTATE_OPS.md)。
>
> **2026-12-19（2D 核心第 37 批）**：新增 `affine_trans_image`、
> `affine_trans_image_size` 2 个仿射图像变换算子；注册数 381→383；
> 详见
> [`doc/AFFINE_TRANS_IMAGE_OPS.md`](doc/AFFINE_TRANS_IMAGE_OPS.md)。
>
> **2026-12-19（2D 核心第 38 批）**：新增 `rectangularity_xld`、
> `dist_ellipse_contour_points_xld` 2 个 XLD 算子；注册数 383→385；
> 详见
> [`doc/XLD_RECT_ELLIPSE_OPS.md`](doc/XLD_RECT_ELLIPSE_OPS.md)。
>
> **2026-12-19（2D 核心第 39 批）**：新增 `dist_ellipse_contour_xld`
> 1 个 XLD 几何算子（4 种距离模式 + 点数/端点裁剪统计）；
> 注册数 385→386；详见
> [`doc/DIST_ELLIPSE_CONTOUR_OPS.md`](doc/DIST_ELLIPSE_CONTOUR_OPS.md)。
>
> **2026-12-19（2D 核心第 40 批）**：新增 `sort_contours_xld`、
> `clip_contours_xld` 2 个 XLD 变换算子；并补充既有算子
> `zero_crossing`/`clip_region` 的探针回归；注册数 386→388；详见
> [`doc/XLD_SORT_CLIP_OPS.md`](doc/XLD_SORT_CLIP_OPS.md)。
>
> **2026-12-19（2D 核心第 41 批）**：新增 `projective_trans_image`、
> `projective_trans_image_size` 2 个投影图像变换算子；注册数 388→390；
> 详见
> [`doc/PROJECTIVE_TRANS_IMAGE_OPS.md`](doc/PROJECTIVE_TRANS_IMAGE_OPS.md)。
>
> **2026-12-19（2D 核心第 42 批）**：新增 `polar_trans_image_ext`、
> `polar_trans_image_inv` 2 个极坐标图像变换算子；注册数 390→392；
> 详见
> [`doc/POLAR_TRANS_IMAGE_OPS.md`](doc/POLAR_TRANS_IMAGE_OPS.md)。
>
> **2026-12-19（2D 核心第 43 批）**：新增 `crop_contours_xld`
> 1 个 XLD 精确裁剪算子；注册数 392→393；详见
> [`doc/CROP_CONTOURS_OPS.md`](doc/CROP_CONTOURS_OPS.md)。
>
> **2026-12-19（2D 核心第 44 批）**：新增 `mirror_region`、
> `move_region`、`transpose_region` 3 个区域几何变换算子；注册数
> 393→396；详见
> [`doc/REGION_TRANSFORM_OPS.md`](doc/REGION_TRANSFORM_OPS.md)。
>
> **2026-12-19（2D 核心第 45 批）**：新增 `zoom_region`、
> `remove_noise_region`、`test_region_point` 3 个区域算子；注册数
> 396→399；详见
> [`doc/REGION_MORE_OPS.md`](doc/REGION_MORE_OPS.md)。
>
> **2026-12-19（2D 核心第 46 批）**：新增 `eliminate_runs`、
> `affine_trans_region` 2 个区域算子；注册数 399→401；详见
> [`doc/ELIMINATE_AFFINE_REGION_OPS.md`](doc/ELIMINATE_AFFINE_REGION_OPS.md)。
>
> **2026-12-19（2D 核心第 47 批）**：新增 `test_equal_region`、
> `test_subset_region` 2 个区域测试算子；注册数 401→403；详见
> [`doc/REGION_TEST_OPS.md`](doc/REGION_TEST_OPS.md)。
>
> **2026-12-19（2D 核心第 48 批）**：新增 `hamming_distance`、
> `hamming_distance_norm` 2 个区域距离算子；注册数 403→405；详见
> [`doc/HAMMING_DISTANCE_OPS.md`](doc/HAMMING_DISTANCE_OPS.md)。
>
> **2026-12-19（2D 核心第 49 批）**：新增 `get_polygon_xld`、
> `get_lines_xld` 2 个 XLD Access 算子；注册数 405→407；详见
> [`doc/XLD_ACCESS_OPS.md`](doc/XLD_ACCESS_OPS.md)。

## 0. 工具（2026-12-06 新增）

| 工具 | 用途 | 文档 |
|---|---|---|
| `vision_gui` | 算子测试界面：读图 → 选算子/参数 → 运行 → Region/XLD 叠加 → 导出 | [doc/GUI.md](doc/GUI.md) |
| `vision_ops` | 无界面算子运行器（454 个算子；`list` / `run` / `script` / `selftest`） | [doc/GUI.md](doc/GUI.md) §4 |
| `vision_compare` | 本实现 vs HALCON 20.11 的速度/精度对照器（可选链接 HALCON） | [doc/COMPARE_REPORT.md](doc/COMPARE_REPORT.md) |

```bat
cmake --build build --config Release
build\bin\Release\vision_gui.exe --open out\blister\blister_albedo.png
build\bin\Release\vision_ops.exe --help
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png
```

任务计划与实测结论见 [doc/PLAN_2026-12-06.md](doc/PLAN_2026-12-06.md)、
[doc/COMPARE_REPORT.md](doc/COMPARE_REPORT.md)。对照器已把逐值闭环的
算子子集接入 ctest（`halcon_compare_exact`，`--fail-on-diff`），精度回归
会直接让测试失败；`--json` 可输出机器可读结果。

> **总览请先读 [doc/FINAL_REPORT.md](doc/FINAL_REPORT.md)**：19 个算子的
> 覆盖矩阵、精度分级、速度比值、8 项已落地优化的前后对比，以及未闭环项的
> 根因与已排除假设（5 分钟能读完）。逐轮的完整证据链在
> [doc/todo.md](doc/todo.md) §G.30–§G.40。

---

## 1. 目录结构

```text
vision/
├── CMakeLists.txt             # 顶层：OpenCV/FFTW/MFC 检测，加入 src/tests/MatchTool
├── build.bat                  # VS2022 x64 + OpenCV 4.13，构建 vision_tests
├── build_matching.bat         # 只构建匹配族（vision_matching + 三个对照程序）
├── run_examples.bat           # 每个分类跑一个示例（无需 HALCON）
├── README.md
├── src/                       # vision_core 静态库
│   ├── CMakeLists.txt         # add_library(vision_core STATIC ...)
│   ├── core/                  # 基础数据结构
│   │   ├── hv_types.h/.cpp    # Region / Image / XldCont / ImageTuple
│   ├── common/                # 公共 I/O
│   │   ├── vision_io.h
│   │   └── vision_io.cpp
│   ├── 3d_reconstruction/     # HALCON 分类：3D Reconstruction
│   │   ├── ps_core.h/.cpp     # photometric_stereo
│   │   └── dff_core.h/.cpp    # depth_from_focus / select_grayvalues_from_channels
│   ├── filter/                # HALCON 分类：Filters
│   │   └── deriv_core.h/.cpp  # derivate_gauss / derivate_vector_field
│   ├── morphology/            # HALCON 分类：Morphology
│   │   ├── regionMorphology.h/.cpp  # 8 个形态学算子 + thinning
│   │   ├── morph_core.h/.cpp        # 阈值/掩膜 → region，算子分发
│   │   └── region_bridge.h/.cpp     # hv::Region ↔ regionMorph 适配
│   ├── region/                # HALCON 分类：Region
│       ├── region_primitives.h/.cpp # HRL* 原语 + gen_circle/rectangle/ellipse
│       ├── region_ops.h/.cpp        # connection/union1/union2/集合运算
│       ├── fill_up.h/.cpp           # fill_up / fill_up_shape
│       ├── boundary.h/.cpp          # boundary（inner/outer/inner_filled）
│       ├── contour.h/.cpp           # get_region_contour / gen_contour_region_xld
│       ├── skeleton.h/.cpp          # skeleton（IPThinning）
│       ├── threshold.h/.cpp         # threshold（IP*RLThresh）
│       ├── region_features.h/.cpp   # region_features 的 64 个特征
│       ├── select_shape.h/.cpp      # select_shape 特征筛选
│       ├── select_shape_proto.h/.cpp# select_shape_proto 的 7 个关系特征
│       └── shape_trans.h/.cpp       # shape_trans 的 9 种模式
│   ├── metrology/             # HALCON 分类：2D Metrology
│   │   └── metrology.h/.cpp   # metrology model + measure regions + RANSAC 拟合
│   └── matching/              # HALCON 分类：Matching（vision_matching 库）
│       ├── CMakeLists.txt     # add_library(vision_matching STATIC ...)
│       ├── templateMask.h/.cpp      # 模板 domain 的 RLE
│       ├── shapeMatch.h/.cpp        # create/find_shape_model（含 scale/aniso）
│       ├── nccMatch.h/.cpp          # create/find_ncc_model
│       └── planarDeformMatch.h/.cpp # create/find_planar_(un)calib_deformable_model
├── MatchTool/                 # 只接线：GUI 源码在仓库根目录 MatchTool/
│   └── CMakeLists.txt         # vision_legacy（旧引擎）+ match_tool（MFC 界面）
├── tests/                     # vision_tests 测试工程
│   ├── CMakeLists.txt         # add_executable(vision_tests ...) + 链接 vision_core
│   ├── test_main.cpp          # 子命令分发
│   ├── test_cli.h
│   ├── ps_cli.cpp             # vision_tests ps
│   ├── dff_cli.cpp            # vision_tests dff
│   ├── deriv_cli.cpp          # vision_tests deriv
│   ├── morph_cli.cpp          # vision_tests morph
│   ├── region_test.cpp        # vision_tests region
│   ├── region_ops2_test.cpp   # 集合/fill_up/boundary/skeleton/threshold
│   ├── region_contour_test.cpp# 轮廓/生成/裁剪
│   ├── matching/              # 匹配族的独立对照程序（原 matching/ 的三个）
│   │   ├── CMakeLists.txt
│   │   ├── matchTest.cpp      # matchTest --selftest / <tpl> <img>
│   │   ├── planarDeformTest.cpp
│   │   ├── morphTest.cpp      # morphTest --selftest
│   │   ├── make_scale_test_images.py
│   │   └── make_scale_rot_test_images.py
│   └── data/
│       ├── region_features_golden.txt # HALCON 20.11 特征真值
│       ├── inner_circle_golden.txt    # HALCON 20.11 inner_circle 真值
│       ├── convex_golden.txt          # HALCON 20.11 shape_trans(convex) 真值
│       ├── rect2_golden.txt           # HALCON 20.11 gen_rectangle2 真值
│       ├── select_shape_golden.txt    # HALCON 20.11 select_shape 真值
│       ├── ssp_shapes.txt             # select_shape_proto/connection 输入形状
│       ├── ssp_golden.txt             # connection/union/proto/contlength 真值
│       ├── region_fuzz_golden.txt     # 2000 区域 fuzz：CONT/COUT/DIST 真值
│       ├── region_ops2_golden.txt     # 300 区域 × 6926 组新算子真值
│       └── region_contour_golden.txt  # 300 区域轮廓 + 生成/裁剪 golden
│       └── ops4_golden.txt            # edges_sub_pix / distance_transform /
│                                       # gen_contours_skeleton_xld / estimate_noise
│                                       # 的 HALCON 20.11 XL golden（§8）
├── doc/
│   ├── hv_types.md            # Region / Image / XldCont / ImageTuple 使用说明
│   ├── halcon_basic_types.md  # HImage/HRegion/HXLDCont 内部结构反编译
│   ├── halcon_architecture.md # HALCON 整体分层/DB/HTuple/HHandle/算子分派
│   ├── halcon_region_features_shape_trans.md
│   │                          # region_features / shape_trans 反编译
│   ├── halcon_edges_noise_dist_skeleton_trans.md
│   │                          # edges_sub_pix / distance_transform /
│   │                          # gen_contours_skeleton_xld / estimate_noise 反编译
│   ├── halcon_filters_golden.md
│   │                          # binomial_filter / gauss_filter / smooth_image /
│   │                          # dyn_threshold 的探针与 golden
│   └── matching/              # 匹配族文档（自 matching/ 整理过来）
│       ├── README.md          # 匹配族总览
│       ├── HANDOVER.md        # 匹配族交接
│       ├── SHAPEMATCH_ALGORITHM.md
│       ├── NCCMATCH_ALGORITHM.md
│       ├── HALCON_VS_OURS.md
│       ├── HALCON_GAP_AND_SPEEDUP.md
│       ├── HALCON_CANDIDATES_NMS.md
│       └── todo.md
├── build/                     # CMake 生成（不提交）
└── out/                       # 示例输出（不提交）
```

`src/matching/` 是匹配族的**唯一源码位置**（2026-11-17 起，仓库根目录的
`matching/` 已删除）；`src/matching/CMakeLists.txt`、`tests/matching/CMakeLists.txt`
是接线文件。匹配族单独编成 `vision_matching` 静态库（依赖 OpenMP/AVX2，并
PUBLIC 链接 `vision_core` 以复用 `regionMorphology` 的 IPThinning 复刻）。

分类名采用 HALCON 源码树目录名（反编译树
`rea/_work/halcon_decomp/final/source/hlib/<分类>/`），便于从算子名反查
反编译文件。分类只影响库内源码的组织，不改变“一个视觉库 + 一个测试工程”
的结构。

---

## 2. 分类与算子对照

| HALCON 分类 | vision_core 源码 | 复刻的 HALCON 算子 | 反编译依据 |
|---|---|---|---|
| 3D Reconstruction | `src/3d_reconstruction/ps_core.*` | `photometric_stereo` | `3d_reconstruction/CIPShapeFrom.c` |
| 3D Reconstruction | `src/3d_reconstruction/dff_core.*` | `depth_from_focus`、`select_grayvalues_from_channels` | `3d_reconstruction/CIPDFF.c` |
| Filters | `src/filter/deriv_core.*`、`binomial_filter.*`、`gauss_filter.*`、`smooth_image.*`、`edges_sub_pix.*`、`lines_gauss.*`、`zoom_image.*`、`mean_image.*`、`gray_skeleton.*`、`image_ops.*`、`image_filters2.*` | `derivate_gauss`、`derivate_vector_field`、`binomial_filter`（正方形掩膜，byte）、`gauss_filter`（Size 3/5/7/9/11，byte）、`smooth_image`（gauss/deriche1/deriche2；deriche2 边界 2px 内近似）、`edges_sub_pix`（8 个 Filter 名；BLOB sobel 链分组未闭环）、`lines_gauss`（脊线+方向/响应/宽度属性；模型表修正未闭环）、`zoom_image_factor`（nearest/bilinear/constant；二进制比例逐像素）、`mean_image`（镜像边界、byte 四舍五入）、`gray_skeleton`（byte/uint2 灰度细化，一次局部判定 + 8 项连通性表）、`convert_image_type`（byte/int1/int2/uint2/int4/real；饱和 + round-half-away）、`crop_rectangle1`、`min_max_gray`（Percent 两端裁剪）、`gray_histo`（byte 256/uint2 65536 档）、`median_image`、`laplace`（n_4/n_8）、`diff_of_gauss`（幅度近似）、`edges_image`（幅值/方向近似）、`points_foerstner`（简化） | `filter/CIPGauss.c`、`CIPBinomial.c`、`IPSmooth.c`、`CIPEdgeSub.c`、`CIPLinesGauss.c`、`IPZoom.c`、`CIPGreySkel.c`、`CIPConversion.c`、`CIPThresholding.c` |
| Filters (Bit) | `src/filter/image_bitwise.*` | `bit_and`、`bit_or`、`bit_xor`、`bit_not`、`bit_lshift`、`bit_rshift`、`bit_mask`、`bit_slice` | `doc/BIT_OPS.md`；HALCON probe_bit_ops（byte/int1/int2/uint2/int4，164 条 golden） |
| Filters (Arithmetic) | `src/filter/image_arithmetic.*` | `abs_image`、`invert_image`、`sqrt_image`、`min_image`、`max_image`、`exp_image`、`log_image`、`pow_image`、`sin_image`、`cos_image`、`tan_image`、`asin_image`、`acos_image`、`atan_image`、`atan2_image`、`add_image`、`sub_image`、`mult_image`、`div_image`、`abs_diff_image`、`scale_image`、`gamma_image` | `doc/ARITH_OPS.md`；HALCON probe_arith_ops（148 条 ops golden + 8 条混合类型 golden；非 byte 整数舍入最多 ±1） |
| Filters (Enhancement) | `src/filter/image_enhancement.*` | `scale_image_max`、`equ_histo_image`、`emphasize`、`illuminate`、`mirror_image` | `doc/FILTER_ENHANCE_EDGE.md`；HALCON probe_enhance_ops/const（28 条 golden；scale_image_max/illuminate 个别整数 ±1） |
| Filters (Edges fixed) | `src/filter/fixed_edge_filters.*` | `prewitt_amp`、`kirsch_amp`、`roberts` | `doc/FILTER_ENHANCE_EDGE.md`；HALCON probe_edge_ops（15 条 golden，byte/int2/uint2 逐值一致） |
| Image (Creation/Access/Format) | `src/filter/image_ops.*` | `copy_image`、`get_image_size`、`get_image_type`、`gen_image_const`、`gen_image_proto`、`gen_image_gray_ramp`、`change_format`、`crop_part`、`get_grayval`、`set_grayval`、`region_to_label` | `doc/IMAGE_ACCESS_OPS.md`；HALCON probe_image_ops/probe_grayval（`tests/data/halcon_*.txt`，ramp 少数 ±1） |
| Regions (Creation/Access) | `src/region/region_creation.*` | `gen_empty_region`、`gen_checker_region`、`gen_grid_region`、`gen_region_runs`、`label_to_region`、`get_region_points`、`get_region_runs` | `doc/REGION_CREATE_OPS.md`；HALCON probe_region_create（12 个 mask/runs/points dump，21 checks 一致） |
| XLD (Access/Point features) | `src/region/xld_access.*` | `get_contour_xld`、`contour_point_num_xld`、`test_closed_xld`、`smallest_rectangle1_xld`、`area_center_points_xld`、`circularity_xld`、`compactness_xld` | `doc/XLD_ACCESS_OPS.md`；HALCON probe_xld_access（open/closed/circle 18 条 golden） |
| XLD (Creation/Attributes) | `src/region/xld_creation.*`、`xld_access.*` | `gen_contour_polygon_xld`、`gen_cross_contour_xld`、`gen_rectangle2_contour_xld`、`query_contour_attribs_xld`、`query_contour_global_attribs_xld`、`get_contour_attrib_xld`、`get_contour_global_attrib_xld` | `doc/XLD_CREATION_OPS.md`；HALCON probe_xld_create/probe_xld_attrib（13 条点/属性 golden） |
| Matching (model management) | `apps/ops/ops_registry.cpp` | `get_shape_model_origin`、`set_shape_model_origin`、`get_shape_model_params`、`clear_shape_model`、`get_ncc_model_origin`、`set_ncc_model_origin`、`get_ncc_model_params`、`clear_ncc_model`、`get_deformable_model_origin`、`set_deformable_model_origin`、`clear_deformable_model` | `doc/MATCH_MODEL_MANAGE_OPS.md`；HALCON probe_match_manage（origin/params/clear）与 `vision_ops_model_test` 29 checks |
| XLD (Shape features) | `src/region/xld_shape_features.*` | `elliptic_axis_points_xld`、`orientation_points_xld`、`eccentricity_points_xld`、`elliptic_axis_xld`、`eccentricity_xld`、`height_width_ratio_xld`、`convexity_xld`、`smallest_circle_xld`、`diameter_xld`、`test_self_intersection_xld` | `doc/XLD_SHAPE_OPS.md`；HALCON probe_xld_features2（42 条 golden）与 xldshape 42 checks |
| XLD circle / XLD→region / paint | `src/region/xld_creation.*`、`region_creation.*`、`region_primitives.*`、`src/filter/image_ops.*` | `gen_circle_contour_xld`、`gen_region_contour_xld`、`gen_region_polygon_xld`、`get_region_convex`、`paint_region`、`overpaint_region` | `doc/XLD_REGION_PAINT_OPS.md`；HALCON probe_xld_circle_ellipse/probe_region_xld_convert/probe_paint_region（17 checks） |
| Regions (Features standalone) | `src/region/region_features.*` | `area_holes`、`circularity`、`compactness`、`connect_and_holes`、`contlength`、`convexity`、`eccentricity`、`euler_number`、`height_width_ratio`、`moments_region_2nd*`、`orientation_region`、`rectangularity`、`roundness` | `doc/REGION_FEATURE_OPS.md`；HALCON probe_region_feature_ops（三位形 57 行 golden，regionfeature 57 checks） |
| Transformations (2D hom_mat2d) | `src/common/hom_mat2d.*` | `hom_mat2d_identity`、`hom_mat2d_translate(_local)`、`hom_mat2d_rotate(_local)`、`hom_mat2d_scale(_local)`、`hom_mat2d_slant(_local)`、`hom_mat2d_reflect(_local)`、`hom_mat2d_compose`、`hom_mat2d_invert`、`hom_mat2d_transpose`、`hom_mat2d_determinant`、`hom_mat2d_to_affine_par`、`affine_trans_point_2d`、`affine_trans_pixel` | `doc/HOM_MAT2D_OPS.md`；HALCON `probe_hom_mat2d_golden` 40 条 golden，`vision_tests transforms` 40 checks |
| Tools/Geometry | `src/common/geometry.*` | `angle_lx`、`angle_ll`、`line_orientation`、`line_position`、`distance_pp`、`distance_pl`、`distance_ps`、`distance_ss`、`distance_sl`、`projection_pl`、`intersection_lines`、`intersection_segments`、`intersection_segment_line`、`get_points_ellipse` | `doc/GEOMETRY_OPS.md`；HALCON probe_geometry_ops/probe_geometry_details（81 行 golden，geometryops 43 checks） |
| Image/Features + Creation | `src/filter/image_ops.*` | `gray_histo_abs`、`gray_histo_range`、`gray_projections`、`area_center_gray`、`elliptic_axis_gray`、`entropy_gray`、`moments_gray_plane`、`plane_deviation`、`gen_image_surface_first_order`、`gen_image_surface_second_order`、`region_to_mean` | `doc/IMAGE_FEATURE_OPS.md`；HALCON `probe_image_features` 24 组 golden，`vision_tests imagefeatures` 24 checks |
| Filters/Smoothing (rect) | `src/filter/smoothing_ops.*` | `median_rect`、`rank_rect`、`sigma_image`、`mean_sp`、`eliminate_sp` | `doc/SMOOTHING_OPS.md`；HALCON `probe_smoothing_ops` 11 行 golden，`vision_tests smoothing` 11 checks |
| Region/Contour distances | `src/region/region_contour_distance.*` | `distance_pr`、`distance_lr`、`distance_sr`、`distance_pc`、`distance_lc`、`distance_sc` | `doc/REGION_CONTOUR_DISTANCE_OPS.md`；HALCON `probe_distance_rc` 17 行 golden，`vision_tests distancerc` 17 checks |
| XLD point/moments | `src/region/xld_shape_features.*`、`xld_features.*` | `moments_xld`、`moments_points_xld`、`test_xld_point`、`select_xld_point` | `doc/XLD_POINT_MOMENT_OPS.md`；HALCON `probe_xld_features3` 21 行 golden，`vision_tests xldpoint` 22 checks |
| Regions misc features | `src/region/region_ops.*`、`region_features.*` | `get_region_index`、`select_region_point`、`runlength_distribution`、`runlength_features`、`diameter_region` | `doc/REGION_MISC_OPS.md`；HALCON `probe_region_misc` 35 行 golden，`vision_tests regionmisc` 35 checks |
| Segmentation/Thresholding | `src/region/segmentation_ops.*` | `local_max`、`local_min`、`plateaus`、`plateaus_center`、`lowlands`、`lowlands_center`、`zero_crossing` | `doc/SEGMENTATION_LOCAL_EXTREMA_OPS.md`；HALCON `probe_threshold_ops` 31 行 golden，`vision_tests segmentation` 31 checks |
| XLD geometric transforms | `src/region/xld_transform_ops.*` | `affine_trans_contour_xld`、`affine_trans_polygon_xld`、`projective_trans_contour_xld`、`close_contours_xld`、`clip_end_points_contours_xld` | `doc/XLD_TRANSFORM_OPS.md`；HALCON `probe_xld_transform_ops` 15 行 golden，`vision_tests xldtransform` 15 checks |
| Matching plural finders | `apps/ops/ops_registry.cpp`（多模型封装） | `find_shape_models`、`find_scaled_shape_models`、`find_aniso_shape_models`、`find_ncc_models` | `doc/MATCHING_PLURAL_OPS.md`；HALCON `probe_find_models` 探针，`ops_model_manage` 49 checks |
| Image stat filters | `src/filter/image_stat_filters.*` | `highpass_image`、`deviation_image`、`entropy_image`、`lut_trans` | `doc/IMAGE_STAT_FILTER_OPS.md`；HALCON `probe_enhancement_filters`/`probe_entropy_patterns` golden，`vision_tests imagestat` 15 checks |
| Geometry intersections | `src/common/geometry.*` | `intersection_line_circle`、`intersection_segment_circle`、`intersection_circles`、`area_intersection_rectangle2` | `doc/GEOMETRY_INTERSECTION_OPS.md`；HALCON `probe_geometry_intersections` 39 行 golden，`vision_tests geomintersect` 29 checks |
| Gray value interpolation | `src/filter/image_interpolation.*` | `get_grayval_interpolated`、`get_grayval_contour_xld` | `doc/GRAYVAL_INTERPOLATION_OPS.md`；HALCON `probe_grayval_interpolated` golden，`vision_tests grayval` 57 checks |
| var_threshold | `src/region/var_threshold.*` | 局部均值/总体标准差阈值；`mask_width`、`mask_height`、`std_dev_scale`、`abs_threshold`、`light_dark` | `doc/VAR_THRESHOLD_PREWITT_DIR_OPS.md`；HALCON `probe_threshold_segmentation` golden，`vision_tests varthreshold` 8 checks |
| Fixed edge direction | `src/filter/fixed_edge_filters.*` | `prewitt_dir`（幅度与方向）；`highpass_image` uint2 偏移修正为 32767 | `doc/VAR_THRESHOLD_PREWITT_DIR_OPS.md`；HALCON edgeprobe golden，`vision_tests prewittdir` 8 checks |
| Fit surface | `src/filter/fit_surface.*` | `fit_surface_first_order`、`fit_surface_second_order`；regression/huber/tukey | `doc/FIT_SURFACE_OPS.md`；HALCON `probe_fit_surface` golden，`vision_tests fitsurface` 12 checks |
| XLD contour intersections | `src/region/contour_intersections.*` | `intersection_line_contour_xld`、`intersection_segment_contour_xld`、`intersection_circle_contour_xld` | `doc/CONTOUR_INTERSECTION_OPS.md`；HALCON `probe_contour_intersections` golden，`vision_tests contourint` 12 checks |
| Gray region features | `src/filter/gray_region_features.*` | `gray_features`、`select_gray`；18 个灰度特征、and/or 筛选与 min/max 字符串界限 | `doc/GRAY_FEATURES_OPS.md`；HALCON `probe_gray_features` golden，`vision_tests grayfeatures` 32 checks |
| Co-occurrence texture | `src/filter/cooc.*` | `gen_cooc_matrix`、`cooc_feature_image`、`cooc_feature_matrix`；LdGray、Direction/mean、Energy/Correlation/Homogeneity/Contrast | `doc/COOC_OPS.md`；HALCON `probe_cooc` golden，`vision_tests cooc` 31 checks |
| XLD extra features | `src/region/xld_more_features.*` | `get_contour_angle_xld`、`get_regress_params_xld`、`dist_rectangle2_contour_points_xld` | `doc/XLD_MORE_FEATURES_OPS.md`；HALCON probe golden，`vision_tests xldmore` 22 checks |
| XLD arbitrary moments | `src/region/xld_moments_any.*` | `moments_any_xld`、`moments_any_points_xld`；任意 P/Q 阶、un/normalized、central 模式 | `doc/XLD_MOMENTS_ANY_OPS.md`；HALCON probe golden，`vision_tests xldmoments` 14 checks |
| Vector transforms | `src/common/vector_transforms.*` | `vector_angle_to_rigid`、`vector_to_rigid`、`vector_to_similarity`、`vector_to_hom_mat2d`；点/角度对应拟合 6 元组 HomMat2D | `doc/VECTOR_TRANSFORMS_OPS.md`；HALCON `probe_vector_transforms` golden，`vision_tests vectortrans` 11 checks |
| Projective transforms | `src/common/projective_transforms.*` | `vector_to_proj_hom_mat2d`（dlt/normalized_dlt）、`projective_trans_point_2d`、`projective_trans_pixel` | `doc/PROJECTIVE_TRANSFORMS_OPS.md`；HALCON probe golden，`vision_tests projective` 15 checks |
| Fill interlace / bandpass | `src/filter/simple_filter_ops.*` | `fill_interlace`（5 种 Mode）、`bandpass_image`（lines 5×5 核） | `doc/FILL_BANDPASS_OPS.md`；HALCON probe golden，`vision_tests simplefilters` 14 checks |
| Image zoom/rotate | `src/filter/zoom_image.*`, `src/filter/image_rotate.*` | `zoom_image_size`、`rotate_image`；nearest_neighbor/bilinear/constant，90° 倍数精确重排 | `doc/IMAGE_ZOOM_ROTATE_OPS.md`；HALCON `probe_image_transforms` golden，`vision_tests imgtransforms` 9 checks |
| Affine image transforms | `src/filter/affine_image.*` | `affine_trans_image`、`affine_trans_image_size`；6 元组 HomMat2D、AdaptImageSize、nearest/bilinear/constant | `doc/AFFINE_TRANS_IMAGE_OPS.md`；HALCON probe golden，`vision_tests affineimage` 25 checks |
| XLD rectangularity / ellipse distance | `src/region/xld_shape_features.*`, `src/region/xld_more_features.*` | `rectangularity_xld`（0.866 等效矩形 + 近圆方向搜索）、`dist_ellipse_contour_points_xld`（几何距离，signed/unsigned） | `doc/XLD_RECT_ELLIPSE_OPS.md`；HALCON probe golden，`vision_tests rectxld` 10 / `ellipsedist` 6 checks |
| XLD ellipse contour distance | `src/region/xld_more_features.*` | `dist_ellipse_contour_xld`（geometric/algebraic/focpoints/bisec、MaxNumPoints、Clipping、Min/Max/Avg/Sigma） | `doc/DIST_ELLIPSE_CONTOUR_OPS.md`；HALCON probe golden，`vision_tests ellipsecontourdist` 14 checks |
| XLD sort/clip contours | `src/region/xld_transform_ops.*` | `sort_contours_xld`（四角位置 + row/column + order；character 未实现）、`clip_contours_xld`（区域点裁剪/分割，不插值） | `doc/XLD_SORT_CLIP_OPS.md`；HALCON probe golden，`vision_tests sortcontours` 20 / `clipcontours` 6 checks |
| Projective image transform | `src/filter/projective_image.*` | `projective_trans_image` / `projective_trans_image_size`；9 元组 HomMat2D、nearest/bilinear、AdaptImageSize/Width/Height；TransformDomain=false | `doc/PROJECTIVE_TRANS_IMAGE_OPS.md`；HALCON probe golden，`vision_tests projectiveimage` 32 checks |
| Polar image transform | `src/filter/polar_image.*` | `polar_trans_image_ext` / `polar_trans_image_inv`；中心/角度/半径/Width/Height、nearest/bilinear | `doc/POLAR_TRANS_IMAGE_OPS.md`；HALCON probe golden，`vision_tests polarimage` 8 checks |
| XLD crop contours | `src/region/xld_crop.cpp` | `crop_contours_xld`（连续矩形精确求交、交点插入、开放/闭合段、CloseContours 矩形边界闭合） | `doc/CROP_CONTOURS_OPS.md`；HALCON probe golden，`vision_tests cropcontours` 19 checks |
| Region mirror/move/transpose | `src/region/region_transforms_ops.*` | `mirror_region`（row/column/diagonal）、`move_region`（当前图像尺寸裁剪）、`transpose_region`（绕点反射、负坐标丢弃） | `doc/REGION_TRANSFORM_OPS.md`；HALCON probe golden，`vision_tests regiontransforms` 27 checks |
| Region zoom/noise/point tests | `src/region/region_more_ops.*` | `zoom_region`（反向 floor 映射，无图像裁剪）、`remove_noise_region`（n_4/n_8/n_48 邻居保留）、`test_region_point`（点/区域 OR） | `doc/REGION_MORE_OPS.md`；HALCON probe golden，`vision_tests regionmore` 17 checks |
| Region run filter / affine transform | `src/region/region_more_ops.*` | `eliminate_runs`（按 ElimShorter/ElimLonger 过滤 run）、`affine_trans_region`（nearest_neighbor，6 元组 HomMat2D） | `doc/ELIMINATE_AFFINE_REGION_OPS.md`；HALCON probe golden，`vision_tests regionmore2` 10 checks |
| Region tests | `src/region/region_more_ops.*` | `test_equal_region` / `test_subset_region`（当前单区域 vs second_file mask/全图，空集语义） | `doc/REGION_TEST_OPS.md`；HALCON probe golden，`vision_tests regiontests` 10 checks |
| Region hamming distance | `src/region/region_more_ops.*` | `hamming_distance`（对称差+similarity）、`hamming_distance_norm`（center 重心平移） | `doc/HAMMING_DISTANCE_OPS.md`；HALCON probe golden，`vision_tests hammingdistance` 12 checks |
| XLD access lines/polygon | `src/region/xld_access.*` | `get_polygon_xld` / `get_lines_xld`（逐点/逐线坐标、长度、`[0,π)` 方向） | `doc/XLD_ACCESS_OPS.md`；HALCON probe golden，`vision_tests getpolygonxld` 20 checks |
| Image local threshold | `src/region/segmentation_ops.*` | `local_threshold`（adapted_std_deviation/Sauvola，reflect-101 边界、总体标准差、dark/light） | `doc/LOCAL_THRESHOLD_OPS.md`；HALCON probe golden，`vision_tests localthreshold` 8 checks |
| Transform hom_mat3d_project | `src/common/hom_mat3d_project.*` | `hom_mat3d_project`（3x4 仿射矩阵 + 主点/焦距 -> 9 元组 2D 射影矩阵，不归一化） | `doc/HOM_MAT3D_PROJECT.md`；HALCON probe golden，`vision_tests hommat3dproject` 8 checks |
| Image dual threshold | `src/region/segmentation_ops.*` | `dual_threshold`（正/负阈值、8 邻域分量、area>MinSize、maxAbsGray>=MinGray；byte 仅正侧） | `doc/DUAL_THRESHOLD_OPS.md`；HALCON probe golden，`vision_tests dualthreshold` 12 checks |
| Image check difference | `src/region/segmentation_ops.*` | `check_difference`（byte Image/Pattern，平移+GrayOffset，闭区间内/外选择） | `doc/CHECK_DIFFERENCE_OPS.md`；HALCON probe golden，`vision_tests checkdifference` 5 checks |
| Image convol image | `src/filter/convol_image.*` | `convol_image`（内置 sobel/laplace4/lowpas_3_3；CSV/文件掩膜；mirrored/continued/cyclic/常量边界） | `doc/CONVOL_IMAGE_OPS.md`；HALCON probe golden，`vision_tests convolimage` 14 checks |
| Region Hesse line | `src/region/region_primitives.*` | `gen_region_hline`（Hesse 直线、边界求交、端点取整、gen_region_line Bresenham；支持数组） | `doc/GEN_REGION_HLINE_OPS.md`；HALCON probe golden，`vision_tests genregionhline` 13 checks |
| Region polygon | `src/region/region_polygon.*` | `get_region_polygon`（regionContour 边界 + RDP 折线简化，Tolerance、闭合输出） | `doc/GET_REGION_POLYGON_OPS.md`；HALCON probe golden，`vision_tests getregionpolygon` 6 checks |
| Image gray range rect | `src/filter/gray_range.*` | `gray_range_rect`（MaskHeight/MaskWidth 局部极差、偶数核降奇数、mirrored 边界） | `doc/GRAY_RANGE_RECT_OPS.md`；HALCON probe golden，`vision_tests grayrangerect` 5 checks |
| Region neighbors | `src/region/region_neighbors.*` | `find_neighbors`（棋盘距离、1-based 索引、空/单区域/同数量三模式；Ops 暴露空模式全排列） | `doc/FIND_NEIGHBORS_OPS.md`；HALCON probe golden，`vision_tests findneighbors` 4 checks |
| Region spatial relation | `src/region/region_spatial.*` | `spatial_relation`（外接矩形边界外面积百分比，left/right/above/below；Relation1 垂直、Relation2 水平） | `doc/SPATIAL_RELATION_OPS.md`；HALCON probe golden，`vision_tests spatialrelation` 5 checks |
| Region select spatial | `src/region/region_spatial.*` | `select_region_spatial`（面积中心方向、±45° 半开扇区，left/right/above/below） | `doc/SELECT_REGION_SPATIAL_OPS.md`；HALCON probe golden，`vision_tests selectregionspatial` 8 checks |
| Region top/bottom hat | `src/region/region_morph_ops.*` | `top_hat`/`bottom_hat`（Region\opening、closing\Region；参数化 SE） | `doc/REGION_MORPH_HAT_OPS.md`；HALCON probe golden，`vision_tests topbottomhat` 4 checks |
| Region circle sector | `src/region/region_sector.*` | `gen_circle_sector`（半径 0.5 量化、偶数直径圆心 .5 自适应、角度取模/反向跨越、边界包含） | `doc/GEN_CIRCLE_SECTOR_OPS.md`；HALCON probe golden，`vision_tests gencirclesector` 6 checks |
| Image midrange image | `src/filter/midrange_image.*` | `midrange_image`（当前 Region 作掩膜、min+max/2、mirrored/continued/cyclic/常量边界） | `doc/MIDRANGE_IMAGE_OPS.md`；HALCON probe golden，`vision_tests midrangeimage` 4 checks |
| Image trimmed mean | `src/filter/trimmed_mean.*` | `trimmed_mean`（当前 Region 作掩膜、排序取中间 Number 个值平均、4 种边界） | `doc/TRIMMED_MEAN_OPS.md`；HALCON probe golden，`vision_tests trimmedmean` 4 checks |
| Image eliminate min max | `src/filter/eliminate_min_max.*` | `eliminate_min_max`（局部极值判定、Mode1/2/3、邻域 min/max/均值/中值；探针确认 reflect-101 补边） | `doc/ELIMINATE_MIN_MAX_OPS.md`；HALCON probe golden，`vision_tests eliminateminmax` 6 checks |
| Image gray hat | `src/morphology/gray_morphology.*` | `gray_tophat`/`gray_bothat`（Image-opening、closing-Image；SE 经 second_file，空=3×3 零 SE） | `doc/GRAY_HAT_OPS.md`；HALCON probe golden，`vision_tests grayhat` 2 checks |
| Image median separate | `src/filter/median_separate.*` | `median_separate`（水平/竖直中值两种顺序、结果平均；4 种边界；奇数掩膜） | `doc/MEDIAN_SEPARATE_OPS.md`；HALCON probe golden，`vision_tests medianseparate` 4 checks |
| Image rank filter | `src/filter/rank_image.*` | `rank_image`（当前 Region 作掩膜、Rank 1-based 升序、4 种边界） | `doc/RANK_IMAGE_OPS.md`；HALCON probe golden，`vision_tests rankimage` 9 checks |
| Region chain code | `src/region/region_chain.*` | `get_region_chain`（最上最右起点、顺时针8方向链码；矩形/圆/空探针） | `doc/GET_REGION_CHAIN_OPS.md`；HALCON probe golden，`vision_tests getregionchain` 3 checks |
| Region erosion2/dilation2 | `src/region/region_morph_ops.*` | `erosion2`/`dilation2`（任意 SE 参考点 Row/Column、Iterations；探针确认参考点平移/膨胀反射） | `doc/EROSION2_DILATION2_OPS.md`；HALCON probe golden，`vision_tests erosion2` 18 checks |
| Region Minkowski | `src/region/region_morph_ops.*` | `minkowski_add1/sub1/add2/sub2`（重心/显式参考点、加不镜像、减法反射） | `doc/MINKOWSKI_OPS.md`；HALCON probe golden，`vision_tests minkowski` 4 checks |
| Image char threshold | `src/region/binary_threshold.*` | `char_threshold`（HistoRegion 直方图、Sigma 高斯平滑、Percent 左侧阈值、fallback127） | `doc/CHAR_THRESHOLD_OPS.md`；HALCON probe golden，`vision_tests charthreshold` 8 checks |
| Image histo to thresh | `src/region/binary_threshold.*` | `histo_to_thresh`（256-bin 直方图平滑、极小值、Min/MaxThresh区间数组） | `doc/HISTO_TO_THRESH_OPS.md`；HALCON probe golden，`vision_tests histotothresh` 4 checks |
| Region distance rr min | `src/region/region_distance.*` | `distance_rr_min`（轮廓像素最小 Euclidean 距离、坐标对、先到并列） | `doc/DISTANCE_RR_MIN_OPS.md`；HALCON probe golden，`vision_tests distancerrmin` 3 checks |
| Region distance rr min dil | `src/region/region_distance.*` | `distance_rr_min_dil`（棋盘最小距离 D→2*ceil(D/2)-1；重叠 -1） | `doc/DISTANCE_RR_MIN_DIL_OPS.md`；HALCON probe golden，`vision_tests distancerrrmindil` 11 checks |
| Image info smooth | `src/filter/info_smooth.*` | `info_smooth`（deriche1/2/gauss/shen Size；gauss 半核 Coeffs） | `doc/INFO_SMOOTH_OPS.md`；HALCON probe golden，`vision_tests infosmooth` 16 checks |
| Image bin threshold | `src/region/binary_threshold.*` | `bin_threshold`（Legacy；等价 smooth_histo+dark，仅 byte） | `doc/BIN_THRESHOLD_OPS.md`；HALCON 对拍 golden，`vision_tests binthreshold` 3 checks |
| Image gray shape morphology | `src/morphology/gray_morphology.*` | `gray_erosion/dilation/opening/closing_shape`（rectangle/rhombus/octagon 平坦SE，整数偶数+1） | `doc/GRAY_SHAPE_OPS.md`；HALCON probe golden，`vision_tests grayshapeops` 12 checks |
| Image dual rank | `src/filter/dual_rank.*` | `dual_rank`（square mask；ModePercent→rank1/rank2 映射；两次 rank_image） | `doc/DUAL_RANK_OPS.md`；HALCON probe golden，`vision_tests dualrank` 3 checks |
| Image histo 2dim | `src/region/histo_2dim.*` | `histo_2dim`（ImageCol→行、ImageRow→列；256×256 int4；区域统计） | `doc/HISTO_2DIM_OPS.md`；HALCON probe golden，`vision_tests histo2dim` 1 check |
| Image expand domain gray | `src/region/domain_ops.*` | `expand_domain_gray`（竖直/水平扩张 domain 边界灰度、domain 扩大、外部置0） | `doc/EXPAND_DOMAIN_GRAY_OPS.md`；HALCON probe golden，`vision_tests expanddomaingray` 3 checks |
| Image monotony | `src/filter/monotony.*` | `monotony`（内部8邻域严格较小计数；HALCON边界未定义、本实现置0） | `doc/MONOTONY_OPS.md`；HALCON probe golden（仅内部），`vision_tests monotony` 1 check |
| Image read gray se | `src/morphology/gray_se_io.*` | `read_gray_se`（.gse 格式解析、chord domain、values/anchor） | `doc/READ_GRAY_SE_OPS.md`；HALCON probe golden，`vision_tests readgrayse` 1 check |
| XLD polar trans contour | `src/region/polar_contour.*` | `polar_trans_contour_xld`（中心/角度/半径→Width×Height 虚拟图逐点映射） | `doc/POLAR_TRANS_CONTOUR_XLD_OPS.md`；HALCON probe golden，`vision_tests polarcontour` 1 check |
| XLD polar trans contour inv | `src/region/polar_contour.*` | `polar_trans_contour_xld_inv`（极坐标→笛卡尔逐点逆映射） | `doc/POLAR_TRANS_CONTOUR_XLD_INV_OPS.md`；HALCON probe golden，`vision_tests polarcontourinv` 1 check |
| Image paint gray | `src/filter/image_paint.*` | `paint_gray`/`overpaint_gray`（按 source domain 复制灰度；当前 Region 作源 domain） | `doc/PAINT_GRAY_OPS.md`；HALCON probe golden，`vision_tests paintgray` 2 checks |

>
> **2026-12-19（2D 核心第 50 批）**：新增 `local_threshold` 1 个自适应局部阈值算子；注册数 407→408；详见
> [`doc/LOCAL_THRESHOLD_OPS.md`](doc/LOCAL_THRESHOLD_OPS.md)。

>
> **2026-12-19（2D 核心第 51 批）**：新增 `hom_mat3d_project` 1 个 2D 射影投影矩阵算子；注册数 408→409；详见
> [`doc/HOM_MAT3D_PROJECT.md`](doc/HOM_MAT3D_PROJECT.md)。

>
> **2026-12-19（2D 核心第 52 批）**：新增 `dual_threshold` 1 个双阈值连通分量算子；注册数 409→410；详见
> [`doc/DUAL_THRESHOLD_OPS.md`](doc/DUAL_THRESHOLD_OPS.md)。

>
> **2026-12-19（2D 核心第 53 批）**：新增 `check_difference` 1 个图像差异检查算子；注册数 410→411；详见
> [`doc/CHECK_DIFFERENCE_OPS.md`](doc/CHECK_DIFFERENCE_OPS.md)。

>
> **2026-12-19（2D 核心第 54 批）**：新增 `convol_image` 1 个任意掩膜相关算子；注册数 411→412；详见
> [`doc/CONVOL_IMAGE_OPS.md`](doc/CONVOL_IMAGE_OPS.md)。

>
> **2026-12-19（2D 核心第 55 批）**：新增 `gen_region_hline` 1 个 Hesse 直线区域生成算子；注册数 412→413；详见
> [`doc/GEN_REGION_HLINE_OPS.md`](doc/GEN_REGION_HLINE_OPS.md)。

>
> **2026-12-19（2D 核心第 56 批）**：新增 `get_region_polygon` 1 个区域边界多边形近似算子；注册数 413→414；详见
> [`doc/GET_REGION_POLYGON_OPS.md`](doc/GET_REGION_POLYGON_OPS.md)。

>
> **2026-12-19（2D 核心第 57 批）**：新增 `gray_range_rect` 1 个矩形掩膜灰度极差算子；注册数 414→415；详见
> [`doc/GRAY_RANGE_RECT_OPS.md`](doc/GRAY_RANGE_RECT_OPS.md)。

>
> **2026-12-19（2D 核心第 58 批）**：新增 `find_neighbors` 1 个区域相邻关系算子；注册数 415→416；详见
> [`doc/FIND_NEIGHBORS_OPS.md`](doc/FIND_NEIGHBORS_OPS.md)。

>
> **2026-12-19（2D 核心第 59 批）**：新增 `spatial_relation` 1 个区域方位关系算子；注册数 416→417；详见
> [`doc/SPATIAL_RELATION_OPS.md`](doc/SPATIAL_RELATION_OPS.md)。

>
> **2026-12-19（2D 核心第 60 批）**：新增 `select_region_spatial` 1 个按质心方向筛选区域算子；注册数 417→418；详见
> [`doc/SELECT_REGION_SPATIAL_OPS.md`](doc/SELECT_REGION_SPATIAL_OPS.md)。

>
> **2026-12-19（2D 核心第 61 批）**：新增 `top_hat`、`bottom_hat` 2 个区域形态学算子；注册数 418→420；详见
> [`doc/REGION_MORPH_HAT_OPS.md`](doc/REGION_MORPH_HAT_OPS.md)。

>
> **2026-12-19（2D 核心第 62 批）**：新增 `gen_circle_sector` 1 个圆扇形区域生成算子；注册数 420→421；详见
> [`doc/GEN_CIRCLE_SECTOR_OPS.md`](doc/GEN_CIRCLE_SECTOR_OPS.md)。

>
> **2026-12-19（2D 核心第 63 批）**：新增 `midrange_image` 1 个掩膜中值范围滤镜；注册数 421→422；详见
> [`doc/MIDRANGE_IMAGE_OPS.md`](doc/MIDRANGE_IMAGE_OPS.md)。

>
> **2026-12-19（2D 核心第 64 批）**：新增 `trimmed_mean` 1 个截尾均值滤波算子；注册数 422→423；详见
> [`doc/TRIMMED_MEAN_OPS.md`](doc/TRIMMED_MEAN_OPS.md)。

>
> **2026-12-19（2D 核心第 65 批）**：新增 `eliminate_min_max` 1 个局部极值去除滤镜；注册数 423→424；详见
> [`doc/ELIMINATE_MIN_MAX_OPS.md`](doc/ELIMINATE_MIN_MAX_OPS.md)。

>
> **2026-12-19（2D 核心第 66 批）**：新增 `gray_tophat`、`gray_bothat` 2 个灰度形态学算子；注册数 424→426；详见
> [`doc/GRAY_HAT_OPS.md`](doc/GRAY_HAT_OPS.md)。

>
> **2026-12-19（2D 核心第 67 批）**：新增 `median_separate` 1 个可分离中值滤波算子；注册数 426→427；详见
> [`doc/MEDIAN_SEPARATE_OPS.md`](doc/MEDIAN_SEPARATE_OPS.md)。

>
> **2026-12-19（2D 核心第 68 批）**：新增 `rank_image` 1 个任意掩膜秩滤波算子；注册数 427→428；详见
> [`doc/RANK_IMAGE_OPS.md`](doc/RANK_IMAGE_OPS.md)。

>
> **2026-12-19（2D 核心第 69 批）**：新增 `get_region_chain` 1 个区域链码算子；注册数 428→429；详见
> [`doc/GET_REGION_CHAIN_OPS.md`](doc/GET_REGION_CHAIN_OPS.md)。

>
> **2026-12-19（2D 核心第 70 批）**：新增 `erosion2`、`dilation2` 2 个任意参考点区域形态学算子；注册数 429→431；详见
> [`doc/EROSION2_DILATION2_OPS.md`](doc/EROSION2_DILATION2_OPS.md)。

>
> **2026-12-19（2D 核心第 71 批）**：新增 `minkowski_add1`、`minkowski_sub1`、`minkowski_add2`、`minkowski_sub2` 4 个 Minkowski 形态学算子；注册数 431→435；详见
> [`doc/MINKOWSKI_OPS.md`](doc/MINKOWSKI_OPS.md)。

>
> **2026-12-19（2D 核心第 72 批）**：新增 `char_threshold` 1 个字符阈值分割算子；注册数 435→436；详见
> [`doc/CHAR_THRESHOLD_OPS.md`](doc/CHAR_THRESHOLD_OPS.md)。

>
> **2026-12-19（2D 核心第 73 批）**：新增 `histo_to_thresh` 1 个直方图阈值提取算子；注册数 436→437；详见
> [`doc/HISTO_TO_THRESH_OPS.md`](doc/HISTO_TO_THRESH_OPS.md)。

>
> **2026-12-19（2D 核心第 74 批）**：新增 `distance_rr_min` 1 个区域轮廓最小距离算子；注册数 437→438；详见
> [`doc/DISTANCE_RR_MIN_OPS.md`](doc/DISTANCE_RR_MIN_OPS.md)。

>
> **2026-12-19（2D 核心第 75 批）**：新增 `distance_rr_min_dil` 1 个区域最大度量距离算子；注册数 438→439；详见
> [`doc/DISTANCE_RR_MIN_DIL_OPS.md`](doc/DISTANCE_RR_MIN_DIL_OPS.md)。

>
> **2026-12-19（2D 核心第 76 批）**：新增 `info_smooth` 1 个平滑滤波器信息算子；注册数 439→440；详见
> [`doc/INFO_SMOOTH_OPS.md`](doc/INFO_SMOOTH_OPS.md)。

>
> **2026-12-19（2D 核心第 77 批）**：新增 `bin_threshold` 1 个 Legacy 自动阈值分割算子；注册数 440→441；详见
> [`doc/BIN_THRESHOLD_OPS.md`](doc/BIN_THRESHOLD_OPS.md)。

>
> **2026-12-19（2D 核心第 78 批）**：新增 `gray_erosion_shape`、`gray_dilation_shape`、`gray_opening_shape`、`gray_closing_shape` 4 个灰度形状形态学算子；注册数 441→445；详见
> [`doc/GRAY_SHAPE_OPS.md`](doc/GRAY_SHAPE_OPS.md)。

>
> **2026-12-19（2D 核心第 79 批）**：新增 `dual_rank` 1 个双秩滤波算子；注册数 445→446；详见
> [`doc/DUAL_RANK_OPS.md`](doc/DUAL_RANK_OPS.md)。

>
> **2026-12-19（2D 核心第 80 批）**：新增 `histo_2dim` 1 个二维直方图算子；注册数 446→447；详见
> [`doc/HISTO_2DIM_OPS.md`](doc/HISTO_2DIM_OPS.md)。

>
> **2026-12-19（2D 核心第 81 批）**：新增 `expand_domain_gray` 1 个 domain 灰度扩张算子；注册数 447→448；详见
> [`doc/EXPAND_DOMAIN_GRAY_OPS.md`](doc/EXPAND_DOMAIN_GRAY_OPS.md)。

>
> **2026-12-19（2D 核心第 82 批）**：新增 `monotony` 1 个单调性算子（边界行为有限制）；注册数 448→449；详见
> [`doc/MONOTONY_OPS.md`](doc/MONOTONY_OPS.md)。

>
> **2026-12-19（2D 核心第 83 批）**：新增 `read_gray_se` 1 个灰度结构元读取算子；注册数 449→450；详见
> [`doc/READ_GRAY_SE_OPS.md`](doc/READ_GRAY_SE_OPS.md)。

>
> **2026-12-19（2D 核心第 84 批）**：新增 `polar_trans_contour_xld` 1 个 XLD 极坐标变换算子；注册数 450→451；详见
> [`doc/POLAR_TRANS_CONTOUR_XLD_OPS.md`](doc/POLAR_TRANS_CONTOUR_XLD_OPS.md)。

>
> **2026-12-19（2D 核心第 85 批）**：新增 `polar_trans_contour_xld_inv` 1 个 XLD 极坐标逆变换算子；注册数 451→452；详见
> [`doc/POLAR_TRANS_CONTOUR_XLD_INV_OPS.md`](doc/POLAR_TRANS_CONTOUR_XLD_INV_OPS.md)。

>
> **2026-12-19（2D 核心第 86 批）**：新增 `paint_gray`、`overpaint_gray` 2 个图像绘制算子；注册数 452→454；详见
> [`doc/PAINT_GRAY_OPS.md`](doc/PAINT_GRAY_OPS.md)。
| Morphology | `src/morphology/regionMorphology.*`、`gray_morphology.*` | `erosion_circle`、`dilation_circle`、`opening_circle`、`closing_circle`、`erosion_rectangle1`、`dilation_rectangle1`、`opening_rectangle1`、`closing_rectangle1`、`gray_erosion/dilation/opening/closing`（任意 SE 图像）、`gray_erosion_rect/gray_dilation_rect/gray_opening_rect/gray_closing_rect` | `morphology/CIPGolay.c`、`CIPMorpho.c`、`HRLOpenClose.c`、`HRLMinkowski.c`、`HRLEroDilRect.c`、`CIPSkel.c`、`CIPGreyMorph.c` |
| Region | `src/region/region_primitives.*`、`region_ops.*`、`fill_up.*`、`boundary.*`、`contour.*`、`contour_skeleton.*`、`skeleton.*`、`skeleton_ops.*`、`fit_xld.*`、`region_morph_ops.*`、`threshold_ops2.*`、`threshold.*`、`binary_threshold.*`、`domain_ops.*`、`threshold_sub_pix.*`、`local_extrema.*`、`distance_transform.*`、`dyn_threshold.*`、`region_features.*`、`select_shape.*`、`select_shape_proto.*`、`shape_trans.*` | `region_features`（64 特征）、`select_shape`、`select_shape_proto`（7 个关系特征）、`connection`、`union1`、`union2`、`intersection`、`difference`、`symm_difference`、`complement`、`fill_up`、`fill_up_shape`、`boundary`、`get_region_contour`、`gen_contour_region_xld('center'/'border'/'border_holes')`、`gen_contours_skeleton_xld`、`junctions_skeleton`、`split_skeleton_lines`、`split_skeleton_region`、`fit_line_contour_xld`、`fit_circle_contour_xld`、`fit_ellipse_contour_xld`、`fit_rectangle2_contour_xld`、`area_center_xld`、`length_xld`、`orientation_xld`、`smallest_rectangle2_xld`、`select_shape_xld`、`erosion1`、`dilation1`、`opening`、`closing`、`hit_or_miss`、`fast_threshold`、`hysteresis_threshold`、`auto_threshold`、`threshold_sub_pix`、`local_max_sub_pix`/`local_min_sub_pix`、`gen_region_points/line/polygon/polygon_filled`、`region_to_bin`、`clip_region`、`clip_region_rel`、`crop_domain`、`reduce_domain`、`skeleton`、`threshold`、`binary_threshold`（max_separability/smooth_histo）、`distance_transform`（city-block/chessboard/octagonal，输出 int4）、`dyn_threshold`（light/dark/equal/not_equal）、`smallest_circle`、`inner_circle`、`smallest_rectangle1/2`、`inner_rectangle1`、`elliptic_axis`、`convex`、`shape_trans`、`gen_circle/gen_rectangle1/gen_rectangle2/gen_ellipse` | `region/CIPSelectReg.c`、`HRLClip.c`、`HRLConvex.c`、`CIPSet.c`、`CIPFillUp.c`、`HRLFillUp.c`、`CIPMorpho.c`、`HRLContour.c`、`HRLToCont.c`、`HRLSpire.c`、`HRLGen.c`、`CIPPolygon.c`、`CIPSkel.c`、`CIPLabel.c`、`CIPThresh.c`、`CIPDistTrans.c`、`CIPZCSubPix.c`、`CIPLocMax.c`、`HRLMorphShape.c`、`HRLDistance.c`、`HRLHull.c`、`HRLShape.c`、`CIPTransRegs.c` |
| Matching | `src/matching/templateMask.*`、`shapeMatch.*`、`nccMatch.*`、`planarDeformMatch.*`（`vision_matching` 库） | `create_shape_model`/`find_shape_model`（含 `*_shape_model` 的 scale/aniso 变体）、`create_ncc_model`/`find_ncc_model`、`create_planar_(un)calib_deformable_model`/`find_planar_(un)calib_deformable_model`、`adapt_shape_model_high_noise` | 算法文档见 `doc/matching/`；核心链：`filter/CIPEdgeSub.c`（边缘提取）、`region/CIPSkel.c`（IPThinning）、`matching/CIPMatch*.c` |
| 2D Metrology | `src/metrology/metrology.*` | `create_metrology_model`、`set_metrology_model_image_size`、`add_metrology_object_{circle,ellipse,line,rectangle2}_measure`、`add_metrology_object_generic`、`apply_metrology_model`、`get_metrology_object_result`、`get_metrology_object_result_contour`；1D 测量 `gen_measure_rectangle2`、`measure_pos`、`measure_pairs`、`close_measure`、`set_fuzzy_measure*`、`reset_fuzzy_measure`、`fuzzy_measure_pos/pairs/pairing`；测量区域/1D 边缘/鲁棒拟合见 [doc/METROLOGY.md](doc/METROLOGY.md) | `2d_metrology/IPMetrology.c`、`1d_measuring/CIPMeasure.c`（算法框架；数值用 HALCON 探针对拍） |

> 独立参考工程 `photometric_stereo/`、`depth_from_focus/` 保持原样，
> 本工程不修改它们。

---

## 3. 构建

依赖：

- Visual Studio 2022（MSVC v143，x64）
- CMake ≥ 3.16
- OpenCV 4.13（本机预编译 world 库，路径见 `build.bat`）
- FFTW3f（可选，仅 `photometric_stereo` 的 DCT/DFT 后端；默认开启，
  找不到时自动回退到 OpenCV DCT/DFT）

```bat
build.bat
```

等价的手工命令：

```bat
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 ^
      -DOpenCV_DIR="D:/Repos/Projects/CVEX/ThirdParty/opencv/opencv-4.13.0/build"
cmake --build build --config Release --target vision_tests
```

生成物：

- `build\lib\Release\vision_core.lib`
- `build\lib\Release\vision_matching.lib`（匹配族，链接 `vision_core`）
- `build\bin\Release\vision_tests.exe`
- `build\bin\Release\matchTest.exe` / `planarDeformTest.exe` / `morphTest.exe`

用 VS 打开 `build/vision.sln`，解决方案里有 `vision_core`、`vision_matching`、
`vision_tests` 与 `tests/matching` 下的三个对照程序；`vision_tests` 只链接
`vision_core`（不拖入匹配库），三个匹配程序链接 `vision_matching`。
`build.bat` 会把 `opencv_world4130.dll`（以及找到时的 `fftw3f.dll`）
复制到 exe 旁边（新目标也走同一个 `vision_copy_runtime_dlls`）。

只构建匹配族：

```bat
cmake --build build --config Release --target vision_matching
cmake --build build --config Release --target matchTest planarDeformTest morphTest
```

### 3.1 MatchTool（MFC 界面，从 vision 构建）

`match_tool` 是仓库根目录 `MatchTool/` 的 MFC 对话框界面，也在 vision 的
CMake 里编（源码不复制，只在 `MatchTool/CMakeLists.txt` 里接线）：

```bat
rem vision\build_matchtool.bat：自动挑装了 MFC 的工具集，
rem 然后 cmake -S vision -B vision\build-mfc --target match_tool
D:\Repos\ThirdParty\shape_based_matching\vision\build_matchtool.bat
```

- 生成物 `vision\build-mfc\bin\Release\match_tool.exe`（连同
  `opencv_world4130.dll` / `fftw3f.dll` / `mfc140*.dll` 一起拷好）；
- 界面里的匹配族来自 `vision/src/matching/`（`vision_matching`），
  `MatchToolDlg.h` 的 include 已指向这一份；旧引擎（`shape_model*` /
  `line2Dup` / `ncc/*`）由 `vision_legacy` 从仓库根目录源码编出，只给 GUI 用；
- 需要 MFC 组件。本机 VS2022 Community 没有 atlmfc，VS18
  （`Visual Studio 18 2026` 生成器 + VS 自带的 CMake 4.2）有，脚本会自动选；
  用默认的 `build.bat`（VS2022）配置时只会打印「跳过 match_tool」，不影响
  `vision_core` / `vision_tests`。

---

## 4. 测试 / 运行

统一入口：

```bat
vision_tests <command> [options]
```

| 子命令 | HALCON 分类 | 对应算子 |
|---|---|---|
| `ps` | 3D Reconstruction | `photometric_stereo` |
| `dff` | 3D Reconstruction | `depth_from_focus`、`select_grayvalues_from_channels` |
| `deriv` | Filters | `derivate_gauss`、`derivate_vector_field` |
| `morph` | Morphology | 8 个形态学算子 + 内部 `Thinning`（`skeleton` 算法，不是 HALCON `thinning` 算子） |
| `types` | 基础类型 | `hv::Region / Image / XldCont / ImageTuple` 自检 |
| `region` | Region | `region_features`（64 特征 ×37 区域全部 1e-6 内对拍）+ `select_shape`（38 区域 ×226 组参数）+ `inner_circle`（260 区域）+ `convex`（260 区域）+ `gen_rectangle2`（408 组参数）+ `select_shape_proto`（18 形状 ×7 pattern ×7 特征 = 882 值 / 210 组筛选）+ `connection`/`union1`/`union2`（36/7/3 组逐 run）+ `contlength`（18 形状）+ 2000 区域随机 fuzz（CONT/COUT/DIST）+ 300 区域 ×6926 组 `intersection`/`difference`/`symm_difference`/`complement`/`fill_up`/`fill_up_shape`/`boundary`/`skeleton`/`threshold` 真值 + 300 区域 `get_region_contour`/`gen_contour_region_xld('center'/'border'/'border_holes')` 逐点 + 2110 组生成/裁剪 golden + `distance_transform`（3 metric × 2 `Foreground`，24×16 区域 2304 个值 + 9×9 单种子表）+ `shape_trans` 与各几何原语 + `gray_skeleton`（HALCON 探针逐像素）+ `junctions_skeleton`（plus/T/L/X/直线/单点）+ `split_skeleton_lines`/`split_skeleton_region`（直线/L/大阈值）+ `fit_line/circle/ellipse/rectangle2_contour_xld`（HALCON 探针 golden）+ `convert_image_type`/`crop_rectangle1`/`min_max_gray`/`gray_histo`/`region_to_bin`（HALCON 探针 golden）+ `xldFeatureTest`（XLD 特征）+ `morphThresholdTest`（形态/阈值）+ `filterOps2Test`（中值/拉普拉斯/DoG/edges_image/Foerstner） |
| `selftest` | — | 等价于 `morph --selftest` |
| `simple` | 全部 | 25 个“简单算子”批次：zoom/crop/reduce、mean_image、灰度形态学、binary_threshold、gen_*、圆形态学、smallest_*、area_center；55 项 HALCON golden 检查（`tests/data/simple_ops_golden.txt`） |
| `metrology` | 2D Metrology | 4 个形状（circle/rectangle2/ellipse/line）的模型创建、测量、拟合、结果参数与结果轮廓；HALCON golden 见 `tests/data/metrology_golden.txt`，容差 0.05–0.25 px；另含 1D 测量（`gen_measure_rectangle2`/`measure_pos`/`measure_pairs`/`close_measure`）与模糊测量（`fuzzy_measure_pos/pairs/pairing`、模糊函数）与 HALCON 探针真值对拍 |

`run_examples.bat` 会依次跑四个分类的示例（使用本机 HALCON 20.11 示例图，
**不需要 HALCON 运行库**），输出在 `vision/out/`。

### 4.1 photometric_stereo（3D Reconstruction）

```bat
build\bin\Release\vision_tests.exe ps ^
  --images img1.png img2.png img3.png img4.png ^
  --slants 41.4 42.6 41.7 40.9 --tilts 6.1 95.0 -176.1 -86.8 ^
  --result all --method poisson --preview --out out\blister --prefix blister
```

- `--result`：`all` / `height_field` / `gradient` / `normalized_gradient` / `albedo`
- `--method`：`poisson` / `fft_cyclic` / `rft_cyclic` / `fft_mirrored` / `rft_mirrored`
- 输出：`*_height.bin`、`*_grad0.bin`（Row）、`*_grad1.bin`（Col）、`*_albedo.bin`

### 4.2 depth_from_focus（3D Reconstruction）

```bat
build\bin\Release\vision_tests.exe dff ^
  --images focus_01.png ... focus_10.png ^
  --filter highpass --selection next_maximum ^
  --depth-out out\focus_depth.bin --conf-out out\focus_conf.bin ^
  --depth-png out\focus_depth.png --conf-png out\focus_conf.png
```

- 输入必须是 byte 单通道，按聚焦层顺序传入
- `--filter highpass|bandpass|highpass_compass [W H]`
- `--interp` 输出浮点层坐标；`--index-file idx.raw` 只做
  `select_grayvalues_from_channels`

### 4.3 derivate_gauss / derivate_vector_field（Filters）

```bat
rem derivate_gauss
build\bin\Release\vision_tests.exe deriv dg --image in.png --sigma 1.5 ^
  --component gradient --out out\gradient.psr1

rem derivate_vector_field（从 PSR1 分量图或有符号合成场）
build\bin\Release\vision_tests.exe deriv dvf --row-bin row.psr1 --col-bin col.psr1 ^
  --sigma 2.0 --component mean_curvature --out out\mean_curv.psr1
```

`dg` 的 component：`none/x/y/xx/xy/yy/xxx/.../gradient/laplace/det/
eigenvalue1/mean_curvature/gauss_curvature/...`；
`dvf` 的 component：`curl/divergence/mean_curvature/gauss_curvature`。

### 4.4 morphology（Morphology）

```bat
rem 自检：不需要输入图片，用手算真值验证结构元与边界语义
build\bin\Release\vision_tests.exe morph --selftest

rem 图像 → 阈值 → 形态学 → 掩膜/游程输出
build\bin\Release\vision_tests.exe morph --image in.png --threshold 0 80 ^
  --op closing_circle --radius 3.5 ^
  --out-mask out\closing.png --out-runs out\closing.txt --out-raw out\closing.psr1

rem 矩形结构元
build\bin\Release\vision_tests.exe morph --image in.png --threshold 100 255 ^
  --op erosion_rectangle1 --width 5 --height 3 --out-mask out\erosion.png

rem 二值掩膜直接输入
build\bin\Release\vision_tests.exe morph --mask mask.png --op thinning --out-mask out\skel.png
```

- `--threshold LOW HIGH` 与 HALCON `threshold` 一致：`LOW <= gray <= HIGH`
  （含两端）；`--invert` 取补。
- 默认 `clip_region=false`（与 HALCON 默认一致），region 可以超出图像
  边界；需要裁剪时加 `--clip`（按图像尺寸）或 `--clip-size W H`。
- 输出画布自动扩展为「图像范围 ∪ region 包围盒」，并通过
  `CANVAS origin=(row,col)` 报告偏移，保证边界外的像素不丢失。
- `--out-runs` 输出 `row cb ce` 文本（闭区间），可直接与 HALCON 的
  `get_region_runs` 逐行对比。

### 4.5 matching（Matching）

三个独立程序（命令行接口与仓库根目录的原工程一致）：

```bat
rem 合成图自检（不需要外部图片）：shape / NCC 各一组用例
build\bin\Release\matchTest.exe --selftest

rem auto-Contrast 回归锁（固定合成图的 low/high/min_size/min_contrast）
build\bin\Release\matchTest.exe --ac-selftest
rem 需要更新 golden 时：--ac-emit tests\data\auto_contrast_golden.txt

rem 真实图片：模板 + 搜索图（后续参数见 --help 前的 usage）
build\bin\Release\matchTest.exe tpl.png img.png

rem region 形态学对照（只需 vision_core）
build\bin\Release\morphTest.exe --selftest

rem 平面可变形匹配：模板/掩膜 + 一组图
build\bin\Release\planarDeformTest.exe --templ T --mask M --dir D --glob PREFIX
```

- `matchTest --selftest` 覆盖：polarity 三种 metric、金字塔层、亚像素、
  NCC 360° 环绕、mask（RLE 序列化、紧凑系数）等；
- 生成测试图的脚本在 `tests/matching/make_scale_test_images.py`、
  `make_scale_rot_test_images.py`；
- 匹配族的算法说明/与 HALCON 的差异见 `doc/matching/`（`README.md`、
  `SHAPEMATCH_ALGORITHM.md`、`NCCMATCH_ALGORITHM.md`、`HALCON_VS_OURS.md`
  等），性能与差距分析见 `doc/matching/HALCON_GAP_AND_SPEEDUP.md`。

### 4.6 CTest

```bat
ctest --test-dir build -C Release
```

当前注册了 `morphology_selftest`（`vision_tests morph --selftest`）、
`core_types_selftest`（`vision_tests types`）、`region_selftest`
（`vision_tests region`，含 region_features、select_shape、
select_shape_proto、connection/union1/union2、contlength、inner_circle、
convex 与 gen_rectangle2 的 HALCON golden 对拍）、`simple_ops`
（`vision_tests simple`，25 个简单算子的 55 项 golden 对拍）与
`metrology`（`vision_tests metrology`，4 个形状的 2D Metrology 对拍），
当前为 **10/10 全绿**。

---

## 5. 数值约定与验证依据

本工程严格保持 HALCON 的数值行为，不做“更精确”的替换：

- `photometric_stereo`：光照矩阵、SVD 伪逆、`albedo=||x||`、
  `Row=+x1/x2`、`Col=-x0/x2`、`|x2|/||x|| ≤ cos75°` 置零；五种高度积分。
  见 `3d_reconstruction/CIPShapeFrom.photometric_stereo.analysis.md`。
- `depth_from_focus`：highpass 为未归一化 Laplacian 绝对值，
  bandpass 为 `(|gx|+|gy|)/2`，3×3 滤波用 `BORDER_REFLECT_101`；
  `select_grayvalues_from_channels` 对越界索引截断到最后一层。
  见 `3d_reconstruction/CIPDFF.depth_from_focus.analysis.md`、
  `CIPDFF.select_grayvalues_from_channels.analysis.md`。
- `derivate_gauss` / `derivate_vector_field`：像素积分高斯导数核
  `g[n]=Phi((n+0.5)/σ)-Phi((n-0.5)/σ)`，最外侧 tap 吸收尾巴，
  double 累加、float 输出。
  见 `filter/derivate_gauss_derivate_vector_field.analysis.md`。
- 形态学：圆结构元按 `k=floor(2R)` 栅格化（k 偶数圆心在两像素之间，
  k=3 为 5 像素十字）；`erosion_circle` 用反射结构元（Minkowski
  subtraction），矩形与开闭内部腐蚀用 B 本身；开闭中间结果不裁剪。
  见 `morphology/region_morphology.analysis.md`、
  `region_morphology_vs_opencv_rl.md`。
- Region：`region_features` 的 64 个特征、`shape_trans` 的 9 种模式都按
  反编译逐行复刻。`inner_circle` 是整数直径二分 + 数字圆盘 Minkowski
  减法（不是连续距离场），260 个区域的 `(row,column,radius)` 与
  HALCON 20.11 逐值一致；`convex` 用 HConvexHull + HRLInterpol 槽填充，
  260 个区域逐 run 一致；`gen_rectangle2` 用角度归一 + 四角
  round-half-away + HRLInterpol 槽填充，408 组参数逐 run 一致。
  `region_features` 的 2368/2368 个值全部在 1e-6 内（含 convexity/
  rectangularity）；`select_shape` 的 226 组筛选（38 个区域，含空
  region、别名、and/or、整数特征 ceil/floor 与惰性 min>max）与 HALCON
  逐下标一致。`select_shape_proto` 的 7 个关系特征（covers/fits/
  overlaps_abs/overlaps_rel/distance_center/distance_contour/
  distance_dilate）在 18 个形状 ×7 个 pattern 上与 HALCON 的 882 个值
  和 210 组筛选逐值/逐下标一致；`connection`（4/8 连通）36 组、
   `union1` 7 组、`union2` 3 组逐 run 一致；随机 fuzz 的 2000 个区域
  （矩形并集/椭圆/噪声/8 连通游走/棋盘/斜台阶/环中岛/线段/缺口条带，
  含负坐标与 ±1200 大坐标）`contlength` CONT 2000/2000、外轮廓像素集
  COUT 2000/2000、`distance_contour` DIST 2021/2021 全部一致。见
  `doc/halcon_region_features_shape_trans.md` §7.8–§10。
  性能（本机 300 个大区域 / 11.1M 像素、Release x64、best-of-5 × 3 轮
  VISION/HALCON 交替；HALCON 20.11 标准版，`HALCON_SINGLE_THREAD=1`
  口径；机器负载会让单次结果波动 2–4×。完整表格见
  `HANDOVER.md` §2.3）：64 特征一次扫描约 0.26 s（HALCON 3.2 s，约 12×
  更快），小区域约 24.8 µs/区域（HALCON 31.4）；roundness/dist、连通拓扑、
  circularity、orientation 已改为 run 级/端点算法，`regionFeatures` 在
  一次调用内复用原语结果。`contlength` 已改为“按 8 连通分量分别填孔 +
  网格顶点计数”的 O(runs) 算法（与 HRLToCont/HContLength 逐值一致，
  含孔内孤岛）；2026-11-17 再改为**翻转流**（每游程 2 个状态翻转、
  段内批量计数）并跳过无孔情形的填孔，9.5 → **4.4 ms**（HALCON 6.4 ms，
  已反超）。`roundness`/`dist_mean` 按 `HRLContDist` 去掉 `hypot`
  并成段累加，10.4 µs（HALCON XL 12.9）；`convexity` 的凸包栅格化
  改流式逐行归并，7.1 µs（HALCON XL 5.6）；`genRectangle2` 同款改造后
  `rectangularity` 11.0–11.7 µs（HALCON XL 11.5，**追平**）。集合算子
  （300 区域）：connection 3.2 µs/区域（HALCON 2.0）、union1 **1.19**
  （HALCON 1.0，本轮乒乓缓冲按线程复用）、union2 2.9（HALCON 5.3，
  **本库更快**）；`difference`/`intersect` 删掉冗余 `normalize()`，
  `symm_difference` 改单遍按行 XOR（见 doc §10.4）。
  select_shape_proto 的 covers/fits 与 HALCON 同量级（67.9/44.6 µs vs
  49.6/39.9 µs），distance_dilate 用游程 Chebyshev 距离代替迭代膨胀
  （17.5 µs vs 11.5 µs）。
  新增算子（同一 300 区域基准）：intersection **2.2** µs/区域（HALCON 2.7）、
  difference **2.6**（HALCON 2.9）、symm_difference **6.2**（HALCON 5.4）、
  fill_up 9.2（HALCON 8.3，持平）、fill_up_shape(area) 9.5（HALCON 11.4，
  更快）、boundary inner 3.1（HALCON 6.0，**更快**）、outer 4.8（6.6，
  **更快**）、
  inner_filled 112（99.5）、skeleton 374（277，int32 偏移候选 +
  分支树判定）、inner_radius 495（451，腐蚀缓冲复用）、
  contlength 14.9（19.3，翻转流）、compactness 15.2（19.8）、
  roundness 10.4（12.8）、convexity 7.3（5.6，流式栅格化）、
  get_region_contour 21–26（HALCON XL 24–37，**更快**）、
  threshold 4 MP **3.66–3.72 ms**（HALCON XL 3.45–3.48，**1.06×**；
  在 `IPBRLThresh` 位图结构上再做翻转位提取 + `tzcnt` + 行缓冲）。
- `fill_up` / `fill_up_shape` / `boundary` / `skeleton` / `threshold` /
  `intersection` / `difference` / `symm_difference` / `complement`：
  300 区域 ×6926 组 HALCON 20.11 golden 全部一致
  （`tests/data/region_ops2_golden.txt`）。语义要点：`fill_up_shape`
  只接受 area/compactness/convexity/anisometry/phi/ra/rb/
  inner_radius/outer_radius，且 Min>Max 时返回原 region；`boundary`
  的 inner/outer 用 3×3 全结构元，inner_filled 取每个 8 连通分量的
  外轮廓；`threshold` 对整数图像先把 Min/Max 钳位并**向零截断**
  （byte[0.5,254.5]→[0,254]、[100.9,100.1]→[100,100]），real 用
  float 边界，多通道只看第 0 通道；集合运算的第二个输入是元组时
  先整体求并，`complement` 用 RL 头部补集标志参与 ~A∩B、~A\B 等分派。
- `gray_skeleton` / `junctions_skeleton` / `split_skeleton_lines` /
  `split_skeleton_region`：证据链与已知差异见
  [doc/SKELETON_OPS.md](doc/SKELETON_OPS.md)，速度对比见
  [doc/SKELETON_SPEED.md](doc/SKELETON_SPEED.md)（全图 `gray_skeleton`
  比 HALCON 快 17.3×，`junctions_skeleton` 快 1.4×，`skeleton` 慢 1.5×；
  `split_skeleton_*` 在 512²/1024² 持平或更快，单条长分支 region 快 1.9×）。
  `gray_skeleton` 在 22 张 HALCON 探针图上逐像素 0 差；`junctions_skeleton`
  的 256 项邻域表在 40 张随机骨架上 543 端点 / 1403 分叉点 0 FP/FN；
  `split_skeleton_*` 的直线（端点无序）与干净 L 形和 HALCON 一致，
  阶梯拐点允许 1 px 差异。
- `fit_line_contour_xld` / `fit_circle_contour_xld` /
  `fit_ellipse_contour_xld` / `fit_rectangle2_contour_xld`：证据链、
  算法和已知差异见 [doc/FIT_XLD.md](doc/FIT_XLD.md)。line 的
  regression/huber/tukey 与 HALCON **逐值一致**（含 MaxNumPoints /
  ClippingEndPoints）；circle 中心/半径/角度 ≤1e-9；ellipse ≤1e-7；
  rectangle ≤5e-6（受 XLD float 坐标精度限制）。
- `convert_image_type` / `crop_rectangle1` / `min_max_gray` / `gray_histo` /
  `region_to_bin`：HALCON 探针 golden 见 [doc/IMAGE_OPS.md](doc/IMAGE_OPS.md)。
  `convert_image_type` 整数→整数饱和、real→整数 round-half-away；
  `min_max_gray` 的 Percent 是两端各裁 `round(area*Percent/100)` 个像素；
  `gray_histo` byte 256 档、uint2 65536 档。
- 第二批形态/阈值与滤波/XLD 特征：
  [doc/MORPH_THRESHOLD_OPS.md](doc/MORPH_THRESHOLD_OPS.md)、
  [doc/FILTER_OPS2.md](doc/FILTER_OPS2.md)、
  [doc/XLD_FEATURES.md](doc/XLD_FEATURES.md)。`erosion1/dilation1/opening/
  closing/hit_or_miss`、三种阈值、`area_center_xld/length_xld/
  orientation_xld/smallest_rectangle2_xld/select_shape_xld` 有 HALCON
  探针 golden；`median_image`、`laplace` 逐值对齐；`diff_of_gauss`
  （幅度约小 1.43×）、`edges_image`、`points_foerstner` 为同族近似。
  速度对比见 [doc/BATCH2_SPEED.md](doc/BATCH2_SPEED.md)（单核绑定：
  18 个算子 0.10–3.21×；`median_image` circle 比 HALCON 快约 10×、
  square 0.80×；`laplace` 0.98×）。`median_image` 全掩膜/半径已对齐
  （circle r=1 十字、r≥2 `d²<=r²+r`；r=1/2 AVX2、r≥3 滑窗直方图；
  尺寸小于 `2r+1` 与 HALCON 一样抛异常），内核与掩膜证据见
  [doc/MEDIAN_AVX2.md](doc/MEDIAN_AVX2.md)。
- `get_region_contour` / `gen_contour_region_xld('center'/'border'/'border_holes')` /
  `gen_region_points/line/polygon` / `clip_region` / `clip_region_rel`：
  300 区域轮廓**逐点**一致（18 238 个轮廓点；center/border/border_holes
  各 300/300），2110 组生成/裁剪 golden
  全等（`tests/data/region_contour_golden.txt`）。要点：轮廓链沿
  8 连通分量外边界 crack 环顺时针、右侧前景像素去重；单像素退化链为
  两个相同点；XLD center 单像素为 `(col-0.5,row-0.5)`，border/border_holes 用 HCCFromCont 方向码 + HContourToBorder 偏移表；
  `gen_region_points` 取整是 `(int)(v+0.5)`（负数半值向 +∞），
  而 line/polygon 是 round-half-away；`clip_region_rel` 的 Top/Left
  加到 bbox 起点、Bottom/Right 从终点减。性能：clip_region
  3.2 µs/区域（HALCON 2.4）；get_region_contour **21–26 µs vs
  HALCON XL 28–37（已反超）**——64 项方向 LUT + east/west 整段走 +
  全分量共享输出 vector 并按 bbox 周长预分配；基准集 300 个
  形状与 HALCON 逐点哈希 301/301 全等。

每个结论在分析文档中都标注了证据等级（反编译 / 运行时探针 /
公开算子 Oracle / 回归 A/B）。新增算子时请沿用同一流程，不要凭经验
设默认值。

---

## 6. 输出格式

| 扩展名 | 格式 |
|---|---|
| `.psr1` / `.bin` | `"PSR1"` + `int32 W,H,C` + `float32` 数据（行优先，通道交错） |
| `.png` | 8 位预览；浮点图按 1%–99% 分位拉伸 |
| `.txt`（`--out-runs`） | 每行 `row cb ce`，region 游程闭区间 |

PSR1 与 `tools/halcon_ref`、参考工程的输出一致，可直接用脚本逐像素比较。

---

## 7. 扩展新算子

1. 先在反编译树 `rea/_work/halcon_decomp/final/source/hlib/<分类>/`
   定位实现，写 analysis 文档（RVA、数据结构、公式、验证方法）；
2. 在 `src/<分类>/` 增加 core 实现，并在 `src/CMakeLists.txt` 的
   `vision_core` 源文件列表里注册；
3. 在 `tests/` 增加命令行入口（在 `test_cli.h` 声明、`test_main.cpp`
   分发），复用 `vision_io.h` 的读图 / PSR1 输出；
4. 在 `run_examples.bat` 加示例，必要时在 CTest 注册自检；
5. 数值结果必须能与 HALCON 逐像素/逐点对拍，或在已知误差内。

---

## 8. 许可提示

- `photometric_stereo` 可选用 FFTW3f（GPL）。如需避免 GPL，
  配置时加 `-DVISION_USE_FFTW=OFF`，回退到 OpenCV 的 DCT/DFT
  （精度相同，Poisson 高度积分约慢 2 倍）。
