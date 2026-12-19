# HALCON 20.11 算子缺口清单
生成日期: 2026-12-18（数据快照以当前工作区为准）
## 0. 结论速览
- HALCON 20.11.1.0 Operator Reference 中共有 **2216** 个公开算子。
- `vision_ops` 当前注册 **454** 个；另有 **0** 个 HALCON 算子名在库内有 C++ 实现/入口但未注册（详见第 3 节）。因此库内至少有 **454** 个 HALCON 算子名有对应实现，仍缺 **1762** 个。
- 下面 15 个 2D/视觉应用相关类别（含 Legacy）共缺 **822** 个；纯运行库/图显/分类器/OCR/标定/3D 对象/文件等 12 个类别另有 **940** 个（本报告完整缺失清单见 `HALCON_OPS_GAP_ALL.tsv`）。
- 缺口最大的是 Filters、Transformations、Image、Matching、XLD、Tools、Regions。
- 计数口径：以 HALCON 算子页的类别/名字为准。“有实现”只表示库内有对应 C++ 函数或算子入口，不表示与 HALCON 逐位一致；近似/未闭环项见第 6 节。

## 1. 数据源与口径
- HALCON 算子全集：`D:\Program Files\MVTec\HALCON-20.11-Steady\doc\html\reference\operators\index_by_name.html`（2216 个唯一算子名，由每个算子页 `<h1>` 交叉核对）。
- 类别：每个算子页的 breadcrumb（如 `Filters / Arithmetic`），抽取为 `tools/halcon_ops_categories.tsv`。
- 注册表：`apps/ops/ops_registry.cpp` 的 `o.id` 列表（454 个）。
- 库内实现：`README.md` 第 2 节、对应源码头文件与 2026-12-18 缺口核对。`get_region_convex` 的凸包点辅助函数 `convexHullPoints` 已有，但未按该算子语义对拍/接入，未计入“已实现”。
- HALCON 20.11 没有名为 `convex` 的公开算子：`shape_trans('convex')` 是形状变换模式；`get_region_convex` 是独立算子，计入缺口。
- 计数按 HALCON 算子名，不按功能合并：例如多种 `create_*_shape_model` 变体各算一个。`get_metrology_object_result`/`_contour` 等独立接口也分别计数。
- 边界口径：像 `circularity`、`compactness`、`convexity` 等虽在 `region_features` 特征串/内部 helper 中有计算，但没有独立算子入口，仍按“未实现”列入缺失清单；反之，有独立 C++ API 的 `inner_circle`、`inner_rectangle1`、`elliptic_axis`、`adapt_shape_model_high_noise` 等计入“有实现”。

## 2. 各类别覆盖率
| HALCON 顶层类别 | 总数 | 库内有实现 | 未实现 |
|---|---:|---:|---:|
| Filters | 187 | 83 | 104 |
| Legacy | 183 | 3 | 180 |
| Graphics | 165 | 0 | 165 |
| Tuple | 154 | 0 | 154 |
| System | 131 | 0 | 131 |
| Image | 106 | 45 | 61 |
| Regions | 105 | 93 | 12 |
| Tools | 103 | 29 | 74 |
| Matching | 102 | 28 | 74 |
| Classification | 99 | 0 | 99 |
| XLD | 96 | 63 | 33 |
| OCR | 94 | 0 | 94 |
| Transformations | 92 | 26 | 66 |
| 3D Reconstruction | 65 | 3 | 62 |
| Calibration | 63 | 0 | 63 |
| Matrix | 57 | 0 | 57 |
| Inspection | 53 | 0 | 53 |
| Segmentation | 51 | 22 | 29 |
| 3D Object Model | 51 | 0 | 51 |
| File | 51 | 0 | 51 |
| Identification | 44 | 0 | 44 |
| Morphology | 41 | 39 | 2 |
| 3D Matching | 40 | 0 | 40 |
| 2D Metrology | 30 | 10 | 20 |
| Deep Learning | 19 | 0 | 19 |
| 1D Measuring | 18 | 10 | 8 |
| Object | 16 | 0 | 16 |
| **合计** | **2216** | **454** | **1762** |

## 3. 库内已有实现但未注册进 `vision_ops` 的 0 个
（无。库内已有实现均已接入 `vision_ops`/GUI。）

## 4. 2D/视觉应用相关类别的完整缺失清单
下面每行是 HALCON 类别（缺失数）及全部未实现算子名；排序按 HALCON 类别中的字母序。同一顶层类别内的顺序按子类别排序，不代表优先级。

### 4.1 Filters（缺 104 / 187）
**Color（11）**：`apply_color_trans_lut`、`cfa_to_rgb`、`clear_color_trans_lut`、`create_color_trans_lut`、`gen_principal_comp_trans`、`linear_trans_color`、`principal_comp`、`rgb1_to_gray`、`rgb3_to_gray`、`trans_from_rgb`、`trans_to_rgb`

**Edges（12）**：`close_edges`、`close_edges_length`、`edges_color`、`edges_color_sub_pix`、`frei_amp`、`frei_dir`、`info_edges`、`kirsch_dir`、`laplace_of_gauss`、`robinson_amp`、`robinson_dir`、`sobel_dir`

**Enhancement（3）**：`coherence_enhancing_diff`、`mean_curvature_flow`、`shock_filter`

**FFT（31）**：`convol_fft`、`convol_gabor`、`correlation_fft`、`deserialize_fft_optimization_data`、`energy_gabor`、`fft_generic`、`fft_image`、`fft_image_inv`、`gen_bandfilter`、`gen_bandpass`、`gen_derivative_filter`、`gen_filter_mask`、`gen_gabor`、`gen_gauss_filter`、`gen_highpass`、`gen_lowpass`、`gen_mean_filter`、`gen_sin_bandpass`、`gen_std_bandpass`、`optimize_fft_speed`、`optimize_rft_speed`、`phase_correlation_fft`、`phase_deg`、`phase_rad`、`power_byte`、`power_ln`、`power_real`、`read_fft_optimization_data`、`rft_generic`、`serialize_fft_optimization_data`、`write_fft_optimization_data`

**Geometric Transformations（2）**：`convert_map_type`、`map_image`

**Inpainting（6）**：`harmonic_interpolation`、`inpainting_aniso`、`inpainting_ced`、`inpainting_ct`、`inpainting_mcf`、`inpainting_texture`

**Lines（2）**：`lines_color`、`lines_facet`

**Match（3）**：`exhaustive_match`、`exhaustive_match_mg`、`gen_gauss_pyramid`

**Misc（4）**：`deviation_n`、`gray_inside`、`symmetry`、`topographic_sketch`

**Noise（5）**：`add_noise_distribution`、`add_noise_white`、`gauss_distribution`、`noise_distribution_mean`、`sp_distribution`

**Optical Flow（3）**：`optical_flow_mg`、`unwarp_image_vector_field`、`vector_field_length`

**Points（6）**：`corner_response`、`dots_image`、`points_harris`、`points_harris_binomial`、`points_lepetit`、`points_sojka`

**Scene Flow（2）**：`scene_flow_calib`、`scene_flow_uncalib`

**Smoothing（7）**：`anisotropic_diffusion`、`bilateral_filter`、`guided_filter`、`isotropic_diffusion`、`mean_n`、`median_weighted`、`rank_n`

**Texture Inspection（1）**：`texture_laws`

**Wiener Filter（6）**：`gen_psf_defocus`、`gen_psf_motion`、`simulate_defocus`、`simulate_motion`、`wiener_filter`、`wiener_filter_ni`


### 4.2 Image（缺 61 / 106）
**Access（4）**：`get_image_pointer1`、`get_image_pointer1_rect`、`get_image_pointer3`、`get_image_time`

**Acquisition（14）**：`close_framegrabber`、`get_framegrabber_callback`、`get_framegrabber_lut`、`get_framegrabber_param`、`grab_data`、`grab_data_async`、`grab_image`、`grab_image_async`、`grab_image_start`、`info_framegrabber`、`open_framegrabber`、`set_framegrabber_callback`、`set_framegrabber_lut`、`set_framegrabber_param`

**Channel（17）**：`access_channel`、`append_channel`、`channels_to_image`、`compose2`、`compose3`、`compose4`、`compose5`、`compose6`、`compose7`、`count_channels`、`decompose2`、`decompose3`、`decompose4`、`decompose5`、`decompose6`、`decompose7`、`image_to_channels`

**Creation（7）**：`gen_image1`、`gen_image1_extern`、`gen_image1_rect`、`gen_image3`、`gen_image3_extern`、`gen_image_interleaved`、`interleave_channels`

**Domain（5）**：`add_channels`、`change_domain`、`full_domain`、`get_domain`、`rectangle1_domain`

**Features（4）**：`fuzzy_entropy`、`fuzzy_perimeter`、`shape_histo_all`、`shape_histo_point`

**Format（5）**：`crop_domain_rel`、`crop_rectangle2`、`tile_channels`、`tile_images`、`tile_images_offset`

**Manipulation（1）**：`paint_xld`

**Type Conversion（4）**：`complex_to_real`、`real_to_complex`、`real_to_vector_field`、`vector_field_to_real`


### 4.3 Morphology（缺 2 / 41）
**Gray Values（1）**：`gen_disc_se`

**Region（1）**：`pruning`


### 4.4 Regions（缺 12 / 105）
**Creation（4）**：`gen_ellipse_sector`、`gen_random_region`、`gen_random_regions`、`gen_region_histo`

**Features（1）**：`get_region_thickness`

**Geometric Transformations（3）**：`polar_trans_region`、`polar_trans_region_inv`、`projective_trans_region`

**Transformations（4）**：`background_seg`、`closest_point_transform`、`merge_regions_line_scan`、`partition_dynamic`


### 4.5 Segmentation（缺 29 / 51）
**Classification（13）**：`add_samples_image_class_gmm`、`add_samples_image_class_knn`、`add_samples_image_class_mlp`、`add_samples_image_class_svm`、`class_2dim_sup`、`class_2dim_unsup`、`class_ndim_norm`、`classify_image_class_gmm`、`classify_image_class_knn`、`classify_image_class_lut`、`classify_image_class_mlp`、`classify_image_class_svm`、`learn_ndim_norm`

**Edges（3）**：`detect_edge_segments`、`nonmax_suppression_amp`、`nonmax_suppression_dir`

**Maximally Stable Extremal Regions（1）**：`segment_image_mser`

**Region Growing（5）**：`expand_gray`、`expand_gray_ref`、`regiongrowing`、`regiongrowing_mean`、`regiongrowing_n`

**Threshold（1）**：`zero_crossing_sub_pix`

**Topography（6）**：`critical_points_sub_pix`、`pouring`、`saddle_points_sub_pix`、`watersheds`、`watersheds_marker`、`watersheds_threshold`


### 4.6 XLD（缺 33 / 96）
**Access（1）**：`get_parallels_xld`

**Creation（6）**：`gen_contour_nurbs_xld`、`gen_contour_polygon_rounded_xld`、`gen_ellipse_contour_xld`、`gen_nurbs_interp`、`gen_parallels_xld`、`mod_parallels_xld`

**Features（3）**：`info_parallels_xld`、`local_max_contours_xld`、`max_parallels_xld`

**Geometric Transformations（1）**：`gen_parallel_contour_xld`

**Sets（8）**：`difference_closed_contours_xld`、`difference_closed_polygons_xld`、`intersection_closed_contours_xld`、`intersection_closed_polygons_xld`、`symm_difference_closed_contours_xld`、`symm_difference_closed_polygons_xld`、`union2_closed_contours_xld`、`union2_closed_polygons_xld`

**Transformations（14）**：`add_noise_white_contour_xld`、`combine_roads_xld`、`merge_cont_line_scan_xld`、`regress_contours_xld`、`segment_contour_attrib_xld`、`segment_contours_xld`、`shape_trans_xld`、`split_contours_xld`、`union_adjacent_contours_xld`、`union_cocircular_contours_xld`、`union_collinear_contours_ext_xld`、`union_collinear_contours_xld`、`union_cotangential_contours_xld`、`union_straight_contours_xld`


### 4.7 Matching（缺 74 / 102）
**Component-Based（23）**：`clear_component_model`、`clear_training_components`、`cluster_model_components`、`create_component_model`、`create_trained_component_model`、`deserialize_component_model`、`deserialize_training_components`、`find_component_model`、`gen_initial_components`、`get_component_model_params`、`get_component_model_tree`、`get_component_relations`、`get_found_component_model`、`get_training_components`、`inspect_clustered_components`、`modify_component_relations`、`read_component_model`、`read_training_components`、`serialize_component_model`、`serialize_training_components`、`train_model_components`、`write_component_model`、`write_training_components`

**Correlation-Based（7）**：`deserialize_ncc_model`、`determine_ncc_model_params`、`get_ncc_model_region`、`read_ncc_model`、`serialize_ncc_model`、`set_ncc_model_param`、`write_ncc_model`

**Deformable（16）**：`create_local_deformable_model`、`create_local_deformable_model_xld`、`create_planar_calib_deformable_model_xld`、`create_planar_uncalib_deformable_model_xld`、`deserialize_deformable_model`、`determine_deformable_model_params`、`find_local_deformable_model`、`get_deformable_model_contours`、`get_deformable_model_params`、`read_deformable_model`、`serialize_deformable_model`、`set_deformable_model_param`、`set_local_deformable_model_metric`、`set_planar_calib_deformable_model_metric`、`set_planar_uncalib_deformable_model_metric`、`write_deformable_model`

**Descriptor-Based（14）**：`clear_descriptor_model`、`create_calib_descriptor_model`、`create_uncalib_descriptor_model`、`deserialize_descriptor_model`、`find_calib_descriptor_model`、`find_uncalib_descriptor_model`、`get_descriptor_model_origin`、`get_descriptor_model_params`、`get_descriptor_model_points`、`get_descriptor_model_results`、`read_descriptor_model`、`serialize_descriptor_model`、`set_descriptor_model_origin`、`write_descriptor_model`

**Shape-Based（14）**：`create_aniso_shape_model_xld`、`create_scaled_shape_model_xld`、`create_shape_model_xld`、`deserialize_shape_model`、`determine_shape_model_params`、`get_shape_model_clutter`、`get_shape_model_contours`、`inspect_shape_model`、`read_shape_model`、`serialize_shape_model`、`set_shape_model_clutter`、`set_shape_model_metric`、`set_shape_model_param`、`write_shape_model`


### 4.8 1D Measuring（缺 8 / 18）
**1D Measuring（8）**：`deserialize_measure`、`gen_measure_arc`、`measure_projection`、`measure_thresh`、`read_measure`、`serialize_measure`、`translate_measure`、`write_measure`


### 4.9 2D Metrology（缺 20 / 30）
**2D Metrology（20）**：`align_metrology_model`、`clear_metrology_model`、`clear_metrology_object`、`copy_metrology_model`、`deserialize_metrology_model`、`get_metrology_model_param`、`get_metrology_object_fuzzy_param`、`get_metrology_object_indices`、`get_metrology_object_measures`、`get_metrology_object_model_contour`、`get_metrology_object_num_instances`、`get_metrology_object_param`、`read_metrology_model`、`reset_metrology_object_fuzzy_param`、`reset_metrology_object_param`、`serialize_metrology_model`、`set_metrology_model_param`、`set_metrology_object_fuzzy_param`、`set_metrology_object_param`、`write_metrology_model`


### 4.10 Transformations（缺 66 / 92）
**2D Transformations（7）**：`deserialize_hom_mat2d`、`hom_vector_to_proj_hom_mat2d`、`point_line_to_hom_mat2d`、`serialize_hom_mat2d`、`vector_field_to_hom_mat2d`、`vector_to_aniso`、`vector_to_proj_hom_mat2d_distortion`

**3D Transformations（19）**：`affine_trans_point_3d`、`deserialize_hom_mat3d`、`hom_mat3d_compose`、`hom_mat3d_determinant`、`hom_mat3d_identity`、`hom_mat3d_invert`、`hom_mat3d_rotate`、`hom_mat3d_rotate_local`、`hom_mat3d_scale`、`hom_mat3d_scale_local`、`hom_mat3d_to_pose`、`hom_mat3d_translate`、`hom_mat3d_translate_local`、`hom_mat3d_transpose`、`pose_to_hom_mat3d`、`projective_trans_hom_point_3d`、`projective_trans_point_3d`、`serialize_hom_mat3d`、`vector_to_hom_mat3d`

**Dual Quaternions（10）**：`deserialize_dual_quat`、`dual_quat_compose`、`dual_quat_conjugate`、`dual_quat_interpolate`、`dual_quat_normalize`、`dual_quat_to_hom_mat3d`、`dual_quat_to_screw`、`dual_quat_trans_line_3d`、`screw_to_dual_quat`、`serialize_dual_quat`

**Misc（2）**：`convert_point_3d_cart_to_spher`、`convert_point_3d_spher_to_cart`

**Poses（19）**：`convert_pose_type`、`create_pose`、`deserialize_pose`、`dual_quat_to_pose`、`get_circle_pose`、`get_pose_type`、`get_rectangle_pose`、`pose_average`、`pose_compose`、`pose_invert`、`pose_to_dual_quat`、`pose_to_quat`、`proj_hom_mat2d_to_pose`、`quat_to_pose`、`read_pose`、`serialize_pose`、`set_origin_pose`、`vector_to_pose`、`write_pose`

**Quaternions（9）**：`axis_angle_to_quat`、`deserialize_quat`、`quat_compose`、`quat_conjugate`、`quat_interpolate`、`quat_normalize`、`quat_rotate_point_3d`、`quat_to_hom_mat3d`、`serialize_quat`


### 4.11 3D Reconstruction（缺 62 / 65）
**Binocular Stereo（24）**：`binocular_disparity`、`binocular_disparity_mg`、`binocular_disparity_ms`、`binocular_distance`、`binocular_distance_mg`、`binocular_distance_ms`、`disparity_image_to_xyz`、`disparity_to_distance`、`disparity_to_point_3d`、`distance_to_disparity`、`essential_to_fundamental_matrix`、`gen_binocular_proj_rectification`、`gen_binocular_rectification_map`、`intersect_lines_of_sight`、`match_essential_matrix_ransac`、`match_fundamental_matrix_distortion_ransac`、`match_fundamental_matrix_ransac`、`match_rel_pose_ransac`、`reconst3d_from_fundamental_matrix`、`rel_pose_to_fundamental_matrix`、`vector_to_essential_matrix`、`vector_to_fundamental_matrix`、`vector_to_fundamental_matrix_distortion`、`vector_to_rel_pose`

**Multi-View Stereo（10）**：`clear_stereo_model`、`create_stereo_model`、`get_stereo_model_image_pairs`、`get_stereo_model_object`、`get_stereo_model_object_model_3d`、`get_stereo_model_param`、`reconstruct_points_stereo`、`reconstruct_surface_stereo`、`set_stereo_model_image_pairs`、`set_stereo_model_param`

**Photometric Stereo（11）**：`estimate_al_am`、`estimate_sl_al_lr`、`estimate_sl_al_zc`、`estimate_tilt_lr`、`estimate_tilt_zc`、`reconstruct_height_field_from_gradient`、`sfs_mod_lr`、`sfs_orig_lr`、`sfs_pentland`、`shade_height_field`、`uncalibrated_photometric_stereo`

**Sheet of Light（17）**：`apply_sheet_of_light_calibration`、`calibrate_sheet_of_light`、`clear_sheet_of_light_model`、`create_sheet_of_light_calib_object`、`create_sheet_of_light_model`、`deserialize_sheet_of_light_model`、`get_sheet_of_light_param`、`get_sheet_of_light_result`、`get_sheet_of_light_result_object_model_3d`、`measure_profile_sheet_of_light`、`query_sheet_of_light_params`、`read_sheet_of_light_model`、`reset_sheet_of_light_model`、`serialize_sheet_of_light_model`、`set_profile_sheet_of_light`、`set_sheet_of_light_param`、`write_sheet_of_light_model`


### 4.12 Tools（缺 74 / 103）
**Background Estimator（7）**：`close_bg_esti`、`create_bg_esti`、`get_bg_esti_params`、`give_bg_esti`、`run_bg_esti`、`set_bg_esti_params`、`update_bg_esti`

**Function（25）**：`abs_funct_1d`、`compose_funct_1d`、`create_funct_1d_array`、`create_funct_1d_pairs`、`derivate_funct_1d`、`distance_funct_1d`、`funct_1d_to_pairs`、`get_pair_funct_1d`、`get_y_value_funct_1d`、`integrate_funct_1d`、`invert_funct_1d`、`local_min_max_funct_1d`、`match_funct_1d_trans`、`negate_funct_1d`、`num_points_funct_1d`、`read_funct_1d`、`sample_funct_1d`、`scale_y_funct_1d`、`smooth_funct_1d_gauss`、`smooth_funct_1d_mean`、`transform_funct_1d`、`write_funct_1d`、`x_range_funct_1d`、`y_range_funct_1d`、`zero_crossings_funct_1d`

**Geometry（15）**：`apply_distance_transform_xld`、`clear_distance_transform_xld`、`create_distance_transform_xld`、`deserialize_distance_transform_xld`、`distance_cc`、`distance_cc_min`、`distance_cc_min_points`、`distance_contours_xld`、`get_distance_transform_xld_contour`、`get_distance_transform_xld_param`、`intersection_contours_xld`、`read_distance_transform_xld`、`serialize_distance_transform_xld`、`set_distance_transform_xld_param`、`write_distance_transform_xld`

**Grid Rectification（5）**：`connect_grid_points`、`create_rectification_grid`、`find_rectification_grid`、`gen_arbitrary_distortion_map`、`gen_grid_rectification_map`

**Hough（7）**：`hough_circle_trans`、`hough_circles`、`hough_line_trans`、`hough_line_trans_dir`、`hough_lines`、`hough_lines_dir`、`select_matching_lines`

**Interpolation（5）**：`clear_scattered_data_interpolator`、`create_scattered_data_interpolator`、`interpolate_scattered_data`、`interpolate_scattered_data_image`、`interpolate_scattered_data_points_to_image`

**Mosaicking（10）**：`adjust_mosaic_images`、`bundle_adjust_mosaic`、`gen_bundle_adjusted_mosaic`、`gen_cube_map_mosaic`、`gen_projective_mosaic`、`gen_spherical_mosaic`、`proj_match_points_distortion_ransac`、`proj_match_points_distortion_ransac_guided`、`proj_match_points_ransac`、`proj_match_points_ransac_guided`


### 4.13 Inspection（缺 53 / 53）
**Bead Inspection（5）**：`apply_bead_inspection_model`、`clear_bead_inspection_model`、`create_bead_inspection_model`、`get_bead_inspection_param`、`set_bead_inspection_param`

**OCV（8）**：`close_ocv`、`create_ocv_proj`、`deserialize_ocv`、`do_ocv_simple`、`read_ocv`、`serialize_ocv`、`traind_ocv_proj`、`write_ocv`

**Structured Light（11）**：`clear_structured_light_model`、`create_structured_light_model`、`decode_structured_light_pattern`、`deserialize_structured_light_model`、`gen_structured_light_pattern`、`get_structured_light_model_param`、`get_structured_light_object`、`read_structured_light_model`、`serialize_structured_light_model`、`set_structured_light_model_param`、`write_structured_light_model`

**Texture Inspection（15）**：`add_texture_inspection_model_image`、`apply_texture_inspection_model`、`clear_texture_inspection_model`、`clear_texture_inspection_result`、`create_texture_inspection_model`、`deserialize_texture_inspection_model`、`get_texture_inspection_model_image`、`get_texture_inspection_model_param`、`get_texture_inspection_result_object`、`read_texture_inspection_model`、`remove_texture_inspection_model_image`、`serialize_texture_inspection_model`、`set_texture_inspection_model_param`、`train_texture_inspection_model`、`write_texture_inspection_model`

**Variation Model（14）**：`clear_train_data_variation_model`、`clear_variation_model`、`compare_ext_variation_model`、`compare_variation_model`、`create_variation_model`、`deserialize_variation_model`、`get_thresh_images_variation_model`、`get_variation_model`、`prepare_direct_variation_model`、`prepare_variation_model`、`read_variation_model`、`serialize_variation_model`、`train_variation_model`、`write_variation_model`


### 4.14 Identification（缺 44 / 44）
**Bar Code（15）**：`clear_bar_code_model`、`create_bar_code_model`、`decode_bar_code_rectangle2`、`deserialize_bar_code_model`、`find_bar_code`、`get_bar_code_object`、`get_bar_code_param`、`get_bar_code_param_specific`、`get_bar_code_result`、`query_bar_code_params`、`read_bar_code_model`、`serialize_bar_code_model`、`set_bar_code_param`、`set_bar_code_param_specific`、`write_bar_code_model`

**Data Code（12）**：`clear_data_code_2d_model`、`create_data_code_2d_model`、`deserialize_data_code_2d_model`、`find_data_code_2d`、`get_data_code_2d_objects`、`get_data_code_2d_param`、`get_data_code_2d_results`、`query_data_code_2d_params`、`read_data_code_2d_model`、`serialize_data_code_2d_model`、`set_data_code_2d_param`、`write_data_code_2d_model`

**Sample-Based（17）**：`add_sample_identifier_preparation_data`、`add_sample_identifier_training_data`、`apply_sample_identifier`、`clear_sample_identifier`、`create_sample_identifier`、`deserialize_sample_identifier`、`get_sample_identifier_object_info`、`get_sample_identifier_param`、`prepare_sample_identifier`、`read_sample_identifier`、`remove_sample_identifier_preparation_data`、`remove_sample_identifier_training_data`、`serialize_sample_identifier`、`set_sample_identifier_object_info`、`set_sample_identifier_param`、`train_sample_identifier`、`write_sample_identifier`


### 4.15 Legacy（缺 180 / 183）
**2D Metrology（2）**：`copy_metrology_object`、`transform_metrology_object`

**Classification（16）**：`clear_sampset`、`close_class_box`、`create_class_box`、`descript_class_box`、`deserialize_class_box`、`enquire_class_box`、`enquire_reject_class_box`、`get_class_box_param`、`learn_class_box`、`learn_sampset_box`、`read_class_box`、`read_sampset`、`serialize_class_box`、`set_class_box_param`、`test_sampset_box`、`write_class_box`

**DL Classification（13）**：`apply_dl_classifier`、`clear_dl_classifier`、`clear_dl_classifier_result`、`clear_dl_classifier_train_result`、`deserialize_dl_classifier`、`get_dl_classifier_param`、`get_dl_classifier_result`、`get_dl_classifier_train_result`、`read_dl_classifier`、`serialize_dl_classifier`、`set_dl_classifier_param`、`train_dl_classifier_batch`、`write_dl_classifier`

**Filters（2）**：`gauss_image`、`polar_trans_image`

**Graphics（31）**：`clear_rectangle`、`disp_distribution`、`disp_lut`、`get_comprise`、`get_fix`、`get_fixed_lut`、`get_insert`、`get_line_approx`、`get_lut_style`、`get_pixel`、`get_tshape`、`gnuplot_close`、`gnuplot_open_file`、`gnuplot_open_pipe`、`gnuplot_plot_ctrl`、`gnuplot_plot_funct_1d`、`gnuplot_plot_image`、`move_rectangle`、`open_textwindow`、`query_insert`、`query_tshape`、`set_comprise`、`set_fix`、`set_fixed_lut`、`set_insert`、`set_line_approx`、`set_lut_style`、`set_pixel`、`set_tshape`、`slide_image`、`write_lut`

**Matching（17）**：`adapt_template`、`best_match`、`best_match_mg`、`best_match_pre_mg`、`best_match_rot`、`best_match_rot_mg`、`clear_template`、`create_template`、`create_template_rot`、`deserialize_template`、`fast_match`、`fast_match_mg`、`read_template`、`serialize_template`、`set_offset_template`、`set_reference_template`、`write_template`

**Morphology（21）**：`closing_golay`、`dilation_golay`、`dilation_seq`、`erosion_golay`、`erosion_seq`、`fitting`、`gen_struct_elements`、`golay_elements`、`hit_or_miss_golay`、`hit_or_miss_seq`、`morph_hat`、`morph_skeleton`、`morph_skiz`、`opening_golay`、`opening_seg`、`thickening`、`thickening_golay`、`thickening_seq`、`thinning`、`thinning_golay`、`thinning_seq`

**OCR（15）**：`close_ocr`、`create_ocr_class_box`、`create_text_model`、`deserialize_ocr`、`do_ocr_multi`、`do_ocr_single`、`info_ocr_class_box`、`ocr_change_char`、`ocr_get_features`、`read_ocr`、`serialize_ocr`、`testd_ocr_class_box`、`traind_ocr_class_box`、`trainf_ocr_class_box`、`write_ocr`

**Regions（1）**：`hamming_change_region`

**Segmentation（3）**：`class_ndim_box`、`expand_line`、`learn_ndim_box`

**Tools（58）**：`approx_chain`、`approx_chain_simple`、`clear_all_bar_code_models`、`clear_all_barriers`、`clear_all_calib_data`、`clear_all_camera_setup_models`、`clear_all_class_gmm`、`clear_all_class_knn`、`clear_all_class_lut`、`clear_all_class_mlp`、`clear_all_class_svm`、`clear_all_class_train_data`、`clear_all_color_trans_luts`、`clear_all_component_models`、`clear_all_conditions`、`clear_all_data_code_2d_models`、`clear_all_deformable_models`、`clear_all_descriptor_models`、`clear_all_events`、`clear_all_lexica`、`clear_all_matrices`、`clear_all_metrology_models`、`clear_all_mutexes`、`clear_all_ncc_models`、`clear_all_object_model_3d`、`clear_all_ocr_class_knn`、`clear_all_ocr_class_mlp`、`clear_all_ocr_class_svm`、`clear_all_sample_identifiers`、`clear_all_scattered_data_interpolators`、`clear_all_serialized_items`、`clear_all_shape_model_3d`、`clear_all_shape_models`、`clear_all_sheet_of_light_models`、`clear_all_stereo_models`、`clear_all_surface_matching_results`、`clear_all_surface_models`、`clear_all_templates`、`clear_all_text_models`、`clear_all_text_results`、`clear_all_training_components`、`clear_all_variation_models`、`close_all_bg_esti`、`close_all_class_box`、`close_all_files`、`close_all_framegrabbers`、`close_all_measures`、`close_all_ocrs`、`close_all_ocvs`、`close_all_serials`、`close_all_sockets`、`filter_kalman`、`intersection_ll`、`partition_lines`、`read_kalman`、`select_lines`、`select_lines_longest`、`update_kalman`

**XLD（1）**：`union_straight_contours_histo_xld`

## 5. 未展开的其它类别
这些类别属于运行库、图显、分类器、OCR、标定、3D 对象/匹配、文件等，当前项目未把它们作为 2D 算子目标；完整名单仍在 TSV 中。

| HALCON 顶层类别 | 未实现数 |
|---|---:|
| Graphics | 165 |
| Tuple | 154 |
| System | 131 |
| Classification | 99 |
| OCR | 94 |
| Calibration | 63 |
| Matrix | 57 |
| 3D Object Model | 51 |
| File | 51 |
| 3D Matching | 40 |
| Deep Learning | 19 |
| Object | 16 |

## 6. 已注册但已知未完全复刻 / 近似的部分
以下不是“完全没实现”，但按“与 HALCON 逐位一致”的标准仍有缺口（与上一轮回答一致，细节见对应文档）：

- `edges_sub_pix`：BLOB sobel 的链分组未闭环；plain sobel 的 facet 精确路径（20 链/68 点）未复刻；其余 Filter 的边界/顺序也有差异。
- `lines_gauss`：模型表修正/部分连接点规则未闭环；XLD 输出顺序未完全复刻。
- `smooth_image('deriche2')`：边界 2 px 内近似。
- `zoom_image_factor`：非二进制比例（如 1.7/1.3）的定点权重有 ±1 gray 差异；二进制比例逐像素。
- `diff_of_gauss`：幅度约为 HALCON 的 1/1.43。
- `edges_image`：幅值/方向近似，`sobel_fast` 当前按普通 sobel 处理。
- `points_foerstner`：像素级简化，`SigmaPoints`/`ThreshInhom`/`EliminateDoublets` 未使用。
- `auto_threshold`：峰合并规则简化。
- `hit_or_miss`：`Row`/`Column` 参考点语义按探针拟合，极端结构元组合未穷举。
- `select_shape_xld`：仅支持 8 个特征，其余特征抛异常；XLD 拟合有 ~1e-6–5e-6 浮点差、`voss`/`focpoints` 只是别名、开口矩形有边界差异。
- `select_contours_xld('maximum_extent')` 未复刻；`split_contours_xld` 未实现。
- `connection` 的 `max_connection` 参数未实现；`sort_region` 的并列键顺序、`expand_region('region')`、`interjacent('mixed')`、`select_shape_std('rectangle2')` 语义未完全复刻。
- `region_features` 的 `neighborhood=4` 口径缺失；`select_shape` 的 CLI 枚举只列了 12 个特征（库内 `region_features` 支持更多）。
- 2D Metrology：`get_metrology_object_measures`、`get_metrology_object_model_contour`、`align_metrology_model` 和模型序列化未实现；世界坐标/相机参数（`camera_param`/`plane_pose`）未实现；部分参数已解析但未生效。
- 其它已知缺口见 `HANDOVER.md`、`doc/todo.md` 与各专题文档。

## 7. 备注
- `gen_region_polygon_filled` 已实现且已注册，不在缺口清单中（避免沿用旧交接文档的过时描述）。
- `inner_circle`、`inner_rectangle1`、`elliptic_axis` 等在本库中更多是几何参数辅助函数/`shape_trans` 模式；2026-12-18 的注册批次已把它们接入 `vision_ops`，但底层仍是参数/结果级实现。
- `thinning` 不是 `skeleton` 的内部算法：HALCON 20.11 的 `thinning` 需要 StructureElement1/2、Row/Column、Iterations；库内只有 `skeleton` 使用的 IPThinning，因此 `thinning` 仍计入未实现。
- 库内已有实现（148 个 HALCON 算子名）已全部接入 `vision_ops`/GUI；下一步集中实现完全未实现的 2D 核心缺口，优先 Filters/Image/Transformations 与 Tools 几何函数。

## 附录 A：已注册的 454 个算子
`gauss_filter`、`convol_image`、`trimmed_mean`、`info_smooth`、`histo_to_thresh`、`bin_threshold`、`histo_2dim`、`read_gray_se`、`char_threshold`、`rank_image`、`dual_rank`、`monotony`、`median_separate`、`eliminate_min_max`、`gray_tophat`、`gray_bothat`、`midrange_image`、`gray_range_rect`、`smooth_image`、`sobel_amp`、`derivate_gauss`、`edges_sub_pix`、`lines_gauss`、`threshold_sub_pix`、`local_max_sub_pix`、`local_min_sub_pix`、`threshold`、`connection`、`select_shape`、`shape_trans`、`fill_up`、`boundary`、`skeleton`、`gray_skeleton`、`median_image`、`laplace`、`diff_of_gauss`、`edges_image`、`points_foerstner`、`junctions_skeleton`、`split_skeleton_lines`、`split_skeleton_region`、`distance_transform`、`estimate_noise`、`intensity`、`region_features`、`min_max_gray`、`gray_histo`、`fit_line_contour_xld`、`fit_circle_contour_xld`、`fit_ellipse_contour_xld`、`fit_rectangle2_contour_xld`、`area_center_xld`、`length_xld`、`orientation_xld`、`smallest_rectangle2_xld`、`select_shape_xld`、`convert_image_type`、`crop_rectangle1`、`zoom_image_factor`、`crop_domain`、`expand_domain_gray`、`paint_gray`、`overpaint_gray`、`reduce_domain`、`mean_image`、`gen_rectangle1`、`gen_rectangle2`、`gen_circle`、`gen_circle_sector`、`select_region_spatial`、`spatial_relation`、`find_neighbors`、`gen_region_hline`、`gen_region_points`、`gen_region_polygon`、`gen_region_polygon_filled`、`region_to_bin`、`erosion1`、`dilation1`、`erosion2`、`dilation2`、`minkowski_add1`、`minkowski_sub1`、`minkowski_add2`、`minkowski_sub2`、`opening`、`top_hat`、`bottom_hat`、`closing`、`hit_or_miss`、`fast_threshold`、`hysteresis_threshold`、`auto_threshold`、`dilation_circle`、`opening_circle`、`closing_circle`、`gray_opening`、`gray_closing`、`gray_opening_rect`、`gray_erosion_rect`、`dyn_threshold`、`binary_threshold`、`smallest_rectangle1`、`smallest_rectangle2`、`smallest_circle`、`area_center`、`create_metrology_model`、`set_metrology_model_image_size`、`add_metrology_object_circle_measure`、`add_metrology_object_ellipse_measure`、`add_metrology_object_line_measure`、`add_metrology_object_rectangle2_measure`、`add_metrology_object_generic`、`apply_metrology_model`、`get_metrology_object_result`、`get_metrology_object_result_contour`、`gen_measure_rectangle2`、`measure_pos`、`measure_pairs`、`set_fuzzy_measure`、`set_fuzzy_measure_norm_pair`、`reset_fuzzy_measure`、`fuzzy_measure_pos`、`fuzzy_measure_pairs`、`fuzzy_measure_pairing`、`close_measure`、`binomial_filter`、`gray_dilation_rect`、`gray_closing_rect`、`gray_erosion_shape`、`gray_dilation_shape`、`gray_opening_shape`、`gray_closing_shape`、`gray_erosion`、`gray_dilation`、`erosion_circle`、`erosion_rectangle1`、`dilation_rectangle1`、`opening_rectangle1`、`closing_rectangle1`、`clip_region`、`distance_rr_min_dil`、`distance_rr_min`、`get_region_chain`、`get_region_polygon`、`clip_region_rel`、`fill_up_shape`、`partition_rectangle`、`rank_region`、`elliptic_axis`、`inner_circle`、`inner_rectangle1`、`select_shape_std`、`gen_ellipse`、`gen_region_line`、`get_region_contour`、`gen_contour_region_xld`、`gen_contours_skeleton_xld`、`select_contours_xld`、`smooth_contours_xld`、`gen_polygons_xld`、`union1`、`sort_region`、`expand_region`、`interjacent`、`create_shape_model`、`create_scaled_shape_model`、`create_aniso_shape_model`、`adapt_shape_model_high_noise`、`find_shape_model`、`find_scaled_shape_model`、`find_aniso_shape_model`、`create_ncc_model`、`find_ncc_model`、`create_planar_uncalib_deformable_model`、`create_planar_calib_deformable_model`、`find_planar_uncalib_deformable_model`、`find_planar_calib_deformable_model`、`union2`、`intersection`、`difference`、`symm_difference`、`complement`、`select_shape_proto`、`depth_from_focus`、`select_grayvalues_from_channels`、`photometric_stereo`、`derivate_vector_field`、`bit_and`、`bit_or`、`bit_xor`、`bit_not`、`bit_lshift`、`bit_rshift`、`bit_mask`、`bit_slice`、`abs_image`、`invert_image`、`sqrt_image`、`min_image`、`max_image`、`exp_image`、`log_image`、`pow_image`、`sin_image`、`cos_image`、`tan_image`、`asin_image`、`acos_image`、`atan_image`、`atan2_image`、`add_image`、`sub_image`、`mult_image`、`div_image`、`abs_diff_image`、`scale_image`、`gamma_image`、`scale_image_max`、`equ_histo_image`、`emphasize`、`illuminate`、`mirror_image`、`prewitt_amp`、`kirsch_amp`、`roberts`、`copy_image`、`get_image_size`、`get_image_type`、`gen_image_const`、`gen_image_proto`、`gen_image_gray_ramp`、`change_format`、`crop_part`、`get_grayval`、`set_grayval`、`region_to_label`、`gen_empty_region`、`gen_checker_region`、`gen_grid_region`、`gen_region_runs`、`label_to_region`、`get_region_points`、`get_region_runs`、`get_region_convex`、`gen_region_contour_xld`、`gen_region_polygon_xld`、`get_contour_xld`、`get_polygon_xld`、`get_lines_xld`、`contour_point_num_xld`、`test_closed_xld`、`smallest_rectangle1_xld`、`area_center_points_xld`、`circularity_xld`、`compactness_xld`、`gen_circle_contour_xld`、`gen_contour_polygon_xld`、`gen_cross_contour_xld`、`gen_rectangle2_contour_xld`、`query_contour_attribs_xld`、`query_contour_global_attribs_xld`、`get_contour_attrib_xld`、`get_contour_global_attrib_xld`、`elliptic_axis_points_xld`、`orientation_points_xld`、`eccentricity_points_xld`、`elliptic_axis_xld`、`eccentricity_xld`、`height_width_ratio_xld`、`convexity_xld`、`smallest_circle_xld`、`diameter_xld`、`test_self_intersection_xld`、`get_shape_model_origin`、`set_shape_model_origin`、`get_shape_model_params`、`clear_shape_model`、`get_ncc_model_origin`、`set_ncc_model_origin`、`get_ncc_model_params`、`clear_ncc_model`、`get_deformable_model_origin`、`set_deformable_model_origin`、`clear_deformable_model`、`paint_region`、`overpaint_region`、`area_holes`、`circularity`、`compactness`、`connect_and_holes`、`contlength`、`convexity`、`eccentricity`、`euler_number`、`height_width_ratio`、`moments_region_2nd`、`moments_region_2nd_invar`、`moments_region_2nd_rel_invar`、`moments_region_3rd`、`moments_region_3rd_invar`、`moments_region_central`、`moments_region_central_invar`、`orientation_region`、`rectangularity`、`roundness`、`hom_mat2d_identity`、`hom_mat3d_project`、`hom_mat2d_translate`、`hom_mat2d_translate_local`、`hom_mat2d_rotate`、`hom_mat2d_rotate_local`、`hom_mat2d_scale`、`hom_mat2d_scale_local`、`hom_mat2d_slant`、`hom_mat2d_slant_local`、`hom_mat2d_reflect`、`hom_mat2d_reflect_local`、`hom_mat2d_compose`、`hom_mat2d_invert`、`hom_mat2d_transpose`、`hom_mat2d_determinant`、`hom_mat2d_to_affine_par`、`affine_trans_point_2d`、`affine_trans_pixel`、`angle_lx`、`angle_ll`、`line_orientation`、`line_position`、`distance_pp`、`distance_pl`、`distance_ps`、`distance_ss`、`distance_sl`、`projection_pl`、`intersection_lines`、`intersection_segments`、`intersection_segment_line`、`get_points_ellipse`、`gray_histo_abs`、`gray_histo_range`、`gray_projections`、`area_center_gray`、`elliptic_axis_gray`、`entropy_gray`、`moments_gray_plane`、`plane_deviation`、`gen_image_surface_first_order`、`gen_image_surface_second_order`、`region_to_mean`、`median_rect`、`rank_rect`、`sigma_image`、`mean_sp`、`eliminate_sp`、`distance_pr`、`distance_lr`、`distance_sr`、`distance_pc`、`distance_lc`、`distance_sc`、`moments_xld`、`moments_points_xld`、`test_xld_point`、`select_xld_point`、`get_region_index`、`select_region_point`、`runlength_distribution`、`runlength_features`、`diameter_region`、`local_max`、`local_threshold`、`dual_threshold`、`check_difference`、`local_min`、`plateaus`、`plateaus_center`、`lowlands`、`lowlands_center`、`zero_crossing`、`affine_trans_contour_xld`、`affine_trans_polygon_xld`、`projective_trans_contour_xld`、`close_contours_xld`、`clip_end_points_contours_xld`、`find_shape_models`、`find_scaled_shape_models`、`find_aniso_shape_models`、`find_ncc_models`、`highpass_image`、`deviation_image`、`entropy_image`、`lut_trans`、`intersection_line_circle`、`intersection_segment_circle`、`intersection_circles`、`area_intersection_rectangle2`、`get_grayval_interpolated`、`get_grayval_contour_xld`、`var_threshold`、`prewitt_dir`、`fit_surface_first_order`、`fit_surface_second_order`、`intersection_line_contour_xld`、`intersection_segment_contour_xld`、`intersection_circle_contour_xld`、`gray_features`、`select_gray`、`gen_cooc_matrix`、`cooc_feature_image`、`cooc_feature_matrix`、`get_contour_angle_xld`、`get_regress_params_xld`、`dist_rectangle2_contour_points_xld`、`moments_any_xld`、`moments_any_points_xld`、`vector_angle_to_rigid`、`vector_to_rigid`、`vector_to_similarity`、`vector_to_hom_mat2d`、`vector_to_proj_hom_mat2d`、`projective_trans_point_2d`、`projective_trans_pixel`、`fill_interlace`、`bandpass_image`、`zoom_image_size`、`rotate_image`、`affine_trans_image`、`affine_trans_image_size`、`rectangularity_xld`、`dist_ellipse_contour_points_xld`、`dist_ellipse_contour_xld`、`sort_contours_xld`、`clip_contours_xld`、`projective_trans_image`、`projective_trans_image_size`、`polar_trans_image_ext`、`polar_trans_image_inv`、`crop_contours_xld`、`polar_trans_contour_xld`、`polar_trans_contour_xld_inv`、`mirror_region`、`move_region`、`transpose_region`、`zoom_region`、`remove_noise_region`、`test_region_point`、`eliminate_runs`、`affine_trans_region`、`test_equal_region`、`test_subset_region`、`hamming_distance`、`hamming_distance_norm`

## 附录 B：本报告的原始数据
- `HALCON_OPS_GAP_ALL.tsv`：全部 1762 个未实现算子（`top_category\tcategory\toperator`）。
- 生成脚本与 HALCON 类别表在工作区 `tools/`（`tools/gen_gap_report.py`、`tools/halcon_ops_categories.tsv`，仅本地）。
- 未实现算子总数：1762；HALCON 总数：2216；库内已实现 HALCON 算子名：454。
