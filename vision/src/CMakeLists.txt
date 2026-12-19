# vision_core：HALCON 算子复刻的视觉库。
#
# 目录按 HALCON 分类组织，但编译成同一个静态库：
#   common/             公共 I/O（读图、PSR1、PNG 预览）
#   3d_reconstruction/  photometric_stereo / depth_from_focus
#   filter/             derivate_gauss / derivate_vector_field
#   morphology/         region 形态学 + thinning + region 辅助层
#   region/             region 几何原语 + shape_trans / region_features
add_library(vision_core STATIC
    core/hv_types.cpp
    core/buffer_pool.cpp
    common/vision_io.cpp
    common/hom_mat2d.cpp
    common/geometry.cpp
    common/vector_transforms.cpp
    common/projective_transforms.cpp
    3d_reconstruction/ps_core.cpp
    3d_reconstruction/dff_core.cpp
    filter/deriv_core.cpp
    filter/binomial_filter.cpp
    filter/gauss_filter.cpp
    filter/smooth_image.cpp
    filter/zoom_image.cpp
    filter/mean_image.cpp
    filter/edges_sub_pix.cpp
    filter/facet_chain.cpp
    filter/edge_mask_quantized.cpp
    filter/lines_gauss.cpp
    filter/line_model_tables.cpp
    filter/sobel_amp.cpp
    filter/gray_skeleton.cpp
    filter/image_ops.cpp
    filter/image_stat_filters.cpp
    filter/image_interpolation.cpp
    filter/fit_surface.cpp
    filter/gray_region_features.cpp
    filter/cooc.cpp
    filter/simple_filter_ops.cpp
    filter/image_rotate.cpp
    filter/affine_image.cpp
    filter/projective_image.cpp
    filter/polar_image.cpp
    filter/image_bitwise.cpp
    filter/image_arithmetic.cpp
    filter/image_enhancement.cpp
    filter/fixed_edge_filters.cpp
    filter/image_filters2.cpp
    filter/smoothing_ops.cpp
    morphology/regionMorphology.cpp
    morphology/morph_core.cpp
    morphology/region_bridge.cpp
    morphology/gray_morphology.cpp
    region/region_primitives.cpp
    region/region_creation.cpp
    region/xld_access.cpp
    region/xld_creation.cpp
    region/xld_shape_features.cpp
    region/region_ops.cpp
    region/fill_up.cpp
    region/boundary.cpp
    region/contour.cpp
    region/contour_skeleton.cpp
    region/threshold_sub_pix.cpp
    region/local_extrema.cpp
    region/skeleton.cpp
    region/skeleton_ops.cpp
    region/fit_xld.cpp
    region/region_morph_ops.cpp
    region/threshold_ops2.cpp
    region/threshold.cpp
    region/distance_transform.cpp
    region/dyn_threshold.cpp
    region/binary_threshold.cpp
    region/domain_ops.cpp
    region/shape_trans.cpp
    region/intensity.cpp
    region/partition.cpp
    region/select_shape_std.cpp
    region/sort_region.cpp
    region/rank_region.cpp
    region/expand_region.cpp
    region/interjacent.cpp
    region/select_contours_xld.cpp
    region/xld_features.cpp
    region/region_features.cpp
    region/region_contour_distance.cpp
    region/segmentation_ops.cpp
    region/var_threshold.cpp
    region/contour_intersections.cpp
    region/xld_more_features.cpp
    region/xld_moments_any.cpp
    region/xld_transform_ops.cpp
    region/xld_crop.cpp
    region/xld_access.cpp
    region/region_transforms_ops.cpp
    region/region_more_ops.cpp
    region/region_polygon.cpp
    region/region_neighbors.cpp
    region/region_spatial.cpp
    region/region_sector.cpp
    region/region_chain.cpp
    region/region_distance.cpp
    region/histo_2dim.cpp
    region/polar_contour.cpp
    common/hom_mat3d_project.cpp
    filter/convol_image.cpp
    filter/gray_range.cpp
    filter/midrange_image.cpp
    filter/trimmed_mean.cpp
    filter/eliminate_min_max.cpp
    filter/median_separate.cpp
    filter/rank_image.cpp
    filter/info_smooth.cpp
    filter/dual_rank.cpp
    filter/monotony.cpp
    filter/image_paint.cpp
    filter/frequency_filters.cpp
    morphology/gray_se_io.cpp
    region/select_shape.cpp
    region/select_shape_proto.cpp
    metrology/metrology.cpp)

target_include_directories(vision_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/core
    ${CMAKE_CURRENT_SOURCE_DIR}/common
    ${CMAKE_CURRENT_SOURCE_DIR}/3d_reconstruction
    ${CMAKE_CURRENT_SOURCE_DIR}/filter
    ${CMAKE_CURRENT_SOURCE_DIR}/morphology
    ${CMAKE_CURRENT_SOURCE_DIR}/region
    ${CMAKE_CURRENT_SOURCE_DIR}/metrology
    ${OpenCV_INCLUDE_DIRS})

target_link_libraries(vision_core PUBLIC ${OpenCV_LIBS})

vision_apply_options(vision_core)

if(VISION_FFTW_FOUND)
    target_include_directories(vision_core PRIVATE ${FFTW_INCLUDE_DIR})
    target_link_libraries(vision_core PRIVATE ${FFTW3F_LIB})
    target_compile_definitions(vision_core PRIVATE PS_USE_FFTW)
endif()

# matching/：HALCON 模板匹配族（shape / NCC / planar deformable），
# 单独成 vision_matching 库并链接 vision_core（需要 regionMorphology 的 IPThinning）。
add_subdirectory(matching)
