# vision_tests：视觉库的测试工程，只链接 vision_core。
# 子命令：ps / dff / deriv / morph / selftest
add_executable(vision_tests
    test_main.cpp
    ps_cli.cpp
    dff_cli.cpp
    deriv_cli.cpp
    morph_cli.cpp
    core_types_test.cpp
    region_test.cpp
    region_ops2_test.cpp
    region_contour_test.cpp
    simple_ops_test.cpp
    image_bitwise_test.cpp
    image_arithmetic_test.cpp
    image_filter_extra_test.cpp
    image_access_test.cpp
    region_create_test.cpp
    xld_access_test.cpp
    xld_creation_test.cpp
    xld_shape_test.cpp
    xld_region_paint_test.cpp
    region_feature_ops_test.cpp
    hom_mat2d_test.cpp
    geometry_test.cpp
    image_features_test.cpp
    smoothing_test.cpp
    region_contour_distance_test.cpp
    xld_point_moments_test.cpp
    region_misc_test.cpp
    segmentation_ops_test.cpp
    xld_transform_test.cpp
    image_stat_filters_test.cpp
    geometry_intersections_test.cpp
    grayval_interpolation_test.cpp
    var_threshold_test.cpp
    edge_direction_test.cpp
    fit_surface_test.cpp
    contour_intersections_test.cpp
    gray_features_test.cpp
    cooc_test.cpp
    xld_more_features_test.cpp
    xld_moments_any_test.cpp
    vector_transforms_test.cpp
    projective_transforms_test.cpp
    simple_filter_ops_test.cpp
    image_transforms_test.cpp
    affine_image_test.cpp
    rectangularity_xld_test.cpp
    ellipse_dist_test.cpp
    ellipse_contour_dist_test.cpp
    zero_crossing_test.cpp
    clip_region_test.cpp
    sort_contours_test.cpp
    clip_contours_test.cpp
    projective_image_test.cpp
    polar_image_test.cpp
    crop_contours_test.cpp
    region_transforms_test.cpp
    region_more_test.cpp
    region_more2_test.cpp
    region_tests_test.cpp
    hamming_distance_test.cpp
    get_polygon_xld_test.cpp
    local_threshold_test.cpp
    hom_mat3d_project_test.cpp
    dual_threshold_test.cpp
    check_difference_test.cpp
    convol_image_test.cpp
    gen_region_hline_test.cpp
    get_region_polygon_test.cpp
    gray_range_rect_test.cpp
    find_neighbors_test.cpp
    spatial_relation_test.cpp
    select_region_spatial_test.cpp
    top_bottom_hat_test.cpp
    gen_circle_sector_test.cpp
    midrange_image_test.cpp
    trimmed_mean_test.cpp
    eliminate_min_max_test.cpp
    gray_hat_test.cpp
    median_separate_test.cpp
    rank_image_test.cpp
    get_region_chain_test.cpp
    distance_rr_min_test.cpp
    distance_rr_min_dil_test.cpp
    erosion2_test.cpp
    minkowski_test.cpp
    char_threshold_test.cpp
    histo_to_thresh_test.cpp
    info_smooth_test.cpp
    bin_threshold_test.cpp
    gray_shape_ops_test.cpp
    dual_rank_test.cpp
    histo_2dim_test.cpp
    expand_domain_gray_test.cpp
    monotony_test.cpp
    read_gray_se_test.cpp
    polar_contour_test.cpp
    polar_contour_inv_test.cpp
    paint_gray_test.cpp
    metrology_test.cpp
    bench_cli.cpp)

target_include_directories(vision_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(vision_tests PRIVATE vision_core)
# golden 数据（HALCON 20.11 探针输出）在源码树里，测试按绝对路径读取。
target_compile_definitions(vision_tests PRIVATE
    VISION_SOURCE_DIR="${CMAKE_SOURCE_DIR}")

vision_apply_options(vision_tests)
vision_copy_runtime_dlls(vision_tests)

# 简单算子批次（zoom/crop/reduce/灰度形态学/binary_threshold/几何特征等）
add_test(NAME simple_ops COMMAND vision_tests simple)

# 2D Metrology（metrology model）
add_test(NAME metrology COMMAND vision_tests metrology)

# Filters/Bit：8 个 bit_* 算子 vs HALCON 20.11 probe_bit_ops golden
add_test(NAME bitwise COMMAND vision_tests bitwise)

# Filters/Arithmetic 第 1 组：15 个算子 vs HALCON probe_arith_ops golden
add_test(NAME arithmetic COMMAND vision_tests arithmetic)

# Filters/Enhancement + mirror_image + 固定核边缘算子
add_test(NAME enhance COMMAND vision_tests enhance)

# Image/Creation/Access/Format 批
add_test(NAME imageops COMMAND vision_tests imageops)

# Regions/Creation + Access 批
add_test(NAME regioncreate COMMAND vision_tests regioncreate)

# XLD Access/点云特征批
add_test(NAME xldaccess COMMAND vision_tests xldaccess)

# XLD Creation + 属性访问批
add_test(NAME xldcreate COMMAND vision_tests xldcreate)

# XLD 形状特征批
add_test(NAME xldshape COMMAND vision_tests xldshape)

# 圆轮廓/区域转换/paint 批
add_test(NAME xldregion COMMAND vision_tests xldregion)

# 独立区域特征算子批
add_test(NAME regionfeature COMMAND vision_tests regionfeature)

# Transformations/2D hom_mat2d 批
add_test(NAME transforms COMMAND vision_tests transforms)

# Tools/Geometry 批
add_test(NAME geometryops COMMAND vision_tests geometryops)

# Image/Features + Image/Creation 批
add_test(NAME imagefeatures COMMAND vision_tests imagefeatures)

# Filters/Smoothing 矩形核批
add_test(NAME smoothing COMMAND vision_tests smoothing)

# Region/Contour 几何距离批
add_test(NAME distancerc COMMAND vision_tests distancerc)

# XLD 点/矩特征批
add_test(NAME xldpoint COMMAND vision_tests xldpoint)

# Regions/Features 剩余批
add_test(NAME regionmisc COMMAND vision_tests regionmisc)

# Segmentation/Thresholding 局部极值批
add_test(NAME segmentation COMMAND vision_tests segmentation)

# XLD affine/projective transform 批
add_test(NAME xldtransform COMMAND vision_tests xldtransform)

# highpass/deviation/entropy/lut_trans 批
add_test(NAME imagestat COMMAND vision_tests imagestat)

# Tools/Geometry 圆/线段/矩形交集批
add_test(NAME geomintersect COMMAND vision_tests geomintersect)

# 亚像素灰度访问批
add_test(NAME grayval COMMAND vision_tests grayval)

# var_threshold 批
add_test(NAME varthreshold COMMAND vision_tests varthreshold)

# prewitt_dir + highpass uint2 修正批
add_test(NAME edge_direction COMMAND vision_tests prewittdir)

# fit_surface 一/二阶曲面拟合批
add_test(NAME fitsurface COMMAND vision_tests fitsurface)

# XLD 轮廓与线/线段/圆求交批
add_test(NAME contourint COMMAND vision_tests contourint)

# gray_features / select_gray 批
add_test(NAME grayfeatures COMMAND vision_tests grayfeatures)

# co-occurrence 灰度共生批
add_test(NAME cooc COMMAND vision_tests cooc)

# XLD 额外特征批
add_test(NAME xldmore COMMAND vision_tests xldmore)

# XLD 任意阶矩批
add_test(NAME xldmoments COMMAND vision_tests xldmoments)

# vector_* 变换批
add_test(NAME vectortrans COMMAND vision_tests vectortrans)

# 投影变换批
add_test(NAME projective COMMAND vision_tests projective)

# fill_interlace / eliminate_min_max 批
add_test(NAME simplefilters COMMAND vision_tests simplefilters)

# zoom_image_size / rotate_image 批
add_test(NAME imgtransforms COMMAND vision_tests imgtransforms)

# affine_trans_image / affine_trans_image_size 批
add_test(NAME affineimage COMMAND vision_tests affineimage)

# rectangularity_xld 批
add_test(NAME rectxld COMMAND vision_tests rectxld)

# dist_ellipse_contour_points_xld 批
add_test(NAME ellipsedist COMMAND vision_tests ellipsedist)

# dist_ellipse_contour_xld 批
add_test(NAME ellipsecontourdist COMMAND vision_tests ellipsecontourdist)

# zero_crossing 批
add_test(NAME zerocrossing COMMAND vision_tests zerocrossing)

# clip_region / clip_region_rel 批
add_test(NAME clipregion COMMAND vision_tests clipregion)

# sort_contours_xld 批
add_test(NAME sortcontours COMMAND vision_tests sortcontours)

# clip_contours_xld 批
add_test(NAME clipcontours COMMAND vision_tests clipcontours)

# projective_trans_image 批
add_test(NAME projectiveimage COMMAND vision_tests projectiveimage)

# polar_trans_image 批
add_test(NAME polarimage COMMAND vision_tests polarimage)

# crop_contours_xld 批
add_test(NAME cropcontours COMMAND vision_tests cropcontours)

# mirror/move/transpose region 批
add_test(NAME regiontransforms COMMAND vision_tests regiontransforms)

# zoom/remove_noise/test_region_point 批
add_test(NAME regionmore COMMAND vision_tests regionmore)

# eliminate_runs / affine_trans_region 批
add_test(NAME regionmore2 COMMAND vision_tests regionmore2)

# test_equal_region / test_subset_region 批
add_test(NAME regiontests COMMAND vision_tests regiontests)

# hamming_distance / hamming_distance_norm 批
add_test(NAME hammingdistance COMMAND vision_tests hammingdistance)

# get_polygon_xld / get_lines_xld 批
add_test(NAME getpolygonxld COMMAND vision_tests getpolygonxld)

# local_threshold 批
add_test(NAME localthreshold COMMAND vision_tests localthreshold)

# hom_mat3d_project 批
add_test(NAME hommat3dproject COMMAND vision_tests hommat3dproject)

# dual_threshold 批
add_test(NAME dualthreshold COMMAND vision_tests dualthreshold)

# check_difference 批
add_test(NAME checkdifference COMMAND vision_tests checkdifference)

# convol_image 批
add_test(NAME convolimage COMMAND vision_tests convolimage)

# gen_region_hline 批
add_test(NAME genregionhline COMMAND vision_tests genregionhline)

# get_region_polygon 批
add_test(NAME getregionpolygon COMMAND vision_tests getregionpolygon)

# gray_range_rect 批
add_test(NAME grayrangerect COMMAND vision_tests grayrangerect)

# find_neighbors 批
add_test(NAME findneighbors COMMAND vision_tests findneighbors)

# spatial_relation 批
add_test(NAME spatialrelation COMMAND vision_tests spatialrelation)

# select_region_spatial 批
add_test(NAME selectregionspatial COMMAND vision_tests selectregionspatial)

# top_hat / bottom_hat 批
add_test(NAME topbottomhat COMMAND vision_tests topbottomhat)

# gen_circle_sector 批
add_test(NAME gencirclesector COMMAND vision_tests gencirclesector)

# midrange_image 批
add_test(NAME midrangeimage COMMAND vision_tests midrangeimage)

# trimmed_mean 批
add_test(NAME trimmedmean COMMAND vision_tests trimmedmean)

# eliminate_min_max 批
add_test(NAME eliminateminmax COMMAND vision_tests eliminateminmax)

# gray_tophat / gray_bothat 批
add_test(NAME grayhat COMMAND vision_tests grayhat)

# median_separate 批
add_test(NAME medianseparate COMMAND vision_tests medianseparate)

# rank_image 批
add_test(NAME rankimage COMMAND vision_tests rankimage)

# get_region_chain 批
add_test(NAME getregionchain COMMAND vision_tests getregionchain)

# distance_rr_min 批
add_test(NAME distancerrmin COMMAND vision_tests distancerrmin)

# distance_rr_min_dil 批
add_test(NAME distancerrrmindil COMMAND vision_tests distancerrrmindil)

# erosion2 / dilation2 批
add_test(NAME erosion2 COMMAND vision_tests erosion2)

# minkowski 批
add_test(NAME minkowski COMMAND vision_tests minkowski)

# char_threshold 批
add_test(NAME charthreshold COMMAND vision_tests charthreshold)

# histo_to_thresh 批
add_test(NAME histotothresh COMMAND vision_tests histotothresh)

# info_smooth 批
add_test(NAME infosmooth COMMAND vision_tests infosmooth)

# bin_threshold 批
add_test(NAME binthreshold COMMAND vision_tests binthreshold)

# gray shape morphology 批
add_test(NAME grayshapeops COMMAND vision_tests grayshapeops)

# dual_rank 批
add_test(NAME dualrank COMMAND vision_tests dualrank)

# histo_2dim 批
add_test(NAME histo2dim COMMAND vision_tests histo2dim)

# expand_domain_gray 批
add_test(NAME expanddomaingray COMMAND vision_tests expanddomaingray)

# monotony 批
add_test(NAME monotony COMMAND vision_tests monotony)

# read_gray_se 批
add_test(NAME readgrayse COMMAND vision_tests readgrayse)

# polar_trans_contour_xld 批
add_test(NAME polarcontour COMMAND vision_tests polarcontour)

# polar_trans_contour_xld_inv 批
add_test(NAME polarcontourinv COMMAND vision_tests polarcontourinv)

# paint_gray / overpaint_gray 批
add_test(NAME paintgray COMMAND vision_tests paintgray)

# ---------------------------------------------------------------- HALCON 对照器
# 可选：链接 HALCON 20.11（本机 SDK），生成速度/精度报告。找不到 SDK 时跳过。
set(VISION_HALCON_DIR "D:/Program Files/MVTec/HALCON-20.11-Steady"
    CACHE PATH "HALCON 20.11 SDK root (optional, for vision_compare)")
if(MSVC AND EXISTS "${VISION_HALCON_DIR}/include/halconcpp/HalconCpp.h")
    add_executable(vision_compare compare_main.cpp compare_cli.cpp)
    target_include_directories(vision_compare PRIVATE
        "${VISION_HALCON_DIR}/include"
        "${VISION_HALCON_DIR}/include/halconcpp")
    target_link_directories(vision_compare PRIVATE
        "${VISION_HALCON_DIR}/lib/x64-win64")
    target_link_libraries(vision_compare PRIVATE vision_core vision_matching
        halconcppxl halconxl)
    target_compile_definitions(vision_compare PRIVATE
        VISION_HALCON_DIR_STR="${VISION_HALCON_DIR}")
    vision_apply_options(vision_compare)
    vision_copy_runtime_dlls(vision_compare)

    # 自动化 A/B 精度门禁：只选已逐值闭环的组（gauss/sobel/threshold/
    # boundary/distance/connection/intensity/select_shape/shape_trans/
    # fill_up/region_features），任一非 PASS 即失败。
    add_test(NAME halcon_compare_exact
        COMMAND vision_compare --w 128 --h 128 --iters 1
            --only gauss_filter,sobel_amp,threshold,boundary,distance_transform,connection,intensity,select_shape,shape_trans,fill_up,region_features,estimate_noise
            --noise-methods foerstner,immerkaer
            --fail-on-diff
            --out "${CMAKE_BINARY_DIR}/halcon_compare_exact.md"
            --json "${CMAKE_BINARY_DIR}/halcon_compare_exact.json")
else()
    message(STATUS "跳过 vision_compare：未找到 HALCON 20.11 SDK (${VISION_HALCON_DIR})")
endif()

# matching/ 的独立对照程序（matchTest / planarDeformTest / morphTest）。
add_subdirectory(matching)
