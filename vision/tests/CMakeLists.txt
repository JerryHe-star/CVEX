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
