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
    bench_cli.cpp)

target_include_directories(vision_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(vision_tests PRIVATE vision_core)
# golden 数据（HALCON 20.11 探针输出）在源码树里，测试按绝对路径读取。
target_compile_definitions(vision_tests PRIVATE
    VISION_SOURCE_DIR="${CMAKE_SOURCE_DIR}")

vision_apply_options(vision_tests)
vision_copy_runtime_dlls(vision_tests)

# matching/ 的独立对照程序（matchTest / planarDeformTest / morphTest）。
add_subdirectory(matching)
