# vision_matching：HALCON 模板匹配族
#   shapeMatch             create/find_shape_model（含 scale / aniso）
#   nccMatch               create/find_ncc_model
#   planarDeformMatch      create/find_planar_(un)calib_deformable_model
#   templateMask           模板 domain 的 RLE 表示（上面三者共用）
#
# 单独成一个静态库而不是并进 vision_core：
#   · 这三个算法依赖 OpenMP 与 AVX2 intrinsic，编译单元很大（shapeMatch /
#     nccMatch 各数千行），vision_core 保持“纯 HALCON 算子复刻”的轻量依赖；
#   · shapeMatch 需要 vision_core 的 regionMorphology（IPThinning 复刻），
#     所以这里 PUBLIC 链接 vision_core；
#   · 只跑 region/filter 测试时不会把匹配库拖进来。
add_library(vision_matching STATIC
    templateMask.cpp
    shapeMatch.cpp
    nccMatch.cpp
    planarDeformMatch.cpp)

target_include_directories(vision_matching PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR})

target_link_libraries(vision_matching PUBLIC vision_core ${OpenCV_LIBS})

vision_apply_options(vision_matching)

if(MSVC)
    # 大编译单元（shapeMatch/nccMatch 的模板展开），并沿用原工程的告警豁免。
    target_compile_options(vision_matching PRIVATE /bigobj /wd4267 /wd4244)
endif()
