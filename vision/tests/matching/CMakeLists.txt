# matching/ 的三个对照程序。用法与原工程一致（命令行传图片路径），
# 因此各自作为独立 exe，不并进 vision_tests 的子命令。
#
#   matchTest         <tpl> <img> ...   shape/NCC 匹配自检 + 结果打印
#   matchTest --selftest                内部自检（不需要外部图片）
#   planarDeformTest  <tpl> <img> ...   planar deformable 对照
#   morphTest                            region 形态学对照（只需 vision_core）
add_executable(matchTest matchTest.cpp)
target_link_libraries(matchTest PRIVATE vision_matching)
target_compile_definitions(matchTest PRIVATE
    VISION_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
vision_apply_options(matchTest)
vision_copy_runtime_dlls(matchTest)

add_executable(planarDeformTest planarDeformTest.cpp)
target_link_libraries(planarDeformTest PRIVATE vision_matching)
vision_apply_options(planarDeformTest)
vision_copy_runtime_dlls(planarDeformTest)

add_executable(morphTest morphTest.cpp)
target_link_libraries(morphTest PRIVATE vision_core)
vision_apply_options(morphTest)
vision_copy_runtime_dlls(morphTest)
