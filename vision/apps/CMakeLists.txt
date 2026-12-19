# vision 工具：
#   vision_ops       算子的无界面运行器（CLI）
#   vision_gui       算子测试界面（Win32，无 MFC）
#   vision_ops_core  两者共用的算子注册表 + 渲染
add_library(vision_ops_core STATIC ops/ops_registry.cpp ops/ops_render.cpp)
target_include_directories(vision_ops_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/ops)
# estimate_noise 在 vision_matching（shapeMatch.cpp）里；其余算子来自 vision_core。
target_link_libraries(vision_ops_core PUBLIC vision_core vision_matching)
vision_apply_options(vision_ops_core)

add_executable(vision_ops ops/ops_cli.cpp)
target_link_libraries(vision_ops PRIVATE vision_ops_core)
vision_apply_options(vision_ops)
vision_copy_runtime_dlls(vision_ops)
add_test(NAME ops_selftest COMMAND vision_ops selftest)

# 匹配模型管理（handle store）语义回归：直接复用 vision_ops_core 的 runOp。
add_executable(vision_ops_model_test ../tests/ops_model_manage_test.cpp)
target_link_libraries(vision_ops_model_test PRIVATE vision_ops_core)
vision_apply_options(vision_ops_model_test)
vision_copy_runtime_dlls(vision_ops_model_test)
add_test(NAME ops_model_manage COMMAND vision_ops_model_test)

if(MSVC AND WIN32 AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/gui/vision_gui.cpp")
    add_executable(vision_gui WIN32 gui/vision_gui.cpp)
    target_link_libraries(vision_gui PRIVATE vision_ops_core)
    target_compile_definitions(vision_gui PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX)
    vision_apply_options(vision_gui)
    vision_copy_runtime_dlls(vision_gui)
    add_test(NAME gui_selftest COMMAND vision_gui --selftest)
endif()
