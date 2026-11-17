# MatchTool（MFC 对话框界面）。
#
# 源码**不在这里**：仍在仓库根目录 MatchTool/ 下（与仓库根 CMake 共用同一份）。
# 这个目录只做 vision 侧的接线，让 `cmake -S vision -B ...` 也能编出 match_tool：
#   · vision_legacy  根目录自带的两种旧算法（Linemod 形状匹配 + 开源 NCC 内核）
#   · match_tool     GUI 本体，链接 vision_matching（HALCON 复刻的 shape / NCC）
#
# 界面 MatchToolDlg.h 里对匹配族的 include 已改成 ../vision/src/matching/，
# 所以 GUI 编的是 vision 这一份源码，不再引用根目录 matching/ 的副本。

if(NOT EIGEN3_INCLUDE_DIR)
    set(EIGEN3_INCLUDE_DIR "D:/Repos/Projects/CVEX/ThirdParty/Eigen/eigen-3.4.0"
        CACHE PATH "Eigen include directory (cuda_icp/icp.cpp only)")
endif()

get_filename_component(SBM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)

# --------------------------------------------------------------- 旧引擎（GUI 专用）
# 与根 CMakeLists 的 SBM_SOURCES 一致，只是把 matching/*.cpp 换成 vision_matching；
# 这些源码仍从仓库根目录编译（不复制），vision_core / vision_matching 不依赖它们。
add_library(vision_legacy STATIC
    ${SBM_ROOT}/shape_model.cpp
    ${SBM_ROOT}/shape_model_io.cpp
    ${SBM_ROOT}/shape_model_icp.cpp
    ${SBM_ROOT}/line2Dup.cpp
    ${SBM_ROOT}/cuda_icp/icp.cpp
    ${SBM_ROOT}/cuda_icp/scene/common.cpp
    ${SBM_ROOT}/cuda_icp/scene/edge_scene/edge_scene.cpp
    ${SBM_ROOT}/ncc/ncc_geometry.cpp
    ${SBM_ROOT}/ncc/ncc_template.cpp
    ${SBM_ROOT}/ncc/ncc_matcher.cpp
    ${SBM_ROOT}/ncc/ncc_serialize.cpp
    ${SBM_ROOT}/ncc/ncc_model.cpp)

target_include_directories(vision_legacy PUBLIC
    ${SBM_ROOT}
    ${SBM_ROOT}/MIPP
    ${SBM_ROOT}/ncc
    ${EIGEN3_INCLUDE_DIR}
    ${OpenCV_INCLUDE_DIRS})

target_link_libraries(vision_legacy PUBLIC ${OpenCV_LIBS})
vision_apply_options(vision_legacy)

if(MSVC)
    target_compile_options(vision_legacy PRIVATE /bigobj /wd4267 /wd4244)
endif()

# --------------------------------------------------------------- GUI
# MFC 2 = 共享 DLL 版的 MFC（_AFXDLL）；这两个变量只作用于本目录。
set(CMAKE_MFC_FLAG 2)
add_definitions(-D_AFXDLL -DOPENCV_4X -DUNICODE -D_UNICODE)

add_executable(match_tool WIN32
    ${SBM_ROOT}/MatchTool/framework.h
    ${SBM_ROOT}/MatchTool/MatchTool.h
    ${SBM_ROOT}/MatchTool/MatchToolDlg.h
    ${SBM_ROOT}/MatchTool/pch.h
    ${SBM_ROOT}/MatchTool/resource.h
    ${SBM_ROOT}/MatchTool/targetver.h

    ${SBM_ROOT}/MatchTool/MatchTool.cpp
    ${SBM_ROOT}/MatchTool/MatchToolDlg.cpp
    ${SBM_ROOT}/MatchTool/pch.cpp

    ${SBM_ROOT}/MatchTool/MatchTool.rc
    ${SBM_ROOT}/MatchTool/MatchTool.Lang
    ${SBM_ROOT}/MatchTool/res/MatchTool.ico
    ${SBM_ROOT}/MatchTool/res/MatchTool.rc2)

target_include_directories(match_tool PRIVATE ${SBM_ROOT}/MatchTool)
target_link_libraries(match_tool PRIVATE vision_matching vision_legacy)

vision_apply_options(match_tool)
vision_copy_runtime_dlls(match_tool)

# 多语言表要跟 exe 放一起
add_custom_command(TARGET match_tool POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
            ${SBM_ROOT}/MatchTool/MatchTool.Lang
            "$<TARGET_FILE_DIR:match_tool>")

# MFC 是动态链接的（_AFXDLL），exe 需要 mfc140u.dll 等；把它们也放到 exe 旁边，
# 这样在没装 VS 的机器上双击也能跑（找不到就跳过，系统目录里有也行）。
if(MSVC)
    get_filename_component(_msvc_bin "${CMAKE_CXX_COMPILER}" DIRECTORY)
    get_filename_component(_msvc_bin "${_msvc_bin}" DIRECTORY)
    get_filename_component(_msvc_bin "${_msvc_bin}" DIRECTORY)
    get_filename_component(_msvc_root "${_msvc_bin}" DIRECTORY)
    file(GLOB _mfc_dlls
        "${_msvc_root}/atlmfc/redist/x64/Microsoft.VC*.MFC/*.dll"
        "${_msvc_root}/../../../Redist/MSVC/*/x64/Microsoft.VC*.MFC/*.dll")
    if(_mfc_dlls)
        add_custom_command(TARGET match_tool POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    ${_mfc_dlls} "$<TARGET_FILE_DIR:match_tool>")
    endif()
endif()
