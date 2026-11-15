cmake_minimum_required(VERSION 3.11)
project(shape_based_matching CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release")
endif()


# ---------------------------------------------------------------- dependencies
# OpenCV: 本机为 4.13（MSVC/v143 预编译 world 库）
#   -DOpenCV_DIR=D:/Repos/Projects/CVEX/ThirdParty/opencv/opencv-4.13.0/build
find_package(OpenCV REQUIRED)

# Eigen 3.4.0，仅 cuda_icp 的 3x3 LDLT 使用
set(EIGEN3_INCLUDE_DIR "D:/Repos/Projects/CVEX/ThirdParty/Eigen/eigen-3.4.0"
    CACHE PATH "Eigen include directory (must contain Eigen/Dense)")
if(NOT EXISTS "${EIGEN3_INCLUDE_DIR}/Eigen/Dense")
    find_package(Eigen3 QUIET)
    if(EIGEN3_INCLUDE_DIRS)
        set(EIGEN3_INCLUDE_DIR "${EIGEN3_INCLUDE_DIRS}")
    endif()
endif()


# ------------------------------------------------------------------- cuda icp
# CPU 路径默认可用；CUDA 路径需要 CUDA 工具链且未在本环境验证过
option(USE_CUDA "use cuda or not" OFF)

set(SBM_SOURCES
    line2Dup.cpp
    cuda_icp/icp.cpp
    cuda_icp/scene/common.cpp
    cuda_icp/scene/edge_scene/edge_scene.cpp
    shape_model.cpp
    shape_model_io.cpp
    shape_model_icp.cpp
    matching/shapeMatch.cpp
    matching/planarDeformMatch.cpp
    matching/nccMatch.cpp
    vision/src/morphology/regionMorphology.cpp
    matching/templateMask.cpp
    ncc/ncc_geometry.cpp
    ncc/ncc_template.cpp
    ncc/ncc_matcher.cpp
    ncc/ncc_serialize.cpp
    ncc/ncc_model.cpp)

if(USE_CUDA)
    enable_language(CUDA)
    add_definitions(-DCUDA_ON)
    list(APPEND SBM_SOURCES
        cuda_icp/icp.cu
        cuda_icp/scene/common.cu
        cuda_icp/scene/edge_scene/edge_scene.cu)
endif()


# ------------------------------------------------------------------ the library
add_library(shape_based_matching STATIC ${SBM_SOURCES})

target_include_directories(shape_based_matching PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/MIPP
    ${CMAKE_CURRENT_SOURCE_DIR}/vision/src/morphology
    ${EIGEN3_INCLUDE_DIR}
    ${OpenCV_INCLUDE_DIRS})

target_link_libraries(shape_based_matching PUBLIC ${OpenCV_LIBS})

if(MSVC)
    # /arch:AVX2 决定 mipp::N<uint8_t>()（AVX2 -> 32，SSE2 -> 16），会改变 padding 约束，
    # /utf-8 用于头文件里的中文注释 —— 两者都必须与调用方一致，故用 PUBLIC 传递
    target_compile_options(shape_based_matching PUBLIC /arch:AVX2 /utf-8)
    target_compile_options(shape_based_matching PRIVATE /bigobj /wd4267 /wd4244)
    # MSVC 的 /openmp 只到 OpenMP 2.0，不支持 declare reduction；
    # cuda_icp/icp.cpp 用了该语法，因此只给 line2Dup.cpp 单独开 /openmp
    # （icp.cpp 的 OpenMP 段被 #if defined(_OPENMP) 关掉，退化为串行）
    set_source_files_properties(line2Dup.cpp matching/shapeMatch.cpp
        matching/nccMatch.cpp matching/planarDeformMatch.cpp
        PROPERTIES COMPILE_OPTIONS "/openmp")
else()
    if(${CMAKE_SYSTEM_PROCESSOR} MATCHES "arm")
        target_compile_options(shape_based_matching PRIVATE -mfpu=neon)
    else()
        target_compile_options(shape_based_matching PRIVATE -march=native)
    endif()
    target_compile_options(shape_based_matching PRIVATE -Wall -Wno-sign-compare)
    find_package(OpenMP QUIET)
    if(OpenMP_CXX_FOUND)
        target_link_libraries(shape_based_matching PUBLIC OpenMP::OpenMP_CXX)
    endif()
endif()


# ------------------------------------------------------------------ test exes
# test.cpp 是仓库自带的 demo，保留作为回归对照
add_executable(shape_based_matching_test test.cpp)
target_link_libraries(shape_based_matching_test PRIVATE shape_based_matching)
target_compile_definitions(shape_based_matching_test PRIVATE
    "SBM_TEST_PREFIX=\"${CMAKE_CURRENT_SOURCE_DIR}/test/\"")

# 对外接口的自检 demo：shape 一套、ncc 一套
add_executable(shape_model_demo demo_halcon_api.cpp)
target_link_libraries(shape_model_demo PRIVATE shape_based_matching)
target_compile_definitions(shape_model_demo PRIVATE
    "SBM_TEST_PREFIX=\"${CMAKE_CURRENT_SOURCE_DIR}/test/\"")

add_executable(ncc_model_demo demo_ncc_api.cpp)
target_link_libraries(ncc_model_demo PRIVATE shape_based_matching)
target_compile_definitions(ncc_model_demo PRIVATE
    "SBM_TEST_PREFIX=\"${CMAKE_CURRENT_SOURCE_DIR}/test/\"")

# 命令行匹配工具：拿一对图片跑两套算法，打印耗时与结果
add_executable(match_cli match_cli.cpp)
target_link_libraries(match_cli PRIVATE shape_based_matching)

# HALCON 复现算法的自检 + 与 halcon_ref 的对照工具
add_executable(matchTest matching/matchTest.cpp)
target_link_libraries(matchTest PRIVATE shape_based_matching)

# 平面透视可变形匹配（create/find_planar_*_deformable_model）的对照工具
add_executable(planarDeformTest matching/planarDeformTest.cpp)
target_link_libraries(planarDeformTest PRIVATE shape_based_matching)

# region 形态学（erosion/dilation/opening/closing_{circle,rectangle1}）对照工具
add_executable(morphTest matching/morphTest.cpp)
target_link_libraries(morphTest PRIVATE shape_based_matching)


# ------------------------------------------------------------------ 测试界面
# MFC 对话框程序（Windows only）：同一界面里切换 NCC / Shape 两套算法。
# MFC 不是 MSVC 默认安装的组件（VS2022 Community 只装了 ATL），所以这里探测
# 一下当前工具集有没有 atlmfc 的库：没有就跳过并给出提示，避免整套构建失败。
option(SBM_BUILD_MATCH_TOOL "build the MFC test GUI" ON)

if(MSVC AND WIN32 AND SBM_BUILD_MATCH_TOOL)
    get_filename_component(_msvc_bin "${CMAKE_CXX_COMPILER}" DIRECTORY)
    get_filename_component(_msvc_bin "${_msvc_bin}" DIRECTORY)
    get_filename_component(_msvc_bin "${_msvc_bin}" DIRECTORY)
    get_filename_component(_msvc_root "${_msvc_bin}" DIRECTORY)
    file(GLOB _mfc_libs "${_msvc_root}/atlmfc/lib/x64/mfc*.lib")
    if(_mfc_libs)
        add_subdirectory(MatchTool)
    else()
        message(STATUS "跳过 MatchTool 测试界面：当前工具集没有 MFC（${_msvc_root}/atlmfc）")
        message(STATUS "  需要的话在 Visual Studio 安装程序里勾选「C++ MFC 生成工具」，")
        message(STATUS "  或换一个装了 MFC 的工具集（本机 VS2022 Community 没有，VS18 有）")
    endif()
elseif(MSVC AND WIN32)
    message(STATUS "SBM_BUILD_MATCH_TOOL=OFF：不构建 MFC 测试界面")
endif()
