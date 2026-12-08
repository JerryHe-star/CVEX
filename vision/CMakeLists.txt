cmake_minimum_required(VERSION 3.16)
project(vision CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release")
endif()

# 所有目标统一输出到 build/bin/<Config> 与 build/lib/<Config>，
# 避免 VS 多配置生成器按子目录分散。
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")

# OpenCV 4.13（本机预编译 world 库）；可在命令行 -DOpenCV_DIR=... 覆盖。
if(NOT OpenCV_DIR)
    set(OpenCV_DIR "D:/Repos/Projects/CVEX/ThirdParty/opencv/opencv-4.13.0/build"
        CACHE PATH "OpenCV build directory")
endif()
find_package(OpenCV REQUIRED)

option(VISION_USE_FFTW "Use FFTW3f for DCT/DFT (GPL; Anaconda build on this machine)" ON)

# FFTW 只被 vision_core 内部的 photometric_stereo 使用；找不到时回退到
# OpenCV 的 DCT/DFT（精度相同，Poisson 高度积分慢约 2 倍）。
set(VISION_FFTW_FOUND OFF)
if(VISION_USE_FFTW)
    set(FFTW_ROOT "D:/ProgramData/Anaconda3/Library" CACHE PATH "FFTW root")
    find_path(FFTW_INCLUDE_DIR fftw3.h PATHS "${FFTW_ROOT}/include" NO_DEFAULT_PATH)
    find_library(FFTW3F_LIB fftw3f PATHS "${FFTW_ROOT}/lib" NO_DEFAULT_PATH)
    if(FFTW_INCLUDE_DIR AND FFTW3F_LIB)
        set(VISION_FFTW_FOUND ON)
        message(STATUS "Using FFTW3f: ${FFTW3F_LIB}")
    else()
        message(STATUS "FFTW3f not found; falling back to OpenCV DCT/DFT")
    endif()
endif()

# 统一编译选项（与 photometric_stereo / depth_from_focus 参考工程一致）。
function(vision_apply_options target)
    if(MSVC)
        target_compile_options(${target} PRIVATE
            /O2 /arch:AVX2 /utf-8 /openmp /EHsc /fp:precise)
    endif()
endfunction()

# 把 OpenCV world DLL（以及找到时的 fftw3f.dll）复制到指定目标旁边。
function(vision_copy_runtime_dlls target)
    if(MSVC)
        file(GLOB _opencv_dlls "${OpenCV_DIR}/bin/Release/opencv_world*.dll")
        if(_opencv_dlls)
            add_custom_command(TARGET ${target} POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                        ${_opencv_dlls} "$<TARGET_FILE_DIR:${target}>")
        endif()
        if(VISION_FFTW_FOUND)
            add_custom_command(TARGET ${target} POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                        "${FFTW_ROOT}/bin/fftw3f.dll"
                        "$<TARGET_FILE_DIR:${target}>")
        endif()
    endif()
endfunction()

# ---------------------------------------------------------------- 工程组成
# src/    -> vision_core 静态库（HALCON 分类：3d_reconstruction / filter /
#            morphology；公共 I/O 在 common）
# tests/  -> vision_tests 测试程序，只链接 vision_core
# 必须在 add_subdirectory 之前调用，否则子目录里的 add_test 不会注册。
enable_testing()

add_subdirectory(src)
add_subdirectory(tests)
add_subdirectory(apps)

# ---------------------------------------------------------------- MFC 测试界面
# MatchTool 的源码在仓库根目录 MatchTool/，这里只把 match_tool 目标接进 vision
# 的构建树（见 MatchTool/CMakeLists.txt）。需要 MFC 组件；当前工具集没有就跳过。
# 注意：VS2022 Community 默认不带 MFC，VS18 带 —— build_matchtool.bat 会自动挑。
option(VISION_BUILD_MATCH_TOOL "Build the MFC MatchTool GUI (needs the MFC component)" ON)

if(MSVC AND WIN32 AND VISION_BUILD_MATCH_TOOL)
    get_filename_component(_msvc_bin "${CMAKE_CXX_COMPILER}" DIRECTORY)
    get_filename_component(_msvc_bin "${_msvc_bin}" DIRECTORY)
    get_filename_component(_msvc_bin "${_msvc_bin}" DIRECTORY)
    get_filename_component(_msvc_root "${_msvc_bin}" DIRECTORY)
    file(GLOB _mfc_libs "${_msvc_root}/atlmfc/lib/x64/mfc*.lib")
    if(_mfc_libs)
        add_subdirectory(MatchTool)
    else()
        message(STATUS "跳过 match_tool：当前工具集没有 MFC（${_msvc_root}/atlmfc）")
        message(STATUS "  需要的话在 Visual Studio 安装程序里勾选「C++ MFC 生成工具」，")
        message(STATUS "  或改用装了 MFC 的工具集（本机 VS2022 Community 没有，VS18 有）")
    endif()
elseif(MSVC AND WIN32)
    message(STATUS "VISION_BUILD_MATCH_TOOL=OFF：不构建 MFC 界面")
endif()

add_test(NAME morphology_selftest COMMAND vision_tests morph --selftest)
add_test(NAME core_types_selftest COMMAND vision_tests types)
add_test(NAME region_selftest COMMAND vision_tests region)
add_test(NAME matching_selftest COMMAND matchTest --selftest)
add_test(NAME auto_contrast_selftest COMMAND matchTest --ac-selftest)

# Visual Studio 里默认启动项为测试程序。
set_property(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR} PROPERTY VS_STARTUP_PROJECT vision_tests)
