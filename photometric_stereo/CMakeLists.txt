cmake_minimum_required(VERSION 3.11)
project(photometric_stereo CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release")
endif()

# OpenCV 4.13（本机预编译 world 库）；可在命令行 -DOpenCV_DIR=... 覆盖
if(NOT OpenCV_DIR)
    set(OpenCV_DIR "D:/Repos/Projects/CVEX/ThirdParty/opencv/opencv-4.13.0/build"
        CACHE PATH "OpenCV build directory")
endif()
find_package(OpenCV REQUIRED)

option(PS_USE_FFTW "Use FFTW3f for DCT/DFT (GPL; Anaconda build on this machine)" ON)

add_executable(photometric_stereo
    src/ps_main.cpp
    src/ps_core.cpp)

target_include_directories(photometric_stereo PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(photometric_stereo PRIVATE ${OpenCV_LIBS})

# derivate_gauss / derivate_vector_field 复刻
add_executable(deriv_tools
    src/deriv_main.cpp
    src/deriv_core.cpp)

target_include_directories(deriv_tools PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(deriv_tools PRIVATE ${OpenCV_LIBS})

if(PS_USE_FFTW)
    set(FFTW_ROOT "D:/ProgramData/Anaconda3/Library" CACHE PATH "FFTW root")
    find_path(FFTW_INCLUDE_DIR fftw3.h PATHS "${FFTW_ROOT}/include" NO_DEFAULT_PATH)
    find_library(FFTW3F_LIB fftw3f PATHS "${FFTW_ROOT}/lib" NO_DEFAULT_PATH)
    if(FFTW_INCLUDE_DIR AND FFTW3F_LIB)
        message(STATUS "Using FFTW3f: ${FFTW3F_LIB}")
        target_include_directories(photometric_stereo PRIVATE ${FFTW_INCLUDE_DIR})
        target_link_libraries(photometric_stereo PRIVATE ${FFTW3F_LIB})
        target_compile_definitions(photometric_stereo PRIVATE PS_USE_FFTW)
        if(WIN32)
            add_custom_command(TARGET photometric_stereo POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                        "${FFTW_ROOT}/bin/fftw3f.dll" "$<TARGET_FILE_DIR:photometric_stereo>")
        endif()
    else()
        message(STATUS "FFTW3f not found; falling back to OpenCV DCT/DFT")
        set(PS_USE_FFTW OFF)
    endif()
endif()

if(MSVC)
    target_compile_options(photometric_stereo PRIVATE
        /O2 /arch:AVX2 /utf-8 /openmp /EHsc /fp:precise)
    target_compile_options(deriv_tools PRIVATE
        /O2 /arch:AVX2 /utf-8 /openmp /EHsc /fp:precise)
    # 把 OpenCV world DLL 复制到 exe 旁边，避免运行时 PATH 问题
    file(GLOB _opencv_dlls "${OpenCV_DIR}/bin/Release/opencv_world*.dll")
    if(_opencv_dlls)
        add_custom_command(TARGET photometric_stereo POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    ${_opencv_dlls} "$<TARGET_FILE_DIR:photometric_stereo>")
        add_custom_command(TARGET deriv_tools POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    ${_opencv_dlls} "$<TARGET_FILE_DIR:deriv_tools>")
    endif()
endif()
