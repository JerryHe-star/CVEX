cmake_minimum_required(VERSION 3.11)
project(depth_from_focus CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release")
endif()

if(NOT OpenCV_DIR)
    set(OpenCV_DIR "D:/Repos/Projects/CVEX/ThirdParty/opencv/opencv-4.13.0/build"
        CACHE PATH "OpenCV build directory")
endif()
find_package(OpenCV REQUIRED)

add_executable(dff_tools
    src/dff_main.cpp
    src/dff_core.cpp)

target_include_directories(dff_tools PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(dff_tools PRIVATE ${OpenCV_LIBS})

if(MSVC)
    target_compile_options(dff_tools PRIVATE
        /O2 /arch:AVX2 /utf-8 /openmp /EHsc /fp:precise)
    file(GLOB _opencv_dlls "${OpenCV_DIR}/bin/Release/opencv_world*.dll")
    if(_opencv_dlls)
        add_custom_command(TARGET dff_tools POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    ${_opencv_dlls} "$<TARGET_FILE_DIR:dff_tools>")
    endif()
endif()
