@echo off
rem Build the vision project:
rem   vision_core   static library (HALCON operator reproductions)
rem   vision_tests  test executable linked against vision_core
rem Requirements: Visual Studio 2022 x64, CMake, OpenCV 4.13 prebuilt.
rem Override the OpenCV path with:  build.bat -DOpenCV_DIR=...
setlocal
call "D:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat" >nul

cd /d "%~dp0"
set "OpenCV_DIR=D:/Repos/Projects/CVEX/ThirdParty/opencv/opencv-4.13.0/build"

cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -DOpenCV_DIR="%OpenCV_DIR%" %*
if errorlevel 1 exit /b 1

cmake --build build --config Release --target vision_tests -- /m
if errorlevel 1 exit /b 1

echo.
echo Built %~dp0build\lib\Release\vision_core.lib
echo Built %~dp0build\bin\Release\vision_tests.exe
