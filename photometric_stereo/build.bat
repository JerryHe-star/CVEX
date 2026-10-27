@echo off
rem 构建 photometric_stereo C++ 复刻实现。
rem OpenCV 路径写死为本机 4.13.0 预编译库；如不同请改 OpenCV_DIR。
setlocal
call "D:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat" >nul

cd /d "%~dp0"
set "OpenCV_DIR=D:/Repos/Projects/CVEX/ThirdParty/opencv/opencv-4.13.0/build"

cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -DOpenCV_DIR="%OpenCV_DIR%"
if errorlevel 1 exit /b 1

cmake --build build --config Release --target photometric_stereo deriv_tools -- /m
if errorlevel 1 exit /b 1

echo Built %~dp0build\Release\photometric_stereo.exe
echo Built %~dp0build\Release\deriv_tools.exe
