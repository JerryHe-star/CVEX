@echo off
rem Build the matching family (vision_matching + the three comparison tools).
rem Configures the project first if needed; same toolchain as build.bat.
setlocal
call "D:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat" >nul

cd /d "%~dp0"
set "OpenCV_DIR=D:/Repos/Projects/CVEX/ThirdParty/opencv/opencv-4.13.0/build"

cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -DOpenCV_DIR="%OpenCV_DIR%" %*
if errorlevel 1 exit /b 1

cmake --build build --config Release --target vision_matching -- /m
if errorlevel 1 exit /b 1
cmake --build build --config Release --target matchTest planarDeformTest morphTest -- /m
if errorlevel 1 exit /b 1

echo.
echo Built %~dp0build\lib\Release\vision_matching.lib
echo Built %~dp0build\bin\Release\matchTest.exe / planarDeformTest.exe / morphTest.exe
