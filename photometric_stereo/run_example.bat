@echo off
rem 运行示例：blister 4 幅图，poisson。
setlocal
set "OpenCV_DIR=D:/Repos/Projects/CVEX/ThirdParty/opencv/opencv-4.13.0/build"
set "PATH=%OpenCV_DIR%\bin\Release;%PATH%"

set "IMG=C:\Users\Public\Documents\MVTec\HALCON-20.11-Steady\examples\images\photometric_stereo"
if not exist "%IMG%\blister_back_01.png" set "IMG=%HALCONEXAMPLES%\images\photometric_stereo"

cd /d "%~dp0"
build\Release\photometric_stereo.exe ^
  --images "%IMG%\blister_back_01.png" "%IMG%\blister_back_02.png" "%IMG%\blister_back_03.png" "%IMG%\blister_back_04.png" ^
  --slants 41.4 42.6 41.7 40.9 --tilts 6.1 95.0 -176.1 -86.8 ^
  --result all --method poisson --preview ^
  --out out\blister --prefix blister
