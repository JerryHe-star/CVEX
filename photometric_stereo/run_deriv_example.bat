@echo off
rem 示例：photometric_stereo -> derivate_vector_field，以及 derivate_gauss。
setlocal
set "OpenCV_DIR=D:/Repos/Projects/CVEX/ThirdParty/opencv/opencv-4.13.0/build"
set "PATH=%OpenCV_DIR%\bin\Release;%PATH%"

set "IMG=C:\Users\Public\Documents\MVTec\HALCON-20.11-Steady\examples\images\photometric_stereo"
if not exist "%IMG%\blister_back_01.png" set "IMG=%HALCONEXAMPLES%\images\photometric_stereo"

cd /d "%~dp0"

rem 先得到 Row/Col 梯度场（PSR1）
build\Release\photometric_stereo.exe ^
  --images "%IMG%\blister_back_01.png" "%IMG%\blister_back_02.png" "%IMG%\blister_back_03.png" "%IMG%\blister_back_04.png" ^
  --slants 41.4 42.6 41.7 40.9 --tilts 6.1 95.0 -176.1 -86.8 ^
  --result gradient --method poisson ^
  --out out\blister --prefix blister

rem 平均曲率（单通道图像）
build\Release\deriv_tools.exe dg ^
  --image "%IMG%\blister_back_01.png" --sigma 1.0 ^
  --component mean_curvature ^
  --out out\blister\blister_mean_curv.bin

rem 高斯曲率（photometric_stereo 产生的梯度场）
build\Release\deriv_tools.exe dvf ^
  --row-bin out\blister\blister_grad0.bin ^
  --col-bin out\blister\blister_grad1.bin ^
  --sigma 1.0 --component gauss_curvature ^
  --out out\blister\blister_gauss_curv.bin

echo Outputs:
echo   out\blister\blister_mean_curv.bin
echo   out\blister\blister_gauss_curv.bin
