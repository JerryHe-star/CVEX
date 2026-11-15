@echo off
rem Run one example per HALCON category through the test executable.
rem vision_tests links vision_core; no HALCON runtime is required.
setlocal
cd /d "%~dp0"
if not exist out mkdir out
set "EXE=build\bin\Release\vision_tests.exe"

set "HALCON_IMG=C:\Users\Public\Documents\MVTec\HALCON-20.11-Steady\examples\images"
set "PS_IMG=%HALCON_IMG%\photometric_stereo"
set "DFF_IMG=%HALCON_IMG%\dff"

rem [1/4] 3d_reconstruction: photometric_stereo (4 images + light directions)
echo [1/4] photometric_stereo
if exist "%PS_IMG%\blister_back_01.png" (
  "%EXE%" ps ^
    --images "%PS_IMG%\blister_back_01.png" "%PS_IMG%\blister_back_02.png" ^
             "%PS_IMG%\blister_back_03.png" "%PS_IMG%\blister_back_04.png" ^
    --slants 41.4 42.6 41.7 40.9 --tilts 6.1 95.0 -176.1 -86.8 ^
    --result all --method poisson --preview ^
    --out out\blister --prefix blister
  if errorlevel 1 exit /b 1
) else (
  echo   skip: %PS_IMG% not found
)

rem [2/4] 3d_reconstruction: depth_from_focus (10 focus layers)
echo [2/4] depth_from_focus
if exist "%DFF_IMG%\focus_01.png" (
  "%EXE%" dff ^
    --images "%DFF_IMG%\focus_01.png" "%DFF_IMG%\focus_02.png" ^
             "%DFF_IMG%\focus_03.png" "%DFF_IMG%\focus_04.png" ^
             "%DFF_IMG%\focus_05.png" "%DFF_IMG%\focus_06.png" ^
             "%DFF_IMG%\focus_07.png" "%DFF_IMG%\focus_08.png" ^
             "%DFF_IMG%\focus_09.png" "%DFF_IMG%\focus_10.png" ^
    --filter highpass --selection next_maximum ^
    --depth-out out\focus_depth.bin --conf-out out\focus_conf.bin ^
    --depth-png out\focus_depth.png --conf-png out\focus_conf.png
  if errorlevel 1 exit /b 1
) else (
  echo   skip: %DFF_IMG% not found
)

rem [3/4] filter: derivate_gauss on one image
echo [3/4] derivate_gauss
if exist "%PS_IMG%\braille_01.png" (
  "%EXE%" deriv dg --image "%PS_IMG%\braille_01.png" ^
    --sigma 1.5 --component gradient --out out\braille_gradient.psr1
  if errorlevel 1 exit /b 1
) else (
  echo   skip: %PS_IMG%\braille_01.png not found
)

rem [4/4] morphology: selftest + one image operator
echo [4/4] morphology
"%EXE%" morph --selftest
if errorlevel 1 exit /b 1
if exist "%PS_IMG%\braille_01.png" (
  "%EXE%" morph --image "%PS_IMG%\braille_01.png" ^
    --threshold 0 80 --op closing_circle --radius 3.5 ^
    --out-mask out\braille_closing.png ^
    --out-runs out\braille_closing.txt --out-raw out\braille_closing.psr1
  if errorlevel 1 exit /b 1
) else (
  echo   skip: %PS_IMG%\braille_01.png not found
)

echo.
echo Outputs in %~dp0out
