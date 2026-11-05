@echo off
setlocal
cd /d "%~dp0"
if not exist out mkdir out
set "IMG=C:\Users\Public\Documents\MVTec\HALCON-20.11-Steady\examples\images\dff"

build\Release\dff_tools.exe ^
  --images "%IMG%\focus_01.png" "%IMG%\focus_02.png" "%IMG%\focus_03.png" ^
           "%IMG%\focus_04.png" "%IMG%\focus_05.png" "%IMG%\focus_06.png" ^
           "%IMG%\focus_07.png" "%IMG%\focus_08.png" "%IMG%\focus_09.png" ^
           "%IMG%\focus_10.png" ^
  --filter highpass --selection next_maximum ^
  --depth-out out\focus_depth.bin --conf-out out\focus_conf.bin ^
  --depth-png out\focus_depth.png --conf-png out\focus_conf.png

echo Outputs in %~dp0out
