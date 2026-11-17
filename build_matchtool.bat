@echo off
setlocal EnableExtensions EnableDelayedExpansion
title Build MatchTool (from vision)

rem ============================================================
rem  Double-click this file to build MatchTool (Release x64)
rem  FROM THE VISION TREE:
rem      cmake -S vision -B vision\build-mfc
rem      cmake --build vision\build-mfc --target match_tool
rem
rem  The GUI sources still live in .\MatchTool\, but the matching
rem  family comes from vision\src\matching\ (vision_matching), and
rem  the old engines (shape_model*/line2Dup/ncc) are built once as
rem  vision_legacy by vision\MatchTool\CMakeLists.txt.
rem
rem  Optional argument: nopause  (do not wait for a keypress)
rem ============================================================

rem Always work from the folder containing this script
cd /d "%~dp0"
set "REPO=%~dp0"
set "VISION=%REPO%vision"
set "BUILD=%VISION%\build-mfc"
set "EXE=%BUILD%\bin\Release\match_tool.exe"
set "OpenCV_DIR=D:/Repos/Projects/CVEX/ThirdParty/opencv/opencv-4.13.0/build"
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"

echo ============================================================
echo   Build MatchTool  (Release ^| x64)   from vision
echo   Sources : %VISION%
echo   Build   : %BUILD%
echo ============================================================
echo.

if not exist "%VISION%\CMakeLists.txt" (
    echo [ERROR] vision project not found:
    echo         %VISION%\CMakeLists.txt
    goto :fail
)

rem ---------- 1. Locate a Visual Studio that has MFC ----------
rem match_tool is an MFC dialog app; VS2022 Community ships ATL only,
rem so prefer an install whose VC\Tools\MSVC\<ver>\atlmfc\lib\x64 exists.
set "VCVARS="
set "VS_DIR="

for %%D in (
    "%ProgramFiles%\Microsoft Visual Studio\18\Enterprise"
    "%ProgramFiles%\Microsoft Visual Studio\18\Professional"
    "%ProgramFiles%\Microsoft Visual Studio\18\Community"
    "D:\Program Files\Microsoft Visual Studio\18\Enterprise"
    "D:\Program Files\Microsoft Visual Studio\18\Professional"
    "D:\Program Files\Microsoft Visual Studio\18\Community"
    "%ProgramFiles%\Microsoft Visual Studio\2022\Enterprise"
    "%ProgramFiles%\Microsoft Visual Studio\2022\Professional"
    "%ProgramFiles%\Microsoft Visual Studio\2022\Community"
    "D:\Program Files\Microsoft Visual Studio\2022\Community"
) do (
    if not defined VCVARS if exist "%%~D\VC\Auxiliary\Build\vcvars64.bat" (
        for /d %%V in ("%%~D\VC\Tools\MSVC\*") do (
            if not defined VCVARS if exist "%%~V\atlmfc\lib\x64" (
                set "VCVARS=%%~D\VC\Auxiliary\Build\vcvars64.bat"
                set "VS_DIR=%%~D"
            )
        )
    )
)

rem Fallback: ask vswhere for the newest install, then test it for MFC.
if not defined VCVARS if exist "%VSWHERE%" (
    for /f "usebackq delims=" %%I in (`"!VSWHERE!" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do (
        if not defined VCVARS if exist "%%I\VC\Auxiliary\Build\vcvars64.bat" (
            for /d %%V in ("%%I\VC\Tools\MSVC\*") do (
                if not defined VCVARS if exist "%%~V\atlmfc\lib\x64" (
                    set "VCVARS=%%I\VC\Auxiliary\Build\vcvars64.bat"
                    set "VS_DIR=%%I"
                )
            )
        )
    )
)

if not defined VCVARS (
    echo [ERROR] Visual Studio with MFC ^(atlmfc^) not found.
    echo         Install VS 2022/2026 with "Desktop development with C++"
    echo         and the "C++ MFC for latest v143/v145 build tools" component.
    goto :fail
)

rem The CMake generator must match the toolset that has MFC.
set "GEN="
if not "!VS_DIR:\18\=!"=="!VS_DIR!"   set "GEN=Visual Studio 18 2026"
if not defined GEN if not "!VS_DIR:\2022\=!"=="!VS_DIR!" set "GEN=Visual Studio 17 2022"
if not defined GEN if not "!VS_DIR:\2019\=!"=="!VS_DIR!" set "GEN=Visual Studio 16 2019"
if not defined GEN (
    echo [ERROR] Cannot derive the CMake generator from: !VS_DIR!
    goto :fail
)

rem Prefer the CMake bundled with that Visual Studio: it is the only one
rem guaranteed to know the newer generators (VS18 needs CMake >= 4.2).
set "CMAKE=cmake"
set "CMAKE_VS=!VS_DIR!\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe"
if exist "!CMAKE_VS!" set "CMAKE=!CMAKE_VS!"

echo [1/3] Setting up MSVC environment ...
rem Redirect stderr too: some VsDevCmd.bat versions print a harmless vswhere
rem error when their pushd to the Installer folder fails.
call "!VCVARS!" >nul 2>&1
if errorlevel 1 (
    echo [ERROR] vcvars64.bat failed: !VCVARS!
    goto :fail
)
echo       !VCVARS!
echo       generator: !GEN!
echo       cmake    : !CMAKE!
echo.

rem ---------- 2. Configure + build (vision tree) ----------
echo [2/3] Configuring + building match_tool from vision, please wait ...
echo.
"!CMAKE!" -S "%VISION%" -B "%BUILD%" -G "!GEN!" -A x64 -DOpenCV_DIR="%OpenCV_DIR%" -DVISION_BUILD_MATCH_TOOL=ON
if errorlevel 1 goto :fail

"!CMAKE!" --build "%BUILD%" --config Release --target match_tool -- /m
if errorlevel 1 goto :fail

if not exist "%EXE%" (
    echo [ERROR] match_tool.exe not produced - is the MFC component installed?
    echo         See the CMake output above.
    goto :fail
)

rem ---------- 3. Result ----------
echo.
echo [3/3] Build succeeded:
for %%F in ("%EXE%") do echo       %%~fF    ^(%%~tF^)
echo.

if /i not "%~1"=="nopause" pause
exit /b 0

:fail
echo.
echo ******** BUILD FAILED ********
echo See the cmake/msbuild output above for the error line.
echo.
if /i not "%~1"=="nopause" pause
exit /b 1
