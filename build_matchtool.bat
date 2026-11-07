@echo off
setlocal EnableExtensions EnableDelayedExpansion
title Build MatchTool

rem ============================================================
rem  Double-click this file to build MatchTool (Release x64).
rem  Optional argument: nopause  (do not wait for a keypress)
rem ============================================================

rem Always work from the folder containing this script
cd /d "%~dp0"
set "REPO=%~dp0"
set "PROJ=%REPO%build-mfc\MatchTool\match_tool.vcxproj"
set "EXE=%REPO%build-mfc\MatchTool\Release\match_tool.exe"
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"

echo ============================================================
echo   Build MatchTool  (Release ^| x64)
echo   Project: %PROJ%
echo ============================================================
echo.

if not exist "%PROJ%" (
    echo [ERROR] Project file not found:
    echo         %PROJ%
    goto :fail
)

rem ---------- 1. Locate Visual Studio ----------
set "VCVARS="
for %%D in (
    "%ProgramFiles%\Microsoft Visual Studio\2022\Enterprise"
    "%ProgramFiles%\Microsoft Visual Studio\2022\Professional"
    "%ProgramFiles%\Microsoft Visual Studio\2022\Community"
    "%ProgramFiles%\Microsoft Visual Studio\18\Enterprise"
    "%ProgramFiles%\Microsoft Visual Studio\18\Professional"
    "%ProgramFiles%\Microsoft Visual Studio\18\Community"
    "D:\Program Files\Microsoft Visual Studio\18\Professional"
    "D:\Program Files\Microsoft Visual Studio\2022\Community"
) do (
    if not defined VCVARS if exist "%%~D\VC\Auxiliary\Build\vcvars64.bat" set "VCVARS=%%~D\VC\Auxiliary\Build\vcvars64.bat"
)

if defined VCVARS goto :vcvars_ready
if not exist "%VSWHERE%" goto :vcvars_ready

rem Fallback: ask vswhere (note: "!VSWHERE!" avoids the "(x86)" parenthesis
rem being expanded during block parsing)
for /f "usebackq delims=" %%I in (`"!VSWHERE!" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do (
    if exist "%%I\VC\Auxiliary\Build\vcvars64.bat" set "VCVARS=%%I\VC\Auxiliary\Build\vcvars64.bat"
)

:vcvars_ready
if not defined VCVARS (
    echo [ERROR] Visual Studio ^(vcvars64.bat^) not found.
    echo         Install VS 2022 or newer with the "Desktop development with C++" workload.
    goto :fail
)

echo [1/3] Setting up MSVC environment ...
rem Redirect stderr too: VS18's VsDevCmd.bat prints a harmless vswhere error
rem on machines where its pushd to the Installer folder fails.
call "%VCVARS%" >nul 2>&1
if errorlevel 1 (
    echo [ERROR] vcvars64.bat failed: %VCVARS%
    goto :fail
)
echo       %VCVARS%
echo.

set "MSBUILD=%VSINSTALLDIR%MSBuild\Current\Bin\MSBuild.exe"
if not exist "%MSBUILD%" set "MSBUILD=msbuild"

rem ---------- 2. Build ----------
echo [2/3] Building, please wait ...
echo.
"%MSBUILD%" "%PROJ%" /p:Configuration=Release /p:Platform=x64 /v:minimal /nologo /m
if errorlevel 1 goto :fail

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
echo See the msbuild output above for the error line.
echo.
if /i not "%~1"=="nopause" pause
exit /b 1
