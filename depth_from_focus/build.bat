@echo off
setlocal
cd /d "%~dp0"
if not exist build mkdir build
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
if errorlevel 1 exit /b 1
cmake --build build --config Release --target dff_tools
if errorlevel 1 exit /b 1
echo Built %~dp0build\Release\dff_tools.exe
