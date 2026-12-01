@echo off
setlocal
set PATH=C:\msys64\ucrt64\bin;%PATH%
cd /d "%~dp0"
make WINCC=gcc WINCXX=g++ -j8 win64
if errorlevel 1 exit /b 1
echo [OK] Built build\em3d_studio.exe
endlocal
