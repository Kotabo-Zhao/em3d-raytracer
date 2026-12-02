@echo off
REM Windows one-click build entry for em3d_studio.exe (Win32 + OpenGL 3.3 + Dear ImGui/ImPlot).
REM Kept ASCII-only: cmd.exe may run under GBK codepage.
setlocal
set PATH=C:\msys64\ucrt64\bin;%PATH%
cd /d "%~dp0"

REM MSYS2 ucrt64 ships mingw32-make.exe but usually no make.exe. Prefer make, fall back.
set "MK=make"
where make >nul 2>nul || set "MK=mingw32-make"

if /i "%1"=="clean" (
  %MK% clean
  goto :eof
)
if /i "%1"=="test" (
  %MK% test
  if errorlevel 1 exit /b 1
  goto :eof
)

%MK% WINCC=gcc WINCXX=g++ -j8 win64
if errorlevel 1 exit /b 1
echo [OK] Built build\em3d_studio.exe
endlocal
