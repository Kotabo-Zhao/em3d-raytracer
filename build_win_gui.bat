@echo off
REM Windows one-click build entry (MSYS2 ucrt64 GCC, zero third-party deps).
REM Kept ASCII-only: cmd.exe may run under GBK codepage.
setlocal
set PATH=C:\msys64\ucrt64\bin;%PATH%
cd /d "%~dp0"

REM Most installs ship mingw32-make.exe but no make.exe. Prefer make, fall back.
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

%MK% all
if errorlevel 1 (
  echo BUILD FAILED
  exit /b 1
)
echo [OK] Built build\em3d_cli.exe and build\em3d_server.exe
echo [OK] Next: build\em3d_server.exe        then open http://127.0.0.1:8080/
endlocal
