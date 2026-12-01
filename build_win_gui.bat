@echo off
setlocal enabledelayedexpansion
set PATH=C:\msys64\ucrt64\bin;%PATH%
cd /d "%~dp0"
if "%1"=="clean" (
  if exist build rmdir /s /q build
  goto :eof
)
if "%1"=="test" (
  make test
  if errorlevel 1 exit /b 1
  goto :eof
)
make all
if errorlevel 1 exit /b 1
echo [OK] Built build\em3d_cli.exe — run "python web_ui\server.py" to launch the Web UI!
endlocal
