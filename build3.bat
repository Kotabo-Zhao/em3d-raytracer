@echo off
REM 3D 电磁波射线追踪模拟器 构建脚本 (MSYS2 ucrt64 GCC, 零第三方依赖)
setlocal
set PATH=C:\msys64\ucrt64\bin;%PATH%
cd /d "%~dp0"

set CC=gcc
set CFLAGS=-O2 -std=c11 -Wall -Wextra -Wno-unused-parameter -Isrc3 -municode -DUNICODE -D_UNICODE
set TCFLAGS=-O2 -std=c11 -Wall -Wextra -Wno-unused-parameter -Isrc3 -DUNICODE -D_UNICODE
set LIBS=-lopengl32 -lgdi32 -luser32 -lcomdlg32 -mwindows
set WRAP=-Wl,--wrap=malloc,--wrap=calloc,--wrap=realloc,--wrap=free

if "%1"=="clean" (
  del /q em3d.exe 2>nul
  del /q src3\*.o 2>nul
  echo cleaned
  goto :eof
)

REM 重构后旧测试已移出 tests/, 单元测试改由新核心库 (libem3d_core.a) 承担.
REM make 未安装时退回 mingw32-make —— MSYS2 ucrt64 通常只带后者.
set "MK=make"
where make >nul 2>nul || set "MK=mingw32-make"

if "%1"=="test" (
  %MK% test
  if errorlevel 1 exit /b 1
  goto :eof
)

echo Building em3d.exe ...
%CC% %CFLAGS% src3\main.c src3\app.c src3\gfx.c src3\glcore.c src3\scene.c src3\rt3.c src3\render.c src3\ui.c src3\models.c src3\channel.c src3\interf.c src3\phy.c src3\curved.c src3\nr.c src3\nrldpc.c -o em3d.exe %LIBS%
if errorlevel 1 (
  echo BUILD FAILED
  exit /b 1
)
echo OK: em3d.exe
endlocal