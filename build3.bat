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

if "%1"=="test" (
  echo === scene ===
  %CC% %TCFLAGS% tests\test_scene.c src3\scene.c src3\curved.c -o test_scene.exe -lgdi32 -luser32 && test_scene.exe
  echo === rt3 ===
  %CC% %TCFLAGS% tests\test_rt3.c tests\stub_scene.c src3\rt3.c -o test_rt3.exe -lgdi32 -luser32 && test_rt3.exe
  echo === perf ===
  %CC% %TCFLAGS% tests\test_perf.c tests\stub_scene.c src3\rt3.c -o test_perf.exe -lgdi32 -luser32 %WRAP% && test_perf.exe
  echo === models ===
  %CC% %TCFLAGS% tests\test_models.c src3\models.c -o test_models.exe && test_models.exe
  echo === channel ===
  %CC% %TCFLAGS% tests\test_channel.c tests\stub_scene.c src3\rt3.c src3\channel.c -o test_channel.exe -lgdi32 -luser32 && test_channel.exe
  if exist tests\test_diff.c (
    echo === diffraction ===
    %CC% %TCFLAGS% tests\test_diff.c src3\scene.c src3\curved.c src3\rt3.c src3\channel.c -o test_diff.exe -lgdi32 -luser32 && test_diff.exe
  )
  if exist tests\test_interf.c (
    echo === interference ===
    %CC% %TCFLAGS% tests\test_interf.c src3\interf.c src3\rt3.c src3\scene.c src3\curved.c src3\channel.c -o test_interf.exe -lgdi32 -luser32 && test_interf.exe
  )
  if exist tests\test_phy.c (
    echo === phy ber ===
    %CC% %TCFLAGS% tests\test_phy.c src3\phy.c src3\rt3.c src3\scene.c src3\curved.c src3\channel.c -o test_phy.exe -lgdi32 -luser32 && test_phy.exe
  )
  if exist tests\test_curved.c (
    echo === curved ===
    %CC% %TCFLAGS% tests\test_curved.c src3\curved.c src3\scene.c -o test_curved.exe -lgdi32 -luser32 && test_curved.exe
  )
  if exist tests\test_nr.c (
    echo === nr ===
    %CC% %TCFLAGS% tests\test_nr.c src3\nr.c src3\nrldpc.c -o test_nr.exe && test_nr.exe
  )
  if exist tests\test_ui.c (
    echo === ui ===
    %CC% %TCFLAGS% tests\test_ui.c src3\models.c src3\phy.c -o test_ui.exe -lgdi32 -luser32 && test_ui.exe
  )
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