@echo off
setlocal
set PATH=C:\msys64\ucrt64\bin;%PATH%
cd /d "%~dp0"
if not exist build mkdir build
gcc -O2 -std=c11 -Wall -Wextra -Wno-unused-parameter -DUNICODE -D_UNICODE -Iinclude -Isrc/core -Isrc/gui_win32 ^
  src/core/platform.c src/core/scene.c src/core/curved.c src/core/rt3.c ^
  src/core/channel.c src/core/models.c src/core/interf.c src/core/phy_legacy.c ^
  src/core/rawce.c src/core/ne_engine.c src/core/mimo_rx.c src/core/pdcch_rx.c ^
  src/core/nrldpc.c src/core/nr_phy.c ^
  src/gui_win32/main.c src/gui_win32/app.c src/gui_win32/glcore.c ^
  src/gui_win32/gfx.c src/gui_win32/render.c src/gui_win32/ui.c ^
  -o build\em3d_studio.exe -mwindows -municode -static-libgcc -lopengl32 -lgdi32 -luser32 -lcomdlg32 -ldwmapi -lm
if errorlevel 1 exit /b 1
echo [OK] Built build\em3d_studio.exe
endlocal
