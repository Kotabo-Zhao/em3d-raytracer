#!/bin/sh
# gui_smoke.sh — 启动原生 GUI 渲染若干帧并截图, 检查非背景像素占比 (Linux 无显示器时自动套 xvfb-run)
BIN=${1:-build/em3d_studio}
OUT=${2:-${TMPDIR:-/tmp}/em3d_studio_smoke.ppm}
FRAMES=${FRAMES:-30}
if [ "$(uname -s)" = "Linux" ] && [ -z "$DISPLAY" ]; then
    command -v xvfb-run >/dev/null 2>&1 || { echo "gui-smoke: need xvfb-run (apt install xvfb)"; exit 2; }
    exec env LIBGL_ALWAYS_SOFTWARE=1 xvfb-run -a -s "-screen 0 1680x980x24" "$BIN" --smoke "$FRAMES" --shot "$OUT"
fi
exec "$BIN" --smoke "$FRAMES" --shot "$OUT"
