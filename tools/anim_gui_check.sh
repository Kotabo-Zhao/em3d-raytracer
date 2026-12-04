#!/bin/sh
# anim_gui_check.sh — GUI 动画时间轴无头录制检查 (P10): em3d_studio --anim ID --record DIR,
# 核对 PNG 张数 = CLI 帧数、GUI 与 CLI 同 seed 校验和一致; 有 ffmpeg 时再合成 MP4。
#   sh tools/anim_gui_check.sh [build/em3d_studio] [build/em3d_cli] [ID] [OUTDIR]
set -e
GUI=${1:-build/em3d_studio}; CLI=${2:-build/em3d_cli}; ID=${3:-a03}; OUT=${4:-build/anim_rec}
rm -rf "$OUT"; mkdir -p "$OUT"
RUN="$GUI"
if [ "$(uname -s)" = "Linux" ] && [ -z "$DISPLAY" ]; then
    command -v xvfb-run >/dev/null 2>&1 || { echo "anim-gui-check: need xvfb-run"; exit 2; }
    RUN="env LIBGL_ALWAYS_SOFTWARE=1 xvfb-run -a -s \"-screen 0 1680x980x24\" $GUI"
fi
G=$(eval "$RUN --anim $ID --seed 7 --record $OUT/png" | grep '^\[anim\]')
C=$("$CLI" anim run "$ID" --seed 7)
echo "$G"; echo "cli: $C"
n_png=$(ls "$OUT"/png/frame_*.png | wc -l | tr -d ' ')
n_cli=$(echo "$C" | sed 's/^frames=\([0-9]*\).*/\1/')
h_gui=$(echo "$G" | sed 's/.*hash \([0-9a-f]*\)).*/\1/')
h_cli=$(echo "$C" | sed 's/.*hash=//')
[ "$n_png" = "$n_cli" ] || { echo "anim-gui-check: $n_png PNG vs $n_cli CLI frames"; exit 1; }
[ "$h_gui" = "$h_cli" ] || { echo "anim-gui-check: GUI hash $h_gui != CLI hash $h_cli"; exit 1; }
if command -v ffmpeg >/dev/null 2>&1; then sh "$(dirname "$0")/anim_record.sh" "$OUT/png" "$OUT/$ID.mp4"; fi
"$CLI" anim run "$ID" --seed 7 --html "$OUT/$ID.html" > /dev/null
echo "anim-gui-check: $n_png frames, GUI == CLI ($h_cli)"
