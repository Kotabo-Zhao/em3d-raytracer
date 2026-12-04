#!/bin/sh
# anim_record.sh — 把 GUI 录制的 PNG 序列 (frame_00000.png ...) 合成 MP4 或 GIF (P10 录屏导出)
#   sh tools/anim_record.sh DIR out.mp4 [fps]        (out 以 .gif 结尾时输出 GIF)
#   GUI 录制: 动画时间轴窗口 "录制 PNG 序列", 或无头: em3d_studio --anim a03 --record DIR
# ffmpeg 是可选外部工具, 不进核心依赖。
set -e
DIR=${1:?usage: anim_record.sh DIR out.mp4 [fps]}
OUT=${2:?usage: anim_record.sh DIR out.mp4 [fps]}
FPS=${3:-4}
command -v ffmpeg >/dev/null 2>&1 || { echo "anim_record: need ffmpeg (apt install ffmpeg / brew install ffmpeg)"; exit 2; }
ls "$DIR"/frame_*.png >/dev/null 2>&1 || { echo "anim_record: no frame_*.png in $DIR"; exit 2; }
case "$OUT" in
  *.gif) ffmpeg -loglevel error -y -framerate "$FPS" -pattern_type glob -i "$DIR/frame_*.png" \
             -vf "split[a][b];[a]palettegen[p];[b][p]paletteuse" "$OUT" ;;
  *)     ffmpeg -loglevel error -y -framerate "$FPS" -pattern_type glob -i "$DIR/frame_*.png" \
             -c:v libx264 -pix_fmt yuv420p "$OUT" ;;
esac
echo "anim_record: $(ls "$DIR"/frame_*.png | wc -l | tr -d ' ') frames -> $OUT"
