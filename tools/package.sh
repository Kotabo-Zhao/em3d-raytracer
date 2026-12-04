#!/bin/sh
# package.sh — 打安装包 (P8)。在已编译的 build/ 上运行:
#   Linux:   em3d-<ver>-linux-<arch>.tar.gz + em3d_<ver>_<debarch>.deb (有 dpkg-deb 时)
#   macOS:   em3d-<ver>-macos-<arch>.tar.gz
#   Windows: em3d-<ver>-windows-x86_64.zip (交叉编译的 em3d_studio.exe, 参数 --windows)
# 包内: bin/ (em3d_cli, em3d_studio), lib/libem3d.so (Python 绑定用), include/em3d, share/em3d/{python,labs,docs}
set -e
ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT"
B=${BUILD_DIR:-build}
OUTDIR=$B/packages
VER=$(git describe --tags --always --dirty 2>/dev/null | sed 's/^v//' || echo 0.0.0)
mkdir -p "$OUTDIR"
stage_common() {   # $1 = staging root
    mkdir -p "$1/share/em3d/python" "$1/share/em3d/labs" "$1/share/em3d/docs"
    cp tools/em3d.py "$1/share/em3d/python/"
    cp -r labs/README.md labs/edu "$1/share/em3d/labs/"
    cp README.md docs/*.md "$1/share/em3d/docs/"
    [ -f LICENSE ] && cp LICENSE "$1/share/em3d/" || true
}
if [ "$1" = "--windows" ]; then
    [ -f "$B/em3d_studio.exe" ] || { echo "package: build $B/em3d_studio.exe first (make win64)"; exit 2; }
    S=$(mktemp -d)/em3d-$VER-windows-x86_64
    mkdir -p "$S/bin"; cp "$B/em3d_studio.exe" "$S/bin/"; stage_common "$S"
    (cd "$(dirname "$S")" && rm -f "$ROOT/$OUTDIR/$(basename "$S").zip" && python3 -m zipfile -c "$ROOT/$OUTDIR/$(basename "$S").zip" "$(basename "$S")")
    echo "[package] $OUTDIR/$(basename "$S").zip"
    exit 0
fi
OS=$(uname -s | tr 'A-Z' 'a-z'); [ "$OS" = darwin ] && OS=macos
ARCH=$(uname -m)
[ -x "$B/em3d_cli" ] || { echo "package: build $B/em3d_cli first (make all)"; exit 2; }
S=$(mktemp -d)/em3d-$VER-$OS-$ARCH
mkdir -p "$S/bin" "$S/lib" "$S/include"
cp "$B/em3d_cli" "$S/bin/"
[ -x "$B/em3d_studio" ] && cp "$B/em3d_studio" "$S/bin/" || echo "[package] note: no GUI binary (make gui), packaging CLI only"
[ -f "$B/libem3d.so" ] && cp "$B/libem3d.so" "$S/lib/"
cp -r include/em3d "$S/include/"
stage_common "$S"
tar -C "$(dirname "$S")" -czf "$OUTDIR/$(basename "$S").tar.gz" "$(basename "$S")"
echo "[package] $OUTDIR/$(basename "$S").tar.gz"
if [ "$OS" = linux ] && command -v dpkg-deb >/dev/null 2>&1; then
    DA=$(dpkg --print-architecture 2>/dev/null || echo amd64)
    DV=$(echo "$VER" | sed 's/[^0-9A-Za-z.+~-]/./g'); case "$DV" in [0-9]*) ;; *) DV="0.0.0+$DV" ;; esac
    D=$(mktemp -d)/em3d_${DV}_$DA
    mkdir -p "$D/DEBIAN" "$D/usr"
    cp -r "$S/bin" "$S/include" "$S/share" "$D/usr/"
    [ -d "$S/lib" ] && cp -r "$S/lib" "$D/usr/"
    DEPS="libc6"; [ -x "$S/bin/em3d_studio" ] && DEPS="$DEPS, libglfw3, libgl1"
    cat > "$D/DEBIAN/control" <<CTL
Package: em3d
Version: $DV
Architecture: $DA
Maintainer: em3d-raytracer <noreply@users.noreply.github.com>
Depends: $DEPS
Section: science
Priority: optional
Description: 3D EM ray tracing + 5G NR PHY teaching platform
 CLI (em3d_cli), native GUI (em3d_studio), course modules, fault-injection
 problems and auto-grading (em3d_cli edu ...).
CTL
    dpkg-deb --root-owner-group --build "$D" "$OUTDIR/em3d_${DV}_$DA.deb" >/dev/null
    echo "[package] $OUTDIR/em3d_${DV}_$DA.deb"
fi
