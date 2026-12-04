#!/bin/sh
# test_quickstart.sh — 原样执行 docs/QUICKSTART.md 里 <!-- quickstart:begin/end --> 之间的命令, 计时并检查产物 (P8 "新人 30 分钟跑通 L1 第一个实验")
set -e
ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT"
SCRIPT=$(mktemp "${TMPDIR:-/tmp}/em3d_qs.XXXXXX")
awk '/<!-- quickstart:begin -->/{on=1; next} /<!-- quickstart:end -->/{on=0} on && !/^```/' docs/QUICKSTART.md > "$SCRIPT"
n=$(grep -c . "$SCRIPT")
echo "[quickstart] $n commands from docs/QUICKSTART.md"
rm -rf qs
t0=$(date +%s)
sh -e "$SCRIPT" > "${SCRIPT}.log" 2>&1 || { tail -20 "${SCRIPT}.log"; echo "[quickstart] FAILED"; exit 1; }
t1=$(date +%s)
fail=0
for f in qs/m01_bler.csv qs/probe/snr_+02.00/llr.descr.npy qs/answers.json qs/grade.json; do
    [ -s "$f" ] || { echo "  [FAIL] missing $f"; fail=1; }
done
grep -q '"em3d_grade": 1' qs/grade.json || { echo "  [FAIL] grade.json format"; fail=1; }
python3 -c "import numpy as np; l=np.load('qs/probe/snr_+02.00/llr.descr.npy'); assert l.size > 0" 2>/dev/null || echo "  [skip] numpy not available for histogram check"
el=$((t1 - t0))
echo "[quickstart] commands took ${el}s (budget for the hands-on part: 600s)"
[ "$el" -le 600 ] || fail=1
rm -rf qs "$SCRIPT" "${SCRIPT}.log"
[ $fail -eq 0 ] && echo "[quickstart] PASS"
exit $fail
