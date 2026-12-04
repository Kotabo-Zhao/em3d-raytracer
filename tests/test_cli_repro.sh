#!/bin/sh
# test_cli_repro.sh — em3d_cli 配置文件 / 元数据 / 可复现性的端到端测试
# 用法: sh tests/test_cli_repro.sh build/em3d_cli     (make test 会自动调用)
# 验收口径: 同一配置文件可逐字节复现 CLI 输出; 每份输出带 git 哈希与配置哈希; BLER 点带置信区间。
CLI=${1:-build/em3d_cli}
case "$CLI" in /*) ;; *) CLI="$(pwd)/$CLI" ;; esac
SRC_ROOT=$(cd "$(dirname "$0")/.." && pwd)
T=$(mktemp -d "${TMPDIR:-/tmp}/em3d_cli_test.XXXXXX") || exit 1
trap 'rm -rf "$T"' EXIT
cd "$T" || exit 1
pass=0; fail=0
check() { # check "name" cmd...
    name=$1; shift
    if "$@" >/dev/null 2>&1; then pass=$((pass + 1)); echo "  [PASS] $name"
    else fail=$((fail + 1)); echo "  [FAIL] $name"; fi
}
echo "=== test_cli_repro: $CLI ==="

"$CLI" nr-sweep --chan tdl_c --snr 6:3:12 --ntb 6 --mcs 9 --prb 6 --set ldpc_max_iter=10 \
       --save-config run.json --out a.csv >/dev/null 2>&1
"$CLI" nr-sweep --config run.json --out b.csv >/dev/null 2>&1
check "nr-sweep: --config of saved config reproduces output byte-for-byte" cmp a.csv b.csv
"$CLI" nr-sweep --config run.json --out - > c.csv 2>/dev/null
check "nr-sweep: output to stdout identical to --out file" cmp a.csv c.csv
check "meta: first line carries git, command, cfg_hash, seed and full config" \
    sh -c "head -1 a.csv | grep -Eq '^# em3d git=[^ ]+ command=nr-sweep cfg_hash=[0-9a-f]{16} seed=[0-9]+ config=\{.*\"ldpc_max_iter\":10'"
check "meta: saved config is the same config embedded in the output" \
    sh -c "head -1 a.csv | grep -q '\"snr\":\[6,3,12\]'"
check "nr-sweep: CI columns present, lo <= bler <= hi on every row" \
    sh -c "awk -F, 'NR==2{ok=(\$10==\"n_err\" && \$11==\"bler_lo95\")} NR>2{n++; if(!(\$11<=\$2 && \$2<=\$12)) ok=0} END{exit !(ok && n==3)}' a.csv"
"$CLI" nr-sweep --config run.json --seed 7 --out d.csv >/dev/null 2>&1
check "seed: --seed overrides the config and changes cfg_hash" \
    sh -c "test \"\$(head -1 a.csv | cut -d' ' -f5)\" != \"\$(head -1 d.csv | cut -d' ' -f5)\" && head -1 d.csv | grep -q ' seed=7 '"
"$CLI" nr-sweep --config run.json --out e.csv --save-config run2.json >/dev/null 2>&1
check "save-config: re-saving a loaded config is a fixed point" sh -c "sed 's/e.csv/a.csv/' run2.json | cmp - run.json"

"$CLI" nr-sweep --chan tdl_c --snr -4:4:0 --mcs 9 --prb 6 --ntb 4 --min-err 5 --max-tb 64 --out s.csv >/dev/null 2>&1
check "stop rule: every point runs >= ntb and <= max_tb TBs, stops after >= min_err errors" \
    sh -c "awk -F, 'NR>2{n++; if(\$9<4 || \$9>64 || (\$9<64 && \$10<5)) bad=1} END{exit !(n==2 && !bad)}' s.csv"

"$CLI" nr-sweep --chan awgn --snr 10:1:10 --ntb 4 --mcs 5 --prb 4 --dump dmp >/dev/null 2>&1
check "dump: CE / EQ / LLR probes written as .npy with meta.json" \
    sh -c "ls dmp/snr_+10.00/ce.h_est.npy dmp/snr_+10.00/eq.s_hat.npy dmp/snr_+10.00/llr.descr.npy dmp/snr_+10.00/meta.json && head -c 6 dmp/snr_+10.00/llr.raw.npy | tail -c 5 | grep -q NUMPY"

"$CLI" probe --scene tdl_a --freq 3.5 --save-config p.json --out p1.csv >/dev/null 2>&1
"$CLI" probe --config p.json --out p2.csv >/dev/null 2>&1
check "probe: config reproduces output byte-for-byte" cmp p1.csv p2.csv
"$CLI" ldpc-quant --ntb 2 --seed 11 --out q1.csv >/dev/null 2>&1
"$CLI" ldpc-quant --ntb 2 --seed 11 --out q2.csv >/dev/null 2>&1
check "demo commands: --seed accepted, deterministic, meta line present" \
    sh -c "cmp q1.csv q2.csv && head -1 q1.csv | grep -q '^# em3d git=.* command=ldpc-quant .* seed=11 '"

printf '{\n  "em3d_config": 1,\n  "command": "nr-sweep",\n  "nr": {"mcs": 14, "ce_mod": "ls"}\n}\n' > bad.json
"$CLI" nr-sweep --config bad.json > /dev/null 2> err.txt; rc=$?
check "errors: unknown field rejected with exit 2 and line:col" sh -c "test $rc -eq 2 && grep -q '4:21: unknown NrCfg field \"ce_mod\"' err.txt"
"$CLI" probe --config run.json > /dev/null 2> err.txt; rc=$?
check "errors: config for another command rejected" sh -c "test $rc -eq 2 && grep -q 'not \"probe\"' err.txt"
"$CLI" nr-sweep --mcs 9 --nosuch 1 > /dev/null 2>&1; rc=$?
check "errors: unknown option rejected (no silent typos)" test $rc -eq 2
"$CLI" config-schema > schema.json 2>/dev/null
check "config-schema: prints all NrCfg fields with defaults" sh -c "grep -q '\"seed\": 20261201' schema.json && grep -q '\"ce_mode\": \"lmmse\"' schema.json"

# P1: nr-grid 资源网格
"$CLI" nr-grid --dmrs-type 2 --add-pos 2 --set ptrs_en=1 --set n_prb=10 --save-config g.json --out g1.csv --dump gd >/dev/null 2>&1
"$CLI" nr-grid --config g.json --out g2.csv >/dev/null 2>&1
check "nr-grid: config reproduces output byte-for-byte (grid params saved in run)" cmp g1.csv g2.csv
check "nr-grid: RE accounting adds up (14 x 120 RE) and DM-RS/PT-RS present" \
    awk -F, '$1=="total"{ if ($3+$4+$5+$6+$7 != 14*120 || $5 == 0 || $6 == 0) exit 1; ok=1 } END{ exit !ok }' g1.csv
check "nr-grid: --dump writes grid_type.npy and tx_slot.npy" sh -c "test -s gd/grid_type.npy && test -s gd/tx_slot.npy"
"$CLI" nr-grid --l0 5 --out - > /dev/null 2>&1; rc=$?
check "nr-grid: invalid dmrs-TypeA-Position rejected with exit 2" test $rc -eq 2

# P2: TR 38.901 信道 / 路损
"$CLI" chan-model --chan tdl-d --ds 50 --fd 200 --save-config cm.json --out cm1.csv >/dev/null 2>&1
"$CLI" chan-model --config cm.json --out cm2.csv >/dev/null 2>&1
check "chan-model: config reproduces output byte-for-byte" cmp cm1.csv cm2.csv
check "chan-model: tdl-d has 14 taps, LOS first, fading ACF within 0.05 of J0" \
    awk -F, '$1=="tap"{n++; if ($2==0 && $5!=1) bad=1} $1=="acf"{d=$4-$5; if (d<0) d=-d; if (d>=0.05) bad=1; a++} END{ exit !(n==14 && a>0 && !bad) }' cm1.csv
"$CLI" chan-model --chan cdl-b --out cdl.csv >/dev/null 2>&1
check "chan-model: cdl-b lists 23 clusters and 460 rays" sh -c "test \$(grep -c '^cluster,' cdl.csv) -eq 23 && test \$(grep -c '^ray,' cdl.csv) -eq 460"
"$CLI" pathloss --scen umi --freq 28 --out pl.csv >/dev/null 2>&1
check "pathloss: NLOS >= LOS, 0 <= P_LOS <= 1 on every row" \
    awk -F, 'NR>2{ if ($3 < $2 || $4 < 0 || $4 > 1) bad=1; n++ } END{ exit !(n==41 && !bad) }' pl.csv
"$CLI" nr-sweep --chan cdl-c --ds 100 --snr 20:5:25 --ntb 3 --mcs 5 --prb 6 --out cs.csv >/dev/null 2>&1
check "nr-sweep: runs on TR 38.901 cdl-c (meta records ds_ns)" sh -c "grep -q '\"ds_ns\":100' cs.csv && test \$(grep -vc '^#' cs.csv) -eq 3"
"$CLI" nr-sweep --chan tdl-f --out - >/dev/null 2>&1; rc=$?
check "nr-sweep: unknown 38.901 model rejected with exit 2" test $rc -eq 2

# P3: 接收机全链路
"$CLI" sync-sweep --chan tdl-c --snr -9:9:9 --trials 30 --save-config ss.json --out ss1.csv >/dev/null 2>&1
"$CLI" sync-sweep --config ss.json --out ss2.csv >/dev/null 2>&1
check "sync-sweep: config reproduces output byte-for-byte" cmp ss1.csv ss2.csv
check "sync-sweep: capture rate rises with SNR, 9 dB -> 100%, CI brackets rate" \
    awk -F, 'NR>2{ if ($4 < prev || $5 > $4 || $6 < $4) bad=1; prev=$4; last=$4; n++ } END{ exit !(n==3 && last==1 && !bad) }' ss1.csv
"$CLI" ce-stats --snr 0:20:20 --ntb 4 --set n_prb=6 --out ce.csv >/dev/null 2>&1
check "ce-stats: 3 estimators x 2 SNR, LMMSE < LS NMSE at every SNR" \
    awk -F, 'NR>2{ m[$1","$2]=$4; n++ } END{ exit !(n==6 && m["0.00,lmmse"] < m["0.00,ls"] && m["20.00,lmmse"] < m["20.00,ls"]) }' ce.csv
"$CLI" olla --ntb 60 --set n_prb=6 --set snr_db=14 --bias 3 --out ol.csv >/dev/null 2>&1
check "olla: offset turns positive under a +3 dB optimistic SINR estimate" \
    awk -F, '/^# summary/{ split($0, a, "final_offset_db="); if (a[2] + 0 > 0) ok=1 } END{ exit !ok }' ol.csv
"$CLI" olla --target 1.5 --out - >/dev/null 2>&1; rc=$?
check "olla: invalid target rejected with exit 2" test $rc -eq 2

# P4: 射频与数字前端
"$CLI" rf-chain --bo 10:2:14 --seed 1 --save-config rf.json --out rf1.csv >/dev/null 2>&1
"$CLI" rf-chain --config rf.json --out rf2.csv >/dev/null 2>&1
check "rf-chain: config reproduces output byte-for-byte" cmp rf1.csv rf2.csv
check "rf-chain: 3 backoffs x (no DPD, DPD); EVM falls with backoff; DPD improves ACLR at 12 and 14 dB" \
    awk -F, 'NR>2{ e[$1","$2]=$3; a[$1","$2]=$5; n++ } END{ exit !(n==6 && e["10.00,0"] > e["12.00,0"] && e["12.00,0"] > e["14.00,0"] && a["12.00,1"] > a["12.00,0"] + 5 && a["14.00,1"] > a["14.00,0"] + 10) }' rf1.csv
"$CLI" rf-chain --bo 20:1:20 --dpd off --sfo 20 --comp --iq-gain 0.5 --iq-phase 3 --dc 0.01,0 --out rf3.csv >/dev/null 2>&1
check "rf-chain: SFO 20 ppm estimated within 0.2 ppm, IRR 28.2 dB, DC 0.01 recovered, compensation lowers EVM" \
    awk -F, 'NR>2{ d=$13-20; if (d<0) d=-d; ok = (d < 0.2 && $10 > 28.1 && $10 < 28.3 && $11 > 0.0098 && $11 < 0.0102 && $4 < $3) } END{ exit !ok }' rf3.csv
"$CLI" rf-chain --bo 12:1:12 --psd 256 --out rfp.csv >/dev/null 2>&1
check "rf-chain: --psd writes 256 bins with both DPD columns, peak in band" \
    awk -F, 'NR>2{ n++; if ($2 > m) { m=$2; f=$1 } if (NR==3) m=$2 } END{ exit !(n==256 && f > -0.1 && f < 0.1) }' rfp.csv
"$CLI" rf-chain --pn bogus --out - >/dev/null 2>&1; rc=$?
check "rf-chain: unknown phase-noise template rejected with exit 2" test $rc -eq 2

# P5: 定点与实现
"$CLI" fx-table --prb 273 --set scs_khz=30 --save-config fxt.json --out fxt1.csv >/dev/null 2>&1
"$CLI" fx-table --config fxt.json --out fxt2.csv >/dev/null 2>&1
check "fx-table: config reproduces output; 8 modules with formats and positive cycle budgets" \
    sh -c "cmp -s fxt1.csv fxt2.csv && test \$(grep -c '^\(fft\|cnu\|cordic\|llr\|mmse2x2\|cic\|crc\|scrambler\),' fxt1.csv) -eq 8"
"$CLI" fx-vectors --dir vec1 --n 64 --out fv.csv >/dev/null 2>&1
"$CLI" fx-vectors --dir vec2 --n 64 --out - >/dev/null 2>&1
check "fx-vectors: 18 .vec files (incl. fft_tw / cordic_rom ROMs), all ok, deterministic across runs" \
    sh -c "test \$(ls vec1/*.vec | wc -l) -eq 18 && ! grep -q error fv.csv && diff -r vec1 vec2 >/dev/null && head -1 vec1/fft_in.vec | grep -q '^// em3d-vec v1 module=fft fields=2 rows=64 fmt=s16.15'"
"$CLI" fx-vectors --dir vec3 --module bogus --out - >/dev/null 2>&1; rc=$?
check "fx-vectors: unknown module rejected with exit 2" test $rc -eq 2
"$CLI" fx-loss --snr 8.5:0.25:10 --ntb 60 --out fl.csv >/dev/null 2>&1
check "fx-loss: default fixed-point profile loses <= 0.2 dB at BLER 0.1" \
    awk '/^# summary/{ split($0, a, "loss_db="); v = a[2] + 0; if (v < 0) v = -v; if (v <= 0.2 && a[2] != "nan") ok = 1 } END{ exit !ok }' fl.csv
"$CLI" fx-loss --snr 8.5:0.5:11 --ntb 60 --adc 6 --qbits 4 --qfrac 1 --out fl4.csv >/dev/null 2>&1
check "fx-loss: 4-bit LLR + 6-bit ADC profile shows a visible loss (> 0.5 dB)" \
    awk '/^# summary/{ split($0, a, "loss_db="); if (a[2] + 0 > 0.5) ok = 1 } END{ exit !ok }' fl4.csv

# P6: 系统级
"$CLI" sls --rings 1 --ue 4 --tti 120 --save-config sls.json --out s1.csv >/dev/null 2>&1
"$CLI" sls --config sls.json --out s2.csv >/dev/null 2>&1
check "sls: config reproduces output; rr/pf/maxci rows; PF beats RR on mean and 5% edge" \
    sh -c "cmp -s s1.csv s2.csv && awk -F, '\$1==\"rr\"{r=\$2; re=\$4} \$1==\"pf\"{p=\$2; pe=\$4} \$1==\"maxci\"{m=\$2} END{exit !(p>r && pe>re && m>p)}' s1.csv"
"$CLI" sls --geo --per-ue --out su.csv >/dev/null 2>&1
check "sls: --geo --per-ue writes 570 UE rows (19 sites x 3 x 10) with cells 0..56" \
    awk -F, 'NR>2{ n++; if ($5 < 0 || $5 > 56) bad = 1 } END{ exit !(n == 570 && !bad) }' su.csv
"$CLI" sls --geo --tilt-sweep 0:4:20 --obj geo --out st.csv >/dev/null 2>&1
check "sls: tilt sweep picks an interior optimum (network-planning loop)" \
    awk '/^# summary/{ split($0, a, "best_tilt_deg="); v = a[2] + 0; if (v > 0 && v < 20) ok = 1 } END{ exit !ok }' st.csv
"$CLI" sls --rings 3 --out - >/dev/null 2>&1; rc=$?
check "sls: 3 rings rejected with exit 2" test $rc -eq 2
"$CLI" sls --sched bogus --out - >/dev/null 2>&1; rc=$?
check "sls: unknown scheduler rejected with exit 2" test $rc -eq 2

# P7: 教学平台 (课程模块 / 排障题库 / 学员插槽动态库 / 一键评分)
"$CLI" edu modules --out em.txt >/dev/null 2>&1
check "edu: >= 12 course modules listed" awk 'END{ exit !(NR >= 12) }' em.txt
"$CLI" edu problems --out ep.txt >/dev/null 2>&1
check "edu: >= 15 troubleshooting problems + root-cause list" sh -c "test \$(grep -c '^F[0-9]' ep.txt) -ge 15 && grep -q '^根因选项: timing_off' ep.txt"
"$CLI" edu run F02 --ntb 10 --out ef.csv >/dev/null 2>&1
"$CLI" edu run F02 --ntb 10 --clean --out er.csv >/dev/null 2>&1
check "edu run: hidden CFO fault raises BLER vs clean reference" \
    sh -c "f=\$(awk -F, '\$1==\"bler\"{print \$2}' ef.csv); r=\$(awk -F, '\$1==\"bler\"{print \$2}' er.csv); awk -v f=\$f -v r=\$r 'BEGIN{exit !(f > r + 0.5)}'"
"$CLI" edu run F99 --out - >/dev/null 2>&1; rc=$?
check "edu run: unknown problem rejected with exit 2" test $rc -eq 2
"$CLI" edu template --out tpl.json >/dev/null 2>&1
check "edu template: answers JSON has faults and quiz" sh -c "grep -q '\"F01\": \"\"' tpl.json && grep -q '\"quiz\"' tpl.json"
if ${CC:-cc} -O2 -shared -fPIC "$SRC_ROOT/labs/edu/student_template.c" -o libok.so 2>/dev/null && \
   ${CC:-cc} -O2 -shared -fPIC -DEDU_BUG "$SRC_ROOT/labs/edu/student_template.c" -o libbug.so 2>/dev/null; then
    "$CLI" edu grade --slot-lib ./libok.so --answers tpl.json --ntb 10 --out g1.json >/dev/null 2>&1
    check "edu grade: correct student CRC/Gold pass L1/L2/L3" \
        sh -c "grep '\"name\": \"crc24a\"' g1.json | grep -q '\"score\": 10.000' && grep '\"name\": \"gold\"' g1.json | grep -q '\"score\": 10.000'"
    "$CLI" edu grade --slot-lib ./libbug.so --ntb 10 --out g2.json >/dev/null 2>&1
    check "edu grade: buggy CRC init reports first mismatch at vector 0 and L3 fail" \
        sh -c "grep '\"name\": \"crc24a\"' g2.json | grep -q '\"first_mismatch\": {\"vector\": 0' && grep '\"name\": \"crc24a\"' g2.json | grep -q '\"pass\": false}'"
else
    check "edu grade: C compiler for student library" false
fi

# ---- 动画引擎 (P10) ----
"$CLI" anim list > al.txt 2>/dev/null
check "anim list: >= 11 animations, each tied to a course module" sh -c "test \$(grep -c '^a[0-9]' al.txt) -ge 11"
"$CLI" anim run a03 --seed 9 --json an1.json --html an1.html > ar1.txt 2>/dev/null
"$CLI" anim run a03 --seed 9 > ar2.txt 2>/dev/null
check "anim run: same seed -> same frame hash" cmp ar1.txt ar2.txt
"$CLI" anim replay an1.json > ar3.txt 2>/dev/null
check "anim replay: JSON dump replays to the same hash" sh -c "test \"\$(sed 's/.*hash=//' ar1.txt)\" = \"\$(sed 's/.*hash=//' ar3.txt)\""
check "anim html: single-file player with embedded frames" sh -c "grep -q 'em3d-anim-1' an1.html && grep -q 'id=\"play\"' an1.html"
"$CLI" anim run a03 --set zc=17 >/dev/null 2>&1; rc=$?
check "anim run: bad parameter fails with non-zero exit" test $rc -ne 0

# ---- 算法步进动画 (P11, 同一套 anim 入口) ----
"$CLI" anim list > al2.txt 2>/dev/null
check "anim list: includes s01.fft8 and s02.ldpc74" sh -c "grep -q '^s01.fft8' al2.txt && grep -q '^s02.ldpc74' al2.txt"
check "anim list: >= 24 algorithm-step animations" sh -c "test \$(grep -c '^s[0-9]' al2.txt) -ge 24"
"$CLI" anim run s01.fft8 --seed 1 --set variant=0 --html fft8.html > f1.txt 2>/dev/null
"$CLI" anim run s01.fft8 --seed 1 --set variant=0 > f2.txt 2>/dev/null
check "s01.fft8: same seed -> same frame hash" cmp f1.txt f2.txt
check "s01.fft8 html export exists" test -s fft8.html
"$CLI" anim run s01.fft8 --seed 1 --set variant=2 --frames > fdiv.txt 2>/dev/null
check "s01.fft8 twsign caption marks first divergence" grep -q '第一处分叉' fdiv.txt
"$CLI" anim run s02.ldpc74 --seed 7 --set msg=11 --set flips=4 --json ldpc74.json > l1.txt 2>/dev/null
"$CLI" anim run s02.ldpc74 --seed 7 --set msg=11 --set flips=4 > l2.txt 2>/dev/null
check "s02.ldpc74: same seed -> same frame hash" cmp l1.txt l2.txt
"$CLI" anim run s12.ce --seed 1 > ce1.txt 2>/dev/null
"$CLI" anim run s12.ce --seed 1 > ce2.txt 2>/dev/null
check "s12.ce: same seed -> same frame hash" cmp ce1.txt ce2.txt
"$CLI" anim run s18.sbr --seed 1 --set nrays=8 > sbr1.txt 2>/dev/null
check "s18.sbr: produces frames" grep -q . sbr1.txt
"$CLI" anim list > al3.txt 2>/dev/null
check "anim list includes s19..s25" sh -c "grep -q '^s19.turbo' al3.txt && grep -q '^s22.kbest' al3.txt && grep -q '^s25.dpd' al3.txt"
"$CLI" anim run s22.kbest --seed 1 --set method=1 --set K=2 --frames > kb.txt 2>/dev/null
check "s22 K-best caption or frames" test -s kb.txt

echo "[test_cli_repro] $pass passed, $fail failed"
test "$fail" -eq 0
