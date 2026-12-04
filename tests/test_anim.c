/* test_anim.c — 动画引擎 (P10): 探针总线、环形缓冲、时间轴、JSON 回放一致性、VCD 导入、HTML 导出、
 * 首批动画的确定性与引擎同源性、L1–L2 课程模块覆盖 */
#include "test_harness.h"
#include "em3d/anim.h"
#include "em3d/edu.h"
#include "em3d/chan38901.h"
#include "em3d/channel.h"
#include "../src/core/nr_phy_internal.h"

static long run_id(const char *id, uint64_t seed, AnimBus *b) {
    const AnimDef *d = anim_find(id);
    if (!d) return -1;
    AnimArgs a; anim_args_default(d, &a, seed);
    return anim_run(d, &a, b);
}
static double val(const AnimBus *b, long i, const char *name) {
    int n; const double *p = anim_bus_get(b, i, anim_bus_find(b, name), &n);
    return p ? p[0] : NAN;
}

static void test_bus(void) {
    AnimBus *b = anim_bus_new(4);
    int a = anim_bus_track(b, "x", ANIM_REAL, 3, ANIM_VIEW_LINE, 0, "u");
    int c = anim_bus_track(b, "z", ANIM_COMPLEX, 2, ANIM_VIEW_SCATTER, 0, "");
    CHECK("bus: two tracks registered, same name returns same id", a == 0 && c == 1 && anim_bus_track(b, "x", ANIM_REAL, 3, ANIM_VIEW_BAR, 0, "") == 0);
    CHECK("bus: re-register with different length rejected", anim_bus_track(b, "x", ANIM_REAL, 4, ANIM_VIEW_LINE, 0, "") < 0);
    double v1[3] = { 1, 2, 3 }, z1[4] = { 1, -1, 0.5, 0.25 }, v2 = 9;
    anim_bus_frame(b, 0, "f0"); anim_bus_put(b, a, v1, 3); anim_bus_put(b, c, z1, 2);
    anim_bus_frame(b, 1, NULL); anim_bus_put(b, a, &v2, 1);   /* 部分写入: 其余元素保持 */
    anim_bus_frame(b, 2, NULL);                               /* 不写: 采样保持 */
    int n; const double *p1 = anim_bus_get(b, 1, a, &n), *p2 = anim_bus_get(b, 2, a, &n), *z2 = anim_bus_get(b, 2, c, &n);
    CHECK("bus: partial write keeps other elements, unwritten frame holds previous", p1 && p1[0] == 9 && p1[1] == 2 && p1[2] == 3 && p2 == p1);
    CHECK("bus: complex track holds interleaved re/im", z2 && z2[0] == 1 && z2[1] == -1 && z2[3] == 0.25 && n == 2);
    CHECK("bus: captions and times", !strcmp(anim_bus_caption(b, 0), "f0") && !strcmp(anim_bus_caption(b, 1), "") && anim_bus_time(b, 2) == 2);
    uint64_t h3 = anim_bus_hash(b);
    anim_bus_frame(b, 3, NULL); anim_bus_frame(b, 4, NULL);   /* 容量 4: 丢掉第 0 帧 */
    p2 = anim_bus_get(b, 0, a, &n); z2 = anim_bus_get(b, 0, c, &n);
    CHECK("bus: ring drops oldest frame, sample-and-hold survives the drop",
          anim_bus_nframes(b) == 4 && anim_bus_first(b) == 1 && anim_bus_dropped(b) == 1 && p2 && p2[0] == 9 && p2[1] == 2 && z2 && z2[2] == 0.5);
    CHECK("bus: hash changes with content", anim_bus_hash(b) != h3);
    anim_bus_free(b);
}

static void test_timeline(void) {
    AnimTimeline t; anim_tl_init(&t, 10, 10);
    anim_tl_step(&t, -1);
    CHECK("timeline: back at frame 0 clamps", t.cur == 0);
    anim_tl_step(&t, 3); anim_tl_step(&t, -1);
    CHECK("timeline: step +3 then back 1 -> 2", t.cur == 2);
    anim_tl_seek(&t, 99);
    CHECK("timeline: seek clamps to last frame", t.cur == 9);
    anim_tl_seek(&t, 0); t.playing = 1; t.speed = 2;
    long adv = anim_tl_tick(&t, 0.25);   /* 10 fps × 2 倍 × 0.25 s = 5 帧 */
    CHECK("timeline: 2x speed advances 5 frames in 0.25 s", adv == 5 && t.cur == 5);
    anim_tl_seek(&t, 0); t.playing = 1; t.speed = 1;
    CHECK("timeline: add breakpoint", anim_tl_toggle_bp(&t, 3) == 1);
    adv = anim_tl_tick(&t, 1.0);
    CHECK("timeline: playback stops at breakpoint", t.cur == 3 && !t.playing && adv == 3);
    CHECK("timeline: remove breakpoint", anim_tl_toggle_bp(&t, 3) == 0 && t.n_bp == 0);
    t.playing = 1; anim_tl_tick(&t, 5.0);
    CHECK("timeline: playback stops at end without loop", t.cur == 9 && !t.playing);
    anim_tl_seek(&t, 8); t.playing = 1; t.loop = 1; anim_tl_tick(&t, 0.3);
    CHECK("timeline: loop wraps to start", t.cur == 1 && t.playing);
}

static void test_registry_and_determinism(void) {
    int n = anim_count();
    CHECK("registry: at least 11 animations", n >= 11);
    /* 每个 L1/L2 课程模块至少一个动画 */
    int covered = 1;
    for (int i = 0; i < edu_module_count(); i++) {
        const EduModule *m = edu_module(i);
        if (strcmp(m->level, "L1") && strcmp(m->level, "L2")) continue;
        int hit = 0;
        for (int k = 0; k < n; k++) hit |= !strcmp(anim_get(k)->module, m->id);
        if (!hit) { covered = 0; printf("    module %s has no animation\n", m->id); }
    }
    CHECK("registry: every L1-L2 course module has an animation", covered);
    CHECK("registry: find by prefix", anim_find("a03") && !strcmp(anim_find("a03")->id, "a03.ldpc_iter") && !anim_find("zz"));
    AnimBus *b1 = anim_bus_new(1 << 14), *b2 = anim_bus_new(1 << 14), *b3 = anim_bus_new(1 << 14);
    int all_ok = 1, all_det = 1, all_probes = 1, all_seed = 1, all_rt = 1;
    char path[512]; test_tmp_path(path, sizeof path, "em3d_test_anim.json");
    for (int k = 0; k < n; k++) {
        const AnimDef *d = anim_get(k);
        long f1 = run_id(d->id, 11, b1), f2 = run_id(d->id, 11, b2);
        if (f1 <= 0) { all_ok = 0; printf("    %s: run failed\n", d->id); continue; }
        if (f1 != f2 || anim_bus_hash(b1) != anim_bus_hash(b2)) { all_det = 0; printf("    %s: not deterministic\n", d->id); }
        /* 登记的探针都在总线上 */
        char list[256]; snprintf(list, sizeof list, "%s", d->probes);
        for (char *t = strtok(list, ","); t; t = strtok(NULL, ","))
            if (anim_bus_find(b1, t) < 0) { all_probes = 0; printf("    %s: probe %s missing\n", d->id, t); }
        /* 转储 → 回放校验和一致 */
        char hdr[1024]; AnimArgs a; anim_args_default(d, &a, 11); anim_header_json(d, &a, b1, hdr, sizeof hdr);
        char err[128] = "";
        if (anim_bus_save_json(b1, path, hdr) || anim_bus_load_json(b3, path, err, sizeof err) || anim_bus_hash(b3) != anim_bus_hash(b1)) {
            all_rt = 0; printf("    %s: json replay mismatch %s\n", d->id, err);
        }
        /* 用随机激励的动画, 换 seed 结果应不同 */
        /* 下列动画的结果只由参数决定, 不用 seed */
        if (strcmp(d->id, "a04.harq_ir") && strcmp(d->id, "a05.grid") && strcmp(d->id, "a06.pathloss")
            && strcmp(d->id, "s01.fft8") && strcmp(d->id, "s04.gold") && strcmp(d->id, "s05.rm")
            && strcmp(d->id, "s07.bvh") && strcmp(d->id, "s08.tri") && strcmp(d->id, "s09.traverse")
            && strcmp(d->id, "s17.cordic") && strcmp(d->id, "s18.sbr")) {
            run_id(d->id, 12, b2);
            if (anim_bus_hash(b2) == anim_bus_hash(b1)) { all_seed = 0; printf("    %s: seed has no effect\n", d->id); }
        }
    }
    remove(path);
    CHECK("animations: all run and produce frames", all_ok);
    CHECK("animations: same seed -> identical frames (hash)", all_det);
    CHECK("animations: declared probes exist on the bus", all_probes);
    CHECK("animations: JSON dump -> replay gives identical hash", all_rt);
    CHECK("animations: different seed -> different frames", all_seed);
    anim_bus_free(b1); anim_bus_free(b2); anim_bus_free(b3);
}

static void test_engine_consistency(void) {
    AnimBus *b = anim_bus_new(1 << 14);
    /* a03: 默认参数下最后一帧收敛 (伴随式 0、错误比特 0), 第 0 帧有错 */
    long n = run_id("a03", 1, b);
    CHECK("a03 LDPC: converges at default Eb/N0 (syndrome 0, no bit errors), channel frame has errors",
          n > 2 && val(b, n - 1, "ldpc.syndrome_weight") == 0 && val(b, n - 1, "ldpc.n_err") == 0 && val(b, 0, "ldpc.n_err") > 0);
    /* a04: k0 与 nr_rm_k0 一致, IR 覆盖率单调不减, 每次传输点亮 E 个位置 */
    n = run_id("a04", 1, b);
    static const int rv[4] = { 0, 2, 3, 1 };
    int ok = n == 4;
    double prev = 0;
    for (int i = 0; i < 4 && ok; i++) {
        ok &= val(b, i, "rm.k0") == nr_rm_k0(2, rv[i], 16, 800);
        ok &= val(b, i, "rm.covered_frac") >= prev; prev = val(b, i, "rm.covered_frac");
        int m; const double *now = anim_bus_get(b, i, anim_bus_find(b, "rm.this_tx"), &m);
        int lit = 0; for (int j = 0; j < m; j++) lit += now[j] > 0;
        ok &= lit == 360;   /* E = 0.45·800 = 360 < Ncb - 填充位, 不回绕 */
    }
    CHECK("a04 rate matching: k0 = nr_rm_k0, coverage monotone, each tx lights E positions", ok);
    /* a06: 帧值就是 c38_pathloss_db */
    n = run_id("a06", 1, b);
    C38Link l; c38_link_default(C38_UMA, 3.5, &l);
    double d = anim_bus_time(b, 7);
    CHECK("a06 pathloss: frame value == c38_pathloss_db", n == 40 && val(b, 7, "pl.nlos_db") == c38_pathloss_db(C38_UMA, &l, d, 0));
    /* a14: Wilson 区间 = nr_wilson_ci, 宽度随 N 缩小 */
    n = run_id("a14", 1, b);
    double lo, hi, k = val(b, n - 1, "bler") * n; nr_wilson_ci((int)lround(k), (int)n, 1.96, &lo, &hi);
    CHECK("a14 BLER CI: last frame equals nr_wilson_ci and narrows vs frame 10",
          fabs(val(b, n - 1, "ci95_lo") - lo) < 1e-12 && fabs(val(b, n - 1, "ci95_hi") - hi) < 1e-12 &&
          (hi - lo) < val(b, 9, "ci95_hi") - val(b, 9, "ci95_lo"));
    /* a02: 最后一帧寄存器 = nr_crc24a(全部比特) — 用同一组比特 (从总线上的 in.bit 轨道读回) */
    n = run_id("a02", 1, b);
    int nb = (int)n - 1; uint8_t bits[512];
    for (int i = 0; i < nb; i++) bits[i] = (uint8_t)val(b, i, "in.bit");
    uint32_t crc = nr_crc24a(bits, nb), got = 0;
    int m; const double *reg = anim_bus_get(b, n - 1, anim_bus_find(b, "crc24a.reg"), &m);
    for (int j = 0; j < 24; j++) got = (got << 1) | (uint32_t)reg[j];
    CHECK("a02 CRC: final register == nr_crc24a(all input bits)", got == crc && nb == 48);
    /* 参数越界拒绝 */
    const AnimDef *dd = anim_find("a03"); AnimArgs a; anim_args_default(dd, &a, 1);
    CHECK("args: out-of-range parameter rejected", anim_args_set(dd, &a, "zc", 1e6) < 0 && anim_args_set(dd, &a, "nope", 1) < 0 && anim_args_set(dd, &a, "zc", 32) == 0);
    CHECK("args: unsupported Zc makes run fail cleanly", anim_args_set(dd, &a, "zc", 17) == 0 && anim_run(dd, &a, b) < 0);
    anim_bus_free(b);
}

static void test_nr_sink(void) {
    AnimBus *b = anim_bus_new(8);
    NrCfg c; nr_default_cfg(&c); c.n_prb = 6; c.snr_db = 20; c.seed = 5;
    PathList pl; chan_make_preset(CHAN_PRESET_AWGN, 3.5, 5, &pl);
    NrResult *r = (NrResult *)malloc(sizeof *r);
    NrProbeSink s = anim_bus_nr_sink(b);
    anim_bus_frame(b, 0, NULL);
    int rc = nr_run_probe(&c, &pl, &s, r);
    AnimKind k; int n; AnimView v;
    int tr = anim_bus_find(b, "eq.s_hat");
    CHECK("nr sink: nr_run_probe probes become bus tracks (eq.s_hat complex scatter)",
          rc == 0 && tr >= 0 && anim_bus_track_info(b, tr, &k, &n, &v, NULL, NULL) == 0 && k == ANIM_COMPLEX && v == ANIM_VIEW_SCATTER && n > 0);
    CHECK("nr sink: llr.tx_bits is a bits track", anim_bus_find(b, "llr.tx_bits") >= 0);
    free(r); anim_bus_free(b);
}

static void test_vcd_and_html(void) {
    char vcd[512], html[512];
    test_tmp_path(vcd, sizeof vcd, "em3d_test_anim.vcd");
    test_tmp_path(html, sizeof html, "em3d_test_anim.html");
    FILE *f = fopen(vcd, "w");
    /* 4 位有符号计数器 q 在上升沿 +1 (从 -2 开始), en 恒 1; 另有 x 态信号 u 与参数 P */
    fputs("$timescale 1ns $end\n$scope module tb $end\n$scope module dut $end\n"
          "$var wire 1 ! clk $end\n$var reg 4 \" q [3:0] $end\n$var wire 1 # en $end\n$var wire 2 % u $end\n$var parameter 32 & P $end\n"
          "$upscope $end\n$upscope $end\n$enddefinitions $end\n#0\n$dumpvars\n0!\nb1110 \"\n1#\nbxx %\nb101 &\n$end\n", f);
    int q = -2;
    for (int t = 1; t <= 8; t++) {
        fprintf(f, "#%d\n%d!\n", t * 5, t & 1);
        if (t & 1) { q++; fprintf(f, "b"); for (int bit = 3; bit >= 0; bit--) fputc(((q >> bit) & 1) ? '1' : '0', f); fprintf(f, " \"\n"); }
        if (t == 3) fputs("b10 %\n", f);
    }
    fclose(f);
    AnimBus *b = anim_bus_new(64);
    char err[128] = "";
    long n = anim_vcd_load(b, vcd, "clk", NULL, "q", err, sizeof err);
    int ok = n == 4 && anim_bus_find(b, "dut.P") < 0 && anim_bus_find(b, "dut.clk") < 0 && anim_bus_timebase(b) == ANIM_TB_CYCLE;
    /* 上升沿采到的是沿前的稳定值: -2, -1, 0, 1 */
    for (int i = 0; i < 4 && ok; i++) ok &= val(b, i, "dut.q") == -2 + i && val(b, i, "dut.en") == 1;
    CHECK("vcd: rising-edge sampling of pre-edge values, signed decode, params/clk skipped", ok);
    CHECK("vcd: x/z decode to NaN until driven", isnan(val(b, 0, "dut.u")) && isnan(val(b, 1, "dut.u")) && val(b, 2, "dut.u") == 2);
    anim_vcd_load(b, vcd, NULL, "dut.q", NULL, err, sizeof err);
    CHECK("vcd: no clock -> one frame per timestamp, filter keeps only matching signals, unsigned decode",
          anim_bus_nframes(b) == 9 && anim_bus_ntracks(b) == 1 && val(b, 0, "dut.q") == 14);
    CHECK("vcd: missing clock reported", anim_vcd_load(b, vcd, "nope", NULL, NULL, err, sizeof err) < 0 && strstr(err, "nope"));
    /* HTML: 内嵌 JSON 不含 </script, 有播放器控件 */
    anim_bus_clear(b);
    int t = anim_bus_track(b, "s", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "");
    anim_bus_frame(b, 0, "含 </script> 的解说"); anim_bus_put1(b, t, 1);
    int rc = anim_export_html(b, html, "t<1>", "{\"id\":\"x\"}");
    f = fopen(html, "rb"); static char buf[1 << 16]; size_t L = f ? fread(buf, 1, sizeof buf - 1, f) : 0; if (f) fclose(f); buf[L] = 0;
    char *js = strstr(buf, "application/json\">"), *end = js ? strstr(js, "</script>") : NULL;
    CHECK("html: single file with embedded JSON, controls, escaped title; caption cannot close the script tag",
          rc == 0 && js && end && strstr(js, "em3d-anim-1") && strstr(js, "\\u003c/script>") && strstr(buf, "id=\"step\"") && strstr(buf, "t&lt;1>"));
    remove(vcd); remove(html);
    anim_bus_free(b);
}

int main(void) {
    printf("=== test_anim ===\n");
    test_bus();
    test_timeline();
    test_registry_and_determinism();
    test_engine_consistency();
    test_nr_sink();
    test_vcd_and_html();
    TEST_SUMMARY("test_anim");
}
