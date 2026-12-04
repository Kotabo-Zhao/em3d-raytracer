/* em3d_bench.c — 固定种子、可重复的核心性能基准
 *
 * 每个基准都输出: 耗时 (多次重复的最小值与中位数) + 结果校验和 (FNV-1a 64)。
 * 校验和只依赖输入与算法, 不依赖线程数或重复次数; 若同一基准的多次重复、或 rt3 在不同线程数下
 * 的校验和不一致, 程序以退出码 2 结束 (可作 CI 冒烟检查)。耗时只作趋势参考, 不做门禁。
 * 不同编译器/平台/优化选项下浮点结果可能不同, 校验和只应在同一构建内比较。
 *
 * 用法: em3d_bench [--quick] [--reps N] [--seed S] [--threads 1,2,4,8] [--csv out.csv]
 */
#include "em3d/scene.h"
#include "em3d/rt3.h"
#include "em3d/nr_phy.h"
#include "em3d/channel.h"
#include "em3d/platform.h"
#include "em3d/gpu_pack.h"
#include "em3d/math3.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

void rt3_set_threads(int n);   /* rt3.c 导出, 未在 rt3.h 中声明 (测试/基准用) */

/* ---------------- 工具 ---------------- */
typedef unsigned long long u64;
static u64 fnv_init(void) { return 1469598103934665603ULL; }
static u64 fnv_u64(u64 h, u64 v) {
    for (int i = 0; i < 8; i++) { h ^= (v >> (8 * i)) & 0xFFu; h *= 1099511628211ULL; }
    return h;
}
static u64 fnv_q(u64 h, double v, double scale) {   /* 量化后再哈希, 避免无意义的末位抖动 */
    if (!isfinite(v)) return fnv_u64(h, 0x7FF0DEADULL);
    return fnv_u64(h, (u64)(long long)llround(v * scale));
}
static int cmp_d(const void *a, const void *b) {
    double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}
typedef struct { double min_ms, med_ms; u64 sum; int stable; } Res;
static void finish(Res *r, double *ms, u64 *sums, int reps) {
    qsort(ms, (size_t)reps, sizeof(double), cmp_d);
    r->min_ms = ms[0];
    r->med_ms = (reps & 1) ? ms[reps / 2] : 0.5 * (ms[reps / 2 - 1] + ms[reps / 2]);
    r->sum = sums[0];
    r->stable = 1;
    for (int i = 1; i < reps; i++) if (sums[i] != sums[0]) r->stable = 0;
}

static FILE *g_csv = NULL;
static int g_fail = 0;
static void report(const char *name, const char *param, int threads, const Res *r, double items, const char *unit) {
    double per = items > 0 ? r->min_ms * 1e6 / items : 0.0;
    char thr[16];
    if (threads > 0) snprintf(thr, sizeof(thr), "%d", threads); else snprintf(thr, sizeof(thr), "auto");
    printf("%-14s %-36s thr=%-4s min %9.2f ms  med %9.2f ms", name, param, thr, r->min_ms, r->med_ms);
    if (items > 0) {
        if (per >= 1e6) printf("  %10.2f ms/%s", per * 1e-6, unit);
        else            printf("  %10.1f ns/%s", per, unit);
    }
    printf("  sum=%016llx%s\n", r->sum, r->stable ? "" : "  [UNSTABLE]");
    if (!r->stable) g_fail = 1;
    if (g_csv) fprintf(g_csv, "%s,\"%s\",%d,%.4f,%.4f,%.2f,%016llx,%d\n",
                       name, param, threads, r->min_ms, r->med_ms, per, r->sum, r->stable);
}

static V3 rand_dir(Em3dRng *g) {
    double z = 2.0 * em3d_rng_u01(g) - 1.0, ph = 2.0 * PI3 * em3d_rng_u01(g);
    double rr = sqrt(fmax(0.0, 1.0 - z * z));
    return v3((float)(rr * cos(ph)), (float)(rr * sin(ph)), (float)z);
}

int main(int argc, char **argv) {
    int quick = 0, reps = 5;
    u64 seed = 20261204ULL;
    int threads[8] = { 1, 2, 4, 8 }, nthr = 4;
    const char *csv = NULL;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--quick")) quick = 1;
        else if (!strcmp(argv[i], "--reps") && i + 1 < argc) reps = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--seed") && i + 1 < argc) seed = strtoull(argv[++i], NULL, 10);
        else if (!strcmp(argv[i], "--csv") && i + 1 < argc) csv = argv[++i];
        else if (!strcmp(argv[i], "--threads") && i + 1 < argc) {
            nthr = 0;
            char *p = argv[++i];
            while (*p && nthr < 8) { int v = atoi(p); if (v > 0) threads[nthr++] = v; while (*p && *p != ',') p++; if (*p == ',') p++; }
            if (nthr == 0) { threads[0] = 1; nthr = 1; }
        } else {
            printf("usage: %s [--quick] [--reps N] [--seed S] [--threads 1,2,4,8] [--csv out.csv]\n", argv[0]);
            return 1;
        }
    }
    if (reps < 1) reps = 1;
    if (reps > 64) reps = 64;
    if (quick && reps > 3) reps = 3;
    if (csv) {
        g_csv = fopen(csv, "w");
        if (g_csv) fprintf(g_csv, "bench,param,threads,min_ms,median_ms,ns_per_item,checksum,stable\n");
    }
    const float S = quick ? 200.0f : 400.0f;
    const int NRAY = quick ? 100000 : 1000000;
    const int NRT = quick ? 5000 : 20000, GRID = quick ? 30 : 60;
    const int NTB = quick ? 4 : 16;

    printf("em3d_bench  seed=%llu reps=%d mode=%s cpus=%d", seed, reps, quick ? "quick" : "full", em3d_cpu_count());
#if defined(__VERSION__)
    printf(" compiler=\"%s\"", __VERSION__);
#endif
    printf("\n");

    double ms[64]; u64 sums[64];
    char param[96];

    /* 1. 场景生成 + SAH-BVH 构建 */
    Scene sc;
    for (int r = 0; r < reps; r++) {
        double t0 = em3d_time_ms();
        scene_init(&sc, S);
        scene_generate(&sc, SC_CITY, (unsigned)seed, 0.6f);
        ms[r] = em3d_time_ms() - t0;
        u64 h = fnv_init();
        h = fnv_u64(h, (u64)sc.ntri); h = fnv_u64(h, (u64)sc.nbvh);
        for (int i = 0; i < sc.nbvh; i++) {
            for (int k = 0; k < 3; k++) { h = fnv_q(h, sc.bvh[i].bmin[k], 1e3); h = fnv_q(h, sc.bvh[i].bmax[k], 1e3); }
            h = fnv_u64(h, (u64)(long long)sc.bvh[i].count);
        }
        sums[r] = h;
        if (r + 1 < reps) scene_free(&sc);
    }
    Res res; finish(&res, ms, sums, reps);
    snprintf(param, sizeof(param), "city %.0fm ntri=%d nbvh=%d depth=%d", S, sc.ntri, sc.nbvh, em3d_bvh_max_depth(&sc));
    report("scene_build", param, 1, &res, 0, "");

    /* 2. scene_hit: 最近命中 */
    V3 origin_lo = v3(0.05f * S, 0.05f * S, 1.0f);
    for (int r = 0; r < reps; r++) {
        Em3dRng g = { seed ^ 0x5151ULL };
        u64 h = fnv_init(); long hits = 0;
        double t0 = em3d_time_ms();
        for (int i = 0; i < NRAY; i++) {
            V3 o = v3(origin_lo.x + (float)(em3d_rng_u01(&g) * 0.9 * S), origin_lo.y + (float)(em3d_rng_u01(&g) * 0.9 * S),
                      (float)(em3d_rng_u01(&g) * 40.0 + 1.0));
            V3 d = rand_dir(&g);
            float t; int ti; V3 n;
            if (scene_hit(&sc, o, d, 2.0f * S, -1, &t, &ti, &n)) { hits++; h = fnv_u64(h, (u64)ti); h = fnv_q(h, t, 1e3); }
        }
        ms[r] = em3d_time_ms() - t0;
        sums[r] = fnv_u64(h, (u64)hits);
    }
    finish(&res, ms, sums, reps);
    snprintf(param, sizeof(param), "%d random rays", NRAY);
    report("scene_hit", param, 1, &res, NRAY, "ray");

    /* 3. scene_occluded: 两点线段 any-hit */
    for (int r = 0; r < reps; r++) {
        Em3dRng g = { seed ^ 0xA0A0ULL };
        u64 h = fnv_init(); long occ = 0;
        double t0 = em3d_time_ms();
        for (int i = 0; i < NRAY; i++) {
            V3 a = v3((float)(em3d_rng_u01(&g) * S), (float)(em3d_rng_u01(&g) * S), (float)(em3d_rng_u01(&g) * 40.0 + 1.0));
            V3 b = v3((float)(em3d_rng_u01(&g) * S), (float)(em3d_rng_u01(&g) * S), 1.5f);
            V3 ab = sb(b, a);
            float L = sqrtf(dt(ab, ab));
            if (L < 1e-3f) continue;
            int o = scene_occluded(&sc, a, ml(ab, 1.0f / L), L, -1);
            occ += o;
            h = fnv_u64(h, (u64)o);
        }
        ms[r] = em3d_time_ms() - t0;
        sums[r] = fnv_u64(h, (u64)occ);
    }
    finish(&res, ms, sums, reps);
    snprintf(param, sizeof(param), "%d segments", NRAY);
    report("scene_occluded", param, 1, &res, NRAY, "seg");

    /* 4. rt3_run: 覆盖计算, 多线程; 结果按设计与线程数无关 */
    Rt3Cfg cfg; memset(&cfg, 0, sizeof(cfg));
    cfg.tx = v3(0.5f * S, 0.5f * S, 30.0f);
    cfg.freq_ghz = 3.5f; cfg.tx_dbm = 43.0f; cfg.nrays = NRT;
    cfg.max_ref = 3; cfg.max_trans = 1; cfg.coherent = 0; cfg.capture = 1.0f;
    cfg.thresh_db = -120.0f; cfg.rx_h = 1.5f;
    u64 rt_ref = 0; int rt_ref_set = 0;
    for (int ti = 0; ti < nthr; ti++) {
        rt3_set_threads(threads[ti]);
        for (int r = 0; r < reps; r++) {
            Rt3 *rt = rt3_create(&sc, &cfg);
            if (!rt) { printf("rt3_create failed\n"); return 1; }
            rt3_rx_grid(rt, GRID, cfg.rx_h);
            double t0 = em3d_time_ms();
            rt3_run(rt, NULL);
            ms[r] = em3d_time_ms() - t0;
            const Rx3 *rx = rt3_rx(rt);
            u64 h = fnv_u64(fnv_init(), (u64)rx->n);
            for (int i = 0; i < rx->n; i++) { h = fnv_q(h, rx->pl[i], 1e3); h = fnv_u64(h, (u64)rx->nray[i]); }
            sums[r] = h;
            rt3_destroy(rt);
        }
        finish(&res, ms, sums, reps);
        if (!rt_ref_set) { rt_ref = res.sum; rt_ref_set = 1; }
        else if (res.sum != rt_ref) { res.stable = 0; }
        snprintf(param, sizeof(param), "%d rays, %dx%d rx, 3 refl+1 trans", NRT, GRID, GRID);
        report("rt3_run", param, threads[ti], &res, 0, "");
    }
    rt3_set_threads(0);
    scene_free(&sc);

    /* 5. NR 下行链路蒙特卡洛 (LDPC + MIMO + CE) */
    {
        PathList pl;
        chan_make_preset(CHAN_PRESET_TDL_C_300NS, 3.5, (unsigned)(seed & 0xFFFF), &pl);
        NrCfg c; nr_default_cfg(&c);
        c.mcs = 14; c.n_prb = 12; c.snr_db = 10.0; c.n_rx = 2; c.n_layers = 1; c.seed = seed;
        for (int r = 0; r < reps; r++) {
            NrResult out;
            double t0 = em3d_time_ms();
            int rc = nr_run_avg(&c, &pl, NTB, &out);
            ms[r] = em3d_time_ms() - t0;
            u64 h = fnv_u64(fnv_init(), (u64)(long long)rc);
            h = fnv_q(h, out.bler, 1e6); h = fnv_q(h, out.ber, 1e9); h = fnv_q(h, out.throughput_mbps, 1e3);
            h = fnv_q(h, out.ce_mse_db, 1e3); h = fnv_q(h, out.evm_pct, 1e3); h = fnv_q(h, out.post_sinr_db, 1e3);
            sums[r] = h;
        }
        finish(&res, ms, sums, reps);
        snprintf(param, sizeof(param), "TDL-C mcs14 prb12 1x2 snr10 ntb=%d", NTB);
        report("nr_run_avg", param, 0, &res, NTB, "TB");
    }

    if (g_csv) fclose(g_csv);
    if (g_fail) { printf("RESULT: checksum mismatch between repetitions or thread counts\n"); return 2; }
    printf("RESULT: all checksums stable across repetitions and thread counts\n");
    return 0;
}
