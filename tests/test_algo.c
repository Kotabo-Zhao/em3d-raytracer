/* test_algo.c — P11 算法步进: 8 点 FFT 对 DFT, Hamming(7,4) 逐步对拍, 学员分叉, 动画总线 */
#include "test_harness.h"
#include "em3d/algo.h"
#include "em3d/nr_grid.h"
#include "em3d/anim.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static void dft(const double *re, const double *im, int n, double *or, double *oi) {
    for (int k = 0; k < n; k++) {
        double sr = 0, si = 0;
        for (int t = 0; t < n; t++) {
            double ang = -2.0 * 3.14159265358979323846 * k * t / n;
            sr += re[t] * cos(ang) - im[t] * sin(ang);
            si += re[t] * sin(ang) + im[t] * cos(ang);
        }
        or[k] = sr; oi[k] = si;
    }
}

static void fft_input(double *re, double *im, int n, int kind) {
    for (int i = 0; i < n; i++) {
        im[i] = 0;
        if (kind == 1) re[i] = (i == 0);
        else if (kind == 2) re[i] = cos(2.0 * 3.14159265358979323846 * i / n);
        else if (kind == 3) re[i] = (double)i;
        else re[i] = (i < n / 2) ? 1.0 : 0.0;
    }
}

/* 独立于 algo.c 的分层 min-sum (不同循环结构, 用作黄金参考) */
static const int HR[3][4] = {{0,1,3,4},{0,2,3,5},{1,2,3,6}};
static void ref_layer(float *app, float R[3][4], int r, float beta) {
    float q[4];
    for (int e = 0; e < 4; e++) q[e] = app[HR[r][e]] - R[r][e];
    float rn[4];
    for (int e = 0; e < 4; e++) {
        int sg = 1; float mn = 1e30f;
        for (int f = 0; f < 4; f++) {
            if (f == e) continue;
            if (q[f] < 0) sg = -sg;
            float a = q[f] < 0 ? -q[f] : q[f];
            if (a < mn) mn = a;
        }
        float m = mn - beta; if (m < 0) m = 0;
        rn[e] = (float)sg * m;
    }
    for (int e = 0; e < 4; e++) { app[HR[r][e]] = q[e] + rn[e]; R[r][e] = rn[e]; }
}

static uint32_t lcg(uint32_t *s) { *s = *s * 1664525u + 1013904223u; return *s; }
static double gauss(uint32_t *s) {
    double u = ((lcg(s) >> 8) + 0.5) / 16777216.0, v = ((lcg(s) >> 8) + 0.5) / 16777216.0;
    if (u < 1e-12) u = 1e-12;
    return sqrt(-2.0 * log(u)) * cos(2.0 * 3.14159265358979323846 * v);
}

int main(void) {
    /* FFT vs 直接 DFT, 4 种输入 */
    double maxe = 0;
    for (int kind = 0; kind < 4; kind++) {
        double re[8], im[8], dr[8], di[8];
        fft_input(re, im, 8, kind);
        double xr[8], xi[8];
        memcpy(xr, re, sizeof xr); memcpy(xi, im, sizeof xi);
        CHECK("nr_fft_pow2 N=8", nr_fft_pow2(re, im, 8, 0) == 0);
        dft(xr, xi, 8, dr, di);
        for (int i = 0; i < 8; i++) {
            double e = hypot(re[i] - dr[i], im[i] - di[i]);
            if (e > maxe) maxe = e;
        }
    }
    CHECK("FFT vs DFT max err < 1e-12 (4 inputs)", maxe < 1e-12);

    /* 参考 vs 学员: 漏位反转 / 旋转因子反号, 定位第一处分叉 */
    {
        AnimArgs a = { .seed = 1, .p = {0, 1, 8} };   /* square, nobr */
        AnimBus *b = anim_bus_new(256);
        CHECK("s01 variant nobr runs", algo_run_fft8(&a, b) == 0);
        int dv, de;
        long div = algo_diverge(b, &dv, &de);
        CHECK("nobr diverges (missing bit-reverse)", div == 1);   /* step 0=input, 1=first bitrev */
        algo_forget(b); anim_bus_free(b);
    }
    {
        AnimArgs a = { .seed = 1, .p = {0, 2, 8} };   /* twsign */
        AnimBus *b = anim_bus_new(256);
        CHECK("s01 variant twsign runs", algo_run_fft8(&a, b) == 0);
        int dv, de;
        long div = algo_diverge(b, &dv, &de);
        /* 第 1 级 W=1, 直到出现非平凡旋转因子才分叉 (m=4 的 j=1) */
        CHECK("twsign diverges after trivial W=1 butterflies", div > 1);
        Em3dTrace *run = algo_trace(b), *ref = algo_trace_ref(b);
        CHECK("both traces present", run && ref);
        algo_forget(b); anim_bus_free(b);
    }
    {
        AnimArgs a = { .seed = 1, .p = {2, 0, 8} };   /* cosine, reference */
        AnimBus *b = anim_bus_new(256);
        CHECK("s01 reference runs", algo_run_fft8(&a, b) == 0);
        CHECK("no diverge on reference", algo_diverge(b, NULL, NULL) < 0);
        CHECK("fft frames = input + bitrev + stages + butterflies", anim_bus_nframes(b) >= 14);
        /* 同 seed 再跑一遍, 校验和一致 */
        uint64_t h1 = anim_bus_hash(b);
        AnimBus *b2 = anim_bus_new(256);
        algo_run_fft8(&a, b2);
        CHECK("fft same seed same hash", h1 == anim_bus_hash(b2));
        algo_forget(b); algo_forget(b2); anim_bus_free(b); anim_bus_free(b2);
    }

    /* Hamming(7,4): 与独立实现逐步 APP 完全一致
     * 16 消息 × 3 档噪声 × 2 个 offset × 8 种单比特翻转 = 768 组 */
    int n_case = 0, n_mismatch = 0;
    for (int msg = 0; msg < 16; msg++) {
        int d[4] = { msg & 1, (msg >> 1) & 1, (msg >> 2) & 1, (msg >> 3) & 1 };
        int c[7]; algo_ldpc74_encode(d, c);
        /* 编码自洽: 3 个校验 */
        int okc = ((c[0]^c[1]^c[3])==c[4]) && ((c[0]^c[2]^c[3])==c[5]) && ((c[1]^c[2]^c[3])==c[6]);
        if (!okc) n_mismatch++;
        for (int si = 0; si < 3; si++) {
            float sigma = (float[]){0.2f, 0.4f, 0.8f}[si];
            for (int bi = 0; bi < 2; bi++) {
                float beta = (float[]){0.f, 0.5f}[bi];
                for (int fl = 0; fl < 8; fl++) {          /* 0 = 无翻转, 1..7 = 翻转 c0..c6 */
                    uint32_t rng = 7 + (uint32_t)(msg * 64 + si * 16 + bi * 8 + fl);
                    float lch[7];
                    for (int i = 0; i < 7; i++) {
                        double x = 1.0 - 2.0 * c[i];
                        double nse = gauss(&rng);
                        int bad = (fl > 0 && i == fl - 1);
                        double y = bad ? (-0.5 * x + 0.5 * sigma * nse) : (x + sigma * nse);
                        lch[i] = (float)((2.0 * y) / (sigma * sigma));
                    }
                    float hist[64 * 7]; int nh = 0;
                    algo_ldpc74_decode(lch, beta, 5, NULL, hist, &nh);
                    /* 独立实现逐步重放 */
                    float app[7]; memcpy(app, lch, sizeof app);
                    float R[3][4]; memset(R, 0, sizeof R);
                    int hi = 1;   /* hist[0] 是 init */
                    int bad = 0;
                    if (nh < 1) bad = 1;
                    else for (int i = 0; i < 7; i++) if (app[i] != hist[i]) bad = 1;
                    for (int it = 1; it <= 5 && !bad; it++) {
                        int synd = 0;
                        /* 先看当前硬判决是否已满足, 与 decoder 的 check 对齐 */
                        int hard[7]; for (int i = 0; i < 7; i++) hard[i] = app[i] < 0;
                        for (int r = 0; r < 3; r++) {
                            int s = 0; for (int e = 0; e < 4; e++) s ^= hard[HR[r][e]];
                            synd |= s;
                        }
                        if (it > 1 && synd == 0) break;
                        for (int r = 0; r < 3; r++) {
                            ref_layer(app, R, r, beta);
                            if (hi >= nh) { bad = 1; break; }
                            for (int i = 0; i < 7; i++) if (app[i] != hist[7 * hi + i]) bad = 1;
                            hi++;
                        }
                    }
                    n_case++;
                    if (bad) n_mismatch++;
                }
            }
        }
    }
    CHECK("768 Hamming cases ran", n_case == 768);
    CHECK("layer APP matches independent Python-style ref", n_mismatch == 0);

    /* s02 动画: 同 seed 一致, 有公式 caption, 有 step.line */
    {
        AnimArgs a = { .seed = 7, .p = {11, 4, 0.4, 0} };  /* msg=1011b, flip c2 */
        AnimBus *b = anim_bus_new(256);
        CHECK("s02 runs", algo_run_ldpc74(&a, b) == 0);
        CHECK("s02 has several layer steps", anim_bus_nframes(b) >= 4);
        int tl = anim_bus_find(b, "step.line");
        CHECK("step.line track present", tl >= 0);
        const char *cap = anim_bus_caption(b, 0);
        CHECK("caption is formula/init text", cap && cap[0]);
        uint64_t h1 = anim_bus_hash(b);
        AnimBus *b2 = anim_bus_new(256);
        algo_run_ldpc74(&a, b2);
        CHECK("ldpc74 same seed same hash", h1 == anim_bus_hash(b2));
        CHECK("pseudo line for ldpc74.q is 3", algo_pseudo_line("ldpc74.q") == 3);
        algo_forget(b); algo_forget(b2); anim_bus_free(b); anim_bus_free(b2);
    }

    /* 其余高优先级算法动画都能跑出至少 1 帧 */
    struct { const char *id; int (*fn)(const AnimArgs *, AnimBus *); AnimArgs a; } jobs[] = {
        { "s03", algo_run_crc,    { .seed = 3, .p = {16, -1} } },
        { "s04", algo_run_gold,   { .seed = 3, .p = {16, 16, 1234} } },  /* 短 skip 加快测试 */
        { "s05", algo_run_rm,     { .seed = 3, .p = {0, 0.6, 2} } },
        { "s06", algo_run_llr,    { .seed = 3, .p = {4, 10} } },
        { "s07", algo_run_bvh,    { .seed = 3, .p = {0} } },
        { "s08", algo_run_tri,    { .seed = 3, .p = {2} } },
        { "s09", algo_run_traverse,{ .seed = 3, .p = {15} } },
        { "s10", algo_run_ldpc,   { .seed = 3, .p = {2, 2.0, 6} } },
        { "s11", algo_run_polar,  { .seed = 3, .p = {4, 8} } },
        { "s13", algo_run_pss,    { .seed = 3, .p = {0.4} } },
        { "s14", algo_run_mmse,   { .seed = 3, .p = {200} } },
        { "s15", algo_run_olla,   { .seed = 3, .p = {0.1, 0.5, 20} } },
        { "s16", algo_run_quant,  { .seed = 3, .p = {8, 4, 1} } },
        { "s17", algo_run_cordic, { .seed = 3, .p = {8, 30} } },
        { "s12", algo_run_ce,     { .seed = 3, .p = {10} } },
        { "s18", algo_run_sbr,    { .seed = 3, .p = {8} } },
        { "s19", algo_run_turbo,  { .seed = 3, .p = {2.0, 4} } },
        { "s20", algo_run_chol,   { .seed = 3, .p = {4} } },
        { "s21", algo_run_qr,     { .seed = 3, .p = {0} } },
        { "s22", algo_run_kbest,  { .seed = 3, .p = {0, 2} } },
        { "s22b",algo_run_kbest,  { .seed = 3, .p = {1, 2} } },
        { "s23", algo_run_pmi,    { .seed = 3, .p = {0.3} } },
        { "s24", algo_run_pf,     { .seed = 3, .p = {24, 8, 1} } },
        { "s25", algo_run_dpd,    { .seed = 3, .p = {0, 0} } },
        { "s25b",algo_run_dpd,    { .seed = 3, .p = {1, 0.08} } },
        { "s25c",algo_run_dpd,    { .seed = 3, .p = {2, 0.99} } },
    };
    int n_ok = 0;
    for (size_t i = 0; i < sizeof jobs / sizeof jobs[0]; i++) {
        AnimBus *b = anim_bus_new(1 << 16);
        int rc = jobs[i].fn(&jobs[i].a, b);
        long nf = anim_bus_nframes(b);
        if (rc == 0 && nf > 0) n_ok++;
        else printf("  [info] %s rc=%d frames=%ld\n", jobs[i].id, rc, nf);
        algo_forget(b); anim_bus_free(b);
    }
    CHECK("26 other algorithm animations produce frames", n_ok == 26);

    /* 条件断点表达式用真实 FFT trace */
    {
        AnimArgs a = { .seed = 1, .p = {0, 0, 8} };
        AnimBus *b = anim_bus_new(256);
        algo_run_fft8(&a, b);
        Em3dTrace *tr = algo_trace(b);
        int found = 0;
        for (long k = 0; tr && k < em3d_trace_nsteps(tr); k++)
            if (em3d_trace_eval(tr, k, "iter == 2 && idx >= 0") == 1) { found = 1; break; }
        CHECK("condition breakpoint iter==2 hits a FFT stage/butterfly", found);
        algo_forget(b); anim_bus_free(b);
    }

    TEST_SUMMARY("test_algo");
}
