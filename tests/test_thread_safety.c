/* test_thread_safety.c — 核心库并发安全回归测试
   覆盖: (1) em3d_once / em3d_mutex 平台原语; (2) nr_fft128_radix2 旋转因子表的
   并发首次初始化; (3) LDPC 图缓存在多线程、多配置 (> 4 个不同图, 强制驱逐) 下的
   查找/插入/引用计数, 并要求并发结果与串行基线逐位一致。
   建议配合 -fsanitize=thread 运行 (见 Makefile 的 tsan 目标)。 */
#include "test_harness.h"
#include "em3d/nr_phy.h"
#include "em3d/channel.h"
#include "em3d/platform.h"
#include "nr_phy_internal.h"
#include <string.h>

/* ---------- 1. 平台原语 ---------- */
static em3d_once_t  g_once = EM3D_ONCE_INIT;
static em3d_mutex_t g_mu   = EM3D_MUTEX_INIT;
static em3d_atomic_int g_once_calls;
static long g_counter = 0;
static void once_fn(void) { atomic_fetch_add(&g_once_calls, 1); }
static void prim_worker(void *arg) {
    (void)arg;
    for (int i = 0; i < 20000; i++) {
        em3d_once(&g_once, once_fn);
        em3d_mutex_lock(&g_mu);
        g_counter++;
        em3d_mutex_unlock(&g_mu);
    }
}

/* ---------- 2. FFT 并发首次调用 ---------- */
typedef struct { double re[128], im[128]; } FftJob;
static void fft_worker(void *arg) {
    FftJob *j = (FftJob *)arg;
    for (int i = 0; i < 128; i++) { j->re[i] = (i % 7) - 3.0; j->im[i] = (i % 5) * 0.5; }
    nr_fft128_radix2(j->re, j->im, 0);
    nr_fft128_radix2(j->re, j->im, 1);
    for (int i = 0; i < 128; i++) { j->re[i] /= 128.0; j->im[i] /= 128.0; }   /* 逆变换不含 1/N */
}

/* ---------- 3. LDPC 缓存并发 ---------- */
#define NCFG 6
static const int CFG_MCS[NCFG] = { 2, 6, 10, 14, 19, 24 };
static const int CFG_PRB[NCFG] = { 6, 12, 10, 24, 8, 16 };
typedef struct {
    int idx, n_tb;
    const PathList *pl;
    NrResult res;
    int rc;
} RunJob;
static void make_cfg(NrCfg *c, int idx) {
    nr_default_cfg(c);
    c->mcs = CFG_MCS[idx]; c->n_prb = CFG_PRB[idx];
    c->snr_db = 8.0 + 2.0 * idx; c->seed = 1000u + (unsigned)idx;
}
static void run_worker(void *arg) {
    RunJob *j = (RunJob *)arg;
    NrCfg c; make_cfg(&c, j->idx);
    j->rc = nr_run_avg(&c, j->pl, j->n_tb, &j->res);
}

int main(void) {
    /* 1 */
    {
        Em3dThread *th[8];
        for (int t = 0; t < 8; t++) th[t] = em3d_thread_create(prim_worker, NULL);
        for (int t = 0; t < 8; t++) { if (th[t]) em3d_thread_join(th[t]); else prim_worker(NULL); }
        CHECK("em3d_once runs the init function exactly once across 8 threads",
              em3d_atomic_load(&g_once_calls) == 1);
        CHECK("em3d_mutex serialises 8 x 20000 increments without loss", g_counter == 8L * 20000L);
    }
    /* 2 */
    {
        static FftJob jobs[8];
        Em3dThread *th[8];
        for (int t = 0; t < 8; t++) th[t] = em3d_thread_create(fft_worker, &jobs[t]);
        for (int t = 0; t < 8; t++) { if (th[t]) em3d_thread_join(th[t]); else fft_worker(&jobs[t]); }
        double maxerr = 0.0;
        for (int t = 0; t < 8; t++)
            for (int i = 0; i < 128; i++) {
                double er = fabs(jobs[t].re[i] - ((i % 7) - 3.0));
                double ei = fabs(jobs[t].im[i] - (i % 5) * 0.5);
                if (er > maxerr) maxerr = er;
                if (ei > maxerr) maxerr = ei;
            }
        CHECK("Concurrent first-call nr_fft128_radix2 FFT->IFFT round trip error < 1e-12", maxerr < 1e-12);
    }
    /* 3 */
    {
        PathList pl;
        chan_make_preset(CHAN_PRESET_TDL_C_300NS, 3.5, 7, &pl);
        static RunJob serial[2][NCFG], conc[2][NCFG];
        const int ntb_opts[2] = { 2, 4 };   /* 2 = 串行路径共用缓存图; 4 = 多线程 worker 路径 */
        for (int k = 0; k < 2; k++)
            for (int i = 0; i < NCFG; i++) {
                serial[k][i].idx = i; serial[k][i].n_tb = ntb_opts[k]; serial[k][i].pl = &pl;
                run_worker(&serial[k][i]);
            }
        int all_ok = 1;
        for (int round = 0; round < 3; round++) {
            Em3dThread *th[2 * NCFG];
            for (int k = 0; k < 2; k++)
                for (int i = 0; i < NCFG; i++) {
                    RunJob *j = &conc[k][i];
                    memset(j, 0, sizeof(*j));
                    j->idx = i; j->n_tb = ntb_opts[k]; j->pl = &pl;
                    th[k * NCFG + i] = em3d_thread_create(run_worker, j);
                }
            for (int k = 0; k < 2; k++)
                for (int i = 0; i < NCFG; i++) {
                    if (th[k * NCFG + i]) em3d_thread_join(th[k * NCFG + i]);
                    else run_worker(&conc[k][i]);
                }
            for (int k = 0; k < 2; k++)
                for (int i = 0; i < NCFG; i++) {
                    const RunJob *a = &serial[k][i], *b = &conc[k][i];
                    if (a->rc != b->rc || a->res.bler != b->res.bler || a->res.ber != b->res.ber ||
                        a->res.throughput_mbps != b->res.throughput_mbps) all_ok = 0;
                }
        }
        int serial_ok = 1;
        for (int k = 0; k < 2; k++) for (int i = 0; i < NCFG; i++) if (serial[k][i].rc != 0) serial_ok = 0;
        CHECK("Serial nr_run_avg baseline succeeds for 6 MCS/PRB configs (> 4 LDPC graphs, forces eviction)", serial_ok);
        CHECK("12 concurrent nr_run_avg x 3 rounds match serial BLER/BER/throughput bit-exactly", all_ok);

        NrCfg c; make_cfg(&c, 3);
        NrSweepResult s1, s2;
        int r1 = nr_sweep_snr(&c, &pl, &s1);
        int r2 = nr_sweep_snr(&c, &pl, &s2);
        int same = (r1 == 0 && r2 == 0);
        for (int i = 0; same && i < NR_SWEEP_PTS; i++)
            if (s1.bler_irc[i] != s2.bler_irc[i] || s1.bler_q6[i] != s2.bler_q6[i] ||
                s1.nmse_ls[i] != s2.nmse_ls[i]) same = 0;
        CHECK("nr_sweep_snr (7 threads x nested nr_run_avg) is repeatable run-to-run", same);
    }
    TEST_SUMMARY("test_thread_safety");
}
