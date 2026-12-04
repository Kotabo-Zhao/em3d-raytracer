/* test_nr_rx.c — 接收机全链路构件: 冷启动小区搜索 / AGC / CE 统计 / LLR 归一化 / OLLA */
#include "test_harness.h"
#include "em3d/nr_rx.h"
#include "em3d/nr_grid.h"
#include "em3d/channel.h"
#include "em3d/math3.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static void test_ssb_and_search(void) {
    NrSsbFmt f; nr_ssb_fmt_default(&f, 256, 15e3);
    const int Ls = nr_ssb_symbol_len(&f), win = 4 * Ls + 3 * 256;
    float *ssb = (float *)malloc(sizeof(float) * 8 * Ls), *rx = (float *)malloc(sizeof(float) * 2 * win);
    CHECK("ssb: CP = 18 samples at N = 256, waveform built", f.cp == 18 && nr_ssb_waveform(&f, 503, 1, ssb) == 0);
    /* PSS 符号 FFT 回到频域应为 PSS 序列 */
    double re[256], im[256];
    for (int i = 0; i < 256; i++) { re[i] = ssb[2 * (f.cp + i)]; im[i] = ssb[2 * (f.cp + i) + 1]; }
    nr_fft_pow2(re, im, 256, 0);
    float d[127]; nr_pss(503 % 3, d);
    double err = 0;
    for (int i = 0; i < 127; i++) { int b = ((56 + i - 120) % 256 + 256) % 256; err += fabs(re[b] / 16.0 - d[i]) + fabs(im[b] / 16.0); }
    CHECK("ssb: PSS symbol demodulates back to d_PSS(N_ID2) on k = 56..182", err < 1e-4);
    NrSyncChan c = { -1, 0, 3000.0, 40.0, 333, 7 };
    nr_sync_channel(&f, ssb, win, &c, rx);
    NrCellSearch r;
    nr_cell_search(&f, rx, win, &r);
    CHECK("search: 40 dB AWGN, CFO 3 kHz -> cell 503, exact timing, |CFO error| < 20 Hz",
          r.cell_id == 503 && r.timing == 333 && fabs(r.cfo_hz - 3000.0) < 20.0);
    c.cfo_hz = -6500.0;
    nr_sync_channel(&f, ssb, win, &c, rx);
    nr_cell_search(&f, rx, win, &r);
    CHECK("search: CFO -6.5 kHz (|CFO| < SCS/2) still resolved", r.cell_id == 503 && fabs(r.cfo_hz + 6500.0) < 50.0);
    NrCaptureStat hi, mid, lo;
    nr_capture_rate(&f, 2, 300, 5000, 10.0, 40, 3, &hi);
    nr_capture_rate(&f, 2, 300, 5000, 0.0, 40, 3, &mid);
    nr_capture_rate(&f, 2, 300, 5000, -9.0, 40, 3, &lo);
    printf("    capture TDL-C 300ns: 10 dB %d/40, 0 dB %d/40, -9 dB %d/40; CFO rms @10 dB %.1f Hz\n",
           hi.captured, mid.captured, lo.captured, hi.cfo_rms_hz);
    CHECK("capture: TDL-C, 10 dB -> 40/40 with timing within CP and CFO rms < 100 Hz",
          hi.captured == 40 && hi.timing_rms <= f.cp && hi.cfo_rms_hz < 100.0);
    CHECK("capture: rate grows with SNR (-9 dB < 0 dB <= 10 dB), Wilson CI brackets the rate",
          lo.captured < mid.captured && mid.captured <= hi.captured && lo.ci_lo <= lo.captured / 40.0 && lo.ci_hi >= lo.captured / 40.0);
    free(ssb); free(rx);
}

static void test_agc(void) {
    enum { N = 2048 };
    float *x = (float *)malloc(sizeof(float) * 2 * N), *y = (float *)malloc(sizeof(float) * 2 * N);
    NrAgc a; nr_agc_init(&a, -15.0, 0.5, 10);
    Em3dRng g = { 11 };
    double amp = pow(10.0, -40.0 / 20.0) / sqrt(2.0);
    int conv = -1;
    for (int b = 0; b < 40; b++) {
        if (b == 20) amp *= 10.0;   /* +20 dB 阶跃 */
        for (int i = 0; i < N; i++) { double u, v; em3d_rng_gauss2(&g, &u, &v); x[2 * i] = (float)(amp * u); x[2 * i + 1] = (float)(amp * v); }
        nr_agc_block(&a, x, y, N);
        if (b < 20 && conv < 0 && fabs(a.last_dbfs + 15.0) < 0.5) conv = b;
    }
    CHECK("agc: -40 dBFS input reaches -15 ± 0.5 dBFS within 15 blocks (mu = 0.5)", conv >= 0 && conv <= 15);
    CHECK("agc: re-converges after a +20 dB step, clip rate < 0.1%", fabs(a.last_dbfs + 15.0) < 0.5 && a.clip_rate < 1e-3);
    /* 10 bit ADC, -15 dBFS 高斯: SQNR ≈ 6.02*10 + 1.76 - 15 + 4.77(复数两路) 量级, 至少 45 dB */
    double e = 0, p = 0, gl = pow(10.0, a.gain_db / 20.0);
    nr_agc_block(&a, x, y, N);
    for (int i = 0; i < 2 * N; i++) { double r = x[i] * gl; e += (y[i] - r) * (y[i] - r); p += r * r; }
    CHECK("agc: 10-bit ADC quantization SQNR > 45 dB at target level", 10 * log10(p / e) > 45.0);
    free(x); free(y);
}

static void test_ce_llr(void) {
    PathList pl; chan_make_preset(CHAN_PRESET_TDL_C_300NS, 3.5, 42, &pl);
    NrCfg c; nr_default_cfg(&c); c.n_prb = 6; c.mcs = 9;
    NrCeStat ls0, ls20, lm0;
    c.ce_mode = NR_CE_LS_LINEAR; c.snr_db = 0;  nr_ce_stats(&c, &pl, 12, &ls0);
    c.snr_db = 20; nr_ce_stats(&c, &pl, 12, &ls20);
    c.ce_mode = NR_CE_LMMSE; c.snr_db = 0; nr_ce_stats(&c, &pl, 12, &lm0);
    printf("    CE NMSE: LS 0 dB %.1f (std %.2f), LS 20 dB %.1f, LMMSE 0 dB %.1f dB\n", ls0.mean_db, ls0.std_db, ls20.mean_db, lm0.mean_db);
    CHECK("ce stats: percentiles ordered p10 <= p50 <= p90, n = 12", ls0.n == 12 && ls0.p10_db <= ls0.p50_db && ls0.p50_db <= ls0.p90_db);
    CHECK("ce stats: LS NMSE drops >= 10 dB from 0 to 20 dB SNR", ls0.mean_db - ls20.mean_db >= 10.0);
    CHECK("ce stats: LMMSE beats LS at 0 dB", lm0.mean_db < ls0.mean_db);
    float l[6] = { 4, -8, 2, -2, 0, 8 };
    double k = nr_llr_normalize(l, 6, 1.0), s = 0;
    for (int i = 0; i < 6; i++) s += fabs(l[i]);
    CHECK("llr normalize: mean|LLR| = target, signs kept", fabs(s / 6 - 1.0) < 1e-6 && fabs(k - 0.25) < 1e-9 && l[1] < 0);
}

static void test_olla(void) {
    NrOlla o; NrOllaStat st;
    NrOllaAbs m = { 12, 3, 3, 1, 0.6 };
    nr_olla_init(&o, 0.1, 0.5); nr_olla_run_abstract(&o, &m, 60000, 1, &st);
    CHECK("olla: 3 dB optimistic SINR estimate, target 10% -> BLER within ±1% (60k TBs)", fabs(st.bler - 0.1) < 0.01 && st.final_offset_db > 0);
    nr_olla_init(&o, 0.3, 0.5); nr_olla_run_abstract(&o, &m, 60000, 2, &st);
    CHECK("olla: target 30% -> BLER within ±1%", fabs(st.bler - 0.3) < 0.01);
    m.est_bias_db = -4;
    nr_olla_init(&o, 0.1, 0.5); nr_olla_run_abstract(&o, &m, 60000, 3, &st);
    CHECK("olla: pessimistic estimate (-4 dB) -> negative offset, BLER within ±1%", fabs(st.bler - 0.1) < 0.01 && st.final_offset_db < 0);
    const double *thr = nr_olla_default_thr();
    nr_olla_init(&o, 0.1, 0.5);
    CHECK("olla: MCS selection is monotone in SINR and saturates at 0 / 28",
          nr_olla_select_mcs(&o, -20, thr, 29) == 0 && nr_olla_select_mcs(&o, 40, thr, 29) == 28 &&
          nr_olla_select_mcs(&o, 5, thr, 29) <= nr_olla_select_mcs(&o, 6, thr, 29));
    PathList pl; chan_make_preset(CHAN_PRESET_TDL_C_300NS, 3.5, 42, &pl);
    NrCfg c; nr_default_cfg(&c); c.n_prb = 6; c.snr_db = 14;
    double *tr = (double *)malloc(sizeof(double) * 3 * 160);
    nr_olla_init(&o, 0.1, 0.5);
    nr_olla_run_link(&o, &c, &pl, 3.0, 160, &st, tr);
    printf("    olla on link: BLER %.3f (second half %.3f), mean MCS %.1f, offset %.2f dB\n", st.bler, st.bler_last_half, st.mean_mcs, st.final_offset_db);
    CHECK("olla on real link (nr_run per TB): offset turns positive and backs MCS off from the biased choice",
          st.final_offset_db > 0 && tr[3 * 159] < tr[0] && st.bler_last_half < 0.3);
    free(tr);
}

int main(void) {
    printf("=== test_nr_rx: cell search / AGC / CE stats / LLR normalization / OLLA ===\n");
    test_ssb_and_search();
    test_agc();
    test_ce_llr();
    test_olla();
    TEST_SUMMARY("test_nr_rx");
}
