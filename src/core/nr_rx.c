/* nr_rx.c — 接收机全链路构件, 见 include/em3d/nr_rx.h */
#include "em3d/trace.h"
#include "em3d/nr_rx.h"
#include "em3d/nr_grid.h"
#include "em3d/chan38901.h"
#include "em3d/math3.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define RX_PI 3.14159265358979323846

/* ---------------- SSB 波形 ---------------- */
void nr_ssb_fmt_default(NrSsbFmt *f, int n_fft, double scs_hz) {
    f->n_fft = n_fft; f->cp = n_fft * 144 / 2048; f->scs_hz = scs_hz;
}
int nr_ssb_symbol_len(const NrSsbFmt *f) { return f->n_fft + f->cp; }

static int bin_of(int k, int n_fft) { return ((k - 120) % n_fft + n_fft) % n_fft; }   /* 240 子载波居中 */

/* 一个频域符号 (240 RE) -> 时域 (CP + n_fft), 单位能量 IFFT */
static void ofdm_sym(const NrSsbFmt *f, const float *g240, double *re, double *im, float *out) {
    const int N = f->n_fft;
    memset(re, 0, sizeof(double) * N); memset(im, 0, sizeof(double) * N);
    for (int k = 0; k < 240; k++) { int b = bin_of(k, N); re[b] = g240[2 * k]; im[b] = g240[2 * k + 1]; }
    nr_fft_pow2(re, im, N, 1);
    const double s = 1.0 / sqrt((double)N);
    for (int i = 0; i < f->cp + N; i++) {
        int t = (i - f->cp + N) % N;
        out[2 * i] = (float)(re[t] * s); out[2 * i + 1] = (float)(im[t] * s);
    }
}

int nr_ssb_waveform(const NrSsbFmt *f, int cell, uint64_t seed, float *out) {
    if (!f || f->n_fft < 256 || (f->n_fft & (f->n_fft - 1)) || cell < 0 || cell > 1007) return -1;
    float *g = (float *)calloc(4 * 240 * 2, sizeof(float));
    double *re = (double *)malloc(sizeof(double) * 2 * f->n_fft);
    if (!g || !re) { free(g); free(re); return -1; }
    nr_ssb_map_sync(cell, g);
    /* PBCH (符号 1, 3 全带; 符号 2 两侧 0..47 / 192..239): PBCH DM-RS 与数据都按 QPSK 单位功率填充 */
    Em3dRng rg = { seed ^ 0x55B0ULL };
    const float a = 0.70710678f;
    for (int s = 1; s <= 3; s++)
        for (int k = 0; k < 240; k++) {
            if (s == 2 && k >= 48 && k < 192) continue;
            uint64_t b = em3d_rng_u64(&rg);
            g[2 * (s * 240 + k)] = (b & 1) ? -a : a; g[2 * (s * 240 + k) + 1] = (b & 2) ? -a : a;
        }
    const int L = nr_ssb_symbol_len(f);
    for (int s = 0; s < 4; s++) ofdm_sym(f, g + 2 * 240 * s, re, re + f->n_fft, out + 2 * (size_t)L * s);
    free(g); free(re);
    return 0;
}

int nr_sync_channel(const NrSsbFmt *f, const float *ssb, int win, const NrSyncChan *c, float *rx) {
    const int L = 4 * nr_ssb_symbol_len(f);
    if (c->offset < 0 || c->offset + L + 64 > win) return -1;
    const double fs = f->n_fft * f->scs_hz;
    Em3dRng g = { c->seed ^ 0x51C0ULL };
    double tg_r[24], tg_i[24]; int td[24], nt = 1;
    tg_r[0] = 1; tg_i[0] = 0; td[0] = 0;
    if (c->tdl_model >= 0) {
        double tau[24], pw[24]; int los[24];
        nt = c38_tdl_taps((C38TdlModel)c->tdl_model, c->ds_ns, NAN, tau, pw, los);
        if (nt < 0) return -1;
        for (int i = 0; i < nt; i++) {
            double gr, gi;
            if (los[i]) { double ph = 2 * RX_PI * em3d_rng_u01(&g); gr = cos(ph); gi = sin(ph); }
            else { em3d_rng_gauss2(&g, &gr, &gi); gr *= sqrt(0.5); gi *= sqrt(0.5); }
            tg_r[i] = sqrt(pw[i]) * gr; tg_i[i] = sqrt(pw[i]) * gi;
            td[i] = (int)lround(tau[i] * 1e-9 * fs);
        }
    }
    /* 每 RE SNR: 时域单位 IFFT 下每个 RE 的能量 = 1, 噪声每 bin 方差 = 10^(-snr/10) -> 每样点同方差 */
    const double sig = sqrt(pow(10.0, -c->snr_db / 10.0) / 2.0);
    for (int n = 0; n < win; n++) {
        double yr = 0, yi = 0;
        for (int i = 0; i < nt; i++) {
            int m = n - c->offset - td[i];
            if (m < 0 || m >= L) continue;
            double xr = ssb[2 * m], xi = ssb[2 * m + 1];
            yr += tg_r[i] * xr - tg_i[i] * xi; yi += tg_r[i] * xi + tg_i[i] * xr;
        }
        double ph = 2 * RX_PI * c->cfo_hz * n / fs, cs = cos(ph), sn = sin(ph);
        double nr_, ni_; em3d_rng_gauss2(&g, &nr_, &ni_);
        rx[2 * n] = (float)(yr * cs - yi * sn + sig * nr_);
        rx[2 * n + 1] = (float)(yr * sn + yi * cs + sig * ni_);
    }
    return 0;
}

/* ---------------- 小区搜索 ---------------- */
int nr_cell_search(const NrSsbFmt *f, const float *rx, int n, NrCellSearch *out) {
    const int N = f->n_fft, Ls = nr_ssb_symbol_len(f), H = N / 2;
    if (n < 4 * Ls) return -1;
    memset(out, 0, sizeof(*out));
    double *re = (double *)malloc(sizeof(double) * 2 * N);
    double *pss_t = (double *)malloc(sizeof(double) * 2 * N * 3);
    if (!re || !pss_t) { free(re); free(pss_t); return -1; }
    double *im = re + N;
    /* 3 个 PSS 时域本地副本 (仅有用部分, 无 CP) */
    for (int id2 = 0; id2 < 3; id2++) {
        float d[127];
        nr_pss(id2, d);
        memset(re, 0, sizeof(double) * 2 * N);
        for (int i = 0; i < 127; i++) re[bin_of(56 + i, N)] = d[i];
        nr_fft_pow2(re, im, N, 1);
        for (int i = 0; i < N; i++) { pss_t[2 * (id2 * N + i)] = re[i] / sqrt((double)N); pss_t[2 * (id2 * N + i) + 1] = im[i] / sqrt((double)N); }
    }
    /* 分两段相关后非相干合并: 对 CFO 稳健, 两段相位差给出分数 CFO */
    double best = -1, best_c[4] = { 0 };
    int best_t = 0, best_id2 = 0;
    const int last = n - 4 * Ls + f->cp;
    for (int t = f->cp; t <= last; t++) {
        double e = 0;
        for (int i = 0; i < N; i++) e += (double)rx[2 * (t + i)] * rx[2 * (t + i)] + (double)rx[2 * (t + i) + 1] * rx[2 * (t + i) + 1];
        if (e <= 0) continue;
        for (int id2 = 0; id2 < 3; id2++) {
            const double *p = pss_t + 2 * id2 * N;
            double c[4] = { 0 };
            for (int h = 0; h < 2; h++)
                for (int i = h * H; i < (h + 1) * H; i++) {
                    double xr = rx[2 * (t + i)], xi = rx[2 * (t + i) + 1], pr = p[2 * i], pi = p[2 * i + 1];
                    c[2 * h] += xr * pr + xi * pi; c[2 * h + 1] += xi * pr - xr * pi;
                }
            double m = (c[0] * c[0] + c[1] * c[1] + c[2] * c[2] + c[3] * c[3]) / (e * (127.0 / N) * 0.5);
            if (m > best) { best = m; best_t = t; best_id2 = id2; memcpy(best_c, c, sizeof(c)); }
            EM3D_SCALAR("metric", m); EM3D_SCALAR("best", best); EM3D_SCALAR("best_t", best_t); EM3D_SCALAR("best_id2", best_id2);
            EM3D_STEP("pss.corr", id2, t); /* @step pss.corr */
        }
    }
    const double fs = N * f->scs_hz;
    double dphi = atan2(best_c[3] * best_c[0] - best_c[2] * best_c[1], best_c[2] * best_c[0] + best_c[3] * best_c[1]);
    double cfo = dphi / (2 * RX_PI * H / fs);
    out->n_id2 = best_id2; out->timing = best_t - f->cp; out->cfo_hz = cfo; out->pss_metric = best;
    EM3D_SCALAR("cfo_hz", cfo);
    EM3D_STEP("pss.cfo", 3, best_t); /* @step pss.cfo */
    /* CFO 校正后 FFT PSS / SSS 符号 */
    double Yp[2 * 127], Ys[2 * 127];
    for (int s = 0; s < 2; s++) {
        int t0 = best_t + (s ? 2 * Ls : 0);
        for (int i = 0; i < N; i++) {
            int nn = t0 + i;
            double ph = -2 * RX_PI * cfo * nn / fs, cs = cos(ph), sn = sin(ph);
            double xr = (nn < n) ? rx[2 * nn] : 0, xi = (nn < n) ? rx[2 * nn + 1] : 0;
            re[i] = xr * cs - xi * sn; im[i] = xr * sn + xi * cs;
        }
        nr_fft_pow2(re, im, N, 0);
        double *Y = s ? Ys : Yp;
        for (int i = 0; i < 127; i++) { int b = bin_of(56 + i, N); Y[2 * i] = re[b]; Y[2 * i + 1] = im[b]; }
    }
    float dp[127];
    nr_pss(best_id2, dp);
    double hr[127], hi[127];
    for (int i = 0; i < 127; i++) { hr[i] = Yp[2 * i] * dp[i]; hi[i] = Yp[2 * i + 1] * dp[i]; }   /* d = ±1 */
    double sb = -1e300;
    int b1 = 0;
    for (int id1 = 0; id1 < 336; id1++) {
        float ds[127];
        nr_sss(id1, best_id2, ds);
        double m = 0;
        for (int i = 0; i < 127; i++) m += ds[i] * (Ys[2 * i] * hr[i] + Ys[2 * i + 1] * hi[i]);
        if (m > sb) { sb = m; b1 = id1; }
        EM3D_SCALAR("sss_m", m); EM3D_SCALAR("sss_best", b1);
        EM3D_STEP("sss.corr", 4, id1); /* @step sss.corr */
    }
    double eh = 0; for (int i = 0; i < 127; i++) eh += hr[i] * hr[i] + hi[i] * hi[i];
    out->n_id1 = b1; out->cell_id = 3 * b1 + best_id2; out->sss_metric = eh > 0 ? sb / eh : 0;
    /* 细 CFO: 检出 SSS 后, PSS 与 SSS 两个符号 (间隔 2 个符号) 的信道估计相位差 */
    {
        float ds[127];
        nr_sss(b1, best_id2, ds);
        double xr = 0, xi = 0;
        for (int i = 0; i < 127; i++) {
            double sr = Ys[2 * i] * ds[i], si = Ys[2 * i + 1] * ds[i];
            xr += sr * hr[i] + si * hi[i]; xi += si * hr[i] - sr * hi[i];
        }
        out->cfo_hz += atan2(xi, xr) / (2 * RX_PI * 2.0 * Ls / fs);
    }
    free(re); free(pss_t);
    return 0;
}

int nr_capture_rate(const NrSsbFmt *f, int model, double ds, double cfo_max, double snr, int trials, uint64_t seed,
                    NrCaptureStat *o) {
    memset(o, 0, sizeof(*o));
    const int Ls = nr_ssb_symbol_len(f), win = 4 * Ls + 3 * f->n_fft;
    float *ssb = (float *)malloc(sizeof(float) * 2 * 4 * Ls), *rx = (float *)malloc(sizeof(float) * 2 * win);
    if (!ssb || !rx) { free(ssb); free(rx); return -1; }
    Em3dRng g = { seed ^ 0xCA97ULL };
    double te2 = 0, fe2 = 0;
    for (int t = 0; t < trials; t++) {
        int cell = (int)(em3d_rng_u64(&g) % 1008);
        NrSyncChan c = { model, ds, cfo_max * (2 * em3d_rng_u01(&g) - 1), snr,
                         (int)(em3d_rng_u64(&g) % (uint64_t)(2 * f->n_fft)), em3d_rng_u64(&g) };
        nr_ssb_waveform(f, cell, c.seed, ssb);
        nr_sync_channel(f, ssb, win, &c, rx);
        NrCellSearch r;
        nr_cell_search(f, rx, win, &r);
        int terr = r.timing - c.offset;
        if (r.cell_id == cell && abs(terr) <= f->cp) {
            o->captured++;
            te2 += (double)terr * terr; fe2 += (r.cfo_hz - c.cfo_hz) * (r.cfo_hz - c.cfo_hz);
        }
    }
    o->trials = trials;
    nr_wilson_ci(o->captured, trials, 1.96, &o->ci_lo, &o->ci_hi);
    if (o->captured) { o->timing_rms = sqrt(te2 / o->captured); o->cfo_rms_hz = sqrt(fe2 / o->captured); }
    free(ssb); free(rx);
    return 0;
}

/* ---------------- AGC ---------------- */
void nr_agc_init(NrAgc *a, double target, double mu, int adc_bits) {
    memset(a, 0, sizeof(*a));
    a->target_dbfs = target; a->mu = mu; a->adc_bits = adc_bits;
    a->min_gain_db = -60; a->max_gain_db = 80;
}

double nr_agc_block(NrAgc *a, const float *in, float *out, int n) {
    const double g = pow(10.0, a->gain_db / 20.0);
    const double q = a->adc_bits > 0 ? 1.0 / (double)(1 << (a->adc_bits - 1)) : 0.0;
    double p = 0; int clip = 0;
    for (int i = 0; i < 2 * n; i++) {
        double v = in[i] * g;
        if (v > 1.0) { v = 1.0; clip++; } else if (v < -1.0) { v = -1.0; clip++; }
        if (q > 0) { v = floor(v / q) * q + 0.5 * q; if (v > 1.0 - 0.5 * q) v = 1.0 - 0.5 * q; }   /* 中升型量化 */
        out[i] = (float)v;
        p += v * v;
    }
    double dbfs = 10.0 * log10(p / (n > 0 ? n : 1) + 1e-30);
    a->last_dbfs = dbfs; a->clip_rate = (double)clip / (2.0 * (n > 0 ? n : 1));
    a->gain_db += a->mu * (a->target_dbfs - dbfs);
    if (a->gain_db < a->min_gain_db) a->gain_db = a->min_gain_db;
    if (a->gain_db > a->max_gain_db) a->gain_db = a->max_gain_db;
    return dbfs;
}

/* ---------------- CE 统计 ---------------- */
static int cmp_d(const void *x, const void *y) { double a = *(const double *)x, b = *(const double *)y; return (a > b) - (a < b); }

int nr_ce_stats(const NrCfg *cfg, const PathList *pl, int n_tb, NrCeStat *o) {
    if (n_tb <= 0) return -1;
    double *v = (double *)malloc(sizeof(double) * n_tb);
    NrResult *r = (NrResult *)malloc(sizeof(NrResult));
    if (!v || !r) { free(v); free(r); return -1; }
    double s = 0, s2 = 0;
    for (int i = 0; i < n_tb; i++) {
        NrCfg c = *cfg;
        c.seed = cfg->seed + (uint64_t)i * 0x9E3779B97F4A7C15ULL;
        if (nr_run(&c, pl, r) != 0) { free(v); free(r); return -1; }
        v[i] = r->ce_mse_db; s += v[i]; s2 += v[i] * v[i];
    }
    qsort(v, (size_t)n_tb, sizeof(double), cmp_d);
    o->n = n_tb; o->mean_db = s / n_tb;
    o->std_db = sqrt(fmax(0.0, s2 / n_tb - o->mean_db * o->mean_db));
    o->p10_db = v[(int)(0.1 * (n_tb - 1))]; o->p50_db = v[(int)(0.5 * (n_tb - 1))]; o->p90_db = v[(int)(0.9 * (n_tb - 1))];
    free(v); free(r);
    return 0;
}

/* ---------------- LLR 归一化 ---------------- */
double nr_llr_normalize(float *llr, int n, double target) {
    double s = 0;
    for (int i = 0; i < n; i++) s += fabs(llr[i]);
    if (n <= 0 || s <= 0) return 1.0;
    double k = target / (s / n);
    for (int i = 0; i < n; i++) llr[i] = (float)(llr[i] * k);
    return k;
}

/* ---------------- OLLA ---------------- */
void nr_olla_init(NrOlla *o, double target, double step) {
    memset(o, 0, sizeof(*o));
    o->target_bler = target; o->step_db = step; o->min_db = -20; o->max_db = 20;
}

void nr_olla_update(NrOlla *o, int ack) {
    if (ack) { o->offset_db -= o->step_db * o->target_bler / (1.0 - o->target_bler); o->n_ack++; }
    else { o->offset_db += o->step_db; o->n_nack++; }
    if (o->offset_db < o->min_db) o->offset_db = o->min_db;
    if (o->offset_db > o->max_db) o->offset_db = o->max_db;
    EM3D_SCALAR("ack", ack); EM3D_SCALAR("offset", o->offset_db);
    EM3D_STEP("olla.update", (int)(o->n_ack + o->n_nack), ack); /* @step olla.update */
}

int nr_olla_select_mcs(const NrOlla *o, double sinr, const double *thr, int n) {
    double s = sinr - o->offset_db;
    int m = 0;
    for (int i = 0; i < n; i++) if (thr[i] <= s) m = i;
    return m;
}

const double *nr_olla_default_thr(void) {
    /* MCS 表 1 单层 AWGN 10% BLER 近似阈值 (dB): QPSK 0..9, 16QAM 10..16, 64QAM 17..28 */
    static const double t[29] = { -6.5, -5.5, -4.5, -3.5, -2.5, -1.5, -0.6, 0.3, 1.2, 2.1,
                                  2.8, 3.6, 4.5, 5.4, 6.3, 7.1, 7.9, 8.6, 9.4, 10.2, 11.0, 11.8, 12.7, 13.5,
                                  14.4, 15.3, 16.1, 17.0, 18.0 };
    return t;
}

int nr_olla_run_abstract(NrOlla *o, const NrOllaAbs *m, long n, uint64_t seed, NrOllaStat *st) {
    const double *thr = nr_olla_default_thr();
    Em3dRng g = { seed ^ 0x011AULL };
    memset(st, 0, sizeof(*st));
    double ms = 0; long nack2 = 0;
    for (long i = 0; i < n; i++) {
        double z0, z1;
        em3d_rng_gauss2(&g, &z0, &z1);
        double s = m->sinr_mean_db + m->sinr_std_db * z0;
        double est = s + m->est_bias_db + m->est_noise_db * z1;
        int mcs = nr_olla_select_mcs(o, est, thr, 29);
        double bl = 1.0 / (1.0 + exp((s - thr[mcs]) / m->slope_db + log(9.0)));
        int ack = em3d_rng_u01(&g) >= bl;
        nr_olla_update(o, ack);
        if (!ack) { st->n_nack++; if (i >= n / 2) nack2++; }
        ms += mcs;
    }
    st->n_tb = n; st->bler = (double)st->n_nack / (double)n; st->mean_mcs = ms / (double)n;
    st->final_offset_db = o->offset_db; st->bler_last_half = (double)nack2 / (double)(n - n / 2);
    return 0;
}

int nr_olla_run_link(NrOlla *o, const NrCfg *cfg, const PathList *pl, double bias, int n, NrOllaStat *st, double *trace) {
    const double *thr = nr_olla_default_thr();
    NrResult *r = (NrResult *)malloc(sizeof(NrResult));
    if (!r || n <= 0) { free(r); return -1; }
    memset(st, 0, sizeof(*st));
    double ms = 0; long nack2 = 0;
    for (int i = 0; i < n; i++) {
        NrCfg c = *cfg;
        c.seed = cfg->seed + (uint64_t)i * 0x9E3779B97F4A7C15ULL;
        c.mcs = nr_olla_select_mcs(o, cfg->snr_db + bias, thr, 29);
        if (nr_run(&c, pl, r) != 0) { free(r); return -1; }
        int ack = r->crc_ok != 0;
        if (trace) { trace[3 * i] = c.mcs; trace[3 * i + 1] = o->offset_db; trace[3 * i + 2] = ack; }
        nr_olla_update(o, ack);
        if (!ack) { st->n_nack++; if (i >= n / 2) nack2++; }
        ms += c.mcs;
    }
    st->n_tb = n; st->bler = (double)st->n_nack / n; st->mean_mcs = ms / n;
    st->final_offset_db = o->offset_db; st->bler_last_half = (double)nack2 / (double)(n - n / 2);
    free(r);
    return 0;
}
