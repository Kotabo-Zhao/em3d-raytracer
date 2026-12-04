/* nr_rf.c — 射频与数字前端, 见 include/em3d/nr_rf.h */
#include "em3d/nr_rf.h"
#include "em3d/trace.h"
#include "em3d/nr_grid.h"
#include "em3d/math3.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define RF_PI 3.14159265358979323846

/* ---------------- 记忆多项式 PA ---------------- */
void nr_mp_identity(NrMemPoly *p, int K, int M) {
    memset(p, 0, sizeof(*p));
    p->K = K; p->M = M; p->re[0][0] = 1.0;
}

void nr_pa_default(NrMemPoly *p) {
    /* Ding, Zhou, Morgan et al., "A robust digital baseband predistorter constructed using memory polynomials", 2004;
       表按 [记忆 m][阶次 k] 排: a10 a30 a50 / a11 a31 a51 / a12 a32 a52 */
    static const double a[3][3][2] = {
        { { 1.0513, 0.0904 }, { -0.0542, -0.2900 }, { -0.9657, -0.7028 } },
        { { -0.0680, -0.0023 }, { 0.2234, 0.2317 }, { -0.2451, -0.3735 } },
        { { 0.0289, -0.0054 }, { -0.0621, -0.0932 }, { 0.1229, 0.1508 } } };
    memset(p, 0, sizeof(*p));
    p->K = 3; p->M = 3;
    for (int k = 0; k < 3; k++) for (int m = 0; m < 3; m++) { p->re[k][m] = a[m][k][0]; p->im[k][m] = a[m][k][1]; }
}

/* 基函数 φ_{k,m}[n] = x[n-m] |x[n-m]|^{2k} */
static void basis(const float *x, int n, int i, int K, int M, double *br, double *bi) {
    for (int m = 0; m < M; m++) {
        double xr = 0, xi = 0;
        if (i - m >= 0) { xr = x[2 * (i - m)]; xi = x[2 * (i - m) + 1]; }
        double a2 = xr * xr + xi * xi, w = 1.0;
        for (int k = 0; k < K; k++) { br[k * M + m] = xr * w; bi[k * M + m] = xi * w; w *= a2; }
    }
    (void)n;
}

void nr_mp_apply(const NrMemPoly *p, const float *x, float *y, int n) {
    double br[NR_MP_MAX_K * NR_MP_MAX_M], bi[NR_MP_MAX_K * NR_MP_MAX_M];
    float *tmp = (float *)malloc(sizeof(float) * 2 * (size_t)n);   /* 允许 x == y */
    if (!tmp) return;
    for (int i = 0; i < n; i++) {
        basis(x, n, i, p->K, p->M, br, bi);
        double yr = 0, yi = 0;
        for (int k = 0; k < p->K; k++)
            for (int m = 0; m < p->M; m++) {
                double cr = p->re[k][m], ci = p->im[k][m], r = br[k * p->M + m], q = bi[k * p->M + m];
                yr += cr * r - ci * q; yi += cr * q + ci * r;
            }
        tmp[2 * i] = (float)yr; tmp[2 * i + 1] = (float)yi;
    }
    memcpy(y, tmp, sizeof(float) * 2 * (size_t)n);
    free(tmp);
}

/* 复数线性方程组 (P <= 16), 部分主元高斯消元; A 为 P×P 行主序 */
static int csolve(int P, double *ar, double *ai, double *br, double *bi) {
    for (int c = 0; c < P; c++) {
        int piv = c; double best = 0;
        for (int r = c; r < P; r++) { double m = ar[r * P + c] * ar[r * P + c] + ai[r * P + c] * ai[r * P + c]; if (m > best) { best = m; piv = r; } }
        if (best < 1e-300) return -1;
        if (piv != c) {
            for (int j = 0; j < P; j++) {
                double t = ar[c * P + j]; ar[c * P + j] = ar[piv * P + j]; ar[piv * P + j] = t;
                t = ai[c * P + j]; ai[c * P + j] = ai[piv * P + j]; ai[piv * P + j] = t;
            }
            double t = br[c]; br[c] = br[piv]; br[piv] = t; t = bi[c]; bi[c] = bi[piv]; bi[piv] = t;
        }
        double pr = ar[c * P + c], pi = ai[c * P + c], d = pr * pr + pi * pi;
        for (int r = c + 1; r < P; r++) {
            double xr = ar[r * P + c], xi = ai[r * P + c];
            double fr = (xr * pr + xi * pi) / d, fi = (xi * pr - xr * pi) / d;   /* f = A[r][c] / A[c][c] */
            for (int j = c; j < P; j++) {
                double ur = ar[c * P + j], ui = ai[c * P + j];
                ar[r * P + j] -= fr * ur - fi * ui; ai[r * P + j] -= fr * ui + fi * ur;
            }
            br[r] -= fr * br[c] - fi * bi[c]; bi[r] -= fr * bi[c] + fi * br[c];
        }
    }
    for (int r = P - 1; r >= 0; r--) {
        double sr = br[r], si = bi[r];
        for (int j = r + 1; j < P; j++) { sr -= ar[r * P + j] * br[j] - ai[r * P + j] * bi[j]; si -= ar[r * P + j] * bi[j] + ai[r * P + j] * br[j]; }
        double pr = ar[r * P + r], pi = ai[r * P + r], d = pr * pr + pi * pi;
        br[r] = (sr * pr + si * pi) / d; bi[r] = (si * pr - sr * pi) / d;
    }
    return 0;
}

/* DAC 满幅限幅 (保相位) */
int nr_dac_clip(float *x, int n, double a_max) {
    int c = 0;
    for (int i = 0; i < n; i++) {
        double a = hypot(x[2 * i], x[2 * i + 1]);
        if (a > a_max) { double s = a_max / a; x[2 * i] = (float)(x[2 * i] * s); x[2 * i + 1] = (float)(x[2 * i + 1] * s); c++; }
    }
    return c;
}

/* LS: 找 w 使 Σ_n |t[n] - Σ_p w_p φ_p(u)[n]|² 最小 */
static int mp_fit(const float *u, const float *t, int n, int K, int M, double loading, NrMemPoly *w) {
    const int P = K * M;
    double ar[256] = { 0 }, ai[256] = { 0 }, br[16] = { 0 }, bi[16] = { 0 }, fr[16], fi[16];
    for (int i = 0; i < n; i++) {
        basis(u, n, i, K, M, fr, fi);
        for (int a = 0; a < P; a++) {
            for (int b = 0; b < P; b++) {   /* A += φ^H φ */
                ar[a * P + b] += fr[a] * fr[b] + fi[a] * fi[b];
                ai[a * P + b] += fr[a] * fi[b] - fi[a] * fr[b];
            }
            br[a] += fr[a] * t[2 * i] + fi[a] * t[2 * i + 1];
            bi[a] += fr[a] * t[2 * i + 1] - fi[a] * t[2 * i];
        }
    }
    /* 列均衡: A' = D^-1/2 A D^-1/2, 高阶基函数幅度相差几个数量级时保持条件数可控 */
    double d[16];
    for (int a = 0; a < P; a++) d[a] = ar[a * P + a] > 0 ? 1.0 / sqrt(ar[a * P + a]) : 1.0;
    for (int a = 0; a < P; a++) {
        for (int b = 0; b < P; b++) { ar[a * P + b] *= d[a] * d[b]; ai[a * P + b] *= d[a] * d[b]; }
        br[a] *= d[a]; bi[a] *= d[a];
        ar[a * P + a] += loading;
    }
    if (csolve(P, ar, ai, br, bi)) return -1;
    memset(w, 0, sizeof(*w));
    w->K = K; w->M = M;
    for (int k = 0; k < K; k++) for (int m = 0; m < M; m++) { w->re[k][m] = br[k * M + m] * d[k * M + m]; w->im[k][m] = bi[k * M + m] * d[k * M + m]; }
    return 0;
}

int nr_dpd_train(const NrMemPoly *pa, const float *x, int n, int K, int M, int n_iter, double loading, NrMemPoly *dpd) {
    if (K < 1 || K > NR_MP_MAX_K || M < 1 || M > NR_MP_MAX_M || n <= 0) return -1;
    float *z = (float *)malloc(sizeof(float) * 2 * (size_t)n), *y = (float *)malloc(sizeof(float) * 2 * (size_t)n);
    if (!z || !y) { free(z); free(y); return -1; }
    nr_mp_identity(dpd, K, M);
    /* 目标线性增益: PA 小信号增益 Σ_m a_{0,m} 的幅度 (保持输出功率, 相位不强制) */
    double gr = 0, gi = 0;
    for (int m = 0; m < pa->M; m++) { gr += pa->re[0][m]; gi += pa->im[0][m]; }
    double g = hypot(gr, gi);
    int rc = 0;
    for (int it = 0; it < n_iter && !rc; it++) {
        nr_mp_apply(dpd, x, z, n);
        nr_dac_clip(z, n, NR_DAC_FULL_SCALE);
        nr_mp_apply(pa, z, y, n);
        for (int i = 0; i < 2 * n; i++) y[i] = (float)(y[i] / g);
        rc = mp_fit(y, z, n, K, M, loading, dpd);   /* 后失真器: y/G -> z, 复制为预失真器 */
        double e2 = 0;
        for (int i = 0; i < n; i++) {
            double dr = z[2 * i] - y[2 * i], di = z[2 * i + 1] - y[2 * i + 1];
            e2 += dr * dr + di * di;
        }
        EM3D_SCALAR("e2", e2 / (n > 0 ? n : 1)); EM3D_SCALAR("g", g);
        EM3D_STEP("dpd.ila", it, 0); /* @step dpd.ila */
    }
    free(z); free(y);
    return rc;
}

/* ---------------- 相噪 ---------------- */
static const NrPnTemplate k_pn[3] = {
    { "lo-3.5GHz", -74.0, 3, 1, { 30e3, 30e3, 20e6 }, { 1e6 } },
    { "lo-28GHz", -58.0, 3, 1, { 30e3, 30e3, 20e6 }, { 1e6 } },
    { "free-running", -50.0, 1, 0, { 10e3 }, { 0 } },
};
int nr_pn_template_count(void) { return 3; }
const NrPnTemplate *nr_pn_template(int i) { return (i >= 0 && i < 3) ? &k_pn[i] : NULL; }

double nr_pn_psd_dbc(const NrPnTemplate *t, double f) {
    double v = t->psd0_dbc;
    for (int i = 0; i < t->n_z; i++) v += 10.0 * log10(1.0 + (f / t->fz[i]) * (f / t->fz[i]));
    for (int i = 0; i < t->n_p; i++) v -= 10.0 * log10(1.0 + (f / t->fp[i]) * (f / t->fp[i]));
    return v;
}

double nr_pn_rms_rad(const NrPnTemplate *t, double lo, double hi) {
    const int N = 4000;
    double s = 0, a = log(lo), b = log(hi), h = (b - a) / N;
    for (int i = 0; i <= N; i++) {
        double f = exp(a + i * h), w = (i == 0 || i == N) ? 0.5 : 1.0;
        s += w * pow(10.0, nr_pn_psd_dbc(t, f) / 10.0) * f * h;   /* df = f d(ln f) */
    }
    return sqrt(2.0 * s);
}

int nr_pn_generate(const NrPnTemplate *t, double fs, int n, uint64_t seed, double *phi) {
    if (!t || n < 4 || (n & (n - 1))) return -1;
    double *re = (double *)malloc(sizeof(double) * 2 * (size_t)n);
    if (!re) return -1;
    double *im = re + n;
    Em3dRng g = { seed ^ 0x9A5EULL };
    for (int k = 0; k < n; k++) {
        int kk = k <= n / 2 ? k : k - n;
        double f = fabs((double)kk) * fs / n;
        double sd = k == 0 ? 0.0 : sqrt(2.0 * pow(10.0, nr_pn_psd_dbc(t, f) / 10.0) * fs * n / 2.0);
        double u, v; em3d_rng_gauss2(&g, &u, &v);
        re[k] = sd * u; im[k] = sd * v;
    }
    nr_fft_pow2(re, im, n, 1);   /* 不归一的逆变换 Σ X e^{+j}, 取实部后 /N */
    for (int i = 0; i < n; i++) phi[i] = re[i] / n;
    free(re);
    return 0;
}

void nr_apply_phase(const double *phi, float *x, int n) {
    for (int i = 0; i < n; i++) {
        double c = cos(phi[i]), s = sin(phi[i]), r = x[2 * i], q = x[2 * i + 1];
        x[2 * i] = (float)(r * c - q * s); x[2 * i + 1] = (float)(r * s + q * c);
    }
}

/* ---------------- IQ / DC / SFO ---------------- */
void nr_iq_default(NrIqImb *q) {
    memset(q, 0, sizeof(*q));
    q->n_taps = 1; q->h_i[0] = 1.0; q->h_q[0] = 1.0;
}

void nr_iq_apply(const NrIqImb *q, const float *x, float *y, int n) {
    const double g = pow(10.0, q->gain_db / 20.0), ph = q->phase_deg * RF_PI / 180.0, c = cos(ph), s = sin(ph);
    float *t = (float *)malloc(sizeof(float) * 2 * (size_t)n);
    if (!t) return;
    for (int i = 0; i < n; i++) {
        double fi = 0, fq_i = 0, fq_q = 0;
        for (int k = 0; k < q->n_taps && k <= i; k++) {
            fi += q->h_i[k] * x[2 * (i - k)];
            fq_i += q->h_q[k] * x[2 * (i - k)];
            fq_q += q->h_q[k] * x[2 * (i - k) + 1];
        }
        t[2 * i] = (float)(fi + q->dc_re);
        t[2 * i + 1] = (float)(g * (c * fq_q - s * fq_i) + q->dc_im);
    }
    memcpy(y, t, sizeof(float) * 2 * (size_t)n);
    free(t);
}

static void fir_resp(const double *h, int n, double f, double *r, double *i) {
    *r = 0; *i = 0;
    for (int k = 0; k < n; k++) { *r += h[k] * cos(2 * RF_PI * f * k); *i -= h[k] * sin(2 * RF_PI * f * k); }
}

double nr_iq_irr_db(const NrIqImb *q, double f) {
    const double g = pow(10.0, q->gain_db / 20.0), ph = q->phase_deg * RF_PI / 180.0;
    double hir, hii, hqr, hqi;
    /* μ(f) = (H_I(f) + g H_Q(f) e^{-jφ}) / 2 */
    fir_resp(q->h_i, q->n_taps, f, &hir, &hii); fir_resp(q->h_q, q->n_taps, f, &hqr, &hqi);
    double mr = 0.5 * (hir + g * (hqr * cos(ph) + hqi * sin(ph))), mi = 0.5 * (hii + g * (hqi * cos(ph) - hqr * sin(ph)));
    /* ν(-f) = (H_I(-f) - g H_Q(-f) e^{jφ}) / 2 */
    fir_resp(q->h_i, q->n_taps, -f, &hir, &hii); fir_resp(q->h_q, q->n_taps, -f, &hqr, &hqi);
    double nr_ = 0.5 * (hir - g * (hqr * cos(ph) - hqi * sin(ph))), ni = 0.5 * (hii - g * (hqi * cos(ph) + hqr * sin(ph)));
    double num = mr * mr + mi * mi, den = nr_ * nr_ + ni * ni;
    return den <= 0 ? INFINITY : 10.0 * log10(num / den);
}

void nr_dc_remove(float *x, int n, double *dr, double *di) {
    double sr = 0, si = 0;
    for (int i = 0; i < n; i++) { sr += x[2 * i]; si += x[2 * i + 1]; }
    sr /= n; si /= n;
    for (int i = 0; i < n; i++) { x[2 * i] = (float)(x[2 * i] - sr); x[2 * i + 1] = (float)(x[2 * i + 1] - si); }
    if (dr) *dr = sr;
    if (di) *di = si;
}

void nr_sfo_resample(const float *x, int n, double ppm, float *y) {
    const double e = ppm * 1e-6;
    for (int i = 0; i < n; i++) {
        double t = i * (1.0 + e);
        int b = (int)floor(t);
        double mu = t - b, yr = 0, yi = 0;
        for (int j = -1; j <= 2; j++) {   /* 三次 Lagrange, 节点 b-1..b+2 */
            double w = 1.0;
            for (int m = -1; m <= 2; m++) if (m != j) w *= (mu - m) / (double)(j - m);
            int idx = b + j;
            if (idx < 0 || idx >= n) continue;
            yr += w * x[2 * idx]; yi += w * x[2 * idx + 1];
        }
        y[2 * i] = (float)yr; y[2 * i + 1] = (float)yi;
    }
}

double nr_sfo_estimate_ppm(const double *slope, const double *c, int n_sym, int n_fft) {
    double a = 0, b = 0;
    for (int l = 0; l < n_sym; l++) { a += slope[l] * c[l]; b += c[l] * c[l]; }
    return b > 0 ? a / b * n_fft / (2 * RF_PI) * 1e6 : 0.0;
}

/* ---------------- 指标 ---------------- */
double nr_evm_pct(const float *ref, const float *meas, int n, int n_sc, int eq) {
    if (n <= 0) return NAN;
    int nk = eq ? n_sc : 1;
    double *gr = (double *)calloc((size_t)nk * 3, sizeof(double));
    if (!gr) return NAN;
    double *gi = gr + nk, *pp = gi + nk;
    for (int i = 0; i < n; i++) {
        int k = eq ? i % n_sc : 0;
        double xr = ref[2 * i], xi = ref[2 * i + 1], yr = meas[2 * i], yi = meas[2 * i + 1];
        gr[k] += yr * xr + yi * xi; gi[k] += yi * xr - yr * xi; pp[k] += xr * xr + xi * xi;
    }
    for (int k = 0; k < nk; k++) if (pp[k] > 0) { gr[k] /= pp[k]; gi[k] /= pp[k]; }
    double e = 0, p = 0;
    for (int i = 0; i < n; i++) {
        int k = eq ? i % n_sc : 0;
        double xr = ref[2 * i], xi = ref[2 * i + 1];
        if (xr == 0.0 && xi == 0.0) continue;   /* 空子载波 (如 DC) 不计入 */
        double er = gr[k] * xr - gi[k] * xi, ei = gr[k] * xi + gi[k] * xr;
        double dr = meas[2 * i] - er, di = meas[2 * i + 1] - ei;
        e += dr * dr + di * di; p += er * er + ei * ei;
    }
    free(gr);
    return p > 0 ? 100.0 * sqrt(e / p) : NAN;
}

int nr_psd_welch(const float *x, int n, int nfft, double *psd) {
    if (nfft < 8 || (nfft & (nfft - 1)) || n < nfft) return 0;
    double *re = (double *)malloc(sizeof(double) * 2 * (size_t)nfft);
    if (!re) return 0;
    double *im = re + nfft, wsum = 0;
    for (int i = 0; i < nfft; i++) { double w = 0.5 - 0.5 * cos(2 * RF_PI * i / nfft); wsum += w * w; }
    memset(psd, 0, sizeof(double) * nfft);
    int segs = 0;
    for (int s = 0; s + nfft <= n; s += nfft / 2) {
        for (int i = 0; i < nfft; i++) {
            double w = 0.5 - 0.5 * cos(2 * RF_PI * i / nfft);
            re[i] = w * x[2 * (s + i)]; im[i] = w * x[2 * (s + i) + 1];
        }
        nr_fft_pow2(re, im, nfft, 0);
        for (int k = 0; k < nfft; k++) {
            int c = (k + nfft / 2) % nfft;   /* 中心化: 输出下标 c 对应 bin k */
            psd[c] += (re[k] * re[k] + im[k] * im[k]) / (wsum * nfft);
        }
        segs++;
    }
    for (int k = 0; k < nfft; k++) psd[k] /= segs;
    free(re);
    return segs;
}

int nr_aclr_db(const float *x, int n, double bw, double off, double *lo, double *hi) {
    const int nfft = 1024;
    double *psd = (double *)malloc(sizeof(double) * nfft);
    if (!psd || !nr_psd_welch(x, n, nfft, psd)) { free(psd); return -1; }
    double pm = 0, pl = 0, pu = 0;
    for (int c = 0; c < nfft; c++) {
        double f = (c - nfft / 2) / (double)nfft;
        if (fabs(f) <= bw / 2) pm += psd[c];
        if (fabs(f + off) <= bw / 2) pl += psd[c];
        if (fabs(f - off) <= bw / 2) pu += psd[c];
    }
    free(psd);
    *lo = 10.0 * log10(pm / (pl > 0 ? pl : 1e-300));
    *hi = 10.0 * log10(pm / (pu > 0 ? pu : 1e-300));
    return 0;
}

/* ---------------- 发射信道滤波 ---------------- */
static double bessel_i0(double x) { double s = 1, t = 1; for (int k = 1; k < 40; k++) { t *= (x / (2 * k)) * (x / (2 * k)); s += t; } return s; }

int nr_tx_filter(float *x, int n, double fc_norm, int taps) {
    if (taps < 3 || !(taps & 1) || fc_norm <= 0 || fc_norm >= 0.5) return -1;
    double *h = (double *)malloc(sizeof(double) * (size_t)taps);
    float *y = (float *)malloc(sizeof(float) * 2 * (size_t)n);
    if (!h || !y) { free(h); free(y); return -1; }
    const int c = taps / 2;
    const double beta = 8.0, i0b = bessel_i0(beta);
    double sum = 0;
    for (int i = 0; i < taps; i++) {
        int m = i - c;
        double sinc = m == 0 ? 2 * fc_norm : sin(2 * RF_PI * fc_norm * m) / (RF_PI * m);
        double r = (double)m / c, w = bessel_i0(beta * sqrt(fmax(0.0, 1.0 - r * r))) / i0b;
        h[i] = sinc * w; sum += h[i];
    }
    for (int i = 0; i < taps; i++) h[i] /= sum;
    for (int i = 0; i < n; i++) {   /* 零相位 (居中) 卷积 */
        double yr = 0, yi = 0;
        for (int t = 0; t < taps; t++) {
            int j = i + c - t;
            if (j < 0 || j >= n) continue;
            yr += h[t] * x[2 * j]; yi += h[t] * x[2 * j + 1];
        }
        y[2 * i] = (float)yr; y[2 * i + 1] = (float)yi;
    }
    memcpy(x, y, sizeof(float) * 2 * (size_t)n);
    free(h); free(y);
    return 0;
}

/* ---------------- 一次发射机评估 ---------------- */
void nr_rf_chain_default(NrRfChainCfg *c) {
    memset(c, 0, sizeof(*c));
    c->n_prb = 24; c->osr = 4; c->backoff_db = 10.0; c->dpd_iter = 3; c->pn_template = -1;
    nr_iq_default(&c->iq);
    c->seed = 1;
}

int nr_rf_chain_run(const NrRfChainCfg *c, NrRfChainResult *r, double *psd_out, int nfft_psd) {
    memset(r, 0, sizeof(*r));
    if (c->n_prb < 1 || c->n_prb > 273 || c->osr < 2) return -1;
    const int n_sc = 12 * c->n_prb;
    int nfft = 128; while (nfft < c->osr * n_sc) nfft <<= 1;
    NrNumerology nm; nr_numerology(1, 0, &nm);
    const int ns = nr_slot_samples(&nm, nfft, 0);
    float *grid = (float *)malloc(sizeof(float) * 2 * 14 * (size_t)n_sc), *grx = (float *)malloc(sizeof(float) * 2 * 14 * (size_t)n_sc);
    float *x = (float *)malloc(sizeof(float) * 2 * (size_t)ns), *z = (float *)malloc(sizeof(float) * 2 * (size_t)ns);
    float *y = (float *)malloc(sizeof(float) * 2 * (size_t)ns);
    int n_pn = 1; while (n_pn < ns) n_pn <<= 1;
    double *phi = (double *)malloc(sizeof(double) * (size_t)n_pn);
    if (!grid || !grx || !x || !z || !y || !phi) { free(grid); free(grx); free(x); free(z); free(y); free(phi); return -1; }
    /* 16QAM 单位功率 */
    Em3dRng g = { c->seed ^ 0x2F0ULL };
    const double lv[4] = { -3, -1, 1, 3 }, nq = 1.0 / sqrt(10.0);
    for (int i = 0; i < 14 * n_sc; i++) {
        uint64_t b = em3d_rng_u64(&g);
        grid[2 * i] = (float)(lv[b & 3] * nq); grid[2 * i + 1] = (float)(lv[(b >> 2) & 3] * nq);
        if (i % n_sc == n_sc / 2) grid[2 * i] = grid[2 * i + 1] = 0.0f;   /* DC 子载波置空, 便于本振泄漏估计 */
    }
    nr_ofdm_modulate(&nm, nfft, 0, n_sc, grid, x);
    /* 发射信道滤波 (Kaiser 窗 sinc), 抑制 OFDM 矩形窗旁瓣; 半长 = CP/2, 接收端把 FFT 窗提前半长, 响应全部落在 CP 内 */
    const int f_half = nr_cp_len(&nm, nfft, 0, 1) / 2 - 4;   /* 留 PA 记忆深度余量 */
    nr_tx_filter(x, ns, 0.5 * (n_sc + 12) / nfft, 2 * f_half + 1);
    double p = 0, pk = 0;
    for (int i = 0; i < ns; i++) { double v = x[2 * i] * x[2 * i] + x[2 * i + 1] * x[2 * i + 1]; p += v; if (v > pk) pk = v; }
    p /= ns;
    r->papr_db = 10.0 * log10(pk / p);
    const double sc = NR_DAC_FULL_SCALE * pow(10.0, -c->backoff_db / 20.0) / sqrt(p);   /* 回退相对 DAC 满幅 */
    for (int i = 0; i < 2 * ns; i++) x[i] = (float)(x[i] * sc);
    NrMemPoly pa, dpd;
    nr_pa_default(&pa);
    if (c->dpd_en) {
        if (nr_dpd_train(&pa, x, ns, 3, 3, c->dpd_iter > 0 ? c->dpd_iter : 1, 1e-6, &dpd)) { free(grid); free(grx); free(x); free(z); free(y); free(phi); return -1; }
        nr_mp_apply(&dpd, x, z, ns);
    } else memcpy(z, x, sizeof(float) * 2 * (size_t)ns);
    r->clip_pct = 100.0 * nr_dac_clip(z, ns, NR_DAC_FULL_SCALE) / ns;
    nr_mp_apply(&pa, z, y, ns);
    double fs = nfft * nm.scs_hz;
    if (c->pn_template >= 0) {
        const NrPnTemplate *t = nr_pn_template(c->pn_template);
        if (!t || nr_pn_generate(t, fs, n_pn, c->seed, phi)) { free(grid); free(grx); free(x); free(z); free(y); free(phi); return -1; }
        nr_apply_phase(phi, y, ns);
        r->pn_rms_deg = nr_pn_rms_rad(t, nm.scs_hz / 2, fs / 2) * 180.0 / RF_PI;
    }
    nr_iq_apply(&c->iq, y, y, ns);
    r->irr_db = nr_iq_irr_db(&c->iq, (double)n_sc / 4 / nfft);
    const double bw = (double)n_sc / nfft, off = bw / 0.9;   /* 信道间隔 = 占用带宽 / 0.9 */
    nr_aclr_db(y, ns, bw, off, &r->aclr_lo_db, &r->aclr_hi_db);
    if (psd_out && nfft_psd > 0) {
        if (nr_psd_welch(y, ns, nfft_psd, psd_out))
            for (int k = 0; k < nfft_psd; k++) psd_out[k] = 10.0 * log10(psd_out[k] + 1e-30);
    }
    /* 接收: SFO -> 去 DC -> OFDM 解调 -> SFO 估计 -> EVM */
    if (fabs(c->sfo_ppm) > 0) { memcpy(z, y, sizeof(float) * 2 * (size_t)ns); nr_sfo_resample(z, ns, c->sfo_ppm, y); }
    memmove(y + 2 * f_half, y, sizeof(float) * 2 * (size_t)(ns - f_half));   /* FFT 窗提前 f_half 个样点 */
    for (int i = 0; i < 2 * f_half; i++) y[i] = 0.0f;
    nr_dc_remove(y, ns, &r->dc_est_re, &r->dc_est_im);
    nr_ofdm_demodulate(&nm, nfft, 0, n_sc, y, grx);
    double slope[14], cen[14], pos = 0;
    for (int l = 0; l < 14; l++) {
        int cp = nr_cp_len(&nm, nfft, 0, l);
        cen[l] = pos + cp + (nfft - 1) / 2.0;
        pos += cp + nfft;
        /* 逐子载波相位差 φ_k(l) = arg(H_k(l) H_k(0)^*), H = Y X^* (PA/滤波的固定响应相消),
           再对子载波下标做 |H|² 加权的 LS 直线拟合得到斜率 */
        double sw = 0, sk = 0, sp = 0, skk = 0, skp = 0;
        for (int k = 0; k < n_sc; k++) {
            const float *a = grx + 2 * (l * n_sc + k), *ra = grid + 2 * (l * n_sc + k);
            const float *b = grx + 2 * k, *rb = grid + 2 * k;
            double hr = a[0] * ra[0] + a[1] * ra[1], hi = a[1] * ra[0] - a[0] * ra[1];
            double qr = b[0] * rb[0] + b[1] * rb[1], qi = b[1] * rb[0] - b[0] * rb[1];
            double pr = hr * qr + hi * qi, pi = hi * qr - hr * qi, w = hypot(pr, pi);
            if (w <= 0) continue;
            double ph = atan2(pi, pr), kk = k - n_sc / 2;
            sw += w; sk += w * kk; sp += w * ph; skk += w * kk * kk; skp += w * kk * ph;
        }
        double den = sw * skk - sk * sk;
        slope[l] = den > 0 ? (sw * skp - sk * sp) / den : 0.0;
    }
    double cen_rel[14];
    for (int l = 0; l < 14; l++) cen_rel[l] = cen[l] - cen[0];
    r->sfo_est_ppm = nr_sfo_estimate_ppm(slope + 1, cen_rel + 1, 13, nfft);
    r->evm_pct = nr_evm_pct(grid, grx, 14 * n_sc, n_sc, 1);
    if (c->sfo_comp) {   /* 按估计值逐符号/逐子载波反旋转 */
        for (int l = 0; l < 14; l++)
            for (int k = 0; k < n_sc; k++) {
                double ph = -2 * RF_PI * r->sfo_est_ppm * 1e-6 * (k - n_sc / 2) * cen_rel[l] / nfft;
                float *v = grx + 2 * (l * n_sc + k);
                double cr = cos(ph), ci = sin(ph), vr = v[0], vi = v[1];
                v[0] = (float)(vr * cr - vi * ci); v[1] = (float)(vr * ci + vi * cr);
            }
    }
    if (c->cpe_comp) {   /* 公共相位误差 (CPE): 先跨符号估计每子载波增益 h_k, 再逐符号求 arg Σ Y conj(h X) 并反旋转 (理想 PT-RS) */
        double *hr = (double *)calloc(2 * (size_t)n_sc, sizeof(double));
        if (hr) {
            double *hi = hr + n_sc;
            for (int l = 0; l < 14; l++)
                for (int k = 0; k < n_sc; k++) {
                    const float *a = grx + 2 * (l * n_sc + k), *x0 = grid + 2 * (l * n_sc + k);
                    hr[k] += a[0] * x0[0] + a[1] * x0[1]; hi[k] += a[1] * x0[0] - a[0] * x0[1];
                }
            for (int l = 0; l < 14; l++) {
                double sr = 0, si = 0;
                for (int k = 0; k < n_sc; k++) {
                    const float *a = grx + 2 * (l * n_sc + k), *x0 = grid + 2 * (l * n_sc + k);
                    double er = hr[k] * x0[0] - hi[k] * x0[1], ei = hr[k] * x0[1] + hi[k] * x0[0];   /* h X */
                    sr += a[0] * er + a[1] * ei; si += a[1] * er - a[0] * ei;
                }
                double ph = -atan2(si, sr), cr = cos(ph), ci = sin(ph);
                for (int k = 0; k < n_sc; k++) {
                    float *v = grx + 2 * (l * n_sc + k);
                    double vr = v[0], vi = v[1];
                    v[0] = (float)(vr * cr - vi * ci); v[1] = (float)(vr * ci + vi * cr);
                }
            }
            free(hr);
        }
    }
    r->evm_comp_pct = (c->sfo_comp || c->cpe_comp) ? nr_evm_pct(grid, grx, 14 * n_sc, n_sc, 1) : r->evm_pct;
    r->nfft = nfft;
    free(grid); free(grx); free(x); free(z); free(y); free(phi);
    return 0;
}
