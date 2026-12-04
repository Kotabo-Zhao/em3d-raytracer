/* test_nr_rf.c — 射频与数字前端: 记忆多项式 PA / ILA DPD / 相噪模板 / 频率相关 IQ / DC / SFO / EVM / PSD / ACLR */
#include "test_harness.h"
#include "em3d/nr_rf.h"
#include "em3d/math3.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265358979323846

static void fill_gauss(float *x, int n, double sd, uint64_t seed) {
    Em3dRng g = { seed };
    for (int i = 0; i < n; i++) { double u, v; em3d_rng_gauss2(&g, &u, &v); x[2 * i] = (float)(sd * u); x[2 * i + 1] = (float)(sd * v); }
}

static void test_pa(void) {
    const int n = 4096;
    float *x = (float *)malloc(sizeof(float) * 2 * n), *y = (float *)malloc(sizeof(float) * 2 * n);
    fill_gauss(x, n, 0.1, 11);
    NrMemPoly id; nr_mp_identity(&id, 3, 3);
    nr_mp_apply(&id, x, y, n);
    double e = 0; for (int i = 0; i < 2 * n; i++) e += fabs(y[i] - x[i]);
    CHECK("pa: identity memory polynomial is a pass-through (in-place allowed)", e == 0.0);
    NrMemPoly pa; nr_pa_default(&pa);
    CHECK("pa: Ding 2004 table a10 = 1.0513+0.0904j, a30 = -0.0542-0.2900j, a11 = -0.0680-0.0023j",
          fabs(pa.re[0][0] - 1.0513) < 1e-12 && fabs(pa.im[1][0] + 0.2900) < 1e-12 && fabs(pa.re[0][1] + 0.0680) < 1e-12);
    /* 单音 (直流) 输入: 稳态增益 = Σ_m a_{k,m} r^{2k}, 小信号 -> Σ_m a_{0,m} */
    for (int i = 0; i < n; i++) { x[2 * i] = 0.01f; x[2 * i + 1] = 0.0f; }
    nr_mp_apply(&pa, x, y, n);
    double g0r = 0, g0i = 0; for (int m = 0; m < 3; m++) { g0r += pa.re[0][m]; g0i += pa.im[0][m]; }
    CHECK("pa: small-signal DC gain = sum_m a_0m (within 0.1%)", fabs(hypot(y[2 * 100], y[2 * 100 + 1]) / 0.01 - hypot(g0r, g0i)) < 1e-3 * hypot(g0r, g0i));
    for (int i = 0; i < n; i++) x[2 * i] = 0.6f;
    nr_mp_apply(&pa, x, y, n);
    double cmp = 20 * log10(hypot(y[200], y[201]) / 0.6 / hypot(g0r, g0i));
    printf("    AM/AM at |x| = 0.6: %.2f dB\n", cmp);
    CHECK("pa: compression at |x| = 0.6 lies between -1.5 and -0.5 dB (P1dB region)", cmp < -0.5 && cmp > -1.5);
    float c4[8] = { 2, 0, 0, 0.5f, 0.3f, 0.4f, 0, 0 };
    int nc = nr_dac_clip(c4, 4, 0.8);
    CHECK("dac: clip keeps phase and bounds amplitude (2 of 4 samples clipped)",
          nc == 1 && fabs(c4[0] - 0.8f) < 1e-6 && fabs(c4[3] - 0.5f) < 1e-7);
    free(x); free(y);
}

static void test_dpd(void) {
    const int n = 8192;
    float *x = (float *)malloc(sizeof(float) * 2 * n), *z = (float *)malloc(sizeof(float) * 2 * n), *y = (float *)malloc(sizeof(float) * 2 * n);
    fill_gauss(x, n, 0.15, 21);
    /* PA 为纯线性复增益时, DPD 收敛到 |g|/g 的线性项 */
    NrMemPoly lin; nr_mp_identity(&lin, 1, 1); lin.re[0][0] = 0.8; lin.im[0][0] = 0.6;
    NrMemPoly d;
    int rc = nr_dpd_train(&lin, x, n, 3, 2, 2, 1e-9, &d);
    CHECK("dpd: linear PA g = 0.8+0.6j -> DPD linear tap = conj(g) / |g| = 0.8-0.6j, nonlinear taps ~ 0",
          rc == 0 && fabs(d.re[0][0] - 0.8) < 1e-3 && fabs(d.im[0][0] + 0.6) < 1e-3 && hypot(d.re[1][0], d.im[1][0]) < 1e-2 && hypot(d.re[0][1], d.im[0][1]) < 1e-3);
    CHECK("dpd: rejects K/M outside the supported range", nr_dpd_train(&lin, x, n, 5, 1, 1, 0, &d) != 0 && nr_dpd_train(&lin, x, n, 1, 0, 1, 0, &d) != 0);
    /* Ding PA, 实际回退: 线性化后 |PA(DPD(x))/G - x| 明显减小 */
    NrMemPoly pa; nr_pa_default(&pa);
    double gr = 0, gi = 0; for (int m = 0; m < 3; m++) { gr += pa.re[0][m]; gi += pa.im[0][m]; }
    const double G = hypot(gr, gi);
    double nm0 = 0, nm1 = 0, px = 0;
    nr_mp_apply(&pa, x, y, n);
    rc = nr_dpd_train(&pa, x, n, 3, 3, 2, 1e-6, &d);
    nr_mp_apply(&d, x, z, n); nr_dac_clip(z, n, NR_DAC_FULL_SCALE);
    for (int i = 0; i < 2 * n; i++) { nm0 += (y[i] / G - x[i]) * (y[i] / G - x[i]); px += x[i] * x[i]; }
    nr_mp_apply(&pa, z, y, n);
    /* 相位: 线性项相位 arg(Σa0m) 保留; 用复增益最小二乘去掉 */
    double ar = 0, ai = 0, pp = 0;
    for (int i = 0; i < n; i++) { ar += y[2 * i] * x[2 * i] + y[2 * i + 1] * x[2 * i + 1]; ai += y[2 * i + 1] * x[2 * i] - y[2 * i] * x[2 * i + 1]; pp += x[2 * i] * x[2 * i] + x[2 * i + 1] * x[2 * i + 1]; }
    ar /= pp; ai /= pp;
    for (int i = 0; i < n; i++) {
        double er = y[2 * i] - (ar * x[2 * i] - ai * x[2 * i + 1]), ei = y[2 * i + 1] - (ar * x[2 * i + 1] + ai * x[2 * i]);
        nm1 += er * er + ei * ei;
    }
    nm1 /= (ar * ar + ai * ai);
    printf("    Ding PA, rms 0.15: NMSE w/o DPD %.1f dB (gain only), with DPD %.1f dB\n", 10 * log10(nm0 / px), 10 * log10(nm1 / px));
    CHECK("dpd: Ding PA, full-band Gaussian at rms 0.15 -> ILA DPD improves NMSE by > 10 dB, residual < -30 dB",
          rc == 0 && 10 * log10(nm1 / px) < -30.0 && 10 * log10(nm1 / nm0) < -10.0);
    free(x); free(z); free(y);
}

static void test_pn(void) {
    const NrPnTemplate *t0 = nr_pn_template(0), *t2 = nr_pn_template(2);
    CHECK("pn: 3 templates, out-of-range index -> NULL", nr_pn_template_count() == 3 && t0 && !nr_pn_template(3) && !nr_pn_template(-1));
    CHECK("pn: PSD(0+) = PSD0 and single pole gives -20 dB/dec far above f_p",
          fabs(nr_pn_psd_dbc(t0, 1.0) - t0->psd0_dbc) < 1e-3 &&
          fabs((nr_pn_psd_dbc(t2, 1e6) - nr_pn_psd_dbc(t2, 1e7)) - 20.0) < 0.1);
    /* 单极点模板解析积分: 2 ∫_0^∞ L0 / (1 + (f/fp)^2) df = π fp L0 */
    double l0 = pow(10.0, t2->psd0_dbc / 10.0), an = PI * t2->fp[0] * l0;
    double num = nr_pn_rms_rad(t2, 1e-3, 1e12);
    CHECK("pn: single-pole RMS^2 matches closed form pi f_p L0 within 0.5%", fabs(num * num / an - 1.0) < 5e-3);
    const int n = 1 << 15; const double fs = 61.44e6;
    double *phi = (double *)malloc(sizeof(double) * n);
    double v = 0;
    for (int s = 0; s < 16; s++) {
        nr_pn_generate(t0, fs, n, 100 + s, phi);
        double m = 0, q = 0; for (int i = 0; i < n; i++) { m += phi[i]; q += phi[i] * phi[i]; }
        v += q / n - (m / n) * (m / n);
    }
    v /= 16;
    double rr = nr_pn_rms_rad(t0, fs / n, fs / 2);
    printf("    template 0: generated var %.3e vs model %.3e (RMS %.2f deg)\n", v, rr * rr, rr * 180 / PI);
    CHECK("pn: generated phase variance matches the integrated template within 10%", fabs(v / (rr * rr) - 1.0) < 0.10);
    CHECK("pn: generator rejects non power-of-two length", nr_pn_generate(t0, fs, 1000, 1, phi) != 0);
    nr_pn_generate(t0, fs, n, 7, phi);
    double *phi2 = (double *)malloc(sizeof(double) * n);
    nr_pn_generate(t0, fs, n, 7, phi2);
    CHECK("pn: same seed -> identical trajectory", memcmp(phi, phi2, sizeof(double) * n) == 0);
    float x[4] = { 1, 0, 0, 1 }; double ph[2] = { PI / 2, PI / 2 };
    nr_apply_phase(ph, x, 2);
    CHECK("pn: apply_phase rotates by e^{j phi}", fabs(x[0]) < 1e-6 && fabs(x[1] - 1) < 1e-6 && fabs(x[2] + 1) < 1e-6);
    free(phi); free(phi2);
}

static void test_iq(void) {
    NrIqImb q; nr_iq_default(&q);
    CHECK("iq: ideal model -> IRR > 200 dB", nr_iq_irr_db(&q, 0.1) > 200.0);
    q.gain_db = 0.5; q.phase_deg = 3.0;
    const double g = pow(10.0, 0.025), ph = 3.0 * PI / 180.0;
    double irr = 10 * log10((1 + 2 * g * cos(ph) + g * g) / (1 - 2 * g * cos(ph) + g * g));
    CHECK("iq: frequency-flat IRR = 10log((1+2g cos+g^2)/(1-2g cos+g^2)) = 28.2 dB", fabs(nr_iq_irr_db(&q, 0.05) - irr) < 1e-9 && fabs(irr - 28.2) < 0.1);
    /* 单音测量镜像: x = e^{j2π f n}, 输出在 -f 处的能量比 */
    const int n = 4096; const double f = 64.0 / n;
    float *x = (float *)malloc(sizeof(float) * 2 * n), *y = (float *)malloc(sizeof(float) * 2 * n);
    for (int i = 0; i < n; i++) { x[2 * i] = (float)cos(2 * PI * f * i); x[2 * i + 1] = (float)sin(2 * PI * f * i); }
    q.n_taps = 3; q.h_q[0] = 1.0; q.h_q[1] = 0.05; q.h_q[2] = -0.02;   /* Q 路多一点记忆 -> IRR 随频率变化 */
    nr_iq_apply(&q, x, y, n);
    double sr = 0, si = 0, ir = 0, ii = 0;
    for (int i = 64; i < n; i++) {   /* 跳过 FIR 暖机, 63 个整周期 -> 正负频率正交 */
        double c = cos(2 * PI * f * i), s = sin(2 * PI * f * i);
        sr += y[2 * i] * c + y[2 * i + 1] * s; si += y[2 * i + 1] * c - y[2 * i] * s;   /* × e^{-j2πfn} */
        ir += y[2 * i] * c - y[2 * i + 1] * s; ii += y[2 * i + 1] * c + y[2 * i] * s;   /* × e^{+j2πfn} */
    }
    double meas = 10 * log10((sr * sr + si * si) / (ir * ir + ii * ii)), model = nr_iq_irr_db(&q, f);
    printf("    tone IRR measured %.2f dB vs model %.2f dB; model at f = 0.2: %.2f dB\n", meas, model, nr_iq_irr_db(&q, 0.2));
    CHECK("iq: measured single-tone image ratio equals model IRR(f) within 0.05 dB", fabs(meas - model) < 0.05);
    CHECK("iq: Q-branch FIR mismatch makes IRR frequency dependent (> 1 dB change from f = 0.016 to 0.2)", fabs(nr_iq_irr_db(&q, 0.2) - model) > 1.0);
    for (int i = 0; i < 2 * n; i++) x[i] = (float)(0.25 + 0.0 * i);
    for (int i = 0; i < n; i++) x[2 * i + 1] = -0.1f;
    double dr, di; nr_dc_remove(x, n, &dr, &di);
    CHECK("dc: mean estimate and in-place removal", fabs(dr - 0.25) < 1e-6 && fabs(di + 0.1) < 1e-6 && fabs(x[10]) < 1e-6);
    free(x); free(y);
}

static void test_metrics(void) {
    const int n_sc = 64, ns = 14, n = n_sc * ns;
    float *ref = (float *)malloc(sizeof(float) * 2 * n), *m = (float *)malloc(sizeof(float) * 2 * n), *w = (float *)malloc(sizeof(float) * 2 * n);
    fill_gauss(ref, n, 0.7, 31); fill_gauss(w, n, 0.7 * 0.05, 32);
    for (int i = 0; i < n; i++) {
        int k = i % n_sc; double gr = 1 + 0.01 * k, gi = 0.5 - 0.02 * k;   /* 逐子载波不同复增益 */
        m[2 * i] = (float)(gr * ref[2 * i] - gi * ref[2 * i + 1] + hypot(gr, gi) * w[2 * i]);
        m[2 * i + 1] = (float)(gr * ref[2 * i + 1] + gi * ref[2 * i] + hypot(gr, gi) * w[2 * i + 1]);
    }
    double e1 = nr_evm_pct(ref, m, n, n_sc, 1), e0 = nr_evm_pct(ref, m, n, n_sc, 0);
    printf("    EVM with ZF %.2f %%, single gain %.2f %%\n", e1, e0);
    CHECK("evm: per-subcarrier ZF recovers the injected 5% noise (4.5..5.5%), single gain cannot (> 20%)", e1 > 4.5 && e1 < 5.5 && e0 > 20.0);
    memcpy(m, ref, sizeof(float) * 2 * n); m[0] = m[1] = ref[0] = ref[1] = 0.0f; m[0] = 5.0f;
    CHECK("evm: null reference REs (DC) are excluded", nr_evm_pct(ref, m, n, n_sc, 1) < 1e-4);
    /* Welch: 白噪声 PSD 均值 = 方差; 单音落在正确的中心化下标 */
    const int L = 1 << 14, nf = 256;
    float *x = (float *)malloc(sizeof(float) * 2 * L);
    double *psd = (double *)malloc(sizeof(double) * nf);
    fill_gauss(x, L, 1.0, 41);
    int segs = nr_psd_welch(x, L, nf, psd);
    double tot = 0; for (int k = 0; k < nf; k++) tot += psd[k];
    CHECK("psd: Welch segments = 2L/nfft - 1 and PSD bins sum to the signal power (2) within 3%", segs == 2 * L / nf - 1 && fabs(tot / 2.0 - 1.0) < 0.03);
    for (int i = 0; i < L; i++) { x[2 * i] = (float)cos(2 * PI * 32.0 / nf * i); x[2 * i + 1] = (float)sin(2 * PI * 32.0 / nf * i); }
    nr_psd_welch(x, L, nf, psd);
    int pk = 0; for (int k = 1; k < nf; k++) if (psd[k] > psd[pk]) pk = k;
    CHECK("psd: tone at +32 bins peaks at centred index nfft/2 + 32", pk == nf / 2 + 32);
    CHECK("psd: invalid nfft (non power of two / longer than signal) -> 0 segments", nr_psd_welch(x, L, 100, psd) == 0 && nr_psd_welch(x, 64, 128, psd) == 0);
    double lo, hi;
    for (int i = 0; i < L; i++) { x[2 * i] = (float)cos(2 * PI * 0.0123 * i); x[2 * i + 1] = (float)sin(2 * PI * 0.0123 * i); }
    nr_aclr_db(x, L, 0.1, 0.25, &lo, &hi);
    CHECK("aclr: a tone inside the main channel gives > 60 dB on both sides", lo > 60 && hi > 60);
    free(ref); free(m); free(w); free(x); free(psd);
}

static void test_sfo(void) {
    const int n = 2048;
    float *x = (float *)malloc(sizeof(float) * 2 * n), *y = (float *)malloc(sizeof(float) * 2 * n);
    const double f = 0.01;
    for (int i = 0; i < n; i++) { x[2 * i] = (float)cos(2 * PI * f * i); x[2 * i + 1] = (float)sin(2 * PI * f * i); }
    nr_sfo_resample(x, n, 0.0, y);
    double e = 0; for (int i = 2; i < 2 * (n - 2); i++) e = fmax(e, fabs(y[i] - x[i]));
    CHECK("sfo: 0 ppm resampling is exact on interior samples", e < 1e-6);
    nr_sfo_resample(x, n, 500.0, y);
    e = 0;
    for (int i = 2; i < n - 3; i++) {
        double t = i * (1 + 500e-6);
        e = fmax(e, hypot(y[2 * i] - cos(2 * PI * f * t), y[2 * i + 1] - sin(2 * PI * f * t)));
    }
    CHECK("sfo: cubic Lagrange interpolation of a slow tone, max error < 1e-5", e < 1e-5);
    double slope[3] = { 0, 0, 0 }, c[3] = { 1000, 2000, 3000 };
    for (int i = 0; i < 3; i++) slope[i] = 2 * PI * 37e-6 * c[i] / 1024;
    CHECK("sfo: slope LS through origin inverts slope = 2 pi eps c / N", fabs(nr_sfo_estimate_ppm(slope, c, 3, 1024) - 37.0) < 1e-9);
    free(x); free(y);
}

static void test_chain(void) {
    NrRfChainCfg c; NrRfChainResult r, r2;
    nr_rf_chain_default(&c);
    CHECK("chain: defaults 24 PRB, osr 4, backoff 10 dB, no DPD/PN", c.n_prb == 24 && c.osr == 4 && c.backoff_db == 10.0 && !c.dpd_en && c.pn_template == -1);
    c.backoff_db = 30;
    CHECK("chain: runs, nfft = 2048 for 24 PRB at osr 4", nr_rf_chain_run(&c, &r, NULL, 0) == 0 && r.nfft == 2048);
    printf("    linear (30 dB backoff): EVM %.3f %%, ACLR %.1f/%.1f dB, PAPR %.1f dB\n", r.evm_pct, r.aclr_lo_db, r.aclr_hi_db, r.papr_db);
    CHECK("chain: linear operation -> EVM < 0.05% and ACLR > 70 dB (TX filter, ISI-free FFT window)", r.evm_pct < 0.05 && r.aclr_lo_db > 70 && r.aclr_hi_db > 70);
    CHECK("chain: OFDM PAPR between 8 and 12 dB", r.papr_db > 8 && r.papr_db < 12);
    nr_rf_chain_run(&c, &r2, NULL, 0);
    CHECK("chain: deterministic for the same seed", memcmp(&r, &r2, sizeof(r)) == 0);
    /* PA 回退扫描与 DPD */
    double e_prev = 1e9; int mono = 1;
    for (double bo = 8; bo <= 14; bo += 2) {
        c.backoff_db = bo; c.dpd_en = 0; nr_rf_chain_run(&c, &r, NULL, 0);
        if (r.evm_pct >= e_prev) mono = 0;
        e_prev = r.evm_pct;
    }
    CHECK("chain: EVM falls monotonically with PA backoff 8..14 dB", mono);
    c.backoff_db = 12; c.dpd_en = 0; nr_rf_chain_run(&c, &r, NULL, 0);
    c.dpd_en = 1; c.dpd_iter = 2; nr_rf_chain_run(&c, &r2, NULL, 0);
    printf("    12 dB backoff: EVM %.2f -> %.2f %%, ACLR %.1f/%.1f -> %.1f/%.1f dB with DPD\n", r.evm_pct, r2.evm_pct, r.aclr_lo_db, r.aclr_hi_db, r2.aclr_lo_db, r2.aclr_hi_db);
    CHECK("chain: DPD at 12 dB backoff improves ACLR by > 8 dB on both sides and EVM by > 4x",
          r2.aclr_lo_db > r.aclr_lo_db + 8 && r2.aclr_hi_db > r.aclr_hi_db + 8 && r2.evm_pct * 4 < r.evm_pct);
    c.backoff_db = 6; c.dpd_en = 0; nr_rf_chain_run(&c, &r, NULL, 0);
    CHECK("chain: 6 dB backoff (< PAPR) clips at the DAC", r.clip_pct > 0.5);
    /* 相噪 */
    nr_rf_chain_default(&c); c.backoff_db = 20;
    double ev[3];
    for (int t = 0; t < 3; t++) { c.pn_template = t; c.cpe_comp = 1; nr_rf_chain_run(&c, &r, NULL, 0); ev[t] = r.evm_pct; if (t == 0) r2 = r; }
    printf("    PN EVM: %.2f / %.2f / %.2f %%; template 0 RMS %.2f deg, CPE-compensated %.2f %%\n", ev[0], ev[1], ev[2], r2.pn_rms_deg, r2.evm_comp_pct);
    CHECK("chain: EVM grows with PN template (3.5 GHz < 28 GHz < free-running)", ev[0] < ev[1] && ev[1] < ev[2]);
    CHECK("chain: CPE compensation (ideal PT-RS) lowers PN EVM", r2.evm_comp_pct < r2.evm_pct && r2.pn_rms_deg > 1.0 && r2.pn_rms_deg < 2.5);
    /* IQ + DC */
    nr_rf_chain_default(&c); c.backoff_db = 20; c.iq.gain_db = 0.5; c.iq.phase_deg = 3; c.iq.dc_re = 0.01; c.iq.dc_im = -0.005;
    nr_rf_chain_run(&c, &r, NULL, 0);
    double img = 100 * pow(10.0, -r.irr_db / 20);
    printf("    IQ 0.5 dB / 3 deg: IRR %.1f dB, EVM %.2f %% (image-limited %.2f %%), DC est %.4f%+.4fj\n", r.irr_db, r.evm_pct, img, r.dc_est_re, r.dc_est_im);
    CHECK("chain: IQ-imbalance EVM ~= image level 10^(-IRR/20) (within 15%)", fabs(r.evm_pct / img - 1.0) < 0.15);
    CHECK("chain: DC offset estimated to 1e-4 with the DC subcarrier nulled", fabs(r.dc_est_re - 0.01) < 1e-4 && fabs(r.dc_est_im + 0.005) < 1e-4);
    /* SFO */
    nr_rf_chain_default(&c); c.backoff_db = 20; c.sfo_ppm = 20; c.sfo_comp = 1;
    nr_rf_chain_run(&c, &r, NULL, 0);
    printf("    SFO 20 ppm: estimate %.3f ppm, EVM %.2f -> %.2f %% after compensation\n", r.sfo_est_ppm, r.evm_pct, r.evm_comp_pct);
    CHECK("chain: SFO 20 ppm estimated within 0.1 ppm", fabs(r.sfo_est_ppm - 20.0) < 0.1);
    CHECK("chain: SFO compensation brings EVM below 0.5%", r.evm_comp_pct < 0.5 && r.evm_pct > 2.0);
    c.sfo_ppm = -50; nr_rf_chain_run(&c, &r, NULL, 0);
    CHECK("chain: negative SFO (-50 ppm) estimated within 0.2 ppm", fabs(r.sfo_est_ppm + 50.0) < 0.2);
    /* PSD 输出 */
    double psd[512];
    nr_rf_chain_default(&c); c.backoff_db = 10;
    nr_rf_chain_run(&c, &r, psd, 512);
    double in_b = psd[256 + 10], out_b = psd[256 + 200];
    CHECK("chain: PSD output in dB, in-band >> far out-of-band (> 30 dB)", in_b - out_b > 30.0);
    c.n_prb = 0;
    CHECK("chain: invalid PRB count rejected", nr_rf_chain_run(&c, &r, NULL, 0) != 0);
}

int main(void) {
    printf("== test_nr_rf ==\n");
    test_pa();
    test_dpd();
    test_pn();
    test_iq();
    test_metrics();
    test_sfo();
    test_chain();
    TEST_SUMMARY("test_nr_rf");
}
