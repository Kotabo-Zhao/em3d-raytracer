/* nr_ce.c — 5G NR / 4G LTE 1D/2D 信道估计 (LS / DFT-RAWCE / 2D Wiener-LMMSE) */
#include "em3d/trace.h"
#include "nr_phy_internal.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

double nr_bessel_j0(double x) {
    double ax = fabs(x);
    if (ax < 8.0) {
        double y = x * x;
        double ans1 = 57568490574.0 + y * (-13362590354.0 + y * (651619640.7
                    + y * (-11214424.18 + y * (77392.33017 + y * (-184.9052456)))));
        double ans2 = 57568490411.0 + y * (1029532985.0 + y * (9494680.718
                    + y * (59272.64853 + y * (267.8532712 + y * 1.0))));
        return ans1 / ans2;
    } else {
        double z = 8.0 / ax;
        double y = z * z;
        double xx = ax - 0.785398164;
        double ans1 = 1.0 + y * (-0.1098628627e-2 + y * (0.2734510407e-4
                    + y * (-0.2073370639e-5 + y * 0.2093887211e-6)));
        double ans2 = -0.1562499995e-1 + y * (0.1430488765e-3
                    + y * (-0.6911147651e-5 + y * (0.7621095161e-6 - y * 0.934935152e-7)));
        return sqrt(0.636619772 / ax) * (cos(xx) * ans1 - z * sin(xx) * ans2);
    }
}

/* 计算指定目标子载波 target_sc 的 3 种频域插值系数: Wiener/LMMSE, Linear, Windowed-Sinc */
void nr_compute_ce_interp_weights(int target_sc, int n_pil, const int *p_sc,
                                      double tau_rms_norm, double reg,
                                      int *w_n_out, int pil_sc_out[12],
                                      float w_lmmse_out[12], float w_lin_out[12], float w_sinc_out[12]) {
    int win = 12;
    if (win > n_pil) win = n_pil;
    if (win <= 0) { *w_n_out = 0; return; }
    int center = 0;
    while (center + 1 < n_pil && p_sc[center + 1] < target_sc) center++;
    int p0 = center - win / 2;
    if (p0 < 0) p0 = 0;
    if (p0 + win > n_pil) p0 = n_pil - win;

    double A[16][16], rhs[16], wl[16];
    for (int i = 0; i < win; i++) {
        pil_sc_out[i] = p_sc[p0 + i];
        for (int j = 0; j < win; j++) {
            double df = (double)(p_sc[p0 + i] - p_sc[p0 + j]);
            double x = 2.0 * PI3 * df * tau_rms_norm;
            A[i][j] = 1.0 / (1.0 + x * x);
            if (i == j) A[i][j] += reg;
        }
        double dfk = (double)(target_sc - p_sc[p0 + i]);
        double xk = 2.0 * PI3 * dfk * tau_rms_norm;
        rhs[i] = 1.0 / (1.0 + xk * xk);
    }
    for (int k = 0; k < win; k++) {
        double piv = A[k][k] > 1e-12 ? A[k][k] : 1e-12;
        for (int j = k; j < win; j++) A[k][j] /= piv;
        rhs[k] /= piv;
        for (int i = k + 1; i < win; i++) {
            double f = A[i][k];
            for (int j = k; j < win; j++) A[i][j] -= f * A[k][j];
            rhs[i] -= f * rhs[k];
        }
    }
    for (int i = win - 1; i >= 0; i--) {
        double s = rhs[i];
        for (int j = i + 1; j < win; j++) s -= A[i][j] * wl[j];
        wl[i] = s;
    }

    /* Linear 插值系数 */
    for (int i = 0; i < win; i++) w_lin_out[i] = 0.0f;
    if (target_sc <= p_sc[p0]) {
        w_lin_out[0] = 1.0f;
    } else if (target_sc >= p_sc[p0 + win - 1]) {
        w_lin_out[win - 1] = 1.0f;
    } else {
        for (int i = 0; i + 1 < win; i++) {
            if (p_sc[p0 + i] <= target_sc && target_sc <= p_sc[p0 + i + 1]) {
                double t = (double)(target_sc - p_sc[p0 + i]) / (double)(p_sc[p0 + i + 1] - p_sc[p0 + i]);
                w_lin_out[i] = (float)(1.0 - t);
                w_lin_out[i + 1] = (float)t;
                break;
            }
        }
    }

    /* Windowed-Sinc (DFT 等效带限) 插值系数 */
    double dp = (win >= 2) ? (double)(p_sc[p0 + 1] - p_sc[p0]) : 2.0;
    if (dp < 1.0) dp = 2.0;
    double ssum = 0.0, ws[16];
    for (int i = 0; i < win; i++) {
        double u = (double)(target_sc - p_sc[p0 + i]) / dp;
        double scv = (fabs(u) < 1e-9) ? 1.0 : (sin(PI3 * u) / (PI3 * u));
        double hann = 0.54 + 0.46 * cos(PI3 * (2.0 * (double)i / (double)(win > 1 ? win - 1 : 1) - 1.0));
        ws[i] = scv * hann;
        ssum += ws[i];
    }
    for (int i = 0; i < win; i++) {
        w_lmmse_out[i] = (float)wl[i];
        w_sinc_out[i]  = (fabs(ssum) > 1e-9) ? (float)(ws[i] / ssum) : w_lin_out[i];
    }
    *w_n_out = win;
}

void nr_ce_estimate_1d(int ce_mode, int n_sc, int n_pil, const int *p_sc,
                           const C2 *hp_raw, double nvar_est, double tau_rms_norm,
                           C2 *h_est_sc) {
    if (h_est_sc && n_sc > 0) memset(h_est_sc, 0, sizeof(C2) * (size_t)n_sc);
    /* 导频 LS 点 (Y/X 已由调用方完成, 此处逐步展示) */
    if (hp_raw && n_pil > 0) {
        EM3D_WATCH("h_ls", hp_raw, EM3D_TV_C64, n_pil);
        for (int i = 0; i < n_pil; i++) {
            EM3D_SCALAR("p_sc", p_sc ? p_sc[i] : i);
            EM3D_STEP("ce.ls", 0, i); /* @step ce.ls */
        }
        EM3D_WATCH("h_ls", NULL, EM3D_TV_C64, n_pil);
    }
    if (ce_mode == NR_CE_LS_LINEAR) {
        /* 修复原版 PRB 边界回绕 Bug: 全带宽跨 PRB 线性插值 + 两端最近外推 */
        EM3D_WATCH("h_est", h_est_sc, EM3D_TV_C64, n_sc);
        for (int sc = 0; sc < n_sc; sc++) {
            if (sc <= p_sc[0]) {
                h_est_sc[sc] = hp_raw[0];
                EM3D_SCALAR("lo", 0); EM3D_SCALAR("w", 0.0);
            } else if (sc >= p_sc[n_pil - 1]) {
                h_est_sc[sc] = hp_raw[n_pil - 1];
                EM3D_SCALAR("lo", n_pil - 1); EM3D_SCALAR("w", 0.0);
            } else {
                int lo = 0, hi = n_pil - 1;
                while (hi - lo > 1) {
                    int mid = (lo + hi) >> 1;
                    if (p_sc[mid] <= sc) lo = mid; else hi = mid;
                }
                double t = (double)(sc - p_sc[lo]) / (double)(p_sc[hi] - p_sc[lo]);
                h_est_sc[sc] = c2add(c2scale(hp_raw[lo], 1.0 - t), c2scale(hp_raw[hi], t));
                EM3D_SCALAR("lo", lo); EM3D_SCALAR("w", t);
            }
            EM3D_STEP("ce.interp", 0, sc); /* @step ce.interp */
        }
        EM3D_WATCH("h_est", NULL, EM3D_TV_C64, n_sc);
        return;
    }

    if (ce_mode == NR_CE_DFT) {
        /* 硬件友好 DFT-based 去噪 CE: 对导频序列做 DFT -> 截断至 CP 时延窗 -> IDFT + 频域插值 */
        int L = n_pil;
        C2 *cir = (C2 *)calloc((size_t)L, sizeof(C2));
        C2 *hp_clean = (C2 *)calloc((size_t)L, sizeof(C2));
        if (!cir || !hp_clean) {
            free(cir); free(hp_clean);
            nr_ce_estimate_1d(NR_CE_LS_LINEAR, n_sc, n_pil, p_sc, hp_raw, nvar_est, tau_rms_norm, h_est_sc);
            return;
        }
        /* IFFT: cir[n] = (1/L) * sum_k hp[k] * exp(+j 2pi k n / L) */
        for (int n = 0; n < L; n++) {
            double re = 0.0, im = 0.0;
            for (int k = 0; k < L; k++) {
                double ang = 2.0 * PI3 * (double)(k * n) / (double)L;
                double c = cos(ang), s = sin(ang);
                re += hp_raw[k].re * c - hp_raw[k].im * s;
                im += hp_raw[k].re * s + hp_raw[k].im * c;
            }
            cir[n] = c2(re / (double)L, im / (double)L);
            EM3D_WATCH("cir", cir, EM3D_TV_C64, L);
            EM3D_STEP("ce.idft", 1, n); /* @step ce.idft */
        }
        /* 保留前 W 个主径抽头 (约 1/6 导频长度, 对应典型 CP 窗) 与末端少量泄漏保护 */
        int win = L / 6;
        if (win < 4) win = 4;
        if (win > L / 2) win = L / 2;
        int tail_guard = win / 4;
        for (int n = win; n < L - tail_guard; n++) cir[n] = c2(0.0, 0.0);
        EM3D_SCALAR("win", win);
        EM3D_STEP("ce.window", 2, win); /* @step ce.window */

        /* FFT 回到导频频域 */
        for (int k = 0; k < L; k++) {
            double re = 0.0, im = 0.0;
            for (int n = 0; n < L; n++) {
                if (cir[n].re == 0.0 && cir[n].im == 0.0) continue;
                double ang = -2.0 * PI3 * (double)(k * n) / (double)L;
                double c = cos(ang), s = sin(ang);
                re += cir[n].re * c - cir[n].im * s;
                im += cir[n].re * s + cir[n].im * c;
            }
            hp_clean[k] = c2(re, im);
            EM3D_WATCH("hp_clean", hp_clean, EM3D_TV_C64, L);
            EM3D_STEP("ce.dft", 3, k); /* @step ce.dft */
        }
        EM3D_WATCH("cir", NULL, EM3D_TV_C64, L);
        EM3D_WATCH("hp_clean", NULL, EM3D_TV_C64, L);
        nr_ce_estimate_1d(NR_CE_LS_LINEAR, n_sc, n_pil, p_sc, hp_clean, nvar_est, tau_rms_norm, h_est_sc);
        free(cir); free(hp_clean);
        return;
    }

    /* NR_CE_LMMSE: 滑动窗口局部频域 Wiener/LMMSE 滤波 (指数 PDP 相关模型, W=12 导频窗) */
    int win = 12;
    if (win > n_pil) win = n_pil;
    if (tau_rms_norm < 0.002) tau_rms_norm = 0.002; else if (tau_rms_norm > 0.08) tau_rms_norm = 0.08;
    double reg = nvar_est > 1e-4 ? nvar_est : 1e-4;

    /* 局部滑动窗求解 W×W 实对称线性方程 (R_pp + reg*I) w = r_kp */
    for (int sc = 0; sc < n_sc; sc++) {
        /* 找距离 sc 最近的连续 win 个导频 */
        int center = 0;
        while (center + 1 < n_pil && p_sc[center + 1] < sc) center++;
        int p0 = center - win / 2;
        if (p0 < 0) p0 = 0;
        if (p0 + win > n_pil) p0 = n_pil - win;

        double A[16][16], rhs[16], w[16];
        for (int i = 0; i < win; i++) {
            for (int j = 0; j < win; j++) {
                double df = (double)(p_sc[p0 + i] - p_sc[p0 + j]);
                double x = 2.0 * PI3 * df * tau_rms_norm;
                A[i][j] = 1.0 / (1.0 + x * x);
                if (i == j) A[i][j] += reg;
            }
            double dfk = (double)(sc - p_sc[p0 + i]);
            double xk = 2.0 * PI3 * dfk * tau_rms_norm;
            rhs[i] = 1.0 / (1.0 + xk * xk);
        }
        /* 小矩阵高斯消元 (win <= 12) */
        for (int k = 0; k < win; k++) {
            double piv = A[k][k] > 1e-12 ? A[k][k] : 1e-12;
            for (int j = k; j < win; j++) A[k][j] /= piv;
            rhs[k] /= piv;
            for (int i = k + 1; i < win; i++) {
                double f = A[i][k];
                for (int j = k; j < win; j++) A[i][j] -= f * A[k][j];
                rhs[i] -= f * rhs[k];
            }
        }
        for (int i = win - 1; i >= 0; i--) {
            double s = rhs[i];
            for (int j = i + 1; j < win; j++) s -= A[i][j] * w[j];
            w[i] = s;
        }
        double re = 0.0, im = 0.0;
        for (int i = 0; i < win; i++) {
            re += w[i] * hp_raw[p0 + i].re;
            im += w[i] * hp_raw[p0 + i].im;
        }
        h_est_sc[sc] = c2(re, im);
        EM3D_WATCH("w_lmmse", w, EM3D_TV_F64, win);
        EM3D_WATCH("h_est", h_est_sc, EM3D_TV_C64, n_sc);
        EM3D_SCALAR("p0", p0);
        EM3D_STEP("ce.lmmse", 0, sc); /* @step ce.lmmse */
        EM3D_WATCH("w_lmmse", NULL, EM3D_TV_F64, win);
    }
    EM3D_WATCH("h_est", NULL, EM3D_TV_C64, n_sc);
}

/* 3GPP TS 38.214 Table 5.2.2.2.1-1: 2-Port Type I 单面板码本 */
