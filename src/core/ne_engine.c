/* ne_engine.c — 融合基带 融合 NE 引擎实现 */
#include "em3d/ne_engine.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

void ne_default_cfg(NeCfg *cfg) {
    if (!cfg) return;
    cfg->comb_slct_type = 2;
    cfg->udig_dtc_type  = 1;
    cfg->color_det_thr  = 64.0 / 256.0;   /* 0x40 */
    cfg->color_thr      = 64.0 / 256.0;   /* 0x40 */
    cfg->non_color_thr  = 85.0 / 256.0;   /* 0x55 */
    cfg->profile_th1    = 102.0 / 256.0;  /* 0x66 */
    cfg->profile_th2    = 27.0 / 256.0;   /* 0x1b */
    cfg->profile_th3    = 0.0;            /* 浮点归一化域设为 0, 定点域可设 128 */
    cfg->profile_th5    = 102.0 / 256.0;  /* 0x66 */
    cfg->profile_th6    = 3;              /* 连续 >3 触发左右邻域扩展 */
    cfg->profile_th8    = 64.0 / 256.0;   /* 0x40 */
    cfg->alpha_diag     = 0.5;
    cfg->alpha_undiag   = 0.5;
}

static inline void cov_zero(NeCovMat *c, int n_rx) {
    memset(c, 0, sizeof(*c));
    c->n_rx = n_rx;
}

static inline void cov_add_scaled(NeCovMat *dst, const NeCovMat *src, double s) {
    for (int i = 0; i < dst->n_rx; i++)
        for (int j = 0; j < dst->n_rx; j++)
            dst->m[i][j] = c2add(dst->m[i][j], c2scale(src->m[i][j], s));
}

static inline void cov_zero_offdiag(NeCovMat *c) {
    for (int i = 0; i < c->n_rx; i++)
        for (int j = 0; j < c->n_rx; j++)
            if (i != j) c->m[i][j] = c2(0.0, 0.0);
}

static void cov_diag_undiag(const NeCovMat *c, double *p_diag, double *p_undiag) {
    int nr = c->n_rx;
    double sd = 0.0, su = 0.0;
    for (int i = 0; i < nr; i++) sd += c->m[i][i].re;
    int cnt = 0;
    for (int i = 0; i < nr; i++) {
        for (int j = i + 1; j < nr; j++) {
            su += c2abs(c->m[i][j]);
            cnt++;
        }
    }
    *p_diag = nr > 0 ? sd / (double)nr : 0.0;
    *p_undiag = cnt > 0 ? su / (double)cnt : 0.0;
}

void ne_extract_rb_cov(const C2 *h_raw, const C2 *h_mmse,
                       int n_rx, int n_rb, int pilots_per_rb,
                       NeCovMat *rb_rn) {
    if (!h_raw || !rb_rn || n_rx <= 0 || n_rx > NE_MAX_RX || n_rb <= 0 || pilots_per_rb <= 0) return;
    double inv_p = 1.0 / (double)pilots_per_rb;
    for (int rb = 0; rb < n_rb; rb++) {
        cov_zero(&rb_rn[rb], n_rx);
        for (int p = 0; p < pilots_per_rb; p++) {
            C2 nv[NE_MAX_RX];
            int idx_base = (rb * pilots_per_rb + p) * n_rx;
            for (int r = 0; r < n_rx; r++) {
                nv[r] = h_mmse ? c2sub(h_raw[idx_base + r], h_mmse[idx_base + r])
                               : h_raw[idx_base + r];
            }
            for (int i = 0; i < n_rx; i++) {
                for (int j = 0; j < n_rx; j++) {
                    C2 prod = c2mul(nv[i], c2conj(nv[j]));
                    rb_rn[rb].m[i][j] = c2add(rb_rn[rb].m[i][j], c2scale(prod, inv_p));
                }
            }
        }
    }
}

void ne_freq_smooth(const NeCovMat *in_rb, int n_rb, int mode, NeCovMat *out_rb) {
    if (!in_rb || !out_rb || n_rb <= 0) return;
    int nr = in_rb[0].n_rx;
    for (int rb = 0; rb < n_rb; rb++) {
        cov_zero(&out_rb[rb], nr);
        if (n_rb == 1) {
            out_rb[rb] = in_rb[rb];
            continue;
        }
        if (mode == 0) {
            /* 对称平滑 [1, 2, 2, 1]/6 的 RB 级等效 3-RB [1, 4, 1]/6 滤波 */
            if (rb == 0) {
                cov_add_scaled(&out_rb[rb], &in_rb[0], 2.0 / 3.0);
                cov_add_scaled(&out_rb[rb], &in_rb[1], 1.0 / 3.0);
            } else if (rb == n_rb - 1) {
                cov_add_scaled(&out_rb[rb], &in_rb[n_rb - 1], 2.0 / 3.0);
                cov_add_scaled(&out_rb[rb], &in_rb[n_rb - 2], 1.0 / 3.0);
            } else {
                cov_add_scaled(&out_rb[rb], &in_rb[rb - 1], 1.0 / 6.0);
                cov_add_scaled(&out_rb[rb], &in_rb[rb],     4.0 / 6.0);
                cov_add_scaled(&out_rb[rb], &in_rb[rb + 1], 1.0 / 6.0);
            }
        } else {
            /* 5-tap 对称权重 [1, 3, 4, 3, 1]/12 */
            static const double w5[5] = { 1.0, 3.0, 4.0, 3.0, 1.0 };
            double wsum = 0.0;
            for (int d = -2; d <= 2; d++) {
                int j = rb + d;
                if (j < 0) j = 0;
                if (j >= n_rb) j = n_rb - 1;
                cov_add_scaled(&out_rb[rb], &in_rb[j], w5[d + 2]);
                wsum += w5[d + 2];
            }
            for (int i = 0; i < nr; i++)
                for (int j = 0; j < nr; j++)
                    out_rb[rb].m[i][j] = c2scale(out_rb[rb].m[i][j], 1.0 / wsum);
        }
    }
}

void ne_apply_compensation(NeCovMat *rb_rn, int n_rb, const double *comp_coef) {
    if (!rb_rn || n_rb <= 0 || !comp_coef) return;
    int nr = rb_rn[0].n_rx;
    double cmat[NE_MAX_RX][NE_MAX_RX];
    for (int i = 0; i < nr; i++) {
        double ci = (comp_coef[i] <= 0.0 || comp_coef[i] > 4096.0) ? 1.0 : comp_coef[i];
        for (int j = 0; j < nr; j++) {
            double cj = (comp_coef[j] <= 0.0 || comp_coef[j] > 4096.0) ? 1.0 : comp_coef[j];
            cmat[i][j] = sqrt(ci * cj);
        }
    }
    for (int rb = 0; rb < n_rb; rb++) {
        for (int i = 0; i < nr; i++)
            for (int j = 0; j < nr; j++)
                rb_rn[rb].m[i][j] = c2scale(rb_rn[rb].m[i][j], cmat[i][j]);
    }
}

void ne_color_noise_detect(const NeCovMat *in_rb, int n_rb, const NeCfg *cfg,
                           NeCovMat *out_rb, uint8_t *interf_mask, NeDiagInfo *diag) {
    if (!in_rb || !out_rb || n_rb <= 0) return;
    NeCfg def;
    if (!cfg) { ne_default_cfg(&def); cfg = &def; }

    int nr = in_rb[0].n_rx;
    double *p_diag   = (double *)malloc((size_t)n_rb * sizeof(double));
    double *p_undiag = (double *)malloc((size_t)n_rb * sizeof(double));
    double *p_sub    = (double *)malloc((size_t)n_rb * sizeof(double));
    uint8_t *cond1   = (uint8_t *)calloc((size_t)n_rb, 1);
    uint8_t *imask   = (uint8_t *)calloc((size_t)n_rb, 1);
    if (!p_diag || !p_undiag || !p_sub || !cond1 || !imask) {
        free(p_diag); free(p_undiag); free(p_sub); free(cond1); free(imask);
        return;
    }

    double sum_d = 0.0, sum_u = 0.0;
    for (int rb = 0; rb < n_rb; rb++) {
        cov_diag_undiag(&in_rb[rb], &p_diag[rb], &p_undiag[rb]);
        p_sub[rb] = 0.5 * (p_diag[rb] + p_undiag[rb]);
        sum_d += p_diag[rb];
        sum_u += p_undiag[rb];
    }

    int is_wb_colored = (sum_d * cfg->color_det_thr < sum_u) ? 1 : 0;
    double thd = is_wb_colored ? cfg->color_thr : cfg->non_color_thr;
    double p_wb = (sum_d + sum_u) / (2.0 * (double)n_rb);

    /* Step 2: InterfRBSet (条件 1 局部凸起 & 条件 2 局部凹陷) */
    for (int rb = 0; rb < n_rb; rb++) {
        double pdiff = p_sub[rb] - p_wb;
        if (pdiff >= p_wb * cfg->profile_th1 && p_sub[rb] > cfg->profile_th3) {
            cond1[rb] = 1;
            imask[rb] = 1;
        } else if (pdiff < -p_wb * cfg->profile_th5 && p_wb > cfg->profile_th3) {
            imask[rb] = 1;
        }
    }

    /* 连续满足条件 1 的 RB 长度 > profile_th6 (默认 3) 时，左右各扩展 1 个邻域 RB */
    int run_start = -1;
    for (int rb = 0; rb <= n_rb; rb++) {
        if (rb < n_rb && cond1[rb]) {
            if (run_start < 0) run_start = rb;
        } else if (run_start >= 0) {
            int run_len = rb - run_start;
            if (run_len > cfg->profile_th6) {
                if (run_start - 1 >= 0) imask[run_start - 1] = 1;
                if (rb < n_rb)          imask[rb] = 1;
            }
            run_start = -1;
        }
    }

    /* Step 3: 计算净宽带 Rn_wb (不含 InterfRBSet) 与全宽带 Rn_wide */
    NeCovMat rn_wb, rn_wide;
    cov_zero(&rn_wb, nr);
    cov_zero(&rn_wide, nr);
    int n_clean = 0, n_intf = 0;
    double sum_abs_u_clean = 0.0;

    for (int rb = 0; rb < n_rb; rb++) {
        cov_add_scaled(&rn_wide, &in_rb[rb], 1.0 / (double)n_rb);
        if (imask[rb]) {
            n_intf++;
        } else {
            cov_add_scaled(&rn_wb, &in_rb[rb], 1.0);
            sum_abs_u_clean += p_undiag[rb];
            n_clean++;
        }
    }
    if (n_clean > 0) {
        for (int i = 0; i < nr; i++)
            for (int j = 0; j < nr; j++)
                rn_wb.m[i][j] = c2scale(rn_wb.m[i][j], 1.0 / (double)n_clean);
        sum_abs_u_clean /= (double)n_clean;
    } else {
        rn_wb = rn_wide;
    }

    double pd_wb, pu_wb, pd_wide, pu_wide;
    cov_diag_undiag(&rn_wb, &pd_wb, &pu_wb);
    cov_diag_undiag(&rn_wide, &pd_wide, &pu_wide);

    if ((cfg->udig_dtc_type == 1 && pd_wb * thd > pu_wb) || cfg->udig_dtc_type == 2)
        cov_zero_offdiag(&rn_wb);
    if ((cfg->udig_dtc_type == 1 && pd_wide * thd > pu_wide) || cfg->udig_dtc_type == 2)
        cov_zero_offdiag(&rn_wide);

    int use_wb_clean = 0;
    if (cfg->comb_slct_type == 0) {
        use_wb_clean = 1;
        for (int rb = 0; rb < n_rb; rb++) out_rb[rb] = rn_wide;
    } else {
        if (cfg->comb_slct_type == 2) {
            if (pd_wb * cfg->profile_th2 > pu_wb && pd_wb * cfg->profile_th8 > sum_abs_u_clean)
                use_wb_clean = 1;
        }
        for (int rb = 0; rb < n_rb; rb++) {
            if (imask[rb]) {
                out_rb[rb] = in_rb[rb];
                if ((cfg->udig_dtc_type == 1 && p_diag[rb] * thd > p_undiag[rb]) || cfg->udig_dtc_type == 2)
                    cov_zero_offdiag(&out_rb[rb]);
            } else if (use_wb_clean) {
                out_rb[rb] = rn_wb;
            } else {
                out_rb[rb] = in_rb[rb];
                if ((cfg->udig_dtc_type == 1 && p_diag[rb] * thd > p_undiag[rb]) || cfg->udig_dtc_type == 2)
                    cov_zero_offdiag(&out_rb[rb]);
            }
        }
    }

    if (interf_mask) memcpy(interf_mask, imask, (size_t)n_rb);
    if (diag) {
        diag->n_rb = n_rb;
        diag->is_wb_colored = is_wb_colored;
        diag->thd_used = thd;
        diag->n_interf_rb = n_intf;
        diag->used_wb_for_clean = use_wb_clean;
        diag->wb_noise_diag = pd_wb;
        diag->wb_snr_log2 = 0.0;
    }

    free(p_diag); free(p_undiag); free(p_sub); free(cond1); free(imask);
}

void ne_time_alpha_filter(const NeCovMat *prev_rb, const NeCovMat *curr_rb,
                          int n_rb, double alpha_diag, double alpha_undiag,
                          NeCovMat *out_rb) {
    if (!curr_rb || !out_rb || n_rb <= 0) return;
    int nr = curr_rb[0].n_rx;
    for (int rb = 0; rb < n_rb; rb++) {
        out_rb[rb].n_rx = nr;
        for (int i = 0; i < nr; i++) {
            for (int j = 0; j < nr; j++) {
                double a = (i == j) ? alpha_diag : alpha_undiag;
                if (!prev_rb) {
                    out_rb[rb].m[i][j] = curr_rb[rb].m[i][j];
                } else {
                    out_rb[rb].m[i][j] = c2add(
                        c2scale(prev_rb[rb].m[i][j], 1.0 - a),
                        c2scale(curr_rb[rb].m[i][j], a)
                    );
                }
            }
        }
    }
}

double ne_calc_wb_snr_log2(double p_sig_total, double p_noise) {
    if (p_noise <= 1e-30) return 30.0;
    double p_net = p_sig_total - p_noise;
    if (p_net <= 0.0) return -3.321928; /* log2(0.1) = -10 dB 保底 */
    double snr_l2 = log2(p_net / p_noise);
    return snr_l2 < -3.321928 ? -3.321928 : snr_l2;
}
