/* mimo_rx.c — 融合基带 CTP-MIMO & PDS-MIMO 完整实现 */
#include "em3d/mimo_rx.h"
#include "em3d/trace.h"
#include <math.h>
#include <string.h>
#if defined(__SSE2__)
#include <emmintrin.h>
#endif

static inline double clampd(double x, double lo, double hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static inline float quant_s8_3(double x) {
    /* S(8,3): 范围 [-16.0, +15.875], 步长 0.125 */
    double q = round(x * 8.0) / 8.0;
    if (q > 15.875) q = 15.875;
    if (q < -16.0)  q = -16.0;
    return (float)q;
}

/* ======================== Cholesky 分解与前向回代 ======================== */
int mimo_cholesky_decomp(const NeCovMat *rnn, int mrc_en, int diag_load_exp,
                         C2 L[MIMO_MAX_RX][MIMO_MAX_RX]) {
    if (!rnn || rnn->n_rx <= 0 || rnn->n_rx > MIMO_MAX_RX) return -1;
    int n = rnn->n_rx;
    memset(L, 0, sizeof(C2) * MIMO_MAX_RX * MIMO_MAX_RX);

    double load = (diag_load_exp > 0 && diag_load_exp < 30) ? (1.0 + ldexp(1.0, -diag_load_exp)) : 1.0;
    C2 R[MIMO_MAX_RX][MIMO_MAX_RX];
    for (int i = 0; i < n; i++) {
        for (int j = 0; j < n; j++) {
            if (i == j) {
                double d = rnn->m[i][i].re * load;
                if (d < 1e-12) d = 1e-12;
                R[i][i] = c2(d, 0.0);
            } else {
                R[i][j] = mrc_en ? c2(0.0, 0.0) : rnn->m[i][j];
            }
        }
    }

    for (int j = 0; j < n; j++) {
        double sum = R[j][j].re;
        for (int k = 0; k < j; k++) sum -= c2abs2(L[j][k]);
        if (sum <= 1e-15) {
            /* 病态矩阵退化保护: 仅保留对角开方 */
            sum = R[j][j].re > 1e-12 ? R[j][j].re : 1e-12;
        }
        double ljj = sqrt(sum);
        L[j][j] = c2(ljj, 0.0);
        EM3D_SCALAR("ljj", ljj); EM3D_SCALAR("sum", sum);
        EM3D_STEP("chol.diag", j, j); /* @step chol.diag */
        for (int i = j + 1; i < n; i++) {
            C2 s = R[i][j];
            for (int k = 0; k < j; k++) s = c2sub(s, c2mul(L[i][k], c2conj(L[j][k])));
            L[i][j] = c2scale(s, 1.0 / ljj);
            EM3D_SCALAR("lij_re", L[i][j].re); EM3D_SCALAR("lij_im", L[i][j].im);
            EM3D_STEP("chol.off", j, i); /* @step chol.off */
        }
    }
    return 0;
}

void mimo_forward_subst(const C2 L[MIMO_MAX_RX][MIMO_MAX_RX], int n_rx,
                        const C2 *in, C2 *out) {
    for (int i = 0; i < n_rx; i++) {
        C2 s = in[i];
        for (int j = 0; j < i; j++) s = c2sub(s, c2mul(L[i][j], out[j]));
        double lii = L[i][i].re > 1e-15 ? L[i][i].re : 1e-15;
        out[i] = c2scale(s, 1.0 / lii);
        EM3D_SCALAR("fwd_re", out[i].re); EM3D_SCALAR("fwd_im", out[i].im);
        EM3D_STEP("chol.fwd", i, i); /* @step chol.fwd */
    }
}

/* ======================== CTP-MIMO ======================== */
void ctp_mimo_1port_irc(const C2 L[MIMO_MAX_RX][MIMO_MAX_RX], int n_rx,
                        const C2 *h, const C2 *y, float llr_iq[2]) {
    C2 hw[MIMO_MAX_RX], yw[MIMO_MAX_RX];
    mimo_forward_subst(L, n_rx, h, hw);
    mimo_forward_subst(L, n_rx, y, yw);
    C2 xhat = c2(0.0, 0.0);
    for (int r = 0; r < n_rx; r++) xhat = c2add(xhat, c2mul(c2conj(hw[r]), yw[r]));
    /* 1-Port QPSK IRC: scale = 2*sqrt(2) (融合基带 CTP-MIMO 0x2D41) */
    const double scale = 2.0 * sqrt(2.0);
    llr_iq[0] = (float)clampd(scale * xhat.re, -16.0, 16.0);
    llr_iq[1] = (float)clampd(scale * xhat.im, -16.0, 16.0);
}

void ctp_mimo_2port_sfbc(const C2 L[MIMO_MAX_RX][MIMO_MAX_RX], int n_rx,
                         const C2 h0_re0[MIMO_MAX_RX], const C2 h1_re0[MIMO_MAX_RX], const C2 y_re0[MIMO_MAX_RX],
                         const C2 h0_re1[MIMO_MAX_RX], const C2 h1_re1[MIMO_MAX_RX], const C2 y_re1[MIMO_MAX_RX],
                         C2 s_hat[2], float llr_4bits[4]) {
    C2 hw0_0[MIMO_MAX_RX], hw1_0[MIMO_MAX_RX], yw_0[MIMO_MAX_RX];
    C2 hw0_1[MIMO_MAX_RX], hw1_1[MIMO_MAX_RX], yw_1[MIMO_MAX_RX];
    mimo_forward_subst(L, n_rx, h0_re0, hw0_0);
    mimo_forward_subst(L, n_rx, h1_re0, hw1_0);
    mimo_forward_subst(L, n_rx, y_re0,  yw_0);
    mimo_forward_subst(L, n_rx, h0_re1, hw0_1);
    mimo_forward_subst(L, n_rx, h1_re1, hw1_1);
    mimo_forward_subst(L, n_rx, y_re1,  yw_1);

    C2 x0_0 = c2(0,0), x1_0 = c2(0,0), x0_1 = c2(0,0), x1_1 = c2(0,0);
    for (int r = 0; r < n_rx; r++) {
        x0_0 = c2add(x0_0, c2mul(c2conj(hw0_0[r]), yw_0[r]));
        x1_0 = c2add(x1_0, c2mul(c2conj(hw1_0[r]), yw_0[r]));
        x0_1 = c2add(x0_1, c2mul(c2conj(hw0_1[r]), yw_1[r]));
        x1_1 = c2add(x1_1, c2mul(c2conj(hw1_1[r]), yw_1[r]));
    }
    /* Alamouti SFBC 合并 (融合基带 CTP-MIMO 式 6):
     * s0 = x0(2k) + x1*(2k+1), s1 = -x1*(2k) + x0(2k+1)
     */
    s_hat[0] = c2add(x0_0, c2conj(x1_1));
    s_hat[1] = c2add(c2scale(c2conj(x1_0), -1.0), x0_1);
    const double scale = 2.0; /* 2-Port QPSK: 1/sqrt(2) 发射功率均分 -> 2*sqrt(2)/sqrt(2) = 2 (0x2000) */
    llr_4bits[0] = (float)clampd(scale * s_hat[0].re, -16.0, 16.0);
    llr_4bits[1] = (float)clampd(scale * s_hat[0].im, -16.0, 16.0);
    llr_4bits[2] = (float)clampd(scale * s_hat[1].re, -16.0, 16.0);
    llr_4bits[3] = (float)clampd(scale * s_hat[1].im, -16.0, 16.0);
}

static int bit_width_u(int v) {
    if (v <= 0) return 1;
    int bw = 0;
    while (v > 0) { bw++; v >>= 1; }
    return bw;
}

void ctp_mimo_trace_fixed_exp(int diag_max, int max_h, int max_y, CtpFixedTrace *out) {
    if (!out) return;
    if (diag_max < 16) diag_max = 16;
    if (max_h < 1) max_h = 1;
    if (max_y < 1) max_y = 1;
    int bw_r = bit_width_u(diag_max);
    out->n_shift_bit0 = bw_r + 1 - 18;
    out->frac_rnn = -out->n_shift_bit0;
    int diff17 = out->frac_rnn - 17;
    out->shift_r = (diff17 & 1) ? (diff17 - 1) : diff17;
    out->frac_l_chol = 17 + out->shift_r / 2;
    int shift_l = 2;
    out->frac_l_norm = out->frac_l_chol - shift_l;
    out->shift_h = bit_width_u(max_h) - 11;
    out->shift_y = bit_width_u(max_y) - 11;
    out->n_exp_hw = 12 - out->frac_l_chol - out->shift_h + shift_l;
    out->n_exp_yw = 12 - out->frac_l_chol - out->shift_y + shift_l;
    out->n_shift_eq_tmp = out->n_exp_hw + out->n_exp_yw;
    out->clamped_zero = (out->n_shift_eq_tmp >= 30 || out->n_shift_eq_tmp <= -16) ? 1 : 0;
}

/* ======================== 3GPP Gray-QAM 工具 (用于 RML 树搜索与折叠 LLR) ======================== */
static double qam_scale_c(int qm) {
    switch (qm) {
        case 2: return 1.0 / sqrt(2.0);
        case 4: return 1.0 / sqrt(10.0);
        case 6: return 1.0 / sqrt(42.0);
        case 8: return 1.0 / sqrt(170.0);
        default: return 1.0 / sqrt(2.0);
    }
}

/* 3GPP TS 38.211 §5.1.3-5.1.5 1D 轴向 Gray 编码电平: b[0..nb-1] -> odd integer */
static int gray_pam_level_3gpp(int bits, int nb) {
    if (nb == 1) return (bits & 1) ? -1 : 1;
    if (nb == 2) {
        int b0 = (bits >> 1) & 1, b1 = bits & 1;
        return (1 - 2 * b0) * (2 - (1 - 2 * b1));
    }
    if (nb == 3) {
        int b0 = (bits >> 2) & 1, b1 = (bits >> 1) & 1, b2 = bits & 1;
        return (1 - 2 * b0) * (4 - (1 - 2 * b1) * (2 - (1 - 2 * b2)));
    }
    int b0 = (bits >> 3) & 1, b1 = (bits >> 2) & 1, b2 = (bits >> 1) & 1, b3 = bits & 1;
    return (1 - 2 * b0) * (8 - (1 - 2 * b1) * (4 - (1 - 2 * b2) * (2 - (1 - 2 * b3))));
}

/* 1D 硬判决: 给定去归一化坐标 x, 返回最近奇整数电平与对应 Gray bits */
static int slice_1d_3gpp(double x, int nb, int *out_bits) {
    int nlev = 1 << nb;
    int best_lev = 1, best_b = 0;
    double best_d = 1e30;
    for (int b = 0; b < nlev; b++) {
        int lev = gray_pam_level_3gpp(b, nb);
        double d = fabs(x - (double)lev);
        if (d < best_d) { best_d = d; best_lev = lev; best_b = b; }
    }
    if (out_bits) *out_bits = best_b;
    return best_lev;
}

/* 融合基带 PDS-MIMO 3.7.2 节 Gray-QAM 分段线性折叠 LLR (支持 QPSK..256QAM) */
void pds_mimo_folding_llr(C2 e_eq, double alpha_eff, double sigma2_eff,
                          int qm, int quantize_s8_3, float *llr_out) {
    int nb = qm / 2;
    double c = qam_scale_c(qm);
    if (alpha_eff < 1e-9) alpha_eff = 1e-9;
    if (sigma2_eff < 1e-9) sigma2_eff = 1e-9;

    /* 3GPP 嵌套 Gray 映射中，第 0 位正负分界在 0，第 j>=1 位在 e_bound >> (j-1)，
     * 注意 3GPP 公式 (1-2b0)[2-(1-2b1)] 中 |x|<2 时 b1=0, |x|>2 时 b1=1，
     * 因此 lambda_j = -|lambda_{j-1}| + (e_bound >> (j-1)) 在 |x|<2 时 >0 (对应 bit 0)，完全一致! */
    double c_llr = 4.0 * alpha_eff * alpha_eff * c * c / sigma2_eff;
    int e_bound = (qm == 2) ? 0 : (1 << (nb - 1));

    double lam_i = e_eq.re / (alpha_eff * c);
    double lam_q = e_eq.im / (alpha_eff * c);

    for (int j = 0; j < nb; j++) {
        if (j > 0) {
            double thr = (double)(e_bound >> (j - 1));
            lam_i = -fabs(lam_i) + thr;
            lam_q = -fabs(lam_q) + thr;
        }
        /* 注意: 3GPP 64QAM/256QAM 最内层符号与 16QAM 一致 (|lam|<thr => bit 0 => LLR>0) */
        double li = clampd(c_llr * lam_i, -16.0, 16.0);
        double lq = clampd(c_llr * lam_q, -16.0, 16.0);
        llr_out[2 * j]     = quantize_s8_3 ? quant_s8_3(li) : (float)li;
        llr_out[2 * j + 1] = quantize_s8_3 ? quant_s8_3(lq) : (float)lq;
    }
}

/* ======================== 增广矩阵 Givens QR 分解 ======================== */
/* 对 M = [H (nr×nt), y (nr×1); reg*I (nt×nt), 0 (nt×1)] 做复数 Givens 旋转消元,
 * 得到上三角 R (nt×nt, 实正对角元) 与 z (nt×1) */
static void augmented_givens_qrd(const C2 H[MIMO_MAX_RX][MIMO_MAX_LAYERS],
                                 const C2 y[MIMO_MAX_RX],
                                 int nr, int nt, double reg_diag,
                                 C2 R[MIMO_MAX_LAYERS][MIMO_MAX_LAYERS],
                                 C2 z[MIMO_MAX_LAYERS]) {
    int rows = nr + nt;
    C2 M[MIMO_MAX_RX + MIMO_MAX_LAYERS][MIMO_MAX_LAYERS + 1];
    memset(M, 0, sizeof(M));
    for (int r = 0; r < nr; r++) {
        for (int c = 0; c < nt; c++) M[r][c] = H[r][c];
        M[r][nt] = y[r];
    }
    for (int i = 0; i < nt; i++) {
        M[nr + i][i] = c2(reg_diag, 0.0);
    }

    for (int col = 0; col < nt; col++) {
        /* 1. 先把主元 M[col][col] 相位旋正为实数 (对应 融合基带 CORDIC A 单元第 1 步) */
        double piv_abs = c2abs(M[col][col]);
        if (piv_abs > 1e-15) {
            C2 ph = c2scale(c2conj(M[col][col]), 1.0 / piv_abs);
            for (int k = col; k <= nt; k++) M[col][k] = c2mul(ph, M[col][k]);
            M[col][col].im = 0.0;
        }
        /* 2. 用 Givens 旋转消去 col 列下方的所有元素 */
        for (int row = col + 1; row < rows; row++) {
            double b_abs = c2abs(M[row][col]);
            if (b_abs < 1e-15) continue;
            /* 先把 M[row][col] 旋为实数 */
            C2 phr = c2scale(c2conj(M[row][col]), 1.0 / b_abs);
            for (int k = col; k <= nt; k++) M[row][k] = c2mul(phr, M[row][k]);
            M[row][col].im = 0.0;

            double a = M[col][col].re;
            double b = M[row][col].re;
            double r = hypot(a, b);
            double cg = a / r, sg = b / r;
#if defined(__SSE2__)
            __m128d vcg = _mm_set1_pd(cg);
            __m128d vsg = _mm_set1_pd(sg);
            for (int k = col; k <= nt; k++) {
                __m128d v0 = _mm_loadu_pd(&M[col][k].re);
                __m128d v1 = _mm_loadu_pd(&M[row][k].re);
                __m128d t0 = _mm_add_pd(_mm_mul_pd(v0, vcg), _mm_mul_pd(v1, vsg));
                __m128d t1 = _mm_sub_pd(_mm_mul_pd(v1, vcg), _mm_mul_pd(v0, vsg));
                _mm_storeu_pd(&M[col][k].re, t0);
                _mm_storeu_pd(&M[row][k].re, t1);
            }
#else
            for (int k = col; k <= nt; k++) {
                C2 t0 = c2add(c2scale(M[col][k],  cg), c2scale(M[row][k], sg));
                C2 t1 = c2add(c2scale(M[col][k], -sg), c2scale(M[row][k], cg));
                M[col][k] = t0;
                M[row][k] = t1;
            }
#endif
            M[row][col] = c2(0.0, 0.0);
            EM3D_SCALAR("cg", cg); EM3D_SCALAR("sg", sg); EM3D_SCALAR("r", r);
            EM3D_STEP("qr.givens", col, row); /* @step qr.givens */
        }
    }

    for (int i = 0; i < nt; i++) {
        for (int j = 0; j < nt; j++) R[i][j] = (j >= i) ? M[i][j] : c2(0.0, 0.0);
        z[i] = M[i][nt];
    }
    EM3D_STEP("qr.done", nt, 0); /* @step qr.done */
}

/* 上三角矩阵 R 显式求逆 A = R^-1 (融合基带 PDS-MIMO 3.5.1.1 闭合公式) */
static void invert_upper_tri(const C2 R[MIMO_MAX_LAYERS][MIMO_MAX_LAYERS], int nt,
                             C2 A[MIMO_MAX_LAYERS][MIMO_MAX_LAYERS]) {
    memset(A, 0, sizeof(C2) * MIMO_MAX_LAYERS * MIMO_MAX_LAYERS);
    for (int i = 0; i < nt; i++) {
        double rii = R[i][i].re > 1e-12 ? R[i][i].re : 1e-12;
        A[i][i] = c2(1.0 / rii, 0.0);
    }
    for (int d = 1; d < nt; d++) {
        for (int i = 0; i + d < nt; i++) {
            int j = i + d;
            C2 sum = c2(0.0, 0.0);
            for (int k = i + 1; k <= j; k++) sum = c2add(sum, c2mul(R[i][k], A[k][j]));
            A[i][j] = c2scale(sum, -A[i][i].re);
        }
    }
}

/* ======================== RML 树搜索内部结构 ======================== */
typedef struct {
    int    nt;
    int    qm;
    double c_scale;
    double T_rad;
    C2     R[MIMO_MAX_LAYERS][MIMO_MAX_LAYERS];
    C2     z[MIMO_MAX_LAYERS];
    double alpha_bar[MIMO_MAX_LAYERS];
    int    max_cand[MIMO_MAX_LAYERS]; /* 每层候选点数 (按从底层 0 到顶层 nt-1 索引) */

    int    n_fullpath;
    double d_min;
    C2     s_best[MIMO_MAX_LAYERS];
    double d_bit0[MIMO_MAX_LAYERS][8];
    double d_bit1[MIMO_MAX_LAYERS][8];
} RmlCtx;

static void rml_dfs(RmlCtx *ctx, int layer, double dist_acc,
                    C2 s_cur[MIMO_MAX_LAYERS], int bits_cur[MIMO_MAX_LAYERS]) {
    /* 计算干扰消除后残差 e = z[layer] - sum_{m>layer} R[layer][m] * s[m] */
    C2 e = ctx->z[layer];
    for (int m = layer + 1; m < ctx->nt; m++)
        e = c2sub(e, c2mul(ctx->R[layer][m], s_cur[m]));

    int nb = ctx->qm / 2;
    int nlev = 1 << nb;
    double c = ctx->c_scale;
    double rii = ctx->R[layer][layer].re;
    double ab = ctx->alpha_bar[layer] > 1e-9 ? ctx->alpha_bar[layer] : rii;
    C2 center = c2scale(e, 1.0 / ab);

    /* 生成当前层的候选点集 (最多 80 个) */
    C2  cands[80];
    int cbits[80];
    int nc = 0;
    int limit = ctx->max_cand[layer];

    if (limit == 1) {
        /* 仅访问硬判决点 */
        int bi = 0, bq = 0;
        int li = slice_1d_3gpp(center.re / c, nb, &bi);
        int lq = slice_1d_3gpp(center.im / c, nb, &bq);
        cands[0] = c2((double)li * c, (double)lq * c);
        /* 3GPP 交织比特编码: 偶位 I, 奇位 Q */
        int packed = 0;
        for (int j = 0; j < nb; j++) {
            int ib = (bi >> (nb - 1 - j)) & 1;
            int qb = (bq >> (nb - 1 - j)) & 1;
            packed |= (ib << (2 * j)) | (qb << (2 * j + 1));
        }
        cbits[0] = packed;
        nc = 1;
    } else if (limit == 2) {
        /* 融合基带 3.6.2 节: 硬判点 + 残差较大轴(I或Q)的相邻点 */
        int bi = 0, bq = 0;
        int li = slice_1d_3gpp(center.re / c, nb, &bi);
        int lq = slice_1d_3gpp(center.im / c, nb, &bq);
        double res_i = (double)li * c - center.re;
        double res_q = (double)lq * c - center.im;
        int li2 = li, lq2 = lq;
        if (fabs(res_i) > fabs(res_q)) {
            li2 = (res_i > 0.0) ? (li - 2) : (li + 2);
            if (li2 < -(nlev - 1)) li2 = li + 2;
            if (li2 >  (nlev - 1)) li2 = li - 2;
        } else {
            lq2 = (res_q > 0.0) ? (lq - 2) : (lq + 2);
            if (lq2 < -(nlev - 1)) lq2 = lq + 2;
            if (lq2 >  (nlev - 1)) lq2 = lq - 2;
        }
        int pts_i[2] = { li, li2 }, pts_q[2] = { lq, lq2 };
        for (int p = 0; p < 2; p++) {
            int pbi = 0, pbq = 0;
            slice_1d_3gpp((double)pts_i[p], nb, &pbi);
            slice_1d_3gpp((double)pts_q[p], nb, &pbq);
            cands[nc] = c2((double)pts_i[p] * c, (double)pts_q[p] * c);
            int packed = 0;
            for (int j = 0; j < nb; j++) {
                int ib = (pbi >> (nb - 1 - j)) & 1;
                int qb = (pbq >> (nb - 1 - j)) & 1;
                packed |= (ib << (2 * j)) | (qb << (2 * j + 1));
            }
            cbits[nc++] = packed;
        }
    } else if (nlev * nlev <= limit) {
        /* 完整遍历整个星座 (QPSK:4, 16QAM:16, 64QAM:64) */
        for (int bi = 0; bi < nlev; bi++) {
            int li = gray_pam_level_3gpp(bi, nb);
            for (int bq = 0; bq < nlev; bq++) {
                int lq = gray_pam_level_3gpp(bq, nb);
                cands[nc] = c2((double)li * c, (double)lq * c);
                int packed = 0;
                for (int j = 0; j < nb; j++) {
                    int ib = (bi >> (nb - 1 - j)) & 1;
                    int qb = (bq >> (nb - 1 - j)) & 1;
                    packed |= (ib << (2 * j)) | (qb << (2 * j + 1));
                }
                cbits[nc++] = packed;
            }
        }
    } else {
        /* 256QAM: 围绕中心硬判点选最近的 80 个星座点 (融合基带 [80,1,1,1] 规格) */
        double dists[256];
        C2 all_c[256];
        int all_b[256];
        int idx = 0;
        for (int bi = 0; bi < nlev; bi++) {
            int li = gray_pam_level_3gpp(bi, nb);
            for (int bq = 0; bq < nlev; bq++) {
                int lq = gray_pam_level_3gpp(bq, nb);
                C2 pt = c2((double)li * c, (double)lq * c);
                dists[idx] = c2abs2(c2sub(pt, center));
                all_c[idx] = pt;
                int packed = 0;
                for (int j = 0; j < nb; j++) {
                    int ib = (bi >> (nb - 1 - j)) & 1;
                    int qb = (bq >> (nb - 1 - j)) & 1;
                    packed |= (ib << (2 * j)) | (qb << (2 * j + 1));
                }
                all_b[idx] = packed;
                idx++;
            }
        }
        /* 部分选择前 80 个最近点 */
        for (int k = 0; k < limit && k < idx; k++) {
            int best = k;
            for (int m = k + 1; m < idx; m++)
                if (dists[m] < dists[best]) best = m;
            double td = dists[k]; dists[k] = dists[best]; dists[best] = td;
            C2 tc = all_c[k]; all_c[k] = all_c[best]; all_c[best] = tc;
            int tb = all_b[k]; all_b[k] = all_b[best]; all_b[best] = tb;
            cands[nc] = all_c[k];
            cbits[nc++] = all_b[k];
        }
    }

    for (int k = 0; k < nc; k++) {
        C2 diff = c2sub(e, c2scale(cands[k], rii));
        double d_next = dist_acc + c2abs2(diff);
        EM3D_SCALAR("ped", d_next); EM3D_SCALAR("radius", ctx->T_rad);
        if (d_next >= ctx->T_rad) {
            EM3D_STEP("sd.prune", layer, k); /* @step sd.prune */
            continue; /* ET 球半径剪枝 */
        }
        EM3D_STEP("sd.visit", layer, k); /* @step sd.visit */
        s_cur[layer] = cands[k];
        bits_cur[layer] = cbits[k];
        if (layer > 0) {
            rml_dfs(ctx, layer - 1, d_next, s_cur, bits_cur);
        } else {
            /* 第 0 层收尾: 减去增广矩阵引入的符号能量项 sum(||s_j||^2) */
            double s_norm2 = 0.0;
            for (int l = 0; l < ctx->nt; l++) s_norm2 += c2abs2(s_cur[l]);
            double d_ml = d_next - s_norm2;
            ctx->n_fullpath++;
            EM3D_SCALAR("ped", d_next); EM3D_STEP("sd.leaf", 0, ctx->n_fullpath); /* @step sd.leaf */
            if (d_ml < ctx->d_min) {
                ctx->d_min = d_ml;
                for (int l = 0; l < ctx->nt; l++) ctx->s_best[l] = s_cur[l];
            }
            for (int l = 0; l < ctx->nt; l++) {
                int pk = bits_cur[l];
                for (int b = 0; b < ctx->qm; b++) {
                    if ((pk >> b) & 1) {
                        if (d_ml < ctx->d_bit1[l][b]) ctx->d_bit1[l][b] = d_ml;
                    } else {
                        if (d_ml < ctx->d_bit0[l][b]) ctx->d_bit0[l][b] = d_ml;
                    }
                }
            }
        }
    }
}

void pds_mimo_detect_re(const MimoCfg *cfg,
                        const C2 L_chol[MIMO_MAX_RX][MIMO_MAX_RX],
                        const C2 *H_raw, const C2 *y_raw,
                        float *llr_out, C2 *s_hat_out) {
    if (!cfg || !H_raw || !y_raw || !llr_out) return;
    int nr = cfg->n_rx;
    int nt = cfg->n_layers;
    int qm = cfg->qm;

    /* 1. 空间噪声白化 Hw = L^-1 H, yw = L^-1 y */
    C2 Hw[MIMO_MAX_RX][MIMO_MAX_LAYERS];
    C2 yw[MIMO_MAX_RX];
    memset(Hw, 0, sizeof(Hw));
    mimo_forward_subst(L_chol, nr, y_raw, yw);
    for (int l = 0; l < nt; l++) {
        C2 col_in[MIMO_MAX_RX] = {{0}}, col_out[MIMO_MAX_RX] = {{0}};
        for (int r = 0; r < nr; r++) col_in[r] = H_raw[r * nt + l];
        mimo_forward_subst(L_chol, nr, col_in, col_out);
        for (int r = 0; r < nr; r++) Hw[r][l] = col_out[r];
    }

    /* 2. 单层快路径 (MRC/IRC/MMSE) */
    if (nt == 1) {
        double h2 = 0.0;
        C2 num = c2(0.0, 0.0);
        for (int r = 0; r < nr; r++) {
            h2 += c2abs2(Hw[r][0]);
            num = c2add(num, c2mul(c2conj(Hw[r][0]), yw[r]));
        }
        double denom = (cfg->algo == MIMO_ALG_ZF) ? (h2 > 1e-12 ? h2 : 1e-12) : (h2 + 1.0);
        C2 eq = c2scale(num, 1.0 / denom);
        double alpha_eff = (cfg->algo == MIMO_ALG_ZF) ? 1.0 : (h2 / (h2 + 1.0));
        double sigma2_eff = (cfg->algo == MIMO_ALG_ZF) ? (1.0 / (h2 > 1e-12 ? h2 : 1e-12))
                                                       : (alpha_eff - alpha_eff * alpha_eff);
        if (s_hat_out) s_hat_out[0] = (alpha_eff > 1e-9) ? c2scale(eq, 1.0 / alpha_eff) : eq;
        pds_mimo_folding_llr(eq, alpha_eff, sigma2_eff, qm, cfg->quantize_s8_3, llr_out);
        return;
    }

    /* 3. 流排序 (2层用 Hnorm 列范数升序 -> 最强层放在顶层 nt-1 先解) */
    int perm[MIMO_MAX_LAYERS];
    for (int l = 0; l < nt; l++) perm[l] = l;
    if (cfg->algo == MIMO_ALG_RML || cfg->algo == MIMO_ALG_MMSE_SIC || cfg->algo == MIMO_ALG_MLD) {
        double cnorm[MIMO_MAX_LAYERS];
        for (int l = 0; l < nt; l++) {
            double s = 0.0;
            for (int r = 0; r < nr; r++) s += c2abs2(Hw[r][l]);
            cnorm[l] = s;
        }
        /* 按列范数升序排列: 弱层在低索引, 强层在顶层 nt-1 (QPSK 4层则反序把弱层放顶层) */
        for (int i = 0; i < nt - 1; i++) {
            for (int j = i + 1; j < nt; j++) {
                int swap = (nt == 4 && qm == 2) ? (cnorm[perm[i]] < cnorm[perm[j]])
                                                : (cnorm[perm[i]] > cnorm[perm[j]]);
                if (swap) { int t = perm[i]; perm[i] = perm[j]; perm[j] = t; }
            }
        }
    }

    C2 Hp[MIMO_MAX_RX][MIMO_MAX_LAYERS];
    for (int r = 0; r < nr; r++)
        for (int l = 0; l < nt; l++) Hp[r][l] = Hw[r][perm[l]];

    /* 4. 增广矩阵 Givens QR 分解 (ZF 用 reg=0, MMSE/RML 用 reg=1.0) */
    double reg = (cfg->algo == MIMO_ALG_ZF) ? 1e-6 : 1.0;
    C2 R[MIMO_MAX_LAYERS][MIMO_MAX_LAYERS], z[MIMO_MAX_LAYERS];
    C2 Rinv[MIMO_MAX_LAYERS][MIMO_MAX_LAYERS];
    augmented_givens_qrd(Hp, yw, nr, nt, reg, R, z);
    invert_upper_tri(R, nt, Rinv);

    /* 5. 计算 MMSE 估计值 s_MMSE = R^-1 * z 与 alpha_i, sigma_i^2 */
    C2 s_mmse[MIMO_MAX_LAYERS], s_mmse_hd[MIMO_MAX_LAYERS];
    double alpha[MIMO_MAX_LAYERS], sigma2[MIMO_MAX_LAYERS];
    double alpha_bar[MIMO_MAX_LAYERS], sigma2_bar[MIMO_MAX_LAYERS];
    int nb = qm / 2;
    double c = qam_scale_c(qm);

    for (int i = nt - 1; i >= 0; i--) {
        C2 sum = z[i];
        for (int j = i + 1; j < nt; j++) sum = c2sub(sum, c2mul(R[i][j], s_mmse[j]));
        s_mmse[i] = c2scale(sum, Rinv[i][i].re);

        double row_norm2 = 0.0, col_norm2 = 0.0;
        for (int j = i; j < nt; j++) row_norm2 += c2abs2(Rinv[i][j]);
        for (int j = 0; j <= i; j++) col_norm2 += c2abs2(Rinv[j][i]);

        if (cfg->algo == MIMO_ALG_ZF) {
            alpha[i] = 1.0;
            sigma2[i] = row_norm2 > 1e-12 ? row_norm2 : 1e-12;
        } else {
            alpha[i] = clampd(1.0 - row_norm2, 1e-6, 1.0 - 1e-6);
            sigma2[i] = alpha[i] - alpha[i] * alpha[i];
        }
        alpha_bar[i] = R[i][i].re - Rinv[i][i].re;
        if (alpha_bar[i] < 1e-6) alpha_bar[i] = R[i][i].re;
        sigma2_bar[i] = clampd(1.0 - col_norm2, 1e-6, 1.0);

        int li = slice_1d_3gpp(s_mmse[i].re / (alpha[i] * c), nb, NULL);
        int lq = slice_1d_3gpp(s_mmse[i].im / (alpha[i] * c), nb, NULL);
        s_mmse_hd[i] = c2((double)li * c, (double)lq * c);
    }

    /* 5b. V-BLAST MMSE-SIC 串行干扰抵消 (按流排序从顶层 nt-1 逐层检测 -> 切片 -> 扣除干扰) */
    if (cfg->algo == MIMO_ALG_MMSE_SIC) {
        C2 s_sic_hd[MIMO_MAX_LAYERS];
        for (int i = nt - 1; i >= 0; i--) {
            C2 e_ic = z[i];
            for (int m = i + 1; m < nt; m++)
                e_ic = c2sub(e_ic, c2mul(R[i][m], s_sic_hd[m]));
            double rii = R[i][i].re > 1e-9 ? R[i][i].re : 1e-9;
            double ab = alpha_bar[i] > 1e-6 ? alpha_bar[i] : rii;
            C2 s_est = c2scale(e_ic, 1.0 / ab);
            int li = slice_1d_3gpp(s_est.re / c, nb, NULL);
            int lq = slice_1d_3gpp(s_est.im / c, nb, NULL);
            s_sic_hd[i] = c2((double)li * c, (double)lq * c);
            int orig = perm[i];
            if (s_hat_out) s_hat_out[orig] = s_est;
            pds_mimo_folding_llr(e_ic, ab, sigma2_bar[i], qm, cfg->quantize_s8_3,
                                 &llr_out[orig * qm]);
        }
        return;
    }

    /* 5c. 精确穷举 Max-Log-MAP MLD (2层 QPSK=16 组合 / 16QAM=256 组合直接全遍历, 64/256QAM 退化至深度 RML) */
    if (cfg->algo == MIMO_ALG_MLD && nt == 2 && qm <= 4) {
        int nlev = 1 << nb;
        C2 pts[16]; int pbits[16]; int np = 0;
        for (int bi = 0; bi < nlev; bi++) {
            int li = gray_pam_level_3gpp(bi, nb);
            for (int bq = 0; bq < nlev; bq++) {
                int lq = gray_pam_level_3gpp(bq, nb);
                pts[np] = c2((double)li * c, (double)lq * c);
                int pk = 0;
                for (int j = 0; j < nb; j++) {
                    int ib = (bi >> (nb - 1 - j)) & 1;
                    int qb = (bq >> (nb - 1 - j)) & 1;
                    pk |= (ib << (2 * j)) | (qb << (2 * j + 1));
                }
                pbits[np++] = pk;
            }
        }
        double d_min = 1e30;
        double d0[2][8], d1[2][8];
        for (int l = 0; l < 2; l++) for (int b = 0; b < 8; b++) d0[l][b] = d1[l][b] = 1e30;
        C2 best_s[2] = { pts[0], pts[0] };
        for (int i0 = 0; i0 < np; i0++) {
            for (int i1 = 0; i1 < np; i1++) {
                double dist = 0.0;
                for (int r = 0; r < nr; r++) {
                    C2 pred = c2add(c2mul(Hw[r][0], pts[i0]), c2mul(Hw[r][1], pts[i1]));
                    dist += c2abs2(c2sub(yw[r], pred));
                }
                if (dist < d_min) { d_min = dist; best_s[0] = pts[i0]; best_s[1] = pts[i1]; }
                int pk0 = pbits[i0], pk1 = pbits[i1];
                for (int b = 0; b < qm; b++) {
                    if ((pk0 >> b) & 1) { if (dist < d1[0][b]) d1[0][b] = dist; }
                    else                { if (dist < d0[0][b]) d0[0][b] = dist; }
                    if ((pk1 >> b) & 1) { if (dist < d1[1][b]) d1[1][b] = dist; }
                    else                { if (dist < d0[1][b]) d0[1][b] = dist; }
                }
            }
        }
        for (int l = 0; l < 2; l++) {
            if (s_hat_out) s_hat_out[l] = best_s[l];
            for (int b = 0; b < qm; b++) {
                double llr = clampd(d1[l][b] - d0[l][b], -16.0, 16.0);
                llr_out[l * qm + b] = cfg->quantize_s8_3 ? quant_s8_3(llr) : (float)llr;
            }
        }
        return;
    }

    /* 若非 RML/MLD，直接输出 ZF / MMSE-LLR */
    if (cfg->algo != MIMO_ALG_RML && cfg->algo != MIMO_ALG_MLD) {
        for (int i = 0; i < nt; i++) {
            int orig = perm[i];
            if (s_hat_out) s_hat_out[orig] = c2scale(s_mmse[i], 1.0 / alpha[i]);
            pds_mimo_folding_llr(s_mmse[i], alpha[i], sigma2[i], qm, cfg->quantize_s8_3,
                                 &llr_out[orig * qm]);
        }
        return;
    }

    /* 6. PDS-MIMO RML 树搜索 (Section 3.6 & 3.7) */
    RmlCtx ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.nt = nt;
    ctx.qm = qm;
    ctx.c_scale = c;
    memcpy(ctx.R, R, sizeof(R));
    memcpy(ctx.z, z, sizeof(z));
    memcpy(ctx.alpha_bar, alpha_bar, sizeof(alpha_bar));
    ctx.d_min = 1e30;
    for (int l = 0; l < nt; l++)
        for (int b = 0; b < 8; b++) ctx.d_bit0[l][b] = ctx.d_bit1[l][b] = 1e30;

    /* 树搜索 ET 半径 T = T_A + min(T_MMSE, T_rho) */
    double max_s2 = (qm == 2) ? 1.0 : ((qm == 4) ? 1.8 : ((qm == 6) ? (7.0/3.0) : (45.0/17.0)));
    double T_A = 16.0 + (double)nt * max_s2;
    double d_mmse = 0.0, s_mmse_n2 = 0.0;
    for (int i = 0; i < nt; i++) {
        C2 diff = z[i];
        for (int j = i; j < nt; j++) diff = c2sub(diff, c2mul(R[i][j], s_mmse_hd[j]));
        d_mmse += c2abs2(diff);
        s_mmse_n2 += c2abs2(s_mmse_hd[i]);
    }
    double T_mmse = d_mmse - s_mmse_n2;
    double T_rho = cfg->t_rho > 0.0 ? cfg->t_rho : 32.0;
    ctx.T_rad = T_A + (T_mmse < T_rho ? T_mmse : T_rho);

    /* 融合基带 每层选点规格 (顶层 nt-1 -> 底层 0):
     * QPSK: [4,4,4,1], 16QAM: [16,2,2,1], 64QAM: [64,1,1,1], 256QAM: [80,1,1,1] */
    static const int spec_qpsk[4]   = { 4, 4, 4, 1 };
    static const int spec_16qam[4]  = { 16, 2, 2, 1 };
    static const int spec_64qam[4]  = { 64, 1, 1, 1 };
    static const int spec_256qam[4] = { 80, 1, 1, 1 };
    const int *sp = (qm == 2) ? spec_qpsk : ((qm == 4) ? spec_16qam : ((qm == 6) ? spec_64qam : spec_256qam));
    for (int depth = 0; depth < nt; depth++) {
        int layer = nt - 1 - depth;
        ctx.max_cand[layer] = sp[depth];
    }

    C2 s_cur[MIMO_MAX_LAYERS];
    int bits_cur[MIMO_MAX_LAYERS];
    rml_dfs(&ctx, nt - 1, 0.0, s_cur, bits_cur);

    if (ctx.n_fullpath == 0) {
        /* 无完整路径时按 Section 3.7.3 回退到 MMSE-LLR */
        for (int i = 0; i < nt; i++) {
            int orig = perm[i];
            if (s_hat_out) s_hat_out[orig] = c2scale(s_mmse[i], 1.0 / alpha[i]);
            pds_mimo_folding_llr(s_mmse[i], alpha[i], sigma2[i], qm, cfg->quantize_s8_3,
                                 &llr_out[orig * qm]);
        }
        return;
    }

    /* 7. 输出 SD-LLR (多候选层) 与 SIC-LLR (单候选底层) */
    for (int i = 0; i < nt; i++) {
        int orig = perm[i];
        if (s_hat_out) s_hat_out[orig] = ctx.s_best[i];
        if (ctx.max_cand[i] > 2) {
            /* SD-LLR: clamp(d_- - d_+, -16, +16), 缺失极性用 d_min + 16 饱和 */
            double d_sat = ctx.d_min + 16.0;
            for (int b = 0; b < qm; b++) {
                double d0 = ctx.d_bit0[i][b] < 1e29 ? ctx.d_bit0[i][b] : d_sat;
                double d1 = ctx.d_bit1[i][b] < 1e29 ? ctx.d_bit1[i][b] : d_sat;
                double llr = clampd(d1 - d0, -16.0, 16.0);
                llr_out[orig * qm + b] = cfg->quantize_s8_3 ? quant_s8_3(llr) : (float)llr;
            }
        } else {
            /* SIC-LLR (Section 3.7.2): e_IC(i) = z(i) - sum_{m>i} R[i][m]*s_best[m] + sum_{m<i} q[i][m]*s_best[m] */
            C2 e_ic = z[i];
            for (int m = i + 1; m < nt; m++)
                e_ic = c2sub(e_ic, c2mul(R[i][m], ctx.s_best[m]));
            for (int m = 0; m < i; m++) {
                C2 q_im = c2conj(Rinv[m][i]); /* Q = R^-H */
                e_ic = c2add(e_ic, c2mul(q_im, ctx.s_best[m]));
            }
            pds_mimo_folding_llr(e_ic, alpha_bar[i], sigma2_bar[i], qm, cfg->quantize_s8_3,
                                 &llr_out[orig * qm]);
        }
    }
}
