/* nr_csi.c — Hermitian Jacobi SVD 与 3GPP TS 38.214 Type I / TS 36.211 Householder PMI 闭环预编码 */
#include "nr_phy_internal.h"
#include "em3d/trace.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

void nr_hermitian_svd(const C2 *H, int n_rx, int n_lay, double *sig_out) {
    for (int i = 0; i < 4; i++) sig_out[i] = 0.0;
    if (n_rx <= 0 || n_lay <= 0 || n_lay > 4) return;
    C2 G[4][4];
    for (int i = 0; i < n_lay; i++) {
        for (int j = 0; j < n_lay; j++) {
            C2 acc = c2(0.0, 0.0);
            for (int r = 0; r < n_rx; r++)
                acc = c2add(acc, c2mul(c2conj(H[r * n_lay + i]), H[r * n_lay + j]));
            G[i][j] = acc;
        }
    }
    for (int sw = 0; sw < 10; sw++) {
        for (int p = 0; p < n_lay; p++) {
            for (int q = p + 1; q < n_lay; q++) {
                double mag = c2abs(G[p][q]);
                if (mag < 1e-13) continue;
                double app = G[p][p].re, aqq = G[q][q].re;
                double tau = (aqq - app) / (2.0 * mag);
                double t = (tau >= 0.0) ? (1.0 / (tau + sqrt(1.0 + tau * tau)))
                                        : (-1.0 / (-tau + sqrt(1.0 + tau * tau)));
                double c = 1.0 / sqrt(1.0 + t * t);
                double sv = t * c;
                /* 精确 Hermitian Jacobi: J = [[c, s], [-s*, c]], s = sv * G_pq / |G_pq| => (J^H G J)_pq = 0 */
                C2 sv_ph = c2(sv * G[p][q].re / mag, sv * G[p][q].im / mag); /* s */
                C2 sv_nc = c2(-sv_ph.re, sv_ph.im);                           /* -s* */
                for (int k = 0; k < n_lay; k++) {
                    C2 gp = G[p][k], gq = G[q][k];
                    G[p][k] = c2add(c2scale(gp, c), c2mul(c2scale(sv_ph, -1.0), gq));
                    G[q][k] = c2add(c2mul(c2conj(sv_ph), gp), c2scale(gq, c));
                }
                for (int k = 0; k < n_lay; k++) {
                    C2 gp = G[k][p], gq = G[k][q];
                    G[k][p] = c2add(c2scale(gp, c), c2mul(gq, sv_nc));
                    G[k][q] = c2add(c2mul(gp, sv_ph), c2scale(gq, c));
                }
                G[p][q] = c2(0.0, 0.0);
                G[q][p] = c2(0.0, 0.0);
            }
        }
    }
    for (int i = 0; i < n_lay; i++) sig_out[i] = sqrt(fmax(0.0, G[i][i].re));
    for (int i = 0; i < n_lay; i++) {
        for (int j = i + 1; j < n_lay; j++) {
            if (sig_out[j] > sig_out[i]) {
                double tmp = sig_out[i]; sig_out[i] = sig_out[j]; sig_out[j] = tmp;
            }
        }
    }
}

/* ======================== 内部核心: 带复用 NrLdpc 的单 TB 运行 ======================== */

void nr_pmi_codeword(int rank, int pmi, C2 W[4]) {
    memset(W, 0, sizeof(C2) * 4);
    const double inv_s2 = 0.7071067811865475;
    if (rank <= 1) {
        double ang = 0.5 * PI3 * (double)(pmi & 3);
        W[0] = c2(inv_s2, 0.0);
        W[2] = c2(inv_s2 * cos(ang), inv_s2 * sin(ang));
    } else {
        if ((pmi & 1) == 0) {
            W[0] = c2(inv_s2, 0.0);  W[1] = c2(inv_s2, 0.0);
            W[2] = c2(inv_s2, 0.0);  W[3] = c2(-inv_s2, 0.0);
        } else {
            W[0] = c2(inv_s2, 0.0);  W[1] = c2(inv_s2, 0.0);
            W[2] = c2(0.0, inv_s2);  W[3] = c2(0.0, -inv_s2);
        }
    }
}

/* 3GPP TS 38.214 §5.2.2.2.1 (4-Port Type I Single-Panel N1=2,N2=1,O1=4) &
 * 3GPP TS 36.211 Table 6.3.4.2.3-2 (LTE 4Tx Householder W_n = I - 2 u_n u_n^H / ||u_n||^2)
 * 输出 4x4 row-major 矩阵 W (前 rank 列有效), 严格满足 W^H W = I_rank (酉/列正交归一) */
void nr_pmi_codeword_4tx(int is_lte, int rank, int pmi, C2 W[16]) {
    memset(W, 0, sizeof(C2) * 16);
    if (rank < 1) rank = 1;
    if (rank > 4) rank = 4;
    if (is_lte) {
        /* 精确 TS 36.211 Table 6.3.4.2.3-2 16 组 Householder 生成向量 u_0 .. u_15 */
        const double s2 = 0.7071067811865475;
        static const double u_re[16][4] = {
            { 1,-1,-1,-1}, { 1, 0, 1, 0}, { 1, 1,-1, 1}, { 1, 0, 1, 0},
            { 1,-s2,0, s2},{ 1, s2,0,-s2},{ 1, s2,0,-s2},{ 1,-s2,0, s2},
            { 1,-1, 1, 1}, { 1, 0,-1, 0}, { 1, 1, 1,-1}, { 1, 0,-1, 0},
            { 1,-1,-1, 1}, { 1,-1, 1,-1}, { 1, 1,-1,-1}, { 1, 1, 1, 1}
        };
        static const double u_im[16][4] = {
            { 0, 0, 0, 0}, { 0,-1, 0, 1}, { 0, 0, 0, 0}, { 0, 1, 0,-1},
            { 0,-s2,-1,s2},{ 0,-s2, 1,s2},{ 0, s2,-1,-s2},{ 0, s2, 1,-s2},
            { 0, 0, 0, 0}, { 0,-1, 0,-1}, { 0, 0, 0, 0}, { 0, 1, 0, 1},
            { 0, 0, 0, 0}, { 0, 0, 0, 0}, { 0, 0, 0, 0}, { 0, 0, 0, 0}
        };
        /* 每个码字在不同秩下取出的正交列索引 (遵循 TS 36.211 表 6.3.4.2.3-2) */
        int idx = pmi & 15;
        C2 u[4];
        double norm2 = 0.0;
        for (int i = 0; i < 4; i++) {
            u[i] = c2(u_re[idx][i], u_im[idx][i]);
            norm2 += c2abs2(u[i]);
        }
        double inv_n2 = 2.0 / fmax(1e-9, norm2);
        C2 Hh[16];
        for (int r = 0; r < 4; r++) {
            for (int c = 0; c < 4; c++) {
                C2 uu = c2mul(u[r], c2conj(u[c]));
                Hh[r * 4 + c] = c2(((r == c) ? 1.0 : 0.0) - inv_n2 * uu.re, -inv_n2 * uu.im);
            }
        }
        for (int r = 0; r < 4; r++)
            for (int l = 0; l < rank; l++)
                W[r * 4 + l] = Hh[r * 4 + l];
        return;
    }

    /* 5G NR TS 38.214 §5.2.2.2.1: 4-Port Type I Single-Panel (N1=2, N2=1, O1=4) */
    int l_beam = (pmi >> 2) & 7;   /* DFT 波束索引 l in 0..7 */
    int phi_n  = pmi & 3;          /* 双极化共相位 phi_n in {1, j, -1, -j} */
    double th  = 2.0 * PI3 * (double)l_beam / 8.0;
    double th_o = th + PI3;        /* 与 v_l 严格正交的另一 DFT 波束 v_{l+4} */
    C2 v1  = c2(cos(th), sin(th));
    C2 v1o = c2(cos(th_o), sin(th_o));
    double ph_ang = 0.5 * PI3 * (double)phi_n;
    C2 phi = c2(cos(ph_ang), sin(ph_ang));
    C2 nphi = c2(-phi.re, -phi.im);
    const double s4 = 0.5; /* 1/sqrt(4) -> 每列单位范数, 且任意两列严格正交 -> W^H W = I_rank */

    /* 对齐 chan_cfr_mimo 双极化天线端口排列: t=0,2 为 +45°(pos0,pos1), t=1,3 为 -45°(pos0,pos1) */
    /* 列0: [1, phi, v1, phi*v1]^T / 2 */
    W[0 * 4 + 0] = c2(s4, 0.0);
    W[1 * 4 + 0] = c2scale(phi, s4);
    W[2 * 4 + 0] = c2scale(v1, s4);
    W[3 * 4 + 0] = c2scale(c2mul(phi, v1), s4);
    if (rank >= 2) {
        /* 列1: [1, -phi, v1, -phi*v1]^T / 2 (与列0严格极化正交, 纯LOS下保持满秩Rank-2 + 3dB阵列增益!) */
        W[0 * 4 + 1] = c2(s4, 0.0);
        W[1 * 4 + 1] = c2scale(nphi, s4);
        W[2 * 4 + 1] = c2scale(v1, s4);
        W[3 * 4 + 1] = c2scale(c2mul(nphi, v1), s4);
    }
    if (rank >= 3) {
        /* 列2: [1, phi, v1o, phi*v1o]^T / 2 (与列0/1空间DFT正交) */
        W[0 * 4 + 2] = c2(s4, 0.0);
        W[1 * 4 + 2] = c2scale(phi, s4);
        W[2 * 4 + 2] = c2scale(v1o, s4);
        W[3 * 4 + 2] = c2scale(c2mul(phi, v1o), s4);
    }
    if (rank >= 4) {
        /* 列3: [1, -phi, v1o, -phi*v1o]^T / 2 (4列构成完整 4x4 酉矩阵) */
        W[0 * 4 + 3] = c2(s4, 0.0);
        W[1 * 4 + 3] = c2scale(nphi, s4);
        W[2 * 4 + 3] = c2scale(v1o, s4);
        W[3 * 4 + 3] = c2scale(c2mul(nphi, v1o), s4);
    }
}

/* 在 4-Port 宽带信道上执行 3GPP Type I / LTE Householder 4Tx PMI 搜索 */
int nr_search_pmi_4tx(int is_lte, const float *hI, const float *hQ, int n_sc, int n_rx,
                             int rank, double nvar, float sinr_4_out[4], float *gain_db_out) {
    double snr_ref = 1.0 / fmax(1e-6, nvar);
    int n_cand = is_lte ? 16 : 32;
    int step = (n_sc > 16) ? (n_sc / 16) : 1;
    int cnt = 0;
    double best_score = -1e18;
    int best_p = 0;
    double base_pwr = 0.0;
    double top4_sinr[4] = { -1e9, -1e9, -1e9, -1e9 };
    for (int sc = 0; sc < n_sc; sc += step) {
        for (int r = 0; r < n_rx && r < 4; r++) {
            C2 h0 = c2(hI[(sc * n_rx + r) * 4 + 0], hQ[(sc * n_rx + r) * 4 + 0]);
            base_pwr += c2abs2(h0);
        }
        cnt++;
    }
    if (cnt < 1) cnt = 1;
    base_pwr /= (double)cnt;

    for (int p = 0; p < n_cand; p++) {
        C2 W[16];
        nr_pmi_codeword_4tx(is_lte, rank, p, W);
        double score = 0.0, pwr_r1 = 0.0;
        for (int sc = 0; sc < n_sc; sc += step) {
            /* 计算有效信道 Heff = H * W (n_rx x rank) 并计算 Frobenius / 互信息近似 */
            double f2 = 0.0, col_min = 1e9;
            for (int l = 0; l < rank; l++) {
                double c_p = 0.0;
                for (int r = 0; r < n_rx && r < 4; r++) {
                    C2 acc = c2(0.0, 0.0);
                    for (int t = 0; t < 4; t++) {
                        C2 ht = c2(hI[(sc * n_rx + r) * 4 + t], hQ[(sc * n_rx + r) * 4 + t]);
                        acc = c2add(acc, c2mul(ht, W[t * 4 + l]));
                    }
                    c_p += c2abs2(acc);
                }
                f2 += c_p;
                if (c_p < col_min) col_min = c_p;
            }
            pwr_r1 += f2 / (double)rank;
            score += log2(1.0 + snr_ref * f2 / (double)rank) + 0.35 * log2(1.0 + snr_ref * col_min);
        }
        pwr_r1 /= (double)cnt;
        double sinr_p = 10.0 * log10(fmax(1e-4, pwr_r1 * snr_ref));
        if (p < 4) top4_sinr[p] = sinr_p;
        if (score > best_score) { best_score = score; best_p = p; }
    }
    if (sinr_4_out) {
        for (int i = 0; i < 4; i++) sinr_4_out[i] = (float)top4_sinr[i];
    }
    if (gain_db_out) {
        /* 测算最优码字相比无预编码 Port 0 的等效增益 */
        C2 Wb[16]; nr_pmi_codeword_4tx(is_lte, 1, best_p, Wb);
        double bp = 0.0;
        for (int sc = 0; sc < n_sc; sc += step) {
            for (int r = 0; r < n_rx && r < 4; r++) {
                C2 acc = c2(0.0, 0.0);
                for (int t = 0; t < 4; t++) {
                    C2 ht = c2(hI[(sc * n_rx + r) * 4 + t], hQ[(sc * n_rx + r) * 4 + t]);
                    acc = c2add(acc, c2mul(ht, Wb[t * 4 + 0]));
                }
                bp += c2abs2(acc);
            }
        }
        bp /= (double)cnt;
        *gain_db_out = (base_pwr > 1e-9) ? (float)(10.0 * log10(fmax(1.0, bp / base_pwr))) : 0.0f;
    }
    return best_p;
}

/* 在 2-Port 宽带信道上执行 3GPP Type I PMI 搜索 (返回最优 PMI 与 4 码字等效 SINR) */
int nr_search_pmi(const float *hI, const float *hQ, int n_sc, int n_rx, int n_tx,
                         int rank, double nvar, float sinr_4_out[4], float *gain_db_out) {
    double snr_ref = 1.0 / fmax(1e-6, nvar);
    double pwr_r1[4] = {0, 0, 0, 0};
    double pwr_base = 0.0;
    int step = (n_sc > 24) ? (n_sc / 24) : 1;
    int cnt = 0;
    for (int sc = 0; sc < n_sc; sc += step) {
        for (int p = 0; p < 4; p++) {
            C2 W[4]; nr_pmi_codeword(1, p, W);
            double acc = 0.0;
            for (int r = 0; r < n_rx && r < 2; r++) {
                C2 h0 = c2(hI[(sc * n_rx + r) * n_tx + 0], hQ[(sc * n_rx + r) * n_tx + 0]);
                C2 h1 = (n_tx >= 2) ? c2(hI[(sc * n_rx + r) * n_tx + 1], hQ[(sc * n_rx + r) * n_tx + 1]) : c2(0.0, 0.0);
                C2 hw = c2add(c2mul(h0, W[0]), c2mul(h1, W[2]));
                acc += c2abs2(hw);
            }
            pwr_r1[p] += acc;
        }
        double b_acc = 0.0;
        for (int r = 0; r < n_rx && r < 2; r++) {
            C2 h0 = c2(hI[(sc * n_rx + r) * n_tx + 0], hQ[(sc * n_rx + r) * n_tx + 0]);
            b_acc += c2abs2(h0);
        }
        pwr_base += b_acc;
        cnt++;
    }
    if (cnt < 1) cnt = 1;
    pwr_base /= (double)cnt;
    int best_p = 0;
    double best_v = -1.0;
    for (int p = 0; p < 4; p++) {
        pwr_r1[p] /= (double)cnt;
        if (sinr_4_out) sinr_4_out[p] = (float)(10.0 * log10(fmax(1e-4, pwr_r1[p] * snr_ref)));
        if (pwr_r1[p] > best_v) { best_v = pwr_r1[p]; best_p = p; }
        EM3D_SCALAR("pwr", pwr_r1[p]); EM3D_SCALAR("best_p", best_p);
        EM3D_STEP("pmi.cw", 1, p); /* @step pmi.cw */
    }
    EM3D_SCALAR("best_p", best_p); EM3D_SCALAR("best_v", best_v);
    EM3D_STEP("pmi.best", 1, best_p); /* @step pmi.best */
    if (gain_db_out) {
        double g = (pwr_base > 1e-9) ? (10.0 * log10(fmax(1.0, best_v / pwr_base))) : 0.0;
        *gain_db_out = (float)g;
    }
    if (rank >= 2) {
        /* Rank-2 在 2 个酉码字中选互信息最大者 */
        double cap[2] = {0.0, 0.0};
        for (int p = 0; p < 2; p++) {
            C2 W[4]; nr_pmi_codeword(2, p, W);
            for (int sc = 0; sc < n_sc; sc += step) {
                C2 hw[4];
                for (int r = 0; r < 2; r++) {
                    C2 h0 = c2(hI[(sc * n_rx + r) * n_tx + 0], hQ[(sc * n_rx + r) * n_tx + 0]);
                    C2 h1 = (n_tx >= 2) ? c2(hI[(sc * n_rx + r) * n_tx + 1], hQ[(sc * n_rx + r) * n_tx + 1]) : c2(0.0, 0.0);
                    hw[r * 2 + 0] = c2add(c2mul(h0, W[0]), c2mul(h1, W[2]));
                    hw[r * 2 + 1] = c2add(c2mul(h0, W[1]), c2mul(h1, W[3]));
                }
                double g00 = 1.0 + snr_ref * (c2abs2(hw[0]) + c2abs2(hw[2]));
                double g11 = 1.0 + snr_ref * (c2abs2(hw[1]) + c2abs2(hw[3]));
                C2 g01 = c2scale(c2add(c2mul(c2conj(hw[0]), hw[1]), c2mul(c2conj(hw[2]), hw[3])), snr_ref);
                double det = fmax(1e-9, g00 * g11 - c2abs2(g01));
                cap[p] += log2(det);
            }
        }
        return (cap[1] > cap[0]) ? 1 : 0;
    }
    return best_p;
}


/* ======================== 3GPP TS 36.212 §5.1.3.1: 4G LTE PDCCH 咬尾卷积码 (TBCC) + 64状态环绕维特比 ======================== */
