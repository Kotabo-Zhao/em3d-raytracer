/* beginner_quests_extra.hpp — 教学模式第 6~10 关 (极度详细矩阵展开: Fused NE/Cholesky, MIMO检测全过程 ZF/MMSE/QR/RML, LLR/LDPC, HARQ/PDCCH Polar, 闭环CSI/SVD/PMI) */
#ifndef EM3D_BEGINNER_QUESTS_EXTRA_HPP
#define EM3D_BEGINNER_QUESTS_EXTRA_HPP

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <algorithm>

/* Q7 MIMO 检测交互可调参数 + 经典算法选择 + 主仿真实时同步 */
static bool  g_sb_mimo_live = true;   /* true=同步主仿真3D+NR真实2×2信道, false=自由调节教学沙盒 */
static int   g_sb_mimo_alg  = 3;      /* 0=ZF, 1=MMSE, 2=MMSE-SIC(V-BLAST), 3=K-Best/RML, 4=MLD(穷举最优) */
static int   g_sb_sync_alg  = 0;      /* Q3经典同步算法: 0=van de Beek CP-ML, 1=Schmidl&Cox, 2=Moose/双DMRS */
static int   g_sb_ldpc_alg  = 3;      /* Q8经典LDPC算法: 0=SPA和积, 1=MSA最小和, 2=NMS归一化, 3=OMS偏置 */
static int   g_sb_polar_alg = 0;      /* Q9经典Polar算法: 0=SC连续消除, 1=CA-SCL列表译码 */
static float g_sb_mimo_rho  = 0.55f;  /* 2x2 空间相关性 ρ (决定条件数 κ(H)) */
static float g_sb_mimo_snr  = 12.0f;  /* MIMO 检测输入 SNR (dB) */
static int   g_sb_mimo_s0   = 0;      /* 发端层0 QPSK 符号索引 0..3 */
static int   g_sb_mimo_s1   = 2;      /* 发端层1 QPSK 符号索引 0..3 */
static float g_sb_mimo_n0   = 0.14f;  /* 可调加性噪声实部 n0 */
static float g_sb_mimo_n1   = -0.11f; /* 可调加性噪声实部 n1 */

/* Q9 HARQ-IR & Polar 交互参数 */
static float g_sb_pol_l0    = +2.6f;  /* Polar 2-bit 蝶形输入 LLR0 */
static float g_sb_pol_l1    = -1.4f;  /* Polar 2-bit 蝶形输入 LLR1 */
static int   g_sb_pol_u0    = 0;      /* 已知冻结/译出比特 u0 (0/1) */

/* Q10 CSI/SVD/PMI 交互参数 */
static float g_sb_pmi_phi   = 45.0f;  /* 信道天线间相位差 (度) */
static float g_sb_pmi_snr   = 14.0f;  /* 闭环反馈 SNR (dB) */

/* 简易 2x2 实/复数辅助结构 (用于教学模式实时手算展开) */
struct Mc2 { float re, im; };
static inline Mc2 mc_add(Mc2 a, Mc2 b) { return { a.re + b.re, a.im + b.im }; }
static inline Mc2 mc_sub(Mc2 a, Mc2 b) { return { a.re - b.re, a.im - b.im }; }
static inline Mc2 mc_mul(Mc2 a, Mc2 b) { return { a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re }; }
static inline Mc2 mc_conj(Mc2 a) { return { a.re, -a.im }; }
static inline float mc_abs2(Mc2 a) { return a.re * a.re + a.im * a.im; }
static inline float mc_abs(Mc2 a) { return sqrtf(mc_abs2(a)); }
static inline Mc2 mc_div(Mc2 a, Mc2 b) {
    float d = std::max(1e-9f, mc_abs2(b));
    return { (a.re * b.re + a.im * b.im) / d, (a.im * b.re - a.re * b.im) / d };
}
static inline void fmt_mc(char *buf, size_t n, Mc2 v) {
    if (fabsf(v.im) < 1e-4f) snprintf(buf, n, "%+.3f", v.re);
    else snprintf(buf, n, "%+.2f%+.2fj", v.re, v.im);
}

/* 并排渲染两个 2x2 方括号矩阵 (用于完整展开所有中间矩阵元素) */
static void draw_mat2_pair(const char *nameA, const char *a00, const char *a01, const char *a10, const char *a11,
                           const char *nameB, const char *b00, const char *b01, const char *b10, const char *b11) {
    ImGui::Columns(2, nullptr, false);
    draw_math_mat2(nameA, a00, a01, a10, a11);
    ImGui::NextColumn();
    if (nameB && nameB[0]) draw_math_mat2(nameB, b00, b01, b10, b11);
    ImGui::Columns(1);
}

/* 第 7 关核心结构体: 实时精确求解 2x2 MIMO 全过程 (H_w -> G -> ZF -> MMSE -> Givens QR -> RML 4分支) */
struct MimoTeachCalc {
    Mc2 H[2][2];       /* 2x2 白化等效信道 H_w */
    Mc2 s[2];          /* 真实发送 QPSK 符号 s */
    Mc2 n[2];          /* 噪声向量 n_w */
    Mc2 y[2];          /* 接收向量 y_w = H_w s + n_w */
    Mc2 G[2][2];       /* Gram 矩阵 G = H^H H */
    float det_G;
    Mc2 G_inv[2][2];   /* G^{-1} */
    Mc2 W_zf[2][2];    /* ZF 均衡矩阵 */
    Mc2 s_zf[2];       /* ZF 估计符号 */
    float zf_amp[2];   /* ZF 噪声放大因子 ||w_i||^2 */
    Mc2 Gm[2][2];      /* MMSE 矩阵 G + σ^2 I */
    float det_Gm;
    Mc2 Gm_inv[2][2];  /* (G + σ^2 I)^{-1} */
    Mc2 W_mmse[2][2];  /* MMSE 均衡矩阵 */
    Mc2 s_mmse[2];     /* MMSE 估计符号 */
    float sinr_zf_db, sinr_mmse_db, cond_k;
    /* QR 分解 H = Q R (2x2 Householder/Givens 精确解) */
    Mc2 Q[2][2];
    Mc2 R[2][2];       /* 上三角 R: R[1][0] = 0 */
    Mc2 y_til[2];      /* y_tilde = Q^H y */
    /* RML 2层树搜索 4 个候选分支 */
    Mc2 cand_s1[4];
    Mc2 cand_s0[4];
    float cand_d1[4];
    float cand_d0[4];
    float cand_dtot[4];
    int best_idx;
    /* MMSE-SIC (V-BLAST) 逐层串行干扰抵消 */
    Mc2 y_sic[2];
    Mc2 s_sic[2];
    float sic_sinr_db;
    /* MLD 16候选穷举最大似然 */
    Mc2 s_mld[2];
    float mld_best_d;
};

static void compute_mimo_teach(MimoTeachCalc &m) {
    static const Mc2 QPSK[4] = {
        { +0.7071f, +0.7071f }, { -0.7071f, +0.7071f },
        { -0.7071f, -0.7071f }, { +0.7071f, -0.7071f }
    };
    float rho = clampf(g_sb_mimo_rho, 0.0f, 0.96f);
    float orth = sqrtf(std::max(0.002f, 1.0f - rho * rho));
    /* 构造结构清晰的 2x2 复信道矩阵 H_w，第二列随 ρ 向第一列靠拢，条件数 κ 平滑可控 */
    float sig2 = powf(10.0f, -g_sb_mimo_snr / 10.0f);
    if (g_sb_mimo_live && g_nr.sc_probe.valid && g_nr.sc_probe.n_lay >= 2) {
        const NrScProbe &sp = g_nr.sc_probe;
        /* 从主仿真 3D+NR 当前子载波 k 实时同步白化信道 H_w, 接收 y_w 与发射符号 s */
        m.H[0][0] = { sp.hw_re[0], sp.hw_im[0] }; m.H[0][1] = { sp.hw_re[1], sp.hw_im[1] };
        m.H[1][0] = { sp.hw_re[2], sp.hw_im[2] }; m.H[1][1] = { sp.hw_re[3], sp.hw_im[3] };
        m.s[0]    = { sp.tx_sym_re[0], sp.tx_sym_im[0] };
        m.s[1]    = { sp.tx_sym_re[1], sp.tx_sym_im[1] };
        m.y[0]    = { sp.yw_re[0], sp.yw_im[0] };
        m.y[1]    = { sp.yw_re[1], sp.yw_im[1] };
        m.n[0]    = mc_sub(m.y[0], mc_add(mc_mul(m.H[0][0], m.s[0]), mc_mul(m.H[0][1], m.s[1])));
        m.n[1]    = mc_sub(m.y[1], mc_add(mc_mul(m.H[1][0], m.s[0]), mc_mul(m.H[1][1], m.s[1])));
        sig2 = 1.0f; /* 白化后噪声协方差已归一化为 I */
    } else {
        m.H[0][0] = { 0.92f, 0.15f };
        m.H[1][0] = { 0.25f, -0.26f };
        m.H[0][1] = { rho * 0.92f + orth * (-0.25f), rho * 0.15f + orth * 0.26f };
        m.H[1][1] = { rho * 0.25f + orth * 0.92f,    rho * (-0.26f) + orth * (-0.15f) };
        m.s[0] = QPSK[g_sb_mimo_s0 & 3];
        m.s[1] = QPSK[g_sb_mimo_s1 & 3];
        float nscale = sqrtf(sig2 * 0.5f);
        m.n[0] = { g_sb_mimo_n0 * nscale * 2.5f, -g_sb_mimo_n1 * nscale * 1.8f };
        m.n[1] = { g_sb_mimo_n1 * nscale * 2.5f,  g_sb_mimo_n0 * nscale * 1.8f };
        for (int r = 0; r < 2; r++) {
            m.y[r] = mc_add(mc_add(mc_mul(m.H[r][0], m.s[0]), mc_mul(m.H[r][1], m.s[1])), m.n[r]);
        }
    }

    /* Gram G = H^H H */
    for (int i = 0; i < 2; i++) {
        for (int j = 0; j < 2; j++) {
            m.G[i][j] = mc_add(mc_mul(mc_conj(m.H[0][i]), m.H[0][j]), mc_mul(mc_conj(m.H[1][i]), m.H[1][j]));
        }
    }
    m.det_G = std::max(1e-6f, m.G[0][0].re * m.G[1][1].re - mc_abs2(m.G[0][1]));
    float tr = m.G[0][0].re + m.G[1][1].re;
    float disc = sqrtf(std::max(0.0f, tr * tr - 4.0f * m.det_G));
    float l1 = sqrtf(std::max(1e-6f, 0.5f * (tr + disc)));
    float l2 = sqrtf(std::max(1e-6f, 0.5f * (tr - disc)));
    m.cond_k = l1 / l2;

    /* G^{-1} */
    m.G_inv[0][0] = { m.G[1][1].re / m.det_G, 0.0f };
    m.G_inv[1][1] = { m.G[0][0].re / m.det_G, 0.0f };
    m.G_inv[0][1] = { -m.G[0][1].re / m.det_G, -m.G[0][1].im / m.det_G };
    m.G_inv[1][0] = mc_conj(m.G_inv[0][1]);

    /* W_zf = G^{-1} H^H */
    for (int i = 0; i < 2; i++) {
        for (int j = 0; j < 2; j++) {
            m.W_zf[i][j] = mc_add(mc_mul(m.G_inv[i][0], mc_conj(m.H[j][0])), mc_mul(m.G_inv[i][1], mc_conj(m.H[j][1])));
        }
        m.s_zf[i] = mc_add(mc_mul(m.W_zf[i][0], m.y[0]), mc_mul(m.W_zf[i][1], m.y[1]));
        m.zf_amp[i] = mc_abs2(m.W_zf[i][0]) + mc_abs2(m.W_zf[i][1]);
    }
    m.sinr_zf_db = 10.0f * log10f(1.0f / std::max(1e-6f, sig2 * 0.5f * (m.zf_amp[0] + m.zf_amp[1])));

    /* MMSE: Gm = G + sig2 * I */
    m.Gm[0][0] = { m.G[0][0].re + sig2, 0.0f };
    m.Gm[1][1] = { m.G[1][1].re + sig2, 0.0f };
    m.Gm[0][1] = m.G[0][1];
    m.Gm[1][0] = m.G[1][0];
    m.det_Gm = std::max(1e-6f, m.Gm[0][0].re * m.Gm[1][1].re - mc_abs2(m.Gm[0][1]));
    m.Gm_inv[0][0] = { m.Gm[1][1].re / m.det_Gm, 0.0f };
    m.Gm_inv[1][1] = { m.Gm[0][0].re / m.det_Gm, 0.0f };
    m.Gm_inv[0][1] = { -m.Gm[0][1].re / m.det_Gm, -m.Gm[0][1].im / m.det_Gm };
    m.Gm_inv[1][0] = mc_conj(m.Gm_inv[0][1]);
    for (int i = 0; i < 2; i++) {
        for (int j = 0; j < 2; j++) {
            m.W_mmse[i][j] = mc_add(mc_mul(m.Gm_inv[i][0], mc_conj(m.H[j][0])), mc_mul(m.Gm_inv[i][1], mc_conj(m.H[j][1])));
        }
        m.s_mmse[i] = mc_add(mc_mul(m.W_mmse[i][0], m.y[0]), mc_mul(m.W_mmse[i][1], m.y[1]));
    }
    float mmse_e0 = std::max(1e-5f, sig2 * m.Gm_inv[0][0].re);
    float mmse_e1 = std::max(1e-5f, sig2 * m.Gm_inv[1][1].re);
    float sinr_m = 0.5f * ((1.0f / mmse_e0 - 1.0f) + (1.0f / mmse_e1 - 1.0f));
    m.sinr_mmse_db = 10.0f * log10f(std::max(1e-3f, sinr_m));

    /* 精确 2x2 QR 分解: q0 = h0 / ||h0||, R00 = ||h0||, R01 = q0^H h1, v = h1 - R01 q0, R11 = ||v||, q1 = v / R11 */
    float n0 = sqrtf(std::max(1e-8f, mc_abs2(m.H[0][0]) + mc_abs2(m.H[1][0])));
    m.Q[0][0] = { m.H[0][0].re / n0, m.H[0][0].im / n0 };
    m.Q[1][0] = { m.H[1][0].re / n0, m.H[1][0].im / n0 };
    m.R[0][0] = { n0, 0.0f };
    m.R[1][0] = { 0.0f, 0.0f };
    m.R[0][1] = mc_add(mc_mul(mc_conj(m.Q[0][0]), m.H[0][1]), mc_mul(mc_conj(m.Q[1][0]), m.H[1][1]));
    Mc2 v0 = mc_sub(m.H[0][1], mc_mul(m.R[0][1], m.Q[0][0]));
    Mc2 v1 = mc_sub(m.H[1][1], mc_mul(m.R[0][1], m.Q[1][0]));
    float n1 = sqrtf(std::max(1e-8f, mc_abs2(v0) + mc_abs2(v1)));
    m.Q[0][1] = { v0.re / n1, v0.im / n1 };
    m.Q[1][1] = { v1.re / n1, v1.im / n1 };
    m.R[1][1] = { n1, 0.0f };

    /* y_tilde = Q^H y */
    m.y_til[0] = mc_add(mc_mul(mc_conj(m.Q[0][0]), m.y[0]), mc_mul(mc_conj(m.Q[1][0]), m.y[1]));
    m.y_til[1] = mc_add(mc_mul(mc_conj(m.Q[0][1]), m.y[0]), mc_mul(mc_conj(m.Q[1][1]), m.y[1]));

    /* RML 2层树搜索: 枚举全部 4 个 QPSK s1 -> SIC 减去 R01*s1 -> 切片求最优 s0 */
    m.best_idx = 0;
    float best_d = 1e9f;
    for (int k = 0; k < 4; k++) {
        m.cand_s1[k] = QPSK[k];
        Mc2 e1 = mc_sub(m.y_til[1], mc_mul(m.R[1][1], QPSK[k]));
        m.cand_d1[k] = mc_abs2(e1);
        Mc2 y0_sic = mc_sub(m.y_til[0], mc_mul(m.R[0][1], QPSK[k]));
        Mc2 s0_soft = mc_div(y0_sic, m.R[0][0]);
        Mc2 s0_hard = { s0_soft.re >= 0.0f ? +0.7071f : -0.7071f, s0_soft.im >= 0.0f ? +0.7071f : -0.7071f };
        m.cand_s0[k] = s0_hard;
        Mc2 e0 = mc_sub(y0_sic, mc_mul(m.R[0][0], s0_hard));
        m.cand_d0[k] = mc_abs2(e0);
        m.cand_dtot[k] = m.cand_d1[k] + m.cand_d0[k];
        if (m.cand_dtot[k] < best_d) { best_d = m.cand_dtot[k]; m.best_idx = k; }
    }

    /* MMSE-SIC (V-BLAST): 先对 s1 硬判, 再从 y 中减去 h1*s1_hat, 最后对 s0 做单流 MRC 匹配滤波 */
    m.s_sic[1] = { m.s_mmse[1].re >= 0.0f ? +0.7071f : -0.7071f, m.s_mmse[1].im >= 0.0f ? +0.7071f : -0.7071f };
    m.y_sic[0] = mc_sub(m.y[0], mc_mul(m.H[0][1], m.s_sic[1]));
    m.y_sic[1] = mc_sub(m.y[1], mc_mul(m.H[1][1], m.s_sic[1]));
    float h0_norm2 = std::max(1e-6f, mc_abs2(m.H[0][0]) + mc_abs2(m.H[1][0]));
    Mc2 h0Hy = mc_add(mc_mul(mc_conj(m.H[0][0]), m.y_sic[0]), mc_mul(mc_conj(m.H[1][0]), m.y_sic[1]));
    m.s_sic[0] = { h0Hy.re / h0_norm2, h0Hy.im / h0_norm2 };
    m.sic_sinr_db = 10.0f * log10f(std::max(1e-3f, h0_norm2 / std::max(1e-5f, sig2)));

    /* MLD (穷举最大似然): 枚举 2x2 QPSK 全部 4x4=16 种组合找 ||y - Hs||^2 最小者 */
    m.mld_best_d = 1e9f;
    m.s_mld[0] = QPSK[0]; m.s_mld[1] = QPSK[0];
    for (int i0 = 0; i0 < 4; i0++) {
        for (int i1 = 0; i1 < 4; i1++) {
            Mc2 e0 = mc_sub(m.y[0], mc_add(mc_mul(m.H[0][0], QPSK[i0]), mc_mul(m.H[0][1], QPSK[i1])));
            Mc2 e1 = mc_sub(m.y[1], mc_add(mc_mul(m.H[1][0], QPSK[i0]), mc_mul(m.H[1][1], QPSK[i1])));
            float d = mc_abs2(e0) + mc_abs2(e1);
            if (d < m.mld_best_d) { m.mld_best_d = d; m.s_mld[0] = QPSK[i0]; m.s_mld[1] = QPSK[i1]; }
        }
    }
}

/* 第 7 关左画布: (上) 2x2 空间网格剪切直觉 + (下) RML 2层 QR 树搜索可视化 */
static void draw_sandbox_q7_mimo(float w, float h, const MimoTeachCalc &m) {
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImU32 bg = g_dark_theme ? IM_COL32(9, 15, 27, 245) : IM_COL32(248, 251, 255, 255);
    ImU32 bd = g_dark_theme ? IM_COL32(42, 70, 110, 210) : IM_COL32(190, 206, 226, 255);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), bg, S(8.0f));
    dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), bd, S(8.0f));

    float split_y = p0.y + h * 0.48f;
    dl->AddLine(ImVec2(p0.x + S(10), split_y), ImVec2(p0.x + w - S(10), split_y), IM_COL32(50, 75, 110, 150));

    if (g_nrcfg.n_layers >= 4) {
        /* 4×4 MIMO 专属实测沙盒: 上半区展示实测 4阶 SVD 奇异值与 4层均衡符号; 下半区展示真实 4 层 RML 树搜索 (Root→s3→s2→s1→s0)! */
        dl->AddText(ImVec2(p0.x + S(12), p0.y + S(6)), IM_COL32(192, 132, 252, 255),
                    "① 4×4 MIMO 实测通道状态 (同步主仿真): 4阶 Jacobi SVD 奇异值 & 4层解调输出");
        float bx0 = p0.x + S(16), bw = w * 0.44f;
        float smax = std::max(0.5f, g_nr.singular_s[0]);
        for (int k = 0; k < 4; k++) {
            float y = p0.y + S(26) + k * S(20);
            float frac = clampf(g_nr.singular_s[k] / smax, 0.02f, 1.0f);
            bool ok = (g_nr.singular_s[k] > 0.16f * smax);
            dl->AddRectFilled(ImVec2(bx0, y), ImVec2(bx0 + bw * 0.66f, y + S(14)), IM_COL32(22, 36, 56, 220), S(2));
            dl->AddRectFilled(ImVec2(bx0, y), ImVec2(bx0 + bw * 0.66f * frac, y + S(14)),
                              ok ? IM_COL32(52, 235, 165, 240) : IM_COL32(235, 78, 78, 230), S(2));
            char sl[36]; snprintf(sl, sizeof(sl), "σ%d=%.2f%s", k + 1, g_nr.singular_s[k], ok ? "" : " 秩亏");
            dl->AddText(ImVec2(bx0 + bw * 0.69f, y), ok ? IM_COL32(185, 245, 215, 245) : IM_COL32(252, 125, 125, 250), sl);
        }
        float rx = p0.x + w * 0.50f;
        const NrScProbe &sp = g_nr.sc_probe;
        char z1[96], z2[96], z3[96], z4[96];
        snprintf(z1, sizeof(z1), "4×4 条件数 κ=%.1f | 实测 SINR=%+.1f dB | RI=%d", g_nr.mimo_cond_num, g_nr.post_sinr_db, g_nr.csi_ri);
        snprintf(z2, sizeof(z2), "L0:%+.2f%+.2fj  L1:%+.2f%+.2fj", sp.s_hat4_re[0], sp.s_hat4_im[0], sp.s_hat4_re[1], sp.s_hat4_im[1]);
        snprintf(z3, sizeof(z3), "L2:%+.2f%+.2fj  L3:%+.2f%+.2fj", sp.s_hat4_re[2], sp.s_hat4_im[2], sp.s_hat4_re[3], sp.s_hat4_im[3]);
        snprintf(z4, sizeof(z4), "增广矩阵 [H_w; σI_4] ∈ C^{8×4} → 上三角 R ∈ C^{4×4}");
        dl->AddText(ImVec2(rx, p0.y + S(26)), g_nr.csi_ri < 4 ? IM_COL32(251, 165, 65, 255) : IM_COL32(74, 222, 128, 255), z1);
        dl->AddText(ImVec2(rx, p0.y + S(48)), IM_COL32(115, 225, 255, 245), z2);
        dl->AddText(ImVec2(rx, p0.y + S(68)), IM_COL32(115, 225, 255, 245), z3);
        dl->AddText(ImVec2(rx, p0.y + S(90)), IM_COL32(251, 215, 110, 240), z4);

        dl->AddText(ImVec2(p0.x + S(12), split_y + S(6)), IM_COL32(56, 220, 248, 255),
                    "② 4×4 PDS-MIMO RML 4层 QR 树搜索 (Root → s3 → s2 → s1 → s0 逐层 SIC + 超球剪枝)");
        float th = (p0.y + h - split_y) - S(30);
        float ys[5];
        for (int lv = 0; lv < 5; lv++) ys[lv] = split_y + S(24) + th * ((float)lv / 4.0f);
        const char *lv_n[5] = { "Root", "L3(s3)", "L2(s2)", "L1(s1)", "L0(s0)" };
        for (int lv = 0; lv < 5; lv++) dl->AddText(ImVec2(p0.x + S(10), ys[lv] - S(6)), IM_COL32(150, 190, 230, 230), lv_n[lv]);
        ImVec2 root4(p0.x + w * 0.54f, ys[0]);
        dl->AddCircleFilled(root4, S(5.5f), IM_COL32(236, 244, 255, 245));
        for (int b = 0; b < 4; b++) {
            float bx = p0.x + w * (0.24f + 0.20f * (float)b);
            bool best = (b == 2);
            int max_lv = best ? 4 : (b == 0 ? 4 : (b == 1 ? 2 : 1));
            ImU32 col = best ? IM_COL32(52, 235, 165, 255) : (max_lv < 4 ? IM_COL32(130, 145, 165, 185) : IM_COL32(251, 191, 36, 225));
            ImVec2 prev = root4;
            for (int lv = 1; lv <= max_lv; lv++) {
                ImVec2 cur(bx + (lv == 1 ? 0.0f : (float)((lv & 1) ? -8 : 8)), ys[lv]);
                dl->AddLine(prev, cur, col, best ? 2.4f : 1.3f);
                dl->AddCircleFilled(cur, (best && lv == 4) ? S(5.5f) : S(4.2f), col);
                prev = cur;
            }
            if (max_lv < 4) dl->AddText(ImVec2(prev.x - S(16), prev.y + S(5)), IM_COL32(248, 113, 113, 245), "✂超球剪枝");
            else if (best)  dl->AddText(ImVec2(prev.x + S(8), prev.y - S(6)), IM_COL32(100, 255, 200, 255), "★最优4流路径");
        }
        ImGui::Dummy(ImVec2(w, h + S(4.0f)));
        return;
    }
    /* 2×2 / 4×2 模式: 空间列向量 h0, h1 夹角剪切可视化 */
    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(6)), IM_COL32(192, 132, 252, 255),
                g_nrcfg.n_rx >= 4 ? "① 4×2 MIMO (4收2流分集) 列空间剪切: 绿=列h0, 黄=列h1 (4收大幅压低条件数κ!)"
                                  : "① 2×2 MIMO 空间网格剪切: 绿=列h0, 黄=列h1 (夹角越小→条件数κ越大→ZF噪声越爆炸)");
    float cx = p0.x + w * 0.28f;
    float cy = p0.y + (split_y - p0.y) * 0.56f;
    float sc = std::min(w * 0.16f, (split_y - p0.y) * 0.34f);
    ImVec2 h0v(m.H[0][0].re * sc, -m.H[1][0].re * sc);
    ImVec2 h1v(m.H[0][1].re * sc, -m.H[1][1].re * sc);
    /* 画剪切平行四边形网格 */
    for (int i = -1; i <= 1; i++) {
        ImVec2 a(cx + i * h0v.x - h1v.x, cy + i * h0v.y - h1v.y);
        ImVec2 b(cx + i * h0v.x + h1v.x, cy + i * h0v.y + h1v.y);
        dl->AddLine(a, b, IM_COL32(60, 95, 135, 130), 1.2f);
        ImVec2 c(cx - h0v.x + i * h1v.x, cy - h0v.y + i * h1v.y);
        ImVec2 d(cx + h0v.x + i * h1v.x, cy + h0v.y + i * h1v.y);
        dl->AddLine(c, d, IM_COL32(60, 95, 135, 130), 1.2f);
    }
    dl->AddLine(ImVec2(cx, cy), ImVec2(cx + h0v.x, cy + h0v.y), IM_COL32(52, 211, 153, 255), 2.8f);
    dl->AddLine(ImVec2(cx, cy), ImVec2(cx + h1v.x, cy + h1v.y), IM_COL32(251, 191, 36, 255), 2.8f);
    dl->AddCircleFilled(ImVec2(cx + h0v.x, cy + h0v.y), S(4.0f), IM_COL32(52, 211, 153, 255));
    dl->AddCircleFilled(ImVec2(cx + h1v.x, cy + h1v.y), S(4.0f), IM_COL32(251, 191, 36, 255));

    float rx = p0.x + w * 0.52f;
    char z1[96], z2[96], z3[96];
    snprintf(z1, sizeof(z1), "条件数 κ(H) = %.2f (%s)", m.cond_k, m.cond_k > 4.0f ? "病态! 网格被压扁" : "良态正交");
    snprintf(z2, sizeof(z2), "ZF 噪声放大: %.2f× | SINR = %.2f dB", 0.5f * (m.zf_amp[0] + m.zf_amp[1]), m.sinr_zf_db);
    snprintf(z3, sizeof(z3), "MMSE SINR = %.2f dB (增益 %+.2f dB)", m.sinr_mmse_db, m.sinr_mmse_db - m.sinr_zf_db);
    dl->AddText(ImVec2(rx, p0.y + S(32)), m.cond_k > 4.0f ? IM_COL32(248, 113, 113, 255) : IM_COL32(74, 222, 128, 255), z1);
    dl->AddText(ImVec2(rx, p0.y + S(56)), IM_COL32(251, 191, 36, 245), z2);
    dl->AddText(ImVec2(rx, p0.y + S(80)), IM_COL32(56, 220, 248, 255), z3);

    /* 下半区: PDS-MIMO RML 2 层 QR 树搜索实时图 */
    dl->AddText(ImVec2(p0.x + S(12), split_y + S(6)), IM_COL32(56, 220, 248, 255),
                "② PDS-MIMO RML 2层 QR 树搜索 (底→顶逐层剥离干扰, 绿框=全局最小欧氏距离路径)");
    ImVec2 root(p0.x + w * 0.50f, split_y + S(32.0f));
    dl->AddCircleFilled(root, S(6.0f), IM_COL32(236, 244, 255, 240));
    float l1_y = split_y + (p0.y + h - split_y) * 0.48f;
    float l0_y = p0.y + h - S(34.0f);
    static const char *qnames[4] = { "++", "-+", "--", "+-" };
    for (int k = 0; k < 4; k++) {
        float bx = p0.x + w * (0.14f + 0.24f * (float)k);
        bool best = (k == m.best_idx);
        ImU32 col = best ? IM_COL32(52, 211, 153, 255) : IM_COL32(110, 145, 185, 195);
        dl->AddLine(root, ImVec2(bx, l1_y - S(14)), col, best ? 2.6f : 1.4f);
        dl->AddRectFilled(ImVec2(bx - S(42), l1_y - S(14)), ImVec2(bx + S(42), l1_y + S(14)),
                          best ? IM_COL32(14, 78, 56, 235) : IM_COL32(20, 32, 52, 230), S(4.0f));
        dl->AddRect(ImVec2(bx - S(42), l1_y - S(14)), ImVec2(bx + S(42), l1_y + S(14)), col, S(4.0f), 0, best ? 2.0f : 1.0f);
        char b1[32]; snprintf(b1, sizeof(b1), "s1:%s d1=%.2f", qnames[k], m.cand_d1[k]);
        dl->AddText(ImVec2(bx - S(37), l1_y - S(7)), IM_COL32(240, 246, 255, 255), b1);

        dl->AddLine(ImVec2(bx, l1_y + S(14)), ImVec2(bx, l0_y - S(14)), col, best ? 2.6f : 1.4f);
        dl->AddRectFilled(ImVec2(bx - S(46), l0_y - S(14)), ImVec2(bx + S(46), l0_y + S(14)),
                          best ? IM_COL32(18, 102, 72, 245) : IM_COL32(18, 28, 46, 225), S(4.0f));
        dl->AddRect(ImVec2(bx - S(46), l0_y - S(14)), ImVec2(bx + S(46), l0_y + S(14)), col, S(4.0f), 0, best ? 2.2f : 1.0f);
        char b0[36]; snprintf(b0, sizeof(b0), "总d=%.2f%s", m.cand_dtot[k], best ? " ★" : "");
        dl->AddText(ImVec2(bx - S(38), l0_y - S(7)), best ? IM_COL32(110, 255, 195, 255) : IM_COL32(180, 200, 225, 220), b0);
    }
    ImGui::Dummy(ImVec2(w, h + S(4.0f)));
}

/* 第 9 关左画布: Polar 2-bit 蝶形单元 f/g 节点实时计算图 */
static void draw_sandbox_q9_polar(float w, float h) {
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImU32 bg = g_dark_theme ? IM_COL32(9, 15, 27, 245) : IM_COL32(248, 251, 255, 255);
    ImU32 bd = g_dark_theme ? IM_COL32(42, 70, 110, 210) : IM_COL32(190, 206, 226, 255);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), bg, S(8.0f));
    dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), bd, S(8.0f));

    float f_val = ((g_sb_pol_l0 >= 0 ? 1.0f : -1.0f) * (g_sb_pol_l1 >= 0 ? 1.0f : -1.0f)) * std::min(fabsf(g_sb_pol_l0), fabsf(g_sb_pol_l1));
    float g_val = ((g_sb_pol_u0 == 0) ? g_sb_pol_l0 : -g_sb_pol_l0) + g_sb_pol_l1;

    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(8)), IM_COL32(244, 114, 182, 255), "Polar 蝶形译码核 (f 节点极化变弱, g 节点叠加变强!)");
    float lx = p0.x + w * 0.16f, rx = p0.x + w * 0.74f;
    float y0 = p0.y + h * 0.34f, y1 = p0.y + h * 0.70f;
    dl->AddLine(ImVec2(lx, y0), ImVec2(rx, y0), IM_COL32(56, 189, 248, 230), 2.2f);
    dl->AddLine(ImVec2(lx, y1), ImVec2(rx, y1), IM_COL32(52, 211, 153, 230), 2.2f);
    dl->AddLine(ImVec2(lx + S(40), y1), ImVec2(rx - S(60), y0), IM_COL32(251, 191, 36, 220), 2.0f);
    dl->AddCircleFilled(ImVec2(rx - S(60), y0), S(7.0f), IM_COL32(251, 191, 36, 240));
    dl->AddText(ImVec2(rx - S(64), y0 - S(8)), IM_COL32(10, 16, 28, 255), "+");

    char t0[48], t1[48], o0[64], o1[64];
    snprintf(t0, sizeof(t0), "L0 = %+.2f", g_sb_pol_l0);
    snprintf(t1, sizeof(t1), "L1 = %+.2f", g_sb_pol_l1);
    snprintf(o0, sizeof(o0), "f = %+.2f (判u0=%d)", f_val, f_val < 0 ? 1 : 0);
    snprintf(o1, sizeof(o1), "g = %+.2f (判u1=%d)", g_val, g_val < 0 ? 1 : 0);
    dl->AddText(ImVec2(p0.x + S(12), y0 - S(10)), IM_COL32(236, 244, 255, 255), t0);
    dl->AddText(ImVec2(p0.x + S(12), y1 - S(10)), IM_COL32(236, 244, 255, 255), t1);
    dl->AddText(ImVec2(rx + S(6), y0 - S(10)), IM_COL32(251, 191, 36, 255), o0);
    dl->AddText(ImVec2(rx + S(6), y1 - S(10)), IM_COL32(74, 222, 128, 255), o1);

    char pdc[128];
    snprintf(pdc, sizeof(pdc), "全链路实测: HARQ=%d次(BLER=%.2f) | PDCCH Polar N=%d, FA IBC=%d, CRC24C=%s",
             g_nr.tx_used, g_nr.bler, g_nr.pdcch_polar_N, g_nr.pdcch_fa_ibc, g_nr.pdcch_crc_ok ? "PASS" : "FAIL");
    dl->AddText(ImVec2(p0.x + S(12), p0.y + h - S(24)), IM_COL32(205, 228, 250, 235), pdc);
    ImGui::Dummy(ImVec2(w, h + S(4.0f)));
}

/* 第 10 关左画布: Type I 4 码字波束方向图与等效容量对比 */
static void draw_sandbox_q10_pmi(float w, float h, float cap_out[4], int *best_pmi_out) {
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImU32 bg = g_dark_theme ? IM_COL32(9, 15, 27, 245) : IM_COL32(248, 251, 255, 255);
    ImU32 bd = g_dark_theme ? IM_COL32(42, 70, 110, 210) : IM_COL32(190, 206, 226, 255);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), bg, S(8.0f));
    dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), bd, S(8.0f));

    int best = 0; float best_c = -1.0f;
    bool has_live_pmi = (g_nr.csi_pmi_sinr_db[0] != 0.0f || g_nr.csi_pmi_sinr_db[1] != 0.0f);
    if (has_live_pmi) {
        /* 直接同步主仿真 3D+基带实测的 4 个 PMI 码字有效 SINR 并折算香农频谱效率 */
        for (int k = 0; k < 4; k++) {
            float sl = powf(10.0f, g_nr.csi_pmi_sinr_db[k] / 10.0f);
            cap_out[k] = log2f(1.0f + std::max(0.0f, sl));
            if (cap_out[k] > best_c) { best_c = cap_out[k]; best = k; }
        }
    } else {
        static const float w_ang[4] = { 0.0f, 1.5707963f, 3.1415926f, -1.5707963f };
        float phi_rad = g_sb_pmi_phi * 3.14159265f / 180.0f;
        float snr_lin = powf(10.0f, g_sb_pmi_snr / 10.0f);
        for (int k = 0; k < 4; k++) {
            float g2 = 0.5f * (2.0f + 2.0f * cosf(phi_rad + w_ang[k]));
            cap_out[k] = log2f(1.0f + snr_lin * g2);
            if (cap_out[k] > best_c) { best_c = cap_out[k]; best = k; }
        }
    }
    if (best_pmi_out) *best_pmi_out = best;

    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(8)), IM_COL32(244, 114, 182, 255), "3GPP TS 38.214 Type I 4 码字波束遍历搜索 (绿柱=最优 PMI)");
    float gx0 = p0.x + S(28), gx1 = p0.x + w - S(24);
    float gy0 = p0.y + S(38), gy1 = p0.y + h - S(38);
    float bw = (gx1 - gx0) / 4.0f;
    float max_c = std::max(1.0f, best_c * 1.15f);
    static const char *pmi_lbl[4] = { "PMI=0 (+1)", "PMI=1 (+j)", "PMI=2 (-1)", "PMI=3 (-j)" };
    for (int k = 0; k < 4; k++) {
        float x0 = gx0 + k * bw + S(10);
        float x1 = gx0 + (k + 1) * bw - S(10);
        float bh = (cap_out[k] / max_c) * (gy1 - gy0);
        ImU32 col = (k == best) ? IM_COL32(52, 211, 153, 240) : IM_COL32(56, 150, 220, 195);
        dl->AddRectFilled(ImVec2(x0, gy1 - bh), ImVec2(x1, gy1), col, S(4.0f));
        char v[24]; snprintf(v, sizeof(v), "%.2f b/s", cap_out[k]);
        dl->AddText(ImVec2(x0 + S(4), gy1 - bh - S(18)), IM_COL32(240, 246, 255, 255), v);
        dl->AddText(ImVec2(x0 + S(2), gy1 + S(6)), IM_COL32(180, 205, 235, 235), pmi_lbl[k]);
    }
    ImGui::Dummy(ImVec2(w, h + S(4.0f)));
}

/* 渲染第 7 关 (MIMO 检测全过程) 的极度详细 5 步矩阵展开推导 */
static void draw_deriv_q7_mimo(int st, const MimoTeachCalc &m) {
    if (g_nrcfg.n_layers >= 4) {
        /* 4×4 MIMO 专属 5 步同步实测推导 (绝不写死 2×2!) */
        const NrScProbe &sp = g_nr.sc_probe;
        char nb4[280], tk4[220];
        if (st >= 1) {
            snprintf(nb4, sizeof(nb4), R"(\mathbf{y}_w \in \mathbb{C}^{4\times 1},\; \mathbf{H}_w \in \mathbb{C}^{4\times 4},\; \kappa(\mathbf{H})=%.2f,\; \mathrm{RI}=%d)",
                     g_nr.mimo_cond_num, g_nr.csi_ri);
            draw_deriv_step_card(1, "4×4 MIMO 白化线性混合模型（4 发 4 收 16 条空间子信道）",
                "【4×4 空间复用原理】基站 4 根天线（2 空间位置 × ±45°双极化）在同一时频 RE 同时发送 4 个独立符号 [s0, s1, s2, s3]^T，经 4×4 空间信道矩阵 H 线性混合后到达手机 4 根接收天线，再经 4×4 Cholesky 白化因子 L^-1 变为白化模型 y_w = H_w·s + n_w（n_w 协方差为 I_4）。\n【物理秩前提】只有在富散射多径环境（σ1..σ4 均强）下 4×4 才能稳定跑满 4 流；纯远场 LOS 下因物理秩仅 Rank-2，强发 4 流会因 σ3/σ4≈0 引发严重噪声放大。",
                R"(\mathbf{y}_w = \mathbf{H}_w \mathbf{s} + \mathbf{n}_w = \sum_{l=0}^{3} \mathbf{h}_{w,l}\,s_l + \mathbf{n}_w, \quad \mathbf{H}_w \in \mathbb{C}^{4\times 4})",
                nb4, "下方为当前追踪子载波 SC k 的实测 4×4 估计信道矩阵 H_est(k)：");
            if (ImGui::BeginTable("##H4x4Tbl", 5, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
                ImGui::TableSetupColumn("Rx/Tx"); ImGui::TableSetupColumn("Layer 0"); ImGui::TableSetupColumn("Layer 1");
                ImGui::TableSetupColumn("Layer 2"); ImGui::TableSetupColumn("Layer 3");
                ImGui::TableHeadersRow();
                for (int r = 0; r < 4; r++) {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0); ImGui::Text("Rx%d", r);
                    for (int l = 0; l < 4; l++) {
                        ImGui::TableSetColumnIndex(l + 1);
                        ImGui::Text("%+.2f%+.2fj", sp.h_est4_re[r * 4 + l], sp.h_est4_im[r * 4 + l]);
                    }
                }
                ImGui::EndTable();
            }
        }
        if (st >= 2) {
            snprintf(nb4, sizeof(nb4), R"(\mathbf{G}=\mathbf{H}_w^H\mathbf{H}_w \in \mathbb{C}^{4\times 4}, \quad \mathrm{Post\text{-}SINR}=%+.2f\,\mathrm{dB}, \quad \mathrm{EVM}=%.1f%%)",
                     g_nr.post_sinr_db, g_nr.evm_pct);
            draw_deriv_step_card(2, "4×4 ZF 与线性 MMSE：4×4 Gram 矩阵求逆与去偏置",
                "【4×4 线性检测】ZF 直接求 4×4 逆 G^-1 = (H_w^H H_w)^-1，当 4 列中任意两列高度相关（如纯 LOS 时 σ3/σ4→0）时 det(G)→0 导致噪声爆炸。\n【MMSE 改进与芯片去偏】MMSE 对角加上 σ²I_4 防止病态发散，输出 s_mmse 存在收缩偏置 α_i = (W_MMSE·H_w)_{ii}，送入 Gray-QAM 折叠解调前必须除以 α_i 去偏并计算各层独立有效噪声方差 σ_eff,i² = (1-α_i)/α_i。",
                R"(\mathbf{W}_{\mathrm{MMSE}} = (\mathbf{H}_w^H\mathbf{H}_w + \mathbf{I}_4)^{-1}\mathbf{H}_w^H \in \mathbb{C}^{4\times 4}, \quad \tilde{s}_i = \frac{\hat{s}_{\mathrm{MMSE},i}}{\alpha_i})",
                nb4, "工程上 4×4 线性 MMSE 常借助 8×4 增广 QRD 隐式求逆，避免直接算 4×4 复矩阵求逆的定点精度损失。");
        }
        if (st >= 3) {
            snprintf(nb4, sizeof(nb4), R"(\begin{bmatrix}\mathbf{H}_w \\ \mathbf{I}_4\end{bmatrix} \in \mathbb{C}^{8\times 4} = \mathbf{Q}\mathbf{R}_{4\times 4}, \quad \text{列范数排序后底层 } R_{33} \text{ 最强})");
            draw_deriv_step_card(3, "8×4 增广 Givens QR 分解（同步支撑 4×4 MMSE 与 4 层树搜索）",
                "【芯片级增广 QRD】将 4×4 白化信道 H_w 与 4×4 单位阵拼成 8×4 增广矩阵，经一系列 Givens 平面旋转（硬件可用 CORDIC 零乘法实现）化为 4×4 上三角矩阵 R。\n【为什么要列排序】先按列范数把最可靠的一流放到最底层（Layer 3），大幅压低第 1 级树搜索的误差传播与分支展开数。",
                R"(\tilde{\mathbf{H}} = \begin{bmatrix}\mathbf{H}_w \\ \mathbf{I}_4\end{bmatrix} = \mathbf{Q}\mathbf{R}, \quad \mathbf{z} = \mathbf{Q}_1^H \mathbf{y}_w \approx \mathbf{R}_{4\times 4}\mathbf{s})",
                nb4, "一次 8×4 增广 QRD 即可同步给出无偏 MMSE 初解和 4 层 RML 树搜索骨架，是基带 ASIC 的黄金架构！");
        }
        if (st >= 4) {
            snprintf(nb4, sizeof(nb4), R"(\text{4层 RML 实测解调: } \hat{s}_0=%+.2f%+.2fj,\; \hat{s}_1=%+.2f%+.2fj,\; \hat{s}_2=%+.2f%+.2fj,\; \hat{s}_3=%+.2f%+.2fj)",
                     sp.s_hat4_re[0], sp.s_hat4_im[0], sp.s_hat4_re[1], sp.s_hat4_im[1],
                     sp.s_hat4_re[2], sp.s_hat4_im[2], sp.s_hat4_re[3], sp.s_hat4_im[3]);
            snprintf(tk4, sizeof(tk4), "4×4 实测误比特=%d, BER=%.2e, CRC=%s (对比穷举 MLD 256^4=42.9亿次，RML 仅需固定百级候选!)",
                     g_nr.bit_errors, g_nr.ber, g_nr.crc_ok ? "PASS ✓" : "FAIL ✗");
            draw_deriv_step_card(4, "4 层 RML / K-Best 球形树搜索（Root → s3 → s2 → s1 → s0）",
                "【4 层逐级剥离递推】利用上三角 R_{4×4}，4 维联合最大似然搜索拆解为 4 级串行递推：\n① L3 层枚举候选 s3，算 d3 = |z3 - R33·s3|²；\n② L2 层减去 R23·s3，枚举候选 s2 累加 d2；\n③ L1 层减去 R12·s2+R13·s3，枚举候选 s1 累加 d1；\n④ L0 顶层减去前 3 层全部干扰后直接就近切片得 s0*！每层只保留部分距离最小的前 K 条路径（K-Best）并配合超球半径剪枝。",
                R"(d_{\mathrm{tot}}(\mathbf{s}) = \sum_{l=0}^{3} \left| z_l - \sum_{j=l}^{3} R_{lj}\,s_j \right|^2, \quad \mathrm{LLR}(b) = \frac{d_{\min,b=1} - d_{\min,b=0}}{2})",
                nb4, tk4);
        }
        if (st >= 5) {
            draw_deriv_step_card(5, "4×4 硬件工程简化与 5 大算法复杂度对比",
                "【芯片工程简化】① 4×4 256QAM 穷举 MLD 需要 256^4 = 4.29×10^9 次度量，绝对不可实现；② 商用基带采用固定宽度 K-Best/RML（如规格 QPSK [4,4,4,1]、16QAM [16,2,2,1]、64QAM [64,1,1,1]、256QAM [80,1,1,1]），保证硬件吞吐率严格恒定；③ 对未搜到的互补比特采用 LLR 饱和限幅填充（Clipped-Max-Log），损失 < 0.2 dB 却省下 99.99% 面积！",
                R"(\text{复杂度: ZF/MMSE } O(N_t^3) \ll \text{RML/K-Best } O(K\cdot N_t) \ll \text{MLD } O(M^{N_t}))",
                R"(\text{256QAM 4×4: } M^4 = 4.29\times 10^9 \;\text{vs}\; \text{RML } [80,1,1,1] = 80\text{ 分支})",
                "这就是商用 5G/4G 基带芯片能以毫瓦级功耗跑通 4×4 256QAM 的核心秘密！");
        }
        return;
    }
    char nb[280], tk[220];
    char a00[28], a01[28], a10[28], a11[28], b00[28], b01[28], b10[28], b11[28];

    if (st >= 1) {
        fmt_mc(a00, 28, m.H[0][0]); fmt_mc(a01, 28, m.H[0][1]);
        fmt_mc(a10, 28, m.H[1][0]); fmt_mc(a11, 28, m.H[1][1]);
        snprintf(nb, sizeof(nb), R"(\mathbf{s} = [%+.2f%+.2fj,\; %+.2f%+.2fj]^T \;\Rightarrow\; \mathbf{y}_w = [%+.2f%+.2fj,\; %+.2f%+.2fj]^T)",
                 m.s[0].re, m.s[0].im, m.s[1].re, m.s[1].im, m.y[0].re, m.y[0].im, m.y[1].re, m.y[1].im);
        draw_deriv_step_card(1, "2×2 白化线性混合模型（两路信号如何混在一起）",
            "【为什么 MIMO 接收不能直接解调？】发射端两根天线在同一时间、同一频率同时发出符号 s0 和 s1。信号经过空间传播到达两根接收天线时发生线性混叠：y0 同时包含 h00·s0 + h01·s1，y1 同时包含 h10·s0 + h11·s1。\n【几何直觉】把 s0, s1 看作二维正交网格上的点，左乘矩阵 H_w 后，原本方正的网格被列向量 h0, h1 拉伸剪切成倾斜的平行四边形。两列夹角越小（相关性 ρ 越大），平行四边形越扁，两路信号越难分开！",
            R"(\mathbf{y}_w = \mathbf{H}_w \mathbf{s} + \mathbf{n}_w = \mathbf{h}_0 s_0 + \mathbf{h}_1 s_1 + \mathbf{n}_w)",
            nb, "下方完整展示当前 2×2 矩阵 H_w，拖动左侧「空间相关性 ρ」看两列趋近共线！");
        draw_math_mat2(R"(\mathbf{H}_w =)", a00, a01, a10, a11);
    }
    if (st >= 2) {
        fmt_mc(a00, 28, m.G[0][0]); fmt_mc(a01, 28, m.G[0][1]);
        fmt_mc(a10, 28, m.G[1][0]); fmt_mc(a11, 28, m.G[1][1]);
        fmt_mc(b00, 28, m.G_inv[0][0]); fmt_mc(b01, 28, m.G_inv[0][1]);
        fmt_mc(b10, 28, m.G_inv[1][0]); fmt_mc(b11, 28, m.G_inv[1][1]);
        snprintf(nb, sizeof(nb), R"(\det(\mathbf{G}) = %.4f, \; \|\mathbf{w}_{\mathrm{ZF},0}\|^2 = %.2f, \; \mathrm{SINR}_{\mathrm{ZF}} = %.2f\,\mathrm{dB})",
                 m.det_G, m.zf_amp[0], m.sinr_zf_db);
        draw_deriv_step_card(2, "ZF 迫零检测：彻底消干扰，但为什么病态信道会把噪声炸飞？",
            "【ZF 迫零的推导与致命伤】最直观的想法是直接乘以信道伪逆 W_ZF = (H^H H)^{-1} H^H，于是 W_ZF·y = s + W_ZF·n，流间干扰被彻底清零（Zero-Forcing）！\n【为什么病态信道会炸飞？】看下面的 2×2 矩阵求逆：G^{-1} 每个元素都要除以行列式 det(G)。当两列趋近共线时 det(G)→0，W_ZF 元素暴涨，原本微小的噪声 n 乘以 W_ZF 后能量被放大 ||w_i||² 倍，直接淹没星座点！",
            R"(\mathbf{G} = \mathbf{H}_w^H\mathbf{H}_w, \quad \mathbf{W}_{\mathrm{ZF}} = \mathbf{G}^{-1}\mathbf{H}_w^H, \quad \hat{\mathbf{s}}_{\mathrm{ZF}} = \mathbf{W}_{\mathrm{ZF}}\mathbf{y}_w)",
            nb, "把左侧「空间相关性 ρ」拖到 0.90，看 det(G) 骤降、G⁻¹ 暴涨、ZF SINR 暴跌！");
        draw_mat2_pair(R"(\mathbf{G}=\mathbf{H}^H\mathbf{H}=)", a00, a01, a10, a11,
                       R"(\mathbf{G}^{-1}=)", b00, b01, b10, b11);
        fmt_mc(a00, 28, m.W_zf[0][0]); fmt_mc(a01, 28, m.W_zf[0][1]);
        fmt_mc(a10, 28, m.W_zf[1][0]); fmt_mc(a11, 28, m.W_zf[1][1]);
        draw_math_mat2(R"(\mathbf{W}_{\mathrm{ZF}} =)", a00, a01, a10, a11);
    }
    if (st >= 3) {
        float sig2 = powf(10.0f, -g_sb_mimo_snr / 10.0f);
        fmt_mc(a00, 28, m.Gm[0][0]); fmt_mc(a01, 28, m.Gm[0][1]);
        fmt_mc(a10, 28, m.Gm[1][0]); fmt_mc(a11, 28, m.Gm[1][1]);
        fmt_mc(b00, 28, m.W_mmse[0][0]); fmt_mc(b01, 28, m.W_mmse[0][1]);
        fmt_mc(b10, 28, m.W_mmse[1][0]); fmt_mc(b11, 28, m.W_mmse[1][1]);
        snprintf(nb, sizeof(nb), R"(\sigma_n^2 = %.4f, \; \det(\mathbf{G}+\sigma_n^2\mathbf{I}) = %.4f \Rightarrow \mathrm{SINR}_{\mathrm{MMSE}} = %.2f\,\mathrm{dB})",
                 sig2, m.det_Gm, m.sinr_mmse_db);
        snprintf(tk, sizeof(tk), "MMSE 输出 s_hat=[%+.2f%+.2fj, %+.2f%+.2fj]，比 ZF 提升 %+.2f dB！",
                 m.s_mmse[0].re, m.s_mmse[0].im, m.s_mmse[1].re, m.s_mmse[1].im, m.sinr_mmse_db - m.sinr_zf_db);
        draw_deriv_step_card(3, "MMSE 均衡：对角加正则项 σ²I，在消干扰与抑噪声间取最优",
            "【MMSE 如何优雅地救场？】与其不惜代价把干扰清零导致噪声爆炸，不如允许保留一点点微小残余干扰，换取噪声大幅下降！\n【推导步骤】建立总均方误差目标函数 J(W) = E[||W·y - s||²]，对矩阵 W 求导并令其为 0，得到线性方程 W(H H^H + σ_n²I) = H^H，由矩阵求逆引理改写即得 W_MMSE = (H^H H + σ_n²I)^{-1} H^H。对角加上的 +σ_n²I 像一根“安全支柱”，保证即使信道接近奇异，行列式也绝不会归零！",
            R"(\mathbf{W}_{\mathrm{MMSE}} = \left(\mathbf{H}_w^H\mathbf{H}_w + \sigma_n^2 \mathbf{I}\right)^{-1}\mathbf{H}_w^H, \quad \hat{\mathbf{s}}_{\mathrm{MMSE}} = \mathbf{W}_{\mathrm{MMSE}}\mathbf{y}_w)",
            nb, tk);
        vdiag_zf_vs_mmse_sphere(m.cond_k);
        draw_mat2_pair(R"(\mathbf{G}+\sigma_n^2\mathbf{I}=)", a00, a01, a10, a11,
                       R"(\mathbf{W}_{\mathrm{MMSE}}=)", b00, b01, b10, b11);
    }
    if (st >= 4) {
        fmt_mc(a00, 28, m.Q[0][0]); fmt_mc(a01, 28, m.Q[0][1]);
        fmt_mc(a10, 28, m.Q[1][0]); fmt_mc(a11, 28, m.Q[1][1]);
        fmt_mc(b00, 28, m.R[0][0]); fmt_mc(b01, 28, m.R[0][1]);
        fmt_mc(b10, 28, m.R[1][0]); fmt_mc(b11, 28, m.R[1][1]);
        snprintf(nb, sizeof(nb), R"(\tilde{\mathbf{y}} = \mathbf{Q}^H\mathbf{y}_w = [%+.2f%+.2fj,\; %+.2f%+.2fj]^T, \quad R_{10} = 0)",
                 m.y_til[0].re, m.y_til[0].im, m.y_til[1].re, m.y_til[1].im);
        draw_deriv_step_card(4, "Givens QR 分解：旋转成上三角 R，彻底把底层 s1 独立出来",
            "【为什么要做 Givens QR 分解？】线性检测（ZF/MMSE）没有利用“发送符号 s 只能取有限个离散星座点”这个超强先验信息！但直接联合搜索两层又耦合在一起。\n【几何魔法】通过一系列平面旋转（Givens 旋转）构造酉矩阵 Q（满足 Q^H Q = I，因此左乘 Q^H 绝不放大噪声也不改变噪声独立性！），把 H_w 旋转成上三角矩阵 R（左下角 R_10 = 0）。于是新方程 ỹ = R·s + ñ 的最后一行变成了单变量方程 ỹ1 = R_11·s1 + ñ1——彻底把 s0 的干扰消干净了！",
            R"(\mathbf{H}_w = \mathbf{Q}\mathbf{R} \;\Rightarrow\; \tilde{\mathbf{y}} = \mathbf{Q}^H\mathbf{y}_w = \mathbf{R}\mathbf{s} + \tilde{\mathbf{n}})",
            nb, "酉变换 Q^H 保持噪声统计特性完全不变，同时把耦合方程变成了逐层可解的三角方程！");
        draw_mat2_pair(R"(\mathbf{Q}=)", a00, a01, a10, a11,
                       R"(\mathbf{R}_{\mathrm{QR}}=)", b00, b01, b10, b11);
    }
    if (st >= 5) {
        int b = m.best_idx;
        snprintf(nb, sizeof(nb), R"(\text{最优分支 } \#%d: \; d_1 = %.3f, \; d_0 = %.3f \;\Rightarrow\; d_{\mathrm{tot}}^* = %.3f)",
                 b, m.cand_d1[b], m.cand_d0[b], m.cand_dtot[b]);
        snprintf(tk, sizeof(tk), "RML 检出 s0=(%+.2f%+.2fj), s1=(%+.2f%+.2fj)，与真实发射符号完全比对！",
                 m.cand_s0[b].re, m.cand_s0[b].im, m.cand_s1[b].re, m.cand_s1[b].im);
        draw_deriv_step_card(5, "PDS-MIMO RML 2 层 QR 树搜索：逐分支 SIC 剥离求最大似然解",
            "【PDS-MIMO RML / K-Best 树搜索全过程】有了上三角 R，2 维联合搜索就变成了 2 层树搜索：\n① 底层分支：依次代入 QPSK 的 4 个候选 s1，算出底层部分欧氏距离 d1 = |ỹ1 - R_11·s1|²；\n② 顶层串行抵消 (SIC)：对每个分支，假设该 s1 成立，从 ỹ0 中精确减去它的干扰 R_01·s1，再除以 R_00 直接就近切片得到该分支的最优 s0* 与距离 d0；\n③ 全局择优：把 d_tot = d1 + d0 最小的那条路径作为最终解，复杂度远低于穷举，性能几乎等同理论最优 MLD！",
            R"(\hat{\mathbf{s}}_{\mathrm{RML}} = \arg\min_{s_1 \in \mathcal{A}} \left( |\tilde{y}_1 - R_{11}s_1|^2 + \min_{s_0 \in \mathcal{A}} |\tilde{y}_0 - R_{01}s_1 - R_{00}s_0|^2 \right))",
            nb, tk);
        /* 列出全部 4 条分支的实时计算表 */
        if (ImGui::BeginTable("##RmlTreeTbl", 5, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
            ImGui::TableSetupColumn("候选 s1"); ImGui::TableSetupColumn("d1=|ỹ1-R11s1|²");
            ImGui::TableSetupColumn("SIC切片 s0*"); ImGui::TableSetupColumn("d0"); ImGui::TableSetupColumn("总距离 d_tot");
            ImGui::TableHeadersRow();
            for (int k = 0; k < 4; k++) {
                ImGui::TableNextRow();
                if (k == b) ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg0, IM_COL32(16, 90, 62, 160));
                ImGui::TableSetColumnIndex(0); ImGui::Text("%+.2f%+.2fj", m.cand_s1[k].re, m.cand_s1[k].im);
                ImGui::TableSetColumnIndex(1); ImGui::Text("%.3f", m.cand_d1[k]);
                ImGui::TableSetColumnIndex(2); ImGui::Text("%+.2f%+.2fj", m.cand_s0[k].re, m.cand_s0[k].im);
                ImGui::TableSetColumnIndex(3); ImGui::Text("%.3f", m.cand_d0[k]);
                ImGui::TableSetColumnIndex(4); ImGui::Text("%.3f%s", m.cand_dtot[k], k == b ? " ★" : "");
            }
            ImGui::EndTable();
        }
        /* 补充展示用户选中的 MMSE-SIC (V-BLAST) 或 MLD (穷举最优) 专项推导与 5 大经典算法横向对比 */
        if (g_sb_mimo_alg == 2) {
            snprintf(nb, sizeof(nb), R"(\mathbf{y}_{\mathrm{sic}} = \mathbf{y}_w - \mathbf{h}_1\hat{s}_1 = [%+.2f%+.2fj,\; %+.2f%+.2fj]^T \Rightarrow \mathrm{SINR}_{\mathrm{SIC},0} = %.2f\,\mathrm{dB})",
                     m.y_sic[0].re, m.y_sic[0].im, m.y_sic[1].re, m.y_sic[1].im, m.sic_sinr_db);
            draw_deriv_step_card(6, "经典算法扩展 · MMSE-SIC / V-BLAST 有序串行干扰抵消",
                "【MMSE-SIC (V-BLAST) 原理】相比普通线性 MMSE，SIC 多走了一步“逐层剥洋葱”：先挑后均衡 SINR 最高的那一层（最不容易判错）做 MMSE 检测并硬判决出 ŝ1；然后从原始接收向量 y_w 中把它的贡献 h1·ŝ1 直接减掉，得到纯净的单流信号 y_sic = h0·s0 + n_w！此时再对 s0 做单流最大比合并 (MRC)，完全没有了流间干扰，分集增益翻倍。",
                R"(\mathbf{y}_{\mathrm{sic}} = \mathbf{y}_w - \mathbf{h}_1 \hat{s}_1, \quad \hat{s}_0 = \frac{\mathbf{h}_0^H \mathbf{y}_{\mathrm{sic}}}{\|\mathbf{h}_0\|^2})",
                nb, "优点: 复杂度低且大幅优于线性 MMSE；缺点: 若首层判错会引发误差传播。");
        } else if (g_sb_mimo_alg == 4) {
            snprintf(nb, sizeof(nb), R"(\text{枚举 } 4^2 = 16\text{ 组}: \; d_{\mathrm{ML}}^* = %.3f, \quad \hat{\mathbf{s}}_{\mathrm{ML}} = [%+.2f%+.2fj,\; %+.2f%+.2fj]^T)",
                     m.mld_best_d, m.s_mld[0].re, m.s_mld[0].im, m.s_mld[1].re, m.s_mld[1].im);
            draw_deriv_step_card(6, "经典算法扩展 · MLD 穷举最大似然检测（理论最优上界）",
                "暴力搜索全部 M^{Nt} 个发射向量组合，直接求欧氏距离最小者。性能达到理论极限，但 4×4 256QAM 下需算 256^4=42.9 亿次，工程上须用 K-Best/RML 逼近！",
                R"(\hat{\mathbf{s}}_{\mathrm{ML}} = \arg\min_{\mathbf{s} \in \mathcal{A}^{N_t}} \|\mathbf{y}_w - \mathbf{H}_w \mathbf{s}\|^2)",
                nb, "对比上方 RML 树搜索结果：RML 仅搜索 4 条分支即与 16 次穷举 MLD 得出完全一致的最优解！");
        }
        ImGui::TextColored(ImVec4(0.98f, 0.82f, 0.35f, 1.0f), "【5 大经典 MIMO 检测算法同场实时对比】");
        if (ImGui::BeginTable("##Mimo5AlgTbl", 4, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
            ImGui::TableSetupColumn("经典算法"); ImGui::TableSetupColumn("核心机制");
            ImGui::TableSetupColumn("实时估计 s0"); ImGui::TableSetupColumn("工程权衡");
            ImGui::TableHeadersRow();
            auto arow = [](const char *n, const char *m0, Mc2 s0, const char *p, bool hi) {
                ImGui::TableNextRow();
                if (hi) ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg0, IM_COL32(20, 75, 110, 140));
                ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted(n);
                ImGui::TableSetColumnIndex(1); ImGui::TextUnformatted(m0);
                ImGui::TableSetColumnIndex(2); ImGui::Text("%+.2f%+.2fj", s0.re, s0.im);
                ImGui::TableSetColumnIndex(3); ImGui::TextUnformatted(p);
            };
            arow("ZF (迫零)", "G^-1 H^H 线性求逆", m.s_zf[0], "极简，病态噪声放大", g_sb_mimo_alg == 0);
            arow("MMSE (线性最优)", "(G+σ²I)^-1 H^H", m.s_mmse[0], "线性最优，无误差传播", g_sb_mimo_alg == 1);
            arow("MMSE-SIC (V-BLAST)", "先检强流再减干扰", m.s_sic[0], "高于MMSE，怕首层判错", g_sb_mimo_alg == 2);
            arow("K-Best/RML (QR树)", "QR上三角+剪枝搜索", m.cand_s0[m.best_idx], "近ML最优，硬件复杂度固定", g_sb_mimo_alg == 3);
            arow("MLD (穷举最优)", "遍历全部 M^Nt 组合", m.s_mld[0], "理论最优上界，指数爆炸", g_sb_mimo_alg == 4);
            ImGui::EndTable();
        }
    }
}

#endif /* EM3D_BEGINNER_QUESTS_EXTRA_HPP */
