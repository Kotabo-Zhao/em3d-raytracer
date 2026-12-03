/* mimo_rx.h — 融合基带 CTP-MIMO (IRC/SFBC/定点追踪) & PDS-MIMO (白化/增广QRD/RML树搜索/折叠LLR) */
#ifndef EM3D_MIMO_RX_H
#define EM3D_MIMO_RX_H

#include "em3d/math3.h"
#include "em3d/ne_engine.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MIMO_MAX_RX     4
#define MIMO_MAX_LAYERS 4

typedef enum {
    MIMO_ALG_ZF       = 0,  /* 线性迫零 (教学对比基线) */
    MIMO_ALG_MMSE     = 1,  /* 增广 QRD 线性 MMSE + 无偏折叠 LLR */
    MIMO_ALG_RML      = 2,  /* 融合基带 化简最大似然树搜索 (SD-LLR + SIC-LLR) */
    MIMO_ALG_MMSE_SIC = 3,  /* V-BLAST 串行干扰抵消 (MMSE-SIC) */
    MIMO_ALG_MLD      = 4   /* 精确穷举最大似然检测 (Max-Log-MAP MLD) */
} MimoAlgo;

typedef struct {
    int    n_rx;              /* 1, 2, 4 */
    int    n_layers;          /* 1, 2, 3, 4 */
    int    qm;                /* 2(QPSK), 4(16QAM), 6(64QAM), 8(256QAM) */
    int    algo;              /* MimoAlgo */
    int    mrc_en;            /* 1 = 强制 Rn 非对角置 0 (退化为 MRC) */
    int    diag_load_exp;     /* 对角加载指数 FactorProtectMatrix: 1 + 2^-exp (默认 8, <=0 关闭) */
    int    quantize_s8_3;     /* 1 = 按 融合基带 PDS-MIMO 输出 S(8,3) 量化 LLR */
    double t_rho;             /* 树搜索 ET 半径上限参数 T_rho (默认 32.0) */
} MimoCfg;

/* ---------------- CTP-MIMO (控制信道 1/2 端口 IRC + Alamouti SFBC) ---------------- */
/* 对角加载 + Cholesky 分解 Rnn = L * L^H (返回 0 成功) */
int  mimo_cholesky_decomp(const NeCovMat *rnn, int mrc_en, int diag_load_exp,
                          C2 L[MIMO_MAX_RX][MIMO_MAX_RX]);

/* 前向回代求解 L * out = in */
void mimo_forward_subst(const C2 L[MIMO_MAX_RX][MIMO_MAX_RX], int n_rx,
                        const C2 *in, C2 *out);

/* CTP-MIMO 1-Port IRC 检测: 输出软比特 LLR (I, Q) */
void ctp_mimo_1port_irc(const C2 L[MIMO_MAX_RX][MIMO_MAX_RX], int n_rx,
                        const C2 *h, const C2 *y, float llr_iq[2]);

/* CTP-MIMO 2-Port LTE TM2 Alamouti SFBC-IRC 检测: 输入配对 RE (2k, 2k+1) */
void ctp_mimo_2port_sfbc(const C2 L[MIMO_MAX_RX][MIMO_MAX_RX], int n_rx,
                         const C2 h0_re0[MIMO_MAX_RX], const C2 h1_re0[MIMO_MAX_RX], const C2 y_re0[MIMO_MAX_RX],
                         const C2 h0_re1[MIMO_MAX_RX], const C2 h1_re1[MIMO_MAX_RX], const C2 y_re1[MIMO_MAX_RX],
                         C2 s_hat[2], float llr_4bits[4]);

/* 融合基带 CTP-MIMO 全链路定点位宽与指数追踪器 (Section 3.2) */
typedef struct {
    int n_shift_bit0;
    int frac_rnn;
    int shift_r;
    int frac_l_chol;
    int frac_l_norm;
    int shift_h, shift_y;
    int n_exp_hw, n_exp_yw;
    int n_shift_eq_tmp;
    int clamped_zero;
} CtpFixedTrace;

void ctp_mimo_trace_fixed_exp(int diag_max, int max_h, int max_y, CtpFixedTrace *out);

/* ---------------- PDS-MIMO (数据信道 1~4 层白化 + 增广 QRD + RML 树搜索) ---------------- */
/* 单 RE 完整 PDS-MIMO 检测:
 *  - H_raw: n_rx × n_layers (行主序 H_raw[r * n_layers + l])
 *  - y_raw: n_rx
 *  - L_chol: 预先每 RB 分解好的 Cholesky 因子
 *  - llr_out: n_layers * qm (按层输出软比特 LLR, 限幅 [-16, +16])
 *  - s_hat_out (可选): n_layers 个均衡后复符号 (供星座图观测)
 */
void pds_mimo_detect_re(const MimoCfg *cfg,
                        const C2 L_chol[MIMO_MAX_RX][MIMO_MAX_RX],
                        const C2 *H_raw, const C2 *y_raw,
                        float *llr_out, C2 *s_hat_out);

/* 融合基带 Gray-QAM 分段线性折叠 LLR 计算 (Section 3.7.2, 适用于 SIC-LLR 与 MMSE-LLR) */
void pds_mimo_folding_llr(C2 e_eq, double alpha_eff, double sigma2_eff,
                          int qm, int quantize_s8_3, float *llr_out);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_MIMO_RX_H */
