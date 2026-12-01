/* ne_engine.h — 融合基带 融合空间干扰与噪声协方差估计引擎 (平滑/MMSE补偿/色噪声检测/Alpha滤波) */
#ifndef EM3D_NE_ENGINE_H
#define EM3D_NE_ENGINE_H

#include "em3d/math3.h"

#ifdef __cplusplus
extern "C" {
#endif

#define NE_MAX_RX 4

/* N_rx × N_rx Hermitian 干扰噪声协方差矩阵 */
typedef struct {
    int n_rx;
    C2  m[NE_MAX_RX][NE_MAX_RX];
} NeCovMat;

typedef struct {
    int    comb_slct_type;   /* 0: 强制宽带, 1: 强制子带, 2: 自适应选择 (默认 2) */
    int    udig_dtc_type;    /* 0: 不置0, 1: 自适应非对角置0 (默认 1), 2: 强制置0 (MRC) */
    double color_det_thr;    /* Th_W (默认 0x40/256 = 0.25) */
    double color_thr;        /* Th_2 (默认 0x40/256 = 0.25) */
    double non_color_thr;    /* Th_1 (默认 0x55/256 = 0.332) */
    double profile_th1;      /* 局部凸起门限 (默认 0x66/256 = 0.398) */
    double profile_th2;      /* 干净区域宽带判定门限 (默认 0x1b/256 = 0.1055) */
    double profile_th3;      /* 绝对功率下限 (归一化域默认 0.0, 定点域 128) */
    double profile_th5;      /* 局部凹陷门限 (默认 0x66/256 = 0.398) */
    int    profile_th6;      /* 连续受干扰 RB 邻域扩展门限 (默认 3, >3 则左右各扩 1 RB) */
    double profile_th8;      /* 干净区域非对角模门限 (默认 0x40/256 = 0.25) */
    double alpha_diag;       /* 时域 IIR 滤波对角系数 (0~1, 1=不滤波) */
    double alpha_undiag;     /* 时域 IIR 滤波非对角系数 (0~1) */
} NeCfg;

typedef struct {
    int    n_rb;
    int    is_wb_colored;    /* 全带色噪声判定 */
    double thd_used;         /* 实际生效门限 Th1 或 Th2 */
    int    n_interf_rb;      /* InterfRBSet 成员数 (含邻域扩展) */
    int    used_wb_for_clean;/* 自适应模式是否对干净 RB 采用了净宽带矩阵 */
    double wb_noise_diag;    /* 宽带平均对角噪声功率 */
    double wb_snr_log2;      /* log2 域宽带 SNR (最低保底 -3.32 = -10 dB) */
} NeDiagInfo;

void ne_default_cfg(NeCfg *cfg);

/* 1. 由导频残差 n = H_raw - H_mmse 计算每 RB 原始噪声协方差矩阵 */
void ne_extract_rb_cov(const C2 *h_raw, const C2 *h_mmse,
                       int n_rx, int n_rb, int pilots_per_rb,
                       NeCovMat *rb_rn);

/* 2. LTE/NR RB 级频域滑窗平滑 (mode=0: [1,2,2,1]/6; mode=1: [1,3,4,3,1]/12) */
void ne_freq_smooth(const NeCovMat *in_rb, int n_rb, int mode, NeCovMat *out_rb);

/* 3. MMSE 滤波噪声损耗补偿: C_comp(i,j) = sqrt(coef_i * coef_j) */
void ne_apply_compensation(NeCovMat *rb_rn, int n_rb, const double *comp_coef);

/* 4. 融合基带 色噪声检测、InterfRBSet + 邻域扩展与宽窄带自适应选择 (式 32 ~ 式 48) */
void ne_color_noise_detect(const NeCovMat *in_rb, int n_rb, const NeCfg *cfg,
                           NeCovMat *out_rb, uint8_t *interf_mask, NeDiagInfo *diag);

/* 5. 时域 IIR Alpha 滤波 (支持对角与非对角独立 alpha) */
void ne_time_alpha_filter(const NeCovMat *prev_rb, const NeCovMat *curr_rb,
                          int n_rb, double alpha_diag, double alpha_undiag,
                          NeCovMat *out_rb);

/* 6. 宽带 SNR (log2 域, 保底 -3.32 对应 -10 dB) */
double ne_calc_wb_snr_log2(double p_sig_total, double p_noise);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_NE_ENGINE_H */
