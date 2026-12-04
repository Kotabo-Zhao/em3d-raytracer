/* nr_phy.h — 3GPP TS 38.211/212/214 5G NR PDSCH 端到端链路 + 融合基带 接收机算法实验室 */
#ifndef EM3D_NR_PHY_H
#define EM3D_NR_PHY_H

#include <stdint.h>
#include "em3d/cir.h"
#include "em3d/ne_engine.h"
#include "em3d/mimo_rx.h"
#include "em3d/json.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    NR_CE_IDEAL     = 0,  /* 理想信道基准 (Oracle) */
    NR_CE_LS_LINEAR = 1,  /* DM-RS LS + 跨 PRB 线性插值 (修复原版 PRB 边界回绕 Bug) */
    NR_CE_DFT       = 2,  /* 硬件友好 DFT-based 去噪 CE (IFFT 截断 CP 窗 + FFT) */
    NR_CE_LMMSE     = 3   /* 频域 Wiener / LMMSE CE */
} NrCeMode;

typedef enum {
    NR_NE_IDEAL     = 0,  /* 已知噪声方差基准 */
    NR_NE_DMRS_DIFF = 1,  /* 盲 DM-RS 频域二阶差分噪声方差估计 */
    NR_NE_NR_BB = 2   /* 融合基带 融合 NE (H_raw-H_mmse -> 平滑 -> 色噪声检测 -> 协方差 Rn) */
} NrNeMode;

typedef enum {
    NR_HARQ_NONE = 0,     /* 单次传输 (rv = cfg->rv) */
    NR_HARQ_CC   = 1,     /* Chase Combining (rv = {0, 0, 0, 0}) */
    NR_HARQ_IR   = 2      /* Incremental Redundancy (rv = {0, 2, 3, 1}) */
} NrHarqMode;

typedef struct {
    int    mcs_table;      /* 0: 64QAM Table 5.1.3.1-1 (0..28), 1: 256QAM Table 5.1.3.1-2 (0..27) */
    int    mcs;            /* MCS 索引 */
    int    n_prb;          /* 分配 PRB 数 (1..273) */
    int    n_sym;          /* PDSCH 符号数 (默认 12, 含 1 个 DM-RS 符号) */
    int    n_dmrs_prb;     /* 每 PRB DM-RS RE 数 (Type 1 单端口默认 6, 双端口 6) */
    double scs_khz;        /* 子载波间隔 kHz (15, 30, 60, 120) */
    int    n_rx;           /* 接收天线数: 1, 2, 4 */
    int    n_layers;       /* 空间复用层数: 1, 2 */
    int    n_id;           /* 小区 ID / 加扰 ID */
    int    rv;             /* 冗余版本 0, 1, 2, 3 */
    double snr_db;         /* 链路级每接收天线平均 SNR (dB) */

    /* 可选有色空间干扰注入 (用于验证 Fused NE 色噪声检测 + IRC 白化增益!) */
    double interf_inr_db;  /* <= -90 关闭; 例如 10.0 表示 10 dB 定向同频干扰 */
    double interf_aoa_rad; /* 干扰到达方位角 (rad) */
    int    interf_rb_start;/* 局部干扰起始 RB (<0 表示全带) */
    int    interf_rb_count;/* 局部干扰 RB 数量 */

    /* 接收机算法可插拔开关 (核心教学对照旋钮) */
    int    ce_mode;        /* NrCeMode */
    int    ne_mode;        /* NrNeMode */
    int    eq_mode;        /* MimoAlgo: MIMO_ALG_ZF / MIMO_ALG_MMSE / MIMO_ALG_RML */
    int    mrc_en;         /* 1 = 关闭 IRC 空间白化, 强制退化为 MRC */
    int    rawce_fixed;    /* 1 = 启用 融合基带 RAWCE 定点解扰 (×181 >> 8) */
    int    llr_s8_3;       /* 1 = 启用 融合基带 PDS-MIMO LLR S(8,3) 量化 */
    int    remove_tau0;    /* 1 = 启用首径定时同步 (默认 1; 设 0 可复现原版未同步相位卷绕 Bug!) */

    /* HARQ 与 LDPC 配置 */
    int    harq_mode;      /* NrHarqMode */
    int    max_retx;       /* 最大传输次数 (1..4, 默认 1) */
    int    ldpc_max_iter;  /* LDPC 最大迭代次数 (默认 25) */
    float  ldpc_offset;    /* Layered OMS offset (默认 0.5) */
    int    ldpc_q_bits;    /* 0 = 浮点; >0 = 定点信道 LLR 位宽 (如 4/6/8 bit) */
    int    ldpc_q_frac;    /* 定点小数位宽 (默认 2) */
    int    ldpc_algo;      /* NrLdpcAlgo: 0=OMS, 1=NMS, 2=MSA, 3=SPA */
    int    polar_algo;     /* 0=SC 连续消除, 1=CA-SCL (L=8 + CRC24C) */
    int    rat_mode;       /* 0=5G NR (30kHz/DM-RS/m-PSS/PCI 0..1007), 1=4G LTE (15kHz/CRS/ZC-PSS/PCI 0..503) */

    /* 真实射频/数字前端损伤与闭环补偿 (RF / DFE) */
    double ue_speed_kmh;   /* UE 移动速度 (km/h), 产生真实多普勒频移 f_d = v*f_c/c */
    double cfo_hz;         /* 载波频偏 CFO (Hz), 产生跨符号相位旋转与 ICI */
    int    cfo_comp_en;    /* 1 = 启用 CP粗+双DM-RS细 盲 CFO 估计与 NCO 补偿 */
    double sto_samples;    /* 符号定时偏移 STO (采样点, 支持小数采样), 产生频域相位斜坡 */
    int    sto_comp_en;    /* 1 = 启用 CP粗+DM-RS相位斜率细 STO 估计与频域去旋转补偿 */
    int    adc_bits;       /* 0 = 浮点; 6/8/10/12 = 真实 ADC 定点量化位宽 */

    int    snr_from_rt3;     /* 1 = 按 3D 射线追踪实测接收功率 P_rx - 3GPP 热底噪自动联动 SNR */
    int    pmi_precoding_en; /* 1 = 启用 3GPP TS 38.214 Type I / LTE Householder 闭环预编码 W */
    int    auto_ri_en;       /* 1 = 启用闭环自动 RI 降秩 (如纯LOS 4x4自动降秩至RI=2) */
    int    ptrs_en;          /* 1 = 启用 5G NR PT-RS 相位追踪参考信号消除 CPE */
    int    lte_crs_ic_en;    /* 1 = 启用 4G LTE 邻区同频 CRS 重构消除 (CRS-IC) */
    /* 真实射频前端模拟损伤 (RF Front-End Impairments) */
    double pa_ibo_db;        /* 0 = 理想线性功放; >0 = Rapp PA 输入回退 IBO (dB, 如 3..12) */
    int    cfr_en;           /* 1 = 启用 CFR 削峰降低 PAPR 后再过 PA */
    int    dpd_en;           /* 1 = 启用 DPD 数字预失真线性化功放 (与 RF DFE 闭环联动) */
    double phase_noise_dbc;  /* 0 = 无相噪; 负值如 -90 dBc/Hz @ 100 kHz 偏移 */
    double iq_gain_imb_db;   /* I/Q 幅度失配 (dB, 0=理想) */
    double iq_phase_imb_deg; /* I/Q 相位失配 (deg, 0=理想) */
    double noise_floor_dbm;  /* 0=按SNR自动推算; 负值如 -105..-65 dBm 直接配置接收端噪声总功率 */
    double oob_interf_dbm;   /* 0或<=-130关闭; 如 -75..-35 dBm 带外/邻道干扰功率 */
    double oob_interf_offset_mhz; /* 带外/邻道干扰中心频偏 (MHz, 如 +3.2 或 -3.2 MHz) */
    int    probe_sc;       /* 指定追踪的子载波索引 k (0..n_sc-1) */
    int    fault;          /* 教学故障注入 NrFault (0 = 无), 见 edu.h 的排障题库 */
    uint64_t seed;
} NrCfg;

/* 教学故障注入 (P7): 配置类故障由 nr_fault_apply_cfg 改写配置, 代码类故障在 nr_phy.c 对应位置分支; 只影响接收端 */
typedef enum {
    NR_FAULT_NONE = 0,
    NR_FAULT_TIMING_OFF,        /* 首径定时同步关闭 (remove_tau0 = 0) */
    NR_FAULT_CFO_COMP_OFF,      /* CFO 估计/补偿未使能 */
    NR_FAULT_STO_COMP_OFF,      /* STO 补偿未使能 */
    NR_FAULT_PTRS_OFF,          /* PT-RS 相位跟踪关闭 */
    NR_FAULT_IRC_OFF,           /* IRC 白化被旁路 (退化为 MRC) */
    NR_FAULT_LLR_SIGN,          /* LLR 符号约定取反 */
    NR_FAULT_LLR_SCALE,         /* LLR 缩放错 8 倍 (定点译码器饱和) */
    NR_FAULT_DESCR_CINIT,       /* 解扰 c_init 错一位 */
    NR_FAULT_IQ_SWAP,           /* 数据 RE I/Q 互换 */
    NR_FAULT_ADC_CLIP,          /* AGC 增益过大, ADC 削波 */
    NR_FAULT_NVAR_3DB,          /* 噪声方差估计偏大 3 dB */
    NR_FAULT_RV_ORDER,          /* 接收端 RV 顺序表错 (0,3,2,1) */
    NR_FAULT_HARQ_NO_COMBINE,   /* HARQ 软合并缓冲每次重传被清零 */
    NR_FAULT_LAYER_SWAP,        /* 两层 LLR 层序接反 */
    NR_FAULT_LDPC_ITER1,        /* LDPC 最大迭代数配成 1 */
    NR_FAULT_COUNT
} NrFault;
void        nr_fault_apply_cfg(NrCfg *cfg);   /* 配置类故障: 改写 cfg (代码类故障不改) */
const char *nr_fault_name(int fault);


/* 单子载波全链路逐级算子数值追踪 (用于任意指定子载波 k 的全过程可视化) */
typedef struct {
    int    valid;
    int    sc;                 /* 子载波索引 k (0 .. n_sc-1) */
    int    rb;                 /* 所在 PRB 索引 floor(k/12) */
    int    re_in_rb;           /* RB 内 RE 索引 k%12 */
    int    n_rx, n_lay, qm;
    float  freq_offset_mhz;    /* 相对中心载频偏移 (MHz) */
    int    rb_has_intf;        /* 该 RB 是否注入同频干扰 */
    int    rb_is_colored;      /* Fused NE 是否检测到色噪声 */

    /* Step 0: 发端原编码比特 -> 加扰 -> Gray-QAM 调制符号 & 真实 3D 信道 H_true(k) */
    uint8_t tx_coded_bits[16]; /* 加扰前编码比特 (最多 2层*8bit) */
    uint8_t scram_bits[16];    /* Gold 加扰序列比特 */
    float  tx_sym_re[2], tx_sym_im[2];
    float  h_true_re[4], h_true_im[4]; /* row-major [r*2 + l] */

    /* Step 1: 过信道 + 噪声/干扰 -> RF/DFE (CFO 旋转 + ADC 量化) */
    float  y_ch_re[2], y_ch_im[2];
    float  cfo_phi_rad;
    float  y_dfe_re[2], y_dfe_im[2];

    /* Step 2: ALL RAWCE (该 RB 最近 DM-RS 导频) */
    int    pil_sc;
    uint8_t pil_gold_i, pil_gold_q;
    float  pil_y_re[2], pil_y_im[2];
    float  pil_raw_re[4], pil_raw_im[4];

    /* Step 3: 信道估计 CE 输出 H_est(k) 及单子载波误差 */
    float  h_est_re[4], h_est_im[4];
    float  ce_nmse_db;

    /* Step 4: Fused NE 该 RB 噪声协方差 R_nn (平滑前 vs 最终) */
    float  rn_raw_00, rn_raw_11;
    float  rn_fin_00, rn_fin_01_re, rn_fin_01_im, rn_fin_11;

    /* Step 5: Cholesky 白化因子 L(rb) & 白化后 H_w = L^-1 H_est, y_w = L^-1 y_dfe */
    float  chol_l00, chol_l10_re, chol_l10_im, chol_l11;
    float  hw_re[4], hw_im[4];
    float  yw_re[2], yw_im[2];
    float  sc_cond_num;

    /* Step 6: PDS-MIMO 均衡输出 s_hat(k), Gray-QAM 折叠 LLR, 解扰 LLR & 硬判决比对 */
    float  s_hat_re[2], s_hat_im[2];
    float  sym_err_mag[2];
    float  llr_raw[16];        /* 均衡输出软 LLR (解扰前) */
    float  llr_descr[16];      /* Gold 解扰后送入 HARQ/LDPC 的软 LLR */
    uint8_t hard_bits[16];     /* 解扰后硬判决比特 (比对 tx_coded_bits) */
    /* 完整 4x4 MIMO 扩展探针 (供 4x2 / 4x4 教学公式与单子载波审计使用) */
    float  h_est4_re[16], h_est4_im[16];   /* row-major [r*4 + l] */
    float  rn4_re[16],    rn4_im[16];      /* 4x4 噪声协方差 R_nn */
    float  chol4_re[16],  chol4_im[16];    /* 4x4 Cholesky 下三角 L */
    float  s_hat4_re[4],  s_hat4_im[4];    /* 4 层均衡输出符号 */
} NrScProbe;

typedef struct {
    int    tbs;            /* 传输块大小 (bits) */
    int    qm;             /* 调制阶数比特数 2/4/6/8 */
    double code_rate;      /* 目标码率 R */
    int    bg;             /* LDPC Base Graph 1 或 2 */
    int    zc;             /* 提升因子 Zc */
    int    n_cb;           /* 码块数 C */
    int    crc_ok;         /* 1 = TB 正确 (CRC 通过且与发送比特一致) */
    int    crc_false_pass; /* 1 = CRC 通过但比特错误 (漏检, 已计为误块) */
    int    tx_used;        /* HARQ 实际传输次数 (1..max_retx) */
    int    bit_errors;     /* 译码后误比特数 */
    double ber;            /* 误比特率 */
    double bler;           /* 误块率 (单 TB 为 0/1, 平均模式为 0..1) */
    double throughput_mbps;/* 有效吞吐量 (Mbps, 计入 HARQ 重传与 CP/slot 时长) */
    double ce_mse_db;      /* 信道估计归一化均方误差 NMSE (dB) */
    double ne_est_var;     /* 估计噪声方差 (对比真值 10^(-snr/10)) */
    double avg_iters;      /* LDPC 平均译码迭代次数 */
    NeDiagInfo ne_diag;    /* Fused NE 色噪声诊断信息 */
    int    n_const;        /* 捕获的均衡后星座样本数 (<=256) */
    float  const_i[256];   /* 真实均衡后 I 路星座点 */
    float  const_q[256];   /* 真实均衡后 Q 路星座点 */
    double evm_pct;        /* 实测均衡后 EVM (%) */
    double post_sinr_db;   /* 实测均衡后有效 SINR (dB) */
    /* 每环节可视化数组 (供原生 OpenGL 前端实时绘制) */
    int    n_sc_vis;       /* 频域可视化子载波数 (<=128) */
    float  h_true_mag[128];/* 真实信道 |H(f)| */
    float  h_est_mag[128]; /* 估计信道 |H_hat(f)| */
    unsigned char const_err[256]; /* 星座硬判决错误标记 */
    float  llr_hist_x[24]; /* LDPC 输入 LLR 直方图中心 */
    int    llr_hist_y[24]; /* LDPC 输入 LLR 直方图计数 */
    int    conv_wts[32];   /* LDPC 迭代伴随式重量收敛曲线 */
    int    conv_n;
    int    n_rb_vis;       /* 逐 RB 噪声估计可视化数量 (<=24) */
    float  ne_rb_var[24];  /* 每 RB 估计噪声对角功率 (dB) */
    unsigned char ne_rb_interf[24]; /* 1 = 检测到色噪声/强干扰 RB */
    /* 各算法环节实时公式中间变量 (供公式透视可视化) */
    uint32_t rawce_cinit;  /* DM-RS Gold LFSR c_init */
    float  pil0_raw_re, pil0_raw_im; /* 首导频 RAWCE 解扰复值 */
    float  pil0_est_re, pil0_est_im; /* 首导频 CE 滤波后复值 */
    float  ne_rn00, ne_rn01_re, ne_rn01_im, ne_rn11; /* RB0 真实 2x2 噪声协方差 R_nn */
    float  ne_rho_off;     /* 非对角空间相关系数 |R01|/sqrt(R00*R11) */
    float  llr_min, llr_max, llr_mean_abs, llr_clip_pct; /* LLR 动态范围与定点截断率(%) */

    /* 真实接收机全链路深度观测数据 (DFE / 时域 / 频域 / 均衡前 / 闭环 CSI) */
    float  td_i[128], td_q[128];   /* 真实时域 OFDM 基带 I/Q 采样 (含多径/CFO/ADC量化) */
    float  cp_corr[64];            /* 真实 CP 滑窗自相关定时同步峰曲线 (0..1) */
    float  rx_psd_db[128];         /* 真实接收信号功率谱密度 PSD (dB) */
    float  ce_cir_db[32];          /* DFT-RAWCE 时域 IFFT 脉冲响应功率谱 (dB) */
    float  pre_eq_i[128], pre_eq_q[128]; /* 均衡前原始接收星座 I/Q */
    float  sc_sinr_db[128];        /* 逐子载波后均衡有效 SINR (dB) */
    float  grid_pwr[14 * 24];      /* 14符号 x 24PRB 时频资源栅格功率/状态图 */
    float  papr_db;                /* 实测时域 OFDM 峰均比 PAPR (dB) */
    float  doppler_hz;             /* 多普勒频移 f_d (Hz) */
    float  cfo_est_hz;             /* 盲估计 CFO (Hz) */
    float  cfo_res_hz;             /* 补偿后残余频偏 (Hz) */
    float  adc_sqnr_db;            /* ADC 量化信噪比 SQNR (dB) */
    float  adc_clip_pct;           /* ADC 削波饱和比例 (%) */
    int    csi_cqi;                /* 闭环上报 3GPP 4-bit CQI (0..15) */
    int    csi_ri;                 /* 闭环上报 Rank Indicator (1..2) */
    int    csi_rec_mcs;            /* 推荐自适应调制编码 MCS */

    /* 算法手册全模块真实 C11 中间遥测 (RAWCE / Cholesky / CTP定点指数 / PDCCH ET & Polar FA) */
    float  rawce_rssi_dbm;         /* ALL RAWCE 导频带内 RSSI (dBm) */
    float  chol_l00, chol_l10_re, chol_l10_im, chol_l11; /* 2x2 Cholesky 白化因子 L */
    float  mimo_cond_num;          /* 信道矩阵条件数 kappa(H) */
    int    ctp_shift_r;            /* CTP-MIMO 动态指数追踪右移位数 (偶数) */
    int    ctp_exp_out;            /* CTP-MIMO 输出公共指数 */
    int    pdcch_et_triggered;     /* NR Candi-SNR 早停是否触发 */
    int    pdcch_et_branch;        /* 早停分支: 0无 1干扰A 2非干扰B1 3非干扰B2 */
    float  pdcch_et_cr_eq;         /* 免除法等效码率 K >> log2(AL) */
    int    pdcch_polar_mode;       /* 0=Puncturing, 1=Shortening, 2=Repetition */
    int    pdcch_polar_N;          /* Polar 母码长 N */
    int    pdcch_fa_ibc;           /* FA Checker 虚警不一致比特数 IBC */
    int    pdcch_crc_ok;           /* 1 = PDCCH 独立 DCI Polar 译码 CRC24C 通过 */
    int    pdcch_bit_errors;       /* PDCCH DCI 译码误比特数 */
    /* 3GPP TS 38.211 SSB 小区搜索 (PSS/SSS) + van de Beek 三曲线 + 发端分段/环形缓冲遥测 */
    float  pss_corr[3];    /* PSS 3 组 m-序列相关峰 (N_ID^(2) = 0, 1, 2) */
    int    pss_nid2_est;   /* 检测出的 N_ID^(2) */
    int    sss_nid1_est;   /* 检测出的 N_ID^(1) */
    int    pci_est;        /* 检测出的物理小区 ID = 3*N_ID^(1) + N_ID^(2) */
    int    pci_ok;         /* 1 = 与配置 n_id 完全一致 */
    float  cp_gamma[64];   /* van de Beek 共轭相关幅值 |gamma(d)| */
    float  cp_phi[64];     /* van de Beek 窗口能量归一化 Phi(d) */
    float  cp_phase_rad;   /* 峰值处相角 angle(gamma(d*)) -> 小数倍频偏 FFO */
    int    tx_cb_k;        /* LDPC 编码信息位长 K = Kb * Zc */
    int    tx_cb_kp;       /* 码块实际有效比特 K' (含 CRC24B, 不含 Filler) */
    int    tx_cb_ncb;      /* 环形缓冲区长度 N_cb = (nb-2)*Zc */
    int    tx_rm_k0[4];    /* RV0/RV1/RV2/RV3 在环形缓冲区中的起始读指针 k_0 */
    int    rat_mode;       /* 实际运行制式: 0=5G NR, 1=4G LTE */
    int    n_layers_used;  /* 实际运行 MIMO 层数: 1, 2, 4 */
    NrScProbe sc_probe;            /* 指定子载波 k 的全链路逐级算子追踪 */
    /* 教学增强遥测: 奇异值 / 逐RB块浮点 / Polar比特图 / HARQ逐次LLR能量 */
    float  singular_s1, singular_s2;
    float  singular_s[4];          /* 真实 1..4 阶 Jacobi SVD 奇异值 σ1 >= σ2 >= σ3 >= σ4 */
    int    ctp_rb_shift_r[24];
    int    ctp_rb_exp_hw[24];
    uint8_t polar_bit_role[256];   /* 0=冻结 1=信息 2=打孔/缩短 3=FA错位 */
    float  harq_tx_llr_abs[4];     /* HARQ 第 1..4 次传输合并后均绝对 LLR */
    uint8_t harq_tx_crc[4];        /* HARQ 第 1..4 次传输 CRC 状态 */

    /* 真实接收机两级同步估计 (CFO / STO) 与 2D 频域/时域信道插值系数遥测 */
    float  cfo_coarse_hz;          /* CP 自相关 (Moose/van de Beek) 粗频偏估计 (Hz) */
    float  cfo_fine_hz;            /* 双 DM-RS 符号 (l=2,11) 细频偏估计 (Hz) */
    float  cfo_sym_phase_raw[14];  /* 14 符号未补偿相位旋转轨迹 (rad) */
    float  cfo_sym_phase_comp[14]; /* 14 符号 NCO 补偿后残余相位轨迹 (rad) */
    int    sto_cp_peak_idx;        /* 真实 CP 滑窗自相关峰值索引 (0..63) */
    float  sto_coarse_samp;        /* CP 粗定时偏移估计 (samples) */
    float  sto_fine_samp;          /* DM-RS 频域相位斜率细定时估计 (samples) */
    float  sto_est_ns;             /* 细定时偏移估计 (ns) */
    float  sto_res_samp;           /* 补偿后残余定时偏移 (samples) */
    int    sto_phase_n;            /* 相位斜坡可视化点数 (<=64) */
    float  sto_phase_raw[64];      /* 补偿前导频相位斜坡 (rad, 解卷绕) */
    float  sto_phase_comp[64];     /* 补偿后导频相位斜坡 (rad, 解卷绕) */
    int    ce_w_n;                 /* 频域插值窗内导频数 (<=12) */
    int    ce_w_target_sc;         /* 插值系数追踪的目标子载波 k */
    int    ce_w_pil_sc[12];        /* 窗内各导频子载波索引 */
    float  ce_w_lmmse[12];         /* 频域 Wiener/LMMSE 插值系数 */
    float  ce_w_linear[12];        /* 频域 Linear 线性插值系数 */
    float  ce_w_sinc[12];          /* 频域 Windowed-Sinc (DFT等效) 插值系数 */
    float  ce_tau_rms_est_ns;      /* CIR 估计均方根时延扩展 tau_rms (ns) */
    float  ce_coh_bw_mhz;          /* 估计信道相干带宽 B_c (MHz) */
    float  ce_wt_d0[14];           /* 14 符号 Jakes-Wiener 时域插值系数 (前导 DM-RS l=2) */
    float  ce_wt_d1[14];           /* 14 符号 Jakes-Wiener 时域插值系数 (附加 DM-RS l=11) */

    /* 3GPP TS 38.214 Type I 单面板 PMI 码本搜索与闭环预编码遥测 */
    int    csi_pmi;                /* 最优 PMI 码字索引 (Rank-1: 0..3, Rank-2: 0..1) */
    float  csi_pmi_gain_db;        /* 最优 PMI 相对无预编码的波束赋形/容量增益 (dB) */
    float  csi_pmi_sinr_db[4];     /* 4 个 Rank-1 PMI 码字各自的等效 SINR (dB, 供柱状图对比) */
    float  csi_pmi_w_re[4];        /* 选中预编码矩阵 W 实部 (row-major 2x2) */
    float  csi_pmi_w_im[4];        /* 选中预编码矩阵 W 虚部 (row-major 2x2) */
    float  csi_pmi_w4_re[16];      /* 4Tx 选中预编码矩阵 W 实部 (row-major 4x4) */
    float  csi_pmi_w4_im[16];      /* 4Tx 选中预编码矩阵 W 虚部 (row-major 4x4) */
    int    auto_ri_dropped;        /* 1 = 闭环自动 RI 触发降秩 */
    float  pa_aclr_db;             /* 功放非线性带外邻道泄漏比 ACLR (dB) */
    float  cpe_est_deg;            /* PT-RS 估计公共相位误差 CPE (deg) */
    float  ici_power_db;           /* 多普勒引起的子载波间干扰 ICI 功率 (dB) */
    float  lte_crs_ic_gain_db;     /* LTE CRS-IC 消除邻区导频碰撞带来的等效增益 (dB) */
    /* 真实 256 点过采样 Hann 窗 Welch FFT 接收端频谱 (dBm/bin, FFT-shift -Fs/2..+Fs/2) */
    float  rx_psd_256_dbm[256];
    float  rx_psd_span_mhz;        /* 频谱仪总跨度 Span (MHz) */
    float  rx_psd_obw_mhz;         /* 信号占用带宽 OBW (MHz) */
    float  rx_psd_noise_dbm;       /* 频谱仪每 bin 实测噪声底噪 (dBm) */
    float  aclr_left_db;           /* 左邻道泄漏比 ACLR-L (dB) */
    float  aclr_right_db;          /* 右邻道泄漏比 ACLR-R (dB) */
    /* 统计口径 (nr_run / nr_run_avg / nr_run_until 填写) */
    int    n_tb_run;               /* 实际仿真的 TB 数 */
    int    n_tb_err;               /* 其中 CRC 失败的 TB 数 */
    double bler_ci_lo;             /* BLER 95% Wilson 置信区间下界 */
    double bler_ci_hi;             /* BLER 95% Wilson 置信区间上界 */
} NrResult;

#define NR_SWEEP_PTS 7
typedef struct {
    int   valid;
    float snr_db[NR_SWEEP_PTS];
    float bler_irc[NR_SWEEP_PTS];
    float bler_mrc[NR_SWEEP_PTS];
    float bler_q6[NR_SWEEP_PTS];
    float nmse_lmmse[NR_SWEEP_PTS];
    float nmse_ls[NR_SWEEP_PTS];
    /* bler_irc 的 95% Wilson 置信区间与样本量 (GUI 画误差棒) */
    float bler_irc_lo[NR_SWEEP_PTS];
    float bler_irc_hi[NR_SWEEP_PTS];
    int   n_tb_irc[NR_SWEEP_PTS];
} NrSweepResult;


/* 默认配置 (30 kHz, 12 PRB, MCS 14, 1x1, LMMSE CE, Fused NE, MMSE EQ) */
void nr_default_cfg(NrCfg *cfg);

/* 3GPP 标准基础算子 (供单测与教学实验直接调用) */
int      nr_mcs_lookup(int table, int mcs, int *qm_out, double *rate_out);
int      nr_tbs(int n_prb, int n_sym, int n_dmrs_prb, int x_overhead,
                int qm, double rate, int n_layers);
int      nr_pick_bg(int tbs_a, double rate);
uint32_t nr_crc16(const uint8_t *bits, int n);
uint32_t nr_crc24a(const uint8_t *bits, int n);
uint32_t nr_crc24b(const uint8_t *bits, int n);

/* 3GPP TS 38.211 §5.1.3-5.1.5 严格 Gray 映射 + 偶I/奇Q 调制与精确 Max-Log LLR */
void nr_mod_map(const uint8_t *bits, int n_sym, int qm, float *sI, float *sQ);
void nr_demod_maxlog(const float *rI, const float *rQ, const float *var_axis,
                     int n_sym, int qm, float *llr_out);

/* 单 TB 仿真与多 TB 统计平均 (内部复用 NrLdpc 图结构, 无 64 TB 上限!) */
int nr_run(const NrCfg *cfg, const PathList *pl, NrResult *out);
int nr_run_avg(const NrCfg *cfg, const PathList *pl, int n_tb, NrResult *out);
int nr_sweep_snr(const NrCfg *base_cfg, const PathList *pl, NrSweepResult *out);

/* ---------- 统计: BLER 置信区间与停止规则 ----------
 * Wilson score 区间: k 次错误 / n 次试验, z = 1.96 对应 95%。n = 0 时返回 [0, 1]。 */
void nr_wilson_ci(int k, int n, double z, double *lo, double *hi);
/* 按批运行直到 CRC 错误数 >= min_err 或 TB 数 >= max_tb (先到者为准), 至少 min_tb 个 TB。
 * TB i 的种子与 nr_run_avg(cfg, n_tb>i) 中第 i 个 TB 完全相同, 所以 nr_run_until(min_err=0, max_tb=N)
 * 与 nr_run_avg(N) 仿真的是同一组 TB: 错误计数与 BLER 完全一致, 其余均值只差浮点求和顺序。 */
int nr_run_until(const NrCfg *cfg, const PathList *pl, int min_err, int min_tb, int max_tb, NrResult *out);

/* ---------- 探针: 逐级中间结果导出 (信道估计 / 均衡 / LLR) ----------
 * nr_run_probe 与 nr_run 走同一条代码路径, 只是在首次传输 (tx = 0) 的各级输出处回调 sink。
 * 已登记的探针 (名称, dtype, 形状):
 *   ce.h_true    C64 [n_sc, n_rx, n_lay]   真实频域信道 (含 STO 等效相位)
 *   ce.h_est     C64 [n_sc, n_rx, n_lay]   信道估计输出
 *   eq.x_tx      C64 [n_data_re, n_lay]    发端调制符号 (参考)
 *   eq.s_hat     C64 [n_data_re, n_lay]    MIMO 均衡/检测输出
 *   llr.raw      F32 [G]                   解扰前比特 LLR (正值倾向 0)
 *   llr.descr    F32 [G]                   解扰后比特 LLR (送入解速率匹配)
 *   llr.tx_bits  U8  [G]                   解扰后应得的发端编码比特 (参考)
 * dtype 取值同 em3d/npy.h 的 Em3dNpyType。 */
typedef void (*NrProbeFn)(void *user, const char *name, int dtype, int ndim, const int *shape, const void *data);
typedef struct {
    NrProbeFn fn;
    void     *user;
} NrProbeSink;
int nr_run_probe(const NrCfg *cfg, const PathList *pl, const NrProbeSink *sink, NrResult *out);
/* 便捷封装: 每个探针写成 dir/<name>.npy, 并写 dir/meta.json (git、配置哈希、种子、完整配置) */
int nr_run_dump_npy(const NrCfg *cfg, const PathList *pl, const char *dir, NrResult *out);

/* ---------- 配置: 字段表、JSON 读写、配置哈希 (实现在 nr_cfg.c) ---------- */
int         nr_cfg_field_count(void);
const char *nr_cfg_field_name(int i);
int         nr_cfg_field_layout(int i, size_t *off, size_t *size);
int         nr_cfg_set(NrCfg *cfg, const char *key, double value);          /* 0 = 成功 */
int         nr_cfg_set_str(NrCfg *cfg, const char *key, const char *value); /* 枚举名或数字文本 */
int         nr_cfg_get(const NrCfg *cfg, const char *key, double *value);
/* 用 JSON object 覆盖 cfg 中出现的字段; 未知字段、类型或范围错误返回 -1 并写 err */
int         nr_cfg_from_json(NrCfg *cfg, const Em3dJsonNode *obj, char *err, size_t err_cap);
/* 规范化 JSON (字段表顺序, 枚举写名称, 浮点最短往返); 返回所需长度 (不含 NUL), 用法同 snprintf。
 * indent = NULL 时输出单行紧凑格式 (配置哈希即对该文本做 FNV-1a 64) */
size_t      nr_cfg_to_json(const NrCfg *cfg, char *buf, size_t cap, const char *indent);
uint64_t    nr_cfg_hash(const NrCfg *cfg);
uint64_t    em3d_hash64(const void *data, size_t len);
void        em3d_fmt_double(char *buf, size_t cap, double v);
/* 脚本绑定辅助: 结构体大小 ("NrCfg" / "NrResult" / "PathList") 与结果标量按名读取 */
size_t      em3d_sizeof(const char *type_name);
int         nr_result_get(const NrResult *res, const char *key, double *value);
int nr_export_sc_probe_md(const NrResult *res, const char *md_path, const char *csv_path);
/* 3GPP TS 38.214 4端口 Type I 码本 & LTE TS 36.211 4Tx Householder 码本生成 */
void nr_pmi_codeword_4tx(int is_lte, int rank, int pmi, C2 W[16]);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_NR_PHY_H */
