/* nr_rf.h — 射频与数字前端 (与 nr_phy.c 内置的 Rapp PA / 相噪 / IQ 损伤并列, CLI / GUI / Python 共用)
 *
 *   PA 记忆多项式: y[n] = Σ_k Σ_m a_{k,m} x[n-m] |x[n-m]|^{2k}   (k = 0,1,2 → 1/3/5 阶)
 *   DPD: 间接学习结构 (ILA), 后失真器 LS (列均衡 + 对角加载) 拟合后复制为预失真器, 迭代; DAC 满幅限幅
 *   相噪: 多极点/零点 PSD 模板 PSD(f) = PSD0 Π(1+(f/fz)^2) / Π(1+(f/fp)^2), 频域整形白噪声生成
 *   频率相关 IQ 失配: I/Q 两路不同 FIR + 增益/相位失配, 镜像抑制比 IRR(f)
 *   DC 偏置注入与均值估计去除 (DC 子载波置空); SFO: 三次 Lagrange 插值重采样, 相位-子载波斜率 LS 估计与补偿
 *   发射信道滤波 (Kaiser 窗 sinc), 接收 FFT 窗提前半个滤波器长度
 *   归一化 EVM (可选逐子载波 ZF 均衡) 与 ACLR (相邻同带宽信道功率比)
 * 复数一律为交错 float (re, im)。
 */
#ifndef EM3D_NR_RF_H
#define EM3D_NR_RF_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NR_MP_MAX_K 4   /* 非线性阶数个数 (1/3/5/7 阶) */
#define NR_MP_MAX_M 4   /* 记忆深度 */
typedef struct {
    int    K, M;                                  /* 阶数个数 (k = 0..K-1 对应 |x|^{2k}), 记忆深度 */
    double re[NR_MP_MAX_K][NR_MP_MAX_M], im[NR_MP_MAX_K][NR_MP_MAX_M];
} NrMemPoly;
/* 文献常用的 3 阶数 × 3 抽头记忆多项式 PA 例子 (Ding 等, 2004) */
void nr_pa_default(NrMemPoly *p);
/* 线性 (直通) 模型 */
void nr_mp_identity(NrMemPoly *p, int K, int M);
void nr_mp_apply(const NrMemPoly *p, const float *x, float *y, int n);

/* ILA DPD: 以目标线性增益 g 为参考, 迭代 n_iter 次; 输入 x 为期望发射信号 (已按回退缩放),
   返回 0 并写出预失真器 dpd; 每次迭代都用 pa 实测 (仿真) 输出重新拟合 */
/* DAC 满幅 (归一化幅度): Ding PA 模型在 |x| <= ~0.8 内单调可信, 链路回退以此为 0 dB 参考 */
#define NR_DAC_FULL_SCALE 0.8
/* 幅度限幅到 a_max (保相位), 返回被限幅的样点数 */
int  nr_dac_clip(float *x, int n, double a_max);
int  nr_dpd_train(const NrMemPoly *pa, const float *x, int n, int K, int M, int n_iter, double loading, NrMemPoly *dpd);

/* ---------- 相噪 ---------- */
#define NR_PN_MAX_PZ 4
typedef struct {
    const char *name;
    double psd0_dbc;                 /* f = 0 处 PSD (dBc/Hz) */
    int    n_p, n_z;
    double fp[NR_PN_MAX_PZ], fz[NR_PN_MAX_PZ];   /* 极点 / 零点频率 (Hz) */
} NrPnTemplate;
int                 nr_pn_template_count(void);
const NrPnTemplate *nr_pn_template(int i);   /* 0: 3.5 GHz 低相噪 LO, 1: 28 GHz 毫米波 LO, 2: 自由振荡 (单极点) */
double nr_pn_psd_dbc(const NrPnTemplate *t, double f_hz);
/* 积分 RMS 相位误差 (rad), 积分区间 [f_lo, f_hi] (双边) */
double nr_pn_rms_rad(const NrPnTemplate *t, double f_lo, double f_hi);
/* 生成 n 点 (2 的幂) 相位轨迹 phi[n] (rad), 采样率 fs */
int  nr_pn_generate(const NrPnTemplate *t, double fs, int n, uint64_t seed, double *phi);
void nr_apply_phase(const double *phi, float *x, int n);

/* ---------- IQ / DC / SFO ---------- */
#define NR_IQ_MAX_TAPS 5
typedef struct {
    double gain_db, phase_deg;                    /* Q 路相对 I 路的幅度 / 相位失配 */
    int    n_taps;
    double h_i[NR_IQ_MAX_TAPS], h_q[NR_IQ_MAX_TAPS];  /* I / Q 两路实系数 FIR (频率相关失配) */
    double dc_re, dc_im;                          /* DC 偏置 */
} NrIqImb;
void   nr_iq_default(NrIqImb *q);                 /* 理想 (单位冲激, 无失配, 无 DC) */
void   nr_iq_apply(const NrIqImb *q, const float *x, float *y, int n);
/* 等效 y = μ ⊛ x + ν ⊛ x*, 在归一化频率 f (周期/样点) 处的镜像抑制比 |μ(f)|² / |ν(-f)|² (dB) */
double nr_iq_irr_db(const NrIqImb *q, double f_norm);
/* DC 估计 (均值) 并原位去除, 返回估计值 */
void   nr_dc_remove(float *x, int n, double *dc_re, double *dc_im);
/* 采样频偏 ε (ppm): y(t) 在 t_n = n (1 + ε·1e-6) 处对 x 插值 (三次 Lagrange) */
void   nr_sfo_resample(const float *x, int n, double ppm, float *y);
/* 由各符号相对参考符号的相位斜率 slope_l = dφ/dk (rad/子载波) 过原点拟合 SFO: slope_l = 2π ε c_l / N,
   c_l 为该符号与参考符号 FFT 窗的样点间隔; 返回 ppm (|ε|·c·k_max/N 超过半周会卷绕) */
double nr_sfo_estimate_ppm(const double *slope, const double *c_center, int n_sym, int n_fft);

/* ---------- 指标 ---------- */
/* 归一化 EVM (%): ref / meas 为 n 个复符号; eq = 1 时按 n_sc 个子载波 (n = n_sym · n_sc) 逐子载波做 ZF 增益估计 */
double nr_evm_pct(const float *ref, const float *meas, int n, int n_sc, int eq);
/* Welch PSD (Hann, nfft, 50% 重叠) 写 psd[nfft] (中心化, 线性), 返回段数 */
int    nr_psd_welch(const float *x, int n, int nfft, double *psd);
/* ACLR: 主信道占用 [-bw/2, bw/2], 相邻信道中心 ±offset, 同带宽; 频率以 fs 归一; 输出下 / 上 ACLR (dB, 正数) */
int    nr_aclr_db(const float *x, int n, double bw_norm, double offset_norm, double *lower, double *upper);

/* 发射信道滤波: Kaiser(β=8) 窗 sinc 低通, 截止 fc_norm (以 fs 归一, 单边), 奇数抽头, 零相位, 原位 */
int    nr_tx_filter(float *x, int n, double fc_norm, int taps);

/* ---------- 发射机一次评估 (CLI rf-chain / GUI 共用) ---------- */
typedef struct {
    int    n_prb, osr;           /* PRB 数, 过采样倍数 (FFT = osr·12·n_prb 向上取 2 的幂) */
    double backoff_db;           /* PA 输入 RMS 相对 DAC 满幅 NR_DAC_FULL_SCALE 的回退 (dB) */
    int    dpd_en, dpd_iter;
    int    pn_template;          /* -1 = 无相噪 */
    NrIqImb iq;
    double sfo_ppm;
    int    sfo_comp;             /* 1 = 用 SFO 估计值做逐子载波相位补偿 */
    int    cpe_comp;             /* 1 = 逐符号公共相位误差补偿 (理想 PT-RS); 任一补偿开启时结果写 evm_comp_pct */
    uint64_t seed;
} NrRfChainCfg;
typedef struct {
    double evm_pct;              /* 逐子载波 ZF 均衡后的 EVM (%) */
    double clip_pct;             /* DAC 限幅样点占比 (%) */
    double aclr_lo_db, aclr_hi_db;
    double papr_db, pn_rms_deg, irr_db, dc_est_re, dc_est_im;
    double sfo_est_ppm;
    double evm_comp_pct;         /* SFO / CPE 补偿后的 EVM (均未开启时等于 evm_pct) */
    int    nfft;
} NrRfChainResult;
void nr_rf_chain_default(NrRfChainCfg *c);
/* psd_out 可为 NULL, 否则写 nfft_psd 点发射输出 (PA + 相噪 + IQ) PSD (dB, 中心化, 以 fs 归一) */
int  nr_rf_chain_run(const NrRfChainCfg *c, NrRfChainResult *r, double *psd_out, int nfft_psd);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_NR_RF_H */
