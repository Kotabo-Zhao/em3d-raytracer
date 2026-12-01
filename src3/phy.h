#ifndef PHY_H
#define PHY_H

#include "rt3.h"

/* 物理层 BER 仿真。
 * 两条独立路径互相验证: 解析理论公式 + 蒙特卡洛比特级仿真。
 * 并可由射线追踪的多径 CIR (PathList) 驱动 OFDM 每子载波 SNR → BER。 */

typedef enum {
    MOD_BPSK = 0,
    MOD_QPSK,
    MOD_16QAM,
    MOD_64QAM,
    MOD_256QAM,
    MOD_COUNT
} Modulation;

/* 每符号比特数 k = log2(M); 非法 mod 返回 NAN */
float phy_bits_per_sym(int mod);

/* 调制阶数 M; 非法 mod 返回 0 */
int phy_mod_order(int mod);

/* 名称 (宽字符串, 供 UI), 非法 mod 返回 L"?" */
const wchar_t *phy_mod_name(int mod);

/* Q 函数 = 0.5*erfc(x/sqrt(2)) */
float phy_qfunc(float x);

/* ---- 解析理论 BER ---- */
/* AWGN 下每比特信噪比 ebn0_db 对应的理论 BER。
   BPSK/QPSK: Q(sqrt(2*gb))
   方形 M-QAM (k=log2 M): (4/k)*(1-1/sqrt(M)) * Q(sqrt(3*k*gb/(M-1)))
   非法输入返回 NAN。 */
float phy_ber_awgn(int mod, float ebn0_db);

/* Rayleigh 衰落下的理论 BER。
   BPSK/QPSK 精确: 0.5*(1 - sqrt(g/(1+g))), g = 平均 Eb/N0 线性值
   M-QAM: 用 AWGN 公式在 Rayleigh 分布上的积分近似 (注明所用近似)。
   非法输入返回 NAN。 */
float phy_ber_rayleigh(int mod, float ebn0_db);

/* ---- 蒙特卡洛比特级仿真 ---- */
typedef struct {
    int      mod;
    int      nbits;      /* 仿真比特数, 建议 >= 1e5 */
    unsigned seed;       /* 可复现 */
    int      fading;     /* 0 = AWGN, 1 = Rayleigh (每符号独立复高斯衰落) */
} PhyMcCfg;

/* 真实产生比特 → 星座映射 → 加噪(按 Eb/N0 定标) → 硬判决 → 统计误比特。
   返回 BER; 非法输入返回 NAN。同 seed 必须逐位可复现。 */
float phy_ber_mc(const PhyMcCfg *cfg, float ebn0_db);

/* ---- OFDM 链路 (由多径 CIR 驱动) ---- */
typedef struct {
    int   nsc;          /* 子载波数 */
    float scs_khz;      /* 子载波间隔 kHz */
    float cp_us;        /* 循环前缀长度 us */
    float noise_dbm;    /* 每子载波噪声功率 dBm */
    int   mod;
} OfdmCfg;

typedef struct {
    float *snr_db;      /* 每子载波 SNR dB */
    float *h_mag;       /* |H(f_k)| (归一化到总功率) */
    float *ber_sc;      /* 每子载波 BER */
    int    nsc;
    float  evm_pct;         /* 误差矢量幅度 % */
    float  ber;             /* 比特加权平均 BER */
    float  throughput_mbps; /* 有效吞吐 = 比特率 * (1-BER) */
    float  delay_spread_ns; /* RMS 时延扩展 */
    int    isi_free;        /* CP 是否覆盖最大附加时延 */
    float  snr_mean_db;
} OfdmResult;

/* H(f_k) = Σ_i a_i * exp(-j*2*pi*f_k*tau_i)，a_i 由 PathRec.amp_db/phase_rad 得到。
   f_k 为相对载频的基带偏移 (含直流子载波处理, 注明约定)。
   每子载波 SNR = |H(f_k)|^2 * P_total_lin / N_lin，再转 Eb/N0 = SNR/k 求 BER。
   返回 0 成功; 非法输入返回非 0 且 out 保持清零。 */
int phy_ofdm(const PathList *pl, const OfdmCfg *cfg, float tx_dbm, OfdmResult *out);
void phy_ofdm_free(OfdmResult *r);

#endif