/* channel.h — 多径信道统计与统一 CFR H(f) 生成 (支持定时同步 tau - tau0) */
#ifndef EM3D_CHANNEL_H
#define EM3D_CHANNEL_H

#include "em3d/cir.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int   npath;            /* 有效径数 */
    int   has_los;          /* 是否存在直达径 (nref==0 && ntrans==0 && ndiff==0) */
    float total_dbm;        /* 总接收功率 (非相干求和) */
    float strongest_dbm;    /* 最强径功率 */
    float k_factor_db;      /* 真实莱斯 K 因子 (仅当 has_los=1 时有效, 否则 NAN) */
    float dominant_ratio_db;/* 最强径 / 其余径功率和 (NLOS 也有定义) */
    float mean_excess_ns;   /* 平均附加时延 (相对首径) */
    float rms_delay_ns;     /* RMS 时延扩展 (ns) */
    float max_excess_ns;    /* 最大附加时延 (ns) */
    float ang_spread_deg;   /* 到达方位角 RMS 扩展 (度) */
    float coh_bw_mhz;       /* 50% 相干带宽 ≈ 1/(5*sigma_tau) (MHz) */
} ChanStats;

void chan_stats(const PathList *pl, ChanStats *out);
int  chan_cir_bins(const PathList *pl, float bin_ns, float *tau, float *pdb, int maxbin);
int  chan_pas_bins(const PathList *pl, float *ang, float *pdb, int maxbin);

/* 统一宽带频域响应 H(f_k) 生成器 (供 phy_legacy 与 nr_phy 共用):
 *  - remove_tau0 != 0 时减去首径到达时延 tau0 (模拟基带定时同步, 消除线性相位卷绕)
 *  - normalize_power != 0 时将 E[|H(f_k)|^2] 归一化为 1.0 (链路级仿真标准口径)
 *  - pl == NULL 或 pl->n == 0 时输出平坦 AWGN 信道 H(f_k) = 1 + j0
 */
void chan_cfr(const PathList *pl, int n_sc, double scs_hz,
              int remove_tau0, int normalize_power,
              float *hI, float *hQ);

/* 生成合成多径 CIR (如 3GPP TDL-A / TDL-C / 双径教学信道), 便于无场景独立实验 */
typedef enum {
    CHAN_PRESET_AWGN = 0,
    CHAN_PRESET_TWO_RAY,
    CHAN_PRESET_TDL_A_100NS,
    CHAN_PRESET_TDL_C_300NS
} ChanPreset;

void chan_make_preset(ChanPreset preset, double freq_ghz, uint64_t seed, PathList *out);


/* 多天线 MIMO 宽带频域信道矩阵 H(f_k) ∈ C^{n_rx × n_tx} 生成:
 * 利用射线追踪 PathList 中的 AoA (到达角) 与 AoD (出发角) 构造半波长 ULA 阵列导向矢量:
 *   H[k][r][t] = (1/norm) * Σ_i sqrt(p_i) * exp(j*(phi_i - 2π*f_k*(tau_i - tau0)))
 *                          * exp(-j*π*r*sin(aoa_az_i)*cos(aoa_el_i))
 *                          * exp(+j*π*t*sin(aod_az_i)*cos(aod_el_i))
 * 输出按 [sc * n_rx * n_tx + r * n_tx + t] 布局, 平均每元素功率归一为 1.0。
 */
void chan_cfr_mimo(const PathList *pl, int n_sc, double scs_hz,
                   int n_rx, int n_tx, int remove_tau0,
                   float *hI, float *hQ);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_CHANNEL_H */
