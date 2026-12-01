#ifndef CHANNEL_H
#define CHANNEL_H

#include "rt3.h"

/* 多径信道统计量 (由 PathList 计算, 纯函数, 不依赖 GL) */
typedef struct {
    int   npath;            /* 有效径数 */
    float total_dbm;        /* 总接收功率 (非相干求和) */
    float strongest_dbm;    /* 最强径功率 */
    float k_factor_db;      /* K 因子 = 最强径 / 其余径功率和 */
    float mean_excess_ns;   /* 平均附加时延 (相对首径) */
    float rms_delay_ns;     /* RMS 时延扩展 */
    float max_excess_ns;    /* 最大附加时延 */
    float ang_spread_deg;   /* 方位角扩展 (功率加权 RMS, 度) */
    float coh_bw_mhz;       /* 相干带宽估计 ≈ 1/(5*sigma_tau) */
} ChanStats;

/* 计算统计量。pl 为空或无径时各字段置 0/NAN, 不崩溃。 */
void chan_stats(const PathList *pl, ChanStats *out);

/* CIR 时延分箱: 把各径功率按时延分箱累加(非相干), 输出每箱中心时延与功率 dBm。
   bin_ns <= 0 时自动选取 (max_excess/32 或 1ns)。返回实际箱数, 不超过 maxbin。
   tau/pdb 由调用方分配, 长度 >= maxbin。 */
int chan_cir_bins(const PathList *pl, float bin_ns, float *tau, float *pdb, int maxbin);

/* 功率-角度谱: 按方位角分箱 (0..360 度), 输出每箱功率 dBm。
   返回箱数 (<= maxbin)。ang/pdb 由调用方分配。 */
int chan_pas_bins(const PathList *pl, float *ang, float *pdb, int maxbin);

#endif