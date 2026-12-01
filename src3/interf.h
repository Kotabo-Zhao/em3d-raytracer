#ifndef INTERF_H
#define INTERF_H

#include "rt3.h"
#include "scene.h"

/* 多发射机干扰与 SINR 分析。
 * 对每个发射机独立跑一次射线追踪, 再在接收点上做同频干扰合成。 */

typedef struct {
    V3    pos;          /* 发射机位置 (m, Z 向上) */
    float freq_ghz;     /* 载频 */
    float tx_dbm;       /* 发射功率 */
    float tx_gain;      /* 天线增益 dBi */
    int   id;           /* 标识 (仅用于回传, 不参与计算) */
} TxSite;

typedef struct {
    float bw_mhz;         /* 信道带宽 MHz */
    float noise_fig_db;   /* 接收机噪声系数 dB */
    float sinr_thresh_db; /* 覆盖判据门限 dB */
} InterfCfg;

typedef struct {
    float *sinr_db;        /* 每接收点 SINR dB; 无信号为 NAN */
    float *se;             /* 频谱效率 log2(1+SINR) bps/Hz; 无信号为 NAN */
    int   *server;         /* 最佳服务发射机在 sites[] 中的下标; 无信号为 -1 */
    float *prx_best_dbm;   /* 最佳服务发射机的接收功率 dBm */
    int    n;

    float  noise_dbm;      /* 热噪声底 */
    float  coverage;       /* SINR >= 门限的接收点比例 */
    float  sinr_mean;      /* 有效点均值 (线性域平均后转 dB) */
    float  sinr_p5;        /* 5 百分位 (小区边缘) */
    float  sinr_p50;
    float  sinr_p95;
    float  se_mean;        /* 有效点频谱效率均值 */
    int    nvalid;
} InterfResult;

/* 热噪声底 dBm = -174 + 10*log10(bw_mhz*1e6) + noise_fig_db。
   非法带宽返回 NAN。 */
float interf_noise_dbm(const InterfCfg *cfg);

/* 主入口。rx 提供接收点几何 (pt/n/dist), 由调用方用 rt3_rx_grid/rt3_rx_route 生成。
   内部对每个 site 建 Rt3 并 run, 取 prx。返回 0 成功, 非 0 失败。
   out 由调用方提供且已清零, 内部为其分配数组; 用 interf_free 释放。 */
int interf_compute(const Scene *sc, const TxSite *sites, int nsites,
                   const Rx3 *rx, const InterfCfg *cfg, InterfResult *out);

void interf_free(InterfResult *r);

#endif