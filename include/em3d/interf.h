/* interf.h — 多小区同频干扰与 SINR 覆盖分析 (可配置射线参数) */
#ifndef EM3D_INTERF_H
#define EM3D_INTERF_H

#include "em3d/rt3.h"
#include "em3d/scene.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    V3    pos;
    float freq_ghz;
    float tx_dbm;
    float tx_gain;
    int   id;
} TxSite;

typedef struct {
    float bw_mhz;
    float noise_fig_db;
    float sinr_thresh_db;
    /* 以下射线追踪参数为 0 时使用默认值 (nrays=6000, max_ref=3, max_trans=2, diff=1) */
    int   nrays;
    int   max_ref;
    int   max_trans;
    int   diffraction;
} InterfCfg;

typedef struct {
    float *sinr_db;
    float *se;
    int   *server;
    float *prx_best_dbm;
    int    n;

    float  noise_dbm;
    float  coverage;
    float  sinr_mean;
    float  sinr_p5;
    float  sinr_p50;
    float  sinr_p95;
    float  se_mean;
    int    nvalid;
} InterfResult;

float interf_noise_dbm(const InterfCfg *cfg);
int   interf_compute(const Scene *sc, const TxSite *sites, int nsites,
                     const Rx3 *rx, const InterfCfg *cfg, InterfResult *out);
void  interf_free(InterfResult *r);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_INTERF_H */
