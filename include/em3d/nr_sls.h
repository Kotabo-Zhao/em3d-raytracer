/* nr_sls.h — 系统级仿真 (多小区, 下行, 满缓冲), 与链路级 nr_phy 通过 L2S 衔接; CLI / GUI / Python 共用
 *
 *   拓扑: 六边形站点 (n_rings = 1 → 7 站, 2 → 19 站), 每站 3 扇区 (方位 30° / 150° / 270°);
 *         wrap-around: 每条链路取 7 个平移副本中最近的一个 (19 站平移 D·(4, √3) 及其 60° 旋转, 7 站 D·(2.5, √3/2))
 *   传播: TR 38.901 §7.4 路损 (c38_pathloss_db) + LOS 概率 + 阴影 (逐 UE-站独立) + O2I (室内 UE, 低损建筑)
 *   天线: TR 36.814 / 38.901 Table 7.3-1 形式的 3D 扇区方向图, 水平/垂直 3 dB 波束宽度, 机械+电下倾
 *   关联: 按 RSRP (发射功率 + 天线增益 - 路损 - 阴影 - O2I) 选服务小区; 几何 SINR = 服务 / (Σ 其他 + 噪声), 100% 负载
 *   快衰落: 服务链路用 TDL (c38_tdl_fading_*) 时变频响, 逐子带取 |H|²; 干扰链路按平均功率 (教学简化)
 *   调度: RR / PF / Max-C/I, 逐子带分配; PF 度量 log2(1+SINR̂)/R̄, R̄ 指数平滑窗口 tc 个 TTI
 *   L2S: EESM 有效 SINR (β 随 MCS) → MCS 表 1 的 10% BLER 阈值 (nr_olla_default_thr) → logistic BLER → nr_tbs
 *        CQI 上报延迟 cqi_delay 个 TTI, 外环 OLLA (nr_olla_*) 修正
 * 坐标单位 m, 角度单位度。
 */
#ifndef EM3D_NR_SLS_H
#define EM3D_NR_SLS_H

#include <stdint.h>
#include "em3d/chan38901.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { NR_SCHED_RR = 0, NR_SCHED_PF = 1, NR_SCHED_MAXCI = 2 } NrSchedType;

/* 只含 int / double / uint64 字段, Python ctypes 按同样顺序镜像 (em3d_sizeof("NrSlsCfg") 校验) */
typedef struct {
    int      n_rings;        /* 1 → 7 站, 2 → 19 站 */
    int      wrap;           /* 1: wrap-around */
    int      scenario;       /* C38Scenario, 默认 UMa */
    int      ue_per_cell;    /* 每扇区平均 UE 数 (按站撒点, 3·ue_per_cell 个/站) */
    double   isd_m;          /* 站间距 */
    double   fc_ghz;
    double   h_bs, h_ut;
    double   min_d2d_m;      /* UE 与任何站的最小水平距离 */
    double   indoor_frac;    /* 室内 UE 比例 (O2I 低损) */
    int      shadow;         /* 1: 开阴影衰落 */
    int      n_prb, scs_khz; /* 带宽 = n_prb·12·scs */
    double   p_tx_dbm;       /* 每扇区总发射功率 */
    double   g_max_dbi;      /* 天线最大增益 */
    double   hpbw_h_deg, hpbw_v_deg, am_db, sla_v_db;
    double   tilt_deg;       /* 下倾 (正数向下) */
    double   nf_db;          /* UE 噪声系数 */
    /* 动态部分 */
    int      sched;          /* NrSchedType */
    int      n_tti;
    int      n_sb;           /* 子带数 (n_prb 均分, 余数给最后一个) */
    double   pf_tc;          /* PF 平均窗口 (TTI) */
    double   speed_kmh;
    int      tdl_model;      /* C38TdlModel */
    double   ds_ns;
    int      cqi_delay;      /* TTI */
    int      olla;           /* 1: 开 OLLA */
    double   bler_target;
    double   bler_slope_db;  /* logistic 宽度 */
    int      fast_fading;    /* 0: 关 (只看几何 SINR, 调试用) */
    uint64_t seed;
} NrSlsCfg;

void nr_sls_default(NrSlsCfg *c);   /* UMa 3.5 GHz, 19 站 wrap, ISD 500, 52 PRB @30 kHz, 46 dBm, 12° 下倾, PF */

typedef struct {
    int     n_site, n_cell, n_ue;
    double *site_xy;      /* [2·n_site] */
    double *ue_xy;        /* [2·n_ue] */
    int    *ue_site;      /* 撒点所在站 */
    int    *ue_indoor;
    int    *serving;      /* 服务小区 (= 站·3 + 扇区) */
    double *rsrp_dbm;     /* 服务小区 RSRP (总功率口径, 非每 RE) */
    double *geo_sinr_db;  /* 几何 SINR */
    double *gain_db;      /* [n_ue·n_cell] 耦合增益 = 天线增益 - 路损 - 阴影 - O2I */
    double *d2d_m;        /* [n_ue·n_site] wrap 后的水平距离 */
    int    *los;          /* [n_ue·n_site] */
    double *sf_db;        /* [n_ue·n_site] 阴影 (含 O2I 随机部分) */
    double *o2i_db;       /* [n_ue] 室内穿透损耗 (室外 0) */
    /* 动态结果 (nr_sls_run) */
    double *thr_mbps;     /* 每 UE 平均吞吐 */
    double *mean_mcs, *bler, *sched_frac;
    /* 汇总 */
    double  sinr_p5, sinr_p50, sinr_p95;
    double  cell_thr_mbps;   /* 平均每小区吞吐 */
    double  thr_p5_mbps, thr_p50_mbps;
    double  se_cell, se_edge; /* bit/s/Hz (每小区 / 5% UE) */
    double  jain;
    double  bler_avg, mcs_avg;
} NrSlsResult;

/* 只做撒点 + 大尺度 (几何 SINR); 分配的内存用 nr_sls_free 释放 */
int  nr_sls_drop(const NrSlsCfg *c, NrSlsResult *r);
/* 撒点 + TTI 循环 (调度 + L2S + OLLA) */
int  nr_sls_run(const NrSlsCfg *c, NrSlsResult *r);
void nr_sls_free(NrSlsResult *r);

/* 构件 (单测 / 教学直接调用) */
int    nr_sls_sites(int n_rings, double isd, double *xy, int cap);          /* 返回站数 */
int    nr_sls_wrap_shifts(int n_rings, double isd, double sh[7][2]);        /* 返回 7 (含零平移), 不支持返回 -1 */
double nr_sls_antenna_db(const NrSlsCfg *c, double theta_deg, double phi_deg);   /* phi 相对扇区方位, theta 天顶角 */
double nr_sls_eesm_db(const double *sinr_db, int n, double beta);          /* EESM 有效 SINR (dB) */
double nr_sls_eesm_beta(int mcs);                                           /* MCS 表 1 的 β (近似) */
double nr_sls_percentile(const double *v, int n, double p);                 /* p ∈ [0,1], 线性插值 */
double nr_sls_jain(const double *v, int n);
/* 网规闭环: 在 [t0, t1] 步长 dt 扫下倾, 以 obj (0: 5% 边缘吞吐, 1: 小区平均吞吐, 2: 5% 几何 SINR) 选最优;
   每点写 out[3·k] = (tilt, 5%边缘吞吐, 小区吞吐), 返回点数, *best 为最优下倾 */
int    nr_sls_tilt_sweep(const NrSlsCfg *c, double t0, double t1, double dt, int obj, double *out, int cap, double *best);

#ifdef __cplusplus
}
#endif
#endif
