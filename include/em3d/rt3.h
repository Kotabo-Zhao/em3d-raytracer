/* rt3.h — 3D 电磁射线追踪引擎 (跨平台 C11, 修复相干归一/相移/双扣损/绕射净空) */
#ifndef EM3D_RT3_H
#define EM3D_RT3_H

#include "em3d/platform.h"
#include "em3d/math3.h"
#include "em3d/scene.h"
#include "em3d/cir.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 传播机制任意组合位掩码 (prop_mask == 0 表示默认全开启以兼容旧调用) */
enum {
    RT3_PROP_LOS   = 1u << 0, /* 直达径 (LOS) */
    RT3_PROP_REFL1 = 1u << 1, /* 一阶反射 */
    RT3_PROP_REFL2 = 1u << 2, /* 二阶及高阶反射 */
    RT3_PROP_TRANS = 1u << 3, /* 建筑穿透传输 */
    RT3_PROP_DIFF  = 1u << 4, /* 棱角/屋顶绕射 */
    RT3_PROP_SCAT  = 1u << 5, /* 表面粗糙度漫散射 */
    RT3_PROP_ALL   = 0x3Fu
};

typedef struct {
    V3    tx;
    float freq_ghz;
    float tx_dbm, tx_gain, rx_gain;
    int   nrays;          /* 球面均匀发射射线数 */
    int   max_ref, max_trans;
    int   pol;            /* 0 = TE (垂直于入射面), 1 = TM (平行于入射面) */
    int   coherent;       /* 1 = 相干叠加, 0 = 功率叠加 */
    float capture;        /* 接收管半径系数, 1.0 为能量守恒 */
    float thresh_db;      /* 幅度剪枝门限 */
    float rx_h;           /* 接收点离地高度 m */
    int   diffraction;    /* 1 = 启用绕射 (兼容旧调用; 若 max_diff>0 以 max_diff 为准) */
    int   max_diff;       /* 绕射次数 (0=关, 1=单刃UTD/费马绕射, 2=双刃级联绕射) */
    unsigned prop_mask;   /* 传播机制自由组合掩码 (0 = RT3_PROP_ALL) */
    int   ant_pattern_38901; /* 1 = 启用 3GPP TR 38.901 65°/10° 扇区定向天线方向图 */
    float tx_az_deg;         /* 发射扇区水平指向方位角 (deg) */
    float tx_downtilt_deg;   /* 发射扇区电下倾角 (deg, 正值向下) */
} Rt3Cfg;

typedef struct {
    V3    *pt;
    float *pl;
    float *dist;
    float *prx;
    int   *nray;
    int    n, cap;
} Rx3;

typedef struct {
    float ax, ay, az, bx, by, bz, db;
    unsigned char depth;
} Seg3;

typedef struct {
    Seg3 *seg;
    int   cap;
    em3d_atomic_int nseg;
    int   nfill;
} Viz3;

typedef struct {
    int   nvalid;
    float coverage;
    float pl_mean, pl_min, pl_max, fspl_mean;
    float fit_n, fit_pl0, fit_sigma;
    float elapsed_ms;
    long long nodes, hits;
} Rt3Stats;

typedef struct Rt3 Rt3;

Rt3  *rt3_create(const Scene *sc, const Rt3Cfg *cfg);
void  rt3_destroy(Rt3 *r);
void  rt3_rx_route(Rt3 *r, V3 a, V3 b, int nsample);
void  rt3_rx_grid(Rt3 *r, int res, float h);
void  rt3_rx_points(Rt3 *r, const V3 *pts, int n);
void  rt3_run(Rt3 *r, em3d_atomic_int *cancel);
Rx3  *rt3_rx(Rt3 *r);
Viz3 *rt3_viz(Rt3 *r);
const Rt3Stats *rt3_stats(Rt3 *r);
float rt3_fspl(const Rt3 *r, float d);

/* 单点多径探针: 完整保留 Fresnel/透射复相移、AoA/AoD 与首径时延 tau0 */
void  rt3_probe(const Scene *sc, const Rt3Cfg *cfg, V3 rx, PathList *out);
/* 3GPP TR 38.901 Table 7.3-1 扇区定向天线相对增益 (dB, <= 0) */
float rt3_ant_gain_38901_db(float aod_az_rad, float aod_el_rad, float boresight_az_deg, float downtilt_deg);

/* Kouyoumjian-Pathak UTD 楔形极化绕射损耗 (dB): pol=0 软边界(TE), pol=1 硬边界(TM); wedge_n=2.0 为半平面, 1.5 为 90° 建筑直角 */
double rt3_utd_wedge_db(double d1, double d2, double lambda, double phi_in_rad, double phi_out_rad, double wedge_n, int pol);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_RT3_H */
