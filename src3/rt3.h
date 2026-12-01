#ifndef RT3_H
#define RT3_H

#include <windows.h>
#include "math3.h"
#include "scene.h"

typedef struct {
    V3    tx;
    float freq_ghz;
    float tx_dbm, tx_gain, rx_gain;
    int   nrays;          /* 球面均匀发射射线数 */
    int   max_ref, max_trans;
    int   pol;            /* 0 = 垂直极化(TE), 1 = 水平极化(TM) */
    int   coherent;       /* 1 = 相干叠加, 0 = 功率叠加 */
    float capture;        /* 接收管半径系数, 1.0 为能量守恒 */
    float thresh_db;      /* 幅度剪枝门限 */
    float rx_h;           /* 接收点离地高度 m */
    int   diffraction;    /* 1 = 启用单刃绕射 (ITU-R P.526), 填补阴影区 */
} Rt3Cfg;

typedef struct {
    V3    *pt;
    float *pl;            /* 路径损耗 dB, NAN = 无信号 */
    float *dist;
    float *prx;           /* dBm */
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
    volatile LONG nseg;   /* 已发布数量: 单生产者/单消费者 */
    int   nfill;          /* 生产者私有计数 */
} Viz3;

typedef struct {
    int   nvalid;
    float coverage;
    float pl_mean, pl_min, pl_max, fspl_mean;
    float fit_n, fit_pl0, fit_sigma;   /* PL = PL0 + 10*n*log10(d) */
    float elapsed_ms;
    long long nodes, hits;
} Rt3Stats;

typedef struct Rt3 Rt3;

Rt3 *rt3_create(const Scene *sc, const Rt3Cfg *cfg);
void rt3_destroy(Rt3 *r);
void rt3_rx_route(Rt3 *r, V3 a, V3 b, int nsample);
void rt3_rx_grid(Rt3 *r, int res, float h);
void rt3_run(Rt3 *r, volatile LONG *cancel);
Rx3 *rt3_rx(Rt3 *r);
Viz3 *rt3_viz(Rt3 *r);
const Rt3Stats *rt3_stats(Rt3 *r);
float rt3_fspl(const Rt3 *r, float d);

/* ---------------- 信道探针 ---------------- */
/* 记录到达单个接收点的全部多径分量, 用于 CIR / 时延扩展 / 角度扩展分析。 */
typedef struct {
    float tau_ns;        /* 绝对时延 ns = len_m / c * 1e9 */
    float len_m;         /* 总路径长 m */
    float amp_db;        /* 该径功率相对 1W 的 dB (含球面扩展与反射/透射损耗) */
    float phase_rad;     /* 相位 -k0*L (弧度, 已归一到 [-pi,pi]) */
    float aoa_az, aoa_el;/* 到达角: 方位/俯仰 (弧度, 世界坐标 Z 向上) */
    int   nref, ntrans;  /* 反射 / 透射次数 */
    int   ndiff;         /* 绕射次数 (0 或 1) */
} PathRec;

typedef struct {
    PathRec *p;
    int n, cap;
    V3  rx;
    float total_dbm;     /* 非相干总接收功率 dBm (含天线增益与发射功率) */
} PathList;

/* 对单个接收点做全射线追踪并记录所有命中径。out 由调用方提供, 内部会分配 p。
   与 rt3_run 使用同一套物理模型与接收管权重方案。 */
void rt3_probe(const Scene *sc, const Rt3Cfg *cfg, V3 rx, PathList *out);
void pathlist_free(PathList *pl);

#endif