#ifndef ENGINE_H
#define ENGINE_H

#include <windows.h>
#include "map.h"

typedef struct {
    V2     tx;          /* 发射机位置 (m) */
    double freq_ghz;
    double tx_dbm, tx_gain, rx_gain;
    int    nrays, max_ref, max_trans;
    int    pol;         /* 0 = 垂直极化 (TE, E 垂直入射面), 1 = 水平极化 (TM) */
    int    coherent;    /* 1 = 相干叠加(含相位), 0 = 功率叠加 */
    int    spread3d;    /* 1 = 3D 球面扩展 1/L^2, 0 = 2D 柱面扩展 1/L */
    double capture;     /* 接收管半径系数 */
    double thresh_db;   /* 射线幅度剪枝门限 (dB) */
} RtConfig;

typedef struct {
    V2     *pt;
    double *pl;     /* 路径损耗 dB, NAN = 无信号 */
    double *dist;   /* 距 Tx 的直线距离 m */
    double *prx;    /* 接收功率 dBm */
    int    *nray;   /* 贡献射线数 */
    int     n, cap;
} RxSet;

typedef struct {
    float ax, ay, bx, by, db;
    unsigned char depth;
} VizSeg;

typedef struct {
    VizSeg      *seg;
    int          cap;
    volatile LONG nseg;   /* 已发布数量, 单生产者/单消费者 */
} VizBuf;

typedef struct {
    int    nvalid;
    double coverage;              /* 有信号接收点比例 */
    double pl_mean, pl_min, pl_max;
    double fspl_mean;
    double fit_n, fit_pl0, fit_sigma;   /* PL = PL0 + 10*n*log10(d) */
    double elapsed_ms;
    long long nodes, hits;
} RtStats;

typedef struct Sim Sim;

Sim    *sim_create(const World *wd, const RtConfig *cfg);
void    sim_destroy(Sim *s);
void    sim_set_rx_route(Sim *s, V2 a, V2 b, int nsample);
void    sim_set_rx_grid(Sim *s, int res);
void    sim_run(Sim *s, volatile LONG *cancel);
RxSet  *sim_rx(Sim *s);
VizBuf *sim_viz(Sim *s);
const RtStats *sim_stats(Sim *s);
double  sim_fspl(const Sim *s, double d);

#endif