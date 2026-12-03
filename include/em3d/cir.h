/* cir.h — 射线追踪与物理层基带之间的零依赖信道冲击响应 (CIR) 契约 */
#ifndef EM3D_CIR_H
#define EM3D_CIR_H

#include "em3d/math3.h"

#ifdef __cplusplus
extern "C" {
#endif

#define EM3D_MAX_PATHS 128
#define EM3D_PATH_MAX_PTS 8

typedef struct {
    double delay_ns;     /* 绝对传播时延 (ns) */
    double amp_db;       /* 相对发射功率路径增益 (dB, <= 0, 含天线增益与路径损耗) */
    double phase_rad;    /* 总复信道相位 (rad, 含传播相位 + Fresnel反射/透射相移) */
    float  aoa_az;       /* 到达方位角 (rad, [-pi, pi]) */
    float  aoa_el;       /* 到达俯仰角 (rad, [-pi/2, pi/2]) */
    float  aod_az;       /* 出发方位角 (rad, [-pi, pi]) — 支撑 MIMO 发射阵列 */
    float  aod_el;       /* 出发俯仰角 (rad, [-pi/2, pi/2]) */
    int    nref;         /* 反射次数 */
    int    ntrans;       /* 透射(穿墙)次数 */
    int    ndiff;        /* 绕射次数 (ITU-R P.526 单刃绕射) */
    int    nscat;        /* 表面漫散射次数 (Lambertian) */
    int    npts;         /* 3D 完整折线顶点数 (TX -> 交互点... -> RX, 2..EM3D_PATH_MAX_PTS) */
    V3     pts[EM3D_PATH_MAX_PTS]; /* 3D 真实射线路径顶点坐标 (m) */
    float  xpd_db;       /* Dyadic TE/TM 极化传输矩阵涌现出的物理交叉极化鉴别度 (dB) */
} PathRec;

typedef struct {
    PathRec p[EM3D_MAX_PATHS];
    int     n;
    double  total_dbm;   /* 接收总功率 (dBm, 已包含 tx_dbm + tx_gain + rx_gain) */
    double  tx_dbm;      /* 发射功率 (dBm) */
    double  tx_gain_dbi; /* 发射天线增益 (dBi) */
    double  rx_gain_dbi; /* 接收天线增益 (dBi) */
    double  freq_ghz;    /* 载频 (GHz) */
    double  tau0_ns;     /* 首径到达时延 (ns), 用于基带定时同步 */
    V3      rx;          /* 接收点坐标 (m) */
} PathList;

#ifdef __cplusplus
}
#endif
#endif /* EM3D_CIR_H */
