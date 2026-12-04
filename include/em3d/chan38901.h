/* chan38901.h — 3GPP TR 38.901 信道与传播模型 (与 channel.h / models.h 并列, 供链路、CLI、GUI 共用)
 *
 *   §7.4.1  路径损耗 (UMa / UMi-Street Canyon / RMa / InH-Office, LOS 与 NLOS) 与阴影衰落标准差
 *   §7.4.2  LOS 概率
 *   §7.4.3  O2I 穿透损耗 (低损/高损建筑, 车辆)
 *   §7.3    天线单元方向图 (Table 7.3-1) 与极化 (模型 2, 斜极化角 ζ), ULA/UPA 阵列
 *   §7.7.1  CDL-A..E: 簇 → 20 条射线 (Table 7.5-3 偏移), 随机耦合, XPR, 初相, 公式 7.5-22 的信道系数, 多普勒
 *   §7.7.2  TDL-A..E: 归一化时延 × DS, TDL-D/E 的 LOS (Rician) 首径与 K 因子
 *   时变衰落: 每径 N 个随机到达角的正弦和, 集合平均自相关 = J0(2π f_D Δt)
 * 角度单位: 表格与接口为度, 内部弧度; 天顶角 θ (0 = 天顶, 90 = 水平)。
 */
#ifndef EM3D_CHAN38901_H
#define EM3D_CHAN38901_H

#include <stddef.h>
#include <stdint.h>
#include "em3d/cir.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------- §7.4 路径损耗 / LOS 概率 / O2I ---------- */
typedef enum { C38_UMA = 0, C38_UMI = 1, C38_RMA = 2, C38_INH_MIXED = 3, C38_INH_OPEN = 4, C38_SCEN_COUNT } C38Scenario;
typedef struct {
    double fc_ghz;
    double h_bs, h_ut;      /* m */
    double h_bld, w_street; /* RMa: 平均建筑高度 h、街道宽度 W (默认 5 / 20 m) */
} C38Link;
void        c38_link_default(C38Scenario s, double fc_ghz, C38Link *l);   /* 表 7.4.1-1 的默认高度 */
const char *c38_scenario_name(C38Scenario s);
/* 公式 7.4-1 断点距离 d'_BP (UMa/UMi 用有效高度 h - 1 m), RMa 用 d_BP = 2π h_BS h_UT f_c / c */
double c38_breakpoint_m(C38Scenario s, const C38Link *l);
/* 路径损耗 dB; los = 1/0; 超出适用距离仍按公式外推; 输入非法返回 NAN */
double c38_pathloss_db(C38Scenario s, const C38Link *l, double d2d_m, int los);
double c38_shadow_std_db(C38Scenario s, int los);
double c38_los_prob(C38Scenario s, double d2d_out_m, double h_ut);
/* O2I: 0 = 低损建筑, 1 = 高损建筑, 2 = 车辆 (μ=9, σ=5); 返回均值 dB (PL_tw + PL_in, d2d_in 室内距离), *sigma 返回 σ_P */
double c38_o2i_loss_db(int type, double fc_ghz, double d2d_in_m, double *sigma_db);
/* 材料穿透损耗 Table 7.4.3-1: 0 标准玻璃, 1 IRR 玻璃, 2 混凝土, 3 木材 */
double c38_material_loss_db(int material, double fc_ghz);

/* ---------- §7.3 天线 ---------- */
typedef struct {
    int    rows, cols;      /* UPA: M (竖直) × N (水平); ULA: rows = 1 */
    int    n_pol;           /* 1 或 2 (±ζ 交叉极化) */
    double d_v, d_h;        /* 阵元间距 (波长) */
    double slant_deg;       /* n_pol = 1 时的极化角 ζ (0 = 垂直); n_pol = 2 时为 ±slant */
    int    pattern;         /* 0 = 全向 (增益 0 dBi), 1 = 38.901 Table 7.3-1 三扇区单元 */
    double bearing_deg;     /* 阵面法线方位角 (GCS) */
} C38Array;
void   c38_array_default(C38Array *a);            /* 1×1, 单极化, 0.5 λ, 全向 */
int    c38_array_n(const C38Array *a);            /* 阵元数 = rows·cols·n_pol */
/* Table 7.3-1 单元功率方向图 dB (θ, φ 为 LCS 度) */
double c38_element_gain_db(double theta_deg, double phi_deg);
/* 阵元 e 的场分量 F_θ, F_φ (含方向图与极化), 方向 (θ, φ) GCS 度 */
void   c38_field(const C38Array *a, int e, double theta_deg, double phi_deg, double *f_theta, double *f_phi);
/* 阵元位置 (波长, GCS): 阵面在法线 bearing 的正交平面内 */
void   c38_elem_pos(const C38Array *a, int e, double p[3]);

/* ---------- §7.7.2 TDL ---------- */
typedef enum { C38_TDL_A = 0, C38_TDL_B, C38_TDL_C, C38_TDL_D, C38_TDL_E } C38TdlModel;
/* 写抽头时延 (ns) 与线性功率 (和为 1); is_los[i] = 1 表示 LOS 镜面径; k_db 非 NAN 时按 §7.7.6 重设 K 因子 (仅 D/E);
   返回抽头数 */
int    c38_tdl_taps(C38TdlModel m, double ds_ns, double k_db, double *tau_ns, double *pw, int *is_los);
double c38_tdl_k_db(C38TdlModel m);    /* 表内 K 因子 (A/B/C 返回 -inf) */

/* 时变 TDL (正弦和): 每个 Rayleigh 径 n_sin 条随机到达角的正弦; LOS 径为单个多普勒分量 cos(los_aoa) */
#define C38_TDL_MAX_TAPS 24
#define C38_SOS_MAX 64
typedef struct {
    int    n_taps, n_sin, is_los[C38_TDL_MAX_TAPS];
    double tau_ns[C38_TDL_MAX_TAPS], pw[C38_TDL_MAX_TAPS];
    double fd_hz;
    double cosa[C38_TDL_MAX_TAPS][C38_SOS_MAX], ph[C38_TDL_MAX_TAPS][C38_SOS_MAX];
} C38TdlFading;
int  c38_tdl_fading_init(C38TdlFading *f, C38TdlModel m, double ds_ns, double k_db, double fd_hz,
                         int n_sin, double los_aoa_deg, uint64_t seed);
void c38_tdl_fading_eval(const C38TdlFading *f, double t_s, double *g_re, double *g_im);   /* 每径复增益 */
/* 频域响应 H(f_k) (k = 0..n_sc-1, 以 0 为中心), 时刻 t */
void c38_tdl_fading_cfr(const C38TdlFading *f, double t_s, int n_sc, double scs_hz, float *h_re, float *h_im);

/* ---------- §7.7.1 CDL ---------- */
typedef enum { C38_CDL_A = 0, C38_CDL_B, C38_CDL_C, C38_CDL_D, C38_CDL_E } C38CdlModel;
#define C38_CDL_RAYS 20
#define C38_CDL_MAX_RAYS (24 * C38_CDL_RAYS)
typedef struct {
    double tau_ns, pw;              /* 射线时延与功率 (簇功率 / 20; LOS 射线为全部 LOS 功率) */
    double aod, aoa, zod, zoa;      /* 度, GCS */
    double kappa;                   /* 交叉极化功率比 (线性) */
    double ph[4];                   /* Φθθ, Φθφ, Φφθ, Φφφ (rad) */
    int    cluster, los;
} C38Ray;
typedef struct {
    int     n_rays, n_clusters;
    C38Ray  ray[C38_CDL_MAX_RAYS + 1];
    double  fc_hz, v_mps, v_az_deg; /* UE 速度与运动方向 (水平) */
    C38Array tx, rx;
} C38Cdl;
/* ds_ns: 时延扩展; k_db 非 NAN 时重设 CDL-D/E 的 K 因子; 返回 0 成功 */
int  c38_cdl_init(C38Cdl *c, C38CdlModel m, double ds_ns, double k_db, double fc_ghz, double v_kmh, double v_az_deg,
                  const C38Array *tx, const C38Array *rx, uint64_t seed);
/* 时刻 t 的每射线系数矩阵 H_ray[r][u][s] 并按频率累加: H[k][u][s] (k 子载波, u 接收阵元, s 发射阵元), 交错复数 */
void c38_cdl_cfr(const C38Cdl *c, double t_s, int n_sc, double scs_hz, float *h);
/* 单射线系数 (公式 7.5-22 / 7.5-29): 输出 u, s 阵元间的复系数 (不含时延相位) */
void c38_cdl_ray_coeff(const C38Cdl *c, int r, int u, int s, double t_s, double *re, double *im);

/* 供 Python 绑定 / 外部参考实现: 结构体大小与射线参数平铺
   (tau_ns, pw, aod, aoa, zod, zoa, kappa(inf -> -1), ph0..ph3, cluster, los) 共 13 个 double */
size_t c38_cdl_sizeof(void);
int    c38_cdl_get_ray(const C38Cdl *c, int r, double out[13]);

/* ---------- 与既有平台衔接 ---------- */
/* 名称 "tdl-a".."tdl-e" / "cdl-a".."cdl-e" -> 一次快照 PathList (每径/每簇一个 PathRec, 带角度);
   未知名称返回 -1。供 CLI --chan、GUI 链路仿真复用 chan_cfr / chan_cfr_mimo */
int  c38_make_pathlist(const char *name, double ds_ns, double freq_ghz, uint64_t seed, PathList *out);
int  c38_known_model(const char *name);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_CHAN38901_H */
