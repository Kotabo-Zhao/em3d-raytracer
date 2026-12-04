/* nr_rx.h — 接收机全链路构件 (与 nr_phy.c 链路并列, CLI / GUI / Python 共用)
 *
 *   冷启动小区搜索: SSB 时域波形 → PSS 分段相关 (N_ID2 + 粗定时 + 分数 CFO) → 频域 SSS 相干检测 (N_ID1)
 *   AGC: dBFS 域一阶环路 + ADC 截断量化
 *   CE 统计: 逐 TB 的 NMSE 均值 / 标准差 / 分位数 (链路 nr_run 的 ce_mse_db)
 *   LLR/CSI 归一化: 按 mean|LLR| 定标 (定点前端的动态范围工具; 链路默认不启用, 见 docs/ARCHITECTURE.md)
 *   OLLA: 外环链路自适应, ACK 下调 Δ·T/(1-T), NACK 上调 Δ → 长期 BLER 收敛到目标 T
 */
#ifndef EM3D_NR_RX_H
#define EM3D_NR_RX_H

#include <stdint.h>
#include "em3d/nr_phy.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------- 冷启动小区搜索 ---------- */
typedef struct {
    int    n_fft;          /* >= 256 的 2 的幂; SSB 240 子载波居中 */
    int    cp;             /* 每符号 CP 样点 (默认 n_fft * 144 / 2048) */
    double scs_hz;         /* 15e3 * 2^mu */
} NrSsbFmt;
void nr_ssb_fmt_default(NrSsbFmt *f, int n_fft, double scs_hz);
int  nr_ssb_symbol_len(const NrSsbFmt *f);                         /* n_fft + cp */
/* 生成 4 符号 SSB 时域波形 (PSS/SSS/PBCH-DMRS/PBCH 数据 QPSK), 写 4·(n_fft+cp) 个交错复样点 */
int  nr_ssb_waveform(const NrSsbFmt *f, int n_cell_id, uint64_t seed, float *out);

/* 冷启动信道: 把 SSB 放进 win_len 长窗口的 offset 处, 经 TDL 快照 (model < 0 表示 AWGN)、CFO、每 RE SNR 的 AWGN */
typedef struct {
    int    tdl_model;      /* -1 = AWGN, 0..4 = TR 38.901 TDL-A..E */
    double ds_ns;
    double cfo_hz;
    double snr_db;         /* 每 RE SNR */
    int    offset;         /* SSB 起点 (样点) */
    uint64_t seed;
} NrSyncChan;
int  nr_sync_channel(const NrSsbFmt *f, const float *ssb, int win_len, const NrSyncChan *c, float *rx);

typedef struct {
    int    n_id2, n_id1, cell_id;
    int    timing;         /* 估计的 SSB 起点 (样点, 含 CP) */
    double cfo_hz;         /* 分数 CFO 估计 (|CFO| < SCS/2 时无模糊) */
    double pss_metric;     /* 归一化相关峰 (0..1) */
    double sss_metric;
} NrCellSearch;
int  nr_cell_search(const NrSsbFmt *f, const float *rx, int n, NrCellSearch *out);

/* 一组试验的捕获率: 随机 cell ID / 偏移 / CFO (±cfo_max_hz), 判据 = cell ID 正确且 |定时误差| <= CP */
typedef struct {
    int    trials, captured;
    double ci_lo, ci_hi;   /* 95% Wilson */
    double timing_rms, cfo_rms_hz;   /* 捕获样本的定时 / CFO 误差 RMS */
} NrCaptureStat;
int  nr_capture_rate(const NrSsbFmt *f, int tdl_model, double ds_ns, double cfo_max_hz, double snr_db,
                     int trials, uint64_t seed, NrCaptureStat *out);

/* ---------- AGC ---------- */
typedef struct {
    double target_dbfs;    /* 目标 RMS 电平 (dBFS, 满量程 = 1.0) */
    double mu;             /* 环路步长 (0..1] */
    double gain_db, min_gain_db, max_gain_db;
    int    adc_bits;       /* 0 = 不量化 */
    double last_dbfs;      /* 最近一块的测量 RMS (ADC 后) */
    double clip_rate;      /* 最近一块的削顶比例 */
} NrAgc;
void nr_agc_init(NrAgc *a, double target_dbfs, double mu, int adc_bits);
/* in: 交错复样点 (模拟域), out: 增益 + ADC 后样点 (可与 in 相同); 处理后按测量更新增益, 返回测量 dBFS */
double nr_agc_block(NrAgc *a, const float *in, float *out, int n);

/* ---------- CE 统计 ---------- */
typedef struct { double mean_db, std_db, p10_db, p50_db, p90_db; int n; } NrCeStat;
int  nr_ce_stats(const NrCfg *cfg, const PathList *pl, int n_tb, NrCeStat *out);

/* ---------- LLR / CSI 归一化 ---------- */
/* 把 llr 缩放使 mean|LLR| = target (返回缩放因子; 全零返回 1) */
double nr_llr_normalize(float *llr, int n, double target_mean_abs);

/* ---------- OLLA ---------- */
typedef struct {
    double target_bler, step_db, offset_db, min_db, max_db;
    long   n_ack, n_nack;
} NrOlla;
void nr_olla_init(NrOlla *o, double target_bler, double step_db);
void nr_olla_update(NrOlla *o, int ack);
/* 按 SINR 估计减去 offset 选 MCS: thr10[m] 为 MCS m 达到 10% BLER 的 SINR (dB), 选满足阈值的最大 m */
int  nr_olla_select_mcs(const NrOlla *o, double sinr_est_db, const double *thr10, int n_mcs);
/* 默认 MCS 表 1 (64QAM) 的 AWGN 10% BLER 阈值 (单层, 近似), 29 项 */
const double *nr_olla_default_thr(void);

/* 抽象链路上的 OLLA 仿真: 真实 SINR ~ N(mean, std), 估计 = 真实 + bias + N(0, est_noise),
   BLER_m(s) = 1 / (1 + exp((s - thr10[m]) / w + ln 9)) (thr10 处恰为 10%) */
typedef struct { double sinr_mean_db, sinr_std_db, est_bias_db, est_noise_db, slope_db; } NrOllaAbs;
typedef struct { long n_tb, n_nack; double bler, mean_mcs, final_offset_db, bler_last_half; } NrOllaStat;
int nr_olla_run_abstract(NrOlla *o, const NrOllaAbs *m, long n_tb, uint64_t seed, NrOllaStat *st);
/* 真实链路上的 OLLA: 每个 TB 用 nr_run 跑一次 (cfg->snr_db 为真实 SNR, 估计 = snr + est_bias_db),
   trace 可为 NULL, 否则写每个 TB 的 (mcs, offset_db, ack) 共 3 * n_tb 个 double */
int nr_olla_run_link(NrOlla *o, const NrCfg *cfg, const PathList *pl, double est_bias_db, int n_tb,
                     NrOllaStat *st, double *trace);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_NR_RX_H */
