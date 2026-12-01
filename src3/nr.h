#ifndef NR_H
#define NR_H

#include "rt3.h"
#include <wchar.h>

/* 5G NR 下行共享信道 (PDSCH) 链路级仿真。
 *
 * 发端按规范逐环节实现:
 *   TB 比特 → CRC24A → 码块分段 (38.212 §5.2.2, 多块时加 CRC24B)
 *   → LDPC 编码 (§5.3.2) → 速率匹配 (位选择 + 位交织, §5.4.2)
 *   → 加扰 (§7.3.1.1, length-31 Gold) → 调制 (§5.1.1..5.1.5, 含 256QAM)
 *   → 资源映射 (DM-RS 占第 2 个符号, 见 38.211 §7.4.1.1)
 * 信道用射线追踪 CIR 的频域响应 H(f) 逐子载波施加; 频谱归一化为
 * 平均 |H|^2 = 1, 因此 SNR 可直接按链路级仿真口径设置。
 *
 * 收端按真实接收机流程:
 *   DM-RS 最小二乘信道估计 + 子载波线性插值 → 单抽头 ZF 均衡
 *   → 每比特最大对数 LLR → 解扰 → 速率解匹配 (软合并)
 *   → 分层 offset min-sum LDPC 译码 → CRC 判决 (BLER / 吞吐)
 *
 * 各环节中间量都留在 NrResult 里, 供 UI 用图表查看。 */

typedef struct {
    int   n_prb;        /* 调度 PRB 数 n_PRB */
    int   n_sym;        /* PDSCH 符号数 (含 1 个 DM-RS 符号) */
    int   n_dmrs_prb;   /* 每 PRB 的 DM-RS RE 数 */
    int   x_overhead;   /* N_oh^PRB (0/6/12/18) */
    int   mcs;          /* I_MCS, 38.214 Table 5.1.3.1-1 (qam64) */
    int   n_layers;     /* 层数 (当前仅 1) */
    int   rnti;         /* n_RNTI (加扰/CRC 场景) */
    int   n_id;         /* 加扰 n_ID */
    int   rv;           /* 冗余版本 (仅 rv0 完整实现) */
    int   max_iter;     /* LDPC 迭代上限 (<=0 用默认 15) */
    float offset;       /* min-sum 偏移 (<=0 用默认 0.5) */
    unsigned seed;      /* TB 比特与噪声种子 */
    float snr_db;       /* 每 RE 信噪比 (信道平均功率归一为 1) */
} NrCfg;

typedef struct {
    /* TBS / 码块 */
    int   tbs, A, bg, zc, ls;
    int   C, Kp, K, N, filler;
    int   n_data_re, G, E, qm;
    float code_rate;

    /* 逐 RE (均衡后星座) */
    int   n_re;
    float *re_i, *re_q, *re_h, *re_snr_db;
    unsigned char *re_err;

    /* 资源网格: 0 空 / 1 DM-RS / 2 数据 (grid_w x grid_h) */
    int   grid_w, grid_h;
    unsigned char *grid;

    /* 频响: 真实 / 估计 (n_sc 个子载波) */
    int   n_sc;
    float *h_true, *h_est;

    /* DM-RS 处的信道估计 (LS) 与真值, 用来对照"估计点 + 插值"
       n_dmrs 个抽样点, dmrs_sc 为子载波号 */
    int   n_dmrs;
    int   *dmrs_sc;
    float *dmrs_ls, *dmrs_true;

    /* 接收信号每子载波平均功率 (dB), 频谱视图 */
    float *spec_db;

    /* LLR 与直方图 */
    int   n_llr;
    float *llr;
    int   n_hist;
    float *hist_x;
    int   *hist_y;
    float llr_hi;

    /* 译码 */
    int   dec_iter;      /* 配置的迭代上限 */
    int   dec_used;      /* 实际用掉的轮数 */
    int   n_synd_w;      /* 伴随式重量序列长度 (= dec_used) */
    int   *synd_w;       /* 每轮结束时的伴随式重量 */
    int   crc_ok;
    int   tb_error;
    int   bit_errors;
    int   n_info_bits;
    float ber;
    float thr_mbps;
} NrResult;

void nr_result_free(NrResult *r);

/* 单次链路 (snapshot 完整中间量)。pl 为 NULL 时退化为单径 AWGN。 */
int nr_run(const NrCfg *cfg, const PathList *pl, NrResult *out);

/* 多次传输做统计: out 保存最后一次的快照, bler/ber 为聚合结果。 */
int nr_run_avg(const NrCfg *cfg, const PathList *pl, int n_tb,
               NrResult *out, float *bler, float *ber, float *thr_mbps);

/* ---- 纯函数 (可单测) ---- */
int nr_mcs_lookup(int mcs, int *qm, int *rate_x1024);   /* 非法返回 -1 */
/* MCS 下拉项文案 (静态字符串, 形如 "14  Qm4  R0.60"), mcs 越界返回 L"?" */
const wchar_t *nr_mcs_label(int mcs);
int nr_tbs(const NrCfg *cfg, int *n_re, float *rate);   /* 38.214 §5.1.3.2 */
int nr_pick_bg(int A, float rate);                      /* 38.212 §7.2.2 */
void nr_crc_attach(const unsigned char *in, int n, int type, unsigned char *out);
int  nr_crc_check(const unsigned char *bits, int n_total, int type);
/* 38.211 §5.1: 位 -> 星座 (I,Q) 与每轴 LLR。nb = qm/2。可单测。 */
void nr_mod_map(int qm, const unsigned char *bits, float *I, float *Q);
void nr_mod_llr(int qm, float y, float var_axis, float *llr_axis);

#endif