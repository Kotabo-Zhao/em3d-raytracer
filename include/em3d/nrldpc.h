#ifndef NRLDPC_H
#define NRLDPC_H

/* 5G NR LDPC 编解码 (TS 38.212 §5.2.2 / §5.3.2)。
 *
 * 只用标准里定义的东西: 基图 BG1/BG2 的移位表、lifting size 集合
 * (Table 5.3.2-1)、以及 QC-LDPC 的构造规则。编码用基图自带的双对角
 * 结构直接求解前 4 个校验块, 其余校验块逐行回代; 译码用分层 offset
 * min-sum, 与工程实现常用的调度一致。
 *
 * 变量节点编号与 38.212 一致: 列 0..(Kb*Zc-1) 为系统位, 其中前 2*Zc
 * 位在传输时被打孔 (N = 66*Zc / 50*Zc)。
 */

typedef struct {
    int bg;        /* 1 或 2 */
    int ls;        /* lifting set index i_LS = 0..7 */
    int zc;        /* lifting size Zc */
    int mb;        /* 校验行数 (46 / 42) */
    int nb;        /* 列数 (68 / 52) */
    int kb;        /* 系统列数 (22 / 10) */
    int k;         /* 系统比特数 K = kb*Zc */
    int n;         /* 传输码字长度 N = (nb-2)*Zc */
    int nedge;     /* 基图中的 1 个数 (含移位) */

    int *er;       /* 边: 行 */
    int *ec;       /* 边: 列 */
    int *es;       /* 边: 循环右移位 (取模 Zc) */
    int *row_off;  /* CSR: 行 -> 边区间 */
    int *col_off;  /* CSC: 列 -> 边区间 */
    int *csc_e;    /* CSC: 边 -> 基图边号 */

    unsigned long long *inv; /* (I + P^u + P^v) 的逆, Zc*Zc 位; 首次编码时构造 */
    int inv_ready;
} NrLdpc;

/* 按 (bg, ls, zc) 建立图。非法组合返回 NULL。
 * zc 必须是 Table 5.3.2-1 中 set i_LS 的成员。 */
NrLdpc *nrldpc_create(int bg, int ls, int zc);
void    nrldpc_destroy(NrLdpc *g);

/* 由 Kb 与 K' 选择 Zc (38.212 §5.2.2): 使 Kb*Zc >= K' 的最小 Zc。
 * 返回 set index, 失败返回 -1; *zc 输出 lifting size。 */
int nrldpc_pick_zc(int bg, int kb, int kprime, int *zc);

/* 编码: info 为 K 位 (0/1), 长度 nr->k; 输出 x 长度 nb*Zc,
 * 前 2*Zc 位为打孔系统位 (调用方通常不传输)。返回 0 成功。 */
int nrldpc_encode(NrLdpc *g, const unsigned char *info, unsigned char *x);

/* 校验全部 M 个校验方程是否为 0 (GF(2))。返回 1 表示通过。 */
int nrldpc_check(NrLdpc *g, const unsigned char *x);

/* 用 x 计算伴随式向量, synd 长度 mb*Zc, 每元素 0/1。 */
void nrldpc_syndrome(NrLdpc *g, const unsigned char *x, unsigned char *synd);

/* 分层 offset min-sum 译码。
 * llr: 长度 nb*Zc 的信道 LLR (0..1 约定为正表示比特 0 更可能),
 *      打孔位调用方置 0 (擦除)。
 * out: 长度 nb*Zc 的硬判决输出, 可为 NULL。
 * max_iter: 迭代轮数 (分层调度下每轮遍历全部校验行)。
 * offset: 归一化偏移 (典型 0.5)。
 * 返回 1 表示本次输出满足全部校验方程。 */
int nrldpc_decode(NrLdpc *g, const float *llr, int max_iter, float offset,
                  unsigned char *out);

/* 同上, 额外输出实际迭代轮数和每轮结束时的伴随式重量 (供收敛图)。
   iters_out / synd_hist 可为 NULL; synd_cap 为 synd_hist 可写长度。 */
int nrldpc_decode_ex(NrLdpc *g, const float *llr, int max_iter, float offset,
                     unsigned char *out, int *iters_out,
                     int *synd_hist, int synd_cap);

/* 该码字中第 j 个传输比特 (0..n-1) 对应的变量节点序号。 */
int nrldpc_tx_index(const NrLdpc *g, int j);


/* 定点化 (Bit-True IC 教学模式) 分层 OMS 译码:
 * q_llr_bits: 信道 LLR 位宽 (如 4/6/8 bit, <=0 时退化为浮点)
 * q_app_bits: APP 位宽 (如 8/10 bit), q_frac_bits: 小数位宽 (如 2 或 3 bit) */
int nrldpc_decode_fixed(NrLdpc *g, const float *llr, int max_iter, float offset,
                        int q_llr_bits, int q_app_bits, int q_frac_bits,
                        unsigned char *out, int *iters,
                        int *synd_hist, int synd_cap);


typedef enum {
    NR_LDPC_OMS = 0,  /* 分层 Offset Min-Sum (offset = 0.5) */
    NR_LDPC_NMS = 1,  /* 分层 Normalized Min-Sum (alpha = 0.75) */
    NR_LDPC_MSA = 2,  /* 纯 Min-Sum (无修正) */
    NR_LDPC_SPA = 3   /* 精确和积算法 Sum-Product (tanh/atanh) */
} NrLdpcAlgo;

int nrldpc_decode_algo(NrLdpc *g, const float *llr, int max_iter, int algo, float param,
                       unsigned char *out, int *iters_out,
                       int *synd_hist, int synd_cap);

#endif
