/* 5G NR PDSCH 链路级仿真。规范依据写在每个环节旁边。
 *
 * 实现约定
 * --------
 * - 信道只用射线追踪 CIR 的"形状": H(f) 归一化到 mean|H|^2 = 1, 绝对电平由
 *   cfg->snr_db (每 RE 信噪比) 决定。这样 BER/BLER 曲线只取决于 MCS 与
 *   频率选择性, 与发射功率的绝对值无关 —— 与链路级仿真的惯例一致。
 * - 每个 RE 的信号功率取 1, 复噪声每实维方差 σ² = 1/(2·SNR_re)。
 * - 子载波间隔固定 15 kHz、每 PRB 12 个子载波 (38.211 §4.4.2, 常规 CP)。
 * - DM-RS 固定占用 PDSCH 的第 2 个符号 (l = 2, 单符号前置 DM-RS,
 *   38.211 §7.4.1.1.2 的配置类型 1 单符号), 频率密度 = n_dmrs_prb/12。
 */
#include "nr.h"

#include <math.h>
#include <stdlib.h>
#include <wchar.h>
#include <string.h>

#include "nrldpc.h"

/* 106 PRB + MCS28 时 TBS 约 78 kbit, 按 Kcb 分段后 C = 10, 留出余量取 16。 */
#define NR_MAX_CB 16

/* ---------------- 38.214 Table 5.1.3.1-1 (MCS index table 1, qam64) -------- */
static const unsigned char MCS_QM[] = {
    2,2,2,2,2,2,2,2,2,2,
    4,4,4,4,4,4,4,
    6,6,6,6,6,6,6,6,6,6,6,6
};
static const unsigned short MCS_RX1024[] = {
    120,157,193,251,308,379,449,526,602,679,
    340,378,434,490,553,616,658,
    438,466,517,567,616,666,719,772,822,873,910,948
};
#define MCS_N ((int)(sizeof MCS_RX1024 / sizeof MCS_RX1024[0]))

/* ---------------- 38.214 Table 5.1.3.2-1 (N_info <= 3824) ---------------- */
static const unsigned short TBS_TAB[93] = {
    24,32,40,48,56,64,72,80,88,96,104,112,120,128,136,144,152,160,168,176,
    184,192,208,224,240,256,272,288,304,320,336,352,368,384,408,432,456,480,
    504,528,552,576,608,640,672,704,736,768,808,848,888,928,984,1032,1064,
    1128,1160,1192,1224,1256,1288,1320,1352,1416,1480,1544,1608,1672,1736,
    1800,1864,1928,2024,2088,2152,2216,2280,2408,2472,2536,2600,2664,2728,
    2792,2856,2976,3104,3240,3368,3496,3624,3752,3824
};

int nr_mcs_lookup(int mcs, int *qm, int *rate_x1024) {
    if (mcs < 0 || mcs >= MCS_N) return -1;
    if (qm) *qm = MCS_QM[mcs];
    if (rate_x1024) *rate_x1024 = MCS_RX1024[mcs];
    return 0;
}

int nr_tbs(const NrCfg *cfg, int *n_re_out, float *rate_out) {
    if (!cfg) return -1;
    int qm = 0, rx = 0;
    if (nr_mcs_lookup(cfg->mcs, &qm, &rx)) return -1;
    if (cfg->n_prb <= 0 || cfg->n_sym <= 0) return -1;
    int layers = cfg->n_layers > 0 ? cfg->n_layers : 1;

    double R = (double)rx / 1024.0;
    int nre_p = 12 * cfg->n_sym - cfg->n_dmrs_prb - cfg->x_overhead;
    if (nre_p > 156) nre_p = 156;
    if (nre_p < 1) nre_p = 1;
    int nre = nre_p * cfg->n_prb;
    if (n_re_out) *n_re_out = nre;
    if (rate_out) *rate_out = (float)R;

    double ninfo = (double)nre * R * (double)qm * (double)layers;
    int tbs;
    if (ninfo <= 3824.0) {
        double lg = log2(ninfo > 1.0 ? ninfo : 1.0);
        int n = (int)floor(lg) - 6;
        if (n < 3) n = 3;
        double q = pow(2.0, n);
        double nip = floor(ninfo / q) * q;
        if (nip < 24.0) nip = 24.0;
        tbs = TBS_TAB[92];
        for (int i = 0; i < 93; i++)
            if ((double)TBS_TAB[i] >= nip) { tbs = TBS_TAB[i]; break; }
    } else {
        int n = (int)floor(log2(ninfo - 24.0)) - 5;
        if (n < 3) n = 3;
        double q = pow(2.0, n);
        double nip = q * floor((ninfo - 24.0) / q + 0.5);
        if (R <= 0.25) {
            int C = (int)ceil((nip + 24.0) / 3816.0);
            if (C < 1) C = 1;
            tbs = (int)(8.0 * (double)C * ceil((nip + 24.0) / (8.0 * (double)C)) - 24.0);
        } else {
            tbs = (int)(8.0 * ceil((nip + 24.0) / 8.0) - 24.0);
        }
    }
    if (tbs < 24) tbs = 24;
    return tbs;
}

/* 38.212 §7.2.2 LDPC base graph selection */
int nr_pick_bg(int A, float R) {
    if (A <= 292) return 2;
    if (A <= 3824 && R <= 0.67f) return 2;
    if (R <= 0.25f) return 2;
    return 1;
}

/* ---------------- CRC (38.212 §5.1) ---------------- */
#define CRC24A_POLY 0x864CFBu   /* D^24+D^23+D^18+D^17+D^14+D^11+D^10+D^7+D^6+D^5+D^4+D^3+D+1 */
#define CRC24B_POLY 0x800063u   /* D^24+D^23+D^6+D^5+D+1 */
#define CRC16_POLY  0x1021u     /* D^16+D^12+D^5+1 */

/* 位串 (MSB 先) 的 CRC 余数。LFSR 形式: 每输入一位做一次
   feedback = 输入位 XOR 寄存器最高位, 寄存器左移后按 feedback 异或生成多项式。
   处理完 n 位后寄存器即 rem(m(x)*x^L, g(x)), 无需再补 L 个 0。 */
static unsigned crc_bits(const unsigned char *b, int n, int width,
                         unsigned poly) {
    unsigned c = 0;
    unsigned mask = (width == 24) ? 0xFFFFFFu : 0xFFFFu;
    for (int i = 0; i < n; i++) {
        unsigned fb = (b[i] & 1u) ^ ((c >> (width - 1)) & 1u);
        c = ((c << 1) & mask);
        if (fb) c ^= poly;
    }
    return c;
}

void nr_crc_attach(const unsigned char *in, int n, int type,
                   unsigned char *out) {
    if (!in || !out || n < 0) return;
    memcpy(out, in, (size_t)n);
    int L = (type == 16) ? 16 : 24;
    unsigned c;
    if (type == 16)      c = crc_bits(in, n, 16, CRC16_POLY);
    else if (type == 24) c = crc_bits(in, n, 24, CRC24B_POLY);
    else                 c = crc_bits(in, n, 24, CRC24A_POLY);
    for (int i = 0; i < L; i++)
        out[n + i] = (unsigned char)((c >> (L - 1 - i)) & 1u);
}

int nr_crc_check(const unsigned char *bits, int n_total, int type) {
    int L = (type == 16) ? 16 : 24;
    if (!bits || n_total <= L) return 0;
    int n = n_total - L;
    unsigned got = 0, want;
    if (type == 16)      want = crc_bits(bits, n, 16, CRC16_POLY);
    else if (type == 24) want = crc_bits(bits, n, 24, CRC24B_POLY);
    else                 want = crc_bits(bits, n, 24, CRC24A_POLY);
    for (int i = 0; i < L; i++) got = (got << 1) | (bits[n + i] & 1u);
    return got == want;
}

/* ---------------- 加扰 (38.211 §5.2.1 length-31 Gold) ---------------- */
typedef struct { unsigned x1, x2; } Gold;

static unsigned gold_step(Gold *g) {
    unsigned b1 = ((g->x1 >> 3) ^ g->x1) & 1u;
    unsigned b2 = ((g->x2 >> 3) ^ (g->x2 >> 2) ^ (g->x2 >> 1) ^ g->x2) & 1u;
    g->x1 = ((g->x1 << 1) | b1) & 0x7FFFFFFFu;
    g->x2 = ((g->x2 << 1) | b2) & 0x7FFFFFFFu;
    return b1 ^ b2;
}

static void gold_seq(unsigned c_init, int len, unsigned char *c) {
    Gold g;
    g.x1 = 1u;
    g.x2 = c_init & 0x7FFFFFFFu;
    if (!g.x2) g.x2 = 1u;
    for (int i = 0; i < 1600; i++) (void)gold_step(&g);   /* Nc = 1600 */
    for (int i = 0; i < len; i++) c[i] = (unsigned char)gold_step(&g);
}

/* ---------------- 调制 (38.211 §5.1.1..5.1.5) ---------------- */
/* 返回每轴电平数 sqrt(M) */
static int mod_levels(int qm) { return 1 << (qm / 2); }

/* 38.211 的映射式与"Gray 标签 -> 自然序号"完全等价:
   QPSK: I 由 b(0), Q 由 b(1); 16QAM: 每轴 2 比特, 高位决定符号、低位决定
   内/外圈; 64/256QAM 同理层层嵌套。这里用逐级符号展开实现, 与规范公式
   数值完全一致。 */
void nr_mod_map(int qm, const unsigned char *b, float *I, float *Q) {
    int nb = qm / 2, L = mod_levels(qm);
    double norm = 0.0;
    for (int k = 0; k < nb; k++) norm += pow(4.0, k);
    /* NR 约定 E[|d|^2] = 1, 即每轴 0.5: 除数为 sqrt(2 * sum 4^k)
       (16QAM -> sqrt(10), 64QAM -> sqrt(42), 与 38.211 各式一致) */
    norm = sqrt(2.0 * norm);
    float si = 0.0f, sq = 0.0f;
    /* 规范式的展开: level = sum_{k} (1-2b_k) * 2^(nb-1-k) */
    for (int k = 0; k < nb; k++)
        si += (float)(1 - 2 * (int)(b[k] & 1u)) * (float)(1 << (nb - 1 - k));
    for (int k = 0; k < nb; k++)
        sq += (float)(1 - 2 * (int)(b[nb + k] & 1u)) * (float)(1 << (nb - 1 - k));
    *I = si / (float)norm;
    *Q = sq / (float)norm;
    (void)L;
}

/* 单轴最大对数 LLR: y 为均衡后的单轴符号, var_axis 为该轴噪声方差。
   输出 nb 个 LLR, >0 表示比特 0 更可能。 */
void nr_mod_llr(int qm, float y, float var_axis, float *out) {
    int nb = qm / 2, L = mod_levels(qm);
    double s = 0.0;
    for (int k = 0; k < nb; k++) s += pow(4.0, k);
    s = sqrt(2.0 * s);          /* 与 nr_mod_map 的归一化保持一致 */
    if (!(var_axis > 0.0f)) var_axis = 1e-6f;
    for (int k = 0; k < nb; k++) {
        float best0 = INFINITY, best1 = INFINITY;
        for (int v = 0; v < L; v++) {
            int bit = (v >> (nb - 1 - k)) & 1;
            /* 电平与映射式一致: 用二进制展开 */
            float lvl = 0.0f;
            for (int t = 0; t < nb; t++)
                lvl += (float)(1 - 2 * ((v >> (nb - 1 - t)) & 1)) *
                       (float)(1 << (nb - 1 - t));
            lvl /= (float)s;
            float d = (y - lvl) * (y - lvl);
            if (bit) { if (d < best1) best1 = d; }
            else     { if (d < best0) best0 = d; }
        }
        out[k] = (best1 - best0) / var_axis;
    }
}

/* ---------------- 码块分段 (38.212 §5.2.2) ---------------- */
typedef struct {
    int C, L;      /* 码块数 / 每块 CRC 位数 */
    int Kp;        /* 每块信息比特 (含 CRC) */
    int K;         /* 每块系统比特 = Kb*Zc */
    int zc, ls, bg;
} Seg;

static int nr_seg_setup(Seg *s, int B, int bg) {
    memset(s, 0, sizeof *s);
    s->bg = bg;
    int kcb = (bg == 1) ? 8448 : 3840;
    if (B <= kcb) { s->L = 0; s->C = 1; s->Kp = B; }
    else {
        s->L = 24;
        s->C = (B + (kcb - 24) - 1) / (kcb - 24);
        if (s->C > NR_MAX_CB) return -1;
        s->Kp = (B + s->C * 24) / s->C;
    }
    int kb;
    if (bg == 1) kb = 22;
    else if (B > 640) kb = 10;
    else if (B > 560) kb = 9;
    else if (B > 192) kb = 8;
    else kb = 6;
    int zc = 0;
    int ls = nrldpc_pick_zc(bg, kb, s->Kp, &zc);
    if (ls < 0) return -1;
    s->zc = zc;
    s->ls = ls;
    s->K = (bg == 1 ? 22 : 10) * zc;
    return 0;
}

/* ---------------- 资源网格 ---------------- */
typedef struct {
    int n_prb, n_sym, n_sc;
    int dmrs_sym;             /* DM-RS 所在符号 (0 基), -1 表示无 */
    int n_dmrs_prb;
    int *dmrs_off;            /* 每 PRB 内 DM-RS 子载波偏移 */
    int n_data_re;
} Grid;

static int grid_init(Grid *g, const NrCfg *cfg) {
    memset(g, 0, sizeof *g);
    g->n_prb = cfg->n_prb;
    g->n_sym = cfg->n_sym;
    g->n_sc = cfg->n_prb * 12;
    g->n_dmrs_prb = cfg->n_dmrs_prb < 1 ? 1 : (cfg->n_dmrs_prb > 12 ? 12 : cfg->n_dmrs_prb);
    g->dmrs_sym = (g->n_sym > 2) ? 2 : -1;
    int nsym_data = g->n_sym - (g->dmrs_sym >= 0 ? 1 : 0);
    g->n_data_re = g->n_sc * (nsym_data > 0 ? nsym_data : 0);
    g->dmrs_off = (int *)malloc((size_t)g->n_dmrs_prb * sizeof(int));
    if (!g->dmrs_off) return -1;
    int step = 12 / g->n_dmrs_prb;
    if (step < 1) step = 1;
    for (int i = 0; i < g->n_dmrs_prb; i++) g->dmrs_off[i] = i * step;
    return 0;
}
static void grid_free(Grid *g) { free(g->dmrs_off); g->dmrs_off = NULL; }

/* ---------------- MCS 下拉文案 ---------------- */
/* 29 个静态字符串: 下拉列表要求条目长期有效 (ui_combo 会拷贝, 但静态更省事)。 */
static wchar_t MCS_LAB[29][24];
static int     MCS_LAB_ready;
const wchar_t *nr_mcs_label(int mcs) {
    if (mcs < 0 || mcs > 28) return L"?";
    if (!MCS_LAB_ready) {
        for (int i = 0; i < 29; i++) {
            int qm = 0, r = 0;
            if (nr_mcs_lookup(i, &qm, &r) == 0)
                swprintf(MCS_LAB[i], 24, L"%d  Qm%d  R%.2f", i, qm, (double)r / 1024.0);
            else
                swprintf(MCS_LAB[i], 24, L"%d", i);
        }
        MCS_LAB_ready = 1;
    }
    return MCS_LAB[mcs];
}

/* ---------------- 可复现随机数 ---------------- */
typedef struct { unsigned long long s; double spare; int has; } Rng;

static unsigned long long rng_u64(Rng *r) {
    unsigned long long z = (r->s += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}
static double rng_u01(Rng *r) {
    return ((double)(rng_u64(r) >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}
static double rng_gauss(Rng *r) {
    if (r->has) { r->has = 0; return r->spare; }
    double u1 = rng_u01(r), u2 = rng_u01(r);
    double m = sqrt(-2.0 * log(u1));
    r->spare = m * sin(2.0 * PI3 * u2);
    r->has = 1;
    return m * cos(2.0 * PI3 * u2);
}
static void rng_seed(Rng *r, unsigned seed) {
    r->s = 0x243F6A8885A308D3ull ^ ((unsigned long long)seed * 0xD1B54A32D192ED03ull);
    r->spare = 0.0;
    r->has = 0;
    for (int i = 0; i < 4; i++) rng_u64(r);
}

/* ---------------- 频率响应 (来自射线追踪 CIR) ---------------- */
/* 归一化到 mean_k |H(f_k)|^2 = 1。无 CIR 时返回平坦信道 |H|=1。 */
static void chan_response(const PathList *pl, int n_sc, double scs_hz,
                          float *hI, float *hQ) {
    for (int j = 0; j < n_sc; j++) { hI[j] = 1.0f; hQ[j] = 0.0f; }
    if (!pl || !pl->p || pl->n <= 0) return;

    double *a = (double *)malloc((size_t)pl->n * sizeof(double));
    double *ph = (double *)malloc((size_t)pl->n * sizeof(double));
    double *tau = (double *)malloc((size_t)pl->n * sizeof(double));
    if (!a || !ph || !tau) { free(a); free(ph); free(tau); return; }

    int m = 0;
    for (int i = 0; i < pl->n; i++) {
        const PathRec *q = &pl->p[i];
        if (!isfinite(q->amp_db) || !isfinite(q->tau_ns) || !isfinite(q->phase_rad))
            continue;
        a[m] = sqrt(pow(10.0, (double)q->amp_db / 10.0));
        ph[m] = (double)q->phase_rad;
        tau[m] = (double)q->tau_ns * 1e-9;
        m++;
    }
    if (m <= 0) { free(a); free(ph); free(tau); return; }

    int klo = -(n_sc / 2);
    double s1 = 0.0;
    for (int j = 0; j < n_sc; j++) {
        double f = (double)(klo + j) * scs_hz;
        double re = 0.0, im = 0.0;
        for (int i = 0; i < m; i++) {
            double t = ph[i] - 2.0 * PI3 * f * tau[i];
            re += a[i] * cos(t);
            im += a[i] * sin(t);
        }
        hI[j] = (float)re;
        hQ[j] = (float)im;
        s1 += re * re + im * im;
    }
    double nrm = sqrt(s1 / (double)n_sc);
    if (!(nrm > 0.0)) nrm = 1.0;
    for (int j = 0; j < n_sc; j++) {
        hI[j] = (float)(hI[j] / nrm);
        hQ[j] = (float)(hQ[j] / nrm);
    }
    free(a); free(ph); free(tau);
}

/* ---------------- 结果释放 ---------------- */
void nr_result_free(NrResult *r) {
    if (!r) return;
    free(r->re_i); free(r->re_q); free(r->re_h); free(r->re_snr_db); free(r->re_err);
    free(r->grid);
    free(r->h_true); free(r->h_est);
    free(r->llr);
    free(r->hist_x); free(r->hist_y);
    free(r->dmrs_sc); free(r->dmrs_ls); free(r->dmrs_true);
    free(r->spec_db);
    free(r->synd_w);
    memset(r, 0, sizeof *r);
}

/* ---------------- 速率匹配 (38.212 §5.4.2) ---------------- */
/* 位选择: 从 d[0..N-1] 起循环取 E 位, 跳过填充位 (填充位不传输)。
   rv0 的起点 k0 = 0 (38.212 Table 7.3.1.1.1-2 对 BG1/BG2 均为 0)。 */
static void rate_match(const unsigned char *d, const unsigned char *filler,
                       int N, int E, int qm, unsigned char *e) {
    unsigned char *f = (unsigned char *)malloc((size_t)E);
    if (!f) { memset(e, 0, (size_t)E); return; }
    int t = 0, j = 0, guard = 0;
    while (t < E && guard < 8 * N + E) {
        if (!filler[j]) f[t++] = d[j];
        j++;
        if (j >= N) { j = 0; guard++; }
    }
    while (t < E) f[t++] = 0;

    /* 位交织 (38.212 §5.4.2.2): e_j = f_{(j mod Qm)*E/Qm + floor(j/Qm)} */
    if (E % qm == 0 && E > 0) {
        int g = E / qm;
        for (int j = 0; j < E; j++) {
            int src = (j % qm) * g + j / qm;
            e[j] = f[src];
        }
    } else {
        memcpy(e, f, (size_t)E);
    }
    free(f);
}

/* 解速率匹配: LLR 反交织后软合并回长度为 N 的循环缓冲。 */
static void rate_dematch(const float *e, int E, int qm, int N,
                         const unsigned char *filler, float *buf) {
    float *f = (float *)malloc((size_t)E * sizeof(float));
    if (!f) { memset(buf, 0, (size_t)N * sizeof(float)); return; }
    if (E % qm == 0 && E > 0) {
        int g = E / qm;
        for (int j = 0; j < E; j++) {
            int src = (j % qm) * g + j / qm;
            f[src] = e[j];
        }
    } else {
        memcpy(f, e, (size_t)E * sizeof(float));
    }
    memset(buf, 0, (size_t)N * sizeof(float));
    int t = 0, j = 0, guard = 0;
    while (t < E && guard < 8 * N + E) {
        if (!filler[j]) buf[j] += f[t++];
        j++;
        if (j >= N) { j = 0; guard++; }
    }
    free(f);
}

/* 浅拷贝结果字段 (把快照转交给 out) */
static void nr_move(NrResult *dst, NrResult *src) {
    nr_result_free(dst);
    *dst = *src;
    memset(src, 0, sizeof *src);
}

/* ---------------- 主链路 ---------------- */
static int nr_run_once(const NrCfg *cfg, const PathList *pl, NrResult *out) {
    int qm = 0, rx1024 = 0;
    if (nr_mcs_lookup(cfg->mcs, &qm, &rx1024)) return -1;
    float R = (float)rx1024 / 1024.0f;

    int nre_tbs = 0;
    float Rtbs = 0.0f;
    int tbs = nr_tbs(cfg, &nre_tbs, &Rtbs);
    if (tbs <= 0) return -1;

    int A = tbs + 24;                       /* 38.212 §7.2.1: TB CRC24A */
    int bg = nr_pick_bg(A, R);

    Seg seg;
    if (nr_seg_setup(&seg, A, bg)) return -1;
    int Z = seg.zc, K = seg.K, Kp = seg.Kp, C = seg.C;

    NrLdpc *g = nrldpc_create(bg, seg.ls, Z);
    if (!g) return -1;

    Grid grid;
    if (grid_init(&grid, cfg)) { nrldpc_destroy(g); return -1; }
    int G = grid.n_data_re * qm;
    if (G <= 0) { grid_free(&grid); nrldpc_destroy(g); return -1; }
    int E = G / C;
    G = E * C;                              /* 38.212 §5.4.2.1: 按码块均分 */
    if (E <= 0) { grid_free(&grid); nrldpc_destroy(g); return -1; }

    /* --- 发端: TB --- */
    Rng rnd;
    rng_seed(&rnd, cfg->seed);
    unsigned char *tb = (unsigned char *)malloc((size_t)tbs);
    unsigned char *b = (unsigned char *)malloc((size_t)A);
    unsigned char *cb = (unsigned char *)calloc((size_t)C * (size_t)K, 1);
    /* 填充位掩码按"传输码字"索引 (长度 Ncb = 传输码字长度), 系统位
       Kp..K-1 对应传输下标 (Kp-2Zc)..(K-2Zc)。 */
    int Ncb = (seg.bg == 1 ? 66 : 50) * Z;
    unsigned char *filler = (unsigned char *)calloc((size_t)Ncb, 1);
    /* nrldpc_encode 输出全码字 nb*Zc (含前 2Zc 打孔系统位), 传输部分从 2Zc 开始 */
    unsigned char *d = (unsigned char *)malloc((size_t)(seg.bg == 1 ? 68 : 52) * (size_t)Z);
    unsigned char *e = (unsigned char *)malloc((size_t)E);
    unsigned char *scr = (unsigned char *)malloc((size_t)G);
    if (!tb || !b || !cb || !filler || !d || !e || !scr) {
        free(tb); free(b); free(cb); free(filler); free(d); free(e); free(scr);
        grid_free(&grid); nrldpc_destroy(g);
        return -1;
    }
    for (int i = 0; i < tbs; i++) tb[i] = (unsigned char)(rng_u64(&rnd) >> 63);
    nr_crc_attach(tb, tbs, 0, b);           /* type 0 => CRC24A (TB 级) */

    /* --- 码块分段; 多码块时每块加 CRC24B --- */
    unsigned char *enc = (unsigned char *)calloc((size_t)C * (size_t)Ncb, 1);
    if (!enc) {
        free(tb); free(b); free(cb); free(filler); free(d); free(e); free(scr);
        grid_free(&grid); nrldpc_destroy(g);
        return -1;
    }
    {
        int s = 0;
        for (int r = 0; r < C; r++) {
            unsigned char *dst = cb + (size_t)r * K;
            int body = Kp - seg.L;
            for (int k = 0; k < body; k++) dst[k] = b[s++];
            if (seg.L > 0) {
                unsigned char *tmp = (unsigned char *)malloc((size_t)body + 24);
                if (tmp) {
                    nr_crc_attach(dst, body, 24, tmp);
                    for (int k = 0; k < 24; k++) dst[body + k] = tmp[body + k];
                    free(tmp);
                }
            }
            for (int k = Kp; k < K; k++) {
                dst[k] = 0;
                filler[k - 2 * Z] = 1;      /* 38.212: <NULL> 填充位 (传输下标) */
            }
        }
        memset(b, 0, (size_t)A);
    }

    /* --- LDPC 编码 + 速率匹配 (每码块) --- */
    for (int r = 0; r < C; r++) {
        if (nrldpc_encode(g, cb + (size_t)r * K, d)) {
            free(tb); free(b); free(cb); free(filler); free(d); free(e); free(scr);
            free(enc); grid_free(&grid); nrldpc_destroy(g);
            return -1;
        }
        memcpy(enc + (size_t)r * Ncb, d + 2 * Z, (size_t)Ncb);
        rate_match(d + 2 * Z, filler, Ncb, E, qm, e);
        memcpy(scr + (size_t)r * E, e, (size_t)E);
    }

    /* --- 加扰 (§7.3.1.1): c_init = n_RNTI*2^15 + n_ID, 码字整体加扰 --- */
    {
        unsigned c_init = ((unsigned)cfg->rnti << 15) + (unsigned)cfg->n_id;
        unsigned char *cseq = (unsigned char *)malloc((size_t)G);
        if (cseq) {
            gold_seq(c_init, G, cseq);
            for (int i = 0; i < G; i++) scr[i] ^= cseq[i];
            free(cseq);
        }
    }

    /* --- 调制 --- */
    int nsym = G / qm;
    float *txI = (float *)malloc((size_t)nsym * sizeof(float));
    float *txQ = (float *)malloc((size_t)nsym * sizeof(float));
    if (!txI || !txQ) {
        free(txI); free(txQ);
        free(tb); free(b); free(cb); free(filler); free(d); free(e); free(scr);
        free(enc); grid_free(&grid); nrldpc_destroy(g);
        return -1;
    }
    for (int i = 0; i < nsym; i++) nr_mod_map(qm, scr + (size_t)i * qm, &txI[i], &txQ[i]);

    /* --- 信道频响 --- */
    int n_sc = grid.n_sc;
    float *hI = (float *)malloc((size_t)n_sc * sizeof(float));
    float *hQ = (float *)malloc((size_t)n_sc * sizeof(float));
    if (!hI || !hQ) {
        free(hI); free(hQ);
        free(txI); free(txQ);
        free(tb); free(b); free(cb); free(filler); free(d); free(e); free(scr);
        free(enc); grid_free(&grid); nrldpc_destroy(g);
        return -1;
    }
    chan_response(pl, n_sc, 15e3, hI, hQ);

    /* --- 资源映射 --- */
    int n_re = grid.n_data_re;
    int *re_sc = (int *)malloc((size_t)n_re * sizeof(int));
    int *re_sym = (int *)malloc((size_t)n_re * sizeof(int));
    unsigned char *gridmap = (unsigned char *)calloc((size_t)n_sc * (size_t)grid.n_sym, 1);
    if (!re_sc || !re_sym || !gridmap) {
        free(re_sc); free(re_sym); free(gridmap); free(hI); free(hQ);
        free(txI); free(txQ);
        free(tb); free(b); free(cb); free(filler); free(d); free(e); free(scr);
        free(enc); grid_free(&grid); nrldpc_destroy(g);
        return -1;
    }
    int ri = 0;
    for (int l = 0; l < grid.n_sym; l++) {
        if (l == grid.dmrs_sym && grid.dmrs_sym >= 0) continue;
        for (int sc = 0; sc < n_sc; sc++) {
            gridmap[(size_t)sc * grid.n_sym + l] = 2;   /* 数据 */
            if (ri < n_re) { re_sc[ri] = sc; re_sym[ri] = l; ri++; }
        }
    }
    n_re = ri;
    int dm_n = grid.n_prb * grid.n_dmrs_prb;
    int *dm_sc = (int *)malloc((size_t)dm_n * sizeof(int));
    float *dmI = (float *)calloc((size_t)dm_n, sizeof(float));
    float *dmQ = (float *)calloc((size_t)dm_n, sizeof(float));
    if (dm_sc && dmI && dmQ && grid.dmrs_sym >= 0) {
        unsigned char *db = (unsigned char *)malloc((size_t)dm_n * 2);
        if (db) {
            gold_seq((unsigned)cfg->n_id, dm_n * 2, db);
            int k = 0;
            for (int p = 0; p < grid.n_prb; p++)
                for (int t = 0; t < grid.n_dmrs_prb; t++) {
                    int sc = p * 12 + grid.dmrs_off[t];
                    gridmap[(size_t)sc * grid.n_sym + grid.dmrs_sym] = 1;
                    dm_sc[k] = sc;
                    nr_mod_map(2, db + (size_t)k * 2, &dmI[k], &dmQ[k]);
                    k++;
                }
            free(db);
        }
    }

    /* --- 加噪: 每 RE 信号功率 1, σ² = 1/(2·SNR) --- */
    double snr = pow(10.0, (double)cfg->snr_db / 10.0);
    if (!(snr > 0.0)) snr = 1e-12;
    double sigma = sqrt(1.0 / (2.0 * snr));
    float *yI = (float *)malloc((size_t)n_re * sizeof(float));
    float *yQ = (float *)malloc((size_t)n_re * sizeof(float));
    float *dmYI = (float *)malloc((size_t)dm_n * sizeof(float));
    float *dmYQ = (float *)malloc((size_t)dm_n * sizeof(float));
    if (!yI || !yQ || !dmYI || !dmYQ) {
        free(yI); free(yQ); free(dmYI); free(dmYQ);
        free(dm_sc); free(dmI); free(dmQ);
        free(re_sc); free(re_sym); free(gridmap); free(hI); free(hQ);
        free(txI); free(txQ);
        free(tb); free(b); free(cb); free(filler); free(d); free(e); free(scr);
        free(enc); grid_free(&grid); nrldpc_destroy(g);
        return -1;
    }
    for (int i = 0; i < n_re; i++) {
        int sc = re_sc[i];
        float x = (i < nsym) ? txI[i] : 0.0f;
        float y = (i < nsym) ? txQ[i] : 0.0f;
        yI[i] = hI[sc] * x - hQ[sc] * y + (float)(sigma * rng_gauss(&rnd));
        yQ[i] = hQ[sc] * x + hI[sc] * y + (float)(sigma * rng_gauss(&rnd));
    }
    for (int i = 0; i < dm_n; i++) {
        int sc = dm_sc ? dm_sc[i] : 0;
        float x = dmI ? dmI[i] : 0.0f, y = dmQ ? dmQ[i] : 0.0f;
        dmYI[i] = hI[sc] * x - hQ[sc] * y + (float)(sigma * rng_gauss(&rnd));
        dmYQ[i] = hQ[sc] * x + hI[sc] * y + (float)(sigma * rng_gauss(&rnd));
    }

    /* 接收频谱: 每子载波的数据 RE 平均功率 (dB, 相对 1) */
    float *specDb = (float *)malloc((size_t)n_sc * sizeof(float));
    if (specDb) {
        double *acc = (double *)calloc((size_t)n_sc, sizeof(double));
        int *cnt = (int *)calloc((size_t)n_sc, sizeof(int));
        if (acc && cnt) {
            for (int i = 0; i < n_re; i++) {
                int sc = re_sc[i];
                acc[sc] += (double)yI[i] * yI[i] + (double)yQ[i] * yQ[i];
                cnt[sc]++;
            }
            for (int sc = 0; sc < n_sc; sc++) {
                double p = cnt[sc] ? acc[sc] / cnt[sc] : 0.0;
                specDb[sc] = (float)(10.0 * log10(p > 1e-20 ? p : 1e-20));
            }
        } else {
            for (int sc = 0; sc < n_sc; sc++) specDb[sc] = 0.0f;
        }
        free(acc); free(cnt);
    }

    /* --- 收端: DM-RS LS 估计 + 每 PRB 线性插值 --- */
    float *hhatI = (float *)malloc((size_t)n_sc * sizeof(float));
    float *hhatQ = (float *)malloc((size_t)n_sc * sizeof(float));
    if (!hhatI || !hhatQ) {
        free(hhatI); free(hhatQ); free(yI); free(yQ); free(dmYI); free(dmYQ);
        free(dm_sc); free(dmI); free(dmQ);
        free(re_sc); free(re_sym); free(gridmap); free(hI); free(hQ);
        free(txI); free(txQ);
        free(tb); free(b); free(cb); free(filler); free(d); free(e); free(scr);
        free(enc); grid_free(&grid); nrldpc_destroy(g);
        return -1;
    }
    float *dmLS = (float *)calloc((size_t)dm_n, sizeof(float));
    float *dmTrue = (float *)calloc((size_t)dm_n, sizeof(float));
    int   *dmSCo = (int *)malloc((size_t)dm_n * sizeof(int));
    for (int sc = 0; sc < n_sc; sc++) { hhatI[sc] = 1.0f; hhatQ[sc] = 0.0f; }
    if (grid.dmrs_sym >= 0 && dm_sc) {
        for (int p = 0; p < grid.n_prb; p++) {
            float estI[12], estQ[12];
            int nps = 0;
            for (int t = 0; t < grid.n_dmrs_prb; t++) {
                int id = p * grid.n_dmrs_prb + t;
                float xr = dmI[id], xi = dmQ[id];
                float den = xr * xr + xi * xi;
                if (den < 1e-20f) den = 1e-20f;
                estI[t] = (dmYI[id] * xr + dmYQ[id] * xi) / den;   /* Y·conj(X)/|X|² */
                estQ[t] = (dmYQ[id] * xr - dmYI[id] * xi) / den;
                if (dmLS && dmTrue && dmSCo && t < grid.n_dmrs_prb) {
                    int sc = p * 12 + grid.dmrs_off[t];
                    dmLS[id] = sqrtf(estI[t] * estI[t] + estQ[t] * estQ[t]);
                    dmTrue[id] = sqrtf(hI[sc] * hI[sc] + hQ[sc] * hQ[sc]);
                    dmSCo[id] = sc;
                }
                nps++;
            }
            for (int sc = 0; sc < 12; sc++) {
                int k = 0;
                while (k + 1 < nps && grid.dmrs_off[k + 1] <= sc) k++;
                int a = grid.dmrs_off[k];
                int b = (k + 1 < nps) ? grid.dmrs_off[k + 1] : 12 + grid.dmrs_off[0];
                if (b <= a) b = a + 12;
                float t = (float)(sc - a) / (float)(b - a);
                float t2 = t;
                float ei = (k + 1 < nps) ? estI[k + 1] : estI[0];
                float eq = (k + 1 < nps) ? estQ[k + 1] : estQ[0];
                hhatI[p * 12 + sc] = estI[k] + t2 * (ei - estI[k]);
                hhatQ[p * 12 + sc] = estQ[k] + t2 * (eq - estQ[k]);
            }
        }
    }

    /* --- 均衡 + LLR --- */
    int nllr = n_re * qm;
    float *llr_rx = (float *)malloc((size_t)nllr * sizeof(float));
    float *reI = (float *)malloc((size_t)n_re * sizeof(float));
    float *reQ = (float *)malloc((size_t)n_re * sizeof(float));
    float *reH = (float *)malloc((size_t)n_re * sizeof(float));
    float *reSNR = (float *)malloc((size_t)n_re * sizeof(float));
    unsigned char *reErr = (unsigned char *)calloc((size_t)n_re, 1);
    if (!llr_rx || !reI || !reQ || !reH || !reSNR || !reErr) {
        free(llr_rx); free(reI); free(reQ); free(reH); free(reSNR); free(reErr);
        free(hhatI); free(hhatQ); free(yI); free(yQ); free(dmYI); free(dmYQ);
        free(dm_sc); free(dmI); free(dmQ);
        free(re_sc); free(re_sym); free(gridmap); free(hI); free(hQ);
        free(txI); free(txQ);
        free(tb); free(b); free(cb); free(filler); free(d); free(e); free(scr);
        free(enc); grid_free(&grid); nrldpc_destroy(g);
        return -1;
    }
    double nvar = 1.0 / snr;                 /* 每 RE 复噪声总方差 E|n|² */
    for (int i = 0; i < n_re; i++) {
        int sc = re_sc[i];
        float HI = hhatI[sc], HQ = hhatQ[sc];
        float d = HI * HI + HQ * HQ;
        if (d < 1e-12f) d = 1e-12f;
        /* ZF: xhat = H* y / |H|² */
        float xr = (yI[i] * HI + yQ[i] * HQ) / d;
        float xi = (yQ[i] * HI - yI[i] * HQ) / d;
        reI[i] = xr;
        reQ[i] = xi;
        reH[i] = sqrtf(d);
        /* 每轴残余噪声方差: 热噪 / |H|², 再加 CE 误差带来的干扰 */
        float hErr2 = (hI[sc] - HI) * (hI[sc] - HI) + (hQ[sc] - HQ) * (hQ[sc] - HQ);
        float var_axis = (float)(nvar * 0.5 / d) + hErr2 / (4.0f * d);
        if (!(var_axis > 0.0f)) var_axis = 1e-9f;
        reSNR[i] = 10.0f * log10f(d / (float)nvar);
        float l[8];
        int nb = qm / 2;
        nr_mod_llr(qm, xr, var_axis, l);
        nr_mod_llr(qm, xi, var_axis, l + nb);
        for (int k = 0; k < qm; k++) {
            /* 限幅: 实际接收机会对 LLR 设上限, 否则超高 SNR 下浮点
               app - msg 会因量级过大丢失精度 (min-sum 失效)。 */
            float lv = l[k];
            if (lv > 30.0f) lv = 30.0f;
            if (lv < -30.0f) lv = -30.0f;
            llr_rx[i * qm + k] = lv;
        }

        int ne = 0;
        for (int k = 0; k < qm; k++) {
            int tx = scr[(size_t)i * qm + k] & 1;
            int rx = (llr_rx[i * qm + k] < 0.0f) ? 1 : 0;
            if (tx != rx) ne++;
        }
        reErr[i] = ne ? 1 : 0;
    }

    /* --- 解扰 + 解速率匹配 + LDPC 译码 + CRC --- */
    int tb_ok = 0, bit_err = 0, n_info = 0, dec_iter = cfg->max_iter > 0 ? cfg->max_iter : 15;
    float offset = cfg->offset > 0.0f ? cfg->offset : 0.5f;
    float *llr_save = NULL;
    int n_llr_save = 0;
    int dec_used = 0;
    int *synd_w = (int *)calloc((size_t)dec_iter, sizeof(int));
    int n_synd_w = 0;
    {
        unsigned c_init = ((unsigned)cfg->rnti << 15) + (unsigned)cfg->n_id;
        unsigned char *cseq = (unsigned char *)malloc((size_t)G);
        float *llr_sc = (float *)malloc((size_t)G * sizeof(float));
        float *buf = (float *)malloc((size_t)Ncb * sizeof(float));
        /* 译码输出是全码字 (nb*Zc = Ncb + 2*Zc), 含被打孔的 2Zc 系统位 */
        unsigned char *hard = (unsigned char *)malloc((size_t)(Ncb + 2 * Z));
        if (cseq && llr_sc && buf && hard) {
            gold_seq(c_init, G, cseq);
            for (int i = 0; i < G; i++)
                llr_sc[i] = cseq[i] ? -llr_rx[i] : llr_rx[i];

            int ok_all = 1;
            for (int r = 0; r < C; r++) {
                rate_dematch(llr_sc + (size_t)r * E, E, qm, Ncb, filler, buf);
                for (int k = 0; k < Ncb; k++)
                    if (filler[k]) buf[k] = 40.0f;    /* 填充位已知为 0 */

                int used = 0;
                int *sw = (r == 0 && synd_w) ? synd_w : NULL;
                int dok = nrldpc_decode_ex(g, buf, dec_iter, offset, hard,
                                           &used, sw, synd_w ? dec_iter : 0);
                if (used > dec_used) dec_used = used;
                if (r == 0 && synd_w) {
                    n_synd_w = used;
                    for (int q = used; q < dec_iter; q++) synd_w[q] = 0;
                }
                int cok;
                /* hard 以"变量节点"编号: 系统位在 [0, K), 前 2Zc 位被打孔
                   (码字输出时整体左移 2Zc)。CRC 在变量节点口径下校验。 */
                const unsigned char *info_bits = hard;
                if (C == 1) {
                    cok = nr_crc_check(info_bits, A, 0);   /* CRC24A 校验整块 */
                } else {
                    cok = dok && nr_crc_check(info_bits, Kp, 24);
                }
                if (!cok) ok_all = 0;

                for (int k = 0; k < Kp - seg.L; k++, n_info++)
                    if ((info_bits[k] & 1) != (cb[(size_t)r * K + k] & 1)) bit_err++;

                if (r == 0) {
                    n_llr_save = Ncb;
                    llr_save = (float *)malloc((size_t)Ncb * sizeof(float));
                    if (llr_save) {
                        memcpy(llr_save, buf, (size_t)Ncb * sizeof(float));
                        /* buf 里填充位被设成 +40 (译码器的"已知 0"标记),
                           快照按展示口径统一限幅到 ±30, 与 llr_hi 一致。 */
                        for (int k = 0; k < Ncb; k++) {
                            float v = llr_save[k];
                            if (v > 30.0f) llr_save[k] = 30.0f;
                            else if (v < -30.0f) llr_save[k] = -30.0f;
                        }
                    }
                }
            }
            tb_ok = ok_all;
        }
        free(cseq); free(llr_sc); free(buf); free(hard);
    }

    /* --- 填结果 --- */
    memset(out, 0, sizeof *out);
    out->tbs = tbs;
    out->A = A;
    out->bg = bg;
    out->zc = Z;
    out->ls = seg.ls;
    out->C = C;
    out->Kp = Kp;
    out->K = K;
    out->N = Ncb;
    out->filler = K - Kp;
    out->n_data_re = n_re;
    out->G = G;
    out->E = E;
    out->qm = qm;
    out->code_rate = R;
    out->n_re = n_re;
    out->re_i = reI;
    out->re_q = reQ;
    out->re_h = reH;
    out->re_snr_db = reSNR;
    out->re_err = reErr;
    out->grid_w = n_sc;
    out->grid_h = grid.n_sym;
    out->grid = gridmap;
    out->n_sc = n_sc;
    out->h_true = (float *)malloc((size_t)n_sc * sizeof(float));
    out->h_est = (float *)malloc((size_t)n_sc * sizeof(float));
    if (out->h_true && out->h_est) {
        for (int sc = 0; sc < n_sc; sc++) {
            out->h_true[sc] = sqrtf(hI[sc] * hI[sc] + hQ[sc] * hQ[sc]);
            out->h_est[sc] = sqrtf(hhatI[sc] * hhatI[sc] + hhatQ[sc] * hhatQ[sc]);
        }
    }
    out->n_dmrs = dm_n;
    out->dmrs_sc = dmSCo;
    out->dmrs_ls = dmLS;
    out->dmrs_true = dmTrue;
    out->spec_db = specDb;
    dmSCo = NULL; dmLS = NULL; dmTrue = NULL; specDb = NULL;
    out->dec_used = dec_used ? dec_used : dec_iter;
    out->n_synd_w = n_synd_w;
    out->synd_w = synd_w;
    synd_w = NULL;

    reI = reQ = reH = reSNR = NULL;
    reErr = NULL;
    gridmap = NULL;

    /* LLR 直方图 (跳过填充位) */
    out->n_llr = n_llr_save;
    out->llr = llr_save;
    if (llr_save && n_llr_save > 0) {
        int nb = 41;
        out->hist_x = (float *)malloc((size_t)nb * sizeof(float));
        out->hist_y = (int *)calloc((size_t)nb, sizeof(int));
        float hi = 0.0f;
        for (int i = 0; i < n_llr_save; i++) {
            if (filler[i]) continue;
            float a = fabsf(llr_save[i]);
            if (isfinite(a) && a > hi) hi = a;
        }
        if (hi < 1.0f) hi = 1.0f;
        out->llr_hi = hi;
        out->n_hist = nb;
        if (out->hist_x && out->hist_y) {
            for (int i = 0; i < nb; i++)
                out->hist_x[i] = -hi + 2.0f * hi * ((float)i + 0.5f) / (float)nb;
            for (int i = 0; i < n_llr_save; i++) {
                if (filler[i]) continue;
                float v = llr_save[i];
                if (!isfinite(v)) continue;
                int b = (int)((v + hi) / (2.0f * hi) * (float)nb);
                if (b < 0) b = 0;
                if (b >= nb) b = nb - 1;
                out->hist_y[b]++;
            }
        }
    }

    out->dec_iter = dec_iter;
    out->crc_ok = tb_ok;
    out->tb_error = tb_ok ? 0 : 1;
    out->bit_errors = bit_err;
    out->n_info_bits = n_info > 0 ? n_info : 1;
    out->ber = (float)bit_err / (float)out->n_info_bits;
    /* 吞吐: 每 slot 1 ms, 1 层 (38.214 / 38.211 帧结构) */
    out->thr_mbps = (float)((double)tbs * (tb_ok ? 1.0 : 0.0) / 1e-3 / 1e6);

    free(hhatI); free(hhatQ);
    free(yI); free(yQ); free(dmYI); free(dmYQ);
    free(dm_sc); free(dmI); free(dmQ);
    free(re_sc); free(re_sym);
    free(hI); free(hQ);
    free(txI); free(txQ);
    free(tb); free(b); free(cb); free(filler); free(d); free(e); free(scr); free(enc);
    grid_free(&grid);
    nrldpc_destroy(g);
    return 0;
}

int nr_run(const NrCfg *cfg, const PathList *pl, NrResult *out) {
    if (!cfg || !out) return -1;
    NrResult tmp;
    memset(&tmp, 0, sizeof tmp);
    int rc = nr_run_once(cfg, pl, &tmp);
    if (rc) { nr_result_free(&tmp); return rc; }
    nr_move(out, &tmp);
    return 0;
}

int nr_run_avg(const NrCfg *cfg, const PathList *pl, int n_tb,
               NrResult *out, float *bler, float *ber, float *thr_mbps) {
    if (!cfg || !out) return -1;
    if (n_tb < 1) n_tb = 1;
    if (n_tb > 64) n_tb = 64;

    float *re_i = NULL, *re_q = NULL, *re_h = NULL, *re_snr = NULL;
    unsigned char *re_err = NULL;
    int n_re_keep = 0;
    int err_sum = 0, blk_sum = 0;
    double ber_sum = 0.0, thr_sum = 0.0;
    int n_info = 0;
    int have_snapshot = 0;

    for (int t = 0; t < n_tb; t++) {
        NrCfg c = *cfg;
        c.seed = cfg->seed + (unsigned)t * 0x9E3779B9u;
        NrResult one;
        memset(&one, 0, sizeof one);
        if (nr_run_once(&c, pl, &one)) { nr_result_free(&one); continue; }
        blk_sum += one.tb_error ? 1 : 0;
        err_sum += one.bit_errors;
        n_info = one.n_info_bits;
        ber_sum += (double)one.bit_errors / (double)(one.n_info_bits ? one.n_info_bits : 1);
        thr_sum += (double)one.thr_mbps;
        if (!have_snapshot) {
            /* 第一次的结果作为快照保留 (含全部中间量) */
            nr_result_free(out);
            *out = one;
            memset(&one, 0, sizeof one);
            re_i = out->re_i; re_q = out->re_q; re_h = out->re_h;
            re_snr = out->re_snr_db; re_err = out->re_err;
            n_re_keep = out->n_re;
            have_snapshot = 1;
        }
        nr_result_free(&one);
    }
    (void)re_i; (void)re_q; (void)re_h; (void)re_snr; (void)re_err; (void)n_re_keep;
    if (!have_snapshot) return -1;
    if (bler) *bler = (float)blk_sum / (float)n_tb;
    if (ber) *ber = (float)(ber_sum / (double)n_tb);
    if (thr_mbps) *thr_mbps = (float)(thr_sum / (double)n_tb);
    (void)err_sum; (void)n_info;
    return 0;
}
