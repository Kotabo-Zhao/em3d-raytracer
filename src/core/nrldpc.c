#include "em3d/trace.h"
#include "em3d/nrldpc.h"
#include "em3d/platform.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "nrldpc_tables.h"

/* TS 38.212 Table 5.3.2-1: sets of LDPC lifting size Z (0 表示该槽位无值) */
static const int ZC_SET[8][8] = {
    { 2,   4,   8,  16,  32,  64, 128, 256 },
    { 3,   6,  12,  24,  48,  96, 192, 384 },
    { 5,  10,  20,  40,  80, 160, 320,   0 },
    { 7,  14,  28,  56, 112, 224,   0,   0 },
    { 9,  18,  36,  72, 144, 288,   0,   0 },
    { 11, 22,  44,  88, 176, 352,   0,   0 },
    { 13, 26,  52, 104, 208,   0,   0,   0 },
    { 15, 30,  60, 120, 240,   0,   0,   0 },
};

static int zc_in_set(int ls, int zc) {
    if (ls < 0 || ls > 7) return 0;
    for (int i = 0; i < 8; i++)
        if (ZC_SET[ls][i] == zc) return 1;
    return 0;
}

/* 由 Kb 与 K' 选 Zc: 所有 set 中满足 Kb*Zc >= K' 的最小 Zc (38.212 §5.2.2) */
int nrldpc_pick_zc(int bg, int kb, int kprime, int *zc) {
    if (!zc || (bg != 1 && bg != 2) || kb <= 0 || kprime <= 0) return -1;
    int best = 0, best_ls = -1;
    for (int ls = 0; ls < 8; ls++) {
        for (int i = 0; i < 8; i++) {
            int z = ZC_SET[ls][i];
            if (z <= 0) continue;
            if (kb * z < kprime) continue;
            if (best == 0 || z < best) { best = z; best_ls = ls; }
        }
    }
    if (best == 0) return -1;
    *zc = best;
    return best_ls;
}

/* ---------------- GF(2) 位矩阵 ---------------- */
typedef struct {
    int n;          /* 阶数 */
    int words;      /* 每行 64 位字数 */
    unsigned long long *a;
} BitMat;

static int bm_init(BitMat *m, int n) {
    m->n = n;
    m->words = (n + 63) / 64;
    size_t tot = (size_t)n * (size_t)m->words;
    m->a = (unsigned long long *)calloc(tot ? tot : 1, sizeof(unsigned long long));
    return m->a ? 0 : -1;
}
static void bm_free(BitMat *m) { free(m->a); m->a = NULL; }

static void bm_set(BitMat *m, int r, int c) {
    m->a[(size_t)r * m->words + (c >> 6)] |= 1ull << (c & 63);
}
static int bm_get(const BitMat *m, int r, int c) {
    return (int)((m->a[(size_t)r * m->words + (c >> 6)] >> (c & 63)) & 1ull);
}

/* 求逆 (GF(2) Gauss-Jordan)。singular 返回 -1。 */
static int bm_invert(const BitMat *src, BitMat *dst) {
    int n = src->n, w = src->words;

    /* 增广矩阵: [src | I], 行宽 2n 位 */
    int w2 = (2 * n + 63) / 64;
    unsigned long long *aug =
        (unsigned long long *)calloc((size_t)n * (size_t)w2, sizeof(unsigned long long));
    if (!aug) return -1;
    for (int r = 0; r < n; r++) {
        for (int c = 0; c < n; c++)
            if (bm_get(src, r, c)) aug[(size_t)r * w2 + (c >> 6)] |= 1ull << (c & 63);
        aug[(size_t)r * w2 + ((n + r) >> 6)] |= 1ull << ((n + r) & 63);
    }

    for (int col = 0; col < n; col++) {
        int piv = -1;
        for (int r = col; r < n; r++)
            if (aug[(size_t)r * w2 + (col >> 6)] >> (col & 63) & 1ull) { piv = r; break; }
        if (piv < 0) { free(aug); return -1; }
        if (piv != col) {
            for (int k = 0; k < w2; k++) {
                unsigned long long tmp = aug[(size_t)piv * w2 + k];
                aug[(size_t)piv * w2 + k] = aug[(size_t)col * w2 + k];
                aug[(size_t)col * w2 + k] = tmp;
            }
        }
        for (int r = 0; r < n; r++) {
            if (r == col) continue;
            if (!((aug[(size_t)r * w2 + (col >> 6)] >> (col & 63)) & 1ull)) continue;
            for (int k = 0; k < w2; k++)
                aug[(size_t)r * w2 + k] ^= aug[(size_t)col * w2 + k];
        }
    }

    /* 结果在右半部分 */
    for (int r = 0; r < n; r++)
        for (int c = 0; c < n; c++)
            if ((aug[(size_t)r * w2 + ((n + c) >> 6)] >> ((n + c) & 63)) & 1ull)
                bm_set(dst, r, c);

    free(aug);
    (void)w;
    return 0;
}

/* ---------------- 建图 ---------------- */

/* 把前 4 行的校验块系统 (4Zc × 4Zc) 预先求逆: 之后每码块只需矩阵-向量乘。 */
static int build_parity_inverse(NrLdpc *g) {
    if (g->inv_ready) return 0;
    int zc = g->zc, n = 4 * zc;
    BitMat M;
    if (bm_init(&M, n)) return -1;
    for (int e = 0; e < g->nedge; e++) {
        int r = g->er[e], c = g->ec[e], s = g->es[e];
        if (r >= 4) continue;
        int p = c - g->kb;                 /* 0..3 */
        if (p < 0 || p > 3) continue;
        for (int a = 0; a < zc; a++)
            bm_set(&M, r * zc + a, p * zc + (a + s) % zc);
    }
    BitMat Inv;
    if (bm_init(&Inv, n)) { bm_free(&M); return -1; }
    if (bm_invert(&M, &Inv)) { bm_free(&M); bm_free(&Inv); return -1; }
    g->inv = Inv.a;                        /* 接管所有权 */
    g->inv_ready = 1;
    bm_free(&M);
    return 0;
}

NrLdpc *nrldpc_create(int bg, int ls, int zc) {
    if ((bg != 1 && bg != 2) || ls < 0 || ls > 7 || zc <= 0) return NULL;
    if (!zc_in_set(ls, zc)) return NULL;

    NrLdpc *g = (NrLdpc *)calloc(1, sizeof *g);
    if (!g) return NULL;
    g->bg = bg;
    g->ls = ls;
    g->zc = zc;

    const NrBgEntry *tab;
    int nent;
    if (bg == 1) {
        tab = NR_BG1_TAB; nent = NR_BG1_N;
        g->mb = NR_BG1_ROWS; g->nb = NR_BG1_COLS; g->kb = NR_BG1_KB;
    } else {
        tab = NR_BG2_TAB; nent = NR_BG2_N;
        g->mb = NR_BG2_ROWS; g->nb = NR_BG2_COLS; g->kb = NR_BG2_KB;
    }
    g->k = g->kb * zc;
    g->n = (g->nb - 2) * zc;               /* 打孔前 2Zc */
    g->nedge = nent;

    size_t ne = (size_t)nent;
    g->er = (int *)malloc(ne * sizeof(int));
    g->ec = (int *)malloc(ne * sizeof(int));
    g->es = (int *)malloc(ne * sizeof(int));
    g->row_off = (int *)calloc((size_t)g->mb + 1, sizeof(int));
    g->col_off = (int *)calloc((size_t)g->nb + 1, sizeof(int));
    g->csc_e = (int *)malloc(ne * sizeof(int));
    if (!g->er || !g->ec || !g->es || !g->row_off || !g->col_off || !g->csc_e) {
        nrldpc_destroy(g);
        return NULL;
    }

    for (int e = 0; e < nent; e++) {
        g->er[e] = tab[e].i;
        g->ec[e] = tab[e].j;
        g->es[e] = (int)(tab[e].v[ls] % (unsigned)zc);
        g->row_off[tab[e].i + 1]++;
        g->col_off[tab[e].j + 1]++;
    }
    for (int r = 0; r < g->mb; r++) g->row_off[r + 1] += g->row_off[r];
    for (int c = 0; c < g->nb; c++) g->col_off[c + 1] += g->col_off[c];

    /* CSC: 按列重排边号, 需要行内的临时游标 */
    int *cur = (int *)malloc(((size_t)g->nb + 1) * sizeof(int));
    if (!cur) { nrldpc_destroy(g); return NULL; }
    memcpy(cur, g->col_off, ((size_t)g->nb + 1) * sizeof(int));
    for (int e = 0; e < nent; e++) g->csc_e[cur[g->ec[e]]++] = e;
    free(cur);

    if (build_parity_inverse(g)) { nrldpc_destroy(g); return NULL; }
    return g;
}

void nrldpc_destroy(NrLdpc *g) {
    if (!g) return;
    free(g->er); free(g->ec); free(g->es);
    free(g->row_off); free(g->col_off); free(g->csc_e);
    free(g->inv);
    free(g);
}

/* ---------------- 编码 ---------------- */

/* 第 r 个校验行中, 变量节点 (块列 c, 行位置 a) 的编号 */
static inline int var_of(const NrLdpc *g, int c, int s, int a) {
    return c * g->zc + (a + s) % g->zc;
}

static void row_xor(const NrLdpc *g, const unsigned char *x, int r,
                    unsigned char *acc, int skip_col, int skip_p) {
    int zc = g->zc;
    memset(acc, 0, (size_t)zc);
    for (int e = g->row_off[r]; e < g->row_off[r + 1]; e++) {
        int c = g->ec[e];
        if (skip_col >= 0 && c == skip_col) continue;
        if (skip_p >= 0 && c >= g->kb && c - g->kb == skip_p) continue;
        int s = g->es[e];
        for (int a = 0; a < zc; a++)
            acc[a] ^= x[var_of(g, c, s, a)];
    }
}

int nrldpc_encode(NrLdpc *g, const unsigned char *info, unsigned char *x) {
    if (!g || !info || !x) return -1;
    int zc = g->zc;
    size_t nv = (size_t)g->nb * (size_t)zc;
    memset(x, 0, nv);
    for (int i = 0; i < g->k; i++) x[i] = info[i] ? 1 : 0;

    /* RHS: 前 4 行中系统位部分的异或 */
    unsigned char *rhs = (unsigned char *)malloc((size_t)4 * (size_t)zc);
    unsigned char *acc = (unsigned char *)malloc((size_t)zc);
    if (!rhs || !acc) { free(rhs); free(acc); return -1; }

    for (int r = 0; r < 4; r++) {
        row_xor(g, x, r, acc, -1, -1);          /* 此时校验位仍为 0 */
        memcpy(rhs + (size_t)r * zc, acc, (size_t)zc);
    }

    /* p = M^-1 * rhs, M 为 4Zc 阶 */
    int n = 4 * zc, w = (n + 63) / 64;
    for (int r = 0; r < n; r++) {
        int bit = 0;
        const unsigned long long *row = g->inv + (size_t)r * (size_t)w;
        for (int k = 0; k < w; k++) {
            if (!row[k]) continue;
            unsigned long long v = row[k];
            while (v) {
                int b = em3d_ctz64(v);
                int col = k * 64 + b;
                if (col < n) bit ^= rhs[col];
                v &= v - 1;
            }
        }
        x[(size_t)g->kb * zc + r] = (unsigned char)bit;
    }

    /* 其余校验行逐行回代: 新块列 = kb + r, 系数移位 es */
    for (int r = 4; r < g->mb; r++) {
        int col = g->kb + r;
        int s = 0, found = 0;
        for (int e = g->row_off[r]; e < g->row_off[r + 1]; e++)
            if (g->ec[e] == col) { s = g->es[e]; found = 1; break; }
        row_xor(g, x, r, acc, col, -1);          /* 除未知块外的全部已知项 */
        for (int b = 0; b < zc; b++)
            x[(size_t)col * zc + b] = acc[(b - s + zc * 2) % zc];
        if (!found) { free(rhs); free(acc); return -1; }
    }

    free(rhs);
    free(acc);
    return 0;
}

int nrldpc_check(NrLdpc *g, const unsigned char *x) {
    if (!g || !x) return 0;
    int zc = g->zc;
    unsigned char *acc = (unsigned char *)malloc((size_t)zc);
    if (!acc) return 0;
    int ok = 1;
    for (int r = 0; r < g->mb && ok; r++) {
        row_xor(g, x, r, acc, -1, -1);
        for (int a = 0; a < zc; a++)
            if (acc[a]) { ok = 0; break; }
    }
    free(acc);
    return ok;
}

void nrldpc_syndrome(NrLdpc *g, const unsigned char *x, unsigned char *synd) {
    if (!g || !x || !synd) return;
    int zc = g->zc;
    for (int r = 0; r < g->mb; r++) {
        memset(synd + (size_t)r * zc, 0, (size_t)zc);
        for (int e = g->row_off[r]; e < g->row_off[r + 1]; e++) {
            int s = g->es[e], c = g->ec[e];
            for (int a = 0; a < zc; a++)
                synd[(size_t)r * zc + a] ^= x[var_of(g, c, s, a)];
        }
    }
}

/* ---------------- 分层 offset min-sum 译码 ---------------- */

int nrldpc_decode_ex(NrLdpc *g, const float *llr, int max_iter, float offset,
                     unsigned char *out, int *iters_out,
                     int *synd_hist, int synd_cap) {
    if (!g || !llr) return 0;
    int zc = g->zc;
    int nv = g->nb * zc;
    int ne = g->nedge * zc;

    float *app = (float *)malloc((size_t)nv * sizeof(float));
    float *msg = (float *)calloc((size_t)ne, sizeof(float));   /* check -> var */
    unsigned char *hard = (unsigned char *)malloc((size_t)nv);
    unsigned char *synd = (unsigned char *)malloc((size_t)g->mb * (size_t)zc);
    if (!app || !msg || !hard || !synd) {
        free(app); free(msg); free(hard); free(synd);
        return 0;
    }
    /* llr 长度 = 传输码字长度 n = (nb-2)*Zc; 前 2Zc 个系统位被打孔,
       按擦除处理 (LLR = 0)。 */
    for (int v = 0; v < 2 * zc; v++) app[v] = 0.0f;
    for (int v = 2 * zc; v < nv; v++) app[v] = llr[v - 2 * zc];

    if (max_iter < 1) max_iter = 1;
    if (!(offset >= 0.0f)) offset = 0.0f;
    EM3D_WATCH("app", app, EM3D_TV_F32, nv);
    EM3D_WATCH("msg", msg, EM3D_TV_F32, ne);
    EM3D_STEP("ldpc.init", 0, 0); /* @step ldpc.init */

    int ok = 0, used = 0;
    for (int it = 0; it < max_iter && !ok; it++) {
        /* IEEE OJCAS 2021 (Tarver et al.) 启发的 QC-LDPC 无取模展开 + 行缓存优化:
         * 消除内层 % zc 整数除法与重复 app/msg 访存 */
        for (int r = 0; r < g->mb; r++) {
            int e0 = g->row_off[r], e1 = g->row_off[r + 1];
            int deg = e1 - e0;
            if (deg <= 0) continue;
            int col_base[24], sh_mod[24];
            for (int j = 0; j < deg && j < 24; j++) {
                int b = e0 + j;
                col_base[j] = g->ec[b] * zc;
                int sh = g->es[b] % zc;
                if (sh < 0) sh += zc;
                sh_mod[j] = sh;
            }
            for (int a = 0; a < zc; a++) {
                float min1 = INFINITY, min2 = INFINITY;
                int idx_min1 = -1, sgn = 0;
                float q_buf[24];
                int   v_buf[24];
                for (int j = 0; j < deg && j < 24; j++) {
                    int idx = a + sh_mod[j];
                    if (idx >= zc) idx -= zc;
                    int v = col_base[j] + idx;
                    int e = (e0 + j) * zc + a;
                    float q = app[v] - msg[e];
                    q_buf[j] = q;
                    v_buf[j] = v;
                    float aq = fabsf(q);
                    if (q < 0.0f) sgn ^= 1;
                    if (aq < min1) { min2 = min1; min1 = aq; idx_min1 = j; }
                    else if (aq < min2) { min2 = aq; }
                }
                float m1_off = (isfinite(min1) && min1 > offset) ? (min1 - offset) : 0.0f;
                float m2_off = (isfinite(min2) && min2 > offset) ? (min2 - offset) : 0.0f;
                EM3D_SCALAR("min1", isfinite(min1) ? min1 : 0.0f); EM3D_SCALAR("min2", isfinite(min2) ? min2 : 0.0f);
                EM3D_SCALAR("argmin", idx_min1); EM3D_SCALAR("sgn", sgn);
                EM3D_STEP("ldpc.q", it + 1, r * zc + a); /* @step ldpc.q */
                for (int j = 0; j < deg && j < 24; j++) {
                    int e = (e0 + j) * zc + a;
                    float q = q_buf[j];
                    float mag = (j == idx_min1) ? m2_off : m1_off;
                    int sb = sgn ^ (q < 0.0f);
                    float ns = sb ? -mag : mag;
                    app[v_buf[j]] = q + ns;
                    msg[e] = ns;
                }
                EM3D_STEP("ldpc.update", it + 1, r * zc + a); /* @step ldpc.update */
            }
        }
        for (int v = 0; v < nv; v++) hard[v] = (app[v] < 0.0f) ? 1 : 0;
        /* 打孔位不参与 CRC 判决, 但仍须满足全部校验方程 */
        nrldpc_syndrome(g, hard, synd);
        ok = 1;
        int wsum = 0;
        for (int i = 0; i < g->mb * zc; i++)
            if (synd[i]) { ok = 0; wsum++; }
        used = it + 1;
        if (synd_hist && it < synd_cap) synd_hist[it] = wsum;
        EM3D_SCALAR("synd_w", wsum);
        EM3D_STEP("ldpc.syndrome", it + 1, g->mb * zc); /* @step ldpc.syndrome */
        if (ok) break;
    }
    if (iters_out) *iters_out = used;
    EM3D_WATCH("app", NULL, EM3D_TV_F32, nv);
    EM3D_WATCH("msg", NULL, EM3D_TV_F32, ne);

    if (out) memcpy(out, hard, (size_t)nv);
    free(app);
    free(msg);
    free(hard);
    free(synd);
    return ok;
}


static inline float ldpc_qclamp(float x, int bits, int frac) {
    if (bits <= 0) return x;
    float sc = ldexpf(1.0f, frac);
    float hi = ldexpf(1.0f, bits - 1) - 1.0f;
    float lo = -ldexpf(1.0f, bits - 1);
    float q = roundf(x * sc);
    if (q > hi) q = hi;
    if (q < lo) q = lo;
    return q / sc;
}

int nrldpc_decode_fixed(NrLdpc *g, const float *llr, int max_iter, float offset,
                        int q_llr_bits, int q_app_bits, int q_frac_bits,
                        unsigned char *out, int *iters,
                        int *synd_hist, int synd_cap) {
    if (!g || !llr || !out) return 0;
    if (q_llr_bits <= 0)
        return nrldpc_decode_ex(g, llr, max_iter, offset, out, iters, synd_hist, synd_cap);
    if (q_app_bits < q_llr_bits + 2) q_app_bits = q_llr_bits + 2;
    if (q_frac_bits < 1) q_frac_bits = 1;
    int q_msg_bits = q_llr_bits;

    int zc = g->zc;
    int nv = g->nb * zc;
    int ne = g->nedge * zc;
    float *app = (float *)calloc((size_t)nv, sizeof(float));
    float *c2v = (float *)calloc((size_t)ne, sizeof(float));
    unsigned char *hard = (unsigned char *)malloc((size_t)nv);
    unsigned char *synd = (unsigned char *)malloc((size_t)g->mb * (size_t)zc);
    if (!app || !c2v || !hard || !synd) {
        free(app); free(c2v); free(hard); free(synd);
        return 0;
    }
    int n_in = (g->nb - 2) * zc;
    for (int i = 0; i < n_in; i++)
        app[2 * zc + i] = ldpc_qclamp(llr[i], q_llr_bits, q_frac_bits);

    float q_off = ldpc_qclamp(offset, q_msg_bits, q_frac_bits);
    int ok = 0, it = 0;
    for (it = 0; it < max_iter; it++) {
        for (int r = 0; r < g->mb; r++) {
            int e0 = g->row_off[r], e1 = g->row_off[r + 1];
            int deg = e1 - e0;
            for (int a = 0; a < zc; a++) {
                float min1 = 1e30f, min2 = 1e30f;
                int idx1 = -1, sgn = 0;
                float v2c[32];
                for (int k = 0; k < deg; k++) {
                    int b = e0 + k;
                    int v = var_of(g, g->ec[b], g->es[b], a);
                    float msg = ldpc_qclamp(app[v] - c2v[b * zc + a], q_app_bits, q_frac_bits);
                    v2c[k] = msg;
                    if (msg < 0.0f) sgn ^= 1;
                    float mag = fabsf(msg);
                    if (mag < min1) { min2 = min1; min1 = mag; idx1 = k; }
                    else if (mag < min2) { min2 = mag; }
                }
                float m1 = min1 - q_off; if (m1 < 0.0f) m1 = 0.0f;
                float m2 = min2 - q_off; if (m2 < 0.0f) m2 = 0.0f;
                m1 = ldpc_qclamp(m1, q_msg_bits, q_frac_bits);
                m2 = ldpc_qclamp(m2, q_msg_bits, q_frac_bits);
                for (int k = 0; k < deg; k++) {
                    int b = e0 + k;
                    int v = var_of(g, g->ec[b], g->es[b], a);
                    int s = sgn ^ (v2c[k] < 0.0f ? 1 : 0);
                    float nm = s ? -((k == idx1) ? m2 : m1) : ((k == idx1) ? m2 : m1);
                    c2v[b * zc + a] = nm;
                    app[v] = ldpc_qclamp(v2c[k] + nm, q_app_bits, q_frac_bits);
                }
            }
        }
        for (int i = 0; i < nv; i++) hard[i] = (app[i] < 0.0f) ? 1u : 0u;
        nrldpc_syndrome(g, hard, synd);
        int bad = 0;
        for (int i = 0; i < g->mb * zc; i++) bad += synd[i];
        if (synd_hist && it < synd_cap) synd_hist[it] = bad;
        if (bad == 0) { ok = 1; it++; break; }
    }
    for (int i = 0; i < g->k; i++) out[i] = (app[i] < 0.0f) ? 1u : 0u;
    if (iters) *iters = it;
    free(app); free(c2v); free(hard); free(synd);
    return ok;
}

int nrldpc_decode_algo(NrLdpc *g, const float *llr, int max_iter, int algo, float param,
                       unsigned char *out, int *iters_out,
                       int *synd_hist, int synd_cap) {
    if (algo == NR_LDPC_OMS)
        return nrldpc_decode_ex(g, llr, max_iter, param > 0.0f ? param : 0.5f, out, iters_out, synd_hist, synd_cap);
    if (algo == NR_LDPC_MSA)
        return nrldpc_decode_ex(g, llr, max_iter, 0.0f, out, iters_out, synd_hist, synd_cap);
    if (!g || !llr) return 0;

    int zc = g->zc, nv = g->nb * zc, ne = g->nedge * zc;
    float *app = (float *)malloc((size_t)nv * sizeof(float));
    float *msg = (float *)calloc((size_t)ne, sizeof(float));
    unsigned char *hard = (unsigned char *)malloc((size_t)nv);
    unsigned char *synd = (unsigned char *)malloc((size_t)g->mb * (size_t)zc);
    if (!app || !msg || !hard || !synd) {
        free(app); free(msg); free(hard); free(synd); return 0;
    }
    for (int v = 0; v < 2 * zc; v++) app[v] = 0.0f;
    for (int v = 2 * zc; v < nv; v++) app[v] = llr[v - 2 * zc];
    if (max_iter < 1) max_iter = 1;
    float nms_alpha = (param > 0.1f && param <= 1.0f) ? param : 0.75f;

    int ok = 0, used = 0;
    for (int it = 0; it < max_iter && !ok; it++) {
        for (int r = 0; r < g->mb; r++) {
            int e0 = g->row_off[r], e1 = g->row_off[r + 1];
            int deg = e1 - e0;
            if (deg <= 0) continue;
            for (int a = 0; a < zc; a++) {
                if (algo == NR_LDPC_SPA) {
                    /* 精确和积 SPA: L_c2v = 2 * atanh( prod_{j!=i} tanh(q_j / 2) ) */
                    double tvals[32];
                    double prod_all = 1.0;
                    int zero_cnt = 0;
                    for (int k = 0; k < deg && k < 32; k++) {
                        int b = e0 + k, e = b * zc + a;
                        int v = var_of(g, g->ec[b], g->es[b], a);
                        double q = (double)(app[v] - msg[e]);
                        if (q > 18.0) q = 18.0; else if (q < -18.0) q = -18.0;
                        double th = tanh(0.5 * q);
                        tvals[k] = th;
                        if (fabs(th) < 1e-12) zero_cnt++;
                        else prod_all *= th;
                    }
                    for (int k = 0; k < deg && k < 32; k++) {
                        int b = e0 + k, e = b * zc + a;
                        int v = var_of(g, g->ec[b], g->es[b], a);
                        double p = 0.0;
                        if (zero_cnt == 0) p = prod_all / tvals[k];
                        else if (zero_cnt == 1 && fabs(tvals[k]) < 1e-12) p = prod_all;
                        if (p > 0.9999999) p = 0.9999999; else if (p < -0.9999999) p = -0.9999999;
                        float ns = (float)(2.0 * atanh(p));
                        app[v] += ns - msg[e];
                        msg[e] = ns;
                    }
                } else {
                    /* 分层 Normalized Min-Sum (NMS) */
                    float min1 = INFINITY, min2 = INFINITY;
                    int nmin1 = 0, sgn = 0;
                    for (int b = e0; b < e1; b++) {
                        int e = b * zc + a, v = var_of(g, g->ec[b], g->es[b], a);
                        float q = app[v] - msg[e], aq = fabsf(q);
                        if (q < 0.0f) sgn ^= 1;
                        if (aq < min1) { min2 = min1; min1 = aq; nmin1 = 1; }
                        else if (aq == min1) nmin1++;
                        else if (aq < min2) min2 = aq;
                    }
                    for (int b = e0; b < e1; b++) {
                        int e = b * zc + a, v = var_of(g, g->ec[b], g->es[b], a);
                        float q = app[v] - msg[e];
                        float mag = (fabsf(q) == min1 && nmin1 == 1) ? min2 : min1;
                        if (!isfinite(mag)) mag = 0.0f;
                        mag *= nms_alpha;
                        int sb = sgn ^ ((q < 0.0f) ? 1 : 0);
                        float ns = sb ? -mag : mag;
                        app[v] += ns - msg[e];
                        msg[e] = ns;
                    }
                }
            }
        }
        for (int v = 0; v < nv; v++) hard[v] = (app[v] < 0.0f) ? 1 : 0;
        nrldpc_syndrome(g, hard, synd);
        ok = 1; int wsum = 0;
        for (int i = 0; i < g->mb * zc; i++) if (synd[i]) { ok = 0; wsum++; }
        used = it + 1;
        if (synd_hist && it < synd_cap) synd_hist[it] = wsum;
    }
    if (iters_out) *iters_out = used;
    if (out) memcpy(out, hard, (size_t)nv);
    free(app); free(msg); free(hard); free(synd);
    return ok;
}
