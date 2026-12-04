/* anim_lib.c — 首批动画 (P10): 覆盖 L1–L2 全部课程模块 (M01–M10, M14)，并含 L3 的 CE/SBR/Turbo/Chol/QR/K-best/PMI/PF/DPD 步进。
 * 每个 run 函数只调用 em3d 核心函数, 把每帧结果推上探针总线; 不在这里重写算法。 */
#include "em3d/anim.h"
#include "em3d/algo.h"
#include "em3d/channel.h"
#include "em3d/chan38901.h"
#include "em3d/mimo_rx.h"
#include "em3d/nr_grid.h"
#include "em3d/nr_rx.h"
#include "em3d/nrldpc.h"
#include "em3d/rawce.h"
#include "em3d/platform.h"
#include "nr_phy_internal.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* 确定性的小随机数 (splitmix64), 只用于生成激励比特; 与线程、时间无关 */
static uint64_t sm64(uint64_t *s) {
    uint64_t z = (*s += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}
static double gauss(uint64_t *s) {
    double u1 = ((sm64(s) >> 11) + 0.5) * (1.0 / 9007199254740992.0), u2 = (sm64(s) >> 11) * (1.0 / 9007199254740992.0);
    return sqrt(-2.0 * log(u1)) * cos(6.283185307179586 * u2);
}
static void cap(char *buf, size_t n, const char *fmt, double a, double b) { snprintf(buf, n, fmt, a, b); }

/* 小规模链路配置: 教学规模下每帧一次 nr_run 也在毫秒级 */
static void small_cfg(NrCfg *c, uint64_t seed) {
    nr_default_cfg(c);
    c->n_prb = 6; c->mcs = 9; c->n_rx = 1; c->n_layers = 1; c->seed = seed;
}

/* ---- a01 M01: 星座与 LLR 随 SNR 变化 ---- */
static int run_constellation(const AnimArgs *a, AnimBus *b) {
    NrCfg c; small_cfg(&c, a->seed);
    c.mcs = (int)a->p[2];
    PathList pl; chan_make_preset(CHAN_PRESET_AWGN, 3.5, a->seed, &pl);
    NrResult *r = (NrResult *)malloc(sizeof *r);
    if (!r) return -1;
    anim_bus_set_timebase(b, ANIM_TB_PARAM, "SNR dB");
    int t_snr = anim_bus_track(b, "snr_db", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "dB");
    int t_evm = anim_bus_track(b, "evm_pct", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "%");
    int t_ber = anim_bus_track(b, "ber", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "");
    NrProbeSink sink = anim_bus_nr_sink(b);
    const int nf = 12;
    for (int i = 0; i < nf; i++) {
        double snr = a->p[0] + (a->p[1] - a->p[0]) * i / (nf - 1);
        c.snr_db = snr;
        anim_bus_frame(b, snr, NULL);
        if (nr_run_probe(&c, &pl, &sink, r)) { free(r); return -1; }
        anim_bus_put1(b, t_snr, snr); anim_bus_put1(b, t_evm, r->evm_pct); anim_bus_put1(b, t_ber, r->ber);
    }
    free(r);
    int k = anim_bus_find(b, "llr.descr"); if (k >= 0) anim_bus_set_view(b, k, ANIM_VIEW_LINE, 0);
    k = anim_bus_find(b, "ce.h_true"); if (k >= 0) anim_bus_set_view(b, k, ANIM_VIEW_LINE, 0);
    k = anim_bus_find(b, "ce.h_est"); if (k >= 0) anim_bus_set_view(b, k, ANIM_VIEW_LINE, 0);
    return 0;
}

/* ---- a02 M02: CRC24A 移位与 Gold 加扰逐比特 ---- */
static int run_crc_gold(const AnimArgs *a, AnimBus *b) {
    int n = (int)a->p[0];
    uint32_t cinit = (uint32_t)a->p[1];
    uint8_t *bits = (uint8_t *)malloc((size_t)n), *c = (uint8_t *)malloc((size_t)n);
    double *scr = (double *)calloc((size_t)n, sizeof(double)), reg[24];
    if (!bits || !c || !scr) { free(bits); free(c); free(scr); return -1; }
    uint64_t s = a->seed;
    for (int i = 0; i < n; i++) bits[i] = (uint8_t)(sm64(&s) & 1);
    gold_generate(cinit, 1600, n, c);   /* TS 38.211 §5.2.1: Nc = 1600 */
    anim_bus_set_timebase(b, ANIM_TB_SAMPLE, "bit");
    int t_in = anim_bus_track(b, "in.bit", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "bit");
    int t_reg = anim_bus_track(b, "crc24a.reg", ANIM_REAL, 24, ANIM_VIEW_BITS, 0, "");
    int t_c = anim_bus_track(b, "gold.c", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "bit");
    int t_s = anim_bus_track(b, "scrambled", ANIM_REAL, n, ANIM_VIEW_BITS, 0, "");
    for (int k = 0; k <= n; k++) {
        char cp[96];
        cap(cp, sizeof cp, "已处理 %.0f 比特: 寄存器 = CRC24A(前 %.0f 比特)", k, k);
        anim_bus_frame(b, k, cp);
        uint32_t crc = nr_crc24a(bits, k);
        for (int j = 0; j < 24; j++) reg[j] = (crc >> (23 - j)) & 1;
        anim_bus_put(b, t_reg, reg, 24);
        if (k < n) {
            anim_bus_put1(b, t_in, bits[k]); anim_bus_put1(b, t_c, c[k]);
            scr[k] = bits[k] ^ c[k];
        }
        anim_bus_put(b, t_s, scr, n);
    }
    free(bits); free(c); free(scr);
    return 0;
}

/* ---- a03 M03: LDPC 分层 min-sum 每轮迭代后的错误比特与伴随式 ---- */
static int run_ldpc(const AnimArgs *a, AnimBus *b) {
    int zc = (int)a->p[1], iters = (int)a->p[2];
    int ls = -1;
    static const int sets[8][8] = { {2,4,8,16,32,64,128,256}, {3,6,12,24,48,96,192,384}, {5,10,20,40,80,160,320,0},
                                    {7,14,28,56,112,224,0,0}, {9,18,36,72,144,288,0,0}, {11,22,44,88,176,352,0,0},
                                    {13,26,52,104,208,0,0,0}, {15,30,60,120,240,0,0,0} };
    for (int i = 0; i < 8 && ls < 0; i++) for (int j = 0; j < 8; j++) if (sets[i][j] == zc) { ls = i; break; }
    if (ls < 0) return -1;
    NrLdpc *g = nrldpc_create(2, ls, zc);
    if (!g) return -1;
    int N = g->nb * zc;
    unsigned char *info = (unsigned char *)malloc((size_t)g->k), *x = (unsigned char *)malloc((size_t)N), *hd = (unsigned char *)malloc((size_t)N);
    float *llr = (float *)malloc((size_t)N * sizeof(float));
    double *err = (double *)malloc((size_t)N * sizeof(double)), *ch = (double *)malloc((size_t)N * sizeof(double));
    int *synd = (int *)malloc((size_t)(iters + 1) * sizeof(int));
    int rc = -1;
    if (!info || !x || !hd || !llr || !err || !ch || !synd) goto out;
    uint64_t s = a->seed;
    for (int i = 0; i < g->k; i++) info[i] = (unsigned char)(sm64(&s) & 1);
    if (nrldpc_encode(g, info, x)) goto out;
    double rate = (double)g->k / g->n, ebn0 = pow(10.0, a->p[0] / 10.0), sigma = sqrt(1.0 / (2.0 * rate * ebn0));
    for (int i = 0; i < N; i++) {
        if (i < 2 * zc) { llr[i] = 0; ch[i] = 0; continue; }   /* 打孔: 擦除 */
        double y = (x[i] ? -1.0 : 1.0) + sigma * gauss(&s);
        llr[i] = (float)(2.0 * y / (sigma * sigma)); ch[i] = llr[i];
    }
    anim_bus_set_timebase(b, ANIM_TB_ITER, "iter");
    int t_ch = anim_bus_track(b, "ldpc.ch_llr", ANIM_REAL, N, ANIM_VIEW_LINE, 0, "");
    int t_err = anim_bus_track(b, "ldpc.err_bits", ANIM_REAL, N, ANIM_VIEW_HEAT, g->nb > 0 ? zc : 0, "");
    int t_ne = anim_bus_track(b, "ldpc.n_err", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "bit");
    int t_sw = anim_bus_track(b, "ldpc.syndrome_weight", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "");
    for (int it = 0; it <= iters; it++) {
        int ne = 0, sw = 0, used = 0;
        if (it == 0) {   /* 第 0 帧: 信道硬判决 */
            for (int i = 0; i < N; i++) hd[i] = llr[i] < 0;
            unsigned char *sy = (unsigned char *)malloc((size_t)g->mb * zc);
            if (sy) { nrldpc_syndrome(g, hd, sy); for (int i = 0; i < g->mb * zc; i++) sw += sy[i]; free(sy); }
        } else {
            nrldpc_decode_ex(g, llr + 2 * zc, it, 0.5f, hd, &used, synd, iters + 1);   /* 输入是传输的 (nb-2)·Zc 个 LLR */
            sw = used > 0 ? synd[used - 1] : 0;
        }
        for (int i = 0; i < N; i++) { err[i] = hd[i] != x[i]; ne += (int)err[i]; }
        char cp[96];
        if (it) cap(cp, sizeof cp, "第 %.0f 轮分层迭代后, 伴随式重量 %.0f", it, sw);
        else cap(cp, sizeof cp, "迭代前: 信道硬判决, %.0f 个错误比特, 伴随式重量 %.0f", ne, sw);
        anim_bus_frame(b, it, cp);
        if (it == 0) anim_bus_put(b, t_ch, ch, N);
        anim_bus_put(b, t_err, err, N); anim_bus_put1(b, t_ne, ne); anim_bus_put1(b, t_sw, sw);
        if (it > 0 && used < it) break;   /* 已提前收敛 */
    }
    rc = 0;
out:
    free(info); free(x); free(hd); free(llr); free(err); free(ch); free(synd);
    nrldpc_destroy(g);
    return rc;
}

/* ---- a04 M04: 环形缓冲速率匹配, IR 每次重传读到哪里 ---- */
static int run_harq(const AnimArgs *a, AnimBus *b) {
    const int bg = 2, zc = (int)a->p[0], qm = 2;
    const int K = 10 * zc, Kp = K - (int)a->p[2], Ncb = 50 * zc;
    int E = (int)(a->p[1] * Ncb) / qm * qm;
    if (Kp < 2 * zc || E < qm) return -1;
    static const int rvs[4] = { 0, 2, 3, 1 };
    uint8_t *d = (uint8_t *)malloc((size_t)Ncb), *o = (uint8_t *)malloc((size_t)E);
    int *idx = (int *)malloc((size_t)E * sizeof(int));
    double *cover = (double *)calloc((size_t)Ncb, sizeof(double)), *now = (double *)malloc((size_t)Ncb * sizeof(double));
    if (!d || !o || !idx || !cover || !now) { free(d); free(o); free(idx); free(cover); free(now); return -1; }
    anim_bus_set_timebase(b, ANIM_TB_SLOT, "tx");
    int t_cov = anim_bus_track(b, "rm.coverage", ANIM_REAL, Ncb, ANIM_VIEW_HEAT, 10, "次");
    int t_now = anim_bus_track(b, "rm.this_tx", ANIM_REAL, Ncb, ANIM_VIEW_HEAT, 10, "");
    int t_k0 = anim_bus_track(b, "rm.k0", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "");
    int t_frac = anim_bus_track(b, "rm.covered_frac", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "");
    int nbits = 0; while ((1 << nbits) < Ncb) nbits++;
    for (int tx = 0; tx < 4; tx++) {
        int rv = rvs[tx];
        /* 位平面法: 把下标的第 p 位当作 d 送进 nr_rate_match_cb, 由输出复原每个输出比特来自哪个缓冲位置 */
        memset(idx, 0, (size_t)E * sizeof(int));
        for (int p = 0; p < nbits; p++) {
            for (int i = 0; i < Ncb; i++) d[i] = (uint8_t)((i >> p) & 1);
            nr_rate_match_cb(d, Ncb, K, Kp, zc, bg, rv, E, qm, o);
            for (int i = 0; i < E; i++) idx[i] |= (int)o[i] << p;
        }
        for (int i = 0; i < Ncb; i++) now[i] = 0;
        for (int i = 0; i < E; i++) if (idx[i] >= 0 && idx[i] < Ncb) { now[idx[i]] = 1; cover[idx[i]] += 1; }
        int got = 0;
        for (int i = 0; i < Ncb; i++) got += cover[i] > 0;
        char cp[128];
        snprintf(cp, sizeof cp, "第 %d 次传输 rv=%d, k0=%d; 累计覆盖 %.0f%% 的环形缓冲", tx + 1, rv, nr_rm_k0(bg, rv, zc, Ncb), 100.0 * got / Ncb);
        anim_bus_frame(b, tx + 1, cp);
        anim_bus_put(b, t_cov, cover, Ncb); anim_bus_put(b, t_now, now, Ncb);
        anim_bus_put1(b, t_k0, nr_rm_k0(bg, rv, zc, Ncb)); anim_bus_put1(b, t_frac, (double)got / Ncb);
    }
    free(d); free(o); free(idx); free(cover); free(now);
    return 0;
}

/* ---- a05 M05: 资源网格逐符号填充 ---- */
static int run_grid(const AnimArgs *a, AnimBus *b) {
    NrSlotCfg c; nr_slot_cfg_default(&c);
    c.n_prb = (int)a->p[0]; c.add_pos = (int)a->p[1]; c.ptrs_en = a->p[2] > 0; c.seed = a->seed;
    int nsc = 12 * c.n_prb;
    uint8_t *type = (uint8_t *)malloc((size_t)14 * nsc);
    float *grid = (float *)malloc((size_t)14 * nsc * 2 * sizeof(float));
    double *show = (double *)malloc((size_t)14 * nsc * sizeof(double)), *sym = (double *)malloc((size_t)nsc * 2 * sizeof(double));
    int rc = -1;
    if (!type || !grid || !show || !sym || nr_build_pdsch_slot(&c, type, grid)) goto out;
    anim_bus_set_timebase(b, ANIM_TB_SYMBOL, "OFDM symbol");
    int t_t = anim_bus_track(b, "grid.re_type", ANIM_REAL, 14 * nsc, ANIM_VIEW_HEAT, 14, "0空1数据2DMRS3PTRS4控制");
    int t_s = anim_bus_track(b, "grid.symbol_iq", ANIM_COMPLEX, nsc, ANIM_VIEW_SCATTER, 0, "");
    int t_n = anim_bus_track(b, "grid.data_re", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "RE");
    static const char *names[] = { "空", "数据", "DM-RS", "PT-RS", "控制" };
    int ndata = 0;
    for (int i = 0; i < 14 * nsc; i++) show[i] = -1;
    for (int l = 0; l < 14; l++) {
        int cnt[5] = { 0 };
        for (int k = 0; k < nsc; k++) {
            int ty = type[l * nsc + k];
            show[l * nsc + k] = ty; if (ty >= 0 && ty < 5) cnt[ty]++;
            sym[2 * k] = grid[2 * (l * nsc + k)]; sym[2 * k + 1] = grid[2 * (l * nsc + k) + 1];
        }
        ndata += cnt[1];
        int dom = 0; for (int t = 1; t < 5; t++) if (cnt[t] > cnt[dom]) dom = t;
        char cp[128];
        snprintf(cp, sizeof cp, "符号 l=%d: 主要是%s (数据 %d, DM-RS %d, PT-RS %d)", l, names[dom], cnt[1], cnt[2], cnt[3]);
        anim_bus_frame(b, l, cp);
        anim_bus_put(b, t_t, show, 14 * nsc); anim_bus_put(b, t_s, sym, nsc); anim_bus_put1(b, t_n, ndata);
    }
    rc = 0;
out:
    free(type); free(grid); free(show); free(sym);
    return rc;
}

/* ---- a06 M06: TR 38.901 路损随距离, LOS 概率与断点 ---- */
static int run_pathloss(const AnimArgs *a, AnimBus *b) {
    C38Scenario sc = (C38Scenario)(int)a->p[1];
    C38Link l; c38_link_default(sc, a->p[0], &l);
    double dbp = c38_breakpoint_m(sc, &l);
    anim_bus_set_timebase(b, ANIM_TB_PARAM, "d2D m");
    int t_los = anim_bus_track(b, "pl.los_db", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "dB");
    int t_nlos = anim_bus_track(b, "pl.nlos_db", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "dB");
    int t_p = anim_bus_track(b, "pl.los_prob", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "");
    int t_sf = anim_bus_track(b, "pl.shadow_std_nlos", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "dB");
    const int nf = 40;
    double d0 = 10, d1 = a->p[2];
    int crossed = 0;
    for (int i = 0; i < nf; i++) {
        double d = d0 * pow(d1 / d0, (double)i / (nf - 1));
        char cp[128] = "";
        if (!crossed && d >= dbp) { snprintf(cp, sizeof cp, "越过断点 d'BP = %.0f m: LOS 斜率变陡", dbp); crossed = 1; }
        anim_bus_frame(b, d, cp);
        anim_bus_put1(b, t_los, c38_pathloss_db(sc, &l, d, 1));
        anim_bus_put1(b, t_nlos, c38_pathloss_db(sc, &l, d, 0));
        anim_bus_put1(b, t_p, c38_los_prob(sc, d, l.h_ut));
        anim_bus_put1(b, t_sf, c38_shadow_std_db(sc, 0));
    }
    return 0;
}

/* ---- a07 M07: 冷启动小区搜索, CFO 扫描下的定时/频偏估计 ---- */
static int run_cell_search(const AnimArgs *a, AnimBus *b) {
    NrSsbFmt f; nr_ssb_fmt_default(&f, 256, 30e3);
    int L = nr_ssb_symbol_len(&f), win = 6 * L, cell = (int)a->p[1];
    float *ssb = (float *)malloc((size_t)4 * L * 2 * sizeof(float)), *rx = (float *)malloc((size_t)win * 2 * sizeof(float));
    double *mag = (double *)malloc((size_t)win * sizeof(double));
    if (!ssb || !rx || !mag || nr_ssb_waveform(&f, cell, a->seed, ssb)) { free(ssb); free(rx); free(mag); return -1; }
    anim_bus_set_timebase(b, ANIM_TB_PARAM, "CFO kHz");
    int t_rx = anim_bus_track(b, "rx.mag", ANIM_REAL, win, ANIM_VIEW_LINE, 0, "");
    int t_ce = anim_bus_track(b, "cfo_est_khz", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "kHz");
    int t_te = anim_bus_track(b, "timing_err", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "sample");
    int t_pm = anim_bus_track(b, "pss_metric", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "");
    int t_ok = anim_bus_track(b, "cell_id_ok", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "");
    const int nf = 17;
    for (int i = 0; i < nf; i++) {
        double cfo = (-a->p[2] + 2 * a->p[2] * i / (nf - 1)) * f.scs_hz;
        NrSyncChan ch = { -1, 0, cfo, a->p[0], L + 37, a->seed + 1 };
        nr_sync_channel(&f, ssb, win, &ch, rx);
        NrCellSearch cs; memset(&cs, 0, sizeof cs);
        nr_cell_search(&f, rx, win, &cs);
        for (int k = 0; k < win; k++) mag[k] = hypot(rx[2 * k], rx[2 * k + 1]);
        char cp[128];
        snprintf(cp, sizeof cp, "真实 CFO %.1f kHz (%.2f SCS) → 估计 %.1f kHz, 定时误差 %d 样点%s", cfo / 1e3, cfo / f.scs_hz, cs.cfo_hz / 1e3,
                 cs.timing - ch.offset, cs.cell_id == cell ? "" : ", 小区 ID 错");
        anim_bus_frame(b, cfo / 1e3, cp);
        anim_bus_put(b, t_rx, mag, win); anim_bus_put1(b, t_ce, cs.cfo_hz / 1e3);
        anim_bus_put1(b, t_te, cs.timing - ch.offset); anim_bus_put1(b, t_pm, cs.pss_metric); anim_bus_put1(b, t_ok, cs.cell_id == cell);
    }
    free(ssb); free(rx); free(mag);
    return 0;
}

/* ---- a08 M08 / a09 M09: 信道估计与 MIMO 检测 (nr_run_probe 探针) ---- */
static int run_probe_sweep(const AnimArgs *a, AnimBus *b, int ce_mode, int n_rx, int n_lay, int eq) {
    NrCfg c; small_cfg(&c, a->seed);
    c.ce_mode = ce_mode; c.n_rx = n_rx; c.n_layers = n_lay; c.eq_mode = eq;
    PathList pl; chan_make_preset(CHAN_PRESET_TDL_C_300NS, 3.5, a->seed, &pl);
    NrResult *r = (NrResult *)malloc(sizeof *r);
    if (!r) return -1;
    anim_bus_set_timebase(b, ANIM_TB_PARAM, "SNR dB");
    int t_evm = anim_bus_track(b, "evm_pct", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "%");
    int t_ok = anim_bus_track(b, "crc_ok", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "");
    NrProbeSink sink = anim_bus_nr_sink(b);
    const int nf = 10;
    for (int i = 0; i < nf; i++) {
        c.snr_db = a->p[0] + (a->p[1] - a->p[0]) * i / (nf - 1);
        anim_bus_frame(b, c.snr_db, NULL);
        if (nr_run_probe(&c, &pl, &sink, r)) { free(r); return -1; }
        anim_bus_put1(b, t_evm, r->evm_pct); anim_bus_put1(b, t_ok, r->crc_ok);
    }
    free(r);
    int k = anim_bus_find(b, "ce.h_true"); if (k >= 0) anim_bus_set_view(b, k, ANIM_VIEW_LINE, 0);
    k = anim_bus_find(b, "ce.h_est"); if (k >= 0) anim_bus_set_view(b, k, ANIM_VIEW_LINE, 0);
    k = anim_bus_find(b, "llr.descr"); if (k >= 0) anim_bus_set_view(b, k, ANIM_VIEW_LINE, 0);
    return 0;
}
static int run_ce(const AnimArgs *a, AnimBus *b) { return run_probe_sweep(a, b, (int)a->p[2], 1, 1, MIMO_ALG_MMSE); }
static int run_mimo(const AnimArgs *a, AnimBus *b) { return run_probe_sweep(a, b, NR_CE_LS_LINEAR, 2, 2, (int)a->p[2]); }

/* ---- a10 M10: OLLA 偏置与 MCS 轨迹 (每个 TB 一次 nr_run) ---- */
static int run_olla(const AnimArgs *a, AnimBus *b) {
    NrCfg c; small_cfg(&c, a->seed);
    c.snr_db = a->p[0];
    PathList pl; chan_make_preset(CHAN_PRESET_AWGN, 3.5, a->seed, &pl);
    int n = (int)a->p[2];
    double *tr = (double *)malloc((size_t)n * 3 * sizeof(double));
    if (!tr) return -1;
    NrOlla o; nr_olla_init(&o, 0.1, 0.5);
    NrOllaStat st;
    if (nr_olla_run_link(&o, &c, &pl, a->p[1], n, &st, tr)) { free(tr); return -1; }
    anim_bus_set_timebase(b, ANIM_TB_SLOT, "TB");
    int t_m = anim_bus_track(b, "olla.mcs", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "");
    int t_o = anim_bus_track(b, "olla.offset_db", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "dB");
    int t_a = anim_bus_track(b, "olla.ack", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "");
    int t_b = anim_bus_track(b, "olla.bler_so_far", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "");
    int nack = 0;
    for (int i = 0; i < n; i++) {
        nack += tr[3 * i + 2] == 0;
        char cp[96];
        snprintf(cp, sizeof cp, "TB %d: MCS %d, %s → offset %.2f dB", i, (int)tr[3 * i], tr[3 * i + 2] ? "ACK" : "NACK", tr[3 * i + 1]);
        anim_bus_frame(b, i, cp);
        anim_bus_put1(b, t_m, tr[3 * i]); anim_bus_put1(b, t_o, tr[3 * i + 1]); anim_bus_put1(b, t_a, tr[3 * i + 2]);
        anim_bus_put1(b, t_b, (double)nack / (i + 1));
    }
    free(tr);
    return 0;
}

/* ---- a14 M14: BLER 与 Wilson 置信区间随 TB 数收敛 ---- */
static int run_bler_ci(const AnimArgs *a, AnimBus *b) {
    NrCfg c; small_cfg(&c, a->seed);
    c.snr_db = a->p[0]; c.mcs = (int)a->p[1];
    PathList pl; chan_make_preset(CHAN_PRESET_AWGN, 3.5, a->seed, &pl);
    NrResult *r = (NrResult *)malloc(sizeof *r);
    if (!r) return -1;
    anim_bus_set_timebase(b, ANIM_TB_SLOT, "TB");
    int t_b = anim_bus_track(b, "bler", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "");
    int t_lo = anim_bus_track(b, "ci95_lo", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "");
    int t_hi = anim_bus_track(b, "ci95_hi", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "");
    int t_e = anim_bus_track(b, "tb_error", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "");
    int n = (int)a->p[2], k = 0;
    for (int i = 0; i < n; i++) {
        c.seed = a->seed + (uint64_t)i * 7919ULL;
        if (nr_run(&c, &pl, r)) { free(r); return -1; }
        k += !r->crc_ok;
        double lo, hi; nr_wilson_ci(k, i + 1, 1.96, &lo, &hi);
        char cp[96];
        snprintf(cp, sizeof cp, "%d 个 TB, %d 个错: BLER %.3f, 95%% 区间 [%.3f, %.3f]", i + 1, k, (double)k / (i + 1), lo, hi);
        anim_bus_frame(b, i + 1, cp);
        anim_bus_put1(b, t_b, (double)k / (i + 1)); anim_bus_put1(b, t_lo, lo); anim_bus_put1(b, t_hi, hi); anim_bus_put1(b, t_e, !r->crc_ok);
    }
    free(r);
    return 0;
}

static const AnimDef DEFS[] = {
    { "a01.constellation", "星座与 LLR 随 SNR 变化", "M01", "L1", "高", ANIM_TB_PARAM,
      "nr_run_probe (eq.s_hat / llr.descr)", "eq.s_hat,llr.descr,snr_db,evm_pct,ber", 3,
      { { "snr_lo", 0, -10, 40, "起始 SNR (dB)" }, { "snr_hi", 22, -10, 40, "终止 SNR (dB)" }, { "mcs", 9, 0, 27, "MCS" } },
      "0:低 SNR: 星座点糊成一团, LLR 幅度小且符号常错|-1:高 SNR: 星座点收拢, |LLR| 随 SNR 线性增大", run_constellation },
    { "a02.crc_gold", "CRC24A 寄存器与 Gold 加扰逐比特", "M02", "L1", "高", ANIM_TB_SAMPLE,
      "nr_crc24a, gold_generate", "in.bit,crc24a.reg,gold.c,scrambled", 2,
      { { "n_bits", 48, 8, 512, "输入比特数" }, { "c_init", 1234, 0, 2147483647, "Gold 初始值 c_init" } },
      "0:寄存器从全 0 开始|1:每来一个比特, 寄存器左移并在反馈为 1 时异或生成多项式|-1:最终寄存器就是附加到 TB 尾部的 24 位 CRC", run_crc_gold },
    { "a03.ldpc_iter", "LDPC 分层 min-sum 逐轮收敛", "M03", "L2", "高", ANIM_TB_ITER,
      "nrldpc_encode, nrldpc_decode_ex, nrldpc_syndrome", "ldpc.ch_llr,ldpc.err_bits,ldpc.n_err,ldpc.syndrome_weight", 3,
      { { "ebn0_db", 1.5, -2, 8, "Eb/N0 (dB)" }, { "zc", 16, 2, 384, "提升值 Zc (BG2)" }, { "max_iter", 12, 1, 50, "最大迭代" } },
      "0:迭代前: 打孔的前 2Zc 位全是擦除 (LLR = 0)|1:第一轮后错误集中在低度变量节点|-1:伴随式重量归零即停止", run_ldpc },
    { "a04.harq_ir", "环形缓冲速率匹配与 IR 重传", "M04", "L2", "高", ANIM_TB_SLOT,
      "nr_rate_match_cb, nr_rm_k0", "rm.coverage,rm.this_tx,rm.k0,rm.covered_frac", 3,
      { { "zc", 16, 2, 384, "提升值 Zc (BG2)" }, { "e_frac", 0.45, 0.05, 2.0, "E / Ncb" }, { "n_filler", 10, 0, 64, "填充比特数" } },
      "0:rv0 从 k0 = 0 开始读, 系统位优先|1:rv2 从环形缓冲约一半处开始, 补上校验位|-1:4 次传输后整个缓冲都至少发过一次", run_harq },
    { "a05.grid", "PDSCH 资源网格逐符号填充", "M05", "L1", "高", ANIM_TB_SYMBOL,
      "nr_build_pdsch_slot", "grid.re_type,grid.symbol_iq,grid.data_re", 3,
      { { "n_prb", 4, 1, 52, "PRB 数" }, { "add_pos", 1, 0, 3, "DM-RS 附加位置" }, { "ptrs", 0, 0, 1, "PT-RS 开关" } },
      "0:前 l0 个符号是控制区|-1:数一数一个时隙里数据 RE 占多少", run_grid },
    { "a06.pathloss", "TR 38.901 路损、LOS 概率与断点距离", "M06", "L1", "高", ANIM_TB_PARAM,
      "c38_pathloss_db, c38_los_prob, c38_breakpoint_m", "pl.los_db,pl.nlos_db,pl.los_prob,pl.shadow_std_nlos", 3,
      { { "fc_ghz", 3.5, 0.5, 100, "载频 (GHz)" }, { "scenario", 0, 0, 4, "0 UMa 1 UMi 2 RMa 3 InH-mixed 4 InH-open" }, { "d_max", 5000, 50, 10000, "最大距离 (m)" } },
      "0:近距离 LOS 与 NLOS 相差不大|-1:远处 LOS 概率趋近 0, 实际路损跟 NLOS 曲线走", run_pathloss },
    { "a07.cell_search", "冷启动小区搜索: CFO 扫描", "M07", "L2", "高", ANIM_TB_PARAM,
      "nr_ssb_waveform, nr_sync_channel, nr_cell_search", "rx.mag,cfo_est_khz,timing_err,pss_metric,cell_id_ok", 3,
      { { "snr_db", 5, -10, 30, "每 RE SNR (dB)" }, { "cell_id", 101, 0, 1007, "小区 ID" }, { "cfo_max_scs", 1.5, 0.1, 4, "CFO 扫描范围 (± 子载波间隔倍数)" } },
      "0:看 PSS 相关峰与 CFO 估计在大频偏下何时失效|-1:对比估计误差随 |CFO| 的变化", run_cell_search },
    { "a08.ce", "信道估计: 真实 vs 估计随 SNR", "M08", "L2", "高", ANIM_TB_PARAM,
      "nr_run_probe (ce.h_true / ce.h_est)", "ce.h_true,ce.h_est,evm_pct,crc_ok", 3,
      { { "snr_lo", 0, -10, 40, "起始 SNR (dB)" }, { "snr_hi", 30, -10, 40, "终止 SNR (dB)" }, { "ce_mode", 1, 0, 4, "NrCeMode (1 LS 线性 / 2 DFT / ...)" } },
      "0:低 SNR 下估计噪声大, |H| 曲线抖动|-1:高 SNR 下估计贴合真实信道, 残差来自插值", run_ce },
    { "a09.mimo", "2×2 MIMO 检测输出星座随 SNR", "M09", "L2", "高", ANIM_TB_PARAM,
      "nr_run_probe (eq.s_hat)", "eq.s_hat,eq.x_tx,evm_pct,crc_ok", 3,
      { { "snr_lo", 5, -10, 40, "起始 SNR (dB)" }, { "snr_hi", 35, -10, 40, "终止 SNR (dB)" }, { "eq_mode", 1, 0, 3, "MimoAlgo (0 ZF / 1 MMSE / 2 RML / 3 MMSE-SIC)" } },
      "0:两层互相干扰, 线性检测在病态信道上放大噪声|-1:高 SNR 下 ZF 与 MMSE 趋同", run_mimo },
    { "a10.olla", "外环链路自适应: offset 与 MCS 轨迹", "M10", "L2", "高", ANIM_TB_SLOT,
      "nr_olla_run_link (每个 TB 一次 nr_run)", "olla.mcs,olla.offset_db,olla.ack,olla.bler_so_far", 3,
      { { "snr_db", 12, -5, 35, "真实 SNR (dB)" }, { "est_bias_db", 3, -10, 10, "SINR 估计偏差 (dB)" }, { "n_tb", 80, 10, 1000, "TB 数" } },
      "0:估计偏乐观, 初始 MCS 过高, 连续 NACK|-1:offset 收敛, NACK 比例接近目标 10%", run_olla },
    { "a14.bler_ci", "BLER 与 Wilson 置信区间随 TB 数收敛", "M14", "L1", "高", ANIM_TB_SLOT,
      "nr_run, nr_wilson_ci", "bler,ci95_lo,ci95_hi,tb_error", 3,
      { { "snr_db", 3.4, -5, 30, "SNR (dB)" }, { "mcs", 9, 0, 27, "MCS" }, { "n_tb", 100, 10, 2000, "TB 数" } },
      "0:只有几个 TB 时区间很宽|-1:区间宽度约按 1/√N 缩小", run_bler_ci },
    /* P11 算法步进动画: 同一套 AnimDef / CLI anim / GUI 时间轴, 每步由 EM3D_STEP 驱动 */
    { "s01.fft8", "8 点 FFT: 位反转与逐级蝶形", "M05", "L1", "高", ANIM_TB_ITER,
      "nr_fft_pow2", "re,im,step.line,step.div", 3,
      { { "input", 0, 0, 3, "输入 (0 方波 1 冲激 2 余弦 3 斜坡)" },
        { "variant", 0, 0, 2, "实现 (0 参考 1 漏位反转 2 旋转因子反号)" },
        { "n", 8, 8, 32, "点数 (8/16/32)" } },
      "0:输入 x[n]|1:位反转|-1:与直接 DFT 对比", algo_run_fft8 },
    { "s02.ldpc74", "Hamming(7,4) 分层 offset min-sum", "M03", "L2", "高", ANIM_TB_ITER,
      "algo_ldpc74_decode", "app,lch,q,r_new,step.line", 4,
      { { "msg", 11, 0, 15, "4 比特消息 (d0 为最低位)" },
        { "flips", 4, 0, 127, "翻转掩码 (bit i 翻转 ci)" },
        { "sigma", 0.4, 0.2, 1.0, "噪声标准差" },
        { "beta", 0, 0, 1, "offset β" } },
      "0:APP 初始化为信道 LLR|-1:伴随式为 0 或达到 I_max", algo_run_ldpc74 },
    { "s03.crc", "CRC 移位寄存器逐比特", "M02", "L1", "高", ANIM_TB_ITER,
      "nr_crc24a, crc_calc", "reg,bit,fb,step.line", 2,
      { { "n_bits", 16, 8, 256, "消息比特数" }, { "flip", -1, -1, 255, "注入错误的比特下标 (-1 无)" } },
      "0:寄存器从 0 开始|-1:最终寄存器即 CRC", algo_run_crc },
    { "s04.gold", "Gold 序列: 装载、预跑与输出", "M02", "L1", "中", ANIM_TB_ITER,
      "gold_generate", "x1,x2,c,step.line", 3,
      { { "len", 16, 8, 64, "输出比特数" }, { "skip", 16, 0, 1600, "预跑拍数 (规范 1600)" }, { "c_init", 1234, 0, 2147483647, "c_init" } },
      "0:装入 c_init|1:预跑结束|-1:输出序列", algo_run_gold },
    { "s05.rm", "速率匹配: 环形缓冲与 RV", "M04", "L2", "高", ANIM_TB_ITER,
      "nr_rate_match_cb, nr_rm_k0", "e,f,k0,step.line", 3,
      { { "rv", 0, 0, 3, "冗余版本 RV" }, { "e_frac", 0.6, 0.1, 2.0, "E / Ncb" }, { "qm", 2, 2, 8, "调制阶数 Qm" } },
      "0:k0 标在环上|-1:交织后的比特", algo_run_rm },
    { "s06.llr", "软解调 max-log LLR", "M01", "L1", "高", ANIM_TB_ITER,
      "nr_demod_maxlog", "llr,d0i,d1i,step.line", 2,
      { { "qm", 4, 2, 8, "每符号比特数 (2/4/6/8)" }, { "snr_db", 10, 0, 30, "SNR (dB)" } },
      "0:距离差|-1:各比特 LLR", algo_run_llr },
    { "s07.bvh", "BVH 构建 (分箱 SAH)", "M06", "L2", "高", ANIM_TB_ITER,
      "scene.c bvh_build", "order,cost,mid,step.line", 1,
      { { "unused", 0, 0, 1, "(保留)" } },
      "0:根节点包围盒|-1:递归切分完成", algo_run_bvh },
    { "s08.tri", "射线–三角形求交 (Möller–Trumbore)", "M06", "L1", "高", ANIM_TB_ITER,
      "scene.c tri_hit", "det,u,v,t,step.line", 1,
      { { "ox", 2, 0, 20, "射线起点 x" } },
      "0:det|-1:命中距离 t", algo_run_tri },
    { "s09.traverse", "BVH 遍历与剪枝", "M06", "L2", "高", ANIM_TB_ITER,
      "scene_hit", "node,t_enter,best_t,step.line", 1,
      { { "oz", 15, 1, 30, "射线起点 z" } },
      "0:弹出根节点|-1:最近命中", algo_run_traverse },
    { "s10.ldpc", "NR LDPC 分层 min-sum (小 Zc)", "M03", "L2", "高", ANIM_TB_ITER,
      "nrldpc_decode_ex", "app,msg,synd_w,step.line", 3,
      { { "zc", 2, 2, 16, "提升值 Zc" }, { "ebn0_db", 2, -2, 8, "Eb/N0 (dB)" }, { "max_iter", 6, 1, 20, "最大迭代" } },
      "0:初始化|-1:伴随式检测", algo_run_ldpc },
    { "s11.polar", "Polar SC: f/g 与冻结位", "M03", "L2", "高", ANIM_TB_ITER,
      "pdcch_polar_sc_decode", "u_hat,llr_leaf,step.line", 2,
      { { "K", 4, 1, 6, "信息位数" }, { "snr_db", 8, 0, 20, "SNR (dB)" } },
      "0:树根|-1:译出 u", algo_run_polar },
    { "s13.pss", "PSS 相关峰与 CFO 估计", "M07", "L2", "高", ANIM_TB_ITER,
      "nr_rx pss.corr 同公式", "metric,best,cfo_hz,step.line", 1,
      { { "cfo_sc", 0.4, 0, 2, "CFO (子载波间隔倍数)" } },
      "0:三条 PSS 滑动相关|-1:CFO 估计", algo_run_pss },
    { "s14.mmse", "2×2 MMSE 均衡逐步求逆", "M09", "L2", "高", ANIM_TB_ITER,
      "fxb_mmse2x2", "g00,det,x,step.line", 1,
      { { "sigma2", 200, 1, 20000, "噪声方差 (定点)" } },
      "0:Gram 矩阵|-1:均衡输出", algo_run_mmse },
    { "s15.olla", "OLLA 步长与 MCS 收敛", "M10", "L2", "中", ANIM_TB_ITER,
      "nr_olla_update, nr_olla_select_mcs", "offset,mcs,ack,step.line", 3,
      { { "target", 0.1, 0.01, 0.3, "目标 BLER" }, { "step_db", 0.5, 0.05, 2, "Δup (dB)" }, { "n_tb", 40, 8, 200, "TB 数" } },
      "0:初始 offset=0|-1:滑动 BLER 靠近目标", algo_run_olla },
    { "s16.quant", "定点量化与饱和", "M12", "L1", "高", ANIM_TB_ITER,
      "fx_from_double, fx_fit", "x,y,sat,step.line", 3,
      { { "w", 8, 4, 16, "总位宽 W" }, { "f", 4, 0, 15, "小数位 F" }, { "sat", 1, 0, 1, "1 饱和 / 0 回绕" } },
      "0:逐样点量化|-1:溢出计数", algo_run_quant },
    { "s17.cordic", "CORDIC 旋转迭代", "M12", "L2", "中", ANIM_TB_ITER,
      "fxb_cordic_nco", "x,y,z,cos,sin,step.line", 2,
      { { "iters", 8, 4, 16, "迭代次数" }, { "deg", 30, 0, 180, "起始相位 (度)" } },
      "0:第 0 次迭代|-1:unfold 后的 cos/sin", algo_run_cordic },
    { "s12.ce", "信道估计: LS → DFT 去噪 → LMMSE", "M08", "L2", "高", ANIM_TB_ITER,
      "nr_ce_estimate_1d", "h_ls,h_est,w_lmmse,step.line", 1,
      { { "snr_db", 10, 0, 30, "导频 SNR (dB)" } },
      "0:导频 LS|-1:三种方法 MSE", algo_run_ce },
    { "s18.sbr", "射线弹跳 (SBR): 反射与接收", "M06", "L2", "高", ANIM_TB_ITER,
      "rt3_probe / probe_trace / fresnel_gamma", "amp_db,L,cos_i,step.line", 1,
      { { "nrays", 8, 4, 48, "发射射线数" } },
      "0:从 TX 发出|-1:路径条数", algo_run_sbr },
    { "s19.turbo", "Turbo 迭代译码与 EXIT", "M03", "L3", "中", ANIM_TB_ITER,
      "lte_turbo_decode_cb / lte_bcjr_component", "I_a,I_e,app,step.line", 2,
      { { "snr_db", 1.5, -1, 8, "Eb 近似 SNR (dB)" }, { "max_iter", 4, 1, 6, "最大迭代" } },
      "0:第一次 BCJR|-1:判决稳定或 I_max", algo_run_turbo },
    { "s20.chol", "Cholesky 分解与前代", "M09", "L2", "中", ANIM_TB_ITER,
      "mimo_cholesky_decomp, mimo_forward_subst", "ljj,sum,step.line", 1,
      { { "n", 4, 2, 4, "维数" } },
      "0:第 0 列对角|-1:前代完成", algo_run_chol },
    { "s21.qr", "增广 Givens QR (MMSE)", "M09", "L2", "中", ANIM_TB_ITER,
      "augmented_givens_qrd (via pds_mimo_detect_re)", "cg,sg,r,step.line", 0,
      { { "unused", 0, 0, 0, "" } },
      "0:主元相位|-1:R 与 z", algo_run_qr },
    { "s22.kbest", "球译码 (RML) / 教学 K-best", "M09", "L3", "中", ANIM_TB_ITER,
      "rml_dfs; 教学 K-best (仓库原无此模型)", "ped,radius,step.line", 2,
      { { "method", 0, 0, 1, "0 RML/SD, 1 K-best" }, { "K", 2, 1, 4, "K-best 宽度" } },
      "0:树根 / 底层|-1:最小 PED 叶子", algo_run_kbest },
    { "s23.pmi", "预编码 PMI/RI 选择", "M09", "L2", "中", ANIM_TB_ITER,
      "nr_search_pmi, nr_hermitian_svd", "pwr,best_p,s0,s1,step.line", 1,
      { { "corr", 0.3, 0, 0.95, "发射相关" } },
      "0:SVD 奇异值|-1:RI 决策", algo_run_pmi },
    { "s24.pf", "PF / RR / Max C/I 调度", "M13", "L3", "中", ANIM_TB_ITER,
      "与 nr_sls_run 同公式; nr_sls_jain", "metric,ravg,jain,step.line", 3,
      { { "n_tti", 24, 8, 80, "TTI 数" }, { "tc", 8, 2, 40, "T_c (窗口)" }, { "sched", 1, 0, 2, "0 RR, 1 PF, 2 MaxCI" } },
      "0:第一个 TTI 度量|-1:Jain 指数", algo_run_pf },
    { "s25.dpd", "DPD 间接学习 (ILA / LMS / RLS)", "M11", "L3", "中", ANIM_TB_ITER,
      "nr_dpd_train; 教学 LMS/RLS (与 nr_rf 同基函数)", "e2,step.line", 2,
      { { "method", 0, 0, 2, "0 ILA, 1 LMS, 2 RLS" }, { "mu_or_lam", 0, 0, 1, "LMS μ 或 RLS λ (<=0 用默认)" } },
      "0:第一次迭代|-1:残差", algo_run_dpd },
};
#define N_DEFS ((int)(sizeof DEFS / sizeof DEFS[0]))

int anim_count(void) { return N_DEFS; }
const AnimDef *anim_get(int i) { return (i >= 0 && i < N_DEFS) ? &DEFS[i] : NULL; }
const AnimDef *anim_find(const char *id) {
    if (!id) return NULL;
    size_t L = strlen(id);
    for (int i = 0; i < N_DEFS; i++) if (!strcmp(DEFS[i].id, id)) return &DEFS[i];
    for (int i = 0; i < N_DEFS; i++) if (!strncmp(DEFS[i].id, id, L) && DEFS[i].id[L] == '.') return &DEFS[i];
    return NULL;
}
void anim_args_default(const AnimDef *d, AnimArgs *a, uint64_t seed) {
    memset(a, 0, sizeof *a);
    a->seed = seed;
    for (int i = 0; i < d->n_params; i++) a->p[i] = d->params[i].def;
}
int anim_args_set(const AnimDef *d, AnimArgs *a, const char *name, double v) {
    for (int i = 0; i < d->n_params; i++)
        if (!strcmp(d->params[i].name, name)) {
            if (!(v >= d->params[i].lo && v <= d->params[i].hi)) return -1;
            a->p[i] = v; return 0;
        }
    return -1;
}

/* 关键帧解说套到帧上: 只在该帧没有解说时写入 (run 函数里的实时解说优先) */
static void apply_script(const AnimDef *d, AnimBus *b);
long anim_run(const AnimDef *d, const AnimArgs *a, AnimBus *b) {
    if (!d || !a || !b) return -1;
    for (int i = 0; i < d->n_params; i++)
        if (!(a->p[i] >= d->params[i].lo && a->p[i] <= d->params[i].hi)) return -1;
    anim_bus_clear(b);
    if (d->run(a, b)) return -1;
    apply_script(d, b);
    return anim_bus_nframes(b);
}

static void apply_script(const AnimDef *d, AnimBus *b) {
    long n = anim_bus_nframes(b);
    if (!d->script || n <= 0) return;
    for (const char *p = d->script; *p;) {
        const char *bar = strchr(p, '|'); size_t L = bar ? (size_t)(bar - p) : strlen(p);
        const char *colon = memchr(p, ':', L);
        if (colon) {
            long fi = strtol(p, NULL, 10);
            if (fi < 0) fi += n;
            if (fi >= 0 && fi < n && !anim_bus_caption(b, fi)[0]) {
                char txt[512]; size_t m = L - (size_t)(colon + 1 - p);
                if (m >= sizeof txt) m = sizeof txt - 1;
                memcpy(txt, colon + 1, m); txt[m] = 0;
                anim_bus_set_caption(b, fi, txt);
            }
        }
        if (!bar) break;
        p = bar + 1;
    }
}

int anim_header_json(const AnimDef *d, const AnimArgs *a, const AnimBus *b, char *buf, size_t cap_n) {
    int n = snprintf(buf, cap_n, "{\"id\":\"%s\",\"module\":\"%s\",\"level\":\"%s\",\"seed\":%llu,\"git\":\"%s\",\"hash\":\"%016llx\",\"params\":{",
                     d->id, d->module, d->level, (unsigned long long)a->seed, em3d_git_hash(), (unsigned long long)anim_bus_hash(b));
    for (int i = 0; i < d->n_params && n > 0 && (size_t)n < cap_n; i++) {
        char v[40]; em3d_fmt_double(v, sizeof v, a->p[i]);
        n += snprintf(buf + n, cap_n - (size_t)n, "%s\"%s\":%s", i ? "," : "", d->params[i].name, v);
    }
    if (n > 0 && (size_t)n < cap_n) n += snprintf(buf + n, cap_n - (size_t)n, "}}");
    return n;
}
