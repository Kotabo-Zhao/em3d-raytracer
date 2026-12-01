/* 5G NR 下行 PDSCH 链路自检: CRC / TBS / MCS / 调制 / LDPC / 整链。
   构建:
   export PATH="/c/msys64/ucrt64/bin:$PATH"
   gcc -O2 -std=c11 -Wall -Wextra -Wno-unused-parameter -Isrc3 -DUNICODE -D_UNICODE \
       tests/test_nr.c src3/nr.c src3/nrldpc.c -o test_nr.exe */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <wchar.h>
#include <math.h>

#include "nr.h"
#include "nrldpc.h"

static int fails = 0;
static void chk(const char *name, int ok, const char *detail) {
    printf("[%s] %-42s %s\n", ok ? "PASS" : "FAIL", name, detail);
    if (!ok) fails++;
}

static int feq(double a, double b, double eps) { return fabs(a - b) <= eps; }

/* ---------- 1. MCS 表 (38.214 Table 5.1.3.1-1) ---------- */
static void t_mcs(void) {
    char d[220];
    struct { int mcs, qm, rx; } cs[] = {
        { 0, 2, 120 }, { 9, 2, 679 },        /* QPSK 段 */
        { 10, 4, 340 }, { 16, 4, 658 },      /* 16QAM 段 */
        { 17, 6, 438 }, { 28, 6, 948 },      /* 64QAM 段 */
    };
    int ok = 1;
    for (unsigned i = 0; i < sizeof cs / sizeof cs[0]; i++) {
        int qm = 0, rx = 0;
        if (nr_mcs_lookup(cs[i].mcs, &qm, &rx) != 0) { ok = 0; continue; }
        if (qm != cs[i].qm || rx != cs[i].rx) ok = 0;
    }
    chk("MCS 表 6 个锚点", ok, "qm/rate 与 38.214 一致");

    int qm = 0, rx = 0;
    int bad = nr_mcs_lookup(-1, &qm, &rx) == -1 && nr_mcs_lookup(29, &qm, &rx) == -1 &&
              nr_mcs_lookup(100, &qm, &rx) == -1;
    chk("MCS 越界返回 -1", bad, "-1 / 29 / 100");

    ok = nr_mcs_lookup(14, NULL, NULL) == 0;
    chk("MCS 输出指针可为 NULL", ok, "两个都传 NULL 不崩");

    const wchar_t *l14 = nr_mcs_label(14);
    int lab_ok = l14 && wcsstr(l14, L"Qm4") != NULL && wcsstr(l14, L"14") != NULL;
    snprintf(d, sizeof d, "label=\"%ls\"", (const wchar_t *)(l14 ? l14 : L""));
    chk("MCS 文案含序号与 Qm", lab_ok, d);
    chk("MCS 文案越界给占位", wcscmp(nr_mcs_label(-3), L"?") == 0, "\"?\"");
}

/* ---------- 2. TBS (38.214 §5.1.3.2) ---------- */
static void t_tbs(void) {
    char d[220];
    /* 期望值由独立 Python 实现按同一规范公式算出, 覆盖小/中/大 TBS 与 N_RE 上限 */
    struct { int prb, sym, dmrs, oh, mcs, tbs, nre; } cs[] = {
        {  52, 12, 6,  6,  0,  1608,  6864 },
        {  52, 12, 6,  6,  4,  4096,  6864 },
        {  52, 12, 6,  6, 14, 14848,  6864 },
        {  52, 12, 6,  6, 28, 37888,  6864 },
        { 106, 12, 6,  6, 14, 30208, 13992 },
        {   6, 12, 6,  6, 14,  1736,   792 },
        {  52,  4, 6,  6, 14,  4032,  1872 },
        {  52, 14, 6,  6, 20, 27136,  8112 },
        {  24, 12, 6,  0,  2,  1256,  3312 },
        { 100, 12, 6, 12, 27, 67584, 12600 },
    };
    int ok = 1;
    for (unsigned i = 0; i < sizeof cs / sizeof cs[0]; i++) {
        NrCfg c;
        memset(&c, 0, sizeof c);
        c.n_prb = cs[i].prb; c.n_sym = cs[i].sym;
        c.n_dmrs_prb = cs[i].dmrs; c.x_overhead = cs[i].oh;
        c.mcs = cs[i].mcs; c.n_layers = 1;
        int nre = 0; float R = 0;
        int tbs = nr_tbs(&c, &nre, &R);
        if (tbs != cs[i].tbs || nre != cs[i].nre) {
            ok = 0;
            snprintf(d, sizeof d, "第 %u 项 TBS %d(期望 %d) n_RE %d(期望 %d)",
                     i, tbs, cs[i].tbs, nre, cs[i].nre);
            chk("TBS 表 10 个组合", 0, d);
            return;
        }
    }
    chk("TBS 表 10 个组合", ok, "小/中/大 TBS + 156 RE 上限 + 多种开销");

    /* N_RE 每 PRB 上限 156 (38.214: n_PRB * min(156, ...)) */
    NrCfg c;
    memset(&c, 0, sizeof c);
    c.n_prb = 273; c.n_sym = 14; c.n_dmrs_prb = 0; c.x_overhead = 0;
    c.mcs = 20; c.n_layers = 1;
    int nre = 0;
    (void)nr_tbs(&c, &nre, NULL);
    snprintf(d, sizeof d, "273 PRB x 168 RE/PRB -> n_RE=%d (273*156=%d)", nre, 273 * 156);
    chk("TBS 每 PRB 上限 156 RE", nre == 273 * 156, d);

    /* 层数线性放大 */
    int a = 0, b = 0;
    c.n_prb = 106; c.n_sym = 12; c.n_dmrs_prb = 6; c.x_overhead = 6; c.mcs = 14;
    c.n_layers = 1; int t1 = nr_tbs(&c, &a, NULL);
    c.n_layers = 2; int t2 = nr_tbs(&c, &b, NULL);
    snprintf(d, sizeof d, "1 层 %d -> 2 层 %d, n_RE 不变 (%d/%d)", t1, t2, a, b);
    chk("TBS 随层数近似翻倍", a == b && t2 > t1 * 19 / 10, d);

    /* 非法输入 */
    NrCfg bad;
    memset(&bad, 0, sizeof bad);
    bad.mcs = 30; bad.n_prb = 52; bad.n_sym = 12;
    int r1 = nr_tbs(&bad, NULL, NULL) < 0;
    bad.mcs = 14; bad.n_prb = 0;
    int r2 = nr_tbs(&bad, NULL, NULL) < 0;
    bad.n_prb = 52; bad.n_sym = 0;
    int r3 = nr_tbs(&bad, NULL, NULL) < 0;
    chk("TBS 非法输入", r1 && r2 && r3 && nr_tbs(NULL, NULL, NULL) < 0,
        "MCS 越界 / n_PRB=0 / n_sym=0 / cfg=NULL");
}

/* ---------- 3. 基图选择 (38.212 §7.2.2) ---------- */
static void t_bg(void) {
    char d[220];
    int ok = 1;
    ok &= nr_pick_bg(292, 0.90f) == 2;      /* A <= 292 一律 BG2 */
    ok &= nr_pick_bg(293, 0.90f) == 1;      /* A > 292 且 R > 0.67 */
    ok &= nr_pick_bg(293, 0.67f) == 2;
    ok &= nr_pick_bg(293, 0.671f) == 1;
    ok &= nr_pick_bg(3824, 0.60f) == 2;     /* A <= 3824 且 R <= 0.67 */
    ok &= nr_pick_bg(3824, 0.68f) == 1;
    ok &= nr_pick_bg(3825, 0.20f) == 2;     /* R <= 0.25 一律 BG2 */
    ok &= nr_pick_bg(3825, 0.26f) == 1;
    ok &= nr_pick_bg(8448, 0.25f) == 2;
    snprintf(d, sizeof d, "292/R.9->%d 293/R.671->%d 3824/R.60->%d 3825/R.26->%d",
             nr_pick_bg(292, 0.90f), nr_pick_bg(293, 0.671f),
             nr_pick_bg(3824, 0.60f), nr_pick_bg(3825, 0.26f));
    chk("基图选择 9 个边界", ok, d);
}

/* ---------- 4. CRC24A / CRC24B / CRC16 (38.212 §5.1) ---------- */
static unsigned bits_to_u(const unsigned char *b, int n) {
    unsigned v = 0;
    for (int i = 0; i < n; i++) v = (v << 1) | (b[i] & 1u);
    return v;
}

static void t_crc(void) {
    char d[220];
    /* 0x12345678 种子的 40 位伪随机串, 期望值由独立的多项式长除实现算出 */
    static const unsigned char msg[40] = {
        1,1,1,0,0,1,1,1,0,0,0,1,1,0,1,0,0,1,0,0,
        0,0,0,1,1,1,1,1,1,0,0,0,0,0,0,1,0,0,1,0
    };
    unsigned char out[40 + 24];

    nr_crc_attach(msg, 40, 0, out);
    unsigned a = bits_to_u(out + 40, 24);
    nr_crc_attach(msg, 40, 24, out);
    unsigned b = bits_to_u(out + 40, 24);
    nr_crc_attach(msg, 40, 16, out);
    unsigned c = bits_to_u(out + 40, 16);
    snprintf(d, sizeof d, "24A=0x%06X 24B=0x%06X 16=0x%04X", a, b, c);
    chk("CRC 已知向量", a == 0xFA80BCu && b == 0x8FCF70u && c == 0xAD52u, d);

    /* 全 1 输入 (全 0 输入余数必为 0) */
    unsigned char ones[40];
    memset(ones, 1, sizeof ones);
    nr_crc_attach(ones, 40, 0, out);
    a = bits_to_u(out + 40, 24);
    nr_crc_attach(ones, 40, 24, out);
    b = bits_to_u(out + 40, 24);
    nr_crc_attach(ones, 40, 16, out);
    c = bits_to_u(out + 40, 16);
    snprintf(d, sizeof d, "全 1: 24A=0x%06X 24B=0x%06X 16=0x%04X", a, b, c);
    chk("CRC 全 1 向量", a == 0xEDA6EBu && b == 0x7C03C1u && c == 0xC360u, d);

    /* 附加后自校验通过 */
    unsigned char buf[64];
    nr_crc_attach(msg, 40, 0, buf);
    int ok1 = nr_crc_check(buf, 64, 0);
    nr_crc_attach(msg, 40, 24, buf);
    int ok2 = nr_crc_check(buf, 64, 24);
    nr_crc_attach(msg, 40, 16, buf);
    int ok3 = nr_crc_check(buf, 56, 16);
    chk("CRC 附加后自校验", ok1 && ok2 && ok3, "24A / 24B / CRC16 全部通过");

    /* 单比特错误必须被检出: 40+24 位里每一位翻转都要报错 */
    int detected = 1;
    for (int i = 0; i < 64; i++) {
        unsigned char t[64];
        memcpy(t, msg, 40);
        nr_crc_attach(msg, 40, 0, t);
        t[i] ^= 1;
        if (nr_crc_check(t, 64, 0)) { detected = 0; break; }
    }
    chk("CRC24A 单比特错误全检出", detected, "64 个位置逐一翻转");

    /* 长度不足 / 空指针 */
    chk("CRC 退化输入", nr_crc_check(msg, 24, 0) == 0 && nr_crc_check(NULL, 64, 0) == 0 &&
        (nr_crc_attach(NULL, 10, 0, out), 1), "n_total<=L / bits=NULL / in=NULL");
}

/* ---------- 5. 调制 / LLR (38.211 §5.1) ---------- */
static void t_mod(void) {
    char d[220];
    int ok = 1;
    double worst = 0.0;
    for (int qm = 2; qm <= 8; qm += 2) {
        int M = 1 << qm;
        double e = 0.0;
        for (int v = 0; v < M; v++) {
            unsigned char b[8];
            for (int k = 0; k < qm; k++)
                b[k] = (unsigned char)((v >> (qm - 1 - k)) & 1u);
            float I = 0, Q = 0;
            nr_mod_map(qm, b, &I, &Q);
            e += ((double)I * I + (double)Q * Q) / (double)M;
        }
        double err = fabs(e - 1.0);
        if (err > worst) worst = err;
        if (err > 1e-6) ok = 0;
    }
    snprintf(d, sizeof d, "QPSK/16/64/256QAM 最大偏差 %.2e (约定 E|d|^2=1)", worst);
    chk("调制星座平均功率归一", ok, d);

    /* Gray 映射 + LLR 硬判往返 (4 种调制全部星座点) */
    int bad = 0, total = 0;
    for (int qm = 2; qm <= 8; qm += 2) {
        int M = 1 << qm, nb = qm / 2;
        for (int v = 0; v < M; v++) {
            unsigned char b[8];
            for (int k = 0; k < qm; k++)
                b[k] = (unsigned char)((v >> (qm - 1 - k)) & 1u);
            float I = 0, Q = 0, l[8];
            nr_mod_map(qm, b, &I, &Q);
            nr_mod_llr(qm, I, 0.01f, l);
            nr_mod_llr(qm, Q, 0.01f, l + nb);
            for (int k = 0; k < qm; k++, total++)
                if (((l[k] < 0.0f) ? 1 : 0) != b[k]) bad++;
        }
    }
    snprintf(d, sizeof d, "%d 个比特硬判, %d 个错", total, bad);
    chk("调制->LLR->硬判往返", bad == 0, d);

    /* LLR 符号约定: 正数表示比特 0 更可能 */
    float l0[8], l1[8];
    unsigned char b0[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
    unsigned char b1[8] = { 1, 1, 1, 1, 1, 1, 1, 1 };
    float I0, Q0, I1, Q1;
    nr_mod_map(2, b0, &I0, &Q0);
    nr_mod_map(2, b1, &I1, &Q1);
    nr_mod_llr(2, I0, 1.0f, l0);
    nr_mod_llr(2, I1, 1.0f, l1);
    snprintf(d, sizeof d, "b=0 -> LLR %.2f, b=1 -> LLR %.2f", (double)l0[0], (double)l1[0]);
    chk("LLR 符号约定", l0[0] > 0.0f && l1[0] < 0.0f, d);

    /* 噪声越大 |LLR| 越小 */
    float la[8], lb[8];
    nr_mod_llr(4, 0.9487f, 0.1f, la);
    nr_mod_llr(4, 0.9487f, 10.0f, lb);
    snprintf(d, sizeof d, "var=0.1 -> %.2f, var=10 -> %.2f", (double)la[0], (double)lb[0]);
    chk("LLR 随噪声方差衰减", fabsf(la[0]) > fabsf(lb[0]) * 50.0f, d);

    /* 退化方差不得产生 inf/nan */
    float lz[8];
    nr_mod_llr(6, 1.0f, 0.0f, lz);
    int fin = 1;
    for (int k = 0; k < 3; k++) if (!isfinite(lz[k])) fin = 0;
    chk("LLR 方差为 0 不产生 inf", fin, "内部按 1e-6 兜底");
}

/* ---------- 6. LDPC (38.212 §5.3.2) ---------- */
static void t_ldpc(void) {
    char d[240];
    int zc = 0;
    int ls1 = nrldpc_pick_zc(1, 22, 408, &zc);
    int ls2 = nrldpc_pick_zc(1, 22, 7460, &zc);
    int ls3 = nrldpc_pick_zc(2, 10, 408, &zc);
    snprintf(d, sizeof d, "bg1 K'=408->ls%d, K'=7460->ls%d; bg2 K'=408->ls%d", ls1, ls2, ls3);
    chk("lifting size 选择", ls1 == 2 && ls2 == 5 && ls3 == 5, d);
    int zcbad = 0;
    int rbad = nrldpc_pick_zc(1, 22, 999999, &zcbad);
    chk("lifting size 无解返回 -1", rbad == -1, "K' 超出所有 Z 的覆盖范围");

    /* 编码 -> 校验 -> 译码 往返, 覆盖两个基图与多档 Zc */
    struct { int bg, ls, zc; } cs[] = {
        { 1, 0,   2 }, { 1, 5, 352 }, { 1, 7, 240 },
        { 2, 0,   2 }, { 2, 6,  52 }, { 2, 2,  80 },
    };
    int ok = 1, ok_sys = 1, ok_iters = 1;
    for (unsigned i = 0; i < sizeof cs / sizeof cs[0]; i++) {
        NrLdpc *g = nrldpc_create(cs[i].bg, cs[i].ls, cs[i].zc);
        if (!g) { ok = 0; continue; }
        int K = g->k, NV = g->nb * g->zc, N = g->n;
        unsigned char *info = (unsigned char *)calloc((size_t)K, 1);
        unsigned char *x = (unsigned char *)calloc((size_t)NV, 1);
        unsigned char *hard = (unsigned char *)calloc((size_t)NV, 1);
        float *llr = (float *)calloc((size_t)N, sizeof(float));
        if (!info || !x || !hard || !llr) { ok = 0; }
        else {
            /* 确定性的伪随机信息位 */
            for (int k = 0; k < K; k++)
                info[k] = (unsigned char)(((unsigned)(k * 2654435761u) >> 31) & 1u);
            if (nrldpc_encode(g, info, x)) ok = 0;
            if (!nrldpc_check(g, x)) ok = 0;
            /* 无噪声 LLR: 传输部分从 2*Zc 开始 */
            for (int j = 0; j < N; j++) llr[j] = x[2 * g->zc + j] ? -8.0f : 8.0f;
            int it = 0;
            int dok = nrldpc_decode_ex(g, llr, 50, 0.5f, hard, &it, NULL, 0);
            if (!dok) ok = 0;
            if (it < 1 || it > 50) ok_iters = 0;
            for (int k = 0; k < K; k++) if (hard[k] != info[k]) ok_sys = 0;
        }
        free(info); free(x); free(hard); free(llr);
        nrldpc_destroy(g);
    }
    chk("LDPC 编->校验->译码往返", ok, "BG1/BG2 x 6 组 (Zc 2..352)");
    chk("LDPC 系统位还原", ok_sys, "译码后前 K 位与信息位一致");
    chk("LDPC 迭代计数合理", ok_iters, "无噪声应 1 轮收敛");

    /* 打孔: 第 j 个传输比特对应变量节点 2*Zc + j */
    NrLdpc *g = nrldpc_create(2, 6, 52);
    if (g) {
        int a = nrldpc_tx_index(g, 0), b = nrldpc_tx_index(g, g->n - 1);
        snprintf(d, sizeof d, "tx_index(0)=%d tx_index(n-1)=%d (2*Zc=%d)", a, b, 2 * g->zc);
        chk("LDPC 打孔索引", a == 2 * g->zc && b == 2 * g->zc + g->n - 1, d);
        chk("LDPC 传输码字长度", g->n == 50 * g->zc, "BG2: N = (52-2)*Zc");
        nrldpc_destroy(g);
    } else chk("LDPC 打孔索引", 0, "create 失败");

    /* 非法 lifting size 组合 */
    int bad = nrldpc_create(1, 0, 3) == NULL && nrldpc_create(3, 0, 2) == NULL &&
              nrldpc_create(1, 8, 2) == NULL && nrldpc_create(2, -1, 2) == NULL;
    chk("LDPC 非法参数返回 NULL", bad, "Zc 不在集合 / bg 越界 / ls 越界");

    /* 伴随式: 合法码字全 0, 翻转 1 位非 0 */
    g = nrldpc_create(1, 0, 16);
    if (g) {
        int NV = g->nb * g->zc;
        unsigned char *info = (unsigned char *)calloc((size_t)g->k, 1);
        unsigned char *x = (unsigned char *)calloc((size_t)NV, 1);
        unsigned char *synd = (unsigned char *)calloc((size_t)g->mb * g->zc, 1);
        memset(info, 1, (size_t)g->k);
        nrldpc_encode(g, info, x);
        nrldpc_syndrome(g, x, synd);
        int w0 = 0;
        for (int i = 0; i < g->mb * g->zc; i++) w0 += synd[i] ? 1 : 0;
        x[3] ^= 1;
        nrldpc_syndrome(g, x, synd);
        int w1 = 0;
        for (int i = 0; i < g->mb * g->zc; i++) w1 += synd[i] ? 1 : 0;
        snprintf(d, sizeof d, "合法码字重量 %d, 翻转 1 位后 %d", w0, w1);
        chk("伴随式: 合法 0 / 出错非 0", w0 == 0 && w1 > 0, d);
        free(info); free(x); free(synd);
        nrldpc_destroy(g);
    }
}

/* ---------- 7. 整条链路 ---------- */
static PathList mk_2tap(void) {
    static PathRec pr[2];
    static PathList pl;
    memset(pr, 0, sizeof pr);
    pr[0].amp_db = 0.0f;  pr[0].tau_ns = 0.0f;   pr[0].phase_rad = 0.0f;
    pr[1].amp_db = -6.0f; pr[1].tau_ns = 500.0f; pr[1].phase_rad = 1.0f;
    memset(&pl, 0, sizeof pl);
    pl.p = pr; pl.n = 2; pl.cap = 2; pl.total_dbm = -60.0f;
    return pl;
}

static NrCfg base_cfg(void) {
    NrCfg c;
    memset(&c, 0, sizeof c);
    c.n_prb = 52; c.n_sym = 12; c.n_dmrs_prb = 6; c.x_overhead = 6;
    c.mcs = 14; c.n_layers = 1;
    c.rnti = 0x1234; c.n_id = 0; c.rv = 0;
    c.max_iter = 15; c.offset = 0.5f;
    c.seed = 1; c.snr_db = 20.0f;
    return c;
}

static void t_chain(void) {
    char d[260];
    NrCfg c = base_cfg();
    NrResult r;
    memset(&r, 0, sizeof r);

    /* 高 SNR 平坦信道: 必须 CRC 通过且零误码 */
    if (nr_run(&c, NULL, &r)) { chk("链路高 SNR 运行", 0, "nr_run 返回非 0"); return; }
    snprintf(d, sizeof d, "TBS %d BG%d Zc%d C%d crc=%d 迭代 %d/%d",
             r.tbs, r.bg, r.zc, r.C, r.crc_ok, r.dec_used, r.dec_iter);
    chk("链路 20 dB 无错", r.crc_ok && r.bit_errors == 0 && r.ber == 0.0f, d);

    /* 吞吐: 单层 1 slot = 1 ms */
    double want_thr = (double)r.tbs / 1e-3 / 1e6;
    snprintf(d, sizeof d, "TBS %d -> %.3f Mbps (期望 %.3f)", r.tbs, (double)r.thr_mbps, want_thr);
    chk("吞吐按 1 slot/层计算", feq((double)r.thr_mbps, want_thr, want_thr * 1e-4), d);

    /* 中间量完整性 */
    int grid_ok = r.grid && r.grid_w == c.n_prb * 12 && r.grid_h == c.n_sym;
    int ndata = 0, ndmrs = 0;
    if (grid_ok) {
        for (int i = 0; i < r.grid_w * r.grid_h; i++) {
            if (r.grid[i] == 2) ndata++;
            else if (r.grid[i] == 1) ndmrs++;
        }
    }
    snprintf(d, sizeof d, "资源栅格 %dx%d, 数据 %d (n_RE=%d), DM-RS %d (期望 %d)",
             r.grid_w, r.grid_h, ndata, r.n_data_re, ndmrs, c.n_prb * c.n_dmrs_prb);
    chk("资源栅格内容", grid_ok && ndata == r.n_data_re && ndmrs == c.n_prb * c.n_dmrs_prb, d);

    int h_ok = r.h_true && r.h_est && r.n_sc == c.n_prb * 12;
    double hsum = 0.0;
    if (h_ok) for (int k = 0; k < r.n_sc; k++) hsum += r.h_est[k];
    snprintf(d, sizeof d, "n_sc=%d, 平坦信道 |H| 真值 1.0, 估计均值 %.4f",
             r.n_sc, h_ok ? hsum / r.n_sc : 0.0);
    chk("信道真值/估计数组", h_ok && feq(hsum / r.n_sc, 1.0, 0.02), d);

    int dm_ok = r.n_dmrs == c.n_prb * c.n_dmrs_prb && r.dmrs_sc && r.dmrs_ls &&
                r.dmrs_true && r.spec_db;
    snprintf(d, sizeof d, "n_dmrs=%d (期望 %d), 首个抽样点 sc=%d |H|LS=%.3f",
             r.n_dmrs, c.n_prb * c.n_dmrs_prb, dm_ok ? r.dmrs_sc[0] : -1,
             dm_ok ? (double)r.dmrs_ls[0] : 0.0);
    chk("DM-RS LS 估计数组", dm_ok && (dm_ok ? r.dmrs_sc[0] == 0 : 0), d);

    double sp_mean = 0.0;
    for (int k = 0; k < r.n_sc; k++) sp_mean += r.spec_db[k];
    sp_mean /= r.n_sc > 0 ? r.n_sc : 1;
    snprintf(d, sizeof d, "频谱均值 %.2f dB (|H|=1, 20 dB SNR 时应 ~0.04)", sp_mean);
    chk("接收频谱幅度合理", sp_mean > -1.0 && sp_mean < 1.0, d);

    int re_ok = r.n_re == r.n_data_re && r.re_i && r.re_q && r.re_err;
    snprintf(d, sizeof d, "n_re=%d (期望 %d), 20 dB 硬判错误 RE 数待查", r.n_re, r.n_data_re);
    int err_re = 0;
    if (re_ok) for (int i = 0; i < r.n_re; i++) err_re += r.re_err[i] ? 1 : 0;
    snprintf(d, sizeof d, "n_re=%d, 错误 RE 占比 %.4f", r.n_re, (double)err_re / (r.n_re ? r.n_re : 1));
    chk("均衡星座数组", re_ok && err_re * 100 < r.n_re, d);

    int llr_ok = r.llr && r.n_llr > 0 && r.hist_x && r.hist_y && r.n_hist == 41;
    int clamped = 1;
    if (llr_ok) for (int i = 0; i < r.n_llr; i++)
        if (!isfinite(r.llr[i]) || fabsf(r.llr[i]) > 30.0001f) clamped = 0;
    snprintf(d, sizeof d, "n_llr=%d n_hist=%d llr_hi=%.2f, 限幅 ±30 内",
             r.n_llr, r.n_hist, (double)r.llr_hi);
    chk("LLR 数组与直方图", llr_ok && clamped, d);

    int hist_sum = 0;
    if (llr_ok) for (int i = 0; i < r.n_hist; i++) hist_sum += r.hist_y[i];
    snprintf(d, sizeof d, "直方图总数 %d <= n_llr %d (跳过填充位)", hist_sum, r.n_llr);
    chk("LLR 直方图计数", hist_sum > 0 && hist_sum <= r.n_llr, d);

    int synd_ok = r.synd_w && r.n_synd_w >= 1 && r.n_synd_w <= r.dec_iter;
    snprintf(d, sizeof d, "n_synd_w=%d dec_used=%d dec_iter=%d, 末轮重量 %d",
             r.n_synd_w, r.dec_used, r.dec_iter,
             synd_ok ? r.synd_w[r.n_synd_w - 1] : -1);
    chk("译码收敛序列", synd_ok && (synd_ok ? r.synd_w[r.n_synd_w - 1] == 0 : 0), d);

    nr_result_free(&r);
    nr_result_free(&r);   /* 幂等 */
    chk("nr_result_free 幂等", r.grid == NULL && r.h_true == NULL && r.synd_w == NULL,
        "二次 free 安全且指针清零");

    /* 低 SNR 必须出错, 且 BLER 随 SNR 单调下降 */
    c = base_cfg();
    c.snr_db = -2.0f;
    memset(&r, 0, sizeof r);
    int low_rc = nr_run(&c, NULL, &r);
    int low_bad = low_rc == 0 && !r.crc_ok && r.bit_errors > 0;
    snprintf(d, sizeof d, "-2 dB: crc=%d bit_err=%d ber=%.3f 迭代 %d/%d",
             r.crc_ok, r.bit_errors, (double)r.ber, r.dec_used, r.dec_iter);
    chk("链路低 SNR 出错", low_bad, d);
    nr_result_free(&r);

    /* 扫 SNR: 存在由错到对的过渡, 且迭代次数随 SNR 下降 */
    int prev_ok = -1, transition = 0, iter_mono = 1, prev_it = 1 << 20;
    for (int s = 0; s <= 24; s += 4) {
        c = base_cfg();
        c.snr_db = (float)s;
        memset(&r, 0, sizeof r);
        if (nr_run(&c, NULL, &r)) { transition = 0; break; }
        if (prev_ok == 0 && r.crc_ok) transition = 1;
        if (r.crc_ok && r.dec_used > prev_it) iter_mono = 0;
        if (r.crc_ok) prev_it = r.dec_used;
        prev_ok = r.crc_ok;
        nr_result_free(&r);
    }
    chk("SNR 扫描出现错->对过渡", transition, "0..24 dB 步长 4");
    chk("收敛迭代随 SNR 单调不增", iter_mono, "只看 CRC 通过的档位");

    /* 多径: |H| 起伏, 平均功率仍归一为 1 */
    PathList pl = mk_2tap();
    c = base_cfg();
    c.snr_db = 30.0f;
    memset(&r, 0, sizeof r);
    if (nr_run(&c, &pl, &r) == 0) {
        double m2 = 0.0, m = 0.0, v = 0.0;
        for (int k = 0; k < r.n_sc; k++) {
            m += r.h_true[k];
            m2 += (double)r.h_true[k] * r.h_true[k];
        }
        m /= r.n_sc; m2 /= r.n_sc;
        v = sqrt(m2 - m * m);
        snprintf(d, sizeof d, "mean=%.4f rms=%.4f std=%.4f crc=%d",
                 m, sqrt(m2), v, r.crc_ok);
        chk("多径频响归一 + 频率选择性", feq(sqrt(m2), 1.0, 0.02) && v > 0.15 && r.crc_ok, d);
        nr_result_free(&r);
    } else chk("多径频响归一 + 频率选择性", 0, "nr_run 返回非 0");

    /* 大 TBS: 106 PRB MCS28 产生 10 个码块 */
    c = base_cfg();
    c.n_prb = 106; c.mcs = 28; c.snr_db = 30.0f;
    memset(&r, 0, sizeof r);
    if (nr_run(&c, NULL, &r) == 0) {
        snprintf(d, sizeof d, "TBS %d, C=%d 码块, BG%d Zc%d, crc=%d",
                 r.tbs, r.C, r.bg, r.zc, r.crc_ok);
        chk("大 TBS 多码块", r.C >= 8 && r.crc_ok && r.bit_errors == 0, d);
        nr_result_free(&r);
    } else chk("大 TBS 多码块", 0, "nr_run 返回非 0 (码块数上限)");

    /* 小 TBS: 走 BG2 + QPSK */
    c = base_cfg();
    c.n_prb = 6; c.mcs = 3; c.snr_db = 20.0f;
    memset(&r, 0, sizeof r);
    if (nr_run(&c, NULL, &r) == 0) {
        snprintf(d, sizeof d, "TBS %d BG%d qm%d R=%.3f crc=%d",
                 r.tbs, r.bg, r.qm, (double)r.code_rate, r.crc_ok);
        chk("小 TBS 走 BG2/QPSK", r.bg == 2 && r.qm == 2 && r.crc_ok, d);
        nr_result_free(&r);
    } else chk("小 TBS 走 BG2/QPSK", 0, "nr_run 返回非 0");

    /* 遍历全部 MCS x 典型带宽: 不允许失败 */
    int sweep_ok = 1, ncase = 0;
    int prbs[] = { 6, 24, 52, 106 };
    for (int pi = 0; pi < 4 && sweep_ok; pi++)
        for (int m = 0; m < 29; m++) {
            c = base_cfg();
            c.n_prb = prbs[pi]; c.mcs = m; c.snr_db = 40.0f;
            NrCfg one = c;
            one.max_iter = 1;         /* 只验证链路能跑通, 不追求译码成功 */
            memset(&r, 0, sizeof r);
            if (nr_run(&one, NULL, &r)) sweep_ok = 0;
            else if (!r.grid || !r.h_est || !r.llr || r.tbs <= 0) sweep_ok = 0;
            nr_result_free(&r);
            ncase++;
        }
    snprintf(d, sizeof d, "%d 个 (PRB, MCS) 组合全部跑通", ncase);
    chk("MCS x 带宽 全组合", sweep_ok, d);
}

/* ---------- 8. 多次传输聚合 ---------- */
static void t_average(void) {
    char d[220];
    NrCfg c = base_cfg();
    c.snr_db = 22.0f;
    NrResult r;
    memset(&r, 0, sizeof r);
    float bler = -1, ber = -1, thr = -1;
    int rc = nr_run_avg(&c, NULL, 6, &r, &bler, &ber, &thr);
    snprintf(d, sizeof d, "6 次: BLER %.2f BER %.1e 吞吐 %.2f Mbps", (double)bler,
             (double)ber, (double)thr);
    chk("nr_run_avg 高 SNR 聚合", rc == 0 && bler >= 0.0f && bler <= 1.0f &&
        ber >= 0.0f && thr >= 0.0f, d);
    chk("nr_run_avg 保留快照", r.tbs > 0 && r.grid && r.h_est && r.synd_w, "最后一次传输的中间量可用");
    int thr_ok = 1;
    if (thr > 0.0f) {
        double want = (double)r.tbs / 1e-3 / 1e6;
        thr_ok = feq((double)thr, want, want * 0.01);
    }
    snprintf(d, sizeof d, "吞吐 %.3f, 单传输 %.3f", (double)thr, (double)r.thr_mbps);
    chk("nr_run_avg 吞吐一致", thr_ok, d);
    nr_result_free(&r);

    /* n_tb 越界被夹到 [1,64]; 低 SNR 下 BLER 应接近 1 */
    c.snr_db = -5.0f;
    memset(&r, 0, sizeof r);
    bler = ber = thr = -1;
    rc = nr_run_avg(&c, NULL, 0, &r, &bler, &ber, &thr);
    snprintf(d, sizeof d, "n_tb=0 夹到 1: rc=%d BLER %.2f", rc, (double)bler);
    chk("nr_run_avg n_tb 夹取", rc == 0 && bler >= 0.0f, d);
    nr_result_free(&r);

    /* 空指针 */
    chk("nr_run_avg 空指针", nr_run_avg(NULL, NULL, 3, &r, NULL, NULL, NULL) == -1,
        "cfg=NULL 返回 -1");
}

int main(void) {
    setvbuf(stdout, NULL, _IONBF, 0);
    printf("=== NR 下行 PDSCH 链路自检 ===\n");
    t_mcs();
    t_tbs();
    t_bg();
    t_crc();
    t_mod();
    t_ldpc();
    t_chain();
    t_average();
    printf("\n%s (%d 项失败)\n", fails ? "存在失败" : "全部通过", fails);
    return fails ? 1 : 0;
}
