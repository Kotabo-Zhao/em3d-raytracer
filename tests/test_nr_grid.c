/* test_nr_grid.c — P1 资源网格与发端构件 (numerology / 时域 OFDM / DM-RS / PT-RS / SSB / 层映射 / LBRM)
   这里检查条款推导出的不变量与手算例子; 与独立 Python 参考实现的逐比特对比在 tests/test_nr_grid_ref.py。 */
#include "test_harness.h"
#include "em3d/nr_grid.h"
#include "em3d/nr_phy.h"
#include <stdint.h>
#include <string.h>
#include <math.h>

static void test_numerology(void) {
    int ok = 1;
    for (int mu = 0; mu <= 4; mu++) {
        NrNumerology nm; nr_numerology(mu, 0, &nm);
        for (int n_fft = 128; n_fft <= 4096; n_fft *= 2) {
            double fs = n_fft * nm.scs_hz;
            /* 每 0.5 ms 内样点数必须严格等于 fs·0.5 ms (16κ 的额外 CP 每 0.5 ms 一次) */
            int per_half = nm.symb_per_slot * nm.slots_per_subframe / 2;   /* 0.5 ms 内的符号数 */
            long long acc = 0;
            int sym = 0;
            for (int s = 0; s < nm.slots_per_subframe; s++)
                for (int l = 0; l < nm.symb_per_slot; l++) {
                    acc += nr_cp_len(&nm, n_fft, s, l) + n_fft;
                    if (++sym % per_half == 0) { if (acc != llround(fs * 0.5e-3)) ok = 0; acc = 0; }
                }
        }
    }
    NrNumerology nm0; nr_numerology(0, 0, &nm0);
    CHECK("numerology: mu=0 slot = 30720 samples @2048, CP 160/144", nr_slot_samples(&nm0, 2048, 0) == 30720
          && nr_cp_len(&nm0, 2048, 0, 0) == 160 && nr_cp_len(&nm0, 2048, 0, 1) == 144 && nr_cp_len(&nm0, 2048, 0, 7) == 160);
    CHECK("numerology: every 0.5 ms holds exactly fs*0.5ms samples (mu 0..4, N 128..4096)", ok);
    NrNumerology nm1; nr_numerology(1, 0, &nm1);
    CHECK("numerology: mu=1 @61.44 Msps: CP 176 on slot0/slot1 symbol 0, else 144",
          nr_cp_len(&nm1, 2048, 0, 0) == 176 && nr_cp_len(&nm1, 2048, 0, 7) == 144 && nr_cp_len(&nm1, 2048, 1, 0) == 176);
    NrNumerology ne; 
    CHECK("numerology: extended CP only for mu=2, 12 symbols, CP = N/4",
          nr_numerology(2, 1, &ne) == 0 && ne.symb_per_slot == 12 && nr_cp_len(&ne, 512, 0, 3) == 128 && nr_numerology(1, 1, &ne) != 0);
    CHECK("38.101-1: N_RB table (20MHz@15k=106, 100MHz@30k=273, 40MHz@60k=51, 5MHz@60k invalid)",
          nr_fr1_n_rb(20, 15) == 106 && nr_fr1_n_rb(100, 30) == 273 && nr_fr1_n_rb(40, 60) == 51 && nr_fr1_n_rb(5, 60) == 0);
}

static void test_ofdm(void) {
    NrNumerology nm; nr_numerology(1, 0, &nm);
    int n_fft = 512, n_sc = 24 * 12;
    int ns = nr_slot_samples(&nm, n_fft, 1);
    float *g = (float *)malloc(sizeof(float) * 2 * 14 * n_sc), *g2 = (float *)malloc(sizeof(float) * 2 * 14 * n_sc);
    float *t = (float *)malloc(sizeof(float) * 2 * (size_t)ns);
    uint32_t s = 12345;
    double pf = 0;
    for (int i = 0; i < 2 * 14 * n_sc; i++) { s = s * 1103515245u + 12345u; g[i] = ((s >> 16) & 1) ? 0.70710678f : -0.70710678f; pf += g[i] * g[i]; }
    nr_ofdm_modulate(&nm, n_fft, 1, n_sc, g, t);
    nr_ofdm_demodulate(&nm, n_fft, 1, n_sc, t, g2);
    double err = 0;
    for (int i = 0; i < 2 * 14 * n_sc; i++) err = fmax(err, fabs(g[i] - g2[i]));
    CHECK("ofdm: modulate -> demodulate round trip < 1e-5", err < 1e-5);
    int cp0 = nr_cp_len(&nm, n_fft, 1, 0), same = 1;
    for (int i = 0; i < cp0 * 2; i++) if (t[i] != t[2 * n_fft + i]) same = 0;
    CHECK("ofdm: cyclic prefix equals symbol tail", same);
    double pt = 0;
    int off = 0;
    for (int l = 0; l < 14; l++) { int cp = nr_cp_len(&nm, n_fft, 1, l); off += cp;
        for (int i = 0; i < n_fft; i++) pt += (double)t[2 * (off + i)] * t[2 * (off + i)] + (double)t[2 * (off + i) + 1] * t[2 * (off + i) + 1];
        off += n_fft; }
    CHECK("ofdm: Parseval (unitary scaling)", fabs(pt - pf) / pf < 1e-5);
    free(g); free(g2); free(t);
}

static void test_dmrs(void) {
    float r[64];
    nr_dmrs_seq(nr_dmrs_cinit(14, 0, 2, 0, 0), 32, r);
    int pm = 1;
    for (int i = 0; i < 64; i++) if (fabsf(fabsf(r[i]) - 0.70710678f) > 1e-6f) pm = 0;
    CHECK("dmrs: QPSK +-1/sqrt2 symbols", pm);
    CHECK("dmrs: c_init formula (N_symb=14, slot 3, l=2, N_ID=1, nSCID=1)",
          nr_dmrs_cinit(14, 3, 2, 1, 1) == (uint32_t)((((1ULL << 17) * (14 * 3 + 2 + 1) * 3 + 2 + 1)) % (1ULL << 31)));
    int pos[4];
    int n1 = nr_dmrs_symbols_type_a(14, 2, 0, pos);
    int ok = n1 == 1 && pos[0] == 2;
    int n2 = nr_dmrs_symbols_type_a(14, 2, 2, pos);
    ok = ok && n2 == 3 && pos[0] == 2 && pos[1] == 7 && pos[2] == 11;
    int n3 = nr_dmrs_symbols_type_a(12, 3, 3, pos);
    ok = ok && n3 == 4 && pos[0] == 3 && pos[1] == 5 && pos[2] == 8 && pos[3] == 11;
    int n4 = nr_dmrs_symbols_type_a(7, 2, 3, pos);
    ok = ok && n4 == 1;
    CHECK("dmrs: Table 7.4.1.1.2-3 type A positions (14/pos0, 14/pos2, 12/pos3, 7/pos3)", ok);
    int k[6];
    int t1 = nr_dmrs_re_in_prb(1, 1, k);
    int ok1 = t1 == 6 && k[0] == 1 && k[1] == 3 && k[5] == 11;
    int t2 = nr_dmrs_re_in_prb(2, 2, k);
    ok1 = ok1 && t2 == 4 && k[0] == 4 && k[1] == 5 && k[2] == 10 && k[3] == 11;
    CHECK("dmrs: RE positions type1 (CDM1: 1,3,5,7,9,11) / type2 (CDM2: 4,5,10,11)", ok1);
    /* 同 CDM 组的 4 个端口在 (k', l') 上 FD-OCC x TD-OCC 两两正交 */
    int orth = 1;
    for (int type = 1; type <= 2; type++) {
        int np = type == 1 ? 8 : 12;
        for (int a = 0; a < np; a++) for (int b = a + 1; b < np; b++) {
            int ga, gb, wfa[2], wta[2], wfb[2], wtb[2];
            nr_dmrs_port_params(type, 1000 + a, &ga, wfa, wta);
            nr_dmrs_port_params(type, 1000 + b, &gb, wfb, wtb);
            if (ga != gb) continue;
            int ip = 0;
            for (int kp = 0; kp < 2; kp++) for (int lp = 0; lp < 2; lp++) ip += wfa[kp] * wta[lp] * wfb[kp] * wtb[lp];
            if (ip != 0) orth = 0;
        }
    }
    int g, wf[2], wt[2];
    nr_dmrs_port_params(1, 1005, &g, wf, wt);
    CHECK("dmrs: ports in a CDM group orthogonal; port 1005 = (CDM0, wf +-, wt +-)", orth && g == 0 && wf[1] == -1 && wt[1] == -1);
}

static void test_ptrs(void) {
    int d[1] = { 2 }, out[14];
    int n = nr_ptrs_symbols(0, 14, 2, d, 1, out);
    int ok = n == 6 && out[0] == 0 && out[1] == 4 && out[2] == 6 && out[5] == 12;
    int d2[2] = { 2, 11 };
    int m = nr_ptrs_symbols(2, 12, 4, d2, 2, out);   /* 相对 DM-RS 在 0, 9; L=4 -> 相对 4, 8 -> 绝对 6, 10 */
    CHECK("ptrs: time positions skip DM-RS and restart after it (L=2 and L=4 examples)", ok && m == 2 && out[0] == 6 && out[1] == 10);
    int rb[64];
    int r1 = nr_ptrs_rbs(10, 2, 0x1235, rb), r2 = nr_ptrs_rbs(11, 4, 7, rb);
    CHECK("ptrs: frequency RBs (N_RB mod K == 0 uses n_RNTI mod K, else mod (N_RB mod K))", r1 == 5 && r2 == 3 && rb[0] == 1 && rb[2] == 9);
}

static void test_ssb(void) {
    float p[3][127];
    for (int i = 0; i < 3; i++) nr_pss(i, p[i]);
    int ok = 1;
    for (int a = 0; a < 3; a++) for (int sh = 0; sh < 127; sh++) {
        double c = 0;
        for (int n = 0; n < 127; n++) c += p[a][n] * p[a][(n + sh) % 127];
        if (sh == 0 ? c != 127 : c != -1) ok = 0;
    }
    CHECK("pss: m-sequence, cyclic autocorrelation 127 / -1", ok);
    CHECK("pss: N_ID2=0 starts with 1-2x(0..6) = +1 -1 -1 +1 -1 -1 -1",
          p[0][0] == 1 && p[0][1] == -1 && p[0][2] == -1 && p[0][3] == 1 && p[0][4] == -1 && p[0][5] == -1 && p[0][6] == -1);
    float s1[127], s2[127];
    int uniq = 1;
    nr_sss(0, 0, s1);
    for (int id = 1; id < 1008 && uniq; id += 37) {
        nr_sss(id / 3, id % 3, s2);
        if (!memcmp(s1, s2, sizeof(s1))) uniq = 0;
    }
    CHECK("sss: distinct sequences across cell IDs", uniq);
    int sym[200], k[200];
    int n = nr_ssb_pbch_dmrs_re(17, sym, k);
    int ok2 = n == 144;
    for (int i = 0; i < n; i++) { if (k[i] % 4 != 17 % 4) ok2 = 0; if (sym[i] == 2 && k[i] >= 48 && k[i] < 192) ok2 = 0; }
    CHECK("ssb: 144 PBCH DM-RS REs at k = 4m + (N_ID mod 4), none under SSS", ok2);
    float *g = (float *)calloc(4 * 240 * 2, sizeof(float));
    nr_ssb_map_sync(17, g);
    int nz = 0;
    for (int i = 0; i < 4 * 240; i++) if (g[2 * i] != 0) nz++;
    CHECK("ssb: PSS on symbol 0 / SSS on symbol 2, k 56..182", nz == 254 && g[2 * 56] != 0 && g[2 * 55] == 0 && g[2 * (2 * 240 + 182)] != 0);
    free(g);
}

static void test_layers_lbrm(void) {
    int a, b, ok = 1;
    static const int want0[9] = { 0, 1, 2, 3, 4, 2, 3, 3, 4 }, want1[9] = { 0, 0, 0, 0, 0, 3, 3, 4, 4 };
    for (int v = 1; v <= 8; v++) { nr_layers_per_cw(v, &a, &b); if (a != want0[v] || b != want1[v]) ok = 0; }
    CHECK("layer map: Table 7.3.1.3-1 codeword split for 1..8 layers", ok);
    float d0[2 * 24], d1[2 * 24], x[2 * 48];
    for (int i = 0; i < 48; i++) { d0[i] = (float)i; d1[i] = 100.0f + (float)i; }
    int m = nr_layer_map(7, d0, 9, d1, 12, x);   /* 3 + 4 层, 每层 3 个符号 */
    CHECK("layer map: 7 layers, x^(j)(i) = d0(3i+j) / x^(3+j)(i) = d1(4i+j)",
          m == 3 && x[2 * (0 * 3 + 1)] == d0[2 * 3] && x[2 * (2 * 3 + 2)] == d0[2 * 8] && x[2 * (3 * 3 + 0)] == d1[0] && x[2 * (6 * 3 + 2)] == d1[2 * 11]);
    CHECK("lbrm: Table 5.4.2.1-1 PRB classes", nr_lbrm_n_prb(24) == 32 && nr_lbrm_n_prb(66) == 66 && nr_lbrm_n_prb(106) == 107 && nr_lbrm_n_prb(273) == 273);
    int tbs = nr_tbs(273, 14, 0, 0, 8, 948.0 / 1024.0, 4);
    int ncb = nr_lbrm_ncb(25344, 2, 273, 4, 8);
    CHECK("lbrm: N_cb = min(N, floor(TBS_LBRM/(C*2/3)))", ncb == (int)fmin(25344, floor(tbs * 3.0 / 4.0)));
    CHECK("lbrm: small allocation limits N_cb below N", nr_lbrm_ncb(25344, 3, 32, 1, 6) < 25344);
}

static void test_csirs(void) {
    CHECK("csi-rs: c_init = (2^10 (14 n_s + l + 1)(2 n_ID + 1) + n_ID) mod 2^31",
          nr_csirs_cinit(14, 3, 5, 100) == (uint32_t)((((uint64_t)(14 * 3 + 5 + 1) * 201) << 10) + 100) % 2147483648ULL);
    int k[600], port[600]; float v[1200];
    int n = nr_csirs_map(1, 6, 0, 1, 6, 10, 0, 7, k, port, v);
    int ok = n == 30;
    for (int i = 0; i < n && ok; i++) ok = (k[i] % 12) == 1 + 4 * (i % 3) && port[i] == 3000;
    CHECK("csi-rs row 1 (TRS): 3 RE/RB at k0, k0+4, k0+8", ok);
    float r[2 * 32];
    nr_dmrs_seq(nr_csirs_cinit(14, 0, 6, 7), 32, r);
    CHECK("csi-rs row 1: value of RB n, k̄ index i = r(3n + i)", v[2 * 13] == r[2 * 13] && v[2 * 13 + 1] == r[2 * 13 + 1]);
    n = nr_csirs_map(2, 1, 1, 5, 9, 10, 0, 7, k, port, v);
    ok = n == 5;
    for (int i = 0; i < n && ok; i++) ok = (k[i] / 12) % 2 == 1 && k[i] % 12 == 5;
    CHECK("csi-rs row 2, density 0.5: one RE on every odd RB", ok);
    n = nr_csirs_map(3, 2, 0, 4, 9, 4, 0, 7, k, port, v);
    CHECK("csi-rs row 3: 2 ports x 2 RE/RB, FD-CDM2 port 3001 = [+1 -1]",
          n == 16 && k[0] == 4 && k[2] == 5 && port[3] == 3001 && v[2 * 3] == -v[2 * 2] && v[2 * 1] == v[2 * 0]);
    CHECK("csi-rs: invalid row / density / k0 rejected",
          nr_csirs_map(4, 2, 0, 0, 0, 4, 0, 0, k, port, v) < 0 && nr_csirs_map(1, 2, 0, 0, 0, 4, 0, 0, k, port, v) < 0 &&
          nr_csirs_map(3, 2, 0, 3, 0, 4, 0, 0, k, port, v) < 0);
}

static void test_slot(void) {
    NrSlotCfg c; nr_slot_cfg_default(&c);
    c.n_prb = 4; c.ptrs_en = 1;
    const int n_sc = 48;
    uint8_t t[14 * 48]; float g[2 * 14 * 48];
    CHECK("slot: default config builds", nr_build_pdsch_slot(&c, t, g) == 0);
    int cnt[5] = { 0 };
    for (int i = 0; i < 14 * n_sc; i++) cnt[t[i]]++;
    /* l0 = 2, ld = 14, add_pos 1 -> DM-RS 符号 2, 11; Type 1 每 PRB 6 RE */
    CHECK("slot: 2 ctrl symbols, DM-RS on symbols 2 and 11 (Type 1, 6 RE/PRB)",
          cnt[NR_RE_CTRL] == 2 * n_sc && cnt[NR_RE_DMRS] == 2 * 6 * 4 && t[2 * n_sc] == NR_RE_DMRS && t[11 * n_sc] == NR_RE_DMRS);
    CHECK("slot: cdm groups without data = 2 leaves the other comb empty", cnt[NR_RE_EMPTY] == 2 * 6 * 4);
    /* PT-RS: L=1 -> 每个非 DM-RS 的 PDSCH 符号 (3..10, 12, 13 共 10 个), K=2 -> 2 个 RB */
    CHECK("slot: PT-RS on every non-DM-RS PDSCH symbol, every 2nd RB", cnt[NR_RE_PTRS] == 10 * 2);
    float r0[2 * 24];
    nr_dmrs_seq(nr_dmrs_cinit(14, 0, 2, c.n_id, 0), 24, r0);
    int k_pt = -1;
    for (int k = 0; k < n_sc; k++) if (t[3 * n_sc + k] == NR_RE_PTRS) { k_pt = k; break; }
    int m = (k_pt / 12) * 6;
    CHECK("slot: PT-RS value = DM-RS r(2m+k') of first DM-RS symbol (§7.4.1.2.1)",
          k_pt >= 0 && g[2 * (3 * n_sc + k_pt)] == r0[2 * m] && g[2 * (3 * n_sc + k_pt) + 1] == r0[2 * m + 1]);
    double p = 0; int nd = 0;
    for (int i = 0; i < 14 * n_sc; i++) if (t[i] == NR_RE_DATA) { p += g[2 * i] * g[2 * i] + g[2 * i + 1] * g[2 * i + 1]; nd++; }
    CHECK("slot: data RE are unit-power QPSK", nd > 0 && fabs(p / nd - 1.0) < 1e-5);
    uint8_t t2[14 * 48]; float g2[2 * 14 * 48];
    nr_build_pdsch_slot(&c, t2, g2);
    CHECK("slot: deterministic for the same seed", !memcmp(t, t2, sizeof(t)) && !memcmp(g, g2, sizeof(g)));
    c.l0 = 4;
    CHECK("slot: invalid l0 rejected", nr_build_pdsch_slot(&c, t, g) != 0);
}

int main(void) {
    printf("=== test_nr_grid: numerology / OFDM / DM-RS / PT-RS / SSB / layer map / LBRM ===\n");
    test_numerology();
    test_ofdm();
    test_dmrs();
    test_ptrs();
    test_ssb();
    test_layers_lbrm();
    test_csirs();
    test_slot();
    TEST_SUMMARY("test_nr_grid");
}
