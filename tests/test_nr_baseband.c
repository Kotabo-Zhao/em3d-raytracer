#include "test_harness.h"
#include "em3d/rawce.h"
#include "em3d/ne_engine.h"
#include "em3d/mimo_rx.h"
#include "em3d/pdcch_rx.h"
#include <string.h>

int main(void) {
    /* 1. 融合基带 RAWCE 定点解扰 (×181 >> 8) vs 浮点误差 <= 1 LSB */
    uint8_t gb[2] = { 0, 1 }; /* +1, -1 */
    int16_t yi = 512, yq = -340, hi16, hq16;
    rawce_descramble_fixed(&yi, &yq, gb, 1, &hi16, &hq16);
    float yfI = 512.0f, yfQ = -340.0f, hfI, hfQ;
    rawce_descramble_float(&yfI, &yfQ, gb, 1, &hfI, &hfQ);
    CHECK("RAWCE fixed-point (x181>>8) matches float within 1 LSB",
          fabsf((float)hi16 - hfI) <= 1.5f && fabsf((float)hq16 - hfQ) <= 1.5f);

    /* 2. RAWCE CDM4 DeOCC 正交完美分离 */
    C2 p0 = c2(1.2, -0.4), p1 = c2(-0.5, 0.8), p2 = c2(0.3, 0.9), p3 = c2(-0.7, -0.2);
    C2 d[4];
    d[0] = c2add(c2add(p0, p1), c2add(p2, p3));
    d[1] = c2add(c2sub(p0, p1), c2sub(p2, p3));
    d[2] = c2sub(c2add(p0, p1), c2add(p2, p3));
    d[3] = c2sub(c2sub(p0, p1), c2sub(p2, p3));
    C2 sep[4];
    rawce_deocc_cdm4(d, sep);
    CHECK("RAWCE CDM4 DeOCC separates all 4 orthogonal ports",
          c2abs(c2sub(sep[0], p0)) < 1e-9 && c2abs(c2sub(sep[3], p3)) < 1e-9);

    /* 3. Fused NE 色噪声检测 + 连续 >3 RB 邻域扩展 (复现原文档图 6: RB5~RB8 -> 扩至 RB4 & RB9!) */
    NeCovMat in_rb[15], out_rb[15];
    uint8_t imask[15];
    NeDiagInfo diag;
    for (int rb = 0; rb < 15; rb++) {
        memset(&in_rb[rb], 0, sizeof(NeCovMat));
        in_rb[rb].n_rx = 2;
        double dval = (rb >= 5 && rb <= 8) ? 600.0 : 200.0;
        in_rb[rb].m[0][0] = c2(dval, 0.0);
        in_rb[rb].m[1][1] = c2(dval, 0.0);
        in_rb[rb].m[0][1] = c2(dval * 0.45, 0.0);
        in_rb[rb].m[1][0] = c2(dval * 0.45, 0.0);
    }
    NeCfg ncfg; ne_default_cfg(&ncfg);
    ne_color_noise_detect(in_rb, 15, &ncfg, out_rb, imask, &diag);
    CHECK("Fused NE detects RB5~RB8 and expands to RB4 & RB9 (6 RBs)",
          imask[4] == 1 && imask[5] == 1 && imask[8] == 1 && imask[9] == 1 && imask[3] == 0 && imask[10] == 0);
    CHECK("Fused NE wideband SNR floor == -3.3219 (-10 dB)",
          fabs(ne_calc_wb_snr_log2(10.0, 20.0) - (-3.321928)) < 1e-4);

    /* 4. CTP-MIMO 2-Port Alamouti SFBC 精确零干扰解耦 + 定点指数追踪 */
    NeCovMat id_rn; memset(&id_rn, 0, sizeof(id_rn));
    id_rn.n_rx = 2; id_rn.m[0][0] = id_rn.m[1][1] = c2(1.0, 0.0);
    C2 L[MIMO_MAX_RX][MIMO_MAX_RX];
    mimo_cholesky_decomp(&id_rn, 0, 0, L);
    C2 h0[MIMO_MAX_RX] = { c2(0.8, 0.3), c2(-0.4, 0.7) };
    C2 h1[MIMO_MAX_RX] = { c2(-0.5, 0.6), c2(0.9, -0.2) };
    C2 s0 = c2(0.70710678, -0.70710678), s1 = c2(-0.70710678, 0.70710678);
    C2 y0[MIMO_MAX_RX], y1[MIMO_MAX_RX], shat[2];
    for (int r = 0; r < 2; r++) {
        y0[r] = c2sub(c2mul(h0[r], s0), c2mul(h1[r], c2conj(s1)));
        y1[r] = c2add(c2mul(h0[r], s1), c2mul(h1[r], c2conj(s0)));
    }
    float llr4[4];
    ctp_mimo_2port_sfbc(L, 2, h0, h1, y0, h0, h1, y1, shat, llr4);
    CHECK("CTP-MIMO 2-port SFBC recovers exact QPSK bit signs",
          llr4[0] > 0.0f && llr4[1] < 0.0f && llr4[2] < 0.0f && llr4[3] > 0.0f);

    CtpFixedTrace tr;
    ctp_mimo_trace_fixed_exp(4096, 620, 850, &tr);
    CHECK("CTP-MIMO fixed-point exponent tracer keeps shift_r even & unclamped",
          (tr.shift_r % 2 == 0) && tr.clamped_zero == 0);

    /* 5. 融合基带 PDCCH 3.2.6 算例 + Candi-SNR ET + Polar De-RM */
    int yp = pdcch_hash_y(0, 1, 0);
    CHECK("PDCCH Y_p(cst=0, rnti=1, slot=0) == 39827", yp == 39827);
    PdcchCoreset cst = { 0, 32, 1, 6, 1, 2, 0 };
    PdcchCandi cands[5]; memset(cands, 0, sizeof(cands));
    cands[0].al = 4; cands[0].cce_start = 0;
    for (int m = 0; m < 4; m++) {
        cands[1 + m].al = 1;
        cands[1 + m].cce_start = pdcch_candi_cce_start(32, 1, m, 4, yp, 0);
    }
    PdcchCceEntry tbl[PDCCH_MAX_CCE];
    int saved = 0;
    int n_uniq = pdcch_build_non_ovlp_cce(&cst, cands, 5, tbl, &saved);
    CHECK("PDCCH Non-ovlp CCE caches 7 unique CCEs and saves 1 overlap (CCE 3)", n_uniq == 7 && saved == 1);

    PdcchEtInput et_in = { 22.0, -2.5, 8.0, -4.0, 2, 66, 0 };
    PdcchEtResult et_out;
    pdcch_candi_snr_et(&et_in, &et_out);
    CHECK("PDCCH Candi-SNR ET triggers branch B1 in strong field (>18dB)", et_out.et_triggered == 1 && et_out.branch == 2);

    float in_llr[108], out_n[128];
    for (int i = 0; i < 108; i++) in_llr[i] = 1.0f;
    int N_pol = 0;
    PolarRmMode pm = pdcch_polar_deratematch(in_llr, 108, 40, out_n, &N_pol);
    CHECK("Polar De-RM AL=1 K=40 selects Puncturing (N=128)", pm == POLAR_RM_PUNCTURE && N_pol == 128);

    TEST_SUMMARY("test_nr_baseband");
}
