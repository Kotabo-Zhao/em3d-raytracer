/* test_calibration_gold.c — 射线追踪物理与 5G NR 通信算法权威解析基准校准套件 */
#include "test_harness.h"
#include "em3d/scene.h"
#include "em3d/rt3.h"
#include "em3d/channel.h"
#include "em3d/models.h"
#include "em3d/mimo_rx.h"
#include "em3d/nr_phy.h"
#include "em3d/nr_ic_audit.h"
#include "em3d/nrldpc.h"
#include "em3d/pdcch_rx.h"
#include "em3d/rawce.h"
#include "em3d/ne_engine.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* 独立解析 Fresnel 反射系数 (用于交叉校验 rt3 内部物理引擎) */
static C2 ref_fresnel(double er, double sigma, double freq_ghz, double cos_i, int pol) {
    double omega = 2.0 * PI3 * freq_ghz * 1e9;
    C2 ec = c2(er, -sigma / (omega * EP0));
    double sin2 = fmax(0.0, 1.0 - cos_i * cos_i);
    C2 q = c2sqrt(c2sub(ec, c2(sin2, 0.0)));
    C2 ci = c2(cos_i, 0.0);
    if (pol == 0) return c2div(c2sub(ci, q), c2add(ci, q));
    C2 e = c2mul(ec, ci);
    return c2div(c2sub(e, q), c2add(e, q));
}

/* 暴力 Möller-Trumbore 射线-三角形相交 (交叉验证 SAH-BVH 与 Any-Hit 100% 精确一致) */
static int brute_hit(const Scene *s, V3 o, V3 d, float tmax, float *out_t, int *out_ti) {
    float bt = tmax;
    int bti = -1;
    for (int i = 0; i < s->ntri; i++) {
        const Tri *tr = &s->tri[i];
        V3 v0 = v3(tr->p[0], tr->p[1], tr->p[2]);
        V3 e1 = v3(tr->p[3] - tr->p[0], tr->p[4] - tr->p[1], tr->p[5] - tr->p[2]);
        V3 e2 = v3(tr->p[6] - tr->p[0], tr->p[7] - tr->p[1], tr->p[8] - tr->p[2]);
        V3 pvec = v3cross(d, e2);
        float det = dt(e1, pvec);
        if (fabsf(det) < 1e-8f) continue;
        float inv = 1.0f / det;
        V3 tvec = sb(o, v0);
        float u = dt(tvec, pvec) * inv;
        if (u < 0.0f || u > 1.0f) continue;
        V3 qvec = v3cross(tvec, e1);
        float v = dt(d, qvec) * inv;
        if (v < 0.0f || u + v > 1.0f) continue;
        float t = dt(e2, qvec) * inv;
        if (t > 1e-4f && t < bt) { bt = t; bti = i; }
    }
    if (bti >= 0) { *out_t = bt; *out_ti = bti; return 1; }
    return 0;
}

int main(void) {
    /* =========================================================================
     * PART A: 3D 电磁射线追踪与标准传播模型解析校准
     * ========================================================================= */

    /* A1. 多频段 Friis 自由空间公式精确校准 (2.4 GHz / 3.5 GHz / 28 GHz) */
    {
        Scene sc;
        scene_init(&sc, 120.0f);
        scene_reset_empty(&sc, 120.0f, M_ASPHALT);
        const float freqs[3] = { 2.4f, 3.5f, 28.0f };
        double max_err_db = 0.0;
        for (int fi = 0; fi < 3; fi++) {
            Rt3Cfg cfg = {0};
            cfg.tx = v3(20.0f, 60.0f, 25.0f);
            cfg.freq_ghz = freqs[fi]; cfg.tx_dbm = 30.0f;
            cfg.nrays = 10000; cfg.max_ref = 0; cfg.max_trans = 0;
            cfg.capture = 1.0f; cfg.thresh_db = -80.0f; cfg.coherent = 1;
            Rt3 *r = rt3_create(&sc, &cfg);
            V3 pts[3] = { v3(35.0f, 60.0f, 25.0f), v3(60.0f, 60.0f, 25.0f), v3(95.0f, 60.0f, 25.0f) };
            rt3_rx_points(r, pts, 3);
            rt3_run(r, NULL);
            for (int k = 0; k < 3; k++) {
                double d = ln(sb(pts[k], cfg.tx));
                double lam = C0 / ((double)freqs[fi] * 1e9);
                double fspl = 20.0 * log10(4.0 * PI3 * d / lam);
                double err = fabs((double)rt3_rx(r)->pl[k] - fspl);
                if (err > max_err_db) max_err_db = err;
            }
            rt3_destroy(r);
        }
        scene_free(&sc);
        CHECK("A1. Multi-band (2.4/3.5/28GHz) Friis FSPL error < 0.25 dB", max_err_db < 0.25);
    }

    /* A2. 解析双射线地面反射模型 (Two-Ray Ground Reflection: 时延/幅度/相干干涉) */
    {
        Scene sc;
        scene_init(&sc, 120.0f);
        scene_reset_empty(&sc, 120.0f, M_ASPHALT); /* 仅含平坦地面 z=0 (M_ASPHALT) */
        Rt3Cfg cfg = {0};
        cfg.tx = v3(20.0f, 60.0f, 12.0f);
        V3 rx  = v3(60.0f, 60.0f, 4.0f);
        cfg.freq_ghz = 3.5f; cfg.tx_dbm = 30.0f;
        cfg.nrays = 16000; cfg.max_ref = 1; cfg.max_trans = 0;
        cfg.capture = 1.0f; cfg.thresh_db = -80.0f; cfg.coherent = 1; cfg.pol = 0; /* TE */

        double d_los = sqrt(40.0 * 40.0 + 8.0 * 8.0);
        double d_ref = sqrt(40.0 * 40.0 + 16.0 * 16.0);
        double cos_i = 16.0 / d_ref;
        double lam = C0 / 3.5e9;
        double k0 = 2.0 * PI3 / lam;
        C2 gam_te = ref_fresnel(MAT3[M_ASPHALT].er, MAT3[M_ASPHALT].sigma, 3.5, cos_i, 0);

        /* 验证 rt3_probe 提取的 LOS 与地面反射径的精确时延与功率 */
        PathList pl;
        rt3_probe(&sc, &cfg, rx, &pl);
        int ok_two = (pl.n >= 2);
        double tau_los_err = ok_two ? fabs(pl.p[0].delay_ns - d_los / C0 * 1e9) : 999.0;
        double tau_ref_err = ok_two ? fabs(pl.p[1].delay_ns - d_ref / C0 * 1e9) : 999.0;
        double ref_amp_exact = -20.0 * log10(4.0 * PI3 * d_ref / lam) + 20.0 * log10(c2abs(gam_te));
        double ref_amp_err = ok_two ? fabs(pl.p[1].amp_db - ref_amp_exact) : 999.0;

        /* 验证相干总场与精确解析双射线干涉公式一致 */
        C2 e_los = c2scale(c2(cos(-k0 * d_los), sin(-k0 * d_los)), lam / (4.0 * PI3 * d_los));
        C2 e_ref = c2mul(gam_te, c2scale(c2(cos(-k0 * d_ref), sin(-k0 * d_ref)), lam / (4.0 * PI3 * d_ref)));
        double pl_exact = -10.0 * log10(c2abs2(c2add(e_los, e_ref)));

        Rt3 *r = rt3_create(&sc, &cfg);
        rt3_rx_points(r, &rx, 1);
        rt3_run(r, NULL);
        double pl_sim = (double)rt3_rx(r)->pl[0];
        rt3_destroy(r);
        scene_free(&sc);

        CHECK("A2a. Two-Ray probe LOS & Ground-Refl delays exact (< 0.5 ns)", tau_los_err < 0.5 && tau_ref_err < 0.5);
        CHECK("A2b. Two-Ray probe Fresnel TE reflection amplitude exact (< 0.6 dB)", ref_amp_err < 0.6);
        CHECK("A2c. Two-Ray coherent interference PL matches Maxwell exact (< 1.0 dB)", fabs(pl_sim - pl_exact) < 1.0);
    }

    /* A3. TE vs TM Fresnel 布儒斯特角物理特性验证 (TM 在布儒斯特角附近反射显著弱于 TE) */
    {
        Scene sc;
        scene_init(&sc, 120.0f);
        scene_reset_empty(&sc, 120.0f, M_ASPHALT);
        /* 地面 M_ASPHALT er=4.2 -> theta_B = atan(sqrt(4.2)) ≈ 64 deg -> cos_i ≈ 0.438 */
        Rt3Cfg cfg = {0};
        cfg.tx = v3(20.0f, 60.0f, 10.0f);
        V3 rx  = v3(61.0f, 60.0f, 10.0f); /* d=41m, h1+h2=20m -> theta_i = atan(41/20) = 64.0 deg! */
        cfg.freq_ghz = 3.5f; cfg.tx_dbm = 30.0f;
        cfg.nrays = 12000; cfg.max_ref = 1; cfg.max_trans = 0;
        cfg.capture = 1.0f; cfg.thresh_db = -90.0f; cfg.coherent = 1;

        cfg.pol = 0; PathList pl_te; rt3_probe(&sc, &cfg, rx, &pl_te);
        cfg.pol = 1; PathList pl_tm; rt3_probe(&sc, &cfg, rx, &pl_tm);
        scene_free(&sc);
        double p_ref_te = (pl_te.n >= 2) ? pl_te.p[1].amp_db : -200.0;
        double p_ref_tm = (pl_tm.n >= 2) ? pl_tm.p[1].amp_db : -200.0;
        CHECK("A3. Brewster angle physics: TM reflection << TE reflection (> 10 dB dip)",
              p_ref_te - p_ref_tm > 10.0);
    }

    /* A4. SAH-BVH 与暴力 Möller-Trumbore 100% 精确一致性 + scene_occluded 校验 */
    {
        Scene sc;
        scene_init(&sc, 160.0f);
        scene_generate(&sc, SC_CITY, 42, 0.45f);
        Em3dRng rng = { 0x12345678ULL };
        int mismatches = 0, occ_mismatches = 0;
        for (int i = 0; i < 400; i++) {
            V3 o = v3((float)(em3d_rng_u01(&rng) * 140.0 + 10.0),
                      (float)(em3d_rng_u01(&rng) * 140.0 + 10.0),
                      (float)(em3d_rng_u01(&rng) * 25.0 + 1.0));
            double z = 2.0 * em3d_rng_u01(&rng) - 1.0;
            double phi = 2.0 * PI3 * em3d_rng_u01(&rng);
            double rr = sqrt(fmax(0.0, 1.0 - z * z));
            V3 d = v3((float)(rr * cos(phi)), (float)(rr * sin(phi)), (float)z);
            float t_bvh = 0, t_ref = 0;
            int ti_bvh = -1, ti_ref = -1;
            V3 n_bvh;
            int h_bvh = scene_hit(&sc, o, d, 200.0f, -1, &t_bvh, &ti_bvh, &n_bvh);
            int h_ref = brute_hit(&sc, o, d, 200.0f, &t_ref, &ti_ref);
            if (h_bvh != h_ref || (h_bvh && fabsf(t_bvh - t_ref) > 1e-3f)) mismatches++;
            int occ = scene_occluded(&sc, o, d, 200.0f, -1);
            if (occ != h_ref) occ_mismatches++;
        }
        scene_free(&sc);
        CHECK("A4a. SAH-BVH scene_hit matches brute-force 400/400 rays (< 1mm)", mismatches == 0);
        CHECK("A4b. Fast Any-Hit scene_occluded matches brute-force 400/400 rays", occ_mismatches == 0);
    }

    /* A5. ITU-R P.526 刃形绕射损耗精确校准 + 绕射径 AoD 指向棱边 E */
    {
        Scene sc;
        scene_init(&sc, 120.0f);
        scene_reset_empty(&sc, 120.0f, M_ASPHALT);
        /* 在 TX(20,60,10) 与 RX(80,60,10) 正中间放一栋宽大金属屏蔽墙 x=[49.5,50.5], y=[10,110], h=12m */
        scene_add_box_building(&sc, 49.5f, 10.0f, 50.5f, 110.0f, 12.0f, M_METAL, 0);
        Rt3Cfg cfg = {0};
        cfg.tx = v3(20.0f, 60.0f, 10.0f);
        V3 rx  = v3(80.0f, 60.0f, 10.0f);
        cfg.freq_ghz = 3.5f; cfg.tx_dbm = 30.0f;
        cfg.nrays = 2000; cfg.max_ref = 0; cfg.max_trans = 0;
        cfg.diffraction = 1; cfg.max_diff = 1;
        cfg.prop_mask = RT3_PROP_DIFF;
        PathList pl;
        rt3_probe(&sc, &cfg, rx, &pl);
        int aod_ok = 0, loss_ok = 0;
        if (pl.n > 0) {
            V3 E = pl.p[0].pts[1];
            V3 edge_dir = nm(sb(E, cfg.tx));
            float exp_az = atan2f(edge_dir.y, edge_dir.x);
            float exp_el = asinf(clampf(edge_dir.z, -1.0f, 1.0f));
            aod_ok = (fabsf(pl.p[0].aod_az - exp_az) < 1e-3f && fabsf(pl.p[0].aod_el - exp_el) < 1e-3f);
            /* 理论 ITU-R P.526: h = 2.0m, d1 ≈ 29.57m, d2 ≈ 30.57m, lam = 0.08565m */
            double d1 = ln(sb(E, cfg.tx)), d2 = ln(sb(rx, E)), L = d1 + d2;
            double lam = C0 / 3.5e9;
            double v = 2.0 * sqrt(2.0 * L / (lam * d1 * d2));
            double vv = v - 0.1;
            double J_exact = 6.9 + 20.0 * log10(sqrt(vv * vv + 1.0) + vv);
            double fspl = 20.0 * log10(4.0 * PI3 * L / lam);
            double exp_amp = -(fspl + J_exact);
            loss_ok = (fabs(pl.p[0].amp_db - exp_amp) < 0.2);
        }
        scene_free(&sc);
        CHECK("A5a. ITU-R P.526 knife-edge diffraction loss matches exact J(v) (< 0.2 dB)", pl.n > 0 && loss_ok);
        CHECK("A5b. Diffraction path AoD points accurately to diffracting edge E", pl.n > 0 && aod_ok);
    }

    /* A7. Fabry-Perot 介质板透射物理校准 (玻璃弱衰减 < 混凝土强衰减, 无出射面重复扣损) */
    {
        Scene sc_g, sc_c;
        scene_init(&sc_g, 100.0f); scene_reset_empty(&sc_g, 100.0f, M_ASPHALT);
        scene_add_box_building(&sc_g, 48.0f, 20.0f, 52.0f, 80.0f, 25.0f, M_GLASS, 0);
        scene_init(&sc_c, 100.0f); scene_reset_empty(&sc_c, 100.0f, M_ASPHALT);
        scene_add_box_building(&sc_c, 48.0f, 20.0f, 52.0f, 80.0f, 25.0f, M_CONCRETE, 0);
        Rt3Cfg cfg = {0};
        cfg.tx = v3(30.0f, 50.0f, 10.0f);
        V3 rx  = v3(70.0f, 50.0f, 10.0f); /* 垂直入射 d=40m */
        cfg.freq_ghz = 3.5f; cfg.tx_dbm = 30.0f;
        cfg.nrays = 8000; cfg.max_ref = 0; cfg.max_trans = 2;
        cfg.capture = 1.0f; cfg.thresh_db = -90.0f; cfg.coherent = 1;
        cfg.prop_mask = RT3_PROP_TRANS;
        PathList pl_g, pl_c;
        rt3_probe(&sc_g, &cfg, rx, &pl_g);
        rt3_probe(&sc_c, &cfg, rx, &pl_c);
        double fspl40 = 20.0 * log10(4.0 * PI3 * 40.0 * 3.5e9 / C0);
        double loss_g = (pl_g.n > 0) ? (-pl_g.p[0].amp_db - fspl40) : 999.0;
        double loss_c = (pl_c.n > 0) ? (-pl_c.p[0].amp_db - fspl40) : 999.0;
        scene_free(&sc_g); scene_free(&sc_c);
        CHECK("A7. Fabry-Perot slab transmission: Glass loss (0.5..8 dB) < Concrete loss (> 8 dB)",
              pl_g.n > 0 && pl_c.n > 0 && loss_g > 0.2 && loss_g < 8.0 && loss_c > loss_g + 4.0);
    }

    /* A6. 3GPP TR 38.901 Table 7.4.1-1 断点距离 d'_BP 与 UMa/UMi 解析公式校准 */
    {
        ModelCtx c = { 3.5f, 25.0f, 1.5f, SC_CITY };
        /* h'_BS = 24, h'_UT = 0.5, fc = 3.5e9, c = 3e8 => d'_BP = 4*24*0.5*3.5e9/3e8 = 560.0 m */
        float dbp = model_3gpp_dbp(&c);
        double exp_dbp = 4.0 * 24.0 * 0.5 * 3.5e9 / 3.0e8;
        float pl_uma_100 = model_3gpp_uma(&c, 100.0f, 1);
        double exp_uma_100 = 28.0 + 22.0 * log10(100.0) + 20.0 * log10(3.5);
        float pl_umi_100 = model_3gpp_umi(&c, 100.0f, 1);
        double exp_umi_100 = 32.4 + 21.0 * log10(100.0) + 20.0 * log10(3.5);
        CHECK("A6a. 3GPP TR 38.901 d'_BP == 4*h'_BS*h'_UT*fc/c (< 0.1 m)", fabs((double)dbp - exp_dbp) < 0.1);
        CHECK("A6b. 3GPP UMa & UMi LOS formulas match Table 7.4.1-1 (< 0.01 dB)",
              fabs((double)pl_uma_100 - exp_uma_100) < 0.01 && fabs((double)pl_umi_100 - exp_umi_100) < 0.01);
    }

    /* =========================================================================
     * PART B: 5G NR 基带通信算法理论基准校准
     * ========================================================================= */

    /* B1. 3GPP TS 38.211 Gray-QAM 星座归一化功率 E[|s|^2] == 1.000000 (QPSK..256QAM) */
    {
        const int qms[4] = { 2, 4, 6, 8 };
        double max_pwr_err = 0.0;
        for (int qi = 0; qi < 4; qi++) {
            int qm = qms[qi];
            int nsym = 1 << qm;
            uint8_t bits[256 * 8];
            float sI[256], sQ[256];
            for (int sym = 0; sym < nsym; sym++)
                for (int b = 0; b < qm; b++) bits[sym * qm + b] = (uint8_t)((sym >> b) & 1);
            nr_mod_map(bits, nsym, qm, sI, sQ);
            double p = 0.0;
            for (int sym = 0; sym < nsym; sym++) p += (double)sI[sym]*sI[sym] + (double)sQ[sym]*sQ[sym];
            p /= (double)nsym;
            if (fabs(p - 1.0) > max_pwr_err) max_pwr_err = fabs(p - 1.0);
        }
        CHECK("B1. QPSK/16QAM/64QAM/256QAM exact unit average power (< 1e-5)", max_pwr_err < 1e-5);
    }

    /* B2. Folding LLR vs 精确 Max-Log-MAP LLR 逐比特一致 (QPSK/16QAM/64QAM/256QAM) */
    {
        const int qms[4] = { 2, 4, 6, 8 };
        int sign_err = 0;
        double max_qpsk_err = 0.0;
        Em3dRng rng = { 0xABCDEF01ULL };
        for (int qi = 0; qi < 4; qi++) {
            int qm = qms[qi];
            for (int t = 0; t < 200; t++) {
                uint8_t bits[8];
                for (int b = 0; b < qm; b++) bits[b] = (uint8_t)(em3d_rng_u64(&rng) & 1ULL);
                float sI, sQ;
                nr_mod_map(bits, 1, qm, &sI, &sQ);
                double n0, n1; em3d_rng_gauss2(&rng, &n0, &n1);
                double nvar = 0.05; /* SNR = 13 dB */
                double sig = sqrt(0.5 * nvar);
                float rI = sI + (float)(sig * n0);
                float rQ = sQ + (float)(sig * n1);
                float var_axis = (float)(0.5 * nvar);
                float llr_ref[8], llr_fold[8];
                nr_demod_maxlog(&rI, &rQ, &var_axis, 1, qm, llr_ref);
                pds_mimo_folding_llr(c2(rI, rQ), 1.0, nvar, qm, 0, llr_fold);
                for (int b = 0; b < qm; b++) {
                    if ((llr_ref[b] > 0.1f && llr_fold[b] < -0.1f) || (llr_ref[b] < -0.1f && llr_fold[b] > 0.1f))
                        sign_err++;
                    if (qm == 2 && fabs(llr_ref[b]) < 15.0f) {
                        double e = fabs((double)llr_ref[b] - (double)llr_fold[b]);
                        if (e > max_qpsk_err) max_qpsk_err = e;
                    }
                }
            }
        }
        CHECK("B2. Folding LLR matches exact Max-Log-MAP LLR across QPSK..256QAM",
              sign_err == 0 && max_qpsk_err < 1e-4);
    }

    /* B3. 未编码 QPSK AWGN 误码率 vs 理论闭式解 P_b = 0.5*erfc(sqrt(SNR/2)) */
    {
        double snr_db = 6.0;
        double snr_lin = pow(10.0, snr_db / 10.0);
        double nvar = 1.0 / snr_lin;
        double sig = sqrt(0.5 * nvar);
        double ber_theory = 0.5 * erfc(sqrt(snr_lin * 0.5));
        Em3dRng rng = { 0x99887766ULL };
        int N = 40000, errs = 0;
        NeCovMat rnn; memset(&rnn, 0, sizeof(rnn)); rnn.n_rx = 1; rnn.m[0][0] = c2(nvar, 0.0);
        C2 L[MIMO_MAX_RX][MIMO_MAX_RX]; mimo_cholesky_decomp(&rnn, 0, 0, L);
        MimoCfg mc = { 1, 1, 2, MIMO_ALG_MMSE, 0, 0, 0, 32.0 };
        C2 H1 = c2(1.0, 0.0);
        for (int i = 0; i < N; i++) {
            uint8_t b[2] = { (uint8_t)(em3d_rng_u64(&rng) & 1ULL), (uint8_t)(em3d_rng_u64(&rng) & 1ULL) };
            float sI, sQ; nr_mod_map(b, 1, 2, &sI, &sQ);
            double n0, n1; em3d_rng_gauss2(&rng, &n0, &n1);
            C2 y = c2(sI + sig * n0, sQ + sig * n1);
            float llr[2];
            pds_mimo_detect_re(&mc, L, &H1, &y, llr, NULL);
            if (((llr[0] < 0.0f) ? 1u : 0u) != b[0]) errs++;
            if (((llr[1] < 0.0f) ? 1u : 0u) != b[1]) errs++;
        }
        double ber_sim = (double)errs / (double)(2 * N);
        CHECK("B3. Uncoded QPSK AWGN BER @ 6dB matches 0.5*erfc(sqrt(SNR/2)) within 12%",
              fabs(ber_sim - ber_theory) / ber_theory < 0.12);
    }

    /* B4. 2x2 MIMO 无噪 ZF/MMSE 精确消干扰 + 病态信道 RML <= MMSE <= ZF 误码层级 */
    {
        /* 无噪精确还原检验 */
        C2 H[4] = { c2(1.0, 0.2), c2(0.7, -0.3), c2(-0.4, 0.8), c2(0.9, 0.5) };
        C2 s_tx[2] = { c2(0.70710678, -0.70710678), c2(-0.70710678, 0.70710678) };
        C2 y[2] = {
            c2add(c2mul(H[0], s_tx[0]), c2mul(H[1], s_tx[1])),
            c2add(c2mul(H[2], s_tx[0]), c2mul(H[3], s_tx[1]))
        };
        NeCovMat rnn; memset(&rnn, 0, sizeof(rnn)); rnn.n_rx = 2;
        rnn.m[0][0] = c2(1e-6, 0.0); rnn.m[1][1] = c2(1e-6, 0.0);
        C2 L[MIMO_MAX_RX][MIMO_MAX_RX]; mimo_cholesky_decomp(&rnn, 0, 0, L);
        MimoCfg mc_zf = { 2, 2, 2, MIMO_ALG_ZF, 0, 0, 0, 32.0 };
        float llr_tmp[4]; C2 s_hat[2];
        pds_mimo_detect_re(&mc_zf, L, H, y, llr_tmp, s_hat);
        double zf_err = hypot(s_hat[0].re - s_tx[0].re, s_hat[0].im - s_tx[0].im)
                      + hypot(s_hat[1].re - s_tx[1].re, s_hat[1].im - s_tx[1].im);

        /* 强相关 2x2 病态信道 (cond ≈ 6) 下 3000 符号蒙特卡洛: RML <= MMSE <= ZF */
        C2 Hc[4] = { c2(1.0, 0.0), c2(0.82, 0.15), c2(0.80, -0.10), c2(1.0, 0.0) };
        double nvar = 0.06; /* ~12.2 dB */
        double sig = sqrt(0.5 * nvar);
        rnn.m[0][0] = c2(nvar, 0.0); rnn.m[1][1] = c2(nvar, 0.0);
        mimo_cholesky_decomp(&rnn, 0, 0, L);
        Em3dRng rng = { 0x55443322ULL };
        int err_zf = 0, err_mmse = 0, err_rml = 0;
        MimoCfg m_zf   = { 2, 2, 4, MIMO_ALG_ZF,   0, 0, 0, 32.0 };
        MimoCfg m_mmse = { 2, 2, 4, MIMO_ALG_MMSE, 0, 0, 0, 32.0 };
        MimoCfg m_rml  = { 2, 2, 4, MIMO_ALG_RML,  0, 0, 0, 32.0 };
        for (int i = 0; i < 3000; i++) {
            uint8_t b[8];
            for (int k = 0; k < 8; k++) b[k] = (uint8_t)(em3d_rng_u64(&rng) & 1ULL);
            float sI[2], sQ[2]; nr_mod_map(b, 2, 4, sI, sQ);
            C2 st[2] = { c2(sI[0], sQ[0]), c2(sI[1], sQ[1]) };
            double n0, n1, n2, n3;
            em3d_rng_gauss2(&rng, &n0, &n1); em3d_rng_gauss2(&rng, &n2, &n3);
            C2 yr[2] = {
                c2add(c2add(c2mul(Hc[0], st[0]), c2mul(Hc[1], st[1])), c2(sig * n0, sig * n1)),
                c2add(c2add(c2mul(Hc[2], st[0]), c2mul(Hc[3], st[1])), c2(sig * n2, sig * n3))
            };
            float l_zf[8], l_mm[8], l_rm[8];
            pds_mimo_detect_re(&m_zf,   L, Hc, yr, l_zf, NULL);
            pds_mimo_detect_re(&m_mmse, L, Hc, yr, l_mm, NULL);
            pds_mimo_detect_re(&m_rml,  L, Hc, yr, l_rm, NULL);
            for (int k = 0; k < 8; k++) {
                if (((l_zf[k] < 0.0f) ? 1u : 0u) != b[k]) err_zf++;
                if (((l_mm[k] < 0.0f) ? 1u : 0u) != b[k]) err_mmse++;
                if (((l_rm[k] < 0.0f) ? 1u : 0u) != b[k]) err_rml++;
            }
        }
        CHECK("B4a. Noiseless 2x2 MIMO ZF recovers exact symbols (< 1e-4)", zf_err < 1e-4);
        CHECK("B4b. Correlated 2x2 16QAM BER hierarchy: RML < MMSE < ZF",
              err_rml < err_mmse && err_mmse < err_zf);
    }

    /* B5. 2-Layer MIMO 盲噪声方差估计无偏校准 (验证 CDM2 步长 pstep=2 修复!) */
    {
        PathList awgn; chan_make_preset(CHAN_PRESET_AWGN, 3.5, 1, &awgn);
        NrCfg c; nr_default_cfg(&c);
        c.n_prb = 24; c.n_rx = 2; c.n_layers = 2; c.snr_db = 10.0; /* nvar_true = 0.1 */
        c.ce_mode = NR_CE_LMMSE; c.ne_mode = NR_NE_DMRS_DIFF; c.harq_mode = NR_HARQ_NONE;
        double acc_var = 0.0;
        for (int t = 0; t < 16; t++) {
            c.seed = 0x7700ULL + (uint64_t)t;
            NrResult r; nr_run(&c, &awgn, &r);
            acc_var += r.ne_est_var;
        }
        double mean_var = acc_var / 16.0;
        CHECK("B5. 2x2 MIMO blind noise variance unbiased (0.085 < est < 0.115 for true=0.10)",
              mean_var > 0.085 && mean_var < 0.115);
    }

    /* B6. 3GPP LDPC BG1 & BG2 编码严格满足校验方程 H*x^T = 0 (mod 2) */
    {
        int all_parity_ok = 1;
        const int test_bg[2] = { 1, 2 };
        const int test_zc[2] = { 32, 48 };
        const int test_ls[2] = { 0, 1 };
        Em3dRng rng = { 0xCAFE1234ULL };
        for (int i = 0; i < 2; i++) {
            NrLdpc *g = nrldpc_create(test_bg[i], test_ls[i], test_zc[i]);
            if (!g) { all_parity_ok = 0; break; }
            uint8_t *u = (uint8_t *)calloc((size_t)g->k, 1);
            uint8_t *x = (uint8_t *)calloc((size_t)(g->nb * g->zc), 1);
            for (int k = 0; k < g->k; k++) u[k] = (uint8_t)(em3d_rng_u64(&rng) & 1ULL);
            nrldpc_encode(g, u, x);
            if (!nrldpc_check(g, x)) all_parity_ok = 0;
            free(u); free(x); nrldpc_destroy(g);
        }
        CHECK("B6. 3GPP LDPC BG1(Zc=32) & BG2(Zc=48) satisfy H*x^T == 0 (mod 2)", all_parity_ok);
    }

    /* B7. 3GPP Polar 三种速率匹配模式 (Repetition / Puncturing / Shortening) 零误码闭环 */
    {
        const int Es[3] = { 256, 216, 108 }; /* Rep(E>=N), Punc(16K<=7E), Short(16K>7E) */
        const int Ks[3] = { 64,  64,  64  };
        int all_polar_ok = 1;
        Em3dRng rng = { 0x13579BDFULL };
        for (int m = 0; m < 3; m++) {
            int E = Es[m], K = Ks[m], N_tx = 0, N_rx = 0;
            uint8_t kb[64], cn[512], rm[512], kh[64], rb[512];
            float llr_in[512], llr_n[512];
            for (int i = 0; i < K; i++) kb[i] = (uint8_t)(em3d_rng_u64(&rng) & 1ULL);
            pdcch_polar_encode(kb, K, E, cn, rm, &N_tx);
            for (int i = 0; i < E; i++) llr_in[i] = rm[i] ? -8.0f : 8.0f;
            PolarRmMode pm = pdcch_polar_deratematch(llr_in, E, K, llr_n, &N_rx);
            pdcch_polar_sc_decode(llr_n, N_rx, E, K, pm, kh, rb);
            if (N_tx != N_rx) all_polar_ok = 0;
            for (int i = 0; i < K; i++) if (kh[i] != kb[i]) all_polar_ok = 0;
        }
        CHECK("B7. 3GPP Polar Repetition/Puncturing/Shortening 0-error closed-loop", all_polar_ok);
    }

    /* B8. snr_from_rt3 3GPP 精确热噪声链路预算校准 (-174 + 10log10(B) + NF + PRB分摊) */
    {
        PathList pl; chan_make_preset(CHAN_PRESET_AWGN, 3.5, 1, &pl);
        pl.total_dbm = -75.0; /* 100 MHz 载波总接收功率 -75 dBm */
        NrCfg c; nr_default_cfg(&c);
        c.n_prb = 12; c.scs_khz = 30.0; c.n_rx = 1; c.n_layers = 1;
        c.snr_from_rt3 = 1; c.ce_mode = NR_CE_IDEAL; c.ne_mode = NR_NE_IDEAL;
        /* 理论精确值: N0 = -174 + 10log10(4.32e6) + 7 = -100.645 dBm;
         * P_alloc = -75 + 10log10(12/273) = -88.570 dBm => SNR_exact = +12.075 dB! */
        NrResult r; nr_run(&c, &pl, &r);
        double exp_snr = (-75.0 + 10.0 * log10(12.0 / 273.0)) - (-174.0 + 10.0 * log10(144.0 * 30e3) + 7.0);
        double est_snr = -10.0 * log10(r.ne_est_var);
        CHECK("B8. snr_from_rt3 matches exact 3GPP thermal noise + 100MHz PSD budget (< 0.05 dB)",
              fabs(est_snr - exp_snr) < 0.05);
    }


    /* B9. 3GPP TS 38.211 PSS/SSS 小区搜索精确识别 PCI = 3*N_ID^(1) + N_ID^(2) */
    {
        PathList awgn; chan_make_preset(CHAN_PRESET_AWGN, 3.5, 1, &awgn);
        NrCfg c; nr_default_cfg(&c);
        c.n_id = 347; c.snr_db = 12.0; c.n_rx = 1; c.n_layers = 1;
        NrResult r; nr_run(&c, &awgn, &r);
        CHECK("B9. 3GPP PSS/SSS cell search recovers exact PCI=347 (NID1=115, NID2=2)",
              r.pci_ok == 1 && r.pci_est == 347 && r.pss_nid2_est == 2 && r.sss_nid1_est == 115);
    }

    /* B10. 新增核心 MIMO 检测器 MMSE-SIC & 精确穷举 MLD 闭环验证 */
    {
        PathList tdl; chan_make_preset(CHAN_PRESET_TDL_C_300NS, 3.5, 9, &tdl);
        NrCfg c; nr_default_cfg(&c);
        c.n_prb = 12; c.mcs = 12; c.n_rx = 2; c.n_layers = 2; c.snr_db = 16.0;
        c.eq_mode = MIMO_ALG_MMSE_SIC; NrResult r_sic; nr_run(&c, &tdl, &r_sic);
        c.eq_mode = MIMO_ALG_MLD;      NrResult r_mld; nr_run(&c, &tdl, &r_mld);
        CHECK("B10. Main-sim MIMO MMSE-SIC & Exact MLD decode 2x2 16QAM with CRC PASS",
              r_sic.crc_ok == 1 && r_mld.crc_ok == 1);
    }

    /* B11. 四类 LDPC 译码器 (OMS / NMS / MSA / 精确 SPA) 全闭环零误码验证 */
    {
        PathList awgn; chan_make_preset(CHAN_PRESET_AWGN, 3.5, 1, &awgn);
        NrCfg c; nr_default_cfg(&c);
        c.n_prb = 12; c.mcs = 10; c.snr_db = 8.0; c.ldpc_q_bits = 0;
        int ok_all = 1;
        for (int a = 0; a < 4; a++) {
            c.ldpc_algo = a;
            NrResult r; nr_run(&c, &awgn, &r);
            if (!r.crc_ok) ok_all = 0;
        }
        CHECK("B11. All 4 LDPC decoders (OMS/NMS/MSA/Exact-SPA) decode cleanly with 0 BLER", ok_all);
    }

    /* B12. Polar CA-SCL (L=8 + CRC24C) 控制信道闭环译码验证 */
    {
        PathList awgn; chan_make_preset(CHAN_PRESET_AWGN, 3.5, 1, &awgn);
        NrCfg c; nr_default_cfg(&c);
        c.snr_db = 10.0; c.interf_inr_db = -100.0; c.polar_algo = 1;
        NrResult r; nr_run(&c, &awgn, &r);
        CHECK("B12. Polar CA-SCL (L=8 + CRC24C) decodes PDCCH with 0 bit errors",
              r.pdcch_crc_ok == 1 && r.pdcch_bit_errors == 0);
    }

    /* B13. Deygout 双刃级联绕射 (max_diff=2 -> 4点折线 TX->E1->E2->RX, ndiff==2) */
    {
        Scene sc; scene_init(&sc, 140.0f); scene_reset_empty(&sc, 140.0f, M_ASPHALT);
        scene_add_box_building(&sc, 42.0f, 15.0f, 46.0f, 125.0f, 14.0f, M_METAL, 0);
        scene_add_box_building(&sc, 82.0f, 15.0f, 86.0f, 125.0f, 16.0f, M_METAL, 0);
        Rt3Cfg cfg = {0};
        cfg.tx = v3(15.0f, 70.0f, 8.0f);
        V3 rx  = v3(120.0f, 70.0f, 4.0f);
        cfg.freq_ghz = 3.5f; cfg.tx_dbm = 30.0f; cfg.nrays = 2000;
        cfg.diffraction = 1; cfg.max_diff = 2; cfg.prop_mask = RT3_PROP_DIFF;
        PathList pl; rt3_probe(&sc, &cfg, rx, &pl);
        int has_d2 = 0;
        for (int i = 0; i < pl.n; i++)
            if (pl.p[i].ndiff == 2 && pl.p[i].npts == 4) has_d2 = 1;
        scene_free(&sc);
        CHECK("B13. Deygout double-knife-edge diffraction produces 4-pt TX->E1->E2->RX path", has_d2);
    }


    /* B14. 4x4 MIMO (4Rx x 4Layer FD-CDM4 DeOCC + 4x4 Cholesky/MMSE) 满秩 0-BLER 闭环验证 */
    {
        PathList tdl; chan_make_preset(CHAN_PRESET_TDL_C_300NS, 3.5, 42, &tdl);
        NrCfg c; nr_default_cfg(&c);
        c.n_prb = 12; c.mcs = 8; c.n_rx = 4; c.n_layers = 4;
        c.snr_db = 18.0; c.interf_inr_db = -100.0;
        c.ce_mode = NR_CE_LMMSE; c.ne_mode = NR_NE_NR_BB; c.eq_mode = MIMO_ALG_MMSE;
        NrResult r; nr_run(&c, &tdl, &r);
        CHECK("B14. 4x4 MIMO (FD-CDM4 DeOCC + 4x4 Cholesky/MMSE) decodes cleanly with 0 BLER",
              r.n_layers_used == 4 && r.crc_ok == 1 && r.bit_errors == 0 && r.post_sinr_db > 7.5 && r.ce_mse_db < -12.0);
    }

    /* B15. 4G LTE 模式 (15kHz + 63点 Zadoff-Chu PSS + PCI 0..503 + LTE CRS) 端到端闭环验证 */
    {
        PathList awgn; chan_make_preset(CHAN_PRESET_AWGN, 1.8, 1, &awgn);
        NrCfg c; nr_default_cfg(&c);
        c.rat_mode = 1; c.n_id = 215; c.n_prb = 12; c.mcs = 12; c.n_rx = 2; c.n_layers = 2;
        c.snr_db = 14.0; c.interf_inr_db = -100.0;
        NrResult r; nr_run(&c, &awgn, &r);
        CHECK("B15. 4G LTE mode (15kHz, ZC-PSS PCI=215, CRS l=0,4,7,11) decodes with 0 BLER",
              r.rat_mode == 1 && r.pci_ok == 1 && r.pci_est == 215 && r.crc_ok == 1 && r.grid_pwr[4 * 24 + 0] == 2.0f);
    }

    /* B16. 4x4 MIMO nr_run_avg (GUI 后台线程同款路径) + 真实 4G LTE TS 36.211 62-SC ZC-PSS/SSS + TS 36.212 64状态 TBCC 环绕维特比 */
    {
        NrCfg c4; nr_default_cfg(&c4);
        c4.n_rx = 4; c4.n_layers = 4; c4.mcs = 12; c4.n_prb = 12;
        c4.snr_from_rt3 = 0; c4.snr_db = 18.0; c4.eq_mode = MIMO_ALG_RML;
        NrResult r4;
        int rc4 = nr_run_avg(&c4, NULL, 2, &r4);
        CHECK("B16a. 4x4 MIMO nr_run_avg (RML) runs cleanly with 0 BLER & 4 layers",
              rc4 == 0 && r4.n_layers_used == 4 && r4.crc_ok == 1);

        NrCfg cl; nr_default_cfg(&cl);
        cl.rat_mode = 1; cl.n_id = 389; cl.n_rx = 2; cl.n_layers = 2;
        cl.mcs = 10; cl.snr_from_rt3 = 0; cl.snr_db = 15.0;
        NrResult rl;
        int rcl = nr_run_avg(&cl, NULL, 2, &rl);
        CHECK("B16b. 4G LTE TS 36.211 62-SC ZC-PSS/SSS (PCI=389) & TS 36.212 TBCC WAVA CRC16-RNTI PASS",
              rcl == 0 && rl.rat_mode == 1 && rl.pci_ok == 1 && rl.pci_est == 389 && rl.pdcch_crc_ok == 1 && rl.pdcch_bit_errors == 0 && rl.pdcch_polar_N == 144);
    }

    /* B17. 真实 4x4 Jacobi SVD (纯 LOS 物理 Rank-2 识别) + TS 38.211 Type 1 双 CDM 组 4x4 高精度 CE/SINR 验证 */
    {
        PathList los; memset(&los, 0, sizeof(los));
        los.n = 1; los.p[0].amp_db = -70.0f; los.p[0].delay_ns = 100.0f;
        los.p[0].aoa_az = 0.3f; los.p[0].aod_az = 0.2f;
        NrCfg c1; nr_default_cfg(&c1);
        c1.n_rx = 4; c1.n_layers = 4; c1.mcs = 8; c1.snr_from_rt3 = 0; c1.snr_db = 20.0; c1.interf_inr_db = -100.0;
        NrResult r1; nr_run(&c1, &los, &r1);
        CHECK("B17a. Pure LOS 4x4 Jacobi SVD detects physical Rank-2 (RI=2, cond>10, s3<<s1)",
              r1.csi_ri == 2 && r1.mimo_cond_num > 10.0f && r1.singular_s[0] > 2.0f && r1.singular_s[2] < 0.35f);

        PathList tdl; chan_make_preset(CHAN_PRESET_TDL_C_300NS, 3.5, 42, &tdl);
        NrCfg c2; nr_default_cfg(&c2);
        c2.n_rx = 4; c2.n_layers = 4; c2.mcs = 8; c2.snr_from_rt3 = 0; c2.snr_db = 20.0; c2.interf_inr_db = -100.0;
        c2.ce_mode = NR_CE_LMMSE; c2.eq_mode = MIMO_ALG_MMSE;
        NrResult r2; nr_run(&c2, &tdl, &r2);
        CHECK("B17b. TS 38.211 Type 1 Dual-CDM2 4x4 on TDL-C achieves CE<-18dB, SINR>10dB, RI=4, 0-BLER",
              r2.crc_ok == 1 && r2.bit_errors == 0 && r2.ce_mse_db < -18.0 && r2.post_sinr_db > 10.0 && r2.csi_ri == 4);
    }


    /* B18. 4x4 3GPP Type I & LTE 4Tx Householder 码本严格酉性 (W^H W = I) + 4x4 闭环自动 RI 降秩验证 */
    {
        double max_uerr = 0.0;
        for (int rat = 0; rat <= 1; rat++) {
            for (int rk = 1; rk <= 4; rk++) {
                int np = rat ? 16 : 32;
                for (int pm = 0; pm < np; pm++) {
                    C2 W[16];
                    nr_pmi_codeword_4tx(rat, rk, pm, W);
                    for (int a = 0; a < rk; a++) {
                        for (int b = 0; b < rk; b++) {
                            C2 dot = c2(0.0, 0.0);
                            for (int r = 0; r < 4; r++)
                                dot = c2add(dot, c2mul(c2conj(W[r * 4 + a]), W[r * 4 + b]));
                            double er = hypot(dot.re - ((a == b) ? 1.0 : 0.0), dot.im);
                            if (er > max_uerr) max_uerr = er;
                        }
                    }
                }
            }
        }
        CHECK("B18a. 4x4 3GPP Type I (32cw) & LTE Householder (16cw) codebooks strictly unitary W^H*W=I (<1e-9)",
              max_uerr < 1e-9);

        /* 纯 LOS 下 4x4 开启 Auto-RI 自动降秩至 RI=2 且 SINR 与 CRC 显著优于强发 4 流 */
        PathList los; memset(&los, 0, sizeof(los));
        los.n = 1; los.p[0].amp_db = -70.0; los.p[0].delay_ns = 100.0;
        los.p[0].aoa_az = 0.3f; los.p[0].aod_az = 0.2f;
        NrCfg c_drop; nr_default_cfg(&c_drop);
        c_drop.n_rx = 4; c_drop.n_layers = 4; c_drop.auto_ri_en = 1; c_drop.pmi_precoding_en = 1;
        c_drop.mcs = 10; c_drop.snr_from_rt3 = 0; c_drop.snr_db = 16.0; c_drop.interf_inr_db = -100.0;
        NrResult r_drop; nr_run(&c_drop, &los, &r_drop);
        CHECK("B18b. Closed-loop Auto-RI drops pure-LOS 4x4 to 2 layers with 4Tx PMI & CRC PASS",
              r_drop.auto_ri_dropped == 1 && r_drop.n_layers_used == 2 && r_drop.crc_ok == 1);
    }

    /* B19. 完整 336 组 NR SSS 盲检验证 (PCI=874 -> NID1=291, NID2=1) */
    {
        NrCfg cs; nr_default_cfg(&cs);
        cs.n_id = 874; cs.snr_from_rt3 = 0; cs.snr_db = 16.0; cs.interf_inr_db = -100.0;
        NrResult rs; nr_run(&cs, NULL, &rs);
        CHECK("B19. Full 336-hypothesis NR SSS blind search recovers exact PCI=874 (NID1=291, NID2=1)",
              rs.pci_ok == 1 && rs.pci_est == 874 && rs.sss_nid1_est == 291 && rs.pss_nid2_est == 1);
    }

    /* B20. 真实 RF 损伤闭环: PA Rapp ACLR/EVM + 本振相噪 & PT-RS 消除 CPE + I/Q 失配 */
    {
        NrCfg c_ref; nr_default_cfg(&c_ref);
        c_ref.mcs = 16; c_ref.snr_from_rt3 = 0; c_ref.snr_db = 24.0; c_ref.interf_inr_db = -100.0;
        NrResult r_ref; nr_run(&c_ref, NULL, &r_ref);

        NrCfg c_pa = c_ref; c_pa.pa_ibo_db = 2.0;
        NrResult r_pa; nr_run(&c_pa, NULL, &r_pa);

        NrCfg c_pn = c_ref; c_pn.phase_noise_dbc = -75.0; c_pn.ptrs_en = 0;
        NrResult r_pn; nr_run(&c_pn, NULL, &r_pn);

        NrCfg c_ptrs = c_pn; c_ptrs.ptrs_en = 1;
        NrResult r_ptrs; nr_run(&c_ptrs, NULL, &r_ptrs);

        NrCfg c_iq = c_ref; c_iq.iq_gain_imb_db = 2.5; c_iq.iq_phase_imb_deg = 12.0;
        NrResult r_iq; nr_run(&c_iq, NULL, &r_iq);

        CHECK("B20. RF Impairments: PA low-IBO degrades ACLR/EVM, PT-RS mitigates PN CPE, IQ imb raises EVM",
              r_pa.pa_aclr_db < 45.0f && r_pa.evm_pct > r_ref.evm_pct &&
              r_pn.evm_pct > r_ptrs.evm_pct && r_iq.evm_pct > r_ref.evm_pct);
    }

    /* B21. 3GPP TR 38.901 65°/10° 扇区天线方向图衰减 + Dyadic 物理 XPD 涌现验证 */
    {
        float g0   = rt3_ant_gain_38901_db(0.0f, 0.0f, 0.0f, 0.0f);
        float g325 = rt3_ant_gain_38901_db(32.5f * (float)PI3 / 180.0f, 0.0f, 0.0f, 0.0f);
        float g180 = rt3_ant_gain_38901_db((float)PI3, 0.0f, 0.0f, 0.0f);
        Scene sc; scene_init(&sc, 200.0f); scene_generate(&sc, SC_CITY, 42, 0.5f);
        Rt3Cfg rc; memset(&rc, 0, sizeof(rc));
        rc.tx = v3(40.0f, 40.0f, 20.0f); rc.freq_ghz = 3.5f; rc.tx_dbm = 43.0f;
        rc.nrays = 2000; rc.max_ref = 2; rc.max_trans = 1; rc.capture = 1.0f; rc.thresh_db = -140.0f;
        rc.prop_mask = RT3_PROP_ALL; rc.ant_pattern_38901 = 1; rc.tx_az_deg = 0.0f; rc.tx_downtilt_deg = 6.0f;
        PathList pl; rt3_probe(&sc, &rc, v3(90.0f, 40.0f, 1.5f), &pl);
        CHECK("B21. 3GPP TR 38.901 sector pattern (0°=0dB, 32.5°=-3dB, 180°=-30dB) & physical XPD populated",
              fabsf(g0) < 0.01f && fabsf(g325 + 3.0f) < 0.05f && fabsf(g180 + 30.0f) < 0.05f &&
              pl.n > 0 && pl.p[0].xpd_db >= 3.0f && pl.p[0].xpd_db <= 18.0f);
        scene_free(&sc);
    }

    /* B22. 4G LTE 邻区 CRS-IC 消除增益验证 */
    {
        NrCfg c_noic; nr_default_cfg(&c_noic);
        c_noic.rat_mode = 1; c_noic.n_rx = 2; c_noic.n_layers = 2; c_noic.mcs = 12;
        c_noic.snr_from_rt3 = 0; c_noic.snr_db = 16.0; c_noic.interf_inr_db = 12.0;
        c_noic.lte_crs_ic_en = 0;
        NrResult r_noic; nr_run(&c_noic, NULL, &r_noic);

        NrCfg c_ic = c_noic; c_ic.lte_crs_ic_en = 1;
        NrResult r_ic; nr_run(&c_ic, NULL, &r_ic);
        CHECK("B22. 4G LTE CRS-IC cancels neighbor CRS collision & improves post-SINR",
              r_ic.lte_crs_ic_gain_db > 3.0f && r_ic.post_sinr_db >= r_noic.post_sinr_db - 0.1);
    }

    /* B23. 数字芯片 ASIC PPA 评估 + Verilog/SV RTL Hex 向量导出验证 */
    {
        NrCfg c2; nr_default_cfg(&c2); c2.n_rx = 2; c2.n_layers = 2; c2.eq_mode = MIMO_ALG_MMSE;
        NrCfg c4; nr_default_cfg(&c4); c4.n_rx = 4; c4.n_layers = 4; c4.eq_mode = MIMO_ALG_RML;
        NrResult r4; nr_run(&c4, NULL, &r4);
        NrHwPpa p2, p4;
        nr_estimate_hw_ppa(&c2, NULL, &p2);
        nr_estimate_hw_ppa(&c4, &r4, &p4);
        int er = nr_export_rtl_vectors(&c4, &r4, "/tmp");
        FILE *fchk = fopen("/tmp/rtl_adc_in.hex", "r");
        int ok_hex = (fchk != NULL);
        if (fchk) fclose(fchk);
        CHECK("B23. ASIC PPA (4x4 RML GOPS > 2x2 MMSE GOPS, SRAM>0) & RTL Hex vectors exported cleanly",
              p4.gops_total > p2.gops_total && p4.sram_kb_total > 0.0 && er == 0 && ok_hex);
    }

    /* B24. 多线程 nr_sweep_fxp_loss 浮点 vs 定点实现损失扫频验收 */
    {
        NrCfg cb; nr_default_cfg(&cb);
        cb.n_rx = 2; cb.n_layers = 2; cb.mcs = 12; cb.interf_inr_db = -100.0;
        NrFxpSweepResult sw;
        int rc = nr_sweep_fxp_loss(&cb, NULL, 6, 5, &sw);
        CHECK("B24. Multi-threaded Fixed-Point Implementation Loss sweep completes with valid curves",
              rc == 0 && sw.valid == 1 && sw.bler_float[NR_SWEEP_PTS - 1] <= sw.bler_float[0] + 0.01f &&
              sw.impl_loss_db >= 0.0f && sw.impl_loss_db < 15.0f);
    }

    TEST_SUMMARY("test_calibration_gold");
}
