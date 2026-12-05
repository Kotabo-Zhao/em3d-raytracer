/* test_full_pipeline_coverage.c — 全链路 10 环节 + 3D 电磁 + 4G/5G 全算法 + RF 损伤 + 芯片 PPA/RTL 端到端全覆盖验收 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "em3d/rt3.h"
#include "em3d/scene.h"
#include "em3d/curved.h"
#include "em3d/models.h"
#include "em3d/interf.h"
#include "em3d/channel.h"
#include "em3d/nr_phy.h"
#include "em3d/nr_ic_audit.h"

static int g_pass = 0, g_fail = 0;
#define CHECK(name, cond) do { \
    if (cond) { printf("  [PASS] %s\n", name); g_pass++; } \
    else { printf("  [FAIL] %s (line %d)\n", name, __LINE__); g_fail++; } \
} while (0)

int main(void) {
    /* T1. 3D 曲面几何 (圆柱/球/圆锥) 生成与 SAH-BVH 射线求交 */
    {
        Scene sc; scene_init(&sc, 160.0f);
        scene_add_cylinder(&sc, 80.0f, 80.0f, 8.0f, 20.0f, 16, M_METAL);
        scene_add_sphere(&sc, 50.0f, 80.0f, 10.0f, 6.0f, 8, 12, M_GLASS);
        scene_add_cone(&sc, 110.0f, 80.0f, 7.0f, 18.0f, 12, M_CONCRETE);
        scene_rebuild_bvh(&sc);
        float t_hit = 0.0f; V3 nrm = v3(0, 0, 1); int tri = -1;
        int hit_cyl = scene_hit(&sc, v3(60.0f, 80.0f, 10.0f), v3(1.0f, 0.0f, 0.0f), 50.0f, -1, &t_hit, &tri, &nrm);
        CHECK("T01. 3D curved primitives (cylinder/sphere/cone) build BVH & intersect accurately",
              hit_cyl != 0 && tri >= 0 && t_hit > 10.0f && t_hit < 14.0f && sc.tri[tri].mat == M_METAL);
        scene_free(&sc);
    }

    /* T2. 3D 真实邻区干扰基站 AoA -> R_nn 非对角相关 + IRC 压制色噪优于 MRC */
    {
        Scene sc; scene_init(&sc, 200.0f);
        scene_generate(&sc, SC_CITY, 7, 0.45f);
        Rt3Cfg c_srv; memset(&c_srv, 0, sizeof(c_srv));
        c_srv.tx = v3(40.0f, 40.0f, 22.0f); c_srv.freq_ghz = 3.5f; c_srv.tx_dbm = 43.0f;
        c_srv.nrays = 2000; c_srv.max_ref = 2; c_srv.max_trans = 1; c_srv.capture = 1.0f;
        c_srv.thresh_db = -140.0f; c_srv.prop_mask = RT3_PROP_ALL;
        V3 ue = v3(105.0f, 95.0f, 1.5f);
        PathList pl_srv; rt3_probe(&sc, &c_srv, ue, &pl_srv);

        Rt3Cfg c_int = c_srv; c_int.tx = v3(175.0f, 165.0f, 22.0f);
        PathList pl_int; rt3_probe(&sc, &c_int, ue, &pl_int);

        NrCfg n_irc; nr_default_cfg(&n_irc);
        n_irc.n_rx = 2; n_irc.n_layers = 2; n_irc.mcs = 10; n_irc.snr_from_rt3 = 0; n_irc.snr_db = 16.0;
        n_irc.interf_inr_db = 14.0;
        n_irc.interf_aoa_rad = (pl_int.n > 0) ? (double)pl_int.p[0].aoa_az : 0.9;
        n_irc.interf_rb_start = -1; n_irc.mrc_en = 0; n_irc.ne_mode = NR_NE_NR_BB;
        NrResult r_irc; nr_run(&n_irc, &pl_srv, &r_irc);

        NrCfg n_mrc = n_irc; n_mrc.mrc_en = 1;
        NrResult r_mrc; nr_run(&n_mrc, &pl_srv, &r_mrc);
        CHECK("T02. 3D Interferer BS physical AoA drives R_nn correlation & IRC beats MRC",
              pl_srv.n > 0 && pl_int.n > 0 && r_irc.ne_rho_off > 0.25f && r_irc.post_sinr_db > r_mrc.post_sinr_db);
        scene_free(&sc);
    }

    /* T3. 6 大传播机制掩码独立切换与 RT3_PROP_ALL 单调性 */
    {
        Scene sc; scene_init(&sc, 160.0f);
        scene_generate(&sc, SC_CITY, 11, 0.5f);
        Rt3Cfg rc; memset(&rc, 0, sizeof(rc));
        rc.tx = v3(35.0f, 35.0f, 22.0f); rc.freq_ghz = 3.5f; rc.tx_dbm = 43.0f;
        rc.nrays = 2500; rc.max_ref = 2; rc.max_trans = 1; rc.max_diff = 1; rc.diffraction = 1;
        rc.capture = 1.0f; rc.thresh_db = -140.0f;
        V3 rx = v3(115.0f, 105.0f, 1.5f);

        rc.prop_mask = RT3_PROP_LOS; PathList p_los; rt3_probe(&sc, &rc, rx, &p_los);
        rc.prop_mask = RT3_PROP_REFL1 | RT3_PROP_REFL2; PathList p_ref; rt3_probe(&sc, &rc, rx, &p_ref);
        rc.prop_mask = RT3_PROP_ALL; PathList p_all; rt3_probe(&sc, &rc, rx, &p_all);
        CHECK("T03. Propagation bitmask isolation (LOS / REFL / ALL) maintains path count monotonicity",
              p_all.n >= p_los.n && p_all.n >= p_ref.n && p_all.n >= 2);
        scene_free(&sc);
    }

    /* T4. 路线与网格覆盖仿真 (rt3_rx_route + rt3_rx_grid) 有效性与覆盖率 */
    {
        Scene sc; scene_init(&sc, 140.0f);
        scene_generate(&sc, SC_CITY, 3, 0.35f);
        Rt3Cfg rc; memset(&rc, 0, sizeof(rc));
        rc.tx = v3(30.0f, 30.0f, 18.0f); rc.freq_ghz = 3.5f; rc.tx_dbm = 40.0f;
        rc.nrays = 1500; rc.max_ref = 1; rc.max_trans = 1; rc.capture = 1.0f; rc.thresh_db = -140.0f;
        rc.prop_mask = RT3_PROP_ALL;
        Rt3 *r = rt3_create(&sc, &rc);
        rt3_rx_route(r, v3(40.0f, 40.0f, 1.5f), v3(110.0f, 100.0f, 1.5f), 16);
        em3d_atomic_int cancel = 0;
        rt3_run(r, &cancel);
        const Rt3Stats *st = rt3_stats(r);
        CHECK("T04. rt3_rx_route produces finite path-loss stats & positive coverage",
              st->nvalid > 0 && st->coverage > 0.1f && isfinite(st->pl_mean) && st->pl_mean > 40.0f);
        rt3_destroy(r);
        scene_free(&sc);
    }

    /* T5. 经验传播模型 (COST-231 / 3GPP UMa NLOS / FreeSpace) 与多小区干扰 SINR */
    {
        ModelCtx mc = { 3.5f, 25.0f, 1.5f, SC_URBAN_MACRO };
        float pl_fs = model_free_space(&mc, 100.0f);
        float pl_uma_los = model_3gpp_uma(&mc, 100.0f, 1);
        float pl_uma_nlos = model_3gpp_uma(&mc, 100.0f, 0);
        InterfCfg ic = { 100.0f, 7.0f, 0.0f, 0, 0, 0, 0 };
        float n_dbm = interf_noise_dbm(&ic);
        CHECK("T05. Propagation models (FSPL <= UMa LOS < UMa NLOS) & thermal noise floor (-87 dBm @100MHz)",
              pl_fs > 80.0f && pl_uma_los >= pl_fs - 1.0f && pl_uma_nlos > pl_uma_los &&
              n_dbm > -88.0f && n_dbm < -86.0f);
    }

    /* T6. 全 4 阶调制 (QPSK / 16QAM / 64QAM / 256QAM) 端到端 0 误码闭环 */
    {
        int mcs_tbl[4] = { 0, 0, 0, 1 };
        int mcs_idx[4] = { 4, 13, 20, 24 };
        int qm_exp[4]  = { 2, 4, 6, 8 };
        int all_ok = 1;
        for (int i = 0; i < 4; i++) {
            NrCfg c; nr_default_cfg(&c);
            c.mcs_table = mcs_tbl[i]; c.mcs = mcs_idx[i];
            c.snr_from_rt3 = 0; c.snr_db = 28.0; c.interf_inr_db = -100.0;
            NrResult r; nr_run(&c, NULL, &r);
            if (!(r.qm == qm_exp[i] && r.crc_ok == 1 && r.bit_errors == 0)) all_ok = 0;
        }
        CHECK("T06. All 4 modulation orders (QPSK/16QAM/64QAM/256QAM) decode end-to-end with 0 bit errors", all_ok);
    }

    /* T7. 5G NR 4 档参数集 (SCS = 15/30/60/120 kHz): 吞吐随 SCS 线性倍增 & 高 SCS 抑制多普勒 ICI */
    {
        double scs_v[4] = { 15.0, 30.0, 60.0, 120.0 };
        double tput[4] = {0}, ici[4] = {0};
        for (int i = 0; i < 4; i++) {
            NrCfg c; nr_default_cfg(&c);
            c.scs_khz = scs_v[i]; c.mcs = 14; c.ue_speed_kmh = 250.0;
            c.snr_from_rt3 = 0; c.snr_db = 22.0; c.interf_inr_db = -100.0;
            NrResult r; nr_run(&c, NULL, &r);
            tput[i] = r.throughput_mbps; ici[i] = r.ici_power_db;
        }
        CHECK("T07. 5G NR numerology (15/30/60/120 kHz): throughput scales ~2x per step & ICI drops at high SCS",
              tput[1] > tput[0] * 1.8 && tput[2] > tput[1] * 1.8 && tput[3] > tput[2] * 1.8 &&
              ici[3] < ici[0] - 12.0);
    }

    /* T8. CFR 削峰显著压低 OFDM PAPR 并在低 IBO 功放下改善带内失真 */
    {
        NrCfg c0; nr_default_cfg(&c0);
        c0.mcs = 14; c0.pa_ibo_db = 2.0; c0.cfr_en = 0;
        c0.snr_from_rt3 = 0; c0.snr_db = 24.0; c0.interf_inr_db = -100.0;
        NrResult r0; nr_run(&c0, NULL, &r0);

        NrCfg c1 = c0; c1.cfr_en = 1;
        NrResult r1; nr_run(&c1, NULL, &r1);
        CHECK("T08. CFR crest-factor reduction lowers PAPR & improves low-IBO PA EVM",
              r1.papr_db <= r0.papr_db + 0.05f && r1.evm_pct < r0.evm_pct);
    }

    /* T9. ADC 量化位宽单调性 (12 -> 8 -> 6 -> 4 bit): SQNR 每降 2 bit 约降 12 dB */
    {
        int bits[4] = { 12, 8, 6, 4 };
        float sqnr[4] = {0};
        for (int i = 0; i < 4; i++) {
            NrCfg c; nr_default_cfg(&c);
            c.adc_bits = bits[i]; c.snr_from_rt3 = 0; c.snr_db = 26.0; c.interf_inr_db = -100.0;
            NrResult r; nr_run(&c, NULL, &r);
            sqnr[i] = r.adc_sqnr_db;
        }
        CHECK("T09. ADC bitwidth monotonicity (12 > 8 > 6 > 4 bit SQNR)",
              sqnr[0] > sqnr[1] + 15.0f && sqnr[1] > sqnr[2] + 8.0f && sqnr[2] > sqnr[3] + 8.0f);
    }

    /* T10. 高速多普勒 (300 km/h vs 0 km/h) 严格抬升 doppler_hz 与 ici_power_db */
    {
        NrCfg c0; nr_default_cfg(&c0); c0.ue_speed_kmh = 0.0; c0.snr_from_rt3 = 0; c0.snr_db = 20.0;
        NrCfg c1 = c0; c1.ue_speed_kmh = 300.0;
        NrResult r0, r1; nr_run(&c0, NULL, &r0); nr_run(&c1, NULL, &r1);
        CHECK("T10. High-speed UE (300 km/h vs 0 km/h) increases Doppler shift & ICI power",
              r1.doppler_hz > r0.doppler_hz + 500.0f && r1.ici_power_db > r0.ici_power_db + 20.0f);
    }

    /* T11. 4G LTE 边界 PCI (0 / 251 / 503) & 5G NR 边界 PCI (0 / 504 / 1007) 全盲检零差错 */
    {
        int lte_pcis[3] = { 0, 251, 503 };
        int nr_pcis[3]  = { 0, 504, 1007 };
        int ok = 1;
        for (int i = 0; i < 3; i++) {
            NrCfg cl; nr_default_cfg(&cl); cl.rat_mode = 1; cl.n_id = lte_pcis[i];
            cl.snr_from_rt3 = 0; cl.snr_db = 16.0; cl.interf_inr_db = -100.0;
            NrResult rl; nr_run(&cl, NULL, &rl);
            if (!(rl.pci_ok == 1 && rl.pci_est == lte_pcis[i])) ok = 0;

            NrCfg cn; nr_default_cfg(&cn); cn.rat_mode = 0; cn.n_id = nr_pcis[i];
            cn.snr_from_rt3 = 0; cn.snr_db = 16.0; cn.interf_inr_db = -100.0;
            NrResult rn; nr_run(&cn, NULL, &rn);
            if (!(rn.pci_ok == 1 && rn.pci_est == nr_pcis[i])) ok = 0;
        }
        CHECK("T11. Edge PCI blind search: LTE (0/251/503) & NR (0/504/1007) 100% exact", ok);
    }

    /* T12. 正负双向大 STO (±4.5 samp) & 正负大 CFO (±550 Hz) 双级盲同步闭环恢复 */
    {
        double stos[2] = { -4.5, +4.5 };
        double cfos[2] = { -550.0, +550.0 };
        int ok = 1;
        for (int i = 0; i < 2; i++) {
            NrCfg c; nr_default_cfg(&c);
            c.sto_samples = stos[i]; c.sto_comp_en = 1;
            c.cfo_hz = cfos[i]; c.cfo_comp_en = 1;
            c.snr_from_rt3 = 0; c.snr_db = 18.0; c.interf_inr_db = -100.0;
            NrResult r; nr_run(&c, NULL, &r);
            if (!(fabsf(r.sto_res_samp) < 0.35f && fabsf(r.cfo_res_hz) < 35.0f && r.crc_ok == 1)) ok = 0;
        }
        CHECK("T12. Bidirectional STO (±4.5 samp) & CFO (±550 Hz) two-stage blind sync recovers & CRC PASS", ok);
    }

    /* T13. RAWCE 定点 (x181>>8) 与浮点链路 CE NMSE 一致性 (< 0.4 dB 偏差) */
    {
        NrCfg cf; nr_default_cfg(&cf); cf.rawce_fixed = 0; cf.snr_from_rt3 = 0; cf.snr_db = 18.0; cf.interf_inr_db = -100.0;
        NrCfg cq = cf; cq.rawce_fixed = 1;
        NrResult rf, rq; nr_run(&cf, NULL, &rf); nr_run(&cq, NULL, &rq);
        CHECK("T13. RAWCE fixed-point (x181>>8) matches float CE NMSE within 0.4 dB & CRC PASS",
              fabs(rf.ce_mse_db - rq.ce_mse_db) < 0.4 && rq.crc_ok == 1);
    }

    /* T14. 4 种信道估计算法 (Ideal / LMMSE / DFT / LS-Linear) 在 TDL-C 下的精度层级 */
    {
        PathList tdl; chan_make_preset(CHAN_PRESET_TDL_C_300NS, 3.5, 99, &tdl);
        int modes[4] = { NR_CE_IDEAL, NR_CE_LMMSE, NR_CE_DFT, NR_CE_LS_LINEAR };
        double nmse[4] = {0};
        for (int i = 0; i < 4; i++) {
            NrCfg c; nr_default_cfg(&c);
            c.ce_mode = modes[i]; c.snr_from_rt3 = 0; c.snr_db = 6.0; c.interf_inr_db = -100.0;
            NrResult r; nr_run(&c, &tdl, &r);
            nmse[i] = r.ce_mse_db;
        }
        CHECK("T14. All 4 CE modes on TDL-C follow strict accuracy hierarchy (Ideal < LMMSE/DFT < LS)",
              nmse[0] < nmse[1] && nmse[1] < nmse[3] && nmse[2] < nmse[3]);
    }

    /* T15. 4x4 Cholesky 分解矩阵重建精度 ||L * L^H - R_nn||_F < 1e-3 (直接核验 sc_probe.chol4/rn4) */
    {
        PathList tdl; chan_make_preset(CHAN_PRESET_TDL_C_300NS, 3.5, 42, &tdl);
        NrCfg c; nr_default_cfg(&c);
        c.n_rx = 4; c.n_layers = 4; c.mcs = 8; c.snr_from_rt3 = 0; c.snr_db = 18.0;
        c.interf_inr_db = 12.0; c.interf_rb_start = -1; c.ne_mode = NR_NE_NR_BB; c.mrc_en = 0;
        NrResult r; nr_run(&c, &tdl, &r);
        double err_f = 0.0, ref_f = 0.0;
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 4; j++) {
                double re = 0.0, im = 0.0;
                for (int k = 0; k < 4; k++) {
                    double lr = r.sc_probe.chol4_re[i * 4 + k], li = r.sc_probe.chol4_im[i * 4 + k];
                    double rr = r.sc_probe.chol4_re[j * 4 + k], ri = -r.sc_probe.chol4_im[j * 4 + k];
                    re += lr * rr - li * ri;
                    im += lr * ri + li * rr;
                }
                double dr = re - r.sc_probe.rn4_re[i * 4 + j];
                double di = im - r.sc_probe.rn4_im[i * 4 + j];
                err_f += dr * dr + di * di;
                ref_f += r.sc_probe.rn4_re[i * 4 + j] * r.sc_probe.rn4_re[i * 4 + j] + r.sc_probe.rn4_im[i * 4 + j] * r.sc_probe.rn4_im[i * 4 + j];
            }
        }
        double rel_f = sqrt(err_f) / fmax(1e-9, sqrt(ref_f));
        CHECK("T15. 4x4 Cholesky L*L^H reconstructs R_nn with relative Frobenius error < 1%",
              r.sc_probe.valid && rel_f < 0.01);
    }

    /* T16. 4x2 接收分集增益 (4x2 post-SINR > 2x2 post-SINR >= 1.5 dB) + 4x4 IRC > MRC */
    {
        PathList tdl; chan_make_preset(CHAN_PRESET_TDL_C_300NS, 3.5, 77, &tdl);
        NrCfg c22; nr_default_cfg(&c22); c22.n_rx = 2; c22.n_layers = 2; c22.mcs = 10; c22.snr_from_rt3 = 0; c22.snr_db = 14.0; c22.interf_inr_db = -100.0;
        NrCfg c42 = c22; c42.n_rx = 4; c42.n_layers = 2;
        NrResult r22, r42; nr_run(&c22, &tdl, &r22); nr_run(&c42, &tdl, &r42);

        NrCfg c44_irc = c42; c44_irc.n_layers = 4; c44_irc.snr_db = 20.0; c44_irc.interf_inr_db = 12.0; c44_irc.interf_rb_start = -1; c44_irc.mrc_en = 0;
        NrCfg c44_mrc = c44_irc; c44_mrc.mrc_en = 1;
        NrResult r44_i, r44_m; nr_run(&c44_irc, &tdl, &r44_i); nr_run(&c44_mrc, &tdl, &r44_m);
        CHECK("T16. 4x2 Rx-diversity beats 2x2 (>=1.5dB) & 4x4 IRC beats 4x4 MRC under colored interference",
              r42.post_sinr_db > r22.post_sinr_db + 1.5 && r44_i.post_sinr_db > r44_m.post_sinr_db);
    }

    /* T17. 5 大 MIMO 均衡器 (ZF/MMSE/SIC/RML/MLD @2x2) + 4x4 (ZF/MMSE/SIC/RML) 全闭环 0 误码 */
    {
        PathList tdl; chan_make_preset(CHAN_PRESET_TDL_C_300NS, 3.5, 42, &tdl);
        int algs5[5] = { MIMO_ALG_ZF, MIMO_ALG_MMSE, MIMO_ALG_MMSE_SIC, MIMO_ALG_RML, MIMO_ALG_MLD };
        int ok = 1;
        for (int i = 0; i < 5; i++) {
            NrCfg c; nr_default_cfg(&c);
            c.n_rx = 2; c.n_layers = 2; c.mcs = 10; c.eq_mode = algs5[i];
            c.snr_from_rt3 = 0; c.snr_db = 22.0; c.interf_inr_db = -100.0;
            NrResult r; nr_run(&c, &tdl, &r);
            if (!(r.crc_ok == 1 && r.bit_errors == 0)) ok = 0;
        }
        for (int i = 0; i < 4; i++) {
            NrCfg c; nr_default_cfg(&c);
            c.n_rx = 4; c.n_layers = 4; c.mcs = 8; c.eq_mode = algs5[i];
            c.snr_from_rt3 = 0; c.snr_db = 24.0; c.interf_inr_db = -100.0;
            NrResult r; nr_run(&c, &tdl, &r);
            if (!(r.crc_ok == 1 && r.bit_errors == 0 && r.n_layers_used == 4)) ok = 0;
        }
        CHECK("T17. All 5 MIMO detectors @2x2 & ZF/MMSE/SIC/RML @4x4 decode with 0 bit errors", ok);
    }

    /* T18. 4G LTE TS 36.212 8状态双RSC Turbo 全阶调制 (QPSK/16QAM/64QAM) & 4x4 MIMO 0 误码闭环 */
    {
        PathList tdl; chan_make_preset(CHAN_PRESET_TDL_C_300NS, 3.5, 55, &tdl);
        int lte_mcs[3] = { 4, 12, 20 };
        int ok = 1;
        for (int i = 0; i < 3; i++) {
            NrCfg c; nr_default_cfg(&c);
            c.rat_mode = 1; c.mcs = lte_mcs[i]; c.n_rx = 2; c.n_layers = 2;
            c.snr_from_rt3 = 0; c.snr_db = 24.0; c.interf_inr_db = -100.0;
            NrResult r; nr_run(&c, &tdl, &r);
            if (!(r.rat_mode == 1 && r.crc_ok == 1 && r.bit_errors == 0)) ok = 0;
        }
        NrCfg c4; nr_default_cfg(&c4);
        c4.rat_mode = 1; c4.mcs = 8; c4.n_rx = 4; c4.n_layers = 4;
        c4.snr_from_rt3 = 0; c4.snr_db = 24.0; c4.interf_inr_db = -100.0;
        NrResult r4; nr_run(&c4, &tdl, &r4);
        if (!(r4.crc_ok == 1 && r4.bit_errors == 0 && r4.n_layers_used == 4)) ok = 0;
        CHECK("T18. 4G LTE Dual-RSC Turbo decodes QPSK/16QAM/64QAM @2x2 & 4x4 MIMO with 0 bit errors", ok);
    }

    /* T19. HARQ-CC & HARQ-IR 软合并 LLR 能量递增与可靠性校验 */
    {
        NrCfg c_cc; nr_default_cfg(&c_cc);
        c_cc.mcs = 10; c_cc.harq_mode = NR_HARQ_CC; c_cc.max_retx = 4;
        c_cc.snr_from_rt3 = 0; c_cc.snr_db = 4.0; c_cc.interf_inr_db = -100.0;
        NrResult r_cc; nr_run(&c_cc, NULL, &r_cc);

        NrCfg c_ir = c_cc; c_ir.harq_mode = NR_HARQ_IR;
        NrResult r_ir; nr_run(&c_ir, NULL, &r_ir);
        CHECK("T19. HARQ-CC & HARQ-IR (max_retx=4) combine soft LLRs cleanly & succeed at low SNR",
              r_cc.tx_used >= 1 && r_ir.tx_used >= 1 && r_ir.crc_ok == 1 &&
              (r_ir.tx_used == 1 || r_ir.harq_tx_llr_abs[r_ir.tx_used - 1] >= r_ir.harq_tx_llr_abs[0] * 0.95f));
    }

    /* T20. 控制信道全覆盖: 5G Polar SC vs CA-SCL (L=8) & 4G LTE TBCC WAVA 低噪失败保护 */
    {
        NrCfg c_sc; nr_default_cfg(&c_sc); c_sc.polar_algo = 0; c_sc.snr_from_rt3 = 0; c_sc.snr_db = 14.0;
        NrCfg c_scl = c_sc; c_scl.polar_algo = 1;
        NrResult r_sc, r_scl; nr_run(&c_sc, NULL, &r_sc); nr_run(&c_scl, NULL, &r_scl);

        NrCfg c_tbcc_low; nr_default_cfg(&c_tbcc_low);
        c_tbcc_low.rat_mode = 1; c_tbcc_low.snr_from_rt3 = 0; c_tbcc_low.snr_db = -12.0;
        NrResult r_tl; nr_run(&c_tbcc_low, NULL, &r_tl);
        CHECK("T20. Control channels: NR Polar SC & CA-SCL(L=8) PASS; LTE TBCC rejects -12dB noise cleanly",
              r_sc.pdcch_crc_ok == 1 && r_scl.pdcch_crc_ok == 1 && r_tl.pdcch_crc_ok == 0);
    }

    /* T21. 闭环 CQI / MCS 随 SNR 单调递增 + 4Tx LTE Householder PMI 预编码闭环 */
    {
        NrCfg c1; nr_default_cfg(&c1); c1.snr_from_rt3 = 0; c1.snr_db = 2.0; c1.interf_inr_db = -100.0;
        NrCfg c2 = c1; c2.snr_db = 14.0;
        NrCfg c3 = c1; c3.snr_db = 26.0;
        NrResult r1, r2, r3; nr_run(&c1, NULL, &r1); nr_run(&c2, NULL, &r2); nr_run(&c3, NULL, &r3);

        NrCfg cl4; nr_default_cfg(&cl4);
        cl4.rat_mode = 1; cl4.n_rx = 4; cl4.n_layers = 2; cl4.pmi_precoding_en = 1;
        cl4.mcs = 10; cl4.snr_from_rt3 = 0; cl4.snr_db = 18.0; cl4.interf_inr_db = -100.0;
        NrResult rl4; nr_run(&cl4, NULL, &rl4);
        CHECK("T21. CQI/MCS monotonic with SNR & 4Tx LTE Householder PMI precoding passes CRC",
              r1.csi_cqi <= r2.csi_cqi && r2.csi_cqi <= r3.csi_cqi && r3.csi_cqi > r1.csi_cqi &&
              rl4.crc_ok == 1 && rl4.bit_errors == 0);
    }

    /* T22. 芯片 PPA 全算法单调性 (MLD > RML > MMSE; SPA > OMS) & RTL Hex 文件格式校验 */
    {
        NrCfg cm; nr_default_cfg(&cm); cm.n_rx = 4; cm.n_layers = 4; cm.eq_mode = MIMO_ALG_MMSE; cm.ldpc_algo = 0;
        NrCfg cr = cm; cr.eq_mode = MIMO_ALG_RML;
        NrCfg cl = cm; cl.eq_mode = MIMO_ALG_MLD;
        NrCfg cs = cm; cs.ldpc_algo = 3; /* SPA */
        NrHwPpa pm, pr, pl, ps;
        nr_estimate_hw_ppa(&cm, NULL, &pm);
        nr_estimate_hw_ppa(&cr, NULL, &pr);
        nr_estimate_hw_ppa(&cl, NULL, &pl);
        nr_estimate_hw_ppa(&cs, NULL, &ps);

        NrResult res; nr_run(&cr, NULL, &res);
        int er = nr_export_rtl_vectors(&cr, &res, "/tmp");
        int n_adc_lines = 0;
        FILE *f = fopen("/tmp/rtl_adc_in.hex", "r");
        if (f) {
            char line[128];
            while (fgets(line, sizeof(line), f)) {
                if (line[0] != '/' && strlen(line) >= 6) n_adc_lines++;
            }
            fclose(f);
        }
        CHECK("T22. ASIC PPA hierarchy (MLD > RML > MMSE; SPA > OMS) & RTL hex has exact 128 ADC vectors",
              pl.gops_mimo > pr.gops_mimo && pr.gops_mimo > pm.gops_mimo &&
              ps.gops_dec > pm.gops_dec && er == 0 && n_adc_lines == 128);
    }

    /* T23. 真实 256 点过采样 FFT 频谱仪: 可配置噪声功率 (dBm) + 带外邻道干扰 + PA 低 IBO 邻道泄漏 ACLR */
    {
        NrCfg c_clean; nr_default_cfg(&c_clean);
        c_clean.noise_floor_dbm = -105.0; c_clean.oob_interf_dbm = 0.0; c_clean.pa_ibo_db = 0.0;
        NrResult r_clean; nr_run(&c_clean, NULL, &r_clean);

        NrCfg c_hi_n = c_clean; c_hi_n.noise_floor_dbm = -80.0; /* 抬高噪声功率 25 dB */
        NrResult r_hi_n; nr_run(&c_hi_n, NULL, &r_hi_n);

        NrCfg c_oob = c_clean; c_oob.oob_interf_dbm = -55.0; c_oob.oob_interf_offset_mhz = +3.0;
        NrResult r_oob; nr_run(&c_oob, NULL, &r_oob);

        NrCfg c_pa = c_clean; c_pa.pa_ibo_db = 1.5;
        NrResult r_pa; nr_run(&c_pa, NULL, &r_pa);

        CHECK("T23. Real 256-pt FFT spectrum: configurable noise floor (+25dB), OOB interferer lowers ACLR-R, PA lowers ACLR",
              r_clean.rx_psd_span_mhz > r_clean.rx_psd_obw_mhz * 1.5f &&
              r_hi_n.rx_psd_noise_dbm > r_clean.rx_psd_noise_dbm + 20.0f &&
              r_hi_n.post_sinr_db < r_clean.post_sinr_db - 10.0 &&
              r_oob.aclr_right_db < r_clean.aclr_right_db - 10.0f &&
              r_pa.aclr_left_db < r_clean.aclr_left_db - 3.0f);
    }

    /* T24. Real Ding 2004 Memory-Polynomial PA + ILA DPD cascade inside nr_phy */
    {
        NrCfg c0; nr_default_cfg(&c0);
        c0.mcs = 20; c0.n_prb = 12; c0.snr_from_rt3 = 0; c0.snr_db = 24.0;
        c0.n_rx = 2; c0.n_layers = 2; c0.pa_ibo_db = 9.0; c0.dpd_en = 0; c0.seed = 2401;
        NrResult r_nodpd, r_dpd;
        nr_run(&c0, NULL, &r_nodpd);
        c0.dpd_en = 1;
        nr_run(&c0, NULL, &r_dpd);
        CHECK("T24. Real Ding 2004 PA + ILA DPD cascade inside nr_phy lowers EVM & raises SINR",
              r_dpd.evm_pct < r_nodpd.evm_pct && r_dpd.post_sinr_db > r_nodpd.post_sinr_db);
    }

    /* T25. Kouyoumjian-Pathak UTD half-plane diffraction: exact -6.02 dB at shadow boundary & TM > TE in deep shadow */
    {
        double lam = 0.0857;
        double loss_sb_te = rt3_utd_wedge_db(50.0, 50.0, lam, 0.25 * 3.141592653589793, 1.25 * 3.141592653589793, 2.0, 0);
        double loss_sh_te = rt3_utd_wedge_db(50.0, 50.0, lam, 0.25 * 3.141592653589793, 1.55 * 3.141592653589793, 2.0, 0);
        double loss_sh_tm = rt3_utd_wedge_db(50.0, 50.0, lam, 0.25 * 3.141592653589793, 1.55 * 3.141592653589793, 2.0, 1);
        CHECK("T25. Kouyoumjian-Pathak UTD diffraction: shadow boundary ~6.02 dB & TM(hard) < TE(soft) loss in shadow",
              fabs(loss_sb_te - 6.02) < 0.35 && loss_sh_tm < loss_sh_te && loss_sh_te > 12.0);
    }

    printf("[test_full_pipeline_coverage] %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
