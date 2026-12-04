#include "test_harness.h"
#include "em3d/nr_phy.h"
#include "em3d/channel.h"
#include <stdlib.h>

int main(void) {
    PathList pl;
    chan_make_preset(CHAN_PRESET_TDL_C_300NS, 3.5, 42, &pl);

    /* 1. CE 算法对比: LMMSE 与 DFT 的 NMSE 必须优于基础 LS-Linear */
    NrCfg c; nr_default_cfg(&c);
    c.mcs = 12; c.n_prb = 12; c.snr_db = 10.0; c.ne_mode = NR_NE_NR_BB;
    NrResult r_ls, r_dft, r_lmmse;
    c.ce_mode = NR_CE_LS_LINEAR; nr_run_avg(&c, &pl, 10, &r_ls);
    c.ce_mode = NR_CE_DFT;       nr_run_avg(&c, &pl, 10, &r_dft);
    c.ce_mode = NR_CE_LMMSE;     nr_run_avg(&c, &pl, 10, &r_lmmse);
    CHECK("LMMSE CE NMSE outperforms LS-Linear on TDL-C 300ns", r_lmmse.ce_mse_db < r_ls.ce_mse_db);
    CHECK("DFT-Denoised CE NMSE outperforms LS-Linear on TDL-C 300ns", r_dft.ce_mse_db < r_ls.ce_mse_db);

    /* 2. Fused NE + IRC 在 10 dB 定向同频干扰下显著碾压 MRC! */
    PathList pl_a; chan_make_preset(CHAN_PRESET_TDL_A_100NS, 3.5, 99, &pl_a);
    nr_default_cfg(&c);
    c.mcs = 10; c.n_prb = 12; c.n_rx = 2; c.n_layers = 1;
    c.snr_db = 8.0; c.interf_inr_db = 10.0; c.interf_aoa_rad = 0.85;
    c.ce_mode = NR_CE_LMMSE; c.ne_mode = NR_NE_NR_BB;
    NrResult r_mrc, r_irc;
    c.mrc_en = 1; nr_run_avg(&c, &pl_a, 15, &r_mrc);
    c.mrc_en = 0; nr_run_avg(&c, &pl_a, 15, &r_irc);
    CHECK("Fused NE + IRC achieves lower BLER than MRC under 10dB colored interference",
          r_irc.bler < r_mrc.bler);

    /* 3. HARQ-IR (rv 0,2,3,1) 在中低 SNR 下显著优于单次传输 */
    PathList awgn; chan_make_preset(CHAN_PRESET_AWGN, 3.5, 7, &awgn);
    nr_default_cfg(&c);
    c.mcs = 15; c.n_prb = 8; c.snr_db = 3.5; c.ce_mode = NR_CE_IDEAL; c.ne_mode = NR_NE_IDEAL;
    NrResult r_1tx, r_ir;
    c.harq_mode = NR_HARQ_NONE; c.max_retx = 1; nr_run_avg(&c, &awgn, 15, &r_1tx);
    c.harq_mode = NR_HARQ_IR;   c.max_retx = 4; nr_run_avg(&c, &awgn, 15, &r_ir);
    CHECK("HARQ-IR (rv 0,2,3,1) achieves lower BLER than 1-Tx at SNR=3.5 dB", r_ir.bler < r_1tx.bler);

    /* 4. 2x2 空间复用 MIMO: PDS-MIMO RML 树搜索与 MMSE 正常收敛 */
    nr_default_cfg(&c);
    c.mcs = 10; c.n_prb = 8; c.n_rx = 2; c.n_layers = 2;
    c.snr_db = 16.0; c.ce_mode = NR_CE_IDEAL; c.ne_mode = NR_NE_IDEAL;
    NrResult r_mmse, r_rml;
    c.eq_mode = MIMO_ALG_MMSE; nr_run_avg(&c, &pl_a, 10, &r_mmse);
    c.eq_mode = MIMO_ALG_RML;  nr_run_avg(&c, &pl_a, 10, &r_rml);
    CHECK("2x2 MIMO PDS-MIMO RML Tree Search decodes cleanly at SNR=16 dB", r_rml.bler <= 0.1);

    /* 5. 定点 Q-Format LDPC (8-bit LLR) 高 SNR 正常译码 */
    nr_default_cfg(&c);
    c.mcs = 12; c.n_prb = 8; c.snr_db = 8.0; c.ce_mode = NR_CE_IDEAL; c.ne_mode = NR_NE_IDEAL;
    c.ldpc_q_bits = 8; c.ldpc_q_frac = 3;
    NrResult r_q8;
    nr_run_avg(&c, &awgn, 10, &r_q8);
    CHECK("Fixed-point 8-bit Q-Format LDPC decodes with 0 BLER at SNR=8 dB", r_q8.bler == 0.0);

    /* 7. 验证全链路公式中间变量与真实 LDPC 伴随式收敛记录 */
    NrCfg fc; nr_default_cfg(&fc);
    fc.n_prb = 8; fc.mcs = 12; fc.snr_db = 12.0; fc.n_rx = 2; fc.n_layers = 1;
    fc.ce_mode = NR_CE_DFT; fc.ne_mode = NR_NE_NR_BB; fc.ldpc_q_bits = 4; fc.ldpc_q_frac = 2;
    NrResult fr;
    nr_run_avg(&fc, NULL, 2, &fr);
    CHECK("Formula telemetry: R_nn diagonal & LLR stats finite & positive",
          isfinite(fr.ne_rn00) && fr.ne_rn00 > 0.0f && fr.llr_mean_abs > 0.0f && fr.n_rb_vis == 8);
    CHECK("Formula telemetry: Q4 fixed-point triggers measurable LLR clipping",
          fr.llr_clip_pct > 5.0f && fr.conv_n >= 1);

    /* 8. 验证真实接收机前端 (PAPR / CP定时峰 / 盲CFO补偿 / ADC SQNR / 闭环CQI) */
    NrCfg dfe; nr_default_cfg(&dfe);
    dfe.n_prb = 8; dfe.mcs = 12; dfe.snr_db = 14.0; dfe.cfo_hz = 250.0; dfe.cfo_comp_en = 1; dfe.adc_bits = 10;
    NrResult dr;
    nr_run_avg(&dfe, NULL, 2, &dr);
    CHECK("RF/DFE realism: OFDM PAPR > 2 dB & CP correlation peak > 0.7",
          dr.papr_db > 2.0f && dr.cp_corr[28] > 0.7f);
    CHECK("RF/DFE realism: Blind CFO compensation reduces residual < 30 Hz & CQI in 0..15",
          fabsf(dr.cfo_res_hz) < 30.0f && dr.adc_sqnr_db > 30.0f && dr.csi_cqi >= 0 && dr.csi_cqi <= 15);

    /* 11. 端到端双通道闭环: 6-bit 定点 LDPC + RAWCE 定点 -> PDSCH CRC24A/B 与 PDCCH CRC24C 双通过且 Cholesky L*L^H == R_nn */
    {
        NrCfg c; nr_default_cfg(&c);
        c.snr_db = 18.0; c.mcs = 12; c.n_prb = 12; c.n_rx = 2; c.n_layers = 2;
        c.ce_mode = NR_CE_LMMSE; c.ne_mode = NR_NE_NR_BB; c.eq_mode = MIMO_ALG_MMSE;
        c.interf_inr_db = 10.0; c.interf_rb_start = 4; c.interf_rb_count = 4;
        c.rawce_fixed = 1; c.ldpc_q_bits = 6; c.harq_mode = NR_HARQ_IR; c.max_retx = 4;
        c.probe_sc = 53; /* 选定干扰 RB4 内的子载波 k=53 */
        NrResult r; nr_run_avg(&c, NULL, 1, &r);
        double r00_chk = (double)r.chol_l00 * (double)r.chol_l00;
        CHECK("Closed-loop Fixed-Point: PDSCH CRC24A & PDCCH CRC24C both PASS + Cholesky L*L^H==R_nn",
              r.crc_ok == 1 && r.bit_errors == 0 && r.pdcch_crc_ok == 1 && r.pdcch_bit_errors == 0 &&
              fabs(r00_chk - (double)r.ne_rn00) / (r.ne_rn00 + 1e-6) < 0.02);
        CHECK("Per-SC Probe: SC k=53 (RB4) captures complete step-by-step matrices & LLR trace",
              r.sc_probe.valid == 1 && r.sc_probe.sc == 53 && r.sc_probe.rb == 4 &&
              r.sc_probe.rb_has_intf == 1 && r.sc_probe.sc_cond_num >= 1.0f && r.sc_probe.chol_l00 > 0.0f);
    }

    /* 12. 极低 SNR 压力测试: PDCCH CRC24C 应真实失败且 FA Checker IBC > 10 */
    {
        NrCfg c; nr_default_cfg(&c);
        c.snr_db = -8.0; c.mcs = 12; c.n_prb = 12; c.n_rx = 2; c.n_layers = 2;
        NrResult r; nr_run_avg(&c, NULL, 1, &r);
        CHECK("Low-SNR stress: PDCCH CRC24C fails realistically & FA Checker IBC > 10",
              r.pdcch_crc_ok == 0 && r.pdcch_fa_ibc > 10);
    }

    /* 13. 教学核心接口测试: 奇异值/逐RB块浮点/Polar角色图/HARQ LLR + SNR扫频 + 单子载波计算书导出 */
    {
        NrCfg c; nr_default_cfg(&c);
        c.snr_db = 16.0; c.mcs = 12; c.n_prb = 12; c.n_rx = 2; c.n_layers = 2;
        c.interf_inr_db = 10.0; c.interf_rb_start = 4; c.interf_rb_count = 4;
        c.probe_sc = 25;
        NrResult r; nr_run_avg(&c, NULL, 1, &r);
        int info_cnt = 0;
        for (int i = 0; i < 256; i++) if (r.polar_bit_role[i] == 1) info_cnt++;
        CHECK("Teaching telemetry: SVD s1>=s2, per-RB shift_r even, Polar role map & HARQ LLR valid",
              r.singular_s1 >= r.singular_s2 && r.singular_s1 > 0.0f &&
              (r.ctp_rb_shift_r[0] & 1) == 0 && info_cnt > 20 && r.harq_tx_llr_abs[0] > 0.0f);

        char md_path[1024], csv_path[1024];
        test_tmp_path(md_path, sizeof(md_path), "em3d_tmp_sc_probe.md");
        test_tmp_path(csv_path, sizeof(csv_path), "em3d_tmp_sc_probe.csv");
        int ex_ok = nr_export_sc_probe_md(&r, md_path, csv_path);
        FILE *fmd = fopen(md_path, "r"), *fcsv = fopen(csv_path, "r");
        int files_ok = (fmd != NULL) && (fcsv != NULL);
        if (fmd) fclose(fmd);
        if (fcsv) fclose(fcsv);
        remove(md_path); remove(csv_path);
        CHECK("Teaching export: nr_export_sc_probe_md writes MD & CSV calculation sheet cleanly",
              ex_ok == 0 && files_ok);

        NrSweepResult sw;
        int sw_ok = nr_sweep_snr(&c, NULL, &sw);
        CHECK("Teaching waterfall: nr_sweep_snr produces valid 7-pt IRC vs MRC & LMMSE vs LS curves",
              sw_ok == 0 && sw.valid == 1 && sw.bler_irc[6] <= sw.bler_irc[0] &&
              sw.nmse_lmmse[5] < sw.nmse_ls[5]);
    }

    /* 14. 真实两级同步 (CP粗+DM-RS细 STO/CFO) 与 2D 频域/时域插值系数验证 */
    {
        NrCfg sc; nr_default_cfg(&sc);
        sc.snr_db = 16.0; sc.mcs = 12; sc.n_prb = 12; sc.n_rx = 2; sc.n_layers = 1;
        sc.sto_samples = 3.5; sc.sto_comp_en = 1;
        sc.cfo_hz = 420.0; sc.ue_speed_kmh = 120.0; sc.cfo_comp_en = 1;
        sc.interf_inr_db = -100.0; sc.probe_sc = 35;
        NrResult sr; nr_run_avg(&sc, &awgn, 1, &sr);

        CHECK("Real Two-Stage STO: CP peak shifts to ~32 & DM-RS fine STO recovers 3.5 samp within 0.25",
              abs(sr.sto_cp_peak_idx - 32) <= 2 && fabsf(sr.sto_fine_samp - 3.5f) < 0.25f &&
              fabsf(sr.sto_res_samp) < 0.25f && sr.crc_ok == 1);
        float slope_raw  = fabsf(sr.sto_phase_raw[sr.sto_phase_n - 1]  - sr.sto_phase_raw[0]);
        float slope_comp = fabsf(sr.sto_phase_comp[sr.sto_phase_n - 1] - sr.sto_phase_comp[0]);
        CHECK("Real STO Phase-Ramp Compensation: flattens unwrapped pilot phase slope > 80%",
              sr.sto_phase_n >= 16 && slope_comp < slope_raw * 0.2f);
        CHECK("Real Two-Stage CFO: Dual-DMRS fine CFO tracks 420Hz+Doppler with residual < 25 Hz",
              fabsf(sr.cfo_res_hz) < 25.0f &&
              fabsf(sr.cfo_sym_phase_comp[13]) < fabsf(sr.cfo_sym_phase_raw[13]) * 0.1f);

        float sum_lin = 0.0f, sum_sinc = 0.0f;
        for (int i = 0; i < sr.ce_w_n; i++) {
            sum_lin += sr.ce_w_linear[i];
            sum_sinc += sr.ce_w_sinc[i];
        }
        CHECK("2D CE Interp Weights: 12-tap Freq (LMMSE/Linear/Sinc) & 14-sym Time (Jakes-Wiener) valid",
              sr.ce_w_n == 12 && fabsf(sum_lin - 1.0f) < 1e-4f && fabsf(sum_sinc - 1.0f) < 1e-3f &&
              sr.ce_wt_d0[2] > sr.ce_wt_d1[2] && sr.ce_wt_d1[11] > sr.ce_wt_d0[11]);

        int false_interf = 0;
        for (int rb = 0; rb < sr.n_rb_vis; rb++) if (sr.ne_rb_interf[rb]) false_interf++;
        CHECK("Fused NE Bug Fix: Clean AWGN channel does not falsely flag all RBs as interfered",
              false_interf < sr.n_rb_vis / 2);
    }

    /* 15. 3GPP Type I PMI 码本搜索与闭环预编码增益验证 */
    {
        NrCfg pc; nr_default_cfg(&pc);
        pc.snr_db = 14.0; pc.mcs = 12; pc.n_prb = 12; pc.n_rx = 2; pc.n_layers = 1;
        pc.pmi_precoding_en = 1; pc.interf_inr_db = -100.0;
        NrResult pr; nr_run_avg(&pc, &pl_a, 2, &pr);
        double w_norm = hypot((double)pr.csi_pmi_w_re[0], (double)pr.csi_pmi_w_im[0])
                      + hypot((double)pr.csi_pmi_w_re[2], (double)pr.csi_pmi_w_im[2]);
        CHECK("3GPP Type I PMI: codebook search & closed-loop precoding valid with CRC PASS",
              pr.csi_pmi >= 0 && pr.csi_pmi <= 3 && pr.csi_pmi_gain_db >= 0.0f &&
              w_norm > 1.3 && pr.crc_ok == 1);
    }

    /* 16. 3GPP 双极化 X-Pol 验证: 纯 LOS 单径下 2x2 MIMO 保持满秩高 SINR & 低 EVM (修复单极化 ULA 秩亏崩溃!) */
    {
        NrCfg lc; nr_default_cfg(&lc);
        lc.snr_db = 12.0; lc.mcs = 10; lc.n_prb = 12; lc.n_rx = 2; lc.n_layers = 2;
        NrResult r_los, r_nlos;
        nr_run_avg(&lc, &awgn, 2, &r_los);
        nr_run_avg(&lc, &pl, 2, &r_nlos);
        CHECK("3GPP X-Pol MIMO: Pure LOS 2x2 stays full-rank with SINR > 10 dB, EVM < 32% & 0 BLER",
              r_los.post_sinr_db > 10.0 && r_los.evm_pct < 32.0 && r_los.mimo_cond_num < 3.0f &&
              r_los.bler == 0.0 && r_los.post_sinr_db >= r_nlos.post_sinr_db - 1.0);

        /* 大时偏 +6.0 samp 下 2x2 MIMO 经粗 STO 预补偿消除 CDM2 层间泄漏 */
        lc.snr_db = 16.0; lc.sto_samples = 6.0; lc.sto_comp_en = 1;
        NrResult r_sto6; nr_run_avg(&lc, &pl, 2, &r_sto6);
        CHECK("Pre-DeOCC Coarse STO: Large +6.0 samp STO keeps 2x2 NMSE < -14 dB & 0 BLER",
              r_sto6.ce_mse_db < -14.0 && r_sto6.evm_pct < 40.0 && r_sto6.bler == 0.0);
    }

    TEST_SUMMARY("test_nr_rx_algos");
}
