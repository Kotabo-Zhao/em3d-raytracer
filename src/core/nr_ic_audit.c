/* nr_ic_audit.c — 数字基带芯片 (ASIC/DSP) PPA 评估、多线程定点实现损失扫频与 RTL Hex 向量导出 */
#include "em3d/nr_ic_audit.h"
#include "em3d/platform.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int16_t f2q_clamp(float v, int frac_bits, int total_bits) {
    if (total_bits < 4) total_bits = 4;
    if (total_bits > 16) total_bits = 16;
    int max_v = (1 << (total_bits - 1)) - 1;
    int min_v = -(1 << (total_bits - 1));
    int q = (int)llround((double)v * (double)(1 << frac_bits));
    if (q > max_v) q = max_v;
    if (q < min_v) q = min_v;
    return (int16_t)q;
}

void nr_estimate_hw_ppa(const NrCfg *cfg, const NrResult *res, NrHwPpa *out) {
    if (!cfg || !out) return;
    memset(out, 0, sizeof(*out));

    int n_rx  = (cfg->n_rx >= 4) ? 4 : ((cfg->n_rx >= 2) ? 2 : 1);
    int n_lay = (res && res->n_layers_used > 0) ? res->n_layers_used : ((cfg->n_layers >= 4) ? 4 : ((cfg->n_layers >= 2) ? 2 : 1));
    if (n_lay > n_rx) n_lay = n_rx;
    int n_prb = (cfg->n_prb > 0) ? cfg->n_prb : 12;
    int n_sc  = n_prb * 12;
    int n_sym = (cfg->n_sym > 0) ? cfg->n_sym : 12;
    int qm    = (res && res->qm > 0) ? res->qm : 4;
    int is_lte = (cfg->rat_mode == 1);
    double scs_khz = (cfg->scs_khz > 1.0) ? cfg->scs_khz : (is_lte ? 15.0 : 30.0);
    double slot_sec = 0.001 * (15.0 / scs_khz); /* 15kHz->1ms, 30kHz->0.5ms, 60kHz->0.25ms, 120kHz->0.125ms */
    double slots_per_sec = 1.0 / slot_sec;

    /* 1. FFT 引擎: N_fft * log2(N_fft) 复数蝶形 * 4 real-ops * n_rx * 14 sym */
    int n_fft = 256;
    while (n_fft < n_sc * 2 && n_fft < 4096) n_fft <<= 1;
    double log2_n = log2((double)n_fft);
    double ops_fft = (double)n_rx * 14.0 * 5.0 * (double)n_fft * log2_n;

    /* 2. 信道估计 CE (LS / DFT / 2D LMMSE) */
    double ops_ce_per_re = 4.0;
    if (cfg->ce_mode == NR_CE_DFT)   ops_ce_per_re = 28.0;
    if (cfg->ce_mode == NR_CE_LMMSE) ops_ce_per_re = 48.0; /* 12-tap freq + 2-tap time separable FIR */
    if (cfg->ce_mode == NR_CE_IDEAL) ops_ce_per_re = 1.0;
    double ops_ce = (double)(n_rx * n_lay) * (double)n_sc * (double)n_sym * ops_ce_per_re;

    /* 3. Fused NE + 分 RB Cholesky 白化 (每 RB 1 次 n_rx^3 分解 + 12 RE 前代) */
    double ops_ne = 0.0;
    if (!cfg->mrc_en && cfg->ne_mode != NR_NE_IDEAL) {
        double chol_ops_rb = 4.0 * (double)(n_rx * n_rx * n_rx) + 24.0 * (double)(n_rx * n_rx);
        double whiten_re   = 8.0 * (double)(n_rx * n_rx * (n_lay + 1));
        ops_ne = (double)n_prb * (chol_ops_rb + 12.0 * (double)n_sym * whiten_re);
    } else {
        ops_ne = (double)n_sc * (double)n_sym * (double)n_rx * 4.0;
    }

    /* 4. MIMO 检测 (按实际算法区分复杂度量级) */
    int n_data_re = n_sc * (n_sym - 2);
    if (n_data_re < 12) n_data_re = 12;
    double mimo_ops_re = 0.0;
    double mimo_cmp_re = 0.0;
    double qrd_ops = 16.0 * (double)(n_rx + n_lay) * (double)(n_lay * n_lay);
    if (cfg->eq_mode == MIMO_ALG_ZF || cfg->eq_mode == MIMO_ALG_MMSE) {
        mimo_ops_re = 12.0 * (double)(n_lay * n_lay * n_lay + n_rx * n_lay * n_lay) + 8.0 * qm * n_lay;
        mimo_cmp_re = 4.0 * qm * n_lay;
    } else if (cfg->eq_mode == MIMO_ALG_MMSE_SIC) {
        mimo_ops_re = qrd_ops + 24.0 * (double)(n_lay * n_lay) + 12.0 * qm * n_lay;
        mimo_cmp_re = 8.0 * qm * n_lay;
    } else if (cfg->eq_mode == MIMO_ALG_RML) {
        /* 商用固定宽度 K-Best/RML 分支数 */
        double k_cand = (qm == 2) ? 16.0 : (qm == 4) ? 32.0 : (qm == 6) ? 64.0 : 80.0;
        if (n_lay == 1) k_cand = (double)(1 << (qm / 2));
        else if (n_lay == 4) k_cand *= 2.4;
        mimo_ops_re = qrd_ops + k_cand * (16.0 * (double)n_lay);
        mimo_cmp_re = k_cand * (double)(qm * n_lay + 4);
    } else { /* MLD 穷举参考 */
        double M = (double)(1 << qm);
        double comb = pow(M, (double)(n_lay > 2 ? 2 : n_lay)); /* 2层以上显示截断上限以防溢出 */
        if (n_lay >= 4) comb = (qm <= 4) ? pow(M, 4.0) : 1.0e8;
        mimo_ops_re = comb * (12.0 * (double)(n_rx * n_lay));
        mimo_cmp_re = comb * (double)(qm * n_lay);
    }
    double ops_mimo = (double)n_data_re * mimo_ops_re;
    double cmp_mimo = (double)n_data_re * mimo_cmp_re;

    /* 5. 信道译码 (5G NR LDPC + Polar vs 4G LTE Turbo + TBCC) */
    int tbs = (res && res->tbs > 0) ? res->tbs : (n_data_re * n_lay * qm / 2);
    int iters = (res && res->avg_iters > 0.5) ? (int)ceil(res->avg_iters) : (cfg->ldpc_max_iter > 0 ? cfg->ldpc_max_iter : 15);
    if (is_lte && iters > 8) iters = 8;
    double ops_dec = 0.0, cmp_dec = 0.0;
    if (is_lte) {
        /* 8-state Dual-RSC Max-Log-MAP Turbo: 2 * 8 states * 2 branches * 3 passes (alpha/beta/ext) */
        ops_dec = (double)tbs * (double)iters * 2.0 * 64.0;
        cmp_dec = (double)tbs * (double)iters * 2.0 * 48.0;
        /* + PDCCH 64-state TBCC WAVA (3 rounds) */
        ops_dec += 64.0 * 3.0 * 120.0 * 8.0;
        cmp_dec += 64.0 * 3.0 * 120.0 * 4.0;
    } else {
        /* 5G NR LDPC Layered OMS/NMS/SPA */
        double edge_factor = (cfg->ldpc_algo == 3) ? 42.0 : 10.0; /* SPA tanh vs OMS min1/min2 */
        ops_dec = (double)tbs * 3.5 * (double)iters * edge_factor;
        cmp_dec = (double)tbs * 3.5 * (double)iters * 6.0;
        /* + PDCCH Polar SC vs CA-SCL (L=8) */
        int L = (cfg->polar_algo == 1) ? 8 : 1;
        ops_dec += (double)L * 256.0 * 8.0 * 6.0;
        cmp_dec += (double)L * 256.0 * 8.0 * 4.0;
    }

    out->gops_fft     = (ops_fft  * slots_per_sec) * 1e-9;
    out->gops_ce      = (ops_ce   * slots_per_sec) * 1e-9;
    out->gops_ne_chol = (ops_ne   * slots_per_sec) * 1e-9;
    out->gops_mimo    = (ops_mimo * slots_per_sec) * 1e-9;
    out->gops_dec     = (ops_dec  * slots_per_sec) * 1e-9;
    out->gops_total   = out->gops_fft + out->gops_ce + out->gops_ne_chol + out->gops_mimo + out->gops_dec;

    out->mac_per_slot = (long long)(ops_fft + ops_ce + ops_ne + ops_mimo + ops_dec);
    out->cmp_per_slot = (long long)(cmp_mimo + cmp_dec);

    /* 6. 片上 SRAM 估算 (KB): HARQ 环形缓存 + 译码状态 + FFT/CE */
    int llr_bw = (cfg->ldpc_q_bits > 0) ? cfg->ldpc_q_bits : (cfg->llr_s8_3 ? 8 : 6);
    int n_harq_proc = is_lte ? 8 : 16;
    double ncb_bits = (double)tbs * 3.0;
    out->sram_kb_harq   = (ncb_bits * (double)llr_bw * (double)n_harq_proc) / (8.0 * 1024.0);
    out->sram_kb_dec    = is_lte ? (64.0 * 16.0 * 2.0 / 1024.0 + 16.0) : ((double)tbs * 3.5 * (double)llr_bw / (8.0 * 1024.0));
    out->sram_kb_fft_ce = (double)(n_rx * n_sc * 14 * 4 + n_rx * n_lay * n_sc * 4) / 1024.0;
    out->sram_kb_total  = out->sram_kb_harq + out->sram_kb_dec + out->sram_kb_fft_ce;

    /* 7. 单时隙译码延迟估算 (us, 假设 500 MHz 基带主频) */
    double mimo_lat = (cfg->eq_mode == MIMO_ALG_RML) ? (18.0 * n_lay) : (cfg->eq_mode == MIMO_ALG_MLD ? 260.0 : 8.0 * n_lay);
    double dec_lat  = is_lte ? (14.0 * (double)iters) : (4.2 * (double)iters + (cfg->polar_algo ? 18.0 : 6.0));
    out->latency_us = 12.0 + mimo_lat + dec_lat;

    snprintf(out->summary, sizeof(out->summary),
             "%s %dx%d %s+%s | 总算力 %.2f GOPS | 片上SRAM %.1f KB (HARQ %.1f KB @%db) | 延迟 %.1f us",
             is_lte ? "LTE" : "NR", n_rx, n_lay,
             (cfg->eq_mode == MIMO_ALG_ZF) ? "ZF" : (cfg->eq_mode == MIMO_ALG_MMSE) ? "MMSE" :
             (cfg->eq_mode == MIMO_ALG_MMSE_SIC) ? "SIC" : (cfg->eq_mode == MIMO_ALG_RML) ? "RML" : "MLD",
             is_lte ? "Turbo" : ((cfg->ldpc_algo == 3) ? "SPA" : "OMS"),
             out->gops_total, out->sram_kb_total, out->sram_kb_harq, llr_bw, out->latency_us);
}

typedef struct {
    NrCfg base;
    const PathList *pl;
    int idx;
    float snr;
    int adc_bits;
    int llr_bits;
    float bler_flt;
    float bler_fxp;
} FxpTask;

static void fxp_sweep_worker(void *arg) {
    FxpTask *t = (FxpTask *)arg;
    NrCfg cf = t->base;
    cf.snr_from_rt3 = 0;
    cf.snr_db = t->snr;
    cf.adc_bits = 0;
    cf.ldpc_q_bits = 0;
    cf.rawce_fixed = 0;
    cf.llr_s8_3 = 0;
    cf.seed = t->base.seed + (uint64_t)(t->idx * 101 + 7);
    NrResult *rf = (NrResult *)calloc(1, sizeof(NrResult));
    if (rf) {
        nr_run_avg(&cf, t->pl, 5, rf);
        t->bler_flt = (float)rf->bler;
        free(rf);
    }

    NrCfg cq = cf;
    cq.adc_bits = (t->adc_bits > 0) ? t->adc_bits : 6;
    cq.ldpc_q_bits = (t->llr_bits > 0) ? t->llr_bits : 5;
    cq.ldpc_q_frac = 2;
    cq.rawce_fixed = 1;
    cq.llr_s8_3 = 1;
    NrResult *rq = (NrResult *)calloc(1, sizeof(NrResult));
    if (rq) {
        nr_run_avg(&cq, t->pl, 5, rq);
        t->bler_fxp = (float)rq->bler;
        free(rq);
    }
}

int nr_sweep_fxp_loss(const NrCfg *base_cfg, const PathList *pl,
                      int adc_bits, int llr_bits, NrFxpSweepResult *out) {
    if (!base_cfg || !out) return -1;
    memset(out, 0, sizeof(*out));
    out->adc_bits = (adc_bits > 0) ? adc_bits : 6;
    out->llr_bits = (llr_bits > 0) ? llr_bits : 5;

    static const float snrs[NR_SWEEP_PTS] = { 2.0f, 5.0f, 8.0f, 11.0f, 14.0f, 17.0f, 20.0f };
    FxpTask tasks[NR_SWEEP_PTS];
    Em3dThread *th[NR_SWEEP_PTS];
    for (int i = 0; i < NR_SWEEP_PTS; i++) {
        memset(&tasks[i], 0, sizeof(tasks[i]));
        tasks[i].base = *base_cfg;
        tasks[i].pl = pl;
        tasks[i].idx = i;
        tasks[i].snr = snrs[i];
        tasks[i].adc_bits = out->adc_bits;
        tasks[i].llr_bits = out->llr_bits;
        th[i] = em3d_thread_create(fxp_sweep_worker, &tasks[i]);
    }
    for (int i = 0; i < NR_SWEEP_PTS; i++) {
        if (th[i]) em3d_thread_join(th[i]);
        else fxp_sweep_worker(&tasks[i]);
        out->snr_db[i]     = snrs[i];
        out->bler_float[i] = tasks[i].bler_flt;
        out->bler_fixed[i] = tasks[i].bler_fxp;
    }

    /* 线性插值估算 BLER=0.10 处的 SNR 差值 (Implementation Loss dB) */
    float s_flt = snrs[NR_SWEEP_PTS - 1], s_fxp = snrs[NR_SWEEP_PTS - 1];
    for (int i = 0; i < NR_SWEEP_PTS - 1; i++) {
        if (out->bler_float[i] >= 0.10f && out->bler_float[i + 1] <= 0.10f) {
            float den = out->bler_float[i] - out->bler_float[i + 1];
            float f = (den > 1e-5f) ? (out->bler_float[i] - 0.10f) / den : 0.0f;
            s_flt = snrs[i] + f * (snrs[i + 1] - snrs[i]);
            break;
        }
    }
    for (int i = 0; i < NR_SWEEP_PTS - 1; i++) {
        if (out->bler_fixed[i] >= 0.10f && out->bler_fixed[i + 1] <= 0.10f) {
            float den = out->bler_fixed[i] - out->bler_fixed[i + 1];
            float f = (den > 1e-5f) ? (out->bler_fixed[i] - 0.10f) / den : 0.0f;
            s_fxp = snrs[i] + f * (snrs[i + 1] - snrs[i]);
            break;
        }
    }
    out->impl_loss_db = s_fxp - s_flt;
    if (out->impl_loss_db < 0.0f) out->impl_loss_db = 0.0f;
    out->valid = 1;
    return 0;
}

int nr_export_rtl_vectors(const NrCfg *cfg, const NrResult *res, const char *out_dir) {
    if (!cfg || !res || !out_dir) return -1;
    char path[512];

    /* 1. rtl_adc_in.hex: Q1.11 (12-bit signed I, 12-bit signed Q packed as 24-bit hex per sample) */
    snprintf(path, sizeof(path), "%s/rtl_adc_in.hex", out_dir);
    FILE *f1 = fopen(path, "w");
    if (!f1) return -1;
    fprintf(f1, "// EM3D-NR-PHY RTL Stimulus: Time-Domain ADC I/Q (Q1.11, {I[11:0], Q[11:0]})\n");
    for (int i = 0; i < 128; i++) {
        uint16_t qi = (uint16_t)(f2q_clamp(res->td_i[i], 10, 12) & 0x0FFF);
        uint16_t qq = (uint16_t)(f2q_clamp(res->td_q[i], 10, 12) & 0x0FFF);
        fprintf(f1, "%03X%03X\n", qi, qq);
    }
    fclose(f1);

    /* 2. rtl_dmrs_est.hex: Per-SC estimated |H(k)| & tracked 4x4 H_est (Q4.12) */
    snprintf(path, sizeof(path), "%s/rtl_dmrs_est.hex", out_dir);
    FILE *f2 = fopen(path, "w");
    if (!f2) return -1;
    fprintf(f2, "// EM3D-NR-PHY Golden CE Output: 4x4 H_est(SC %d) Q4.12 {Re[15:0], Im[15:0]}\n", res->sc_probe.sc);
    for (int i = 0; i < 16; i++) {
        uint16_t re = (uint16_t)f2q_clamp(res->sc_probe.h_est4_re[i], 12, 16);
        uint16_t im = (uint16_t)f2q_clamp(res->sc_probe.h_est4_im[i], 12, 16);
        fprintf(f2, "%04X%04X\n", re, im);
    }
    fclose(f2);

    /* 3. rtl_llr_out.hex: S(8,3) LLR golden reference for SC probe bits */
    snprintf(path, sizeof(path), "%s/rtl_llr_out.hex", out_dir);
    FILE *f3 = fopen(path, "w");
    if (!f3) return -1;
    fprintf(f3, "// EM3D-NR-PHY Golden LLR Output: S(8,3) 8-bit signed hex (SC %d)\n", res->sc_probe.sc);
    int n_bits = res->sc_probe.qm * res->sc_probe.n_lay;
    if (n_bits <= 0 || n_bits > 16) n_bits = 8;
    for (int b = 0; b < n_bits; b++) {
        uint8_t ql = (uint8_t)(f2q_clamp(res->sc_probe.llr_descr[b], 3, 8) & 0xFF);
        fprintf(f3, "%02X\n", ql);
    }
    fclose(f3);

    /* 4. rtl_manifest.txt: Testbench metadata & PPA report */
    NrHwPpa ppa;
    nr_estimate_hw_ppa(cfg, res, &ppa);
    snprintf(path, sizeof(path), "%s/rtl_manifest.txt", out_dir);
    FILE *f4 = fopen(path, "w");
    if (!f4) return -1;
    fprintf(f4, "RAT=%s\nMIMO=%dx%d\nMCS=%d\nQM=%d\nTBS=%d\nCRC_OK=%d\nSINR_DB=%.2f\nEVM_PCT=%.2f\nPPA=%s\n",
            cfg->rat_mode ? "4G_LTE" : "5G_NR", cfg->n_rx, res->n_layers_used,
            cfg->mcs, res->qm, res->tbs, res->crc_ok, res->post_sinr_db, res->evm_pct, ppa.summary);
    fclose(f4);
    return 0;
}
