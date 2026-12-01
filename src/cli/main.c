/* src/cli/main.c — em3d-phy-lab 跨平台无头 CLI 与物理层算法实验引擎 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "em3d/scene.h"
#include "em3d/rt3.h"
#include "em3d/channel.h"
#include "em3d/models.h"
#include "em3d/interf.h"
#include "em3d/phy_legacy.h"
#include "em3d/rawce.h"
#include "em3d/ne_engine.h"
#include "em3d/mimo_rx.h"
#include "em3d/pdcch_rx.h"
#include "em3d/nr_phy.h"

static void usage(void) {
    printf(
        "em3d_cli — 3D 电磁射线追踪 + 融合基带 5G NR 物理层算法实验平台\n"
        "用法:\n"
        "  em3d_cli probe [--scene city|indoor|curved|tdl_a|tdl_c] [--freq 3.5] [--rx x,y,z] [--out file.csv]\n"
        "  em3d_cli nr-sweep [--chan awgn|two_ray|tdl_a|tdl_c|city] [--mcs 14] [--prb 12]\n"
        "                    [--ce ideal|ls|dft|lmmse] [--ne ideal|diff|nr_bb]\n"
        "                    [--eq zf|mmse|rml] [--nrx 1|2] [--nlay 1|2] [--mrc 0|1]\n"
        "                    [--harq none|cc|ir] [--retx 1..4] [--qbits 0|4|6|8]\n"
        "                    [--inr -100|10] [--snr start:step:end] [--ntb 40] [--out file.csv]\n"
        "  em3d_cli ce-compare [--ntb 30] [--out file.csv]\n"
        "  em3d_cli ne-color-demo [--ntb 30] [--out file.csv]\n"
        "  em3d_cli harq-compare [--ntb 40] [--out file.csv]\n"
        "  em3d_cli ldpc-quant [--ntb 40] [--out file.csv]\n"
        "  em3d_cli mimo-compare [--ntb 30] [--out file.csv]\n"
        "  em3d_cli pdcch-demo\n"
    );
}

static int parse_ce(const char *s) {
    if (!strcmp(s, "ideal")) return NR_CE_IDEAL;
    if (!strcmp(s, "ls"))    return NR_CE_LS_LINEAR;
    if (!strcmp(s, "dft"))   return NR_CE_DFT;
    return NR_CE_LMMSE;
}
static int parse_ne(const char *s) {
    if (!strcmp(s, "ideal")) return NR_NE_IDEAL;
    if (!strcmp(s, "diff"))  return NR_NE_DMRS_DIFF;
    return NR_NE_NR_BB;
}
static int parse_eq(const char *s) {
    if (!strcmp(s, "zf"))  return MIMO_ALG_ZF;
    if (!strcmp(s, "rml")) return MIMO_ALG_RML;
    return MIMO_ALG_MMSE;
}
static int parse_harq(const char *s) {
    if (!strcmp(s, "cc")) return NR_HARQ_CC;
    if (!strcmp(s, "ir")) return NR_HARQ_IR;
    return NR_HARQ_NONE;
}

static void build_channel(const char *chan_name, double freq_ghz, V3 rx_pos, PathList *pl) {
    if (!strcmp(chan_name, "awgn")) { chan_make_preset(CHAN_PRESET_AWGN, freq_ghz, 1, pl); return; }
    if (!strcmp(chan_name, "two_ray")) { chan_make_preset(CHAN_PRESET_TWO_RAY, freq_ghz, 1, pl); return; }
    if (!strcmp(chan_name, "tdl_a")) { chan_make_preset(CHAN_PRESET_TDL_A_100NS, freq_ghz, 42, pl); return; }
    if (!strcmp(chan_name, "tdl_c")) { chan_make_preset(CHAN_PRESET_TDL_C_300NS, freq_ghz, 42, pl); return; }
    Scene sc;
    scene_init(&sc, 200.0f);
    SceneMode mode = SC_CITY;
    if (!strcmp(chan_name, "indoor")) mode = SC_INDOOR;
    else if (!strcmp(chan_name, "curved")) mode = SC_CURVED;
    scene_generate(&sc, mode, 1001, 0.45f);
    Rt3Cfg rcfg;
    memset(&rcfg, 0, sizeof(rcfg));
    rcfg.tx = v3(40.0f, 40.0f, 22.0f);
    rcfg.freq_ghz = (float)freq_ghz;
    rcfg.tx_dbm = 30.0f; rcfg.tx_gain = 6.0f; rcfg.rx_gain = 0.0f;
    rcfg.nrays = 8000; rcfg.max_ref = 3; rcfg.max_trans = 2;
    rcfg.pol = 0; rcfg.coherent = 1; rcfg.capture = 1.0f;
    rcfg.thresh_db = -55.0f; rcfg.rx_h = rx_pos.z; rcfg.diffraction = 1;
    rt3_probe(&sc, &rcfg, rx_pos, pl);
    scene_free(&sc);
}

static int cmd_probe(int argc, char **argv) {
    const char *scene_name = "city", *out_path = NULL;
    double freq = 3.5;
    V3 rx = v3(115.0f, 95.0f, 1.5f);
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--scene") && i + 1 < argc) scene_name = argv[++i];
        else if (!strcmp(argv[i], "--freq") && i + 1 < argc) freq = atof(argv[++i]);
        else if (!strcmp(argv[i], "--out") && i + 1 < argc) out_path = argv[++i];
        else if (!strcmp(argv[i], "--rx") && i + 1 < argc) {
            float x, y, z;
            if (sscanf(argv[++i], "%f,%f,%f", &x, &y, &z) == 3) rx = v3(x, y, z);
        }
    }
    PathList pl;
    build_channel(scene_name, freq, rx, &pl);
    ChanStats st;
    chan_stats(&pl, &st);
    FILE *fp = out_path ? fopen(out_path, "w") : stdout;
    if (!fp) return 1;
    fprintf(fp, "# scene=%s freq_ghz=%.2f npath=%d has_los=%d total_dbm=%.2f rms_delay_ns=%.2f coh_bw_mhz=%.3f k_factor_db=%.2f tau0_ns=%.2f\n",
            scene_name, freq, st.npath, st.has_los, st.total_dbm, st.rms_delay_ns,
            st.coh_bw_mhz, isfinite(st.k_factor_db) ? st.k_factor_db : -99.0f, pl.tau0_ns);
    fprintf(fp, "path_idx,delay_ns,excess_ns,amp_db,phase_rad,aoa_az_deg,aod_az_deg,nref,ntrans,ndiff\n");
    for (int i = 0; i < pl.n; i++) {
        fprintf(fp, "%d,%.3f,%.3f,%.3f,%.4f,%.2f,%.2f,%d,%d,%d\n",
                i, pl.p[i].delay_ns, pl.p[i].delay_ns - pl.tau0_ns,
                pl.p[i].amp_db, pl.p[i].phase_rad,
                pl.p[i].aoa_az * 180.0 / PI3, pl.p[i].aod_az * 180.0 / PI3,
                pl.p[i].nref, pl.p[i].ntrans, pl.p[i].ndiff);
    }
    if (out_path) fclose(fp);
    return 0;
}

static int cmd_nr_sweep(int argc, char **argv) {
    NrCfg cfg; nr_default_cfg(&cfg);
    const char *chan_name = "tdl_c", *out_path = NULL;
    double snr_start = 0.0, snr_step = 2.0, snr_end = 14.0;
    int n_tb = 30;
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--chan") && i + 1 < argc) chan_name = argv[++i];
        else if (!strcmp(argv[i], "--mcs") && i + 1 < argc) cfg.mcs = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--prb") && i + 1 < argc) cfg.n_prb = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--ce") && i + 1 < argc) cfg.ce_mode = parse_ce(argv[++i]);
        else if (!strcmp(argv[i], "--ne") && i + 1 < argc) cfg.ne_mode = parse_ne(argv[++i]);
        else if (!strcmp(argv[i], "--eq") && i + 1 < argc) cfg.eq_mode = parse_eq(argv[++i]);
        else if (!strcmp(argv[i], "--nrx") && i + 1 < argc) cfg.n_rx = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--nlay") && i + 1 < argc) cfg.n_layers = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--mrc") && i + 1 < argc) cfg.mrc_en = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--harq") && i + 1 < argc) cfg.harq_mode = parse_harq(argv[++i]);
        else if (!strcmp(argv[i], "--retx") && i + 1 < argc) cfg.max_retx = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--qbits") && i + 1 < argc) cfg.ldpc_q_bits = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--inr") && i + 1 < argc) cfg.interf_inr_db = atof(argv[++i]);
        else if (!strcmp(argv[i], "--ntb") && i + 1 < argc) n_tb = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--out") && i + 1 < argc) out_path = argv[++i];
        else if (!strcmp(argv[i], "--snr") && i + 1 < argc) sscanf(argv[++i], "%lf:%lf:%lf", &snr_start, &snr_step, &snr_end);
    }
    PathList pl;
    build_channel(chan_name, 3.5, v3(115.0f, 95.0f, 1.5f), &pl);
    FILE *fp = out_path ? fopen(out_path, "w") : stdout;
    if (!fp) return 1;
    fprintf(fp, "snr_db,bler,ber,throughput_mbps,ce_mse_db,ne_est_var,avg_iters,tbs\n");
    for (double s = snr_start; s <= snr_end + 1e-9; s += snr_step) {
        cfg.snr_db = s;
        NrResult res;
        if (nr_run_avg(&cfg, &pl, n_tb, &res) == 0) {
            fprintf(fp, "%.2f,%.5f,%.6f,%.3f,%.2f,%.6f,%.2f,%d\n",
                    s, res.bler, res.ber, res.throughput_mbps,
                    res.ce_mse_db, res.ne_est_var, res.avg_iters, res.tbs);
        }
    }
    if (out_path) fclose(fp);
    return 0;
}

static int cmd_ce_compare(int argc, char **argv) {
    int n_tb = 30; const char *out_path = NULL;
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--ntb") && i + 1 < argc) n_tb = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--out") && i + 1 < argc) out_path = argv[++i];
    }
    PathList pl; chan_make_preset(CHAN_PRESET_TDL_C_300NS, 3.5, 42, &pl);
    FILE *fp = out_path ? fopen(out_path, "w") : stdout;
    if (!fp) return 1;
    fprintf(fp, "snr_db,ideal_bler,lmmse_bler,dft_bler,ls_bler,lmmse_mse_db,dft_mse_db,ls_mse_db\n");
    for (double s = 2.0; s <= 16.01; s += 2.0) {
        NrCfg c; nr_default_cfg(&c);
        c.mcs = 12; c.n_prb = 12; c.snr_db = s; c.ne_mode = NR_NE_NR_BB;
        NrResult r_id, r_lm, r_df, r_ls;
        c.ce_mode = NR_CE_IDEAL;     nr_run_avg(&c, &pl, n_tb, &r_id);
        c.ce_mode = NR_CE_LMMSE;     nr_run_avg(&c, &pl, n_tb, &r_lm);
        c.ce_mode = NR_CE_DFT;       nr_run_avg(&c, &pl, n_tb, &r_df);
        c.ce_mode = NR_CE_LS_LINEAR; nr_run_avg(&c, &pl, n_tb, &r_ls);
        fprintf(fp, "%.1f,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f\n",
                s, r_id.bler, r_lm.bler, r_df.bler, r_ls.bler,
                r_lm.ce_mse_db, r_df.ce_mse_db, r_ls.ce_mse_db);
    }
    if (out_path) fclose(fp);
    return 0;
}

static int cmd_ne_color_demo(int argc, char **argv) {
    int n_tb = 30; const char *out_path = NULL;
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--ntb") && i + 1 < argc) n_tb = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--out") && i + 1 < argc) out_path = argv[++i];
    }
    PathList pl; chan_make_preset(CHAN_PRESET_TDL_A_100NS, 3.5, 99, &pl);
    FILE *fp = out_path ? fopen(out_path, "w") : stdout;
    if (!fp) return 1;
    fprintf(fp, "snr_db,mrc_bler,fused_irc_bler,ideal_irc_bler,mrc_tput,fused_irc_tput\n");
    for (double s = -2.0; s <= 12.01; s += 2.0) {
        NrCfg c; nr_default_cfg(&c);
        c.mcs = 10; c.n_prb = 12; c.n_rx = 2; c.n_layers = 1;
        c.snr_db = s; c.interf_inr_db = 10.0; c.interf_aoa_rad = 0.85;
        c.ce_mode = NR_CE_LMMSE;
        NrResult r_mrc, r_irc, r_id;
        c.ne_mode = NR_NE_NR_BB; c.mrc_en = 1; nr_run_avg(&c, &pl, n_tb, &r_mrc);
        c.ne_mode = NR_NE_NR_BB; c.mrc_en = 0; nr_run_avg(&c, &pl, n_tb, &r_irc);
        c.ne_mode = NR_NE_IDEAL;     c.mrc_en = 0; nr_run_avg(&c, &pl, n_tb, &r_id);
        fprintf(fp, "%.1f,%.4f,%.4f,%.4f,%.3f,%.3f\n",
                s, r_mrc.bler, r_irc.bler, r_id.bler, r_mrc.throughput_mbps, r_irc.throughput_mbps);
    }
    if (out_path) fclose(fp);
    return 0;
}

static int cmd_harq_compare(int argc, char **argv) {
    int n_tb = 40; const char *out_path = NULL;
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--ntb") && i + 1 < argc) n_tb = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--out") && i + 1 < argc) out_path = argv[++i];
    }
    PathList pl; chan_make_preset(CHAN_PRESET_AWGN, 3.5, 7, &pl);
    FILE *fp = out_path ? fopen(out_path, "w") : stdout;
    if (!fp) return 1;
    fprintf(fp, "snr_db,no_harq_bler,cc_bler,ir_bler,no_harq_tput,cc_tput,ir_tput\n");
    for (double s = -2.0; s <= 10.01; s += 1.5) {
        NrCfg c; nr_default_cfg(&c);
        c.mcs = 15; c.n_prb = 8; c.snr_db = s; c.ce_mode = NR_CE_IDEAL; c.ne_mode = NR_NE_IDEAL;
        NrResult r1, rcc, rir;
        c.harq_mode = NR_HARQ_NONE; c.max_retx = 1; nr_run_avg(&c, &pl, n_tb, &r1);
        c.harq_mode = NR_HARQ_CC;   c.max_retx = 4; nr_run_avg(&c, &pl, n_tb, &rcc);
        c.harq_mode = NR_HARQ_IR;   c.max_retx = 4; nr_run_avg(&c, &pl, n_tb, &rir);
        fprintf(fp, "%.1f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f\n",
                s, r1.bler, rcc.bler, rir.bler,
                r1.throughput_mbps, rcc.throughput_mbps, rir.throughput_mbps);
    }
    if (out_path) fclose(fp);
    return 0;
}

static int cmd_ldpc_quant(int argc, char **argv) {
    int n_tb = 40; const char *out_path = NULL;
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--ntb") && i + 1 < argc) n_tb = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--out") && i + 1 < argc) out_path = argv[++i];
    }
    PathList pl; chan_make_preset(CHAN_PRESET_AWGN, 3.5, 11, &pl);
    FILE *fp = out_path ? fopen(out_path, "w") : stdout;
    if (!fp) return 1;
    fprintf(fp, "snr_db,float_bler,q8_bler,q6_bler,q4_bler\n");
    for (double s = 1.0; s <= 8.01; s += 1.0) {
        NrCfg c; nr_default_cfg(&c);
        c.mcs = 12; c.n_prb = 8; c.snr_db = s; c.ce_mode = NR_CE_IDEAL; c.ne_mode = NR_NE_IDEAL;
        NrResult rf, r8, r6, r4;
        c.ldpc_q_bits = 0;                 nr_run_avg(&c, &pl, n_tb, &rf);
        c.ldpc_q_bits = 8; c.ldpc_q_frac=3; nr_run_avg(&c, &pl, n_tb, &r8);
        c.ldpc_q_bits = 6; c.ldpc_q_frac=2; nr_run_avg(&c, &pl, n_tb, &r6);
        c.ldpc_q_bits = 4; c.ldpc_q_frac=1; nr_run_avg(&c, &pl, n_tb, &r4);
        fprintf(fp, "%.1f,%.4f,%.4f,%.4f,%.4f\n", s, rf.bler, r8.bler, r6.bler, r4.bler);
    }
    if (out_path) fclose(fp);
    return 0;
}

static int cmd_mimo_compare(int argc, char **argv) {
    int n_tb = 30; const char *out_path = NULL;
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--ntb") && i + 1 < argc) n_tb = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--out") && i + 1 < argc) out_path = argv[++i];
    }
    PathList pl; chan_make_preset(CHAN_PRESET_TDL_A_100NS, 3.5, 77, &pl);
    FILE *fp = out_path ? fopen(out_path, "w") : stdout;
    if (!fp) return 1;
    fprintf(fp, "snr_db,zf_bler,mmse_bler,rml_bler,zf_tput,mmse_tput,rml_tput\n");
    for (double s = 4.0; s <= 18.01; s += 2.0) {
        NrCfg c; nr_default_cfg(&c);
        c.mcs = 12; c.n_prb = 8; c.n_rx = 2; c.n_layers = 2;
        c.snr_db = s; c.ce_mode = NR_CE_IDEAL; c.ne_mode = NR_NE_IDEAL;
        NrResult rzf, rmm, rrml;
        c.eq_mode = MIMO_ALG_ZF;   nr_run_avg(&c, &pl, n_tb, &rzf);
        c.eq_mode = MIMO_ALG_MMSE; nr_run_avg(&c, &pl, n_tb, &rmm);
        c.eq_mode = MIMO_ALG_RML;  nr_run_avg(&c, &pl, n_tb, &rrml);
        fprintf(fp, "%.1f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f\n",
                s, rzf.bler, rmm.bler, rrml.bler,
                rzf.throughput_mbps, rmm.throughput_mbps, rrml.throughput_mbps);
    }
    if (out_path) fclose(fp);
    return 0;
}

static int cmd_pdcch_demo(void) {
    PdcchCoreset cst = { 0, 32, 1, 6, 1, 2, 0 };
    int yp = pdcch_hash_y(0, 1, 0);
    PdcchCandi cands[5];
    memset(cands, 0, sizeof(cands));
    cands[0].ss_id = 0; cands[0].al = 4; cands[0].cce_start = pdcch_candi_cce_start(32, 4, 0, 1, 0, 0);
    for (int m = 0; m < 4; m++) {
        cands[1 + m].ss_id = 1; cands[1 + m].is_uss = 1; cands[1 + m].al = 1;
        cands[1 + m].cce_start = pdcch_candi_cce_start(32, 1, m, 4, yp, 0);
    }
    PdcchCceEntry tbl[PDCCH_MAX_CCE];
    int saved = 0;
    int n_uniq = pdcch_build_non_ovlp_cce(&cst, cands, 5, tbl, &saved);
    printf("{\"Yp\":%d,\"unique_cce\":%d,\"saved_cce_ops\":%d,\"cce_list\":[", yp, n_uniq, saved);
    for (int i = 0; i < n_uniq; i++) printf("%s%d", i ? "," : "", tbl[i].cce_idx);
    printf("]}\n");
    return 0;
}

int main(int argc, char **argv) {
    if (argc < 2) { usage(); return 0; }
    if (!strcmp(argv[1], "probe"))         return cmd_probe(argc, argv);
    if (!strcmp(argv[1], "nr-sweep"))      return cmd_nr_sweep(argc, argv);
    if (!strcmp(argv[1], "ce-compare"))    return cmd_ce_compare(argc, argv);
    if (!strcmp(argv[1], "ne-color-demo")) return cmd_ne_color_demo(argc, argv);
    if (!strcmp(argv[1], "harq-compare"))  return cmd_harq_compare(argc, argv);
    if (!strcmp(argv[1], "ldpc-quant"))    return cmd_ldpc_quant(argc, argv);
    if (!strcmp(argv[1], "mimo-compare"))  return cmd_mimo_compare(argc, argv);
    if (!strcmp(argv[1], "pdcch-demo"))    return cmd_pdcch_demo();
    usage();
    return 1;
}
