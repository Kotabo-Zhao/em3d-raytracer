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
#include "em3d/json.h"
#include "em3d/nr_grid.h"
#include "em3d/chan38901.h"
#include "em3d/nr_rx.h"
#include "em3d/nr_rf.h"
#include "em3d/fxp.h"
#include "em3d/nr_sls.h"
#include "em3d/edu.h"
#include "em3d/anim.h"
#include "em3d/npy.h"
#include "em3d/platform.h"
#include <stdint.h>
#include <errno.h>
#if defined(_WIN32)
#include <direct.h>
#define em3d_mkdir(p) _mkdir(p)
#else
#include <sys/stat.h>
#define em3d_mkdir(p) mkdir((p), 0755)
#endif

static void usage(void) {
    printf(
        "em3d_cli — 3D 电磁射线追踪 + 融合基带 5G NR 物理层算法实验平台 (git %s)\n"
        "用法:\n"
        "  em3d_cli probe [--scene city|indoor|curved|tdl_a|tdl_c|tdl-a..e|cdl-a..e] [--ds 300] [--freq 3.5] [--rx x,y,z] [--out file.csv]\n"
        "  em3d_cli nr-sweep [--chan awgn|two_ray|tdl_a|tdl_c|city|tdl-a..e|cdl-a..e] [--ds 300] [--mcs 14] [--prb 12]\n"
        "                    [--ce ideal|ls|dft|lmmse] [--ne ideal|diff|nr_bb]\n"
        "                    [--eq zf|mmse|rml] [--nrx 1|2] [--nlay 1|2] [--mrc 0|1]\n"
        "                    [--harq none|cc|ir] [--retx 1..4] [--qbits 0|4|6|8]\n"
        "                    [--inr -100|10] [--snr start:step:end] [--ntb 40] [--out file.csv]\n"
        "                    [--min-err N --max-tb M]   停止规则: 每点至少 ntb 个 TB, 之后错误数 >= N 或 TB 数 >= M 即停\n"
        "                    [--dump DIR]               每个 SNR 点把第 0 个 TB 的 CE/均衡/LLR 探针写成 DIR/snr_<x>/*.npy\n"
        "  em3d_cli ce-compare [--ntb 30] [--out file.csv]\n"
        "  em3d_cli ne-color-demo [--ntb 30] [--out file.csv]\n"
        "  em3d_cli harq-compare [--ntb 40] [--out file.csv]\n"
        "  em3d_cli ldpc-quant [--ntb 40] [--out file.csv]\n"
        "  em3d_cli mimo-compare [--ntb 30] [--out file.csv]\n"
        "  em3d_cli pdcch-demo\n"
        "  em3d_cli chan-model [--chan tdl-a..e|cdl-a..e] [--ds 300] [--fd 100]   TR 38.901 抽头/簇/射线表 + 时变衰落自相关 vs J0\n"
        "  em3d_cli pathloss [--scen uma|umi|rma|inh_mixed|inh_open] [--freq 3.5]  TR 38.901 路损/LOS 概率/阴影/O2I 随距离\n"
        "  em3d_cli sync-sweep [--chan awgn|tdl-a..e] [--snr -12:3:9] [--trials 100] [--cfo-max 5000]  冷启动小区搜索捕获率-SNR\n"
        "  em3d_cli ce-stats [--chan ...] [--snr 0:5:20] [--ntb 20]    LS/DFT/LMMSE 信道估计 NMSE 均值/标准差/分位数\n"
        "  em3d_cli olla [--chan ...] [--target 0.1] [--step 0.5] [--bias 3] [--ntb 300]  外环链路自适应逐 TB 轨迹\n"
        "  em3d_cli rf-chain [--bo 6:2:16] [--dpd off|on|both] [--dpd-iter 2] [--prb 24] [--osr 4] [--pn none|lo-3.5GHz|lo-28GHz|free-running]\n"
        "                    [--iq-gain dB] [--iq-phase deg] [--dc re,im] [--sfo ppm] [--comp] [--psd 512]\n"
        "                    发射机 PA(记忆多项式)+ILA DPD / 相噪 / IQ / DC / SFO: EVM、ACLR、限幅率随回退; --psd 改为输出首个回退点的频谱\n"
        "  em3d_cli fx-table [--prb 273] [--layers 2] [--iter 8] [--clk 500]   定点位宽表 + 每时隙复杂度/时延/时钟占用预算\n"
        "  em3d_cli fx-vectors --dir DIR [--module all|fft|cnu|cordic|llr|mmse2x2|cic|crc|scrambler] [--n 256]\n"
        "                    bit-true 激励/期望输出 (.vec, Verilog $readmemh 可读)\n"
        "  em3d_cli fx-loss [--chan ...] [--snr 6:0.5:12] [--ntb 30] [--adc 10] [--qbits 6] [--qfrac 2] [--target 0.1]\n"
        "                    浮点 vs 定点档 (ADC + RAWCE 定点 + LLR S(8,3) + LDPC 定点) BLER 曲线与目标 BLER 处的实现损耗\n"
        "  em3d_cli sls [--rings 1|2] [--no-wrap] [--isd 500] [--ue 10] [--tilt 12] [--freq 3.5] [--prb 52] [--indoor 0.8]\n"
        "                    [--sched rr|pf|maxci|all] [--tti 400] [--sb 13] [--speed 3] [--cqi-delay 2] [--no-olla] [--geo] [--per-ue]\n"
        "                    [--tilt-sweep 0:2:20 --obj edge|mean|geo]\n"
        "                    系统级: 19/7 站 wrap-around, 38.901 UMa, RSRP 关联, 几何 SINR, RR/PF/MaxCI 子带调度 + EESM/OLLA;\n"
        "                    输出 SINR/吞吐分位数与 5%% 边缘吞吐; --per-ue 每 UE 一行 (画 CDF); --tilt-sweep 下倾扫描选最优 (网规闭环)\n"
        "  em3d_cli edu modules|problems|run|slots|template|grade ...   教学平台: 课程模块/排障题库/学员插槽/一键评分 (em3d_cli edu help)\n"
        "  em3d_cli anim list|run|replay|vcd ...                         动画引擎: 引擎驱动的动画 → JSON 帧 / 单文件 HTML 播放器, RTL VCD 导入 (em3d_cli anim help)\n"
        "  em3d_cli nr-grid [--l0 2|3] [--add-pos 0..3] [--dmrs-type 1|2] [--slot N] [--dump DIR]\n"
        "                    时隙 PDSCH 资源网格 (DM-RS/PT-RS/数据 RE 统计, 每符号 CP); 使用 NrCfg 的 n_prb/scs_khz/n_sym/n_id/ptrs_en;\n"
        "                    --dump 写 DIR/grid_type.npy (u8 [14,12·n_prb]) 与 DIR/tx_slot.npy (c64 时域样点)\n"
        "  em3d_cli config-schema                       列出 NrCfg 全部字段与默认值 (JSON)\n"
        "通用选项 (所有命令):\n"
        "  --config run.json      从配置文件读取命令参数 (\"run\") 与 NrCfg 字段 (\"nr\"); 之后的命令行选项覆盖文件\n"
        "  --set key=value        覆盖任意 NrCfg 字段, 如 --set ldpc_max_iter=8 --set ce_mode=dft\n"
        "  --seed N               随机种子 (同 --set seed=N)\n"
        "  --out -                输出到 stdout (覆盖配置文件里的 out)\n"
        "  --save-config out.json 写出最终生效的完整配置; 之后 em3d_cli --config out.json 可逐字节复现本次输出\n"
        "每份 CSV 第一行是 '# em3d git=... command=... cfg_hash=... seed=... config={...}' 元数据。\n",
        em3d_git_hash());
}

/* ---------------- 运行配置: 命令参数 (run) + NrCfg (nr) ----------------
 * 一个配置文件 = {"em3d_config": 1, "command": "...", "run": {...}, "nr": {...}}
 * "run" 的字段由下表描述; "nr" 的字段由 nr_cfg.c 的字段表描述。
 * 结果只取决于 command + run(除 out/dump) + nr, cfg_hash 就是对这三者规范化文本的 FNV-1a 64。 */
typedef struct {
    char     command[32];
    char     chan[32];        /* probe: 场景名; 其他命令: 信道名 */
    double   freq_ghz;
    double   rx[3];
    int      chan_seed;       /* TDL 预设信道的随机种子 */
    int      scene_seed;      /* 射线追踪场景生成种子 */
    double   snr[3];          /* start, step, end */
    int      ntb;
    int      min_err;         /* 0 = 关闭停止规则 */
    int      max_tb;
    int      grid_l0, grid_add_pos, grid_dmrs_type, grid_slot;   /* nr-grid: DM-RS 映射类型 A 参数与时隙号 */
    double   ds_ns;           /* TR 38.901 TDL/CDL 时延扩展 (--chan tdl-x / cdl-x) */
    double   fd_hz;           /* chan-model: 最大多普勒频移 */
    double   cfo_max_hz;      /* sync-sweep: 随机 CFO 范围 ±cfo_max_hz */
    double   olla_target, olla_step_db, olla_bias_db;   /* olla: 目标 BLER, 步长, SINR 估计偏置 */
    double   rf_bo[3];        /* rf-chain: PA 回退扫描 start:step:end (dB, 相对 DAC 满幅) */
    int      rf_prb, rf_osr, rf_dpd, rf_dpd_iter, rf_pn;     /* rf_dpd: 0 关 / 1 开 / 2 对比; rf_pn: -1 无, 0..2 模板 */
    double   rf_iq_gain_db, rf_iq_phase_deg, rf_dc_re, rf_dc_im, rf_sfo_ppm;
    int      rf_comp, rf_psd;     /* rf_comp: 开 SFO+CPE 补偿; rf_psd > 0: 改为输出 rf_bo[0] 处的 PSD (点数) */
    int      fx_adc_bits, fx_q_bits, fx_q_frac;   /* fx-loss: 定点档 (ADC / LDPC 信道 LLR 位宽 / 小数位), 另开 RAWCE 定点 + LLR S(8,3) */
    double   fx_target;           /* fx-loss: 比较实现损耗的 BLER 目标 */
    int      fx_layers, fx_iter;  /* fx-table: 层数, LDPC 迭代 */
    double   fx_clk_mhz;          /* fx-table: 时钟 */
    char     fx_module[16];       /* fx-vectors: 模块名或 all */
    int      fx_n;                /* fx-vectors: 向量长度 */
    int      sls_rings, sls_wrap, sls_ue, sls_prb, sls_sched, sls_tti, sls_sb, sls_cqi_delay, sls_olla, sls_geo, sls_per_ue, sls_obj;
    double   sls_isd, sls_tilt, sls_indoor, sls_speed;   /* sls: 系统级 (sls_sched: 0 RR / 1 PF / 2 MaxCI / 3 全部) */
    double   sls_sweep[3];        /* sls --tilt-sweep start:step:end (sweep[1] = 0 表示不扫) */
    char     out[512];
    char     dump[512];
} RunCfg;

typedef struct { const char *name; char kind; size_t off; size_t cap; int hashed; } RunField; /* kind: s/d/i/3(double[3]) */
#define RS(n, h) { #n, 's', offsetof(RunCfg, n), sizeof(((RunCfg *)0)->n), h }
#define RD_(n)   { #n, 'd', offsetof(RunCfg, n), 0, 1 }
#define RI_(n)   { #n, 'i', offsetof(RunCfg, n), 0, 1 }
#define R3(n)    { #n, '3', offsetof(RunCfg, n), 0, 1 }
static const RunField k_run_fields[] = {
    RS(chan, 1), RD_(freq_ghz), R3(rx), RI_(chan_seed), RI_(scene_seed),
    R3(snr), RI_(ntb), RI_(min_err), RI_(max_tb),
    RI_(grid_l0), RI_(grid_add_pos), RI_(grid_dmrs_type), RI_(grid_slot), RD_(ds_ns), RD_(fd_hz), RD_(cfo_max_hz),
    RD_(olla_target), RD_(olla_step_db), RD_(olla_bias_db),
    R3(rf_bo), RI_(rf_prb), RI_(rf_osr), RI_(rf_dpd), RI_(rf_dpd_iter), RI_(rf_pn), RD_(rf_iq_gain_db), RD_(rf_iq_phase_deg),
    RD_(rf_dc_re), RD_(rf_dc_im), RD_(rf_sfo_ppm), RI_(rf_comp), RI_(rf_psd),
    RI_(fx_adc_bits), RI_(fx_q_bits), RI_(fx_q_frac), RD_(fx_target), RI_(fx_layers), RI_(fx_iter), RD_(fx_clk_mhz), RS(fx_module, 1), RI_(fx_n),
    RI_(sls_rings), RI_(sls_wrap), RI_(sls_ue), RI_(sls_prb), RI_(sls_sched), RI_(sls_tti), RI_(sls_sb), RI_(sls_cqi_delay), RI_(sls_olla),
    RI_(sls_geo), RI_(sls_per_ue), RI_(sls_obj), RD_(sls_isd), RD_(sls_tilt), RD_(sls_indoor), RD_(sls_speed), R3(sls_sweep),
    RS(out, 0), RS(dump, 0),
};
#define N_RUN_FIELDS ((int)(sizeof(k_run_fields) / sizeof(k_run_fields[0])))

static RunCfg g_run;
static NrCfg  g_nr;

static void run_defaults(const char *cmd) {
    memset(&g_run, 0, sizeof(g_run));
    snprintf(g_run.command, sizeof(g_run.command), "%s", cmd);
    snprintf(g_run.chan, sizeof(g_run.chan), "%s", !strcmp(cmd, "probe") ? "city" : "tdl_c");
    g_run.freq_ghz = 3.5;
    g_run.rx[0] = 115.0; g_run.rx[1] = 95.0; g_run.rx[2] = 1.5;
    g_run.chan_seed = 42;
    g_run.scene_seed = 1001;
    g_run.snr[0] = 0.0; g_run.snr[1] = 2.0; g_run.snr[2] = 14.0;
    g_run.ds_ns = 300.0; g_run.fd_hz = 100.0; g_run.cfo_max_hz = 5000.0;
    g_run.olla_target = 0.1; g_run.olla_step_db = 0.5; g_run.olla_bias_db = 3.0;
    g_run.rf_bo[0] = 6.0; g_run.rf_bo[1] = 2.0; g_run.rf_bo[2] = 16.0;
    g_run.rf_prb = 24; g_run.rf_osr = 4; g_run.rf_dpd = 2; g_run.rf_dpd_iter = 2; g_run.rf_pn = -1;
    g_run.fx_adc_bits = 10; g_run.fx_q_bits = 6; g_run.fx_q_frac = 2; g_run.fx_target = 0.1;
    g_run.fx_layers = 2; g_run.fx_iter = 8; g_run.fx_clk_mhz = 500.0; snprintf(g_run.fx_module, sizeof(g_run.fx_module), "all"); g_run.fx_n = 256;
    {
        NrSlsCfg d; nr_sls_default(&d);
        g_run.sls_rings = d.n_rings; g_run.sls_wrap = d.wrap; g_run.sls_ue = d.ue_per_cell; g_run.sls_prb = d.n_prb;
        g_run.sls_sched = 3; g_run.sls_tti = d.n_tti; g_run.sls_sb = d.n_sb; g_run.sls_cqi_delay = d.cqi_delay; g_run.sls_olla = d.olla;
        g_run.sls_isd = d.isd_m; g_run.sls_tilt = d.tilt_deg; g_run.sls_indoor = d.indoor_frac; g_run.sls_speed = d.speed_kmh;
    }
    if (!strcmp(cmd, "fx-loss")) { g_run.snr[0] = 6.0; g_run.snr[1] = 0.5; g_run.snr[2] = 12.0; }
    if (!strcmp(cmd, "sync-sweep")) { g_run.snr[0] = -12.0; g_run.snr[1] = 3.0; g_run.snr[2] = 9.0; g_run.ntb = 100; }
    if (!strcmp(cmd, "ce-stats")) { g_run.snr[0] = 0.0; g_run.snr[1] = 5.0; g_run.snr[2] = 20.0; g_run.ntb = 20; }
    if (!strcmp(cmd, "olla")) { g_run.ntb = 300; }
    if (!strcmp(cmd, "pathloss")) snprintf(g_run.chan, sizeof(g_run.chan), "uma");
    if (!strcmp(cmd, "chan-model")) snprintf(g_run.chan, sizeof(g_run.chan), "tdl-c");
    g_run.grid_l0 = 2; g_run.grid_add_pos = 1; g_run.grid_dmrs_type = 1; g_run.grid_slot = 0;
    g_run.ntb = !strcmp(cmd, "harq-compare") || !strcmp(cmd, "ldpc-quant") ? 40 : 30;
    nr_default_cfg(&g_nr);
}

static int run_from_json(const Em3dJsonNode *obj, char *err, size_t cap) {
    if (obj->type != EM3D_JSON_OBJECT) { snprintf(err, cap, "\"run\" must be an object"); return -1; }
    for (const Em3dJsonNode *c = obj->child; c; c = c->next) {
        const RunField *f = NULL;
        for (int i = 0; i < N_RUN_FIELDS; i++) if (!strcmp(k_run_fields[i].name, c->key)) f = &k_run_fields[i];
        if (!f) { snprintf(err, cap, "%d:%d: unknown run field \"%s\"", c->line, c->col, c->key); return -1; }
        char *base = (char *)&g_run + f->off;
        if (f->kind == 's') {
            if (c->type == EM3D_JSON_NULL) { base[0] = 0; continue; }
            if (c->type != EM3D_JSON_STRING || strlen(c->str) >= f->cap) { snprintf(err, cap, "%d:%d: run.%s: expected a string", c->line, c->col, f->name); return -1; }
            memcpy(base, c->str, strlen(c->str) + 1);
        } else if (f->kind == 'd') {
            if (c->type != EM3D_JSON_NUMBER) { snprintf(err, cap, "%d:%d: run.%s: expected a number", c->line, c->col, f->name); return -1; }
            memcpy(base, &c->num, sizeof(double));
        } else if (f->kind == 'i') {
            if (c->type != EM3D_JSON_NUMBER || !c->is_int || c->ival < -2147483647LL || c->ival > 2147483647LL) { snprintf(err, cap, "%d:%d: run.%s: expected an integer", c->line, c->col, f->name); return -1; }
            int v = (int)c->ival; memcpy(base, &v, sizeof(int));
        } else {
            if (c->type != EM3D_JSON_ARRAY || c->n_child != 3) { snprintf(err, cap, "%d:%d: run.%s: expected an array of 3 numbers", c->line, c->col, f->name); return -1; }
            double v[3]; int k = 0;
            for (const Em3dJsonNode *e = c->child; e; e = e->next) {
                if (e->type != EM3D_JSON_NUMBER) { snprintf(err, cap, "%d:%d: run.%s: expected numbers", e->line, e->col, f->name); return -1; }
                v[k++] = e->num;
            }
            memcpy(base, v, sizeof(v));
        }
    }
    return 0;
}

static int load_config(const char *path, const char *cmd) {
    char err[256];
    Em3dJson *doc = em3d_json_parse_file(path, err, sizeof(err));
    if (!doc) { fprintf(stderr, "em3d_cli: %s: %s\n", path, err); return -1; }
    const Em3dJsonNode *root = em3d_json_root(doc);
    int rc = 0;
    if (root->type != EM3D_JSON_OBJECT) { snprintf(err, sizeof(err), "top level must be an object"); rc = -1; }
    for (const Em3dJsonNode *c = rc ? NULL : root->child; c && !rc; c = c->next) {
        if (!strcmp(c->key, "em3d_config")) {
            if (c->type != EM3D_JSON_NUMBER || c->num != 1.0) { snprintf(err, sizeof(err), "unsupported em3d_config version (expected 1)"); rc = -1; }
        } else if (!strcmp(c->key, "command")) {
            if (c->type != EM3D_JSON_STRING || strcmp(c->str, cmd)) {
                snprintf(err, sizeof(err), "config is for command \"%s\", not \"%s\"", c->type == EM3D_JSON_STRING ? c->str : "?", cmd); rc = -1;
            }
        } else if (!strcmp(c->key, "run")) {
            rc = run_from_json(c, err, sizeof(err));
        } else if (!strcmp(c->key, "nr")) {
            rc = nr_cfg_from_json(&g_nr, c, err, sizeof(err));
        } else if (!strcmp(c->key, "meta")) {
            /* 输出时写入的信息字段 (git 等), 读入时忽略 */
        } else {
            snprintf(err, sizeof(err), "%d:%d: unknown top-level key \"%s\"", c->line, c->col, c->key); rc = -1;
        }
    }
    if (rc) fprintf(stderr, "em3d_cli: %s: %s\n", path, err);
    em3d_json_free(doc);
    return rc;
}

/* 规范化输出完整配置。include_paths=0 时省略 out/dump (用于哈希) */
static size_t config_to_json(char *buf, size_t cap, int include_paths, int pretty) {
    size_t n = 0;
#define AP(...) do { int k_ = snprintf(buf + (n < cap ? n : cap), n < cap ? cap - n : 0, __VA_ARGS__); if (k_ > 0) n += (size_t)k_; } while (0)
    const char *nl = pretty ? "\n" : "", *i1 = pretty ? "  " : "", *i2 = pretty ? "    " : "", *sp = pretty ? " " : "";
    AP("{%s%s\"em3d_config\":%s1,%s%s\"command\":%s\"%s\",%s%s\"run\":%s{%s", nl, i1, sp, nl, i1, sp, g_run.command, nl, i1, sp, nl);
    int first = 1;
    for (int i = 0; i < N_RUN_FIELDS; i++) {
        const RunField *f = &k_run_fields[i];
        if (!f->hashed && !include_paths) continue;
        const char *base = (const char *)&g_run + f->off;
        AP("%s%s%s\"%s\":%s", first ? "" : ",", first ? "" : nl, i2, f->name, sp);
        first = 0;
        char t[3][64];
        if (f->kind == 's') {
            AP("\"");
            for (const char *q = base; *q; q++) {
                if (*q == '"' || *q == '\\') AP("\\%c", *q);
                else if ((unsigned char)*q < 0x20) AP("\\u%04x", (unsigned)(unsigned char)*q);
                else AP("%c", *q);
            }
            AP("\"");
        } else if (f->kind == 'd') { double v; memcpy(&v, base, sizeof(v)); em3d_fmt_double(t[0], sizeof(t[0]), v); AP("%s", t[0]); }
        else if (f->kind == 'i') { int v; memcpy(&v, base, sizeof(v)); AP("%d", v); }
        else {
            double v[3]; memcpy(v, base, sizeof(v));
            for (int k = 0; k < 3; k++) em3d_fmt_double(t[k], sizeof(t[k]), v[k]);
            AP("[%s,%s%s,%s%s]", t[0], sp, t[1], sp, t[2]);
        }
    }
    AP("%s%s},%s%s\"nr\":%s", nl, i1, nl, i1, sp);
    size_t m = nr_cfg_to_json(&g_nr, buf + (n < cap ? n : cap), n < cap ? cap - n : 0, pretty ? "    " : NULL);
    n += m;
    if (pretty && n < cap) {
        /* nr 对象的右括号缩进到二级 */
        if (n >= 1 && buf[n - 1] == '}') { buf[n - 1] = 0; n--; AP("  }"); }
    }
    AP("%s}%s", nl, pretty ? "\n" : "");
#undef AP
    return n;
}

static char g_cfg_compact[16384];
static uint64_t g_cfg_hash;

/* 解析通用选项 (--config 必须先于其他选项生效, 所以单独扫描一遍) */
static int common_pre(int argc, char **argv, const char *cmd) {
    run_defaults(cmd);
    for (int i = 2; i < argc; i++)
        if (!strcmp(argv[i], "--config") && i + 1 < argc)
            if (load_config(argv[++i], cmd)) return -1;
    return 0;
}

/* 每个命令都识别的选项; 已消费返回 1, 错误返回 -1 */
static int common_opt(int argc, char **argv, int *i) {
    const char *a = argv[*i];
    if (!strcmp(a, "--config") && *i + 1 < argc) { (*i)++; return 1; }
    if (!strcmp(a, "--save-config") && *i + 1 < argc) { (*i)++; return 1; }
    if (!strcmp(a, "--seed") && *i + 1 < argc) {
        if (nr_cfg_set_str(&g_nr, "seed", argv[++(*i)])) { fprintf(stderr, "em3d_cli: bad --seed\n"); return -1; }
        return 1;
    }
    if (!strcmp(a, "--set") && *i + 1 < argc) {
        char kv[256]; snprintf(kv, sizeof(kv), "%s", argv[++(*i)]);
        char *eq = strchr(kv, '=');
        if (!eq) { fprintf(stderr, "em3d_cli: --set expects key=value\n"); return -1; }
        *eq = 0;
        if (nr_cfg_set_str(&g_nr, kv, eq + 1)) { fprintf(stderr, "em3d_cli: --set %s=%s: unknown field or bad value\n", kv, eq + 1); return -1; }
        return 1;
    }
    if (!strcmp(a, "--out") && *i + 1 < argc) { snprintf(g_run.out, sizeof(g_run.out), "%s", argv[++(*i)]); return 1; }
    if (!strcmp(a, "--ntb") && *i + 1 < argc) { g_run.ntb = atoi(argv[++(*i)]); return 1; }
    return 0;
}

/* 选项解析完毕后: 写 --save-config, 计算配置哈希 */
static int common_post(int argc, char **argv) {
    char *tmp = (char *)malloc(32768);
    if (!tmp) return -1;
    size_t n = config_to_json(tmp, 32768, 0, 0);
    g_cfg_hash = em3d_hash64(tmp, n < 32768 ? n : 32767);
    config_to_json(g_cfg_compact, sizeof(g_cfg_compact), 0, 0);   /* 元数据里不写 out/dump 路径 */
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--save-config") && i + 1 < argc) {
            FILE *f = fopen(argv[i + 1], "w");
            if (!f) { fprintf(stderr, "em3d_cli: cannot write %s\n", argv[i + 1]); free(tmp); return -1; }
            config_to_json(tmp, 32768, 1, 1);
            fputs(tmp, f);
            fclose(f);
        }
    }
    free(tmp);
    return 0;
}

static void write_meta(FILE *fp) {
    fprintf(fp, "# em3d git=%s command=%s cfg_hash=%016llx seed=%llu config=%s\n",
            em3d_git_hash(), g_run.command, (unsigned long long)g_cfg_hash,
            (unsigned long long)g_nr.seed, g_cfg_compact);
}

static FILE *open_out(void) {
    FILE *fp = (g_run.out[0] && strcmp(g_run.out, "-")) ? fopen(g_run.out, "w") : stdout;
    if (!fp) fprintf(stderr, "em3d_cli: cannot write %s\n", g_run.out);
    else write_meta(fp);
    return fp;
}
static void close_out(FILE *fp) { if (fp && fp != stdout) fclose(fp); }

static int bad_option(const char *a) {
    fprintf(stderr, "em3d_cli: unknown or incomplete option '%s' (run em3d_cli without arguments for help)\n", a);
    return 2;
}

static void build_channel(const char *chan_name, double freq_ghz, V3 rx_pos, PathList *pl) {
    int cs = g_run.chan_seed;
    if (!strcmp(chan_name, "awgn")) { chan_make_preset(CHAN_PRESET_AWGN, freq_ghz, 1, pl); return; }
    if (!strcmp(chan_name, "two_ray")) { chan_make_preset(CHAN_PRESET_TWO_RAY, freq_ghz, 1, pl); return; }
    if (!strcmp(chan_name, "tdl_a")) { chan_make_preset(CHAN_PRESET_TDL_A_100NS, freq_ghz, cs, pl); return; }
    if (!strcmp(chan_name, "tdl_c")) { chan_make_preset(CHAN_PRESET_TDL_C_300NS, freq_ghz, cs, pl); return; }
    if (c38_known_model(chan_name)) { c38_make_pathlist(chan_name, g_run.ds_ns, freq_ghz, (uint64_t)cs, pl); return; }
    Scene sc;
    scene_init(&sc, 200.0f);
    SceneMode mode = SC_CITY;
    if (!strcmp(chan_name, "indoor")) mode = SC_INDOOR;
    else if (!strcmp(chan_name, "curved")) mode = SC_CURVED;
    scene_generate(&sc, mode, (uint32_t)g_run.scene_seed, 0.45f);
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

static int known_chan(const char *c) {
    static const char *const k[] = { "awgn", "two_ray", "tdl_a", "tdl_c", "city", "indoor", "curved" };
    for (size_t i = 0; i < sizeof(k) / sizeof(k[0]); i++) if (!strcmp(c, k[i])) return 1;
    return c38_known_model(c);
}

static V3 run_rx(void) { return v3((float)g_run.rx[0], (float)g_run.rx[1], (float)g_run.rx[2]); }

static int cmd_probe(int argc, char **argv) {
    if (common_pre(argc, argv, "probe")) return 2;
    for (int i = 2; i < argc; i++) {
        int c = common_opt(argc, argv, &i);
        if (c < 0) return 2;
        if (c) continue;
        if (!strcmp(argv[i], "--scene") && i + 1 < argc) snprintf(g_run.chan, sizeof(g_run.chan), "%s", argv[++i]);
        else if (!strcmp(argv[i], "--freq") && i + 1 < argc) g_run.freq_ghz = atof(argv[++i]);
        else if (!strcmp(argv[i], "--ds") && i + 1 < argc) g_run.ds_ns = atof(argv[++i]);
        else if (!strcmp(argv[i], "--rx") && i + 1 < argc) {
            double x, y, z;
            if (sscanf(argv[++i], "%lf,%lf,%lf", &x, &y, &z) == 3) { g_run.rx[0] = x; g_run.rx[1] = y; g_run.rx[2] = z; }
        }
        else return bad_option(argv[i]);
    }
    if (!known_chan(g_run.chan)) { fprintf(stderr, "em3d_cli: unknown scene '%s'\n", g_run.chan); return 2; }
    if (common_post(argc, argv)) return 2;
    const char *scene_name = g_run.chan;
    double freq = g_run.freq_ghz;
    PathList pl;
    build_channel(scene_name, freq, run_rx(), &pl);
    ChanStats st;
    chan_stats(&pl, &st);
    FILE *fp = open_out();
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
    close_out(fp);
    return 0;
}

static int set_enum(const char *key, const char *v) {
    if (nr_cfg_set_str(&g_nr, key, v)) { fprintf(stderr, "em3d_cli: bad value '%s' for %s\n", v, key); return -1; }
    return 0;
}

static int cmd_nr_sweep(int argc, char **argv) {
    if (common_pre(argc, argv, "nr-sweep")) return 2;
    for (int i = 2; i < argc; i++) {
        int c = common_opt(argc, argv, &i);
        if (c < 0) return 2;
        if (c) continue;
        int bad = 0;
        if (!strcmp(argv[i], "--chan") && i + 1 < argc) snprintf(g_run.chan, sizeof(g_run.chan), "%s", argv[++i]);
        else if (!strcmp(argv[i], "--ds") && i + 1 < argc) g_run.ds_ns = atof(argv[++i]);
        else if (!strcmp(argv[i], "--mcs") && i + 1 < argc) g_nr.mcs = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--prb") && i + 1 < argc) g_nr.n_prb = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--ce") && i + 1 < argc) bad = set_enum("ce_mode", argv[++i]);
        else if (!strcmp(argv[i], "--ne") && i + 1 < argc) bad = set_enum("ne_mode", argv[++i]);
        else if (!strcmp(argv[i], "--eq") && i + 1 < argc) bad = set_enum("eq_mode", argv[++i]);
        else if (!strcmp(argv[i], "--nrx") && i + 1 < argc) g_nr.n_rx = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--nlay") && i + 1 < argc) g_nr.n_layers = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--mrc") && i + 1 < argc) g_nr.mrc_en = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--harq") && i + 1 < argc) bad = set_enum("harq_mode", argv[++i]);
        else if (!strcmp(argv[i], "--retx") && i + 1 < argc) g_nr.max_retx = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--qbits") && i + 1 < argc) g_nr.ldpc_q_bits = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--inr") && i + 1 < argc) g_nr.interf_inr_db = atof(argv[++i]);
        else if (!strcmp(argv[i], "--min-err") && i + 1 < argc) g_run.min_err = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--max-tb") && i + 1 < argc) g_run.max_tb = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--dump") && i + 1 < argc) snprintf(g_run.dump, sizeof(g_run.dump), "%s", argv[++i]);
        else if (!strcmp(argv[i], "--snr") && i + 1 < argc) {
            if (sscanf(argv[++i], "%lf:%lf:%lf", &g_run.snr[0], &g_run.snr[1], &g_run.snr[2]) != 3) bad = 1;
        }
        else return bad_option(argv[i]);
        if (bad) return 2;
    }
    if (!known_chan(g_run.chan)) { fprintf(stderr, "em3d_cli: unknown channel '%s'\n", g_run.chan); return 2; }
    if (g_run.snr[1] <= 0.0 || g_run.ntb <= 0) { fprintf(stderr, "em3d_cli: need snr step > 0 and ntb > 0\n"); return 2; }
    if (g_run.min_err > 0 && g_run.max_tb < g_run.ntb) { fprintf(stderr, "em3d_cli: --min-err needs --max-tb >= --ntb\n"); return 2; }
    if (common_post(argc, argv)) return 2;
    NrCfg cfg = g_nr;
    PathList pl;
    build_channel(g_run.chan, g_run.freq_ghz, run_rx(), &pl);
    if (g_run.dump[0] && em3d_mkdir(g_run.dump) != 0 && errno != EEXIST) {
        fprintf(stderr, "em3d_cli: cannot create %s\n", g_run.dump); return 1;
    }
    FILE *fp = open_out();
    if (!fp) return 1;
    fprintf(fp, "snr_db,bler,ber,throughput_mbps,ce_mse_db,ne_est_var,avg_iters,tbs,n_tb,n_err,bler_lo95,bler_hi95\n");
    int rc = 0;
    for (int k = 0;; k++) {
        double s = g_run.snr[0] + (double)k * g_run.snr[1];   /* 按点号计算, 避免累加误差 */
        if (s > g_run.snr[2] + 1e-9) break;
        cfg.snr_db = s;
        NrResult res;
        int ok = (g_run.min_err > 0)
            ? nr_run_until(&cfg, &pl, g_run.min_err, g_run.ntb, g_run.max_tb, &res)
            : nr_run_avg(&cfg, &pl, g_run.ntb, &res);
        if (ok == 0) {
            fprintf(fp, "%.2f,%.5f,%.6f,%.3f,%.2f,%.6f,%.2f,%d,%d,%d,%.5f,%.5f\n",
                    s, res.bler, res.ber, res.throughput_mbps,
                    res.ce_mse_db, res.ne_est_var, res.avg_iters, res.tbs,
                    res.n_tb_run, res.n_tb_err, res.bler_ci_lo, res.bler_ci_hi);
        }
        if (g_run.dump[0]) {
            char dir[700];
            snprintf(dir, sizeof(dir), "%s/snr_%+06.2f", g_run.dump, s);
            NrResult pr;
            if ((em3d_mkdir(dir) != 0 && errno != EEXIST) || nr_run_dump_npy(&cfg, &pl, dir, &pr) != 0) {
                fprintf(stderr, "em3d_cli: probe dump to %s failed\n", dir); rc = 1;
            }
        }
    }
    close_out(fp);
    return rc;
}

/* 固定实验 (Lab 2..5): 只接受通用选项; 随机种子取自 --seed / 配置文件的 nr.seed */
static int demo_pre(int argc, char **argv, const char *cmd) {
    if (common_pre(argc, argv, cmd)) return 2;
    for (int i = 2; i < argc; i++) {
        int c = common_opt(argc, argv, &i);
        if (c < 0) return 2;
        if (!c) return bad_option(argv[i]);
    }
    if (g_run.ntb <= 0) { fprintf(stderr, "em3d_cli: ntb must be > 0\n"); return 2; }
    return common_post(argc, argv) ? 2 : 0;
}
static void demo_cfg(NrCfg *c) { nr_default_cfg(c); c->seed = g_nr.seed; }

static int cmd_ce_compare(int argc, char **argv) {
    int e = demo_pre(argc, argv, "ce-compare"); if (e) return e;
    int n_tb = g_run.ntb;
    PathList pl; chan_make_preset(CHAN_PRESET_TDL_C_300NS, 3.5, 42, &pl);
    FILE *fp = open_out();
    if (!fp) return 1;
    fprintf(fp, "snr_db,ideal_bler,lmmse_bler,dft_bler,ls_bler,lmmse_mse_db,dft_mse_db,ls_mse_db\n");
    for (double s = 2.0; s <= 16.01; s += 2.0) {
        NrCfg c; demo_cfg(&c);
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
    close_out(fp);
    return 0;
}

static int cmd_ne_color_demo(int argc, char **argv) {
    int e = demo_pre(argc, argv, "ne-color-demo"); if (e) return e;
    int n_tb = g_run.ntb;
    PathList pl; chan_make_preset(CHAN_PRESET_TDL_A_100NS, 3.5, 99, &pl);
    FILE *fp = open_out();
    if (!fp) return 1;
    fprintf(fp, "snr_db,mrc_bler,fused_irc_bler,ideal_irc_bler,mrc_tput,fused_irc_tput\n");
    for (double s = -2.0; s <= 12.01; s += 2.0) {
        NrCfg c; demo_cfg(&c);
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
    close_out(fp);
    return 0;
}

static int cmd_harq_compare(int argc, char **argv) {
    int e = demo_pre(argc, argv, "harq-compare"); if (e) return e;
    int n_tb = g_run.ntb;
    PathList pl; chan_make_preset(CHAN_PRESET_AWGN, 3.5, 7, &pl);
    FILE *fp = open_out();
    if (!fp) return 1;
    fprintf(fp, "snr_db,no_harq_bler,cc_bler,ir_bler,no_harq_tput,cc_tput,ir_tput\n");
    for (double s = -2.0; s <= 10.01; s += 1.5) {
        NrCfg c; demo_cfg(&c);
        c.mcs = 15; c.n_prb = 8; c.snr_db = s; c.ce_mode = NR_CE_IDEAL; c.ne_mode = NR_NE_IDEAL;
        NrResult r1, rcc, rir;
        c.harq_mode = NR_HARQ_NONE; c.max_retx = 1; nr_run_avg(&c, &pl, n_tb, &r1);
        c.harq_mode = NR_HARQ_CC;   c.max_retx = 4; nr_run_avg(&c, &pl, n_tb, &rcc);
        c.harq_mode = NR_HARQ_IR;   c.max_retx = 4; nr_run_avg(&c, &pl, n_tb, &rir);
        fprintf(fp, "%.1f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f\n",
                s, r1.bler, rcc.bler, rir.bler,
                r1.throughput_mbps, rcc.throughput_mbps, rir.throughput_mbps);
    }
    close_out(fp);
    return 0;
}

static int cmd_ldpc_quant(int argc, char **argv) {
    int e = demo_pre(argc, argv, "ldpc-quant"); if (e) return e;
    int n_tb = g_run.ntb;
    PathList pl; chan_make_preset(CHAN_PRESET_AWGN, 3.5, 11, &pl);
    FILE *fp = open_out();
    if (!fp) return 1;
    fprintf(fp, "snr_db,float_bler,q8_bler,q6_bler,q4_bler\n");
    for (double s = 1.0; s <= 8.01; s += 1.0) {
        NrCfg c; demo_cfg(&c);
        c.mcs = 12; c.n_prb = 8; c.snr_db = s; c.ce_mode = NR_CE_IDEAL; c.ne_mode = NR_NE_IDEAL;
        NrResult rf, r8, r6, r4;
        c.ldpc_q_bits = 0;                 nr_run_avg(&c, &pl, n_tb, &rf);
        c.ldpc_q_bits = 8; c.ldpc_q_frac=3; nr_run_avg(&c, &pl, n_tb, &r8);
        c.ldpc_q_bits = 6; c.ldpc_q_frac=2; nr_run_avg(&c, &pl, n_tb, &r6);
        c.ldpc_q_bits = 4; c.ldpc_q_frac=1; nr_run_avg(&c, &pl, n_tb, &r4);
        fprintf(fp, "%.1f,%.4f,%.4f,%.4f,%.4f\n", s, rf.bler, r8.bler, r6.bler, r4.bler);
    }
    close_out(fp);
    return 0;
}

static int cmd_mimo_compare(int argc, char **argv) {
    int e = demo_pre(argc, argv, "mimo-compare"); if (e) return e;
    int n_tb = g_run.ntb;
    PathList pl; chan_make_preset(CHAN_PRESET_TDL_A_100NS, 3.5, 77, &pl);
    FILE *fp = open_out();
    if (!fp) return 1;
    fprintf(fp, "snr_db,zf_bler,mmse_bler,rml_bler,zf_tput,mmse_tput,rml_tput\n");
    for (double s = 4.0; s <= 18.01; s += 2.0) {
        NrCfg c; demo_cfg(&c);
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
    close_out(fp);
    return 0;
}

static int cmd_pdcch_demo(int argc, char **argv) {
    int e = demo_pre(argc, argv, "pdcch-demo"); if (e) return e;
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
    FILE *fp = (g_run.out[0] && strcmp(g_run.out, "-")) ? fopen(g_run.out, "w") : stdout;
    if (!fp) return 1;
    fprintf(fp, "{\"meta\":{\"git\":\"%s\",\"command\":\"pdcch-demo\",\"cfg_hash\":\"%016llx\"},",
            em3d_git_hash(), (unsigned long long)g_cfg_hash);
    fprintf(fp, "\"Yp\":%d,\"unique_cce\":%d,\"saved_cce_ops\":%d,\"cce_list\":[", yp, n_uniq, saved);
    for (int i = 0; i < n_uniq; i++) fprintf(fp, "%s%d", i ? "," : "", tbl[i].cce_idx);
    fprintf(fp, "]}\n");
    close_out(fp);
    return 0;
}

static int cmd_nr_grid(int argc, char **argv) {
    if (common_pre(argc, argv, "nr-grid")) return 2;
    NrSlotCfg sc; nr_slot_cfg_default(&sc);
    for (int i = 2; i < argc; i++) {
        int c = common_opt(argc, argv, &i);
        if (c < 0) return 2;
        if (c) continue;
        if (!strcmp(argv[i], "--l0") && i + 1 < argc) g_run.grid_l0 = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--add-pos") && i + 1 < argc) g_run.grid_add_pos = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--dmrs-type") && i + 1 < argc) g_run.grid_dmrs_type = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--slot") && i + 1 < argc) g_run.grid_slot = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--dump") && i + 1 < argc) snprintf(g_run.dump, sizeof(g_run.dump), "%s", argv[++i]);
        else return bad_option(argv[i]);
    }
    if (common_post(argc, argv)) return 2;
    sc.l0 = g_run.grid_l0; sc.add_pos = g_run.grid_add_pos; sc.dmrs_type = g_run.grid_dmrs_type; sc.slot = g_run.grid_slot;
    int mu = 0;
    while (mu < 4 && 15.0 * (1 << mu) < g_nr.scs_khz - 1e-9) mu++;
    sc.mu = mu; sc.n_prb = g_nr.n_prb; sc.n_id = g_nr.n_id; sc.ptrs_en = g_nr.ptrs_en; sc.seed = g_nr.seed;
    sc.ld = g_nr.n_sym + sc.l0 > 14 ? 14 : g_nr.n_sym + sc.l0;
    if (sc.ld < 3) sc.ld = 3;
    const int n_sc = 12 * sc.n_prb;
    uint8_t *type = (uint8_t *)malloc((size_t)14 * n_sc);
    float *grid = (float *)malloc(sizeof(float) * 2 * 14 * n_sc);
    if (!type || !grid || nr_build_pdsch_slot(&sc, type, grid) != 0) {
        fprintf(stderr, "em3d_cli: invalid nr-grid configuration\n"); free(type); free(grid); return 2;
    }
    NrNumerology nm; nr_numerology(sc.mu, 0, &nm);
    int n_fft = 128; while (n_fft < n_sc) n_fft <<= 1;
    FILE *fp = open_out();
    if (!fp) { free(type); free(grid); return 1; }
    fprintf(fp, "sym,cp_len,ctrl_re,data_re,dmrs_re,ptrs_re,empty_re\n");
    int tot[5] = { 0 };
    for (int l = 0; l < 14; l++) {
        int cnt[5] = { 0 };
        for (int k = 0; k < n_sc; k++) cnt[type[l * n_sc + k]]++;
        for (int t = 0; t < 5; t++) tot[t] += cnt[t];
        fprintf(fp, "%d,%d,%d,%d,%d,%d,%d\n", l, nr_cp_len(&nm, n_fft, sc.slot, l), cnt[NR_RE_CTRL], cnt[NR_RE_DATA],
                cnt[NR_RE_DMRS], cnt[NR_RE_PTRS], cnt[NR_RE_EMPTY]);
    }
    fprintf(fp, "total,%d,%d,%d,%d,%d,%d\n", nr_slot_samples(&nm, n_fft, sc.slot), tot[NR_RE_CTRL], tot[NR_RE_DATA],
            tot[NR_RE_DMRS], tot[NR_RE_PTRS], tot[NR_RE_EMPTY]);
    close_out(fp);
    int rc = 0;
    if (g_run.dump[0]) {
        if (em3d_mkdir(g_run.dump) != 0 && errno != EEXIST) { fprintf(stderr, "em3d_cli: cannot create %s\n", g_run.dump); rc = 1; }
        else {
            char path[700];
            int shp[2] = { 14, n_sc };
            snprintf(path, sizeof(path), "%s/grid_type.npy", g_run.dump);
            rc |= em3d_npy_write(path, EM3D_NPY_U8, 2, shp, type) != 0;
            int ns = nr_slot_samples(&nm, n_fft, sc.slot);
            float *td = (float *)malloc(sizeof(float) * 2 * (size_t)ns);
            if (td && nr_ofdm_modulate(&nm, n_fft, sc.slot, n_sc, grid, td) == 0) {
                snprintf(path, sizeof(path), "%s/tx_slot.npy", g_run.dump);
                rc |= em3d_npy_write(path, EM3D_NPY_C64, 1, &ns, td) != 0;
            } else rc = 1;
            free(td);
        }
    }
    free(type); free(grid);
    return rc;
}

/* TR 38.901 TDL/CDL: 抽头/簇表 + 时变衰落自相关与 J0 对比 */
static double cli_j0(double x) { double s = 0, t = 1, q = x * x / 4.0; for (int k = 0; k < 120; k++) { s += t; t *= -q / ((k + 1.0) * (k + 1.0)); } return s; }
static int cmd_chan_model(int argc, char **argv) {
    if (common_pre(argc, argv, "chan-model")) return 2;
    for (int i = 2; i < argc; i++) {
        int c = common_opt(argc, argv, &i);
        if (c < 0) return 2;
        if (c) continue;
        if (!strcmp(argv[i], "--chan") && i + 1 < argc) snprintf(g_run.chan, sizeof(g_run.chan), "%s", argv[++i]);
        else if (!strcmp(argv[i], "--ds") && i + 1 < argc) g_run.ds_ns = atof(argv[++i]);
        else if (!strcmp(argv[i], "--fd") && i + 1 < argc) g_run.fd_hz = atof(argv[++i]);
        else if (!strcmp(argv[i], "--freq") && i + 1 < argc) g_run.freq_ghz = atof(argv[++i]);
        else return bad_option(argv[i]);
    }
    if (!c38_known_model(g_run.chan)) { fprintf(stderr, "em3d_cli: chan-model needs --chan tdl-a..tdl-e | cdl-a..cdl-e\n"); return 2; }
    if (!(g_run.ds_ns >= 0) || !(g_run.fd_hz >= 0)) { fprintf(stderr, "em3d_cli: need ds >= 0 and fd >= 0\n"); return 2; }
    if (common_post(argc, argv)) return 2;
    FILE *fp = open_out();
    if (!fp) return 1;
    int mi = g_run.chan[4] - 'a';
    fprintf(fp, "kind,i,a,b,c\n");
    if (g_run.chan[0] == 't') {
        double tau[24], pw[24]; int los[24];
        int n = c38_tdl_taps((C38TdlModel)mi, g_run.ds_ns, NAN, tau, pw, los);
        for (int i = 0; i < n; i++) fprintf(fp, "tap,%d,%.4f,%.4f,%d\n", i, tau[i], 10.0 * log10(pw[i]), los[i]);
        /* 时变衰落: 第一个 Rayleigh 径的集合平均自相关 (200 次实现) */
        C38TdlFading *f = (C38TdlFading *)malloc(sizeof(C38TdlFading));
        if (!f) { close_out(fp); return 1; }
        enum { NL = 33 };
        double acc[NL] = { 0 }, p0 = 0, dt = 0.4 / (g_run.fd_hz > 0 ? g_run.fd_hz : 1.0) / 8.0;
        for (int r = 0; r < 200; r++) {
            c38_tdl_fading_init(f, (C38TdlModel)mi, g_run.ds_ns, NAN, g_run.fd_hz, 32, 0.0, g_nr.seed + (uint64_t)r);
            int k = los[0] ? 1 : 0;
            double g0r[24], g0i[24], gr[24], gi[24];
            for (int t0 = 0; t0 < 32; t0++) {   /* 集合 + 时间平均 */
                double ts = t0 * 30.0 * dt;
                c38_tdl_fading_eval(f, ts, g0r, g0i);
                p0 += g0r[k] * g0r[k] + g0i[k] * g0i[k];
                for (int l = 0; l < NL; l++) {
                    c38_tdl_fading_eval(f, ts + l * dt, gr, gi);
                    acc[l] += g0r[k] * gr[k] + g0i[k] * gi[k];
                }
            }
        }
        for (int l = 0; l < NL; l++)
            fprintf(fp, "acf,%d,%.5f,%.4f,%.4f\n", l, l * dt * 1e3, acc[l] / p0, cli_j0(2.0 * PI3 * g_run.fd_hz * l * dt));
        free(f);
    } else {
        C38Cdl *c = (C38Cdl *)malloc(sizeof(C38Cdl));
        if (!c || c38_cdl_init(c, (C38CdlModel)mi, g_run.ds_ns, NAN, g_run.freq_ghz, 0, 0, NULL, NULL, g_nr.seed)) { free(c); close_out(fp); return 1; }
        double pc[24] = { 0 }, tc[24] = { 0 };
        for (int r = 0; r < c->n_rays; r++) { pc[c->ray[r].cluster] += c->ray[r].pw; tc[c->ray[r].cluster] = c->ray[r].tau_ns; }
        int lo = c->ray[0].los;
        if (lo) fprintf(fp, "los,0,%.4f,%.4f,%.2f\n", c->ray[0].tau_ns, 10.0 * log10(c->ray[0].pw), c->ray[0].aoa);
        for (int n = lo ? 1 : 0; n < c->n_clusters; n++) {
            double p = pc[n] - (lo && n == 0 ? c->ray[0].pw : 0);
            fprintf(fp, "cluster,%d,%.4f,%.4f,%d\n", n, tc[n], 10.0 * log10(p), C38_CDL_RAYS);
        }
        for (int r = 0; r < c->n_rays; r++)
            fprintf(fp, "ray,%d,%.3f,%.3f,%.3f\n", r, c->ray[r].aoa, c->ray[r].zoa, c->ray[r].aod);
        free(c);
    }
    close_out(fp);
    return 0;
}

/* TR 38.901 §7.4: 路径损耗 / LOS 概率 / 阴影标准差 / O2I 随距离的表 */
static int cmd_pathloss(int argc, char **argv) {
    if (common_pre(argc, argv, "pathloss")) return 2;
    for (int i = 2; i < argc; i++) {
        int c = common_opt(argc, argv, &i);
        if (c < 0) return 2;
        if (c) continue;
        if (!strcmp(argv[i], "--scen") && i + 1 < argc) snprintf(g_run.chan, sizeof(g_run.chan), "%s", argv[++i]);
        else if (!strcmp(argv[i], "--freq") && i + 1 < argc) g_run.freq_ghz = atof(argv[++i]);
        else return bad_option(argv[i]);
    }
    static const char *const sn[C38_SCEN_COUNT] = { "uma", "umi", "rma", "inh_mixed", "inh_open" };
    int sc = -1;
    for (int k = 0; k < C38_SCEN_COUNT; k++) if (!strcmp(g_run.chan, sn[k])) sc = k;
    if (sc < 0) { fprintf(stderr, "em3d_cli: pathloss --scen uma|umi|rma|inh_mixed|inh_open\n"); return 2; }
    if (common_post(argc, argv)) return 2;
    C38Link l;
    c38_link_default((C38Scenario)sc, g_run.freq_ghz, &l);
    FILE *fp = open_out();
    if (!fp) return 1;
    fprintf(fp, "d2d_m,pl_los_db,pl_nlos_db,p_los,sf_los_db,sf_nlos_db,o2i_low_db,o2i_high_db\n");
    double dmax = sc >= C38_INH_MIXED ? 150.0 : 5000.0, dmin = sc >= C38_INH_MIXED ? 1.0 : 10.0;
    for (int i = 0; i <= 40; i++) {
        double d = dmin * pow(dmax / dmin, i / 40.0);
        fprintf(fp, "%.2f,%.3f,%.3f,%.4f,%.2f,%.2f,%.3f,%.3f\n", d, c38_pathloss_db((C38Scenario)sc, &l, d, 1),
                c38_pathloss_db((C38Scenario)sc, &l, d, 0), c38_los_prob((C38Scenario)sc, d, l.h_ut),
                c38_shadow_std_db((C38Scenario)sc, 1), c38_shadow_std_db((C38Scenario)sc, 0),
                c38_o2i_loss_db(0, g_run.freq_ghz, 0, NULL), c38_o2i_loss_db(1, g_run.freq_ghz, 0, NULL));
    }
    close_out(fp);
    return 0;
}

/* 冷启动小区搜索: 捕获率 (含 Wilson 区间) 随 SNR */
static int chan_model_index(const char *c) {   /* awgn -> -1, tdl-a..e -> 0..4, 其他 -> -2 */
    if (!strcmp(c, "awgn")) return -1;
    if (c38_known_model(c) && c[0] == 't') return c[4] - 'a';
    return -2;
}
static int cmd_sync_sweep(int argc, char **argv) {
    if (common_pre(argc, argv, "sync-sweep")) return 2;
    snprintf(g_run.chan, sizeof(g_run.chan), "tdl-c");
    for (int i = 2; i < argc; i++) {
        int c = common_opt(argc, argv, &i);
        if (c < 0) return 2;
        if (c) continue;
        if (!strcmp(argv[i], "--chan") && i + 1 < argc) snprintf(g_run.chan, sizeof(g_run.chan), "%s", argv[++i]);
        else if (!strcmp(argv[i], "--ds") && i + 1 < argc) g_run.ds_ns = atof(argv[++i]);
        else if (!strcmp(argv[i], "--cfo-max") && i + 1 < argc) g_run.cfo_max_hz = atof(argv[++i]);
        else if (!strcmp(argv[i], "--trials") && i + 1 < argc) g_run.ntb = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--snr") && i + 1 < argc) {
            if (sscanf(argv[++i], "%lf:%lf:%lf", &g_run.snr[0], &g_run.snr[1], &g_run.snr[2]) != 3) return 2;
        }
        else return bad_option(argv[i]);
    }
    int m = chan_model_index(g_run.chan);
    if (m < -1) { fprintf(stderr, "em3d_cli: sync-sweep --chan awgn|tdl-a..tdl-e\n"); return 2; }
    if (g_run.snr[1] <= 0 || g_run.ntb <= 0) { fprintf(stderr, "em3d_cli: need snr step > 0 and trials > 0\n"); return 2; }
    if (common_post(argc, argv)) return 2;
    NrSsbFmt f; nr_ssb_fmt_default(&f, 256, 15e3);
    FILE *fp = open_out();
    if (!fp) return 1;
    fprintf(fp, "snr_db,trials,captured,capture_rate,ci_lo,ci_hi,timing_rms_samp,cfo_rms_hz\n");
    for (double s = g_run.snr[0]; s <= g_run.snr[2] + 1e-9; s += g_run.snr[1]) {
        NrCaptureStat st;
        nr_capture_rate(&f, m, g_run.ds_ns, g_run.cfo_max_hz, s, g_run.ntb, g_nr.seed, &st);
        fprintf(fp, "%.2f,%d,%d,%.4f,%.4f,%.4f,%.3f,%.1f\n", s, st.trials, st.captured, (double)st.captured / st.trials,
                st.ci_lo, st.ci_hi, st.timing_rms, st.cfo_rms_hz);
    }
    close_out(fp);
    return 0;
}

/* 信道估计 NMSE 统计 (逐 TB) */
static int cmd_ce_stats(int argc, char **argv) {
    if (common_pre(argc, argv, "ce-stats")) return 2;
    for (int i = 2; i < argc; i++) {
        int c = common_opt(argc, argv, &i);
        if (c < 0) return 2;
        if (c) continue;
        if (!strcmp(argv[i], "--chan") && i + 1 < argc) snprintf(g_run.chan, sizeof(g_run.chan), "%s", argv[++i]);
        else if (!strcmp(argv[i], "--ds") && i + 1 < argc) g_run.ds_ns = atof(argv[++i]);
        else if (!strcmp(argv[i], "--snr") && i + 1 < argc) {
            if (sscanf(argv[++i], "%lf:%lf:%lf", &g_run.snr[0], &g_run.snr[1], &g_run.snr[2]) != 3) return 2;
        }
        else return bad_option(argv[i]);
    }
    if (!known_chan(g_run.chan)) { fprintf(stderr, "em3d_cli: unknown channel '%s'\n", g_run.chan); return 2; }
    if (g_run.snr[1] <= 0 || g_run.ntb <= 0) { fprintf(stderr, "em3d_cli: need snr step > 0 and ntb > 0\n"); return 2; }
    if (common_post(argc, argv)) return 2;
    PathList pl;
    build_channel(g_run.chan, g_run.freq_ghz, run_rx(), &pl);
    FILE *fp = open_out();
    if (!fp) return 1;
    fprintf(fp, "snr_db,ce,n,mean_db,std_db,p10_db,p50_db,p90_db\n");
    static const char *const cn[4] = { "ideal", "ls", "dft", "lmmse" };
    static const int cm[3] = { NR_CE_LS_LINEAR, NR_CE_DFT, NR_CE_LMMSE };
    for (double s = g_run.snr[0]; s <= g_run.snr[2] + 1e-9; s += g_run.snr[1])
        for (int k = 0; k < 3; k++) {
            NrCfg c = g_nr; c.snr_db = s; c.ce_mode = cm[k];
            NrCeStat st;
            if (nr_ce_stats(&c, &pl, g_run.ntb, &st)) { close_out(fp); return 1; }
            fprintf(fp, "%.2f,%s,%d,%.3f,%.3f,%.3f,%.3f,%.3f\n", s, cn[cm[k] & 3], st.n, st.mean_db, st.std_db, st.p10_db, st.p50_db, st.p90_db);
        }
    close_out(fp);
    return 0;
}

/* OLLA: 真实链路逐 TB 外环 */
static int cmd_olla(int argc, char **argv) {
    if (common_pre(argc, argv, "olla")) return 2;
    for (int i = 2; i < argc; i++) {
        int c = common_opt(argc, argv, &i);
        if (c < 0) return 2;
        if (c) continue;
        if (!strcmp(argv[i], "--chan") && i + 1 < argc) snprintf(g_run.chan, sizeof(g_run.chan), "%s", argv[++i]);
        else if (!strcmp(argv[i], "--ds") && i + 1 < argc) g_run.ds_ns = atof(argv[++i]);
        else if (!strcmp(argv[i], "--target") && i + 1 < argc) g_run.olla_target = atof(argv[++i]);
        else if (!strcmp(argv[i], "--step") && i + 1 < argc) g_run.olla_step_db = atof(argv[++i]);
        else if (!strcmp(argv[i], "--bias") && i + 1 < argc) g_run.olla_bias_db = atof(argv[++i]);
        else return bad_option(argv[i]);
    }
    if (!known_chan(g_run.chan)) { fprintf(stderr, "em3d_cli: unknown channel '%s'\n", g_run.chan); return 2; }
    if (!(g_run.olla_target > 0 && g_run.olla_target < 1) || !(g_run.olla_step_db > 0) || g_run.ntb <= 0) {
        fprintf(stderr, "em3d_cli: need 0 < target < 1, step > 0, ntb > 0\n"); return 2;
    }
    if (common_post(argc, argv)) return 2;
    PathList pl;
    build_channel(g_run.chan, g_run.freq_ghz, run_rx(), &pl);
    double *tr = (double *)malloc(sizeof(double) * 3 * (size_t)g_run.ntb);
    if (!tr) return 1;
    NrOlla o; nr_olla_init(&o, g_run.olla_target, g_run.olla_step_db);
    NrOllaStat st;
    if (nr_olla_run_link(&o, &g_nr, &pl, g_run.olla_bias_db, g_run.ntb, &st, tr)) { free(tr); return 1; }
    FILE *fp = open_out();
    if (!fp) { free(tr); return 1; }
    fprintf(fp, "tb,mcs,offset_db,ack,running_bler\n");
    int nack = 0;
    for (int i = 0; i < g_run.ntb; i++) {
        nack += tr[3 * i + 2] == 0;
        fprintf(fp, "%d,%d,%.4f,%d,%.4f\n", i, (int)tr[3 * i], tr[3 * i + 1], (int)tr[3 * i + 2], (double)nack / (i + 1));
    }
    fprintf(fp, "# summary bler=%.4f bler_second_half=%.4f mean_mcs=%.3f final_offset_db=%.4f\n",
            st.bler, st.bler_last_half, st.mean_mcs, st.final_offset_db);
    close_out(fp);
    free(tr);
    return 0;
}

/* 发射机射频/数字前端: PA 回退扫描 (DPD 对比), 相噪/IQ/DC/SFO 注入; --psd 输出频谱 */
static int pn_index(const char *s) {
    for (int i = 0; i < nr_pn_template_count(); i++) if (!strcmp(s, nr_pn_template(i)->name)) return i;
    if (!strcmp(s, "none")) return -1;
    char *e; long v = strtol(s, &e, 10);
    return (*e || v < -1 || v >= nr_pn_template_count()) ? -2 : (int)v;
}

static int cmd_rf_chain(int argc, char **argv) {
    if (common_pre(argc, argv, "rf-chain")) return 2;
    for (int i = 2; i < argc; i++) {
        int c = common_opt(argc, argv, &i);
        if (c < 0) return 2;
        if (c) continue;
        if (!strcmp(argv[i], "--bo") && i + 1 < argc) {
            if (sscanf(argv[++i], "%lf:%lf:%lf", &g_run.rf_bo[0], &g_run.rf_bo[1], &g_run.rf_bo[2]) != 3) return 2;
        }
        else if (!strcmp(argv[i], "--prb") && i + 1 < argc) g_run.rf_prb = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--osr") && i + 1 < argc) g_run.rf_osr = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--dpd") && i + 1 < argc) {
            const char *v = argv[++i];
            g_run.rf_dpd = !strcmp(v, "off") ? 0 : !strcmp(v, "on") ? 1 : !strcmp(v, "both") ? 2 : -1;
            if (g_run.rf_dpd < 0) { fprintf(stderr, "em3d_cli: --dpd off|on|both\n"); return 2; }
        }
        else if (!strcmp(argv[i], "--dpd-iter") && i + 1 < argc) g_run.rf_dpd_iter = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--pn") && i + 1 < argc) {
            g_run.rf_pn = pn_index(argv[++i]);
            if (g_run.rf_pn < -1) { fprintf(stderr, "em3d_cli: --pn none|lo-3.5GHz|lo-28GHz|free-running|0..2\n"); return 2; }
        }
        else if (!strcmp(argv[i], "--iq-gain") && i + 1 < argc) g_run.rf_iq_gain_db = atof(argv[++i]);
        else if (!strcmp(argv[i], "--iq-phase") && i + 1 < argc) g_run.rf_iq_phase_deg = atof(argv[++i]);
        else if (!strcmp(argv[i], "--dc") && i + 1 < argc) {
            if (sscanf(argv[++i], "%lf,%lf", &g_run.rf_dc_re, &g_run.rf_dc_im) != 2) return 2;
        }
        else if (!strcmp(argv[i], "--sfo") && i + 1 < argc) g_run.rf_sfo_ppm = atof(argv[++i]);
        else if (!strcmp(argv[i], "--comp")) g_run.rf_comp = 1;
        else if (!strcmp(argv[i], "--psd") && i + 1 < argc) g_run.rf_psd = atoi(argv[++i]);
        else return bad_option(argv[i]);
    }
    if (g_run.rf_prb < 1 || g_run.rf_prb > 273 || g_run.rf_osr < 2 || g_run.rf_bo[1] <= 0 || g_run.rf_dpd < 0 || g_run.rf_dpd > 2 ||
        g_run.rf_dpd_iter < 1 || g_run.rf_pn < -1 || g_run.rf_pn >= nr_pn_template_count() ||
        (g_run.rf_psd && (g_run.rf_psd < 64 || (g_run.rf_psd & (g_run.rf_psd - 1))))) {
        fprintf(stderr, "em3d_cli: rf-chain: need 1 <= prb <= 273, osr >= 2, bo step > 0, dpd-iter >= 1, psd = 0 or power of two >= 64\n");
        return 2;
    }
    if (common_post(argc, argv)) return 2;
    NrRfChainCfg base; nr_rf_chain_default(&base);
    base.n_prb = g_run.rf_prb; base.osr = g_run.rf_osr; base.dpd_iter = g_run.rf_dpd_iter; base.pn_template = g_run.rf_pn;
    base.iq.gain_db = g_run.rf_iq_gain_db; base.iq.phase_deg = g_run.rf_iq_phase_deg;
    base.iq.dc_re = g_run.rf_dc_re; base.iq.dc_im = g_run.rf_dc_im;
    base.sfo_ppm = g_run.rf_sfo_ppm; base.sfo_comp = base.cpe_comp = g_run.rf_comp; base.seed = g_nr.seed;
    const int d_lo = g_run.rf_dpd == 1 ? 1 : 0, d_hi = g_run.rf_dpd == 0 ? 0 : 1;
    FILE *fp = open_out();
    if (!fp) return 1;
    if (g_run.rf_psd) {
        const int n = g_run.rf_psd;
        double *ps = (double *)malloc(sizeof(double) * 2 * (size_t)n);
        if (!ps) { close_out(fp); return 1; }
        base.backoff_db = g_run.rf_bo[0];
        NrRfChainResult r;
        for (int d = d_lo; d <= d_hi; d++) {
            base.dpd_en = d;
            if (nr_rf_chain_run(&base, &r, ps + (size_t)d * n, n)) { free(ps); close_out(fp); return 1; }
        }
        fprintf(fp, "f_norm,psd_db_nodpd,psd_db_dpd\n");
        for (int k = 0; k < n; k++) {
            fprintf(fp, "%.6f", (k - n / 2) / (double)n);
            for (int d = 0; d <= 1; d++) {
                if (d >= d_lo && d <= d_hi) fprintf(fp, ",%.3f", ps[(size_t)d * n + k]); else fprintf(fp, ",");
            }
            fprintf(fp, "\n");
        }
        free(ps);
        close_out(fp);
        return 0;
    }
    fprintf(fp, "backoff_db,dpd,evm_pct,evm_comp_pct,aclr_lo_db,aclr_hi_db,clip_pct,papr_db,pn_rms_deg,irr_db,dc_re,dc_im,sfo_est_ppm\n");
    for (double bo = g_run.rf_bo[0]; bo <= g_run.rf_bo[2] + 1e-9; bo += g_run.rf_bo[1])
        for (int d = d_lo; d <= d_hi; d++) {
            NrRfChainCfg c = base; c.backoff_db = bo; c.dpd_en = d;
            NrRfChainResult r;
            if (nr_rf_chain_run(&c, &r, NULL, 0)) { close_out(fp); return 1; }
            fprintf(fp, "%.2f,%d,%.4f,%.4f,%.2f,%.2f,%.4f,%.2f,%.3f,%.2f,%.5f,%.5f,%.3f\n", bo, d, r.evm_pct, r.evm_comp_pct,
                    r.aclr_lo_db, r.aclr_hi_db, r.clip_pct, r.papr_db, r.pn_rms_deg, isfinite(r.irr_db) ? r.irr_db : 999.0,
                    r.dc_est_re, r.dc_est_im, r.sfo_est_ppm);
        }
    close_out(fp);
    return 0;
}

/* ---------------- P5 定点与实现 ---------------- */
static void csv_q(FILE *fp, const char *s) {   /* CSV 字段加引号 (内容含逗号) */
    fputc('"', fp);
    for (; *s; s++) { if (*s == '"') fputc('"', fp); fputc(*s, fp); }
    fputc('"', fp);
}

/* 位宽表 + 一个时隙的复杂度 / 时延预算 */
static int cmd_fx_table(int argc, char **argv) {
    if (common_pre(argc, argv, "fx-table")) return 2;
    for (int i = 2; i < argc; i++) {
        int c = common_opt(argc, argv, &i);
        if (c < 0) return 2;
        if (c) continue;
        if (!strcmp(argv[i], "--prb") && i + 1 < argc) g_nr.n_prb = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--layers") && i + 1 < argc) g_run.fx_layers = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--iter") && i + 1 < argc) g_run.fx_iter = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--clk") && i + 1 < argc) g_run.fx_clk_mhz = atof(argv[++i]);
        else return bad_option(argv[i]);
    }
    if (common_post(argc, argv)) return 2;
    FxbBudget b[16];
    int n = fxb_budget(g_nr.n_prb, g_nr.scs_khz, g_run.fx_layers, g_run.fx_iter, g_run.fx_clk_mhz, b, 16);
    if (n < 0) { fprintf(stderr, "em3d_cli: fx-table: need n_prb >= 1, scs >= 15, layers >= 1, iter >= 1, clk > 0\n"); return 2; }
    FILE *fp = open_out();
    if (!fp) return 1;
    fprintf(fp, "module,fmt_in,fmt_internal,fmt_out,calls_per_slot,mults_per_slot,adds_per_slot,mem_bits,latency_cycles,cycles_per_slot,util_at_clk,rationale,latency_model\n");
    for (int i = 0; i < n; i++) {
        const FxbModuleInfo *m = fxb_module_info(i);
        fprintf(fp, "%s,", m->name); csv_q(fp, m->fmt_in); fputc(',', fp); csv_q(fp, m->fmt_internal); fputc(',', fp); csv_q(fp, m->fmt_out);
        fprintf(fp, ",%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.4f,", b[i].calls, b[i].mults, b[i].adds, b[i].mem_bits, b[i].latency_cycles, b[i].cycles, b[i].util);
        csv_q(fp, m->rationale); fputc(',', fp); csv_q(fp, m->latency_note); fputc('\n', fp);
    }
    close_out(fp);
    return 0;
}

/* bit-true 测试向量导出 (P9 RTL 直接 $readmemh) */
static int cmd_fx_vectors(int argc, char **argv) {
    if (common_pre(argc, argv, "fx-vectors")) return 2;
    for (int i = 2; i < argc; i++) {
        int c = common_opt(argc, argv, &i);
        if (c < 0) return 2;
        if (c) continue;
        if (!strcmp(argv[i], "--module") && i + 1 < argc) snprintf(g_run.fx_module, sizeof(g_run.fx_module), "%s", argv[++i]);
        else if (!strcmp(argv[i], "--n") && i + 1 < argc) g_run.fx_n = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--dir") && i + 1 < argc) snprintf(g_run.dump, sizeof(g_run.dump), "%s", argv[++i]);
        else return bad_option(argv[i]);
    }
    if (strcmp(g_run.fx_module, "all") && fxb_module_find(g_run.fx_module) < 0) { fprintf(stderr, "em3d_cli: unknown module '%s'\n", g_run.fx_module); return 2; }
    if (!g_run.dump[0] || g_run.fx_n < 8 || g_run.fx_n > (1 << 16)) { fprintf(stderr, "em3d_cli: fx-vectors needs --dir DIR and 8 <= n <= 65536\n"); return 2; }
    if (common_post(argc, argv)) return 2;
    if (em3d_mkdir(g_run.dump) != 0 && errno != EEXIST) { fprintf(stderr, "em3d_cli: cannot create %s\n", g_run.dump); return 1; }
    FILE *fp = open_out();
    if (!fp) return 1;
    fprintf(fp, "module,n,in_file,out_file,status\n");
    int rc = 0;
    for (int i = 0; i < fxb_module_count(); i++) {
        const char *m = fxb_module_info(i)->name;
        if (strcmp(g_run.fx_module, "all") && strcmp(g_run.fx_module, m)) continue;
        int n = g_run.fx_n;
        if (!strcmp(m, "fft")) { int p = 8; while (p * 2 <= n) p *= 2; n = p; }   /* FFT 取不超过 n 的 2 的幂 */
        int r = fxb_export_vectors(m, g_run.dump, n, g_nr.seed);
        fprintf(fp, "%s,%d,%s/%s_in.vec,%s/%s_out.vec,%s\n", m, n, g_run.dump, m, g_run.dump, m, r ? "error" : "ok");
        if (r) rc = 1;
    }
    close_out(fp);
    return rc;
}

/* 浮点 vs 定点档全链路 BLER, 在目标 BLER 处的实现损耗 (dB) */
static double snr_at_bler(const double *snr, const double *bler, int n, double target) {
    for (int i = 1; i < n; i++)
        if (bler[i - 1] >= target && bler[i] < target) {
            double a = log10(fmax(bler[i - 1], 1e-6)), b = log10(fmax(bler[i], 1e-6)), t = log10(target);
            return snr[i - 1] + (snr[i] - snr[i - 1]) * (a - t) / (a - b);
        }
    return NAN;
}

static int cmd_fx_loss(int argc, char **argv) {
    if (common_pre(argc, argv, "fx-loss")) return 2;
    for (int i = 2; i < argc; i++) {
        int c = common_opt(argc, argv, &i);
        if (c < 0) return 2;
        if (c) continue;
        if (!strcmp(argv[i], "--chan") && i + 1 < argc) snprintf(g_run.chan, sizeof(g_run.chan), "%s", argv[++i]);
        else if (!strcmp(argv[i], "--ds") && i + 1 < argc) g_run.ds_ns = atof(argv[++i]);
        else if (!strcmp(argv[i], "--adc") && i + 1 < argc) g_run.fx_adc_bits = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--qbits") && i + 1 < argc) g_run.fx_q_bits = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--qfrac") && i + 1 < argc) g_run.fx_q_frac = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--target") && i + 1 < argc) g_run.fx_target = atof(argv[++i]);
        else if (!strcmp(argv[i], "--snr") && i + 1 < argc) {
            if (sscanf(argv[++i], "%lf:%lf:%lf", &g_run.snr[0], &g_run.snr[1], &g_run.snr[2]) != 3) return 2;
        }
        else return bad_option(argv[i]);
    }
    if (!known_chan(g_run.chan)) { fprintf(stderr, "em3d_cli: unknown channel '%s'\n", g_run.chan); return 2; }
    if (g_run.snr[1] <= 0 || g_run.ntb <= 0 || !(g_run.fx_target > 0 && g_run.fx_target < 1) ||
        g_run.fx_adc_bits < 4 || g_run.fx_q_bits < 3 || g_run.fx_q_bits > 16 || g_run.fx_q_frac < 0 || g_run.fx_q_frac >= g_run.fx_q_bits) {
        fprintf(stderr, "em3d_cli: fx-loss: need snr step > 0, ntb > 0, 0 < target < 1, adc >= 4, 3 <= qbits <= 16, 0 <= qfrac < qbits\n"); return 2;
    }
    if (common_post(argc, argv)) return 2;
    PathList pl;
    build_channel(g_run.chan, g_run.freq_ghz, run_rx(), &pl);
    NrCfg cf = g_nr, cq = g_nr;
    cf.adc_bits = 0; cf.rawce_fixed = 0; cf.llr_s8_3 = 0; cf.ldpc_q_bits = 0;
    cq.adc_bits = g_run.fx_adc_bits; cq.rawce_fixed = 1; cq.llr_s8_3 = 1; cq.ldpc_q_bits = g_run.fx_q_bits; cq.ldpc_q_frac = g_run.fx_q_frac;
    double sv[256], bf[256], bq[256];
    int n = 0;
    FILE *fp = open_out();
    if (!fp) return 1;
    fprintf(fp, "snr_db,bler_float,bler_fixed,n_tb,bler_float_lo95,bler_float_hi95,bler_fixed_lo95,bler_fixed_hi95\n");
    for (int k = 0; n < 256; k++) {
        double s = g_run.snr[0] + (double)k * g_run.snr[1];
        if (s > g_run.snr[2] + 1e-9) break;
        NrResult rf, rq;
        cf.snr_db = cq.snr_db = s;
        if (nr_run_avg(&cf, &pl, g_run.ntb, &rf) || nr_run_avg(&cq, &pl, g_run.ntb, &rq)) { close_out(fp); return 1; }
        sv[n] = s; bf[n] = rf.bler; bq[n] = rq.bler; n++;
        fprintf(fp, "%.2f,%.5f,%.5f,%d,%.5f,%.5f,%.5f,%.5f\n", s, rf.bler, rq.bler, rf.n_tb_run, rf.bler_ci_lo, rf.bler_ci_hi, rq.bler_ci_lo, rq.bler_ci_hi);
    }
    double sf = snr_at_bler(sv, bf, n, g_run.fx_target), sq = snr_at_bler(sv, bq, n, g_run.fx_target);
    fprintf(fp, "# summary target=%.3f snr_float=%.3f snr_fixed=%.3f loss_db=%.3f profile=adc%d+rawce_fixed+llr_s8_3+ldpc_q%d.%d\n",
            g_run.fx_target, sf, sq, sq - sf, g_run.fx_adc_bits, g_run.fx_q_bits, g_run.fx_q_frac);
    close_out(fp);
    return 0;
}

/* ---------------- P6 系统级 ---------------- */
static void sls_cfg_from_run(NrSlsCfg *c) {
    nr_sls_default(c);
    c->n_rings = g_run.sls_rings; c->wrap = g_run.sls_wrap; c->ue_per_cell = g_run.sls_ue; c->n_prb = g_run.sls_prb;
    c->n_tti = g_run.sls_tti; c->n_sb = g_run.sls_sb; c->cqi_delay = g_run.sls_cqi_delay; c->olla = g_run.sls_olla;
    c->isd_m = g_run.sls_isd; c->tilt_deg = g_run.sls_tilt; c->indoor_frac = g_run.sls_indoor; c->speed_kmh = g_run.sls_speed;
    c->fc_ghz = g_run.freq_ghz; c->seed = g_nr.seed;
}

static const char *sls_sched_name(int s) { return s == 0 ? "rr" : s == 1 ? "pf" : "maxci"; }

static int cmd_sls(int argc, char **argv) {
    if (common_pre(argc, argv, "sls")) return 2;
    for (int i = 2; i < argc; i++) {
        int c = common_opt(argc, argv, &i);
        if (c < 0) return 2;
        if (c) continue;
        if (!strcmp(argv[i], "--rings") && i + 1 < argc) g_run.sls_rings = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--no-wrap")) g_run.sls_wrap = 0;
        else if (!strcmp(argv[i], "--isd") && i + 1 < argc) g_run.sls_isd = atof(argv[++i]);
        else if (!strcmp(argv[i], "--ue") && i + 1 < argc) g_run.sls_ue = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--tilt") && i + 1 < argc) g_run.sls_tilt = atof(argv[++i]);
        else if (!strcmp(argv[i], "--freq") && i + 1 < argc) g_run.freq_ghz = atof(argv[++i]);
        else if (!strcmp(argv[i], "--prb") && i + 1 < argc) g_run.sls_prb = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--indoor") && i + 1 < argc) g_run.sls_indoor = atof(argv[++i]);
        else if (!strcmp(argv[i], "--tti") && i + 1 < argc) g_run.sls_tti = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--sb") && i + 1 < argc) g_run.sls_sb = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--speed") && i + 1 < argc) g_run.sls_speed = atof(argv[++i]);
        else if (!strcmp(argv[i], "--cqi-delay") && i + 1 < argc) g_run.sls_cqi_delay = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--no-olla")) g_run.sls_olla = 0;
        else if (!strcmp(argv[i], "--geo")) g_run.sls_geo = 1;
        else if (!strcmp(argv[i], "--per-ue")) g_run.sls_per_ue = 1;
        else if (!strcmp(argv[i], "--sched") && i + 1 < argc) {
            const char *v = argv[++i];
            g_run.sls_sched = !strcmp(v, "rr") ? 0 : !strcmp(v, "pf") ? 1 : !strcmp(v, "maxci") ? 2 : !strcmp(v, "all") ? 3 : -1;
            if (g_run.sls_sched < 0) { fprintf(stderr, "em3d_cli: --sched rr|pf|maxci|all\n"); return 2; }
        }
        else if (!strcmp(argv[i], "--tilt-sweep") && i + 1 < argc) {
            if (sscanf(argv[++i], "%lf:%lf:%lf", &g_run.sls_sweep[0], &g_run.sls_sweep[1], &g_run.sls_sweep[2]) != 3 || !(g_run.sls_sweep[1] > 0)) return bad_option(argv[i - 1]);
        }
        else if (!strcmp(argv[i], "--obj") && i + 1 < argc) {
            const char *v = argv[++i];
            g_run.sls_obj = !strcmp(v, "edge") ? 0 : !strcmp(v, "mean") ? 1 : !strcmp(v, "geo") ? 2 : -1;
            if (g_run.sls_obj < 0) { fprintf(stderr, "em3d_cli: --obj edge|mean|geo\n"); return 2; }
        }
        else return bad_option(argv[i]);
    }
    NrSlsCfg c; sls_cfg_from_run(&c);
    if (g_run.sls_per_ue && g_run.sls_sched == 3 && !g_run.sls_geo) g_run.sls_sched = 1;   /* 每 UE 输出只取一种调度 */
    { NrSlsResult t; if (nr_sls_drop(&c, &t)) { fprintf(stderr, "em3d_cli: sls: invalid configuration (rings 1|2, isd > 2·35 m, 1 <= ue <= 200, 1 <= prb <= 275)\n"); return 2; } nr_sls_free(&t); }
    if (common_post(argc, argv)) return 2;
    FILE *fp = open_out();
    if (!fp) return 1;
    if (g_run.sls_sweep[1] > 0) {
        double out[3 * 128], best = NAN;
        if (g_run.sls_sched < 3) c.sched = g_run.sls_sched;
        int n = nr_sls_tilt_sweep(&c, g_run.sls_sweep[0], g_run.sls_sweep[2], g_run.sls_sweep[1], g_run.sls_obj, out, 128, &best);
        if (n <= 0) { close_out(fp); return 1; }
        fprintf(fp, g_run.sls_obj == 2 ? "tilt_deg,sinr_p5_db,sinr_p50_db\n" : "tilt_deg,thr_p5_mbps,cell_thr_mbps\n");
        for (int k = 0; k < n; k++) fprintf(fp, "%.2f,%.4f,%.4f\n", out[3 * k], out[3 * k + 1], out[3 * k + 2]);
        fprintf(fp, "# summary obj=%s best_tilt_deg=%.2f\n", g_run.sls_obj == 0 ? "edge" : g_run.sls_obj == 1 ? "mean" : "geo", best);
        close_out(fp);
        return 0;
    }
    if (g_run.sls_per_ue) {
        NrSlsResult r;
        c.sched = g_run.sls_sched < 3 ? g_run.sls_sched : 1;
        if ((g_run.sls_geo ? nr_sls_drop(&c, &r) : nr_sls_run(&c, &r)) != 0) { close_out(fp); return 1; }
        fprintf(fp, "ue,x_m,y_m,site,cell,indoor,rsrp_dbm,geo_sinr_db%s\n", g_run.sls_geo ? "" : ",thr_mbps,mean_mcs,bler,sched_frac");
        for (int u = 0; u < r.n_ue; u++) {
            fprintf(fp, "%d,%.2f,%.2f,%d,%d,%d,%.3f,%.4f", u, r.ue_xy[2 * u], r.ue_xy[2 * u + 1], r.ue_site[u], r.serving[u], r.ue_indoor[u],
                    r.rsrp_dbm[u], r.geo_sinr_db[u]);
            if (!g_run.sls_geo) fprintf(fp, ",%.4f,%.3f,%.4f,%.4f", r.thr_mbps[u], r.mean_mcs[u], r.bler[u], r.sched_frac[u]);
            fprintf(fp, "\n");
        }
        nr_sls_free(&r);
        close_out(fp);
        return 0;
    }
    fprintf(fp, "sched,cell_thr_mbps,se_cell,thr_p5_mbps,se_edge,thr_p50_mbps,jain,bler,mean_mcs,sinr_p5_db,sinr_p50_db,sinr_p95_db\n");
    if (g_run.sls_geo) {
        NrSlsResult r;
        if (nr_sls_drop(&c, &r)) { close_out(fp); return 1; }
        fprintf(fp, "geometry,,,,,,,,,%.4f,%.4f,%.4f\n", r.sinr_p5, r.sinr_p50, r.sinr_p95);
        nr_sls_free(&r);
    } else {
        for (int s = 0; s < 3; s++) {
            if (g_run.sls_sched != 3 && s != g_run.sls_sched) continue;
            NrSlsResult r;
            c.sched = s;
            if (nr_sls_run(&c, &r)) { close_out(fp); return 1; }
            fprintf(fp, "%s,%.4f,%.4f,%.4f,%.5f,%.4f,%.4f,%.4f,%.3f,%.4f,%.4f,%.4f\n", sls_sched_name(s), r.cell_thr_mbps, r.se_cell,
                    r.thr_p5_mbps, r.se_edge, r.thr_p50_mbps, r.jain, r.bler_avg, r.mcs_avg, r.sinr_p5, r.sinr_p50, r.sinr_p95);
            nr_sls_free(&r);
        }
    }
    close_out(fp);
    return 0;
}

static int cmd_config_schema(void) {
    NrCfg d; nr_default_cfg(&d);
    char buf[8192];
    nr_cfg_to_json(&d, buf, sizeof(buf), "  ");
    printf("%s\n", buf);
    return 0;
}


/* ---------- P7 教学平台: 课程模块 / 排障题库 / 学员插槽 / 一键评分 ---------- */
#ifndef _WIN32
#include <dlfcn.h>
#endif
static char *read_text_file(const char *path) {
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
    if (n < 0) { fclose(f); return NULL; }
    char *s = (char *)malloc((size_t)n + 1);
    if (s && fread(s, 1, (size_t)n, f) != (size_t)n) { free(s); s = NULL; }
    if (s) s[n] = 0;
    fclose(f);
    return s;
}

/* 学员动态库: 导出 student_<slot> (如 student_crc24a), 找到几个注册几个; 返回注册数, 出错 -1 */
static int edu_load_slot_lib(const char *path) {
#ifdef _WIN32
    (void)path; fprintf(stderr, "em3d_cli: --slot-lib 只在 Linux/macOS 上支持 (Windows 请用 Python 绑定注册回调)\n"); return -1;
#else
    void *h = dlopen(path, RTLD_NOW | RTLD_LOCAL);
    if (!h) { fprintf(stderr, "em3d_cli: dlopen %s failed: %s\n", path, dlerror()); return -1; }
    int n = 0;
    for (int i = 0; i < edu_slot_count(); i++) {
        char sym[64]; snprintf(sym, sizeof(sym), "student_%s", edu_slot_name(i));
        void *fn = dlsym(h, sym);
        if (fn) { edu_slot_set(edu_slot_name(i), fn); fprintf(stderr, "[edu] slot %-10s <- %s:%s\n", edu_slot_name(i), path, sym); n++; }
    }
    if (!n) fprintf(stderr, "em3d_cli: %s exports no student_<slot> symbol\n", path);
    return n ? n : -1;
#endif
}

static const EduProblem *edu_find_problem(const char *id) {
    for (int i = 0; i < edu_problem_count(); i++) if (!strcmp(edu_problem(i)->id, id)) return edu_problem(i);
    return NULL;
}

static void edu_print_module(FILE *o, const EduModule *m, int full) {
    fprintf(o, "%-6s [%s] %s\n", m->id, m->level, m->title);
    if (!full) return;
    fprintf(o, "  原理: %s\n  公式: %s\n  代码: %s\n  可视化: %s\n  实验: %s\n  预期: %s\n", m->principle, m->formula, m->code, m->visual, m->lab_cmd, m->lab_expect);
    for (int a = 0; a < anim_count(); a++)   /* 动画登记表按模块自动进课件 (P10) */
        if (!strcmp(anim_get(a)->module, m->id))
            fprintf(o, "  动画: %s %s (em3d_cli anim run %s --html %s.html; GUI 课程模块 → 动画)\n", anim_get(a)->id, anim_get(a)->title, anim_get(a)->id, anim_get(a)->id);
    for (int q = 0; q < m->n_quiz; q++)
        fprintf(o, "  自测 %s: %s%s%s\n", m->quiz[q].id, m->quiz[q].question, m->quiz[q].options ? "  " : "", m->quiz[q].options ? m->quiz[q].options : "");
}

static int cmd_edu(int argc, char **argv) {
    const char *sub = argc >= 3 ? argv[2] : "help";
    const char *out = NULL, *answers = NULL, *id = NULL;
    int ntb = 40, full = 0, clean = 0;
    for (int i = 3; i < argc; i++) {
        if (!strcmp(argv[i], "--out") && i + 1 < argc) out = argv[++i];
        else if (!strcmp(argv[i], "--answers") && i + 1 < argc) answers = argv[++i];
        else if (!strcmp(argv[i], "--ntb") && i + 1 < argc) ntb = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--slot-lib") && i + 1 < argc) { if (edu_load_slot_lib(argv[++i]) < 0) return 2; }
        else if (!strcmp(argv[i], "--full")) full = 1;
        else if (!strcmp(argv[i], "--clean")) clean = 1;
        else if (argv[i][0] != '-' && !id) id = argv[i];
        else { fprintf(stderr, "em3d_cli edu: unknown option %s\n", argv[i]); return 2; }
    }
    if (ntb < 1 || ntb > 100000) { fprintf(stderr, "em3d_cli edu: bad --ntb\n"); return 2; }
    FILE *o = stdout;
    if (out && strcmp(out, "-")) { o = fopen(out, "w"); if (!o) { perror(out); return 1; } }
    int rc = 0;
    if (!strcmp(sub, "modules")) {
        int hit = 0;
        for (int i = 0; i < edu_module_count(); i++) {
            const EduModule *m = edu_module(i);
            if (id && strcmp(id, m->id)) continue;
            edu_print_module(o, m, full || id); hit++;
        }
        if (id && !hit) { fprintf(stderr, "em3d_cli edu: no module %s\n", id); rc = 2; }
    } else if (!strcmp(sub, "problems")) {
        for (int i = 0; i < edu_problem_count(); i++) {
            const EduProblem *p = edu_problem(i);
            fprintf(o, "%-4s [%s] %s\n     现象: %s\n     场景: %s\n     提示: %s\n", p->id, p->level, p->title, p->symptom, p->setup, p->hint);
        }
        fprintf(o, "根因选项:");
        for (int f = 1; f < NR_FAULT_COUNT; f++) fprintf(o, " %s", nr_fault_name(f));
        fprintf(o, "\n");
    } else if (!strcmp(sub, "run")) {   /* 跑一道排障题: 带故障 (默认) 或 --clean 参考, 打印症状指标 */
        const EduProblem *p = id ? edu_find_problem(id) : NULL;
        if (!p) { fprintf(stderr, "em3d_cli edu run: need a problem id (F01..)\n"); rc = 2; }
        else {
            EduSymptom s;
            if (edu_problem_measure(p, !clean, ntb, &s)) { fprintf(stderr, "em3d_cli edu run: setup failed\n"); rc = 1; }
            else {
                fprintf(o, "# problem=%s variant=%s n_tb=%d\nmetric,value\n", p->id, clean ? "reference" : "faulty", s.n_tb);
                fprintf(o, "bler,%.4f\nbler_first_tx,%.4f\nevm_pct,%.3f\npost_sinr_db,%.3f\nce_mse_db,%.3f\nne_est_var,%.6g\nllr_mean_abs,%.4f\n",
                        s.bler, s.bler_first_tx, s.evm_pct, s.post_sinr_db, s.ce_mse_db, s.ne_est_var, s.llr_mean_abs);
            }
        }
    } else if (!strcmp(sub, "slots")) {
        for (int i = 0; i < edu_slot_count(); i++) fprintf(o, "%-10s student_%s  %s\n", edu_slot_name(i), edu_slot_name(i), edu_slot_doc(i));
    } else if (!strcmp(sub, "template")) {
        static char buf[65536];
        edu_answers_template(buf, sizeof(buf));
        fputs(buf, o);
    } else if (!strcmp(sub, "grade")) {
        char *ans = NULL;
        if (answers && !(ans = read_text_file(answers))) { perror(answers); rc = 1; }
        else {
            static char buf[1 << 18];
            double sc = 0, mx = 0;
            int n = edu_grade_all(ans, ntb, buf, sizeof(buf), &sc, &mx);
            if (n < 0) { fprintf(stderr, "em3d_cli edu grade: bad answers JSON\n"); rc = 2; }
            else { fputs(buf, o); fprintf(stderr, "[edu] score %.2f / %.0f\n", sc, mx); }
        }
        free(ans);
    } else {
        fprintf(o == stdout ? stdout : o,
            "em3d_cli edu modules [ID] [--full]         课程模块 (六段: 原理/公式/代码/可视化/实验/自测)\n"
            "em3d_cli edu problems                      排障题库 (现象/场景/提示) + 根因选项\n"
            "em3d_cli edu run F01 [--clean] [--ntb N]   跑一道排障题 (带隐藏故障 / --clean 无故障参考), 输出症状指标\n"
            "em3d_cli edu slots                         学员插槽接口 (动态库导出 student_<slot>)\n"
            "em3d_cli edu template [--out answers.json] 答题模板\n"
            "em3d_cli edu grade [--answers a.json] [--slot-lib libstu.so] [--ntb N] [--out grade.json]  一键评分 (成绩 JSON)\n");
        rc = strcmp(sub, "help") ? 2 : 0;
    }
    if (o != stdout) fclose(o);
    return rc;
}

/* ---- 动画引擎 (P10) ---- */
static int anim_emit(const AnimBus *b, const char *hdr, const char *json, const char *html, const char *title, int frames, FILE *o) {
    if (json && anim_bus_save_json(b, json, hdr)) { perror(json); return 1; }
    if (html && anim_export_html(b, html, title, hdr)) { perror(html); return 1; }
    fprintf(o, "frames=%ld tracks=%d timebase_unit=%s hash=%016llx\n", anim_bus_nframes(b), anim_bus_ntracks(b),
            anim_bus_unit(b), (unsigned long long)anim_bus_hash(b));
    if (frames)
        for (long i = 0; i < anim_bus_nframes(b); i++) fprintf(o, "%ld,%.6g,%s\n", i, anim_bus_time(b, i), anim_bus_caption(b, i));
    return 0;
}
static int cmd_anim(int argc, char **argv) {
    const char *sub = argc >= 3 ? argv[2] : "help";
    const char *id = NULL, *json = NULL, *html = NULL, *clk = NULL, *filter = NULL, *sgn = NULL;
    const char *sets[ANIM_MAX_PARAMS * 2]; int nset = 0, frames = 0;
    uint64_t seed = 1;
    for (int i = 3; i < argc; i++) {
        if (!strcmp(argv[i], "--json") && i + 1 < argc) json = argv[++i];
        else if (!strcmp(argv[i], "--html") && i + 1 < argc) html = argv[++i];
        else if (!strcmp(argv[i], "--seed") && i + 1 < argc) seed = strtoull(argv[++i], NULL, 0);
        else if (!strcmp(argv[i], "--set") && i + 1 < argc && nset < (int)(sizeof sets / sizeof sets[0])) sets[nset++] = argv[++i];
        else if (!strcmp(argv[i], "--clk") && i + 1 < argc) clk = argv[++i];
        else if (!strcmp(argv[i], "--filter") && i + 1 < argc) filter = argv[++i];
        else if (!strcmp(argv[i], "--signed") && i + 1 < argc) sgn = argv[++i];
        else if (!strcmp(argv[i], "--frames")) frames = 1;
        else if (argv[i][0] != '-' && !id) id = argv[i];
        else { fprintf(stderr, "em3d_cli anim: unknown option %s\n", argv[i]); return 2; }
    }
    FILE *o = stdout;
    if (!strcmp(sub, "list")) {
        for (int i = 0; i < anim_count(); i++) {
            const AnimDef *d = anim_get(i);
            fprintf(o, "%-20s %s %s [%s] %s  <- %s\n", d->id, d->module, d->level, d->priority, d->title, d->source);
            for (int k = 0; k < d->n_params; k++)
                fprintf(o, "    --set %s=%g  (%g..%g) %s\n", d->params[k].name, d->params[k].def, d->params[k].lo, d->params[k].hi, d->params[k].desc);
        }
        return 0;
    }
    if (!strcmp(sub, "run")) {
        const AnimDef *d = anim_find(id);
        if (!d) { fprintf(stderr, "em3d_cli anim run: unknown animation %s (em3d_cli anim list)\n", id ? id : "(none)"); return 2; }
        AnimArgs a; anim_args_default(d, &a, seed);
        for (int k = 0; k < nset; k++) {
            char key[64]; const char *eq = strchr(sets[k], '=');
            if (!eq || (size_t)(eq - sets[k]) >= sizeof key) { fprintf(stderr, "em3d_cli anim: bad --set %s\n", sets[k]); return 2; }
            memcpy(key, sets[k], (size_t)(eq - sets[k])); key[eq - sets[k]] = 0;
            if (anim_args_set(d, &a, key, atof(eq + 1))) { fprintf(stderr, "em3d_cli anim: bad parameter %s\n", sets[k]); return 2; }
        }
        AnimBus *b = anim_bus_new(1 << 16);
        if (!b) return 1;
        long n = anim_run(d, &a, b);
        int rc = 1;
        if (n > 0) {
            char hdr[2048]; anim_header_json(d, &a, b, hdr, sizeof hdr);
            rc = anim_emit(b, hdr, json, html, d->title, frames, o);
        } else fprintf(stderr, "em3d_cli anim run: %s failed\n", d->id);
        anim_bus_free(b);
        return rc;
    }
    if (!strcmp(sub, "replay") || !strcmp(sub, "vcd")) {
        if (!id) { fprintf(stderr, "em3d_cli anim %s: need a file\n", sub); return 2; }
        AnimBus *b = anim_bus_new(1 << 20);
        if (!b) return 1;
        char err[256] = "";
        long n = !strcmp(sub, "replay") ? (anim_bus_load_json(b, id, err, sizeof err) ? -1 : anim_bus_nframes(b))
                                        : anim_vcd_load(b, id, clk, filter, sgn, err, sizeof err);
        int rc = 1;
        if (n < 0) fprintf(stderr, "em3d_cli anim %s: %s\n", sub, err);
        else {
            char hdr[512];
            snprintf(hdr, sizeof hdr, "{\"id\":\"%s\",\"source\":\"%s\",\"git\":\"%s\"}", !strcmp(sub, "vcd") ? "vcd" : "replay", sub, em3d_git_hash());
            rc = anim_emit(b, hdr, json, html, id, frames, o);
        }
        anim_bus_free(b);
        return rc;
    }
    fprintf(stdout,
        "em3d_cli anim list                                   已登记的动画 (id、课程模块、驱动函数、参数)\n"
        "em3d_cli anim run ID [--seed N] [--set k=v]... [--json f.json] [--html f.html] [--frames]\n"
        "                                                     跑引擎生成帧; 打印帧数与校验和 (同一 seed 逐帧一致)\n"
        "em3d_cli anim replay f.json [--html f.html]          离线回放转储, 校验和与原始运行相同\n"
        "em3d_cli anim vcd wave.vcd [--clk clk] [--filter s] [--signed a,b] [--json ..] [--html ..]\n"
        "                                                     RTL 波形导入: 每个时钟上升沿一帧\n");
    return strcmp(sub, "help") ? 2 : 0;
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
    if (!strcmp(argv[1], "pdcch-demo"))    return cmd_pdcch_demo(argc, argv);
    if (!strcmp(argv[1], "nr-grid"))       return cmd_nr_grid(argc, argv);
    if (!strcmp(argv[1], "chan-model"))    return cmd_chan_model(argc, argv);
    if (!strcmp(argv[1], "pathloss"))      return cmd_pathloss(argc, argv);
    if (!strcmp(argv[1], "sync-sweep"))    return cmd_sync_sweep(argc, argv);
    if (!strcmp(argv[1], "ce-stats"))      return cmd_ce_stats(argc, argv);
    if (!strcmp(argv[1], "olla"))          return cmd_olla(argc, argv);
    if (!strcmp(argv[1], "rf-chain"))      return cmd_rf_chain(argc, argv);
    if (!strcmp(argv[1], "fx-table"))      return cmd_fx_table(argc, argv);
    if (!strcmp(argv[1], "fx-vectors"))    return cmd_fx_vectors(argc, argv);
    if (!strcmp(argv[1], "fx-loss"))       return cmd_fx_loss(argc, argv);
    if (!strcmp(argv[1], "sls"))           return cmd_sls(argc, argv);
    if (!strcmp(argv[1], "edu"))           return cmd_edu(argc, argv);
    if (!strcmp(argv[1], "anim"))          return cmd_anim(argc, argv);
    if (!strcmp(argv[1], "config-schema")) return cmd_config_schema();
    if (!strcmp(argv[1], "--version") || !strcmp(argv[1], "version")) { printf("em3d %s\n", em3d_git_hash()); return 0; }
    usage();
    return 1;
}
