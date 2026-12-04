/* nr_cfg.c — NrCfg 的字段表 (schema)、JSON 配置读写、配置哈希与按名访问
 *
 * 字段表是 NrCfg 的唯一“说明书”: JSON 配置文件、CLI --save-config、Python 绑定
 * (nr_cfg_set/nr_cfg_get) 和配置哈希都从这张表派生。给 NrCfg 加字段时请同步加一行,
 * tests/test_run_meta.c 会检查表覆盖了结构体的全部字节。
 */
#include "em3d/nr_sls.h"
#include "em3d/nr_phy.h"
#include "em3d/json.h"
#include "em3d/channel.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

typedef enum { F_INT, F_DBL, F_FLT, F_U64 } FieldKind;

typedef struct {
    const char  *name;
    FieldKind    kind;
    size_t       off;
    size_t       size;
    const char  *enums;   /* 枚举字段: 以 '|' 分隔的名称, 下标即取值; 非枚举为 NULL */
    double       lo, hi;  /* 合法范围 (闭区间) */
    const char  *doc;
} NrCfgField;

#define FI(n, lo, hi, doc)     { #n, F_INT, offsetof(NrCfg, n), sizeof(((NrCfg *)0)->n), NULL, lo, hi, doc }
#define FE(n, en, doc)         { #n, F_INT, offsetof(NrCfg, n), sizeof(((NrCfg *)0)->n), en, 0, 0, doc }
#define FD(n, lo, hi, doc)     { #n, F_DBL, offsetof(NrCfg, n), sizeof(((NrCfg *)0)->n), NULL, lo, hi, doc }
#define FF(n, lo, hi, doc)     { #n, F_FLT, offsetof(NrCfg, n), sizeof(((NrCfg *)0)->n), NULL, lo, hi, doc }

static const NrCfgField k_fields[] = {
    FI(mcs_table, 0, 1, "0: 64QAM 表 5.1.3.1-1, 1: 256QAM 表 5.1.3.1-2"),
    FI(mcs, 0, 28, "MCS 索引"),
    FI(n_prb, 1, 273, "分配 PRB 数"),
    FI(n_sym, 2, 14, "PDSCH 符号数 (含 1 个 DM-RS 符号)"),
    FI(n_dmrs_prb, 0, 12, "每 PRB DM-RS RE 数"),
    FD(scs_khz, 15, 120, "子载波间隔 kHz"),
    FI(n_rx, 1, 4, "接收天线数 1/2/4"),
    FI(n_layers, 1, 4, "空间复用层数"),
    FI(n_id, 0, 1007, "小区 ID / 加扰 ID"),
    FI(rv, 0, 3, "冗余版本"),
    FD(snr_db, -50, 80, "每接收天线平均 SNR dB"),
    FD(interf_inr_db, -200, 60, "同频干扰 INR dB (<= -90 关闭)"),
    FD(interf_aoa_rad, -7, 7, "干扰到达方位角 rad"),
    FI(interf_rb_start, -1, 272, "局部干扰起始 RB (<0 全带)"),
    FI(interf_rb_count, 0, 273, "局部干扰 RB 数"),
    FE(ce_mode, "ideal|ls|dft|lmmse", "信道估计算法"),
    FE(ne_mode, "ideal|diff|nr_bb", "噪声估计算法"),
    FE(eq_mode, "zf|mmse|rml", "MIMO 检测算法"),
    FI(mrc_en, 0, 1, "1 = 关闭 IRC 白化 (MRC)"),
    FI(rawce_fixed, 0, 1, "1 = RAWCE 定点解扰"),
    FI(llr_s8_3, 0, 1, "1 = LLR S(8,3) 量化"),
    FI(remove_tau0, 0, 1, "1 = 首径定时同步"),
    FE(harq_mode, "none|cc|ir", "HARQ 合并方式"),
    FI(max_retx, 1, 4, "最大传输次数"),
    FI(ldpc_max_iter, 1, 100, "LDPC 最大迭代次数"),
    FF(ldpc_offset, 0, 4, "Layered OMS offset"),
    FI(ldpc_q_bits, 0, 16, "0 = 浮点, >0 = 定点信道 LLR 位宽"),
    FI(ldpc_q_frac, 0, 8, "定点小数位宽"),
    FE(ldpc_algo, "oms|nms|msa|spa", "LDPC 译码算法"),
    FE(polar_algo, "sc|cascl", "Polar 译码算法"),
    FE(rat_mode, "nr|lte", "制式"),
    FD(ue_speed_kmh, 0, 1000, "UE 速度 km/h"),
    FD(cfo_hz, -1e6, 1e6, "载波频偏 Hz"),
    FI(cfo_comp_en, 0, 1, "1 = CFO 估计与补偿"),
    FD(sto_samples, -1e4, 1e4, "符号定时偏移 (采样点)"),
    FI(sto_comp_en, 0, 1, "1 = STO 估计与补偿"),
    FI(adc_bits, 0, 24, "0 = 浮点, 否则 ADC 位宽"),
    FI(snr_from_rt3, 0, 1, "1 = SNR 由射线追踪接收功率联动"),
    FI(pmi_precoding_en, 0, 1, "1 = 闭环 PMI 预编码"),
    FI(auto_ri_en, 0, 1, "1 = 自动 RI 降秩"),
    FI(ptrs_en, 0, 1, "1 = PT-RS CPE 消除"),
    FI(lte_crs_ic_en, 0, 1, "1 = LTE CRS-IC"),
    FD(pa_ibo_db, 0, 40, "PA 输入回退 dB (0 = 理想)"),
    FI(cfr_en, 0, 1, "1 = CFR 削峰"),
    FI(dpd_en, 0, 1, "1 = DPD 数字预失真线性化功放"),
    FD(phase_noise_dbc, -200, 0, "相噪 dBc/Hz (0 = 无)"),
    FD(iq_gain_imb_db, -10, 10, "I/Q 幅度失配 dB"),
    FD(iq_phase_imb_deg, -45, 45, "I/Q 相位失配 deg"),
    FD(noise_floor_dbm, -200, 0, "接收噪声总功率 dBm (0 = 按 SNR)"),
    FD(oob_interf_dbm, -200, 30, "带外干扰功率 dBm (0 或 <= -130 关闭)"),
    FD(oob_interf_offset_mhz, -1000, 1000, "带外干扰中心频偏 MHz"),
    FI(probe_sc, 0, 3275, "单子载波追踪的子载波索引"),
    FI(fault, 0, NR_FAULT_COUNT - 1, "教学故障注入 (0 = 无, 见 em3d_cli fault-list)"),
    { "seed", F_U64, offsetof(NrCfg, seed), sizeof(uint64_t), NULL, 0, 0, "随机种子 (uint64, 全部随机数由此派生)" },
};
#define N_FIELDS ((int)(sizeof(k_fields) / sizeof(k_fields[0])))

int nr_cfg_field_count(void) { return N_FIELDS; }

const char *nr_cfg_field_name(int i) {
    return (i >= 0 && i < N_FIELDS) ? k_fields[i].name : NULL;
}

int nr_cfg_field_layout(int i, size_t *off, size_t *size) {
    if (i < 0 || i >= N_FIELDS) return -1;
    if (off) *off = k_fields[i].off;
    if (size) *size = k_fields[i].size;
    return 0;
}

static const NrCfgField *find_field(const char *key) {
    for (int i = 0; i < N_FIELDS; i++) if (!strcmp(k_fields[i].name, key)) return &k_fields[i];
    return NULL;
}

static int enum_count(const char *en) {
    int n = 1;
    for (; *en; en++) if (*en == '|') n++;
    return n;
}

/* 枚举名 -> 下标; 不存在返回 -1 */
static int enum_lookup(const char *en, const char *name) {
    size_t nl = strlen(name);
    int idx = 0;
    const char *p = en;
    while (1) {
        const char *bar = strchr(p, '|');
        size_t l = bar ? (size_t)(bar - p) : strlen(p);
        if (l == nl && !strncmp(p, name, l)) return idx;
        if (!bar) return -1;
        p = bar + 1; idx++;
    }
}

static void enum_name(const char *en, int v, char *buf, size_t cap) {
    const char *p = en;
    for (int i = 0; i < v && p; i++) { p = strchr(p, '|'); if (p) p++; }
    if (!p || v < 0) { snprintf(buf, cap, "%d", v); return; }
    const char *bar = strchr(p, '|');
    size_t l = bar ? (size_t)(bar - p) : strlen(p);
    if (l >= cap) l = cap - 1;
    memcpy(buf, p, l); buf[l] = 0;
}

static int set_num(NrCfg *cfg, const NrCfgField *f, double v, int is_int, long long iv, char *err, size_t cap) {
    char *base = (char *)cfg + f->off;
    if (!isfinite(v)) { if (err) snprintf(err, cap, "%s: value must be finite", f->name); return -1; }
    switch (f->kind) {
    case F_U64:
        if (!is_int || v < 0) { if (err) snprintf(err, cap, "%s: expected a non-negative integer", f->name); return -1; }
        { uint64_t u = (uint64_t)iv; memcpy(base, &u, sizeof(u)); }
        return 0;
    case F_INT: {
        double lo = f->lo, hi = f->hi;
        if (f->enums) { lo = 0; hi = enum_count(f->enums) - 1; }
        if (!is_int) { if (err) snprintf(err, cap, "%s: expected an integer", f->name); return -1; }
        if ((double)iv < lo || (double)iv > hi) {
            if (err) snprintf(err, cap, "%s: %lld out of range [%g, %g]", f->name, iv, lo, hi);
            return -1;
        }
        int x = (int)iv; memcpy(base, &x, sizeof(x));
        return 0;
    }
    case F_DBL:
    case F_FLT:
        if (v < f->lo || v > f->hi) {
            if (err) snprintf(err, cap, "%s: %g out of range [%g, %g]", f->name, v, f->lo, f->hi);
            return -1;
        }
        if (f->kind == F_DBL) memcpy(base, &v, sizeof(v));
        else { float x = (float)v; memcpy(base, &x, sizeof(x)); }
        return 0;
    }
    return -1;
}

int nr_cfg_set(NrCfg *cfg, const char *key, double value) {
    const NrCfgField *f = cfg && key ? find_field(key) : NULL;
    if (!f) return -1;
    int is_int = (value == floor(value)) && fabs(value) < 9.0e15;
    return set_num(cfg, f, value, is_int, is_int ? (long long)value : 0, NULL, 0);
}

int nr_cfg_set_str(NrCfg *cfg, const char *key, const char *value) {
    const NrCfgField *f = cfg && key && value ? find_field(key) : NULL;
    if (!f) return -1;
    if (f->enums) {
        int e = enum_lookup(f->enums, value);
        if (e >= 0) { memcpy((char *)cfg + f->off, &e, sizeof(e)); return 0; }
    }
    char *end;
    if (f->kind == F_U64) {
        unsigned long long u = strtoull(value, &end, 0);
        if (end == value || *end) return -1;
        uint64_t x = (uint64_t)u; memcpy((char *)cfg + f->off, &x, sizeof(x));
        return 0;
    }
    double v = strtod(value, &end);
    if (end == value || *end) return -1;
    return nr_cfg_set(cfg, key, v);
}

int nr_cfg_get(const NrCfg *cfg, const char *key, double *value) {
    const NrCfgField *f = cfg && key && value ? find_field(key) : NULL;
    if (!f) return -1;
    const char *base = (const char *)cfg + f->off;
    switch (f->kind) {
    case F_INT: { int x; memcpy(&x, base, sizeof(x)); *value = x; return 0; }
    case F_DBL: { double x; memcpy(&x, base, sizeof(x)); *value = x; return 0; }
    case F_FLT: { float x; memcpy(&x, base, sizeof(x)); *value = x; return 0; }
    case F_U64: { uint64_t x; memcpy(&x, base, sizeof(x)); *value = (double)x; return 0; }
    }
    return -1;
}

int nr_cfg_from_json(NrCfg *cfg, const Em3dJsonNode *obj, char *err, size_t err_cap) {
    if (err && err_cap) err[0] = 0;
    if (!cfg || !obj || obj->type != EM3D_JSON_OBJECT) {
        if (err) snprintf(err, err_cap, "nr: expected a JSON object");
        return -1;
    }
    for (const Em3dJsonNode *c = obj->child; c; c = c->next) {
        const NrCfgField *f = find_field(c->key);
        char tmp[200];
        if (!f) {
            if (err) snprintf(err, err_cap, "%d:%d: unknown NrCfg field \"%s\"", c->line, c->col, c->key);
            return -1;
        }
        int rc;
        if (c->type == EM3D_JSON_NUMBER) {
            rc = set_num(cfg, f, c->num, c->is_int, c->ival, tmp, sizeof(tmp));
        } else if (c->type == EM3D_JSON_BOOL && f->kind == F_INT && !f->enums && f->lo == 0 && f->hi == 1) {
            rc = set_num(cfg, f, c->num, 1, (long long)c->num, tmp, sizeof(tmp));
        } else if (c->type == EM3D_JSON_STRING && f->enums) {
            int e = enum_lookup(f->enums, c->str);
            rc = (e >= 0) ? set_num(cfg, f, e, 1, e, tmp, sizeof(tmp)) : -1;
            if (e < 0) {
                char opts[128]; snprintf(opts, sizeof(opts), "%s", f->enums);
                snprintf(tmp, sizeof(tmp), "%s: unknown value \"%s\" (one of %s)", f->name, c->str, opts);
            }
        } else {
            snprintf(tmp, sizeof(tmp), "%s: unexpected %s value", f->name, em3d_json_type_name(c->type));
            rc = -1;
        }
        if (rc) {
            if (err) snprintf(err, err_cap, "%d:%d: %s", c->line, c->col, tmp);
            return -1;
        }
    }
    return 0;
}

/* 最短往返表示: 先试 15 位有效数字, 读回不等再用 17 位 (保证逐比特还原) */
void em3d_fmt_double(char *buf, size_t cap, double v) {
    snprintf(buf, cap, "%.15g", v);
    if (strtod(buf, NULL) != v) snprintf(buf, cap, "%.17g", v);
    /* JSON 不允许 "inf"/"nan"; 字段表的范围检查保证不会出现, 这里兜底 */
    if (!isfinite(v)) snprintf(buf, cap, "0");
}

static void fmt_float(char *buf, size_t cap, float v) {
    snprintf(buf, cap, "%.7g", (double)v);
    if ((float)strtod(buf, NULL) != v) snprintf(buf, cap, "%.9g", (double)v);
}

size_t nr_cfg_to_json(const NrCfg *cfg, char *buf, size_t cap, const char *indent) {
    size_t n = 0;
    const char *ind = indent ? indent : "";
    const char *nl = indent ? "\n" : "";
#define APPEND(...) do { int k_ = snprintf(buf ? buf + n : NULL, (buf && n < cap) ? cap - n : 0, __VA_ARGS__); if (k_ > 0) n += (size_t)k_; } while (0)
    APPEND("{%s", nl);
    for (int i = 0; i < N_FIELDS; i++) {
        const NrCfgField *f = &k_fields[i];
        const char *base = (const char *)cfg + f->off;
        char val[64];
        switch (f->kind) {
        case F_INT: {
            int x; memcpy(&x, base, sizeof(x));
            if (f->enums) { char nm[32]; enum_name(f->enums, x, nm, sizeof(nm));
                            if (enum_lookup(f->enums, nm) == x) snprintf(val, sizeof(val), "\"%s\"", nm);
                            else snprintf(val, sizeof(val), "%d", x); }
            else snprintf(val, sizeof(val), "%d", x);
            break;
        }
        case F_DBL: { double x; memcpy(&x, base, sizeof(x)); em3d_fmt_double(val, sizeof(val), x); break; }
        case F_FLT: { float x; memcpy(&x, base, sizeof(x)); fmt_float(val, sizeof(val), x); break; }
        case F_U64: { uint64_t x; memcpy(&x, base, sizeof(x)); snprintf(val, sizeof(val), "%llu", (unsigned long long)x); break; }
        }
        APPEND("%s\"%s\":%s%s%s%s", ind, f->name, indent ? " " : "", val, i + 1 < N_FIELDS ? "," : "", nl);
    }
    APPEND("}");
#undef APPEND
    if (buf && cap) buf[n < cap ? n : cap - 1] = 0;
    return n;
}

uint64_t em3d_hash64(const void *data, size_t len) {
    /* FNV-1a 64: 简单、跨平台确定, 用于给配置打指纹 (不是密码学哈希) */
    const unsigned char *p = (const unsigned char *)data;
    uint64_t h = 0xcbf29ce484222325ULL;
    for (size_t i = 0; i < len; i++) { h ^= p[i]; h *= 0x100000001b3ULL; }
    return h;
}

uint64_t nr_cfg_hash(const NrCfg *cfg) {
    char buf[8192];
    size_t n = nr_cfg_to_json(cfg, buf, sizeof(buf), NULL);
    if (n >= sizeof(buf)) n = sizeof(buf) - 1;
    return em3d_hash64(buf, n);
}

/* ---------- Python / 脚本绑定用的按名访问 (避免脚本侧复刻结构体布局) ---------- */

size_t em3d_sizeof(const char *type_name) {
    if (!type_name) return 0;
    if (!strcmp(type_name, "NrCfg")) return sizeof(NrCfg);
    if (!strcmp(type_name, "NrResult")) return sizeof(NrResult);
    if (!strcmp(type_name, "PathList")) return sizeof(PathList);
    if (!strcmp(type_name, "NrSlsCfg")) return sizeof(NrSlsCfg);
    if (!strcmp(type_name, "NrSlsResult")) return sizeof(NrSlsResult);
    return 0;
}

typedef struct { const char *name; size_t off; char kind; } ResField; /* kind: d=double f=float i=int */
#define RD(n) { #n, offsetof(NrResult, n), 'd' }
#define RF(n) { #n, offsetof(NrResult, n), 'f' }
#define RI(n) { #n, offsetof(NrResult, n), 'i' }

int nr_result_get(const NrResult *res, const char *key, double *value) {
    static const ResField k_res[] = {
        RD(bler), RD(ber), RD(throughput_mbps), RD(ce_mse_db), RD(ne_est_var), RD(avg_iters),
        RD(evm_pct), RD(post_sinr_db), RI(tbs), RI(crc_ok), RI(tx_used), RI(n_layers_used),
        RI(n_tb_run), RI(n_tb_err), RD(bler_ci_lo), RD(bler_ci_hi),
    };
    if (!res || !key || !value) return -1;
    for (size_t i = 0; i < sizeof(k_res) / sizeof(k_res[0]); i++) {
        if (strcmp(k_res[i].name, key)) continue;
        const char *b = (const char *)res + k_res[i].off;
        if (k_res[i].kind == 'd') { double x; memcpy(&x, b, sizeof(x)); *value = x; }
        else if (k_res[i].kind == 'f') { float x; memcpy(&x, b, sizeof(x)); *value = x; }
        else { int x; memcpy(&x, b, sizeof(x)); *value = x; }
        return 0;
    }
    return -1;
}
