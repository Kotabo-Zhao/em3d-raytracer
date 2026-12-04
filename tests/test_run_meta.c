/* test_run_meta.c — 工程底座回归测试: 配置文件 / 元数据 / 置信区间 / 停止规则 / 探针与 .npy
   覆盖:
   (1) JSON 解析器: 合法文档、转义、错误定位 (行:列)、重复键、尾随字符;
   (2) NrCfg 字段表: 覆盖结构体全部字段 (按对齐规则精确推算偏移), JSON 往返逐比特一致,
       未知字段 / 越界 / 类型错误 / 枚举名错误都被拒绝;
   (3) Wilson 区间的已知数值与端点;
   (4) nr_run_avg 结果与线程划分无关、nr_run_until 停止规则与 TB 种子序列;
   (5) 探针: 名称/形状/类型、与 NrResult 统计口径一致、开探针不改变仿真结果、.npy 往返。 */
#include "test_harness.h"
#include "em3d/nr_phy.h"
#include "em3d/channel.h"
#include "em3d/json.h"
#include "em3d/npy.h"
#include "em3d/platform.h"
#include <stdint.h>
#include <math.h>

#if defined(_WIN32)
#include <direct.h>
#define test_mkdir(p) _mkdir(p)
#define test_rmdir(p) _rmdir(p)
#else
#include <sys/stat.h>
#include <unistd.h>
#define test_mkdir(p) mkdir((p), 0755)
#define test_rmdir(p) rmdir(p)
#endif

static Em3dJson *parse(const char *s, char *err) { return em3d_json_parse(s, strlen(s), err, 128); }

static void test_json(void) {
    char err[128];
    Em3dJson *d = parse(" {\"a\": [1, -2.5e1, true, null], \"s\": \"x\\n\\u4e2d\\ud83d\\ude00\", \"o\": {\"k\": 18446744073709551615}} ", err);
    CHECK("json: valid document parses", d != NULL);
    if (d) {
        const Em3dJsonNode *r = em3d_json_root(d);
        const Em3dJsonNode *a = em3d_json_get(r, "a");
        CHECK("json: array with 4 children", a && a->type == EM3D_JSON_ARRAY && a->n_child == 4);
        CHECK("json: numbers (int / float with exponent)", a && a->child->is_int && a->child->ival == 1
              && !a->child->next->is_int && a->child->next->num == -25.0);
        CHECK("json: true / null", a && a->child->next->next->type == EM3D_JSON_BOOL && a->child->next->next->num == 1.0
              && a->child->next->next->next->type == EM3D_JSON_NULL);
        const Em3dJsonNode *s = em3d_json_get(r, "s");
        CHECK("json: escapes, BMP and surrogate pair to UTF-8", s && !strcmp(s->str, "x\n\xe4\xb8\xad\xf0\x9f\x98\x80"));
        const Em3dJsonNode *k = em3d_json_get(em3d_json_get(r, "o"), "k");
        CHECK("json: uint64 max kept exactly", k && k->is_int && (uint64_t)k->ival == UINT64_MAX);
        em3d_json_free(d);
    }
    d = parse("{\n  \"a\": 1,\n  \"b\": tru\n}", err);
    CHECK("json: bad literal rejected with line:col", d == NULL && !strncmp(err, "3:8:", 4));
    d = parse("{\"a\":1,\"a\":2}", err);
    CHECK("json: duplicate key rejected", d == NULL && strstr(err, "duplicate key") != NULL);
    d = parse("{\"a\":1} x", err);
    CHECK("json: trailing characters rejected", d == NULL && strstr(err, "trailing") != NULL);
    d = parse("[01]", err);
    CHECK("json: leading zero rejected", d == NULL);
    d = parse("{\"a\":1,}", err);
    CHECK("json: trailing comma rejected", d == NULL);
    char deep[300];
    memset(deep, '[', 100); deep[100] = 0;
    d = parse(deep, err);
    CHECK("json: nesting depth limited", d == NULL && strstr(err, "deep") != NULL);
}

static void test_cfg_schema(void) {
    /* 字段表必须覆盖 NrCfg 的每个字段: 按 C 对齐规则 (标量对齐 = 自身大小) 逐个推算偏移,
       与 offsetof 完全吻合且末尾对齐到 sizeof(NrCfg), 说明中间没有被漏掉的字段 */
    size_t pos = 0, max_align = 1;
    int ok = 1;
    for (int i = 0; i < nr_cfg_field_count(); i++) {
        size_t off = 0, sz = 0;
        nr_cfg_field_layout(i, &off, &sz);
        size_t al = sz;
        if (al > max_align) max_align = al;
        size_t expect = (pos + al - 1) / al * al;
        if (off != expect) { ok = 0; printf("    field %s at %zu, expected %zu\n", nr_cfg_field_name(i), off, expect); }
        pos = off + sz;
    }
    pos = (pos + max_align - 1) / max_align * max_align;
    CHECK("cfg: field table covers every NrCfg member", ok && pos == sizeof(NrCfg));

    NrCfg a, b;
    nr_default_cfg(&a);
    a.snr_db = 0.1; a.ldpc_offset = 0.3f; a.seed = UINT64_MAX; a.cfo_hz = -123.456789012345678;
    a.ce_mode = NR_CE_DFT; a.harq_mode = NR_HARQ_IR; a.interf_rb_start = -1;
    char buf[8192];
    size_t n = nr_cfg_to_json(&a, buf, sizeof(buf), "  ");
    char err[256];
    Em3dJson *d = em3d_json_parse(buf, n, err, sizeof(err));
    memset(&b, 0xA5, sizeof(b));
    nr_default_cfg(&b);
    int rc = d ? nr_cfg_from_json(&b, em3d_json_root(d), err, sizeof(err)) : -1;
    int same = rc == 0;
    for (int i = 0; same && i < nr_cfg_field_count(); i++) {
        size_t off, sz; nr_cfg_field_layout(i, &off, &sz);
        if (memcmp((char *)&a + off, (char *)&b + off, sz)) { same = 0; printf("    mismatch at %s\n", nr_cfg_field_name(i)); }
    }
    CHECK("cfg: JSON round trip is bit-exact (doubles, float, uint64 seed, enums)", same);
    CHECK("cfg: enums written by name", strstr(buf, "\"ce_mode\": \"dft\"") && strstr(buf, "\"harq_mode\": \"ir\""));
    CHECK("cfg: hash stable and sensitive", nr_cfg_hash(&a) == nr_cfg_hash(&b) && (b.seed ^= 1, nr_cfg_hash(&a) != nr_cfg_hash(&b)));
    em3d_json_free(d);

    static const char *const bad[] = {
        "{\"mcs\": 99}", "{\"mcs\": 1.5}", "{\"n_prb\": \"12\"}", "{\"ce_mode\": \"magic\"}",
        "{\"no_such_field\": 1}", "{\"seed\": -1}", "{\"snr_db\": [1]}",
    };
    int rejected = 0;
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        NrCfg c; nr_default_cfg(&c);
        d = em3d_json_parse(bad[i], strlen(bad[i]), err, sizeof(err));
        if (d && nr_cfg_from_json(&c, em3d_json_root(d), err, sizeof(err)) != 0 && strncmp(err, "1:", 2) == 0) rejected++;
        else printf("    not rejected: %s\n", bad[i]);
        em3d_json_free(d);
    }
    CHECK("cfg: range / type / enum / unknown-field errors reported with position", rejected == (int)(sizeof(bad) / sizeof(bad[0])));

    NrCfg c; nr_default_cfg(&c);
    double v = 0;
    CHECK("cfg: set/get by name (python binding path)",
          nr_cfg_set(&c, "ldpc_max_iter", 8) == 0 && nr_cfg_get(&c, "ldpc_max_iter", &v) == 0 && v == 8.0
          && nr_cfg_set_str(&c, "eq_mode", "zf") == 0 && c.eq_mode == MIMO_ALG_ZF
          && nr_cfg_set(&c, "mcs", 1000) != 0 && nr_cfg_set(&c, "nope", 1) != 0);
    CHECK("meta: git hash compiled in", em3d_git_hash() && em3d_git_hash()[0] != 0);
}

static void test_wilson(void) {
    double lo, hi;
    nr_wilson_ci(0, 10, 1.96, &lo, &hi);
    int ok0 = lo == 0.0 && fabs(hi - 0.27753) < 1e-4;
    nr_wilson_ci(5, 10, 1.96, &lo, &hi);
    int ok5 = fabs(lo - 0.23659) < 1e-4 && fabs(hi - 0.76341) < 1e-4;
    nr_wilson_ci(10, 10, 1.96, &lo, &hi);
    int ok10 = hi == 1.0 && fabs(lo - 0.72247) < 1e-4;
    nr_wilson_ci(0, 0, 1.96, &lo, &hi);
    CHECK("wilson: known values (0/10, 5/10, 10/10) and n=0 -> [0,1]", ok0 && ok5 && ok10 && lo == 0.0 && hi == 1.0);
    nr_wilson_ci(37, 1000, 1.96, &lo, &hi);
    CHECK("wilson: interval contains p and narrows with n", lo < 0.037 && hi > 0.037 && hi - lo < 0.025);
}

static void test_stats(void) {
    PathList pl; chan_make_preset(CHAN_PRESET_TDL_C_300NS, 3.5, 42, &pl);
    NrCfg c; nr_default_cfg(&c);
    c.n_prb = 4; c.mcs = 9; c.snr_db = 3.0; c.ldpc_max_iter = 8;
    NrResult r1, r2, r3;
    nr_run_avg(&c, &pl, 12, &r1);
    nr_run_avg(&c, &pl, 12, &r2);
    CHECK("avg: repeated run bit-identical", r1.bler == r2.bler && r1.ber == r2.ber && r1.ce_mse_db == r2.ce_mse_db
          && r1.avg_iters == r2.avg_iters && !memcmp(r1.const_i, r2.const_i, sizeof(r1.const_i)));
    CHECK("avg: counts and CI filled", r1.n_tb_run == 12 && r1.n_tb_err == (int)lround(r1.bler * 12)
          && r1.bler_ci_lo <= r1.bler && r1.bler <= r1.bler_ci_hi);
    /* 串行路径 (n_tb < 4) 跑 TB 0..2 与多线程路径同一序号的 TB 统计一致: 用 3 个 TB 的 nr_run_until 拼接验证 */
    nr_run_until(&c, &pl, 0, 3, 12, &r3);  /* 批 3 + 6 + 3 = 12, 每批种子续接 */
    CHECK("until: same TB sequence as nr_run_avg (error count / BLER identical)",
          r3.n_tb_run == 12 && r3.n_tb_err == r1.n_tb_err && r3.bler == (double)r1.n_tb_err / 12.0
          && fabs(r3.ber - r1.ber) < 1e-12);
    c.snr_db = -6.0;   /* 几乎全错: 停止规则应很快停下 */
    NrResult r4;
    nr_run_until(&c, &pl, 3, 2, 400, &r4);
    CHECK("until: stops once min_err reached (2 + 4 TBs)", r4.n_tb_run == 6 && r4.n_tb_err >= 3);
    c.snr_db = 30.0;   /* 几乎不出错: 跑满 max_tb */
    nr_run_until(&c, &pl, 3, 2, 20, &r4);
    CHECK("until: runs to max_tb when errors are rare", r4.n_tb_run == 20 && r4.bler_ci_hi < 0.2);
}

typedef struct { int n; char names[16][32]; int dtype[16]; int ndim[16]; int shape[16][3];
                 float *h_est, *h_true, *llr; uint8_t *bits; int n_h, n_llr; } Collect;

static void collect_fn(void *user, const char *name, int dtype, int ndim, const int *shape, const void *data) {
    Collect *c = (Collect *)user;
    if (c->n >= 16) return;
    snprintf(c->names[c->n], 32, "%s", name);
    c->dtype[c->n] = dtype; c->ndim[c->n] = ndim;
    size_t cnt = 1;
    for (int i = 0; i < ndim; i++) { c->shape[c->n][i] = shape[i]; cnt *= (size_t)shape[i]; }
    size_t bytes = cnt * em3d_npy_elem_size((Em3dNpyType)dtype);
    void *cp = malloc(bytes);
    memcpy(cp, data, bytes);
    if (!strcmp(name, "ce.h_est")) { c->h_est = (float *)cp; c->n_h = (int)cnt; }
    else if (!strcmp(name, "ce.h_true")) c->h_true = (float *)cp;
    else if (!strcmp(name, "llr.descr")) { c->llr = (float *)cp; c->n_llr = (int)cnt; }
    else if (!strcmp(name, "llr.tx_bits")) c->bits = (uint8_t *)cp;
    else free(cp);
    c->n++;
}

static int find(const Collect *c, const char *n) { for (int i = 0; i < c->n; i++) if (!strcmp(c->names[i], n)) return i; return -1; }

static void test_probe(void) {
    PathList pl; chan_make_preset(CHAN_PRESET_TDL_A_100NS, 3.5, 7, &pl);
    NrCfg c; nr_default_cfg(&c);
    c.n_prb = 6; c.mcs = 10; c.n_rx = 2; c.n_layers = 2; c.snr_db = 25.0; c.harq_mode = NR_HARQ_CC; c.max_retx = 2;
    Collect col; memset(&col, 0, sizeof(col));
    NrProbeSink sink = { collect_fn, &col };
    NrResult rp, rn;
    int rc1 = nr_run_probe(&c, &pl, &sink, &rp);
    int rc2 = nr_run(&c, &pl, &rn);
    CHECK("probe: 7 probes emitted once (first transmission only)", rc1 == 0 && col.n == 7);
    CHECK("probe: enabling probes does not change the simulation",
          rc2 == 0 && rp.crc_ok == rn.crc_ok && rp.ber == rn.ber && rp.ce_mse_db == rn.ce_mse_db && rp.evm_pct == rn.evm_pct);
    int i = find(&col, "ce.h_est"), j = find(&col, "eq.s_hat"), k = find(&col, "llr.raw");
    int n_sc = 6 * 12, n_data_re = n_sc * 11;
    CHECK("probe: shapes / dtypes",
          i >= 0 && col.dtype[i] == EM3D_NPY_C64 && col.ndim[i] == 3 && col.shape[i][0] == n_sc && col.shape[i][1] == 2 && col.shape[i][2] == rp.n_layers_used
          && j >= 0 && col.dtype[j] == EM3D_NPY_C64 && col.shape[j][0] == n_data_re && col.shape[j][1] == rp.n_layers_used
          && k >= 0 && col.dtype[k] == EM3D_NPY_F32 && col.ndim[k] == 1 && col.shape[k][0] == col.n_llr
          && find(&col, "llr.tx_bits") >= 0 && col.dtype[find(&col, "llr.tx_bits")] == EM3D_NPY_U8);
    /* 探针口径与统计一致: 用 ce.h_est / ce.h_true 重算的 NMSE 等于首传 NMSE */
    double e = 0, t = 0;
    for (int q = 0; col.h_est && col.h_true && q < col.n_h; q++) {
        double dr = col.h_est[2 * q] - col.h_true[2 * q], di = col.h_est[2 * q + 1] - col.h_true[2 * q + 1];
        e += dr * dr + di * di;
        t += (double)col.h_true[2 * q] * col.h_true[2 * q] + (double)col.h_true[2 * q + 1] * col.h_true[2 * q + 1];
    }
    NrCfg c1 = c; c1.harq_mode = NR_HARQ_NONE; c1.max_retx = 1;
    NrResult r1; nr_run(&c1, &pl, &r1);
    CHECK("probe: NMSE recomputed from ce.* equals NrResult.ce_mse_db", t > 0 && fabs(10.0 * log10(e / t) - r1.ce_mse_db) < 0.01);
    int herr = 0;
    for (int q = 0; col.llr && col.bits && q < col.n_llr; q++) herr += ((col.llr[q] < 0.0f) != (col.bits[q] == 1));
    /* 符号约定 (正 LLR -> 比特 0) 与解扰正确时原始误比特率应远小于 50% (2x2 + 射频损伤下约 2%) */
    CHECK("probe: llr.descr sign convention matches llr.tx_bits (raw BER < 5%)", col.llr && herr * 20 < col.n_llr);
    free(col.h_est); free(col.h_true); free(col.llr); free(col.bits);

    /* 目录转储 + .npy 往返 */
    char dir[512];
    test_tmp_path(dir, sizeof(dir), "em3d_probe_test");
    test_mkdir(dir);
    NrResult rd;
    int rc = nr_run_dump_npy(&c, &pl, dir, &rd);
    char path[600];
    snprintf(path, sizeof(path), "%s/ce.h_est.npy", dir);
    Em3dNpyArray arr;
    char err[128];
    int rr = em3d_npy_read(path, &arr, err, sizeof(err));
    CHECK("dump: nr_run_dump_npy writes readable .npy (shape kept)",
          rc == 0 && rr == 0 && arr.dtype == EM3D_NPY_C64 && arr.ndim == 3 && arr.shape[0] == n_sc && arr.shape[1] == 2);
    em3d_npy_free(&arr);
    snprintf(path, sizeof(path), "%s/meta.json", dir);
    Em3dJson *d = em3d_json_parse_file(path, err, sizeof(err));
    const Em3dJsonNode *probes = d ? em3d_json_get(em3d_json_root(d), "probes") : NULL;
    CHECK("dump: meta.json is valid JSON listing 7 probes + git + full config",
          probes && probes->n_child == 7 && em3d_json_get(em3d_json_root(d), "git")
          && em3d_json_get(em3d_json_root(d), "nr") && em3d_json_get(em3d_json_root(d), "nr")->n_child == nr_cfg_field_count());
    em3d_json_free(d);
    static const char *const files[] = { "ce.h_true", "ce.h_est", "eq.x_tx", "eq.s_hat", "llr.raw", "llr.descr", "llr.tx_bits" };
    for (size_t q = 0; q < sizeof(files) / sizeof(files[0]); q++) {
        snprintf(path, sizeof(path), "%s/%s.npy", dir, files[q]);
        remove(path);
    }
    snprintf(path, sizeof(path), "%s/meta.json", dir);
    remove(path);
    test_rmdir(dir);
}

static void test_npy(void) {
    char path[512];
    test_tmp_path(path, sizeof(path), "em3d_npy_test.npy");
    float v[6] = { 1, -2, 3.5f, 4, 5, 6 };
    int shp[2] = { 2, 3 };
    int w = em3d_npy_write(path, EM3D_NPY_F32, 2, shp, v);
    FILE *f = fopen(path, "rb");
    unsigned char hdr[128] = {0};
    size_t got = f ? fread(hdr, 1, sizeof(hdr), f) : 0;
    if (f) fclose(f);
    unsigned hl = hdr[8] | (hdr[9] << 8);
    CHECK("npy: header magic, v1.0, 64-byte aligned, '\\n' terminated",
          w == 0 && got >= 64 && !memcmp(hdr, "\x93NUMPY\x01\x00", 8) && (10 + hl) % 64 == 0 && hdr[10 + hl - 1] == '\n'
          && strstr((const char *)hdr + 10, "'shape': (2, 3)") != NULL);
    Em3dNpyArray a;
    char err[128];
    int r = em3d_npy_read(path, &a, err, sizeof(err));
    CHECK("npy: read back equal", r == 0 && a.dtype == EM3D_NPY_F32 && a.ndim == 2 && a.count == 6 && !memcmp(a.data, v, sizeof(v)));
    em3d_npy_free(&a);
    int s1 = 5;
    uint8_t b[5] = { 1, 0, 1, 1, 0 };
    em3d_npy_write(path, EM3D_NPY_U8, 1, &s1, b);
    f = fopen(path, "rb");
    got = f ? fread(hdr, 1, sizeof(hdr), f) : 0;
    if (f) fclose(f);
    CHECK("npy: 1-D shape written as (n,)", got > 20 && strstr((const char *)hdr + 10, "'shape': (5,)") != NULL);
    remove(path);
}

int main(void) {
    printf("=== test_run_meta: config / metadata / CI / stop rule / probes ===\n");
    test_json();
    test_cfg_schema();
    test_wilson();
    test_npy();
    test_stats();
    test_probe();
    TEST_SUMMARY("test_run_meta");
}
