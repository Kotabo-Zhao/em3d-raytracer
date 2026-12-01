/*
 * em3d_server.c — 纯 C11 跨平台嵌入式 HTTP 服务器与端到端物理层实时引擎
 * 零 Python / 零第三方依赖 (Linux/macOS POSIX Socket, Windows WinSock2)
 *
 * 启动后在浏览器访问 http://127.0.0.1:8080 即可直连真实 C11 全链路:
 *   Scene (3D BVH) -> rt3_probe (全机制射线追踪) -> chan_cfr (宽带频响)
 *   -> nr_run (ALL RAWCE + CE + Fused NE-IRC + CTP/PDS-MIMO + HARQ-IR + 定点 LDPC)
 *   -> 实时返回真实多径、宽带 CFR、均衡后星座 IQ、实测 EVM/SINR/BLER/吞吐量!
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>
#include <stdarg.h>

#ifdef _WIN32
  #define WIN32_LEAN_AND_MEAN
  #include <winsock2.h>
  #include <ws2tcpip.h>
  typedef SOCKET em_sock_t;
  #define EM_INVALID_SOCK INVALID_SOCKET
  #define em_close_sock closesocket
#else
  #include <unistd.h>
  #include <errno.h>
  #include <sys/types.h>
  #include <sys/socket.h>
  #include <netinet/in.h>
  #include <arpa/inet.h>
  typedef int em_sock_t;
  #define EM_INVALID_SOCK (-1)
  #define em_close_sock close
#endif

#include "em3d/scene.h"
#include "em3d/rt3.h"
#include "em3d/channel.h"
#include "em3d/nr_phy.h"
#include "em3d/pdcch_rx.h"

/* ---------------- 场景缓存 (避免拖动 RX 时重复构建 BVH) ---------------- */
static Scene g_scene;
static int g_scene_ready = 0;
static SceneMode g_cached_mode = SC_CITY;
static unsigned g_cached_seed = 0;
static float g_cached_density = -1.0f;

static void ensure_scene(SceneMode mode, unsigned seed, float density) {
    if (g_scene_ready && g_cached_mode == mode &&
        g_cached_seed == seed && fabsf(g_cached_density - density) < 1e-4f) {
        return;
    }
    if (g_scene_ready) scene_free(&g_scene);
    scene_init(&g_scene, 200.0f);
    scene_generate(&g_scene, mode, seed, density);
    g_scene_ready = 1;
    g_cached_mode = mode;
    g_cached_seed = seed;
    g_cached_density = density;
}

/* ---------------- 动态字符串缓冲 (安全拼接 JSON) ---------------- */
typedef struct {
    char  *data;
    size_t len;
    size_t cap;
} StrBuf;

static void sb_init(StrBuf *sb, size_t init_cap) {
    sb->cap = init_cap > 256 ? init_cap : 256;
    sb->len = 0;
    sb->data = (char *)malloc(sb->cap);
    if (sb->data) sb->data[0] = '\0';
}

static void sb_append(StrBuf *sb, const char *s, size_t n) {
    if (!sb->data) return;
    if (sb->len + n + 1 > sb->cap) {
        size_t nc = sb->cap * 2;
        while (nc < sb->len + n + 1) nc *= 2;
        char *nd = (char *)realloc(sb->data, nc);
        if (!nd) return;
        sb->data = nd;
        sb->cap = nc;
    }
    memcpy(sb->data + sb->len, s, n);
    sb->len += n;
    sb->data[sb->len] = '\0';
}

static void sb_puts(StrBuf *sb, const char *s) {
    sb_append(sb, s, strlen(s));
}

static void sb_fmt(StrBuf *sb, const char *fmt, ...) {
    char tmp[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);
    if (n > 0) sb_append(sb, tmp, (size_t)(n < (int)sizeof(tmp) ? n : (int)sizeof(tmp) - 1));
}

static void sb_free(StrBuf *sb) {
    free(sb->data);
    sb->data = NULL;
    sb->len = sb->cap = 0;
}

/* ---------------- 查询参数解析 ---------------- */
static int qp_get_str(const char *qs, const char *key, char *out, size_t out_sz) {
    if (!qs || !key) return 0;
    size_t klen = strlen(key);
    const char *p = qs;
    while (*p) {
        if (strncmp(p, key, klen) == 0 && p[klen] == '=') {
            p += klen + 1;
            size_t i = 0;
            while (*p && *p != '&' && i + 1 < out_sz) out[i++] = *p++;
            out[i] = '\0';
            return 1;
        }
        while (*p && *p != '&') p++;
        if (*p == '&') p++;
    }
    return 0;
}

static double qp_get_double(const char *qs, const char *key, double def) {
    char buf[64];
    return qp_get_str(qs, key, buf, sizeof(buf)) ? atof(buf) : def;
}

static int qp_get_int(const char *qs, const char *key, int def) {
    char buf[64];
    return qp_get_str(qs, key, buf, sizeof(buf)) ? atoi(buf) : def;
}

/* ---------------- HTTP 响应发送 ---------------- */
static void send_all(em_sock_t fd, const char *buf, size_t len) {
    size_t off = 0;
    while (off < len) {
        int n = (int)send(fd, buf + off, (int)(len - off), 0);
        if (n <= 0) break;
        off += (size_t)n;
    }
}

static void send_http(em_sock_t fd, int code, const char *ctype, const char *body, size_t blen) {
    char hdr[512];
    const char *status = (code == 200) ? "200 OK" : (code == 404 ? "404 Not Found" : "400 Bad Request");
    int hlen = snprintf(hdr, sizeof(hdr),
        "HTTP/1.1 %s\r\n"
        "Content-Type: %s\r\n"
        "Content-Length: %zu\r\n"
        "Access-Control-Allow-Origin: *\r\n"
        "Cache-Control: no-store\r\n"
        "Connection: close\r\n\r\n",
        status, ctype, blen);
    send_all(fd, hdr, (size_t)hlen);
    if (body && blen > 0) send_all(fd, body, blen);
}

static void serve_file(em_sock_t fd, const char *path, const char *ctype) {
    FILE *fp = fopen(path, "rb");
    if (!fp) {
        const char *msg = "File not found. Run em3d_server from repository root.";
        send_http(fd, 404, "text/plain; charset=utf-8", msg, strlen(msg));
        return;
    }
    fseek(fp, 0, SEEK_END);
    long sz = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (sz <= 0 || sz > 16 * 1024 * 1024) {
        fclose(fp);
        send_http(fd, 404, "text/plain", "Invalid file", 12);
        return;
    }
    char *buf = (char *)malloc((size_t)sz);
    if (!buf) { fclose(fp); return; }
    size_t rd = fread(buf, 1, (size_t)sz, fp);
    fclose(fp);
    send_http(fd, 200, ctype, buf, rd);
    free(buf);
}

static SceneMode parse_scene_mode(const char *s) {
    if (strcmp(s, "indoor") == 0) return SC_INDOOR;
    if (strcmp(s, "campus") == 0) return SC_CAMPUS;
    if (strcmp(s, "random") == 0) return SC_RANDOM;
    if (strcmp(s, "curved") == 0) return SC_CURVED;
    return SC_CITY;
}

/* ---------------- 核心 API: /api/e2e (真实 C11 全链路协同仿真) ---------------- */
static void handle_api_e2e(em_sock_t fd, const char *qs) {
    char sc_name[32] = "city";
    qp_get_str(qs, "scene", sc_name, sizeof(sc_name));
    SceneMode smode = parse_scene_mode(sc_name);
    unsigned seed = (unsigned)qp_get_int(qs, "seed", 42);
    float density = (float)qp_get_double(qs, "density", 0.55);
    if (density < 0.1f) density = 0.1f;
    if (density > 0.95f) density = 0.95f;

    ensure_scene(smode, seed, density);

    /* 1. 真实 3D 电磁射线追踪 (rt3_probe, 支持任意 6 种传播机制位掩码) */
    Rt3Cfg rt = {0};
    rt.tx = v3((float)qp_get_double(qs, "txx", 46.0),
               (float)qp_get_double(qs, "txy", 76.0),
               (float)qp_get_double(qs, "txz", 20.0));
    rt.freq_ghz = (float)qp_get_double(qs, "freq", 3.5);
    rt.tx_dbm = 23.0f;
    rt.tx_gain = 0.0f;
    rt.rx_gain = 0.0f;
    rt.nrays = qp_get_int(qs, "nrays", 2400);
    if (rt.nrays < 600) rt.nrays = 600;
    if (rt.nrays > 8000) rt.nrays = 8000;
    rt.max_ref = 2;
    rt.max_trans = 2;
    rt.pol = qp_get_int(qs, "pol", 0) ? 1 : 0;
    rt.coherent = 1;
    rt.capture = 1.0f;
    rt.thresh_db = -140.0f;
    rt.rx_h = 1.5f;
    rt.diffraction = 1;
    int pm_in = qp_get_int(qs, "pmask", (int)RT3_PROP_ALL);
    rt.prop_mask = (pm_in > 0) ? (unsigned)(pm_in & 0x3F) : 0u;

    V3 rx = v3((float)qp_get_double(qs, "rxx", 146.0),
               (float)qp_get_double(qs, "rxy", 38.0),
               (float)qp_get_double(qs, "rxz", 1.5));

    PathList pl;
    memset(&pl, 0, sizeof(pl));
    if (pm_in != 0) {
        rt3_probe(&g_scene, &rt, rx, &pl);
    }

    /* 2. 由真实射线追踪 PathList 计算宽带 CFR (64 子载波) */
    int remove_tau0 = qp_get_int(qs, "tau0", 1) ? 1 : 0;
    float hI[64], hQ[64];
    memset(hI, 0, sizeof(hI));
    memset(hQ, 0, sizeof(hQ));
    ChanStats cst_ch;
    memset(&cst_ch, 0, sizeof(cst_ch));
    if (pl.n > 0) {
        chan_stats(&pl, &cst_ch);
        chan_cfr(&pl, 64, 30e3, remove_tau0, 1, hI, hQ);
    }

    /* 3. 将真实射线追踪多径直接喂入 5G NR 融合基带全链路 (ALL RAWCE + CE + Fused NE + MIMO + HARQ + LDPC) */
    NrCfg nr;
    nr_default_cfg(&nr);
    nr.n_prb         = qp_get_int(qs, "prb", 8);
    if (nr.n_prb < 4) nr.n_prb = 4;
    if (nr.n_prb > 24) nr.n_prb = 24;
    nr.mcs           = qp_get_int(qs, "mcs", 12);
    nr.n_rx          = qp_get_int(qs, "n_rx", 2);
    nr.n_layers      = qp_get_int(qs, "n_lay", 1);
    nr.snr_db        = qp_get_double(qs, "snr", 12.0);
    double inr_val   = qp_get_double(qs, "inr", 0.0);
    nr.interf_inr_db = (inr_val > 0.1) ? inr_val : -100.0;
    nr.interf_aoa_rad = 0.65;
    nr.interf_rb_start = -1;
    nr.ce_mode       = qp_get_int(qs, "ce", NR_CE_DFT);
    nr.ne_mode       = qp_get_int(qs, "ne", NR_NE_NR_BB);
    nr.mrc_en        = qp_get_int(qs, "mrc", 0) ? 1 : 0;
    nr.eq_mode       = qp_get_int(qs, "mimo", MIMO_ALG_MMSE);
    nr.rawce_fixed   = 1;
    nr.llr_s8_3      = 1;
    nr.remove_tau0   = remove_tau0;
    nr.harq_mode     = qp_get_int(qs, "harq", NR_HARQ_IR);
    nr.max_retx      = (nr.harq_mode == NR_HARQ_NONE) ? 1 : 4;
    nr.ldpc_q_bits   = qp_get_int(qs, "qbit", 6);
    nr.ldpc_q_frac   = 2;
    nr.seed          = (uint64_t)(seed * 131u + (unsigned)(rx.x * 10.0f) + (unsigned)(rx.y * 7.0f) + 1u);

    NrResult res;
    memset(&res, 0, sizeof(res));
    int phy_ok = 0;
    if (pl.n > 0) {
        phy_ok = (nr_run(&nr, &pl, &res) == 0);
    }

    /* 4. 同 Slot 真实 PDCCH 盲检与 Non-ovlp CCE 去重 */
    int rnti = qp_get_int(qs, "rnti", 1);
    int slot = qp_get_int(qs, "slot", 0);
    int yp = pdcch_hash_y(0, rnti, slot);
    PdcchCoreset cst = { 0, 48, 1, 2, 0, 2, 0 };
    PdcchCandi cands[4];
    memset(cands, 0, sizeof(cands));
    int als[4] = { 1, 1, 2, 4 };
    for (int i = 0; i < 4; i++) {
        cands[i].al = als[i];
        cands[i].m_idx = i % 2;
        cands[i].m_max = 2;
        cands[i].cce_start = pdcch_candi_cce_start(cst.n_cce, als[i], cands[i].m_idx, cands[i].m_max, yp, 0);
    }
    PdcchCceEntry cce_tbl[PDCCH_MAX_CCE];
    int saved_cce_ops = 0;
    int unique_cce = pdcch_build_non_ovlp_cce(&cst, cands, 4, cce_tbl, &saved_cce_ops);

    /* 5. 组装真实 C11 JSON 响应 */
    StrBuf sb;
    sb_init(&sb, 16384);
    sb_puts(&sb, "{\"engine\":\"C11-E2E-REAL\",");
    sb_fmt(&sb, "\"scene_size\":%.1f,\"tx\":[%.2f,%.2f,%.2f],\"rx\":[%.2f,%.2f,%.2f],",
           g_scene.size, rt.tx.x, rt.tx.y, rt.tx.z, rx.x, rx.y, rx.z);

    /* 3D 建筑几何 */
    sb_puts(&sb, "\"buildings\":[");
    for (int i = 0; i < g_scene.nbld; i++) {
        const Bld3 *b = &g_scene.bld[i];
        if (i > 0) sb_puts(&sb, ",");
        sb_fmt(&sb, "{\"x0\":%.2f,\"y0\":%.2f,\"x1\":%.2f,\"y1\":%.2f,\"h\":%.2f,\"mat\":%d}",
               b->x0, b->y0, b->x1, b->y1, b->h, b->mat);
    }
    sb_puts(&sb, "],");

    /* 真实射线追踪信道结果 */
    double tot_dbm = isfinite(pl.total_dbm) ? pl.total_dbm : -140.0;
    sb_fmt(&sb, "\"channel\":{\"npath\":%d,\"has_los\":%d,\"total_dbm\":%.2f,\"tau0_ns\":%.2f,\"rms_delay_ns\":%.2f,\"coh_bw_mhz\":%.3f,",
           pl.n, cst_ch.has_los, tot_dbm, pl.tau0_ns, (double)cst_ch.rms_delay_ns, (double)cst_ch.coh_bw_mhz);

    sb_puts(&sb, "\"paths\":[");
    int max_p = pl.n < 64 ? pl.n : 64;
    for (int i = 0; i < max_p; i++) {
        const PathRec *pr = &pl.p[i];
        if (i > 0) sb_puts(&sb, ",");
        sb_fmt(&sb, "{\"delay_ns\":%.2f,\"amp_db\":%.2f,\"phase_rad\":%.3f,\"nref\":%d,\"ntrans\":%d,\"ndiff\":%d}",
               pr->delay_ns, pr->amp_db, pr->phase_rad, pr->nref, pr->ntrans, pr->ndiff);
    }
    sb_puts(&sb, "],\"cfr_mag\":[");
    for (int k = 0; k < 64; k++) {
        double mag = hypot((double)hI[k], (double)hQ[k]);
        double db = 20.0 * log10(mag > 1e-4 ? mag : 1e-4);
        if (k > 0) sb_puts(&sb, ",");
        sb_fmt(&sb, "%.2f", db);
    }
    sb_puts(&sb, "],\"cfr_phase\":[");
    for (int k = 0; k < 64; k++) {
        if (k > 0) sb_puts(&sb, ",");
        sb_fmt(&sb, "%.3f", atan2((double)hQ[k], (double)hI[k]));
    }
    sb_puts(&sb, "]},");

    /* 真实 5G NR 融合基带接收机输出 */
    sb_fmt(&sb, "\"phy\":{\"ok\":%d,\"tbs\":%d,\"qm\":%d,\"code_rate\":%.4f,\"bg\":%d,\"zc\":%d,\"n_cb\":%d,"
                "\"crc_ok\":%d,\"tx_used\":%d,\"bit_errors\":%d,\"ber\":%.6f,\"bler\":%.4f,"
                "\"throughput_mbps\":%.3f,\"ce_mse_db\":%.2f,\"ne_est_var\":%.6f,\"avg_iters\":%.2f,"
                "\"evm_pct\":%.2f,\"post_sinr_db\":%.2f,\"ne_is_colored\":%d,\"ne_n_interf_rb\":%d,",
           phy_ok, res.tbs, res.qm, res.code_rate, res.bg, res.zc, res.n_cb,
           res.crc_ok, res.tx_used, res.bit_errors, res.ber, res.bler,
           res.throughput_mbps, res.ce_mse_db, res.ne_est_var, res.avg_iters,
           res.evm_pct, res.post_sinr_db, res.ne_diag.is_wb_colored, res.ne_diag.n_interf_rb);

    sb_puts(&sb, "\"const_i\":[");
    for (int i = 0; i < res.n_const; i++) {
        if (i > 0) sb_puts(&sb, ",");
        sb_fmt(&sb, "%.4f", res.const_i[i]);
    }
    sb_puts(&sb, "],\"const_q\":[");
    for (int i = 0; i < res.n_const; i++) {
        if (i > 0) sb_puts(&sb, ",");
        sb_fmt(&sb, "%.4f", res.const_q[i]);
    }
    sb_puts(&sb, "]},");

    /* 真实 PDCCH 盲检输出 */
    sb_fmt(&sb, "\"pdcch\":{\"yp\":%d,\"unique_cce\":%d,\"saved_cce_ops\":%d}}",
           yp, unique_cce, saved_cce_ops);

    send_http(fd, 200, "application/json; charset=utf-8", sb.data, sb.len);
    sb_free(&sb);
}

/* ---------------- 主循环 ---------------- */
int main(int argc, char **argv) {
    int port = 8080;
    if (argc > 1) port = atoi(argv[1]);
    if (port <= 0 || port > 65535) port = 8080;

#ifdef _WIN32
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        fprintf(stderr, "WSAStartup failed\n");
        return 1;
    }
#endif

    em_sock_t srv = socket(AF_INET, SOCK_STREAM, 0);
    if (srv == EM_INVALID_SOCK) {
        fprintf(stderr, "socket() failed\n");
        return 1;
    }
    int opt = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, (const char *)&opt, sizeof(opt));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons((uint16_t)port);

    if (bind(srv, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        fprintf(stderr, "bind(127.0.0.1:%d) failed\n", port);
        em_close_sock(srv);
        return 1;
    }
    if (listen(srv, 16) < 0) {
        fprintf(stderr, "listen() failed\n");
        em_close_sock(srv);
        return 1;
    }

    printf("============================================================\n");
    printf("  EM3D x NR-PHY Pure C11 End-to-End Studio Server\n");
    printf("  Open in browser: http://127.0.0.1:%d/\n", port);
    printf("  Real C11 E2E API: http://127.0.0.1:%d/api/e2e\n", port);
    printf("============================================================\n");
    fflush(stdout);

    for (;;) {
        em_sock_t cli = accept(srv, NULL, NULL);
        if (cli == EM_INVALID_SOCK) continue;

        char req[4096];
        int n = (int)recv(cli, req, sizeof(req) - 1, 0);
        if (n <= 0) { em_close_sock(cli); continue; }
        req[n] = '\0';

        char method[16] = {0}, target[1024] = {0};
        if (sscanf(req, "%15s %1023s", method, target) != 2) {
            em_close_sock(cli);
            continue;
        }

        char *qmark = strchr(target, '?');
        const char *qs = "";
        if (qmark) { *qmark = '\0'; qs = qmark + 1; }

        if (strcmp(target, "/") == 0 || strcmp(target, "/index.html") == 0) {
            serve_file(cli, "web_ui/index.html", "text/html; charset=utf-8");
        } else if (strcmp(target, "/api/e2e") == 0) {
            handle_api_e2e(cli, qs);
        } else if (strcmp(target, "/api/health") == 0) {
            const char *ok = "{\"status\":\"ok\",\"engine\":\"C11-E2E-REAL\"}";
            send_http(cli, 200, "application/json", ok, strlen(ok));
        } else {
            const char *nf = "{\"error\":\"not_found\"}";
            send_http(cli, 404, "application/json", nf, strlen(nf));
        }
        em_close_sock(cli);
    }

    if (g_scene_ready) scene_free(&g_scene);
    em_close_sock(srv);
#ifdef _WIN32
    WSACleanup();
#endif
    return 0;
}
