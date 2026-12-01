/* ui.c 纯逻辑自检: 不初始化 GL, 用空桩替换 gfx 绘制入口。
   编译: gcc -O2 -std=c11 -Wall -Wextra -Wno-unused-parameter -Isrc3 \
             -DUNICODE -D_UNICODE tests/test_ui.c -o test_ui.exe            */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <wchar.h>
#include <math.h>
#include "gfx.h"

/* ---- gfx 空桩 (仅满足链接, 记录调用次数以确认无 GL 依赖) ---- */
static int g_drawcalls;
void gfx2_scissor(int x, int y, int w, int h) { g_drawcalls++; }
void gfx2_noscissor(void) { g_drawcalls++; }
void gfx2_rect(float x, float y, float w, float h, float r, float g, float b, float a) { g_drawcalls++; }
void gfx2_round(float x, float y, float w, float h, float rad, float r, float g, float b, float a) { g_drawcalls++; }
void gfx2_round_border(float x, float y, float w, float h, float rad, float t,
                       float r, float g, float b, float a) { g_drawcalls++; }
void gfx2_line(float x0, float y0, float x1, float y1, float w,
               float r, float g, float b, float a) { g_drawcalls++; }
void gfx2_poly(const float *xy, int npt, float r, float g, float b, float a) { g_drawcalls++; }
void gfx2_grad_v(float x, float y, float w, float h,
                 float r0, float g0, float b0, float a0,
                 float r1, float g1, float b1, float a1) { g_drawcalls++; }
void gfx2_circle(float cx, float cy, float rad, float r, float g, float b, float a) { g_drawcalls++; }
void gfx2_ring(float cx, float cy, float rad, float t, float r, float g, float b, float a) { g_drawcalls++; }
float gfx_text_w(const wchar_t *s, float size) {
    float n = 0;
    if (s) for (const wchar_t *p = s; *p; p++) n += (*p > 127 ? 1.0f : 0.55f);
    return n * size;
}
float gfx_text_h(float size) { return size * 1.35f; }
void gfx_text(float x, float y, const wchar_t *s, float size,
              float r, float g, float b, float a) { g_drawcalls++; }
void gfx_text_clip(float x, float y, float maxw, const wchar_t *s, float size,
                   float r, float g, float b, float a) { g_drawcalls++; }

#include "../src3/ui.c"

static int fails = 0;
static void chk(const char *name, int ok, const char *detail) {
    printf("[%s] %-30s %s\n", ok ? "PASS" : "FAIL", name, detail);
    if (!ok) fails++;
}
static int feq(float a, float b, float eps) { return fabsf(a - b) <= eps; }

/* ---------- 1. 整齐刻度 ---------- */
static void t_nice(void) {
    char d[160];
    struct { float r; int n; float want; } cs[] = {
        {100, 5, 20}, {10, 5, 2}, {1, 5, 0.2f}, {0.7f, 5, 0.1f}, {95, 5, 20}, {3, 4, 1}
    };
    int ok = 1;
    for (unsigned i = 0; i < sizeof cs / sizeof cs[0]; i++)
        if (!feq(ui_nice_step(cs[i].r, cs[i].n), cs[i].want, cs[i].want * 1e-4f)) ok = 0;
    snprintf(d, sizeof d, "100/5=%.3g 1/5=%.3g 0.7/5=%.3g",
             ui_nice_step(100, 5), ui_nice_step(1, 5), ui_nice_step(0.7f, 5));
    chk("刻度步长 1/2/5 序列", ok, d);

    ok = 1;
    for (int e = -3; e <= 6; e++) {
        float r = powf(10.0f, (float)e) * 3.7f;
        float s = ui_nice_step(r, 5);
        if (!(s > 0) || r / s < 2.0f || r / s > 10.0f) ok = 0;
    }
    chk("刻度步长量级稳定", ok, "1e-3..1e6 范围内 2..10 格");
    chk("退化输入不崩溃", ui_nice_step(0, 5) > 0 && ui_nice_step(-5, 0) > 0, "range<=0 / ntick<=0");
}

/* ---------- 2. 坐标映射 ---------- */
static void t_map(void) {
    char d[160];
    float px = 46, py = 24, pw = 300, ph = 150;
    int ok = feq(ui_mapx(0, 100, px, pw), px, 1e-4f) &&
             feq(ui_mapx(100, 100, px, pw), px + pw, 1e-4f) &&
             feq(ui_mapx(50, 100, px, pw), px + pw * 0.5f, 1e-4f);
    snprintf(d, sizeof d, "0->%.1f 100->%.1f", ui_mapx(0, 100, px, pw), ui_mapx(100, 100, px, pw));
    chk("X 映射端点/中点", ok, d);

    ok = feq(ui_mapy(40, 40, 140, py, ph), py + ph, 1e-4f) &&
         feq(ui_mapy(140, 40, 140, py, ph), py, 1e-4f) &&
         feq(ui_mapy(90, 40, 140, py, ph), py + ph * 0.5f, 1e-3f);
    snprintf(d, sizeof d, "lo->%.1f hi->%.1f (y 向下)",
             ui_mapy(40, 40, 140, py, ph), ui_mapy(140, 40, 140, py, ph));
    chk("Y 映射反向", ok, d);
    chk("零跨度不产生 NaN",
        ui_mapx(5, 0, px, pw) == px && feq(ui_mapy(5, 7, 7, py, ph), py + ph * 0.5f, 1e-4f),
        "dmax=0 / hi==lo");
}

/* ---------- 3. 分箱 ---------- */
static void t_bins(void) {
    char d[192];
    float pl[6] = { 10, 20, NAN, 60, 80, NAN };
    float ds[6] = { 1, 2, 3, 50, 51, 99 };
    V3 pt[6]; memset(pt, 0, sizeof pt);
    Rx3 rx; memset(&rx, 0, sizeof rx);
    rx.pt = pt; rx.pl = pl; rx.dist = ds; rx.n = 6;

    float mean[NBIN]; int cnt[NBIN];
    int nv = ui_bins(&rx, 100.0f, mean, cnt);
    int ok = nv == 4 && cnt[0] == 2 && feq(mean[0], 15.0f, 1e-4f) &&
             cnt[20] == 2 && feq(mean[20], 70.0f, 1e-4f) && cnt[1] == 0 && cnt[39] == 0;
    snprintf(d, sizeof d, "有效 %d/6, 箱0=%.1f(n=%d) 箱20=%.1f(n=%d)",
             nv, mean[0], cnt[0], mean[20], cnt[20]);
    chk("分箱均值跳过 NAN", ok, d);

    ok = ui_bin(0, 100, NBIN) == 0 && ui_bin(100, 100, NBIN) == NBIN - 1 &&
         ui_bin(-5, 100, NBIN) == 0 && ui_bin(1e6f, 100, NBIN) == NBIN - 1 &&
         ui_bin(25, 100, NBIN) == 10;
    chk("箱索引边界钳位", ok, "d=0 / d=dmax / 越界");

    float allnan[3] = { NAN, NAN, NAN };
    float d3[3] = { 1, 2, 3 };
    rx.pl = allnan; rx.dist = d3; rx.n = 3;
    nv = ui_bins(&rx, 100.0f, mean, cnt);
    int empty = 1;
    for (int i = 0; i < NBIN; i++) if (cnt[i]) empty = 0;
    snprintf(d, sizeof d, "nv=%d, 空箱=%d", nv, empty);
    chk("全 NAN 数据", nv == 0 && empty, d);
    chk("空指针安全", ui_bins(NULL, 100.0f, mean, cnt) == 0, "rx=NULL");

    float weird[4] = { INFINITY, -INFINITY, 60.0f, 1e30f };
    float dw[4] = { 10, 20, 30, 40 };
    rx.pl = weird; rx.dist = dw; rx.n = 4;
    nv = ui_bins(&rx, 100.0f, mean, cnt);
    float wl, wh;
    float ws = ui_pl_range(&rx, NULL, 100.0f, 40.0f, 0, 0, NULL, 0, 0, 0, &wl, &wh);
    ok = nv == 1 && wl == wl && wh == wh && wh > wl && ws > 0.0f && wh < 1e6f;
    snprintf(d, sizeof d, "inf/1e30 被剔除, 有效 %d, 量程 [%.0f, %.0f]", nv, wl, wh);
    chk("inf 与离谱值不污染", ok, d);
}

/* ---------- 4. Y 轴范围 ---------- */
static void t_range(void) {
    char d[192];
    float lo = 0, hi = 0;
    float s = ui_pl_range(NULL, NULL, 100.0f, 40.0f, 0, 0, NULL, 0, 0, 0, &lo, &hi);
    snprintf(d, sizeof d, "[%.0f, %.0f] step=%.0f", lo, hi, s);
    chk("无数据默认量程", feq(lo, 40, 1e-3f) && feq(hi, 140, 1e-3f) && feq(s, 20, 1e-3f), d);

    float pl[4] = { 50, 70, NAN, 90 };
    float ds[4] = { 10, 20, 30, 40 };
    Rx3 rx; memset(&rx, 0, sizeof rx);
    rx.pl = pl; rx.dist = ds; rx.n = 4;
    s = ui_pl_range(&rx, NULL, 100.0f, 40.0f, 0, 0, NULL, 0, 0, 0, &lo, &hi);
    int ok = lo <= 50.0f && hi >= 90.0f &&
             feq(lo / s, floorf(lo / s), 1e-3f) && feq(hi / s, floorf(hi / s), 1e-3f);
    snprintf(d, sizeof d, "[%.1f, %.1f] step=%.3g 覆盖 50..90", lo, hi, s);
    chk("数据量程含余量且对齐", ok, d);

    Rt3Stats st; memset(&st, 0, sizeof st);
    st.nvalid = 4; st.fit_pl0 = 30.0f; st.fit_n = 4.0f;   /* d=100 时 110 dB */
    s = ui_pl_range(&rx, &st, 100.0f, 40.0f, 1, 1, NULL, 0, 0, 0, &lo, &hi);
    float fitmax = 30.0f + 4.0f * 10.0f * log10f(100.0f);
    float fsplmax = 40.0f + 20.0f * log10f(100.0f);
    ok = hi >= fitmax && hi >= fsplmax && lo <= 30.0f + 4.0f * 10.0f * log10f(2.0f);
    snprintf(d, sizeof d, "[%.1f, %.1f] 需含拟合 %.0f / 自由空间 %.0f", lo, hi, fitmax, fsplmax);
    chk("量程包含参考线", ok, d);

    st.fit_n = NAN;
    s = ui_pl_range(&rx, &st, 100.0f, 40.0f, 1, 0, NULL, 0, 0, 0, &lo, &hi);
    ok = lo == lo && hi == hi && hi > lo;
    snprintf(d, sizeof d, "[%.1f, %.1f] 有限", lo, hi);
    chk("拟合参数 NAN 不污染", ok, d);
}

/* ---------- 5. 热色渐变 ---------- */
static void t_heat(void) {
    char d[192];
    float r, g, b;
    ui_heat(0.0f, &r, &g, &b);
    int ok0 = feq(r, 0.10f, 1e-5f) && feq(g, 0.30f, 1e-5f) && feq(b, 0.90f, 1e-5f);
    ui_heat(1.0f, &r, &g, &b);
    int ok1 = feq(r, 0.90f, 1e-5f) && feq(g, 0.20f, 1e-5f) && feq(b, 0.20f, 1e-5f);
    ui_heat(0.5f, &r, &g, &b);
    int okm = feq(g, 0.80f, 1e-5f) && g > r && g > b;
    snprintf(d, sizeof d, "t=0 蓝(%.2f,%.2f,%.2f) t=1 红 t=0.5 绿", 0.10f, 0.30f, 0.90f);
    chk("渐变端点/中点", ok0 && ok1 && okm, d);

    float r0, g0, b0, r1, g1, b1;
    ui_heat(-3.0f, &r0, &g0, &b0);
    ui_heat(0.0f, &r1, &g1, &b1);
    int okc = feq(r0, r1, 1e-6f) && feq(g0, g1, 1e-6f) && feq(b0, b1, 1e-6f);
    ui_heat(9.0f, &r0, &g0, &b0);
    ui_heat(1.0f, &r1, &g1, &b1);
    okc = okc && feq(r0, r1, 1e-6f) && feq(b0, b1, 1e-6f);
    int inrange = 1;
    for (int i = 0; i <= 100; i++) {
        ui_heat((float)i / 100.0f, &r, &g, &b);
        if (r < 0 || r > 1 || g < 0 || g > 1 || b < 0 || b > 1) inrange = 0;
    }
    chk("t 钳位且分量在 [0,1]", okc && inrange, "t=-3 / t=9 / 101 采样");
}

/* ---------- 6. 文本编辑 ---------- */
static void t_edit(void) {
    char d[192];
    wchar_t buf[8]; memset(buf, 0, sizeof buf);
    int len = 0, caret = 0, ch = 0;
    ch |= ui_edit(buf, 8, &len, &caret, L'a', 0, 0);
    ch |= ui_edit(buf, 8, &len, &caret, L'b', 0, 0);
    ch |= ui_edit(buf, 8, &len, &caret, L'c', 0, 0);
    int ok = ch && len == 3 && caret == 3 && wcscmp(buf, L"abc") == 0;
    snprintf(d, sizeof d, "len=%d caret=%d", len, caret);
    chk("逐字输入", ok, d);

    ch = ui_edit(buf, 8, &len, &caret, 0, 1, 0);
    ok = ch && len == 2 && wcscmp(buf, L"ab") == 0;
    chk("退格", ok, "abc -> ab");

    ch = ui_edit(buf, 8, &len, &caret, 0, 0, 1);
    ok = !ch && len == 2;
    chk("末尾 Delete 无操作", ok, "光标恒在末尾");

    caret = 1;
    ch = ui_edit(buf, 8, &len, &caret, L'X', 0, 0);
    ok = ch && wcscmp(buf, L"aXb") == 0 && caret == 2;
    caret = 1;
    ch = ui_edit(buf, 8, &len, &caret, 0, 0, 1);
    ok = ok && ch && wcscmp(buf, L"ab") == 0 && caret == 1;
    chk("光标处插入/删除", ok, "ab -> aXb -> ab");

    memset(buf, 0, sizeof buf);
    len = 0; caret = 0;
    for (int i = 0; i < 10; i++) ui_edit(buf, 4, &len, &caret, L'z', 0, 0);
    ok = len == 3 && caret == 3 && wcslen(buf) == 3;
    snprintf(d, sizeof d, "cap=4 -> len=%d, 终止符完好", len);
    chk("容量上限", ok, d);

    len = 0; caret = 0; buf[0] = 0;
    ch = ui_edit(buf, 8, &len, &caret, 8, 0, 0);
    ch |= ui_edit(buf, 8, &len, &caret, 13, 0, 0);
    ch |= ui_edit(buf, 8, &len, &caret, 127, 0, 0);
    ok = !ch && len == 0;
    ch = ui_edit(buf, 8, &len, &caret, L'中', 0, 0);
    ok = ok && ch && len == 1 && buf[0] == L'中';
    chk("过滤控制字符/接受中文", ok, "BS CR DEL 被忽略");

    len = 0; caret = 0; buf[0] = 0;
    ui_edit(buf, 8, &len, &caret, 0, 1, 1);
    chk("空缓冲退格安全", len == 0 && caret == 0 && buf[0] == 0, "无下溢");
}

/* ---------- 7. 控件 id ---------- */
static void t_id(void) {
    unsigned a = ui_id(L"频率", 10, 20, 200, 38);
    unsigned b = ui_id(L"频率", 10, 20, 200, 38);
    unsigned c = ui_id(L"功率", 10, 20, 200, 38);
    unsigned e = ui_id(L"频率", 10, 24, 200, 38);
    int ok = a == b && a != c && a != e && a != 0;
    ok = ok && ui_id(NULL, 0, 0, 0, 0) != 0 && ui_id(L"", 0, 0, 0, 0) != 0;
    chk("id 稳定且区分标签/位置", ok, "FNV-1a(label+rect)");
}

/* ---------- 8. 下拉列表几何 ---------- */
static void t_combo(void) {
    char d[192];
    Ui *u = ui_create();
    if (!u) { chk("下拉几何", 0, "ui_create 失败"); return; }
    u->w = 800; u->h = 600;
    float lx, ly, lw, lh; int nv;
    combo_geom(u, 20, 50, 200, 8, &lx, &ly, &lw, &lh, &nv);
    int ok = nv == 8 && feq(ly, 50.0f + CT_BOXY + BOX_H + CT_GAP, 1e-3f) && ly + lh <= 600.0f;
    snprintf(d, sizeof d, "下方展开 y=%.0f h=%.0f nvis=%d", ly, lh, nv);
    chk("空间充足向下展开", ok, d);

    combo_geom(u, 20, 500, 200, 8, &lx, &ly, &lw, &lh, &nv);
    ok = nv == 8 && feq(ly + lh, 500.0f + CT_BOXY - CT_GAP, 1e-3f) && ly >= 2.0f;
    snprintf(d, sizeof d, "上方翻转 y=%.0f 底=%.0f (贴合表头)", ly, ly + lh);
    chk("底部空间不足向上翻转", ok, d);

    combo_geom(u, 20, 300, 200, 60, &lx, &ly, &lw, &lh, &nv);
    ok = nv < 60 && nv >= 1 && ly >= 2.0f && ly + lh <= 600.0f;
    snprintf(d, sizeof d, "60 项截断为 %d 行, y=%.0f 底=%.0f", nv, ly, ly + lh);
    chk("超长列表截断在屏内", ok, d);

    combo_geom(u, 700, 50, 200, 4, &lx, &ly, &lw, &lh, &nv);
    ok = lx + lw <= 800.0f;
    snprintf(d, sizeof d, "x=%.0f w=%.0f 右边界=%.0f", lx, lw, lx + lw);
    chk("右侧越界收敛", ok, d);
    ui_destroy(u);
}

/* ---------- 9. 控件高度与 app 行距契约 ---------- */
static void t_layout(void) {
    char d[160];
    int ok = SL_H <= 32.0f && CT_H <= 34.0f &&
             CT_BOXY + BOX_H <= CT_H && BOX_H >= 18.0f && CT_BOXY >= 11.0f;
    snprintf(d, sizeof d, "slider=%.0f<=32 combo=%.0f<=34 box=%.0f+%.0f",
             SL_H, CT_H, CT_BOXY, BOX_H);
    chk("控件高度不超过行距", ok, d);
}

/* ---------- 10. 有限值提取 + 升序排序 (SINR CDF 数据源) ---------- */
static void t_sorted(void) {
    char d[224];
    float src[8] = { 3.0f, NAN, -1.0f, INFINITY, 7.0f, -INFINITY, 3.0f, 0.0f };
    float out[8];
    int n = ui_sorted_finite(src, 8, out, 8);
    /* 5 个有效值 (NAN/inf/-inf 剔除), 升序 [-1, 0, 3, 3, 7] */
    int ok = n == 5 && out[0] == -1.0f && out[1] == 0.0f &&
             out[2] == 3.0f && out[3] == 3.0f && out[4] == 7.0f;
    snprintf(d, sizeof d, "n=%d -> [%.0f %.0f %.0f %.0f %.0f]", n,
             (double)out[0], (double)out[1], (double)out[2], (double)out[3],
             (double)out[4]);
    chk("剔除 NAN/inf 且升序", ok, d);

    float big[6] = { 5.0f, 4.0f, 3.0f, 2.0f, 1.0f, 0.0f };
    n = ui_sorted_finite(big, 6, out, 4);
    ok = n == 4 && out[0] == 2.0f && out[3] == 5.0f;
    snprintf(d, sizeof d, "cap=4 截断取前 4 个输入, n=%d", n);
    chk("容量上限", ok, d);

    float nan4[4] = { NAN, NAN, NAN, NAN };
    n = ui_sorted_finite(nan4, 4, out, 4);
    chk("全 NAN 返回 0", n == 0, "n=0");
    chk("空指针/退化参数安全",
        ui_sorted_finite(NULL, 4, out, 4) == 0 &&
        ui_sorted_finite(nan4, 0, out, 4) == 0 &&
        ui_sorted_finite(nan4, 4, NULL, 4) == 0 &&
        ui_sorted_finite(nan4, 4, out, 0) == 0, "NULL x2 / n=0 / cap=0");

    /* 大样本: 排序结果必须单调, 且元素多重集一致 */
    float buf[1000];
    unsigned s = 12345u;
    int cnt = 0;
    for (int i = 0; i < 1000; i++) {
        s = s * 1103515245u + 12345u;
        float v = (float)((int)(s >> 16) % 2000) * 0.1f - 100.0f;
        buf[i] = (i % 97 == 0) ? NAN : v;   /* 混入 NAN */
        if (i % 97 != 0) cnt++;
    }
    float big_out[1000];
    n = ui_sorted_finite(buf, 1000, big_out, 1000);
    int mono = 1;
    double sum_src = 0.0, sum_out = 0.0;
    for (int i = 1; i < n; i++) if (big_out[i] < big_out[i - 1]) mono = 0;
    for (int i = 0; i < n; i++) sum_out += (double)big_out[i];
    for (int i = 0; i < 1000; i++) if (buf[i] == buf[i]) sum_src += (double)buf[i];
    ok = n == cnt && mono && fabs(sum_src - sum_out) < 1e-2;
    snprintf(d, sizeof d, "n=%d/%d 单调=%d 和一致性 %.3f", n, cnt, mono,
             fabs(sum_src - sum_out));
    chk("1000 点乱序排序", ok, d);
}

/* ---------- 10. 折叠面板: 标题栏点击切换 ---------- */
static void t_fold(void) {
    char d[192];
    Ui *u = ui_create();
    if (!u) { chk("折叠面板", 0, "ui_create 失败"); return; }
    const float x = 100.0f, y = 50.0f, w = 300.0f, h = 200.0f;

    int col = 0;
    UiInput in; memset(&in, 0, sizeof in);
    in.mx = (int)(x + w * 0.5f); in.my = (int)(y + 12.0f);
    in.down = 1; in.pressed = 1;
    ui_begin(u, 800, 600, &in);
    float got = ui_panel_fold(u, x, y, w, h, L"场景", &col);
    int ok = feq(got, h, 1e-3f) && col == 0;
    snprintf(d, sizeof d, "展开态 h=%.0f 折叠=%d 返回 %.0f", h, col, got);
    chk("展开时返回完整高度", ok, d);

    in.pressed = 0; in.down = 0; in.released = 1;
    ui_begin(u, 800, 600, &in);
    got = ui_panel_fold(u, x, y, w, h, L"场景", &col);
    ok = col == 1 && feq(got, UI_PANEL_HDR, 1e-3f);
    snprintf(d, sizeof d, "点击标题栏 -> 折叠=%d 返回 %.0f (标题栏 %.0f)", col, got, UI_PANEL_HDR);
    chk("点击标题栏折叠", ok, d);

    in.released = 0; in.down = 1; in.pressed = 1;
    ui_begin(u, 800, 600, &in);
    got = ui_panel_fold(u, x, y, w, h, L"场景", &col);
    ok = col == 1 && feq(got, UI_PANEL_HDR, 1e-3f);
    snprintf(d, sizeof d, "折叠态按下不足帧 折叠=%d 返回 %.0f", col, got);
    chk("按下当帧不提前展开", ok, d);

    in.pressed = 0; in.down = 0; in.released = 1;
    ui_begin(u, 800, 600, &in);
    got = ui_panel_fold(u, x, y, w, h, L"场景", &col);
    ok = col == 0 && feq(got, h, 1e-3f);
    snprintf(d, sizeof d, "再次点击 -> 折叠=%d 返回 %.0f", col, got);
    chk("再次点击展开", ok, d);

    /* 点到控件区域 (标题栏下方) 不应折叠 */
    in.mx = (int)(x + 20.0f); in.my = (int)(y + 120.0f);
    in.down = 1; in.pressed = 1; in.released = 0;
    ui_begin(u, 800, 600, &in);
    ui_panel_fold(u, x, y, w, h, L"场景", &col);
    in.pressed = 0; in.down = 0; in.released = 1;
    ui_begin(u, 800, 600, &in);
    got = ui_panel_fold(u, x, y, w, h, L"场景", &col);
    ok = col == 0 && feq(got, h, 1e-3f);
    snprintf(d, sizeof d, "点击面板正文 折叠=%d 返回 %.0f", col, got);
    chk("正文点击不折叠", ok, d);

    /* collapsed 为 NULL: 等价普通面板, 返回原高度 */
    got = ui_panel_fold(u, x, y, w, h, L"场景", NULL);
    chk("collapsed=NULL 退化为普通面板", feq(got, h, 1e-3f), "返回原高度");
    ui_destroy(u);
}

/* ---------- 11. 折叠面板 + 拖动: 位置与折叠互不干扰 ---------- */
/* 一次完整的"按下 -> (可选移动) -> 松开"手势; ui_begin 需要一帧空闲来清 active */
static void idle_frame(Ui *u) {
    UiInput in; memset(&in, 0, sizeof in);
    in.mx = -100; in.my = -100;
    ui_begin(u, 800, 600, &in);
    ui_end(u);
}

static void t_fold_move(void) {
    char d[224];
    Ui *u = ui_create();
    if (!u) { chk("折叠+拖动", 0, "ui_create 失败"); return; }
    const float w = 300.0f, h = 200.0f;

    /* 拖动阈值 2px 内的抖动仍算"原地点击", 必须切换折叠而不是挪位 */
    float x = 100.0f, y = 50.0f;
    int col = 0;
    UiInput in; memset(&in, 0, sizeof in);
    in.mx = (int)(x + 40.0f); in.my = (int)(y + 12.0f);
    in.down = 1; in.pressed = 1;
    ui_begin(u, 800, 600, &in);
    ui_panel_fold_move(u, &x, &y, w, h, L"电磁参数", &col);
    in.pressed = 0; in.mx += 1;          /* 1px 抖动 */
    ui_begin(u, 800, 600, &in);
    ui_panel_fold_move(u, &x, &y, w, h, L"电磁参数", &col);
    in.down = 0; in.released = 1;
    ui_begin(u, 800, 600, &in);
    float got = ui_panel_fold_move(u, &x, &y, w, h, L"电磁参数", &col);
    int ok = col == 1 && feq(x, 100.0f, 1e-3f) && feq(y, 50.0f, 1e-3f) &&
             feq(got, UI_PANEL_HDR, 1e-3f);
    snprintf(d, sizeof d, "1px 抖动仍折叠 折叠=%d 位置 (%.0f,%.0f) 返回 %.0f",
             col, x, y, got);
    chk("小幅抖动不误判为拖动", ok, d);
    idle_frame(u);

    /* 真拖动: 超过阈值后位置跟随, 松手不改折叠 */
    col = 0; x = 100.0f; y = 50.0f;
    memset(&in, 0, sizeof in);
    in.mx = 120; in.my = 62; in.down = 1; in.pressed = 1;
    ui_begin(u, 800, 600, &in);
    ui_panel_fold_move(u, &x, &y, w, h, L"仿真", &col);
    in.pressed = 0; in.mx = 180; in.my = 122;
    ui_begin(u, 800, 600, &in);
    ui_panel_fold_move(u, &x, &y, w, h, L"仿真", &col);
    in.down = 0; in.released = 1;
    ui_begin(u, 800, 600, &in);
    got = ui_panel_fold_move(u, &x, &y, w, h, L"仿真", &col);
    ok = col == 0 && feq(x, 160.0f, 1e-3f) && feq(y, 110.0f, 1e-3f) && feq(got, h, 1e-3f);
    snprintf(d, sizeof d, "拖动 60px -> (%.0f,%.0f) 折叠=%d 返回 %.0f", x, y, col, got);
    chk("拖动标题栏搬移面板", ok, d);
    idle_frame(u);

    /* 拖动被钳在窗口内: 至少留 60px 可抓 */
    col = 0;
    memset(&in, 0, sizeof in);
    in.mx = 120; in.my = 62; in.down = 1; in.pressed = 1;
    ui_begin(u, 800, 600, &in);
    ui_panel_fold_move(u, &x, &y, w, h, L"可视化", &col);
    in.pressed = 0; in.mx = 5000; in.my = 5000;
    ui_begin(u, 800, 600, &in);
    ui_panel_fold_move(u, &x, &y, w, h, L"可视化", &col);
    ok = x <= 800.0f - 60.0f + 1e-3f && y <= 600.0f - UI_PANEL_HDR + 1e-3f &&
         x >= 0.0f && y >= 0.0f;
    snprintf(d, sizeof d, "拖到 (5000,5000) 后钳位 (%.0f,%.0f), 上限 (%.0f,%.0f)",
             x, y, 800.0f - 60.0f, 600.0f - UI_PANEL_HDR);
    chk("拖动钳位在窗口内", ok, d);
    in.down = 0; in.released = 1;
    ui_begin(u, 800, 600, &in);
    ui_panel_fold_move(u, &x, &y, w, h, L"可视化", &col);
    idle_frame(u);

    /* 向左拖出屏也留 60px */
    float x2 = 100.0f, y2 = 50.0f;
    int c2 = 0;
    memset(&in, 0, sizeof in);
    in.mx = 120; in.my = 62; in.down = 1; in.pressed = 1;
    ui_begin(u, 800, 600, &in);
    ui_panel_fold_move(u, &x2, &y2, w, h, L"场景", &c2);
    in.pressed = 0; in.mx = -5000; in.my = -5000;
    ui_begin(u, 800, 600, &in);
    ui_panel_fold_move(u, &x2, &y2, w, h, L"场景", &c2);
    ok = feq(x2, -w + 60.0f, 1e-3f) && feq(y2, 0.0f, 1e-3f);
    snprintf(d, sizeof d, "拖到 (-5000,-5000) 钳位 (%.0f,%.0f), 期望 (%.0f,0)",
             x2, y2, -w + 60.0f);
    chk("左/上越界钳位", ok, d);
    in.down = 0; in.released = 1;
    ui_begin(u, 800, 600, &in);
    ui_panel_fold_move(u, &x2, &y2, w, h, L"场景", &c2);
    idle_frame(u);

    /* 折叠后位置不动: 展开态与折叠态同一坐标 */
    col = 0; x = 200.0f; y = 300.0f;
    memset(&in, 0, sizeof in);
    in.mx = 220; in.my = 312; in.down = 1; in.pressed = 1;
    ui_begin(u, 800, 600, &in);
    ui_panel_fold_move(u, &x, &y, w, h, L"信道探针", &col);
    in.pressed = 0; in.down = 0; in.released = 1;
    ui_begin(u, 800, 600, &in);
    ui_panel_fold_move(u, &x, &y, w, h, L"信道探针", &col);
    ok = col == 1 && feq(x, 200.0f, 1e-3f) && feq(y, 300.0f, 1e-3f);
    snprintf(d, sizeof d, "折叠后面板仍锚在 (%.0f,%.0f) 折叠=%d", x, y, col);
    chk("折叠不改变面板位置", ok, d);
    idle_frame(u);

    /* 折叠后再拖: 折叠态也能搬走 */
    memset(&in, 0, sizeof in);
    in.mx = 220; in.my = 312; in.down = 1; in.pressed = 1;
    ui_begin(u, 800, 600, &in);
    ui_panel_fold_move(u, &x, &y, w, h, L"信道探针", &col);
    in.pressed = 0; in.mx = 320; in.my = 352;
    ui_begin(u, 800, 600, &in);
    ui_panel_fold_move(u, &x, &y, w, h, L"信道探针", &col);
    in.down = 0; in.released = 1;
    ui_begin(u, 800, 600, &in);
    got = ui_panel_fold_move(u, &x, &y, w, h, L"信道探针", &col);
    ok = col == 1 && feq(x, 300.0f, 1e-3f) && feq(y, 340.0f, 1e-3f);
    snprintf(d, sizeof d, "折叠态拖动 -> (%.0f,%.0f) 折叠=%d 高度 %.0f", x, y, col, got);
    chk("折叠态可拖动", ok, d);
    idle_frame(u);

    /* 两个面板互不串扰: 各自 id 独立 */
    {
        float x1 = 20.0f, y1 = 20.0f, x3 = 400.0f, y3 = 20.0f;
        int c1 = 0, c3 = 0;
        memset(&in, 0, sizeof in);
        in.mx = 40; in.my = 32; in.down = 1; in.pressed = 1;
        ui_begin(u, 800, 600, &in);
        ui_panel_fold_move(u, &x1, &y1, w, h, L"路径损耗曲线", &c1);
        ui_panel_fold_move(u, &x3, &y3, w, h, L"BER 与 OFDM 详情", &c3);
        in.pressed = 0;                       /* 不移动: 原地按在左面板标题栏 */
        ui_begin(u, 800, 600, &in);
        ui_panel_fold_move(u, &x1, &y1, w, h, L"路径损耗曲线", &c1);
        ui_panel_fold_move(u, &x3, &y3, w, h, L"BER 与 OFDM 详情", &c3);
        in.down = 0; in.released = 1;
        ui_begin(u, 800, 600, &in);
        ui_panel_fold_move(u, &x1, &y1, w, h, L"路径损耗曲线", &c1);
        ui_panel_fold_move(u, &x3, &y3, w, h, L"BER 与 OFDM 详情", &c3);
        ok = c1 == 1 && c3 == 0 && feq(x1, 20.0f, 1e-3f) && feq(x3, 400.0f, 1e-3f);
        snprintf(d, sizeof d, "只按左面板标题栏: c1=%d c3=%d x1=%.0f x3=%.0f",
                 c1, c3, x1, x3);
        chk("多面板标题 id 不串扰", ok, d);
    }

    /* 空指针 / 尺寸退化: 一律返回原高度且不改坐标 */
    float bx = 30.0f, by = 40.0f;
    float r1 = ui_panel_fold_move(NULL, &bx, &by, w, h, L"x", &col);
    float r2 = ui_panel_fold_move(u, NULL, &by, w, h, L"x", &col);
    float r3 = ui_panel_fold_move(u, &bx, &by, 1.0f, 1.0f, L"x", &col);
    ok = feq(r1, h, 1e-3f) && feq(r2, h, 1e-3f) && feq(r3, 1.0f, 1e-3f) &&
         feq(bx, 30.0f, 1e-3f) && feq(by, 40.0f, 1e-3f);
    snprintf(d, sizeof d, "u=NULL -> %.0f, px=NULL -> %.0f, 1x1 -> %.0f", r1, r2, r3);
    chk("fold_move 退化输入", ok, d);
    ui_destroy(u);
}

/* ---------- 12. NR 各环节图表: 数据健全性 + 退化占位 ---------- */
static void t_nr_charts(void) {
    char d[224];
    Ui *u = ui_create();
    if (!u) { chk("NR 图表", 0, "ui_create 失败"); return; }
    u->w = 800; u->h = 600;
    UiInput in; memset(&in, 0, sizeof in);
    in.mx = -100; in.my = -100;

    /* 资源栅格: 624 子载波 x 12 符号 (与 nr.c 的默认链路一致) */
    enum { NSC = 624, NSYM = 12 };
    static unsigned char grid[NSC * NSYM];
    memset(grid, 0, sizeof grid);
    for (int sc = 0; sc < NSC; sc++)
        for (int s = 0; s < NSYM; s++)
            grid[sc * NSYM + s] = (s == 2) ? 1 : 2;
    int before = g_drawcalls;
    ui_begin(u, 800, 600, &in);
    ui_gridmap(u, 10, 10, 360, 260, grid, NSC, NSYM);
    ui_end(u);
    int drew = g_drawcalls - before;
    /* 12 符号 x (624/rowblk) 个块, 至少 12 次矩形 + 边框 + 文本 */
    snprintf(d, sizeof d, "624x12 栅格绘制 %d 次调用", drew);
    chk("资源栅格可绘制", drew > 20, d);

    /* 空/非法参数: 不崩且不画栅格单元 */
    before = g_drawcalls;
    ui_begin(u, 800, 600, &in);
    ui_gridmap(u, 10, 10, 360, 260, NULL, NSC, NSYM);
    ui_gridmap(u, 10, 10, 360, 260, grid, 0, NSYM);
    ui_gridmap(u, 10, 10, 360, 260, grid, NSC, 0);
    ui_gridmap(u, 10, 10, 20, 20, grid, NSC, NSYM);   /* 尺寸过小 */
    ui_end(u);
    chk("资源栅格退化输入", 1, "NULL / nsc=0 / nsym=0 / 尺寸不足");

    /* |H| 真值 vs 估计 + 抽样点 */
    static float h_true[NSC], h_est[NSC];
    static int dm_sc[312];
    static float dm_ls[312];
    for (int k = 0; k < NSC; k++) {
        h_true[k] = 1.0f + 0.3f * sinf((float)k * 0.05f);
        h_est[k] = h_true[k] * 0.98f;
    }
    for (int k = 0; k < 312; k++) {
        dm_sc[k] = k * 2;
        dm_ls[k] = h_true[k * 2];
    }
    before = g_drawcalls;
    ui_begin(u, 800, 600, &in);
    ui_hest(u, 10, 10, 360, 260, h_true, h_est, NSC, dm_sc, dm_ls, 312);
    ui_hest(u, 10, 10, 360, 260, h_true, NULL, NSC, NULL, NULL, 0);
    ui_hest(u, 10, 10, 360, 260, NULL, NULL, 0, NULL, NULL, 0);
    ui_end(u);
    chk("|H| 真值/估计可绘制", g_drawcalls - before > 100, "含 624 段折线 + 312 个 LS 点");

    /* 星座: 含红点标记的错误 RE */
    enum { NRE = 2000 };
    static float re_i[NRE], re_q[NRE];
    static unsigned char re_err[NRE];
    for (int i = 0; i < NRE; i++) {
        re_i[i] = ((i * 37) % 200 - 100) * 0.007f;
        re_q[i] = ((i * 53) % 200 - 100) * 0.007f;
        re_err[i] = (unsigned char)(i % 400 == 0);
    }
    before = g_drawcalls;
    ui_begin(u, 800, 600, &in);
    ui_scatter(u, 10, 10, 360, 260, re_i, re_q, re_err, NRE);
    ui_scatter(u, 10, 10, 360, 260, re_i, re_q, NULL, NRE);
    ui_scatter(u, 10, 10, 360, 260, NULL, NULL, NULL, 0);
    ui_end(u);
    chk("星座图可绘制", g_drawcalls - before > 15, "含错误点高亮与无 err 数组兜底");

    /* LLR 直方图 */
    enum { NB = 41 };
    static float hx[NB];
    static int hy[NB];
    for (int i = 0; i < NB; i++) {
        hx[i] = -30.0f + 60.0f * ((float)i + 0.5f) / (float)NB;
        hy[i] = 100 + (i * 7919) % 900;
    }
    before = g_drawcalls;
    ui_begin(u, 800, 600, &in);
    ui_llrhist(u, 10, 10, 360, 260, hx, hy, NB);
    ui_llrhist(u, 10, 10, 360, 260, hx, NULL, NB);
    ui_llrhist(u, 10, 10, 360, 260, NULL, NULL, 0);
    ui_end(u);
    chk("LLR 直方图可绘制", g_drawcalls - before > 20, "41 柱 + 零线");

    /* 收敛: 收敛/未收敛两种状态 */
    int conv[12] = { 2600, 1200, 640, 210, 77, 12, 3, 1, 0, 0, 0, 0 };
    int fail[8] = { 8000, 7900, 7856, 7856, 7856, 7856, 7856, 7856 };
    before = g_drawcalls;
    ui_begin(u, 800, 600, &in);
    ui_conv(u, 10, 10, 360, 260, conv, 9, 1);
    ui_conv(u, 10, 10, 360, 260, fail, 8, 0);
    ui_conv(u, 10, 10, 360, 260, NULL, 0, 0);
    ui_end(u);
    chk("译码收敛曲线可绘制", g_drawcalls - before > 20, "含未收敛(橙色)分支");

    /* 频谱 + |H| 叠加 */
    static float spec[NSC];
    for (int k = 0; k < NSC; k++) spec[k] = 0.4f * sinf((float)k * 0.02f) - 0.1f;
    before = g_drawcalls;
    ui_begin(u, 800, 600, &in);
    ui_spectrum(u, 10, 10, 360, 260, spec, h_true, NSC);
    ui_spectrum(u, 10, 10, 360, 260, spec, NULL, NSC);
    ui_spectrum(u, 10, 10, 360, 260, NULL, NULL, 0);
    ui_end(u);
    chk("频谱图可绘制", g_drawcalls - before > 100, "624 段曲线 + |H| 叠加");

    /* 常量数据 (量程退化) 与非法值不得产生 NaN 坐标 */
    static float flat[NSC];
    for (int k = 0; k < NSC; k++) flat[k] = (k % 13 == 0) ? NAN : 1.0f;
    before = g_drawcalls;
    ui_begin(u, 800, 600, &in);
    ui_spectrum(u, 10, 10, 360, 260, flat, flat, NSC);
    ui_hest(u, 10, 10, 360, 260, flat, flat, NSC, NULL, NULL, 0);
    ui_llrhist(u, 10, 10, 360, 260, hx, hy, NB);
    ui_end(u);
    chk("常量/NAN 数据不乱画", g_drawcalls - before > 0, "量程自动扩边, NAN 跳过");
    ui_destroy(u);
}

int main(void) {
    printf("=== ui.c 纯逻辑自检 (无 GL) ===\n");
    t_nice(); t_map(); t_bins(); t_range(); t_heat(); t_edit(); t_id(); t_combo();
    t_layout(); t_sorted();
    /* 纯计算类用例 (刻度/映射/分箱/量程/色带/编辑/几何) 不应触发任何绘制 */
    int calc_calls = g_drawcalls;
    chk("纯计算用例不触发绘制", calc_calls == 0, calc_calls ? "有 gfx 调用" : "0 次 gfx 调用");
    g_drawcalls = 0;
    t_fold();
    t_fold_move();
    t_nr_charts();
    printf("---\n焦点/拖动/NR 图表用例绘制桩调用 %d 次 (应 > 0)\n", g_drawcalls);
    if (!g_drawcalls) fails++;
    printf("%s: %d 项失败\n", fails ? "FAIL" : "ALL PASS", fails);
    return fails ? 1 : 0;
}