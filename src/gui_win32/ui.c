/* 深色主题立即模式 GUI + PL 科学图表 (全部经 gfx 2D 批绘制)
   布局约定 (与 app 的排版节奏一致):
     ui_slider / ui_slideri  高 32  (标签行 14 + 轨道), 建议行距 32
     ui_combo  / ui_textbox  高 34  (标签行 12 + 输入框 20), 建议行距 34
     ui_check                高 20, 建议行距 26
     ui_button               高由调用方给定, 建议 26~30
     ui_label / ui_chart 的 y 均为文本/矩形左上角                                */
#include "ui.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <wchar.h>
#include <math.h>

/* ---------------- 调色板 ---------------- */
typedef struct { float r, g, b; } Col;
#define RGBA(c, a) (c).r, (c).g, (c).b, (a)

static const Col C_PANEL  = {0.086f, 0.106f, 0.137f}; /* #161b23 */
static const Col C_TITLE  = {0.145f, 0.176f, 0.220f}; /* #252d38 */
static const Col C_POP    = {0.106f, 0.133f, 0.173f}; /* #1b222c */
static const Col C_BORDER = {0.165f, 0.200f, 0.251f}; /* #2a3340 */
static const Col C_EDGE   = {0.239f, 0.294f, 0.369f}; /* #3d4b5e */
static const Col C_GRID   = {0.176f, 0.216f, 0.271f}; /* #2d3745 */
static const Col C_ACC    = {0.220f, 0.741f, 0.973f}; /* #38bdf8 */
static const Col C_MODEL  = {0.300f, 0.850f, 0.450f}; /* 标准模型对照 */
static const Col C_ACCD   = {0.055f, 0.647f, 0.914f}; /* #0ea5e9 */
static const Col C_ORANGE = {0.961f, 0.620f, 0.043f}; /* #f59e0b */
static const Col C_RED    = {0.973f, 0.443f, 0.443f}; /* #f87171 */
static const Col C_TEXT   = {0.902f, 0.929f, 0.953f}; /* #e6edf3 */
static const Col C_TEXT2  = {0.545f, 0.596f, 0.647f}; /* #8b98a5 */
static const Col C_SUNK   = {0.043f, 0.055f, 0.078f}; /* #0b0e14 */
static const Col C_WID    = {0.118f, 0.149f, 0.196f}; /* #1e2632 */
static const Col C_WIDH   = {0.157f, 0.196f, 0.247f}; /* #28323f */
static const Col C_WIDL   = {0.086f, 0.114f, 0.153f}; /* #161d27 */
static const Col C_INK    = {0.024f, 0.125f, 0.180f}; /* #06202e */

#define SZ_LBL   13.0f
#define SZ_BOX   12.0f
#define SZ_SMALL 11.0f
#define SZ_TITLE 14.0f
#define SL_H     32.0f
#define CT_H     34.0f
#define CT_BOXY  12.0f   /* combo/textbox 输入框相对 y 的偏移 */
#define CT_GAP   3.0f    /* 下拉列表与输入框的间隙 */
#define BOX_H    20.0f
#define ROW_H    24.0f
#define NBIN     40
#define MAXPOP   64
#define POP_CW   64      /* 下拉项文本副本长度 */
#define PANEL_HDR 34.0f  /* 折叠后仅剩标题栏的高度 */

/* ---------------- 持久状态 ---------------- */
/* 下拉项文本必须有副本: ui_combo 的 items 常来自调用方栈数组 (如 draw_phy_page
   的 mods[]), 而列表要等到 ui_end 才绘制, 那时该栈帧早已弹出 → 悬垂指针崩溃。 */
typedef struct {
    int   used, n, nvis, sel, hover;
    unsigned id;
    float x, y, w, h;
    wchar_t text[MAXPOP][POP_CW];
} Popup;

struct Ui {
    int w, h;
    UiInput in;
    unsigned active;      /* 本帧按下的控件 */
    unsigned drag;        /* 正在拖动的滑块 */
    unsigned focus;       /* 聚焦的文本框 */
    unsigned open_id;     /* 展开的下拉框 */
    float    open_x, open_y, open_w, open_h;   /* 上一帧列表矩形 */
    float    hdr_x, hdr_y, hdr_w, hdr_h;       /* 上一帧表头矩形 */
    int      eat;         /* 本帧按下被"点击外部收起"吞掉 */
    int      press_used;
    int      drag_lock;   /* 滑块从标签行按下: 等鼠标进入轨道再跟随 */
    unsigned move_id;     /* 正在拖动标题栏的面板 id */
    float    move_dx, move_dy;   /* 拖动起点与面板原点的差 */
    float    move_ox, move_oy;   /* 拖动开始时的面板原点 */
    int      move_moved;  /* 本次按下是否发生过移动 */
    int      caret;
    float    blink;
    double   freq, tlast;
    int      wm_cur, wm_prev;
    Popup    pop;
};

/* ---------------- 纯计算助手 (可单测) ---------------- */
static unsigned ui_id(const wchar_t *s, float x, float y, float w, float h) {
    unsigned v = 2166136261u;
    if (s) for (const wchar_t *p = s; *p; p++) { v ^= (unsigned)(*p & 0xffffu); v *= 16777619u; }
    int q[4] = { (int)(x * 2.0f), (int)(y * 2.0f), (int)(w * 2.0f), (int)(h * 2.0f) };
    for (int i = 0; i < 4; i++) { v ^= (unsigned)q[i]; v *= 16777619u; }
    return v ? v : 1u;
}

/* 1/2/5 x 10^k 的"整齐"刻度步长 */
static float ui_nice_step(float range, int ntick) {
    if (!(range > 0.0f) || ntick < 1) return 1.0f;
    float raw = range / (float)ntick;
    float mag = powf(10.0f, floorf(log10f(raw)));
    float n = raw / mag;
    float s = n < 1.5f ? 1.0f : (n < 3.0f ? 2.0f : (n < 7.0f ? 5.0f : 10.0f));
    return s * mag;
}

static float ui_mapx(float d, float dmax, float px, float pw) {
    return px + (dmax > 0.0f ? d / dmax : 0.0f) * pw;
}
static float ui_mapy(float v, float lo, float hi, float py, float ph) {
    float t = hi > lo ? (v - lo) / (hi - lo) : 0.5f;
    return py + ph - t * ph;
}

/* 有效样本: 排除 NAN (v==v) 与 inf/离谱值 */
static int ui_finite(float v) { return v == v && v > -1e9f && v < 1e9f; }

static int ui_bin(float d, float dmax, int nb) {
    if (!(dmax > 0.0f) || nb < 1) return 0;
    int b = (int)(d / dmax * (float)nb);
    return b < 0 ? 0 : (b >= nb ? nb - 1 : b);
}

/* 40 箱均值; 跳过 NAN; 返回有效点数 */
static int ui_bins(const Rx3 *rx, float dmax, float *mean, int *cnt) {
    double sum[NBIN];
    for (int i = 0; i < NBIN; i++) { sum[i] = 0.0; cnt[i] = 0; mean[i] = 0.0f; }
    if (!rx || !rx->pl || !rx->dist || !(dmax > 0.0f)) return 0;
    int nv = 0;
    for (int i = 0; i < rx->n; i++) {
        float p = rx->pl[i], d = rx->dist[i];
        if (!ui_finite(p) || !ui_finite(d)) continue;
        int b = ui_bin(d, dmax, NBIN);
        sum[b] += (double)p; cnt[b]++; nv++;
    }
    for (int i = 0; i < NBIN; i++) if (cnt[i]) mean[i] = (float)(sum[i] / (double)cnt[i]);
    return nv;
}

/* Y 轴范围: 数据 + 参考线, 外扩后对齐到整齐刻度; 返回步长 */
static float ui_pl_range(const Rx3 *rx, const Rt3Stats *st, float dmax, float fspl_k,
                         int show_fit, int show_fspl,
                         const ModelCtx *mc, int model_id, int model_flag, int show_model,
                         float *lo, float *hi) {
    float mn = 1e30f, mx = -1e30f;
    int nv = 0;
    if (rx && rx->pl) {
        for (int i = 0; i < rx->n; i++) {
            float p = rx->pl[i];
            if (!ui_finite(p)) continue;
            if (p < mn) mn = p;
            if (p > mx) mx = p;
            nv++;
        }
    }
    float d0 = dmax * 0.02f;
    if (d0 < 0.5f) d0 = 0.5f;
    if (d0 > dmax) d0 = dmax;
    if (show_fspl && dmax > 0.0f) {
        float a = fspl_k + 20.0f * log10f(d0), b = fspl_k + 20.0f * log10f(dmax);
        if (a < mn) mn = a;
        if (b > mx) mx = b;
        if (a > mx) mx = a;
        if (b < mn) mn = b;
        nv++;
    }
    if (show_fit && st && st->nvalid > 0 && dmax > 0.0f &&
        st->fit_n == st->fit_n && st->fit_pl0 == st->fit_pl0) {
        float a = st->fit_pl0 + st->fit_n * 10.0f * log10f(d0);
        float b = st->fit_pl0 + st->fit_n * 10.0f * log10f(dmax);
        if (a < mn) mn = a;
        if (b > mx) mx = b;
        if (a > mx) mx = a;
        if (b < mn) mn = b;
        nv++;
    }
    if (show_model && mc && dmax > 0.0f) {
        for (int i = 0; i <= 32; i++) {
            float d = d0 + (dmax - d0) * (float)i / 32.0f;
            float v = model_eval((ModelId)model_id, mc, d, model_flag);
            if (!ui_finite(v)) continue;
            if (v < mn) mn = v;
            if (v > mx) mx = v;
            nv++;
        }
    }
    if (!nv || mx < mn) { *lo = 40.0f; *hi = 140.0f; return 20.0f; }
    float pad = (mx - mn) * 0.08f;
    if (pad < 2.0f) pad = 2.0f;
    mn -= pad; mx += pad;
    float step = ui_nice_step(mx - mn, 5);
    float a = floorf(mn / step) * step, b = ceilf(mx / step) * step;
    if (!(b > a)) b = a + step;
    *lo = a; *hi = b;
    return step;
}

/* 蓝→青→绿→黄→红 (与 render_heatcolor 同色系) */
static void ui_heat(float t, float *r, float *g, float *b) {
    static const float K[5][3] = {
        {0.10f, 0.30f, 0.90f}, {0.10f, 0.80f, 0.90f}, {0.20f, 0.80f, 0.35f},
        {0.95f, 0.85f, 0.20f}, {0.90f, 0.20f, 0.20f}
    };
    t = clampf(t, 0.0f, 1.0f);
    float f = t * 4.0f;
    int i = (int)f;
    if (i > 3) i = 3;
    float k = f - (float)i;
    *r = K[i][0] + (K[i + 1][0] - K[i][0]) * k;
    *g = K[i][1] + (K[i + 1][1] - K[i][1]) * k;
    *b = K[i][2] + (K[i + 1][2] - K[i][2]) * k;
}

/* 文本编辑 (光标恒在末尾; 返回是否改变) */
static int ui_edit(wchar_t *buf, int cap, int *len, int *caret,
                   wchar_t typed, int back, int del) {
    if (!buf || cap < 2) return 0;
    int n = *len, c = *caret;
    if (n < 0) n = 0;
    if (n > cap - 1) n = cap - 1;
    if (c < 0) c = 0;
    if (c > n) c = n;
    int ch = 0;
    if (typed >= 32 && typed != 127 && n < cap - 1) {
        for (int i = n; i > c; i--) buf[i] = buf[i - 1];
        buf[c] = typed; n++; c++; ch = 1;
    }
    if (back && c > 0) {
        for (int i = c - 1; i < n - 1; i++) buf[i] = buf[i + 1];
        n--; c--; ch = 1;
    }
    if (del && c < n) {
        for (int i = c; i < n - 1; i++) buf[i] = buf[i + 1];
        n--; ch = 1;
    }
    buf[n] = 0;
    *len = n; *caret = c;
    return ch;
}

/* ---------------- 绘制助手 ---------------- */
static Col cmul(Col c, float k) {
    Col o = { clampf(c.r * k, 0.0f, 1.0f), clampf(c.g * k, 0.0f, 1.0f), clampf(c.b * k, 0.0f, 1.0f) };
    return o;
}
static Col cmix(Col a, Col b, float t) {
    Col o = { a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t };
    return o;
}
/* 字形墨迹中心约在文本顶端下方 0.58*size */
static float ttop(float cy, float size) { return cy - size * 0.58f; }

static void sheen(float x, float y, float w, float h, float a) {
    if (w < 14.0f || h < 8.0f) return;
    gfx2_grad_v(x + 4.0f, y + 2.0f, w - 8.0f, h * 0.5f, 1, 1, 1, a, 1, 1, 1, 0.0f);
}

static int in_rect(const Ui *u, float x, float y, float w, float h) {
    float mx = (float)u->in.mx, my = (float)u->in.my;
    return mx >= x && mx < x + w && my >= y && my < y + h;
}
static int press_now(const Ui *u) { return u->in.pressed && !u->eat; }

/* 以"标识 + 矩形"计算 id: 标识不随显示文本变化 (如 "运行中..." 与 "运行仿真"),
   否则按下与松开之间 id 变化, 点击会被吞掉。 */
static unsigned ui_id_key(const wchar_t *key, float x, float y, float w, float h) {
    return ui_id(key, x, y, w, h);
}

/* 悬停判定: 被别的控件捕获或下拉展开时不响应 */
static int hot_rect(Ui *u, unsigned id, float x, float y, float w, float h) {
    if (!in_rect(u, x, y, w, h)) return 0;
    u->wm_cur = 1;
    if (u->open_id && u->open_id != id) return 0;
    if (u->active && u->active != id) return 0;
    return 1;
}

/* ---------------- 生命周期 ---------------- */
Ui *ui_create(void) {
    Ui *u = (Ui *)calloc(1, sizeof(Ui));
    if (!u) return NULL;
    LARGE_INTEGER f;
    QueryPerformanceFrequency(&f);
    u->freq = f.QuadPart ? (double)f.QuadPart : 1.0;
    LARGE_INTEGER c;
    QueryPerformanceCounter(&c);
    u->tlast = (double)c.QuadPart;
    return u;
}

void ui_destroy(Ui *u) { free(u); }

void ui_begin(Ui *u, int w, int h, const UiInput *in) {
    if (!u) return;
    u->w = w; u->h = h;
    if (in) u->in = *in; else memset(&u->in, 0, sizeof u->in);
    LARGE_INTEGER c;
    QueryPerformanceCounter(&c);
    double now = (double)c.QuadPart;
    float dt = (float)((now - u->tlast) / u->freq);
    u->tlast = now;
    if (!(dt > 0.0f) || dt > 0.1f) dt = 0.016f;
    u->blink += dt;
    if (u->blink > 1.06f) u->blink -= 1.06f;

    u->wm_cur = 0;
    u->eat = 0;
    u->press_used = 0;
    u->pop.used = 0;
    if (!u->in.down && !u->in.released) { u->active = 0; u->drag = 0; u->drag_lock = 0; }

    /* 展开中的下拉: 点击列表/表头以外区域 → 收起并吞掉本次按下 */
    if (u->open_id && u->in.pressed) {
        int on_list = in_rect(u, u->open_x, u->open_y, u->open_w, u->open_h);
        int on_hdr  = in_rect(u, u->hdr_x, u->hdr_y, u->hdr_w, u->hdr_h);
        if (!on_list && !on_hdr) { u->open_id = 0; u->eat = 1; }
    }
    if (u->open_id || u->active || u->drag) u->wm_cur = 1;
}

int ui_wants_mouse(const Ui *u) {
    if (!u) return 0;
    return (u->wm_cur || u->wm_prev || u->active || u->drag || u->open_id) ? 1 : 0;
}
int ui_wants_key(const Ui *u) { return u && u->focus ? 1 : 0; }

/* ---------------- 容器 ---------------- */
void ui_panel(Ui *u, float x, float y, float w, float h, const wchar_t *title) {
    if (!u || w < 4 || h < 4) return;
    if (in_rect(u, x, y, w, h)) u->wm_cur = 1;
    gfx2_round(x + 2.0f, y + 3.0f, w, h, 10.0f, 0, 0, 0, 0.30f);
    gfx2_round(x, y, w, h, 9.0f, RGBA(C_PANEL, 0.93f));
    sheen(x, y, w, h, 0.035f);
    if (title && h > 34.0f) {
        gfx2_round(x + 1.0f, y + 1.0f, w - 2.0f, 16.0f, 8.0f, RGBA(C_TITLE, 0.55f));
        gfx2_rect(x + 1.0f, y + 17.0f, w - 2.0f, 14.0f, RGBA(C_TITLE, 0.55f));
        gfx2_rect(x + 1.0f, y + 31.0f, w - 2.0f, 1.0f, RGBA(C_BORDER, 0.9f));
        gfx2_round(x + 12.0f, y + 9.0f, 3.0f, 14.0f, 1.5f, RGBA(C_ACC, 0.95f));
        gfx_text_clip(x + 23.0f, ttop(y + 16.0f, SZ_TITLE), w - 36.0f, title, SZ_TITLE,
                      RGBA(C_TEXT, 1.0f));
    }
    gfx2_round_border(x, y, w, h, 9.0f, 1.0f, RGBA(C_BORDER, 1.0f));
}

float ui_panel_fold_move(Ui *u, float *px, float *py, float w, float h,
                         const wchar_t *title, int *collapsed) {
    if (!u || !px || !py || w < 4.0f || h < 4.0f) return h;
    int foldable = (collapsed != NULL && title != NULL && h >= UI_PANEL_HDR);
    if (!foldable) { ui_panel(u, *px, *py, w, h, title); return h; }

    float x = *px, y = *py;
    int col = *collapsed ? 1 : 0;
    float hh = col ? UI_PANEL_HDR : h;

    if (in_rect(u, x, y, w, hh)) u->wm_cur = 1;

    /* 标题栏: 按下后若移动则拖拽面板, 原地松开则切换折叠。
       id 只由标题决定 (不含坐标), 否则拖动改变坐标后 active 与 id 不匹配,
       拖动会在第一帧后中断。面板标题在同一界面内唯一。 */
    unsigned id = ui_id_key(title, 0.0f, 0.0f, 0.0f, 0.0f);
    int hot = hot_rect(u, id, x + 1.0f, y + 1.0f, w - 2.0f, UI_PANEL_HDR - 3.0f);
    if (hot && press_now(u)) {
        u->active = id; u->press_used = 1;
        u->move_id = id; u->move_moved = 0;
        u->move_dx = (float)u->in.mx - x;
        u->move_dy = (float)u->in.my - y;
        u->move_ox = x; u->move_oy = y;
    }
    int act = (u->active == id);
    if (act && u->move_id == id && u->in.down) {
        float nx = (float)u->in.mx - u->move_dx;
        float ny = (float)u->in.my - u->move_dy;
        if (fabsf(nx - u->move_ox) > 2.0f || fabsf(ny - u->move_oy) > 2.0f)
            u->move_moved = 1;
        if (u->move_moved) {
            /* 限制在窗口内, 至少保留 60px 可抓 */
            float maxx = (float)u->w - 60.0f;
            float maxy = (float)u->h - UI_PANEL_HDR;
            if (nx < -w + 60.0f) nx = -w + 60.0f;
            if (nx > maxx) nx = maxx;
            if (ny < 0.0f) ny = 0.0f;
            if (ny > maxy) ny = maxy;
            *px = x = nx;
            *py = y = ny;
        }
    }
    int moved = (u->move_id == id) && u->move_moved;
    if (u->in.released && act) {
        if (!moved && in_rect(u, x + 1.0f, y + 1.0f, w - 2.0f, UI_PANEL_HDR - 3.0f)) {
            *collapsed = col ? 0 : 1;
            col = *collapsed;
            hh = col ? UI_PANEL_HDR : h;
        }
        if (u->move_id == id) { u->move_id = 0; u->move_moved = 0; }
    }

    gfx2_round(x + 2.0f, y + 3.0f, w, hh, 10.0f, 0, 0, 0, 0.30f);
    gfx2_round(x, y, w, hh, 9.0f, RGBA(C_PANEL, 0.93f));
    sheen(x, y, w, hh, 0.035f);
    float tb = (hot || act) ? 0.72f : 0.55f;
    gfx2_round(x + 1.0f, y + 1.0f, w - 2.0f, 16.0f, 8.0f, RGBA(C_TITLE, tb));
    gfx2_rect(x + 1.0f, y + 17.0f, w - 2.0f, 14.0f, RGBA(C_TITLE, tb));
    gfx2_rect(x + 1.0f, y + 31.0f, w - 2.0f, 1.0f, RGBA(C_BORDER, 0.9f));
    gfx2_round(x + 12.0f, y + 9.0f, 3.0f, 14.0f, 1.5f, RGBA(C_ACC, 0.95f));
    gfx_text_clip(x + 23.0f, ttop(y + 16.0f, SZ_TITLE), w - 52.0f, title, SZ_TITLE,
                  RGBA(C_TEXT, 1.0f));
    /* 折叠指示: 展开=▼ 折叠=▶ */
    {
        float cx = x + w - 17.0f, cy = y + 16.0f;
        float tri[6];
        if (col) {
            tri[0] = cx - 2.5f; tri[1] = cy - 4.0f;
            tri[2] = cx - 2.5f; tri[3] = cy + 4.0f;
            tri[4] = cx + 3.5f; tri[5] = cy;
        } else {
            tri[0] = cx - 4.0f; tri[1] = cy - 2.5f;
            tri[2] = cx + 4.0f; tri[3] = cy - 2.5f;
            tri[4] = cx;        tri[5] = cy + 3.5f;
        }
        gfx2_poly(tri, 3, RGBA((hot || act) ? C_ACC : C_TEXT2, 1.0f));
    }
    gfx2_round_border(x, y, w, hh, 9.0f, 1.0f,
                      RGBA((hot || act) ? C_EDGE : C_BORDER, 1.0f));
    return hh;
}

float ui_panel_fold(Ui *u, float x, float y, float w, float h,
                    const wchar_t *title, int *collapsed) {
    float px = x, py = y;
    return ui_panel_fold_move(u, &px, &py, w, h, title, collapsed);
}

void ui_label(Ui *u, float x, float y, const wchar_t *s, float size, float bright) {
    if (!u || !s) return;
    if (size <= 0.0f) size = SZ_LBL;
    Col c = cmix(C_TEXT2, C_TEXT, clampf(bright, 0.0f, 1.0f));
    gfx_text(x, y, s, size, RGBA(c, 1.0f));
}

void ui_sep(Ui *u, float x, float y, float w) {
    if (!u) return;
    gfx2_rect(x, y, w, 1.0f, RGBA(C_BORDER, 0.85f));
    gfx2_rect(x, y + 1.0f, w, 1.0f, 1, 1, 1, 0.025f);
}

/* ---------------- 按钮 ---------------- */
/* key 为控件身份 (不随文本变化), label 为显示文本; enabled=0 时点击不生效并变灰。 */
int ui_button_ex(Ui *u, const wchar_t *key, const wchar_t *label,
                 float x, float y, float w, float h, int accent, int enabled) {
    if (!u) return 0;
    unsigned id = ui_id_key(key ? key : label, x, y, w, h);
    int hot = enabled ? hot_rect(u, id, x, y, w, h) : 0;
    if (!enabled && in_rect(u, x, y, w, h)) u->wm_cur = 1;
    if (hot && press_now(u)) { u->active = id; u->press_used = 1; }
    int act = enabled && (u->active == id);
    int click = (u->in.released && act && in_rect(u, x, y, w, h)) ? 1 : 0;

    float k = act ? 0.78f : (hot ? 1.16f : 1.0f);
    Col base = accent ? cmul(C_ACCD, k) : (act ? C_WIDL : (hot ? C_WIDH : C_WID));
    Col edge = accent ? cmul(C_ACC, k) : (hot || act ? C_EDGE : C_BORDER);
    Col txt  = accent ? C_INK : (act ? cmul(C_TEXT, 0.86f) : C_TEXT);
    if (!enabled) { base = cmul(C_WID, 0.72f); edge = cmul(C_BORDER, 0.8f); txt = cmul(C_TEXT2, 0.8f); }

    gfx2_round(x, y + 1.5f, w, h, 7.0f, 0, 0, 0, 0.28f);
    gfx2_round(x, y, w, h, 6.0f, RGBA(base, 1.0f));
    if (enabled) sheen(x, y, w, h, accent ? 0.20f : 0.05f);
    gfx2_round_border(x, y, w, h, 6.0f, 1.0f, RGBA(edge, accent && enabled ? 0.9f : 1.0f));
    if (label) {
        float tw = gfx_text_w(label, SZ_LBL);
        float tx = x + (w - tw) * 0.5f;
        if (tx < x + 6.0f) tx = x + 6.0f;
        gfx_text_clip(tx, ttop(y + h * 0.5f + (act ? 0.5f : 0.0f), SZ_LBL), w - 12.0f,
                      label, SZ_LBL, RGBA(txt, 1.0f));
    }
    return click;
}

int ui_button(Ui *u, const wchar_t *label, float x, float y, float w, float h, int accent) {
    return ui_button_ex(u, label, label, x, y, w, h, accent, 1);
}

/* ---------------- 滑块 ---------------- */
/* 返回是否正在拖动; *t_out 为归一化位置 */
static int slider_core(Ui *u, const wchar_t *label, float x, float y, float w,
                       float t, const wchar_t *vtxt, float *t_out) {
    unsigned id = ui_id(label, x, y, w, SL_H);
    float ty = y + 23.0f;
    float a = x + 7.0f, b = x + w - 7.0f;
    if (b < a + 1.0f) b = a + 1.0f;
    /* 整行 32px 都可点/拖: 之前只认轨道那 18px, 点标签行没反应 */
    int hot = hot_rect(u, id, x, y + 1.0f, w, SL_H - 2.0f);
    if (hot && press_now(u)) {
        u->active = id; u->drag = id; u->press_used = 1;
        /* 在标签行按下时不立刻跳到该 x: 免得点标题就改值 (等鼠标移到轨道再跟随) */
        u->drag_lock = (u->in.my < y + 12.0f) ? 1 : 0;
    }
    if (u->drag_lock && u->in.my >= y + 12.0f) u->drag_lock = 0;
    int drag = (u->drag == id) && (u->in.down || u->in.pressed);
    float nt = (drag && !u->drag_lock) ? clampf(((float)u->in.mx - a) / (b - a), 0.0f, 1.0f)
                                       : clampf(t, 0.0f, 1.0f);
    *t_out = nt;

    float vw = vtxt ? gfx_text_w(vtxt, SZ_LBL) : 0.0f;
    Col lc = (hot || drag) ? C_TEXT : C_TEXT2;
    gfx_text_clip(x, ttop(y + 7.0f, SZ_LBL), w - vw - 12.0f, label ? label : L"", SZ_LBL,
                  RGBA(lc, 1.0f));
    if (vtxt)
        gfx_text(x + w - vw, ttop(y + 7.0f, SZ_LBL), vtxt, SZ_LBL,
                 RGBA(drag ? C_ACC : C_TEXT, 1.0f));
    gfx2_round(x + 2.0f, ty - 2.5f, w - 4.0f, 5.0f, 2.5f, RGBA(C_SUNK, 1.0f));
    float hx = a + nt * (b - a);
    float fw = hx - (x + 2.0f);
    if (fw > 1.0f)
        gfx2_round(x + 2.0f, ty - 2.5f, fw, 5.0f, 2.5f, RGBA(drag ? C_ACC : C_ACCD, drag ? 0.95f : 0.8f));
    gfx2_round_border(x + 2.0f, ty - 2.5f, w - 4.0f, 5.0f, 2.5f, 1.0f,
                      RGBA(hot || drag ? C_EDGE : C_BORDER, 1.0f));

    float rad = drag ? 8.0f : (hot ? 7.5f : 6.5f);
    if (drag) gfx2_circle(hx, ty, 13.0f, RGBA(C_ACC, 0.16f));
    gfx2_circle(hx, ty + 1.0f, rad, 0, 0, 0, 0.35f);
    gfx2_circle(hx, ty, rad, RGBA(hot || drag ? cmul(C_TEXT, 1.06f) : C_TEXT, 1.0f));
    gfx2_circle(hx, ty, rad * 0.42f, RGBA(drag ? C_ACC : C_ACCD, 1.0f));
    return drag;
}

int ui_slider(Ui *u, const wchar_t *label, float x, float y, float w,
              float *val, float lo, float hi, const wchar_t *fmt) {
    if (!u || !val || !(hi > lo)) return 0;
    float t = clampf((*val - lo) / (hi - lo), 0.0f, 1.0f);
    wchar_t vb[48];
    swprintf(vb, 48, fmt ? fmt : L"%.2f", (double)*val);
    vb[47] = 0;
    float nt;
    int drag = slider_core(u, label, x, y, w, t, vb, &nt);
    if (!drag) return 0;
    float nv = clampf(lo + nt * (hi - lo), lo, hi);
    if (nv == *val) return 0;
    *val = nv;
    return 1;
}

int ui_slideri(Ui *u, const wchar_t *label, float x, float y, float w,
               int *val, int lo, int hi) {
    if (!u || !val || hi <= lo) return 0;
    float t = clampf((float)(*val - lo) / (float)(hi - lo), 0.0f, 1.0f);
    wchar_t vb[32];
    swprintf(vb, 32, L"%d", *val);
    vb[31] = 0;
    float nt;
    int drag = slider_core(u, label, x, y, w, t, vb, &nt);
    if (!drag) return 0;
    int nv = lo + (int)floorf(nt * (float)(hi - lo) + 0.5f);
    if (nv < lo) nv = lo;
    if (nv > hi) nv = hi;
    if (nv == *val) return 0;
    *val = nv;
    return 1;
}

/* ---------------- 勾选 ---------------- */
int ui_check(Ui *u, const wchar_t *label, float x, float y, int *val) {
    if (!u || !val) return 0;
    float lw = label ? gfx_text_w(label, SZ_LBL) : 0.0f;
    float rw = 24.0f + lw + 4.0f;
    unsigned id = ui_id(label, x, y, rw, 20.0f);
    int hot = hot_rect(u, id, x, y, rw, 20.0f);
    if (hot && press_now(u)) { u->active = id; u->press_used = 1; }
    int act = (u->active == id);
    int click = (u->in.released && act && in_rect(u, x, y, rw, 20.0f)) ? 1 : 0;
    if (click) *val = *val ? 0 : 1;

    float bx = x, by = y + 2.0f, bs = 16.0f;
    float k = act ? 0.8f : (hot ? 1.15f : 1.0f);
    if (*val) {
        gfx2_round(bx, by, bs, bs, 4.0f, RGBA(cmul(C_ACCD, k), 1.0f));
        gfx2_round_border(bx, by, bs, bs, 4.0f, 1.0f, RGBA(cmul(C_ACC, k), 1.0f));
        gfx2_line(bx + 3.6f, by + 8.4f, bx + 6.4f, by + 11.4f, 2.0f, RGBA(C_INK, 1.0f));
        gfx2_line(bx + 6.4f, by + 11.4f, bx + 12.4f, by + 4.4f, 2.0f, RGBA(C_INK, 1.0f));
    } else {
        gfx2_round(bx, by, bs, bs, 4.0f, RGBA(hot ? C_WID : C_SUNK, 1.0f));
        gfx2_round_border(bx, by, bs, bs, 4.0f, 1.0f, RGBA(hot || act ? C_EDGE : C_BORDER, 1.0f));
    }
    if (label)
        gfx_text_clip(x + 24.0f, ttop(y + 10.0f, SZ_LBL), lw + 2.0f, label, SZ_LBL,
                      RGBA(hot ? C_TEXT : cmul(C_TEXT, 0.92f), 1.0f));
    return click;
}

/* ---------------- 下拉框 ---------------- */
/* 列表几何: 优先向下, 空间不足则向上; 逻辑与绘制共用 */
static void combo_geom(const Ui *u, float x, float y, float w, int n,
                       float *lx, float *ly, float *lw, float *lh, int *nvis) {
    float pad = 5.0f;
    float below = (float)u->h - (y + CT_BOXY + BOX_H + CT_GAP) - 6.0f;
    float above = y + CT_BOXY - CT_GAP - 2.0f;
    float want = (float)n * ROW_H + pad * 2.0f;
    int up = (want > below) && (above > below);
    float room = up ? above : below;
    if (room < ROW_H + pad * 2.0f) room = ROW_H + pad * 2.0f;
    int nv = n;
    if (want > room) nv = (int)((room - pad * 2.0f) / ROW_H);
    if (nv < 1) nv = 1;
    if (nv > n) nv = n;
    float oh = (float)nv * ROW_H + pad * 2.0f;
    float oy = up ? (y + CT_BOXY - CT_GAP - oh) : (y + CT_BOXY + BOX_H + CT_GAP);
    if (oy < 2.0f) oy = 2.0f;
    float ow = w;
    if (x + ow > (float)u->w - 2.0f) ow = (float)u->w - 2.0f - x;
    if (ow < 40.0f) ow = 40.0f;
    *lx = x; *ly = oy; *lw = ow; *lh = oh; *nvis = nv;
}

int ui_combo(Ui *u, const wchar_t *label, float x, float y, float w,
             int *sel, const wchar_t *const *items, int n) {
    if (!u || !sel || !items || n < 1) return 0;
    if (n > MAXPOP) n = MAXPOP;
    if (*sel < 0) *sel = 0;
    if (*sel >= n) *sel = n - 1;
    unsigned id = ui_id(label, x, y, w, CT_H);
    float by = y + CT_BOXY;
    int open = (u->open_id == id);
    int hot = hot_rect(u, id, x, by, w, BOX_H);
    int changed = 0;

    float lx, ly, lw, lh;
    int nvis;
    combo_geom(u, x, y, w, n, &lx, &ly, &lw, &lh, &nvis);

    if (open) {
        u->open_x = lx; u->open_y = ly; u->open_w = lw; u->open_h = lh;
        u->hdr_x = x; u->hdr_y = by; u->hdr_w = w; u->hdr_h = BOX_H;
        u->wm_cur = 1;
        if (press_now(u) && in_rect(u, x, by, w, BOX_H)) {
            u->open_id = 0; u->press_used = 1; open = 0;
        } else if (press_now(u) && in_rect(u, lx, ly, lw, lh)) {
            int row = (int)(((float)u->in.my - (ly + 5.0f)) / ROW_H);
            if (row >= 0 && row < nvis) {
                if (*sel != row) { *sel = row; changed = 1; }
                u->focus = 0;
            }
            u->open_id = 0; u->press_used = 1; open = 0;
        }
    } else if (hot && press_now(u)) {
        u->open_id = id; u->press_used = 1; u->focus = 0; open = 1;
        u->open_x = lx; u->open_y = ly; u->open_w = lw; u->open_h = lh;
        u->hdr_x = x; u->hdr_y = by; u->hdr_w = w; u->hdr_h = BOX_H;
    }

    if (label)
        gfx_text_clip(x + 1.0f, ttop(y + 6.0f, SZ_SMALL), w - 2.0f, label, SZ_SMALL,
                      RGBA(open ? C_ACC : C_TEXT2, 1.0f));
    Col base = open ? C_WIDH : (hot ? C_WIDH : C_WID);
    gfx2_round(x, by, w, BOX_H, 5.0f, RGBA(base, 1.0f));
    sheen(x, by, w, BOX_H, 0.04f);
    gfx2_round_border(x, by, w, BOX_H, 5.0f, 1.0f,
                      RGBA(open ? C_ACC : (hot ? C_EDGE : C_BORDER), open ? 0.9f : 1.0f));
    gfx_text_clip(x + 8.0f, ttop(by + BOX_H * 0.5f, SZ_BOX), w - 26.0f,
                  items[*sel] ? items[*sel] : L"", SZ_BOX, RGBA(C_TEXT, 1.0f));
    float cx = x + w - 12.0f, cy = by + BOX_H * 0.5f;
    float tri[6];
    if (open) { tri[0] = cx - 3.5f; tri[1] = cy + 2; tri[2] = cx + 3.5f; tri[3] = cy + 2; tri[4] = cx; tri[5] = cy - 2.5f; }
    else      { tri[0] = cx - 3.5f; tri[1] = cy - 2; tri[2] = cx + 3.5f; tri[3] = cy - 2; tri[4] = cx; tri[5] = cy + 2.5f; }
    gfx2_poly(tri, 3, RGBA(open ? C_ACC : C_TEXT2, 1.0f));

    if (open) {
        Popup *p = &u->pop;
        p->used = 1; p->id = id; p->n = n; p->nvis = nvis; p->sel = *sel;
        p->x = lx; p->y = ly; p->w = lw; p->h = lh;
        /* 拷贝文本: items 可能指向调用方栈数组, ui_end 时不再有效 */
        for (int i = 0; i < n && i < MAXPOP; i++) {
            const wchar_t *s = items[i] ? items[i] : L"";
            wcsncpy(p->text[i], s, POP_CW - 1);
            p->text[i][POP_CW - 1] = 0;
        }
        p->hover = -1;
        if (in_rect(u, lx, ly, lw, lh)) {
            int row = (int)(((float)u->in.my - (ly + 5.0f)) / ROW_H);
            if (row >= 0 && row < nvis) p->hover = row;
        }
    }
    return changed;
}

/* ---------------- 文本框 ---------------- */
int ui_textbox(Ui *u, const wchar_t *label, float x, float y, float w,
               wchar_t *buf, int cap) {
    if (!u || !buf || cap < 2) return 0;
    unsigned id = ui_id(label, x, y, w, CT_H);
    float by = y + CT_BOXY;
    int hot = hot_rect(u, id, x, by, w, BOX_H);
    int foc = (u->focus == id);
    if (hot && press_now(u)) {
        u->focus = id; u->active = id; u->press_used = 1; u->blink = 0.0f;
        u->caret = (int)wcslen(buf);
        foc = 1;
    }
    int len = (int)wcslen(buf);
    if (len > cap - 1) { len = cap - 1; buf[len] = 0; }
    int changed = 0;
    if (foc) {
        int caret = u->caret;
        changed = ui_edit(buf, cap, &len, &caret, u->in.typed, u->in.key_back, u->in.key_del);
        u->caret = caret;
        if (changed) u->blink = 0.0f;
    }
    if (label)
        gfx_text_clip(x + 1.0f, ttop(y + 6.0f, SZ_SMALL), w - 2.0f, label, SZ_SMALL,
                      RGBA(foc ? C_ACC : C_TEXT2, 1.0f));
    if (foc) gfx2_round_border(x - 2.0f, by - 2.0f, w + 4.0f, BOX_H + 4.0f, 7.0f, 2.0f, RGBA(C_ACC, 0.18f));
    gfx2_round(x, by, w, BOX_H, 5.0f, RGBA(C_SUNK, 1.0f));
    gfx2_round_border(x, by, w, BOX_H, 5.0f, 1.0f,
                      RGBA(foc ? C_ACC : (hot ? C_EDGE : C_BORDER), 1.0f));
    float tw = gfx_text_w(buf, SZ_BOX);
    float avail = w - 16.0f;
    float tx = x + 8.0f;
    if (tw > avail) tx -= (tw - avail);   /* 超长时左滚, 保证末尾可见 */
    gfx2_scissor((int)(x + 4.0f), (int)by, (int)(w - 8.0f), (int)BOX_H);
    gfx_text(tx, ttop(by + BOX_H * 0.5f, SZ_BOX), buf, SZ_BOX, RGBA(C_TEXT, 1.0f));
    if (foc && u->blink < 0.53f) {
        float cxp = tx + tw + 1.0f;
        if (cxp > x + w - 6.0f) cxp = x + w - 6.0f;
        gfx2_rect(cxp, by + 4.0f, 1.5f, BOX_H - 8.0f, RGBA(C_ACC, 1.0f));
    }
    gfx2_noscissor();
    return changed;
}

/* ---------------- PL 图表 ---------------- */
static void dash_line(float x0, float y0, float x1, float y1, float on, float off,
                      float wdt, Col c, float a) {
    float dx = x1 - x0, dy = y1 - y0;
    float L = sqrtf(dx * dx + dy * dy);
    if (L < 1e-4f) return;
    float ux = dx / L, uy = dy / L, s = 0.0f;
    while (s < L) {
        float e = s + on;
        if (e > L) e = L;
        gfx2_line(x0 + ux * s, y0 + uy * s, x0 + ux * e, y0 + uy * e, wdt, RGBA(c, a));
        s = e + off;
    }
}

static void legend_item(float *pen, float cy, float limit, int kind, Col c, const wchar_t *s) {
    float x = *pen;
    float need = 16.0f + gfx_text_w(s, SZ_SMALL);
    if (x + need > limit) return;
    if (kind == 0) gfx2_round(x, cy - 3.0f, 7.0f, 7.0f, 1.5f, RGBA(c, 0.9f));
    else if (kind == 1) gfx2_line(x, cy, x + 12.0f, cy, 2.0f, RGBA(c, 1.0f));
    else if (kind == 2) dash_line(x, cy, x + 12.0f, cy, 4.0f, 3.0f, 1.5f, c, 0.9f);
    else { for (int i = 0; i < 3; i++) gfx2_circle(x + 1.5f + i * 4.5f, cy, 1.4f, RGBA(c, 1.0f)); }
    gfx_text(x + 16.0f, ttop(cy, SZ_SMALL), s, SZ_SMALL, RGBA(C_TEXT2, 1.0f));
    *pen = x + need + 12.0f;
}

void ui_chart(Ui *u, float x, float y, float w, float h,
              const Rx3 *rx, const Rt3Stats *st, float dmax,
              float fspl_k, int show_fit, int show_fspl,
              const ModelCtx *mc, int model_id, int model_flag, int show_model) {
    if (!u || w < 90.0f || h < 80.0f) return;
    if (in_rect(u, x, y, w, h)) u->wm_cur = 1;

    /* 边距: 左 46 (dB 刻度) 上 24 (图例) 右 12 下 38 (m 刻度 + 调用方统计行) */
    float px = x + 46.0f, py = y + 24.0f;
    float pw = w - 58.0f, ph = h - 62.0f;
    if (pw < 20.0f || ph < 20.0f) return;

    /* X 上限 */
    if (!(dmax > 0.0f)) {
        dmax = 0.0f;
        if (rx && rx->dist)
            for (int i = 0; i < rx->n; i++) {
                float d = rx->dist[i];
                if (ui_finite(d) && d > dmax) dmax = d;
            }
        if (!(dmax > 0.0f)) dmax = 100.0f;
    }
    float mean[NBIN];
    int cnt[NBIN];
    int nv = ui_bins(rx, dmax, mean, cnt);
    int fit_ok = show_fit && st && st->nvalid > 0 &&
                 st->fit_n == st->fit_n && st->fit_pl0 == st->fit_pl0;
    float ylo, yhi;
    float ystep = ui_pl_range(rx, st, dmax, fspl_k, show_fit, show_fspl,
                              mc, model_id, model_flag, show_model, &ylo, &yhi);
    float xstep = ui_nice_step(dmax, 5);

    /* 绘图区底 + 边框 */
    gfx2_rect(px, py, pw, ph, RGBA(C_SUNK, 0.88f));

    if (nv == 0) {
        gfx2_round_border(px, py, pw, ph, 0.0f, 1.0f, RGBA(C_BORDER, 1.0f));
        const wchar_t *msg = L"请先运行仿真";
        float tw = gfx_text_w(msg, SZ_LBL);
        gfx_text(px + (pw - tw) * 0.5f, ttop(py + ph * 0.5f, SZ_LBL), msg, SZ_LBL,
                 RGBA(C_TEXT2, 0.9f));
        return;
    }

    gfx2_scissor((int)px, (int)py, (int)(pw + 1.0f), (int)(ph + 1.0f));

    /* 网格 */
    for (float v = ylo + ystep; v < yhi - ystep * 0.01f; v += ystep) {
        float gy = ui_mapy(v, ylo, yhi, py, ph);
        gfx2_line(px, gy, px + pw, gy, 1.0f, RGBA(C_GRID, 0.55f));
    }
    for (float d = xstep; d < dmax - xstep * 0.01f; d += xstep) {
        float gx = ui_mapx(d, dmax, px, pw);
        gfx2_line(gx, py, gx, py + ph, 1.0f, RGBA(C_GRID, 0.45f));
    }

    /* 散点 (抽稀至 ~4000) */
    if (rx && rx->pl && rx->dist && rx->n > 0) {
        int stride = (rx->n + 3999) / 4000;
        if (stride < 1) stride = 1;
        for (int i = 0; i < rx->n; i += stride) {
            float p = rx->pl[i], d = rx->dist[i];
            if (!ui_finite(p) || !ui_finite(d)) continue;
            float sx = ui_mapx(d, dmax, px, pw), sy = ui_mapy(p, ylo, yhi, py, ph);
            gfx2_rect(sx - 1.1f, sy - 1.1f, 2.2f, 2.2f, RGBA(C_ACC, 0.5f));
        }
    }

    float d0 = dmax * 0.02f;
    if (d0 < 0.5f) d0 = 0.5f;
    const int NS = 96;

    /* 自由空间参考: 灰色虚线 */
    if (show_fspl) {
        float prevx = 0, prevy = 0;
        for (int i = 0; i <= NS; i++) {
            float d = d0 + (dmax - d0) * (float)i / (float)NS;
            float v = fspl_k + 20.0f * log10f(d);
            float sx = ui_mapx(d, dmax, px, pw), sy = ui_mapy(v, ylo, yhi, py, ph);
            if (i && (i % 3) != 0)
                gfx2_line(prevx, prevy, sx, sy, 1.5f, RGBA(C_TEXT2, 0.75f));
            prevx = sx; prevy = sy;
        }
    }
    /* 拟合线: 橙色点线 */
    if (fit_ok) {
        for (int i = 0; i <= NS; i++) {
            float d = d0 + (dmax - d0) * (float)i / (float)NS;
            float v = st->fit_pl0 + st->fit_n * 10.0f * log10f(d);
            gfx2_circle(ui_mapx(d, dmax, px, pw), ui_mapy(v, ylo, yhi, py, ph),
                        1.4f, RGBA(C_ORANGE, 0.95f));
        }
    }
    /* 标准模型对照: 绿色实线 */
    int model_ok = show_model && mc && model_id >= 0 && model_id < MODEL_COUNT;
    if (model_ok) {
        float lx3 = 0, ly3 = 0;
        int have3 = 0;
        for (int i = 0; i <= NS; i++) {
            float d = d0 + (dmax - d0) * (float)i / (float)NS;
            float v = model_eval((ModelId)model_id, mc, d, model_flag);
            if (!ui_finite(v)) { have3 = 0; continue; }
            float sx = ui_mapx(d, dmax, px, pw), sy = ui_mapy(v, ylo, yhi, py, ph);
            if (have3) gfx2_line(lx3, ly3, sx, sy, 1.8f, 0.30f, 0.85f, 0.45f, 0.95f);
            lx3 = sx; ly3 = sy; have3 = 1;
        }
    }
    /* 分箱均值: 红色实线 + 辉光 */
    for (int pass = 0; pass < 2; pass++) {
        float wdt = pass ? 2.0f : 5.0f;
        float alp = pass ? 1.0f : 0.14f;
        int have = 0;
        float lx2 = 0, ly2 = 0;
        for (int b = 0; b < NBIN; b++) {
            if (!cnt[b]) continue;
            float d = ((float)b + 0.5f) * dmax / (float)NBIN;
            float sx = ui_mapx(d, dmax, px, pw), sy = ui_mapy(mean[b], ylo, yhi, py, ph);
            if (have) gfx2_line(lx2, ly2, sx, sy, wdt, RGBA(C_RED, alp));
            lx2 = sx; ly2 = sy; have = 1;
        }
    }
    gfx2_noscissor();

    /* 坐标轴 */
    gfx2_line(px, py, px, py + ph, 1.0f, RGBA(C_EDGE, 0.9f));
    gfx2_line(px, py + ph, px + pw, py + ph, 1.0f, RGBA(C_EDGE, 0.9f));
    gfx2_round_border(px, py, pw, ph, 0.0f, 1.0f, RGBA(C_BORDER, 1.0f));

    /* 刻度文字 */
    wchar_t tb[32];
    for (float v = ylo; v <= yhi + ystep * 0.01f; v += ystep) {
        float gy = ui_mapy(v, ylo, yhi, py, ph);
        swprintf(tb, 32, ystep >= 1.0f ? L"%.0f" : L"%.1f", (double)v);
        tb[31] = 0;
        float tw = gfx_text_w(tb, SZ_SMALL);
        gfx_text(px - 7.0f - tw, ttop(gy, SZ_SMALL), tb, SZ_SMALL, RGBA(C_TEXT2, 1.0f));
        gfx2_line(px - 3.0f, gy, px, gy, 1.0f, RGBA(C_EDGE, 0.8f));
    }
    float lastx = -1e30f;
    for (float d = 0.0f; d <= dmax + xstep * 0.01f; d += xstep) {
        float gx = ui_mapx(d, dmax, px, pw);
        if (gx > px + pw + 0.5f) break;
        swprintf(tb, 32, xstep >= 1.0f ? L"%.0f" : L"%.1f", (double)d);
        tb[31] = 0;
        float tw = gfx_text_w(tb, SZ_SMALL);
        float tx = gx - tw * 0.5f;
        if (tx < lastx + 5.0f) continue;
        if (tx + tw > px + pw + 8.0f) tx = px + pw + 8.0f - tw;
        gfx_text(tx, py + ph + 4.0f, tb, SZ_SMALL, RGBA(C_TEXT2, 1.0f));
        gfx2_line(gx, py + ph, gx, py + ph + 3.0f, 1.0f, RGBA(C_EDGE, 0.8f));
        lastx = tx + tw;
    }
    gfx_text(x + 3.0f, y + 7.0f, L"dB", SZ_SMALL, RGBA(C_TEXT2, 0.9f));
    gfx_text(x + 3.0f, py + ph + 4.0f, L"m", SZ_SMALL, RGBA(C_TEXT2, 0.9f));

    /* 图例 (右上角) */
    float lw = 0.0f;
    lw += 28.0f + gfx_text_w(L"散点", SZ_SMALL);
    lw += 28.0f + gfx_text_w(L"均值", SZ_SMALL);
    if (show_fspl) lw += 28.0f + gfx_text_w(L"自由空间", SZ_SMALL);
    if (fit_ok)    lw += 28.0f + gfx_text_w(L"拟合", SZ_SMALL);
    static const wchar_t *MDL_WL[4] = { L"3GPP UMi", L"3GPP UMa", L"ITU-R P.1411", L"COST-231" };
    const wchar_t *mwn = (model_id >= 0 && model_id < 4) ? MDL_WL[model_id] : L"模型";
    if (model_ok)  lw += 28.0f + gfx_text_w(mwn, SZ_SMALL);
    float pen = x + w - 12.0f - lw;
    if (pen < x + 34.0f) pen = x + 34.0f;
    float lcy = y + 13.0f, lmax = x + w - 6.0f;
    legend_item(&pen, lcy, lmax, 0, C_ACC, L"散点");
    legend_item(&pen, lcy, lmax, 1, C_RED, L"均值");
    if (show_fspl) legend_item(&pen, lcy, lmax, 2, C_TEXT2, L"自由空间");
    if (fit_ok)    legend_item(&pen, lcy, lmax, 3, C_ORANGE, L"拟合");
    if (model_ok)  legend_item(&pen, lcy, lmax, 1, C_MODEL, mwn);

    /* 拟合指数小标签 (绘图区左上, 通常为空区) */
    if (fit_ok) {
        wchar_t fb[48];
        swprintf(fb, 48, L"n = %.2f", (double)st->fit_n);
        fb[47] = 0;
        float tw = gfx_text_w(fb, SZ_SMALL);
        gfx2_round(px + 7.0f, py + 6.0f, tw + 12.0f, 17.0f, 4.0f, RGBA(C_PANEL, 0.75f));
        gfx_text(px + 13.0f, ttop(py + 14.5f, SZ_SMALL), fb, SZ_SMALL, RGBA(C_ORANGE, 0.95f));
    }
}

/* ---------------- 色标 ---------------- */
void ui_colorbar(Ui *u, float x, float y, float w, float h, float lo, float hi) {
    if (!u || w < 4.0f || h < 4.0f) return;
    if (in_rect(u, x, y, w, h)) u->wm_cur = 1;
    const int NS = 32;
    wchar_t tb[32];
    int vert = h >= w;
    if (vert) {
        float bw = clampf(w, 8.0f, 18.0f);
        float sh = h / (float)NS;
        for (int i = 0; i < NS; i++) {
            float t = 1.0f - ((float)i + 0.5f) / (float)NS;
            float r, g, b;
            ui_heat(t, &r, &g, &b);
            gfx2_rect(x, y + (float)i * sh, bw, sh + 0.6f, r, g, b, 1.0f);
        }
        gfx2_round_border(x, y, bw, h, 0.0f, 1.0f, RGBA(C_BORDER, 1.0f));
        swprintf(tb, 32, L"%.0f", (double)hi); tb[31] = 0;
        gfx_text(x + bw + 6.0f, y - 1.0f, tb, SZ_SMALL, RGBA(C_TEXT2, 1.0f));
        swprintf(tb, 32, L"%.0f", (double)lo); tb[31] = 0;
        gfx_text(x + bw + 6.0f, y + h - gfx_text_h(SZ_SMALL) + 2.0f, tb, SZ_SMALL,
                 RGBA(C_TEXT2, 1.0f));
    } else {
        float bh = clampf(h, 8.0f, 18.0f);
        float sw = w / (float)NS;
        for (int i = 0; i < NS; i++) {
            float t = ((float)i + 0.5f) / (float)NS;
            float r, g, b;
            ui_heat(t, &r, &g, &b);
            gfx2_rect(x + (float)i * sw, y, sw + 0.6f, bh, r, g, b, 1.0f);
        }
        gfx2_round_border(x, y, w, bh, 0.0f, 1.0f, RGBA(C_BORDER, 1.0f));
        swprintf(tb, 32, L"%.0f", (double)lo); tb[31] = 0;
        gfx_text(x, y + bh + 3.0f, tb, SZ_SMALL, RGBA(C_TEXT2, 1.0f));
        swprintf(tb, 32, L"%.0f", (double)hi); tb[31] = 0;
        float tw = gfx_text_w(tb, SZ_SMALL);
        gfx_text(x + w - tw, y + bh + 3.0f, tb, SZ_SMALL, RGBA(C_TEXT2, 1.0f));
    }
}

/* ---------------- 帧尾: 下拉列表置顶绘制 ---------------- */
void ui_end(Ui *u) {
    if (!u) return;
    Popup *p = &u->pop;
    if (p->used && p->nvis > 0) {
        gfx2_round(p->x + 2.0f, p->y + 3.0f, p->w, p->h, 8.0f, 0, 0, 0, 0.38f);
        gfx2_round(p->x, p->y, p->w, p->h, 8.0f, RGBA(C_POP, 0.98f));
        for (int i = 0; i < p->nvis; i++) {
            float ry = p->y + 5.0f + (float)i * ROW_H;
            int seld = (i == p->sel);
            if (i == p->hover)
                gfx2_round(p->x + 4.0f, ry, p->w - 8.0f, ROW_H, 5.0f, RGBA(C_ACC, 0.17f));
            if (seld)
                gfx2_round(p->x + 5.0f, ry + 5.0f, 2.5f, ROW_H - 10.0f, 1.2f, RGBA(C_ACC, 1.0f));
            const wchar_t *s = p->text[i];
            gfx_text_clip(p->x + 15.0f, ttop(ry + ROW_H * 0.5f, SZ_LBL), p->w - 26.0f, s, SZ_LBL,
                          RGBA(seld ? C_ACC : (i == p->hover ? C_TEXT : cmul(C_TEXT, 0.88f)), 1.0f));
        }
        gfx2_round_border(p->x, p->y, p->w, p->h, 8.0f, 1.0f, RGBA(C_ACC, 0.55f));
    }
    if (u->in.pressed && !u->press_used) u->focus = 0;
    if (u->in.released) { u->active = 0; u->drag = 0; u->drag_lock = 0; }
    u->wm_prev = u->wm_cur;
    u->wm_cur = 0;
}

/* ---------------- CIR 茎状图 ---------------- */
void ui_cir(Ui *u, float x, float y, float w, float h,
            const float *tau, const float *pdb, int n, float total_dbm) {
    if (!u || w < 90.0f || h < 70.0f) return;
    if (in_rect(u, x, y, w, h)) u->wm_cur = 1;
    float px = x + 46.0f, py = y + 20.0f;
    float pw = w - 58.0f, ph = h - 50.0f;
    if (pw < 20.0f || ph < 20.0f) return;

    gfx2_rect(px, py, pw, ph, RGBA(C_SUNK, 0.88f));

    int nv = 0;
    float tmax = 1.0f, plo = 1e30f, phi = -1e30f;
    for (int i = 0; i < n; i++) {
        if (!tau || !pdb || !ui_finite(tau[i]) || !ui_finite(pdb[i])) continue;
        if (tau[i] > tmax) tmax = tau[i];
        if (pdb[i] < plo) plo = pdb[i];
        if (pdb[i] > phi) phi = pdb[i];
        nv++;
    }
    if (!nv) {
        gfx2_round_border(px, py, pw, ph, 0.0f, 1.0f, RGBA(C_BORDER, 1.0f));
        const wchar_t *msg = L"按 P 在鼠标处放置探针";
        float tw = gfx_text_w(msg, SZ_LBL);
        gfx_text(px + (pw - tw) * 0.5f, ttop(py + ph * 0.5f, SZ_LBL), msg, SZ_LBL,
                 RGBA(C_TEXT2, 0.9f));
        return;
    }
    tmax *= 1.08f;
    float pad = (phi - plo) * 0.12f;
    if (pad < 3.0f) pad = 3.0f;
    plo -= pad; phi += pad;
    float ystep = ui_nice_step(phi - plo, 4);
    float xstep = ui_nice_step(tmax, 4);

    gfx2_scissor((int)px, (int)py, (int)(pw + 1.0f), (int)(ph + 1.0f));
    for (float v = plo + ystep; v < phi - ystep * 0.01f; v += ystep) {
        float gy = ui_mapy(v, plo, phi, py, ph);
        gfx2_line(px, gy, px + pw, gy, 1.0f, RGBA(C_GRID, 0.5f));
    }
    for (int i = 0; i < n; i++) {
        if (!ui_finite(tau[i]) || !ui_finite(pdb[i])) continue;
        float sx = ui_mapx(tau[i], tmax, px, pw);
        float sy = ui_mapy(pdb[i], plo, phi, py, ph);
        float by = py + ph;
        gfx2_line(sx, by, sx, sy, 1.6f, RGBA(C_ACC, 0.85f));
        gfx2_circle(sx, sy, 2.4f, RGBA(C_ACC, 1.0f));
    }
    gfx2_noscissor();

    gfx2_line(px, py, px, py + ph, 1.0f, RGBA(C_EDGE, 0.9f));
    gfx2_line(px, py + ph, px + pw, py + ph, 1.0f, RGBA(C_EDGE, 0.9f));
    gfx2_round_border(px, py, pw, ph, 0.0f, 1.0f, RGBA(C_BORDER, 1.0f));

    wchar_t tb[32];
    for (float v = plo; v <= phi + ystep * 0.01f; v += ystep) {
        float gy = ui_mapy(v, plo, phi, py, ph);
        swprintf(tb, 32, L"%.0f", (double)v); tb[31] = 0;
        float tw = gfx_text_w(tb, SZ_SMALL);
        gfx_text(px - 7.0f - tw, ttop(gy, SZ_SMALL), tb, SZ_SMALL, RGBA(C_TEXT2, 1.0f));
    }
    for (float d = 0.0f; d <= tmax + xstep * 0.01f; d += xstep) {
        float gx = ui_mapx(d, tmax, px, pw);
        if (gx > px + pw + 0.5f) break;
        swprintf(tb, 32, xstep >= 1.0f ? L"%.0f" : L"%.1f", (double)d); tb[31] = 0;
        float tw = gfx_text_w(tb, SZ_SMALL);
        gfx_text(gx - tw * 0.5f, py + ph + 4.0f, tb, SZ_SMALL, RGBA(C_TEXT2, 1.0f));
    }
    gfx_text(x + 3.0f, y + 5.0f, L"dBm", SZ_SMALL, RGBA(C_TEXT2, 0.9f));
    gfx_text(x + 3.0f, py + ph + 4.0f, L"ns", SZ_SMALL, RGBA(C_TEXT2, 0.9f));
    wchar_t hb[64];
    swprintf(hb, 64, L"%d 径 · 总功率 %.1f dBm", n, (double)total_dbm); hb[63] = 0;
    float hw = gfx_text_w(hb, SZ_SMALL);
    gfx_text(x + w - 12.0f - hw, y + 5.0f, hb, SZ_SMALL, RGBA(C_TEXT2, 0.95f));
}

/* ---------------- BER 曲线 (x 线性 dB, y 以 10 为底对数) ---------------- */
#define BER_LD  (-6.0f)   /* 纵轴下限 1e-6 */
#define BER_LU  (0.0f)    /* 纵轴上限 1   */

static void ber_placeholder(float px, float pw, float py, float ph, const wchar_t *msg) {
    gfx2_round_border(px, py, pw, ph, 0.0f, 1.0f, RGBA(C_BORDER, 1.0f));
    if (!msg) return;
    float tw = gfx_text_w(msg, SZ_LBL);
    if (tw > pw - 8.0f) {
        gfx_text_clip(px + 4.0f, ttop(py + ph * 0.5f, SZ_LBL), pw - 8.0f, msg, SZ_LBL,
                      RGBA(C_TEXT2, 0.9f));
    } else {
        gfx_text(px + (pw - tw) * 0.5f, ttop(py + ph * 0.5f, SZ_LBL), msg, SZ_LBL,
                 RGBA(C_TEXT2, 0.9f));
    }
}

/* 单条理论曲线: BER<=0 / NAN 的点跳过(断开折线), 越界部分由调用方 scissor 裁剪 */
static void ber_curve(float px, float pw, float py, float ph,
                      float xlo, float xhi, int mod, int ray, Col c) {
    const int NS = 192;
    for (int pass = 0; pass < 2; pass++) {
        float wdt = pass ? 1.9f : 5.0f;
        float alp = pass ? 1.0f : 0.13f;
        float lx = 0.0f, ly = 0.0f;
        int have = 0;
        for (int i = 0; i <= NS; i++) {
            float e = xlo + (xhi - xlo) * (float)i / (float)NS;
            float b = ray ? phy_ber_rayleigh(mod, e) : phy_ber_awgn(mod, e);
            if (!ui_finite(b) || !(b > 0.0f)) { have = 0; continue; }
            float sx = px + (e - xlo) / (xhi - xlo) * pw;
            float sy = ui_mapy(log10f(b), BER_LD, BER_LU, py, ph);
            if (have) gfx2_line(lx, ly, sx, sy, wdt, RGBA(c, alp));
            lx = sx; ly = sy; have = 1;
        }
    }
}

void ui_ber(Ui *u, float x, float y, float w, float h,
            int mod, float ebn0_lo, float ebn0_hi,
            const float *mc_x, const float *mc_y, int nmc,
            int show_awgn, int show_rayleigh) {
    if (!u || w < 100.0f || h < 78.0f) return;
    if (in_rect(u, x, y, w, h)) u->wm_cur = 1;

    /* 边距: 左 42 (1e-n 刻度) 上 20 (图例) 右 12 下 24 (dB 刻度) */
    float px = x + 42.0f, py = y + 20.0f;
    float pw = w - 54.0f, ph = h - 44.0f;
    if (pw < 24.0f || ph < 24.0f) return;

    gfx2_rect(px, py, pw, ph, RGBA(C_SUNK, 0.88f));

    int mod_ok = (mod >= 0 && mod < MOD_COUNT);
    if (!mod_ok || !(ebn0_hi > ebn0_lo)) {
        ber_placeholder(px, pw, py, ph, mod_ok ? L"Eb/N0 范围无效" : L"调制方式无效");
        return;
    }

    int nmcv = 0;
    if (mc_x && mc_y && nmc > 0) {
        for (int i = 0; i < nmc; i++) {
            if (!ui_finite(mc_x[i]) || !ui_finite(mc_y[i])) continue;
            if (mc_y[i] > 0.0f) nmcv++;
        }
    }
    if (!show_awgn && !show_rayleigh && !nmcv) {
        ber_placeholder(px, pw, py, ph, L"无 BER 数据");
        return;
    }

    /* 横向: Eb/N0 线性轴 */
    float xstep = ui_nice_step(ebn0_hi - ebn0_lo, 5);
    float x0 = ceilf(ebn0_lo / xstep) * xstep;

    gfx2_scissor((int)px, (int)py, (int)(pw + 1.0f), (int)(ph + 1.0f));

    /* 网格: 每个数量级一条水平线 */
    for (int e = 0; e >= -6; e--) {
        float gy = ui_mapy((float)e, BER_LD, BER_LU, py, ph);
        gfx2_line(px, gy, px + pw, gy, 1.0f,
                  RGBA(C_GRID, e == 0 ? 0.75f : 0.5f));
    }
    for (float d = x0; d <= ebn0_hi + xstep * 0.01f; d += xstep) {
        float gx = px + (d - ebn0_lo) / (ebn0_hi - ebn0_lo) * pw;
        if (gx < px + 0.5f || gx > px + pw + 0.5f) continue;
        gfx2_line(gx, py, gx, py + ph, 1.0f, RGBA(C_GRID, 0.45f));
    }

    /* 理论曲线 */
    if (show_awgn)     ber_curve(px, pw, py, ph, ebn0_lo, ebn0_hi, mod, 0, C_ACC);
    if (show_rayleigh) ber_curve(px, pw, py, ph, ebn0_lo, ebn0_hi, mod, 1, C_ORANGE);

    /* 蒙特卡洛散点 */
    if (mc_x && mc_y && nmcv > 0) {
        for (int i = 0; i < nmc; i++) {
            float ex = mc_x[i], by = mc_y[i];
            if (!ui_finite(ex) || !ui_finite(by) || !(by > 0.0f)) continue;
            float sx = px + (ex - ebn0_lo) / (ebn0_hi - ebn0_lo) * pw;
            float sy = ui_mapy(log10f(by), BER_LD, BER_LU, py, ph);
            gfx2_circle(sx, sy, 3.4f, RGBA(C_RED, 0.22f));
            gfx2_circle(sx, sy, 2.0f, RGBA(C_RED, 1.0f));
        }
    }
    gfx2_noscissor();

    /* 坐标轴 */
    gfx2_line(px, py, px, py + ph, 1.0f, RGBA(C_EDGE, 0.9f));
    gfx2_line(px, py + ph, px + pw, py + ph, 1.0f, RGBA(C_EDGE, 0.9f));
    gfx2_round_border(px, py, pw, ph, 0.0f, 1.0f, RGBA(C_BORDER, 1.0f));

    /* Y 刻度: 10^-n. 高度不足时隔一标一次, 防重叠 */
    int dstep = (ph < 96.0f) ? 2 : 1;
    wchar_t tb[32];
    for (int e = 0; e >= -6; e--) {
        if (dstep > 1 && e != 0 && (e % dstep) != 0) continue;
        float gy = ui_mapy((float)e, BER_LD, BER_LU, py, ph);
        if (e == 0) wcscpy(tb, L"1");
        else swprintf(tb, 32, L"1e%d", e);
        float tw = gfx_text_w(tb, SZ_SMALL);
        gfx_text(px - 7.0f - tw, ttop(gy, SZ_SMALL), tb, SZ_SMALL, RGBA(C_TEXT2, 1.0f));
        gfx2_line(px - 3.0f, gy, px, gy, 1.0f, RGBA(C_EDGE, 0.8f));
    }
    /* X 刻度 */
    float lastx = -1e30f;
    for (float d = x0; d <= ebn0_hi + xstep * 0.01f; d += xstep) {
        float gx = px + (d - ebn0_lo) / (ebn0_hi - ebn0_lo) * pw;
        if (gx < px - 0.5f) continue;
        if (gx > px + pw + 0.5f) break;
        swprintf(tb, 32, xstep >= 1.0f ? L"%.0f" : L"%.1f", (double)d);
        tb[31] = 0;
        float tw = gfx_text_w(tb, SZ_SMALL);
        float tx = gx - tw * 0.5f;
        if (tx < lastx + 5.0f) continue;
        if (tx + tw > px + pw + 8.0f) tx = px + pw + 8.0f - tw;
        gfx_text(tx, py + ph + 4.0f, tb, SZ_SMALL, RGBA(C_TEXT2, 1.0f));
        gfx2_line(gx, py + ph, gx, py + ph + 3.0f, 1.0f, RGBA(C_EDGE, 0.8f));
        lastx = tx + tw;
    }
    gfx_text(x + 3.0f, y + 6.0f, L"BER", SZ_SMALL, RGBA(C_TEXT2, 0.9f));
    gfx_text(x + 3.0f, py + ph + 4.0f, L"dB", SZ_SMALL, RGBA(C_TEXT2, 0.9f));

    /* 图例 */
    float lw = 0.0f;
    if (show_awgn)     lw += 28.0f + gfx_text_w(L"AWGN 理论", SZ_SMALL);
    if (show_rayleigh) lw += 28.0f + gfx_text_w(L"Rayleigh 理论", SZ_SMALL);
    if (nmcv > 0)      lw += 28.0f + gfx_text_w(L"蒙特卡洛", SZ_SMALL);
    float pen = x + w - 12.0f - lw;
    if (pen < x + 34.0f) pen = x + 34.0f;
    float lcy = y + 11.0f, lmax = x + w - 6.0f;
    if (show_awgn)     legend_item(&pen, lcy, lmax, 1, C_ACC, L"AWGN 理论");
    if (show_rayleigh) legend_item(&pen, lcy, lmax, 1, C_ORANGE, L"Rayleigh 理论");
    if (nmcv > 0)      legend_item(&pen, lcy, lmax, 3, C_RED, L"蒙特卡洛");

    /* 右上角: 当前调制与蒙特卡洛点数 */
    wchar_t ib[48];
    swprintf(ib, 48, L"%s · %d 点", phy_mod_name(mod), nmcv);
    ib[47] = 0;
    float iw = gfx_text_w(ib, SZ_SMALL);
    if (iw < pw - 12.0f)
        gfx_text(px + pw - iw - 6.0f, py + 4.0f, ib, SZ_SMALL, RGBA(C_TEXT2, 0.85f));
}

/* ---------------- OFDM 子载波图 (上: |H(f)|, 下: SNR dB) ---------------- */
static float ofdm_fx(int i, int n, float px, float pw) {
    if (n <= 1) return px + pw * 0.5f;
    return px + ((float)i + 0.5f) / (float)n * pw;
}

void ui_ofdm(Ui *u, float x, float y, float w, float h, const OfdmResult *r) {
    if (!u || w < 100.0f || h < 70.0f) return;
    if (in_rect(u, x, y, w, h)) u->wm_cur = 1;

    float px = x + 42.0f, pw = w - 54.0f;
    if (pw < 24.0f) return;
    float bh = (h - 50.0f) * 0.5f;
    if (bh < 12.0f) bh = 12.0f;
    float py1 = y + 14.0f;
    float py2 = py1 + bh + 17.0f;

    gfx2_rect(px, py1, pw, bh, RGBA(C_SUNK, 0.88f));
    gfx2_rect(px, py2, pw, bh, RGBA(C_SUNK, 0.88f));
    gfx_text(x + 2.0f, y + 1.0f, L"|H(f)|", SZ_SMALL, RGBA(C_TEXT2, 0.95f));
    gfx_text(x + 2.0f, py1 + bh + 2.0f, L"SNR", SZ_SMALL, RGBA(C_TEXT2, 0.95f));

    int n = 0;
    if (r && r->nsc > 0 && r->h_mag && r->snr_db) n = r->nsc;

    if (!n) {
        ber_placeholder(px, pw, py1, bh, L"无 OFDM 数据");
        ber_placeholder(px, pw, py2, bh, L"按 P 放置探针后计算");
        return;
    }

    /* ---- 上带: |H(f)| 线性幅度 ---- */
    float hmax = 1e-6f;
    for (int i = 0; i < n; i++) {
        float v = r->h_mag[i];
        if (!ui_finite(v)) continue;
        if (v > hmax) hmax = v;
    }
    float hhi = hmax * 1.12f;
    if (!(hhi > 0.0f)) hhi = 1.0f;
    if (hhi < 0.05f) hhi = 0.05f;
    float hstep = ui_nice_step(hhi, 3);

    gfx2_scissor((int)px, (int)py1, (int)(pw + 1.0f), (int)(bh + 1.0f));
    for (float v = hstep; v < hhi - hstep * 0.01f; v += hstep) {
        float gy = ui_mapy(v, 0.0f, hhi, py1, bh);
        gfx2_line(px, gy, px + pw, gy, 1.0f, RGBA(C_GRID, 0.5f));
    }
    {
        float lx = 0.0f, ly = 0.0f;
        int have = 0;
        for (int i = 0; i < n; i++) {
            float v = r->h_mag[i];
            if (!ui_finite(v)) { have = 0; continue; }
            float sx = ofdm_fx(i, n, px, pw);
            float sy = ui_mapy(v, 0.0f, hhi, py1, bh);
            if (have) {
                gfx2_line(lx, ly, sx, sy, 5.0f, RGBA(C_ACC, 0.12f));
                gfx2_line(lx, ly, sx, sy, 1.9f, RGBA(C_ACC, 1.0f));
            }
            gfx2_line(sx, py1 + bh, sx, sy, 1.0f, RGBA(C_ACC, 0.16f));
            lx = sx; ly = sy; have = 1;
        }
    }
    gfx2_noscissor();
    gfx2_line(px, py1, px, py1 + bh, 1.0f, RGBA(C_EDGE, 0.85f));
    gfx2_line(px, py1 + bh, px + pw, py1 + bh, 1.0f, RGBA(C_EDGE, 0.85f));
    gfx2_round_border(px, py1, pw, bh, 0.0f, 1.0f, RGBA(C_BORDER, 1.0f));

    int lstep = (bh < 34.0f) ? 2 : 1;
    wchar_t tb[32];
    for (float v = hstep, k = 1; v < hhi - hstep * 0.01f; v += hstep, k++) {
        if (lstep > 1 && ((int)k % lstep) != 0) continue;
        float gy = ui_mapy(v, 0.0f, hhi, py1, bh);
        swprintf(tb, 32, hstep >= 1.0f ? L"%.0f" : (hstep >= 0.1f ? L"%.1f" : L"%.2f"),
                 (double)v);
        tb[31] = 0;
        float tw = gfx_text_w(tb, SZ_SMALL);
        gfx_text(px - 5.0f - tw, ttop(gy, SZ_SMALL), tb, SZ_SMALL, RGBA(C_TEXT2, 1.0f));
    }

    /* ---- 下带: 每子载波 SNR dB ---- */
    float slo = 1e30f, shi = -1e30f;
    for (int i = 0; i < n; i++) {
        float v = r->snr_db[i];
        if (!ui_finite(v)) continue;
        if (v < slo) slo = v;
        if (v > shi) shi = v;
    }
    if (slo > shi) { slo = 0.0f; shi = 30.0f; }
    float pad = (shi - slo) * 0.12f;
    if (pad < 1.5f) pad = 1.5f;
    slo -= pad; shi += pad;
    float sstep = ui_nice_step(shi - slo, 3);

    gfx2_scissor((int)px, (int)py2, (int)(pw + 1.0f), (int)(bh + 1.0f));
    for (float v = ceilf(slo / sstep) * sstep; v < shi - sstep * 0.01f; v += sstep) {
        float gy = ui_mapy(v, slo, shi, py2, bh);
        gfx2_line(px, gy, px + pw, gy, 1.0f, RGBA(C_GRID, 0.5f));
    }
    if (slo < 0.0f && shi > 0.0f) {
        float g0 = ui_mapy(0.0f, slo, shi, py2, bh);
        dash_line(px, g0, px + pw, g0, 5.0f, 4.0f, 1.2f, C_TEXT2, 0.6f);
    }
    {
        float lx = 0.0f, ly = 0.0f;
        int have = 0;
        for (int i = 0; i < n; i++) {
            float v = r->snr_db[i];
            if (!ui_finite(v)) { have = 0; continue; }
            float sx = ofdm_fx(i, n, px, pw);
            float sy = ui_mapy(v, slo, shi, py2, bh);
            if (have) {
                gfx2_line(lx, ly, sx, sy, 5.0f, RGBA(C_MODEL, 0.12f));
                gfx2_line(lx, ly, sx, sy, 1.9f, RGBA(C_MODEL, 1.0f));
            }
            lx = sx; ly = sy; have = 1;
        }
    }
    gfx2_noscissor();
    gfx2_line(px, py2, px, py2 + bh, 1.0f, RGBA(C_EDGE, 0.85f));
    gfx2_line(px, py2 + bh, px + pw, py2 + bh, 1.0f, RGBA(C_EDGE, 0.85f));
    gfx2_round_border(px, py2, pw, bh, 0.0f, 1.0f, RGBA(C_BORDER, 1.0f));

    int ls2 = (bh < 34.0f) ? 2 : 1;
    float sv0 = ceilf(slo / sstep) * sstep;
    for (float v = sv0, k = 1; v < shi - sstep * 0.01f; v += sstep, k++) {
        if (ls2 > 1 && ((int)k % ls2) != 0) continue;
        float gy = ui_mapy(v, slo, shi, py2, bh);
        swprintf(tb, 32, sstep >= 1.0f ? L"%.0f" : L"%.1f", (double)v);
        tb[31] = 0;
        float tw = gfx_text_w(tb, SZ_SMALL);
        gfx_text(px - 5.0f - tw, ttop(gy, SZ_SMALL), tb, SZ_SMALL, RGBA(C_TEXT2, 1.0f));
    }

    /* X 轴: 子载波索引 (0 / 中 / n-1) */
    wchar_t xb[32];
    float xl[3];
    int xi[3];
    xi[0] = 0; xi[1] = n / 2; xi[2] = n - 1;
    for (int j = 0; j < 3; j++) {
        swprintf(xb, 32, L"%d", xi[j]);
        xb[31] = 0;
        float tw = gfx_text_w(xb, SZ_SMALL);
        float gx = ofdm_fx(xi[j], n, px, pw);
        xl[j] = gx - tw * 0.5f;
        if (j == 0) xl[j] = px;
        if (j == 2) xl[j] = px + pw - tw;
        if (j == 1 && (xl[0] + gfx_text_w(L"0", SZ_SMALL) + 6.0f > xl[1] ||
                       xl[1] + tw + 6.0f > xl[2])) continue;
        gfx_text(xl[j], py2 + bh + 3.0f, xb, SZ_SMALL, RGBA(C_TEXT2, 1.0f));
        gfx2_line(gx, py2 + bh, gx, py2 + bh + 2.5f, 1.0f, RGBA(C_EDGE, 0.8f));
    }

    /* 右上角: 子载波数 */
    swprintf(xb, 32, L"%d 子载波", n);
    xb[31] = 0;
    float tw = gfx_text_w(xb, SZ_SMALL);
    if (tw < pw - 12.0f)
        gfx_text(px + pw - tw - 6.0f, y + 1.0f, xb, SZ_SMALL, RGBA(C_TEXT2, 0.85f));
}

/* ---------------- SINR 排序 + CDF ---------------- */
int ui_sorted_finite(const float *v, int n, float *out, int cap) {
    if (!v || !out || n <= 0 || cap <= 0) return 0;
    int k = 0;
    for (int i = 0; i < n && k < cap; i++)
        if (ui_finite(v[i])) out[k++] = v[i];
    /* 插入排序: 点数通常为 1e3~1e4 量级且近乎随机, 用 shell 排序避免 O(n^2) */
    for (int gap = k / 2; gap > 0; gap /= 2) {
        for (int i = gap; i < k; i++) {
            float t = out[i];
            int j = i;
            while (j >= gap && out[j - gap] > t) { out[j] = out[j - gap]; j -= gap; }
            out[j] = t;
        }
    }
    return k;
}

/* CDF 横轴: 数据范围 + 门限, 外扩后对齐到整齐刻度 */
static void cdf_range(const float *s, int n, float th, float *lo, float *hi, float *step) {
    float a = th, b = th;
    if (s && n > 0) {
        a = s[0] < th ? s[0] : th;
        b = s[n - 1] > th ? s[n - 1] : th;
    }
    if (!(b > a)) { a -= 5.0f; b += 5.0f; }
    float pad = (b - a) * 0.06f;
    if (pad < 1.0f) pad = 1.0f;
    a -= pad; b += pad;
    float st = ui_nice_step(b - a, 6);
    a = floorf(a / st) * st;
    b = ceilf(b / st) * st;
    *lo = a; *hi = b; *step = st;
}

void ui_cdf(Ui *u, float x, float y, float w, float h,
            const float *sorted, int n, float thresh_db) {
    if (!u || w < 100.0f || h < 80.0f) return;
    if (in_rect(u, x, y, w, h)) u->wm_cur = 1;

    /* 边距: 左 42 (百分位) 上 18 (标题行) 右 14 下 24 (dB 刻度) */
    float px = x + 42.0f, py = y + 18.0f;
    float pw = w - 56.0f, ph = h - 42.0f;
    if (pw < 24.0f || ph < 24.0f) return;
    gfx2_rect(px, py, pw, ph, RGBA(C_SUNK, 0.88f));

    float lo, hi, xstep;
    cdf_range(sorted, n, thresh_db, &lo, &hi, &xstep);

    gfx2_scissor((int)px, (int)py, (int)(pw + 1.0f), (int)(ph + 1.0f));
    /* 横向网格 (20% 一档) */
    for (int k = 0; k <= 5; k++) {
        float gy = ui_mapy((float)k * 20.0f, 0.0f, 100.0f, py, ph);
        gfx2_line(px, gy, px + pw, gy, 1.0f, RGBA(C_GRID, k == 5 ? 0.7f : 0.45f));
    }
    for (float d = lo; d <= hi + xstep * 0.01f; d += xstep) {
        float gx = ui_mapx(d - lo, hi - lo, px, pw);
        if (gx < px + 0.5f || gx > px + pw + 0.5f) continue;
        gfx2_line(gx, py, gx, py + ph, 1.0f, RGBA(C_GRID, 0.40f));
    }

    int cov_n = 0;
    if (sorted && n > 0) {
        /* 阶梯 CDF: 每个样本点跳变 1/n */
        float lx = 0.0f, ly = 0.0f;
        int have = 0;
        int prev = 0;
        for (int i = 0; i < n; i++) {
            float gx = ui_mapx(sorted[i] - lo, hi - lo, px, pw);
            float gy = ui_mapy(100.0f * (float)(i + 1) / (float)n, 0.0f, 100.0f, py, ph);
            if (!have) { lx = px; ly = ui_mapy(0.0f, 0.0f, 100.0f, py, ph); have = 1; }
            gfx2_line(lx, ly, gx, ly, 4.0f, RGBA(C_ACC, 0.10f));   /* 水平段 */
            gfx2_line(lx, ly, gx, ly, 1.7f, RGBA(C_ACC, 1.0f));
            gfx2_line(gx, ly, gx, gy, 4.0f, RGBA(C_ACC, 0.10f));   /* 竖直段 */
            gfx2_line(gx, ly, gx, gy, 1.7f, RGBA(C_ACC, 1.0f));
            lx = gx; ly = gy;
            if (sorted[i] >= thresh_db) cov_n = n - prev;
            prev = i + 1;
        }
        /* 尾部延伸到右边沿 */
        if (have && lx < px + pw)
            gfx2_line(lx, ly, px + pw, ly, 1.7f, RGBA(C_ACC, 1.0f));
    }
    gfx2_noscissor();

    /* 门限竖线 */
    if (thresh_db > lo && thresh_db < hi) {
        float gx = ui_mapx(thresh_db - lo, hi - lo, px, pw);
        gfx2_scissor((int)px, (int)py, (int)(pw + 1.0f), (int)(ph + 1.0f));
        dash_line(gx, py, gx, py + ph, 5.0f, 4.0f, 1.5f, C_ORANGE, 0.9f);
        gfx2_noscissor();
        wchar_t tb[32];
        swprintf(tb, 32, L"%.0f", (double)thresh_db); tb[31] = 0;
        float tw = gfx_text_w(tb, SZ_SMALL);
        float tx = gx - tw * 0.5f;
        if (tx < px) tx = px;
        if (tx + tw > px + pw) tx = px + pw - tw;
        gfx_text(tx, py + ph + 4.0f, tb, SZ_SMALL, RGBA(C_ORANGE, 1.0f));
    }

    /* 坐标轴 */
    gfx2_line(px, py, px, py + ph, 1.0f, RGBA(C_EDGE, 0.9f));
    gfx2_line(px, py + ph, px + pw, py + ph, 1.0f, RGBA(C_EDGE, 0.9f));
    gfx2_round_border(px, py, pw, ph, 0.0f, 1.0f, RGBA(C_BORDER, 1.0f));

    /* Y 刻度 */
    wchar_t tb[32];
    for (int k = 0; k <= 5; k++) {
        float v = (float)k * 20.0f;
        float gy = ui_mapy(v, 0.0f, 100.0f, py, ph);
        swprintf(tb, 32, L"%.0f", (double)v); tb[31] = 0;
        float tw = gfx_text_w(tb, SZ_SMALL);
        gfx_text(px - 6.0f - tw, ttop(gy, SZ_SMALL), tb, SZ_SMALL, RGBA(C_TEXT2, 1.0f));
        gfx2_line(px - 3.0f, gy, px, gy, 1.0f, RGBA(C_EDGE, 0.8f));
    }
    /* X 刻度 */
    float lastx = -1e30f;
    for (float d = lo; d <= hi + xstep * 0.01f; d += xstep) {
        float gx = ui_mapx(d - lo, hi - lo, px, pw);
        if (gx < px - 0.5f) continue;
        if (gx > px + pw + 0.5f) break;
        swprintf(tb, 32, xstep >= 1.0f ? L"%.0f" : L"%.1f", (double)d); tb[31] = 0;
        float tw = gfx_text_w(tb, SZ_SMALL);
        float tx = gx - tw * 0.5f;
        if (tx < lastx + 5.0f) continue;
        if (tx + tw > px + pw + 8.0f) tx = px + pw + 8.0f - tw;
        gfx_text(tx, py + ph + 4.0f, tb, SZ_SMALL, RGBA(C_TEXT2, 1.0f));
        lastx = tx + tw;
    }
    gfx_text(x + 3.0f, y + 3.0f, L"CDF %", SZ_SMALL, RGBA(C_TEXT2, 0.9f));

    /* 右上角: 样本数与覆盖率 */
    if (sorted && n > 0) {
        float cov = 100.0f * (float)cov_n / (float)n;
        swprintf(tb, 32, L"%d 点 · 覆盖 %.1f%%", n, (double)cov); tb[31] = 0;
        float tw = gfx_text_w(tb, SZ_SMALL);
        if (tw < pw + 20.0f)
            gfx_text(px + pw - tw - 4.0f, y + 3.0f, tb, SZ_SMALL, RGBA(C_TEXT2, 0.9f));
    } else {
        ber_placeholder(px, pw, py, ph, L"按「计算 SINR」生成覆盖率分布");
    }
}

/* ================= NR 接收机各环节图表 ================= */

/* 通用: 画一个带边框的"下沉"绘图区, 返回可用绘图矩形 */
static int plot_box(Ui *u, float x, float y, float w, float h,
                    float lpad, float tpad, float rpad, float bpad,
                    float *px, float *py, float *pw, float *ph) {
    if (!u || w < 60.0f || h < 46.0f) return 0;
    if (in_rect(u, x, y, w, h)) u->wm_cur = 1;
    *px = x + lpad;
    *py = y + tpad;
    *pw = w - lpad - rpad;
    *ph = h - tpad - bpad;
    if (*pw < 16.0f || *ph < 16.0f) return 0;
    gfx2_rect(*px, *py, *pw, *ph, RGBA(C_SUNK, 0.88f));
    return 1;
}

static void plot_frame(float px, float py, float pw, float ph) {
    gfx2_line(px, py, px, py + ph, 1.0f, RGBA(C_EDGE, 0.85f));
    gfx2_line(px, py + ph, px + pw, py + ph, 1.0f, RGBA(C_EDGE, 0.85f));
    gfx2_round_border(px, py, pw, ph, 0.0f, 1.0f, RGBA(C_BORDER, 1.0f));
}

/* 资源栅格: 横轴 OFDM 符号, 纵轴子载波 */
void ui_gridmap(Ui *u, float x, float y, float w, float h,
                const unsigned char *grid, int nsc, int nsym) {
    float px, py, pw, ph;
    if (!plot_box(u, x, y, w, h, 44.0f, 20.0f, 12.0f, 22.0f, &px, &py, &pw, &ph)) return;
    gfx_text(x + 2.0f, y + 1.0f, L"资源栅格", SZ_SMALL, RGBA(C_TEXT2, 0.95f));
    if (!grid || nsc <= 0 || nsym <= 0) {
        ber_placeholder(px, pw, py, ph, L"无资源栅格");
        return;
    }

    float cw = pw / (float)nsym;
    float chh = ph / (float)nsc;
    /* 单元太小时按行块合并, 保证单帧顶点数可控 */
    int rowblk = 1;
    while (chh * (float)rowblk < 1.6f && rowblk * 2 <= nsc) rowblk *= 2;

    gfx2_scissor((int)px, (int)py, (int)(pw + 1.0f), (int)(ph + 1.0f));
    for (int sc = 0; sc < nsc; sc += rowblk) {
        float gy = py + ph - (float)(sc + rowblk) * chh;
        for (int s = 0; s < nsym; s++) {
            /* 块内取值: 数据优先, 其次 DM-RS */
            int kind = 0;
            for (int k = 0; k < rowblk && sc + k < nsc; k++) {
                int v = grid[(size_t)(sc + k) * (size_t)nsym + s];
                if (v == 2) { kind = 2; break; }
                if (v == 1) kind = 1;
            }
            float gx = px + (float)s * cw;
            if (kind == 2)      gfx2_rect(gx, gy, cw - 0.6f, chh * (float)rowblk - 0.6f,
                                          RGBA(C_ACC, 0.42f));
            else if (kind == 1) gfx2_rect(gx, gy, cw - 0.6f, chh * (float)rowblk - 0.6f,
                                          RGBA(C_ORANGE, 0.75f));
        }
    }
    gfx2_noscissor();
    plot_frame(px, py, pw, ph);

    /* 轴标签: 符号索引 / 子载波索引 */
    wchar_t tb[32];
    static const float atm[3] = { 0.0f, 0.5f, 1.0f };
    int sv[3] = { 0, nsym / 2, nsym > 0 ? nsym - 1 : 0 };
    for (int j = 0; j < 3; j++) {
        swprintf(tb, 32, L"%d", sv[j]); tb[31] = 0;
        float tw = gfx_text_w(tb, SZ_SMALL);
        float gx = px + atm[j] * pw;
        if (j == 0) gx = px;
        if (j == 2) gx = px + pw - tw;
        gfx_text(gx, py + ph + 3.0f, tb, SZ_SMALL, RGBA(C_TEXT2, 0.95f));
    }
    for (int j = 0; j < 3; j++) {
        int svv = (int)((1.0f - atm[j]) * (float)(nsc - 1));
        swprintf(tb, 32, L"%d", svv); tb[31] = 0;
        float tw = gfx_text_w(tb, SZ_SMALL);
        float gy = py + atm[j] * ph;
        gfx_text(px - 5.0f - tw, ttop(gy, SZ_SMALL), tb, SZ_SMALL, RGBA(C_TEXT2, 0.95f));
    }

    /* 图例 */
    float lx = px + pw - 96.0f;
    if (lx > px + 4.0f) {
        gfx2_rect(lx, y + 1.0f, 7.0f, 7.0f, RGBA(C_ACC, 0.6f));
        gfx_text(lx + 10.0f, y - 2.0f, L"数据", SZ_SMALL, RGBA(C_TEXT2, 1.0f));
        gfx2_rect(lx + 42.0f, y + 1.0f, 7.0f, 7.0f, RGBA(C_ORANGE, 0.9f));
        gfx_text(lx + 52.0f, y - 2.0f, L"DM-RS", SZ_SMALL, RGBA(C_TEXT2, 1.0f));
    }
    gfx_text(x + 2.0f, py + ph + 3.0f, L"符号", SZ_SMALL, RGBA(C_TEXT2, 0.75f));
}

/* 信道估计: 真值 vs DM-RS 估计 + 插值 */
void ui_hest(Ui *u, float x, float y, float w, float h,
             const float *h_true, const float *h_est, int n_sc,
             const int *dm_sc, const float *dm_ls, int n_dmrs) {
    float px, py, pw, ph;
    if (!plot_box(u, x, y, w, h, 44.0f, 20.0f, 12.0f, 20.0f, &px, &py, &pw, &ph)) return;
    gfx_text(x + 2.0f, y + 1.0f, L"|H(f)| 真值 / 估计", SZ_SMALL, RGBA(C_TEXT2, 0.95f));
    if (!h_true || !h_est || n_sc <= 0) {
        ber_placeholder(px, pw, py, ph, L"无信道估计");
        return;
    }
    float vmax = 1e-6f;
    for (int i = 0; i < n_sc; i++) {
        if (ui_finite(h_true[i]) && h_true[i] > vmax) vmax = h_true[i];
        if (ui_finite(h_est[i]) && h_est[i] > vmax) vmax = h_est[i];
    }
    float hi = vmax * 1.12f;
    float ystep = ui_nice_step(hi, 3);

    gfx2_scissor((int)px, (int)py, (int)(pw + 1.0f), (int)(ph + 1.0f));
    for (float v = ystep; v < hi - ystep * 0.01f; v += ystep) {
        float gy = ui_mapy(v, 0.0f, hi, py, ph);
        gfx2_line(px, gy, px + pw, gy, 1.0f, RGBA(C_GRID, 0.5f));
    }
    /* 真值: 细灰线 */
    for (int i = 0; i + 1 < n_sc; i++) {
        if (!ui_finite(h_true[i]) || !ui_finite(h_true[i + 1])) continue;
        gfx2_line(ofdm_fx(i, n_sc, px, pw), ui_mapy(h_true[i], 0.0f, hi, py, ph),
                  ofdm_fx(i + 1, n_sc, px, pw), ui_mapy(h_true[i + 1], 0.0f, hi, py, ph),
                  1.2f, RGBA(C_TEXT2, 0.55f));
    }
    /* 估计: 亮线 + 抽样点 */
    float lx = 0.0f, ly = 0.0f;
    int have = 0;
    for (int i = 0; i < n_sc; i++) {
        if (!ui_finite(h_est[i])) { have = 0; continue; }
        float sx = ofdm_fx(i, n_sc, px, pw);
        float sy = ui_mapy(h_est[i], 0.0f, hi, py, ph);
        if (have) {
            gfx2_line(lx, ly, sx, sy, 4.5f, RGBA(C_ACC, 0.13f));
            gfx2_line(lx, ly, sx, sy, 1.8f, RGBA(C_ACC, 1.0f));
        }
        lx = sx; ly = sy; have = 1;
    }
    if (dm_sc && dm_ls) {
        for (int i = 0; i < n_dmrs; i++) {
            if (!ui_finite(dm_ls[i]) || dm_sc[i] < 0 || dm_sc[i] >= n_sc) continue;
            float sx = ofdm_fx(dm_sc[i], n_sc, px, pw);
            float sy = ui_mapy(dm_ls[i], 0.0f, hi, py, ph);
            gfx2_rect(sx - 1.6f, sy - 1.6f, 3.2f, 3.2f, RGBA(C_ORANGE, 1.0f));
        }
    }
    gfx2_noscissor();
    plot_frame(px, py, pw, ph);

    wchar_t tb[32];
    for (float v = ystep; v < hi - ystep * 0.01f; v += ystep) {
        float gy = ui_mapy(v, 0.0f, hi, py, ph);
        swprintf(tb, 32, ystep >= 1.0f ? L"%.0f" : (ystep >= 0.1f ? L"%.1f" : L"%.2f"),
                 (double)v); tb[31] = 0;
        float tw = gfx_text_w(tb, SZ_SMALL);
        gfx_text(px - 5.0f - tw, ttop(gy, SZ_SMALL), tb, SZ_SMALL, RGBA(C_TEXT2, 1.0f));
    }
    int xi[3] = { 0, n_sc / 2, n_sc - 1 };
    for (int j = 0; j < 3; j++) {
        swprintf(tb, 32, L"%d", xi[j]); tb[31] = 0;
        float tw = gfx_text_w(tb, SZ_SMALL);
        float gx = ofdm_fx(xi[j], n_sc, px, pw) - tw * 0.5f;
        if (j == 0) gx = px;
        if (j == 2) gx = px + pw - tw;
        gfx_text(gx, py + ph + 3.0f, tb, SZ_SMALL, RGBA(C_TEXT2, 1.0f));
    }
    /* 图例 */
    float p2 = px + pw - 150.0f;
    if (p2 > px + 4.0f) {
        legend_item(&p2, y + 5.0f, px + pw, 1, C_TEXT2, L"真值");
        legend_item(&p2, y + 5.0f, px + pw, 1, C_ACC, L"估计");
        legend_item(&p2, y + 5.0f, px + pw, 0, C_ORANGE, L"LS");
    }
}

/* 均衡后星座 */
void ui_scatter(Ui *u, float x, float y, float w, float h,
                const float *I, const float *Q, const unsigned char *err, int n) {
    float px, py, pw, ph;
    if (!plot_box(u, x, y, w, h, 20.0f, 20.0f, 20.0f, 18.0f, &px, &py, &pw, &ph)) return;
    gfx_text(x + 2.0f, y + 1.0f, L"星座图 (均衡后)", SZ_SMALL, RGBA(C_TEXT2, 0.95f));
    if (!I || !Q || n <= 0) {
        ber_placeholder(px, pw, py, ph, L"无星座数据");
        return;
    }
    /* 取值域: 截断极端离群点, 避免个别点压扁整个星座 */
    float amax = 1e-3f;
    int cnt = 0;
    for (int i = 0; i < n; i++) {
        if (!ui_finite(I[i]) || !ui_finite(Q[i])) continue;
        float a = fabsf(I[i]); if (a > amax) amax = a;
        float b = fabsf(Q[i]); if (b > amax) amax = b;
        cnt++;
    }
    if (!cnt) { ber_placeholder(px, pw, py, ph, L"星座数据无效"); return; }
    if (amax > 6.0f) amax = 6.0f;
    float span = amax * 1.15f;

    gfx2_scissor((int)px, (int)py, (int)(pw + 1.0f), (int)(ph + 1.0f));
    float cxp = px + pw * 0.5f, cyp = py + ph * 0.5f;
    float rad = (pw < ph ? pw : ph) * 0.5f - 4.0f;
    if (rad < 6.0f) rad = 6.0f;
    for (int k = -1; k <= 1; k++) {
        float gx = cxp + (float)k * rad * 0.5f;
        float gy = cyp + (float)k * rad * 0.5f;
        gfx2_line(gx, cyp - rad, gx, cyp + rad, 1.0f, RGBA(C_GRID, 0.45f));
        gfx2_line(cxp - rad, gy, cxp + rad, gy, 1.0f, RGBA(C_GRID, 0.45f));
    }
    gfx2_line(cxp - rad, cyp, cxp + rad, cyp, 1.0f, RGBA(C_EDGE, 0.9f));
    gfx2_line(cxp, cyp - rad, cxp, cyp + rad, 1.0f, RGBA(C_EDGE, 0.9f));

    float dsz = (n > 3000) ? 2.0f : 3.0f;
    int nerr = 0;
    for (int i = 0; i < n; i++) {
        if (!ui_finite(I[i]) || !ui_finite(Q[i])) continue;
        int bad = (err && err[i]) ? 1 : 0;
        if (bad) nerr++;
        float sx = cxp + (I[i] / span) * rad;
        float sy = cyp - (Q[i] / span) * rad;
        if (sx < px || sx > px + pw || sy < py || sy > py + ph) continue;
        if (bad) gfx2_rect(sx - 2.0f, sy - 2.0f, 4.0f, 4.0f, RGBA(C_RED, 0.95f));
        else     gfx2_rect(sx - dsz * 0.5f, sy - dsz * 0.5f, dsz, dsz, RGBA(C_ACC, 0.40f));
    }
    gfx2_noscissor();
    plot_frame(px, py, pw, ph);

    gfx_text(px + 2.0f, py + ph + 2.0f, L"I", SZ_SMALL, RGBA(C_TEXT2, 0.85f));
    wchar_t tb[48];
    swprintf(tb, 48, L"%d 点 · 误 %d", n, nerr); tb[47] = 0;
    float tw = gfx_text_w(tb, SZ_SMALL);
    gfx_text(px + pw - tw - 2.0f, y + 1.0f, tb, SZ_SMALL, RGBA(C_TEXT2, 0.95f));
}

/* LLR 直方图 */
void ui_llrhist(Ui *u, float x, float y, float w, float h,
                const float *hist_x, const int *hist_y, int nbins) {
    float px, py, pw, ph;
    if (!plot_box(u, x, y, w, h, 34.0f, 20.0f, 12.0f, 18.0f, &px, &py, &pw, &ph)) return;
    gfx_text(x + 2.0f, y + 1.0f, L"LLR 分布", SZ_SMALL, RGBA(C_TEXT2, 0.95f));
    if (!hist_x || !hist_y || nbins <= 0) {
        ber_placeholder(px, pw, py, ph, L"无 LLR");
        return;
    }
    int ymax = 0;
    for (int i = 0; i < nbins; i++) if (hist_y[i] > ymax) ymax = hist_y[i];
    if (ymax <= 0) { ber_placeholder(px, pw, py, ph, L"无 LLR"); return; }
    float xlo = hist_x[0], xhi = hist_x[nbins - 1];
    if (!(xhi > xlo)) { xlo -= 1.0f; xhi += 1.0f; }

    gfx2_scissor((int)px, (int)py, (int)(pw + 1.0f), (int)(ph + 1.0f));
    float bw = pw / (float)nbins;
    for (int i = 0; i < nbins; i++) {
        float gx = px + (float)i * bw;
        float bh2 = (float)hist_y[i] / (float)ymax * ph;
        Col c = (hist_x[i] < 0.0f) ? C_ORANGE : C_ACC;
        gfx2_rect(gx, py + ph - bh2, bw - 0.6f, bh2, RGBA(c, 0.62f));
    }
    if (xlo < 0.0f && xhi > 0.0f) {
        float g0 = px + (0.0f - xlo) / (xhi - xlo) * pw;
        dash_line(g0, py, g0, py + ph, 5.0f, 4.0f, 1.2f, C_TEXT2, 0.7f);
    }
    gfx2_noscissor();
    plot_frame(px, py, pw, ph);

    wchar_t tb[32];
    for (int j = 0; j <= 2; j++) {
        float v = xlo + (xhi - xlo) * (float)j * 0.5f;
        swprintf(tb, 32, L"%.0f", (double)v); tb[31] = 0;
        float tw = gfx_text_w(tb, SZ_SMALL);
        float gx = px + (float)j * 0.5f * pw - tw * 0.5f;
        if (gx < px) gx = px;
        if (gx + tw > px + pw) gx = px + pw - tw;
        gfx_text(gx, py + ph + 2.0f, tb, SZ_SMALL, RGBA(C_TEXT2, 0.95f));
    }
    swprintf(tb, 32, L"n=%d", ymax); tb[31] = 0;
    float tw = gfx_text_w(tb, SZ_SMALL);
    gfx_text(px + pw - tw, py + 1.0f, tb, SZ_SMALL, RGBA(C_TEXT2, 0.8f));
}

/* 译码收敛: 每轮伴随式重量 */
void ui_conv(Ui *u, float x, float y, float w, float h,
             const int *wts, int n, int ok) {
    float px, py, pw, ph;
    if (!plot_box(u, x, y, w, h, 34.0f, 20.0f, 12.0f, 18.0f, &px, &py, &pw, &ph)) return;
    gfx_text(x + 2.0f, y + 1.0f, L"译码收敛 (伴随式重量)", SZ_SMALL, RGBA(C_TEXT2, 0.95f));
    if (!wts || n <= 0) {
        ber_placeholder(px, pw, py, ph, L"无译码统计");
        return;
    }
    int ymax = 1;
    for (int i = 0; i < n; i++) if (wts[i] > ymax) ymax = wts[i];
    Col cc = ok ? C_MODEL : C_ORANGE;
    gfx2_scissor((int)px, (int)py, (int)(pw + 1.0f), (int)(ph + 1.0f));
    for (int i = 0; i <= 4; i++) {
        float gy = py + ph * (float)i * 0.25f;
        gfx2_line(px, gy, px + pw, gy, 1.0f, RGBA(C_GRID, 0.45f));
    }
    float lx = 0.0f, ly = 0.0f;
    for (int i = 0; i < n; i++) {
        float sx = (n == 1) ? px + pw * 0.5f : px + pw * (float)i / (float)(n - 1);
        float sy = py + ph - ph * (float)wts[i] / (float)ymax;
        if (i) gfx2_line(lx, ly, sx, sy, 1.8f, RGBA(cc, 1.0f));
        gfx2_rect(sx - 1.4f, sy - 1.4f, 2.8f, 2.8f, RGBA(cc, 1.0f));
        lx = sx; ly = sy;
    }
    gfx2_noscissor();
    plot_frame(px, py, pw, ph);

    wchar_t tb[48];
    swprintf(tb, 48, L"%d 轮 · %s", n, ok ? L"收敛" : L"未收敛"); tb[47] = 0;
    float tw = gfx_text_w(tb, SZ_SMALL);
    gfx_text(px + pw - tw - 2.0f, y + 1.0f, tb, SZ_SMALL, RGBA(cc, 1.0f));
    swprintf(tb, 48, L"%d", ymax); tb[47] = 0;
    tw = gfx_text_w(tb, SZ_SMALL);
    gfx_text(px - 5.0f - tw, ttop(py, SZ_SMALL), tb, SZ_SMALL, RGBA(C_TEXT2, 1.0f));
    gfx_text(px + 2.0f, py + ph + 2.0f, L"迭代", SZ_SMALL, RGBA(C_TEXT2, 0.8f));
}

/* 接收频谱 */
void ui_spectrum(Ui *u, float x, float y, float w, float h,
                 const float *spec_db, const float *h_mag, int n) {
    float px, py, pw, ph;
    if (!plot_box(u, x, y, w, h, 40.0f, 20.0f, 12.0f, 18.0f, &px, &py, &pw, &ph)) return;
    gfx_text(x + 2.0f, y + 1.0f, L"接收频谱 (dB)", SZ_SMALL, RGBA(C_TEXT2, 0.95f));
    if (!spec_db || n <= 0) {
        ber_placeholder(px, pw, py, ph, L"无频谱数据");
        return;
    }
    float lo = 1e30f, hi = -1e30f;
    for (int i = 0; i < n; i++) {
        if (!ui_finite(spec_db[i])) continue;
        if (spec_db[i] < lo) lo = spec_db[i];
        if (spec_db[i] > hi) hi = spec_db[i];
    }
    if (lo > hi) { ber_placeholder(px, pw, py, ph, L"频谱数据无效"); return; }
    if (hi - lo < 3.0f) { lo -= 1.5f; hi += 1.5f; }
    float pad = (hi - lo) * 0.1f;
    lo -= pad; hi += pad;
    float step = ui_nice_step(hi - lo, 3);

    gfx2_scissor((int)px, (int)py, (int)(pw + 1.0f), (int)(ph + 1.0f));
    for (float v = ceilf(lo / step) * step; v < hi - step * 0.01f; v += step) {
        float gy = ui_mapy(v, lo, hi, py, ph);
        gfx2_line(px, gy, px + pw, gy, 1.0f, RGBA(C_GRID, 0.45f));
    }
    for (int i = 0; i + 1 < n; i++) {
        if (!ui_finite(spec_db[i]) || !ui_finite(spec_db[i + 1])) continue;
        gfx2_line(ofdm_fx(i, n, px, pw), ui_mapy(spec_db[i], lo, hi, py, ph),
                  ofdm_fx(i + 1, n, px, pw), ui_mapy(spec_db[i + 1], lo, hi, py, ph),
                  1.7f, RGBA(C_ACC, 1.0f));
    }
    /* |H| 幅度以 10log10 叠加, 归一到同一纵轴便于对照 */
    if (h_mag) {
        float hm = 1e-6f;
        for (int i = 0; i < n; i++) if (ui_finite(h_mag[i]) && h_mag[i] > hm) hm = h_mag[i];
        for (int i = 0; i + 1 < n; i++) {
            if (!ui_finite(h_mag[i]) || !ui_finite(h_mag[i + 1])) continue;
            float a = 20.0f * log10f(h_mag[i] / hm + 1e-6f);
            float b = 20.0f * log10f(h_mag[i + 1] / hm + 1e-6f);
            float y0 = lo + (a + 24.0f) / 24.0f * (hi - lo) * 0.6f;
            float y1 = lo + (b + 24.0f) / 24.0f * (hi - lo) * 0.6f;
            if (y0 < lo) y0 = lo;
            if (y1 < lo) y1 = lo;
            gfx2_line(ofdm_fx(i, n, px, pw), ui_mapy(y0, lo, hi, py, ph),
                      ofdm_fx(i + 1, n, px, pw), ui_mapy(y1, lo, hi, py, ph),
                      1.2f, RGBA(C_ORANGE, 0.65f));
        }
    }
    gfx2_noscissor();
    plot_frame(px, py, pw, ph);

    wchar_t tb[32];
    for (float v = ceilf(lo / step) * step; v < hi - step * 0.01f; v += step) {
        float gy = ui_mapy(v, lo, hi, py, ph);
        swprintf(tb, 32, step >= 1.0f ? L"%.0f" : L"%.1f", (double)v); tb[31] = 0;
        float tw = gfx_text_w(tb, SZ_SMALL);
        gfx_text(px - 5.0f - tw, ttop(gy, SZ_SMALL), tb, SZ_SMALL, RGBA(C_TEXT2, 1.0f));
    }
    int xi[3] = { 0, n / 2, n - 1 };
    for (int j = 0; j < 3; j++) {
        swprintf(tb, 32, L"%d", xi[j]); tb[31] = 0;
        float tw = gfx_text_w(tb, SZ_SMALL);
        float gx = ofdm_fx(xi[j], n, px, pw) - tw * 0.5f;
        if (j == 0) gx = px;
        if (j == 2) gx = px + pw - tw;
        gfx_text(gx, py + ph + 2.0f, tb, SZ_SMALL, RGBA(C_TEXT2, 1.0f));
    }
}
