#include <windows.h>
#include <commdlg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "engine.h"
#include "map.h"

#define WM_APP_DONE (WM_APP + 1)

enum {
    IDC_SCENE = 1001, IDC_SEED, IDC_DENS, IDC_MAPSIZE, IDC_FREQ, IDC_PWR,
    IDC_RAYS, IDC_REF, IDC_TRANS, IDC_POL, IDC_SUM, IDC_SPREAD, IDC_RXMODE,
    IDC_RES, IDC_CAP, IDC_SHOWRAY, IDC_SHOWHEAT,
    IDC_BTN_GEN, IDC_BTN_RAND, IDC_BTN_RUN, IDC_BTN_STOP, IDC_BTN_CSV
};

#define NCTL 32
static HWND  g_ctl[NCTL];
static RECT  g_rel[NCTL];
static int   g_nctl;

static HWND g_hwnd;
static HFONT g_font, g_fontb, g_fonts;
static World g_world;
static Sim *g_sim;
static Sim *g_running;
static volatile LONG g_cancel, g_busy;
static RtConfig g_cfg;
static int g_rxmode, g_res, g_showray, g_showheat;
static V2 g_ra, g_rb;
static RECT g_rcmap, g_rcpanel, g_rcchart;
static int g_drag;      /* 0=无 1=Tx 2=路线 */
static wchar_t g_msg[256] = L"就绪";

/* ---------- 控件创建 ---------- */
static void reg(HWND h, int x, int y, int w, int hh) {
    g_ctl[g_nctl] = h;
    g_rel[g_nctl].left = x; g_rel[g_nctl].top = y;
    g_rel[g_nctl].right = x + w; g_rel[g_nctl].bottom = y + hh;
    g_nctl++;
}
static HWND mklabel(HWND p, const wchar_t *t, int x, int y, int w, int hh) {
    HWND h = CreateWindowW(L"STATIC", t, WS_CHILD | WS_VISIBLE | SS_LEFT,
                           x, y, w, hh, p, NULL, NULL, NULL);
    SendMessageW(h, WM_SETFONT, (WPARAM)g_font, TRUE);
    reg(h, x, y, w, hh);
    return h;
}
static HWND mkedit(HWND p, int id, const wchar_t *t, int x, int y, int w, int hh) {
    HWND h = CreateWindowW(L"EDIT", t, WS_CHILD | WS_VISIBLE | WS_BORDER | ES_AUTOHSCROLL,
                           x, y, w, hh, p, (HMENU)(INT_PTR)id, NULL, NULL);
    SendMessageW(h, WM_SETFONT, (WPARAM)g_font, TRUE);
    reg(h, x, y, w, hh);
    return h;
}
static HWND mkcombo(HWND p, int id, int x, int y, int w, int hh, const wchar_t **it, int n) {
    HWND h = CreateWindowW(L"COMBOBOX", NULL, WS_CHILD | WS_VISIBLE | CBS_DROPDOWNLIST | WS_VSCROLL,
                           x, y, w, hh + 200, p, (HMENU)(INT_PTR)id, NULL, NULL);
    SendMessageW(h, WM_SETFONT, (WPARAM)g_font, TRUE);
    for (int i = 0; i < n; i++) SendMessageW(h, CB_ADDSTRING, 0, (LPARAM)it[i]);
    SendMessageW(h, CB_SETCURSEL, 0, 0);
    reg(h, x, y, w, hh + 200);
    return h;
}
static HWND mkbtn(HWND p, int id, const wchar_t *t, int x, int y, int w, int hh) {
    HWND h = CreateWindowW(L"BUTTON", t, WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
                           x, y, w, hh, p, (HMENU)(INT_PTR)id, NULL, NULL);
    SendMessageW(h, WM_SETFONT, (WPARAM)g_fontb, TRUE);
    reg(h, x, y, w, hh);
    return h;
}
static HWND mkchk(HWND p, int id, const wchar_t *t, int x, int y, int w, int hh, int on) {
    HWND h = CreateWindowW(L"BUTTON", t, WS_CHILD | WS_VISIBLE | BS_AUTOCHECKBOX,
                           x, y, w, hh, p, (HMENU)(INT_PTR)id, NULL, NULL);
    SendMessageW(h, WM_SETFONT, (WPARAM)g_font, TRUE);
    SendMessageW(h, BM_SETCHECK, on ? BST_CHECKED : BST_UNCHECKED, 0);
    reg(h, x, y, w, hh);
    return h;
}

static wchar_t *gtxt(int id, wchar_t *buf, int n) {
    HWND h = GetDlgItem(g_hwnd, id);
    if (h) GetWindowTextW(h, buf, n); else buf[0] = 0;
    return buf;
}
static double gnum(int id, double def) {
    wchar_t b[64]; gtxt(id, b, 64);
    if (!b[0]) return def;
    double v = _wtof(b);
    return v;
}
static int gsel(int id) {
    return (int)SendMessageW(GetDlgItem(g_hwnd, id), CB_GETCURSEL, 0, 0);
}
static int gchk(int id) {
    return SendMessageW(GetDlgItem(g_hwnd, id), BM_GETCHECK, 0, 0) == BST_CHECKED;
}

/* ---------- 布局 ---------- */
static void layout(int cw, int ch) {
    int pw = 430;
    if (pw > cw / 2) pw = cw / 2;
    int status = 26;
    g_rcmap.left = 0; g_rcmap.top = 0;
    g_rcmap.right = cw - pw; g_rcmap.bottom = ch - status;
    g_rcpanel.left = cw - pw; g_rcpanel.top = 0;
    g_rcpanel.right = cw; g_rcpanel.bottom = ch - status;

    int ctlh = 470;
    g_rcchart.left = g_rcpanel.left + 8;
    g_rcchart.top = ctlh;
    g_rcchart.right = g_rcpanel.right - 8;
    g_rcchart.bottom = ch - status - 8;

    int ox = g_rcpanel.left + 10;
    for (int i = 0; i < g_nctl; i++) {
        MoveWindow(g_ctl[i], ox + g_rel[i].left, g_rel[i].top,
                   g_rel[i].right - g_rel[i].left, g_rel[i].bottom - g_rel[i].top, TRUE);
    }
}

static void create_controls(HWND hw) {
    int W = 410, c1 = 0, c2 = 205, lw = 88, ew = 100, rh = 24, gap = 30;
    int y = 8;
    const wchar_t *sc[] = { L"城市街区", L"随机建筑", L"室内户型" };
    const wchar_t *po[] = { L"垂直极化 (TE)", L"水平极化 (TM)" };
    const wchar_t *su[] = { L"功率叠加 (非相干)", L"相干叠加 (含相位)" };
    const wchar_t *sp[] = { L"3D 球面波 1/L²", L"2D 柱面波 1/L" };
    const wchar_t *rm[] = { L"路径采样 (曲线)", L"网格采样 (热图)" };

    mklabel(hw, L"场景", c1, y + 3, 40, 20);
    mkcombo(hw, IDC_SCENE, c1 + 42, y, 150, rh, sc, 3);
    mkbtn(hw, IDC_BTN_GEN, L"生成地图", c2, y, 95, rh);
    mkbtn(hw, IDC_BTN_RAND, L"随机种子", c2 + 100, y, 95, rh);
    y += gap;

    mklabel(hw, L"随机种子", c1, y + 3, lw, 20);
    mkedit(hw, IDC_SEED, L"20261130", c1 + lw, y, ew, rh);
    mklabel(hw, L"建筑密度", c2, y + 3, lw, 20);
    mkedit(hw, IDC_DENS, L"0.75", c2 + lw, y, ew, rh);
    y += gap;

    mklabel(hw, L"地图边长 m", c1, y + 3, lw, 20);
    mkedit(hw, IDC_MAPSIZE, L"200", c1 + lw, y, ew, rh);
    mklabel(hw, L"频率 GHz", c2, y + 3, lw, 20);
    mkedit(hw, IDC_FREQ, L"2.4", c2 + lw, y, ew, rh);
    y += gap;

    mklabel(hw, L"功率 dBm", c1, y + 3, lw, 20);
    mkedit(hw, IDC_PWR, L"30", c1 + lw, y, ew, rh);
    mklabel(hw, L"射线数", c2, y + 3, lw, 20);
    mkedit(hw, IDC_RAYS, L"3000", c2 + lw, y, ew, rh);
    y += gap;

    mklabel(hw, L"最大反射", c1, y + 3, lw, 20);
    mkedit(hw, IDC_REF, L"3", c1 + lw, y, ew, rh);
    mklabel(hw, L"最大透射", c2, y + 3, lw, 20);
    mkedit(hw, IDC_TRANS, L"2", c2 + lw, y, ew, rh);
    y += gap;

    mklabel(hw, L"极化", c1, y + 3, 40, 20);
    mkcombo(hw, IDC_POL, c1 + 42, y, 150, rh, po, 2);
    mklabel(hw, L"叠加", c2, y + 3, 40, 20);
    mkcombo(hw, IDC_SUM, c2 + 42, y, 150, rh, su, 2);
    y += gap;

    mklabel(hw, L"扩展", c1, y + 3, 40, 20);
    mkcombo(hw, IDC_SPREAD, c1 + 42, y, 150, rh, sp, 2);
    mklabel(hw, L"接收", c2, y + 3, 40, 20);
    mkcombo(hw, IDC_RXMODE, c2 + 42, y, 150, rh, rm, 2);
    y += gap;

    mklabel(hw, L"网格分辨率", c1, y + 3, lw, 20);
    mkedit(hw, IDC_RES, L"110", c1 + lw, y, ew, rh);
    mklabel(hw, L"捕获系数", c2, y + 3, lw, 20);
    mkedit(hw, IDC_CAP, L"1.0", c2 + lw, y, ew, rh);
    y += gap;

    mkchk(hw, IDC_SHOWRAY, L"显示射线", c1, y, 120, 22, 1);
    mkchk(hw, IDC_SHOWHEAT, L"显示热图", c2, y, 120, 22, 1);
    y += 28;

    mkbtn(hw, IDC_BTN_RUN, L"▶ 运行仿真", c1, y, 190, 30);
    mkbtn(hw, IDC_BTN_STOP, L"■ 停止", c2, y, 95, 30);
    mkbtn(hw, IDC_BTN_CSV, L"导出 CSV", c2 + 100, y, 95, 30);
    y += 38;

    mklabel(hw, L"左键拖动 = 移动发射机    右键拖动 = 绘制接收路径", c1, y, W, 20);
    (void)W;
}

/* ---------- 参数 ---------- */
static void read_params(void) {
    g_cfg.freq_ghz = gnum(IDC_FREQ, 2.4);
    if (g_cfg.freq_ghz < 0.05) g_cfg.freq_ghz = 0.05;
    if (g_cfg.freq_ghz > 100.0) g_cfg.freq_ghz = 100.0;
    g_cfg.tx_dbm = gnum(IDC_PWR, 30.0);
    g_cfg.tx_gain = 0.0;
    g_cfg.rx_gain = 0.0;
    g_cfg.nrays = (int)gnum(IDC_RAYS, 3000);
    if (g_cfg.nrays < 64) g_cfg.nrays = 64;
    if (g_cfg.nrays > 40000) g_cfg.nrays = 40000;
    g_cfg.max_ref = (int)gnum(IDC_REF, 3);
    if (g_cfg.max_ref < 0) g_cfg.max_ref = 0;
    if (g_cfg.max_ref > 8) g_cfg.max_ref = 8;
    g_cfg.max_trans = (int)gnum(IDC_TRANS, 2);
    if (g_cfg.max_trans < 0) g_cfg.max_trans = 0;
    if (g_cfg.max_trans > 6) g_cfg.max_trans = 6;
    g_cfg.pol = gsel(IDC_POL);
    g_cfg.coherent = gsel(IDC_SUM) == 1;
    g_cfg.spread3d = gsel(IDC_SPREAD) == 0;
    g_cfg.capture = gnum(IDC_CAP, 1.0);
    if (g_cfg.capture < 0.2) g_cfg.capture = 0.2;
    if (g_cfg.capture > 4.0) g_cfg.capture = 4.0;
    g_cfg.thresh_db = -70.0;
    g_rxmode = gsel(IDC_RXMODE);
    g_res = (int)gnum(IDC_RES, 110);
    if (g_res < 16) g_res = 16;
    if (g_res > 200) g_res = 200;
    g_showray = gchk(IDC_SHOWRAY);
    g_showheat = gchk(IDC_SHOWHEAT);
}

static void regen_map(int newseed) {
    if (g_busy) return;
    double sz = gnum(IDC_MAPSIZE, 200.0);
    if (sz < 40) sz = 40;
    if (sz > 2000) sz = 2000;
    unsigned seed = (unsigned)gnum(IDC_SEED, 20261130);
    if (newseed) {
        seed = (unsigned)(GetTickCount64() ^ (rand() << 7));
        wchar_t b[32]; swprintf(b, 32, L"%u", seed);
        SetWindowTextW(GetDlgItem(g_hwnd, IDC_SEED), b);
    }
    double dens = gnum(IDC_DENS, 0.75);
    if (dens < 0.05) dens = 0.05;
    if (dens > 1.0) dens = 1.0;
    MapMode m = (MapMode)gsel(IDC_SCENE);
    world_generate(&g_world, m, seed, dens);
    g_cfg.tx = v2(sz * 0.15, sz * 0.5);
    g_ra = v2(sz * 0.10, sz * 0.5);
    g_rb = v2(sz * 0.92, sz * 0.5);
    if (g_sim) { sim_destroy(g_sim); g_sim = NULL; }
    swprintf(g_msg, 256, L"地图已生成: %d 面墙 / %d 栋建筑, 种子 %u", g_world.nwall, g_world.nbld, seed);
    InvalidateRect(g_hwnd, NULL, FALSE);
}

/* ---------- 仿真线程 ---------- */
static DWORD WINAPI worker(LPVOID p) {
    Sim *s = (Sim *)p;
    sim_run(s, &g_cancel);
    PostMessageW(g_hwnd, WM_APP_DONE, (WPARAM)s, 0);
    return 0;
}

static void start_sim(void) {
    if (g_busy) return;
    read_params();
    Sim *s = sim_create(&g_world, &g_cfg);
    if (g_rxmode == 0) sim_set_rx_route(s, g_ra, g_rb, 240);
    else sim_set_rx_grid(s, g_res);
    g_cancel = 0;
    g_busy = 1;
    g_running = s;
    wcscpy(g_msg, L"仿真运行中...");
    EnableWindow(GetDlgItem(g_hwnd, IDC_BTN_RUN), FALSE);
    EnableWindow(GetDlgItem(g_hwnd, IDC_BTN_GEN), FALSE);
    EnableWindow(GetDlgItem(g_hwnd, IDC_BTN_RAND), FALSE);
    SetTimer(g_hwnd, 1, 60, NULL);
    HANDLE th = CreateThread(NULL, 0, worker, s, 0, NULL);
    if (th) CloseHandle(th);
    else { g_busy = 0; g_running = NULL; sim_destroy(s); }
}

/* ---------- 坐标变换 ---------- */
static double g_sc, g_ox, g_oy;
static void map_fit(void) {
    double rw = g_rcmap.right - g_rcmap.left - 24;
    double rh = g_rcmap.bottom - g_rcmap.top - 24;
    double sx = rw / g_world.w, sy = rh / g_world.h;
    g_sc = sx < sy ? sx : sy;
    g_ox = g_rcmap.left + 12 + (rw - g_world.w * g_sc) * 0.5;
    g_oy = g_rcmap.top + 12 + (rh - g_world.h * g_sc) * 0.5;
}
static POINT w2s(V2 p) {
    POINT r;
    r.x = (LONG)(g_ox + p.x * g_sc);
    r.y = (LONG)(g_oy + p.y * g_sc);
    return r;
}
static V2 s2w(int x, int y) {
    return v2((x - g_ox) / g_sc, (y - g_oy) / g_sc);
}

static void txt(HDC dc, int x, int y, const wchar_t *s, COLORREF c) {
    SetTextColor(dc, c);
    TextOutW(dc, x, y, s, (int)wcslen(s));
}

/* ---------- 颜色 ---------- */
static COLORREF heat_color(double t) {
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    double r, g, b;
    if (t < 0.25)      { r = 0; g = t / 0.25; b = 1; }
    else if (t < 0.5)  { r = 0; g = 1; b = 1 - (t - 0.25) / 0.25; }
    else if (t < 0.75) { r = (t - 0.5) / 0.25; g = 1; b = 0; }
    else               { r = 1; g = 1 - (t - 0.75) / 0.25; b = 0; }
    return RGB((int)(r * 255), (int)(g * 255), (int)(b * 255));
}

/* ---------- 绘制地图 ---------- */
static void draw_map(HDC dc) {
    RECT rc = g_rcmap;
    HBRUSH bg = CreateSolidBrush(RGB(18, 20, 26));
    FillRect(dc, &rc, bg);
    DeleteObject(bg);
    map_fit();

    /* 网格 */
    HPEN gp = CreatePen(PS_SOLID, 1, RGB(32, 36, 44));
    HPEN op = (HPEN)SelectObject(dc, gp);
    double step = g_world.w > 400 ? 50 : 20;
    for (double v = 0; v <= g_world.w + 0.01; v += step) {
        POINT a = w2s(v2(v, 0)), b = w2s(v2(v, g_world.h));
        MoveToEx(dc, a.x, a.y, NULL); LineTo(dc, b.x, b.y);
    }
    for (double v = 0; v <= g_world.h + 0.01; v += step) {
        POINT a = w2s(v2(0, v)), b = w2s(v2(g_world.w, v));
        MoveToEx(dc, a.x, a.y, NULL); LineTo(dc, b.x, b.y);
    }
    SelectObject(dc, op); DeleteObject(gp);

    Sim *vs = g_busy ? g_running : g_sim;

    /* 热图 */
    if (g_showheat && vs && !g_busy && g_rxmode == 1) {
        RxSet *rx = sim_rx(vs);
        const RtStats *st = sim_stats(vs);
        int res = g_res;
        if (rx->n == res * res) {
            double lo = st->pl_min, hi = st->pl_max;
            if (hi - lo < 10) { hi = lo + 10; }
            BITMAPINFO bi;
            memset(&bi, 0, sizeof(bi));
            bi.bmiHeader.biSize = sizeof(bi.bmiHeader);
            bi.bmiHeader.biWidth = res;
            bi.bmiHeader.biHeight = -res;
            bi.bmiHeader.biPlanes = 1;
            bi.bmiHeader.biBitCount = 32;
            bi.bmiHeader.biCompression = BI_RGB;
            unsigned char *px = (unsigned char *)malloc((size_t)res * res * 4);
            for (int j = 0; j < res; j++) {
                for (int i = 0; i < res; i++) {
                    double pl = rx->pl[j * res + i];
                    COLORREF c;
                    if (!(pl == pl)) c = RGB(24, 24, 30);
                    else c = heat_color((pl - lo) / (hi - lo));
                    int o = (j * res + i) * 4;
                    px[o] = GetBValue(c); px[o + 1] = GetGValue(c); px[o + 2] = GetRValue(c); px[o + 3] = 255;
                }
            }
            POINT tl = w2s(v2(0, 0)), br = w2s(v2(g_world.w, g_world.h));
            StretchDIBits(dc, tl.x, tl.y, br.x - tl.x, br.y - tl.y,
                          0, 0, res, res, px, &bi, DIB_RGB_COLORS, SRCCOPY);
            free(px);
        }
    }

    /* 建筑 */
    for (int i = 0; i < g_world.nbld; i++) {
        Building *b = &g_world.bld[i];
        const Material *m = &MATERIALS[b->mat];
        POINT pts[4];
        for (int k = 0; k < 4; k++) pts[k] = w2s(b->p[k]);
        COLORREF fill = b->room ? RGB(30, 34, 42)
                                : RGB(m->r / 2 + 14, m->g / 2 + 16, m->b / 2 + 20);
        HBRUSH hb = CreateSolidBrush(fill);
        HPEN hp = CreatePen(PS_SOLID, 1, RGB(m->r, m->g, m->b));
        HBRUSH ob = (HBRUSH)SelectObject(dc, hb);
        HPEN o2 = (HPEN)SelectObject(dc, hp);
        Polygon(dc, pts, 4);
        SelectObject(dc, ob); SelectObject(dc, o2);
        DeleteObject(hb); DeleteObject(hp);
    }

    /* 射线 */
    if (g_showray && vs) {
        VizBuf *vb = sim_viz(vs);
        int n = (int)vb->nseg;
        if (n > vb->cap) n = vb->cap;
        int stride = n > 45000 ? n / 45000 : 1;
        HPEN pens[12];
        for (int i = 0; i < 12; i++) {
            int r = 90 + i * 14, g = 60 + i * 10, b = 40 + (11 - i) * 8;
            if (r > 255) r = 255;
            if (g > 255) g = 255;
            if (b > 255) b = 255;
            pens[i] = CreatePen(PS_SOLID, 1, RGB(r, g, b));
        }
        HPEN old = (HPEN)SelectObject(dc, pens[0]);
        int cur = 0;
        for (int i = 0; i < n; i += stride) {
            VizSeg *s = &vb->seg[i];
            double db = s->db;
            int lv = (int)((db + 70.0) / 70.0 * 11.0);
            if (lv < 0) lv = 0;
            if (lv > 11) lv = 11;
            if (lv != cur) { SelectObject(dc, pens[lv]); cur = lv; }
            POINT a = w2s(v2(s->ax, s->ay)), b = w2s(v2(s->bx, s->by));
            MoveToEx(dc, a.x, a.y, NULL); LineTo(dc, b.x, b.y);
        }
        SelectObject(dc, old);
        for (int i = 0; i < 12; i++) DeleteObject(pens[i]);
    }

    /* 接收路径 / 采样点 */
    if (vs && !g_busy && g_rxmode == 0) {
        RxSet *rx = sim_rx(vs);
        const RtStats *st = sim_stats(vs);
        double lo = st->pl_min, hi = st->pl_max;
        if (hi - lo < 10) hi = lo + 10;
        for (int i = 0; i < rx->n; i++) {
            POINT p = w2s(rx->pt[i]);
            COLORREF c = (rx->pl[i] == rx->pl[i]) ? heat_color((rx->pl[i] - lo) / (hi - lo)) : RGB(70, 70, 78);
            HBRUSH hb = CreateSolidBrush(c);
            RECT r = { p.x - 2, p.y - 2, p.x + 3, p.y + 3 };
            FillRect(dc, &r, hb);
            DeleteObject(hb);
        }
    }
    HPEN rp = CreatePen(PS_DASH, 1, RGB(230, 230, 240));
    HPEN orp = (HPEN)SelectObject(dc, rp);
    POINT a = w2s(g_ra), b = w2s(g_rb);
    MoveToEx(dc, a.x, a.y, NULL); LineTo(dc, b.x, b.y);
    SelectObject(dc, orp); DeleteObject(rp);
    HBRUSH wb = CreateSolidBrush(RGB(240, 240, 250));
    RECT ra = { a.x - 4, a.y - 4, a.x + 5, a.y + 5 };
    RECT rb = { b.x - 4, b.y - 4, b.x + 5, b.y + 5 };
    FillRect(dc, &ra, wb); FillRect(dc, &rb, wb);
    DeleteObject(wb);

    /* Tx */
    POINT tp = w2s(g_cfg.tx);
    HBRUSH tb = CreateSolidBrush(RGB(255, 70, 70));
    HPEN tpn = CreatePen(PS_SOLID, 2, RGB(255, 160, 160));
    HBRUSH otb = (HBRUSH)SelectObject(dc, tb);
    HPEN otp = (HPEN)SelectObject(dc, tpn);
    Ellipse(dc, tp.x - 7, tp.y - 7, tp.x + 8, tp.y + 8);
    SelectObject(dc, otb); SelectObject(dc, otp);
    DeleteObject(tb); DeleteObject(tpn);
    txt(dc, tp.x + 11, tp.y - 8, L"Tx", RGB(255, 150, 150));

    /* 比例尺 */
    double bar = step;
    POINT s0 = w2s(v2(0, g_world.h)), s1 = w2s(v2(bar, g_world.h));
    HPEN bp = CreatePen(PS_SOLID, 2, RGB(200, 205, 215));
    HPEN obp = (HPEN)SelectObject(dc, bp);
    int by = g_rcmap.bottom - 14;
    MoveToEx(dc, s0.x, by, NULL); LineTo(dc, s1.x, by);
    SelectObject(dc, obp); DeleteObject(bp);
    wchar_t bb[64]; swprintf(bb, 64, L"%.0f m", bar);
    txt(dc, s0.x, by - 18, bb, RGB(200, 205, 215));

    /* 边框 */
    HPEN fp = CreatePen(PS_SOLID, 1, RGB(70, 76, 88));
    HPEN ofp = (HPEN)SelectObject(dc, fp);
    HBRUSH nul = (HBRUSH)GetStockObject(NULL_BRUSH);
    HBRUSH onb = (HBRUSH)SelectObject(dc, nul);
    POINT c0 = w2s(v2(0, 0)), c1 = w2s(v2(g_world.w, g_world.h));
    Rectangle(dc, c0.x, c0.y, c1.x, c1.y);
    SelectObject(dc, ofp); SelectObject(dc, onb); DeleteObject(fp);
}

/* ---------- PL 曲线 ---------- */
typedef struct { double d, p; } Pt;
static int cmp_pt(const void *a, const void *b) {
    double x = ((const Pt *)a)->d, y = ((const Pt *)b)->d;
    return x < y ? -1 : (x > y ? 1 : 0);
}

static void draw_chart(HDC dc) {
    RECT rc = g_rcchart;
    HBRUSH bg = CreateSolidBrush(RGB(250, 250, 252));
    FillRect(dc, &rc, bg); DeleteObject(bg);
    HPEN bd = CreatePen(PS_SOLID, 1, RGB(190, 195, 205));
    HPEN obd = (HPEN)SelectObject(dc, bd);
    HBRUSH nb = (HBRUSH)GetStockObject(NULL_BRUSH);
    HBRUSH onb = (HBRUSH)SelectObject(dc, nb);
    Rectangle(dc, rc.left, rc.top, rc.right, rc.bottom);
    SelectObject(dc, obd); SelectObject(dc, onb); DeleteObject(bd);

    txt(dc, rc.left + 8, rc.top + 5, L"路径损耗 PL (dB) vs 距离 (m)", RGB(40, 44, 52));

    int L = rc.left + 46, R = rc.right - 12, T = rc.top + 26, B = rc.bottom - 30;
    if (R - L < 60 || B - T < 50) return;

    Sim *vs = g_sim;
    double dmax = g_world.w * 1.45;
    double pmin = 40, pmax = 160;
    Pt *pts = NULL;
    int np = 0;
    if (vs) {
        RxSet *rx = sim_rx(vs);
        pts = (Pt *)malloc((size_t)rx->n * sizeof(Pt));
        for (int i = 0; i < rx->n; i++) {
            if (rx->pl[i] == rx->pl[i]) {
                pts[np].d = rx->dist[i];
                pts[np].p = rx->pl[i];
                np++;
            }
        }
        if (np > 1) qsort(pts, (size_t)np, sizeof(Pt), cmp_pt);
        const RtStats *st = sim_stats(vs);
        if (st->nvalid > 0) {
            pmin = st->pl_min - 6; pmax = st->pl_max + 6;
            if (pmax - pmin < 20) { pmax = pmin + 20; }
            double fmax = sim_fspl(vs, dmax);
            if (fmax > pmax) pmax = fmax + 4;
            if (sim_fspl(vs, 1.0) < pmin) pmin = sim_fspl(vs, 1.0) - 4;
        }
    }
    if (pmin < 0) pmin = 0;

    /* 网格与刻度 */
    HPEN gp = CreatePen(PS_SOLID, 1, RGB(228, 231, 238));
    HPEN ogp = (HPEN)SelectObject(dc, gp);
    SetBkMode(dc, TRANSPARENT);
    for (int i = 0; i <= 5; i++) {
        int y = T + (B - T) * i / 5;
        MoveToEx(dc, L, y, NULL); LineTo(dc, R, y);
        double v = pmax - (pmax - pmin) * i / 5.0;
        wchar_t b[32]; swprintf(b, 32, L"%.0f", v);
        txt(dc, rc.left + 6, y - 8, b, RGB(110, 116, 128));
    }
    for (int i = 0; i <= 5; i++) {
        int x = L + (R - L) * i / 5;
        MoveToEx(dc, x, T, NULL); LineTo(dc, x, B);
        wchar_t b[32]; swprintf(b, 32, L"%.0f", dmax * i / 5.0);
        txt(dc, x - 10, B + 5, b, RGB(110, 116, 128));
    }
    SelectObject(dc, ogp); DeleteObject(gp);

    if (!vs || np == 0) {
        txt(dc, L + 10, (T + B) / 2 - 8, L"点击「运行仿真」生成 PL 曲线", RGB(150, 155, 165));
        free(pts);
        return;
    }

    double sx = (R - L) / dmax, sy = (B - T) / (pmax - pmin);
    #define PX(d) (L + (int)((d) * sx))
    #define PY(p) (B - (int)(((p) - pmin) * sy))

    /* 自由空间参考 */
    HPEN fp = CreatePen(PS_DASH, 1, RGB(120, 130, 145));
    HPEN ofp = (HPEN)SelectObject(dc, fp);
    for (int i = 0; i <= 200; i++) {
        double d = 0.5 + (dmax - 0.5) * i / 200.0;
        int x = PX(d), y = PY(sim_fspl(vs, d));
        if (i == 0) MoveToEx(dc, x, y, NULL); else LineTo(dc, x, y);
    }
    SelectObject(dc, ofp); DeleteObject(fp);

    /* 拟合曲线 */
    const RtStats *st = sim_stats(vs);
    HPEN lp = CreatePen(PS_DOT, 1, RGB(230, 140, 40));
    HPEN olp = (HPEN)SelectObject(dc, lp);
    for (int i = 0; i <= 200; i++) {
        double d = 1.0 + (dmax - 1.0) * i / 200.0;
        double p = st->fit_pl0 + st->fit_n * 10.0 * log10(d);
        int x = PX(d), y = PY(p);
        if (i == 0) MoveToEx(dc, x, y, NULL); else LineTo(dc, x, y);
    }
    SelectObject(dc, olp); DeleteObject(lp);

    /* 散点 */
    HBRUSH sb = CreateSolidBrush(RGB(30, 110, 220));
    int stride = np > 6000 ? np / 6000 : 1;
    for (int i = 0; i < np; i += stride) {
        int x = PX(pts[i].d), y = PY(pts[i].p);
        if (x < L || x > R || y < T || y > B) continue;
        RECT r = { x - 1, y - 1, x + 2, y + 2 };
        FillRect(dc, &r, sb);
    }
    DeleteObject(sb);

    /* 分箱均值趋势 */
    int nbin = 40;
    HPEN tp = CreatePen(PS_SOLID, 2, RGB(200, 40, 60));
    HPEN otp = (HPEN)SelectObject(dc, tp);
    int started = 0;
    for (int b = 0; b < nbin; b++) {
        double d0 = dmax * b / nbin, d1 = dmax * (b + 1) / nbin;
        double acc = 0; int c = 0;
        for (int i = 0; i < np; i++) {
            if (pts[i].d >= d0 && pts[i].d < d1) { acc += pts[i].p; c++; }
        }
        if (c < 1) continue;
        int x = PX((d0 + d1) * 0.5), y = PY(acc / c);
        if (!started) { MoveToEx(dc, x, y, NULL); started = 1; }
        else LineTo(dc, x, y);
    }
    SelectObject(dc, otp); DeleteObject(tp);

    /* 图例 */
    int lx = L + 8, ly = T + 4;
    txt(dc, lx, ly, L"— 分箱均值", RGB(200, 40, 60));
    txt(dc, lx + 82, ly, L"··· 拟合", RGB(230, 140, 40));
    txt(dc, lx + 146, ly, L"--- 自由空间", RGB(120, 130, 145));
    #undef PX
    #undef PY
    free(pts);
}

/* ---------- 统计 ---------- */
static void draw_stats(HDC dc) {
    int x = g_rcpanel.left + 12, y = 342;
    wchar_t b[256];
    txt(dc, x, y, L"仿真结果", RGB(30, 34, 42));
    y += 20;
    if (!g_sim) {
        txt(dc, x, y, L"尚未运行", RGB(140, 145, 155));
        return;
    }
    const RtStats *st = sim_stats(g_sim);
    swprintf(b, 256, L"有效接收点: %d / %d   覆盖率 %.1f%%", st->nvalid, sim_rx(g_sim)->n, st->coverage * 100);
    txt(dc, x, y, b, RGB(60, 66, 76)); y += 17;
    swprintf(b, 256, L"PL 均值 %.1f dB   范围 %.1f ~ %.1f dB", st->pl_mean, st->pl_min, st->pl_max);
    txt(dc, x, y, b, RGB(60, 66, 76)); y += 17;
    swprintf(b, 256, L"自由空间均值 %.1f dB   附加损耗 %.1f dB", st->fspl_mean, st->pl_mean - st->fspl_mean);
    txt(dc, x, y, b, RGB(60, 66, 76)); y += 17;
    swprintf(b, 256, L"拟合: PL = %.1f + %.2f·10log10(d)   n=%.2f", st->fit_pl0, st->fit_n, st->fit_n);
    txt(dc, x, y, b, RGB(60, 66, 76)); y += 17;
    swprintf(b, 256, L"阴影衰落 σ = %.2f dB", st->fit_sigma);
    txt(dc, x, y, b, RGB(60, 66, 76)); y += 17;
    swprintf(b, 256, L"射线节点 %lld   命中 %lld   耗时 %.0f ms", st->nodes, st->hits, st->elapsed_ms);
    txt(dc, x, y, b, RGB(60, 66, 76));
}

/* ---------- 导出 ---------- */
static void export_csv(void) {
    if (!g_sim) { MessageBoxW(g_hwnd, L"请先运行仿真。", L"提示", MB_OK); return; }
    wchar_t fn[MAX_PATH] = L"path_loss.csv";
    OPENFILENAMEW of;
    memset(&of, 0, sizeof(of));
    of.lStructSize = sizeof(of);
    of.hwndOwner = g_hwnd;
    of.lpstrFilter = L"CSV 文件 (*.csv)\0*.csv\0所有文件\0*.*\0";
    of.lpstrFile = fn;
    of.nMaxFile = MAX_PATH;
    of.lpstrDefExt = L"csv";
    of.Flags = OFN_OVERWRITEPROMPT;
    if (!GetSaveFileNameW(&of)) return;
    FILE *f = _wfopen(fn, L"w");
    if (!f) { MessageBoxW(g_hwnd, L"无法写入文件。", L"错误", MB_OK); return; }
    RxSet *rx = sim_rx(g_sim);
    fprintf(f, "index,x_m,y_m,distance_m,PL_dB,Prx_dBm,FSPL_dB,n_rays\n");
    for (int i = 0; i < rx->n; i++) {
        fprintf(f, "%d,%.4f,%.4f,%.4f,", i, rx->pt[i].x, rx->pt[i].y, rx->dist[i]);
        if (rx->pl[i] == rx->pl[i]) fprintf(f, "%.4f,%.4f", rx->pl[i], rx->prx[i]);
        else fprintf(f, "NaN,NaN");
        fprintf(f, ",%.4f,%d\n", sim_fspl(g_sim, rx->dist[i]), rx->nray[i]);
    }
    fclose(f);
    swprintf(g_msg, 256, L"已导出 %d 个采样点 -> %s", rx->n, fn);
    InvalidateRect(g_hwnd, NULL, FALSE);
}

/* ---------- 主绘制 ---------- */
static void paint(HWND hw) {
    PAINTSTRUCT ps;
    HDC dc = BeginPaint(hw, &ps);
    RECT cr; GetClientRect(hw, &cr);
    HDC mem = CreateCompatibleDC(dc);
    HBITMAP bmp = CreateCompatibleBitmap(dc, cr.right, cr.bottom);
    HBITMAP ob = (HBITMAP)SelectObject(mem, bmp);

    HBRUSH pb = CreateSolidBrush(RGB(245, 246, 248));
    FillRect(mem, &cr, pb); DeleteObject(pb);

    SetBkMode(mem, TRANSPARENT);
    HFONT of = (HFONT)SelectObject(mem, g_font);

    draw_map(mem);
    draw_chart(mem);
    draw_stats(mem);

    /* 状态栏 */
    RECT sb = { 0, cr.bottom - 26, cr.right, cr.bottom };
    HBRUSH sbr = CreateSolidBrush(RGB(232, 234, 238));
    FillRect(mem, &sb, sbr); DeleteObject(sbr);
    HPEN sp = CreatePen(PS_SOLID, 1, RGB(205, 208, 215));
    HPEN osp = (HPEN)SelectObject(mem, sp);
    MoveToEx(mem, 0, sb.top, NULL); LineTo(mem, cr.right, sb.top);
    SelectObject(mem, osp); DeleteObject(sp);
    txt(mem, 10, sb.top + 5, g_msg, RGB(50, 56, 66));
    if (g_busy) txt(mem, cr.right - 120, sb.top + 5, L"● 计算中...", RGB(200, 60, 60));

    SelectObject(mem, of);
    BitBlt(dc, 0, 0, cr.right, cr.bottom, mem, 0, 0, SRCCOPY);
    SelectObject(mem, ob);
    DeleteObject(bmp);
    DeleteDC(mem);
    EndPaint(hw, &ps);
}

/* ---------- 窗口过程 ---------- */
static LRESULT CALLBACK wndproc(HWND hw, UINT msg, WPARAM wp, LPARAM lp) {
    switch (msg) {
        case WM_CREATE:
            g_hwnd = hw;
            g_font = CreateFontW(-14, 0, 0, 0, FW_NORMAL, 0, 0, 0, DEFAULT_CHARSET,
                                 OUT_TT_PRECIS, CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY,
                                 DEFAULT_PITCH, L"Microsoft YaHei");
            g_fontb = CreateFontW(-14, 0, 0, 0, FW_BOLD, 0, 0, 0, DEFAULT_CHARSET,
                                  OUT_TT_PRECIS, CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY,
                                  DEFAULT_PITCH, L"Microsoft YaHei");
            g_fonts = CreateFontW(-12, 0, 0, 0, FW_NORMAL, 0, 0, 0, DEFAULT_CHARSET,
                                  OUT_TT_PRECIS, CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY,
                                  DEFAULT_PITCH, L"Microsoft YaHei");
            create_controls(hw);
            g_showray = 1; g_showheat = 1;
            world_init(&g_world, 200, 200);
            regen_map(0);
            return 0;

        case WM_SIZE:
            layout(LOWORD(lp), HIWORD(lp));
            InvalidateRect(hw, NULL, FALSE);
            return 0;

        case WM_GETMINMAXINFO: {
            MINMAXINFO *mm = (MINMAXINFO *)lp;
            mm->ptMinTrackSize.x = 1000;
            mm->ptMinTrackSize.y = 700;
            return 0;
        }

        case WM_ERASEBKGND:
            return 1;

        case WM_PAINT:
            paint(hw);
            return 0;

        case WM_TIMER:
            if (g_busy) InvalidateRect(hw, NULL, FALSE);
            return 0;

        case WM_APP_DONE: {
            Sim *s = (Sim *)wp;
            if (g_sim) sim_destroy(g_sim);
            g_sim = s;
            g_running = NULL;
            g_busy = 0;
            KillTimer(g_hwnd, 1);
            EnableWindow(GetDlgItem(hw, IDC_BTN_RUN), TRUE);
            EnableWindow(GetDlgItem(hw, IDC_BTN_GEN), TRUE);
            EnableWindow(GetDlgItem(hw, IDC_BTN_RAND), TRUE);
            const RtStats *st = sim_stats(s);
            if (g_cancel)
                swprintf(g_msg, 256, L"已停止 (部分结果)");
            else
                swprintf(g_msg, 256, L"完成: 覆盖率 %.1f%%, 平均 PL %.1f dB, 路径损耗指数 n=%.2f, 耗时 %.0f ms",
                         st->coverage * 100, st->pl_mean, st->fit_n, st->elapsed_ms);
            InvalidateRect(hw, NULL, FALSE);
            return 0;
        }

        case WM_COMMAND: {
            int id = LOWORD(wp);
            switch (id) {
                case IDC_BTN_GEN:  regen_map(0); break;
                case IDC_BTN_RAND: regen_map(1); break;
                case IDC_BTN_RUN:  start_sim(); break;
                case IDC_BTN_STOP: if (g_busy) { g_cancel = 1; wcscpy(g_msg, L"正在停止..."); } break;
                case IDC_BTN_CSV:  export_csv(); break;
                case IDC_SHOWRAY: case IDC_SHOWHEAT:
                    g_showray = gchk(IDC_SHOWRAY);
                    g_showheat = gchk(IDC_SHOWHEAT);
                    InvalidateRect(hw, NULL, FALSE);
                    break;
                case IDC_RXMODE: case IDC_SCENE:
                    InvalidateRect(hw, NULL, FALSE);
                    break;
            }
            return 0;
        }

        case WM_LBUTTONDOWN: {
            int x = LOWORD(lp), y = HIWORD(lp);
            if (x < g_rcmap.right && y < g_rcmap.bottom && !g_busy) {
                g_drag = 1;
                V2 p = s2w(x, y);
                if (p.x < 0) p.x = 0;
                if (p.x > g_world.w) p.x = g_world.w;
                if (p.y < 0) p.y = 0;
                if (p.y > g_world.h) p.y = g_world.h;
                g_cfg.tx = p;
                SetCapture(hw);
                InvalidateRect(hw, NULL, FALSE);
            }
            return 0;
        }
        case WM_RBUTTONDOWN: {
            int x = LOWORD(lp), y = HIWORD(lp);
            if (x < g_rcmap.right && y < g_rcmap.bottom && !g_busy) {
                g_drag = 2;
                g_ra = s2w(x, y);
                g_rb = g_ra;
                SetCapture(hw);
                InvalidateRect(hw, NULL, FALSE);
            }
            return 0;
        }
        case WM_MOUSEMOVE: {
            if (!g_drag) break;
            int x = (short)LOWORD(lp), y = (short)HIWORD(lp);
            V2 p = s2w(x, y);
            if (p.x < 0) p.x = 0;
            if (p.x > g_world.w) p.x = g_world.w;
            if (p.y < 0) p.y = 0;
            if (p.y > g_world.h) p.y = g_world.h;
            if (g_drag == 1) g_cfg.tx = p; else g_rb = p;
            InvalidateRect(hw, NULL, FALSE);
            return 0;
        }
        case WM_LBUTTONUP: case WM_RBUTTONUP:
            if (g_drag) { g_drag = 0; ReleaseCapture(); }
            return 0;

        case WM_DESTROY:
            g_cancel = 1;
            KillTimer(hw, 1);
            if (g_sim) sim_destroy(g_sim);
            world_free(&g_world);
            DeleteObject(g_font); DeleteObject(g_fontb); DeleteObject(g_fonts);
            PostQuitMessage(0);
            return 0;
    }
    return DefWindowProcW(hw, msg, wp, lp);
}

int gui_run(HINSTANCE hi) {
    WNDCLASSW wc;
    memset(&wc, 0, sizeof(wc));
    wc.lpfnWndProc = wndproc;
    wc.hInstance = hi;
    wc.hCursor = LoadCursor(NULL, IDC_CROSS);
    wc.hbrBackground = NULL;
    wc.lpszClassName = L"EMRayTracer";
    wc.style = CS_HREDRAW | CS_VREDRAW;
    RegisterClassW(&wc);

    HWND hw = CreateWindowW(L"EMRayTracer",
        L"电磁波射线追踪模拟器  —  Ray Tracing EM Propagation Simulator",
        WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN,
        CW_USEDEFAULT, CW_USEDEFAULT, 1420, 940,
        NULL, NULL, hi, NULL);
    if (!hw) return 1;
    ShowWindow(hw, SW_SHOW);
    UpdateWindow(hw);

    MSG m;
    while (GetMessageW(&m, NULL, 0, 0) > 0) {
        if (!IsDialogMessageW(hw, &m)) {
            TranslateMessage(&m);
            DispatchMessageW(&m);
        }
    }
    return (int)m.wParam;
}