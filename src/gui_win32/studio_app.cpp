/*
 * studio_app.cpp — EM3D × NR-PHY 商业级原生 Windows 桌面一体化仿真工作台
 * 基于 Dear ImGui (Docking) + ImPlot + OpenGL 3.3 Core PBR + 纯 C11 物理层内核
 *
 * 特性:
 *  - Per-Monitor HiDPI + Windows 11 深色标题栏 + 原生微软雅黑清晰矢量字体
 *  - 离屏 FBO OpenGL 3.3 PBR 3D 视口 (零闪烁/零遮挡/支持任意几何体与 .OBJ 导入)
 *  - 6 种传播机制任意开关组合 (LOS/1阶反射/2阶反射/穿透/绕射/散射)
 *  - ImPlot 工业级可缩放/悬停科学示波器 (CIR/CFR/PAS角度雷达/CE对比/256点实测星座/LLR直方图/LDPC收敛/PL对照/SINR CDF)
 *  - A/B 基准定格 Δ 对比 + 6 节互动物理层与数字 IC 教学实验
 */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <commdlg.h>
#include <dwmapi.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <vector>
#include <algorithm>

#include "imgui.h"
#include "imgui_impl_win32.h"
#include "imgui_impl_opengl3.h"
#include "implot.h"

extern "C" {
#include "glcore.h"
#include "gfx.h"
#include "render.h"
#include "em3d/scene.h"
#include "em3d/rt3.h"
#include "em3d/channel.h"
#include "em3d/interf.h"
#include "em3d/models.h"
#include "em3d/phy_legacy.h"
#include "em3d/nr_phy.h"
#include "em3d/pdcch_rx.h"
}

extern IMGUI_IMPL_API LRESULT ImGui_ImplWin32_WndProcHandler(HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam);

#define WM_APP_DONE (WM_APP + 1)
#define WM_APP_SINR (WM_APP + 2)
#define WM_APP_NR   (WM_APP + 3)

/* ==================== 全局应用状态 ==================== */
static HWND  g_hw = nullptr;
static HDC   g_dc = nullptr;
static HGLRC g_rc = nullptr;
static int   g_w = 1600, g_h = 960;
static bool  g_running = true;
static bool  g_dark_theme = true;

/* 离屏 3D 视口 FBO */
static GLuint g_fbo = 0, g_fbo_tex = 0, g_fbo_rbo = 0;
static int    g_fbo_w = 0, g_fbo_h = 0;

/* 3D 场景与射线追踪引擎 */
static Scene   g_sc;
static Rt3    *g_sim = nullptr;
static Rt3    *g_work = nullptr;
static em3d_atomic_int g_cancel = 0;
static volatile LONG   g_busy = 0;
static HANDLE  g_sim_th = nullptr, g_sinr_th = nullptr, g_nr_th = nullptr;
static Rt3Cfg  g_cfg;
static Camera  g_cam;
static ViewOpts g_view;

/* 6 种传播机制自由组合 */
static bool g_p_los = true, g_p_ref1 = true, g_p_ref2 = true;
static bool g_p_trans = true, g_p_diff = true, g_p_scat = true;

static int      g_rxmode = 1;     /* 0=路径 1=网格热图 */
static int      g_res = 72;
static int      g_model = 1;      /* 3GPP UMa */
static bool     g_model_los = false;
static bool     g_show_model = true;
static PathList g_probe;
static ChanStats g_cst;
static bool     g_has_probe = false;
static float    g_cir_tau[128], g_cir_pdb[128];
static int      g_cir_n = 0;
static float    g_cfr_mag[64], g_cfr_phase[64], g_cfr_x[64];
static V3       g_ra, g_rb;
static float    g_time = 0.0f;
static char     g_status[256] = "就绪 · 真实 C11 物理层引擎已启动";

/* 传统 OFDM 对照 */
static OfdmResult g_ofdm;
static bool       g_ofdm_ok = false;

/* 多站同频干扰 SINR */
#define SINR_MAXSITE 4
static int       g_nsite = 3;
static float     g_site_off = 20.0f;
static InterfCfg g_icfg = { 20.0f, 7.0f, 0.0f, 1600, 2, 1, 1 };
static int       g_isres = 36;
static bool      g_sinr_heat = false;
static em3d_atomic_int g_ib = 0;
static InterfResult g_int;
static bool      g_sinr_ok = false;
static std::vector<float> g_sinr_sorted;
static std::vector<float> g_sinr_cdf;
static float     g_sinr_lo = -10.0f, g_sinr_hi = 30.0f;

/* 5G NR 融合基带全链路 */
static NrCfg    g_nrcfg;
static NrResult g_nr;
static bool     g_nr_ok = false;
static bool     g_nr_has_probe = false;
static int      g_nr_ntb = 4;
static volatile LONG g_nr_busy = 0;
static int      g_pdcch_yp = 39827, g_pdcch_uniq = 7, g_pdcch_saved = 1;
static float    g_sc_x[128];
static float    g_spec_db[128];

/* A/B 基准快照对比 */
struct BaselineSnap {
    bool   valid = false;
    double sinr = 0.0, nmse = 0.0, tput = 0.0, delay = 0.0;
};
static BaselineSnap g_baseA;

/* 主标签切换控制 */
static int g_req_tab = -1;

/* ==================== 主题配置 ==================== */
static void apply_studio_theme(bool dark) {
    ImGuiStyle &st = ImGui::GetStyle();
    st.WindowPadding = ImVec2(12, 10);
    st.FramePadding = ImVec2(10, 5);
    st.CellPadding = ImVec2(8, 5);
    st.ItemSpacing = ImVec2(8, 7);
    st.ItemInnerSpacing = ImVec2(6, 5);
    st.WindowRounding = 8.0f;
    st.ChildRounding = 8.0f;
    st.FrameRounding = 6.0f;
    st.PopupRounding = 6.0f;
    st.ScrollbarRounding = 6.0f;
    st.GrabRounding = 6.0f;
    st.TabRounding = 6.0f;
    st.WindowBorderSize = 1.0f;
    st.ChildBorderSize = 1.0f;
    st.FrameBorderSize = 1.0f;

    ImVec4 *c = st.Colors;
    if (dark) {
        ImGui::StyleColorsDark();
        c[ImGuiCol_WindowBg]         = ImVec4(0.043f, 0.055f, 0.086f, 1.00f); /* #0B0E16 */
        c[ImGuiCol_ChildBg]          = ImVec4(0.067f, 0.086f, 0.133f, 1.00f); /* #111622 */
        c[ImGuiCol_PopupBg]          = ImVec4(0.078f, 0.102f, 0.157f, 0.98f);
        c[ImGuiCol_Border]           = ImVec4(0.165f, 0.215f, 0.305f, 0.65f);
        c[ImGuiCol_FrameBg]          = ImVec4(0.090f, 0.118f, 0.180f, 1.00f);
        c[ImGuiCol_FrameBgHovered]   = ImVec4(0.125f, 0.165f, 0.245f, 1.00f);
        c[ImGuiCol_FrameBgActive]    = ImVec4(0.145f, 0.205f, 0.310f, 1.00f);
        c[ImGuiCol_TitleBg]          = ImVec4(0.055f, 0.072f, 0.112f, 1.00f);
        c[ImGuiCol_TitleBgActive]    = ImVec4(0.075f, 0.100f, 0.155f, 1.00f);
        c[ImGuiCol_Header]           = ImVec4(0.082f, 0.380f, 0.480f, 0.45f);
        c[ImGuiCol_HeaderHovered]    = ImVec4(0.082f, 0.520f, 0.650f, 0.65f);
        c[ImGuiCol_HeaderActive]     = ImVec4(0.133f, 0.720f, 0.850f, 0.85f);
        c[ImGuiCol_Button]           = ImVec4(0.105f, 0.145f, 0.220f, 1.00f);
        c[ImGuiCol_ButtonHovered]    = ImVec4(0.145f, 0.215f, 0.325f, 1.00f);
        c[ImGuiCol_ButtonActive]     = ImVec4(0.085f, 0.560f, 0.720f, 1.00f);
        c[ImGuiCol_CheckMark]        = ImVec4(0.133f, 0.827f, 0.933f, 1.00f);
        c[ImGuiCol_SliderGrab]       = ImVec4(0.133f, 0.827f, 0.933f, 1.00f);
        c[ImGuiCol_SliderGrabActive] = ImVec4(0.280f, 0.910f, 0.990f, 1.00f);
        c[ImGuiCol_Tab]              = ImVec4(0.075f, 0.100f, 0.155f, 1.00f);
        c[ImGuiCol_TabHovered]       = ImVec4(0.115f, 0.285f, 0.385f, 1.00f);
        c[ImGuiCol_TabSelected]        = ImVec4(0.080f, 0.450f, 0.580f, 1.00f);
        c[ImGuiCol_Text]             = ImVec4(0.933f, 0.949f, 0.973f, 1.00f);
        c[ImGuiCol_TextDisabled]     = ImVec4(0.520f, 0.580f, 0.680f, 1.00f);
        c[ImGuiCol_TableHeaderBg]    = ImVec4(0.086f, 0.114f, 0.175f, 1.00f);
        c[ImGuiCol_TableRowBgAlt]    = ImVec4(0.055f, 0.072f, 0.110f, 0.55f);

        ImPlot::StyleColorsDark();
        ImPlotStyle &ps = ImPlot::GetStyle();
        ps.Colors[ImPlotCol_FrameBg] = ImVec4(0.031f, 0.043f, 0.067f, 1.00f);
        ps.Colors[ImPlotCol_PlotBg]  = ImVec4(0.031f, 0.043f, 0.067f, 1.00f);
        ps.Colors[ImPlotCol_PlotBorder] = ImVec4(0.16f, 0.21f, 0.30f, 0.70f);
        ps.PlotPadding = ImVec2(10, 10);
    } else {
        ImGui::StyleColorsLight();
        c[ImGuiCol_WindowBg]  = ImVec4(0.953f, 0.961f, 0.976f, 1.00f);
        c[ImGuiCol_ChildBg]   = ImVec4(1.000f, 1.000f, 1.000f, 1.00f);
        c[ImGuiCol_Border]    = ImVec4(0.800f, 0.835f, 0.885f, 1.00f);
        c[ImGuiCol_TabSelected] = ImVec4(0.020f, 0.520f, 0.780f, 0.22f);
        ImPlot::StyleColorsLight();
    }
    if (g_hw) {
        BOOL dm = dark ? TRUE : FALSE;
        DwmSetWindowAttribute(g_hw, 20, &dm, sizeof(dm));
    }
}

/* ==================== 离屏 FBO 管理 ==================== */
static void ensure_fbo(int w, int h) {
    if (w < 32) w = 32;
    if (h < 32) h = 32;
    if (g_fbo && g_fbo_w == w && g_fbo_h == h) return;
    if (g_fbo_tex) glDeleteTextures(1, &g_fbo_tex);
    if (g_fbo_rbo) glDeleteTextures(1, &g_fbo_rbo);
    if (g_fbo)     glDeleteFramebuffers(1, &g_fbo);

    glGenFramebuffers(1, &g_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, g_fbo);

    glGenTextures(1, &g_fbo_tex);
    glBindTexture(GL_TEXTURE_2D, g_fbo_tex);
    glTexImage2D(GL_TEXTURE_2D, 0, 0x8058 /*GL_RGBA8*/, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glFramebufferTexture2D(GL_FRAMEBUFFER, 0x8CE0 /*GL_COLOR_ATTACHMENT0*/, GL_TEXTURE_2D, g_fbo_tex, 0);

    glGenTextures(1, &g_fbo_rbo);
    glBindTexture(GL_TEXTURE_2D, g_fbo_rbo);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, w, h, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, g_fbo_rbo, 0);

    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    g_fbo_w = w; g_fbo_h = h;
}

/* ==================== 物理与仿真控制逻辑 ==================== */
static void sync_prop_mask() {
    unsigned m = 0;
    if (g_p_los)   m |= RT3_PROP_LOS;
    if (g_p_ref1)  m |= RT3_PROP_REFL1;
    if (g_p_ref2)  m |= RT3_PROP_REFL2;
    if (g_p_trans) m |= RT3_PROP_TRANS;
    if (g_p_diff)  m |= RT3_PROP_DIFF;
    if (g_p_scat)  m |= RT3_PROP_SCAT;
    g_cfg.prop_mask = m;
    g_cfg.diffraction = g_p_diff ? 1 : 0;
}

static void sync_heat() {
    if (g_sinr_heat && g_sinr_ok && g_int.sinr_db && g_isres > 0)
        render_heat_src(g_int.sinr_db, g_isres, g_sinr_lo, g_sinr_hi, 1);
    else
        render_heat_src(nullptr, 0, 0, 0, 0);
}

static void reset_cam() {
    float S = g_sc.size > 10.0f ? g_sc.size : 200.0f;
    g_cam.target = v3(S * 0.5f, S * 0.5f, 4.0f);
    g_cam.dist   = S * 1.10f;
    g_cam.yaw    = 0.72f;
    g_cam.pitch  = 0.62f;
    g_cam.fov    = 0.82f;
}

static void rebuild_cfr_and_ofdm() {
    if (g_ofdm.nsc > 0 || g_ofdm.snr_db) phy_ofdm_free(&g_ofdm);
    g_ofdm_ok = false;
    float hI[64] = {0}, hQ[64] = {0};
    if (g_has_probe && g_probe.n > 0) {
        chan_cfr(&g_probe, 64, 30e3, g_nrcfg.remove_tau0, 1, hI, hQ);
        OfdmCfg oc = { 64, 30.0f, 2.34f, -100.0f, MOD_16QAM };
        g_ofdm_ok = (phy_ofdm(&g_probe, &oc, g_cfg.tx_dbm, &g_ofdm) == 0);
    }
    for (int k = 0; k < 64; k++) {
        g_cfr_x[k] = (float)(k - 32) * 0.03f; /* MHz */
        float mag = hypotf(hI[k], hQ[k]);
        g_cfr_mag[k] = 20.0f * log10f(mag > 1e-4f ? mag : 1e-4f);
        g_cfr_phase[k] = atan2f(hQ[k], hI[k]);
    }
}

/* 后台 5G NR 融合基带线程 */
struct NrJob {
    NrCfg    cfg;
    PathList pl;
    int      n_tb;
    NrResult res;
    int      ok;
    int      yp, uniq_cce, saved_cce;
};

static DWORD WINAPI nr_worker(LPVOID p) {
    NrJob *j = (NrJob *)p;
    j->ok = (nr_run_avg(&j->cfg, j->pl.n > 0 ? &j->pl : nullptr, j->n_tb, &j->res) == 0);
    j->yp = pdcch_hash_y(0, 1, 0);
    PdcchCoreset cst = { 0, 48, 1, 2, 0, 2, 0 };
    PdcchCandi cands[4] = {};
    int als[4] = { 1, 1, 2, 4 };
    for (int i = 0; i < 4; i++) {
        cands[i].al = als[i]; cands[i].m_idx = i % 2; cands[i].m_max = 2;
        cands[i].cce_start = pdcch_candi_cce_start(cst.n_cce, als[i], cands[i].m_idx, cands[i].m_max, j->yp, 0);
    }
    PdcchCceEntry tbl[PDCCH_MAX_CCE];
    j->saved_cce = 0;
    j->uniq_cce = pdcch_build_non_ovlp_cce(&cst, cands, 4, tbl, &j->saved_cce);
    PostMessageW(g_hw, WM_APP_NR, (WPARAM)j, 0);
    return 0;
}

static void start_nr() {
    if (g_nr_busy) return;
    NrJob *j = (NrJob *)calloc(1, sizeof(NrJob));
    if (!j) return;
    j->cfg  = g_nrcfg;
    j->n_tb = g_nr_ntb;
    if (g_has_probe && g_probe.n > 0) j->pl = g_probe;
    g_nr_busy = 1;
    if (g_nr_th) { CloseHandle(g_nr_th); g_nr_th = nullptr; }
    g_nr_th = CreateThread(nullptr, 0, nr_worker, j, 0, nullptr);
    if (!g_nr_th) { g_nr_busy = 0; free(j); }
}

static void run_probe_at(V3 rx) {
    sync_prop_mask();
    memset(&g_probe, 0, sizeof(g_probe));
    if (g_cfg.prop_mask != 0) {
        Rt3Cfg pc = g_cfg;
        if (pc.nrays > 4000) pc.nrays = 4000;
        rt3_probe(&g_sc, &pc, rx, &g_probe);
    }
    g_has_probe = (g_probe.n > 0);
    memset(&g_cst, 0, sizeof(g_cst));
    g_cir_n = 0;
    if (g_has_probe) {
        chan_stats(&g_probe, &g_cst);
        g_cir_n = chan_cir_bins(&g_probe, 5.0f, g_cir_tau, g_cir_pdb, 128);
    }
    rebuild_cfr_and_ofdm();
    start_nr();
}

static DWORD WINAPI sim_worker(LPVOID p) {
    rt3_run((Rt3 *)p, &g_cancel);
    PostMessageW(g_hw, WM_APP_DONE, 0, 0);
    return 0;
}

static void start_sim() {
    if (g_busy) return;
    sync_prop_mask();
    Rt3 *r = rt3_create(&g_sc, &g_cfg);
    if (!r) return;
    if (g_rxmode == 0) rt3_rx_route(r, g_ra, g_rb, g_res);
    else               rt3_rx_grid(r, g_res, g_cfg.rx_h);
    g_work = r; g_cancel = 0; g_busy = 1;
    snprintf(g_status, sizeof(g_status), "正在多线程执行 3D 射线追踪...");
    if (g_sim_th) { CloseHandle(g_sim_th); g_sim_th = nullptr; }
    g_sim_th = CreateThread(nullptr, 0, sim_worker, r, 0, nullptr);
    if (!g_sim_th) { rt3_destroy(r); g_work = nullptr; g_busy = 0; }
}

struct SinrJob {
    TxSite sites[SINR_MAXSITE];
    int nsite;
    V3 *pts;
    int npts;
    InterfCfg icfg;
    InterfResult res;
};

static DWORD WINAPI sinr_worker(LPVOID p) {
    SinrJob *j = (SinrJob *)p;
    Rx3 rx_tmp = {}; rx_tmp.pt = j->pts; rx_tmp.n = rx_tmp.cap = j->npts;
    interf_compute(&g_sc, j->sites, j->nsite, &rx_tmp, &j->icfg, &j->res);
    PostMessageW(g_hw, WM_APP_SINR, (WPARAM)j, 0);
    return 0;
}

static void start_sinr() {
    if (g_ib) return;
    SinrJob *j = (SinrJob *)calloc(1, sizeof(SinrJob));
    if (!j) return;
    j->nsite = g_nsite; j->icfg = g_icfg;
    j->npts = g_isres * g_isres;
    j->pts = (V3 *)malloc((size_t)j->npts * sizeof(V3));
    float step = g_sc.size / (float)g_isres;
    int k = 0;
    for (int b = 0; b < g_isres; b++)
        for (int a = 0; a < g_isres; a++)
            j->pts[k++] = v3(((float)a + 0.5f) * step, ((float)b + 0.5f) * step, g_cfg.rx_h);
    float cx = g_sc.size * 0.5f, cy = g_sc.size * 0.5f, R = g_sc.size * 0.36f;
    for (int i = 0; i < j->nsite; i++) {
        j->sites[i].pos = g_cfg.tx;
        j->sites[i].freq_ghz = g_cfg.freq_ghz;
        j->sites[i].tx_dbm = g_cfg.tx_dbm;
        j->sites[i].tx_gain = g_cfg.tx_gain;
        j->sites[i].id = i;
        if (i > 0) {
            float ang = (float)(i - 1) * 6.2831853f / (float)(j->nsite > 1 ? j->nsite - 1 : 1);
            j->sites[i].pos = v3(cx + R * cosf(ang), cy + R * sinf(ang), g_cfg.tx.z);
            j->sites[i].tx_dbm = g_cfg.tx_dbm - g_site_off;
        }
    }
    g_ib = 1;
    snprintf(g_status, sizeof(g_status), "正在计算 %d 站同频干扰 SINR...", g_nsite);
    if (g_sinr_th) { CloseHandle(g_sinr_th); g_sinr_th = nullptr; }
    g_sinr_th = CreateThread(nullptr, 0, sinr_worker, j, 0, nullptr);
    if (!g_sinr_th) { free(j->pts); free(j); g_ib = 0; }
}

static void regen_scene(bool new_seed) {
    if (g_busy || g_ib) return;
    if (new_seed) g_sc.seed = g_sc.seed * 1664525u + 1013904223u;
    if (g_sim) { rt3_destroy(g_sim); g_sim = nullptr; }
    scene_generate(&g_sc, g_sc.mode, g_sc.seed, g_sc.density);
    render_upload(&g_sc);
    g_cfg.tx = v3(g_sc.size * 0.22f, g_sc.size * 0.48f, 18.0f);
    g_ra = v3(g_sc.size * 0.12f, g_sc.size * 0.50f, g_cfg.rx_h);
    g_rb = v3(g_sc.size * 0.88f, g_sc.size * 0.50f, g_cfg.rx_h);
    reset_cam();
    run_probe_at(v3(g_sc.size * 0.68f, g_sc.size * 0.56f, g_cfg.rx_h));
    start_sim();
}

static void export_csv() {
    if (!g_sim) return;
    const Rx3 *rx = rt3_rx(g_sim);
    if (!rx || rx->n <= 0) return;
    char fn[MAX_PATH] = "em3d_raytrace_export.csv";
    OPENFILENAMEA ofn = {};
    ofn.lStructSize = sizeof(ofn); ofn.hwndOwner = g_hw;
    ofn.lpstrFilter = "CSV (*.csv)\0*.csv\0All (*.*)\0*.*\0";
    ofn.lpstrFile = fn; ofn.nMaxFile = MAX_PATH;
    ofn.Flags = OFN_OVERWRITEPROMPT;
    if (!GetSaveFileNameA(&ofn)) return;
    FILE *fp = fopen(fn, "w");
    if (!fp) return;
    fprintf(fp, "x,y,z,dist_m,pl_db,prx_dbm,nray\n");
    for (int i = 0; i < rx->n; i++)
        fprintf(fp, "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d\n",
                rx->pt[i].x, rx->pt[i].y, rx->pt[i].z, rx->dist[i], rx->pl[i], rx->prx[i], rx->nray[i]);
    fclose(fp);
    snprintf(g_status, sizeof(g_status), "已导出 CSV: %s", fn);
}

/* ==================== UI 辅助组件 ==================== */
static void kpi_badge(const char *label, const char *val, ImVec4 col, const char *delta = nullptr, bool delta_good = true) {
    ImGui::BeginGroup();
    ImGui::TextDisabled("%s", label);
    ImGui::PushStyleColor(ImGuiCol_Text, col);
    ImGui::TextUnformatted(val);
    ImGui::PopStyleColor();
    if (delta && delta[0]) {
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Text, delta_good ? ImVec4(0.06f, 0.78f, 0.52f, 1.0f) : ImVec4(0.96f, 0.25f, 0.37f, 1.0f));
        ImGui::Text("(%s)", delta);
        ImGui::PopStyleColor();
    }
    ImGui::EndGroup();
}

static bool prop_toggle_pill(const char *label, bool *v, ImVec4 col) {
    ImGui::PushStyleColor(ImGuiCol_Button, *v ? ImVec4(col.x * 0.30f, col.y * 0.30f, col.z * 0.30f, 1.0f) : ImVec4(0.08f, 0.10f, 0.15f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_Border, *v ? col : ImVec4(0.18f, 0.23f, 0.32f, 0.8f));
    ImGui::PushStyleColor(ImGuiCol_Text,   *v ? ImVec4(0.96f, 0.98f, 1.0f, 1.0f) : ImVec4(0.50f, 0.56f, 0.66f, 1.0f));
    bool clicked = ImGui::Button(label, ImVec2(-1, 28));
    ImGui::PopStyleColor(3);
    if (clicked) { *v = !*v; return true; }
    return false;
}

/* ==================== 科学图表渲染函数 (ImPlot) ==================== */
static void plot_cir(const char *id, float height) {
    if (ImPlot::BeginPlot(id, ImVec2(-1, height), ImPlotFlags_NoMenus)) {
        ImPlot::SetupAxes("相对时延 τ - τ0 (ns)", "功率 (dBm)", ImPlotAxisFlags_AutoFit, 0);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -130, -35, ImPlotCond_Once);
        if (g_cir_n > 0) {
            ImPlotSpec sp; sp.LineColor = ImVec4(0.13f, 0.83f, 0.93f, 0.95f); sp.LineWeight = 2.0f; sp.Marker = ImPlotMarker_Circle; sp.MarkerSize = 4.0f; sp.MarkerFillColor = sp.LineColor;
            ImPlot::PlotStems("多径 PDP", g_cir_tau, g_cir_pdb, g_cir_n, -130.0, sp);
        }
        ImPlot::EndPlot();
    }
}

static void plot_constellation(const char *id, float height) {
    if (ImPlot::BeginPlot(id, ImVec2(-1, height), ImPlotFlags_Equal | ImPlotFlags_NoMenus)) {
        ImPlot::SetupAxes("I", "Q");
        ImPlot::SetupAxisLimits(ImAxis_X1, -1.65, 1.65, ImPlotCond_Once);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -1.65, 1.65, ImPlotCond_Once);
        /* 理想 16QAM 参考网格点 */
        static float ref_i[16], ref_q[16];
        static bool ref_init = false;
        if (!ref_init) {
            const float lv[4] = { -3, -1, 1, 3 };
            float sc = 1.0f / sqrtf(10.0f);
            int idx = 0;
            for (int a = 0; a < 4; a++)
                for (int b = 0; b < 4; b++) { ref_i[idx] = lv[a] * sc; ref_q[idx] = lv[b] * sc; idx++; }
            ref_init = true;
        }
        ImPlotSpec sp_ref; sp_ref.Marker = ImPlotMarker_Cross; sp_ref.MarkerSize = 6.0f; sp_ref.LineColor = ImVec4(0.55f, 0.65f, 0.78f, 0.55f);
        ImPlot::PlotScatter("理想星座", ref_i, ref_q, 16, sp_ref);

        if (g_nr_ok && g_nr.n_const > 0) {
            std::vector<float> ok_i, ok_q, er_i, er_q;
            for (int k = 0; k < g_nr.n_const; k++) {
                if (g_nr.const_err[k]) { er_i.push_back(g_nr.const_i[k]); er_q.push_back(g_nr.const_q[k]); }
                else                   { ok_i.push_back(g_nr.const_i[k]); ok_q.push_back(g_nr.const_q[k]); }
            }
            if (!ok_i.empty()) {
                ImPlotSpec sp_ok; sp_ok.Marker = ImPlotMarker_Circle; sp_ok.MarkerSize = 3.2f; sp_ok.MarkerFillColor = ImVec4(0.06f, 0.80f, 0.56f, 0.90f); sp_ok.MarkerLineColor = sp_ok.MarkerFillColor;
                ImPlot::PlotScatter("正确判决", ok_i.data(), ok_q.data(), (int)ok_i.size(), sp_ok);
            }
            if (!er_i.empty()) {
                ImPlotSpec sp_er; sp_er.Marker = ImPlotMarker_Circle; sp_er.MarkerSize = 3.6f; sp_er.MarkerFillColor = ImVec4(0.96f, 0.25f, 0.37f, 0.95f); sp_er.MarkerLineColor = sp_er.MarkerFillColor;
                ImPlot::PlotScatter("误码点", er_i.data(), er_q.data(), (int)er_i.size(), sp_er);
            }
        }
        ImPlot::EndPlot();
    }
}

static void plot_hest(const char *id, float height) {
    if (ImPlot::BeginPlot(id, ImVec2(-1, height), ImPlotFlags_NoMenus)) {
        ImPlot::SetupAxes("子载波索引", "|H(f)|", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
        if (g_nr_ok && g_nr.n_sc_vis > 0) {
            ImPlotSpec s1; s1.LineColor = ImVec4(0.06f, 0.78f, 0.52f, 0.95f); s1.LineWeight = 2.0f;
            ImPlot::PlotLine("真值 |H(f)|", g_sc_x, g_nr.h_true_mag, g_nr.n_sc_vis, s1);
            ImPlotSpec s2; s2.LineColor = ImVec4(0.13f, 0.83f, 0.93f, 0.95f); s2.LineWeight = 2.2f;
            ImPlot::PlotLine("估计 |H_hat(f)|", g_sc_x, g_nr.h_est_mag, g_nr.n_sc_vis, s2);
        }
        ImPlot::EndPlot();
    }
}

/* ==================== 教学实验加载 ==================== */
static void apply_lesson(int idx) {
    if (idx == 0) {
        g_nrcfg.remove_tau0 = 0; g_nrcfg.snr_db = 16.0; g_nrcfg.interf_inr_db = -100.0;
        rebuild_cfr_and_ofdm(); start_nr(); g_req_tab = 1;
    } else if (idx == 1) {
        g_p_los = false; g_p_ref1 = true; g_p_ref2 = true; g_p_diff = true; g_p_trans = false; g_p_scat = true;
        sync_prop_mask(); start_sim();
        run_probe_at(v3(g_sc.size * 0.72f, g_sc.size * 0.62f, g_cfg.rx_h));
        g_req_tab = 0;
    } else if (idx == 2) {
        g_nrcfg.remove_tau0 = 1; g_nrcfg.snr_db = 8.0; g_nrcfg.ce_mode = NR_CE_DFT; g_nrcfg.interf_inr_db = -100.0;
        start_nr(); g_req_tab = 1;
    } else if (idx == 3) {
        g_nrcfg.remove_tau0 = 1; g_nrcfg.snr_db = 10.0; g_nrcfg.interf_inr_db = 10.0; g_nrcfg.mrc_en = 0;
        g_nrcfg.n_rx = 2; g_nrcfg.n_layers = 1; start_nr(); g_req_tab = 1;
    } else if (idx == 4) {
        g_nrcfg.remove_tau0 = 1; g_nrcfg.snr_db = 12.0; g_nrcfg.interf_inr_db = -100.0;
        g_nrcfg.n_rx = 2; g_nrcfg.n_layers = 2; g_nrcfg.eq_mode = MIMO_ALG_RML; start_nr(); g_req_tab = 1;
    } else if (idx == 5) {
        g_nrcfg.remove_tau0 = 1; g_nrcfg.snr_db = 10.0; g_nrcfg.ldpc_q_bits = 4; g_nrcfg.interf_inr_db = -100.0;
        start_nr(); g_req_tab = 1;
    }
}

/* ==================== 主 UI 帧绘制 ==================== */
static void draw_studio_ui() {
    const ImGuiViewport *vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(vp->Pos);
    ImGui::SetNextWindowSize(vp->Size);
    ImGuiWindowFlags root_flags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                                  ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
                                  ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoNavFocus;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(10, 8));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
    ImGui::Begin("##EM3DStudioRoot", nullptr, root_flags);
    ImGui::PopStyleVar(2);

    /* ---------- 1. 顶部仪器标题栏 ---------- */
    {
        ImGui::BeginChild("##TopBar", ImVec2(-1, 44), true, ImGuiWindowFlags_NoScrollbar);
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.05f, 0.56f, 0.76f, 1.0f));
        ImGui::Button("EM3D × NR-PHY", ImVec2(138, 26));
        ImGui::PopStyleColor();
        ImGui::SameLine();
        ImGui::Text("三维电磁射线追踪与 5G NR 融合基带一体机");
        ImGui::SameLine();
        ImGui::TextDisabled(" | %s", g_status);

        float right_x = ImGui::GetContentRegionAvail().x;
        ImGui::SameLine(ImGui::GetCursorPosX() + std::max(10.0f, right_x - 320.0f));
        if (ImGui::Button(g_baseA.valid ? "更新基准 A" : "定格基准 A", ImVec2(92, 26))) {
            g_baseA.valid = true;
            g_baseA.sinr  = g_nr_ok ? g_nr.post_sinr_db : 0.0;
            g_baseA.nmse  = g_nr_ok ? g_nr.ce_mse_db : 0.0;
            g_baseA.tput  = g_nr_ok ? g_nr.throughput_mbps : 0.0;
            g_baseA.delay = g_has_probe ? (double)g_cst.rms_delay_ns : 0.0;
        }
        ImGui::SameLine();
        if (ImGui::Button(g_dark_theme ? "浅色模式" : "深色模式", ImVec2(78, 26))) {
            g_dark_theme = !g_dark_theme;
            apply_studio_theme(g_dark_theme);
        }
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.06f, 0.62f, 0.78f, 1.0f));
        if (ImGui::Button((g_busy || g_nr_busy) ? "计算中..." : "运行全链路", ImVec2(110, 26))) {
            start_sim();
            start_nr();
        }
        ImGui::PopStyleColor();
        ImGui::EndChild();
    }

    /* ---------- 2. 实时耦合遥测 KPI 条 ---------- */
    {
        ImGui::BeginChild("##KpiBar", ImVec2(-1, 50), true, ImGuiWindowFlags_NoScrollbar);
        char b1[48], b2[48], b3[48], b4[48], b5[48], b6[48], b7[48], b8[48];
        char d_sinr[32] = "", d_nmse[32] = "", d_tput[32] = "";
        snprintf(b1, sizeof(b1), "%d 径 (%s)", g_has_probe ? g_probe.n : 0, (g_has_probe && g_cst.has_los) ? "LOS" : "NLOS");
        snprintf(b2, sizeof(b2), "%.1f dBm", (g_has_probe && isfinite(g_probe.total_dbm)) ? g_probe.total_dbm : -140.0);
        snprintf(b3, sizeof(b3), "%.1f ns / %.1f MHz", g_has_probe ? (double)g_cst.rms_delay_ns : 0.0, g_has_probe ? (double)g_cst.coh_bw_mhz : 0.0);
        snprintf(b4, sizeof(b4), "%.1f dB", g_nr_ok ? g_nr.ce_mse_db : 0.0);
        snprintf(b5, sizeof(b5), "%.1f%%", g_nr_ok ? g_nr.evm_pct : 0.0);
        snprintf(b6, sizeof(b6), "%.1f dB", g_nr_ok ? g_nr.post_sinr_db : 0.0);
        snprintf(b7, sizeof(b7), "%.2f / %.2f Mbps", g_nr_ok ? g_nr.bler : 1.0, g_nr_ok ? g_nr.throughput_mbps : 0.0);
        snprintf(b8, sizeof(b8), "Yp=%d (省%d)", g_pdcch_yp, g_pdcch_saved);

        if (g_baseA.valid && g_nr_ok) {
            snprintf(d_sinr, sizeof(d_sinr), "%+.1f", g_nr.post_sinr_db - g_baseA.sinr);
            snprintf(d_nmse, sizeof(d_nmse), "%+.1f", g_nr.ce_mse_db - g_baseA.nmse);
            snprintf(d_tput, sizeof(d_tput), "%+.2f", g_nr.throughput_mbps - g_baseA.tput);
        }

        ImGui::Columns(8, "##kpi_cols", false);
        kpi_badge("有效多径", b1, ImVec4(0.13f, 0.83f, 0.93f, 1.0f)); ImGui::NextColumn();
        kpi_badge("合成接收功率", b2, ImVec4(0.93f, 0.95f, 0.98f, 1.0f)); ImGui::NextColumn();
        kpi_badge("τ_rms / 相干带宽", b3, ImVec4(0.96f, 0.62f, 0.04f, 1.0f)); ImGui::NextColumn();
        kpi_badge("CE NMSE", b4, ImVec4(0.13f, 0.83f, 0.93f, 1.0f), d_nmse, (g_nr.ce_mse_db - g_baseA.nmse) <= 0); ImGui::NextColumn();
        kpi_badge("实测 EVM", b5, ImVec4(0.93f, 0.95f, 0.98f, 1.0f)); ImGui::NextColumn();
        kpi_badge("后均衡 SINR", b6, ImVec4(0.06f, 0.80f, 0.56f, 1.0f), d_sinr, (g_nr.post_sinr_db - g_baseA.sinr) >= 0); ImGui::NextColumn();
        kpi_badge("BLER / 吞吐量", b7, (g_nr_ok && g_nr.bler < 0.1) ? ImVec4(0.06f, 0.80f, 0.56f, 1.0f) : ImVec4(0.96f, 0.25f, 0.37f, 1.0f), d_tput, (g_nr.throughput_mbps - g_baseA.tput) >= 0); ImGui::NextColumn();
        kpi_badge("PDCCH 盲检", b8, ImVec4(0.66f, 0.33f, 0.97f, 1.0f));
        ImGui::Columns(1);
        ImGui::EndChild();
    }

    /* ---------- 3. 主工作区: 左侧控制栏 + 右侧多标签舞台 ---------- */
    float avail_h = ImGui::GetContentRegionAvail().y;

    /* 左侧固定停靠控制栏 (318px) */
    ImGui::BeginChild("##LeftDock", ImVec2(318, avail_h), true);
    if (ImGui::BeginTabBar("##LeftTabs")) {
        bool busy = (g_busy != 0 || g_ib != 0);

        if (ImGui::BeginTabItem("场景与几何")) {
            ImGui::Spacing();
            const char *modes[] = { "城市街区 (CBD)", "随机建筑群", "室内办公户型", "智慧大学校园", "曲面与任意几何" };
            int m = (int)g_sc.mode;
            if (ImGui::Combo("地图类型", &m, modes, 5)) { g_sc.mode = (SceneMode)m; regen_scene(false); }
            ImGui::SliderFloat("建筑密度", &g_sc.density, 0.10f, 0.95f, "%.2f");
            ImGui::SliderFloat("地图边长", &g_sc.size, 80.0f, 500.0f, "%.0f m");
            if (ImGui::Button("生成地图", ImVec2(140, 28)) && !busy) regen_scene(false);
            ImGui::SameLine();
            if (ImGui::Button("随机换一张图", ImVec2(-1, 28)) && !busy) regen_scene(true);

            ImGui::Spacing(); ImGui::Separator(); ImGui::Spacing();
            ImGui::TextDisabled("任意三维几何体与网格导入 (自动重建 BVH)");
            if (ImGui::Button("+ 玻璃圆柱塔", ImVec2(140, 28)) && !busy) {
                scene_add_cylinder(&g_sc, g_sc.size * 0.45f, g_sc.size * 0.44f, 9.0f, 28.0f, 24, M_GLASS);
                render_upload(&g_sc); start_sim();
            }
            ImGui::SameLine();
            if (ImGui::Button("+ 金属球穹顶", ImVec2(-1, 28)) && !busy) {
                scene_add_sphere(&g_sc, g_sc.size * 0.58f, g_sc.size * 0.55f, 10.0f, 10.0f, 12, 18, M_METAL);
                render_upload(&g_sc); start_sim();
            }
            if (ImGui::Button("+ 混凝土棱锥", ImVec2(140, 28)) && !busy) {
                scene_add_cone(&g_sc, g_sc.size * 0.35f, g_sc.size * 0.62f, 10.0f, 24.0f, 14, M_CONCRETE);
                render_upload(&g_sc); start_sim();
            }
            ImGui::SameLine();
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.06f, 0.48f, 0.65f, 1.0f));
            if (ImGui::Button("导入 .OBJ 网格", ImVec2(-1, 28)) && !busy) {
                char fn[MAX_PATH] = {0};
                OPENFILENAMEA ofn = {};
                ofn.lStructSize = sizeof(ofn); ofn.hwndOwner = g_hw;
                ofn.lpstrFilter = "Wavefront OBJ (*.obj)\0*.obj\0All (*.*)\0*.*\0";
                ofn.lpstrFile = fn; ofn.nMaxFile = MAX_PATH;
                ofn.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST;
                if (GetOpenFileNameA(&ofn)) {
                    int nt = scene_load_obj(&g_sc, fn, M_CONCRETE, 1.0f, v3(g_sc.size * 0.5f, g_sc.size * 0.5f, 0.0f));
                    if (nt > 0) { render_upload(&g_sc); start_sim(); snprintf(g_status, sizeof(g_status), "已导入 OBJ (%d 三角面)", nt); }
                }
            }
            ImGui::PopStyleColor();

            ImGui::Spacing(); ImGui::Separator(); ImGui::Spacing();
            ImGui::TextDisabled("3D 视口渲染选项");
            const char *rm[] = { "路径采样", "全图场强热图" };
            ImGui::Combo("采样方式", &g_rxmode, rm, 2);
            ImGui::SliderInt("网格分辨率", &g_res, 24, 160);
            bool sr = g_view.show_rays != 0, sh = g_view.show_heat != 0;
            bool sg = g_view.show_grid != 0, ss = g_view.shadows != 0, se = g_view.show_edges != 0;
            if (ImGui::Checkbox("显示 3D 射线", &sr)) g_view.show_rays = sr ? 1 : 0;
            ImGui::SameLine();
            if (ImGui::Checkbox("场强热力图", &sh)) g_view.show_heat = sh ? 1 : 0;
            if (ImGui::Checkbox("地面网格", &sg)) g_view.show_grid = sg ? 1 : 0;
            ImGui::SameLine();
            if (ImGui::Checkbox("建筑实时阴影", &ss)) g_view.shadows = ss ? 1 : 0;
            if (ImGui::Checkbox("建筑描边", &se)) g_view.show_edges = se ? 1 : 0;
            ImGui::SameLine();
            if (ImGui::Checkbox("SINR 热图", &g_sinr_heat)) sync_heat();
            ImGui::SliderFloat("场景曝光", &g_view.exposure, 0.4f, 2.2f, "%.2f");
            if (ImGui::Button("重置 3D 摄像机视角", ImVec2(-1, 28))) reset_cam();
            ImGui::EndTabItem();
        }

        if (ImGui::BeginTabItem("传播机制")) {
            ImGui::Spacing();
            ImGui::TextDisabled("6 种传播机制任意组合 (点击独立开关)");
            ImGui::Columns(2, "##prop_cols", false);
            bool pChg = false;
            pChg |= prop_toggle_pill("● LOS 直达", &g_p_los,   ImVec4(0.06f, 0.78f, 0.52f, 1.0f)); ImGui::NextColumn();
            pChg |= prop_toggle_pill("● 1阶反射",  &g_p_ref1,  ImVec4(0.96f, 0.62f, 0.04f, 1.0f)); ImGui::NextColumn();
            pChg |= prop_toggle_pill("● 2阶反射",  &g_p_ref2,  ImVec4(0.98f, 0.50f, 0.15f, 1.0f)); ImGui::NextColumn();
            pChg |= prop_toggle_pill("● 墙体穿透", &g_p_trans, ImVec4(0.22f, 0.74f, 0.97f, 1.0f)); ImGui::NextColumn();
            pChg |= prop_toggle_pill("● 棱角绕射", &g_p_diff,  ImVec4(0.66f, 0.33f, 0.97f, 1.0f)); ImGui::NextColumn();
            pChg |= prop_toggle_pill("● 表面散射", &g_p_scat,  ImVec4(0.93f, 0.28f, 0.60f, 1.0f));
            ImGui::Columns(1);
            if (pChg) sync_prop_mask();

            if (ImGui::Button("全开", ImVec2(90, 24))) { g_p_los=g_p_ref1=g_p_ref2=g_p_trans=g_p_diff=g_p_scat=true; sync_prop_mask(); }
            ImGui::SameLine();
            if (ImGui::Button("仅反射", ImVec2(90, 24))) { g_p_los=false; g_p_ref1=g_p_ref2=true; g_p_trans=g_p_diff=g_p_scat=false; sync_prop_mask(); }
            ImGui::SameLine();
            if (ImGui::Button("绕射+穿透", ImVec2(-1, 24))) { g_p_los=g_p_ref1=g_p_ref2=false; g_p_trans=g_p_diff=true; g_p_scat=false; sync_prop_mask(); }

            ImGui::Spacing(); ImGui::Separator(); ImGui::Spacing();
            ImGui::SliderFloat("载波频率", &g_cfg.freq_ghz, 0.4f, 60.0f, "%.2f GHz");
            ImGui::SliderFloat("发射功率", &g_cfg.tx_dbm, -10.0f, 50.0f, "%.0f dBm");
            ImGui::SliderInt("发射射线数", &g_cfg.nrays, 1000, 50000);
            ImGui::SliderInt("最大反射阶", &g_cfg.max_ref, 0, 6);
            ImGui::SliderInt("最大透射阶", &g_cfg.max_trans, 0, 4);
            const char *pols[] = { "TE 垂直极化", "TM 水平极化" };
            const char *sums[] = { "功率叠加", "相干叠加" };
            ImGui::Combo("极化方式", &g_cfg.pol, pols, 2);
            ImGui::Combo("多径叠加", &g_cfg.coherent, sums, 2);
            ImGui::SliderFloat("Tx 高度", &g_cfg.tx.z, 1.0f, 60.0f, "%.1f m");
            ImGui::SliderFloat("Rx 高度", &g_cfg.rx_h, 0.5f, 20.0f, "%.1f m");

            ImGui::Spacing();
            if (ImGui::Button("运行射线追踪", ImVec2(140, 30)) && !g_busy) {
                start_sim();
                run_probe_at(g_has_probe ? g_probe.rx : v3(g_sc.size * 0.68f, g_sc.size * 0.56f, g_cfg.rx_h));
            }
            ImGui::SameLine();
            if (ImGui::Button("停止", ImVec2(66, 30)) && g_busy) g_cancel = 1;
            ImGui::SameLine();
            if (ImGui::Button("导出CSV", ImVec2(-1, 30)) && g_sim) export_csv();
            ImGui::EndTabItem();
        }

        if (ImGui::BeginTabItem("5G NR 基带")) {
            ImGui::Spacing();
            ImGui::SliderInt("MCS 索引", &g_nrcfg.mcs, 0, 27);
            ImGui::SliderInt("PRB 带宽", &g_nrcfg.n_prb, 4, 24);
            float snr = (float)g_nrcfg.snr_db;
            if (ImGui::SliderFloat("接收 SNR", &snr, -4.0f, 28.0f, "%.1f dB")) g_nrcfg.snr_db = snr;
            float inr = (g_nrcfg.interf_inr_db > -50.0) ? (float)g_nrcfg.interf_inr_db : 0.0f;
            if (ImGui::SliderFloat("色噪声 INR", &inr, 0.0f, 16.0f, "%.1f dB"))
                g_nrcfg.interf_inr_db = (inr > 0.5f) ? (double)inr : -100.0;

            ImGui::Spacing(); ImGui::Separator(); ImGui::Spacing();
            const char *ce_it[] = { "Ideal 理想信道", "LS 最小二乘", "DFT-RAWCE 去噪", "Wiener LMMSE" };
            const char *ne_it[] = { "Fused NE-IRC 白化", "传统 MRC 白噪声" };
            const char *mm_it[] = { "ZF 迫零均衡", "MMSE 线性均衡", "PDS-RML 树搜索" };
            const char *q_it[]  = { "Float 浮点", "Q8 定点 (±127)", "Q6 定点 (±31)", "Q4 定点 (±7)" };
            const char *hq_it[] = { "关闭 HARQ", "HARQ-CC (Chase)", "HARQ-IR (增量冗余)" };
            ImGui::Combo("信道估计 CE", &g_nrcfg.ce_mode, ce_it, 4);
            ImGui::Combo("噪声估计 NE", &g_nrcfg.mrc_en, ne_it, 2);
            ImGui::Combo("MIMO 检测",   &g_nrcfg.eq_mode, mm_it, 3);
            int qi = (g_nrcfg.ldpc_q_bits == 0) ? 0 : (g_nrcfg.ldpc_q_bits == 8 ? 1 : (g_nrcfg.ldpc_q_bits == 6 ? 2 : 3));
            if (ImGui::Combo("LDPC 位宽", &qi, q_it, 4)) { int qm[4] = { 0, 8, 6, 4 }; g_nrcfg.ldpc_q_bits = qm[qi]; }
            if (ImGui::Combo("HARQ 策略", &g_nrcfg.harq_mode, hq_it, 3))
                g_nrcfg.max_retx = (g_nrcfg.harq_mode == NR_HARQ_NONE) ? 1 : 4;

            bool t0 = g_nrcfg.remove_tau0 != 0;
            if (ImGui::Checkbox("首径定时同步 (remove_tau0)", &t0)) { g_nrcfg.remove_tau0 = t0 ? 1 : 0; rebuild_cfr_and_ofdm(); }
            bool lay2 = (g_nrcfg.n_layers == 2);
            if (ImGui::Checkbox("启用 2×2 双流空间复用", &lay2)) { g_nrcfg.n_layers = lay2 ? 2 : 1; g_nrcfg.n_rx = 2; }
            ImGui::SliderInt("统计平均块数", &g_nr_ntb, 1, 16);

            ImGui::Spacing();
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.06f, 0.62f, 0.78f, 1.0f));
            if (ImGui::Button(g_nr_busy ? "实算中..." : "运行 5G NR 融合基带", ImVec2(-1, 32)) && !g_nr_busy)
                start_nr();
            ImGui::PopStyleColor();
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
    ImGui::EndChild();

    ImGui::SameLine();

    /* 右侧主舞台 (4 大工作区) */
    ImGui::BeginChild("##MainStage", ImVec2(-1, avail_h), true);
    if (ImGui::BeginTabBar("##StageTabs")) {

        /* ========== TAB 1: 3D 电磁场景与实时探针 ========== */
        ImGuiTabItemFlags f0 = (g_req_tab == 0) ? ImGuiTabItemFlags_SetSelected : 0;
        if (ImGui::BeginTabItem("1. 3D 电磁场景与实时探针", nullptr, f0)) {
            if (g_req_tab == 0) g_req_tab = -1;
            float st_h = ImGui::GetContentRegionAvail().y;
            float vp_h = std::max(240.0f, st_h - 216.0f);

            /* 3D 视口顶部快捷工具条 (一键换图 / 视角预设 / 任意几何) */
            {
                const char *mnames[5] = { "CBD 都市", "随机建筑", "室内户型", "智慧校园", "曲面场景" };
                for (int i = 0; i < 5; i++) {
                    if (i > 0) ImGui::SameLine();
                    bool cur = ((int)g_sc.mode == i);
                    if (cur) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.06f, 0.56f, 0.74f, 1.0f));
                    if (ImGui::Button(mnames[i], ImVec2(76, 24)) && !(g_busy || g_ib)) {
                        g_sc.mode = (SceneMode)i;
                        regen_scene(false);
                    }
                    if (cur) ImGui::PopStyleColor();
                }
                ImGui::SameLine(); ImGui::TextDisabled(" | "); ImGui::SameLine();
                if (ImGui::Button("等轴3D", ImVec2(62, 24))) reset_cam();
                ImGui::SameLine();
                if (ImGui::Button("顶视2D", ImVec2(62, 24))) { g_cam.pitch = 1.48f; g_cam.yaw = 0.0f; g_cam.dist = g_sc.size * 1.18f; }
                ImGui::SameLine();
                if (ImGui::Button("低空漫游", ImVec2(72, 24))) { g_cam.pitch = 0.24f; g_cam.dist = g_sc.size * 0.65f; }
                ImGui::SameLine();
                if (ImGui::Button("换随机图", ImVec2(74, 24)) && !(g_busy || g_ib)) regen_scene(true);
            }

            ImGui::BeginChild("##3DViewport", ImVec2(-1, vp_h - 30.0f), false, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
            ImVec2 vpos = ImGui::GetCursorScreenPos();
            ImVec2 vsz  = ImGui::GetContentRegionAvail();
            int vw = std::max(64, (int)vsz.x), vh = std::max(64, (int)vsz.y);

            ensure_fbo(vw, vh);
            glBindFramebuffer(GL_FRAMEBUFFER, g_fbo);
            glViewport(0, 0, vw, vh);
            glDisable(GL_SCISSOR_TEST);
            glClearColor(0.03f, 0.05f, 0.09f, 1.0f);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            const Viz3 *viz = g_sim ? rt3_viz(g_sim) : nullptr;
            const Rx3  *rx  = g_sim ? rt3_rx(g_sim)  : nullptr;
            render_frame_rect(0, 0, vw, vh, &g_cam, &g_sc, viz, rx, g_rxmode, &g_view, &g_cfg.tx, 1, g_ra, g_rb, g_time);
            glBindFramebuffer(GL_FRAMEBUFFER, 0);
            glDisable(GL_DEPTH_TEST);
            glDisable(GL_CULL_FACE);
            glActiveTexture(GL_TEXTURE0);

            ImGui::Image((ImTextureID)(intptr_t)g_fbo_tex, ImVec2((float)vw, (float)vh), ImVec2(0, 1), ImVec2(1, 0));

            /* 3D 交互: 左键旋转 / 右键平移 / 滚轮缩放 / Shift+左键探测 */
            if (ImGui::IsItemHovered()) {
                ImGuiIO &io = ImGui::GetIO();
                if (io.MouseWheel != 0.0f)
                    g_cam.dist = clampf(g_cam.dist * (io.MouseWheel > 0 ? 0.88f : 1.13f), 15.0f, g_sc.size * 3.5f);
                if (ImGui::IsMouseClicked(0) && io.KeyShift) {
                    int lm_x = (int)(io.MousePos.x - vpos.x);
                    int lm_y = (int)(io.MousePos.y - vpos.y);
                    V3 ro, rd;
                    render_screen_ray(&g_cam, vw, vh, lm_x, lm_y, &ro, &rd);
                    if (fabsf(rd.z) > 1e-5f) {
                        float t = (g_cfg.rx_h - ro.z) / rd.z;
                        if (t > 0.0f) {
                            V3 hit = ad(ro, ml(rd, t));
                            if (hit.x > 1 && hit.x < g_sc.size - 1 && hit.y > 1 && hit.y < g_sc.size - 1) {
                                run_probe_at(v3(hit.x, hit.y, g_cfg.rx_h));
                                snprintf(g_status, sizeof(g_status), "探针已移至 (%.1f, %.1f) m · 已联动 5G NR 基带", hit.x, hit.y);
                            }
                        }
                    }
                } else if (ImGui::IsMouseDragging(0) && !io.KeyShift) {
                    g_cam.yaw -= io.MouseDelta.x * 0.0065f;
                    g_cam.pitch = clampf(g_cam.pitch + io.MouseDelta.y * 0.0065f, 0.08f, 1.48f);
                } else if (ImGui::IsMouseDragging(1)) {
                    float sc = g_cam.dist * 0.0014f;
                    float cy = cosf(g_cam.yaw), sy = sinf(g_cam.yaw);
                    g_cam.target.x += (-sy * io.MouseDelta.x - cy * io.MouseDelta.y) * sc;
                    g_cam.target.y += ( cy * io.MouseDelta.x - sy * io.MouseDelta.y) * sc;
                }
            }

            /* 视口实时 HUD: 地图几何统计 + 探针坐标 + 操作提示 */
            ImDrawList *dl = ImGui::GetWindowDrawList();
            char hud_top[192];
            snprintf(hud_top, sizeof(hud_top),
                     "建筑: %d  |  三角面: %d  |  BVH节点: %d  |  探针RX: (%.1f, %.1f)m  |  多径: %d  |  功率: %.1f dBm",
                     g_sc.nbld, g_sc.ntri, g_sc.nbvh,
                     g_has_probe ? g_probe.rx.x : 0.0f, g_has_probe ? g_probe.rx.y : 0.0f,
                     g_has_probe ? g_probe.n : 0,
                     (g_has_probe && isfinite(g_probe.total_dbm)) ? g_probe.total_dbm : -140.0);
            dl->AddRectFilled(ImVec2(vpos.x + 12, vpos.y + 10), ImVec2(vpos.x + 690, vpos.y + 36), IM_COL32(8, 12, 20, 210), 6.0f);
            dl->AddText(ImVec2(vpos.x + 20, vpos.y + 15), IM_COL32(56, 218, 245, 255), hud_top);

            dl->AddRectFilled(ImVec2(vpos.x + 12, vpos.y + (float)vh - 34), ImVec2(vpos.x + 500, vpos.y + (float)vh - 8), IM_COL32(8, 12, 20, 205), 6.0f);
            dl->AddText(ImVec2(vpos.x + 20, vpos.y + (float)vh - 29), IM_COL32(210, 226, 242, 255),
                        "左键旋转 · 右键平移 · 滚轮缩放 · Shift+左键探测地面并实时驱动 5G NR 基带");
            ImGui::EndChild();

            /* 底部停靠 3 联实时示波器 */
            float bh = ImGui::GetContentRegionAvail().y;
            ImGui::Columns(3, "##MiniScopes", false);
            plot_cir("实时 CIR 功率时延谱##m", bh); ImGui::NextColumn();
            plot_constellation("均衡后星座图 (256点实测)##m", bh); ImGui::NextColumn();
            plot_hest("信道估计 |H(f)| 真值 vs 估计##m", bh);
            ImGui::Columns(1);
            ImGui::EndTabItem();
        }

        /* ========== TAB 2: 5G NR 融合基带 6 环节全屏可视化 ========== */
        ImGuiTabItemFlags f1 = (g_req_tab == 1) ? ImGuiTabItemFlags_SetSelected : 0;
        if (ImGui::BeginTabItem("2. 5G NR 融合基带 (6 环节示波器)", nullptr, f1)) {
            if (g_req_tab == 1) g_req_tab = -1;
            float rh = (ImGui::GetContentRegionAvail().y - 16.0f) * 0.5f;

            ImGui::Columns(3, "##NrRow1", false);
            plot_cir("1. 多径信道冲激响应 CIR (PDP)", rh); ImGui::NextColumn();
            plot_hest("2. 信道估计 (ALL RAWCE / CE)", rh); ImGui::NextColumn();
            plot_constellation("3. 均衡后星座 IQ (CTP / PDS-MIMO)", rh);
            ImGui::Columns(1);

            ImGui::Columns(3, "##NrRow2", false);
            if (ImPlot::BeginPlot("4. 宽带频率响应 CFR |H(f)| (dB)", ImVec2(-1, rh), ImPlotFlags_NoMenus)) {
                ImPlot::SetupAxes("频偏 (MHz)", "|H(f)| dB", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                ImPlotSpec sc1; sc1.LineColor = ImVec4(0.13f, 0.83f, 0.93f, 1.0f); sc1.LineWeight = 2.0f;
                ImPlot::PlotLine("|H(f)| dB", g_cfr_x, g_cfr_mag, 64, sc1);
                ImPlotSpec sc2; sc2.LineColor = ImVec4(0.96f, 0.62f, 0.04f, 0.75f); sc2.LineWeight = 1.5f;
                ImPlot::PlotLine("相位 ∠H(f) rad", g_cfr_x, g_cfr_phase, 64, sc2);
                ImPlot::EndPlot();
            }
            ImGui::NextColumn();
            if (ImPlot::BeginPlot("5. LDPC 软比特 LLR 定点直方图", ImVec2(-1, rh), ImPlotFlags_NoMenus)) {
                ImPlot::SetupAxes("LLR 幅值", "比特数", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                if (g_nr_ok) {
                    float ly[24]; for (int i = 0; i < 24; i++) ly[i] = (float)g_nr.llr_hist_y[i];
                    ImPlotSpec sb; sb.FillColor = ImVec4(0.13f, 0.83f, 0.93f, 0.78f); sb.LineColor = sb.FillColor;
                    ImPlot::PlotBars("LLR 分布", g_nr.llr_hist_x, ly, 24, 1.15, sb);
                }
                ImPlot::EndPlot();
            }
            ImGui::NextColumn();
            if (ImPlot::BeginPlot("6. LDPC 迭代收敛 (伴随式重量)", ImVec2(-1, rh), ImPlotFlags_NoMenus)) {
                ImPlot::SetupAxes("迭代轮次", "未满足校验数", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                if (g_nr_ok && g_nr.conv_n > 0) {
                    float ix[32], iy[32];
                    for (int i = 0; i < g_nr.conv_n; i++) { ix[i] = (float)(i + 1); iy[i] = (float)g_nr.conv_wts[i]; }
                    ImVec4 col = g_nr.crc_ok ? ImVec4(0.06f, 0.80f, 0.56f, 1.0f) : ImVec4(0.96f, 0.25f, 0.37f, 1.0f);
                    ImPlotSpec scv; scv.LineColor = col; scv.LineWeight = 2.2f; scv.Marker = ImPlotMarker_Circle; scv.MarkerSize = 4.0f; scv.MarkerFillColor = col;
                    ImPlot::PlotLine(g_nr.crc_ok ? "CRC 通过" : "CRC 失败", ix, iy, g_nr.conv_n, scv);
                }
                ImPlot::EndPlot();
            }
            ImGui::Columns(1);
            ImGui::EndTabItem();
        }

        /* ========== TAB 3: 传播损耗、多站 SINR 与多径明细 ========== */
        ImGuiTabItemFlags f2 = (g_req_tab == 2) ? ImGuiTabItemFlags_SetSelected : 0;
        if (ImGui::BeginTabItem("3. 传播损耗、SINR 与多径明细", nullptr, f2)) {
            if (g_req_tab == 2) g_req_tab = -1;
            const char *mdls[] = { "3GPP UMi", "3GPP UMa", "ITU-R P.1411", "COST-231" };
            ImGui::SetNextItemWidth(160); ImGui::Combo("标准模型", &g_model, mdls, 4);
            ImGui::SameLine(); ImGui::Checkbox("显示模型曲线", &g_show_model);
            ImGui::SameLine(); ImGui::Checkbox("LOS 口径", &g_model_los);
            ImGui::SameLine();
            if (ImGui::Button(g_ib ? "计算中..." : "计算多站同频 SINR", ImVec2(160, 26)) && !g_ib) start_sinr();

            float rh = (ImGui::GetContentRegionAvail().y - 16.0f) * 0.5f;
            ImGui::Columns(2, "##AnRow1", false);
            if (ImPlot::BeginPlot("路径损耗 vs 距离 (与 3GPP/ITU 对照)", ImVec2(-1, rh), ImPlotFlags_NoMenus)) {
                ImPlot::SetupAxes("距离 (m)", "路径损耗 PL (dB)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                if (g_sim) {
                    const Rx3 *rx = rt3_rx(g_sim);
                    if (rx && rx->n > 0) {
                        std::vector<float> dx, py;
                        int step = std::max(1, rx->n / 600);
                        for (int i = 0; i < rx->n; i += step) {
                            if (isfinite(rx->pl[i]) && rx->dist[i] > 1.0f) { dx.push_back(rx->dist[i]); py.push_back(rx->pl[i]); }
                        }
                        if (!dx.empty()) {
                            ImPlotSpec spl; spl.Marker = ImPlotMarker_Circle; spl.MarkerSize = 2.5f; spl.MarkerFillColor = ImVec4(0.13f, 0.83f, 0.93f, 0.72f);
                            ImPlot::PlotScatter("射线追踪实测", dx.data(), py.data(), (int)dx.size(), spl);
                        }
                    }
                    if (g_show_model) {
                        float mx[64], my[64], fspl[64];
                        ModelCtx mc = { g_cfg.freq_ghz, g_cfg.tx.z, g_cfg.rx_h, g_sc.mode };
                        float dmax = g_sc.size * 1.2f;
                        for (int i = 0; i < 64; i++) {
                            mx[i] = 5.0f + (dmax - 5.0f) * (float)i / 63.0f;
                            my[i] = model_eval((ModelId)g_model, &mc, mx[i], g_model_los ? 1 : 0);
                            fspl[i] = rt3_fspl(g_sim, mx[i]);
                        }
                        ImPlotSpec sm1; sm1.LineColor = ImVec4(0.06f, 0.80f, 0.56f, 1.0f); sm1.LineWeight = 2.2f;
                        ImPlot::PlotLine(mdls[g_model], mx, my, 64, sm1);
                        ImPlotSpec sm2; sm2.LineColor = ImVec4(0.96f, 0.62f, 0.04f, 0.85f); sm2.LineWeight = 1.6f;
                        ImPlot::PlotLine("自由空间 FSPL", mx, fspl, 64, sm2);
                    }
                }
                ImPlot::EndPlot();
            }
            ImGui::NextColumn();
            if (ImPlot::BeginPlot("多站同频干扰 SINR 累积分布 (CDF)", ImVec2(-1, rh), ImPlotFlags_NoMenus)) {
                ImPlot::SetupAxes("SINR (dB)", "CDF (%)", ImPlotAxisFlags_AutoFit, 0);
                ImPlot::SetupAxisLimits(ImAxis_Y1, 0, 100, ImPlotCond_Always);
                if (!g_sinr_sorted.empty()) {
                    ImPlotSpec scdf; scdf.LineColor = ImVec4(0.13f, 0.83f, 0.93f, 1.0f); scdf.LineWeight = 2.4f;
                    ImPlot::PlotLine("SINR CDF", g_sinr_sorted.data(), g_sinr_cdf.data(), (int)g_sinr_sorted.size(), scdf);
                }
                ImPlot::EndPlot();
            }
            ImGui::Columns(1);

            /* 下半区: OFDM 子载波 SNR + 实时多径路径明细表 */
            ImGui::Columns(2, "##AnRow2", false);
            if (ImPlot::BeginPlot("OFDM 逐子载波 SNR (dB)", ImVec2(-1, rh), ImPlotFlags_NoMenus)) {
                ImPlot::SetupAxes("子载波", "SNR (dB)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                if (g_ofdm_ok && g_ofdm.nsc > 0 && g_ofdm.snr_db) {
                    ImPlotSpec sofdm; sofdm.LineColor = ImVec4(0.96f, 0.62f, 0.04f, 1.0f); sofdm.LineWeight = 2.0f;
                    ImPlot::PlotLine("Subcarrier SNR", g_ofdm.snr_db, g_ofdm.nsc, 1.0, 0.0, sofdm);
                }
                ImPlot::EndPlot();
            }
            ImGui::NextColumn();
            ImGui::BeginChild("##PathTableBox", ImVec2(-1, rh), true);
            ImGui::Text("实时多径信道明细 (共 %d 径 · K因子: %s)", g_has_probe ? g_probe.n : 0,
                        (g_has_probe && g_cst.has_los) ? "LOS" : "NLOS");
            if (ImGui::BeginTable("##PathsTbl", 6, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY)) {
                ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthFixed, 28);
                ImGui::TableSetupColumn("类型");
                ImGui::TableSetupColumn("相对时延");
                ImGui::TableSetupColumn("增益");
                ImGui::TableSetupColumn("相位");
                ImGui::TableSetupColumn("AoA");
                ImGui::TableHeadersRow();
                int nshow = std::min(g_has_probe ? g_probe.n : 0, 24);
                for (int i = 0; i < nshow; i++) {
                    const PathRec &pr = g_probe.p[i];
                    const char *tp = pr.ndiff > 0 ? "绕射" : pr.ntrans > 0 ? "穿透" : pr.nref >= 2 ? "2阶反" : pr.nref == 1 ? "1阶反" : "LOS";
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0); ImGui::Text("%d", i + 1);
                    ImGui::TableSetColumnIndex(1); ImGui::TextUnformatted(tp);
                    ImGui::TableSetColumnIndex(2); ImGui::Text("+%.1f ns", pr.delay_ns - g_probe.tau0_ns);
                    ImGui::TableSetColumnIndex(3); ImGui::Text("%.1f dB", pr.amp_db);
                    ImGui::TableSetColumnIndex(4); ImGui::Text("%.2f rad", pr.phase_rad);
                    ImGui::TableSetColumnIndex(5); ImGui::Text("%.0f°", pr.aoa_az * 57.2958f);
                }
                ImGui::EndTable();
            }
            ImGui::EndChild();
            ImGui::Columns(1);
            ImGui::EndTabItem();
        }

        /* ========== TAB 4: 6 节互动物理层与数字 IC 教学实验 ========== */
        ImGuiTabItemFlags f3 = (g_req_tab == 3) ? ImGuiTabItemFlags_SetSelected : 0;
        if (ImGui::BeginTabItem("4. 互动教学实验中心 (6 课)", nullptr, f3)) {
            if (g_req_tab == 3) g_req_tab = -1;
            struct Lesson { const char *num, *title, *desc, *formula, *ic, *btn; };
            static const Lesson L[6] = {
                { "实验 01", "首径定时同步与宽带相位卷绕 (remove_tau0)",
                  "关闭 remove_tau0 复现 OFDM FFT 窗未对齐首径 τ0 导致的线性相位斜坡与星座图剧烈旋转。",
                  "H_sync(f_k) = Σ α_l · exp(-j2π f_k (τ_l - τ_0) + jφ_l)",
                  "IC 要点：FFT 前必须完成主径定时同步，否则频域导频插值彻底失效。", "一键复现相位卷绕" },
                { "实验 02", "6 传播机制自由组合与相干带宽 Bc",
                  "在 NLOS 阴影区关闭 LOS，仅保留 1/2 阶反射、绕射与散射，直观观察 CIR 拖尾与 CFR 深衰落。",
                  "B_c (50%) ≈ 1 / (5 · τ_rms)",
                  "IC 要点：相干带宽直接决定了信道估计频域滤波器的最小通带宽度。", "加载 NLOS 绕射+反射" },
                { "实验 03", "信道估计消融：LS vs DFT-RAWCE vs LMMSE",
                  "在 8 dB SNR 频选信道下切换 LS 与 DFT-RAWCE，实时观察时域加窗去噪带来的 ~6 dB NMSE 增益。",
                  "H_DFT = FFT( W_CP · IFFT(H_LS) )",
                  "IC 要点：ALL RAWCE 以 ×181 >> 8 移位替代 1/√2 浮点乘法，误差仅 -79.5 dB。", "加载 8dB DFT-RAWCE" },
                { "实验 04", "同频色噪声干扰与 Fused NE-IRC 空间白化",
                  "注入 10 dB 定向同频色噪声干扰，对比传统 MRC 崩溃与 Fused NE-IRC 协方差白化瞬间收敛。",
                  "W_IRC = (H^H · R_nn^(-1) · H + I)^(-1) · H^H · R_nn^(-1)",
                  "IC 要点：15-RB InterfRBSet 连续受扰 >3 自动向左右各扩 1 保护 RB。", "注入 10dB 干扰 + IRC" },
                { "实验 05", "2×2 MIMO 空间复用与 PDS-RML 树搜索",
                  "开启 2×2 双流并切换 ZF / MMSE / PDS-RML，对比病态信道下线性噪声放大与树搜索增益。",
                  "LLR(b_k) ≈ min_{S0}||y-Hx||² - min_{S1}||y-Hx||²",
                  "IC 要点：QR 分解 + ≤80 候选树搜索 + Gray-QAM 折叠查表低门数实现。", "加载 2×2 PDS-RML" },
                { "实验 06", "LDPC 定点量化 Q4 vs Q6 软缓存权衡",
                  "切换 LDPC 输入位宽至 Q4 观察直方图边缘饱和截断与误块平层，切回 Q6 验证 <0.1dB 实现损失。",
                  "LLR_Q = clip( round(LLR · 2^f), -2^(B-1)+1, +2^(B-1)-1 )",
                  "IC 要点：Q6 相比 Q8 直接节省 25% HARQ SRAM 面积与片上总线带宽。", "观测 Q4 量化截断" }
            };
            float rh = (ImGui::GetContentRegionAvail().y - 16.0f) * 0.5f;
            ImGui::Columns(3, "##LessonGrid", false);
            for (int i = 0; i < 6; i++) {
                ImGui::PushID(i);
                ImGui::BeginChild("##LCard", ImVec2(-1, rh), true);
                ImGui::TextColored(ImVec4(0.13f, 0.83f, 0.93f, 1.0f), "%s", L[i].num);
                ImGui::SameLine();
                ImGui::TextWrapped("%s", L[i].title);
                ImGui::Separator();
                ImGui::TextWrapped("%s", L[i].desc);
                ImGui::Spacing();
                ImGui::TextColored(ImVec4(0.45f, 0.88f, 0.98f, 1.0f), "公式: %s", L[i].formula);
                ImGui::TextColored(ImVec4(0.98f, 0.76f, 0.25f, 1.0f), "%s", L[i].ic);
                ImGui::SetCursorPosY(ImGui::GetWindowHeight() - 40.0f);
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.06f, 0.52f, 0.68f, 1.0f));
                if (ImGui::Button(L[i].btn, ImVec2(-1, 28))) apply_lesson(i);
                ImGui::PopStyleColor();
                ImGui::EndChild();
                ImGui::PopID();
                ImGui::NextColumn();
            }
            ImGui::Columns(1);
            ImGui::EndTabItem();
        }

        ImGui::EndTabBar();
    }
    ImGui::EndChild();

    ImGui::End();
}

/* ==================== Win32 消息处理与 OpenGL 3.3 初始化 ==================== */
static LRESULT CALLBACK wndproc(HWND hw, UINT msg, WPARAM wp, LPARAM lp) {
    if (ImGui_ImplWin32_WndProcHandler(hw, msg, wp, lp)) return true;
    switch (msg) {
        case WM_SIZE:
            if (wp != SIZE_MINIMIZED) { g_w = LOWORD(lp); g_h = HIWORD(lp); }
            return 0;
        case WM_APP_DONE:
            g_busy = 0;
            if (g_work) {
                if (g_sim) rt3_destroy(g_sim);
                g_sim = g_work; g_work = nullptr;
                const Rt3Stats *st = rt3_stats(g_sim);
                if (st) snprintf(g_status, sizeof(g_status), "3D 追踪完成 · %.1f ms · 覆盖 %.0f%%", st->elapsed_ms, st->coverage * 100.0f);
            }
            return 0;
        case WM_APP_SINR: {
            SinrJob *j = (SinrJob *)wp;
            g_ib = 0;
            if (j) {
                interf_free(&g_int);
                g_int = j->res;
                g_sinr_ok = (g_int.sinr_db != nullptr);
                g_sinr_sorted.clear(); g_sinr_cdf.clear();
                if (g_sinr_ok) {
                    for (int i = 0; i < g_int.n; i++)
                        if (isfinite(g_int.sinr_db[i])) g_sinr_sorted.push_back(g_int.sinr_db[i]);
                    std::sort(g_sinr_sorted.begin(), g_sinr_sorted.end());
                    size_t N = g_sinr_sorted.size();
                    g_sinr_cdf.resize(N);
                    for (size_t i = 0; i < N; i++) g_sinr_cdf[i] = 100.0f * (float)(i + 1) / (float)N;
                    sync_heat();
                    snprintf(g_status, sizeof(g_status), "多站 SINR 计算完成 (%zu 样本)", N);
                }
                free(j->pts); free(j);
            }
            return 0;
        }
        case WM_APP_NR: {
            NrJob *j = (NrJob *)wp;
            g_nr_busy = 0;
            if (j && j->ok) {
                g_nr = j->res;
                g_nr_ok = true;
                g_nr_has_probe = (j->pl.n > 0);
                g_pdcch_yp = j->yp; g_pdcch_uniq = j->uniq_cce; g_pdcch_saved = j->saved_cce;
                for (int i = 0; i < 128; i++) {
                    g_sc_x[i] = (float)i;
                    g_spec_db[i] = 20.0f * log10f(g_nr.h_true_mag[i] > 1e-4f ? g_nr.h_true_mag[i] : 1e-4f);
                }
            }
            free(j);
            return 0;
        }
        case WM_DESTROY:
            g_running = false;
            PostQuitMessage(0);
            return 0;
    }
    return DefWindowProcW(hw, msg, wp, lp);
}

static int init_gl(HWND hw) {
    WNDCLASSA wc = {};
    wc.lpfnWndProc = DefWindowProcA; wc.hInstance = GetModuleHandleA(nullptr); wc.lpszClassName = "em3d_gl_boot";
    RegisterClassA(&wc);
    HWND dummy = CreateWindowA("em3d_gl_boot", "", WS_OVERLAPPEDWINDOW, 0, 0, 32, 32, nullptr, nullptr, wc.hInstance, nullptr);
    HDC ddc = GetDC(dummy);
    PIXELFORMATDESCRIPTOR pfd = {};
    pfd.nSize = sizeof(pfd); pfd.nVersion = 1;
    pfd.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
    pfd.iPixelType = PFD_TYPE_RGBA; pfd.cColorBits = 32; pfd.cDepthBits = 24;
    int pf = ChoosePixelFormat(ddc, &pfd);
    SetPixelFormat(ddc, pf, &pfd);
    HGLRC drc = wglCreateContext(ddc);
    wglMakeCurrent(ddc, drc);

    typedef HGLRC (WINAPI *PFN_CREATE)(HDC, HGLRC, const int *);
    PFN_CREATE wglCreateContextAttribsARB = (PFN_CREATE)wglGetProcAddress("wglCreateContextAttribsARB");

    wglMakeCurrent(nullptr, nullptr);
    wglDeleteContext(drc); ReleaseDC(dummy, ddc); DestroyWindow(dummy);

    g_dc = GetDC(hw);
    pf = ChoosePixelFormat(g_dc, &pfd);
    SetPixelFormat(g_dc, pf, &pfd);
    if (wglCreateContextAttribsARB) {
        int attr[] = { 0x2091, 3, 0x2092, 3, 0x9126, 1, 0 };
        g_rc = wglCreateContextAttribsARB(g_dc, nullptr, attr);
    }
    if (!g_rc) g_rc = wglCreateContext(g_dc);
    if (!g_rc || !wglMakeCurrent(g_dc, g_rc)) return -1;
    if (gl_load() != 0) return -1;
    return 0;
}

int WINAPI wWinMain(HINSTANCE hi, HINSTANCE, PWSTR, int show) {
    /* 启用 Windows Per-Monitor HiDPI 矢量清晰度 */
    typedef BOOL (WINAPI *PFN_DPI)(HANDLE);
    HMODULE u32 = GetModuleHandleW(L"user32.dll");
    if (u32) {
        PFN_DPI fn = (PFN_DPI)GetProcAddress(u32, "SetProcessDpiAwarenessContext");
        if (fn) fn((HANDLE)-4); /* DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2 */
    }

    WNDCLASSW wc = {};
    wc.lpfnWndProc = wndproc; wc.hInstance = hi;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.lpszClassName = L"EM3D_IMGUI_STUDIO";
    RegisterClassW(&wc);

    g_hw = CreateWindowW(L"EM3D_IMGUI_STUDIO", L"EM3D × NR-PHY — 三维电磁射线追踪与 5G 融合基带工作台",
                         WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT, g_w, g_h,
                         nullptr, nullptr, hi, nullptr);
    if (!g_hw) return 1;

    if (init_gl(g_hw) != 0) {
        MessageBoxW(g_hw, L"OpenGL 3.3 初始化失败，请检查显卡驱动。", L"EM3D Studio", MB_ICONERROR);
        return 1;
    }
    if (render_init() != 0) return 1;

    /* 初始化 Dear ImGui + ImPlot + 微软雅黑高清中文字体 */
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();
    ImGuiIO &io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    io.IniFilename = nullptr;

    const char *font_paths[] = {
        "C:\\Windows\\Fonts\\msyh.ttc",
        "C:\\Windows\\Fonts\\msyh.ttf",
        "C:\\Windows\\Fonts\\simhei.ttf"
    };
    bool font_loaded = false;
    for (const char *fp : font_paths) {
        if (GetFileAttributesA(fp) != INVALID_FILE_ATTRIBUTES) {
            io.Fonts->AddFontFromFileTTF(fp, 17.0f, nullptr, io.Fonts->GetGlyphRangesChineseFull());
            font_loaded = true;
            break;
        }
    }
    if (!font_loaded) io.Fonts->AddFontDefault();

    ImGui_ImplWin32_InitForOpenGL(g_hw);
    ImGui_ImplOpenGL3_Init("#version 330");
    apply_studio_theme(true);

    /* 初始化默认场景与物理层参数 */
    scene_init(&g_sc, 200.0f);
    g_sc.mode = SC_CITY; g_sc.seed = 42; g_sc.density = 0.55f;

    memset(&g_cfg, 0, sizeof(g_cfg));
    g_cfg.freq_ghz = 3.5f; g_cfg.tx_dbm = 23.0f; g_cfg.nrays = 6000;
    g_cfg.max_ref = 2; g_cfg.max_trans = 1; g_cfg.coherent = 1;
    g_cfg.capture = 1.0f; g_cfg.thresh_db = -140.0f; g_cfg.rx_h = 1.5f;
    g_cfg.diffraction = 1; g_cfg.prop_mask = RT3_PROP_ALL;

    g_view.show_rays = 1; g_view.show_heat = 1; g_view.show_grid = 1;
    g_view.show_edges = 1; g_view.shadows = 1; g_view.sun_az = 0.85f;
    g_view.sun_el = 0.72f; g_view.ray_stride = 6; g_view.exposure = 1.18f;

    nr_default_cfg(&g_nrcfg);
    g_nrcfg.n_rx = 2; g_nrcfg.n_layers = 1; g_nrcfg.snr_db = 12.0;
    g_nrcfg.ce_mode = NR_CE_DFT; g_nrcfg.ne_mode = NR_NE_NR_BB;
    g_nrcfg.harq_mode = NR_HARQ_IR; g_nrcfg.max_retx = 4; g_nrcfg.ldpc_q_bits = 6;

    ShowWindow(g_hw, show);
    UpdateWindow(g_hw);
    regen_scene(false);

    LARGE_INTEGER freq, t0, t1;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&t0);

    MSG m;
    while (g_running) {
        while (PeekMessageW(&m, nullptr, 0, 0, PM_REMOVE)) {
            if (m.message == WM_QUIT) { g_running = false; break; }
            TranslateMessage(&m);
            DispatchMessageW(&m);
        }
        if (!g_running) break;
        QueryPerformanceCounter(&t1);
        g_time = (float)((double)(t1.QuadPart - t0.QuadPart) / (double)freq.QuadPart);

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplWin32_NewFrame();
        ImGui::NewFrame();

        draw_studio_ui();

        ImGui::Render();
        glViewport(0, 0, g_w, g_h);
        glClearColor(0.043f, 0.055f, 0.086f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        SwapBuffers(g_dc);
        Sleep(1);
    }

    g_cancel = 1; g_ib = 1;
    if (g_sim_th)  { WaitForSingleObject(g_sim_th, 3000); CloseHandle(g_sim_th); }
    if (g_sinr_th) { WaitForSingleObject(g_sinr_th, 3000); CloseHandle(g_sinr_th); }
    if (g_nr_th)   { WaitForSingleObject(g_nr_th, 3000); CloseHandle(g_nr_th); }
    if (g_sim)  rt3_destroy(g_sim);
    if (g_work) rt3_destroy(g_work);
    interf_free(&g_int);
    if (g_ofdm.nsc > 0 || g_ofdm.snr_db) phy_ofdm_free(&g_ofdm);
    if (g_fbo_tex) glDeleteTextures(1, &g_fbo_tex);
    if (g_fbo_rbo) glDeleteTextures(1, &g_fbo_rbo);
    if (g_fbo)     glDeleteFramebuffers(1, &g_fbo);
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplWin32_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
    render_free();
    scene_free(&g_sc);
    wglMakeCurrent(nullptr, nullptr);
    wglDeleteContext(g_rc);
    ReleaseDC(g_hw, g_dc);
    return 0;
}
