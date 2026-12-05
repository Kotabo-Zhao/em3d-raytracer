/*
 * studio_app.cpp — EM3D × NR-PHY 统一全链路一体化原生桌面工作台
 * 零独立实验页，将三维电磁射线追踪与 5G NR 融合基带全部 8 个算法环节
 * 实时可视化融入同一个主工作台面板 (Dear ImGui + ImPlot + OpenGL 3.3 PBR FBO)
 */
#define WIN32_LEAN_AND_MEAN
#include "gui_port.h"   /* Windows: windows.h/commdlg/dwmapi; Linux/macOS: POSIX 适配 (P8) */
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <vector>
#include <algorithm>

#include "imgui.h"
#ifdef _WIN32
#include "imgui_impl_win32.h"
#else
#include "imgui_impl_glfw.h"
#endif
#include "imgui_impl_opengl3.h"
#include "implot.h"

extern "C" {
#include "glcore.h"
#include "gpu_compute.hpp"
#include "gfx.h"
#include "render.h"
#include "em3d/scene.h"
#include "em3d/rt3.h"
#include "em3d/channel.h"
#include "em3d/chan38901.h"
#include "em3d/interf.h"
#include "em3d/models.h"
#include "em3d/phy_legacy.h"
#include "em3d/nr_phy.h"
#include "em3d/nr_rf.h"
#include "em3d/nr_sls.h"
#include "em3d/fxp.h"
#include "em3d/math3.h"
#include "em3d/nr_ic_audit.h"
#include "em3d/pdcch_rx.h"
}

#ifdef _WIN32
extern IMGUI_IMPL_API LRESULT ImGui_ImplWin32_WndProcHandler(HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam);
#endif

#define WM_APP_DONE (WM_APP + 1)
#define WM_APP_SINR (WM_APP + 2)
#define WM_APP_NR   (WM_APP + 3)

/* ==================== 全局状态 ==================== */
static HWND  g_hw = nullptr;
#ifdef _WIN32
static HDC   g_dc = nullptr;
static HGLRC g_rc = nullptr;
#endif
static int   g_w = 1680, g_h = 980;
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

/* 6 种传播机制任意组合 */
static bool g_p_los = true, g_p_ref1 = true, g_p_ref2 = true;
static bool g_p_trans = true, g_p_diff = true, g_p_scat = true;

static int      g_rxmode = 1;     /* 0=路径 1=网格热图 */
static int      g_res = 72;
static int      g_model = 1;      /* 3GPP UMa */
static int      g_pl38_scen = 0;  /* PL 对照图: TR 38.901 场景 (UMa/UMi/RMa/InH) */
static int      g_chan_src = 0;   /* 链路仿真信道源: 0 = 射线追踪探针, 1..10 = TR 38.901 tdl-a..e / cdl-a..e */
static float    g_chan_ds_ns = 300.0f;
static bool     g_model_los = false;
static PathList g_probe;
/* 3D 真实邻区干扰基站 (射线追踪物理 AoA -> R_nn 色噪椭圆实时联动) */
static bool      g_interf_bs_en = false;
static bool      g_gpu_accel_en = false;
static V3        g_interf_bs    = { 195.0f, 185.0f, 22.0f };
static PathList  g_interf_probe;
static int       g_fault_preset_idx = 0;
static ChanStats g_cst;
static bool     g_has_probe = false;
static float    g_cir_tau[128], g_cir_pdb[128];
static int      g_cir_n = 0;
static float    g_cfr_mag[64], g_cfr_phase[64], g_cfr_x[64];
static V3       g_ra, g_rb;
static float    g_time = 0.0f;
static char     g_status[256] = "就绪 · 全链路实时联动中";

/* RF 底部面板内联视图切换 */
static int g_rf_left_mode = 0;  /* 0: CIR时延谱  1: PL路径损耗  2: 多站SINR CDF */
static int g_rf_right_mode = 0; /* 0: 宽带CFR幅相  1: 多径路径明细表 */
static int  g_vp_click_mode = 0; /* 0: 拖动视角  1: 点击放TX  2: 点击放RX */
static bool g_only_rx_rays  = true; /* 默认开启: 仅筛选显示 TX->RX 之间的到达射线并标记 */
static bool g_show_path_lbl = true; /* 在 3D 视口标注主多径编号、传播机制、时延与功率 */
static int g_stg3_view = 0; /* 0: |H|真值vs估计  1: DFT时域CIR */
static int g_stg4_view = 0; /* 0: 逐RB噪声柱图  1: 14符号×PRB资源栅格 */
static int g_stg5_view = 0; /* 0: 均衡后星座  1: 均衡前星座  2: 逐SC SINR */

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

/* 5G NR 融合基带全链路 + PDCCH 实时状态 */
static NrCfg    g_nrcfg;
static NrResult g_nr;
static bool     g_nr_ok = false;
static uint32_t g_nr_gen = 0; /* 主仿真结果版本号，用于实验室与教学模式自动实时同步 */
static int      g_nr_ntb = 4;
static volatile LONG g_nr_busy = 0;
static int      g_pdcch_rnti = 1;
static int      g_pdcch_yp = 39827, g_pdcch_uniq = 7, g_pdcch_saved = 1;
static int      g_pdcch_cce_hits[48] = {0};
static float    g_sc_x[128];

/* A/B 基准快照并排对比 + 多帧轨迹演进历史 */
struct BaselineSnap {
    bool   valid = false;
    double sinr = 0.0, nmse = 0.0, tput = 0.0, evm = 0.0, bler = 0.0, gops = 0.0;
    int    ri = 1, pmi = 0, cqi = 0;
    char   label[64] = "";
};
static BaselineSnap g_baseA;
static bool         g_show_ab_card = false;
static uint32_t     g_traj_last_gen = 0;
static int          g_traj_n = 0;
static float        g_traj_x[64], g_traj_sinr[64], g_traj_tput[64], g_traj_cqi[64], g_traj_pmi[64], g_traj_harq[64];

static void capture_baseline_a() {
    NrHwPpa ppa; nr_estimate_hw_ppa(&g_nrcfg, &g_nr, &ppa);
    g_baseA.valid = true;
    g_baseA.sinr  = g_nr_ok ? g_nr.post_sinr_db : 0.0;
    g_baseA.nmse  = g_nr_ok ? g_nr.ce_mse_db : 0.0;
    g_baseA.tput  = g_nr_ok ? g_nr.throughput_mbps : 0.0;
    g_baseA.evm   = g_nr_ok ? g_nr.evm_pct : 0.0;
    g_baseA.bler  = g_nr_ok ? g_nr.bler : 0.0;
    g_baseA.ri    = g_nr_ok ? g_nr.csi_ri : 1;
    g_baseA.pmi   = g_nr_ok ? g_nr.csi_pmi : 0;
    g_baseA.cqi   = g_nr_ok ? g_nr.csi_cqi : 0;
    g_baseA.gops  = ppa.gops_total;
    snprintf(g_baseA.label, sizeof(g_baseA.label), "%s %dx%d %s/%s",
             g_nrcfg.rat_mode ? "LTE" : "NR", g_nrcfg.n_rx, g_nr.n_layers_used > 0 ? g_nr.n_layers_used : g_nrcfg.n_layers,
             g_nrcfg.mrc_en ? "MRC" : "IRC", g_nrcfg.ce_mode == NR_CE_LMMSE ? "LMMSE" : (g_nrcfg.ce_mode == NR_CE_DFT ? "DFT" : "LS"));
}

/* ==================== 窗口自适应缩放、持续通信仿真与全链路公式数据流状态 ==================== */
static float g_ui_scale = 1.0f;
static float g_applied_scale = -1.0f;
ImFont *g_math_font = nullptr;           /* 20px 高清正体衬线数学字体 */
ImFont *g_math_italic_font = nullptr;    /* 20px 高清斜体衬线数学字体 */
ImFont *g_math_font_sm = nullptr;        /* 14px 高清小号正体数学字体 (上下标专用) */
ImFont *g_math_italic_font_sm = nullptr; /* 14px 高清小号斜体数学字体 */
static inline float S(float px) { return px * g_ui_scale; }

static bool   g_show_flow_map   = false; /* 全链路公式与数据流向串联图独立视窗 */
static int    g_flow_sel_node   = 1;     /* 1..9 当前点击选中的链路节点 */

static bool   g_live_sim        = false; /* 持续实时通信仿真开关 */
static bool   g_live_move_ue    = false; /* 持续仿真时同步沿道路移动 UE */
static int    g_live_rate_idx   = 3;     /* 0:5Hz 1:10Hz 2:20Hz 3:30Hz 4:60Hz 5:100Hz 6:MAX */
static float  g_live_accum      = 0.0f;
static float  g_live_hz_win_t   = 0.0f;
static int    g_live_hz_win_n   = 0;
static float  g_live_meas_hz    = 0.0f;
static int    g_live_slots      = 0;
static int    g_live_crc_pass   = 0;
static int    g_live_pdcch_pass = 0;
static double g_live_bits_total = 0.0;
static double g_live_tput_sum   = 0.0;
static double g_live_sinr_sum   = 0.0;
#define LIVE_HIST_CAP 400
static int    g_live_hist_n     = 0;
static float  g_live_slot_x[LIVE_HIST_CAP]    = {0};
static float  g_live_sinr[LIVE_HIST_CAP]      = {0};
static float  g_live_tput[LIVE_HIST_CAP]      = {0};
static float  g_live_bler_ma[LIVE_HIST_CAP]   = {0};
static float  g_live_cfo_res[LIVE_HIST_CAP]   = {0};
static float  g_live_sto_res[LIVE_HIST_CAP]   = {0};

static void reset_live_stats() {
    g_live_slots = 0;
    g_live_crc_pass = 0;
    g_live_pdcch_pass = 0;
    g_live_bits_total = 0.0;
    g_live_tput_sum = 0.0;
    g_live_sinr_sum = 0.0;
    g_live_hist_n = 0;
}

static void push_live_sample(const NrResult &r) {
    g_live_slots++;
    if (r.crc_ok) g_live_crc_pass++;
    if (r.pdcch_crc_ok) g_live_pdcch_pass++;
    if (r.crc_ok) g_live_bits_total += (double)r.tbs;
    g_live_tput_sum += r.throughput_mbps;
    g_live_sinr_sum += r.post_sinr_db;
    float bler_cur = 1.0f - (float)g_live_crc_pass / (float)g_live_slots;
    if (g_live_hist_n < LIVE_HIST_CAP) {
        int i = g_live_hist_n++;
        g_live_slot_x[i]  = (float)g_live_slots;
        g_live_sinr[i]    = (float)r.post_sinr_db;
        g_live_tput[i]    = (float)r.throughput_mbps;
        g_live_bler_ma[i] = bler_cur;
        g_live_cfo_res[i] = fabsf(r.cfo_res_hz);
        g_live_sto_res[i] = fabsf(r.sto_res_samp);
    } else {
        memmove(g_live_slot_x,  g_live_slot_x + 1,  (LIVE_HIST_CAP - 1) * sizeof(float));
        memmove(g_live_sinr,    g_live_sinr + 1,    (LIVE_HIST_CAP - 1) * sizeof(float));
        memmove(g_live_tput,    g_live_tput + 1,    (LIVE_HIST_CAP - 1) * sizeof(float));
        memmove(g_live_bler_ma, g_live_bler_ma + 1, (LIVE_HIST_CAP - 1) * sizeof(float));
        memmove(g_live_cfo_res, g_live_cfo_res + 1, (LIVE_HIST_CAP - 1) * sizeof(float));
        memmove(g_live_sto_res, g_live_sto_res + 1, (LIVE_HIST_CAP - 1) * sizeof(float));
        int i = LIVE_HIST_CAP - 1;
        g_live_slot_x[i]  = (float)g_live_slots;
        g_live_sinr[i]    = (float)r.post_sinr_db;
        g_live_tput[i]    = (float)r.throughput_mbps;
        g_live_bler_ma[i] = bler_cur;
        g_live_cfo_res[i] = fabsf(r.cfo_res_hz);
        g_live_sto_res[i] = fabsf(r.sto_res_samp);
    }
}

/* ==================== 主题配置 (支持窗口自适应缩放) ==================== */
static void apply_studio_theme(bool dark) {
    ImGuiStyle &st = ImGui::GetStyle();
    float sc = g_ui_scale;
    st.WindowPadding     = ImVec2(9.0f * sc, 7.0f * sc);
    st.FramePadding      = ImVec2(8.0f * sc, 4.5f * sc);
    st.CellPadding       = ImVec2(6.0f * sc, 4.0f * sc);
    st.ItemSpacing       = ImVec2(7.0f * sc, 5.5f * sc);
    st.ItemInnerSpacing  = ImVec2(5.0f * sc, 4.0f * sc);
    st.ScrollbarSize     = 12.0f * sc;
    st.GrabMinSize       = 10.0f * sc;
    st.WindowRounding    = 8.0f * sc;
    st.ChildRounding     = 8.0f * sc;
    st.FrameRounding     = 6.0f * sc;
    st.PopupRounding     = 6.0f * sc;
    st.ScrollbarRounding = 6.0f * sc;
    st.GrabRounding      = 6.0f * sc;
    st.TabRounding       = 6.0f * sc;
    st.WindowBorderSize  = 1.0f;
    st.ChildBorderSize   = 1.0f;
    st.FrameBorderSize   = 1.0f;

    ImGui::GetIO().FontGlobalScale = sc * (16.0f / 24.0f);
    g_applied_scale = sc;

    ImVec4 *c = st.Colors;
    if (dark) {
        ImGui::StyleColorsDark();
        c[ImGuiCol_WindowBg]         = ImVec4(0.028f, 0.041f, 0.075f, 1.00f);
        c[ImGuiCol_ChildBg]          = ImVec4(0.055f, 0.078f, 0.128f, 0.98f);
        c[ImGuiCol_PopupBg]          = ImVec4(0.068f, 0.095f, 0.155f, 0.98f);
        c[ImGuiCol_Border]           = ImVec4(0.145f, 0.215f, 0.335f, 0.72f);
        c[ImGuiCol_FrameBg]          = ImVec4(0.082f, 0.114f, 0.184f, 1.00f);
        c[ImGuiCol_FrameBgHovered]   = ImVec4(0.118f, 0.165f, 0.260f, 1.00f);
        c[ImGuiCol_FrameBgActive]    = ImVec4(0.140f, 0.215f, 0.340f, 1.00f);
        c[ImGuiCol_Header]           = ImVec4(0.070f, 0.320f, 0.440f, 0.48f);
        c[ImGuiCol_HeaderHovered]    = ImVec4(0.085f, 0.470f, 0.620f, 0.68f);
        c[ImGuiCol_HeaderActive]     = ImVec4(0.100f, 0.560f, 0.720f, 0.85f);
        c[ImGuiCol_Button]           = ImVec4(0.095f, 0.138f, 0.222f, 1.00f);
        c[ImGuiCol_ButtonHovered]    = ImVec4(0.140f, 0.215f, 0.340f, 1.00f);
        c[ImGuiCol_ButtonActive]     = ImVec4(0.085f, 0.540f, 0.720f, 1.00f);
        c[ImGuiCol_CheckMark]        = ImVec4(0.133f, 0.867f, 0.953f, 1.00f);
        c[ImGuiCol_SliderGrab]       = ImVec4(0.133f, 0.847f, 0.943f, 1.00f);
        c[ImGuiCol_SliderGrabActive] = ImVec4(0.280f, 0.940f, 0.980f, 1.00f);
        c[ImGuiCol_Tab]              = ImVec4(0.068f, 0.095f, 0.155f, 1.00f);
        c[ImGuiCol_TabHovered]       = ImVec4(0.115f, 0.300f, 0.420f, 1.00f);
        c[ImGuiCol_TabSelected]      = ImVec4(0.075f, 0.460f, 0.620f, 1.00f);
        c[ImGuiCol_TitleBg]          = ImVec4(0.042f, 0.062f, 0.105f, 1.00f);
        c[ImGuiCol_TitleBgActive]    = ImVec4(0.065f, 0.115f, 0.195f, 1.00f);
        c[ImGuiCol_Text]             = ImVec4(0.940f, 0.958f, 0.985f, 1.00f);
        c[ImGuiCol_TextDisabled]     = ImVec4(0.540f, 0.615f, 0.725f, 1.00f);

        ImPlot::StyleColorsDark();
        ImPlotStyle &ps = ImPlot::GetStyle();
        ps.Colors[ImPlotCol_FrameBg]    = ImVec4(0.024f, 0.036f, 0.062f, 1.00f);
        ps.Colors[ImPlotCol_PlotBg]     = ImVec4(0.024f, 0.036f, 0.062f, 1.00f);
        ps.Colors[ImPlotCol_PlotBorder] = ImVec4(0.155f, 0.220f, 0.335f, 0.78f);
        ps.PlotPadding  = ImVec2(6.0f * sc, 6.0f * sc);
        ps.LabelPadding = ImVec2(3.5f * sc, 3.5f * sc);
    } else {
        ImGui::StyleColorsLight();
        c[ImGuiCol_WindowBg]    = ImVec4(0.948f, 0.958f, 0.976f, 1.00f);
        c[ImGuiCol_ChildBg]     = ImVec4(1.000f, 1.000f, 1.000f, 1.00f);
        c[ImGuiCol_Border]      = ImVec4(0.790f, 0.830f, 0.890f, 1.00f);
        c[ImGuiCol_TabSelected] = ImVec4(0.020f, 0.520f, 0.780f, 0.22f);
        ImPlot::StyleColorsLight();
    }
#ifdef _WIN32
    if (g_hw) {
        BOOL dm = dark ? TRUE : FALSE;
        DwmSetWindowAttribute(g_hw, 20, &dm, sizeof(dm));
    }
#endif
}

static void update_ui_scale() {
    float sx = (float)g_w / 1680.0f;
    float sy = (float)g_h / 980.0f;
    float s = std::min(sx, sy);
    if (s < 0.78f) s = 0.78f;
    if (s > 1.85f) s = 1.85f;
    g_ui_scale = s;
    if (fabsf(g_ui_scale - g_applied_scale) > 0.015f) {
        apply_studio_theme(g_dark_theme);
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

/* ==================== 物理与全链路联动 ==================== */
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
    g_cam.dist   = S * 1.12f;
    g_cam.yaw    = 0.72f;
    g_cam.pitch  = 0.62f;
    g_cam.fov    = 0.82f;
}

static void rebuild_cfr() {
    float hI[64] = {0}, hQ[64] = {0};
    if (g_has_probe && g_probe.n > 0)
        chan_cfr(&g_probe, 64, 30e3, g_nrcfg.remove_tau0, 1, hI, hQ);
    for (int k = 0; k < 64; k++) {
        g_cfr_x[k] = (float)(k - 32) * 0.03f;
        float mag = hypotf(hI[k], hQ[k]);
        g_cfr_mag[k] = 20.0f * log10f(mag > 1e-4f ? mag : 1e-4f);
        g_cfr_phase[k] = atan2f(hQ[k], hI[k]);
    }
}

static void compute_pdcch_live() {
    g_pdcch_yp = pdcch_hash_y(0, g_pdcch_rnti, 0);
    PdcchCoreset cst = { 0, 48, 1, 2, 0, 2, 0 };
    PdcchCandi cands[5] = {};
    int als[5] = { 1, 1, 2, 2, 4 };
    memset(g_pdcch_cce_hits, 0, sizeof(g_pdcch_cce_hits));
    for (int i = 0; i < 5; i++) {
        cands[i].al = als[i]; cands[i].m_idx = i % 2; cands[i].m_max = 2;
        cands[i].cce_start = pdcch_candi_cce_start(cst.n_cce, als[i], cands[i].m_idx, cands[i].m_max, g_pdcch_yp, 0);
        for (int k = 0; k < als[i]; k++) {
            int idx = (cands[i].cce_start + k) % 48;
            if (idx >= 0 && idx < 48) g_pdcch_cce_hits[idx]++;
        }
    }
    PdcchCceEntry tbl[PDCCH_MAX_CCE];
    g_pdcch_saved = 0;
    g_pdcch_uniq = pdcch_build_non_ovlp_cce(&cst, cands, 5, tbl, &g_pdcch_saved);
}

struct NrJob {
    NrCfg    cfg;
    PathList pl;
    int      n_tb;
    NrResult res;
    int      ok;
};

static DWORD WINAPI nr_worker(LPVOID p) {
    NrJob *j = (NrJob *)p;
    j->ok = (nr_run_avg(&j->cfg, j->pl.n > 0 ? &j->pl : nullptr, j->n_tb, &j->res) == 0);
    PostMessageW(g_hw, WM_APP_NR, (WPARAM)j, 0);
    return 0;
}

static void start_nr() {
    compute_pdcch_live();
    if (g_nr_busy) return;
    NrJob *j = (NrJob *)calloc(1, sizeof(NrJob));
    if (!j) return;
    j->cfg  = g_nrcfg;
    j->n_tb = g_nr_ntb;
    if (g_chan_src > 0) {   /* TR 38.901 统计信道 (与 CLI --chan tdl-x/cdl-x 同一函数) */
        static const char *const nm[10] = { "tdl-a", "tdl-b", "tdl-c", "tdl-d", "tdl-e", "cdl-a", "cdl-b", "cdl-c", "cdl-d", "cdl-e" };
        c38_make_pathlist(nm[(g_chan_src - 1) % 10], g_chan_ds_ns, g_cfg.freq_ghz > 0 ? g_cfg.freq_ghz : 3.5, g_nrcfg.seed, &j->pl);
    } else if (g_has_probe && g_probe.n > 0) j->pl = g_probe;
    g_nr_busy = 1;
    if (g_nr_th) { CloseHandle(g_nr_th); g_nr_th = nullptr; }
    g_nr_th = CreateThread(nullptr, 4 * 1024 * 1024, nr_worker, j, 0, nullptr);
    if (!g_nr_th) { g_nr_busy = 0; free(j); }
}

static bool g_map_edit_mode = false; /* ① 场景与信道 内置 查看/编辑地图 切换 (消灭隐藏第6工作区) */

static void run_probe_at(V3 rx) {
    g_rb = rx;
    sync_prop_mask();
    memset(&g_probe, 0, sizeof(g_probe));
    if (g_chan_src > 0) {
        static const char *c38_names[8] = { "", "tdl-a", "tdl-b", "tdl-c", "tdl-d", "tdl-e", "cdl-c", "cdl-d" };
        int ci = (g_chan_src >= 1 && g_chan_src <= 7) ? g_chan_src : 3;
        c38_make_pathlist(c38_names[ci], (double)g_chan_ds_ns, (double)g_cfg.freq_ghz, g_nrcfg.seed ? g_nrcfg.seed : 2026ULL, &g_probe);
        g_probe.rx = rx;
    } else if (g_cfg.prop_mask != 0) {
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
    if (g_interf_bs_en && g_cfg.prop_mask != 0) {
        Rt3Cfg ic = g_cfg;
        ic.tx = g_interf_bs;
        if (ic.nrays > 2000) ic.nrays = 2000;
        memset(&g_interf_probe, 0, sizeof(g_interf_probe));
        rt3_probe(&g_sc, &ic, rx, &g_interf_probe);
        if (g_interf_probe.n > 0) {
            g_nrcfg.interf_aoa_rad = (double)g_interf_probe.p[0].aoa_az;
            double inr_phys = g_has_probe ? (g_interf_probe.total_dbm - g_probe.total_dbm + 10.0) : 10.0;
            if (inr_phys < -5.0) inr_phys = -5.0;
            if (inr_phys > 22.0) inr_phys = 22.0;
            g_nrcfg.interf_inr_db = inr_phys;
            g_nrcfg.interf_rb_start = -1;
        }
    }
    rebuild_cfr();
    start_nr();
}

static DWORD WINAPI sim_worker(LPVOID p) {
    double t0 = em3d_time_ms();
    rt3_run((Rt3 *)p, &g_cancel);
    g_gpu.last_cpu_ms = em3d_time_ms() - t0;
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
    if (g_gpu_accel_en && g_gpu.available) {
        if (gpu_run_rt3(&g_sc, &g_cfg, rt3_rx(r))) {
            g_work = r; g_busy = 1;
            snprintf(g_status, sizeof(g_status), "GPU 加速覆盖完成 (%.2f ms | %s)", g_gpu.last_gpu_ms, g_gpu.renderer);
            PostMessageW(g_hw, WM_APP_DONE, 0, 0);
            return;
        }
    }
    g_work = r; g_cancel = 0; g_busy = 1;
    snprintf(g_status, sizeof(g_status), "3D 射线追踪计算中...");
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
        j->sites[i].pos = g_cfg.tx; j->sites[i].freq_ghz = g_cfg.freq_ghz;
        j->sites[i].tx_dbm = g_cfg.tx_dbm; j->sites[i].tx_gain = g_cfg.tx_gain; j->sites[i].id = i;
        if (i > 0) {
            float ang = (float)(i - 1) * 6.2831853f / (float)(j->nsite > 1 ? j->nsite - 1 : 1);
            j->sites[i].pos = v3(cx + R * cosf(ang), cy + R * sinf(ang), g_cfg.tx.z);
            j->sites[i].tx_dbm = g_cfg.tx_dbm - g_site_off;
        }
    }
    g_ib = 1;
    snprintf(g_status, sizeof(g_status), "多站 SINR 计算中...");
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
    snprintf(g_status, sizeof(g_status), "已导出 CSV");
}

/* ==================== UI 辅助组件 ==================== */
static void kpi_badge(const char *label, const char *val, ImVec4 col, const char *delta = nullptr, bool delta_good = true) {
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    float w = std::max(S(60.0f), ImGui::GetContentRegionAvail().x);
    float lh = ImGui::GetTextLineHeightWithSpacing();
    float h = lh * 2.0f + S(8.0f);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImU32 bg = g_dark_theme ? IM_COL32(10, 16, 28, 235) : IM_COL32(246, 249, 253, 255);
    ImU32 bd = g_dark_theme ? IM_COL32(34, 52, 82, 200) : IM_COL32(205, 216, 230, 255);
    ImU32 ac = ImGui::ColorConvertFloat4ToU32(col);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), bg, S(6.0f));
    dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), bd, S(6.0f), 0, 1.0f);
    dl->AddRectFilled(ImVec2(p0.x + 1.0f, p0.y + S(5.0f)), ImVec2(p0.x + S(3.5f), p0.y + h - S(5.0f)), ac, S(2.0f));

    ImGui::Dummy(ImVec2(w, h));
    dl->PushClipRect(ImVec2(p0.x + S(6.0f), p0.y + S(2.0f)), ImVec2(p0.x + w - S(4.0f), p0.y + h - S(2.0f)), true);
    ImU32 c_lbl = ImGui::GetColorU32(ImGuiCol_TextDisabled);
    dl->AddText(ImVec2(p0.x + S(9.0f), p0.y + S(4.0f)), c_lbl, label);
    char full_v[80];
    if (delta && delta[0]) snprintf(full_v, sizeof(full_v), "%s (%s)", val, delta);
    else snprintf(full_v, sizeof(full_v), "%s", val);
    ImU32 c_val = (delta && delta[0])
        ? ImGui::ColorConvertFloat4ToU32(delta_good ? ImVec4(0.18f, 0.90f, 0.62f, 1.0f) : ImVec4(0.98f, 0.35f, 0.42f, 1.0f))
        : ac;
    dl->AddText(ImVec2(p0.x + S(9.0f), p0.y + S(4.0f) + lh), c_val, full_v);
    dl->PopClipRect();
    if (ImGui::IsItemHovered()) {
        ImGui::BeginTooltip();
        ImGui::Text("%s: %s", label, full_v);
        ImGui::EndTooltip();
    }
}

static bool prop_toggle_pill(const char *label, bool *v, ImVec4 col) {
    ImGui::PushStyleColor(ImGuiCol_Button, *v ? ImVec4(col.x * 0.30f, col.y * 0.30f, col.z * 0.30f, 1.0f) : ImVec4(0.08f, 0.10f, 0.15f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_Border, *v ? col : ImVec4(0.18f, 0.23f, 0.32f, 0.8f));
    ImGui::PushStyleColor(ImGuiCol_Text,   *v ? ImVec4(0.96f, 0.98f, 1.0f, 1.0f) : ImVec4(0.48f, 0.54f, 0.64f, 1.0f));
    bool clicked = ImGui::Button(label, ImVec2(-1, 0));
    ImGui::PopStyleColor(3);
    if (clicked) { *v = !*v; return true; }
    return false;
}


static int g_formula_stage = 0; /* 0=关闭, 1..8=实时公式与中间变量透视浮窗 */
#include "latex_math.hpp"

/* 紧凑行内 LaTeX 2D 公式条 (用于主界面 8 大模块卡片标题下方，取代旧纯文本公式) */
static void draw_formula_line(const char *tex) {
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p = ImGui::GetCursorScreenPos();
    float sz = S(16.5f);
    ImU32 col = g_dark_theme ? IM_COL32(115, 226, 252, 255) : IM_COL32(12, 95, 165, 255);
    latex_math::Metrics m = latex_math::measure_tex(tex, sz, true);
    float h = std::max(S(20.0f), m.asc + m.desc + S(4.0f));
    float axis_y = p.y + m.asc + S(2.0f);
    latex_math::draw_tex_at(dl, p.x + S(2.0f), axis_y, sz, col, tex, true);
    ImGui::Dummy(ImVec2(std::max(S(16.0f), m.w + S(6.0f)), h));
}

/* 2D 方括号 2×2 复数矩阵渲染器 (左侧名称支持完整 LaTeX 排版) */
static void draw_math_mat2(const char *latex_name, const char *c00, const char *c01, const char *c10, const char *c11) {
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p = ImGui::GetCursorScreenPos();
    float nsz = S(16.5f);
    float csz = S(15.0f);
    ImFont *mf = g_math_font ? g_math_font : ImGui::GetFont();
    latex_math::Metrics nm = latex_math::measure_tex(latex_name, nsz, true);
    float w0 = std::max(mf->CalcTextSizeA(csz, FLT_MAX, 0.0f, c00).x, mf->CalcTextSizeA(csz, FLT_MAX, 0.0f, c10).x) + S(16.0f);
    float w1 = std::max(mf->CalcTextSizeA(csz, FLT_MAX, 0.0f, c01).x, mf->CalcTextSizeA(csz, FLT_MAX, 0.0f, c11).x) + S(10.0f);
    float row_h = csz + S(6.0f);
    float mh = row_h * 2.0f + S(8.0f);
    float mx = p.x + nm.w + S(8.0f);
    float mw = w0 + w1 + S(16.0f);
    ImU32 brk = g_dark_theme ? IM_COL32(72, 220, 248, 230) : IM_COL32(18, 96, 168, 230);
    ImU32 c_lbl = g_dark_theme ? IM_COL32(232, 240, 250, 255) : IM_COL32(22, 34, 54, 255);
    ImU32 c_diag = g_dark_theme ? IM_COL32(125, 225, 250, 255) : IM_COL32(12, 92, 160, 255);
    ImU32 c_off  = g_dark_theme ? IM_COL32(250, 185, 80, 255)  : IM_COL32(185, 95, 16, 255);

    latex_math::draw_tex_at(dl, p.x, p.y + mh * 0.5f, nsz, c_lbl, latex_name, true);
    /* 左方括号 */
    dl->AddLine(ImVec2(mx, p.y), ImVec2(mx, p.y + mh), brk, 1.6f);
    dl->AddLine(ImVec2(mx, p.y), ImVec2(mx + S(6.0f), p.y), brk, 1.6f);
    dl->AddLine(ImVec2(mx, p.y + mh), ImVec2(mx + S(6.0f), p.y + mh), brk, 1.6f);
    /* 右方括号 */
    dl->AddLine(ImVec2(mx + mw, p.y), ImVec2(mx + mw, p.y + mh), brk, 1.6f);
    dl->AddLine(ImVec2(mx + mw - S(6.0f), p.y), ImVec2(mx + mw, p.y), brk, 1.6f);
    dl->AddLine(ImVec2(mx + mw - S(6.0f), p.y + mh), ImVec2(mx + mw, p.y + mh), brk, 1.6f);

    dl->AddText(mf, csz, ImVec2(mx + S(8.0f), p.y + S(4.0f)),             c_diag, c00);
    dl->AddText(mf, csz, ImVec2(mx + S(8.0f) + w0, p.y + S(4.0f)),        c_off,  c01);
    dl->AddText(mf, csz, ImVec2(mx + S(8.0f), p.y + S(4.0f) + row_h),     c_off,  c10);
    dl->AddText(mf, csz, ImVec2(mx + S(8.0f) + w0, p.y + S(4.0f) + row_h),c_diag, c11);
    ImGui::Dummy(ImVec2(nm.w + mw + S(16.0f), mh + S(6.0f)));
}

/* LaTeX 独立学术公式盒: 接收标准 LaTeX 表达式，自动依据 AST 计算盒高，支持右对齐编号与实时数值代入胶囊 */
static void draw_latex_eq_box(const char *eq_no, const char *tex, const char *live_val = "") {
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    float box_w = std::max(S(240.0f), ImGui::GetContentRegionAvail().x);
    float fsz = S(20.0f);
    latex_math::Metrics m = latex_math::measure_tex(tex, fsz, false);

    float eq_no_w = (eq_no && eq_no[0]) ? (ImGui::CalcTextSize(eq_no).x + S(18.0f)) : S(12.0f);
    bool has_live = (live_val && live_val[0]);
    ImVec2 vsz = has_live ? ImGui::CalcTextSize(live_val) : ImVec2(0, 0);
    float live_need = has_live ? (vsz.x + S(26.0f)) : 0.0f;

    /* 若公式过宽，先自动微缩字号以防溢出，再决定 live_val 放同行右侧还是自动折到第二行 */
    float avail_eq_w = box_w - S(26.0f) - eq_no_w;
    if (m.w > avail_eq_w && m.w > 1.0f) {
        float ratio = std::max(0.60f, avail_eq_w / m.w);
        fsz *= ratio;
        m = latex_math::measure_tex(tex, fsz, false);
    }
    bool live_inline = has_live && (S(16.0f) + m.w + S(14.0f) + live_need <= box_w - eq_no_w);
    float pad_y = S(9.0f);
    float eq_h = std::max(S(36.0f), m.asc + m.desc + pad_y * 2.0f);
    float extra_h = (has_live && !live_inline) ? (vsz.y + S(12.0f)) : 0.0f;
    float box_h = eq_h + extra_h;

    ImU32 bg     = g_dark_theme ? IM_COL32(10, 17, 31, 245)  : IM_COL32(246, 249, 254, 255);
    ImU32 bd     = g_dark_theme ? IM_COL32(42, 72, 114, 210) : IM_COL32(190, 206, 226, 255);
    ImU32 accent = IM_COL32(56, 218, 245, 235);
    ImU32 c_math = g_dark_theme ? IM_COL32(246, 250, 255, 255) : IM_COL32(12, 28, 56, 255);

    dl->AddRectFilled(p0, ImVec2(p0.x + box_w, p0.y + box_h), bg, S(6.0f));
    dl->AddRect(p0, ImVec2(p0.x + box_w, p0.y + box_h), bd, S(6.0f));
    dl->AddRectFilled(ImVec2(p0.x + 1.0f, p0.y + S(5.0f)), ImVec2(p0.x + S(4.0f), p0.y + box_h - S(5.0f)), accent, S(2.0f));

    float cx = p0.x + S(16.0f);
    float axis_y = p0.y + pad_y + m.asc;
    dl->PushClipRect(ImVec2(p0.x + S(8.0f), p0.y + S(2.0f)), ImVec2(p0.x + box_w - eq_no_w, p0.y + eq_h), true);
    latex_math::draw_tex_at(dl, cx, axis_y, fsz, c_math, tex, false);
    dl->PopClipRect();

    if (has_live) {
        float vx = live_inline ? (cx + m.w + S(14.0f)) : (p0.x + S(18.0f));
        float vy = live_inline ? (axis_y - vsz.y * 0.5f) : (p0.y + eq_h + S(2.0f));
        dl->AddRectFilled(ImVec2(vx - S(6), vy - S(2.5f)), ImVec2(vx + vsz.x + S(6), vy + vsz.y + S(2.5f)), IM_COL32(16, 185, 129, 36), S(4.0f));
        dl->AddRect(ImVec2(vx - S(6), vy - S(2.5f)), ImVec2(vx + vsz.x + S(6), vy + vsz.y + S(2.5f)), IM_COL32(16, 185, 129, 145), S(4.0f));
        dl->AddText(ImVec2(vx, vy), IM_COL32(62, 235, 165, 255), live_val);
    }
    if (eq_no && eq_no[0]) {
        ImVec2 esz = ImGui::CalcTextSize(eq_no);
        dl->AddText(ImVec2(p0.x + box_w - esz.x - S(12.0f), axis_y - esz.y * 0.5f), IM_COL32(130, 155, 188, 210), eq_no);
    }
    ImGui::Dummy(ImVec2(box_w, box_h + S(4.0f)));
}

static void draw_formula_inspector_window() {
    if (g_formula_stage < 1 || g_formula_stage > 8) return;
    bool open = true;
    ImGui::SetNextWindowSize(ImVec2(S(740.0f), S(480.0f)), ImGuiCond_FirstUseEver);
    const char *titles[9] = {
        "",
        "环节 1 · 3D 电磁射线追踪 (Friis / Fresnel / 多径统计) 公式透视",
        "环节 2 · OFDM 宽带 CFR / CP定时同步 / 盲CFO / ADC 公式透视",
        "环节 3 · ALL RAWCE (Gold / ×181>>8 / 2048-LUT / RSSI) & CE 公式透视",
        "环节 4 · 融合 NE (导频残差 / 滑窗平滑 / 色噪检测 / 2×2 噪声协方差) 公式透视",
        "环节 5 · CTP-MIMO (Cholesky 白化 / 定点指数) & PDS-MIMO (QR / RML) 公式透视",
        "环节 6 · Gray-QAM 折叠 LLR & S(8,3) / Q-bit 定点量化公式透视",
        "环节 7 · HARQ-IR 循环缓冲 & Layered OMS LDPC 伴随式收敛公式透视",
        "环节 8 · PDCCH (OB / Non-ovlp CCE / Candi-ET / Polar De-RM / FA) 公式透视"
    };
    if (ImGui::Begin(titles[g_formula_stage], &open, ImGuiWindowFlags_NoCollapse)) {
        float lam = 0.299792458f / std::max(0.1f, g_cfg.freq_ghz);
        V3 rxp = g_has_probe ? g_probe.rx : g_rb;
        float d3d = ln(sb(rxp, g_cfg.tx));
        float fspl = 20.0f * log10f(std::max(1.0f, 4.0f * 3.14159265f * std::max(1.0f, d3d) / lam));
        char vbuf[128];

        if (g_formula_stage == 1) {
            snprintf(vbuf, sizeof(vbuf), "= %.4f m (f=%.2f GHz)", lam, g_cfg.freq_ghz);
            draw_latex_eq_box("(1.1)", "\\lambda = \\frac{c}{f}", vbuf);
            snprintf(vbuf, sizeof(vbuf), "= %.2f dB (d=%.1f m)", fspl, d3d);
            draw_latex_eq_box("(1.2)", "\\mathrm{PL}_{\\mathrm{FSPL}} = 20 \\log_{10}\\left(\\frac{4\\pi d}{\\lambda}\\right)", vbuf);
            draw_latex_eq_box("(1.3)", "\\Gamma_{\\mathrm{TE}} = \\frac{\\cos\\theta_i - \\sqrt{\\varepsilon_r - \\sin^2\\theta_i}}{\\cos\\theta_i + \\sqrt{\\varepsilon_r - \\sin^2\\theta_i}}", g_cfg.pol ? "当前: TM" : "当前: TE");
            snprintf(vbuf, sizeof(vbuf), "= %.3f MHz (τ_rms=%.2f ns)", g_has_probe ? (double)g_cst.coh_bw_mhz : 0.0, g_has_probe ? (double)g_cst.rms_delay_ns : 0.0);
            draw_latex_eq_box("(1.4)", "B_c \\approx \\frac{1}{5\\,\\tau_{\\mathrm{rms}}}", vbuf);
            ImGui::Separator();
            ImGui::BulletText("传播掩码 = 0x%02X | 有效多径 = %d (%s) | 总接收功率 = %.2f dBm | 角度扩展 σ_θ = %.1f°",
                              g_cfg.prop_mask, g_has_probe ? g_probe.n : 0, (g_has_probe && g_cst.has_los) ? "LOS" : "NLOS",
                              (g_has_probe && isfinite(g_probe.total_dbm)) ? g_probe.total_dbm : -140.0, g_has_probe ? (double)g_cst.ang_spread_deg : 0.0);
        } else if (g_formula_stage == 2) {
            double bw_hz = (double)g_nrcfg.n_prb * 12.0 * g_nrcfg.scs_khz * 1e3;
            double wrap_c = g_nrcfg.remove_tau0 ? 0.0 : (bw_hz * (g_has_probe ? g_probe.tau0_ns * 1e-9 : 0.0));
            draw_latex_eq_box("(2.1)", "H(f_k) = \\sum_{l} \\alpha_l \\, e^{j\\phi_l - j 2\\pi f_k (\\tau_l - \\tau_{\\mathrm{ref}})}");
            snprintf(vbuf, sizeof(vbuf), "= %.1f Hz (v=%.0f km/h)", g_nr.doppler_hz, g_nrcfg.ue_speed_kmh);
            draw_latex_eq_box("(2.2)", "f_d = \\frac{v \\cdot f_c}{c}", vbuf);
            snprintf(vbuf, sizeof(vbuf), "盲估=%.1f Hz | 残余=%+.1f Hz", g_nr.cfo_est_hz, g_nr.cfo_res_hz);
            draw_latex_eq_box("(2.3)", "\\hat{\\Delta f} = \\frac{\\arg\\left(\\sum H_{\\mathrm{sym2}}^* \\cdot H_{\\mathrm{sym1}}\\right)}{2\\pi \\cdot \\Delta t_{\\mathrm{sym}}}", vbuf);
            snprintf(vbuf, sizeof(vbuf), "= %.1f dB (削波 %.2f%%)", g_nr.adc_sqnr_db, g_nr.adc_clip_pct);
            draw_latex_eq_box("(2.4)", "\\mathrm{SQNR}_{\\mathrm{ADC}} = 10 \\log_{10}\\left(\\frac{P_{\\mathrm{sig}}}{\\mathbb{E}\\left[|x - Q_B(x)|^2\\right]}\\right)", vbuf);
            ImGui::Separator();
            ImGui::BulletText("定时同步 remove_tau0=%s | 相位卷绕 N_wrap=%.2f 圈 | OFDM PAPR=%.2f dB | CP峰[%d]=%.3f",
                              g_nrcfg.remove_tau0 ? "开" : "关", wrap_c, g_nr.papr_db, g_nr.sto_cp_peak_idx,
                              g_nr.cp_corr[g_nr.sto_cp_peak_idx >= 0 && g_nr.sto_cp_peak_idx < 64 ? g_nr.sto_cp_peak_idx : 28]);
            ImGui::BulletText("两级CFO: CP粗=%.1fHz | 双DMRS细=%.1fHz | 残余=%+.1fHz || 两级STO: CP粗=%+.1f | DMRS细=%+.2f samp (%.0fns) | 残余=%+.2f",
                              g_nr.cfo_coarse_hz, g_nr.cfo_fine_hz, g_nr.cfo_res_hz,
                              g_nr.sto_coarse_samp, g_nr.sto_fine_samp, g_nr.sto_est_ns, g_nr.sto_res_samp);
        } else if (g_formula_stage == 3) {
            snprintf(vbuf, sizeof(vbuf), "= 0.707031 (误差 -82.4 dB)");
            draw_latex_eq_box("(3.1)", "\\frac{1}{\\sqrt{2}} \\approx \\frac{181}{256} \\quad (\\text{RAWCE 定点 } \\times 181 \\gg 8)", vbuf);
            draw_latex_eq_box("(3.2)", "H_{\\mathrm{raw}}(p) = y(p) \\cdot r^*(p), \\quad \\mathbf{H}_{\\mathrm{LMMSE}} = \\mathbf{R}_{hh}\\left(\\mathbf{R}_{hh} + \\sigma_n^2 \\mathbf{I}\\right)^{-1}\\mathbf{H}_{\\mathrm{LS}}");
            snprintf(vbuf, sizeof(vbuf), "= %.2f dB", g_nr.ce_mse_db);
            draw_latex_eq_box("(3.3)", "\\mathrm{NMSE} = 10 \\log_{10}\\left(\\frac{\\mathbb{E}\\left[|\\hat{H} - H|^2\\right]}{\\mathbb{E}\\left[|H|^2\\right]}\\right)", vbuf);
            ImGui::Separator();
            ImGui::BulletText("Gold c_init = %u (0x%08X) | 导频带内 RSSI = %.2f dBm", g_nr.rawce_cinit, g_nr.rawce_cinit, g_nr.rawce_rssi_dbm);
            ImGui::BulletText("首导频解扰 H_raw[0] = %+.4f %+.4fj  →  CE 滤波后 H_est[0] = %+.4f %+.4fj",
                              g_nr.pil0_raw_re, g_nr.pil0_raw_im, g_nr.pil0_est_re, g_nr.pil0_est_im);
        } else if (g_formula_stage == 4) {
            draw_latex_eq_box("(4.1)", "\\mathbf{n}_p = \\mathbf{H}_{\\mathrm{raw}}(p) - \\mathbf{H}_{\\mathrm{mmse}}(p), \\quad \\mathbf{w}_{\\mathrm{smooth}} = \\frac{1}{6}\\,[1, 2, 2, 1]");
            snprintf(vbuf, sizeof(vbuf), "= %.3f (门限 Th_W = 0.25)", g_nr.ne_rho_off);
            draw_latex_eq_box("(4.2)", "\\rho_{\\mathrm{off}} = \\frac{|R_{01}|}{\\sqrt{R_{00} \\cdot R_{11}}}", vbuf);
            char m00[32], m01[32], m10[32], m11[32];
            snprintf(m00, sizeof(m00), "%.5f", g_nr.ne_rn00);
            snprintf(m01, sizeof(m01), "%+.4f%+.4fj", g_nr.ne_rn01_re, g_nr.ne_rn01_im);
            snprintf(m10, sizeof(m10), "%+.4f%+.4fj", g_nr.ne_rn01_re, -g_nr.ne_rn01_im);
            snprintf(m11, sizeof(m11), "%.5f", g_nr.ne_rn11);
            draw_math_mat2("\\mathbf{R}_{nn}(\\mathrm{RB}_0) =", m00, m01, m10, m11);
            ImGui::Separator();
            ImGui::BulletText("全带色噪声=%s | InterfRBSet 受扰 RB=%d (连续>3自动扩邻域) | 宽带 σ²_hat=%.5f",
                              g_nr.ne_diag.is_wb_colored ? "是" : "否", g_nr.ne_diag.n_interf_rb, g_nr.ne_est_var);
        } else if (g_formula_stage == 5) {
            draw_latex_eq_box("(5.1)", "\\mathbf{R}_{nn} = \\mathbf{L}\\mathbf{L}^H \\Rightarrow \\mathbf{H}_w = \\mathbf{L}^{-1}\\mathbf{H}, \\quad \\mathbf{y}_w = \\mathbf{L}^{-1}\\mathbf{y}");
            char l00[32], l01[32], l10[32], l11[32];
            snprintf(l00, sizeof(l00), "%.4f", g_nr.chol_l00);
            snprintf(l01, sizeof(l01), "0.0000");
            snprintf(l10, sizeof(l10), "%+.4f%+.4fj", g_nr.chol_l10_re, g_nr.chol_l10_im);
            snprintf(l11, sizeof(l11), "%.4f", g_nr.chol_l11);
            draw_math_mat2("\\mathbf{L}_{\\mathrm{Chol}} =", l00, l01, l10, l11);
            draw_latex_eq_box("(5.2)", "\\mathbf{W}_{\\mathrm{IRC}} = \\left(\\mathbf{H}^H \\mathbf{R}_{nn}^{-1} \\mathbf{H} + \\mathbf{I}\\right)^{-1} \\mathbf{H}^H \\mathbf{R}_{nn}^{-1}");
            snprintf(vbuf, sizeof(vbuf), "EVM=%.2f%% | SINR=%.2f dB", g_nr.evm_pct, g_nr.post_sinr_db);
            draw_latex_eq_box("(5.3)", "\\mathrm{EVM} = \\sqrt{\\frac{\\mathbb{E}\\left[|\\hat{s} - s|^2\\right]}{\\mathbb{E}\\left[|s|^2\\right]}}", vbuf);
            ImGui::Separator();
            ImGui::BulletText("信道条件数 κ(H) = %.2f | CTP-MIMO 定点指数追踪: shift_r=%d (偶数), n_exp_hw=%d",
                              g_nr.mimo_cond_num, g_nr.ctp_shift_r, g_nr.ctp_exp_out);
        } else if (g_formula_stage == 6) {
            double q_lim = (g_nrcfg.ldpc_q_bits > 0) ? ((double)((1 << (g_nrcfg.ldpc_q_bits - 1)) - 1) / (double)(1 << g_nrcfg.ldpc_q_frac)) : 16.0;
            snprintf(vbuf, sizeof(vbuf), "E[|LLR|] = %.2f", g_nr.llr_mean_abs);
            draw_latex_eq_box("(6.1)", "\\mathrm{LLR}(b_k) = \\frac{\\min_{s \\in S_1} |r - s|^2 - \\min_{s \\in S_0} |r - s|^2}{2\\,\\sigma_{\\mathrm{axis}}^2}", vbuf);
            snprintf(vbuf, sizeof(vbuf), "限幅 ±%.2f | 截断率=%.1f%%", q_lim, g_nr.llr_clip_pct);
            draw_latex_eq_box("(6.2)", "\\mathrm{LLR}_Q = \\frac{\\clip\\left(\\round(\\mathrm{LLR} \\cdot 2^f),\\; \\pm(2^{B-1}-1)\\right)}{2^f}", vbuf);
            ImGui::Separator();
            ImGui::BulletText("实测 LLR 范围 = [%.2f, %.2f] | 调制 Qm=%d (%dQAM) | Gray-QAM 分段线性折叠",
                              g_nr.llr_min, g_nr.llr_max, g_nr.qm, 1 << g_nr.qm);
        } else if (g_formula_stage == 7) {
            draw_latex_eq_box("(7.1)", "\\mathrm{LLR}_{\\mathrm{cb}}[n] \\leftarrow \\mathrm{LLR}_{\\mathrm{cb}}[n] + \\mathrm{LLR}_{\\mathrm{rx}}[n] \\quad (\\mathrm{RV}: 0 \\to 2 \\to 3 \\to 1)");
            draw_latex_eq_box("(7.2)", "m_{c \\to v} = \\left(\\prod_{v' \\ne v} \\sgn(q_{v'})\\right) \\cdot \\max\\left(0,\\; \\min_{v' \\ne v} |q_{v'}| - \\beta\\right), \\quad \\beta = 0.5");
            draw_latex_eq_box("(7.3)", "\\mathbf{s} = \\mathbf{H} \\cdot \\hat{\\mathbf{u}}^T \\pmod{2}, \\quad w(\\mathbf{s}) = 0 \\Rightarrow \\text{提前收敛}");
            ImGui::Separator();
            ImGui::BulletText("TBS=%d bit | BG%d Zc=%d C=%d | R=%.3f | HARQ=%d次 | 迭代=%.1f次 | CRC=%s",
                              g_nr.tbs, g_nr.bg, g_nr.zc, g_nr.n_cb, g_nr.code_rate, g_nr.tx_used, g_nr.avg_iters, g_nr.crc_ok ? "PASS" : "FAIL");
            ImGui::BulletText("真实逐轮伴随式重量 w(s): 首轮=%d → 末轮=%d | BLER=%.3f | 吞吐=%.2f Mbps",
                              g_nr.conv_n > 0 ? g_nr.conv_wts[0] : 0, g_nr.conv_n > 0 ? g_nr.conv_wts[g_nr.conv_n - 1] : 0,
                              g_nr.bler, g_nr.throughput_mbps);
        } else if (g_formula_stage == 8) {
            const char *et_br[4] = { "未触发", "干扰分支A", "非干扰B1(均跌)", "非干扰B2(极差)" };
            const char *pm_nm[3] = { "Puncturing (打孔)", "Shortening (缩短)", "Repetition (重复)" };
            draw_latex_eq_box("(8.1)", "Y_p = (39827 \\cdot Y_{p-1}) \\bmod 65537, \\quad Y_{-1} = \\mathrm{RNTI}");
            snprintf(vbuf, sizeof(vbuf), "= %.1f (K=64, AL=2)", g_nr.pdcch_et_cr_eq);
            draw_latex_eq_box("(8.2)", "\\mathrm{CR}_{\\mathrm{eq}} = \\frac{K}{2^{\\log_2 \\mathrm{AL}}} \\quad (\\text{即硬件移位 } K \\gg \\mathrm{al\\_type})", vbuf);
            ImGui::Separator();
            ImGui::BulletText("OB & Non-ovlp CCE: RNTI=%d → Y_p=%d | 唯一CCE=%d/48 | 去重节省=%d次",
                              g_pdcch_rnti, g_pdcch_yp, g_pdcch_uniq, g_pdcch_saved);
            ImGui::BulletText("NR Candi-SNR 早停: %s (分支: %s)", g_nr.pdcch_et_triggered ? "已触发早停" : "正常译码", et_br[g_nr.pdcch_et_branch & 3]);
            ImGui::BulletText("Polar 32子块解速率匹配: %s (N=%d) | CRC24C=%s (误码=%d) | FA IBC=%d",
                              pm_nm[g_nr.pdcch_polar_mode % 3], g_nr.pdcch_polar_N, g_nr.pdcch_crc_ok ? "PASS" : "FAIL", g_nr.pdcch_bit_errors, g_nr.pdcch_fa_ibc);
            ImGui::BulletText("闭环 CSI 反馈: CQI=%d (0..15) | RI=%d | 推荐 MCS=%d", g_nr.csi_cqi, g_nr.csi_ri, g_nr.csi_rec_mcs);
        }
    }
    ImGui::End();
    if (!open) g_formula_stage = 0;
}


static bool g_show_sc_probe = false;
#include "teaching_panels.hpp"
#include "beginner_classroom.hpp"
#include "map_editor.hpp"
static void fmt_c2(char *buf, size_t n, float re, float im) {
    snprintf(buf, n, "%+.4f%+.4fj", re, im);
}

static void draw_stage_tip(const char *meaning, const char *cause) {
    ImGui::SameLine();
    ImGui::TextDisabled("[?原理]");
    if (ImGui::IsItemHovered()) {
        ImGui::BeginTooltip();
        ImGui::PushTextWrapPos(S(360.0f));
        ImGui::TextColored(ImVec4(0.35f, 0.88f, 0.96f, 1.0f), "[图意]");
        ImGui::SameLine(); ImGui::TextWrapped("%s", meaning);
        ImGui::TextColored(ImVec4(0.96f, 0.76f, 0.32f, 1.0f), "[成因]");
        ImGui::SameLine(); ImGui::TextWrapped("%s", cause);
        ImGui::PopTextWrapPos();
        ImGui::EndTooltip();
    }
}

static void draw_ic_step_note(const char *meaning, const char *hw_impl) {
    ImVec4 bg  = g_dark_theme ? ImVec4(0.06f, 0.10f, 0.16f, 0.92f) : ImVec4(0.93f, 0.96f, 0.99f, 0.98f);
    ImVec4 c_m = g_dark_theme ? ImVec4(0.35f, 0.88f, 0.96f, 1.0f)  : ImVec4(0.04f, 0.44f, 0.64f, 1.0f);
    ImVec4 c_h = g_dark_theme ? ImVec4(0.96f, 0.76f, 0.32f, 1.0f)  : ImVec4(0.72f, 0.42f, 0.04f, 1.0f);
    ImGui::PushStyleColor(ImGuiCol_ChildBg, bg);
    ImGui::BeginChild(ImGui::GetID(meaning), ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    if (ImGui::BeginTable("##icnote", 2, ImGuiTableFlags_SizingFixedFit)) {
        ImGui::TableSetupColumn("tag", ImGuiTableColumnFlags_WidthFixed, S(68.0f));
        ImGui::TableSetupColumn("txt", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0); ImGui::TextColored(c_m, "[数学含义]");
        ImGui::TableSetColumnIndex(1); ImGui::TextWrapped("%s", meaning);
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0); ImGui::TextColored(c_h, "[芯片实现]");
        ImGui::TableSetColumnIndex(1); ImGui::TextWrapped("%s", hw_impl);
        ImGui::EndTable();
    }
    ImGui::EndChild();
    ImGui::PopStyleColor();
}

static void draw_sc_probe_workspace() {
    ImGui::BeginChild("##ScProbeWorkspace", ImVec2(-1, -1), true);
    {
        int max_sc = std::max(1, g_nrcfg.n_prb * 12) - 1;
        if (g_nrcfg.probe_sc > max_sc) g_nrcfg.probe_sc = max_sc;
        if (g_nrcfg.probe_sc < 0) g_nrcfg.probe_sc = 0;

        bool changed = false;
        ImGui::TextColored(ImVec4(0.35f, 0.88f, 1.0f, 1.0f), "选择子载波 k:");
        ImGui::SameLine();
        if (ImGui::Button("-1")) { if (g_nrcfg.probe_sc > 0) { g_nrcfg.probe_sc--; changed = true; } }
        ImGui::SameLine();
        ImGui::SetNextItemWidth(clampf(ImGui::GetContentRegionAvail().x * 0.28f, S(140.0f), S(300.0f)));
        if (ImGui::SliderInt("##probe_sc_sl", &g_nrcfg.probe_sc, 0, max_sc, "SC k = %d")) changed = true;
        ImGui::SameLine();
        if (ImGui::Button("+1")) { if (g_nrcfg.probe_sc < max_sc) { g_nrcfg.probe_sc++; changed = true; } }
        ImGui::SameLine();
        if (ImGui::Button("RB-1")) { g_nrcfg.probe_sc = std::max(0, g_nrcfg.probe_sc - 12); changed = true; }
        ImGui::SameLine();
        if (ImGui::Button("RB+1")) { g_nrcfg.probe_sc = std::min(max_sc, g_nrcfg.probe_sc + 12); changed = true; }
        ImGui::SameLine();
        if (ImGui::Button("导出计算书(.md/.csv)")) {
            char mdn[64], csvn[64];
            snprintf(mdn, sizeof(mdn), "sc_probe_k%d.md", g_nrcfg.probe_sc);
            snprintf(csvn, sizeof(csvn), "sc_probe_k%d.csv", g_nrcfg.probe_sc);
            if (nr_export_sc_probe_md(&g_nr, mdn, csvn) == 0)
                snprintf(g_export_msg, sizeof(g_export_msg), "已导出: %s & %s", mdn, csvn);
            else
                snprintf(g_export_msg, sizeof(g_export_msg), "导出失败");
        }
        help_tip("#21 一键导出当前子载波 Step 0-7 完整复数矩阵、公式代入值与逐比特 LLR 核对表");
        ImGui::SameLine();
        if (ImGui::Checkbox("手算遮罩", &g_quiz_mask)) { g_quiz_reveal_l = false; g_quiz_reveal_s = false; }
        help_tip("#23 教学微挑战模式: 遮盖 Cholesky L 与均衡 LLR 结果，手算后再点击揭晓核对");
        if (g_export_msg[0]) ImGui::TextColored(ImVec4(0.35f, 0.95f, 0.55f, 1.0f), "%s", g_export_msg);
        if (changed) { g_quiz_reveal_l = false; g_quiz_reveal_s = false; start_nr(); }
        draw_probe_replay();

        const NrScProbe &sp = g_nr.sc_probe;
        if (!sp.valid) {
            ImGui::TextDisabled("尚未运行基带仿真，请先刷新链路。");
            ImGui::EndChild();
            return;
        }
        ImGui::Text("当前追踪: SC k=%d  |  PRB #%d (RB内RE #%d)  |  相对频偏 %+.3f MHz  |  %dx%d MIMO Qm=%d  |  干扰:%s  色噪检测:%s",
                    sp.sc, sp.rb, sp.re_in_rb, sp.freq_offset_mhz, sp.n_rx, sp.n_lay, sp.qm,
                    sp.rb_has_intf ? "有" : "无", sp.rb_is_colored ? "色噪" : "白噪");
        ImGui::Separator();

        char a00[36], a01[36], a10[36], a11[36];
        ImGui::BeginChild("##ScProbeScroll", ImVec2(0, 0), false);

        /* Step 0 */
        if (ImGui::CollapsingHeader("Step 0 · 发端 Gray-QAM 符号 s(k) & 3D 射线追踪真值信道 H_true(k)", ImGuiTreeNodeFlags_DefaultOpen)) {
            draw_ic_step_note("将加扰后的编码比特按 3GPP Gray 星座映射为复符号 s(k)，并展示该子载波上的 3D 物理真值信道矩阵 H_true(k)。", "发端采用小容量 ROM 查表 (LUT) 完成 QPSK~256QAM 映射，几乎零算力开销；Gray 编码确保相邻星座点仅差 1 bit，最小化误比特率。");
            ImGui::BulletText("发端复符号: s_0(k) = %+.4f%+.4fj%s",
                              sp.tx_sym_re[0], sp.tx_sym_im[0], (sp.n_lay >= 2) ? "" : "  (单层)");
            if (sp.n_lay >= 2) {
                ImGui::SameLine();
                ImGui::Text(" |  s_1(k) = %+.4f%+.4fj", sp.tx_sym_re[1], sp.tx_sym_im[1]);
            }
            fmt_c2(a00, sizeof(a00), sp.h_true_re[0], sp.h_true_im[0]);
            fmt_c2(a01, sizeof(a01), sp.h_true_re[1], sp.h_true_im[1]);
            fmt_c2(a10, sizeof(a10), sp.h_true_re[2], sp.h_true_im[2]);
            fmt_c2(a11, sizeof(a11), sp.h_true_re[3], sp.h_true_im[3]);
            draw_math_mat2(R"(\mathbf{H}_{\mathrm{true}}(k) =)", a00, a01, a10, a11);
        }

        /* Step 1 */
        if (ImGui::CollapsingHeader("Step 1 · 过信道 + 噪声/干扰 → RF/DFE (CFO 相位旋转 + ADC 定点量化)", ImGuiTreeNodeFlags_DefaultOpen)) {
            draw_ic_step_note("展示信号经多径信道、加性白噪/同频色噪、本振频偏 (CFO) 旋转及 ADC 定点量化后的接收向量 y_DFE(k)。", "芯片数字前端 (DFE) 先经 AGC 自动增益控制防 ADC 削峰，再由 NCO + CORDIC 旋转器完成时域/频域 CFO 粗细补偿。");
            ImGui::BulletText("过信道接收 y_ch(k):   Rx0 = %+.4f%+.4fj   |   Rx1 = %+.4f%+.4fj",
                              sp.y_ch_re[0], sp.y_ch_im[0], sp.y_ch_re[1], sp.y_ch_im[1]);
            ImGui::BulletText("残余 CFO/多普勒相移 Δφ = %+.5f rad (%.2f°)  |  ADC 位宽 = %d-bit (0=浮点)",
                              sp.cfo_phi_rad, sp.cfo_phi_rad * 57.29578f,
                              g_nrcfg.adc_bits);
            ImGui::BulletText("DFE 输出 y_DFE(k):    Rx0 = %+.4f%+.4fj   |   Rx1 = %+.4f%+.4fj",
                              sp.y_dfe_re[0], sp.y_dfe_im[0], sp.y_dfe_re[1], sp.y_dfe_im[1]);
        }

        /* Step 2 */
        if (ImGui::CollapsingHeader("Step 2 · ALL RAWCE (最近 DM-RS 导频解扰 + CDM2 DeOCC + DC-MMSE)", ImGuiTreeNodeFlags_DefaultOpen)) {
            draw_ic_step_note("在 DM-RS 导频 RE 上共轭解扰，并通过正交覆盖码 (CDM2/CDM4 DeOCC) 分离多天线端口的原始信道观测 H_raw。", "硬件 RAWCE 模块用定点移位加减 (如 ×181>>8 近似 1/√2) 替代浮点乘法与除法，以极低面积完成全带宽导频预处理。");
            ImGui::BulletText("最近导频 SC=%d | Gold(c_I=%u, c_Q=%u) | 导频接收 y_pil = [%+.4f%+.4fj, %+.4f%+.4fj]",
                              sp.pil_sc, sp.pil_gold_i, sp.pil_gold_q,
                              sp.pil_y_re[0], sp.pil_y_im[0], sp.pil_y_re[1], sp.pil_y_im[1]);
            fmt_c2(a00, sizeof(a00), sp.pil_raw_re[0], sp.pil_raw_im[0]);
            fmt_c2(a01, sizeof(a01), sp.pil_raw_re[1], sp.pil_raw_im[1]);
            fmt_c2(a10, sizeof(a10), sp.pil_raw_re[2], sp.pil_raw_im[2]);
            fmt_c2(a11, sizeof(a11), sp.pil_raw_re[3], sp.pil_raw_im[3]);
            draw_math_mat2(R"(\mathbf{H}_{\mathrm{raw}}(p_{\mathrm{near}}) =)", a00, a01, a10, a11);
        }

        /* Step 3 */
        if (ImGui::CollapsingHeader("Step 3 · 信道估计 CE (LMMSE / DFT / LS 插值) 输出 H_est(k)", ImGuiTreeNodeFlags_DefaultOpen)) {
            draw_ic_step_note("利用相邻导频的频域/时域相关性插值推算数据子载波上的估计信道 H_est(k)，并给出相对真值的 NMSE 误差。", "商用基带常用 2D Wiener 预存权重 ROM 或基-2 IFFT/FFT 时域截断窗 (DFT-CE)，在压低噪声的同时把时延控制在微秒级。");
            fmt_c2(a00, sizeof(a00), sp.h_est_re[0], sp.h_est_im[0]);
            fmt_c2(a01, sizeof(a01), sp.h_est_re[1], sp.h_est_im[1]);
            fmt_c2(a10, sizeof(a10), sp.h_est_re[2], sp.h_est_im[2]);
            fmt_c2(a11, sizeof(a11), sp.h_est_re[3], sp.h_est_im[3]);
            draw_math_mat2(R"(\mathbf{H}_{\mathrm{est}}(k) =)", a00, a01, a10, a11);
            ImGui::BulletText("该子载波估计误差 NMSE(k) = %.2f dB", sp.ce_nmse_db);
        }

        /* Step 4 */
        if (ImGui::CollapsingHeader("Step 4 · Fused NE (RB 噪声协方差 R_nn 平滑 + 补偿 + 色噪检测)", ImGuiTreeNodeFlags_DefaultOpen)) {
            draw_ic_step_note("利用导频残差逐 RB 估计多天线空间噪声与干扰协方差矩阵 R_nn，并自动判决白噪或同频定向色噪。", "硬件按 RB 共享一套 R_nn 及公共块浮点指数，避免逐子载波重复矩阵求逆，大幅节省乘法器与片上 SRAM。");
            ImGui::BulletText("平滑前原始残差对角: R_raw_00 = %.5f, R_raw_11 = %.5f  |  色噪判定: %s",
                              sp.rn_raw_00, sp.rn_raw_11, sp.rb_is_colored ? "有色干扰 (IRC白化)" : "白噪声");
            snprintf(a00, sizeof(a00), "%.5f", sp.rn_fin_00);
            fmt_c2(a01, sizeof(a01), sp.rn_fin_01_re, sp.rn_fin_01_im);
            fmt_c2(a10, sizeof(a10), sp.rn_fin_01_re, -sp.rn_fin_01_im);
            snprintf(a11, sizeof(a11), "%.5f", sp.rn_fin_11);
            draw_math_mat2(R"(\mathbf{R}_{nn}(\mathrm{RB}) =)", a00, a01, a10, a11);
        }

        /* Step 5 */
        if (ImGui::CollapsingHeader("Step 5 · Cholesky 白化分解 L & 空间白化 H_w = L^-1 H_est, y_w = L^-1 y_DFE", ImGuiTreeNodeFlags_DefaultOpen)) {
            draw_ic_step_note("将正定厄米特矩阵 R_nn 分解为下三角矩阵 L·L^H，通过左乘 L^-1 把有色干扰空间白化为标准单位阵白噪声。", "芯片定点 Cholesky 对输入施加偶数右移 shift_r 对齐块浮点指数，并用牛顿迭代或 CORDIC 计算对角线倒数平方根。");
            if (g_quiz_mask && !g_quiz_reveal_l) {
                ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.3f, 1.0f), "[手算挑战] 请根据 Step 4 的 R_nn 手算下三角 Cholesky L，再点击核对:");
                if (ImGui::Button("揭晓 Cholesky L 与白化结果")) g_quiz_reveal_l = true;
            } else {
            snprintf(a00, sizeof(a00), "%.4f", sp.chol_l00);
            snprintf(a01, sizeof(a01), "0");
            fmt_c2(a10, sizeof(a10), sp.chol_l10_re, sp.chol_l10_im);
            snprintf(a11, sizeof(a11), "%.4f", sp.chol_l11);
            draw_math_mat2(R"(\mathbf{L}(\mathrm{RB}) =)", a00, a01, a10, a11);

            fmt_c2(a00, sizeof(a00), sp.hw_re[0], sp.hw_im[0]);
            fmt_c2(a01, sizeof(a01), sp.hw_re[1], sp.hw_im[1]);
            fmt_c2(a10, sizeof(a10), sp.hw_re[2], sp.hw_im[2]);
            fmt_c2(a11, sizeof(a11), sp.hw_re[3], sp.hw_im[3]);
            draw_math_mat2(R"(\mathbf{H}_w(k) = \mathbf{L}^{-1}\mathbf{H}_{\mathrm{est}} =)", a00, a01, a10, a11);
            ImGui::BulletText("白化接收向量 y_w(k) = [%+.4f%+.4fj, %+.4f%+.4fj]  |  真实 SVD 条件数 κ(H_est) = %.3f",
                              sp.yw_re[0], sp.yw_im[0], sp.yw_re[1], sp.yw_im[1], sp.sc_cond_num);
            }
        }

        /* Step 6 */
        if (ImGui::CollapsingHeader("Step 6 · PDS-MIMO 均衡 s_hat(k) & Gray-QAM 折叠 LLR 逐比特核对", ImGuiTreeNodeFlags_DefaultOpen)) {
            draw_ic_step_note("在白化域执行 IRC-MMSE 或 RML 树搜索恢复发送符号 s_hat(k)，再用 Gray 折叠公式逐比特生成软信息 LLR。", "硬件利用对称折叠软解调免去 256QAM 穷举欧氏距离计算，并将输出 LLR 饱和量化为 S(8,3) 压缩 HARQ 缓存 SRAM 面积。");
            if (g_quiz_mask && !g_quiz_reveal_s) {
                ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.3f, 1.0f), "[手算挑战] 请根据 H_w 与 y_w 估算软符号 s_hat 及 LLR 符号，再点击核对:");
                if (ImGui::Button("揭晓均衡符号与逐比特 LLR 表")) g_quiz_reveal_s = true;
            } else {
            ImGui::BulletText("均衡软符号 s_hat_0(k) = %+.4f%+.4fj (误差 |e|=%.4f)",
                              sp.s_hat_re[0], sp.s_hat_im[0], sp.sym_err_mag[0]);
            if (sp.n_lay >= 2) {
                ImGui::SameLine();
                ImGui::Text(" | s_hat_1(k) = %+.4f%+.4fj (|e|=%.4f)",
                            sp.s_hat_re[1], sp.s_hat_im[1], sp.sym_err_mag[1]);
            }
            int n_bits = std::min(16, sp.n_lay * sp.qm);
            if (ImGui::BeginTable("##ScBitTbl", 7, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit)) {
                ImGui::TableSetupColumn("Bit");
                ImGui::TableSetupColumn("层");
                ImGui::TableSetupColumn("发端原码");
                ImGui::TableSetupColumn("Gold加扰");
                ImGui::TableSetupColumn("均衡LLR_raw");
                ImGui::TableSetupColumn("解扰LLR");
                ImGui::TableSetupColumn("硬判/校验");
                ImGui::TableHeadersRow();
                for (int b = 0; b < n_bits; b++) {
                    bool ok = (sp.hard_bits[b] == sp.tx_coded_bits[b]);
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0); ImGui::Text("b%d", b);
                    ImGui::TableSetColumnIndex(1); ImGui::Text("L%d", b / sp.qm);
                    ImGui::TableSetColumnIndex(2); ImGui::Text("%u", sp.tx_coded_bits[b]);
                    ImGui::TableSetColumnIndex(3); ImGui::Text("%u", sp.scram_bits[b]);
                    ImGui::TableSetColumnIndex(4); ImGui::Text("%+.3f", sp.llr_raw[b]);
                    ImGui::TableSetColumnIndex(5); ImGui::Text("%+.3f", sp.llr_descr[b]);
                    ImGui::TableSetColumnIndex(6);
                    ImGui::TextColored(ok ? ImVec4(0.3f, 0.95f, 0.5f, 1.0f) : ImVec4(1.0f, 0.35f, 0.35f, 1.0f),
                                       "%u (%s)", sp.hard_bits[b], ok ? "OK" : "ERR");
                }
                ImGui::EndTable();
            }
            }
        }

        /* Step 7 */
        if (ImGui::CollapsingHeader("Step 7 · HARQ-IR / LDPC & 独立 PDCCH Polar 闭环 CRC 校验", ImGuiTreeNodeFlags_DefaultOpen)) {
            draw_ic_step_note("将解扰后的软 LLR 送入 HARQ-IR 软合并缓存与 LDPC/Turbo 迭代译码，同时独立验证控制信道 PDCCH Polar CRC24C。", "基带 ASIC 译码核采用分层偏移最小和 (Layered OMS) 与 CRC/校验和早停 (Early Termination)，高 SNR 下 1~2 次迭代即关断以省电。");
            ImGui::TextColored(g_nr.crc_ok ? ImVec4(0.3f, 0.95f, 0.5f, 1.0f) : ImVec4(1.0f, 0.35f, 0.35f, 1.0f),
                               "PDSCH TB CRC24A/B: %s  (误比特=%d, HARQ次数=%d, LDPC均迭代=%.1f)",
                               g_nr.crc_ok ? "PASS" : "FAIL", g_nr.bit_errors, g_nr.tx_used, g_nr.avg_iters);
            ImGui::TextColored(g_nr.pdcch_crc_ok ? ImVec4(0.3f, 0.95f, 0.5f, 1.0f) : ImVec4(1.0f, 0.35f, 0.35f, 1.0f),
                               "PDCCH DCI CRC24C:  %s  (误比特=%d, Polar N=%d, FA Checker IBC=%d)",
                               g_nr.pdcch_crc_ok ? "PASS" : "FAIL", g_nr.pdcch_bit_errors, g_nr.pdcch_polar_N, g_nr.pdcch_fa_ibc);
        }

        ImGui::EndChild();
    }
    ImGui::EndChild();
}

/* ==================== 实验场景与全链路配置 JSON 保存 / 加载 ==================== */
static bool json_get_double(const char *buf, const char *key, double *out) {
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(buf, pat);
    if (!p) return false;
    p = strchr(p + strlen(pat), ':');
    if (!p) return false;
    p++;
    while (*p == ' ' || *p == '\t') p++;
    char *endp = nullptr;
    double v = strtod(p, &endp);
    if (endp == p) return false;
    *out = v;
    return true;
}

static void save_config_json() {
    char fn[MAX_PATH] = "em3d_experiment.json";
    OPENFILENAMEA ofn = {};
    ofn.lStructSize = sizeof(ofn); ofn.hwndOwner = g_hw;
    ofn.lpstrFilter = "EM3D Experiment JSON (*.json)\0*.json\0All (*.*)\0*.*\0";
    ofn.lpstrFile = fn; ofn.nMaxFile = MAX_PATH;
    ofn.lpstrDefExt = "json";
    ofn.Flags = OFN_OVERWRITEPROMPT | OFN_PATHMUSTEXIST;
    if (!GetSaveFileNameA(&ofn)) return;
    FILE *fp = fopen(fn, "w");
    if (!fp) { snprintf(g_status, sizeof(g_status), "保存 JSON 失败"); return; }
    V3 rxp = g_has_probe ? g_probe.rx : g_rb;
    fprintf(fp, "{\n");
    fprintf(fp, "  \"scene_mode\": %d,\n  \"scene_seed\": %u,\n  \"scene_density\": %.4f,\n  \"scene_size\": %.2f,\n",
            (int)g_sc.mode, g_sc.seed, g_sc.density, g_sc.size);
    fprintf(fp, "  \"tx_x\": %.3f,\n  \"tx_y\": %.3f,\n  \"tx_z\": %.3f,\n", g_cfg.tx.x, g_cfg.tx.y, g_cfg.tx.z);
    fprintf(fp, "  \"rx_x\": %.3f,\n  \"rx_y\": %.3f,\n  \"rx_z\": %.3f,\n", rxp.x, rxp.y, g_cfg.rx_h);
    fprintf(fp, "  \"freq_ghz\": %.4f,\n  \"nrays\": %d,\n  \"pol\": %d,\n", g_cfg.freq_ghz, g_cfg.nrays, g_cfg.pol);
    fprintf(fp, "  \"p_los\": %d,\n  \"p_ref1\": %d,\n  \"p_ref2\": %d,\n  \"p_trans\": %d,\n  \"p_diff\": %d,\n  \"p_scat\": %d,\n",
            g_p_los?1:0, g_p_ref1?1:0, g_p_ref2?1:0, g_p_trans?1:0, g_p_diff?1:0, g_p_scat?1:0);
    fprintf(fp, "  \"only_rx_rays\": %d,\n  \"show_path_lbl\": %d,\n", g_only_rx_rays?1:0, g_show_path_lbl?1:0);
    fprintf(fp, "  \"mcs_table\": %d,\n  \"mcs\": %d,\n  \"n_prb\": %d,\n  \"n_rx\": %d,\n  \"n_layers\": %d,\n",
            g_nrcfg.mcs_table, g_nrcfg.mcs, g_nrcfg.n_prb, g_nrcfg.n_rx, g_nrcfg.n_layers);
    fprintf(fp, "  \"snr_db\": %.3f,\n  \"interf_inr_db\": %.3f,\n  \"interf_rb_start\": %d,\n  \"interf_rb_count\": %d,\n",
            g_nrcfg.snr_db, g_nrcfg.interf_inr_db, g_nrcfg.interf_rb_start, g_nrcfg.interf_rb_count);
    fprintf(fp, "  \"ce_mode\": %d,\n  \"ne_mode\": %d,\n  \"eq_mode\": %d,\n  \"mrc_en\": %d,\n",
            g_nrcfg.ce_mode, g_nrcfg.ne_mode, g_nrcfg.eq_mode, g_nrcfg.mrc_en);
    fprintf(fp, "  \"rawce_fixed\": %d,\n  \"llr_s8_3\": %d,\n  \"remove_tau0\": %d,\n  \"pmi_precoding_en\": %d,\n",
            g_nrcfg.rawce_fixed, g_nrcfg.llr_s8_3, g_nrcfg.remove_tau0, g_nrcfg.pmi_precoding_en);
    fprintf(fp, "  \"harq_mode\": %d,\n  \"max_retx\": %d,\n  \"ldpc_q_bits\": %d,\n  \"ldpc_q_frac\": %d,\n",
            g_nrcfg.harq_mode, g_nrcfg.max_retx, g_nrcfg.ldpc_q_bits, g_nrcfg.ldpc_q_frac);
    fprintf(fp, "  \"ue_speed_kmh\": %.3f,\n  \"cfo_hz\": %.3f,\n  \"cfo_comp_en\": %d,\n",
            g_nrcfg.ue_speed_kmh, g_nrcfg.cfo_hz, g_nrcfg.cfo_comp_en);
    fprintf(fp, "  \"sto_samples\": %.4f,\n  \"sto_comp_en\": %d,\n  \"adc_bits\": %d,\n  \"probe_sc\": %d,\n",
            g_nrcfg.sto_samples, g_nrcfg.sto_comp_en, g_nrcfg.adc_bits, g_nrcfg.probe_sc);
    /* 完整 NrCfg (核心字段表, 与 em3d_cli --config 的 "nr" 对象同格式, 含随机种子): 加载时优先使用 */
    char *nrj = (char *)malloc(8192);
    if (nrj) {
        nr_cfg_to_json(&g_nrcfg, nrj, 8192, "    ");
        size_t L = strlen(nrj);
        if (L && nrj[L - 1] == '}') nrj[L - 1] = 0;
        fprintf(fp, "  \"em3d_git\": \"%s\",\n  \"nr_cfg_hash\": \"%016llx\",\n  \"nr\": %s  }\n",
                em3d_git_hash(), (unsigned long long)nr_cfg_hash(&g_nrcfg), nrj);
        free(nrj);
    }
    fprintf(fp, "}\n");
    fclose(fp);
    snprintf(g_status, sizeof(g_status), "已保存实验配置 JSON");
}

static void load_config_json() {
    char fn[MAX_PATH] = {0};
    OPENFILENAMEA ofn = {};
    ofn.lStructSize = sizeof(ofn); ofn.hwndOwner = g_hw;
    ofn.lpstrFilter = "EM3D Experiment JSON (*.json)\0*.json\0All (*.*)\0*.*\0";
    ofn.lpstrFile = fn; ofn.nMaxFile = MAX_PATH;
    ofn.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST;
    if (!GetOpenFileNameA(&ofn)) return;
    FILE *fp = fopen(fn, "rb");
    if (!fp) { snprintf(g_status, sizeof(g_status), "读取 JSON 失败"); return; }
    fseek(fp, 0, SEEK_END);
    long sz = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (sz <= 0 || sz > 262144) { fclose(fp); return; }
    char *buf = (char *)calloc((size_t)sz + 1, 1);
    if (!buf) { fclose(fp); return; }
    fread(buf, 1, (size_t)sz, fp);
    fclose(fp);

    double v = 0.0;
    if (json_get_double(buf, "scene_mode", &v)) g_sc.mode = (SceneMode)(int)v;
    if (json_get_double(buf, "scene_seed", &v)) g_sc.seed = (unsigned)v;
    if (json_get_double(buf, "scene_density", &v)) g_sc.density = (float)v;
    if (json_get_double(buf, "scene_size", &v)) g_sc.size = (float)v;
    V3 saved_tx = g_cfg.tx, saved_rx = g_rb;
    bool has_tx = false, has_rx = false;
    if (json_get_double(buf, "tx_x", &v)) { saved_tx.x = (float)v; has_tx = true; }
    if (json_get_double(buf, "tx_y", &v)) saved_tx.y = (float)v;
    if (json_get_double(buf, "tx_z", &v)) saved_tx.z = (float)v;
    if (json_get_double(buf, "rx_x", &v)) { saved_rx.x = (float)v; has_rx = true; }
    if (json_get_double(buf, "rx_y", &v)) saved_rx.y = (float)v;
    if (json_get_double(buf, "rx_z", &v)) { saved_rx.z = (float)v; g_cfg.rx_h = (float)v; }
    if (json_get_double(buf, "freq_ghz", &v)) g_cfg.freq_ghz = (float)v;
    if (json_get_double(buf, "nrays", &v)) g_cfg.nrays = (int)v;
    if (json_get_double(buf, "pol", &v)) g_cfg.pol = (int)v;
    if (json_get_double(buf, "p_los", &v)) g_p_los = (v != 0.0);
    if (json_get_double(buf, "p_ref1", &v)) g_p_ref1 = (v != 0.0);
    if (json_get_double(buf, "p_ref2", &v)) g_p_ref2 = (v != 0.0);
    if (json_get_double(buf, "p_trans", &v)) g_p_trans = (v != 0.0);
    if (json_get_double(buf, "p_diff", &v)) g_p_diff = (v != 0.0);
    if (json_get_double(buf, "p_scat", &v)) g_p_scat = (v != 0.0);
    if (json_get_double(buf, "only_rx_rays", &v)) g_only_rx_rays = (v != 0.0);
    if (json_get_double(buf, "show_path_lbl", &v)) g_show_path_lbl = (v != 0.0);
    if (json_get_double(buf, "mcs_table", &v)) g_nrcfg.mcs_table = (int)v;
    if (json_get_double(buf, "mcs", &v)) g_nrcfg.mcs = (int)v;
    if (json_get_double(buf, "n_prb", &v)) g_nrcfg.n_prb = (int)v;
    if (json_get_double(buf, "n_rx", &v)) g_nrcfg.n_rx = (int)v;
    if (json_get_double(buf, "n_layers", &v)) g_nrcfg.n_layers = (int)v;
    if (json_get_double(buf, "snr_db", &v)) g_nrcfg.snr_db = v;
    if (json_get_double(buf, "interf_inr_db", &v)) g_nrcfg.interf_inr_db = v;
    if (json_get_double(buf, "interf_rb_start", &v)) g_nrcfg.interf_rb_start = (int)v;
    if (json_get_double(buf, "interf_rb_count", &v)) g_nrcfg.interf_rb_count = (int)v;
    if (json_get_double(buf, "ce_mode", &v)) g_nrcfg.ce_mode = (int)v;
    if (json_get_double(buf, "ne_mode", &v)) g_nrcfg.ne_mode = (int)v;
    if (json_get_double(buf, "eq_mode", &v)) g_nrcfg.eq_mode = (int)v;
    if (json_get_double(buf, "mrc_en", &v)) g_nrcfg.mrc_en = (int)v;
    if (json_get_double(buf, "rawce_fixed", &v)) g_nrcfg.rawce_fixed = (int)v;
    if (json_get_double(buf, "llr_s8_3", &v)) g_nrcfg.llr_s8_3 = (int)v;
    if (json_get_double(buf, "remove_tau0", &v)) g_nrcfg.remove_tau0 = (int)v;
    if (json_get_double(buf, "pmi_precoding_en", &v)) g_nrcfg.pmi_precoding_en = (int)v;
    if (json_get_double(buf, "harq_mode", &v)) g_nrcfg.harq_mode = (int)v;
    if (json_get_double(buf, "max_retx", &v)) g_nrcfg.max_retx = (int)v;
    if (json_get_double(buf, "ldpc_q_bits", &v)) g_nrcfg.ldpc_q_bits = (int)v;
    if (json_get_double(buf, "ldpc_q_frac", &v)) g_nrcfg.ldpc_q_frac = (int)v;
    if (json_get_double(buf, "ue_speed_kmh", &v)) g_nrcfg.ue_speed_kmh = v;
    if (json_get_double(buf, "cfo_hz", &v)) g_nrcfg.cfo_hz = v;
    if (json_get_double(buf, "cfo_comp_en", &v)) g_nrcfg.cfo_comp_en = (int)v;
    if (json_get_double(buf, "sto_samples", &v)) g_nrcfg.sto_samples = v;
    if (json_get_double(buf, "sto_comp_en", &v)) g_nrcfg.sto_comp_en = (int)v;
    if (json_get_double(buf, "adc_bits", &v)) g_nrcfg.adc_bits = (int)v;
    if (json_get_double(buf, "probe_sc", &v)) g_nrcfg.probe_sc = (int)v;
    /* 新格式: "nr" 对象按核心字段表完整加载 (覆盖上面的旧扁平键), 有错误时给出 行:列 */
    {
        char jerr[200];
        Em3dJson *doc = em3d_json_parse(buf, (size_t)sz, jerr, sizeof(jerr));
        const Em3dJsonNode *nro = doc ? em3d_json_get(em3d_json_root(doc), "nr") : nullptr;
        if (nro) {
            NrCfg tmp = g_nrcfg;
            if (nr_cfg_from_json(&tmp, nro, jerr, sizeof(jerr)) == 0) g_nrcfg = tmp;
            else snprintf(g_status, sizeof(g_status), "JSON \"nr\" 字段错误: %s", jerr);
        }
        em3d_json_free(doc);
    }
    free(buf);

    regen_scene(false);
    if (has_tx) g_cfg.tx = saved_tx;
    if (has_rx) run_probe_at(saved_rx);
    start_sim();
    snprintf(g_status, sizeof(g_status), "已加载实验配置 JSON");
}

/* ==================== 单屏一体化全环节主界面 ==================== */
static void draw_studio_ui() {
    const ImGuiViewport *vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(vp->Pos);
    ImGui::SetNextWindowSize(vp->Size);
    ImGuiWindowFlags root_flags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                                  ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
                                  ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoNavFocus;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8, 6));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
    ImGui::Begin("##EM3DUnifiedRoot", nullptr, root_flags);
    ImGui::PopStyleVar(2);

    /* ---------- 1. 顶部极简全局导航: 4 大清晰分区 (零重复、无堆叠浮窗) + 全局仿真控制 ---------- */
    {
        ImGui::BeginChild("##TopBar", ImVec2(-1, ImGui::GetFrameHeight() + ImGui::GetStyle().WindowPadding.y * 2.0f + S(6.0f)), true, ImGuiWindowFlags_HorizontalScrollbar);
        const char *ws_lbl[5] = {
            "① 场景与信道",
            "② 射频与链路",
            "③ 系统级网规",
            "④ 数字IC/RTL",
            "⑤ 课程与实验"
        };
        for (int w = 0; w < 5; w++) {
            bool act = (g_active_workspace == w);
            ImGui::PushStyleColor(ImGuiCol_Button, act ? ImVec4(0.06f, 0.56f, 0.78f, 1.0f) : ImVec4(0.16f, 0.22f, 0.34f, 1.0f));
            if (ImGui::Button(ws_lbl[w], ImVec2(0, 0))) g_active_workspace = w;
            ImGui::PopStyleColor();
            ImGui::SameLine();
        }

        ImGui::TextDisabled("|"); ImGui::SameLine();
        bool is_lte = (g_nrcfg.rat_mode == 1);
        ImGui::PushStyleColor(ImGuiCol_Button, is_lte ? ImVec4(0.76f, 0.42f, 0.08f, 1.0f) : ImVec4(0.10f, 0.48f, 0.82f, 1.0f));
        if (ImGui::Button(is_lte ? "制式: 4G LTE" : "制式: 5G NR", ImVec2(0, 0))) {
            g_nrcfg.rat_mode = is_lte ? 0 : 1;
            g_nrcfg.scs_khz  = (g_nrcfg.rat_mode == 1) ? 15.0 : 30.0;
            start_nr();
        }
        ImGui::PopStyleColor();
        ImGui::SameLine();
        ImGui::TextDisabled("|"); ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Button, g_live_sim ? ImVec4(0.86f, 0.30f, 0.22f, 1.0f) : ImVec4(0.06f, 0.62f, 0.42f, 1.0f));
        if (ImGui::Button(g_live_sim ? "■ 暂停仿真" : "▶ 持续仿真", ImVec2(0, 0))) {
            g_live_sim = !g_live_sim;
            if (g_live_sim && g_live_slots == 0) g_live_accum = 1.0f;
        }
        ImGui::PopStyleColor();
        ImGui::SameLine();
        const char *rates[] = { "5Hz (200ms)", "10Hz (100ms)", "20Hz (50ms)", "30Hz (33ms)", "60Hz (16ms)", "100Hz (10ms)", "MAX (极限)" };
        ImGui::SetNextItemWidth(S(108.0f));
        ImGui::Combo("##lrate", &g_live_rate_idx, rates, 7);
        ImGui::SameLine();
        const char *presets[] = { "场景预设...", "1.强场LOS 256QAM", "2.城市NLOS深衰落", "3.局部4RB强色噪", "4.高铁300km/h多普勒", "5.边缘HARQ-IR救活", "6.Q4定点极限压力" };
        ImGui::SetNextItemWidth(S(142.0f));
        if (ImGui::Combo("##tpreset", &g_preset_idx, presets, 7) && g_preset_idx > 0) apply_teaching_preset(g_preset_idx);
        ImGui::SameLine();
        if (g_live_sim) {
            ImGui::TextColored(ImVec4(0.20f, 0.95f, 0.65f, 1.0f), "● LIVE #%d (%.1f Hz)", g_live_slots, g_live_meas_hz);
            ImGui::SameLine();
        }
        ImGui::TextDisabled("|"); ImGui::SameLine();
        if (ImGui::Button(g_dark_theme ? "浅色" : "深色", ImVec2(0, 0))) {
            g_dark_theme = !g_dark_theme;
            apply_studio_theme(g_dark_theme);
        }
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.06f, 0.58f, 0.76f, 1.0f));
        if (ImGui::Button((g_busy || g_nr_busy) ? "计算中..." : "刷新全链路", ImVec2(0, 0))) {
            start_sim();
            run_probe_at(g_has_probe ? g_probe.rx : g_rb);
        }
        ImGui::PopStyleColor();
        ImGui::EndChild();
    }

    /* 持续实时通信仿真调度器 + UE 轨迹联动 (所有工作区后台保持同步) */
    {
        float dt = ImGui::GetIO().DeltaTime;
        if (g_ue_anim_play || (g_live_sim && g_live_move_ue)) {
            float spd = std::max(0.15f, (float)g_nrcfg.ue_speed_kmh / 100.0f);
            g_ue_anim_t += dt * spd * 0.45f;
            g_ue_anim_accum += dt;
            if (g_ue_anim_accum > 0.04f) {
                g_ue_anim_accum = 0.0f;
                float cx = g_sc.size * 0.5f;
                float r_x = g_sc.size * 0.28f, r_y = g_sc.size * 0.24f;
                g_rb.x = clampf(cx + r_x * sinf(g_ue_anim_t), 4.0f, g_sc.size - 4.0f);
                g_rb.y = clampf(cx + r_y * cosf(0.7f * g_ue_anim_t), 4.0f, g_sc.size - 4.0f);
                g_rb.z = g_cfg.rx_h;
                run_probe_at(g_rb);
            }
        }
        if (g_live_sim) {
            g_live_hz_win_t += dt;
            if (g_live_hz_win_t >= 0.5f) {
                g_live_meas_hz = (float)g_live_hz_win_n / g_live_hz_win_t;
                g_live_hz_win_t = 0.0f;
                g_live_hz_win_n = 0;
            }
        }
        if (g_live_sim && !g_nr_busy) {
            static const float periods[7] = { 0.200f, 0.100f, 0.050f, 0.033f, 0.016f, 0.010f, 0.0f };
            int ridx = (g_live_rate_idx >= 0 && g_live_rate_idx < 7) ? g_live_rate_idx : 3;
            float per = periods[ridx];
            g_live_accum += dt;
            if (g_live_accum >= per) {
                g_live_accum = (per > 0.0f) ? fmodf(g_live_accum, per) : 0.0f;
                g_nrcfg.seed = (g_nrcfg.seed ? g_nrcfg.seed : 20261201ULL) + 0x9E3779B97F4A7C15ULL;
                g_live_hz_win_n++;
                int saved_ntb = g_nr_ntb;
                g_nr_ntb = 1;
                start_nr();
                g_nr_ntb = saved_ntb;
            }
        }
    }

    /* KPI 仪表条与故障注入条仅在 ① 3D 电磁与工作台显示，释放 ②/③/④ 纵向空间 */
    if (g_active_workspace == 0) {
        float kpi_h = ImGui::GetTextLineHeightWithSpacing() * 2.0f + S(8.0f);
        ImGui::BeginChild("##KpiRibbon", ImVec2(-1, kpi_h + ImGui::GetStyle().WindowPadding.y * 2.0f + S(6.0f)), true, ImGuiWindowFlags_NoScrollbar);
        char b1[40], b2[40], b3[48], b4[40], b5[40], b6[40], b7[48], b8[40];
        char d_sinr[24] = "", d_nmse[24] = "", d_tput[24] = "";
        snprintf(b1, sizeof(b1), "%d 径 (%s)", g_has_probe ? g_probe.n : 0, (g_has_probe && g_cst.has_los) ? "LOS" : "NLOS");
        snprintf(b2, sizeof(b2), "%.1f dBm", (g_has_probe && isfinite(g_probe.total_dbm)) ? g_probe.total_dbm : -140.0);
        snprintf(b3, sizeof(b3), "%.1fns / %.1fMHz", g_has_probe ? (double)g_cst.rms_delay_ns : 0.0, g_has_probe ? (double)g_cst.coh_bw_mhz : 0.0);
        snprintf(b4, sizeof(b4), "%.1f dB", g_nr_ok ? g_nr.ce_mse_db : 0.0);
        snprintf(b5, sizeof(b5), "%.1f%% | PAPR %.1fdB", g_nr_ok ? g_nr.evm_pct : 0.0, g_nr_ok ? g_nr.papr_db : 0.0f);
        snprintf(b6, sizeof(b6), "%.1f dB", g_nr_ok ? g_nr.post_sinr_db : 0.0);
        snprintf(b7, sizeof(b7), "%.2f / %.2f Mbps", g_nr_ok ? g_nr.bler : 1.0, g_nr_ok ? g_nr.throughput_mbps : 0.0);
        snprintf(b8, sizeof(b8), "CQI=%d RI=%d PMI=%d", g_nr_ok ? g_nr.csi_cqi : 0, g_nr_ok ? g_nr.csi_ri : 1, g_nr_ok ? g_nr.csi_pmi : 0);
        if (g_baseA.valid && g_nr_ok) {
            snprintf(d_sinr, sizeof(d_sinr), "%+.1f", g_nr.post_sinr_db - g_baseA.sinr);
            snprintf(d_nmse, sizeof(d_nmse), "%+.1f", g_nr.ce_mse_db - g_baseA.nmse);
            snprintf(d_tput, sizeof(d_tput), "%+.2f", g_nr.throughput_mbps - g_baseA.tput);
        }
        if (ImGui::BeginTable("##kpi8", 8, ImGuiTableFlags_SizingStretchSame)) {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0); kpi_badge("多径数量", b1, ImVec4(0.13f, 0.83f, 0.93f, 1.0f));
            ImGui::TableSetColumnIndex(1); kpi_badge("接收功率", b2, g_dark_theme ? ImVec4(0.93f, 0.95f, 0.98f, 1.0f) : ImVec4(0.10f, 0.18f, 0.32f, 1.0f));
            ImGui::TableSetColumnIndex(2); kpi_badge("时延扩展 / Bc", b3, ImVec4(0.96f, 0.62f, 0.04f, 1.0f));
            ImGui::TableSetColumnIndex(3); kpi_badge("CE NMSE", b4, ImVec4(0.13f, 0.83f, 0.93f, 1.0f), d_nmse, (g_nr.ce_mse_db - g_baseA.nmse) <= 0);
            ImGui::TableSetColumnIndex(4); kpi_badge("EVM / PAPR", b5, g_dark_theme ? ImVec4(0.93f, 0.95f, 0.98f, 1.0f) : ImVec4(0.10f, 0.18f, 0.32f, 1.0f));
            ImGui::TableSetColumnIndex(5); kpi_badge("后均衡 SINR", b6, ImVec4(0.06f, 0.80f, 0.56f, 1.0f), d_sinr, (g_nr.post_sinr_db - g_baseA.sinr) >= 0);
            ImGui::TableSetColumnIndex(6); kpi_badge("BLER / 吞吐", b7, (g_nr_ok && g_nr.bler < 0.1) ? ImVec4(0.06f, 0.80f, 0.56f, 1.0f) : ImVec4(0.96f, 0.25f, 0.37f, 1.0f), d_tput, (g_nr.throughput_mbps - g_baseA.tput) >= 0);
            ImGui::TableSetColumnIndex(7); kpi_badge("闭环 CSI", b8, ImVec4(0.66f, 0.33f, 0.97f, 1.0f));
            ImGui::EndTable();
        }
        ImGui::EndChild();

        ImGui::BeginChild("##DiagBar", ImVec2(-1, ImGui::GetFrameHeight() + ImGui::GetStyle().WindowPadding.y * 2.0f + S(2.0f)), true, ImGuiWindowFlags_HorizontalScrollbar);
        draw_auto_diagnosis_inline();
        ImGui::SameLine(); ImGui::TextDisabled("|"); ImGui::SameLine();
        if (ImGui::SmallButton(g_ue_anim_play ? "|| 暂停UE轨迹##ue" : "▶ 漫游UE轨迹##ue")) g_ue_anim_play = !g_ue_anim_play;
        ImGui::SameLine();
        ImGui::Checkbox("联动UE##diag", &g_live_move_ue);
        ImGui::SameLine();
        if (ImGui::SmallButton(g_baseA.valid ? "更新基准A##ab" : "锁基准A##ab")) { capture_baseline_a(); g_show_ab_card = true; }
        ImGui::SameLine();
        if (ImGui::SmallButton(g_show_ab_card ? "隐藏A/B##ab" : "A/B对比##ab")) { if (!g_baseA.valid) capture_baseline_a(); g_show_ab_card = !g_show_ab_card; }
        ImGui::SameLine();
        static const char *fault_items[] = {
            " 故障演练...", "1. 关闭定时同步 (相位卷绕)", "2. ADC 4-bit 严重削波",
            "3. 关闭 IRC (色噪雪崩)", "4. 高速 250km/h 无 CFO 补偿",
            "5. 功放低 IBO 2dB 非线性", "6. 强本振相噪 (-75 dBc/Hz)"
        };
        ImGui::SetNextItemWidth(S(168.0f));
        if (ImGui::Combo("##faultsel", &g_fault_preset_idx, fault_items, 7) && g_fault_preset_idx > 0) {
            capture_ghost_h();
            if (g_fault_preset_idx == 1) g_nrcfg.remove_tau0 = 0;
            else if (g_fault_preset_idx == 2) g_nrcfg.adc_bits = 4;
            else if (g_fault_preset_idx == 3) { g_nrcfg.interf_inr_db = 12.0; g_nrcfg.mrc_en = 1; }
            else if (g_fault_preset_idx == 4) { g_nrcfg.ue_speed_kmh = 250.0; g_nrcfg.cfo_hz = 400.0; g_nrcfg.cfo_comp_en = 0; }
            else if (g_fault_preset_idx == 5) { g_nrcfg.pa_ibo_db = 2.0; g_nrcfg.cfr_en = 0; }
            else if (g_fault_preset_idx == 6) { g_nrcfg.phase_noise_dbc = -75.0; g_nrcfg.ptrs_en = 0; }
            start_nr();
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("恢复正常")) {
            g_fault_preset_idx = 0;
            g_nrcfg.remove_tau0 = 1; g_nrcfg.adc_bits = 12; g_nrcfg.mrc_en = 0; g_nrcfg.cfo_comp_en = 1;
            g_nrcfg.ue_speed_kmh = 30.0; g_nrcfg.pa_ibo_db = 0.0; g_nrcfg.phase_noise_dbc = 0.0;
            g_nrcfg.iq_gain_imb_db = 0.0; g_nrcfg.iq_phase_imb_deg = 0.0; start_nr();
        }
        ImGui::EndChild();
    }

    if (g_active_workspace == 1) {
        draw_rf_link_workspace();
    } else if (g_active_workspace == 2) {
        draw_sls_workspace();
    } else if (g_active_workspace == 3) {
        draw_ic_rtl_workspace();
    } else if (g_active_workspace == 4) {
        draw_edu_workspace();
    } else if (g_map_edit_mode) {
        if (ImGui::SmallButton("← 返回 3D 实时仿真视图")) g_map_edit_mode = false;
        ImGui::SameLine();
        ImGui::TextDisabled("① 场景与信道 · 3D 建筑 / 曲面几何体编辑模式");
        draw_map_editor_workspace();
    } else {
        /* ---------- 2. 三栏一体化主舞台: 左控制栏 | 中 3D+信道 | 右 6 大基带算法环节 ---------- */
        float avail_h = ImGui::GetContentRegionAvail().y;
        float total_w = ImGui::GetContentRegionAvail().x;
        float sp_x = ImGui::GetStyle().ItemSpacing.x;
        float left_w   = clampf(total_w * 0.195f, S(230.0f), S(320.0f));
        float center_w = clampf((total_w - left_w - sp_x * 2.0f) * 0.50f, S(320.0f), total_w * 0.56f);

        /* ===== 左栏: 场景几何 + 6 传播组合 + 核心信道/基带参数 ===== */
        ImGui::BeginChild("##LeftRail", ImVec2(left_w, avail_h), true);
        bool busy = (g_busy != 0 || g_ib != 0);

        if (ImGui::CollapsingHeader("1. 场景地图与任意几何体", ImGuiTreeNodeFlags_DefaultOpen)) {
            if (ImGui::SmallButton("[编辑] 切换 3D 地图编辑模式 →")) g_map_edit_mode = true;
            const char *modes[] = { "CBD 都市", "随机建筑", "室内户型", "智慧校园", "曲面场景" };
            int m = (int)g_sc.mode;
            if (ImGui::Combo("模板", &m, modes, 5) && !busy) { g_sc.mode = (SceneMode)m; regen_scene(false); }
            ImGui::SliderFloat("密度", &g_sc.density, 0.10f, 0.95f, "%.2f");
            ImGui::SliderFloat("边长", &g_sc.size, 80.0f, 500.0f, "%.0f m");
            ImGui::Columns(2, "##gbtn2", false);
            if (ImGui::Button("生成地图", ImVec2(-1, 0)) && !busy) regen_scene(false);
            ImGui::NextColumn();
            if (ImGui::Button("随机换图", ImVec2(-1, 0)) && !busy) regen_scene(true);
            ImGui::NextColumn();
            if (ImGui::Button("保存JSON", ImVec2(-1, 0))) save_config_json();
            ImGui::NextColumn();
            if (ImGui::Button("加载JSON", ImVec2(-1, 0)) && !busy) load_config_json();
            ImGui::NextColumn();
            if (ImGui::Button("+异形多边楼", ImVec2(-1, 0)) && !busy) {
                scene_add_poly_building(&g_sc, g_sc.size * 0.48f, g_sc.size * 0.48f, 10.5f, 32.0f, 6, M_GLASS);
                render_upload(&g_sc); start_sim();
            }
            ImGui::NextColumn();
            if (ImGui::Button("+圆柱/球体", ImVec2(-1, 0)) && !busy) {
                scene_add_cylinder(&g_sc, g_sc.size * 0.42f, g_sc.size * 0.44f, 8.0f, 26.0f, 20, M_GLASS);
                render_upload(&g_sc); start_sim();
            }
            ImGui::NextColumn();
            if (ImGui::Button("+棱锥建筑", ImVec2(-1, 0)) && !busy) {
                scene_add_cone(&g_sc, g_sc.size * 0.35f, g_sc.size * 0.62f, 9.0f, 24.0f, 12, M_CONCRETE);
                render_upload(&g_sc); start_sim();
            }
            ImGui::NextColumn();
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.06f, 0.48f, 0.65f, 1.0f));
            if (ImGui::Button("导入OBJ网格", ImVec2(-1, 0)) && !busy) {
                char fn[MAX_PATH] = {0};
                OPENFILENAMEA ofn = {};
                ofn.lStructSize = sizeof(ofn); ofn.hwndOwner = g_hw;
                ofn.lpstrFilter = "Wavefront OBJ (*.obj)\0*.obj\0All (*.*)\0*.*\0";
                ofn.lpstrFile = fn; ofn.nMaxFile = MAX_PATH;
                ofn.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST;
                if (GetOpenFileNameA(&ofn)) {
                    int nt = scene_load_obj(&g_sc, fn, M_CONCRETE, 1.0f, v3(g_sc.size * 0.5f, g_sc.size * 0.5f, 0.0f));
                    if (nt > 0) { render_upload(&g_sc); start_sim(); }
                }
            }
            ImGui::PopStyleColor();
            ImGui::Columns(1);

            /* 街道障碍物一键投放: 植物/路灯/行人 (均带真实介电材质参数) */
            ImGui::Columns(3, "##prop3", false);
            if (ImGui::Button("+树木", ImVec2(-1, 0)) && !busy) {
                scene_add_tree(&g_sc, g_rb.x + 3.0f, g_rb.y + 2.0f, 1.15f);
                render_upload(&g_sc); run_probe_at(g_rb); start_sim();
            }
            ImGui::NextColumn();
            if (ImGui::Button("+路灯", ImVec2(-1, 0)) && !busy) {
                scene_add_streetlight(&g_sc, g_rb.x - 3.0f, g_rb.y + 2.5f, 6.2f, 1.0f, 0.0f);
                render_upload(&g_sc); run_probe_at(g_rb); start_sim();
            }
            ImGui::NextColumn();
            if (ImGui::Button("+行人", ImVec2(-1, 0)) && !busy) {
                scene_add_human(&g_sc, g_rb.x + 1.5f, g_rb.y - 1.5f, 0.0f);
                render_upload(&g_sc); run_probe_at(g_rb); start_sim();
            }
            ImGui::Columns(1);
        }

        if (ImGui::CollapsingHeader("2. 射线追踪、GPU 加速与收发坐标")) {
            ImGui::PushStyleColor(ImGuiCol_Button, (g_gpu_accel_en && g_gpu.available) ? ImVec4(0.08f, 0.64f, 0.36f, 1.0f) : ImVec4(0.24f, 0.28f, 0.36f, 1.0f));
            if (ImGui::Button(g_gpu_accel_en ? (g_gpu.available ? "GPU Compute 加速: 开" : "GPU 不可用 (CPU 回退)") : "GPU Compute 加速: 关", ImVec2(-1, 0))) {
                g_gpu_accel_en = !g_gpu_accel_en;
                start_sim();
            }
            ImGui::PopStyleColor();
            if (g_gpu.last_gpu_ms > 0.05 && g_gpu.last_cpu_ms > 0.05) {
                ImGui::TextColored(ImVec4(0.32f, 0.95f, 0.65f, 1.0f), "实测: GPU %.2fms vs CPU %.2fms (%.1f×)", g_gpu.last_gpu_ms, g_gpu.last_cpu_ms, g_gpu.last_cpu_ms / g_gpu.last_gpu_ms);
            }
            bool rt_ord = false;
            rt_ord |= ImGui::SliderFloat("载频", &g_cfg.freq_ghz, 0.4f, 60.0f, "%.2f GHz");
            rt_ord |= ImGui::SliderInt("反射次数", &g_cfg.max_ref, 0, 6);
            rt_ord |= ImGui::SliderInt("透射次数", &g_cfg.max_trans, 0, 3);
            rt_ord |= ImGui::SliderInt("绕射次数", &g_cfg.max_diff, 0, 2);
            rt_ord |= ImGui::Checkbox("开启外立面漫散射 (Degli-Esposti)", &g_p_scat);
            ImGui::Separator();
            bool tx_chg = false, rx_chg = false;
            tx_chg |= ImGui::SliderFloat("TX X", &g_cfg.tx.x, 2.0f, g_sc.size - 2.0f, "%.1f m");
            tx_chg |= ImGui::SliderFloat("TX Y", &g_cfg.tx.y, 2.0f, g_sc.size - 2.0f, "%.1f m");
            tx_chg |= ImGui::SliderFloat("TX Z", &g_cfg.tx.z, 1.0f, 60.0f, "%.1f m");
            if (tx_chg && !busy) {
                run_probe_at(g_has_probe ? g_probe.rx : v3(g_sc.size * 0.68f, g_sc.size * 0.56f, g_cfg.rx_h));
                start_sim();
            }
            float rxx = g_has_probe ? g_probe.rx.x : g_sc.size * 0.68f;
            float rxy = g_has_probe ? g_probe.rx.y : g_sc.size * 0.56f;
            rx_chg |= ImGui::SliderFloat("RX X", &rxx, 2.0f, g_sc.size - 2.0f, "%.1f m");
            rx_chg |= ImGui::SliderFloat("RX Y", &rxy, 2.0f, g_sc.size - 2.0f, "%.1f m");
            rx_chg |= ImGui::SliderFloat("RX Z", &g_cfg.rx_h, 0.5f, 25.0f, "%.1f m");
            if (rx_chg) run_probe_at(v3(rxx, rxy, g_cfg.rx_h));
            if (rt_ord) {
                g_p_los   = true;
                g_p_ref1  = (g_cfg.max_ref >= 1);
                g_p_ref2  = (g_cfg.max_ref >= 2);
                g_p_trans = (g_cfg.max_trans >= 1);
                g_cfg.diffraction = (g_cfg.max_diff > 0) ? 1 : 0;
                g_p_diff = (g_cfg.max_diff > 0);
                sync_prop_mask();
                run_probe_at(g_has_probe ? g_probe.rx : g_rb);
                start_sim();
            }
            ImGui::SliderInt("射线数", &g_cfg.nrays, 1000, 40000);
            const char *pols[] = { "TE 垂直极化", "TM 水平极化" };
            ImGui::Combo("极化", &g_cfg.pol, pols, 2);
            bool sr = g_view.show_rays != 0, sh = g_view.show_heat != 0, ss = g_view.shadows != 0;
            if (ImGui::Checkbox("射线", &sr)) g_view.show_rays = sr ? 1 : 0; ImGui::SameLine();
            if (ImGui::Checkbox("热图", &sh)) g_view.show_heat = sh ? 1 : 0; ImGui::SameLine();
            if (ImGui::Checkbox("阴影", &ss)) g_view.shadows = ss ? 1 : 0;
            ImGui::Checkbox("仅TX→RX射线", &g_only_rx_rays); ImGui::SameLine();
            ImGui::Checkbox("路径标注", &g_show_path_lbl);
        }

        if (ImGui::CollapsingHeader("3. 无线信道与链路参数", ImGuiTreeNodeFlags_DefaultOpen)) {
            bool nr_chg = false;
            static const char *ch_srcs[8] = {
                "3D 射线追踪 (实时多径)", "3GPP 38.901 TDL-A (NLOS)", "3GPP 38.901 TDL-B (NLOS)",
                "3GPP 38.901 TDL-C (NLOS)", "3GPP 38.901 TDL-D (LOS)", "3GPP 38.901 TDL-E (LOS)",
                "3GPP 38.901 CDL-C (MIMO)", "3GPP 38.901 CDL-D (LOS)"
            };
            if (ImGui::Combo("信道源##chsrc", &g_chan_src, ch_srcs, 8)) {
                run_probe_at(g_has_probe ? g_probe.rx : g_rb);
            }
            if (g_chan_src > 0) {
                if (ImGui::SliderFloat("38.901 时延扩展##ds38", &g_chan_ds_ns, 10.0f, 600.0f, "%.0f ns")) {
                    run_probe_at(g_has_probe ? g_probe.rx : g_rb);
                }
            }
            nr_chg |= ImGui::SliderInt("MCS", &g_nrcfg.mcs, 0, 27);
            nr_chg |= ImGui::SliderInt("PRB", &g_nrcfg.n_prb, 4, 24);
            float snr = (float)g_nrcfg.snr_db;
            bool auto_snr = g_nrcfg.snr_from_rt3 != 0;
            if (ImGui::Checkbox("按3D实测功率联动SNR (LOS>NLOS)", &auto_snr)) { g_nrcfg.snr_from_rt3 = auto_snr ? 1 : 0; nr_chg = true; }
            help_tip("勾选后依据 3D 射线追踪实测接收功率 P_rx 与 3GPP 热噪声底噪自动计算链路 SNR，取消勾选则使用下方手动 SNR 滑块");
            if (!auto_snr) {
                if (ImGui::SliderFloat("手动SNR", &snr, -4.0f, 28.0f, "%.1f dB")) { g_nrcfg.snr_db = snr; nr_chg = true; }
            }
            float inr = (g_nrcfg.interf_inr_db > -50.0) ? (float)g_nrcfg.interf_inr_db : 0.0f;
            if (ImGui::SliderFloat("色噪INR", &inr, 0.0f, 16.0f, "%.1f dB")) {
                g_nrcfg.interf_inr_db = (inr > 0.5f) ? (double)inr : -100.0;
                nr_chg = true;
            }
            bool t0 = g_nrcfg.remove_tau0 != 0;
            if (ImGui::Checkbox("首径同步 (remove_tau0)", &t0)) { g_nrcfg.remove_tau0 = t0 ? 1 : 0; rebuild_cfr(); nr_chg = true; }
            const char *mimos[4] = { "1×1 SISO (单发单收)", "2×2 MIMO (双流)", "4×2 MIMO (4收2流)", "4×4 MIMO (4收4流 Type1双CDM)" };
            int mimo_idx = (g_nrcfg.n_rx == 4 && g_nrcfg.n_layers == 4) ? 3
                         : ((g_nrcfg.n_rx == 4) ? 2
                         : ((g_nrcfg.n_rx == 2 && g_nrcfg.n_layers == 2) ? 1 : 0));
            if (ImGui::Combo("MIMO阵列", &mimo_idx, mimos, 4)) {
                if (mimo_idx == 0) { g_nrcfg.n_rx = 1; g_nrcfg.n_layers = 1; }
                else if (mimo_idx == 1) { g_nrcfg.n_rx = 2; g_nrcfg.n_layers = 2; }
                else if (mimo_idx == 2) { g_nrcfg.n_rx = 4; g_nrcfg.n_layers = 2; }
                else { g_nrcfg.n_rx = 4; g_nrcfg.n_layers = 4; }
                nr_chg = true;
            }
            bool pmi_en = g_nrcfg.pmi_precoding_en != 0;
            if (ImGui::Checkbox("闭环 PMI 预编码 (3GPP Type I)", &pmi_en)) { g_nrcfg.pmi_precoding_en = pmi_en ? 1 : 0; if (pmi_en && g_nrcfg.n_rx < 2) g_nrcfg.n_rx = 2; nr_chg = true; }
            help_tip("启用 3GPP TS 38.214 Table 5.2.2.2.1-1 2-Port Type I 码本搜索，实时将最优预编码矩阵 W 施加到发端信道 H_eff = H·W");
            ImGui::Separator();
            ImGui::TextDisabled("真实 RF/DFE 损伤与补偿");
            float spd = (float)g_nrcfg.ue_speed_kmh;
            if (ImGui::SliderFloat("UE速度", &spd, 0.0f, 300.0f, "%.0f km/h")) { g_nrcfg.ue_speed_kmh = spd; nr_chg = true; }
            float cfo = (float)g_nrcfg.cfo_hz;
            if (ImGui::SliderFloat("频偏CFO", &cfo, -800.0f, 800.0f, "%.0f Hz")) { g_nrcfg.cfo_hz = cfo; nr_chg = true; }
            bool cfo_en = g_nrcfg.cfo_comp_en != 0;
            if (ImGui::Checkbox("盲CFO估计与NCO补偿", &cfo_en)) { g_nrcfg.cfo_comp_en = cfo_en ? 1 : 0; nr_chg = true; }
            float sto = (float)g_nrcfg.sto_samples;
            if (ImGui::SliderFloat("时偏STO", &sto, -6.0f, 6.0f, "%+.2f samp")) { g_nrcfg.sto_samples = sto; nr_chg = true; }
            bool sto_en = g_nrcfg.sto_comp_en != 0;
            if (ImGui::Checkbox("盲STO估计与相位斜坡补偿", &sto_en)) { g_nrcfg.sto_comp_en = sto_en ? 1 : 0; nr_chg = true; }
            const char *adc_it[] = { "Float", "12-bit", "10-bit", "8-bit", "6-bit" };
            int ai = g_nrcfg.adc_bits == 0 ? 0 : g_nrcfg.adc_bits == 12 ? 1 : g_nrcfg.adc_bits == 10 ? 2 : g_nrcfg.adc_bits == 8 ? 3 : 4;
            if (ImGui::Combo("ADC位宽", &ai, adc_it, 5)) { int am[5] = { 0, 12, 10, 8, 6 }; g_nrcfg.adc_bits = am[ai]; nr_chg = true; }
            const char *src_it[] = { "射线追踪探针", "38.901 TDL-A", "38.901 TDL-B", "38.901 TDL-C", "38.901 TDL-D (LOS)", "38.901 TDL-E (LOS)",
                                     "38.901 CDL-A", "38.901 CDL-B", "38.901 CDL-C", "38.901 CDL-D (LOS)", "38.901 CDL-E (LOS)" };
            if (ImGui::Combo("信道源", &g_chan_src, src_it, 11)) nr_chg = true;
            help_tip("链路仿真使用的信道: 3D 射线追踪探针, 或 TR 38.901 §7.7 TDL/CDL 统计模型 (全表, 一次快照; 同 em3d_cli --chan tdl-x/cdl-x)");
            if (g_chan_src > 0 && ImGui::SliderFloat("时延扩展 DS", &g_chan_ds_ns, 10.0f, 1000.0f, "%.0f ns")) nr_chg = true;
            ImGui::SliderInt("平均TB数", &g_nr_ntb, 1, 16);
            if (nr_chg) start_nr();
        }
        if (ImGui::CollapsingHeader("4. 射频损伤 / 3D邻区基站 / 4×4闭环")) {
            bool rf_chg = false, rt_chg = false;
            bool ari = g_nrcfg.auto_ri_en != 0;
            if (ImGui::Checkbox("闭环自动 RI 降秩 (LOS 4×4→2流)", &ari)) { g_nrcfg.auto_ri_en = ari ? 1 : 0; rf_chg = true; }
            bool ptrs = g_nrcfg.ptrs_en != 0;
            if (ImGui::Checkbox("5G PT-RS 相位追踪消 CPE", &ptrs)) { g_nrcfg.ptrs_en = ptrs ? 1 : 0; rf_chg = true; }
            bool crsic = g_nrcfg.lte_crs_ic_en != 0;
            if (ImGui::Checkbox("4G LTE 邻区 CRS-IC 消除", &crsic)) { g_nrcfg.lte_crs_ic_en = crsic ? 1 : 0; rf_chg = true; }
            ImGui::Separator();
            if (ImGui::Checkbox("启用 3D 邻区干扰基站 (AoA→R_nn)", &g_interf_bs_en)) { rt_chg = true; }
            if (g_interf_bs_en) {
                rt_chg |= ImGui::SliderFloat("邻区BS X", &g_interf_bs.x, 10.0f, g_sc.size - 10.0f, "%.0fm");
                rt_chg |= ImGui::SliderFloat("邻区BS Y", &g_interf_bs.y, 10.0f, g_sc.size - 10.0f, "%.0fm");
                ImGui::TextDisabled("实测干扰 AoA=%.0f° | INR=%.1fdB", g_nrcfg.interf_aoa_rad * 57.2958, g_nrcfg.interf_inr_db);
            }
            bool ant38 = g_cfg.ant_pattern_38901 != 0;
            if (ImGui::Checkbox("3GPP 38.901 65°/10° 扇区天线", &ant38)) { g_cfg.ant_pattern_38901 = ant38 ? 1 : 0; rt_chg = true; }
            if (ant38) {
                rt_chg |= ImGui::SliderFloat("扇区方位角", &g_cfg.tx_az_deg, -180.0f, 180.0f, "%.0f°");
                rt_chg |= ImGui::SliderFloat("电下倾角", &g_cfg.tx_downtilt_deg, 0.0f, 20.0f, "%.1f°");
            }
            ImGui::Separator();
            float ibo = (float)g_nrcfg.pa_ibo_db;
            if (ImGui::SliderFloat("功放PA IBO (0=理想)", &ibo, 0.0f, 12.0f, "%.1f dB")) { g_nrcfg.pa_ibo_db = ibo; rf_chg = true; }
            bool cfr = g_nrcfg.cfr_en != 0;
            if (ImGui::Checkbox("CFR 削峰降 PAPR", &cfr)) { g_nrcfg.cfr_en = cfr ? 1 : 0; rf_chg = true; }
            float pn = (float)g_nrcfg.phase_noise_dbc;
            if (ImGui::SliderFloat("本振相噪 (0=关)", &pn, -110.0f, 0.0f, "%.0f dBc/Hz")) { g_nrcfg.phase_noise_dbc = (pn < -50.0f) ? pn : 0.0; rf_chg = true; }
            float iqg = (float)g_nrcfg.iq_gain_imb_db;
            if (ImGui::SliderFloat("I/Q 幅度失配", &iqg, 0.0f, 3.0f, "%.2f dB")) { g_nrcfg.iq_gain_imb_db = iqg; rf_chg = true; }
            float iqp = (float)g_nrcfg.iq_phase_imb_deg;
            if (ImGui::SliderFloat("I/Q 相位失配", &iqp, 0.0f, 15.0f, "%.1f°")) { g_nrcfg.iq_phase_imb_deg = iqp; rf_chg = true; }
            ImGui::TextDisabled("ACLR=%.1fdB | CPE=%.1f° | ICI=%.0fdB%s",
                                g_nr.pa_aclr_db, g_nr.cpe_est_deg, g_nr.ici_power_db,
                                g_nr.auto_ri_dropped ? " | Auto-RI已降秩" : "");
            if (rt_chg) run_probe_at(g_rb);
            else if (rf_chg) start_nr();
            ImGui::Separator();
            if (ImGui::SmallButton("打开 ③ 完整射频 DFE 实验室 →")) g_active_workspace = 2;
            if (ImGui::SmallButton("打开 ④ 系统级多站网规 (SLS) →")) g_active_workspace = 3;
            if (ImGui::SmallButton("打开 ⑤ 数字IC / RTL 工作台 →")) g_active_workspace = 4;
        }
        ImGui::EndChild();

        ImGui::SameLine();

        /* ===== 中栏: 3D PBR 地图视口 (上) + 电磁多径与宽带信道环节 (下) ===== */
        ImGui::BeginChild("##CenterCol", ImVec2(center_w, avail_h), false, ImGuiWindowFlags_NoScrollbar);
        {
            float vp_panel_h = avail_h * 0.58f;
            ImGui::BeginChild("##3DPanel", ImVec2(-1, vp_panel_h), true, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
            {
                /* 3D 视口快捷栏 (分两行自适应宽度，彻底杜绝按键压扁/截断) */
                const char *mnames[5] = { "CBD都市", "随机", "室内", "校园", "曲面" };
                for (int i = 0; i < 5; i++) {
                    if (i > 0) ImGui::SameLine();
                    bool cur = ((int)g_sc.mode == i);
                    if (cur) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.06f, 0.56f, 0.74f, 1.0f));
                    if (ImGui::Button(mnames[i], ImVec2(0, 0)) && !busy) { g_sc.mode = (SceneMode)i; regen_scene(false); }
                    if (cur) ImGui::PopStyleColor();
                }
                ImGui::SameLine(); ImGui::TextDisabled("|"); ImGui::SameLine();
                const char *cmodes[3] = { "旋转视角", "点击放TX", "点击放RX" };
                for (int i = 0; i < 3; i++) {
                    if (i > 0) ImGui::SameLine();
                    bool on = (g_vp_click_mode == i);
                    if (on) ImGui::PushStyleColor(ImGuiCol_Button, i == 1 ? ImVec4(0.85f, 0.48f, 0.04f, 1.0f) : ImVec4(0.06f, 0.62f, 0.56f, 1.0f));
                    if (ImGui::Button(cmodes[i], ImVec2(0, 0))) g_vp_click_mode = i;
                    if (on) ImGui::PopStyleColor();
                }
                /* 第二行: 相机视角 + 射线筛选 + 多站 SINR */
                if (ImGui::Button("3D复位", ImVec2(0, 0))) reset_cam();
                ImGui::SameLine();
                if (ImGui::Button("顶视", ImVec2(0, 0))) { g_cam.pitch = 1.48f; g_cam.yaw = 0.0f; g_cam.dist = g_sc.size * 1.18f; }
                ImGui::SameLine();
                if (ImGui::Button(g_ib ? "SINR计算中" : "多站SINR", ImVec2(0, 0)) && !g_ib) { start_sinr(); g_sinr_heat = true; }
                ImGui::SameLine(); ImGui::TextDisabled("|"); ImGui::SameLine();
                ImGui::PushStyleColor(ImGuiCol_Button, g_only_rx_rays ? ImVec4(0.06f, 0.62f, 0.45f, 1.0f) : ImVec4(0.14f, 0.18f, 0.26f, 1.0f));
                if (ImGui::Button(g_only_rx_rays ? "仅看TX→RX到达径" : "全场景射线", ImVec2(0, 0))) g_only_rx_rays = !g_only_rx_rays;
                ImGui::PopStyleColor();
                ImGui::SameLine();
                ImGui::PushStyleColor(ImGuiCol_Button, g_show_path_lbl ? ImVec4(0.10f, 0.46f, 0.64f, 1.0f) : ImVec4(0.14f, 0.18f, 0.26f, 1.0f));
                if (ImGui::Button("路径标注", ImVec2(0, 0))) g_show_path_lbl = !g_show_path_lbl;
                ImGui::PopStyleColor();

                ImVec2 vpos = ImGui::GetCursorScreenPos();
                ImVec2 vsz  = ImGui::GetContentRegionAvail();
                int vw = std::max(64, (int)vsz.x), vh = std::max(64, (int)vsz.y);
                int ssw = std::min(3840, (int)(vw * 1.5f));
                int ssh = std::min(2160, (int)(vh * 1.5f));

                ensure_fbo(ssw, ssh);
                glBindFramebuffer(GL_FRAMEBUFFER, g_fbo);
                glViewport(0, 0, ssw, ssh);
                glDisable(GL_SCISSOR_TEST);
                glClearColor(0.02f, 0.04f, 0.08f, 1.0f);
                glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
                const Viz3 *viz = g_sim ? rt3_viz(g_sim) : nullptr;
                const Rx3  *rx  = g_sim ? rt3_rx(g_sim)  : nullptr;
                V3 rx_mk = g_has_probe ? g_probe.rx : g_rb;
                render_set_probe_paths(g_has_probe ? &g_probe : nullptr, g_only_rx_rays ? 1 : 0, g_sel_path_idx);
                render_frame_rect(0, 0, ssw, ssh, &g_cam, &g_sc, viz, rx, g_rxmode, &g_view, &g_cfg.tx, 1, g_ra, rx_mk, g_time);
                glBindFramebuffer(GL_FRAMEBUFFER, 0);
                glDisable(GL_DEPTH_TEST); glDisable(GL_CULL_FACE); glActiveTexture(GL_TEXTURE0);

                ImGui::Image((ImTextureID)(intptr_t)g_fbo_tex, ImVec2((float)vw, (float)vh), ImVec2(0, 1), ImVec2(1, 0));

                if (ImGui::IsItemHovered()) {
                    ImGuiIO &io = ImGui::GetIO();
                    if (io.MouseWheel != 0.0f)
                        g_cam.dist = clampf(g_cam.dist * (io.MouseWheel > 0 ? 0.88f : 1.13f), 15.0f, g_sc.size * 3.5f);
                    bool place_tx = (g_vp_click_mode == 1) || io.KeyCtrl;
                    bool place_rx = (g_vp_click_mode == 2) || io.KeyShift;
                    if (ImGui::IsMouseClicked(0) && (place_tx || place_rx)) {
                        V3 ro, rd;
                        render_screen_ray(&g_cam, vw, vh, (int)(io.MousePos.x - vpos.x), (int)(io.MousePos.y - vpos.y), &ro, &rd);
                        if (fabsf(rd.z) > 1e-5f) {
                            float plane_z = place_tx ? 0.0f : g_cfg.rx_h;
                            float t = (plane_z - ro.z) / rd.z;
                            if (t > 0.0f) {
                                V3 hit = ad(ro, ml(rd, t));
                                if (hit.x > 2 && hit.x < g_sc.size - 2 && hit.y > 2 && hit.y < g_sc.size - 2) {
                                    if (place_tx && !busy) {
                                        g_cfg.tx.x = hit.x; g_cfg.tx.y = hit.y;
                                        run_probe_at(g_has_probe ? g_probe.rx : v3(g_sc.size * 0.68f, g_sc.size * 0.56f, g_cfg.rx_h));
                                        start_sim();
                                        snprintf(g_status, sizeof(g_status), "发射机 TX 已移至 (%.1f, %.1f, %.1f)m", g_cfg.tx.x, g_cfg.tx.y, g_cfg.tx.z);
                                    } else if (place_rx) {
                                        run_probe_at(v3(hit.x, hit.y, g_cfg.rx_h));
                                        snprintf(g_status, sizeof(g_status), "接收机 RX 已移至 (%.1f, %.1f, %.1f)m", hit.x, hit.y, g_cfg.rx_h);
                                    }
                                }
                            }
                        }
                    } else if (ImGui::IsMouseDragging(0) && !place_tx && !place_rx) {
                        g_cam.yaw -= io.MouseDelta.x * 0.0065f;
                        g_cam.pitch = clampf(g_cam.pitch + io.MouseDelta.y * 0.0065f, 0.08f, 1.48f);
                    } else if (ImGui::IsMouseReleased(0) && !place_tx && !place_rx && g_has_probe && g_probe.n > 0) {
                        ImVec2 drag_d = ImGui::GetMouseDragDelta(0);
                        if (hypotf(drag_d.x, drag_d.y) < 5.0f) {
                            /* 3D 视口直接点击射线反向拾取: 计算鼠标到每条 TX->RX 投影线段的最近像素距离 */
                            M4 vpm = render_viewproj(vw, vh, &g_cam);
                            auto proj2 = [&](V3 pt, ImVec2 *o) -> bool {
                                float cx = vpm.m[0]*pt.x + vpm.m[4]*pt.y + vpm.m[8]*pt.z  + vpm.m[12];
                                float cy = vpm.m[1]*pt.x + vpm.m[5]*pt.y + vpm.m[9]*pt.z  + vpm.m[13];
                                float cw = vpm.m[3]*pt.x + vpm.m[7]*pt.y + vpm.m[11]*pt.z + vpm.m[15];
                                if (cw <= 0.1f) return false;
                                o->x = vpos.x + (cx / cw * 0.5f + 0.5f) * (float)vw;
                                o->y = vpos.y + (0.5f - cy / cw * 0.5f) * (float)vh;
                                return true;
                            };
                            float best_d = S(15.0f);
                            int best_i = -1;
                            float mx = io.MousePos.x, my = io.MousePos.y;
                            for (int i = 0; i < g_probe.n; i++) {
                                const PathRec &pr = g_probe.p[i];
                                for (int j = 0; j + 1 < pr.npts; j++) {
                                    ImVec2 a, b;
                                    if (!proj2(pr.pts[j], &a) || !proj2(pr.pts[j + 1], &b)) continue;
                                    float dx = b.x - a.x, dy = b.y - a.y;
                                    float l2 = dx * dx + dy * dy;
                                    float t = (l2 > 1e-4f) ? clampf(((mx - a.x) * dx + (my - a.y) * dy) / l2, 0.0f, 1.0f) : 0.0f;
                                    float px = a.x + t * dx, py = a.y + t * dy;
                                    float d = hypotf(mx - px, my - py);
                                    if (d < best_d) { best_d = d; best_i = i; }
                                }
                            }
                            if (best_i >= 0) {
                                g_sel_path_idx = (g_sel_path_idx == best_i) ? -1 : best_i;
                                if (g_sel_path_idx >= 0) {
                                    const PathRec &pr = g_probe.p[g_sel_path_idx];
                                    const char *mt = pr.ndiff > 0 ? "绕射" : pr.nscat > 0 ? "散射" : pr.ntrans > 0 ? "穿透" : pr.nref >= 2 ? "2阶反" : pr.nref == 1 ? "1阶反" : "LOS";
                                    snprintf(g_status, sizeof(g_status), "3D拾取径#%d [%s] τ=%.1fns | %.1fdBm | AoA=%.0f° AoD=%.0f°",
                                             g_sel_path_idx, mt, pr.delay_ns, g_probe.tx_dbm + pr.amp_db, pr.aoa_az * 57.2958f, pr.aod_az * 57.2958f);
                                }
                            }
                        }
                    } else if (ImGui::IsMouseDragging(1)) {
                        float sc = g_cam.dist * 0.0014f, cy = cosf(g_cam.yaw), sy = sinf(g_cam.yaw);
                        g_cam.target.x += (-sy * io.MouseDelta.x - cy * io.MouseDelta.y) * sc;
                        g_cam.target.y += ( cy * io.MouseDelta.x - sy * io.MouseDelta.y) * sc;
                    }
                }

                ImDrawList *dl = ImGui::GetWindowDrawList();
                /* 将 3D TX 与 RX (UE) 世界坐标投影到视口平面，绘制高对比度悬浮标签 */
                {
                    M4 vp_mat = render_viewproj(vw, vh, &g_cam);
                    auto project_3d = [&](V3 pt, ImVec2 *out_p) -> bool {
                        float cx = vp_mat.m[0]*pt.x + vp_mat.m[4]*pt.y + vp_mat.m[8]*pt.z  + vp_mat.m[12];
                        float cy = vp_mat.m[1]*pt.x + vp_mat.m[5]*pt.y + vp_mat.m[9]*pt.z  + vp_mat.m[13];
                        float cw = vp_mat.m[3]*pt.x + vp_mat.m[7]*pt.y + vp_mat.m[11]*pt.z + vp_mat.m[15];
                        if (cw <= 0.1f) return false;
                        float ndcx = cx / cw, ndcy = cy / cw;
                        if (ndcx < -1.05f || ndcx > 1.05f || ndcy < -1.05f || ndcy > 1.05f) return false;
                        out_p->x = vpos.x + (ndcx * 0.5f + 0.5f) * (float)vw;
                        out_p->y = vpos.y + (0.5f - ndcy * 0.5f) * (float)vh;
                        return true;
                    };
                    ImVec2 ptx, prx;
                    if (project_3d(g_cfg.tx, &ptx)) {
                        char tlbl[64];
                        snprintf(tlbl, sizeof(tlbl), "TX·gNB (%.0f,%.0f,%.0f)m", g_cfg.tx.x, g_cfg.tx.y, g_cfg.tx.z);
                        ImVec2 ts = ImGui::CalcTextSize(tlbl);
                        ImVec2 b0(ptx.x - ts.x * 0.5f - S(7), ptx.y - S(34) - ts.y);
                        ImVec2 b1(ptx.x + ts.x * 0.5f + S(7), ptx.y - S(26));
                        dl->AddLine(ptx, ImVec2(ptx.x, b1.y), IM_COL32(255, 165, 50, 220), 1.6f);
                        dl->AddCircleFilled(ptx, S(4.5f), IM_COL32(255, 165, 50, 255));
                        dl->AddRectFilled(b0, b1, IM_COL32(24, 14, 6, 225), S(5.0f));
                        dl->AddRect(b0, b1, IM_COL32(255, 165, 50, 240), S(5.0f), 0, 1.4f);
                        dl->AddText(ImVec2(b0.x + S(7), b0.y + S(3.5f)), IM_COL32(255, 205, 110, 255), tlbl);
                    }
                    if (project_3d(rx_mk, &prx)) {
                        char rlbl[80];
                        snprintf(rlbl, sizeof(rlbl), "RX·UE (%.0f,%.0f,%.1f)m | %.1fdBm %s",
                                 rx_mk.x, rx_mk.y, rx_mk.z,
                                 (g_has_probe && isfinite(g_probe.total_dbm)) ? g_probe.total_dbm : -140.0,
                                 (g_has_probe && g_cst.has_los) ? "LOS" : "NLOS");
                        ImVec2 ts = ImGui::CalcTextSize(rlbl);
                        ImVec2 b0(prx.x - ts.x * 0.5f - S(7), prx.y - S(36) - ts.y);
                        ImVec2 b1(prx.x + ts.x * 0.5f + S(7), prx.y - S(28));
                        float pulse = S(7.0f) + S(5.0f) * (0.5f + 0.5f * sinf(g_time * 4.5f));
                        dl->AddCircle(prx, pulse, IM_COL32(30, 245, 185, 190), 24, 1.8f);
                        dl->AddCircleFilled(prx, S(4.5f), IM_COL32(30, 245, 185, 255));
                        dl->AddLine(prx, ImVec2(prx.x, b1.y), IM_COL32(30, 245, 185, 220), 1.6f);
                        dl->AddRectFilled(b0, b1, IM_COL32(6, 24, 22, 230), S(5.0f));
                        dl->AddRect(b0, b1, IM_COL32(30, 245, 185, 245), S(5.0f), 0, 1.5f);
                        dl->AddText(ImVec2(b0.x + S(7), b0.y + S(3.5f)), IM_COL32(120, 255, 215, 255), rlbl);
                    }
                    /* 标注 TX->RX 关键多径路径 (前 6 条最强路径 + 当前选中路径) */
                    if (g_show_path_lbl && g_has_probe && g_probe.n > 0) {
                        int order[EM3D_MAX_PATHS];
                        int np_all = g_probe.n;
                        for (int i = 0; i < np_all; i++) order[i] = i;
                        /* 按接收功率降序取最强的 6 条路径做标注 */
                        int n_pick = std::min(np_all, 6);
                        for (int i = 0; i < n_pick; i++) {
                            int best = i;
                            for (int j = i + 1; j < np_all; j++)
                                if (g_probe.p[order[j]].amp_db > g_probe.p[order[best]].amp_db) best = j;
                            std::swap(order[i], order[best]);
                        }
                        bool sel_included = false;
                        for (int i = 0; i < n_pick; i++) if (order[i] == g_sel_path_idx) sel_included = true;
                        if (!sel_included && g_sel_path_idx >= 0 && g_sel_path_idx < np_all && n_pick < EM3D_MAX_PATHS) {
                            order[n_pick++] = g_sel_path_idx;
                        }
                        ImVec2 placed[16];
                        int n_placed = 0;
                        for (int k = 0; k < n_pick; k++) {
                            int idx = order[k];
                            const PathRec &pr = g_probe.p[idx];
                            if (pr.npts < 2) continue;
                            /* 选交互点(若有)或线段中点作为标注锚点 */
                            V3 anchor = (pr.npts >= 3) ? pr.pts[pr.npts / 2]
                                                       : ml(ad(pr.pts[0], pr.pts[1]), 0.5f);
                            ImVec2 sp2;
                            if (!project_3d(anchor, &sp2)) continue;
                            /* 简单防重叠偏移 */
                            for (int q = 0; q < n_placed; q++) {
                                if (fabsf(sp2.x - placed[q].x) < S(95.0f) && fabsf(sp2.y - placed[q].y) < S(20.0f))
                                    sp2.y -= S(21.0f);
                            }
                            if (n_placed < 16) placed[n_placed++] = sp2;
                            bool is_sel = (idx == g_sel_path_idx);
                            const char *mtype = (pr.ndiff > 0) ? "绕射"
                                              : (pr.nscat > 0) ? "散射"
                                              : (pr.ntrans > 0) ? "透射"
                                              : (pr.nref == 0) ? "LOS"
                                              : (pr.nref == 1) ? "1反" : "2反";
                            ImU32 pcol = is_sel ? IM_COL32(255, 240, 60, 255)
                                       : (pr.ndiff > 0) ? IM_COL32(195, 110, 255, 245)
                                       : (pr.nscat > 0) ? IM_COL32(245, 90, 170, 245)
                                       : (pr.ntrans > 0) ? IM_COL32(60, 205, 255, 245)
                                       : (pr.nref == 0) ? IM_COL32(30, 245, 150, 245)
                                       : (pr.nref == 1) ? IM_COL32(255, 185, 35, 245)
                                                        : IM_COL32(255, 100, 50, 245);
                            char plbl[64];
                            snprintf(plbl, sizeof(plbl), "#%d %s %.0fns %.0fdBm", idx, mtype, pr.delay_ns, g_probe.tx_dbm + pr.amp_db);
                            ImVec2 ts = ImGui::CalcTextSize(plbl);
                            ImVec2 r0(sp2.x - ts.x * 0.5f - S(5), sp2.y - ts.y * 0.5f - S(2.5f));
                            ImVec2 r1(sp2.x + ts.x * 0.5f + S(5), sp2.y + ts.y * 0.5f + S(2.5f));
                            dl->AddCircleFilled(sp2, S(3.0f), pcol);
                            dl->AddRectFilled(r0, r1, is_sel ? IM_COL32(38, 34, 8, 238) : IM_COL32(10, 15, 26, 215), S(4.0f));
                            dl->AddRect(r0, r1, pcol, S(4.0f), 0, is_sel ? 1.8f : 1.0f);
                            dl->AddText(ImVec2(r0.x + S(5), r0.y + S(2.5f)), pcol, plbl);
                        }
                    }
                }
                /* 右下角彩色多径图例 + 场强色阶 + 悬停物理原理提示 */
                {
                    struct LegItem { const char *txt; ImU32 col; };
                    static const LegItem items[6] = {
                        { "LOS直视", IM_COL32(30, 245, 150, 255) },
                        { "1次反射", IM_COL32(255, 185, 35, 255) },
                        { "2次反射", IM_COL32(255, 100, 50, 255) },
                        { "建筑透射", IM_COL32(60, 205, 255, 255) },
                        { "棱边绕射", IM_COL32(195, 110, 255, 255) },
                        { "墙面散射", IM_COL32(245, 90, 170, 255) }
                    };
                    float lh = ImGui::GetTextLineHeight();
                    float tot_w = S(12.0f);
                    for (int k = 0; k < 6; k++) tot_w += S(13.0f) + ImGui::CalcTextSize(items[k].txt).x + S(10.0f);
                    float box_h = g_view.show_heat ? (lh * 2.0f + S(14.0f)) : (lh + S(10.0f));
                    ImVec2 lb0(vpos.x + (float)vw - tot_w - S(10.0f), vpos.y + (float)vh - box_h - S(8.0f));
                    ImVec2 lb1(vpos.x + (float)vw - S(8.0f), vpos.y + (float)vh - S(6.0f));
                    dl->AddRectFilled(lb0, lb1, IM_COL32(8, 13, 24, 222), S(6.0f));
                    dl->AddRect(lb0, lb1, IM_COL32(55, 95, 145, 190), S(6.0f));
                    float cx = lb0.x + S(8.0f);
                    float cy = lb0.y + S(5.0f);
                    for (int k = 0; k < 6; k++) {
                        dl->AddCircleFilled(ImVec2(cx + S(4.0f), cy + lh * 0.5f), S(3.5f), items[k].col);
                        dl->AddText(ImVec2(cx + S(11.0f), cy), items[k].col, items[k].txt);
                        cx += S(13.0f) + ImGui::CalcTextSize(items[k].txt).x + S(10.0f);
                    }
                    if (g_view.show_heat) {
                        float y2 = cy + lh + S(4.0f);
                        dl->AddText(ImVec2(lb0.x + S(8.0f), y2), IM_COL32(185, 205, 230, 235), "场强热图: 弱(-120dBm)");
                        float gx0 = lb0.x + S(8.0f) + ImGui::CalcTextSize("场强热图: 弱(-120dBm)").x + S(6.0f);
                        float gw = S(96.0f);
                        ImU32 gc[4] = { IM_COL32(25, 45, 160, 255), IM_COL32(20, 190, 210, 255), IM_COL32(245, 210, 45, 255), IM_COL32(235, 55, 45, 255) };
                        for (int s = 0; s < 3; s++) {
                            dl->AddRectFilledMultiColor(
                                ImVec2(gx0 + gw * s / 3.0f, y2 + S(3.0f)),
                                ImVec2(gx0 + gw * (s + 1) / 3.0f, y2 + lh - S(2.0f)),
                                gc[s], gc[s + 1], gc[s + 1], gc[s]);
                        }
                        dl->AddText(ImVec2(gx0 + gw + S(6.0f), y2), IM_COL32(245, 165, 120, 240), "强(-55dBm) | 左键旋转/右键平移/点击探测RX");
                    }
                    if (ImGui::IsMouseHoveringRect(lb0, lb1)) {
                        ImGui::BeginTooltip();
                        ImGui::PushTextWrapPos(S(380.0f));
                        ImGui::TextColored(ImVec4(0.35f, 0.88f, 0.96f, 1.0f), "[3D 物理传播机制]");
                        ImGui::TextWrapped("LOS 遵循 Friis 自由空间路损；反射遵循 Fresnel 极化反射系数；透射遵循多层介质平板衰减；绕射按 ITU-R P.526 刃形绕射计算；散射按 Degli-Esposti 墙面漫散射模型合成多径。");
                        ImGui::PopTextWrapPos();
                        ImGui::EndTooltip();
                    }
                }

                char hud[192];
                snprintf(hud, sizeof(hud), "● TX:(%.0f,%.0f,%.0f)m   ● RX:(%.0f,%.0f,%.1f)m   |   %d栋 %d面   |   %d径 %.1fdBm",
                         g_cfg.tx.x, g_cfg.tx.y, g_cfg.tx.z,
                         rx_mk.x, rx_mk.y, rx_mk.z,
                         g_sc.nbld, g_sc.ntri, g_has_probe ? g_probe.n : 0,
                         (g_has_probe && isfinite(g_probe.total_dbm)) ? g_probe.total_dbm : -140.0);
                ImVec2 hsz = ImGui::CalcTextSize(hud);
                dl->AddRectFilled(ImVec2(vpos.x + S(8), vpos.y + S(8)), ImVec2(vpos.x + S(22) + hsz.x, vpos.y + S(16) + hsz.y), IM_COL32(8, 13, 24, 215), S(6.0f));
                dl->AddRect(ImVec2(vpos.x + S(8), vpos.y + S(8)), ImVec2(vpos.x + S(22) + hsz.x, vpos.y + S(16) + hsz.y), IM_COL32(45, 85, 130, 170), S(6.0f));
                dl->AddText(ImVec2(vpos.x + S(15), vpos.y + S(12)), IM_COL32(75, 225, 250, 255), hud);

                const char *hint = "左键旋转 · 右键平移 · 滚轮缩放 · Ctrl+左键放TX(橙) · Shift+左键放RX(青)";
                ImVec2 hnt = ImGui::CalcTextSize(hint);
                dl->AddRectFilled(ImVec2(vpos.x + S(8), vpos.y + (float)vh - S(16) - hnt.y), ImVec2(vpos.x + S(22) + hnt.x, vpos.y + (float)vh - S(6)), IM_COL32(8, 13, 24, 205), S(5.0f));
                dl->AddText(ImVec2(vpos.x + S(15), vpos.y + (float)vh - S(11) - hnt.y), IM_COL32(215, 232, 248, 255), hint);
            }
            ImGui::EndChild();

            /* 底部: 环节 1 (电磁多径/PL/SINR) & 环节 2 (宽带 CFR / 路径明细) */
            float rf_h = ImGui::GetContentRegionAvail().y;
            ImGui::Columns(2, "##RFStages", false);

            /* 环节 1 */
            ImGui::BeginChild("##Stage1Card", ImVec2(-1, rf_h), true, ImGuiWindowFlags_NoScrollbar);
            ImGui::TextColored(ImVec4(0.13f, 0.83f, 0.93f, 1.0f), "环节 1");
            ImGui::SameLine();
            const char *rf1m[] = { "多径 CIR (PDP)", "路径损耗 PL 对照", "多站 SINR CDF", "时域 OFDM I/Q 波形" };
            ImGui::SetNextItemWidth(std::max(S(88.0f), ImGui::GetContentRegionAvail().x - S(62.0f)));
            ImGui::Combo("##rf1", &g_rf_left_mode, rf1m, 4);
            ImGui::SameLine(); if (ImGui::SmallButton("精讲→##f1")) { g_active_workspace = 4; g_edu_sel_mod = 5; }
            draw_stage_tip("展示 3D 射线追踪捕获的各条多径时延-功率分布 (CIR) 与路径损耗曲线。", "建筑反射、透射与棱边绕射形成多条不同时延的传播路径，路径时延扩展直接决定相干带宽 Bc。");
            draw_formula_line(R"(\mathrm{PL} = 20\log_{10}\left(\frac{4\pi d}{\lambda}\right),\; B_c \approx \frac{1}{5\tau_{\mathrm{rms}}})");
            float ph1 = std::max(S(105.0f), ImGui::GetContentRegionAvail().y);
            if (g_rf_left_mode == 0) {
                if (ImPlot::BeginPlot("##CIR1", ImVec2(-1, ph1), ImPlotFlags_NoMenus | ImPlotFlags_NoTitle)) {
                    ImPlot::SetupAxes("时延(ns)", "dBm", ImPlotAxisFlags_AutoFit, 0);
                    ImPlot::SetupAxisLimits(ImAxis_Y1, -130, -35, ImPlotCond_Once);
                    if (g_cir_n > 0) {
                        ImPlotSpec sp; sp.LineColor = ImVec4(0.13f, 0.83f, 0.93f, 0.95f); sp.LineWeight = 2.0f; sp.Marker = ImPlotMarker_Circle; sp.MarkerSize = 3.5f; sp.MarkerFillColor = sp.LineColor;
                        ImPlot::PlotStems("PDP", g_cir_tau, g_cir_pdb, g_cir_n, -130.0, sp);
                        if (g_sel_path_idx >= 0 && g_sel_path_idx < g_cir_n) {
                            ImPlotSpec sh; sh.LineColor = ImVec4(1.0f, 0.85f, 0.15f, 1.0f); sh.LineWeight = 3.5f; sh.Marker = ImPlotMarker_Diamond; sh.MarkerSize = 6.0f; sh.MarkerFillColor = sh.LineColor;
                            ImPlot::PlotStems("选中径", &g_cir_tau[g_sel_path_idx], &g_cir_pdb[g_sel_path_idx], 1, -130.0, sh);
                        }
                        if (ImPlot::IsPlotHovered() && ImGui::IsMouseClicked(0)) {
                            double mx = ImPlot::GetPlotMousePos().x;
                            int best = 0; double bd = 1e9;
                            for (int i = 0; i < g_cir_n; i++) {
                                double d = fabs((double)g_cir_tau[i] - mx);
                                if (d < bd) { bd = d; best = i; }
                            }
                            g_sel_path_idx = best;
                        }
                    }
                    ImPlot::EndPlot();
                    if (g_sel_path_idx >= 0 && g_has_probe && g_sel_path_idx < g_probe.n) {
                        const PathRec &pr = g_probe.p[g_sel_path_idx];
                        ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.25f, 1.0f),
                                           "选中径#%d: τ=%.1fns | %.1fdB | 反%d/透%d/绕%d/散%d | AoA=%.0f°",
                                           g_sel_path_idx, pr.delay_ns, pr.amp_db, pr.nref, pr.ntrans, pr.ndiff, pr.nscat, pr.aoa_az * 57.2958f);
                    }
                }
            } else if (g_rf_left_mode == 1) {
                const char *s38[] = { "UMa", "UMi-SC", "RMa", "InH-Mixed", "InH-Open" };
                ImGui::SetNextItemWidth(S(110.0f)); ImGui::Combo("TR 38.901 场景##pl38", &g_pl38_scen, s38, 5);
                ph1 = std::max(S(90.0f), ImGui::GetContentRegionAvail().y);
                if (ImPlot::BeginPlot("##PL1", ImVec2(-1, ph1), ImPlotFlags_NoMenus | ImPlotFlags_NoTitle)) {
                    ImPlot::SetupAxes("距离(m)", "PL(dB)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    if (g_sim) {
                        const Rx3 *rx = rt3_rx(g_sim);
                        if (rx && rx->n > 0) {
                            std::vector<float> dx, py;
                            int step = std::max(1, rx->n / 400);
                            for (int i = 0; i < rx->n; i += step)
                                if (isfinite(rx->pl[i]) && rx->dist[i] > 1.0f) { dx.push_back(rx->dist[i]); py.push_back(rx->pl[i]); }
                            if (!dx.empty()) {
                                ImPlotSpec spl; spl.Marker = ImPlotMarker_Circle; spl.MarkerSize = 2.2f; spl.MarkerFillColor = ImVec4(0.13f, 0.83f, 0.93f, 0.7f);
                                ImPlot::PlotScatter("实测", dx.data(), py.data(), (int)dx.size(), spl);
                            }
                        }
                        float mx[48], my[48];
                        ModelCtx mc = { g_cfg.freq_ghz, g_cfg.tx.z, g_cfg.rx_h, g_sc.mode };
                        for (int i = 0; i < 48; i++) { mx[i] = 5.0f + g_sc.size * 1.15f * i / 47.0f; my[i] = model_eval((ModelId)g_model, &mc, mx[i], g_model_los ? 1 : 0); }
                        static const char *const mname[MODEL_COUNT] = { "COST231-Hata", "3GPP UMa", "3GPP UMi", "ITU-R P.1411", "自由空间" };
                        ImPlotSpec sm; sm.LineColor = ImVec4(0.06f, 0.80f, 0.56f, 1.0f); sm.LineWeight = 2.0f;
                        ImPlot::PlotLine(g_model >= 0 && g_model < MODEL_COUNT ? mname[g_model] : "model", mx, my, 48, sm);
                        /* TR 38.901 Table 7.4.1-1: LOS / NLOS 与按 LOS 概率加权的期望 */
                        C38Link l38; c38_link_default((C38Scenario)g_pl38_scen, g_cfg.freq_ghz, &l38);
                        l38.h_bs = g_cfg.tx.z > 1.0f ? g_cfg.tx.z : l38.h_bs; l38.h_ut = g_cfg.rx_h > 0.5f ? g_cfg.rx_h : l38.h_ut;
                        float yl[48], yn[48], ye[48];
                        for (int i = 0; i < 48; i++) {
                            yl[i] = (float)c38_pathloss_db((C38Scenario)g_pl38_scen, &l38, mx[i], 1);
                            yn[i] = (float)c38_pathloss_db((C38Scenario)g_pl38_scen, &l38, mx[i], 0);
                            double pl = c38_los_prob((C38Scenario)g_pl38_scen, mx[i], l38.h_ut);
                            ye[i] = (float)(-10.0 * log10(pl * pow(10.0, -yl[i] / 10.0) + (1.0 - pl) * pow(10.0, -yn[i] / 10.0)));
                        }
                        char lb[3][64];
                        snprintf(lb[0], 64, "38.901 %s LOS", c38_scenario_name((C38Scenario)g_pl38_scen));
                        snprintf(lb[1], 64, "38.901 %s NLOS", c38_scenario_name((C38Scenario)g_pl38_scen));
                        snprintf(lb[2], 64, "38.901 %s E[PL] (P_LOS 加权)", c38_scenario_name((C38Scenario)g_pl38_scen));
                        ImPlotSpec s1; s1.LineColor = ImVec4(0.95f, 0.75f, 0.25f, 1.0f); s1.LineWeight = 1.5f;
                        ImPlot::PlotLine(lb[0], mx, yl, 48, s1);
                        ImPlotSpec s2; s2.LineColor = ImVec4(0.95f, 0.40f, 0.35f, 1.0f); s2.LineWeight = 1.5f;
                        ImPlot::PlotLine(lb[1], mx, yn, 48, s2);
                        ImPlotSpec s3; s3.LineColor = ImVec4(0.75f, 0.55f, 0.95f, 1.0f); s3.LineWeight = 2.0f;
                        ImPlot::PlotLine(lb[2], mx, ye, 48, s3);
                    }
                    ImPlot::EndPlot();
                }
            } else if (g_rf_left_mode == 2) {
                if (ImPlot::BeginPlot("##SINR1", ImVec2(-1, ph1), ImPlotFlags_NoMenus | ImPlotFlags_NoTitle)) {
                    ImPlot::SetupAxes("SINR(dB)", "CDF%", ImPlotAxisFlags_AutoFit, 0);
                    ImPlot::SetupAxisLimits(ImAxis_Y1, 0, 100, ImPlotCond_Always);
                    if (!g_sinr_sorted.empty()) {
                        ImPlotSpec sc; sc.LineColor = ImVec4(0.13f, 0.83f, 0.93f, 1.0f); sc.LineWeight = 2.2f;
                        ImPlot::PlotLine("SINR CDF", g_sinr_sorted.data(), g_sinr_cdf.data(), (int)g_sinr_sorted.size(), sc);
                    }
                    ImPlot::EndPlot();
                }
            } else {
                if (ImPlot::BeginPlot("##TD1", ImVec2(-1, ph1), ImPlotFlags_NoMenus | ImPlotFlags_NoTitle)) {
                    ImPlot::SetupAxes("样点 n", "幅度", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    if (g_nr_ok) {
                        ImPlotSpec si; si.LineColor = ImVec4(0.13f, 0.83f, 0.93f, 0.95f); si.LineWeight = 1.6f;
                        ImPlot::PlotLine("I(n)", g_nr.td_i, 128, 1.0, 0.0, si);
                        ImPlotSpec sq; sq.LineColor = ImVec4(0.96f, 0.62f, 0.04f, 0.80f); sq.LineWeight = 1.4f;
                        ImPlot::PlotLine("Q(n)", g_nr.td_q, 128, 1.0, 0.0, sq);
                    }
                    ImPlot::EndPlot();
                }
            }
            ImGui::EndChild();
            ImGui::NextColumn();

            /* 环节 2 */
            ImGui::BeginChild("##Stage2Card", ImVec2(-1, rf_h), true, ImGuiWindowFlags_NoScrollbar);
            ImGui::TextColored(ImVec4(0.13f, 0.83f, 0.93f, 1.0f), "环节 2");
            ImGui::SameLine();
            const char *rf2m[] = { "宽带 CFR 幅相", "CP 自相关定时峰", "接收功率谱 PSD", "实时多径明细表" };
            ImGui::SetNextItemWidth(std::max(S(88.0f), ImGui::GetContentRegionAvail().x - S(62.0f)));
            ImGui::Combo("##rf2", &g_rf_right_mode, rf2m, 4);
            ImGui::SameLine(); if (ImGui::SmallButton("精讲→##f2")) { g_active_workspace = 4; g_edu_sel_mod = 6; }
            draw_stage_tip("展示多径叠加后的频域响应 |H(f)|、CP 定时相关峰以及 256 点接收频谱。", "不同时延多径在频域产生相长/相消干涉形成选择性衰落，CP 自相关峰锁定 OFDM 符号边界。");
            draw_formula_line(R"(H(f_k) = \sum_l \alpha_l \, e^{j\phi_l - j2\pi f_k(\tau_l - \tau_0)})");
            float ph2 = std::max(S(105.0f), ImGui::GetContentRegionAvail().y);
            if (g_rf_right_mode == 0) {
                if (ImPlot::BeginPlot("##CFR2", ImVec2(-1, ph2), ImPlotFlags_NoMenus | ImPlotFlags_NoTitle)) {
                    ImPlot::SetupAxes("频偏(MHz)", "dB / rad", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    ImPlotSpec sc1; sc1.LineColor = ImVec4(0.13f, 0.83f, 0.93f, 1.0f); sc1.LineWeight = 2.0f;
                    ImPlot::PlotLine("|H(f)|", g_cfr_x, g_cfr_mag, 64, sc1);
                    ImPlotSpec sc2; sc2.LineColor = ImVec4(0.96f, 0.62f, 0.04f, 0.8f); sc2.LineWeight = 1.4f;
                    ImPlot::PlotLine("∠H(f)", g_cfr_x, g_cfr_phase, 64, sc2);
                    ImPlot::EndPlot();
                }
            } else if (g_rf_right_mode == 1) {
                if (ImPlot::BeginPlot("##CP2", ImVec2(-1, ph2), ImPlotFlags_NoMenus | ImPlotFlags_NoTitle)) {
                    ImPlot::SetupAxes("定时偏移 d", "CP相关", ImPlotAxisFlags_AutoFit, 0);
                    ImPlot::SetupAxisLimits(ImAxis_Y1, 0, 1.1, ImPlotCond_Always);
                    if (g_nr_ok) {
                        ImPlotSpec scp; scp.LineColor = ImVec4(0.06f, 0.80f, 0.56f, 1.0f); scp.LineWeight = 2.0f;
                        ImPlot::PlotLine("CP-Corr", g_nr.cp_corr, 64, 1.0, 0.0, scp);
                    }
                    ImPlot::EndPlot();
                }
            } else if (g_rf_right_mode == 2) {
                if (ImPlot::BeginPlot("##PSD2", ImVec2(-1, ph2), ImPlotFlags_NoMenus | ImPlotFlags_NoTitle)) {
                    ImPlot::SetupAxes("子载波", "PSD(dB)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    if (g_nr_ok && g_nr.n_sc_vis > 0) {
                        ImPlotSpec sps; sps.LineColor = ImVec4(0.66f, 0.33f, 0.97f, 0.95f); sps.LineWeight = 1.8f;
                        ImPlot::PlotLine("Rx PSD", g_sc_x, g_nr.rx_psd_db, g_nr.n_sc_vis, sps);
                    }
                    ImPlot::EndPlot();
                }
            } else {
                if (ImGui::BeginTable("##Ptbl2", 5, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY, ImVec2(-1, ph2))) {
                    ImGui::TableSetupColumn("类型"); ImGui::TableSetupColumn("Δτ"); ImGui::TableSetupColumn("增益"); ImGui::TableSetupColumn("相位"); ImGui::TableSetupColumn("AoA");
                    ImGui::TableHeadersRow();
                    int ns = std::min(g_has_probe ? g_probe.n : 0, 32);
                    for (int i = 0; i < ns; i++) {
                        const PathRec &pr = g_probe.p[i];
                        const char *tp = pr.ndiff > 0 ? "绕射" : pr.nscat > 0 ? "散射" : pr.ntrans > 0 ? "穿透" : pr.nref >= 2 ? "2阶反" : pr.nref == 1 ? "1阶反" : "LOS";
                        ImGui::TableNextRow();
                        ImGui::TableSetColumnIndex(0);
                        char rlbl[32]; snprintf(rlbl, sizeof(rlbl), "#%d %s##p%d", i, tp, i);
                        bool sel = (g_sel_path_idx == i);
                        if (ImGui::Selectable(rlbl, sel, ImGuiSelectableFlags_SpanAllColumns)) {
                            g_sel_path_idx = sel ? -1 : i;
                        }
                        ImGui::TableSetColumnIndex(1); ImGui::Text("+%.0fns", pr.delay_ns - g_probe.tau0_ns);
                        ImGui::TableSetColumnIndex(2); ImGui::Text("%.1fdB", pr.amp_db);
                        ImGui::TableSetColumnIndex(3); ImGui::Text("%.1f", pr.phase_rad);
                        ImGui::TableSetColumnIndex(4); ImGui::Text("%.0f°", pr.aoa_az * 57.2958f);
                    }
                    ImGui::EndTable();
                }
            }
            ImGui::EndChild();
            ImGui::Columns(1);
        }
        ImGui::EndChild();

        ImGui::SameLine();

        /* ===== 右栏: 接收端实时基带频谱 + 6 大算法环节可视化矩阵 (2列 × 3行) ===== */
        ImGui::BeginChild("##BasebandMatrix", ImVec2(-1, avail_h), false);
        {
            float spec_h = S(74.0f);
            draw_rx_spectrum_widget(spec_h);
            float rem_h = ImGui::GetContentRegionAvail().y;
            float card_h = std::max(S(125.0f), (rem_h - S(10.0f)) / 3.0f);
            ImGui::Columns(2, "##BBGrid", false);

            /* --- 环节 3: ALL RAWCE & 信道估计 --- */
            ImGui::BeginChild("##Stg3", ImVec2(-1, card_h), true, ImGuiWindowFlags_NoScrollbar);
            ImGui::TextColored(ImVec4(0.13f, 0.83f, 0.93f, 1.0f), "环节 3 · RAWCE/CE");
            ImGui::SameLine();
            const char *ce_it[] = { "Ideal", "LS", "DFT-RAWCE", "LMMSE" };
            ImGui::SetNextItemWidth(clampf(ImGui::GetContentRegionAvail().x * 0.42f, S(78.0f), S(145.0f)));
            if (ImGui::Combo("##ce3", &g_nrcfg.ce_mode, ce_it, 4)) start_nr();
            ImGui::SameLine();
            ImGui::TextDisabled("%.1fdB", g_nr_ok ? g_nr.ce_mse_db : 0.0);
            ImGui::SameLine(); if (ImGui::SmallButton("精讲→##f3")) { g_active_workspace = 4; g_edu_sel_mod = 7; }
            draw_stage_tip("对比信道估计输出 |H_est(k)| 与真值 |H_true(k)|，衡量导频解扩与插值精度。", "LS 直接透传导频噪声；DFT 去噪与 2D LMMSE 利用多径有限时延和频域相关性大幅压低 CE NMSE。");
            draw_formula_line(R"(H_{\mathrm{raw}} = y\cdot r^*,\; \mathbf{H}_{\mathrm{DFT}} = \FFT(\mathbf{W}\cdot\IFFT(\mathbf{H}_{\mathrm{LS}})))");
            ImGui::SameLine(); if (ImGui::SmallButton(g_stg3_view ? "频域|H|" : "时域CIR")) g_stg3_view = !g_stg3_view;
            if (g_stg3_view == 0) {
                if (ImPlot::BeginPlot("##P3", ImVec2(-1, std::max(S(105.0f), ImGui::GetContentRegionAvail().y)), ImPlotFlags_NoMenus | ImPlotFlags_NoTitle)) {
                    ImPlot::SetupAxes("SC", "|H|", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    if (g_nr_ok && g_nr.n_sc_vis > 0) {
                        ImPlotSpec s1; s1.LineColor = ImVec4(0.06f, 0.78f, 0.52f, 0.95f); s1.LineWeight = 1.8f;
                        ImPlot::PlotLine("真值", g_sc_x, g_nr.h_true_mag, g_nr.n_sc_vis, s1);
                        float probe_x = (float)g_nrcfg.probe_sc;
                        ImPlot::PlotInfLines("选中SC", &probe_x, 1);
                        if (g_has_ghost) {
                            ImPlotSpec sg; sg.LineColor = ImVec4(0.75f, 0.75f, 0.75f, 0.45f); sg.LineWeight = 1.2f;
                            ImPlot::PlotLine("上帧虚影", g_sc_x, g_ghost_h_mag, g_nr.n_sc_vis, sg);
                        }
                        ImPlotSpec s2; s2.LineColor = ImVec4(0.13f, 0.83f, 0.93f, 0.95f); s2.LineWeight = 2.0f;
                        ImPlot::PlotLine("估计", g_sc_x, g_nr.h_est_mag, g_nr.n_sc_vis, s2);
                        if (ImPlot::IsPlotHovered() && ImGui::IsMouseClicked(0)) {
                            int k = (int)round(ImPlot::GetPlotMousePos().x);
                            int max_sc = std::max(1, g_nrcfg.n_prb * 12) - 1;
                            g_nrcfg.probe_sc = std::max(0, std::min(max_sc, k));
                            g_show_sc_probe = true;
                            start_nr();
                        }
                    }
                    ImPlot::EndPlot();
                }
            } else {
                if (ImPlot::BeginPlot("##P3CIR", ImVec2(-1, std::max(S(105.0f), ImGui::GetContentRegionAvail().y)), ImPlotFlags_NoMenus | ImPlotFlags_NoTitle)) {
                    ImPlot::SetupAxes("IFFT抽头", "dB", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    if (g_nr_ok) {
                        ImPlotSpec scir; scir.LineColor = ImVec4(0.96f, 0.62f, 0.04f, 0.95f); scir.LineWeight = 1.8f; scir.Marker = ImPlotMarker_Circle; scir.MarkerSize = 3.0f; scir.MarkerFillColor = scir.LineColor;
                        ImPlot::PlotStems("DFT-CIR", g_nr.ce_cir_db, 32, -60.0, 1.0, 0.0, scir);
                    }
                    ImPlot::EndPlot();
                }
            }
            ImGui::EndChild();
            ImGui::NextColumn();

            /* --- 环节 4: Fused NE 色噪声估计与 R_nn 白化 --- */
            ImGui::BeginChild("##Stg4", ImVec2(-1, card_h), true, ImGuiWindowFlags_NoScrollbar);
            ImGui::TextColored(ImVec4(0.96f, 0.62f, 0.04f, 1.0f), "环节 4 · Fused NE");
            ImGui::SameLine();
            const char *ne_it[] = { "Fused IRC", "传统 MRC" };
            ImGui::SetNextItemWidth(clampf(ImGui::GetContentRegionAvail().x * 0.42f, S(78.0f), S(145.0f)));
            if (ImGui::Combo("##ne4", &g_nrcfg.mrc_en, ne_it, 2)) start_nr();
            ImGui::SameLine();
            ImGui::TextDisabled("ρ=%.2f", g_nr_ok ? g_nr.ne_rho_off : 0.0f);
            ImGui::SameLine(); if (ImGui::SmallButton("精讲→##f4")) { g_active_workspace = 4; g_edu_sel_mod = 8; }
            draw_stage_tip("展示各 RB 的噪声功率谱与空间噪声协方差 R_nn 估计状态（白噪 vs 色噪）。", "同频邻区定向干扰在多天线间强相关，Fused NE 识别受干扰 RB 并通过 Cholesky 分解实现空间白化。");
            draw_formula_line(R"(\mathbf{R}_{nn} = \mathbb{E}[\mathbf{n}\mathbf{n}^H],\; \mathbf{L}\mathbf{L}^H = \mathbf{R}_{nn},\; \mathbf{H}_w = \mathbf{L}^{-1}\mathbf{H})");
            ImGui::SameLine(); if (ImGui::SmallButton(g_stg4_view ? "RB噪声" : "资源栅格")) g_stg4_view = !g_stg4_view;
            if (g_stg4_view == 1) {
                ImVec2 gp0 = ImGui::GetCursorScreenPos();
                ImVec2 gav = ImGui::GetContentRegionAvail();
                ImDrawList *gdl = ImGui::GetWindowDrawList();
                int nrb = std::max(4, std::min(24, g_nr_ok ? g_nr.n_rb_vis : 8));
                float gw = std::max(4.0f, (gav.x - 13.0f) / 14.0f);
                float gh = std::max(4.0f, (gav.y - 16.0f) / (float)nrb);
                for (int s = 0; s < 14; s++) {
                    for (int r = 0; r < nrb; r++) {
                        float v = g_nr_ok ? g_nr.grid_pwr[s * 24 + r] : 3.0f;
                        ImU32 col = (v > 3.5f) ? IM_COL32(244, 63, 94, 210) :
                                    (v > 2.5f) ? IM_COL32(34, 211, 238, 125) :
                                    (v > 1.5f) ? IM_COL32(245, 158, 11, 220) : IM_COL32(168, 85, 247, 200);
                        float x0 = gp0.x + s * (gw + 1.0f), y0 = gp0.y + r * (gh + 1.0f);
                        gdl->AddRectFilled(ImVec2(x0, y0), ImVec2(x0 + gw, y0 + gh), col, 1.5f);
                    }
                }
                ImGui::SetCursorPosY(ImGui::GetWindowHeight() - 20.0f);
                ImGui::TextDisabled(g_nrcfg.rat_mode == 1 ? "RB级概览(精确RE见②10关): 紫:PDCCH(TBCC) 橙:CRS 青:Turbo数据 红:色噪" : "RB级概览(精确RE见②10关): 紫:PDCCH(Polar) 橙:DM-RS 青:LDPC数据 红:色噪");
            } else if (ImPlot::BeginPlot("##P4", ImVec2(-1, std::max(S(105.0f), ImGui::GetContentRegionAvail().y)), ImPlotFlags_NoMenus | ImPlotFlags_NoTitle)) {
                ImPlot::SetupAxes("RB", "噪声(dB)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                if (g_nr_ok && g_nr.n_rb_vis > 0) {
                    std::vector<float> cx, cy, ix, iy;
                    for (int r = 0; r < g_nr.n_rb_vis; r++) {
                        if (g_nr.ne_rb_interf[r]) { ix.push_back((float)r); iy.push_back(g_nr.ne_rb_var[r]); }
                        else                      { cx.push_back((float)r); cy.push_back(g_nr.ne_rb_var[r]); }
                    }
                    if (!cx.empty()) {
                        ImPlotSpec sc; sc.FillColor = ImVec4(0.13f, 0.83f, 0.93f, 0.75f); sc.LineColor = sc.FillColor;
                        ImPlot::PlotBars("洁净RB", cx.data(), cy.data(), (int)cx.size(), 0.65, sc);
                    }
                    if (!ix.empty()) {
                        ImPlotSpec si; si.FillColor = ImVec4(0.96f, 0.25f, 0.37f, 0.85f); si.LineColor = si.FillColor;
                        ImPlot::PlotBars("干扰RB", ix.data(), iy.data(), (int)ix.size(), 0.65, si);
                    }
                }
                ImPlot::EndPlot();
            }
            ImGui::EndChild();
            ImGui::NextColumn();

            /* --- 环节 5: CTP / PDS-MIMO 均衡与实测星座 --- */
            ImGui::BeginChild("##Stg5", ImVec2(-1, card_h), true, ImGuiWindowFlags_NoScrollbar);
            ImGui::TextColored(ImVec4(0.06f, 0.80f, 0.56f, 1.0f), "环节 5 · MIMO均衡");
            ImGui::SameLine();
            const char *mm_it[] = { "ZF", "MMSE", "PDS-RML" };
            ImGui::SetNextItemWidth(clampf(ImGui::GetContentRegionAvail().x * 0.42f, S(78.0f), S(145.0f)));
            if (ImGui::Combo("##mm5", &g_nrcfg.eq_mode, mm_it, 3)) start_nr();
            ImGui::SameLine();
            ImGui::TextDisabled("EVM%.0f%%", g_nr_ok ? g_nr.evm_pct : 0.0);
            ImGui::SameLine(); if (ImGui::SmallButton("精讲→##f5")) { g_active_workspace = 4; g_edu_sel_mod = 8; }
            draw_stage_tip("展示 MIMO 均衡前/后的星座散点图及各子载波后均衡 SINR 分布。", "IRC-MMSE/RML 在白化域分离多流并抑制同频干扰，使原本混叠旋转的接收星座重新聚拢到标准 QAM 格点。");
            draw_formula_line(R"(\mathbf{W} = \left(\mathbf{H}^H \mathbf{R}_{nn}^{-1} \mathbf{H} + \mathbf{I}\right)^{-1} \mathbf{H}^H \mathbf{R}_{nn}^{-1})");
            ImGui::SameLine();
            const char *s5b[3] = { "后均衡", "前均衡", "SC信噪" };
            if (ImGui::SmallButton(s5b[g_stg5_view])) g_stg5_view = (g_stg5_view + 1) % 3;
            if (g_stg5_view == 1) {
                if (ImPlot::BeginPlot("##P5PRE", ImVec2(-1, std::max(S(105.0f), ImGui::GetContentRegionAvail().y)), ImPlotFlags_Equal | ImPlotFlags_NoMenus | ImPlotFlags_NoTitle)) {
                    ImPlot::SetupAxes("I(前)", "Q(前)");
                    ImPlot::SetupAxisLimits(ImAxis_X1, -2.5, 2.5, ImPlotCond_Once);
                    ImPlot::SetupAxisLimits(ImAxis_Y1, -2.5, 2.5, ImPlotCond_Once);
                    if (g_nr_ok) {
                        ImPlotSpec sp_pre; sp_pre.Marker = ImPlotMarker_Circle; sp_pre.MarkerSize = 2.8f; sp_pre.MarkerFillColor = ImVec4(0.96f, 0.62f, 0.04f, 0.85f); sp_pre.MarkerLineColor = sp_pre.MarkerFillColor;
                        ImPlot::PlotScatter("均衡前", g_nr.pre_eq_i, g_nr.pre_eq_q, 128, sp_pre);
                    }
                    ImPlot::EndPlot();
                }
            } else if (g_stg5_view == 2) {
                if (ImPlot::BeginPlot("##P5SINR", ImVec2(-1, std::max(S(105.0f), ImGui::GetContentRegionAvail().y)), ImPlotFlags_NoMenus | ImPlotFlags_NoTitle)) {
                    ImPlot::SetupAxes("SC", "SINR(dB)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    if (g_nr_ok && g_nr.n_sc_vis > 0) {
                        ImPlotSpec ssn; ssn.LineColor = ImVec4(0.06f, 0.80f, 0.56f, 1.0f); ssn.LineWeight = 2.0f;
                        ImPlot::PlotLine("SC SINR", g_sc_x, g_nr.sc_sinr_db, g_nr.n_sc_vis, ssn);
                    }
                    ImPlot::EndPlot();
                }
            } else if (ImPlot::BeginPlot("##P5", ImVec2(-1, std::max(S(105.0f), ImGui::GetContentRegionAvail().y)), ImPlotFlags_Equal | ImPlotFlags_NoMenus | ImPlotFlags_NoTitle)) {
                ImPlot::SetupAxes("I", "Q");
                ImPlot::SetupAxisLimits(ImAxis_X1, -1.6, 1.6, ImPlotCond_Once);
                ImPlot::SetupAxisLimits(ImAxis_Y1, -1.6, 1.6, ImPlotCond_Once);
                if (g_nr_ok && g_nr.n_const > 0) {
                    std::vector<float> ok_i, ok_q, er_i, er_q;
                    for (int k = 0; k < g_nr.n_const; k++) {
                        if (g_nr.const_err[k]) { er_i.push_back(g_nr.const_i[k]); er_q.push_back(g_nr.const_q[k]); }
                        else                   { ok_i.push_back(g_nr.const_i[k]); ok_q.push_back(g_nr.const_q[k]); }
                    }
                    if (!ok_i.empty()) {
                        ImPlotSpec sp_ok; sp_ok.Marker = ImPlotMarker_Circle; sp_ok.MarkerSize = 2.8f; sp_ok.MarkerFillColor = ImVec4(0.06f, 0.80f, 0.56f, 0.90f); sp_ok.MarkerLineColor = sp_ok.MarkerFillColor;
                        ImPlot::PlotScatter("正确", ok_i.data(), ok_q.data(), (int)ok_i.size(), sp_ok);
                    }
                    if (!er_i.empty()) {
                        ImPlotSpec sp_er; sp_er.Marker = ImPlotMarker_Circle; sp_er.MarkerSize = 3.2f; sp_er.MarkerFillColor = ImVec4(0.96f, 0.25f, 0.37f, 0.95f); sp_er.MarkerLineColor = sp_er.MarkerFillColor;
                        ImPlot::PlotScatter("误码", er_i.data(), er_q.data(), (int)er_i.size(), sp_er);
                    }
                    if (g_show_const_grid) {
                        float zero = 0.0f;
                        ImPlot::PlotInfLines("##gx0", &zero, 1);
                        ImPlotSpec hspec; hspec.Flags = ImPlotInfLinesFlags_Horizontal; ImPlot::PlotInfLines("##gy0", &zero, 1, hspec);
                        if (g_nr.qm >= 4) {
                            float b16[2] = { -0.6324555f, 0.6324555f };
                            ImPlot::PlotInfLines("##gx16", b16, 2);
                            ImPlot::PlotInfLines("##gy16", b16, 2, hspec);
                        }
                        if (g_nrcfg.eq_mode == MIMO_ALG_RML) {
                            float rx[37], ry[37];
                            for (int i = 0; i <= 36; i++) { float a = (float)i * 6.2831853f / 36.0f; rx[i] = 0.707f + 0.35f * cosf(a); ry[i] = 0.707f + 0.35f * sinf(a); }
                            ImPlot::PlotLine("RML半径", rx, ry, 37);
                        }
                    }
                }
                ImPlot::EndPlot();
            }
            ImGui::EndChild();
            ImGui::NextColumn();

            /* --- 环节 6: 软解调与定点 LLR 量化分布 --- */
            ImGui::BeginChild("##Stg6", ImVec2(-1, card_h), true, ImGuiWindowFlags_NoScrollbar);
            ImGui::TextColored(ImVec4(0.22f, 0.74f, 0.97f, 1.0f), "环节 6 · 定点LLR");
            ImGui::SameLine();
            const char *q_it[] = { "Float", "Q8", "Q6", "Q4" };
            int qi = (g_nrcfg.ldpc_q_bits == 0) ? 0 : (g_nrcfg.ldpc_q_bits == 8 ? 1 : (g_nrcfg.ldpc_q_bits == 6 ? 2 : 3));
            ImGui::SetNextItemWidth(clampf(ImGui::GetContentRegionAvail().x * 0.42f, S(78.0f), S(145.0f)));
            if (ImGui::Combo("##q6", &qi, q_it, 4)) { int qm[4] = { 0, 8, 6, 4 }; g_nrcfg.ldpc_q_bits = qm[qi]; start_nr(); }
            ImGui::SameLine();
            ImGui::TextDisabled("截%.0f%%", g_nr_ok ? g_nr.llr_clip_pct : 0.0f);
            ImGui::SameLine(); if (ImGui::SmallButton("精讲→##f6")) { g_active_workspace = 4; g_edu_sel_mod = 0; }
            draw_stage_tip("展示解扰后送入译码器的定点软信息 LLR 分布直方图与截断率。", "Gray-QAM 折叠软解调将星座欧氏距离映射为对数似然比，双峰越分离说明译码置信度越高。");
            draw_formula_line(R"(\mathrm{LLR}_Q = \clip\left(\round(\mathrm{LLR}\cdot 2^f),\; \pm(2^{B-1}-1)\right))");
            if (ImPlot::BeginPlot("##P6", ImVec2(-1, std::max(S(105.0f), ImGui::GetContentRegionAvail().y)), ImPlotFlags_NoMenus | ImPlotFlags_NoTitle)) {
                ImPlot::SetupAxes("LLR", "计数", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                if (g_nr_ok) {
                    float ly[24]; for (int i = 0; i < 24; i++) ly[i] = (float)g_nr.llr_hist_y[i];
                    ImPlotSpec sb; sb.FillColor = (g_nrcfg.ldpc_q_bits == 4) ? ImVec4(0.96f, 0.25f, 0.37f, 0.80f) : ImVec4(0.13f, 0.83f, 0.93f, 0.78f); sb.LineColor = sb.FillColor;
                    ImPlot::PlotBars("LLR", g_nr.llr_hist_x, ly, 24, 1.15, sb);
                }
                ImPlot::EndPlot();
            }
            ImGui::EndChild();
            ImGui::NextColumn();

            /* --- 环节 7: HARQ-IR 合并与 LDPC 迭代收敛 --- */
            ImGui::BeginChild("##Stg7", ImVec2(-1, card_h), true, ImGuiWindowFlags_NoScrollbar);
            ImGui::TextColored(ImVec4(0.06f, 0.80f, 0.56f, 1.0f), g_nrcfg.rat_mode == 1 ? "环节 7 · Turbo/TBCC/HARQ" : "环节 7 · LDPC/Polar/HARQ");
            ImGui::SameLine();
            const char *hq_it[] = { "无", "CC", "IR" };
            ImGui::SetNextItemWidth(clampf(ImGui::GetContentRegionAvail().x * 0.42f, S(78.0f), S(145.0f)));
            if (ImGui::Combo("##hq7", &g_nrcfg.harq_mode, hq_it, 3)) {
                g_nrcfg.max_retx = (g_nrcfg.harq_mode == NR_HARQ_NONE) ? 1 : 4;
                start_nr();
            }
            ImGui::SameLine();
            ImGui::TextDisabled("BG%d %d次", g_nr_ok ? g_nr.bg : 2, g_nr_ok ? g_nr.tx_used : 1);
            ImGui::SameLine(); if (ImGui::SmallButton(g_ldpc_play ? "停##lp" : "步进##lp")) { g_ldpc_play = !g_ldpc_play; g_ldpc_step = 1; }
            ImGui::SameLine(); if (ImGui::SmallButton("精讲→##f7")) { g_active_workspace = 1; g_quest_idx = 8; }
            if (g_ldpc_play && g_nr.conv_n > 0) {
                g_ldpc_timer += ImGui::GetIO().DeltaTime;
                if (g_ldpc_timer > 0.28f) { g_ldpc_timer = 0.0f; g_ldpc_step = (g_ldpc_step % g_nr.conv_n) + 1; }
            }
            draw_formula_line(R"(\mathrm{LLR} \leftarrow \mathrm{LLR} + \mathrm{LLR}_{\mathrm{rx}},\; m_{c\to v} = \sgn\cdot\max(0, \min|q|-\beta))");
            if (ImPlot::BeginPlot("##P7", ImVec2(-1, std::max(S(105.0f), ImGui::GetContentRegionAvail().y)), ImPlotFlags_NoMenus | ImPlotFlags_NoTitle)) {
                ImPlot::SetupAxes("迭代", "伴随式", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                if (g_nr_ok && g_nr.conv_n > 0) {
                    int show_n = g_ldpc_play ? std::min(g_nr.conv_n, std::max(1, g_ldpc_step)) : g_nr.conv_n;
                    float ix[32], iy[32];
                    for (int i = 0; i < show_n; i++) { ix[i] = (float)(i + 1); iy[i] = (float)g_nr.conv_wts[i]; }
                    ImVec4 col = g_nr.crc_ok ? ImVec4(0.06f, 0.80f, 0.56f, 1.0f) : ImVec4(0.96f, 0.25f, 0.37f, 1.0f);
                    ImPlotSpec scv; scv.LineColor = col; scv.LineWeight = 2.0f; scv.Marker = ImPlotMarker_Circle; scv.MarkerSize = 3.5f; scv.MarkerFillColor = col;
                    ImPlot::PlotLine(g_nr.crc_ok ? "CRC通" : "CRC败", ix, iy, show_n, scv);
                }
                ImPlot::EndPlot();
            }
            ImGui::EndChild();
            ImGui::NextColumn();

            /* --- 环节 8: PDCCH 盲检与 Non-ovlp CCE 去重可视化 --- */
            ImGui::BeginChild("##Stg8", ImVec2(-1, card_h), true, ImGuiWindowFlags_NoScrollbar);
            ImGui::TextColored(ImVec4(0.66f, 0.33f, 0.97f, 1.0f), "环节 8 · PDCCH盲检");
            ImGui::SameLine();
            ImGui::SetNextItemWidth(clampf(ImGui::GetContentRegionAvail().x * 0.42f, S(78.0f), S(145.0f)));
            if (ImGui::DragInt("##rnti8", &g_pdcch_rnti, 1, 1, 4095, "RNTI:%d")) compute_pdcch_live();
            ImGui::SameLine(); if (ImGui::SmallButton("精讲→##f8")) { g_active_workspace = 1; g_quest_idx = 9; }
            draw_formula_line(R"(Y_p = (39827\,Y_{p-1}) \bmod 65537,\; \mathrm{CR}_{\mathrm{eq}} = \frac{K}{2^{\log_2 \mathrm{AL}}})");
            ImGui::Text("Yp=%d | 省%dCCE | ET:%s | CRC24C:%s | IBC=%d", g_pdcch_yp, g_pdcch_saved, g_nr.pdcch_et_triggered ? "早停" : "全译", g_nr.pdcch_crc_ok ? "OK" : "FAIL", g_nr.pdcch_fa_ibc);
            ImGui::TextDisabled("CORESET 48-CCE (青:占用  绿:Non-ovlp复用命中)");

            /* 绘制 48-CCE 物理资源占用矩阵 (12列 × 4行) */
            ImVec2 p0 = ImGui::GetCursorScreenPos();
            ImVec2 av = ImGui::GetContentRegionAvail();
            ImDrawList *dl = ImGui::GetWindowDrawList();
            float cw = std::max(12.0f, (av.x - 11.0f * 3.0f) / 12.0f);
            float ch = std::max(14.0f, (av.y - 3.0f * 3.0f - 4.0f) / 4.0f);
            for (int i = 0; i < 48; i++) {
                int col = i % 12, row = i / 12;
                float x0 = p0.x + col * (cw + 3.0f), y0 = p0.y + row * (ch + 3.0f);
                int hits = g_pdcch_cce_hits[i];
                ImU32 fill = hits > 1 ? IM_COL32(16, 185, 129, 175) :
                             hits == 1 ? IM_COL32(34, 211, 238, 130) : IM_COL32(28, 38, 56, 200);
                ImU32 bord = hits > 1 ? IM_COL32(52, 211, 153, 255) :
                             hits == 1 ? IM_COL32(56, 224, 248, 220) : IM_COL32(52, 66, 92, 180);
                dl->AddRectFilled(ImVec2(x0, y0), ImVec2(x0 + cw, y0 + ch), fill, 3.0f);
                dl->AddRect(ImVec2(x0, y0), ImVec2(x0 + cw, y0 + ch), bord, 3.0f);
                char lbl[8];
                snprintf(lbl, sizeof(lbl), hits > 1 ? "%d*" : "%d", i);
                dl->AddText(ImVec2(x0 + 3, y0 + 2), IM_COL32(238, 244, 252, 235), lbl);
            }
            ImGui::EndChild();

            ImGui::Columns(1);
        }
        ImGui::EndChild();

    }

    /* 记录多帧轨迹演进数据 (当帧号 g_nr_gen 更新时追加到 64 帧滚动缓冲) */
    if (g_nr_ok && g_nr_gen != g_traj_last_gen) {
        g_traj_last_gen = g_nr_gen;
        if (g_traj_n < 64) {
            int k = g_traj_n++;
            g_traj_x[k] = (float)k;
            g_traj_sinr[k] = (float)g_nr.post_sinr_db;
            g_traj_tput[k] = (float)g_nr.throughput_mbps;
            g_traj_cqi[k]  = (float)g_nr.csi_cqi;
            g_traj_pmi[k]  = (float)g_nr.csi_pmi;
            g_traj_harq[k] = (float)g_nr.tx_used;
        } else {
            memmove(g_traj_sinr, g_traj_sinr + 1, 63 * sizeof(float));
            memmove(g_traj_tput, g_traj_tput + 1, 63 * sizeof(float));
            memmove(g_traj_cqi,  g_traj_cqi  + 1, 63 * sizeof(float));
            memmove(g_traj_pmi,  g_traj_pmi  + 1, 63 * sizeof(float));
            memmove(g_traj_harq, g_traj_harq + 1, 63 * sizeof(float));
            g_traj_sinr[63] = (float)g_nr.post_sinr_db;
            g_traj_tput[63] = (float)g_nr.throughput_mbps;
            g_traj_cqi[63]  = (float)g_nr.csi_cqi;
            g_traj_pmi[63]  = (float)g_nr.csi_pmi;
            g_traj_harq[63] = (float)g_nr.tx_used;
        }
    }

    /* 专用 A/B 快照并排差值对比卡 (含 4 组一键对照实验) */
    if (g_show_ab_card && g_baseA.valid) {
        ImGui::SetNextWindowSize(ImVec2(S(500.0f), S(300.0f)), ImGuiCond_FirstUseEver);
        if (ImGui::Begin("A/B 基准快照并排对比卡##ABDiff", &g_show_ab_card)) {
            NrHwPpa ppa_b; nr_estimate_hw_ppa(&g_nrcfg, &g_nr, &ppa_b);
            ImGui::TextDisabled("一键基准切换 (先锁当前为A并切换B):");
            if (ImGui::SmallButton("MRC→IRC")) { capture_baseline_a(); g_nrcfg.interf_inr_db = 12.0; g_nrcfg.mrc_en = 0; start_nr(); }
            ImGui::SameLine();
            if (ImGui::SmallButton("LS→LMMSE")) { capture_baseline_a(); g_nrcfg.ce_mode = NR_CE_LMMSE; start_nr(); }
            ImGui::SameLine();
            if (ImGui::SmallButton("2×2→4×4")) { capture_baseline_a(); g_nrcfg.n_rx = 4; g_nrcfg.n_layers = 4; start_nr(); }
            ImGui::SameLine();
            if (ImGui::SmallButton("强4流→Auto-RI")) { capture_baseline_a(); g_nrcfg.n_rx = 4; g_nrcfg.n_layers = 4; g_nrcfg.auto_ri_en = 1; g_nrcfg.pmi_precoding_en = 1; start_nr(); }
            if (ImGui::BeginTable("##ABTable", 4, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
                ImGui::TableSetupColumn("核心指标");
                ImGui::TableSetupColumn(g_baseA.label[0] ? g_baseA.label : "快照 A");
                ImGui::TableSetupColumn("当前配置 B");
                ImGui::TableSetupColumn("差值 Δ (B - A)");
                ImGui::TableHeadersRow();
                auto row_f = [](const char *name, double a, double b, const char *fmt, bool higher_better) {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0); ImGui::Text("%s", name);
                    ImGui::TableSetColumnIndex(1); ImGui::Text(fmt, a);
                    ImGui::TableSetColumnIndex(2); ImGui::Text(fmt, b);
                    double d = b - a;
                    bool good = higher_better ? (d >= 0.0) : (d <= 0.0);
                    ImGui::TableSetColumnIndex(3);
                    ImGui::TextColored(good ? ImVec4(0.30f, 0.94f, 0.65f, 1.0f) : ImVec4(0.98f, 0.45f, 0.45f, 1.0f), "%+.2f", d);
                };
                row_f("后均衡 SINR (dB)", g_baseA.sinr, g_nr.post_sinr_db, "%.2f", true);
                row_f("EVM (%)",          g_baseA.evm,  g_nr.evm_pct,      "%.2f", false);
                row_f("CE NMSE (dB)",     g_baseA.nmse, g_nr.ce_mse_db,    "%.2f", false);
                row_f("BLER",             g_baseA.bler, g_nr.bler,         "%.3f", false);
                row_f("有效吞吐 (Mbps)",  g_baseA.tput, g_nr.throughput_mbps, "%.2f", true);
                row_f("芯片算力 (GOPS)",  g_baseA.gops, ppa_b.gops_total,  "%.2f", false);
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0); ImGui::Text("闭环 CSI (RI/PMI/CQI)");
                ImGui::TableSetColumnIndex(1); ImGui::Text("RI=%d PMI=%d CQI=%d", g_baseA.ri, g_baseA.pmi, g_baseA.cqi);
                ImGui::TableSetColumnIndex(2); ImGui::Text("RI=%d PMI=%d CQI=%d", g_nr.csi_ri, g_nr.csi_pmi, g_nr.csi_cqi);
                ImGui::TableSetColumnIndex(3); ImGui::Text("ΔCQI %+d", g_nr.csi_cqi - g_baseA.cqi);
                ImGui::EndTable();
            }
        }
        ImGui::End();
    }

    /* 多帧轨迹动态演进监控窗 (开启「▶ 漫游UE轨迹」时自动弹出) */
    if (g_ue_anim_play && g_traj_n >= 2) {
        ImGui::SetNextWindowSize(ImVec2(S(520.0f), S(270.0f)), ImGuiCond_FirstUseEver);
        if (ImGui::Begin("多帧沿轨迹动态演进 (多普勒 / PMI / CQI / 吞吐)##TrajEvo", &g_ue_anim_play)) {
            ImGui::TextColored(ImVec4(0.32f, 0.94f, 0.72f, 1.0f),
                "UE=(%.1f, %.1f)m | 多普勒=%.0fHz | RI=%d PMI=%d CQI=%d | HARQ=%d次 | 吞吐=%.2f Mbps",
                g_rb.x, g_rb.y, g_nr.doppler_hz, g_nr.csi_ri, g_nr.csi_pmi, g_nr.csi_cqi, g_nr.tx_used, g_nr.throughput_mbps);
            if (ImPlot::BeginPlot("##TrajPlot", ImVec2(-1, -1))) {
                ImPlot::SetupAxes("帧序号", "SINR (dB) / 吞吐 (Mbps) / CQI", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                ImPlot::PlotLine("SINR (dB)",  g_traj_x, g_traj_sinr, g_traj_n);
                ImPlot::PlotLine("吞吐 (Mbps)", g_traj_x, g_traj_tput, g_traj_n);
                ImPlot::PlotLine("CQI (0..15)", g_traj_x, g_traj_cqi,  g_traj_n);
                ImPlot::PlotLine("PMI 码字",    g_traj_x, g_traj_pmi,  g_traj_n);
                ImPlot::EndPlot();
            }
                    draw_chart_note(
                        "沿 3D 街道轨迹实时追踪 UE 移动过程中的有效 SINR 与吞吐量演进。",
                        "UE 穿过建筑遮挡 (LOS -> NLOS) 时接收功率骤降、多普勒频移增大，触发 CQI/MCS 自适应降阶与 HARQ 重传。");
        }
        ImGui::End();
    }

    ImGui::End();
    draw_anim_timeline_window();   /* P10 动画时间轴 (课程模块里运行动画后打开) */
}

/* ==================== 工作线程完成消息 (Win32 消息循环与 GLFW 主循环共用) ==================== */
static LRESULT on_app_message(UINT msg, WPARAM wp) {
    switch (msg) {
        case WM_APP_DONE:
            g_busy = 0;
            if (g_work) {
                if (g_sim) rt3_destroy(g_sim);
                g_sim = g_work; g_work = nullptr;
                const Rt3Stats *st = rt3_stats(g_sim);
                if (st) snprintf(g_status, sizeof(g_status), "3D 追踪 %.1fms · 覆盖 %.0f%%", st->elapsed_ms, st->coverage * 100.0f);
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
                    g_rf_left_mode = 2;
                    snprintf(g_status, sizeof(g_status), "多站 SINR 完成 (%zu 点)", N);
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
                g_nr_gen++;
                for (int i = 0; i < 128; i++) g_sc_x[i] = (float)i;
                if (g_live_sim) push_live_sample(g_nr);
            }
            free(j);
            return 0;
        }
    }
    return 0;
}

/* ==================== 平台无关的启动 / 每帧 / 退出 (Win32 与 GLFW 入口共用) ==================== */
static const char *const k_ui_font_paths[] = {
    "C:\\Windows\\Fonts\\msyh.ttc", "C:\\Windows\\Fonts\\msyh.ttf", "C:\\Windows\\Fonts\\simhei.ttf",
    /* macOS */
    "/System/Library/Fonts/PingFang.ttc", "/System/Library/Fonts/STHeiti Medium.ttc", "/System/Library/Fonts/Hiragino Sans GB.ttc",
    /* Linux (Noto CJK / 文泉驿 / Droid) */
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", "/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/google-noto-cjk/NotoSansCJK-Regular.ttc", "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
    "/usr/share/fonts/wqy-microhei/wqy-microhei.ttc", "/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf",
};
static const char *const k_math_roman_paths[] = {
    "C:\\Windows\\Fonts\\cambria.ttc", "C:\\Windows\\Fonts\\times.ttf", "C:\\Windows\\Fonts\\georgia.ttf",
    "/System/Library/Fonts/Supplemental/Times New Roman.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSerif.ttf",
    "/usr/share/fonts/dejavu/DejaVuSerif.ttf", "/usr/share/fonts/truetype/liberation/LiberationSerif-Regular.ttf",
};
static const char *const k_math_italic_paths[] = {
    "C:\\Windows\\Fonts\\cambriai.ttf", "C:\\Windows\\Fonts\\timesi.ttf", "C:\\Windows\\Fonts\\georgiai.ttf",
    "/System/Library/Fonts/Supplemental/Times New Roman Italic.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSerif-Italic.ttf",
    "/usr/share/fonts/dejavu/DejaVuSerif-Italic.ttf", "/usr/share/fonts/truetype/liberation/LiberationSerif-Italic.ttf",
};

static void studio_init_imgui_fonts() {
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();
    ImGuiIO &io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    io.IniFilename = nullptr;

    bool font_loaded = false;
    static ImVector<ImWchar> full_ranges;
    ImFontGlyphRangesBuilder builder;
    builder.AddRanges(io.Fonts->GetGlyphRangesChineseFull());
    static const ImWchar math_ranges[] = {
        0x00A0, 0x00FF, /* Latin-1 (± × ÷ ° ² ³) */
        0x0370, 0x03FF, /* Greek (α β γ δ ε θ λ μ π ρ σ τ φ ω Σ Δ Ω) */
        0x2010, 0x205F, /* General Punctuation (′ — …) */
        0x2070, 0x209F, /* Superscripts & Subscripts */
        0x2100, 0x214F, /* Letterlike Symbols (ℂ ℝ ℤ) */
        0x2190, 0x22FF, /* Arrows & Mathematical Operators (→ ← ⇒ ∑ ∏ √ ∞ ∠ ≈ ≠ ≤ ≥ ∈ ⊕) */
        0x2460, 0x2473, /* Circled numbers (①..⑤) */
        0x25A0, 0x25CF, /* Geometric Markers (● ■ ▶) */
        0x2713, 0x2717, /* Check/Cross (√ ×) */
        0
    };
    builder.AddRanges(math_ranges);
    builder.BuildRanges(&full_ranges);
    for (const char *fp : k_ui_font_paths) {
        if (GetFileAttributesA(fp) != INVALID_FILE_ATTRIBUTES) {
            io.Fonts->AddFontFromFileTTF(fp, 24.0f, nullptr, full_ranges.Data);
            font_loaded = true;
            break;
        }
    }
    if (!font_loaded) io.Fonts->AddFontDefault();
    static ImVector<ImWchar> math_only_ranges;
    ImFontGlyphRangesBuilder mb;
    mb.AddRanges(io.Fonts->GetGlyphRangesDefault());
    mb.AddRanges(math_ranges);
    mb.BuildRanges(&math_only_ranges);
    ImFontConfig mcfg;
    mcfg.OversampleH = 4;
    mcfg.OversampleV = 3;
    mcfg.PixelSnapH  = true;
    mcfg.RasterizerMultiply = 1.22f;
    ImFontConfig mcfg_sm = mcfg;
    mcfg_sm.RasterizerMultiply = 1.28f;
    for (const char *mfp : k_math_roman_paths) {
        if (GetFileAttributesA(mfp) != INVALID_FILE_ATTRIBUTES) {
            g_math_font    = io.Fonts->AddFontFromFileTTF(mfp, 20.0f, &mcfg, math_only_ranges.Data);
            g_math_font_sm = io.Fonts->AddFontFromFileTTF(mfp, 14.0f, &mcfg_sm, math_only_ranges.Data);
            break;
        }
    }
    for (const char *mfp : k_math_italic_paths) {
        if (GetFileAttributesA(mfp) != INVALID_FILE_ATTRIBUTES) {
            g_math_italic_font    = io.Fonts->AddFontFromFileTTF(mfp, 20.0f, &mcfg, math_only_ranges.Data);
            g_math_italic_font_sm = io.Fonts->AddFontFromFileTTF(mfp, 14.0f, &mcfg_sm, math_only_ranges.Data);
            break;
        }
    }
    if (!g_math_italic_font) g_math_italic_font = g_math_font;
    if (!g_math_italic_font_sm) g_math_italic_font_sm = g_math_font_sm ? g_math_font_sm : g_math_italic_font;

}

static void studio_init_state() {
    apply_studio_theme(true);

    scene_init(&g_sc, 200.0f);
    g_sc.mode = SC_CITY; g_sc.seed = 42; g_sc.density = 0.55f;

    memset(&g_cfg, 0, sizeof(g_cfg));
    g_cfg.freq_ghz = 3.5f; g_cfg.tx_dbm = 23.0f; g_cfg.nrays = 6000;
    g_cfg.max_ref = 2; g_cfg.max_trans = 1; g_cfg.coherent = 1;
    g_cfg.capture = 1.0f; g_cfg.thresh_db = -140.0f; g_cfg.rx_h = 1.5f;
    g_cfg.diffraction = 1; g_cfg.max_diff = 1; g_cfg.prop_mask = RT3_PROP_ALL;

    g_view.show_rays = 1; g_view.show_heat = 1; g_view.show_grid = 1;
    g_view.show_edges = 1; g_view.shadows = 1; g_view.sun_az = 0.85f;
    g_view.sun_el = 0.72f; g_view.ray_stride = 6; g_view.exposure = 1.18f;

    nr_default_cfg(&g_nrcfg);
    g_nrcfg.n_rx = 2; g_nrcfg.n_layers = 2; g_nrcfg.snr_db = 14.0; g_nrcfg.snr_from_rt3 = 1;
    g_nrcfg.ce_mode = NR_CE_DFT; g_nrcfg.ne_mode = NR_NE_NR_BB;
    g_nrcfg.harq_mode = NR_HARQ_IR; g_nrcfg.max_retx = 4; g_nrcfg.ldpc_q_bits = 6;

}

static void studio_frame_body() {
    ImGui::NewFrame();

    draw_studio_ui();

    ImGui::Render();
    glViewport(0, 0, g_w, g_h);
    glClearColor(0.039f, 0.051f, 0.082f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    anim_gui_capture(g_w, g_h);    /* P10 录制: 读回动画时间轴窗口写 PNG */
}

static void studio_shutdown_common(void (*platform_shutdown)()) {
    g_cancel = 1; g_ib = 1;
    if (g_sim_th)  { WaitForSingleObject(g_sim_th, 3000); CloseHandle(g_sim_th); }
    if (g_sinr_th) { WaitForSingleObject(g_sinr_th, 3000); CloseHandle(g_sinr_th); }
    if (g_nr_th)   { WaitForSingleObject(g_nr_th, 3000); CloseHandle(g_nr_th); }
    if (g_sim)  rt3_destroy(g_sim);
    if (g_work) rt3_destroy(g_work);
    interf_free(&g_int);
    if (g_fbo_tex) glDeleteTextures(1, &g_fbo_tex);
    if (g_fbo_rbo) glDeleteTextures(1, &g_fbo_rbo);
    if (g_fbo)     glDeleteFramebuffers(1, &g_fbo);
    ImGui_ImplOpenGL3_Shutdown();
    platform_shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
    render_free();
    scene_free(&g_sc);
}

#ifdef _WIN32
/* ==================== Win32 消息与 OpenGL 3.3 入口 ==================== */
static LRESULT CALLBACK wndproc(HWND hw, UINT msg, WPARAM wp, LPARAM lp) {
    if (ImGui_ImplWin32_WndProcHandler(hw, msg, wp, lp)) return true;
    switch (msg) {
        case WM_SIZE:
            if (wp != SIZE_MINIMIZED) { g_w = LOWORD(lp); g_h = HIWORD(lp); }
            return 0;
        case WM_APP_DONE:
        case WM_APP_SINR:
        case WM_APP_NR:
            return on_app_message(msg, wp);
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
        int attr43[] = { 0x2091, 4, 0x2092, 3, 0x9126, 1, 0 };
        g_rc = wglCreateContextAttribsARB(g_dc, nullptr, attr43);
        if (!g_rc) {
            int attr33[] = { 0x2091, 3, 0x2092, 3, 0x9126, 1, 0 };
            g_rc = wglCreateContextAttribsARB(g_dc, nullptr, attr33);
        }
    }
    if (!g_rc) g_rc = wglCreateContext(g_dc);
    if (!g_rc || !wglMakeCurrent(g_dc, g_rc)) return -1;
    if (gl_load() != 0) return -1;
    gpu_compute_init();
    return 0;
}

int WINAPI wWinMain(HINSTANCE hi, HINSTANCE, PWSTR, int show) {
    typedef BOOL (WINAPI *PFN_DPI)(HANDLE);
    HMODULE u32 = GetModuleHandleW(L"user32.dll");
    if (u32) {
        PFN_DPI fn = (PFN_DPI)GetProcAddress(u32, "SetProcessDpiAwarenessContext");
        if (fn) fn((HANDLE)-4);
    }

    WNDCLASSW wc = {};
    wc.lpfnWndProc = wndproc; wc.hInstance = hi;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.lpszClassName = L"EM3D_IMGUI_UNIFIED";
    RegisterClassW(&wc);

    g_hw = CreateWindowW(L"EM3D_IMGUI_UNIFIED", L"EM3D × NR-PHY — 三维电磁射线追踪与 5G 融合基带全链路一体机",
                         WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT, g_w, g_h,
                         nullptr, nullptr, hi, nullptr);
    if (!g_hw) return 1;

    if (init_gl(g_hw) != 0) {
        MessageBoxW(g_hw, L"OpenGL 3.3 初始化失败，请检查显卡驱动。", L"EM3D Studio", MB_ICONERROR);
        return 1;
    }
    if (render_init() != 0) return 1;

    studio_init_imgui_fonts();
    ImGui_ImplWin32_InitForOpenGL(g_hw);
    ImGui_ImplOpenGL3_Init("#version 330");
    studio_init_state();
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

        update_ui_scale();
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplWin32_NewFrame();
        studio_frame_body();
        SwapBuffers(g_dc);
        Sleep(1);
    }

    studio_shutdown_common(ImGui_ImplWin32_Shutdown);
    wglMakeCurrent(nullptr, nullptr);
    wglDeleteContext(g_rc);
    ReleaseDC(g_hw, g_dc);
    return 0;
}
#else  /* !_WIN32 */
#include "main_glfw.inc"
#endif
