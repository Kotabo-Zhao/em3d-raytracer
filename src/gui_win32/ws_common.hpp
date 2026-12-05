/* ws_common.hpp — 共享可视化工具、扫频后台线程、图表原理解说卡与 P10/P11 步进动画引擎 */
#ifndef EM3D_WS_COMMON_HPP
#define EM3D_WS_COMMON_HPP

#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdarg>
#include <string>
#include <vector>
#include <algorithm>
#include "em3d/nr_phy.h"
#include "em3d/nr_grid.h"
#include "em3d/nr_rx.h"
#include "em3d/nr_rf.h"
#include "em3d/fxp.h"
#include "em3d/nr_sls.h"
#include "em3d/edu.h"
#include "em3d/algo.h"
#include "em3d/anim.h"
#include "em3d/npy.h"
#include "em3d/trace.h"

/* 跨工作区前向声明 */
static void draw_rx_spectrum_widget(float h_px = 0.0f);
static void draw_quest_body_embedded(int q);
static void draw_sc_probe_workspace();
static int  g_active_workspace = 0; /* 0=场景与信道, 1=射频与链路, 2=系统级网规, 3=数字IC/RTL, 4=课程与实验 */
static int  g_edu_sel_mod     = 0;  /* ⑤ 课程与交互实验 当前选中模块索引 (0..13 对应 M01..M14) */
static int  g_rf_link_tab_req = -1; /* 跨工作区跳转请求: 0=RF DFE, 1=同步网格, 2=接收机自适应, 3=SNR扫频 */
static int  g_ic_rtl_tab_req  = -1; /* 跨工作区跳转请求: 0=单子载波审计, 1=定点与损失, 2=PPA与验证向量 */


/* 教学全局状态 */
static int           g_sel_path_idx    = -1;     /* #1: 3D射线 <-> CIR抽头双向高亮 */
static bool          g_ue_anim_play    = false;  /* #2: UE轨迹动画回放 */
static float         g_ue_anim_t       = 0.0f;
static float         g_ue_anim_accum   = 0.0f;
static bool          g_has_ghost       = false;  /* #4: 传播机制 A/B 虚影对比 */
static float         g_ghost_h_mag[128]= {0};
static bool          g_show_const_grid = true;   /* #8: 星座判决网格+Gray标签+RML半径 */
static bool          g_show_teach_lab  = false;  /* 综合教学实验抽屉 (#5/#7/#9/#10/#11/#12/#13/#15/#16/#17) */
static bool          g_has_snap_a      = false;  /* #18: 快照 A/B 锁定对比 */
static NrResult      g_snap_a          = {};
static bool          g_has_fx_diff     = false;  /* #12: 浮点 vs 定点并行差分 */
static bool          g_fx_auto_sync    = true;   /* 随主仿真变化自动同步浮点vs定点差分 */
static uint32_t      g_fx_sync_gen     = 0;
static uint32_t      g_sweep_sync_gen  = 0;
static NrResult      g_fx_ref_float    = {};
static NrResult      g_fx_ref_fixed    = {};
static bool          g_ldpc_play       = false;  /* #14: LDPC 逐次迭代单步播放 */
static int           g_ldpc_step       = 1;
static float         g_ldpc_timer      = 0.0f;
static bool          g_quiz_mask       = false;  /* #23: 手算核对遮罩 */
static bool          g_quiz_reveal_l   = false;
static bool          g_quiz_reveal_s   = false;
static char          g_term_search[64] = "";     /* #24: 全局术语/公式检索 */
static char          g_export_msg[128] = "";     /* #21: 计算书导出反馈 */
static NrFxpSweepResult g_fxp_sweep = {};
static int           g_fxp_adc_b = 6, g_fxp_llr_b = 5;
static char          g_rtl_msg[160] = "";
static int           g_preset_idx      = 0;      /* #19: 6大经典教学场景预设 */

/* #17: 异步 SNR 扫频状态 */
static NrSweepResult g_sweep           = {};
static volatile int  g_sweep_busy      = 0;
static HANDLE        g_sweep_th        = nullptr;

struct SweepJob {
    NrCfg    cfg;
    PathList pl;
};

static DWORD WINAPI sweep_worker(LPVOID p) {
    SweepJob *j = (SweepJob *)p;
    NrSweepResult tmp;
    nr_sweep_snr(&j->cfg, j->pl.n > 0 ? &j->pl : nullptr, &tmp);
    g_sweep = tmp;
    g_sweep_sync_gen = g_nr_gen;
    g_sweep_busy = 0;
    free(j);
    return 0;
}

static void start_sweep_async() {
    if (g_sweep_busy) return;
    SweepJob *j = (SweepJob *)calloc(1, sizeof(SweepJob));
    if (!j) return;
    j->cfg = g_nrcfg;
    if (g_has_probe && g_probe.n > 0) j->pl = g_probe;
    g_sweep_busy = 1;
    if (g_sweep_th) { CloseHandle(g_sweep_th); g_sweep_th = nullptr; }
    g_sweep_th = CreateThread(nullptr, 0, sweep_worker, j, 0, nullptr);
    if (!g_sweep_th) { g_sweep_busy = 0; free(j); }
}

static void help_tip(const char *desc);


static void draw_colored_wrapped(ImVec4 col, const char *fmt, ...) {
    char buf[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    ImGui::PushStyleColor(ImGuiCol_Text, col);
    ImGui::TextWrapped("%s", buf);
    ImGui::PopStyleColor();
}

static void draw_chart_note(const char *meaning, const char *cause) {
    ImVec4 bg   = g_dark_theme ? ImVec4(0.07f, 0.11f, 0.18f, 0.92f) : ImVec4(0.93f, 0.96f, 0.99f, 0.98f);
    ImVec4 c_m  = g_dark_theme ? ImVec4(0.35f, 0.88f, 0.96f, 1.0f)  : ImVec4(0.04f, 0.44f, 0.64f, 1.0f);
    ImVec4 c_c  = g_dark_theme ? ImVec4(0.96f, 0.76f, 0.32f, 1.0f)  : ImVec4(0.72f, 0.42f, 0.04f, 1.0f);
    ImGui::PushStyleColor(ImGuiCol_ChildBg, bg);
    ImGui::BeginChild(ImGui::GetID(meaning), ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    if (ImGui::BeginTable("##cnote_tbl", 2, ImGuiTableFlags_SizingFixedFit)) {
        ImGui::TableSetupColumn("tag", ImGuiTableColumnFlags_WidthFixed, S(46.0f));
        ImGui::TableSetupColumn("txt", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0); ImGui::TextColored(c_m, "[图意]");
        ImGui::TableSetColumnIndex(1); ImGui::TextWrapped("%s", meaning);
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0); ImGui::TextColored(c_c, "[成因]");
        ImGui::TableSetColumnIndex(1); ImGui::TextWrapped("%s", cause);
        ImGui::EndTable();
    }
    ImGui::EndChild();
    ImGui::PopStyleColor();
}


static void help_tip(const char *desc) {
    if (ImGui::IsItemHovered()) {
        ImGui::BeginTooltip();
        ImGui::PushTextWrapPos(340.0f);
        ImGui::TextUnformatted(desc);
        ImGui::PopTextWrapPos();
        ImGui::EndTooltip();
    }
}

/* #4: 保存传播机制切换前的 |H(f)| 虚影 */
static void capture_ghost_h() {
    int n = std::min(128, g_nr.n_sc_vis);
    if (n > 0) {
        memcpy(g_ghost_h_mag, g_nr.h_true_mag, (size_t)n * sizeof(float));
        g_has_ghost = true;
    }
}

/* #12: 浮点 vs 定点同信道并行差分 */
static void run_float_vs_fixed_diff() {
    NrCfg cf = g_nrcfg;
    cf.rawce_fixed = 0; cf.llr_s8_3 = 0; cf.ldpc_q_bits = 0;
    nr_run_avg(&cf, (g_has_probe && g_probe.n > 0) ? &g_probe : nullptr, 2, &g_fx_ref_float);
    NrCfg cq = g_nrcfg;
    cq.rawce_fixed = 1; cq.llr_s8_3 = 1; cq.ldpc_q_bits = 6; cq.ldpc_q_frac = 2;
    nr_run_avg(&cq, (g_has_probe && g_probe.n > 0) ? &g_probe : nullptr, 2, &g_fx_ref_fixed);
    g_has_fx_diff = true;
    g_fx_sync_gen = g_nr_gen;
}

/* #19: 6 大经典教学场景预设 */
static void apply_teaching_preset(int idx) {
    g_preset_idx = idx;
    capture_ghost_h();
    if (idx == 1) { /* 强场 LOS 256QAM */
        g_nrcfg.snr_db = 24.0; g_nrcfg.mcs_table = 1; g_nrcfg.mcs = 24;
        g_nrcfg.n_rx = 2; g_nrcfg.n_layers = 2; g_nrcfg.interf_inr_db = -100.0;
        g_nrcfg.ue_speed_kmh = 5.0; g_nrcfg.cfo_hz = 20.0; g_nrcfg.cfo_comp_en = 1;
        g_nrcfg.remove_tau0 = 1; g_nrcfg.mrc_en = 0; g_nrcfg.adc_bits = 12; g_nrcfg.ldpc_q_bits = 0;
    } else if (idx == 2) { /* 城市 NLOS 多径深衰落 */
        g_nrcfg.snr_db = 12.0; g_nrcfg.mcs_table = 0; g_nrcfg.mcs = 10;
        g_nrcfg.n_rx = 2; g_nrcfg.n_layers = 2; g_nrcfg.interf_inr_db = -100.0;
        g_nrcfg.ce_mode = NR_CE_LMMSE; g_nrcfg.eq_mode = MIMO_ALG_RML;
        g_nrcfg.ue_speed_kmh = 30.0; g_nrcfg.remove_tau0 = 1; g_nrcfg.mrc_en = 0;
    } else if (idx == 3) { /* 局部 4-RB 强同频色噪干扰 */
        g_nrcfg.snr_db = 16.0; g_nrcfg.mcs_table = 0; g_nrcfg.mcs = 12;
        g_nrcfg.n_rx = 2; g_nrcfg.n_layers = 2; g_nrcfg.ne_mode = NR_NE_NR_BB;
        g_nrcfg.interf_inr_db = 12.0; g_nrcfg.interf_rb_start = 4; g_nrcfg.interf_rb_count = 4;
        g_nrcfg.mrc_en = 0; g_nrcfg.probe_sc = 53;
    } else if (idx == 4) { /* 高铁 300km/h 大多普勒 */
        g_nrcfg.snr_db = 16.0; g_nrcfg.mcs_table = 0; g_nrcfg.mcs = 12;
        g_nrcfg.ue_speed_kmh = 300.0; g_nrcfg.cfo_hz = 450.0; g_nrcfg.cfo_comp_en = 1;
        g_nrcfg.interf_inr_db = -100.0; g_nrcfg.remove_tau0 = 1;
    } else if (idx == 5) { /* 小区边缘低 SNR HARQ-IR 救活 */
        g_nrcfg.snr_db = 3.5; g_nrcfg.mcs_table = 0; g_nrcfg.mcs = 6;
        g_nrcfg.n_rx = 2; g_nrcfg.n_layers = 1; g_nrcfg.harq_mode = NR_HARQ_IR; g_nrcfg.max_retx = 4;
        g_nrcfg.interf_inr_db = -100.0; g_nrcfg.remove_tau0 = 1;
    } else if (idx == 6) { /* Q4 定点极限压力 */
        g_nrcfg.snr_db = 14.0; g_nrcfg.mcs_table = 0; g_nrcfg.mcs = 14;
        g_nrcfg.rawce_fixed = 1; g_nrcfg.llr_s8_3 = 1; g_nrcfg.adc_bits = 6;
        g_nrcfg.ldpc_q_bits = 4; g_nrcfg.ldpc_q_frac = 1;
    }
    start_nr();
}

/* #5: AoA 到达角极坐标玫瑰图 + SVD 奇异值 */
static void draw_aoa_rose(float size) {
    ImVec2 p = ImGui::GetCursorScreenPos();
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 c(p.x + size * 0.5f, p.y + size * 0.5f);
    float rad = size * 0.44f;
    dl->AddCircleFilled(c, rad, IM_COL32(16, 22, 32, 230), 32);
    dl->AddCircle(c, rad, IM_COL32(70, 110, 145, 180), 32, 1.0f);
    dl->AddCircle(c, rad * 0.5f, IM_COL32(55, 80, 105, 120), 24, 1.0f);
    dl->AddLine(ImVec2(c.x - rad, c.y), ImVec2(c.x + rad, c.y), IM_COL32(55, 80, 105, 110));
    dl->AddLine(ImVec2(c.x, c.y - rad), ImVec2(c.x, c.y + rad), IM_COL32(55, 80, 105, 110));
    if (g_has_probe && g_probe.n > 0) {
        double pmax = -200.0;
        for (int i = 0; i < g_probe.n; i++) if (g_probe.p[i].amp_db > pmax) pmax = g_probe.p[i].amp_db;
        for (int i = 0; i < g_probe.n; i++) {
            float rel = (float)std::max(0.12, 1.0 + (g_probe.p[i].amp_db - pmax) / 35.0);
            float ang = g_probe.p[i].aoa_az;
            ImVec2 tip(c.x + rad * rel * cosf(ang), c.y - rad * rel * sinf(ang));
            bool sel = (i == g_sel_path_idx);
            ImU32 col = sel ? IM_COL32(255, 220, 60, 255)
                            : ((g_probe.p[i].nref == 0 && g_probe.p[i].ndiff == 0) ? IM_COL32(80, 240, 150, 230)
                                                                                   : IM_COL32(80, 190, 255, 200));
            dl->AddLine(c, tip, col, sel ? 3.0f : 1.6f);
            dl->AddCircleFilled(tip, sel ? 4.0f : 2.3f, col);
        }
    }
    ImGui::Dummy(ImVec2(size, size));
}

/* #7: Cholesky 白化几何可视化 (R_nn 误差椭圆 -> L^-1 单位圆) */
static void draw_cholesky_ellipse(float r00, float r01_re, float r01_im, float r11) {
    ImVec2 p = ImGui::GetCursorScreenPos();
    ImDrawList *dl = ImGui::GetWindowDrawList();
    float w = 310.0f, h = 118.0f;
    dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h), IM_COL32(14, 19, 28, 235), 4.0f);
    dl->AddRect(p, ImVec2(p.x + w, p.y + h), IM_COL32(60, 95, 130, 180), 4.0f);

    /* 左圆心: 原始色噪声椭圆 (由 2x2 实对称投影特征值绘制) */
    ImVec2 c1(p.x + 76.0f, p.y + 62.0f);
    float tr = r00 + r11;
    float off = hypotf(r01_re, r01_im);
    float det = std::max(1e-8f, r00 * r11 - off * off);
    float disc = sqrtf(std::max(0.0f, tr * tr - 4.0f * det));
    float l1 = sqrtf(std::max(1e-6f, 0.5f * (tr + disc)));
    float l2 = sqrtf(std::max(1e-6f, 0.5f * (tr - disc)));
    float scale = 36.0f / std::max(1e-4f, l1);
    float a = l1 * scale, b = std::max(4.0f, l2 * scale);
    float theta = 0.5f * atan2f(2.0f * r01_re, r00 - r11);
    ImVec2 pts[49];
    for (int i = 0; i <= 48; i++) {
        float t = (float)i * 6.2831853f / 48.0f;
        float ex = a * cosf(t), ey = b * sinf(t);
        pts[i] = ImVec2(c1.x + ex * cosf(theta) - ey * sinf(theta),
                        c1.y - (ex * sinf(theta) + ey * cosf(theta)));
    }
    dl->AddPolyline(pts, 49, IM_COL32(255, 130, 75, 255), 0, 2.0f);
    latex_math::draw_tex_at(dl, p.x + 12.0f, p.y + 13.0f, S(13.5f), IM_COL32(255, 170, 110, 255), R"(\text{白化前 } \mathbf{R}_{nn} \text{ 误差椭圆})", true);

    /* 中间箭头 L^-1 */
    dl->AddLine(ImVec2(p.x + 132.0f, p.y + 62.0f), ImVec2(p.x + 178.0f, p.y + 62.0f), IM_COL32(110, 225, 255, 255), 2.0f);
    dl->AddTriangleFilled(ImVec2(p.x + 178.0f, p.y + 57.0f), ImVec2(p.x + 186.0f, p.y + 62.0f), ImVec2(p.x + 178.0f, p.y + 67.0f), IM_COL32(110, 225, 255, 255));
    latex_math::draw_tex_at(dl, p.x + 134.0f, p.y + 48.0f, S(14.0f), IM_COL32(140, 235, 255, 255), R"(\times \mathbf{L}^{-1})", true);

    /* 右圆心: 白化后各向同性单位圆 I */
    ImVec2 c2(p.x + 242.0f, p.y + 62.0f);
    dl->AddCircle(c2, 34.0f, IM_COL32(75, 240, 145, 255), 40, 2.0f);
    dl->AddLine(ImVec2(c2.x - 36.0f, c2.y), ImVec2(c2.x + 36.0f, c2.y), IM_COL32(75, 240, 145, 90));
    dl->AddLine(ImVec2(c2.x, c2.y - 36.0f), ImVec2(c2.x, c2.y + 36.0f), IM_COL32(75, 240, 145, 90));
    latex_math::draw_tex_at(dl, p.x + 180.0f, p.y + 13.0f, S(13.5f), IM_COL32(110, 245, 165, 255), R"(\mathbf{L}^{-1}\mathbf{R}_{nn}\mathbf{L}^{-H} = \mathbf{I})", true);
    ImGui::Dummy(ImVec2(w, h + 4.0f));
}

/* #10: Fused NE 决策树实时高亮流程图 */
static void draw_ne_flowchart() {
    ImVec2 p = ImGui::GetCursorScreenPos();
    ImDrawList *dl = ImGui::GetWindowDrawList();
    const char *nodes[5] = { "1.导频残差\nH_raw-H_mmse", "2.频域滑窗\n[1,2,2,1]/6", "3.MMSE补偿\n×c_comp", "4.色噪判据\nρ_off>0.25", "5.扩边&输出\nInterfRBSet" };
    bool active[5] = { true, true, true, g_nr.ne_diag.is_wb_colored != 0 || g_nr.ne_diag.n_interf_rb > 0, g_nr.ne_diag.n_interf_rb > 0 };
    float x = p.x + 4.0f, y = p.y + 4.0f, bw = 112.0f, bh = 38.0f, gap = 14.0f;
    for (int i = 0; i < 5; i++) {
        ImU32 bg = active[i] ? (i >= 3 ? IM_COL32(170, 75, 25, 230) : IM_COL32(25, 95, 125, 230)) : IM_COL32(35, 42, 54, 210);
        ImU32 bd = active[i] ? IM_COL32(120, 235, 255, 255) : IM_COL32(90, 100, 115, 160);
        dl->AddRectFilled(ImVec2(x, y), ImVec2(x + bw, y + bh), bg, 4.0f);
        dl->AddRect(ImVec2(x, y), ImVec2(x + bw, y + bh), bd, 4.0f, 0, 1.5f);
        dl->AddText(ImVec2(x + 6.0f, y + 5.0f), IM_COL32(245, 250, 255, 255), nodes[i]);
        if (i < 4) {
            dl->AddLine(ImVec2(x + bw, y + bh * 0.5f), ImVec2(x + bw + gap, y + bh * 0.5f), IM_COL32(150, 210, 240, 220), 1.6f);
        }
        x += bw + gap;
    }
    ImGui::Dummy(ImVec2(5 * (bw + gap), bh + 8.0f));
}

/* #11: Polar N=256 16x16 比特角色与 FA 报错热力图 */
static void draw_polar_heatmap() {
    ImVec2 p = ImGui::GetCursorScreenPos();
    ImDrawList *dl = ImGui::GetWindowDrawList();
    float cell = 12.0f;
    for (int i = 0; i < 256; i++) {
        int r = i / 16, c = i % 16;
        uint8_t role = g_nr.polar_bit_role[i];
        ImU32 col = (role == 1) ? IM_COL32(45, 195, 235, 240)
                  : (role == 2) ? IM_COL32(220, 155, 45, 235)
                  : (role == 3) ? IM_COL32(245, 55, 65, 255)
                                : IM_COL32(48, 56, 70, 210);
        dl->AddRectFilled(ImVec2(p.x + c * cell, p.y + r * cell),
                          ImVec2(p.x + (c + 1) * cell - 1.5f, p.y + (r + 1) * cell - 1.5f), col, 1.5f);
    }
    ImGui::Dummy(ImVec2(16 * cell + 6.0f, 16 * cell + 4.0f));
    ImGui::TextDisabled("图例: 灰=冻结  青=信息/CRC  黄=打孔/缩短  红=FA错位(%d)", g_nr.pdcch_fa_ibc);
}

/* #20: 链路瓶颈自动归因诊断 */
static void draw_auto_diagnosis_inline() {
    if (g_nrcfg.remove_tau0 == 0) {
        ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.3f, 1.0f), "[诊断] 未开首径定时同步(remove_tau0=0)，频域严重相位卷绕!");
    } else if (fabs(g_nrcfg.sto_samples) > 0.5 && !g_nrcfg.sto_comp_en) {
        ImGui::TextColored(ImVec4(1.0f, 0.5f, 0.25f, 1.0f), "[诊断] 注入时偏 STO=%+.2f samp 且关闭了相位斜坡补偿，频域信道剧烈旋转!", g_nrcfg.sto_samples);
    } else if (g_nrcfg.ue_speed_kmh >= 120.0 && !g_nrcfg.cfo_comp_en) {
        ImGui::TextColored(ImVec4(1.0f, 0.55f, 0.25f, 1.0f), "[诊断] 高速移动(%.0fkm/h)未开CFO补偿，跨符号相位旋转致星座发散!", g_nrcfg.ue_speed_kmh);
    } else if (g_nrcfg.n_layers >= 2 && g_nr.mimo_cond_num > 10.0f) {
        ImGui::TextColored(ImVec4(1.0f, 0.72f, 0.25f, 1.0f), "[诊断] 信道条件数 κ(H)=%.1f 偏病态，建议降秩为 1-Layer!", g_nr.mimo_cond_num);
    } else if (g_nrcfg.interf_inr_db > 0.0 && g_nrcfg.mrc_en) {
        ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.35f, 1.0f), "[诊断] 同频强色噪下关闭了IRC(退化MRC)，请开启IRC空间白化!");
    } else if (!g_nr.crc_ok && g_nrcfg.mcs > g_nr.csi_rec_mcs + 4) {
        ImGui::TextColored(ImVec4(1.0f, 0.65f, 0.25f, 1.0f), "[诊断] 当前MCS=%d高于信道推荐MCS=%d，码率过载致CRC失败!", g_nrcfg.mcs, g_nr.csi_rec_mcs);
    } else if (g_nrcfg.adc_bits > 0 && g_nrcfg.adc_bits <= 6) {
        ImGui::TextColored(ImVec4(1.0f, 0.78f, 0.3f, 1.0f), "[诊断] ADC位宽仅 %d-bit (SQNR=%.1fdB)，量化噪底限制高阶QAM!", g_nrcfg.adc_bits, g_nr.adc_sqnr_db);
    } else {
        ImGui::TextColored(ImVec4(0.35f, 0.92f, 0.58f, 1.0f), "[诊断] 链路工作正常 | PDSCH CRC:%s | PDCCH CRC24C:%s | κ(H)=%.2f",
                           g_nr.crc_ok ? "PASS" : "FAIL", g_nr.pdcch_crc_ok ? "PASS" : "FAIL", g_nr.mimo_cond_num);
    }
}

/* #24: 全局术语/公式检索跳转 */
static void handle_term_search() {
    if (g_term_search[0] == '\0') return;
    if (strstr(g_term_search, "子载波") || strstr(g_term_search, "SC") || strstr(g_term_search, "sc")) g_show_sc_probe = true;
    else if (strstr(g_term_search, "扫频") || strstr(g_term_search, "瀑布") || strstr(g_term_search, "定点") || strstr(g_term_search, "椭圆") || strstr(g_term_search, "AoA") || strstr(g_term_search, "时偏") || strstr(g_term_search, "STO") || strstr(g_term_search, "插值") || strstr(g_term_search, "Wiener") || strstr(g_term_search, "同步")) g_show_teach_lab = true;
    else if (strstr(g_term_search, "射线") || strstr(g_term_search, "Friis") || strstr(g_term_search, "Fresnel")) g_formula_stage = 1;
    else if (strstr(g_term_search, "CFO") || strstr(g_term_search, "ADC") || strstr(g_term_search, "多普勒")) g_formula_stage = 2;
    else if (strstr(g_term_search, "RAWCE") || strstr(g_term_search, "Gold") || strstr(g_term_search, "DeOCC") || strstr(g_term_search, "CE")) g_formula_stage = 3;
    else if (strstr(g_term_search, "色噪") || strstr(g_term_search, "NE") || strstr(g_term_search, "R_nn")) g_formula_stage = 4;
    else if (strstr(g_term_search, "Cholesky") || strstr(g_term_search, "MIMO") || strstr(g_term_search, "SVD") || strstr(g_term_search, "IRC")) g_formula_stage = 5;
    else if (strstr(g_term_search, "LLR") || strstr(g_term_search, "Gray") || strstr(g_term_search, "QAM")) g_formula_stage = 6;
    else if (strstr(g_term_search, "LDPC") || strstr(g_term_search, "HARQ")) g_formula_stage = 7;
    else if (strstr(g_term_search, "PDCCH") || strstr(g_term_search, "Polar") || strstr(g_term_search, "早停") || strstr(g_term_search, "CRC")) g_formula_stage = 8;
}

/* 综合教学实验与硬件分析抽屉 (#5/#7/#9/#10/#11/#12/#13/#15/#16/#17) */
static void draw_anim_module_section(const char *module_id);


static struct {
    AnimBus     *bus;
    int          def;            /* anim_get 下标, -1 = 未运行 */
    AnimArgs     args;
    int          args_def;       /* args 对应的动画 */
    AnimTimeline tl;
    bool         open;
    std::vector<double> lo, hi;  /* 每轨全时段范围, 坐标轴固定不跳 */
    int          rec;            /* 1 = 录制中 */
    long         rec_n;
    char         rec_dir[512];
    int          rec_exit;       /* --anim/--record 无头录制: 录完退出 */
    float        win_x, win_y, win_w, win_h;
    char         msg[512];
} g_anim = { nullptr, -1, {}, -1, {}, false, {}, {}, 0, 0, "anim_rec", 0, 0, 0, 0, 0, "" };

static void anim_gui_ranges(void) {
    int nt = anim_bus_ntracks(g_anim.bus);
    g_anim.lo.assign((size_t)nt, 1e300); g_anim.hi.assign((size_t)nt, -1e300);
    for (int k = 0; k < nt; k++) {
        AnimKind kind; int n; anim_bus_track_info(g_anim.bus, k, &kind, &n, NULL, NULL, NULL);
        size_t L = (size_t)n * (kind == ANIM_COMPLEX ? 2 : 1);
        for (long i = 0; i < anim_bus_nframes(g_anim.bus); i++) {
            int m; const double *p = anim_bus_get(g_anim.bus, i, k, &m);
            if (!p) continue;
            if (kind == ANIM_COMPLEX)
                for (size_t j = 0; j < L; j++) { double a = fabs(p[j]); if (a == a) { g_anim.lo[k] = std::min(g_anim.lo[k], -a); g_anim.hi[k] = std::max(g_anim.hi[k], a); } }
            else
                for (size_t j = 0; j < L; j++) if (p[j] == p[j]) { g_anim.lo[k] = std::min(g_anim.lo[k], p[j]); g_anim.hi[k] = std::max(g_anim.hi[k], p[j]); }
        }
        if (!(g_anim.hi[k] > g_anim.lo[k])) { double c = g_anim.hi[k] > -1e299 ? g_anim.hi[k] : 0; g_anim.lo[k] = c - 1; g_anim.hi[k] = c + 1; }
    }
}

static bool anim_gui_run(int def) {
    const AnimDef *d = anim_get(def);
    if (!d) return false;
    if (!g_anim.bus) g_anim.bus = anim_bus_new(1 << 16);
    algo_forget(g_anim.bus);
    if (g_anim.args_def != def) { anim_args_default(d, &g_anim.args, g_anim.args.seed ? g_anim.args.seed : 1); g_anim.args_def = def; }
    long n = anim_run(d, &g_anim.args, g_anim.bus);
    if (n <= 0) { snprintf(g_anim.msg, sizeof g_anim.msg, "%s 运行失败 (参数越界或不支持)", d->id); g_anim.def = -1; return false; }
    g_anim.def = def;
    anim_tl_init(&g_anim.tl, n, 4.0);
    anim_gui_ranges();
    g_anim.open = true;
    snprintf(g_anim.msg, sizeof g_anim.msg, "%s: %ld 帧, 校验和 %016llx (同 seed 与 CLI 一致)", d->id, n, (unsigned long long)anim_bus_hash(g_anim.bus));
    return true;
}

/* 课程模块面板里的动画区: 列出本模块的动画, 调参数, 运行 */
static void anim_plot_track(int k, long fi);

/* 简洁内嵌式动画播放器：直接嵌入当前页面，无需弹窗或复杂调试选项 */
static void draw_anim_module_section(const char *module_id) {
    int ids[48];
    int n = 0, total = anim_count();
    for (int i = 0; i < total && n < 48; i++) {
        const AnimDef *d = anim_get(i);
        if (d && !strcmp(d->module, module_id)) ids[n++] = i;
    }
    if (!n) return;

    static char s_last_mod[16] = "";
    static int s_pick = 0;
    if (strcmp(s_last_mod, module_id) != 0) {
        snprintf(s_last_mod, sizeof s_last_mod, "%s", module_id);
        s_pick = 0;
    }
    if (s_pick >= n) s_pick = 0;

    ImGui::PushID(module_id);
    ImGui::PushStyleColor(ImGuiCol_ChildBg, g_dark_theme ? ImVec4(0.06f, 0.09f, 0.16f, 0.94f) : ImVec4(0.94f, 0.97f, 1.0f, 0.98f));
    ImGui::BeginChild("##InlineAnimCard", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);

    ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f), "原理动态演示 (%d 个动画)", n);
    if (n > 1) {
        ImGui::SameLine();
        const AnimDef *dc = anim_get(ids[s_pick]);
        ImGui::SetNextItemWidth(std::min(S(280.0f), std::max(S(150.0f), ImGui::GetContentRegionAvail().x - S(10.0f))));
        if (ImGui::BeginCombo("##animpick", dc->title)) {
            for (int k = 0; k < n; k++) {
                const AnimDef *dk = anim_get(ids[k]);
                if (ImGui::Selectable(dk->title, k == s_pick)) {
                    s_pick = k;
                    anim_gui_run(ids[s_pick]);
                    g_anim.open = false;
                    g_anim.tl.playing = 1;
                }
            }
            ImGui::EndCombo();
        }
    }

    /* 若当前加载的不是本模块选中动画，则自动静默加载并就绪 (不弹独立浮窗) */
    if (g_anim.def != ids[s_pick] || !g_anim.bus) {
        anim_gui_run(ids[s_pick]);
        g_anim.open = false;
        g_anim.tl.playing = 0;
    }

    if (g_anim.def == ids[s_pick] && g_anim.bus) {
        AnimTimeline *tl = &g_anim.tl;
        /* 极简播放控制条 */
        ImGui::PushStyleColor(ImGuiCol_Button, tl->playing ? ImVec4(0.82f, 0.30f, 0.22f, 1.0f) : ImVec4(0.08f, 0.58f, 0.40f, 1.0f));
        if (ImGui::SmallButton(tl->playing ? "|| 暂停##ap" : "▶ 播放##ap")) {
            if (!tl->playing && tl->cur >= tl->n - 1) anim_tl_seek(tl, 0);
            tl->playing = !tl->playing;
        }
        ImGui::PopStyleColor();
        ImGui::SameLine();
        if (ImGui::SmallButton("< 上一步##ab")) { tl->playing = 0; anim_tl_step(tl, -1); }
        ImGui::SameLine();
        if (ImGui::SmallButton("下一步 >##af")) { tl->playing = 0; anim_tl_step(tl,  1); }
        ImGui::SameLine();
        if (ImGui::SmallButton("重置##ar")) { tl->playing = 0; anim_tl_seek(tl, 0); }
        ImGui::SameLine();
        static const float sp_vals[4] = { 0.5f, 1.0f, 2.0f, 4.0f };
        static int s_spi = 1;
        ImGui::SetNextItemWidth(S(68.0f));
        if (ImGui::Combo("##asp", &s_spi, "0.5x\0" "1x\0" "2x\0" "4x\0")) tl->speed = sp_vals[s_spi];
        ImGui::SameLine();
        bool lp = tl->loop != 0;
        if (ImGui::Checkbox("循环##alp", &lp)) tl->loop = lp ? 1 : 0;

        int cur = (int)tl->cur;
        ImGui::SetNextItemWidth(-1);
        if (ImGui::SliderInt("##ascrub", &cur, 0, std::max(0, (int)(tl->n - 1)), "进度: 第 %d 步")) {
            tl->playing = 0;
            anim_tl_seek(tl, cur);
        }
        const char *cap = anim_bus_caption(g_anim.bus, tl->cur);
        if (cap && cap[0]) {
            draw_colored_wrapped(g_dark_theme ? ImVec4(1.0f, 0.86f, 0.42f, 1.0f) : ImVec4(0.68f, 0.36f, 0.02f, 1.0f),
                                 "[步骤说明] %s", cap);
        }
        /* 直接在页面内渲染核心动画轨道 (最多显示前 2 条主视觉轨道，保持清爽不冗长) */
        int nt = anim_bus_ntracks(g_anim.bus);
        int shown = 0;
        for (int k = 0; k < nt && shown < 2; k++) {
            const char *tname = anim_bus_track_name(g_anim.bus, k);
            if (tname && strncmp(tname, "step.", 5) == 0) continue;
            AnimKind kd; int tn = 0, tr = 0; AnimView vw; const char *tu = nullptr;
            anim_bus_track_info(g_anim.bus, k, &kd, &tn, &vw, &tr, &tu);
            if (tn <= 1 && nt > 2) continue; /* 优先展示向量/星座/网格主视觉轨道，跳过辅助标量 */
            anim_plot_track(k, tl->cur);
            shown++;
        }
        if (shown == 0 && nt > 0) anim_plot_track(0, tl->cur);
    }
    ImGui::EndChild();
    ImGui::PopStyleColor();
    ImGui::PopID();
}

static void anim_plot_track(int k, long fi) {
    const char *name = anim_bus_track_name(g_anim.bus, k);
    AnimKind kind; int n, rows; AnimView view; const char *unit;
    anim_bus_track_info(g_anim.bus, k, &kind, &n, &view, &rows, &unit);
    int m; const double *p = anim_bus_get(g_anim.bus, fi, k, &m);
    if (!p) return;
    char title[160]; snprintf(title, sizeof title, "%s%s%s%s", name, unit && *unit ? " [" : "", unit ? unit : "", unit && *unit ? "]" : "");
    float h = ImGui::GetFontSize() * 8.0f;
    if (!ImPlot::BeginPlot(title, ImVec2(-1, h), ImPlotFlags_NoMenus | ImPlotFlags_NoLegend)) return;
    double lo = g_anim.lo[(size_t)k], hi = g_anim.hi[(size_t)k];
    long nf = anim_bus_nframes(g_anim.bus);
    if (view == ANIM_VIEW_SCALAR) {
        std::vector<double> xs((size_t)nf), ys((size_t)nf);
        for (long i = 0; i < nf; i++) { int q; const double *v = anim_bus_get(g_anim.bus, i, k, &q); xs[(size_t)i] = anim_bus_time(g_anim.bus, i); ys[(size_t)i] = v ? v[0] : NAN; }
        ImPlot::SetupAxesLimits(xs.front(), xs.back() > xs.front() ? xs.back() : xs.front() + 1, lo, hi, ImPlotCond_Always);
        ImPlot::PlotLine("##h", xs.data(), ys.data(), (int)nf);
        double cx = anim_bus_time(g_anim.bus, fi), cy = p[0];
        ImPlot::PlotScatter("##c", &cx, &cy, 1);
    } else if (kind == ANIM_COMPLEX) {
        std::vector<double> re((size_t)n), im((size_t)n);
        for (int j = 0; j < n; j++) { re[(size_t)j] = p[2 * j]; im[(size_t)j] = p[2 * j + 1]; }
        if (view == ANIM_VIEW_SCATTER) {
            ImPlot::SetupAxesLimits(lo, hi, lo, hi, ImPlotCond_Always);
            ImPlot::PlotScatter("##iq", re.data(), im.data(), n);
        } else {
            for (int j = 0; j < n; j++) re[(size_t)j] = hypot(re[(size_t)j], im[(size_t)j]);
            ImPlot::SetupAxesLimits(0, n > 1 ? n - 1 : 1, 0, hi, ImPlotCond_Always);
            ImPlot::PlotLine("|z|", re.data(), n);
        }
    } else if (view == ANIM_VIEW_HEAT) {
        int r = rows > 0 ? rows : 1, c = (n + r - 1) / r;
        std::vector<double> v((size_t)r * c, lo);
        for (int j = 0; j < n; j++) v[(size_t)j] = p[j] == p[j] ? p[j] : lo;
        ImPlot::SetupAxes(nullptr, nullptr, ImPlotAxisFlags_NoDecorations, ImPlotAxisFlags_NoDecorations);
        ImPlot::PlotHeatmap("##hm", v.data(), r, c, lo, hi, nullptr);
    } else if (view == ANIM_VIEW_BITS || view == ANIM_VIEW_BAR) {
        ImPlot::SetupAxesLimits(-0.5, n - 0.5, view == ANIM_VIEW_BITS ? 0 : std::min(0.0, lo), view == ANIM_VIEW_BITS ? 1.2 : hi, ImPlotCond_Always);
        ImPlot::PlotBars("##b", p, n, 0.8);
    } else {
        ImPlot::SetupAxesLimits(0, n > 1 ? n - 1 : 1, lo, hi, ImPlotCond_Always);
        ImPlot::PlotLine("##l", p, n);
    }
    ImPlot::EndPlot();
}

/* 动画时间轴窗口: 每帧调用 (窗口关闭时只推进播放) */
static void draw_anim_timeline_window(void) {
    if (g_anim.def < 0 || !g_anim.bus) return;
    AnimTimeline *t = &g_anim.tl;
    if (!g_anim.rec) anim_tl_tick(t, ImGui::GetIO().DeltaTime);
    if (!g_anim.open) return;
    const AnimDef *d = anim_get(g_anim.def);
    ImGui::SetNextWindowSize(ImVec2(ImGui::GetFontSize() * 46, ImGui::GetFontSize() * 40), ImGuiCond_FirstUseEver);
    if (g_anim.rec) ImGui::SetNextWindowFocus();
    char wt[160]; snprintf(wt, sizeof wt, "动画时间轴 · %s###animtl", d->title);
    if (!ImGui::Begin(wt, &g_anim.open)) { ImGui::End(); return; }
    ImVec2 wp = ImGui::GetWindowPos(), ws = ImGui::GetWindowSize();
    g_anim.win_x = wp.x; g_anim.win_y = wp.y; g_anim.win_w = ws.x; g_anim.win_h = ws.y;
    if (ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows) && !ImGui::GetIO().WantTextInput) {
        if (ImGui::IsKeyPressed(ImGuiKey_Space)) {
            if (!t->playing && t->cur >= t->n - 1) anim_tl_seek(t, 0);
            t->playing = !t->playing;
        }
        if (ImGui::IsKeyPressed(ImGuiKey_LeftArrow))  { t->playing = 0; anim_tl_step(t, -1); }
        if (ImGui::IsKeyPressed(ImGuiKey_RightArrow)) { t->playing = 0; anim_tl_step(t,  1); }
        if (ImGui::IsKeyPressed(ImGuiKey_Home))       { t->playing = 0; anim_tl_seek(t,  0); }
        if (ImGui::IsKeyPressed(ImGuiKey_End))        { t->playing = 0; anim_tl_seek(t, t->n - 1); }
    }
    ImGui::TextDisabled("%s · 模块 %s · seed %llu · 快捷键: Space 播放/暂停 | ←/→ 单步 | Home/End 首尾",
                        d->id, d->module, (unsigned long long)g_anim.args.seed);
    if (ImGui::Button("|<")) { t->playing = 0; anim_tl_step(t, -t->n); }
    ImGui::SameLine(); if (ImGui::Button("< 回退")) { t->playing = 0; anim_tl_step(t, -1); }
    ImGui::SameLine();
    ImGui::PushStyleColor(ImGuiCol_Button, t->playing ? ImVec4(0.82f, 0.30f, 0.22f, 1.0f) : ImVec4(0.08f, 0.58f, 0.40f, 1.0f));
    if (ImGui::Button(t->playing ? "|| 暂停" : "▶ 播放")) { if (!t->playing && t->cur >= t->n - 1) anim_tl_seek(t, 0); t->playing = !t->playing; }
    ImGui::PopStyleColor();
    ImGui::SameLine(); if (ImGui::Button("单步 >")) { t->playing = 0; anim_tl_step(t, 1); }
    ImGui::SameLine(); if (ImGui::Button(">|")) { t->playing = 0; anim_tl_step(t, t->n); }
    ImGui::SameLine();
    static const float speeds[] = { 0.25f, 0.5f, 1, 2, 4, 8, 16 };
    static int s_sp = 2;
    ImGui::SetNextItemWidth(ImGui::GetFontSize() * 5.2f);
    if (ImGui::Combo("倍速", &s_sp, "0.25x\0" "0.5x\0" "1x\0" "2x\0" "4x\0" "8x\0" "16x\0")) t->speed = speeds[s_sp];
    ImGui::SameLine(); bool lp = t->loop != 0; if (ImGui::Checkbox("循环", &lp)) t->loop = lp;

    float frac = (t->n > 1) ? ((float)t->cur / (float)(t->n - 1)) : 1.0f;
    char pbuf[96];
    snprintf(pbuf, sizeof pbuf, "帧 %ld / %ld  (%.0f%%)  |  %s = %.6g",
             t->cur + 1, t->n, frac * 100.0f, anim_bus_unit(g_anim.bus), anim_bus_time(g_anim.bus, t->cur));
    ImGui::ProgressBar(frac, ImVec2(-1, S(18.0f)), pbuf);

    int cur = (int)t->cur;
    ImGui::SetNextItemWidth(std::max(S(180.0f), ImGui::GetContentRegionAvail().x - S(110.0f)));
    if (ImGui::SliderInt("##animscrub", &cur, 0, (int)(t->n - 1), "拖动定位: 第 %d 帧")) { t->playing = 0; anim_tl_seek(t, cur); }
    bool is_bp = false;
    for (int i = 0; i < t->n_bp; i++) is_bp |= t->bp[i] == t->cur;
    ImGui::SameLine(); if (ImGui::Button(is_bp ? "取消断点" : "设断点")) anim_tl_toggle_bp(t, t->cur);
    if (t->n_bp) {
        ImGui::TextDisabled("断点:");
        for (int i = 0; i < t->n_bp; i++) { ImGui::SameLine(); char b[24]; snprintf(b, sizeof b, "%ld##bp%d", t->bp[i], i); if (ImGui::SmallButton(b)) anim_tl_seek(t, t->bp[i]); }
    }
    const char *cap = anim_bus_caption(g_anim.bus, t->cur);
    ImGui::PushStyleColor(ImGuiCol_ChildBg, g_dark_theme ? ImVec4(0.08f, 0.12f, 0.20f, 0.94f) : ImVec4(0.94f, 0.97f, 1.0f, 0.98f));
    ImGui::BeginChild("##AnimCapBox", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    draw_colored_wrapped(g_dark_theme ? ImVec4(1.0f, 0.86f, 0.42f, 1.0f) : ImVec4(0.68f, 0.36f, 0.02f, 1.0f),
                         "[当前步讲解] %s", (cap && cap[0]) ? cap : "点击播放或按 → 键单步查看算法内部状态演化");
    ImGui::EndChild();
    ImGui::PopStyleColor();
    if (ImGui::Button("导出 HTML")) {
        char hdr[2048]; anim_header_json(d, &g_anim.args, g_anim.bus, hdr, sizeof hdr);
        char path[300]; snprintf(path, sizeof path, "%s.html", d->id);
        snprintf(g_anim.msg, sizeof g_anim.msg, anim_export_html(g_anim.bus, path, d->title, hdr) ? "写 %s 失败" : "已导出 %s (单文件播放器)", path);
    }
    ImGui::SameLine();
    if (ImGui::Button("导出 JSON")) {
        char hdr[2048]; anim_header_json(d, &g_anim.args, g_anim.bus, hdr, sizeof hdr);
        char path[300]; snprintf(path, sizeof path, "%s.json", d->id);
        snprintf(g_anim.msg, sizeof g_anim.msg, anim_bus_save_json(g_anim.bus, path, hdr) ? "写 %s 失败" : "已导出 %s (em3d_cli anim replay 可回放)", path);
    }
    ImGui::SameLine();
    if (!g_anim.rec && ImGui::Button("录制 PNG 序列")) {
        CreateDirectoryA(g_anim.rec_dir, NULL);
        g_anim.rec = 1; g_anim.rec_n = 0; t->playing = 0; anim_tl_seek(t, 0);
    } else if (g_anim.rec) ImGui::TextDisabled("录制中 %ld / %ld", g_anim.rec_n, t->n);
    if (g_anim.msg[0]) ImGui::TextWrapped("%s", g_anim.msg);

    /* P11: 算法步进 (伪代码 / 公式代入 / 变量监视 / 条件断点 / 对拍分叉) 融在同一时间轴窗口里 */
    Em3dTrace *tr = algo_trace(g_anim.bus);
    if (tr) {
        static char s_cond[128] = "";
        if (ImGui::Button("下一迭代")) {
            int it = em3d_trace_iter(tr, t->cur);
            long k = t->cur + 1;
            for (; k < t->n; k++) if (em3d_trace_iter(tr, k) != it) break;
            if (k >= t->n) k = t->n - 1;
            anim_tl_seek(t, k);
        }
        ImGui::SameLine();
        if (ImGui::Button("下一层/同锚点下一次")) {
            const char *anc = em3d_trace_anchor(tr, t->cur);
            long k = t->cur + 1;
            for (; k < t->n; k++) if (strcmp(em3d_trace_anchor(tr, k), anc) == 0) break;
            if (k >= t->n) k = t->n - 1;
            anim_tl_seek(t, k);
        }
        int dvar = -1, delem = -1;
        long div = algo_diverge(g_anim.bus, &dvar, &delem);
        if (div >= 0) {
            ImGui::SameLine();
            char db[80];
            snprintf(db, sizeof db, "跳到第一处分叉 (第 %ld 步)", div);
            if (ImGui::Button(db)) anim_tl_seek(t, div);
        }
        ImGui::SetNextItemWidth(ImGui::GetFontSize() * 16);
        ImGui::InputText("条件断点 (如 synd_w == 0)", s_cond, sizeof s_cond);
        ImGui::SameLine();
        if (ImGui::Button("运行到条件") && s_cond[0]) {
            long k = t->cur + 1, hit = -1;
            for (; k < t->n; k++) {
                int r = em3d_trace_eval(tr, k, s_cond);
                if (r < 0) { snprintf(g_anim.msg, sizeof g_anim.msg, "条件语法错误"); break; }
                if (r == 1) { hit = k; break; }
            }
            if (hit >= 0) anim_tl_seek(t, hit);
            else if (s_cond[0]) snprintf(g_anim.msg, sizeof g_anim.msg, "之后没有满足条件的步");
        }
        const AlgoScript *sc = algo_script(d->id);
        int line = algo_pseudo_line(em3d_trace_anchor(tr, t->cur));
        ImGui::Separator();
        ImGui::BeginChild("##algostep", ImVec2(0, ImGui::GetFontSize() * 16), ImGuiChildFlags_Borders);
        if (ImGui::BeginTable("##algo3", 3, ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV)) {
            ImGui::TableSetupColumn("伪代码", ImGuiTableColumnFlags_WidthStretch, 0.42f);
            ImGui::TableSetupColumn("公式 / 监视", ImGuiTableColumnFlags_WidthStretch, 0.33f);
            ImGui::TableSetupColumn("变量", ImGuiTableColumnFlags_WidthStretch, 0.25f);
            ImGui::TableHeadersRow();
            ImGui::TableNextColumn();
            if (sc) {
                for (int i = 0; i < sc->n_lines; i++) {
                    ImVec4 col = (i == line) ? ImVec4(1.f, 0.9f, 0.4f, 1.f) : ImVec4(0.75f, 0.75f, 0.75f, 1.f);
                    ImGui::TextColored(col, "%d  %s", i, sc->lines[i]);
                }
                if (sc->pitfall && line >= 0) {
                    ImGui::Spacing();
                    ImGui::TextWrapped("常见误解: %s", sc->pitfall);
                }
            } else ImGui::TextDisabled("本动画未登记伪代码");
            ImGui::TableNextColumn();
            ImGui::Text("锚点 %s   it=%d  i=%d", em3d_trace_anchor(tr, t->cur), em3d_trace_iter(tr, t->cur), em3d_trace_idx(tr, t->cur));
            char form[512];
            algo_formula(tr, t->cur, form, sizeof form);
            ImGui::TextWrapped("%s", form);
            if (div >= 0 && t->cur >= div) {
                const char *vn = (dvar >= 0) ? em3d_trace_var_name(tr, dvar) : "?";
                ImGui::TextColored(ImVec4(1.f, 0.4f, 0.35f, 1.f), "已越过第一处分叉: 第 %ld 步 %s[%d]", div, vn ? vn : "?", delem);
            }
            ImGui::TableNextColumn();
            Em3dTrace *ref = algo_trace_ref(g_anim.bus);
            for (int v = 0; v < em3d_trace_nvars(tr); v++) {
                int L = em3d_trace_var_len(tr, v);
                if (L <= 0) continue;
                double buf[32];
                int got = em3d_trace_get(tr, t->cur, v, buf, L < 32 ? L : 32);
                if (got <= 0) continue;
                int ch = em3d_trace_changed(tr, t->cur, v);
                const char *nm = em3d_trace_var_name(tr, v);
                if (got == 1) {
                    if (ch) ImGui::TextColored(ImVec4(0.55f, 0.95f, 0.6f, 1.f), "%s = %.6g", nm, buf[0]);
                    else ImGui::Text("%s = %.6g", nm, buf[0]);
                } else {
                    ImGui::Text("%s%s [%d]", ch ? "* " : "", nm, got);
                    int show = got < 8 ? got : 8;
                    for (int e = 0; e < show; e++) {
                        int mark = (div >= 0 && t->cur >= div && dvar == v && delem == e);
                        if (mark) ImGui::TextColored(ImVec4(1.f, 0.4f, 0.35f, 1.f), "  [%d] %.5g", e, buf[e]);
                        else ImGui::Text("  [%d] %.5g", e, buf[e]);
                    }
                    if (got > 8) ImGui::TextDisabled("  … 共 %d 个", got);
                }
                if (ref && dvar == v && t->cur >= 0) {
                    int vr = em3d_trace_var_find(ref, nm);
                    double rb[32];
                    int gr = vr >= 0 ? em3d_trace_get(ref, t->cur < em3d_trace_nsteps(ref) ? t->cur : em3d_trace_nsteps(ref) - 1, vr, rb, got) : 0;
                    if (gr == got && got == 1) ImGui::TextDisabled("  参考 %.6g", rb[0]);
                }
            }
            ImGui::EndTable();
        }
        ImGui::EndChild();
    }

    ImGui::Separator();
    ImGui::BeginChild("##animplots");
    int nt = anim_bus_ntracks(g_anim.bus);
    for (int k = 0; k < nt; k++) {
        const char *tn = anim_bus_track_name(g_anim.bus, k);
        if (tn && !strncmp(tn, "step.", 5) && tr) continue;   /* 步进元数据已在上方三栏展示 */
        ImGui::PushID(k); anim_plot_track(k, t->cur); ImGui::PopID();
    }
    ImGui::EndChild();
    ImGui::End();
}

/* 帧渲染完后调用: 录制时读回时间轴窗口区域写 PNG, 然后前进一帧 (每个动画帧恰好一张, 与屏幕刷新率无关) */
static void anim_gui_capture(int fb_w, int fb_h) {
    if (!g_anim.rec || g_anim.def < 0) return;
    if (g_anim.rec == 1) { g_anim.rec = 2; return; }   /* 第一帧先让窗口布局稳定 */
    ImVec2 sc = ImGui::GetIO().DisplayFramebufferScale;
    int x0 = (int)(g_anim.win_x * sc.x), y0 = (int)(g_anim.win_y * sc.y), w = (int)(g_anim.win_w * sc.x), h = (int)(g_anim.win_h * sc.y);
    if (x0 < 0) { w += x0; x0 = 0; }
    if (y0 < 0) { h += y0; y0 = 0; }
    if (x0 + w > fb_w) w = fb_w - x0;
    if (y0 + h > fb_h) h = fb_h - y0;
    w &= ~1; h &= ~1;   /* H.264 要求偶数尺寸 */
    if (w <= 0 || h <= 0) { g_anim.rec = 0; snprintf(g_anim.msg, sizeof g_anim.msg, "录制失败: 时间轴窗口不在屏幕内"); return; }
    std::vector<unsigned char> px((size_t)w * h * 4);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(x0, fb_h - y0 - h, w, h, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
    char path[600]; snprintf(path, sizeof path, "%s/frame_%05ld.png", g_anim.rec_dir, g_anim.tl.cur);
    if (anim_write_png(path, w, h, px.data(), 1)) { g_anim.rec = 0; snprintf(g_anim.msg, sizeof g_anim.msg, "录制失败: 写 %s", path); return; }
    g_anim.rec_n++;
    if (g_anim.tl.cur + 1 >= g_anim.tl.n) {
        g_anim.rec = 0;
        snprintf(g_anim.msg, sizeof g_anim.msg, "已录制 %ld 帧到 %s/ ; 合成视频: sh tools/anim_record.sh %s out.mp4", g_anim.rec_n, g_anim.rec_dir, g_anim.rec_dir);
        if (g_anim.rec_exit) g_anim.rec_exit = 2;   /* 通知入口退出 */
    } else anim_tl_seek(&g_anim.tl, g_anim.tl.cur + 1);
}

/* ---------- P7 教学平台: 课程模块 (六段模板) / 排障题 (隐藏故障, 测症状, 提交根因) / 一键评分 ----------
 * 与 CLI "em3d_cli edu ..." 共用 src/core/edu.c; 自测题与排障答案在 GUI 里作答, 评分输出同一份成绩 JSON */

#endif /* EM3D_WS_COMMON_HPP */
