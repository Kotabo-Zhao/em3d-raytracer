/* teaching_panels.hpp — 24 项 5G NR + 3D 电磁教学可视化与交互实验组件 (单屏一体化接入) */
#ifndef EM3D_TEACHING_PANELS_HPP
#define EM3D_TEACHING_PANELS_HPP

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <algorithm>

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

/* #22: 3GPP 术语/条款悬停提示 */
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
    dl->AddText(ImVec2(p.x + 14.0f, p.y + 6.0f), IM_COL32(255, 170, 110, 255), "白化前 R_nn 误差椭圆");

    /* 中间箭头 L^-1 */
    dl->AddLine(ImVec2(p.x + 132.0f, p.y + 62.0f), ImVec2(p.x + 178.0f, p.y + 62.0f), IM_COL32(110, 225, 255, 255), 2.0f);
    dl->AddTriangleFilled(ImVec2(p.x + 178.0f, p.y + 57.0f), ImVec2(p.x + 186.0f, p.y + 62.0f), ImVec2(p.x + 178.0f, p.y + 67.0f), IM_COL32(110, 225, 255, 255));
    dl->AddText(ImVec2(p.x + 138.0f, p.y + 42.0f), IM_COL32(140, 235, 255, 255), "× L^-1");

    /* 右圆心: 白化后各向同性单位圆 I */
    ImVec2 c2(p.x + 242.0f, p.y + 62.0f);
    dl->AddCircle(c2, 34.0f, IM_COL32(75, 240, 145, 255), 40, 2.0f);
    dl->AddLine(ImVec2(c2.x - 36.0f, c2.y), ImVec2(c2.x + 36.0f, c2.y), IM_COL32(75, 240, 145, 90));
    dl->AddLine(ImVec2(c2.x, c2.y - 36.0f), ImVec2(c2.x, c2.y + 36.0f), IM_COL32(75, 240, 145, 90));
    dl->AddText(ImVec2(p.x + 190.0f, p.y + 6.0f), IM_COL32(110, 245, 165, 255), "白化后 L^-1 R L^-H = I");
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
static void draw_teaching_lab_window() {
    if (!g_show_teach_lab) return;
    ImGui::SetNextWindowSize(ImVec2(S(980.0f), S(740.0f)), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("5G NR 分析实验室 (实时持续仿真 / 两级同步与2D插值 / 空间白化 / 折叠LLR / 定点硬件 / SNR扫频)", &g_show_teach_lab, ImGuiWindowFlags_NoCollapse)) {
        if (ImGui::BeginTabBar("##TeachTabs")) {
            /* Tab 0: 实时持续通信仿真监控 (Live Slot Stream) */
            if (ImGui::BeginTabItem("实时持续仿真监控 (Live)")) {
                ImGui::PushStyleColor(ImGuiCol_Button, g_live_sim ? ImVec4(0.86f, 0.30f, 0.22f, 1.0f) : ImVec4(0.06f, 0.62f, 0.42f, 1.0f));
                if (ImGui::Button(g_live_sim ? "■ 暂停仿真##lv" : "▶ 启动持续仿真##lv", ImVec2(S(136.0f), S(26.0f)))) {
                    g_live_sim = !g_live_sim;
                    if (g_live_sim && g_live_slots == 0) g_live_accum = 1.0f;
                }
                ImGui::PopStyleColor();
                ImGui::SameLine();
                const char *lrates[] = { "1 Slot/s", "2 Slot/s", "5 Slot/s", "10 Slot/s" };
                ImGui::SetNextItemWidth(S(100.0f));
                ImGui::Combo("步进速率##lv", &g_live_rate_idx, lrates, 4);
                ImGui::SameLine();
                ImGui::Checkbox("同步移动 UE 轨迹##lv", &g_live_move_ue);
                ImGui::SameLine();
                if (ImGui::Button("清零统计##lv", ImVec2(S(80.0f), S(26.0f)))) reset_live_stats();

                ImGui::TextWrapped("学习提示：开启持续仿真后，系统按真实 5G NR 时隙节拍逐 Slot 生成独立随机传输块、AWGN 噪声与干扰，连续串联执行「CP粗同步 → 双DM-RS细同步 → RAWCE → 2D频/时域CE → Fused NE → Cholesky白化 → MIMO均衡 → HARQ/LDPC与PDCCH Polar译码」，可直观观察链路吞吐量、累积 BLER 与同步误差的动态收敛过程。");

                double run_bler = (g_live_slots > 0) ? (1.0 - (double)g_live_crc_pass / (double)g_live_slots) : 0.0;
                double pdcch_ok = (g_live_slots > 0) ? (100.0 * (double)g_live_pdcch_pass / (double)g_live_slots) : 0.0;
                double avg_tput = (g_live_slots > 0) ? (g_live_tput_sum / (double)g_live_slots) : 0.0;
                double avg_sinr = (g_live_slots > 0) ? (g_live_sinr_sum / (double)g_live_slots) : 0.0;
                ImGui::TextColored(ImVec4(0.30f, 0.94f, 0.72f, 1.0f),
                    "已仿真 Slot: %d | 累积 PDSCH BLER: %.2f%% (%d/%d PASS) | PDCCH 通过率: %.1f%% | 均吞吐: %.2f Mbps | 累计交付: %.3f Mbits | 均 SINR: %.2f dB",
                    g_live_slots, run_bler * 100.0, g_live_crc_pass, g_live_slots, pdcch_ok, avg_tput, g_live_bits_total * 1e-6, avg_sinr);

                ImGui::Columns(2, nullptr, false);
                if (ImPlot::BeginPlot("实时后均衡 SINR (dB)", ImVec2(-1, S(200.0f)))) {
                    ImPlot::SetupAxes("Slot 序号", "SINR (dB)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    if (g_live_hist_n > 0) ImPlot::PlotLine("Post-EQ SINR", g_live_slot_x, g_live_sinr, g_live_hist_n);
                    ImPlot::EndPlot();
                }
                ImGui::NextColumn();
                if (ImPlot::BeginPlot("实时有效吞吐量 (Mbps)", ImVec2(-1, S(200.0f)))) {
                    ImPlot::SetupAxes("Slot 序号", "Mbps", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    if (g_live_hist_n > 0) ImPlot::PlotLine("Throughput", g_live_slot_x, g_live_tput, g_live_hist_n);
                    ImPlot::EndPlot();
                }
                ImGui::Columns(1);

                ImGui::Columns(2, nullptr, false);
                if (ImPlot::BeginPlot("实时累积 BLER 收敛曲线", ImVec2(-1, S(200.0f)))) {
                    ImPlot::SetupAxes("Slot 序号", "BLER", ImPlotAxisFlags_AutoFit, 0);
                    ImPlot::SetupAxisLimits(ImAxis_Y1, -0.03, 1.05);
                    if (g_live_hist_n > 0) ImPlot::PlotLine("Running BLER", g_live_slot_x, g_live_bler_ma, g_live_hist_n);
                    ImPlot::EndPlot();
                }
                ImGui::NextColumn();
                if (ImPlot::BeginPlot("实时残余频偏 |ΔCFO| & 残余时偏 |ΔSTO|", ImVec2(-1, S(200.0f)))) {
                    ImPlot::SetupAxes("Slot 序号", "残余误差", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    if (g_live_hist_n > 0) {
                        ImPlot::PlotLine("|ΔCFO| (Hz)", g_live_slot_x, g_live_cfo_res, g_live_hist_n);
                        ImPlot::PlotLine("|ΔSTO| (samp)", g_live_slot_x, g_live_sto_res, g_live_hist_n);
                    }
                    ImPlot::EndPlot();
                }
                ImGui::Columns(1);
                ImGui::EndTabItem();
            }
            /* Tab 1: 空间几何 (#5 AoA + #7 Cholesky椭圆 + #10 Fused NE 决策树) */
            if (ImGui::BeginTabItem("空间白化与NE决策 (#5/#7/#10)")) {
                ImGui::Columns(2, nullptr, false);
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f), "#5 多径到达角 AoA 玫瑰图 & SVD 秩");
                draw_aoa_rose(150.0f);
                ImGui::Text("σ1 = %.3f, σ2 = %.3f | κ(H) = %.3f | 建议秩 RI = %d",
                            g_nr.singular_s1, g_nr.singular_s2, g_nr.mimo_cond_num, g_nr.csi_ri);
                ImGui::NextColumn();
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f), "#7 Cholesky 白化几何 (R_nn 椭圆 → 单位圆 I)");
                draw_cholesky_ellipse(g_nr.ne_rn00, g_nr.ne_rn01_re, g_nr.ne_rn01_im, g_nr.ne_rn11);
                ImGui::Text("ρ_off = %.3f | R00=%.5f, R11=%.5f", g_nr.ne_rho_off, g_nr.ne_rn00, g_nr.ne_rn11);
                ImGui::Columns(1);
                ImGui::Separator();
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f), "#10 Fused NE 9项判决实时路径高亮");
                draw_ne_flowchart();
                ImGui::Separator();
                ImGui::TextColored(ImVec4(0.98f, 0.82f, 0.32f, 1.0f),
                    "3GPP TS 38.214 Type I 码本 PMI 搜索: 最优 PMI=%d | 波束赋形增益=%+.2f dB | 闭环预编码=%s",
                    g_nr.csi_pmi, g_nr.csi_pmi_gain_db, g_nrcfg.pmi_precoding_en ? "已开启 (H_eff=H·W)" : "仅反馈未加权");
                ImGui::TextDisabled("选中预编码矩阵 W = [[%+.3f%+.3fj, %+.3f%+.3fj], [%+.3f%+.3fj, %+.3f%+.3fj]]",
                    g_nr.csi_pmi_w_re[0], g_nr.csi_pmi_w_im[0], g_nr.csi_pmi_w_re[1], g_nr.csi_pmi_w_im[1],
                    g_nr.csi_pmi_w_re[2], g_nr.csi_pmi_w_im[2], g_nr.csi_pmi_w_re[3], g_nr.csi_pmi_w_im[3]);
                float pmix[4] = { 0, 1, 2, 3 };
                if (ImPlot::BeginPlot("Type I 2-Port PMI 码字 (0..3) 等效 SINR 对比", ImVec2(-1, S(145.0f)))) {
                    ImPlot::SetupAxes("PMI 码字索引 (0..3)", "等效 SINR (dB)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    ImPlot::PlotBars("Rank-1 PMI SINR", pmix, g_nr.csi_pmi_sinr_db, 4, 0.5);
                    ImPlot::EndPlot();
                }
                ImGui::EndTabItem();
            }

            /* Tab 2: 折叠 LLR & Polar 热图 (#9/#11/#15) */
            if (ImGui::BeginTabItem("折叠LLR / Polar热图 / HARQ (#9/#11/#15)")) {
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f), "#9 Gray-QAM 分段线性折叠 LLR 映射曲线 (含 S(8,3) 量化)");
                float xs[121], lb0[121], lb1[121], lb1q[121];
                for (int i = 0; i < 121; i++) {
                    float x = -1.5f + 3.0f * (float)i / 120.0f;
                    xs[i] = x;
                    lb0[i] = 4.0f * x;
                    lb1[i] = 4.0f * (0.6324555f - fabsf(x));
                    lb1q[i] = std::max(-16.0f, std::min(15.875f, roundf(lb1[i] * 8.0f) / 8.0f));
                }
                if (ImPlot::BeginPlot("##FoldLLR", ImVec2(-1, 180))) {
                    ImPlot::SetupAxes("均衡软值 Re(s_hat)", "LLR");
                    ImPlot::PlotLine("b0 (符号位)", xs, lb0, 121);
                    ImPlot::PlotLine("b1 (折叠位-浮点)", xs, lb1, 121);
                    ImPlot::PlotStairs("b1 (S(8,3)定点)", xs, lb1q, 121);
                    if (g_nr.sc_probe.valid) {
                        float sx = g_nr.sc_probe.s_hat_re[0];
                        ImPlot::PlotInfLines("当前SC落点", &sx, 1);
                    }
                    ImPlot::EndPlot();
                }
                ImGui::Separator();
                ImGui::Columns(2, nullptr, false);
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f), "#11 Polar N=256 比特角色与 FA 报错热力图");
                draw_polar_heatmap();
                ImGui::NextColumn();
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f), "#15 HARQ-IR 多次重传软合并 LLR 能量递增");
                float tx_x[4] = {1, 2, 3, 4};
                if (ImPlot::BeginPlot("##HarqBar", ImVec2(-1, 180))) {
                    ImPlot::SetupAxes("传输轮次 (RV0/2/3/1)", "均|LLR|");
                    ImPlot::PlotBars("合并后|LLR|", tx_x, g_nr.harq_tx_llr_abs, 4, 0.5);
                    ImPlot::EndPlot();
                }
                ImGui::Text("实际传输=%d次 | 各轮CRC: [%d, %d, %d, %d]", g_nr.tx_used,
                            g_nr.harq_tx_crc[0], g_nr.harq_tx_crc[1], g_nr.harq_tx_crc[2], g_nr.harq_tx_crc[3]);
                ImGui::Columns(1);
                ImGui::EndTabItem();
            }

            /* Tab 3: 数字 IC 浮点 vs 定点 & 块浮点 (#12/#13/#16) */
            if (ImGui::BeginTabItem("数字IC定点与硬件权衡 (#12/#13/#16)")) {
                if (ImGui::Button("运行同信道 浮点 vs 定点(RAWCE_FX+S8.3+Q6) 并行差分 (#12)")) run_float_vs_fixed_diff();
                if (g_has_fx_diff) {
                    if (ImGui::BeginTable("##FxDiffTbl", 4, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
                        ImGui::TableSetupColumn("指标"); ImGui::TableSetupColumn("浮点基准");
                        ImGui::TableSetupColumn("硬件定点 (Q6+S8.3)"); ImGui::TableSetupColumn("实现损耗 Δ");
                        ImGui::TableHeadersRow();
                        auto row = [](const char *k, const char *a, const char *b, const char *d) {
                            ImGui::TableNextRow();
                            ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted(k);
                            ImGui::TableSetColumnIndex(1); ImGui::TextUnformatted(a);
                            ImGui::TableSetColumnIndex(2); ImGui::TextUnformatted(b);
                            ImGui::TableSetColumnIndex(3); ImGui::TextUnformatted(d);
                        };
                        char b1[32], b2[32], b3[32];
                        snprintf(b1, 32, "%.2f dB", g_fx_ref_float.post_sinr_db);
                        snprintf(b2, 32, "%.2f dB", g_fx_ref_fixed.post_sinr_db);
                        snprintf(b3, 32, "%+.2f dB", g_fx_ref_fixed.post_sinr_db - g_fx_ref_float.post_sinr_db);
                        row("后均衡 SINR", b1, b2, b3);
                        snprintf(b1, 32, "%.2f%%", g_fx_ref_float.evm_pct);
                        snprintf(b2, 32, "%.2f%%", g_fx_ref_fixed.evm_pct);
                        snprintf(b3, 32, "%+.2f%%", g_fx_ref_fixed.evm_pct - g_fx_ref_float.evm_pct);
                        row("星座 EVM", b1, b2, b3);
                        snprintf(b1, 32, "%.2f%%", g_fx_ref_float.llr_clip_pct);
                        snprintf(b2, 32, "%.2f%%", g_fx_ref_fixed.llr_clip_pct);
                        snprintf(b3, 32, "%+.2f%%", g_fx_ref_fixed.llr_clip_pct - g_fx_ref_float.llr_clip_pct);
                        row("LLR 截断率", b1, b2, b3);
                        snprintf(b1, 32, "%.2f", g_fx_ref_float.bler);
                        snprintf(b2, 32, "%.2f", g_fx_ref_fixed.bler);
                        snprintf(b3, 32, "%+.2f", g_fx_ref_fixed.bler - g_fx_ref_float.bler);
                        row("BLER", b1, b2, b3);
                        ImGui::EndTable();
                    }
                }
                ImGui::Separator();
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f), "#13 CTP-MIMO 逐 RB 块浮点指数追踪 (shift_r 偶数右移 & n_exp_hw)");
                int nrb = std::min(24, std::max(1, g_nr.n_rb_vis));
                float rbx[24], shf[24], exph[24];
                for (int i = 0; i < nrb; i++) { rbx[i] = (float)i; shf[i] = (float)g_nr.ctp_rb_shift_r[i]; exph[i] = (float)g_nr.ctp_rb_exp_hw[i]; }
                if (ImPlot::BeginPlot("##CtpExp", ImVec2(-1, 170))) {
                    ImPlot::SetupAxes("PRB 索引", "位移/指数");
                    ImPlot::PlotStairs("shift_r (偶数右移)", rbx, shf, nrb);
                    ImPlot::PlotStairs("n_exp_hw (公共指数)", rbx, exph, nrb);
                    ImPlot::EndPlot();
                }
                ImGui::Separator();
                int mac_ce = (g_nrcfg.ce_mode == NR_CE_LMMSE) ? 48 : ((g_nrcfg.ce_mode == NR_CE_DFT) ? 18 : 4);
                int mac_eq = (g_nrcfg.eq_mode == MIMO_ALG_RML) ? 96 : ((g_nrcfg.mrc_en) ? 12 : 36);
                int sram_kb = (g_nrcfg.ldpc_q_bits > 0 ? g_nrcfg.ldpc_q_bits : 16) * 12;
                ImGui::TextColored(ImVec4(0.95f, 0.8f, 0.35f, 1.0f),
                                   "#16 硬件帕累托估算: 算力 ≈ %d MAC/RE (CE:%d + EQ:%d) | HARQ SRAM ≈ %d KB | 实测吞吐 = %.2f Mbps (BLER=%.2f)",
                                   mac_ce + mac_eq, mac_ce, mac_eq, sram_kb, g_nr.throughput_mbps, g_nr.bler);
                ImGui::EndTabItem();
            }

            /* Tab 0/New: 真实接收机两级同步 (CFO/STO) & 2D 信道插值系数可视化 */
            if (ImGui::BeginTabItem("同步估计与插值系数 (CFO/STO/Wiener)")) {
                ImGui::TextWrapped("原理说明：真实接收机分为「时域 CP 粗同步 + 频域 DM-RS 细同步」两级。CP 自相关利用循环前缀与符号尾部的重复性捕获符号边界和粗频偏；随后双 DM-RS (l=2,11) 共轭相关消除残余细频偏，相邻导频相位斜率消除小数样点时偏带来的频域相位斜坡。完成同步后，再根据信道时延扩展 τ_rms 和多普勒 f_d 实时求解频域 Wiener/LMMSE 与时域 Jakes-Wiener 2D 插值系数，精确重建全时频栅格信道。");
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f),
                    "两级时偏 (STO): 注入=%+.2f samp | CP粗估计=%+.1f (峰idx=%d) | DM-RS细估计=%+.2f samp (%.1f ns) | 残余=%+.2f samp",
                    g_nrcfg.sto_samples, g_nr.sto_coarse_samp, g_nr.sto_cp_peak_idx,
                    g_nr.sto_fine_samp, g_nr.sto_est_ns, g_nr.sto_res_samp);
                ImGui::TextColored(ImVec4(0.55f, 0.95f, 0.65f, 1.0f),
                    "两级频偏 (CFO): 多普勒f_d=%.1f Hz | CP粗估计=%+.1f Hz | 双DM-RS细估计=%+.1f Hz | 补偿后残余=%+.1f Hz",
                    g_nr.doppler_hz, g_nr.cfo_coarse_hz, g_nr.cfo_fine_hz, g_nr.cfo_res_hz);

                ImGui::Columns(2, nullptr, false);
                /* 图1: 真实 van de Beek CP 滑窗自相关 + 定时峰值 */
                if (ImPlot::BeginPlot("真实 CP 滑窗自相关 (van de Beek ML)", ImVec2(-1, 155))) {
                    ImPlot::SetupAxes("样点索引 d", "Λ(d)");
                    ImPlot::SetupAxisLimits(ImAxis_Y1, 0.0, 1.08);
                    ImPlot::PlotLine("Λ(d)", g_nr.cp_corr, 64);
                    float pk = (float)g_nr.sto_cp_peak_idx;
                    ImPlot::PlotInfLines("CP粗同步峰", &pk, 1);
                    ImPlot::EndPlot();
                }
                ImGui::NextColumn();
                /* 图2: STO 频域相位斜坡 (补偿前 vs 补偿后) */
                int np_p = std::min(64, std::max(2, g_nr.sto_phase_n));
                if (ImPlot::BeginPlot("STO 频域导频相位斜坡 (去旋转前后)", ImVec2(-1, 155))) {
                    ImPlot::SetupAxes("导频序号 p", "解卷绕相位 (rad)");
                    ImPlot::PlotLine("补偿前 (含STO斜坡)", g_nr.sto_phase_raw, np_p);
                    ImPlot::PlotLine("去旋转补偿后", g_nr.sto_phase_comp, np_p);
                    ImPlot::EndPlot();
                }
                ImGui::Columns(1);

                ImGui::Columns(2, nullptr, false);
                /* 图3: CFO 14符号相位旋转轨迹 (补偿前 vs NCO补偿后) */
                float sym_x[14];
                for (int s = 0; s < 14; s++) sym_x[s] = (float)s;
                if (ImPlot::BeginPlot("14 符号 CFO 公共相位误差轨迹 (CPE)", ImVec2(-1, 155))) {
                    ImPlot::SetupAxes("OFDM 符号 l (0..13)", "累积相位 (rad)");
                    ImPlot::PlotLine("NCO 补偿前", sym_x, g_nr.cfo_sym_phase_raw, 14);
                    ImPlot::PlotLine("NCO 补偿后", sym_x, g_nr.cfo_sym_phase_comp, 14);
                    ImPlot::EndPlot();
                }
                ImGui::NextColumn();
                /* 图4: 时域 14 符号 Jakes-Wiener 插值系数 (l0=2, l1=11) */
                if (ImPlot::BeginPlot("时域 14 符号 Jakes-Wiener 插值系数", ImVec2(-1, 155))) {
                    ImPlot::SetupAxes("OFDM 符号 l (0..13)", "时域权重 w_t(l)");
                    ImPlot::PlotLine("w_t0 (前导DM-RS l=2)", sym_x, g_nr.ce_wt_d0, 14);
                    ImPlot::PlotLine("w_t1 (附加DM-RS l=11)", sym_x, g_nr.ce_wt_d1, 14);
                    ImPlot::EndPlot();
                }
                ImGui::Columns(1);

                /* 图5: 频域信道插值系数对比 (LMMSE/Wiener vs Linear vs Windowed-Sinc) */
                int wn = std::min(12, std::max(0, g_nr.ce_w_n));
                ImGui::TextColored(ImVec4(0.95f, 0.85f, 0.35f, 1.0f),
                    "频域插值系数对比 (目标子载波 SC k=%d | 估计时延扩展 τ_rms=%.1f ns | 相干带宽 B_c=%.2f MHz)",
                    g_nr.ce_w_target_sc, g_nr.ce_tau_rms_est_ns, g_nr.ce_coh_bw_mhz);
                if (wn > 0) {
                    float px[12];
                    for (int i = 0; i < wn; i++) px[i] = (float)g_nr.ce_w_pil_sc[i];
                    if (ImPlot::BeginPlot("频域 12-Tap 导频插值权重 w_f(k, p)", ImVec2(-1, 170))) {
                        ImPlot::SetupAxes("导频子载波索引 p_sc", "插值系数 w_i");
                        ImPlot::PlotLine("Wiener / LMMSE", px, g_nr.ce_w_lmmse, wn);
                        ImPlot::PlotLine("Linear 线性", px, g_nr.ce_w_linear, wn);
                        ImPlot::PlotLine("Windowed-Sinc (DFT等效)", px, g_nr.ce_w_sinc, wn);
                        float tsc = (float)g_nr.ce_w_target_sc;
                        ImPlot::PlotInfLines("目标 SC k", &tsc, 1);
                        ImPlot::EndPlot();
                    }
                    if (ImGui::BeginTable("##CeWeightsTbl", 4, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchSame)) {
                        ImGui::TableSetupColumn("导频 SC"); ImGui::TableSetupColumn("Wiener/LMMSE");
                        ImGui::TableSetupColumn("Linear"); ImGui::TableSetupColumn("Windowed-Sinc");
                        ImGui::TableHeadersRow();
                        for (int i = 0; i < wn; i++) {
                            ImGui::TableNextRow();
                            ImGui::TableSetColumnIndex(0); ImGui::Text("SC %d", g_nr.ce_w_pil_sc[i]);
                            ImGui::TableSetColumnIndex(1); ImGui::Text("%+.4f", g_nr.ce_w_lmmse[i]);
                            ImGui::TableSetColumnIndex(2); ImGui::Text("%+.4f", g_nr.ce_w_linear[i]);
                            ImGui::TableSetColumnIndex(3); ImGui::Text("%+.4f", g_nr.ce_w_sinc[i]);
                        }
                        ImGui::EndTable();
                    }
                }
                ImGui::EndTabItem();
            }

            /* Tab 4: #17 一键 SNR 扫频 BLER/NMSE 瀑布曲线 */
            if (ImGui::BeginTabItem("一键 SNR 扫频瀑布图 (#17)")) {
                if (g_sweep_busy) {
                    ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "正在后台运行 7 点 SNR 扫频 (MRC vs IRC vs Q6-LDPC vs LS/LMMSE)...");
                } else {
                    if (ImGui::Button("开始后台 SNR 扫频 (-2 ~ +22 dB)")) start_sweep_async();
                }
                if (g_sweep.valid) {
                    if (ImPlot::BeginPlot("##SweepBLER", ImVec2(-1, 220))) {
                        ImPlot::SetupAxes("SNR (dB)", "BLER");
                        ImPlot::SetupAxisLimits(ImAxis_Y1, -0.05, 1.05);
                        ImPlot::PlotLine("Fused NE + IRC (Float)", g_sweep.snr_db, g_sweep.bler_irc, NR_SWEEP_PTS);
                        ImPlot::PlotLine("MRC (无白化)", g_sweep.snr_db, g_sweep.bler_mrc, NR_SWEEP_PTS);
                        ImPlot::PlotLine("IRC + 6-bit 定点 LDPC", g_sweep.snr_db, g_sweep.bler_q6, NR_SWEEP_PTS);
                        ImPlot::EndPlot();
                    }
                    if (ImPlot::BeginPlot("##SweepNMSE", ImVec2(-1, 180))) {
                        ImPlot::SetupAxes("SNR (dB)", "CE NMSE (dB)");
                        ImPlot::PlotLine("LMMSE CE", g_sweep.snr_db, g_sweep.nmse_lmmse, NR_SWEEP_PTS);
                        ImPlot::PlotLine("LS-Linear CE", g_sweep.snr_db, g_sweep.nmse_ls, NR_SWEEP_PTS);
                        ImPlot::EndPlot();
                    }
                }
                ImGui::EndTabItem();
            }
            ImGui::EndTabBar();
        }
    }
    ImGui::End();
}


/* ==================== 全链路 9 环节公式与数据流向串联可视化图 ==================== */
static void draw_pipeline_flow_window() {
    if (!g_show_flow_map) return;
    ImGui::SetNextWindowSize(ImVec2(S(1120.0f), S(760.0f)), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("5G NR 全链路公式与数据流向串联图 (点击任意节点查看原理、公式、实时数值代入与硬件要点)", &g_show_flow_map, ImGuiWindowFlags_NoCollapse)) {
        ImGui::TextWrapped("本图完整串联了从 3D 电磁射线追踪到 5G NR 物理层译码的全部 9 个连续算子环节。每条有向箭头代表真实的信号/矩阵数据流（无跳过环节），流动光点表示实时数据帧传递。点击下方任意模块卡片，即可在底部展开该环节的完整数学公式、物理直觉、当前 Slot 真实数值代入与数字 IC 硬件设计要点。");
        ImGui::Separator();

        /* 1. 绘制 3x3 蛇形/分层交互式矢量数据流向图 (含流动光点动画) */
        struct FlowNode {
            int id;
            const char *title;
            const char *formula;
            char live_out[96];
            ImU32 accent;
        };
        FlowNode nodes[9] = {
            { 1, "1. 3D 电磁射线追踪 & 信道", "H(f) = Σ a_l·e^{-j2πf(τ_l-τ_0)}", "", IM_COL32(34, 211, 238, 255) },
            { 2, "2. RF/ADC & 两级同步 (CFO/STO)", "Λ(d)=|γ|/Φ, Δf=arg(R_cfo)/2πΔT", "", IM_COL32(251, 191, 36, 255) },
            { 3, "3. ALL RAWCE 导频解扰 & DeOCC", "H_raw = y·r* (×181>>8), (D0±D1)/2", "", IM_COL32(52, 211, 153, 255) },
            { 4, "4. 2D 频/时域信道估计 & 插值", "w_f=(R_pp+σ²I)⁻¹r_kp, w_t=R_tt⁻¹J0", "", IM_COL32(96, 165, 250, 255) },
            { 5, "5. Fused NE 噪声协方差 & 色噪", "R_nn=E[e·e^H], ρ_off=|R01|/√(R00R11)", "", IM_COL32(248, 113, 113, 255) },
            { 6, "6. Cholesky 白化 & MIMO 均衡", "L·L^H=R_nn, H_w=L⁻¹H, ŝ=R⁻¹z", "", IM_COL32(192, 132, 252, 255) },
            { 7, "7. Gray-QAM 折叠 LLR & 解扰", "λ_j=-|λ_{j-1}|+thr, LLR→S(8,3)", "", IM_COL32(45, 212, 191, 255) },
            { 8, "8. HARQ-IR & LDPC 分层 OMS 译码", "RV={0,2,3,1}, APP+=Δc2v, CRC24A/B", "", IM_COL32(74, 222, 128, 255) },
            { 9, "9. PDCCH 控制信道 (IRC+Polar)", "CTP-IRC → Candi-ET → SC → CRC24C", "", IM_COL32(244, 114, 182, 255) }
        };
        snprintf(nodes[0].live_out, sizeof(nodes[0].live_out), "%d径 | %.1fdBm | τ_rms=%.0fns", g_has_probe ? g_probe.n : 0, (g_has_probe && isfinite(g_probe.total_dbm)) ? g_probe.total_dbm : -140.0, g_has_probe ? g_cst.rms_delay_ns : 0.0f);
        snprintf(nodes[1].live_out, sizeof(nodes[1].live_out), "ΔCFO=%+.1fHz | ΔSTO=%+.2f | SQNR=%.0fdB", g_nr.cfo_res_hz, g_nr.sto_res_samp, g_nr.adc_sqnr_db);
        snprintf(nodes[2].live_out, sizeof(nodes[2].live_out), "H_raw0=(%+.2f%+.2fj) | RSSI=%.1fdBm", g_nr.pil0_raw_re, g_nr.pil0_raw_im, g_nr.rawce_rssi_dbm);
        snprintf(nodes[3].live_out, sizeof(nodes[3].live_out), "NMSE=%.1fdB | w0=%.2f | w_t(6)=%.2f/%.2f", g_nr.ce_mse_db, g_nr.ce_w_n > 0 ? g_nr.ce_w_lmmse[g_nr.ce_w_n/2] : 0.0f, g_nr.ce_wt_d0[6], g_nr.ce_wt_d1[6]);
        snprintf(nodes[4].live_out, sizeof(nodes[4].live_out), "R00=%.4f | ρ_off=%.2f | 受扰RB=%d", g_nr.ne_rn00, g_nr.ne_rho_off, g_nr.ne_diag.n_interf_rb);
        snprintf(nodes[5].live_out, sizeof(nodes[5].live_out), "L00=%.3f | κ(H)=%.2f | SINR=%.1fdB", g_nr.chol_l00, g_nr.mimo_cond_num, g_nr.post_sinr_db);
        snprintf(nodes[6].live_out, sizeof(nodes[6].live_out), "均|LLR|=%.2f | 截断=%.1f%% | EVM=%.1f%%", g_nr.llr_mean_abs, g_nr.llr_clip_pct, g_nr.evm_pct);
        snprintf(nodes[7].live_out, sizeof(nodes[7].live_out), "BG%d Z%d | %d次HARQ | %s (%.1fMbps)", g_nr.bg, g_nr.zc, g_nr.tx_used, g_nr.crc_ok ? "CRC PASS" : "CRC FAIL", g_nr.throughput_mbps);
        snprintf(nodes[8].live_out, sizeof(nodes[8].live_out), "Polar N=%d | IBC=%d | DCI %s", g_nr.pdcch_polar_N, g_nr.pdcch_fa_ibc, g_nr.pdcch_crc_ok ? "PASS" : "FAIL");

        ImVec2 org = ImGui::GetCursorScreenPos();
        float avail_w = ImGui::GetContentRegionAvail().x;
        float canvas_h = S(310.0f);
        ImDrawList *dl = ImGui::GetWindowDrawList();
        dl->AddRectFilled(org, ImVec2(org.x + avail_w, org.y + canvas_h), IM_COL32(8, 12, 22, 235), S(8.0f));
        dl->AddRect(org, ImVec2(org.x + avail_w, org.y + canvas_h), IM_COL32(36, 56, 88, 200), S(8.0f));

        float pad_x = S(18.0f), pad_y = S(16.0f);
        float gap_x = S(34.0f), gap_y = S(26.0f);
        float nw = (avail_w - 2.0f * pad_x - 2.0f * gap_x) / 3.0f;
        float nh = (canvas_h - 2.0f * pad_y - 2.0f * gap_y) / 3.0f;

        ImVec2 npos[9];
        for (int i = 0; i < 9; i++) {
            int row = i / 3, col = i % 3;
            npos[i] = ImVec2(org.x + pad_x + col * (nw + gap_x), org.y + pad_y + row * (nh + gap_y));
        }

        /* 绘制连续数据流向箭头 + 流动光点 */
        auto draw_arrow = [&](ImVec2 a, ImVec2 b, const char *tag, ImU32 col, bool hi) {
            float thick = hi ? 2.6f : 1.6f;
            dl->AddLine(a, b, col, thick);
            float ang = atan2f(b.y - a.y, b.x - a.x);
            float al = S(7.5f);
            ImVec2 t1(b.x - al * cosf(ang - 0.45f), b.y - al * sinf(ang - 0.45f));
            ImVec2 t2(b.x - al * cosf(ang + 0.45f), b.y - al * sinf(ang + 0.45f));
            dl->AddTriangleFilled(b, t1, t2, col);
            /* 动态光点沿数据流向移动 */
            float phase = fmodf(g_time * (g_live_sim ? 1.4f : 0.45f), 1.0f);
            ImVec2 dot(a.x + (b.x - a.x) * phase, a.y + (b.y - a.y) * phase);
            dl->AddCircleFilled(dot, S(hi ? 4.0f : 3.0f), IM_COL32(255, 255, 255, 230));
            if (tag && tag[0]) {
                ImVec2 mid((a.x + b.x) * 0.5f, (a.y + b.y) * 0.5f - S(13.0f));
                ImVec2 tsz = ImGui::CalcTextSize(tag);
                dl->AddText(ImVec2(mid.x - tsz.x * 0.5f, mid.y), IM_COL32(180, 215, 245, 220), tag);
            }
        };

        /* Row 0: 1 -> 2 -> 3 */
        draw_arrow(ImVec2(npos[0].x + nw, npos[0].y + nh*0.5f), ImVec2(npos[1].x, npos[1].y + nh*0.5f), "H_true", IM_COL32(80, 215, 245, 210), g_flow_sel_node==1||g_flow_sel_node==2);
        draw_arrow(ImVec2(npos[1].x + nw, npos[1].y + nh*0.5f), ImVec2(npos[2].x, npos[2].y + nh*0.5f), "y_sync", IM_COL32(250, 200, 70, 210), g_flow_sel_node==2||g_flow_sel_node==3);
        /* 3 -> 4 (跨行回折) */
        draw_arrow(ImVec2(npos[2].x + nw*0.5f, npos[2].y + nh), ImVec2(npos[3].x + nw*0.5f, npos[3].y), "H_raw(l0,l1)", IM_COL32(60, 225, 165, 200), g_flow_sel_node==3||g_flow_sel_node==4);
        /* Row 1: 4 -> 5 -> 6 */
        draw_arrow(ImVec2(npos[3].x + nw, npos[3].y + nh*0.5f), ImVec2(npos[4].x, npos[4].y + nh*0.5f), "H_raw-H_est", IM_COL32(105, 175, 255, 210), g_flow_sel_node==4||g_flow_sel_node==5);
        draw_arrow(ImVec2(npos[4].x + nw, npos[4].y + nh*0.5f), ImVec2(npos[5].x, npos[5].y + nh*0.5f), "R_nn, H_2D", IM_COL32(250, 125, 125, 210), g_flow_sel_node==5||g_flow_sel_node==6);
        /* 6 -> 7 (跨行) */
        draw_arrow(ImVec2(npos[5].x + nw*0.5f, npos[5].y + nh), ImVec2(npos[6].x + nw*0.5f, npos[6].y), "ŝ(k), α, σ²", IM_COL32(195, 140, 255, 200), g_flow_sel_node==6||g_flow_sel_node==7);
        /* Row 2: 7 -> 8, 并行分支 6 -> 9 */
        draw_arrow(ImVec2(npos[6].x + nw, npos[6].y + nh*0.5f), ImVec2(npos[7].x, npos[7].y + nh*0.5f), "LLR_descr", IM_COL32(65, 225, 195, 210), g_flow_sel_node==7||g_flow_sel_node==8);
        draw_arrow(ImVec2(npos[5].x + nw*0.75f, npos[5].y + nh), ImVec2(npos[8].x + nw*0.5f, npos[8].y), "PDCCH H,R_nn", IM_COL32(244, 125, 185, 200), g_flow_sel_node==6||g_flow_sel_node==9);

        /* 绘制 9 个可点击节点卡片 */
        ImVec2 mpos = ImGui::GetMousePos();
        for (int i = 0; i < 9; i++) {
            ImVec2 p0 = npos[i], p1(p0.x + nw, p0.y + nh);
            bool hov = (mpos.x >= p0.x && mpos.x <= p1.x && mpos.y >= p0.y && mpos.y <= p1.y && ImGui::IsWindowHovered());
            bool sel = (g_flow_sel_node == nodes[i].id);
            if (hov && ImGui::IsMouseClicked(0)) g_flow_sel_node = nodes[i].id;

            ImU32 bg = sel ? IM_COL32(20, 42, 72, 248) : (hov ? IM_COL32(16, 30, 52, 245) : IM_COL32(11, 18, 32, 240));
            dl->AddRectFilled(p0, p1, bg, S(7.0f));
            dl->AddRect(p0, p1, sel ? nodes[i].accent : IM_COL32(50, 75, 115, 190), S(7.0f), 0, sel ? 2.2f : 1.1f);
            dl->AddRectFilled(ImVec2(p0.x + 1.0f, p0.y + S(6)), ImVec2(p0.x + S(4.5f), p1.y - S(6)), nodes[i].accent, S(2.0f));

            dl->AddText(ImVec2(p0.x + S(10), p0.y + S(6)), nodes[i].accent, nodes[i].title);
            dl->AddText(ImVec2(p0.x + S(10), p0.y + S(27)), IM_COL32(235, 242, 252, 240), nodes[i].formula);
            dl->AddText(ImVec2(p0.x + S(10), p0.y + S(48)), IM_COL32(140, 225, 200, 235), nodes[i].live_out);
        }
        ImGui::Dummy(ImVec2(avail_w, canvas_h + S(6.0f)));

        /* 2. 下半区: 当前选中节点的深度教学解析 (数学公式 + 通俗原理 + 实时数值代入 + 硬件要点) */
        ImGui::BeginChild("##FlowDetailCard", ImVec2(-1, -1), true);
        int nid = g_flow_sel_node;
        if (nid < 1 || nid > 9) nid = 1;
        ImGui::TextColored(ImVec4(0.30f, 0.90f, 1.0f, 1.0f), "【节点 %d 深度解析】%s", nid, nodes[nid - 1].title);
        ImGui::SameLine();
        if (ImGui::SmallButton("打开单子载波数值透视")) g_show_sc_probe = true;
        ImGui::SameLine();
        if (ImGui::SmallButton("打开分析实验室对应图表")) g_show_teach_lab = true;
        ImGui::Separator();

        if (nid == 1) {
            ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.35f, 1.0f), "① 核心数学公式:");
            ImGui::TextWrapped("   H_{r,t}(f_k) = Σ_l a_l · exp(j·φ_l - j·2π·f_k·(τ_l - τ_0) - j·π·r·sin(AoA_l) + j·π·t·sin(AoD_l))");
            ImGui::TextWrapped("   相干带宽 B_c ≈ 1 / (5 · τ_rms)，自由空间路径损耗 PL(dB) = 20·lg(4πd/λ)");
            ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.65f, 1.0f), "② 物理意义与学习理解:");
            ImGui::TextWrapped("   无线电磁波在城市建筑间发生直射(LOS)、反射、透射、绕射与散射，多条不同时延 τ_l 和到达角 AoA_l 的路径叠加形成频率选择性衰落。若不做首径定时同步(τ_l - τ_0)，几百纳秒的绝对传播时延会导致频域相位剧烈卷绕，使后续所有信道估计直接失效。");
            ImGui::TextColored(ImVec4(0.55f, 0.85f, 1.0f, 1.0f), "③ 当前 Slot 真实数据流:");
            ImGui::TextWrapped("   输入: TX(%.1f,%.1f,%.1f)m → RX(%.1f,%.1f,%.1f)m @ %.2f GHz  ==>  输出: %d 条多径 (%s), 接收总功率 %.1f dBm, τ_rms = %.1f ns, B_c = %.2f MHz",
                               g_cfg.tx.x, g_cfg.tx.y, g_cfg.tx.z, g_rb.x, g_rb.y, g_rb.z, g_cfg.freq_ghz,
                               g_has_probe ? g_probe.n : 0, (g_has_probe && g_cst.has_los) ? "LOS" : "NLOS",
                               (g_has_probe && isfinite(g_probe.total_dbm)) ? g_probe.total_dbm : -140.0,
                               g_has_probe ? g_cst.rms_delay_ns : 0.0f, g_has_probe ? g_cst.coh_bw_mhz : 0.0f);
        } else if (nid == 2) {
            ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.35f, 1.0f), "① 核心数学公式 (两级同步):");
            ImGui::TextWrapped("   CP 粗同步 (van de Beek ML):  Λ(d) = |Σ r[d+m]·r*[d+m+N_fft]| / (0.5·Σ(|r[d+m]|²+|r[d+m+N_fft]|²))");
            ImGui::TextWrapped("   粗 CFO (Moose): f̂_coarse = -(Δf / 2π)·arg(γ(d̂))   |   双 DM-RS 细 CFO: f̂_fine = arg(Σ H_raw(l1)·H_raw*(l0)) / (2π·ΔT_dmrs)");
            ImGui::TextWrapped("   DM-RS 细 STO:   τ̂_fine = -arg(Σ H_raw(p+1)·H_raw*(p)) / (2π·Δk_p·Δf)");
            ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.65f, 1.0f), "② 物理意义与学习理解:");
            ImGui::TextWrapped("   晶振误差与高速移动多普勒会产生频偏 CFO，导致 14 个 OFDM 符号相位不断旋转（星座图画圆发散）；采样时钟偏移 STO 会在频域引入线性相位斜坡。真实接收机先用时域 CP 捕获粗边界与粗频偏，再用双符号 DM-RS 精修频偏与小数样点时偏，把残差压到几十 Hz 和 0.1 采样点以内。");
            ImGui::TextColored(ImVec4(0.55f, 0.85f, 1.0f, 1.0f), "③ 当前 Slot 真实数据流:");
            ImGui::TextWrapped("   多普勒 f_d=%.1f Hz | 注入 CFO=%.0f Hz → CP粗估计=%+.1f Hz → 双DMRS细估计=%+.1f Hz → 补偿残余=%+.1f Hz",
                               g_nr.doppler_hz, g_nrcfg.cfo_hz, g_nr.cfo_coarse_hz, g_nr.cfo_fine_hz, g_nr.cfo_res_hz);
            ImGui::TextWrapped("   注入 STO=%+.2f samp → CP粗峰idx=%d (%+.1f) → DMRS细估计=%+.2f samp (%.1f ns) → 残余=%+.2f samp | ADC=%dbit (SQNR=%.1fdB)",
                               g_nrcfg.sto_samples, g_nr.sto_cp_peak_idx, g_nr.sto_coarse_samp, g_nr.sto_fine_samp, g_nr.sto_est_ns, g_nr.sto_res_samp, g_nrcfg.adc_bits, g_nr.adc_sqnr_db);
        } else if (nid == 3) {
            ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.35f, 1.0f), "① 核心数学公式 (ALL RAWCE):");
            ImGui::TextWrapped("   导频解扰: H_raw(p) = y(p) · r*(p) = (y_I·s_I + y_Q·s_Q + j(y_Q·s_I - y_I·s_Q)) / √2   (定点硬件: ×181 >> 8)");
            ImGui::TextWrapped("   双层 FD-CDM2 DeOCC: H_L0 = (D_0 + D_1)/2,  H_L1 = (D_0 - D_1)/2   |   DC 子载波: 相邻 6-Tap MMSE 修复");
            ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.65f, 1.0f), "② 物理意义与学习理解:");
            ImGui::TextWrapped("   发送端在已知位置插入由 31 阶 Gold 伪随机序列调制的 DM-RS 导频。接收端乘以共轭导频即可剥离已知信号，直接暴露出原始含噪信道 H_raw。硬件中用 ×181>>8 (181/256=0.70703) 替代 1/√2 乘法器，误差小于 1 LSB。");
            ImGui::TextColored(ImVec4(0.55f, 0.85f, 1.0f, 1.0f), "③ 当前 Slot 真实数据流:");
            ImGui::TextWrapped("   Gold c_init = 0x%08X | 定点开关=%s | 首导频 H_raw(0)=(%+.4f%+.4fj) | 带内 RSSI=%.1f dBm",
                               g_nr.rawce_cinit, g_nrcfg.rawce_fixed ? "S(12,0) 定点" : "浮点",
                               g_nr.pil0_raw_re, g_nr.pil0_raw_im, g_nr.rawce_rssi_dbm);
        } else if (nid == 4) {
            ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.35f, 1.0f), "① 核心数学公式 (2D 频域 + 时域插值):");
            ImGui::TextWrapped("   频域 Wiener/LMMSE: w_f(k) = (R_pp + σ_n²·I)⁻¹ · r_kp,  其中 R(Δf) = 1 / (1 + (2π·Δf·τ_rms)²)");
            ImGui::TextWrapped("   时域 Jakes-Wiener: w_t(l) = (R_tt + σ_n²·I)⁻¹ · [J_0(2πf_d|l-2|T_s), J_0(2πf_d|l-11|T_s)]^T");
            ImGui::TextWrapped("   2D 合成信道: H_est(l, k) = w_t0(l)·H_est(l0=2, k) + w_t1(l)·H_est(l1=11, k)  (真实馈入 MIMO 均衡!)");
            ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.65f, 1.0f), "② 物理意义与学习理解:");
            ImGui::TextWrapped("   DM-RS 导频只在稀疏的偶数子载波和符号 l=2,11 出现。如果只用简单线性插值，噪声无法滤除且频域弯曲处误差大；Wiener/LMMSE 根据实时估计的 τ_rms 和 SNR 算出最优滤波权重，同时完成「降噪+插值」，并在时间维结合多普勒相关性追踪快衰落。");
            ImGui::TextColored(ImVec4(0.55f, 0.85f, 1.0f, 1.0f), "③ 当前 Slot 真实数据流:");
            ImGui::TextWrapped("   估计 τ_rms=%.1f ns (B_c=%.2f MHz) | 全带 CE NMSE=%.2f dB | 目标 SC k=%d 主导频 Wiener 权重=%.4f | 符号 l=6 时域权重=(%.3f, %.3f)",
                               g_nr.ce_tau_rms_est_ns, g_nr.ce_coh_bw_mhz, g_nr.ce_mse_db, g_nr.ce_w_target_sc,
                               g_nr.ce_w_n > 0 ? g_nr.ce_w_lmmse[g_nr.ce_w_n / 2] : 0.0f, g_nr.ce_wt_d0[6], g_nr.ce_wt_d1[6]);
        } else if (nid == 5) {
            ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.35f, 1.0f), "① 核心数学公式 (Fused NE):");
            ImGui::TextWrapped("   导频残差 e(p) = H_raw(p) - H_est(p)  →  R_nn(RB) = c_comp · Smooth_f( (1/6)·Σ e(p)·e(p)^H )");
            ImGui::TextWrapped("   空间色噪相关度 ρ_off = |R_01| / √(R_00·R_11)  |  连续 >3 个受扰 RB 自动向左右各扩边 1 RB");
            ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.65f, 1.0f), "② 物理意义与学习理解:");
            ImGui::TextWrapped("   邻区同频干扰具有强空间方向性，会使多天线噪声协方差矩阵 R_nn 出现很大的非对角元素 R_01（色噪声）。Fused NE 把含噪 H_raw 减去平滑后的 H_est 提取纯噪声残差，精确识别出哪些 RB 受到干扰，供下一级 Cholesky 白化定向零陷消除。");
            ImGui::TextColored(ImVec4(0.55f, 0.85f, 1.0f, 1.0f), "③ 当前 Slot 真实数据流:");
            ImGui::TextWrapped("   RB0 协方差: R00=%.5f, R11=%.5f, R01=(%+.4f%+.4fj) | ρ_off=%.3f | 宽带色噪=%s | 检出受扰 RB 数=%d",
                               g_nr.ne_rn00, g_nr.ne_rn11, g_nr.ne_rn01_re, g_nr.ne_rn01_im, g_nr.ne_rho_off,
                               g_nr.ne_diag.is_wb_colored ? "是" : "否", g_nr.ne_diag.n_interf_rb);
        } else if (nid == 6) {
            ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.35f, 1.0f), "① 核心数学公式 (Cholesky 白化 + PDS-MIMO):");
            ImGui::TextWrapped("   Cholesky 分解: R_nn = L·L^H  →  前向回代白化: H_w = L⁻¹·H_est,  y_w = L⁻¹·y  (白化后噪声协方差变为单位阵 I!)");
            ImGui::TextWrapped("   增广 Givens QR: [H_w; I] → R  →  MMSE: ŝ = R⁻¹·z   或   RML 球形树搜索: min ||z - R·s||² - ||s||²");
            ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.65f, 1.0f), "② 物理意义与学习理解:");
            ImGui::TextWrapped("   乘以 L⁻¹ 在几何上把倾斜的色噪声误差椭圆拉伸还原为各向同性的单位圆，使干扰方向的等效噪声被压制（IRC 增益）。随后通过 QR 分解解耦多流空间干扰；当 κ(H)=σ1/σ2 很大时，两流高度相关，信道病态，应通过闭环 RI 指示降秩为单流。");
            ImGui::TextColored(ImVec4(0.55f, 0.85f, 1.0f, 1.0f), "③ 当前 Slot 真实数据流:");
            ImGui::TextWrapped("   L00=%.4f, L11=%.4f | SVD σ1=%.3f, σ2=%.3f, κ(H)=%.2f | 均衡后 SINR=%.2f dB, EVM=%.2f%% | 闭环 CQI=%d, RI=%d",
                               g_nr.chol_l00, g_nr.chol_l11, g_nr.singular_s1, g_nr.singular_s2, g_nr.mimo_cond_num,
                               g_nr.post_sinr_db, g_nr.evm_pct, g_nr.csi_cqi, g_nr.csi_ri);
        } else if (nid == 7) {
            ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.35f, 1.0f), "① 核心数学公式 (3GPP Gray-QAM 分段线性折叠 LLR):");
            ImGui::TextWrapped("   λ_0 = Re(e_eq)/(α·c),  λ_j = -|λ_{j-1}| + (e_bound >> (j-1))   →   LLR_j = (4·α²·c² / σ_eff²) · λ_j");
            ImGui::TextWrapped("   定点 S(8,3) 量化: 步长 0.125, 范围 [-16.0, +15.875]   →   Gold 解扰: LLR_descr = (1 - 2·c_gold) · LLR");
            ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.65f, 1.0f), "② 物理意义与学习理解:");
            ImGui::TextWrapped("   软解调不直接输出 0/1 硬判决，而是输出对数似然比 LLR（正值偏向 0，负值偏向 1，绝对值越大越确信）。利用 3GPP 嵌套 Gray 映射的对称性，硬件只需反复取绝对值和减门限（折叠），即可免去 256QAM 256 次欧氏距离搜索。");
            ImGui::TextColored(ImVec4(0.55f, 0.85f, 1.0f, 1.0f), "③ 当前 Slot 真实数据流:");
            ImGui::TextWrapped("   调制阶数 Qm=%d | LLR 范围 [%.2f, %.2f] | 均绝对值=%.2f | 定点截断率=%.2f%%",
                               g_nr.qm, g_nr.llr_min, g_nr.llr_max, g_nr.llr_mean_abs, g_nr.llr_clip_pct);
        } else if (nid == 8) {
            ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.35f, 1.0f), "① 核心数学公式 (HARQ-IR + 5G NR LDPC 分层 OMS):");
            ImGui::TextWrapped("   HARQ-IR 软合并: LLR_buf[idx] += LLR_new  (RV 序列 {0, 2, 3, 1})");
            ImGui::TextWrapped("   Layered OMS: c2v = sgn · max(0, min_excl - offset),  APP[v] ← APP[v] + (c2v_new - c2v_old)");
            ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.65f, 1.0f), "② 物理意义与学习理解:");
            ImGui::TextWrapped("   当单次传输译码失败（CRC 报错）时，HARQ-IR 重传发送新的冗余校验位并与缓存软比特叠加，等效码率不断降低、能量不断累积。LDPC 译码器通过分层最小和迭代消除校验伴随式，最终由 CB 级 CRC24B 和 TB 级 CRC16/24A 给出权威判决。");
            ImGui::TextColored(ImVec4(0.55f, 0.85f, 1.0f, 1.0f), "③ 当前 Slot 真实数据流:");
            ImGui::TextWrapped("   TBS=%d bits | BG%d Zc=%d C=%d | 实际传输=%d 次 | LDPC 均迭代=%.1f | 误比特=%d | 吞吐=%.2f Mbps | TB CRC=%s",
                               g_nr.tbs, g_nr.bg, g_nr.zc, g_nr.n_cb, g_nr.tx_used, g_nr.avg_iters,
                               g_nr.bit_errors, g_nr.throughput_mbps, g_nr.crc_ok ? "PASS" : "FAIL");
        } else {
            ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.35f, 1.0f), "① 核心数学公式 (NR PDCCH 独立控制信道):");
            ImGui::TextWrapped("   搜索空间哈希 Y_p = (A · Y_{p-1}) mod 65537  →  CTP-MIMO 1-Port IRC  →  Candi-SNR 早停 (强场 SNR>18dB)");
            ImGui::TextWrapped("   Polar 编码 x = u·G_N (N=256) + 32 子块交织 POLAR_PC  →  SC 递归译码  →  CRC24C(RNTI) + 重编码 FA Checker (IBC)");
            ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.65f, 1.0f), "② 物理意义与学习理解:");
            ImGui::TextWrapped("   PDCCH 承载下行调度控制信息 DCI（决定 UE 去哪里解 PDSCH）。盲检时 UE 要尝试几十个候选位置，通过非重叠 CCE 缓存和 Candi-SNR 早停可大幅省电；译码后用重编码 FA Checker 统计符号不一致比特数 IBC，防止噪声触发假 CRC 通过（虚警）。");
            ImGui::TextColored(ImVec4(0.55f, 0.85f, 1.0f, 1.0f), "③ 当前 Slot 真实数据流:");
            ImGui::TextWrapped("   Polar N=%d (模式=%d) | 早停触发=%s (分支=%d) | FA 不一致比特 IBC=%d | DCI 误比特=%d | CRC24C=%s",
                               g_nr.pdcch_polar_N, g_nr.pdcch_polar_mode,
                               g_nr.pdcch_et_triggered ? "是" : "否", g_nr.pdcch_et_branch,
                               g_nr.pdcch_fa_ibc, g_nr.pdcch_bit_errors, g_nr.pdcch_crc_ok ? "PASS" : "FAIL");
        }
        ImGui::EndChild();
    }
    ImGui::End();
}

#endif /* EM3D_TEACHING_PANELS_HPP */

