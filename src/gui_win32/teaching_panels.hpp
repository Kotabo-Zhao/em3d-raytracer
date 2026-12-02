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


/* ==================== 全链路 9 环节 LaTeX 公式、正交蛇形数据流与互动教学课堂 ==================== */
static bool  g_flow_auto_play = false;
static float g_flow_auto_acc  = 0.0f;
static int   g_quiz_ans[10]   = { -1,-1,-1,-1,-1,-1,-1,-1,-1,-1 };

static void draw_pipeline_flow_window() {
    if (!g_show_flow_map) return;
    ImGui::SetNextWindowSize(ImVec2(S(1180.0f), S(820.0f)), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("5G NR 交互式教学课堂 · 全链路正交数据流与 LaTeX 公式推演", &g_show_flow_map, ImGuiWindowFlags_NoCollapse)) {
        if (ImGui::Button("◀ 上一步", ImVec2(S(82), S(26)))) { g_flow_sel_node = (g_flow_sel_node > 1) ? (g_flow_sel_node - 1) : 9; g_flow_auto_play = false; }
        ImGui::SameLine();
        if (ImGui::Button("下一步 ▶", ImVec2(S(82), S(26)))) { g_flow_sel_node = (g_flow_sel_node < 9) ? (g_flow_sel_node + 1) : 1; g_flow_auto_play = false; }
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Button, g_flow_auto_play ? ImVec4(0.86f, 0.35f, 0.18f, 1.0f) : ImVec4(0.08f, 0.56f, 0.42f, 1.0f));
        if (ImGui::Button(g_flow_auto_play ? "⏸ 停止自动讲解" : "▶ 自动走查全链路", ImVec2(S(132), S(26)))) g_flow_auto_play = !g_flow_auto_play;
        ImGui::PopStyleColor();
        ImGui::SameLine();
        ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f), "当前学习进度: 第 %d / 9 环节", g_flow_sel_node);
        ImGui::SameLine();
        ImGui::TextDisabled("  |  点击下方正交数据流图中的任意模块，查看 LaTeX 排版公式、对照破坏实验与随堂测验");

        if (g_flow_auto_play) {
            g_flow_auto_acc += ImGui::GetIO().DeltaTime;
            if (g_flow_auto_acc >= 3.5f) {
                g_flow_auto_acc = 0.0f;
                g_flow_sel_node = (g_flow_sel_node < 9) ? (g_flow_sel_node + 1) : 1;
            }
        }
        ImGui::Separator();

        struct FlowCard {
            int id;
            int grid_r, grid_c;
            const char *title;
            const char *io_tag;
            const char *mini_tex;
            char live_val[84];
            ImU32 accent;
        };
        FlowCard cards[9] = {
            { 1, 0, 0, "1. TX 编码与 Gray-QAM 调制", "\\mathrm{Bits} \\to \\mathbb{C}^{2\\times 1}", "s = \\mathrm{GrayQAM}(\\mathrm{LDPC}(b) \\oplus c)", "", IM_COL32(56, 189, 248, 255) },
            { 2, 0, 1, "2. 3D 射线追踪多径信道",     "\\mathbb{C} \\to \\mathbf{H}_{\\mathrm{true}}(f_k)", "H(f_k) = \\sum_l a_l\\,e^{-j2\\pi f_k \\Delta\\tau_l}", "", IM_COL32(34, 211, 238, 255) },
            { 3, 0, 2, "3. RF/ADC & 两级同步",       "\\mathrm{TD+CP} \\to \\mathbf{y}_{\\mathrm{sync}}", "\\Lambda(d) = \\frac{|\\gamma|}{\\Phi},\\; \\hat{\\Delta f},\\; \\hat{\\Delta\\tau}", "", IM_COL32(251, 191, 36, 255) },
            { 4, 1, 2, "4. RAWCE & 2D 频/时域 CE",   "\\mathbf{y}_{\\mathrm{pil}} \\to \\mathbf{H}_{\\mathrm{2D}}(l,k)", "\\mathbf{w}_f = (\\mathbf{R}_{pp} + \\sigma_n^2 \\mathbf{I})^{-1}\\mathbf{r}_{kp}", "", IM_COL32(52, 211, 153, 255) },
            { 5, 1, 1, "5. Fused NE 色噪协方差",     "\\mathbf{e}_{\\mathrm{pil}} \\to \\mathbf{R}_{nn}", "\\mathbf{R}_{nn} = \\mathbb{E}[\\mathbf{e}\\mathbf{e}^H],\\; \\rho_{\\mathrm{off}}", "", IM_COL32(248, 113, 113, 255) },
            { 6, 1, 0, "6. Cholesky 白化 & MIMO",    "\\mathbf{R}_{nn},\\mathbf{H}_{\\mathrm{2D}} \\to \\hat{s}(k)", "\\mathbf{L}\\mathbf{L}^H = \\mathbf{R}_{nn},\\; \\mathbf{H}_w = \\mathbf{L}^{-1}\\mathbf{H}", "", IM_COL32(192, 132, 252, 255) },
            { 7, 2, 0, "7. Gray-QAM 折叠 LLR",       "\\hat{s}(k) \\to \\mathrm{LLR}_{S(8,3)}", "\\lambda_j = -|\\lambda_{j-1}| + \\mathrm{thr}_j", "", IM_COL32(45, 212, 191, 255) },
            { 8, 2, 1, "8. HARQ-IR & LDPC 译码",     "\\mathrm{LLR} \\to \\mathrm{CRC24A/B}", "\\mathrm{APP} \\leftarrow \\mathrm{APP} + \\Delta c_{2v}", "", IM_COL32(74, 222, 128, 255) },
            { 9, 2, 2, "9. 闭环 CSI/PMI & PDCCH",    "\\mathrm{SINR} \\to \\mathrm{CQI/RI/PMI}", "\\mathbf{H}_{\\mathrm{eff}} = \\mathbf{H}\\mathbf{W}_{\\mathrm{PMI}},\\; \\mathrm{CRC24C}", "", IM_COL32(244, 114, 182, 255) }
        };
        snprintf(cards[0].live_val, sizeof(cards[0].live_val), "TBS=%db | MCS%d (Qm=%d) | PMI=%s", g_nr.tbs, g_nrcfg.mcs, g_nr.qm, g_nrcfg.pmi_precoding_en ? "开" : "关");
        snprintf(cards[1].live_val, sizeof(cards[1].live_val), "%d径 (%s) | %.1fdBm | τ_rms=%.0fns", g_has_probe ? g_probe.n : 0, (g_has_probe && g_cst.has_los) ? "LOS" : "NLOS", (g_has_probe && isfinite(g_probe.total_dbm)) ? g_probe.total_dbm : -140.0, g_has_probe ? g_cst.rms_delay_ns : 0.0f);
        snprintf(cards[2].live_val, sizeof(cards[2].live_val), "ΔCFO=%+.1fHz | ΔSTO=%+.2f | SQNR=%.0fdB", g_nr.cfo_res_hz, g_nr.sto_res_samp, g_nr.adc_sqnr_db);
        snprintf(cards[3].live_val, sizeof(cards[3].live_val), "NMSE=%.1fdB | w_f0=%.2f | w_t=%.2f/%.2f", g_nr.ce_mse_db, g_nr.ce_w_n > 0 ? g_nr.ce_w_lmmse[g_nr.ce_w_n/2] : 0.0f, g_nr.ce_wt_d0[6], g_nr.ce_wt_d1[6]);
        snprintf(cards[4].live_val, sizeof(cards[4].live_val), "R00=%.4f | ρ_off=%.2f | 受扰RB=%d", g_nr.ne_rn00, g_nr.ne_rho_off, g_nr.ne_diag.n_interf_rb);
        snprintf(cards[5].live_val, sizeof(cards[5].live_val), "L00=%.3f | κ(H)=%.2f | SINR=%.1fdB", g_nr.chol_l00, g_nr.mimo_cond_num, g_nr.post_sinr_db);
        snprintf(cards[6].live_val, sizeof(cards[6].live_val), "均|LLR|=%.2f | 截断=%.1f%% | EVM=%.1f%%", g_nr.llr_mean_abs, g_nr.llr_clip_pct, g_nr.evm_pct);
        snprintf(cards[7].live_val, sizeof(cards[7].live_val), "BG%d Z%d | %d次HARQ | %s", g_nr.bg, g_nr.zc, g_nr.tx_used, g_nr.crc_ok ? "CRC PASS" : "CRC FAIL");
        snprintf(cards[8].live_val, sizeof(cards[8].live_val), "CQI=%d RI=%d PMI=%d | DCI %s", g_nr.csi_cqi, g_nr.csi_ri, g_nr.csi_pmi, g_nr.pdcch_crc_ok ? "PASS" : "FAIL");

        ImVec2 org = ImGui::GetCursorScreenPos();
        float avail_w = ImGui::GetContentRegionAvail().x;
        float canvas_h = S(356.0f);
        ImDrawList *dl = ImGui::GetWindowDrawList();
        dl->AddRectFilled(org, ImVec2(org.x + avail_w, org.y + canvas_h), IM_COL32(7, 11, 20, 245), S(8.0f));
        dl->AddRect(org, ImVec2(org.x + avail_w, org.y + canvas_h), IM_COL32(36, 56, 90, 210), S(8.0f));

        float lane_top = org.y + S(26.0f);
        float lane_h   = (canvas_h - S(38.0f)) / 3.0f;
        const char *lane_lbl[3] = {
            "阶段 A · 发射、3D 传播与前端两级同步 (左 → 右)",
            "阶段 B · 导频解扰、2D 信道估计与空间白化均衡 (右 → 左)",
            "阶段 C · 软解调、HARQ/LDPC 译码与闭环 CSI/PMI 反馈 (左 → 右)"
        };
        ImU32 lane_bg[3] = { IM_COL32(14, 24, 42, 110), IM_COL32(18, 22, 44, 110), IM_COL32(12, 28, 36, 110) };
        for (int r = 0; r < 3; r++) {
            float y0 = lane_top + r * lane_h + S(2.0f);
            float y1 = lane_top + (r + 1) * lane_h - S(4.0f);
            dl->AddRectFilled(ImVec2(org.x + S(10), y0), ImVec2(org.x + avail_w - S(10), y1), lane_bg[r], S(6.0f));
            dl->AddText(ImVec2(org.x + S(18), y0 + S(3.0f)), IM_COL32(130, 165, 205, 185), lane_lbl[r]);
        }

        float pad_l = S(42.0f), pad_r = S(48.0f), gap_x = S(46.0f);
        float cw = (avail_w - pad_l - pad_r - 2.0f * gap_x) / 3.0f;
        float ch = lane_h - S(28.0f);
        ImVec2 cpos[9];
        for (int i = 0; i < 9; i++) {
            float x = org.x + pad_l + cards[i].grid_c * (cw + gap_x);
            float y = lane_top + cards[i].grid_r * lane_h + S(20.0f);
            cpos[i] = ImVec2(x, y);
        }

        auto draw_ortho_bus = [&](const ImVec2 *pts, int npts, const char *lbl, ImU32 col, bool hi, float phase_off) {
            float thick = hi ? 2.6f : 1.7f;
            for (int i = 0; i + 1 < npts; i++) dl->AddLine(pts[i], pts[i + 1], col, thick);
            ImVec2 b = pts[npts - 1], a = pts[npts - 2];
            float ang = atan2f(b.y - a.y, b.x - a.x), al = S(7.5f);
            dl->AddTriangleFilled(b, ImVec2(b.x - al*cosf(ang - 0.45f), b.y - al*sinf(ang - 0.45f)),
                                     ImVec2(b.x - al*cosf(ang + 0.45f), b.y - al*sinf(ang + 0.45f)), col);
            float tot = 0.0f;
            for (int i = 0; i + 1 < npts; i++) tot += hypotf(pts[i + 1].x - pts[i].x, pts[i + 1].y - pts[i].y);
            float dist = fmodf(g_time * (g_live_sim ? 1.35f : 0.45f) + phase_off, 1.0f) * tot;
            float acc = 0.0f;
            for (int i = 0; i + 1 < npts; i++) {
                float seg = hypotf(pts[i + 1].x - pts[i].x, pts[i + 1].y - pts[i].y);
                if (acc + seg >= dist && seg > 1e-4f) {
                    float t = (dist - acc) / seg;
                    ImVec2 dot(pts[i].x + (pts[i + 1].x - pts[i].x) * t, pts[i].y + (pts[i + 1].y - pts[i].y) * t);
                    dl->AddCircleFilled(dot, S(hi ? 4.2f : 3.2f), IM_COL32(255, 255, 255, 240));
                    break;
                }
                acc += seg;
            }
            if (lbl && lbl[0]) {
                ImVec2 mid((pts[0].x + pts[npts - 1].x) * 0.5f, (pts[0].y + pts[npts - 1].y) * 0.5f - S(10.0f));
                latex_math::Metrics lm = latex_math::measure_tex(lbl, S(12.5f), true);
                latex_math::draw_tex_at(dl, mid.x - lm.w * 0.5f, mid.y, S(12.5f), IM_COL32(205, 228, 250, 235), lbl, true);
            }
        };

        {
            ImVec2 b12[2] = { ImVec2(cpos[0].x + cw, cpos[0].y + ch*0.5f), ImVec2(cpos[1].x, cpos[1].y + ch*0.5f) };
            draw_ortho_bus(b12, 2, "s(k)", IM_COL32(56, 189, 248, 220), g_flow_sel_node==1||g_flow_sel_node==2, 0.0f);

            ImVec2 b23[2] = { ImVec2(cpos[1].x + cw, cpos[1].y + ch*0.5f), ImVec2(cpos[2].x, cpos[2].y + ch*0.5f) };
            draw_ortho_bus(b23, 2, R"(\mathbf{H}_{\mathrm{true}})", IM_COL32(34, 211, 238, 220), g_flow_sel_node==2||g_flow_sel_node==3, 0.12f);

            float rx_bus = cpos[2].x + cw + S(18.0f);
            ImVec2 b34[4] = {
                ImVec2(cpos[2].x + cw, cpos[2].y + ch*0.5f),
                ImVec2(rx_bus, cpos[2].y + ch*0.5f),
                ImVec2(rx_bus, cpos[3].y + ch*0.5f),
                ImVec2(cpos[3].x + cw, cpos[3].y + ch*0.5f)
            };
            draw_ortho_bus(b34, 4, "", IM_COL32(251, 191, 36, 220), g_flow_sel_node==3||g_flow_sel_node==4, 0.25f);

            ImVec2 b45[2] = { ImVec2(cpos[3].x, cpos[3].y + ch*0.5f), ImVec2(cpos[4].x + cw, cpos[4].y + ch*0.5f) };
            draw_ortho_bus(b45, 2, R"(\mathbf{e}_{\mathrm{pil}})", IM_COL32(52, 211, 153, 220), g_flow_sel_node==4||g_flow_sel_node==5, 0.37f);

            ImVec2 b56[2] = { ImVec2(cpos[4].x, cpos[4].y + ch*0.5f), ImVec2(cpos[5].x + cw, cpos[5].y + ch*0.5f) };
            draw_ortho_bus(b56, 2, R"(\mathbf{R}_{nn})", IM_COL32(248, 113, 113, 220), g_flow_sel_node==5||g_flow_sel_node==6, 0.50f);

            float lx_bus = cpos[5].x - S(18.0f);
            ImVec2 b67[4] = {
                ImVec2(cpos[5].x, cpos[5].y + ch*0.5f),
                ImVec2(lx_bus, cpos[5].y + ch*0.5f),
                ImVec2(lx_bus, cpos[6].y + ch*0.5f),
                ImVec2(cpos[6].x, cpos[6].y + ch*0.5f)
            };
            draw_ortho_bus(b67, 4, "", IM_COL32(192, 132, 252, 220), g_flow_sel_node==6||g_flow_sel_node==7, 0.62f);

            ImVec2 b78[2] = { ImVec2(cpos[6].x + cw, cpos[6].y + ch*0.5f), ImVec2(cpos[7].x, cpos[7].y + ch*0.5f) };
            draw_ortho_bus(b78, 2, "LLR", IM_COL32(45, 212, 191, 220), g_flow_sel_node==7||g_flow_sel_node==8, 0.75f);

            ImVec2 b89[2] = { ImVec2(cpos[7].x + cw, cpos[7].y + ch*0.5f), ImVec2(cpos[8].x, cpos[8].y + ch*0.5f) };
            draw_ortho_bus(b89, 2, "CRC/SINR", IM_COL32(74, 222, 128, 220), g_flow_sel_node==8||g_flow_sel_node==9, 0.87f);

            float fb_rx = org.x + avail_w - S(12.0f);
            float fb_ty = org.y + S(12.0f);
            ImVec2 fb[5] = {
                ImVec2(cpos[8].x + cw, cpos[8].y + ch*0.5f),
                ImVec2(fb_rx, cpos[8].y + ch*0.5f),
                ImVec2(fb_rx, fb_ty),
                ImVec2(cpos[0].x + cw*0.5f, fb_ty),
                ImVec2(cpos[0].x + cw*0.5f, cpos[0].y)
            };
            draw_ortho_bus(fb, 5, "", IM_COL32(244, 114, 182, 185), g_flow_sel_node==9||g_flow_sel_node==1, 0.95f);
            dl->AddText(ImVec2(org.x + avail_w * 0.42f, fb_ty - S(7.0f)), IM_COL32(244, 150, 200, 235),
                        "◀━━ 闭环反馈总线: CQI / RI / PMI 预编码矩阵 W ━━");
        }

        ImVec2 mpos = ImGui::GetMousePos();
        for (int i = 0; i < 9; i++) {
            ImVec2 p0 = cpos[i], p1(p0.x + cw, p0.y + ch);
            bool hov = (mpos.x >= p0.x && mpos.x <= p1.x && mpos.y >= p0.y && mpos.y <= p1.y && ImGui::IsWindowHovered());
            bool sel = (g_flow_sel_node == cards[i].id);
            if (hov && ImGui::IsMouseClicked(0)) { g_flow_sel_node = cards[i].id; g_flow_auto_play = false; }

            ImU32 bg = sel ? IM_COL32(22, 46, 78, 250) : (hov ? IM_COL32(16, 32, 56, 245) : IM_COL32(11, 18, 32, 242));
            dl->AddRectFilled(p0, p1, bg, S(7.0f));
            dl->AddRect(p0, p1, sel ? cards[i].accent : IM_COL32(52, 78, 120, 195), S(7.0f), 0, sel ? 2.4f : 1.1f);
            dl->AddRectFilled(ImVec2(p0.x + 1.0f, p0.y + S(5)), ImVec2(p0.x + S(4.5f), p1.y - S(5)), cards[i].accent, S(2.0f));

            dl->AddText(ImVec2(p0.x + S(10), p0.y + S(4)), cards[i].accent, cards[i].title);
            latex_math::Metrics iom = latex_math::measure_tex(cards[i].io_tag, S(12.5f), true);
            if (iom.w < cw * 0.46f) latex_math::draw_tex_at(dl, p1.x - iom.w - S(8), p0.y + S(11), S(12.5f), IM_COL32(160, 188, 222, 225), cards[i].io_tag, true);
            latex_math::draw_tex_at(dl, p0.x + S(10), p0.y + S(36), S(14.5f), IM_COL32(236, 244, 255, 248), cards[i].mini_tex, true);
            dl->AddText(ImVec2(p0.x + S(10), p0.y + ch - S(19)), IM_COL32(125, 235, 195, 240), cards[i].live_val);
        }
        ImGui::Dummy(ImVec2(avail_w, canvas_h + S(6.0f)));

        ImGui::BeginChild("##FlowDetailCard", ImVec2(-1, -1), true);
        int nid = g_flow_sel_node;
        if (nid < 1 || nid > 9) nid = 1;

        ImGui::TextColored(ImVec4(0.30f, 0.92f, 1.0f, 1.0f), "【第 %d 环节深度精讲】%s", nid, cards[nid - 1].title);
        ImGui::SameLine();
        if (ImGui::SmallButton("打开单子载波数值透视")) g_show_sc_probe = true;
        ImGui::SameLine();
        if (ImGui::SmallButton("打开分析实验室图表")) g_show_teach_lab = true;
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.76f, 0.34f, 0.14f, 1.0f));
        if (nid == 2 && ImGui::SmallButton("对照实验: 关闭首径同步(看相位卷绕)")) { capture_ghost_h(); g_nrcfg.remove_tau0 = 0; start_nr(); }
        else if (nid == 3 && ImGui::SmallButton("对照实验: 关闭CFO/STO补偿(看星座发散)")) { g_nrcfg.cfo_hz = 450.0; g_nrcfg.sto_samples = 3.5; g_nrcfg.cfo_comp_en = 0; g_nrcfg.sto_comp_en = 0; start_nr(); }
        else if (nid == 4 && ImGui::SmallButton("对照实验: 退化为 LS-Linear (看 NMSE 恶化)")) { g_nrcfg.ce_mode = NR_CE_LS_LINEAR; start_nr(); }
        else if (nid == 5 && ImGui::SmallButton("对照实验: 注入12dB色噪+关IRC (看雪崩)")) { g_nrcfg.interf_inr_db = 12.0; g_nrcfg.interf_rb_start = 4; g_nrcfg.interf_rb_count = 4; g_nrcfg.mrc_en = 1; start_nr(); }
        else if (nid == 6 && ImGui::SmallButton("对照实验: 开启 3GPP Type I PMI 预编码")) { g_nrcfg.pmi_precoding_en = 1; if (g_nrcfg.n_rx < 2) g_nrcfg.n_rx = 2; start_nr(); }
        else if (nid == 7 && ImGui::SmallButton("对照实验: 切换 Q4 定点(看 LLR 截断)")) { g_nrcfg.ldpc_q_bits = 4; g_nrcfg.ldpc_q_frac = 1; g_nrcfg.llr_s8_3 = 1; start_nr(); }
        else if (nid == 8 && ImGui::SmallButton("对照实验: 低SNR开启 HARQ-IR 4次救活")) { g_nrcfg.snr_from_rt3 = 0; g_nrcfg.snr_db = 3.5; g_nrcfg.mcs = 6; g_nrcfg.harq_mode = NR_HARQ_IR; g_nrcfg.max_retx = 4; start_nr(); }
        else if ((nid == 1 || nid == 9) && ImGui::SmallButton("对照实验: 切换 256QAM 高阶调制")) { g_nrcfg.mcs_table = 1; g_nrcfg.mcs = 24; g_nrcfg.snr_db = 22.0; start_nr(); }
        ImGui::PopStyleColor();
        ImGui::SameLine();
        if (ImGui::SmallButton("恢复标准配置")) {
            g_nrcfg.remove_tau0 = 1; g_nrcfg.cfo_comp_en = 1; g_nrcfg.sto_comp_en = 1; g_nrcfg.sto_samples = 0.0;
            g_nrcfg.ce_mode = NR_CE_LMMSE; g_nrcfg.mrc_en = 0; g_nrcfg.ldpc_q_bits = 6; g_nrcfg.adc_bits = 12; g_nrcfg.snr_from_rt3 = 1; start_nr();
        }
        ImGui::Separator();

        ImGui::Columns(2, "##FlowSplit", true);
        char lv1[96], lv2[96];

        if (nid == 1) {
            snprintf(lv1, sizeof(lv1), "TBS=%d bits, BG%d (Zc=%d, C=%d)", g_nr.tbs, g_nr.bg, g_nr.zc, g_nr.n_cb);
            draw_latex_eq_box("(1a)", "c_{\\mathrm{scram}}(i) = \\left(b_{\\mathrm{RM}}(i) + c_{\\mathrm{Gold}}(i)\\right) \\bmod 2", lv1);
            snprintf(lv2, sizeof(lv2), "Qm=%d, R=%.3f, PMI=%s", g_nr.qm, g_nr.code_rate, g_nrcfg.pmi_precoding_en ? "W_PMI" : "I");
            draw_latex_eq_box("(1b)", "s(k) = \\frac{1}{\\sqrt{E_{\\mathrm{QAM}}}} \\left(I_{\\mathrm{Gray}} + j\\,Q_{\\mathrm{Gray}}\\right)", lv2);
            ImGui::TextWrapped("通俗理解：发射端先给传输块加上 CRC 检错码并做 5G NR LDPC 纠错编码，再通过 31 阶 Gold 伪随机序列加扰打散连 0/连 1，最后用 3GPP 嵌套 Gray 映射把每 Qm 个比特映射到单位平均功率的 QAM 星座点。");
        } else if (nid == 2) {
            snprintf(lv1, sizeof(lv1), "%d 径 (%s), P_rx=%.1f dBm", g_has_probe ? g_probe.n : 0, (g_has_probe && g_cst.has_los) ? "LOS" : "NLOS", (g_has_probe && isfinite(g_probe.total_dbm)) ? g_probe.total_dbm : -140.0);
            draw_latex_eq_box("(2a)", "H_{r,t}(f_k) = \\sum_{l} a_l \\cdot g_{\\mathrm{XPol}} \\cdot e^{j\\phi_l - j2\\pi f_k(\\tau_l - \\tau_0)}", lv1);
            snprintf(lv2, sizeof(lv2), "τ_rms=%.1f ns → B_c=%.2f MHz", g_has_probe ? g_cst.rms_delay_ns : 0.0f, g_has_probe ? g_cst.coh_bw_mhz : 0.0f);
            draw_latex_eq_box("(2b)", "B_c \\approx \\frac{1}{5\\,\\tau_{\\mathrm{rms}}}", lv2);
            ImGui::TextWrapped("通俗理解：电磁波经直射、反射、透射、绕射和散射多条路径到达 UE。系统采用 3GPP TR 38.901 ±45° 双极化阵列模型，保证纯 LOS 下 2×2 MIMO 仍保持满秩，且实测接收功率直接决定链路 SNR。");
        } else if (nid == 3) {
            snprintf(lv1, sizeof(lv1), "CP峰[%d]=%.3f, 粗STO=%+.1f", g_nr.sto_cp_peak_idx, g_nr.cp_corr[g_nr.sto_cp_peak_idx >= 0 && g_nr.sto_cp_peak_idx < 64 ? g_nr.sto_cp_peak_idx : 28], g_nr.sto_coarse_samp);
            draw_latex_eq_box("(3a)", "\\Lambda(d) = \\frac{\\left|\\sum_m r[d+m]\\, r^*[d+m+N_{\\mathrm{fft}}]\\right|}{\\frac{1}{2}\\sum_m \\left(|r[d+m]|^2 + |r[d+m+N_{\\mathrm{fft}}]|^2\\right)}", lv1);
            snprintf(lv2, sizeof(lv2), "细CFO=%+.1fHz(残%+.1f) | 细STO=%+.2f", g_nr.cfo_fine_hz, g_nr.cfo_res_hz, g_nr.sto_fine_samp);
            draw_latex_eq_box("(3b)", "\\hat{f}_{\\mathrm{fine}} = \\frac{\\arg\\left(\\sum H_{\\mathrm{raw}}^{(l_1)} \\cdot H_{\\mathrm{raw}}^{(l_0)*}\\right)}{2\\pi \\cdot \\Delta T_{\\mathrm{DMRS}}}", lv2);
            ImGui::TextWrapped("通俗理解：晶振偏差+高速移动多普勒带来频偏 CFO（使 14 个符号相位持续旋转），采样偏差带来时偏 STO（使频域相位呈线性斜坡）。接收机先用时域循环前缀 CP 粗捕获并预补偿，再用双 DM-RS 导频精修，实现闭环零旋转。");
        } else if (nid == 4) {
            snprintf(lv1, sizeof(lv1), "NMSE=%.2f dB, τ_rms=%.1f ns", g_nr.ce_mse_db, g_nr.ce_tau_rms_est_ns);
            draw_latex_eq_box("(4a)", "\\mathbf{w}_f(k) = \\left(\\mathbf{R}_{pp} + \\sigma_n^2 \\mathbf{I}\\right)^{-1} \\mathbf{r}_{kp}", lv1);
            snprintf(lv2, sizeof(lv2), "w_t(l=6)=(%.3f, %.3f)", g_nr.ce_wt_d0[6], g_nr.ce_wt_d1[6]);
            draw_latex_eq_box("(4b)", "\\mathbf{H}_{\\mathrm{2D}}(l,k) = w_{t0}(l)\\,\\mathbf{H}_{\\mathrm{est}}^{(l_0)}(k) + w_{t1}(l)\\,\\mathbf{H}_{\\mathrm{est}}^{(l_1)}(k)", lv2);
            ImGui::TextWrapped("通俗理解：导频只在稀疏的偶数子载波和符号 l=2,11 上存在。先经 RAWCE 定点解扰 (×181>>8) 剥离已知导频，再在频域用 Wiener/LMMSE 权重同时完成降噪与插值，在时域用 Jakes 贝塞尔 J_0 权重内插出全部 14 个符号的精确信道。");
        } else if (nid == 5) {
            snprintf(lv1, sizeof(lv1), "ρ_off=%.3f, 受扰RB=%d", g_nr.ne_rho_off, g_nr.ne_diag.n_interf_rb);
            draw_latex_eq_box("(5a)", "\\mathbf{R}_{nn}(\\mathrm{RB}) = \\frac{c_{\\mathrm{comp}}}{N_{\\mathrm{pil}}} \\sum_{p} \\left(\\mathbf{H}_{\\mathrm{raw}} - \\mathbf{H}_{\\mathrm{est}}\\right)\\left(\\mathbf{H}_{\\mathrm{raw}} - \\mathbf{H}_{\\mathrm{est}}\\right)^H", lv1);
            char c00[24], c01[32], c10[32], c11[24];
            snprintf(c00, sizeof(c00), "%.4f", g_nr.ne_rn00);
            snprintf(c01, sizeof(c01), "%+.3f%+.3fj", g_nr.ne_rn01_re, g_nr.ne_rn01_im);
            snprintf(c10, sizeof(c10), "%+.3f%+.3fj", g_nr.ne_rn01_re, -g_nr.ne_rn01_im);
            snprintf(c11, sizeof(c11), "%.4f", g_nr.ne_rn11);
            draw_math_mat2("\\mathbf{R}_{nn}(\\mathrm{RB}_0) =", c00, c01, c10, c11);
            ImGui::TextWrapped("通俗理解：将含噪原始导频 H_raw 减去平滑后的 H_est 即可剥离信号、提取纯噪声+干扰残差。同频定向干扰会使非对角项 R_01 显著增大（色噪声），Fused NE 识别受扰 RB 并自动扩边，为下一级 IRC 白化提供精确协方差。");
        } else if (nid == 6) {
            snprintf(lv1, sizeof(lv1), "κ(H)=%.2f, SINR=%.2f dB", g_nr.mimo_cond_num, g_nr.post_sinr_db);
            draw_latex_eq_box("(6a)", "\\mathbf{R}_{nn} = \\mathbf{L}\\mathbf{L}^H \\Rightarrow \\mathbf{H}_w = \\mathbf{L}^{-1}\\mathbf{H}_{\\mathrm{2D}}, \\quad \\mathbf{y}_w = \\mathbf{L}^{-1}\\mathbf{y}", lv1);
            char l00[24], l10[32], l11[24];
            snprintf(l00, sizeof(l00), "%.4f", g_nr.chol_l00);
            snprintf(l10, sizeof(l10), "%+.3f%+.3fj", g_nr.chol_l10_re, g_nr.chol_l10_im);
            snprintf(l11, sizeof(l11), "%.4f", g_nr.chol_l11);
            draw_math_mat2("\\mathbf{L}_{\\mathrm{Chol}} =", l00, "0.0000", l10, l11);
            ImGui::TextWrapped("通俗理解：左乘 L^{-1} 在几何上把倾斜的色噪声误差椭圆拉伸还原为各向同性的单位圆（消除强定向干扰，即 IRC 增益）。随后通过增广 Givens QR 与 MMSE/RML 树搜索解耦多流空间干扰。");
        } else if (nid == 7) {
            snprintf(lv1, sizeof(lv1), "均|LLR|=%.2f, 截断=%.1f%%", g_nr.llr_mean_abs, g_nr.llr_clip_pct);
            draw_latex_eq_box("(7a)", "\\mathrm{LLR}_j = \\frac{4\\,\\alpha_{\\mathrm{eff}}^2\\,c^2}{\\sigma_{\\mathrm{eff}}^2} \\cdot \\lambda_j, \\quad \\lambda_j = -|\\lambda_{j-1}| + \\mathrm{thr}_j", lv1);
            draw_latex_eq_box("(7b)", "\\mathrm{LLR}_{\\mathrm{descr}} = (1 - 2\\,c_{\\mathrm{Gold}}) \\cdot \\Sat_{S(8,3)}(\\mathrm{LLR})");
            ImGui::TextWrapped("通俗理解：LLR > 0 表示更可能是比特 0，LLR < 0 表示更可能是比特 1，绝对值代表确信度。利用 3GPP Gray 映射对称性，硬件只需反复取绝对值加门限（折叠），无需暴力枚举 256 个星座点。");
        } else if (nid == 8) {
            snprintf(lv1, sizeof(lv1), "%d次HARQ | 均迭代=%.1f | %s", g_nr.tx_used, g_nr.avg_iters, g_nr.crc_ok ? "PASS" : "FAIL");
            draw_latex_eq_box("(8a)", "c_{2v}^{(\\mathrm{new})} = \\sgn \\cdot \\max\\left(0,\\; \\min_{v' \\ne v}|q_{v'}| - \\beta_{\\mathrm{off}}\\right)", lv1);
            draw_latex_eq_box("(8b)", "\\mathrm{APP}[v] \\leftarrow \\mathrm{APP}[v] + \\left(c_{2v}^{(\\mathrm{new})} - c_{2v}^{(\\mathrm{old})}\\right) \\quad (\\mathrm{RV} \\in \\{0,2,3,1\\})");
            ImGui::TextWrapped("通俗理解：HARQ-IR 重传把不同冗余版本的软 LLR 叠加到环形缓冲中，持续提升信噪比；分层 OMS LDPC 译码器逐行迭代消除校验伴随式，最终由 CB 级 CRC24B 和 TB 级 CRC16/24A 给出权威通过判决。");
        } else {
            snprintf(lv1, sizeof(lv1), "PMI=%d (+%.2f dB) | CQI=%d RI=%d", g_nr.csi_pmi, g_nr.csi_pmi_gain_db, g_nr.csi_cqi, g_nr.csi_ri);
            draw_latex_eq_box("(9a)", "\\mathbf{W}^* = \\arg\\max_{\\mathbf{W} \\in \\mathcal{C}_{\\mathrm{TypeI}}} \\log_2 \\det\\left(\\mathbf{I} + \\mathrm{SNR}\\cdot \\mathbf{W}^H \\mathbf{H}^H \\mathbf{H} \\mathbf{W}\\right)", lv1);
            snprintf(lv2, sizeof(lv2), "Polar N=%d, IBC=%d, DCI %s", g_nr.pdcch_polar_N, g_nr.pdcch_fa_ibc, g_nr.pdcch_crc_ok ? "PASS" : "FAIL");
            draw_latex_eq_box("(9b)", "Y_p = (A \\cdot Y_{p-1}) \\bmod 65537, \\quad \\mathbf{x} = \\mathbf{u}\\,\\mathbf{G}_N", lv2);
            ImGui::TextWrapped("通俗理解：UE 根据实测后均衡 SINR 与宽带 MIMO 信道计算 CQI/RI/PMI 反馈给基站，指导下一时隙自适应调制与波束预编码；同时独立解调 PDCCH 控制信道，通过 Candi-SNR 早停省电并用 FA Checker 防止虚警。");
        }

        ImGui::NextColumn();
        struct StageQuiz {
            const char *glossary;
            const char *q;
            const char *opt[3];
            int correct;
            const char *explain;
        };
        static const StageQuiz QUIZZES[9] = {
            { "TBS: 传输块比特数 | Qm: 调制阶数(2/4/6/8) | c_Gold: 31阶伪随机加扰序列",
              "为什么 3GPP 规定相邻 QAM 星座点必须采用 Gray 映射？",
              { "A. 让相邻星座点只相差 1 个比特，最小化误码时的误比特数", "B. 降低 OFDM 信号的峰均比 PAPR", "C. 消除多普勒频移" },
              0, "正确！高 SNR 下误判几乎只发生在最近邻星座点之间，Gray 映射保证 1 次符号错误只导致 1 个比特错误。" },
            { "τ_rms: 均方根时延扩展(ns) | B_c: 相干带宽(MHz) | g_XPol: ±45° 双极化耦合增益",
              "为什么真实 5G 基站和手机普遍采用 ±45° 双极化天线？",
              { "A. 即使在纯 LOS 直达单径下，两个正交极化通道也能维持 2×2 MIMO 满秩 (Rank-2)", "B. 为了减少天线数量", "C. 为了降低载波频率" },
              0, "正确！单极化 ULA 在纯 LOS 单径下会退化为 Rank-1 导致双流互相干扰崩溃；±45° 双极化在纯 LOS 下仍可稳定承载双流！" },
            { "Λ(d): van de Beek CP 相关度 | f̂_fine: 双 DM-RS 细频偏 | τ̂_fine: 细时偏",
              "为什么真实接收机要做「CP 粗同步 + DM-RS 细同步」两级架构？",
              { "A. CP 捕获范围大但精度受噪声限制，DM-RS 精度极高但无模糊范围窄，两级互补", "B. CP 只能估计时偏，完全不能估计频偏", "C. 为了增加芯片面积" },
              0, "正确！CP 自相关捕获范围可达 ±0.5 SCS，先把残余压入双 DM-RS 的无模糊区间，再由双 DM-RS 精修到几 Hz 精度。" },
            { "w_f: 频域 12-tap Wiener 权重 | w_t: 时域 Jakes-Wiener 权重 | J_0: 0阶贝塞尔函数",
              "在多径衰落与噪声并存时，Wiener/LMMSE 插值为什么优于 LS-Linear？",
              { "A. 计算量更小", "B. 利用信道频域/时域相关性与噪声方差联合最优滤波，同时实现降噪与非线性插值", "C. 不需要 DM-RS 导频" },
              1, "正确！LMMSE 权重 (R_pp + σ²I)^-1 r_kp 在低 SNR 自动加大平滑抑噪，在高 SNR 自动收窄主瓣保细节。" },
            { "R_nn: 2×2 空间噪声协方差矩阵 | ρ_off: 非对角空间相关度 | InterfRBSet: 受扰 RB 集合",
              "当存在定向同频邻区干扰时，噪声协方差矩阵 R_nn 的显著特征是什么？",
              { "A. 严格为对角阵 (R_01 = 0)", "B. 非对角元素 |R_01| 显著增大，空间相关系数 ρ_off > 0.25", "C. 对角元素全部变为负数" },
              1, "正确！定向干扰在多天线间具有确定的空间到达相位差，导致跨天线噪声高度相关（即色噪声）。" },
            { "L: Cholesky 下三角因子 | H_w: 白化等效信道 | κ(H): 信道矩阵条件数 σ1/σ2",
              "Cholesky 白化 (H_w = L^-1 H, y_w = L^-1 y) 在几何上完成了什么变换？",
              { "A. 把倾斜拉长的色噪声误差椭圆拉伸还原为各向同性的单位圆 I", "B. 把 2×2 MIMO 矩阵强制变成零矩阵", "C. 增大干扰功率" },
              0, "正确！白化后噪声协方差变为 L^-1 R_nn L^-H = I，使后续 MMSE/RML 均衡天然具备 IRC 干扰抑制零陷能力。" },
            { "LLR: 对数似然比 ln(P(b=0)/P(b=1)) | S(8,3): 8bit 含 3bit 小数定点量化",
              "为什么硬件解调器常用「分段线性折叠 LLR」替代标准 Max-Log-MAP 枚举？",
              { "A. 折叠法无需暴力枚举 256 个星座点，硬件面积极小且与精确 Max-Log-MAP 等价", "B. 折叠法输出的是硬比特 0/1", "C. 折叠法只在 QPSK 下有效" },
              0, "正确！3GPP 嵌套 Gray 映射具有递归对称性，折叠法硬件面积极小且与精确 Max-Log-MAP 数学等价。" },
            { "BG1/BG2: 5G NR LDPC 基图 | Zc: 提升因子 | RV: HARQ 冗余版本 {0,2,3,1}",
              "HARQ-IR (增量冗余) 相比 HARQ-CC (追赶合并) 的核心优势是什么？",
              { "A. 每次重传发送相同的比特", "B. 每次重传发送新的校验冗余位 (RV 0→2→3→1)，额外获得编码增益", "C. 不需要缓存 LLR" },
              1, "正确！HARQ-IR 在能量合并基础上进一步降低了等效码率，在中低 SNR 边缘场景下 BLER 显著优于 CC。" },
            { "W_PMI: 3GPP Type I 预编码矩阵 | CQI: 4-bit 信道质量指示 | IBC: FA 虚警不一致比特数",
              "PDCCH 译码通过 CRC24C 后，为什么基带芯片还要运行重编码 FA Checker？",
              { "A. 防止纯噪声盲检时因 24-bit CRC 偶然碰撞产生假阳性（虚警），统计 IBC 过滤伪通过", "B. 用于计算发射功率", "C. 用于生成 Gold 加扰序列" },
              0, "正确！盲检候选数量大，仅靠 CRC 在极低 SNR 下仍有虚警概率；重编码比对原始 LLR 符号不一致数 IBC 可有效剔除虚警。" }
        };
        const StageQuiz &qz = QUIZZES[nid - 1];
        ImGui::TextColored(ImVec4(0.95f, 0.82f, 0.35f, 1.0f), "【本环节符号词典】");
        ImGui::TextWrapped("%s", qz.glossary);
        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.65f, 1.0f), "【随堂互动小测验 · 3GPP / 芯片面试真题】");
        ImGui::TextWrapped("%s", qz.q);
        for (int o = 0; o < 3; o++) {
            bool chosen = (g_quiz_ans[nid] == o);
            if (chosen) {
                ImGui::PushStyleColor(ImGuiCol_Button, (o == qz.correct) ? ImVec4(0.08f, 0.58f, 0.36f, 1.0f) : ImVec4(0.75f, 0.22f, 0.25f, 1.0f));
            }
            if (ImGui::Button(qz.opt[o], ImVec2(-1, S(26.0f)))) g_quiz_ans[nid] = o;
            if (chosen) ImGui::PopStyleColor();
        }
        if (g_quiz_ans[nid] >= 0) {
            bool ok = (g_quiz_ans[nid] == qz.correct);
            ImGui::TextColored(ok ? ImVec4(0.25f, 0.95f, 0.58f, 1.0f) : ImVec4(1.0f, 0.45f, 0.38f, 1.0f),
                               "%s %s", ok ? "[回答正确]" : "[再想想看]", qz.explain);
        }
        ImGui::Columns(1);
        ImGui::EndChild();
    }
    ImGui::End();
}

#endif /* EM3D_TEACHING_PANELS_HPP */
