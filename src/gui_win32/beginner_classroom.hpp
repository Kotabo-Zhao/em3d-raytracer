/* beginner_classroom.hpp — 全链路 10 关零基础交互式教学模式
 * 每关包含: 物理直觉微沙盒 + 从头开始步进推导 + 每步通俗讲解 + 实时可调数值代入 + 完整 2×2 矩阵元素展开 + 追踪一个比特的一生
 */
#ifndef EM3D_BEGINNER_CLASSROOM_HPP
#define EM3D_BEGINNER_CLASSROOM_HPP

#include <math.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <algorithm>

static int   g_active_workspace = 0;    /* 0=3D工作台, 1=10关教学精讲, 2=实验室与扫频, 3=单子载波审计 */
static bool  g_show_flow_strip  = true; /* 在教学区顶部显示紧凑型正交数据流向图 */
static int   g_quest_idx       = 0;     /* 0..9 对应全链路第 1~10 关 */
static int   g_deriv_step[10]  = { 1, 1, 1, 1, 1, 1, 1, 1, 1, 1 };
static const int g_deriv_max[10] = { 4, 5, 4, 4, 4, 4, 5, 4, 4, 4 };

/* 各关卡交互可调数值参数 */
/* Q1: 发射与 ADC */
static int   g_sb_tx_b0        = 1;
static int   g_sb_tx_gold      = 1;
static int   g_sb_adc_b        = 8;
/* Q2: 多径与双极化 */
static float g_sb_d_m          = 40.0f;
static float g_sb_delta_d      = 12.0f;
static float g_sb_a1           = 0.65f;
static float g_sb_a2           = 0.45f;
static float g_sb_fk_mhz       = 4.0f;
static float g_sb_xpd_db       = 15.0f;
/* Q4: RAWCE & CDM2 */
static float g_sb_cdm_h0       = 0.85f;
static float g_sb_cdm_h1       = -0.50f;
static float g_sb_cdm_sto      = 0.0f;
/* Q5: Wiener/LMMSE */
static float g_sb_ce_rho       = 0.90f;
static float g_sb_ce_snr       = 10.0f;
/* Q6: Cholesky */
static float g_sb_morph_t      = 1.0f;
static bool  g_sb_morph_play   = false;
/* Q8: LLR & LDPC */
static float g_sb_pt_x         = 0.45f;
static float g_sb_pt_y         = 0.35f;
static float g_sb_sigma        = 0.25f;
static int   g_sb_bit_sel      = 1;
static float g_sb_q0           = -0.8f;
static float g_sb_q1           = +3.6f;
static float g_sb_q2           = +2.8f;

/* 渲染一步完整推导卡片: 标题 + 为什么这样推 + 2D LaTeX符号公式 + 绿色实时数值代入LaTeX盒 + 观察结论 */
static void draw_deriv_step_card(int step_no, const char *title, const char *why_explain,
                                 const char *sym_tex, const char *num_tex, const char *takeaway) {
    ImGui::PushID(step_no);
    ImGui::Spacing();
    ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f), "◆ 第 %d 步 · %s", step_no, title);
    ImGui::PushStyleColor(ImGuiCol_Text, g_dark_theme ? ImVec4(0.88f, 0.92f, 0.97f, 1.0f) : ImVec4(0.12f, 0.19f, 0.30f, 1.0f));
    ImGui::Indent(S(8.0f));
    ImGui::TextWrapped("%s", why_explain);
    ImGui::Unindent(S(8.0f));
    ImGui::PopStyleColor();
    ImGui::Spacing();

    char eq_id[16];
    snprintf(eq_id, sizeof(eq_id), "(S%d)", step_no);
    draw_latex_eq_box(eq_id, sym_tex, "");

    if (num_tex && num_tex[0]) {
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float box_w = std::max(S(240.0f), ImGui::GetContentRegionAvail().x);
        float fsz = S(17.0f);
        latex_math::Metrics m = latex_math::measure_tex(num_tex, fsz, false);
        float avail_w = box_w - S(76.0f);
        if (m.w > avail_w && m.w > 1.0f) {
            fsz *= std::max(0.72f, avail_w / m.w);
            m = latex_math::measure_tex(num_tex, fsz, false);
        }
        float pad_y = S(6.0f);
        float box_h = std::max(S(30.0f), m.asc + m.desc + pad_y * 2.0f);
        ImU32 bg = g_dark_theme ? IM_COL32(8, 30, 26, 235)  : IM_COL32(236, 252, 245, 255);
        ImU32 bd = g_dark_theme ? IM_COL32(22, 145, 102, 210) : IM_COL32(52, 180, 130, 220);
        ImU32 c_num = g_dark_theme ? IM_COL32(115, 252, 198, 255) : IM_COL32(8, 108, 68, 255);
        dl->AddRectFilled(p0, ImVec2(p0.x + box_w, p0.y + box_h), bg, S(5.0f));
        dl->AddRect(p0, ImVec2(p0.x + box_w, p0.y + box_h), bd, S(5.0f));
        dl->AddRectFilled(ImVec2(p0.x + 1.0f, p0.y + S(4)), ImVec2(p0.x + S(3.5f), p0.y + box_h - S(4)), IM_COL32(34, 211, 153, 240), S(2.0f));

        float axis_y = p0.y + pad_y + m.asc;
        dl->AddText(ImVec2(p0.x + S(10.0f), axis_y - ImGui::GetTextLineHeight() * 0.5f), IM_COL32(250, 204, 21, 245), "代入:");
        latex_math::draw_tex_at(dl, p0.x + S(48.0f), axis_y, fsz, c_num, num_tex, false);
        ImGui::Dummy(ImVec2(box_w, box_h + S(3.0f)));
    }

    if (takeaway && takeaway[0]) {
        ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.35f, 1.0f), "观察要点: %s", takeaway);
    }
    ImGui::Separator();
    ImGui::PopID();
}

#include "visual_diagrams.hpp"
#include "beginner_quests_extra.hpp"
#include "pipeline_inspector.hpp"

/* Q1 沙盒: OFDM 时域波形 + ADC B-bit 阶梯量化误差可视化 */
static void draw_sandbox_q1_tx_adc(float w, float h) {
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImU32 bg = g_dark_theme ? IM_COL32(9, 15, 27, 245) : IM_COL32(248, 251, 255, 255);
    ImU32 bd = g_dark_theme ? IM_COL32(42, 70, 110, 210) : IM_COL32(190, 206, 226, 255);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), bg, S(8.0f));
    dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), bd, S(8.0f));

    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(8)), IM_COL32(56, 189, 248, 255),
                "OFDM 时域连续波形(蓝) vs ADC 定点阶梯量化(黄) — 调低位宽 B 看量化台阶变粗!");
    float gx0 = p0.x + S(20), gx1 = p0.x + w - S(20);
    float gy0 = p0.y + S(36), gy1 = p0.y + h - S(34);
    float mid_y = 0.5f * (gy0 + gy1);
    dl->AddRect(ImVec2(gx0, gy0), ImVec2(gx1, gy1), IM_COL32(55, 80, 115, 160), S(4.0f));
    dl->AddLine(ImVec2(gx0, mid_y), ImVec2(gx1, mid_y), IM_COL32(70, 95, 130, 120));

    float levels = (float)(1 << (g_sb_adc_b - 1));
    ImVec2 raw_p[96], q_p[96];
    for (int i = 0; i < 96; i++) {
        float t = (float)i / 95.0f;
        float val = 0.52f * sinf(6.2831853f * 2.0f * t) + 0.30f * cosf(6.2831853f * 5.0f * t) + 0.16f * sinf(6.2831853f * 9.0f * t);
        float qv = clampf(roundf(val * levels) / levels, -1.0f, 1.0f);
        float x = gx0 + (gx1 - gx0) * t;
        raw_p[i] = ImVec2(x, mid_y - val * (gy1 - gy0) * 0.44f);
        q_p[i]   = ImVec2(x, mid_y - qv  * (gy1 - gy0) * 0.44f);
    }
    dl->AddPolyline(raw_p, 96, IM_COL32(56, 189, 248, 210), 0, 1.8f);
    dl->AddPolyline(q_p,   96, IM_COL32(251, 191, 36, 245), 0, 2.2f);

    float sqnr = 6.02f * (float)g_sb_adc_b + 1.76f;
    char info[128];
    snprintf(info, sizeof(info), "ADC 位宽 B=%d bit (共 %d 级台阶) → 理论 SQNR=%.1f dB | 全链路实测 PAPR=%.2f dB, ADC SQNR=%.1f dB",
             g_sb_adc_b, 1 << g_sb_adc_b, sqnr, g_nr.papr_db, g_nr.adc_sqnr_db);
    dl->AddText(ImVec2(gx0, gy1 + S(8)), g_sb_adc_b <= 5 ? IM_COL32(248, 113, 113, 255) : IM_COL32(74, 222, 128, 255), info);
    ImGui::Dummy(ImVec2(w, h + S(4.0f)));
}

/* Q2 沙盒: 两径复矢量旋转叠加 + 宽带频率选择性衰落 */
static void draw_sandbox_q2_multipath(float w, float h) {
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImU32 bg = g_dark_theme ? IM_COL32(9, 15, 27, 245) : IM_COL32(248, 251, 255, 255);
    ImU32 bd = g_dark_theme ? IM_COL32(42, 70, 110, 210) : IM_COL32(190, 206, 226, 255);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), bg, S(8.0f));
    dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), bd, S(8.0f));

    float split_x = p0.x + w * 0.42f;
    float cx = p0.x + (split_x - p0.x) * 0.5f;
    float cy = p0.y + h * 0.52f;
    float rad = std::min((split_x - p0.x) * 0.34f, h * 0.32f);

    float tau_ns = g_sb_delta_d / 0.299792458f;
    float phi = -6.2831853f * (g_sb_fk_mhz * 1e6f) * (tau_ns * 1e-9f);
    float norm_s = std::max(0.1f, g_sb_a1 + g_sb_a2);
    float a1 = g_sb_a1 / norm_s, a2 = g_sb_a2 / norm_s;
    ImVec2 v1(cx + rad * a1, cy);
    ImVec2 v2(v1.x + rad * a2 * cosf(phi), v1.y - rad * a2 * sinf(phi));

    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(8)), IM_COL32(80, 225, 250, 255), "① 复矢量叠加 (绿=a1, 黄=a2, 粉=合成H)");
    dl->AddCircle(ImVec2(cx, cy), rad * 0.98f, IM_COL32(60, 85, 118, 90), 40, 1.0f);
    dl->AddLine(ImVec2(cx - rad, cy), ImVec2(cx + rad, cy), IM_COL32(60, 85, 118, 90));
    dl->AddLine(ImVec2(cx, cy - rad), ImVec2(cx, cy + rad), IM_COL32(60, 85, 118, 90));
    dl->AddLine(ImVec2(cx, cy), v1, IM_COL32(52, 211, 153, 255), 2.6f);
    dl->AddLine(v1, v2, IM_COL32(251, 191, 36, 255), 2.6f);
    dl->AddLine(ImVec2(cx, cy), v2, IM_COL32(244, 114, 182, 255), 3.0f);
    dl->AddCircleFilled(v2, S(5.0f), IM_COL32(244, 114, 182, 255));

    float h_mag = hypotf(g_sb_a1 + g_sb_a2 * cosf(phi), g_sb_a2 * sinf(phi));
    char mtxt[96];
    snprintf(mtxt, sizeof(mtxt), "|H(f_k)| = %.3f (%s)", h_mag, h_mag < fabsf(g_sb_a1 - g_sb_a2) + 0.18f ? "反相深衰落!" : "同相增强");
    dl->AddText(ImVec2(p0.x + S(12), p0.y + h - S(24)), h_mag < fabsf(g_sb_a1 - g_sb_a2) + 0.18f ? IM_COL32(248, 113, 113, 255) : IM_COL32(74, 222, 128, 255), mtxt);

    float gx0 = split_x + S(16.0f), gx1 = p0.x + w - S(18.0f);
    float gy0 = p0.y + S(36.0f), gy1 = p0.y + h - S(34.0f);
    dl->AddText(ImVec2(gx0, p0.y + S(8)), IM_COL32(80, 225, 250, 255), "② 频域选择性衰落 |H(f)|");
    dl->AddRect(ImVec2(gx0, gy0), ImVec2(gx1, gy1), IM_COL32(55, 80, 115, 160), S(4.0f));
    ImVec2 pts[96];
    float ymax = std::max(0.5f, (g_sb_a1 + g_sb_a2) * 1.12f);
    for (int i = 0; i < 96; i++) {
        float fmhz = 24.0f * (float)i / 95.0f;
        float ph = -6.2831853f * (fmhz * 1e6f) * (tau_ns * 1e-9f);
        float mg = hypotf(g_sb_a1 + g_sb_a2 * cosf(ph), g_sb_a2 * sinf(ph));
        float ny = gy1 - (mg / ymax) * (gy1 - gy0);
        pts[i] = ImVec2(gx0 + (gx1 - gx0) * (float)i / 95.0f, std::max(gy0 + 2.0f, std::min(gy1 - 2.0f, ny)));
    }
    dl->AddPolyline(pts, 96, IM_COL32(56, 189, 248, 245), 0, 2.2f);
    float fx = gx0 + (gx1 - gx0) * (g_sb_fk_mhz / 24.0f);
    dl->AddLine(ImVec2(fx, gy0), ImVec2(fx, gy1), IM_COL32(244, 114, 182, 210), 1.8f);

    float p1 = g_sb_a1 * g_sb_a1, p2 = g_sb_a2 * g_sb_a2;
    float tau_rms = (p1 + p2 > 1e-6f) ? (sqrtf(p1 * p2) / (p1 + p2) * tau_ns) : 0.0f;
    float bc_mhz = (tau_rms > 0.5f) ? (1000.0f / (5.0f * tau_rms)) : 24.0f;
    char binfo[128];
    snprintf(binfo, sizeof(binfo), "Δτ=%.1fns → τ_rms=%.1fns → Bc=%.2fMHz | 3D实测: %d径 (%s)",
             tau_ns, tau_rms, bc_mhz, g_has_probe ? g_probe.n : 0, (g_has_probe && g_cst.has_los) ? "LOS" : "NLOS");
    dl->AddText(ImVec2(gx0, gy1 + S(8)), IM_COL32(205, 228, 250, 235), binfo);
    ImGui::Dummy(ImVec2(w, h + S(4.0f)));
}

/* Q3 沙盒: STO (频域斜坡) vs CFO (跨符号旋转) 并排几何对比 */
static void draw_sandbox_q3_sync(float w, float h) {
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImU32 bg = g_dark_theme ? IM_COL32(9, 15, 27, 245) : IM_COL32(248, 251, 255, 255);
    ImU32 bd = g_dark_theme ? IM_COL32(42, 70, 110, 210) : IM_COL32(190, 206, 226, 255);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), bg, S(8.0f));
    dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), bd, S(8.0f));

    float mid_x = p0.x + w * 0.50f;
    dl->AddLine(ImVec2(mid_x, p0.y + S(10)), ImVec2(mid_x, p0.y + h - S(10)), IM_COL32(50, 75, 110, 140));
    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(8)), IM_COL32(251, 191, 36, 255), "① 时偏 STO → 跨子载波线性斜坡");
    float res_sto = g_nrcfg.sto_comp_en ? (float)g_nr.sto_res_samp : (float)g_nrcfg.sto_samples;
    float sc_y = p0.y + h * 0.45f, r_arr = S(15.0f);
    for (int k = 0; k < 8; k++) {
        float ax = p0.x + S(28.0f) + k * ((mid_x - p0.x - S(56.0f)) / 7.0f);
        float ang = -0.32f * res_sto * (float)k;
        dl->AddCircle(ImVec2(ax, sc_y), r_arr, IM_COL32(60, 85, 120, 130), 20, 1.0f);
        dl->AddLine(ImVec2(ax, sc_y), ImVec2(ax + r_arr * 0.88f * cosf(ang), sc_y - r_arr * 0.88f * sinf(ang)),
                    fabsf(res_sto) < 0.35f ? IM_COL32(74, 222, 128, 255) : IM_COL32(251, 191, 36, 255), 2.4f);
    }
    char stot[96];
    snprintf(stot, sizeof(stot), "STO=%+.2f | 残余=%+.2f samp", g_nrcfg.sto_samples, res_sto);
    dl->AddText(ImVec2(p0.x + S(12), p0.y + h - S(24)), fabsf(res_sto) < 0.35f ? IM_COL32(74, 222, 128, 255) : IM_COL32(248, 113, 113, 255), stot);

    dl->AddText(ImVec2(mid_x + S(12), p0.y + S(8)), IM_COL32(56, 189, 248, 255), "② 频偏 CFO → 跨符号旋转 (实测星座)");
    float ccx = mid_x + (p0.x + w - mid_x) * 0.50f, ccy = p0.y + h * 0.50f;
    float crad = std::min((p0.x + w - mid_x) * 0.34f, h * 0.34f);
    dl->AddRect(ImVec2(ccx - crad, ccy - crad), ImVec2(ccx + crad, ccy + crad), IM_COL32(55, 80, 115, 160), S(4.0f));
    int n_pts = std::min(160, g_nr.n_const);
    for (int i = 0; i < n_pts; i++) {
        float px = ccx + clampf(g_nr.const_i[i] / 1.55f, -0.96f, 0.96f) * crad;
        float py = ccy - clampf(g_nr.const_q[i] / 1.55f, -0.96f, 0.96f) * crad;
        dl->AddCircleFilled(ImVec2(px, py), S(2.6f), g_nr.crc_ok ? IM_COL32(56, 220, 248, 215) : IM_COL32(251, 146, 60, 220));
    }
    char cfot[96];
    snprintf(cfot, sizeof(cfot), "CFO=%.0fHz | 残余=%+.1fHz | EVM=%.1f%%", g_nrcfg.cfo_hz, g_nr.cfo_res_hz, g_nr.evm_pct);
    dl->AddText(ImVec2(mid_x + S(12), p0.y + h - S(24)), fabs(g_nr.cfo_res_hz) < 25.0 ? IM_COL32(74, 222, 128, 255) : IM_COL32(248, 113, 113, 255), cfot);
    ImGui::Dummy(ImVec2(w, h + S(4.0f)));
}

/* Q4 沙盒: FD-CDM2 正交分离与大 STO 泄漏可视化 */
static void draw_sandbox_q4_cdm2(float w, float h) {
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImU32 bg = g_dark_theme ? IM_COL32(9, 15, 27, 245) : IM_COL32(248, 251, 255, 255);
    ImU32 bd = g_dark_theme ? IM_COL32(42, 70, 110, 210) : IM_COL32(190, 206, 226, 255);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), bg, S(8.0f));
    dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), bd, S(8.0f));

    /* 两相邻导频 (间隔2 SC) 在大 STO 下发生相对相位旋转 dphi = -2*pi*2*sto/256 */
    float dphi = -6.2831853f * 2.0f * g_sb_cdm_sto / 256.0f;
    Mc2 e_sto = { cosf(dphi), sinf(dphi) };
    Mc2 d0 = { g_sb_cdm_h0 + g_sb_cdm_h1, 0.0f };
    Mc2 d1 = mc_mul({ g_sb_cdm_h0 - g_sb_cdm_h1, 0.0f }, e_sto);
    Mc2 p0_est = { 0.5f * (d0.re + d1.re), 0.5f * (d0.im + d1.im) };
    Mc2 p1_est = { 0.5f * (d0.re - d1.re), 0.5f * (d0.im - d1.im) };
    float err0 = hypotf(p0_est.re - g_sb_cdm_h0, p0_est.im);
    float err1 = hypotf(p1_est.re - g_sb_cdm_h1, p1_est.im);

    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(8)), IM_COL32(52, 211, 153, 255),
                "FD-CDM2 双端口解正交对比 (蓝=真实通道, 绿=解正交还原, 红=STO引起的层间泄漏误差)");
    float gx0 = p0.x + S(28), gx1 = p0.x + w - S(28);
    float gy0 = p0.y + S(42), gy1 = p0.y + h - S(42);
    float mid_y = 0.5f * (gy0 + gy1);
    dl->AddLine(ImVec2(gx0, mid_y), ImVec2(gx1, mid_y), IM_COL32(80, 105, 140, 140));
    float vals[4] = { g_sb_cdm_h0, p0_est.re, g_sb_cdm_h1, p1_est.re };
    const char *lbls[4] = { "真实 H0", "解出 H0", "真实 H1", "解出 H1" };
    ImU32 cols[4] = { IM_COL32(56, 189, 248, 220), IM_COL32(52, 211, 153, 235), IM_COL32(168, 85, 247, 220), IM_COL32(251, 191, 36, 235) };
    float bw = (gx1 - gx0) / 4.0f;
    for (int i = 0; i < 4; i++) {
        float x0 = gx0 + i * bw + S(12), x1 = gx0 + (i + 1) * bw - S(12);
        float bh = clampf(vals[i] / 1.2f, -0.95f, 0.95f) * (gy1 - gy0) * 0.45f;
        float y_top = (bh >= 0) ? (mid_y - bh) : mid_y;
        float y_bot = (bh >= 0) ? mid_y : (mid_y - bh);
        dl->AddRectFilled(ImVec2(x0, y_top), ImVec2(x1, y_bot), cols[i], S(4.0f));
        char v[20]; snprintf(v, sizeof(v), "%+.3f", vals[i]);
        dl->AddText(ImVec2(x0 + S(4), y_top - S(16)), IM_COL32(240, 246, 255, 255), v);
        dl->AddText(ImVec2(x0 + S(4), gy1 + S(4)), IM_COL32(185, 208, 235, 235), lbls[i]);
    }
    char ebuf[128];
    snprintf(ebuf, sizeof(ebuf), "STO=%.1f samp → 导频相移=%.1f° | 端口0误差=%.3f | 端口1误差=%.3f",
             g_sb_cdm_sto, dphi * 180.0f / 3.14159265f, err0, err1);
    dl->AddText(ImVec2(gx0, p0.y + h - S(20)), (err0 + err1 > 0.12f) ? IM_COL32(248, 113, 113, 255) : IM_COL32(74, 222, 128, 255), ebuf);
    ImGui::Dummy(ImVec2(w, h + S(4.0f)));
}

/* Q5 沙盒: 稀疏导频 -> CE 重建曲线对比 */
static void draw_sandbox_q5_ce(float w, float h) {
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImU32 bg = g_dark_theme ? IM_COL32(9, 15, 27, 245) : IM_COL32(248, 251, 255, 255);
    ImU32 bd = g_dark_theme ? IM_COL32(42, 70, 110, 210) : IM_COL32(190, 206, 226, 255);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), bg, S(8.0f));
    dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), bd, S(8.0f));
    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(8)), IM_COL32(52, 211, 153, 255), "稀疏导频重建全网信道: 灰虚线=真实|H(f)| · 黄点=导频 · 青线=当前CE重建");
    float gx0 = p0.x + S(24.0f), gx1 = p0.x + w - S(20.0f);
    float gy0 = p0.y + S(36.0f), gy1 = p0.y + h - S(34.0f);
    dl->AddRect(ImVec2(gx0, gy0), ImVec2(gx1, gy1), IM_COL32(55, 80, 115, 160), S(4.0f));
    int n = std::min(96, std::max(12, g_nr.n_sc_vis));
    float mx = 0.05f;
    for (int i = 0; i < n; i++) { mx = std::max(mx, g_nr.h_true_mag[i]); mx = std::max(mx, g_nr.h_est_mag[i]); }
    mx *= 1.15f;
    ImVec2 pt_true[96], pt_est[96];
    for (int i = 0; i < n; i++) {
        float x = gx0 + (gx1 - gx0) * (float)i / (float)(n - 1);
        pt_true[i] = ImVec2(x, gy1 - (g_nr.h_true_mag[i] / mx) * (gy1 - gy0));
        pt_est[i]  = ImVec2(x, gy1 - (g_nr.h_est_mag[i]  / mx) * (gy1 - gy0));
    }
    for (int i = 0; i + 1 < n; i += 2) dl->AddLine(pt_true[i], pt_true[i + 1], IM_COL32(165, 180, 200, 160), 1.6f);
    dl->AddPolyline(pt_est, n, IM_COL32(34, 211, 238, 255), 0, 2.4f);
    for (int i = 0; i < n; i += 2) dl->AddCircleFilled(pt_est[i], S(3.0f), IM_COL32(251, 191, 36, 230));
    char info[128];
    snprintf(info, sizeof(info), "全链路实测 NMSE = %.2f dB | 时延扩展 τ_rms = %.1f ns", g_nr.ce_mse_db, g_nr.ce_tau_rms_est_ns);
    dl->AddText(ImVec2(gx0, gy1 + S(8)), g_nr.ce_mse_db < -12.0 ? IM_COL32(74, 222, 128, 255) : IM_COL32(251, 191, 36, 255), info);
    ImGui::Dummy(ImVec2(w, h + S(4.0f)));
}

/* Q6 沙盒: Cholesky L^-1 动态白化几何变换 */
static void draw_sandbox_q6_chol(float w, float h) {
    if (g_sb_morph_play) {
        g_sb_morph_t += ImGui::GetIO().DeltaTime * 0.65f;
        if (g_sb_morph_t >= 1.0f) { g_sb_morph_t = 1.0f; g_sb_morph_play = false; }
    }
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImU32 bg = g_dark_theme ? IM_COL32(9, 15, 27, 245) : IM_COL32(248, 251, 255, 255);
    ImU32 bd = g_dark_theme ? IM_COL32(42, 70, 110, 210) : IM_COL32(190, 206, 226, 255);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), bg, S(8.0f));
    dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), bd, S(8.0f));
    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(8)), IM_COL32(248, 113, 113, 255), "Cholesky 白化几何直觉: 拖动/播放 L^{-1}, 把倾斜色噪椭圆掰回单位圆 I");

    float cx = p0.x + w * 0.30f, cy = p0.y + h * 0.54f;
    float r00 = std::max(1e-5f, g_nr.ne_rn00), r11 = std::max(1e-5f, g_nr.ne_rn11);
    float off = hypotf(g_nr.ne_rn01_re, g_nr.ne_rn01_im);
    float tr = r00 + r11, det = std::max(1e-9f, r00 * r11 - off * off);
    float disc = sqrtf(std::max(0.0f, tr * tr - 4.0f * det));
    float l1 = sqrtf(std::max(1e-6f, 0.5f * (tr + disc))), l2 = sqrtf(std::max(1e-6f, 0.5f * (tr - disc)));
    float rad = std::min(w * 0.19f, h * 0.32f);
    float a_raw = rad * 1.15f, b_raw = std::max(S(10.0f), rad * 1.15f * (l2 / std::max(1e-4f, l1)));
    float th_raw = 0.5f * atan2f(2.0f * g_nr.ne_rn01_re, r00 - r11);
    float t = g_sb_morph_t;
    float a = a_raw * (1.0f - t) + rad * 0.78f * t, b = b_raw * (1.0f - t) + rad * 0.78f * t, th = th_raw * (1.0f - t);

    dl->AddCircle(ImVec2(cx, cy), rad * 0.78f, IM_COL32(74, 222, 128, 85), 40, 1.2f);
    ImVec2 pts[49];
    for (int i = 0; i <= 48; i++) {
        float ang = (float)i * 6.2831853f / 48.0f;
        float ex = a * cosf(ang), ey = b * sinf(ang);
        pts[i] = ImVec2(cx + ex * cosf(th) - ey * sinf(th), cy - (ex * sinf(th) + ey * cosf(th)));
    }
    ImU32 ecol = (t > 0.85f) ? IM_COL32(74, 222, 128, 255) : IM_COL32(251, 146, 60, 255);
    dl->AddPolyline(pts, 49, ecol, 0, 2.8f);

    float rx = p0.x + w * 0.54f;
    char s1[96], s2[96], s3[96];
    snprintf(s1, sizeof(s1), "空间相关度 ρ_off = %.3f (%s)", g_nr.ne_rho_off, g_nr.ne_rho_off > 0.25f ? "色噪!" : "白噪");
    snprintf(s2, sizeof(s2), "Fused NE 受扰 RB = %d 个 | INR = %.1f dB", g_nr.ne_diag.n_interf_rb, g_nrcfg.interf_inr_db);
    snprintf(s3, sizeof(s3), "均衡: %s | SINR = %.2f dB | CRC = %s", g_nrcfg.mrc_en ? "MRC" : "IRC白化", g_nr.post_sinr_db, g_nr.crc_ok ? "PASS" : "FAIL");
    dl->AddText(ImVec2(rx, p0.y + S(52)), g_nr.ne_rho_off > 0.25f ? IM_COL32(251, 191, 36, 255) : IM_COL32(140, 220, 255, 255), s1);
    dl->AddText(ImVec2(rx, p0.y + S(82)), IM_COL32(205, 228, 250, 240), s2);
    dl->AddText(ImVec2(rx, p0.y + S(112)), g_nr.crc_ok ? IM_COL32(74, 222, 128, 255) : IM_COL32(248, 113, 113, 255), s3);
    ImGui::Dummy(ImVec2(w, h + S(4.0f)));
}

/* Q8 沙盒: 鼠标拖曳星座点计算 16QAM 折叠 LLR + 最近距离线 */
static void draw_sandbox_q8_llr(float w, float h, float *out_d0_sq, float *out_d1_sq) {
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImU32 bg = g_dark_theme ? IM_COL32(9, 15, 27, 245) : IM_COL32(248, 251, 255, 255);
    ImU32 bd = g_dark_theme ? IM_COL32(42, 70, 110, 210) : IM_COL32(190, 206, 226, 255);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), bg, S(8.0f));
    dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), bd, S(8.0f));
    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(8)), IM_COL32(45, 212, 191, 255), "左图拖动蓝点 r (绿=0, 红=1), 右图实时看折叠 LLR");

    float split_x = p0.x + w * 0.48f;
    float cx = p0.x + (split_x - p0.x) * 0.50f, cy = p0.y + h * 0.53f;
    float rad = std::min((split_x - p0.x) * 0.36f, h * 0.34f);
    ImVec2 mpos = ImGui::GetMousePos();
    if (ImGui::IsMouseDown(0) && ImGui::IsWindowHovered() &&
        mpos.x >= cx - rad && mpos.x <= cx + rad && mpos.y >= cy - rad && mpos.y <= cy + rad) {
        g_sb_pt_x = clampf((mpos.x - cx) / rad * 1.35f, -1.30f, 1.30f);
        g_sb_pt_y = clampf(-(mpos.y - cy) / rad * 1.35f, -1.30f, 1.30f);
    }
    dl->AddRect(ImVec2(cx - rad, cy - rad), ImVec2(cx + rad, cy + rad), IM_COL32(55, 80, 115, 160), S(4.0f));
    static const float pam4[4] = { -0.9487f, -0.3162f, +0.3162f, +0.9487f };
    static const int b0_tbl[4] = { 1, 1, 0, 0 }, b1_tbl[4] = { 1, 0, 0, 1 };
    float best_d0 = 1e9f, best_d1 = 1e9f;
    ImVec2 p_best0(cx, cy), p_best1(cx, cy);
    ImVec2 pt_scr(cx + (g_sb_pt_x / 1.35f) * rad, cy - (g_sb_pt_y / 1.35f) * rad);
    for (int ix = 0; ix < 4; ix++) {
        for (int iy = 0; iy < 4; iy++) {
            float sx = pam4[ix], sy = pam4[iy];
            int bit = (g_sb_bit_sel == 0) ? b0_tbl[ix] : b1_tbl[ix];
            ImVec2 sp(cx + (sx / 1.35f) * rad, cy - (sy / 1.35f) * rad);
            float d2 = (g_sb_pt_x - sx) * (g_sb_pt_x - sx) + (g_sb_pt_y - sy) * (g_sb_pt_y - sy);
            if (bit == 0 && d2 < best_d0) { best_d0 = d2; p_best0 = sp; }
            if (bit == 1 && d2 < best_d1) { best_d1 = d2; p_best1 = sp; }
            dl->AddCircleFilled(sp, S(4.5f), bit == 0 ? IM_COL32(52, 211, 153, 235) : IM_COL32(248, 113, 113, 235));
        }
    }
    if (out_d0_sq) *out_d0_sq = best_d0;
    if (out_d1_sq) *out_d1_sq = best_d1;
    dl->AddLine(pt_scr, p_best0, IM_COL32(52, 211, 153, 220), 2.0f);
    dl->AddLine(pt_scr, p_best1, IM_COL32(248, 113, 113, 220), 2.0f);
    dl->AddCircleFilled(pt_scr, S(6.0f), IM_COL32(56, 189, 248, 255));

    float gx0 = split_x + S(18.0f), gx1 = p0.x + w - S(20.0f);
    float gy0 = p0.y + S(40.0f), gy1 = p0.y + h - S(40.0f), mid_y = 0.5f * (gy0 + gy1);
    dl->AddRect(ImVec2(gx0, gy0), ImVec2(gx1, gy1), IM_COL32(55, 80, 115, 160), S(4.0f));
    dl->AddLine(ImVec2(gx0, mid_y), ImVec2(gx1, mid_y), IM_COL32(90, 115, 150, 130));
    float inv_2v = 1.0f / std::max(0.01f, 2.0f * g_sb_sigma * g_sb_sigma);
    float scale_y = std::max(8.0f, 1.3f * inv_2v);
    ImVec2 fpts[64];
    for (int i = 0; i < 64; i++) {
        float x = -1.35f + 2.70f * (float)i / 63.0f;
        float lam = (g_sb_bit_sel == 0) ? x : (0.6324555f - fabsf(x));
        float llr = (4.0f * 0.3162278f / std::max(0.005f, g_sb_sigma * g_sb_sigma)) * lam;
        fpts[i] = ImVec2(gx0 + (gx1 - gx0) * (float)i / 63.0f, mid_y - clampf(llr / scale_y, -0.95f, 0.95f) * (gy1 - gy0) * 0.46f);
    }
    dl->AddPolyline(fpts, 64, IM_COL32(45, 212, 191, 255), 0, 2.4f);
    float cur_llr = (best_d1 - best_d0) * inv_2v;
    dl->AddCircleFilled(ImVec2(gx0 + (gx1 - gx0) * ((g_sb_pt_x + 1.35f) / 2.70f),
                               mid_y - clampf(cur_llr / scale_y, -0.95f, 0.95f) * (gy1 - gy0) * 0.46f), S(5.5f), IM_COL32(251, 191, 36, 255));
    char linfo[128];
    snprintf(linfo, sizeof(linfo), "r_I=%+.2f, σ=%.2f → LLR=%+.2f (%s)", g_sb_pt_x, g_sb_sigma, cur_llr, cur_llr >= 0 ? "判0" : "判1");
    dl->AddText(ImVec2(gx0, gy1 + S(8)), cur_llr >= 0 ? IM_COL32(52, 211, 153, 255) : IM_COL32(248, 113, 113, 255), linfo);
    ImGui::Dummy(ImVec2(w, h + S(4.0f)));
}

/* ==================== 零基础教学模式主入口 (全链路 10 关) ==================== */

/* ==================== 教学强化: 自动推演 + 生活类比/工程避坑 + 10关随堂测验 ==================== */
static bool  g_teach_autoplay = false;
static float g_teach_timer    = 0.0f;
static int   g_quiz_sel[10]     = { -1,-1,-1,-1,-1,-1,-1,-1,-1,-1 };
static bool  g_quiz_done[10]    = { false,false,false,false,false,false,false,false,false,false };
static int   g_quiz_sel_lte[10] = { -1,-1,-1,-1,-1,-1,-1,-1,-1,-1 };
static bool  g_quiz_done_lte[10]= { false,false,false,false,false,false,false,false,false,false };

struct TeachInsight {
    const char *analogy;
    const char *pitfall;
    const char *q_text;
    const char *opts[3];
    int         ans;
    const char *q_exp;
};


struct ProtoEncyclopedia {
    const char *spec_ref;
    const char *why_design;
    const char *evolution;
};

static const ProtoEncyclopedia g_proto_ency[10] = {
    { "3GPP TS 38.211 §5.1.3~5.1.5, §5.3.1, §7.3.1.1 | TS 38.212 §5.2.2, §5.4.2",
      "【通俗】发端就像打包精密仪器：先用随机码打散规律（加扰），再把比特装进抗误判的格子里（Gray-QAM），最后给每个箱子垫上防撞泡沫（CP循环前缀）。\n【专业】① 31阶Gold序列提供 2^31-1 条低互相关序列，避免连0/连1频谱尖峰并将邻区干扰白化；② 强制打孔前 2Zc 高连接度系统位，以少量初始冗余换取更低瀑布区译码门限；③ Gray映射保证相邻星座点汉明距离=1，单次符号误判仅翻转1比特。",
      "4G→5G演进：LTE 固定 15 kHz 子载波间隔，而 5G NR 引入可变参数集 Δf = 15·2^μ kHz (μ=0..4)——低频广覆盖用小间隔+长CP抗大多径，高频毫米波用大间隔+短符号抗相位噪声与大频偏。" },
    { "3GPP TR 38.901 §7.3~7.5 (UMa/UMi 空间信道) | ITU-R P.2040 / P.526",
      "【通俗】无线电波在城市里既像手电光束（直射/玻璃镜面反射），又像声音能拐弯（楼顶棱角绕射）；双极化天线相当于同时用“横竖两条互不串线的车道”发数据。\n【专业】① ±45°交叉极化阵列依靠 LOS 约 15 dB 的 XPD 交叉极化鉴别度，使纯视距 2×2 信道矩阵保持满秩 (Rank-2)；② 双射线断点 d'_BP = 4·h'_BS·h'_UT·f_c/c 之前路损斜率为 20 dB/dec，越过断点后地面反相反射相消，斜率陡增至 40 dB/dec。",
      "4G→5G演进：从传统二维统计衰落模型升级为 3D 全空间几何模型（引入俯仰角 AoD_el/AoA_el 与站点级三维射线追踪），精准刻画高楼峡谷、植物衰减、路灯与人体遮挡。" },
    { "3GPP TS 38.211 §7.4.2.2~7.4.2.3 (PSS/SSS) & §7.4.3.1 (SSB 结构)",
      "【通俗】手机开机就像在漆黑广场找暗号：先听最响亮的 3 声哨音（PSS）对齐时间，再对上 336 种密码（SSS）认出基站编号（PCI），最后用 CP 和双导频把时钟与频率微调到分毫不差。\n【专业】① PSS 采用 127 点 m-序列（3 组循环移位对应 N_ID^(2)=0,1,2），SSS 确定 N_ID^(1)∈[0,335]，合成 PCI=3·N_ID^(1)+N_ID^(2)；② van de Beek 利用 CP 拷贝相关性盲估粗 STO 与小数倍频偏 FFO；③ 双 DM-RS 间隔 9 符号实现高精度细 CFO 与解卷绕细 STO 闭环。",
      "4G→5G演进：5G 将 LTE 的 Zadoff-Chu PSS 改为 m-序列（彻底消除大频偏下的定时-频偏伪峰模糊），PCI 容量从 504 翻倍至 1008，且同步块 SSB 固定在 20 RB 内并支持波束扫描。" },
    { "3GPP TS 38.211 §7.4.1.1 (Front-Loaded 前置 + Additional 附加 DM-RS)",
      "【通俗】DM-RS 就像混在货车队里的“标准色卡”：接收端把收到的色卡和标准样板一对比，就能看出路上褪色了多少（信道失真）；正交码 CDM2 让两块色卡叠在同一位置却能靠加减法完美分开。\n【专业】① RAWCE 用 31 阶 Gold 序列共轭解扰（芯片定点 ×181>>8 近似 1/√2）；② FD-CDM2 利用 [+1,+1] 与 [+1,-1] 蝶形加减分离 Port 0/1，使两层共享同一组 RE 且单端口导频功率翻倍 (+3 dB)。",
      "4G→5G演进：5G 彻底取消了 LTE 全时隙常开的小区参考信号 CRS，改为按需发送的前置 DM-RS (l0=2)——收到第 2 个符号即可启动基带流水线实现超低时延，空闲时隙直接关断射频大幅节能。" },
    { "3GPP TS 38.211 §7.4.1.1.2 (Type 1 Comb-2 / Type 2 导频密度)",
      "【通俗】只靠几个零星导频猜出整条带宽的信道，就像只量了桥上几个桥墩的高度去画整座桥面：LS 是直线硬连（容易被噪声带偏），LMMSE 则是懂建筑力学的专家，结合噪声大小平滑还原真实曲线。\n【专业】① Type 1 DM-RS 每 2 个子载波放 1 个导频（Comb-2），由奈奎斯特采样定理可无混叠恢复最大时延扩展 τ_max ≤ T_u/4（远超 7% 正常 CP）；② 2D 分离式估计先频域 Wiener/DFT 去噪，再时域基于 Jakes 模型 J0(2πf_dΔt) 对双 DM-RS 做 14 符号内插。",
      "4G→5G演进：LTE 靠密集分散的 CRS 做 2D 插值；5G 按移动速度动态配置 1~4 个 DM-RS 符号，静态时仅发前置 1 符号省开销，300 km/h 高铁场景自动开启附加导频抗快衰落。" },
    { "3GPP TS 38.101-4 (MMSE-IRC 接收机强制一致性规范)",
      "【通俗】普通合并（MRC）像在嘈杂餐厅里把两只耳朵声音直接相加；IRC 则是高端降噪耳机——先算出隔壁桌吵闹声传来的方向（R_nn 非对角相关性），再精准朝那个方向挖出一个“静音零陷”！\n【专业】① Fused NE 从 H_raw - H_mmse 残差提取每 RB 空间协方差矩阵 R_nn，经频域平滑、MMSE 压缩补偿与门限状态机识别受扰 RB；② Cholesky 分解 R_nn = L·L^H 并左乘 L^-1 完成空间白化，使有色干扰化为独立白噪声。",
      "4G→5G演进：5G 同频密集组网下小区边缘受限于邻区定向干扰而非热噪声，3GPP 将 MMSE-IRC 纳入终端强制一致性要求，分 RB 级色噪检测相比全带平均可多捞回 6~12 dB 有效 SINR。" },
    { "3GPP TS 38.211 §7.3.1.3 (Layer Mapping) | TS 38.101-4 (Advanced MIMO Rx)",
      "【通俗】两根天线同时发两路数据会在空中混成一团：ZF 是硬扯开（容易把噪声拉爆）；MMSE 会权衡噪声温和拆解；MMSE-SIC 先拆出最清楚的一路擦掉再拆下一路；RML/MLD 则是拿标准答案表逐个比对找最像的组合。\n【专业】① 增广矩阵 [H_w; σI] 经 Givens QR 旋转得上三角 R 与 z，一次分解即可同步求出无偏 MMSE 估计与 RML 树搜索骨架；② RML 结合列范数流排序与超球半径剪枝 T_rad，用极低算力逼近穷举 MLD 的满分集增益。",
      "4G→5G演进：5G 将 1~4 层统一为单码字（Single Codeword）以精简 HARQ 反馈并利用 LDPC 跨层分集；芯片端广泛采用增广 QRD + 化简最大似然树搜索（RML）取代高复杂度穷举 MLD。" },
    { "3GPP TS 38.212 §5.3.2 (QC-LDPC 基图 BG1/BG2 与 Table 5.3.2-1)",
      "【通俗】LLR 软信息不是武断地说“0 或 1”，而是给出“把握有多大”；LDPC 译码则像一场圆桌核账：每个比特和相连的校验方程反复互报置信度，错的比特很快会被周围正确的方程集体拉回正轨。\n【专业】① Gray-QAM 分段线性折叠 LLR 以极简绝对值运算等价实现 Max-Log-MAP；② QC-LDPC 由 Zc×Zc 循环移位矩阵构成，分层 OMS/NMS 用 min1/min2 与偏置/缩放逼近精确 SPA（差距 <0.1 dB），且分层更新使迭代收敛速度翻倍。",
      "4G→5G演进：5G 业务信道放弃了 4G 的串行 Turbo 码，全面转向高度可并行的准循环 QC-LDPC（BG1 面向高速大块，BG2 面向覆盖小包），一举打通 20 Gbps 峰值译码瓶颈并消除高码率错误平层。" },
    { "3GPP TS 38.212 §5.3.1, §5.4.1~5.4.2 (Polar & HARQ-IR) | TS 38.213 §10.1",
      "【通俗】HARQ-IR 就像传模糊照片时每次补发不同角度的新高清碎片（RV0→2→3→1），叠在一起越拼越清晰；Polar 码则是专门给短指令（PDCCH）定制的超级保险箱，把可靠度集中到信息位上。\n【专业】① HARQ-IR 按环形缓冲起始指针 k0(RV) 逐次补发新校验位，同时获得能量合并与码率降低的双重增益；② PDCCH 采用 Polar 码 + 24-bit 全 1 前缀 CRC24C（防全零噪声虚警），CA-SCL (L=8) 通过保留 8 条最优路径并用 CRC 择优显著超越传统 SC。",
      "4G→5G演进：5G 控制信道用 Polar 码取代了 4G 的咬尾卷积码（TBCC），在 30~140 bit 短码区间逼近香农有限码长极限；配合 Non-ovlp CCE 缓存与 Candi-SNR 早停大幅降低手机盲检功耗。" },
    { "3GPP TS 38.214 §5.2.2 (Type I 单面板码本 & 10% BLER CQI 门限表)",
      "【通俗】手机测完信道后不会把庞大的复数矩阵直接传回基站，而是压缩成 3 个精简指令：发几路流（RI）、波束往哪歪（PMI）、能跑多高档位（CQI），让基站下一毫秒立刻精准对焦！\n【专业】① 通过信道奇异值分解 H=UΣV^H 得到条件数 κ=σ1/σ2，决定发 Rank-2 双流还是降秩 Rank-1 集中能量；② 在 3GPP Type I 公共酉码本中遍历求最大互信息确定 PMI；③ 按 10% 初传 BLER 门限映射 CQI (0..15) 与推荐 MCS。",
      "4G→5G演进：5G 引入更精细的 Type I/Type II 多面板高分辨率码本与 256QAM CQI 表，锚定 10% 初传 BLER 配合 1 次 HARQ 重传，在残余误块率 <10^-3 与极限频谱效率之间取得黄金平衡。" }
};


static const ProtoEncyclopedia g_proto_ency_lte[10] = {
    { "3GPP TS 36.211 §4.1, §6.2~6.3 | TS 36.212 §5.1.2~5.1.4 (Type-1 10ms 帧与 Turbo 速率匹配)",
      "【通俗】LTE 把 10 ms 无线帧切成 10 个 1 ms 子帧，每个子帧固定 14 个 15 kHz OFDM 符号；发端把数据送进 1/3 码率 Turbo 编码拆成系统位 + 两路校验位，再经 32 列子块交织塞进环形缓冲按 RV0/2/3/1 读出。\n【专业】① 固定 15 kHz SCS 与 Normal CP (l0=160 样点≈5.2μs，其余 144 样点≈4.69μs) 精准覆盖宏观蜂窝多径时延；② 32 列子块交织器将连续突发衰落打散，保证 RV0~RV3 任意起始位置均可自译码。",
      "3G→4G 演进与 5G 对比：LTE 用全 IP 正交频分 OFDMA 取代了 3G WCDMA 码分多址，彻底消除了小区内多径干扰；但固定 15 kHz 子载波在 5G 毫米波下受相噪与大频偏制约，促使 5G 引入可变 μ 参数集。" },
    { "3GPP TR 36.873 (3D SCM 信道) & TS 36.101 Annex B.2 (EPA/EVA/ETU 多径模型)",
      "【通俗】无线电波在 1.8/2.6 GHz 频段的反射、绕射与双极化传播遵循与 5G 完全相同的麦克斯韦物理定律（本关 3D 射线与信道建模完全复用）。\n【专业】① LTE 典型带宽 1.4~20 MHz，15 kHz Normal CP (4.69 μs) 可无 ISI 吸收高达 1.4 km 路程差的多径（覆盖 EPA 45ns / EVA 357ns / ETU 991ns）；② ±45° 双极化阵列为 TM3/TM4 双流与四流空分复用提供满秩信道基础。",
      "3G→4G 演进与 5G 对比：LTE 首次将 2×2 / 4×4 MIMO 与 3D 空间信道纳入广域蜂窝商用标准，相比 5G 毫米波绕射能力更强、广覆盖穿透损耗更低。" },
    { "3GPP TS 36.211 §6.11.1~6.11.2 (62激活子载波 N_ZC=63 Zadoff-Chu PSS & 双31点 m-序列 SSS)",
      "【通俗】LTE 手机开机先在中心 6 PRB 的第 6 号符号捕捉 3 条 Zadoff-Chu 恒包络“哨音”（PSS）对齐半帧并锁定 N_ID^(2)，再向前看紧挨着的第 5 号符号解出 SSS 拼出 504 个小区 ID（PCI）。\n【专业】① PSS 采用长度 63 的 ZC 序列（根 u=25, 29, 34，跳过 DC 子载波），具备 CAZAC 零自相关与极低 PAPR；② FDD 下 SSS 在 l=5、PSS 在 l=6 相邻排列，手机可直接用 PSS 信道估计相干解调 SSS 并区分 SF0/SF5 半帧边界。",
      "3G→4G 演进与 5G 对比：ZC 序列在大频偏下会产生“定时-频偏耦合伪峰”，且 504 个 PCI 在超密组网下逐渐吃紧，因此 5G NR 将 PSS 改回 127 点 m-序列并将 PCI 翻倍至 1008。" },
    { "3GPP TS 36.211 §6.10.1 (Cell-specific Reference Signal, CRS 小区参考信号)",
      "【通俗】LTE 的 CRS 就像铺满整个 14 符号子帧的“常亮路灯”，不管有没有发用户数据都在 l=0,4,7,11 亮着；不同天线端口靠频域错开与“轮流静默打孔 (DTX)”互不打架，邻区再靠 v_shift=PCI mod 6 错开位置。\n【专业】① Port 0/1 映射在 l=0,4,7,11，频域每 6 子载波 1 个且错开 3 SC（形成菱形网格）；② 4×4 MIMO 在 l=1,8 追加 Port 2/3 CRS；③ 端口间采用 FDM+DTX 正交而非 NR 的 FD-CDM2/4 码分正交。",
      "3G→4G 演进与 5G 对比：全带常开 CRS 让手机随时都能精准测同步与 RSRP，但空闲时无法深度关断功放且 4Tx 导频开销高达 14.3%；因此 5G NR 彻底取消 CRS 改用按需前置 DM-RS。" },
    { "3GPP TS 36.211 §6.10.1.2 (4符号菱形 CRS 网格与双级 2D Wiener 插值)",
      "【通俗】LTE 在 1 个 1 ms 子帧里均匀分布了 4 列 CRS 导频（l=0,4,7,11），就像每隔几米就有一个桥墩：先沿频率把每 6 个子载波间的空隙补齐，再沿时间用 4 个 CRS 符号平滑内插出所有数据符号的信道。\n【专业】① 频域 Comb-6 导频间隔 90 kHz，配合 l=0/4 交错 3 SC 形成等效 45 kHz 菱形采样，无混叠支持超过 11 μs 时延扩展；② 时域 4 个 CRS 符号天然抗 350 km/h 高铁多普勒快衰落。",
      "3G→4G 演进与 5G 对比：LTE 靠密集固定 CRS 换取极简高速信道跟踪；5G 改为动态 1~4 符号 DM-RS，静态低速时大幅节省导频开销，高速场景再按需开启附加导频。" },
    { "3GPP TS 36.101 §8.2 (LTE MMSE-IRC 与邻区 CRS-IC 干扰消除)",
      "【通俗】LTE 异构网与同频组网中，邻区常开的 CRS 不仅会碰撞服务小区 CRS，还会污染数据 RE；终端先用 CRS 残差算出干扰空间协方差 R_nn，再经 Cholesky L^-1 白化对准干扰方向挖出零陷（算法与 5G 复用）。\n【专业】① 当邻区与服务小区 v_shift 不同时，邻区 CRS 落入服务小区 PDSCH 数据 RE，高级终端通过 CRS-IC 重建并减去强邻区 CRS；② 随后经分 RB 级 R_nn 与 Cholesky 白化实现 MMSE-IRC 干扰抑制。",
      "3G→4G 演进与 5G 对比：MMSE-IRC 与 CRS-IC 从 LTE Rel-11 (FeICIC) 起成为小区边缘吞吐的核心增效引擎，并在 5G NR 中延续为强制一致性要求。" },
    { "3GPP TS 36.211 §6.3.3~6.3.4 & TS 36.213 §7.1 (传输模式 TM2 / TM3 / TM4)",
      "【通俗】LTE 为不同移动场景设计了多套 MIMO 战法：信号差时用 TM2 (Alamouti 发射分集) 求稳；坐高铁 PMI 来不及反馈时用 TM3 (大延迟 CDD 开环复用)；静止或慢速时切 TM4 靠码本双码字飙峰值。\n【专业】① TM2 采用 2×2 SFBC 空频分组码 [s0,-s1*; s1,s0*] 实现满 2 阶分集；② TM3 通过 W(i)·D(i)·U 将空间相关性转化为频率分集；③ TM4 支持 1~4 层双码字 (CW0+CW1) 闭环码本预编码，接收端复用 QRD+RML 检测。",
      "3G→4G 演进与 5G 对比：LTE 1~4 层最多需要维护 2 个独立码字（双 HARQ ACK/NACK）；5G NR 将 1~4 层统一精简为单码字，仅在 5~8 层才启用双码字，大幅简化协议与硬件复杂度。" },
    { "3GPP TS 36.212 §5.1.3.2 (1/3 码率 8 状态双 RSC Turbo 码与 QPP 交织器)",
      "【通俗】LTE Turbo 译码像两位各自拿着不同提示卡的侦探（DEC1 与 DEC2）：第一位侦探根据线索算出每个比特的“怀疑度”（外信息），经 QPP 密码表打乱顺序交给第二位侦探交叉核对，如此乒乓反复 6~8 轮直至水落石出！\n【专业】① 两个并行级联 8 状态递归系统卷积码 (RSC, G=[13,15]_8) 构成 1/3 母码；② 二次置换多项式交织器 Π(i)=(f1·i+f2·i²) mod K 严格无内存访问冲突，支持多 Radix-4 滑窗并行 Max-Log-MAP (BCJR) 译码。",
      "3G→4G 演进与 5G 对比：Turbo 码在中低速率与中小码块上逼近香农限，但串行前向/后向递归 (α/β) 限制了数十 Gbps 吞吐且高码率易出现错误平层，因此 5G NR 业务信道全面转向高度并行的 QC-LDPC。" },
    { "3GPP TS 36.212 §5.1.3.1 & §5.3.3 (PDCCH 咬尾卷积码 TBCC 与 CRC16-RNTI)",
      "【通俗】LTE 控制信道指令只有几十比特，如果像传统卷积码那样末尾补 6 个零来归零，光“尾巴”就浪费掉 15% 带宽！于是 LTE 用“咬尾”绝招：把指令最后 6 比特预先塞进移位寄存器当初始状态，让起点和终点首尾相接形成闭环！\n【专业】① 约束长度 K=7 (64 状态)、1/3 码率生成多项式 G0=133, G1=171, G2=165 (八进制)；② 接收端用环绕式维特比 (Wrap-Around Viterbi) 跑 2~3 轮收敛起始状态并强制 S_start=S_end 回溯，再用 UE 的 16-bit RNTI 对 CRC16 解掩码盲检 DCI。",
      "3G→4G 演进与 5G 对比：TBCC 在短控制包上仍有约 0.5~1 dB 编码损失且 64 状态盲检功耗不低，5G NR 引入 Polar 码 + CA-SCL (L=8) + 24-bit CRC24C 进一步逼近有限码长极限并降低虚警率。" },
    { "3GPP TS 36.211 Table 6.3.4.2.3-1/2 (2Tx/4Tx Householder 码本) & TS 36.213 Table 7.2.3-1 (CQI)",
      "【通俗】LTE 手机靠常开的 CRS 测量全带宽信道后，从标准码本里挑出最匹配当前通道角度的预编码矩阵编号（PMI）、层数（RI）和 4-bit 速率等级（CQI 0~15），通过 PUCCH/PUSCH 上报基站完成闭环波束对焦。\n【专业】① 2Tx 码本含 4 个 DFT 向量/矩阵，4Tx 采用 16 阶 Householder 反射矩阵 W_n = I - 2·u_n·u_n^H / ||u_n||²，硬件仅需极简加减与移位即可实现无乘法预编码；② CQI 锚定 10% 初传 BLER 门限映射至 QPSK/16QAM/64QAM/256QAM。",
      "3G→4G 演进与 5G 对比：LTE Householder 码本设计极为精巧低功耗，但 4Tx 以上空间分辨率受限；5G NR 升级为基于过采样 2D DFT 波束的 Type I/Type II 多面板高分辨率码本。" }
};

static const TeachInsight g_teach_insights[10] = {
    { "加扰像给快递箱贴随机条码防止分拣机卡壳；CP 循环前缀像在每句语音前加一小段回声缓冲，让上一句的余音不会撞到下一句。",
      "芯片实坑：忘记除以 √E_QAM 会让 64/256QAM 发射功率飙升 42~170 倍导致 PA 严重削顶；ADC 位宽 < 6 bit 时量化底噪会直接锁死高阶 QAM 上限。",
      "为什么 16QAM 星座图必须用 Gray 映射而不是自然二进制编号？",
      { "A. 降低发射平均功率", "B. 相邻星座点仅差 1 比特，把单次符号误判控制在 1 bit 错误", "C. 减少 IFFT 乘法器数量" }, 1,
      "Gray 映射保证任意相邻星座点汉明距离 = 1，高 SNR 下误判到最近邻点只引起 1 比特翻转，大幅降低未编码 BER。" },
    { "电磁波在城市传播像黑暗走廊里打手电：直达光最强，玻璃幕墙像镜子反射，绕过楼顶拐角就像声音能传过墙角（绕射）。",
      "芯片实坑：忽略毫米波球面波前曲率会让接收球内多条射线相位自相消（误差 >1 dB）；TM 极化在布儒斯特角附近反射几乎消失。",
      "在自由空间中，把通信载频从 3.5 GHz 提高到 28 GHz（8 倍），相同距离下 FSPL 路径损耗增加多少？",
      { "A. 增加 8 dB", "B. 增加 18.06 dB (20·log10(8))", "C. 增加 24 dB" }, 1,
      "Friis 公式 FSPL = 20·log10(4πdf/c)，频率扩大 8 倍导致波长缩短 8 倍，各向同性接收天线有效口径缩小 64 倍，损耗增加 20·log10(8) ≈ 18.06 dB。" },
    { "定时偏 STO 像录像带错位导致频域相位线性拧麻花；频偏 CFO 像音调跑偏，随时间越转越歪最终让所有子载波互相串台。",
      "芯片实坑：大 STO (>2 样点) 必须在 FD-CDM2 DeOCC 之前做粗去旋转，否则相邻两个导频间相位差过大，会让双层正交码彻底失效！",
      "5G NR 接收机中，为什么双符号 DM-RS（l0=2 与 l1=11）的细 CFO 估计比 CP 粗估计精确得多？",
      { "A. 双 DM-RS 间隔 9 个符号，相位累积时间长、抗噪增益高", "B. CP 长度比 DM-RS 更短", "C. DM-RS 不受多径影响" }, 0,
      "CFO 引起的相位旋转 Δφ = 2π·Δf·Δt，双 DM-RS 间隔 9 个符号（远大于单符号 FFT 时长），同样的相位测量噪声除以更大的 Δt，频率估计方差显著降低。" },
    { "RAWCE 解扰像拿标准密码本还原导频色卡；TS 38.211 Type 1 用 CDM Group 0 (偶SC) 与 Group 1 (奇SC) 频分错开，组内再用 [+1,+1]/[+1,-1] FD-CDM2 蝶形拆分 4 端口！",
      "芯片实坑：在 Type 1 FD-CDM2 中相邻 2 个导频解扩后值相同且方差减半，若直接按步长 1 做二阶差分估噪，会严重低估噪声方差！必须按步长 2 跨对采样并乘 2 还原无偏方差。",
      "5G NR TS 38.211 Type 1 DM-RS 如何正交复用 4×4 MIMO 的 4 个天线端口 (Port 1000~1003)？",
      { "A. 分为 CDM Group 0 (偶数 SC) 与 Group 1 (奇数 SC) 频分正交，每组内做 2 点 FD-CDM2", "B. 必须关闭 CP 循环前缀", "C. 只能用于 QPSK" }, 0,
      "TS 38.211 §7.4.1.1.2 规定 Type 1 单符号最多支持 4 端口：CDM0 (偶SC) 承载 P1000/1001，CDM1 (奇SC) 承载 P1002/1003，每组仅跨 2 个相邻偶/奇子载波做 FD-CDM2，极大降低了频率选择性泄漏！" },
    { "LS 估计像用粗糙渔网直接捞信号（连噪声一起捞）；2D Wiener/LMMSE 像懂多径与多普勒规律的专家，结合信道相关矩阵和噪声大小平滑还原真实时频信道面。",
      "芯片实坑：LMMSE 权重依赖信道延迟扩展 τ_rms 与 SNR；若严重低估 τ_rms（滤波器过窄），高速大时延多径边缘会出现不可逆的估计失真平台。",
      "在多径时延扩展较大的 TDL-C (300ns) 信道下，哪种信道估计算法的 NMSE 精度最高？",
      { "A. LS + 线性插值", "B. 频域 Wiener / LMMSE 估计", "C. 最近邻外推" }, 1,
      "LMMSE 利用信道频域自相关矩阵 R_hp 和噪声方差 σ² 构造最优线性滤波器，在多径频率选择性衰落与噪声抑制之间取得均方误差最小。" },
    { "MRC 像只看各自麦克风音量相加；IRC 像降噪耳机，先测出干扰源来自哪个方向（R_nn 非对角元），再精准对准干扰方向挖出一个零陷！4 收天线拥有 3 个自由度可同时压制多路干扰。",
      "芯片实坑：Cholesky 白化 L·L^H = R_nn 在低噪或病态矩阵下容易开方出负数，必须加微小对角加载（如 1+2^-8）保护定点数稳定性。",
      "当同频邻区干扰具有很强的空间相关性（高 INR）时，IRC 相比 MRC 的核心优势来自哪里？",
      { "A. 利用 R_nn 非对角元进行空间白化，在干扰来波方向形成零陷", "B. 提高发射端功率", "C. 降低 LDPC 迭代次数" }, 0,
      "MRC 假设各天线噪声独立（丢弃 R_nn 非对角元），无法抑制空间有色干扰；IRC 通过 L^-1 白化把有色干扰压平，实现最优最大 SINR 合并。" },
    { "ZF 像强行把缠在一起的耳机线硬扯开（容易扯断放大噪声）；MMSE 会权衡轻重；MMSE-SIC 先拆最清晰的一流擦掉再拆下一流；RML 球形树搜索则精准比对候选星座组合。",
      "芯片实坑：线性 MMSE 均衡输出 s_MMSE 存在收缩偏置 α_i = 1 - ||r_i^-1||²，直接送解调必须先除以 α_i 去偏，否则 64/256QAM 边缘点会大面积误判！",
      "在强相关（高条件数）MIMO 16QAM 信道下，三种检测器的误码率从低到高排序是？",
      { "A. ZF < MMSE < RML", "B. RML < MMSE < ZF", "C. MMSE < ZF < RML" }, 1,
      "ZF 完全忽略噪声在病态矩阵下严重放大噪声；MMSE 引入正则化缓解噪声放大；RML 树搜索逼近最大似然 MLD，在强相关 MIMO 下获得最高分集增益。" },
    { "折叠 LLR 软信息像同时给出“0/1 倾向与把握度”；LDPC 译码像一场圆桌核账：变量节点（比特）和校验节点（方程）反复交换置信度直到所有校验方程同时满足。",
      "芯片实坑：定点 S(8,3) 量化若漏除 2·σ² 会让 LLR 虚高削顶；5G NR LDPC 前 2·Zc 个系统位在发端被强制打孔（收端填 0），靠高连接度校验节点自动救活。",
      "5G NR 硬件译码器广泛采用分层 Offset Min-Sum (OMS) 替代精确 SPA，其核心原因是？",
      { "A. 用比较器+减法替代昂贵的双曲正切 tanh/atanh 查表，且分层更新收敛快约 2 倍", "B. OMS 理论纠错能力超过 SPA", "C. OMS 不需要校验矩阵 H" }, 0,
      "精确 SPA 需要大量非线性的 tanh/atanh 运算，硬件面积功耗极高；OMS 用 min1/min2 和偏移修正 β 即可逼近 SPA 性能（差距 <0.1 dB），且分层调度迭代次数减半。" },
    { "HARQ-CC 像把同一张模糊照片多拍几次叠在一起降噪；HARQ-IR 像每次重传换一个冗余版本 RV 补发新的拼图碎片（校验位），越拼越清晰！",
      "芯片实坑：HARQ 合并前必须在环形缓冲区（Ncb）中严格对齐 k0(RV) 起始地址并跳过填充位，且 Polar 码缩短模式空位必须填 +∞ 而打孔位填 0。",
      "在相同重传次数下，为什么 5G NR 默认优先使用 HARQ-IR (RV 0→2→3→1) 而不是 HARQ-CC？",
      { "A. HARQ-IR 既获得能量合并增益，又通过新校验位降低等效码率获得额外编码增益", "B. HARQ-IR 不需要缓存 LLR", "C. HARQ-CC 不能用于 LDPC" }, 0,
      "HARQ-CC 仅重复相同比特提供能量合并增益；HARQ-IR 通过递增冗余版本发送新的校验比特，降低等效码率，在中高码率下可额外获得 1~2 dB 编码增益。" },
    { "SVD 把复杂的 2×2 耦合信道拆成两条互不干扰的独立高速路（宽度 σ1, σ2）；PMI 码本像从 4 种预制镜面角度里挑出最亮的一档发回基站。",
      "芯片实坑：若两条天线完全同极化且纯 LOS，信道矩阵退化为秩 1（σ2≈0），强行发 2 流会导致吞吐暴跌；双极化 ±45° 天线正是为了保住 σ2！",
      "当手机测得 2×2 MIMO 信道条件数 κ(H) = σ1/σ2 极大（如 >20）时，CSI 闭环反馈应如何决策？",
      { "A. 强制上报 RI=2 提高峰值速率", "B. 降秩上报 RI=1，把全部发射功率集中到主特征波束 σ1 上", "C. 关闭 PMI 预编码" }, 1,
      "高条件数意味着第二特征流 σ2 极弱，强行发双流只会平分功率并产生严重噪声放大；降秩为 RI=1 并配合最优 PMI 波束赋形可最大化有效容量。" }
};


static const TeachInsight g_teach_insights_lte[10] = {
    { "LTE 子帧像固定 1 ms 一班的准点地铁（14 节车厢，每节 15 kHz 宽）；Turbo 3 路子块交织把系统位和两路校验位重新洗牌放进环形缓冲，重传时换起点继续读。",
      "LTE 实坑：Normal CP 第 0/7 号符号是 160 样点 (5.2 μs)，其余 1..6/8..13 号符号是 144 样点 (4.69 μs)，FFT 窗定位若误用统一 144 样点会导致整帧定时漂移！",
      "4G LTE FDD Type-1 无线帧的固定子载波间隔与单个子帧（TTI）时长分别是？",
      { "A. 30 kHz，0.5 ms", "B. 15 kHz，1 ms（含 14 个 Normal CP OFDM 符号）", "C. 60 kHz，0.25 ms" }, 1,
      "LTE 下行固定采用 15 kHz 子载波间隔，1 个 10 ms 无线帧包含 10 个 1 ms 子帧，Normal CP 下每子帧由 2 个 0.5 ms 时隙（共 14 个 OFDM 符号）组成。" },
    g_teach_insights[1],
    { "63 点 Zadoff-Chu 序列像复平面单位圆上匀速旋转的完美陀螺（恒包络、零自相关），手机听到 3 声不同转速的哨音（u=25,29,34）就能瞬间认出扇区号 N_ID^(2)。",
      "LTE 实坑：Zadoff-Chu 序列存在定时-频偏耦合效应，当初始频偏超过 ±7.5 kHz（半个子载波）时相关峰会偏移 1~2 样点，必须做多频偏假设联合搜索！",
      "4G LTE 中，PSS 与 SSS 联合确定的物理小区 ID (PCI) 总数及 PSS 根序列 u 取值是？",
      { "A. 504 个 PCI，ZC 根序列 u ∈ {25, 29, 34}", "B. 1008 个 PCI，127 点 m-序列", "C. 256 个 PCI，Gold 序列" }, 0,
      "LTE 通过 3 条 63 点 ZC-PSS (u=25,29,34) 确定 N_ID^(2)∈{0,1,2}，再由双 31 点 SSS 确定 N_ID^(1)∈[0,167]，共 168×3 = 504 个 PCI。" },
    { "LTE CRS 像全城 24 小时常亮且呈菱形排列的路灯：Port 0 亮灯时 Port 1/2/3 必须在同一个 RE 关灯静默（DTX），邻区则靠 v_shift = PCI mod 6 错开防止灯光互撞。",
      "LTE 实坑：4×4 MIMO 下 Port 2/3 只在 l=1,8 发射（时域密度减半），高速场景下 Port 2/3 时域插值误差会显著大于 Port 0/1，必须做好多普勒跟踪！",
      "4G LTE 中，天线端口 0 与端口 1 的小区参考信号（CRS）是如何实现相互正交的？",
      { "A. 频域错开 3 个子载波且在对方导频 RE 处静默打孔 (FDM + DTX)", "B. 在同一对 RE 上乘 [+1,+1]/[+1,-1] 做 FD-CDM2 码分正交", "C. 使用不同载波频率" }, 0,
      "LTE CRS 采用频分+打孔静默正交：Port 0 占用某 RE 时，Port 1/2/3 在该 RE 上发射零功率 (DTX)，接收端无需 CDM 蝶形解扩即可直接提取单端口信道。" },
    { "4 符号 CRS 菱形插值就像在 14 格方阵里已经钉好了 4 排错落有致的坐标桩：先横着补齐频域每 6 个子载波的间隙，再竖着穿过 l=0,4,7,11 画出整帧平滑信道面。",
      "LTE 实坑：因 l=0 与 l=4 频域交错 3 个子载波，低速下可将相邻两符号 CRS 合并成等效 Comb-3 导频提升抗大时延扩展能力，但高速高多普勒下禁止直接合并！",
      "Normal CP 下，4G LTE Port 0/1 的 CRS 位于一个 1 ms 子帧的哪 4 个 OFDM 符号上？",
      { "A. l = 2, 11", "B. l = 0, 4, 7, 11", "C. l = 1, 5, 8, 12" }, 1,
      "根据 3GPP TS 36.211 §6.10.1，Normal CP 下每个 7 符号时隙的第 0 和第 4 符号放置 Port 0/1 CRS，即整个 14 符号子帧的 l = 0, 4, 7, 11。" },
    g_teach_insights[5],
    { "LTE 的 TM2/TM3/TM4 像汽车三档变速箱：路况极差挂 TM2 (Alamouti 发射分集求稳)，高速过弯挂 TM3 (大延迟 CDD 开环复用)，平直高速挂 TM4 (闭环码本双码字冲极速)。",
      "LTE 实坑：TM4 2~4 层同时传输两个独立码字 (CW0 + CW1)，若接收端两层信道不均衡，其中一个码字错块会单独触发 HARQ 重传，层映射解耦必须严格按 TS 36.211 对齐！",
      "在高铁（300 km/h）等信道快速变化、PMI 反馈严重滞后的场景下，LTE 最适合采用哪种 MIMO 传输模式？",
      { "A. TM4（闭环码本预编码）", "B. TM3（开环大延迟 CDD 空分复用）", "C. 单天线 TM1" }, 1,
      "高速移动时信道相干时间短，基站收到 UE 上报的 PMI 时信道早已变化；TM3 开环大延迟 CDD 无需 PMI 反馈，通过逐子载波循环相位旋转把空间相关转化为频率分集。" },
    { "Turbo 译码像两位侦探围着一张 QPP 乱序密码表打乒乓球：DEC1 把新算出的外信息打乱交给 DEC2，DEC2 核对后再还原交回 DEC1，每打一个来回误码率就断崖式下跌！",
      "LTE 实坑：Max-Log-MAP 译码器传给下一级的外信息必须严格减去系统位 LLR 与先验 LLR（L_e = L_app - L_sys - L_a），否则正反馈自激会让译码瞬间发散！",
      "4G LTE Turbo 码采用 QPP（二次置换多项式）交织器替代 3G 传统交织器的核心硬件优势是什么？",
      { "A. 完全无内存读写冲突（Contention-Free），支持多并行滑窗高速译码", "B. 不需要校验位", "C. 可直接替代 FFT" }, 0,
      "QPP 交织器 Π(i)=(f1·i+f2·i²) mod K 具有严格的代数无冲突特性，允许多个并行 Radix-4 MAP 核同时读写交织内存而不发生 Bank 冲突。" },
    { "TBCC 咬尾卷积码像把一条首尾相连的贪吃蛇：省掉 6 个浪费带宽的归零尾比特，维特比译码器顺着圆环多跑一圈就能自动找准蛇头和蛇尾的唯一接缝！",
      "LTE 实坑：PDCCH 盲检最多要尝试 44 个候选项（多种聚合等级 AL=1/2/4/8 与 DCI 长度），每次维特比回溯后都必须用本机 C-RNTI 对 16-bit CRC 解掩码确认是否属于自己。",
      "为什么 4G LTE PDCCH 采用咬尾卷积码（TBCC）而不是传统归零卷积码？",
      { "A. 省去 6 bit 归零尾比特开销，避免 30~50 bit 短控制包产生显著码率损失", "B. 咬尾卷积码不需要维特比译码", "C. 咬尾卷积码纠错能力强于 Turbo 码" }, 0,
      "对于仅 30~50 bit 的 DCI 短包，传统 K=7 卷积码补 6 个零尾会造成 >12% 的无效码率损失；TBCC 通过令初始状态等于终止状态彻底消除了尾比特开销。" },
    { "LTE 4Tx Householder 码本像 16 面用极简整数反射角打磨好的反光镜：手机算出哪面镜子照得最亮，只回传 4 bit 编号（PMI），基站不用做复杂浮点乘法就能精准聚束！",
      "LTE 实坑：LTE 4-bit CQI (0..15) 同样锚定 10% 初传 BLER，若终端低估干扰导致 CQI 虚高 2 档，会引发连续 HARQ 重传使有效吞吐不升反降。",
      "4G LTE 4Tx 闭环预编码码本（TS 36.211 Table 6.3.4.2.3-2）采用 Householder 反射矩阵的主要工程考量是？",
      { "A. 矩阵元素具有恒模与有限字符集特性，极大降低码本存储与预编码乘法复杂度", "B. 提高子载波间隔", "C. 消除循环前缀" }, 0,
      "Householder 码本由 16 个简单向量 u_n 构造酉矩阵 W_n = I - 2u_n u_n^H/||u_n||²，具备恒模低 PAPR 与极简加减移位实现特性，非常适合低功耗商用终端与基站。" }
};

/* 【芯片/工程简化实践库】针对每一关说明真实基带芯片 (ASIC/DSP) 为降低面积、功耗与延迟所做的经典算法简化 */
static const char *g_eng_simplify_nr[10] = {
    "① IFFT 采用 Radix-2² SDF 流水线结构 + CSD 移位近似复乘，避免大型通用乘法器；② 发射前用 CFR 削峰 + DPD 数字预失真压低 2~3 dB PAPR；③ 接收端采用 10~12 bit 流水线/SAR ADC 配合前端 AGC 动态控幅，在功耗与 256QAM SQNR 间取最佳折中。",
    "① 芯片验证与链路仿真将复杂 3D 电磁射线追踪抽象为稀疏抽头 TDL/CDL 模型；② 双极化 4×4 天线阵列用 Kronecker 空间相关矩阵 (R_tx ⊗ R_rx) 近似建模，在不丢失主特征方向的前提下大幅降低测试复杂度。",
    "① CP 滑窗自相关用单拍差分递推（每样点仅 1 加 1 减）替代整窗重算；② 粗/细 CFO 相位角提取全部改用 CORDIC 向量模式（零乘法器、零 atan2 大查找表）；③ 频域 STO 预去旋复用小尺寸 1/4 周期 sin/cos 对称 ROM。",
    "① 31 阶 Gold 序列由双 LFSR 并行 32-bit 展开，每拍吞吐 32 个比特；② 导频幅度 1/√2 定点化为 ×181>>8（仅 3 次移位加）；③ FD-CDM2 解扩退化为纯蝶形加减 + 右移 1 位（零乘法），Type 1 双 CDM 组按偶/奇子载波双路并行流水。",
    "① 抛弃在线矩阵求逆 (R_pp+σ²I)^-1，将 2D Wiener 拆成可分离的 1D 频域 + 1D 时域滤波；② 预先按 SNR 与时延扩展分档离线算好对称 FIR 系数存入 ROM，在线仅做查表 + 固定抽头乘加（MAC），算力降 100 倍以上。",
    "① 以 RB（12 子载波）为粒度共享一次 R_nn 与 Cholesky 分解（算力降 12 倍）；② 4×4 Cholesky 内的开方/求倒数用牛顿迭代或分段线性 LUT，并加固定对角加载 (1+2^-8) 防止定点开方出负；③ 门限状态机确认无色噪时自动旁路白化退回 MRC 省电。",
    "① 抛弃 O(M^{N_t}) 穷举 MLD，采用 8×4 增广 Givens QRD（CORDIC 实现）统一输出 MMSE 初解与 4 层 RML/K-Best 骨架；② 采用固定宽度剪枝（如 256QAM [80,1,1,1]）保证每拍吞吐恒定；③ 顶层一维切片直出最近点，互补比特缺失时用 Clipped-Max-Log 饱和填充。",
    "① 抛弃指数 log-sum-exp，用 1D 折叠分段线性公式直接算 Gray-QAM Max-Log LLR；② LDPC 译码改用分层调度偏移最小和（Layered OMS/NMS，仅追踪 min1/min2 替代非线性 tanh），LLR 量化到 5~6 bit 定点，校验子/CRC 满足立即早停省电。",
    "① HARQ 环形缓存将 LLR 压缩至 4~5 bit 定点（或非均匀 3-bit 量化）大幅缩减片上 SRAM 面积；② Polar CA-SCL (L=8) 用 min-sum 简化 f 节点，并用 Fast-SSC 识别全冻结/全信息/重复/SPC 子树跳过逐比特递归，译码延迟压低 5~8 倍。",
    "① 避免对每个子载波做精确 SVD，改为按子带平均 H^H H 后用 2~3 次幂迭代或简化 Jacobi 旋转求主奇异值；② PMI 码本采用粗波束+细相位分层搜索；③ CQI 用 EESM/MIESM 等效信噪比查表直接映射 MCS，避免在线精确容量积分。"
};

static const char *g_eng_simplify_lte[10] = {
    "① 20 MHz 固定 2048 点基-2/基-4 FFT 核与上行 SC-FDMA 复用同一套硬件引擎；② Normal CP 首符号 160 / 其余 144 样点由硬件帧定时状态机自动切换，无需软件逐符号干预；③ 发射端加时域加窗/削峰控制带外泄漏（ACLR）。",
    "① LTE 20 MHz 以下常见城市多径相干带宽大于 CRS 6-SC 间隔，接收机固定按 RB 粒度估计通道统计特征；② 双极化 4Tx 信道用固定空间相关模板做链路级校准，简化多天线射频一致性测试。",
    "① 62-SC ZC-PSS 具中心对称性 d(n)=d(61-n)，匹配滤波前先折叠相加再乘系数，乘法器减半；② SSS 频域解扰后用 31 点快速沃尔什-哈达玛变换（FWHT）一次遍历 168 组小区 ID，功耗极低。",
    "① 按 v_shift = PCI mod 6 查表直接取出 4 端口 CRS，无需码分去扩；② 仅在检测到强同频异 v_shift 邻区时按需开启 CRS-IC 重建消除，弱干扰场景直接关闭 CRS-IC 节省约 30% 前端算力。",
    "① 先对 l=0,4,7,11 做时域线性/2-tap Wiener 插值对齐到同符号，使频域导频密度翻倍至每 3 SC 一个；② 频域直接查固定分档 Wiener FIR 系数表，零在线矩阵求逆。",
    "① 与 5G 复用同一套分 RB 级 R_nn 协方差平滑 + Cholesky L^-1 白化硬件核；② 干扰门限未触发时自动旁路 Cholesky 分解退回对角 MRC，显著降低手机待机与轻载功耗。",
    "① TM2 Alamouti 空频块码仅需共轭加减即可线性最优解调（零求逆）；② TM3/TM4 复用 4×4 增广 QRD + MMSE/RML 引擎，Householder 16 码字直接存 ROM 查表无需实时计算。",
    "① 抛弃精确 Log-MAP 的 ln(e^a+e^b) 修正项，商用芯片统一采用 Max-Log-MAP + 0.75 外信息缩放因子（性能损失 <0.15 dB，面积省一半）；② 配合滑动窗（W=32~64）与 Radix-4 一次推 2 bit，将状态度量 SRAM 压减 10 倍以上并支持早停。",
    "① PDCCH 64 状态咬尾卷积码（TBCC）用 2~3 轮回绕维特比（WAVA）替代 64 次全起点穷举搜索，复杂度直降 20 倍；② 盲检不同聚合等级（AL=1/2/4/8）复用同一组 ACS 加比选单元与路径度量 SRAM。",
    "① 不对全带宽做显式 SVD，直接利用子带 H^H H 的迹与行列式快速近似 Rank-1/2/4 互信息；② 4-bit CQI 与固定 Householder PMI 码本通过查表反馈，大幅降低上行 PUCCH/PUSCH 反馈开销。"
};


static int g_edu_submode = 0; /* 0 = 10关交互推导(含步进动画), 1 = 14模块课程/排障/自动评分 */

static void draw_beginner_classroom_view() {
    {
        ImGui::PushStyleColor(ImGuiCol_Button, g_edu_submode == 0 ? ImVec4(0.08f, 0.56f, 0.78f, 1.0f) : ImVec4(0.16f, 0.22f, 0.34f, 1.0f));
        if (ImGui::SmallButton("A. 10关交互精讲 + 本关步进动画##ed0")) g_edu_submode = 0;
        ImGui::PopStyleColor();
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Button, g_edu_submode == 1 ? ImVec4(0.08f, 0.56f, 0.78f, 1.0f) : ImVec4(0.16f, 0.22f, 0.34f, 1.0f));
        if (ImGui::SmallButton("B. 14模块体系课程 / 排障实战 / 自动评分##ed1")) g_edu_submode = 1;
        ImGui::PopStyleColor();
        ImGui::SameLine();
        ImGui::TextDisabled("（已融合 10 关推导 + 14 模块课程 + 27 个引擎/源码步进动画）");
    }
    if (g_edu_submode == 1) {
        ImGui::BeginChild("##EduCourseFull", ImVec2(-1, -1), true);
        draw_edu_course_lab();
        ImGui::EndChild();
        return;
    }
    float avail_w = ImGui::GetContentRegionAvail().x;

    /* 1. 顶部 10 关两行导航栏 */
    {
        float qbar_h = ImGui::GetFrameHeightWithSpacing() * 2.0f + ImGui::GetStyle().WindowPadding.y * 2.0f + S(6.0f);
        ImGui::BeginChild("##QuestBar10", ImVec2(-1, qbar_h), true, ImGuiWindowFlags_NoScrollbar);
        bool is_lte_cls = (g_nrcfg.rat_mode == 1);
        static const char *qnames_nr[10] = {
            "1.发射与OFDM/ADC", "2.多径与双极化信道", "3.两级CFO/STO同步", "4.RAWCE与CDM2/4解扩", "5.2D Wiener信道估计",
            "6.Fused NE与Cholesky", "7.MIMO检测全过程", "8.折叠LLR与LDPC", "9.HARQ与PDCCH Polar", "10.闭环CSI/SVD/PMI"
        };
        static const char *qnames_lte[10] = {
            "1.LTE帧与Turbo分段", "2.3D多径与LTE信道", "3.ZC-PSS/SSS与CP同步", "4.LTE CRS菱形打孔", "5.CRS 4符号2D插值",
            "6.CRS-IC与IRC白化", "7.TM2/TM3/TM4 MIMO", "8.Turbo双BCJR与QPP", "9.PDCCH TBCC维特比", "10.LTE码本PMI与CQI"
        };
        const char **qnames = is_lte_cls ? qnames_lte : qnames_nr;
        float gap = S(20.0f);
        float bw = (avail_w - S(26.0f) - 4.0f * gap) / 5.0f;
        ImDrawList *qdl = ImGui::GetWindowDrawList();
        for (int i = 0; i < 10; i++) {
            bool sel = (g_quest_idx == i);
            ImVec4 col = sel ? ImVec4(0.08f, 0.56f, 0.78f, 1.0f)
                             : (i == 6 ? ImVec4(0.32f, 0.22f, 0.52f, 1.0f) : ImVec4(0.15f, 0.22f, 0.34f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_Button, col);
            if (ImGui::Button(qnames[i], ImVec2(bw, ImGui::GetFrameHeight()))) g_quest_idx = i;
            ImGui::PopStyleColor();
            if (i % 5 != 4) {
                ImVec2 rmax = ImGui::GetItemRectMax(), rmin = ImGui::GetItemRectMin();
                float ym = 0.5f * (rmin.y + rmax.y);
                qdl->AddLine(ImVec2(rmax.x + S(2), ym), ImVec2(rmax.x + gap - S(4), ym), IM_COL32(72, 200, 240, 220), 2.0f);
                qdl->AddTriangleFilled(ImVec2(rmax.x + gap - S(2), ym), ImVec2(rmax.x + gap - S(8), ym - S(4)), ImVec2(rmax.x + gap - S(8), ym + S(4)), IM_COL32(72, 200, 240, 235));
                ImGui::SameLine(0.0f, gap);
            }
        }
        ImGui::EndChild();
    }

    float bit_bar_h = ImGui::GetTextLineHeightWithSpacing() * 3.1f + ImGui::GetStyle().WindowPadding.y * 2.0f + S(12.0f);
    float body_h = std::max(S(260.0f), ImGui::GetContentRegionAvail().y - bit_bar_h - ImGui::GetStyle().ItemSpacing.y);
    float left_w = clampf(avail_w * 0.45f, S(300.0f), avail_w - S(340.0f));

    MimoTeachCalc mimo_c = {};
    if (g_quest_idx == 6) compute_mimo_teach(mimo_c);
    float q8_d0_sq = 0.0f, q8_d1_sq = 0.0f;
    float q10_caps[4] = {0}; int q10_best = 0;

    if (g_pi_anim_play) g_pi_anim_t += ImGui::GetIO().DeltaTime * g_pi_anim_speed;

    /* 2. 左栏 (45%): 阶段感知 14×N 资源网格标注 + 60FPS 流程动画 + 互动参数微沙盒 */
    ImGui::BeginChild("##BegLeftSandbox", ImVec2(left_w, body_h), true);
    {
        bool is_lte_mode = (g_nrcfg.rat_mode == 1);
        ImGui::TextColored(is_lte_mode ? ImVec4(0.98f, 0.78f, 0.30f, 1.0f) : ImVec4(0.45f, 0.95f, 0.65f, 1.0f),
                           "【%s · %d×%d MIMO · 资源网格与 60FPS 动画】",
                           is_lte_mode ? "4G LTE" : "5G NR", g_nrcfg.n_rx, g_nrcfg.n_layers);
        ImGui::SameLine();
        if (ImGui::SmallButton(g_pi_anim_play ? "|| 暂停动画" : "▶ 播放动画")) g_pi_anim_play = !g_pi_anim_play;
        ImGui::SameLine();
        ImGui::SetNextItemWidth(S(74.0f));
        ImGui::SliderFloat("##pi_spd", &g_pi_anim_speed, 0.3f, 2.5f, "%.1fx");
        /* 阶段感知 14×N 时频资源网格: 实时高亮当前关卡所有参与计算的 RE / RB / 符号 */
        draw_stage_re_grid_annotated(g_quest_idx);
        /* 本关专属 60FPS 动画图形化解说 (融合原全流程透视全部动画) */
        draw_stage_anim_embed(g_quest_idx);
        if (g_quest_idx == 0) {
            ImGui::RadioButton("原比特 b=0", &g_sb_tx_b0, 0); ImGui::SameLine(); ImGui::RadioButton("原比特 b=1", &g_sb_tx_b0, 1);
            ImGui::SameLine();
            ImGui::RadioButton("Gold c=0", &g_sb_tx_gold, 0); ImGui::SameLine(); ImGui::RadioButton("Gold c=1", &g_sb_tx_gold, 1);
            if (ImGui::SliderInt("ADC 量化位宽 B (bit)", &g_sb_adc_b, 3, 12)) { g_nrcfg.adc_bits = g_sb_adc_b; start_nr(); }
            draw_sandbox_q1_tx_adc(ImGui::GetContentRegionAvail().x, std::max(S(220.0f), ImGui::GetContentRegionAvail().y - S(6.0f)));
        } else if (g_quest_idx == 1) {
            ImGui::SliderFloat("收发距离 d (m)", &g_sb_d_m, 5.0f, 200.0f, "%.1f m");
            if (ImGui::SliderFloat("载频 f_c (GHz)", &g_cfg.freq_ghz, 0.7f, 28.0f, "%.2f GHz")) run_probe_at(g_rb);
            ImGui::SliderFloat("双极化鉴别度 XPD (dB)", &g_sb_xpd_db, 0.0f, 20.0f, "%.1f dB");
            ImGui::SliderFloat("两径路程差 Δd (m)", &g_sb_delta_d, 1.0f, 35.0f, "%.1f m");
            ImGui::SliderFloat("观察频点 f_k (MHz)", &g_sb_fk_mhz, 0.0f, 24.0f, "%.2f MHz");
            draw_sandbox_q2_multipath(ImGui::GetContentRegionAvail().x, std::max(S(200.0f), ImGui::GetContentRegionAvail().y - S(6.0f)));
        } else if (g_quest_idx == 2) {
            const char *salgs[3] = { "van de Beek (CP盲ML)", "Schmidl & Cox (重复前导)", "Moose / 双DM-RS相位差" };
            ImGui::Combo("经典同步算法##sa", &g_sb_sync_alg, salgs, 3);
            float cfo = (float)g_nrcfg.cfo_hz, sto = (float)g_nrcfg.sto_samples;
            bool ch = false;
            ch |= ImGui::SliderFloat("注入频偏 Δf (Hz)", &cfo, -600.0f, 600.0f, "%+.0f Hz");
            ch |= ImGui::SliderFloat("注入时偏 Δτ (samp)", &sto, -6.0f, 6.0f, "%+.2f");
            bool ce = g_nrcfg.cfo_comp_en != 0, se = g_nrcfg.sto_comp_en != 0;
            if (ImGui::Checkbox("CFO补偿", &ce)) { g_nrcfg.cfo_comp_en = ce ? 1 : 0; ch = true; }
            ImGui::SameLine();
            if (ImGui::Checkbox("STO补偿", &se)) { g_nrcfg.sto_comp_en = se ? 1 : 0; ch = true; }
            if (ch) { g_nrcfg.cfo_hz = cfo; g_nrcfg.sto_samples = sto; start_nr(); }
            draw_sandbox_q3_sync(ImGui::GetContentRegionAvail().x, std::max(S(220.0f), ImGui::GetContentRegionAvail().y - S(6.0f)));
        } else if (g_quest_idx == 3) {
            if (is_lte_mode) {
                ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.30f, 1.0f), "● 4G LTE 模式: 采用 CRS 频分+DTX正交 (无 NR CDM2 码分)");
                ImGui::TextWrapped("当前 PCI=%d -> v_shift = PCI mod 6 = %d | Port 0/1 位于 l=0,4,7,11%s",
                                   g_nrcfg.n_id, g_nrcfg.n_id % 6,
                                   g_nrcfg.n_layers >= 4 ? " | 4Tx 追加 Port 2/3 于 l=1,8" : "");
            } else {
                ImGui::SliderFloat("端口0 真实信道 H0", &g_sb_cdm_h0, -1.0f, 1.0f, "%+.2f");
                ImGui::SliderFloat("端口1 真实信道 H1", &g_sb_cdm_h1, -1.0f, 1.0f, "%+.2f");
                ImGui::SliderFloat("未补偿残余 STO (samp)", &g_sb_cdm_sto, -8.0f, 8.0f, "%+.1f samp");
            }
            draw_sandbox_q4_cdm2(ImGui::GetContentRegionAvail().x, std::max(S(220.0f), ImGui::GetContentRegionAvail().y - S(6.0f)));
        } else if (g_quest_idx == 4) {
            if (ImGui::SliderFloat("导频 SNR (dB)", &g_sb_ce_snr, 0.0f, 26.0f, "%.1f dB")) { g_nrcfg.snr_from_rt3 = 0; g_nrcfg.snr_db = g_sb_ce_snr; start_nr(); }
            ImGui::SliderFloat("相邻导频相关系数 ρ_f", &g_sb_ce_rho, 0.50f, 0.99f, "%.2f");
            int cm = g_nrcfg.ce_mode;
            if (ImGui::RadioButton("LS-Linear", &cm, NR_CE_LS_LINEAR) | (ImGui::SameLine(), ImGui::RadioButton("DFT-RAWCE", &cm, NR_CE_DFT)) | (ImGui::SameLine(), ImGui::RadioButton("2D LMMSE", &cm, NR_CE_LMMSE))) {
                g_nrcfg.ce_mode = cm; start_nr();
            }
            draw_sandbox_q5_ce(ImGui::GetContentRegionAvail().x, std::max(S(220.0f), ImGui::GetContentRegionAvail().y - S(6.0f)));
        } else if (g_quest_idx == 5) {
            float inr = (float)g_nrcfg.interf_inr_db;
            if (ImGui::SliderFloat("同频干扰 INR (dB)", &inr, -10.0f, 20.0f, "%.1f dB")) { g_nrcfg.interf_inr_db = inr; g_nrcfg.interf_rb_start = 4; g_nrcfg.interf_rb_count = 4; start_nr(); }
            bool irc = (g_nrcfg.mrc_en == 0);
            if (ImGui::Checkbox("开启 Cholesky+IRC 白化", &irc)) { g_nrcfg.mrc_en = irc ? 0 : 1; start_nr(); }
            ImGui::SameLine();
            if (ImGui::SmallButton("▶ 播放白化动画")) { g_sb_morph_t = 0.0f; g_sb_morph_play = true; }
            ImGui::SliderFloat("白化进度 t", &g_sb_morph_t, 0.0f, 1.0f, "%.2f");
            draw_sandbox_q6_chol(ImGui::GetContentRegionAvail().x, std::max(S(220.0f), ImGui::GetContentRegionAvail().y - S(6.0f)));
        } else if (g_quest_idx == 6) {
            ImGui::Checkbox("同步主仿真真实 2×2 信道 (SC k)", &g_sb_mimo_live);
            const char *malgs[5] = { "ZF (迫零线性)", "MMSE (最小均方误差)", "MMSE-SIC (V-BLAST串行抵消)", "K-Best / RML (QR树搜索)", "MLD (穷举最大似然)" };
            if (ImGui::Combo("经典MIMO算法##ma", &g_sb_mimo_alg, malgs, 5)) {
                static const int map_eq[5] = { MIMO_ALG_ZF, MIMO_ALG_MMSE, MIMO_ALG_MMSE_SIC, MIMO_ALG_RML, MIMO_ALG_MLD };
                g_nrcfg.eq_mode = map_eq[g_sb_mimo_alg % 5]; start_nr();
            }
            if (!g_sb_mimo_live) {
                ImGui::SliderFloat("空间相关性 ρ (控制条件数 κ)", &g_sb_mimo_rho, 0.0f, 0.94f, "%.2f");
                ImGui::SliderFloat("输入 SNR (dB)", &g_sb_mimo_snr, 2.0f, 24.0f, "%.1f dB");
            } else {
                ImGui::TextColored(ImVec4(0.32f, 0.94f, 0.72f, 1.0f), "● 已实时同步主仿真 SC k=%d 的 H_w 与 y_w (帧 #%u)", g_nr.sc_probe.sc, g_nr_gen);
            }
            ImGui::Columns(2, nullptr, false);
            ImGui::SliderInt("发送符号 s0 (0..3)", &g_sb_mimo_s0, 0, 3); ImGui::NextColumn();
            ImGui::SliderInt("发送符号 s1 (0..3)", &g_sb_mimo_s1, 0, 3);
            ImGui::Columns(1);
            draw_sandbox_q7_mimo(ImGui::GetContentRegionAvail().x, std::max(S(260.0f), ImGui::GetContentRegionAvail().y - S(6.0f)), mimo_c);
        } else if (g_quest_idx == 7) {
            if (!is_lte_mode) {
                const char *lalgs[4] = { "SPA (精确和积 tanh)", "MSA (标准最小和)", "NMS (归一化最小和 α=0.75)", "OMS (偏置最小和 β=0.5)" };
                if (ImGui::Combo("经典LDPC算法##la", &g_sb_ldpc_alg, lalgs, 4)) {
                    static const int lmap[4] = { 3, 2, 1, 0 }; /* SPA=3, MSA=2, NMS=1, OMS=0 */
                    g_nrcfg.ldpc_algo = lmap[g_sb_ldpc_alg & 3];
                    g_nrcfg.ldpc_q_bits = 0; /* 切换浮点对比 SPA/MSA/NMS/OMS 真实差异 */
                    g_nrcfg.ldpc_offset = (g_sb_ldpc_alg == 1) ? 0.0f : 0.5f;
                    start_nr();
                }
            } else {
                ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.30f, 1.0f), "● 4G LTE 模式: 1/3 码率双 RSC Turbo 译码 + QPP 交织 (下方沙盒实时演示 LLR 软输入)");
            }
            ImGui::SliderFloat("接收点 Re(r)", &g_sb_pt_x, -1.30f, 1.30f, "%+.2f");
            ImGui::SliderFloat("噪声标准差 σ_axis", &g_sb_sigma, 0.08f, 0.60f, "%.2f");
            ImGui::RadioButton("b0 符号位", &g_sb_bit_sel, 0); ImGui::SameLine(); ImGui::RadioButton("b1 折叠位", &g_sb_bit_sel, 1);
            ImGui::Columns(3, nullptr, false);
            ImGui::SliderFloat("q0", &g_sb_q0, -4.0f, 4.0f, "%+.1f"); ImGui::NextColumn();
            ImGui::SliderFloat("q1", &g_sb_q1, -8.0f, 8.0f, "%+.1f"); ImGui::NextColumn();
            ImGui::SliderFloat("q2", &g_sb_q2, -8.0f, 8.0f, "%+.1f");
            ImGui::Columns(1);
            draw_sandbox_q8_llr(ImGui::GetContentRegionAvail().x, std::max(S(210.0f), ImGui::GetContentRegionAvail().y - S(6.0f)), &q8_d0_sq, &q8_d1_sq);
        } else if (g_quest_idx == 8) {
            int hm = g_nrcfg.harq_mode;
            if (ImGui::RadioButton("HARQ-CC (追赶合并)", &hm, NR_HARQ_CC) | (ImGui::SameLine(), ImGui::RadioButton("HARQ-IR (增量冗余)", &hm, NR_HARQ_IR))) {
                g_nrcfg.harq_mode = hm; start_nr();
            }
            if (!is_lte_mode) {
                const char *palgs[2] = { "SC (连续消除译码)", "CA-SCL (CRC辅助列表译码 L=8)" };
                if (ImGui::Combo("经典Polar算法##pa", &g_sb_polar_alg, palgs, 2)) {
                    g_nrcfg.polar_algo = g_sb_polar_alg;
                    start_nr();
                }
                ImGui::SliderFloat("Polar 输入 L0", &g_sb_pol_l0, -6.0f, 6.0f, "%+.2f");
                ImGui::SliderFloat("Polar 输入 L1", &g_sb_pol_l1, -6.0f, 6.0f, "%+.2f");
                ImGui::RadioButton("u0 = 0", &g_sb_pol_u0, 0); ImGui::SameLine(); ImGui::RadioButton("u0 = 1", &g_sb_pol_u0, 1);
                draw_sandbox_q9_polar(ImGui::GetContentRegionAvail().x, std::max(S(220.0f), ImGui::GetContentRegionAvail().y - S(6.0f)));
            } else {
                ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.30f, 1.0f),
                    "● 真实 LTE PDCCH (TS 36.212 §5.1.3.1): TBCC K=7 (64状态环绕维特比) + CRC16-RNTI");
                ImGui::TextColored(g_nr.pdcch_crc_ok ? ImVec4(0.32f, 0.96f, 0.62f, 1.0f) : ImVec4(0.98f, 0.45f, 0.45f, 1.0f),
                    "   实测 DCI 译码结果: CRC16-RNTI %s | 误比特=%d | 码长=144 bit (3×48)",
                    g_nr.pdcch_crc_ok ? "通过 ✓" : "失败 ✗", g_nr.pdcch_bit_errors);
            }
        } else {
            ImGui::SliderFloat("天线间信道相位差 φ (°)", &g_sb_pmi_phi, -180.0f, 180.0f, "%+.0f°");
            ImGui::SliderFloat("链路 SNR (dB)", &g_sb_pmi_snr, 0.0f, 24.0f, "%.1f dB");
            bool pe = g_nrcfg.pmi_precoding_en != 0;
            if (ImGui::Checkbox(is_lte_mode ? "全链路开启 LTE TM4 码本闭环预编码" : "全链路开启 Type I PMI 闭环预编码", &pe)) { g_nrcfg.pmi_precoding_en = pe ? 1 : 0; start_nr(); }
            draw_sandbox_q10_pmi(ImGui::GetContentRegionAvail().x, std::max(S(220.0f), ImGui::GetContentRegionAvail().y - S(6.0f)), q10_caps, &q10_best);
        }
    }
    ImGui::EndChild();

    ImGui::SameLine();

    /* 3. 右栏 (54%): 从头开始的极度详细推导 + 全部矩阵展开 + 可调数值代入 */
    ImGui::BeginChild("##BegRightDeriv", ImVec2(-1, body_h), true);
    {
        int &st = g_deriv_step[g_quest_idx];
        int smax = g_deriv_max[g_quest_idx];
        ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f), "【从头推导 · 每步讲解与完整矩阵/数值展开】第 %d / %d 步", st, smax);
        if (ImGui::SmallButton("◀ 上一步") && st > 1) st--;
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.08f, 0.56f, 0.78f, 1.0f));
        if (ImGui::SmallButton("下一步推导 ▶") && st < smax) st++;
        ImGui::PopStyleColor();
        ImGui::SameLine();
        if (ImGui::SmallButton("全部展开")) st = smax;
        ImGui::SameLine();
        if (ImGui::SmallButton("从第1步重来")) { st = 1; g_teach_autoplay = false; }
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Button, g_teach_autoplay ? ImVec4(0.84f, 0.34f, 0.16f, 1.0f) : ImVec4(0.10f, 0.56f, 0.38f, 1.0f));
        if (ImGui::SmallButton(g_teach_autoplay ? "|| 暂停自动推演" : "▶ 自动逐步推演")) {
            g_teach_autoplay = !g_teach_autoplay;
            if (g_teach_autoplay && st >= smax) st = 1;
            g_teach_timer = 0.0f;
        }
        ImGui::PopStyleColor();
        if (g_teach_autoplay) {
            g_teach_timer += ImGui::GetIO().DeltaTime;
            if (g_teach_timer >= 3.5f) {
                g_teach_timer = 0.0f;
                if (st < smax) st++; else g_teach_autoplay = false;
            }
        }
        bool is_lte_r = (g_nrcfg.rat_mode == 1);
        bool *qdone_arr = is_lte_r ? g_quiz_done_lte : g_quiz_done;
        int  *qsel_arr  = is_lte_r ? g_quiz_sel_lte  : g_quiz_sel;
        int mastered = 0;
        for (int mq = 0; mq < 10; mq++) if (qdone_arr[mq]) mastered++;
        ImGui::SameLine();
        ImGui::TextColored(mastered >= 10 ? ImVec4(0.32f, 0.96f, 0.62f, 1.0f) : ImVec4(0.98f, 0.80f, 0.30f, 1.0f),
                           "  ★ %s 掌握: %d / 10 关", is_lte_r ? "LTE" : "NR", mastered);
        ImGui::Separator();

        /* 【生活类比 + 芯片/工程避坑】双高亮速览卡 */
        {
            const TeachInsight &ins = is_lte_r ? g_teach_insights_lte[g_quest_idx] : g_teach_insights[g_quest_idx];
            ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.08f, 0.14f, 0.22f, 0.94f));
            ImGui::BeginChild("##InsightCard", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
            ImGui::TextColored(ImVec4(0.38f, 0.92f, 0.72f, 1.0f), "[直觉] 一句话直觉类比:");
            ImGui::SameLine(); ImGui::TextWrapped("%s", ins.analogy);
            ImGui::TextColored(ImVec4(0.98f, 0.72f, 0.30f, 1.0f), "[避坑] 芯片/工程避坑:");
            ImGui::SameLine(); ImGui::TextWrapped("%s", ins.pitfall);
            ImGui::Separator();
            const ProtoEncyclopedia &pe = is_lte_r ? g_proto_ency_lte[g_quest_idx] : g_proto_ency[g_quest_idx];
            ImGui::TextColored(is_lte_r ? ImVec4(0.98f, 0.80f, 0.30f, 1.0f) : ImVec4(0.42f, 0.78f, 1.0f, 1.0f),
                               is_lte_r ? "[协议] 4G LTE 3GPP 协议规范: %s" : "[协议] 5G NR 3GPP 协议规范: %s", pe.spec_ref);
            ImGui::TextColored(ImVec4(0.82f, 0.70f, 1.0f, 1.0f), "[设计] 为什么这么设计 (通俗+专业):");
            ImGui::TextWrapped("%s", pe.why_design);
            ImGui::TextColored(ImVec4(0.45f, 0.92f, 0.88f, 1.0f), is_lte_r ? "[演进] 3G→4G 演进与 5G 对比:" : "[演进] 4G→5G 演进与权衡:");
            ImGui::SameLine(); ImGui::TextWrapped("%s", pe.evolution);
            ImGui::TextColored(ImVec4(0.95f, 0.65f, 0.98f, 1.0f), "[芯片] 芯片/工程简化实践:");
            ImGui::SameLine(); ImGui::TextWrapped("%s", is_lte_r ? g_eng_simplify_lte[g_quest_idx] : g_eng_simplify_nr[g_quest_idx]);
            ImGui::EndChild();
            ImGui::PopStyleColor();
        }
        {
            static const char *q_anim_mod[10] = { "M05", "M06", "M07", "M02", "M08", "M09", "M09", "M03", "M04", "M10" };
            if (ImGui::CollapsingHeader("[动画] 本关真实引擎 & 源码步进动画 (点击单步回放 / 导出HTML)")) {
                draw_anim_module_section(q_anim_mod[g_quest_idx % 10]);
            }
        }

        char nb[280], tk[220];
        char a00[28], a01[28], a10[28], a11[28], b00[28], b01[28], b10[28], b11[28];

        /* 【4-Rx / 4×4 MIMO 实时同步提示条】切换 4×2 或 4×4 时立即更新维度与算法说明 */
        if (g_nrcfg.n_rx >= 4 && (g_quest_idx == 3 || g_quest_idx == 5 || g_quest_idx == 6 || g_quest_idx == 9)) {
            ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.08f, 0.20f, 0.28f, 0.94f));
            ImGui::BeginChild("##Mimo4RxBanner", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
            if (g_quest_idx == 3)
                ImGui::TextColored(ImVec4(0.35f, 0.95f, 0.85f, 1.0f),
                    is_lte_r ? " 当前为 %d×%d 4收模式: LTE 4Tx 在 l=1,8 追加 Port 2/3 CRS，频分+DTX正交分离全部 4 端口。"
                             : " 当前为 %d×%d 4收模式: 5G NR 按 TS 38.211 §7.4.1.1.2 启用 Type 1 双 CDM 组 (CDM0 偶SC: P1000/1001 + CDM1 奇SC: P1002/1003)，组内各做 FD-CDM2！",
                    g_nrcfg.n_rx, g_nrcfg.n_layers);
            else if (g_quest_idx == 5) {
                const NrScProbe &sp4 = g_nr.sc_probe;
                ImGui::TextColored(ImVec4(0.35f, 0.95f, 0.85f, 1.0f),
                    " 当前为 %d×%d 4收模式: R_nn ∈ C^{4×4} (diag=[%.3f, %.3f, %.3f, %.3f])，4×4 Cholesky L diag=[%.3f, %.3f, %.3f, %.3f]，可同时零陷 3 路干扰！",
                    g_nrcfg.n_rx, g_nrcfg.n_layers,
                    sp4.rn4_re[0], sp4.rn4_re[5], sp4.rn4_re[10], sp4.rn4_re[15],
                    sp4.chol4_re[0], sp4.chol4_re[5], sp4.chol4_re[10], sp4.chol4_re[15]);
            }
            else if (g_quest_idx == 6)
                ImGui::TextColored(ImVec4(0.35f, 0.95f, 0.85f, 1.0f),
                    g_nrcfg.n_layers == 4
                    ? " 当前为 4×4 MIMO (4收4流): 白化信道 H_w ∈ C^{4×4}，采用 4×4 增广 QRD / MMSE / SIC / RML 并行解调 4 个独立数据流（峰值速率翻倍）。"
                    : " 当前为 4×2 MIMO (4收2流): 4 根接收天线解调 2 路数据流 (H_w ∈ C^{4×2})，具备 2 阶额外接收分集与极强抗干扰余量！");
            else
                ImGui::TextColored(ImVec4(0.35f, 0.95f, 0.85f, 1.0f),
                    " 当前为 %d×%d 4收模式: 实测 Jacobi SVD σ=[%.2f, %.2f, %.2f, %.2f] | κ=%.1f | 3GPP 推荐秩 RI=%d。",
                    g_nrcfg.n_rx, g_nrcfg.n_layers,
                    g_nr.singular_s[0], g_nr.singular_s[1], g_nr.singular_s[2], g_nr.singular_s[3],
                    g_nr.mimo_cond_num, g_nr.csi_ri);
            ImGui::EndChild();
            ImGui::PopStyleColor();
        }

        /* 【4G LTE 专属步进数学推导】本质不同的关卡 (Q1/Q3/Q4/Q5/Q7/Q8/Q9/Q10) 使用真实 TS 36.211/36.212/36.213 推导，Q2/Q6 复用物理与白化推导 */
        bool handled_lte_deriv = false;
        if (is_lte_r) {
            char lb1[180], lb2[180], lb3[180], lb4[180];
            if (g_quest_idx == 0) {
                handled_lte_deriv = true;
                snprintf(lb3, sizeof(lb3), "R=%.2f,\\quad \\text{当前实测吞吐}=%.1f\\,\\text{Mbps}", g_nr.code_rate, g_nr.throughput_mbps);
                snprintf(lb4, sizeof(lb4), "B=%d\\,\\text{bit}\\Rightarrow \\text{SQNR}_{max}\\approx %.1f\\,\\text{dB}", g_sb_adc_b, 6.02f * g_sb_adc_b + 1.76f);
                if (st >= 1) draw_deriv_step_card(1, "LTE Type-1 10ms 无线帧与固定 15 kHz 参数集 (TS 36.211 §4.1)",
                    "4G LTE FDD 将 10 ms 无线帧均分为 10 个 1 ms 子帧（TTI），每个子帧含 2 个 0.5 ms 时隙共 14 个 Normal CP OFDM 符号，子载波间隔固定 Δf = 15 kHz。",
                    "T_{frame} = 10\\,ms = 10\\times T_{subframe},\\quad \\Delta f = 15\\,kHz,\\quad T_u = 66.67\\,\\mu s",
                    "N_{CP,0}=160\\,(5.21\\,\\mu s),\\quad N_{CP,1..6}=144\\,(4.69\\,\\mu s)",
                    "4.69 μs Normal CP 可无 ISI 吸收高达 1.4 km 路程差的多径（覆盖 EPA/EVA/ETU 全部宏蜂窝模型）。");
                if (st >= 2) draw_deriv_step_card(2, "1/3 码率 8 状态双 RSC Turbo 编码 (TS 36.212 §5.1.3.2)",
                    "发端将传输块附着 CRC24A 并按最大 6144 bit 切分为码块，送入两个并行级联的 8 状态递归系统卷积编码器 (RSC)，输出系统位 d^(0) 与两路校验位 d^(1), d^(2)。",
                    "G(D) = \\left[1,\\; \\frac{g_1(D)}{g_0(D)}\\right],\\quad g_0(D)=1+D^2+D^3\\,(13_8),\\; g_1(D)=1+D+D^3\\,(15_8)",
                    "R_{mother} = 1/3,\\quad K_{max} = 6144\\,\\text{bit}",
                    "每个 RSC 尾部自动补 3 个归零尾比特（共 12 个编码尾比特），保证初始与终止状态均回到全 0。");
                if (st >= 3) draw_deriv_step_card(3, "32 列子块交织与虚拟环形缓冲速率匹配 (TS 36.212 §5.1.4.1)",
                    "三路比特分别写入 32 列矩阵并按固定列置换表打散，再以“系统位在前、P1/P2 交替在后”拼入虚拟环形缓冲，按 RV0/RV2/RV3/RV1 起始地址 k_0 读出适配 PDSCH 容量。",
                    "k_0 = R_{sub}\\cdot\\left(2\\left\\lceil\\frac{N_{cb}}{8 R_{sub}}\\right\\rceil rv_{idx} + 2\\right),\\quad rv_{idx}\\in\\{0,2,3,1\\}",
                    lb3, "与 5G NR LDPC 强打孔前 2Zc 不同，LTE Turbo RV0 直接从系统位起始处读出，保证初传极佳自译码能力。");
                if (st >= 4) draw_deriv_step_card(4, "Gray-QAM 调制与固定 15 kHz IFFT/ADC 量化",
                    "速率匹配后的比特经 31 阶 Gold 序列加扰并映射为 QPSK/16QAM/64QAM/256QAM，经 IFFT 变换为时域 OFDM 符号并加 Normal CP 发送。",
                    "\\text{SQNR}_{dB} \\approx 6.02\\,B + 1.76 - \\text{PAPR}_{dB}",
                    lb4, "高阶 64/256QAM 对 ADC 动态范围和功放回退极其敏感，必须做好 AGC 电平控制。");
            } else if (g_quest_idx == 2) {
                handled_lte_deriv = true;
                snprintf(lb1, sizeof(lb1), "u=%d\\,(N_{ID}^{(2)}=%d):\\; \\rho=[%.2f,\\,%.2f,\\,%.2f]",
                         g_nr.pss_nid2_est==0?25:(g_nr.pss_nid2_est==1?29:34), g_nr.pss_nid2_est, g_nr.pss_corr[0], g_nr.pss_corr[1], g_nr.pss_corr[2]);
                snprintf(lb2, sizeof(lb2), "N_{ID}^{(1)}=%d,\\; N_{ID}^{(2)}=%d \\Rightarrow \\text{PCI}=3\\times%d+%d=%d",
                         g_nr.sss_nid1_est, g_nr.pss_nid2_est, g_nr.sss_nid1_est, g_nr.pss_nid2_est, g_nr.pci_est);
                snprintf(lb3, sizeof(lb3), "\\text{STO}_{coarse}=%+.1f\\,\\text{samp},\\quad \\text{CFO}_{coarse}=%+.1f\\,\\text{Hz}",
                         g_nr.sto_coarse_samp, g_nr.cfo_coarse_hz);
                snprintf(lb4, sizeof(lb4), "\\text{STO}_{res}=%+.2f\\,\\text{samp},\\quad f_d=%.1f\\,\\text{Hz}",
                         g_nr.sto_res_samp, g_nr.doppler_hz);
                if (st >= 1) draw_deriv_step_card(1, "62 子载波 Zadoff-Chu 主同步信号 PSS (TS 36.211 §6.11.1.1)",
                    "LTE PSS 位于 SF0/SF5 时隙 0 的最后一个符号 (l=6) 中心 6 PRB，跳过 DC 直流子载波共占 62 个激活子载波，使用 3 个互质根 u∈{25, 29, 34}。",
                    "d_u(n) = e^{-j\\frac{\\pi u n(n+1)}{63}}\\; (n\\le 30),\\quad e^{-j\\frac{\\pi u (n+1)(n+2)}{63}}\\; (31\\le n\\le 61)",
                    lb1, "ZC 序列具备 CAZAC 恒包络零自相关特性；但大频偏下会产生定时-频偏耦合伪峰，因此 5G NR 改用 127 点 m-序列。");
                if (st >= 2) draw_deriv_step_card(2, "双 31 点 m-序列辅同步信号 SSS 与 504 PCI (TS 36.211 §6.11.2.1)",
                    "LTE SSS 紧挨 PSS 位于 l=5，由 s̃(i)、c̃(i)、z̃(i) 三条 31 阶 m-序列交织加扰构成，唯一编码 N_ID^(1) ∈ [0, 167] 并区分 SF0 与 SF5 半帧边界。",
                    "d(2n)=s_0^{(m_0)}(n)c_0(n),\\quad d(2n+1)=s_1^{(m_1)}(n)c_1(n)z_1^{(m_0)}(n),\\quad N_{ID}^{cell}=3N_{ID}^{(1)}+N_{ID}^{(2)}",
                    lb2, "FDD 下 SSS(l=5) 与 PSS(l=6) 相邻，接收机可直接复用 PSS 信道估计对 SSS 做相干解调！");
                if (st >= 3) draw_deriv_step_card(3, "van de Beek Normal CP 盲粗同步 (4.69 μs 保护间隔)",
                    "利用 Normal CP 144 样点与符号尾部的精确相关性，同时盲估粗定时偏移 STO 与小数倍频偏 FFO。",
                    "\\hat{\\theta}_{ML}=\\arg\\max_d(|\\gamma(d)|-\\rho\\Phi(d)),\\quad \\widehat{\\Delta f}_{FFO}=-\\frac{\\Delta f}{2\\pi}\\angle\\gamma(\\hat{\\theta})",
                    lb3, "CP 相关峰同时锁定符号边界与 ±7.5 kHz 内的小数倍频偏。");
                if (st >= 4) draw_deriv_step_card(4, "基于 4 符号 CRS (l=0,4,7,11) 的细 CFO/STO 闭环跟踪",
                    "LTE 全带常开 CRS 在 1 ms 内出现 4 次，接收机通过跨符号 CRS 共轭相关持续跟踪高速多普勒频偏与时钟漂移。",
                    "\\widehat{\\Delta f}_{fine}=\\frac{1}{2\\pi\\Delta t_{CRS}}\\angle\\!\\left(\\sum_p H_{l=11}(p)H^*_{l=0}(p)\\right)",
                    lb4, "4 符号常开 CRS 让 LTE 细同步极易实现，但代价是基站空闲时无法深度休眠节能。");
            } else if (g_quest_idx == 3) {
                handled_lte_deriv = true;
                int vsh = g_nr.pci_est % 6;
                snprintf(lb1, sizeof(lb1), "N_{ID}^{cell}=%d,\\quad N_{CP}=1\\,(\\text{Normal CP})", g_nr.pci_est);
                snprintf(lb2, sizeof(lb2), "v_{shift} = %d \\bmod 6 = %d \\Rightarrow k = 6m + (v + %d)\\bmod 6", g_nr.pci_est, vsh, vsh);
                snprintf(lb3, sizeof(lb3), "\\text{Array}=%d\\times%d,\\quad \\text{CRS Overhead}=%s", g_nrcfg.n_rx, g_nrcfg.n_layers, g_nrcfg.n_layers>=4 ? "14.3\\%" : "9.5\\%");
                snprintf(lb4, sizeof(lb4), "\\text{CE NMSE} = %.2f\\,\\text{dB}", g_nr.ce_mse_db);
                if (st >= 1) draw_deriv_step_card(1, "LTE CRS 伪随机序列初始化 c_init (TS 36.211 §6.10.1.1)",
                    "每个 OFDM 符号 l 上的 CRS 由 31 阶 Gold 序列按时隙号 n_s、符号号 l、小区 PCI 和 CP 类型生成 QPSK 参考符号。",
                    "c_{init} = 2^{10}(7(n_s+1)+l+1)(2N_{ID}^{cell}+1) + 2N_{ID}^{cell} + N_{CP}",
                    lb1, "与 5G NR DM-RS 按用户/时隙动态触发不同，LTE CRS 绑定小区 PCI 且全带宽全子帧常开。");
                if (st >= 2) draw_deriv_step_card(2, "频移 v_shift = PCI mod 6 与菱形时频网格 (TS 36.211 §6.10.1.2)",
                    "为了避免相邻小区 CRS 发生同频碰撞，协议将各小区 CRS 沿频域平移 v_shift = N_ID^cell mod 6 个子载波，并在 l=0,4,7,11 交错 3 SC 构成菱形网格。",
                    "k = 6m + (v + v_{shift})\\bmod 6,\\quad v_{shift} = N_{ID}^{cell}\\bmod 6",
                    lb2, "频移使最多 6 个相邻小区的 CRS 相互错开，但邻区仍可能碰撞服务小区 PDSCH 数据 RE。");
                if (st >= 3) draw_deriv_step_card(3, "FDM + DTX 静默打孔实现多端口正交（无 CDM2 蝶形解扩）",
                    "当 Port 0 在某 RE 发射 CRS 时，Port 1/2/3 必须在该 RE 上静默不发信号（DTX）；4×4 MIMO 在 l=1,8 追加 Port 2/3 CRS。",
                    "r_{p}(k,l)=0\\;\\text{whenever}\\;(k,l)\\in\\Omega_{CRS}^{(q)},\\; q\\neq p",
                    lb3, "FDM+DTX 无需跨子载波 CDM 正交假设，对大 STO 更鲁棒，但 4Tx CRS 开销高达 14.3%%。");
                if (st >= 4) draw_deriv_step_card(4, "LS 导频原始信道提取与频域 DFT 去噪",
                    "接收端直接在各端口专属 CRS RE 上乘以本地 Gold 共轭序列 r*(k,l) 得到原始估计 H_raw，再经时延域加窗去除带外白噪。",
                    "\\hat{H}_{raw,p}(k,l) = y(k,l)\\cdot r^*_{l,n_s}(m)",
                    lb4, "提取出的 4 符号 CRS 网格将直接送入下一关进行双级 2D 菱形插值。");
            } else if (g_quest_idx == 4) {
                handled_lte_deriv = true;
                snprintf(lb2, sizeof(lb2), "\\text{CE NMSE} = %.2f\\,\\text{dB}", g_nr.ce_mse_db);
                snprintf(lb3, sizeof(lb3), "f_d = %.1f\\,\\text{Hz},\\quad l_{CRS}\\in\\{0,4,7,11\\}", g_nr.doppler_hz);
                snprintf(lb4, sizeof(lb4), "\\text{Array} = %d\\times%d\\,\\text{MIMO}", g_nrcfg.n_rx, g_nrcfg.n_layers);
                if (st >= 1) draw_deriv_step_card(1, "Comb-6 频域采样与 4 符号交错菱形等效密度",
                    "单符号上 CRS 每 6 个子载波出现 1 次（90 kHz 间隔），l=0 与 l=4 错开 3 个子载波，低速下等效为每 3 SC (45 kHz) 的菱形网格。",
                    "\\Delta f_{pil,1sym}=6\\Delta f=90\\,kHz,\\quad \\Delta f_{pil,diamond}=3\\Delta f=45\\,kHz",
                    "\\tau_{max,nyq}=\\frac{1}{2\\Delta f_{pil,diamond}} \\approx 11.1\\,\\mu s > 4.69\\,\\mu s",
                    "菱形交错采样使 LTE 在远超 Normal CP 的超大时延扩展下依然不会发生频域混叠！");
                if (st >= 2) draw_deriv_step_card(2, "第 1 级：频域 LMMSE / Wiener 滤波去噪",
                    "利用频域自相关矩阵 R_hp 与噪声方差 σ² 构造最优线性滤波器，把稀疏 CRS 导频插值到全部 12N_RB 个子载波并抑制高斯噪声。",
                    "\\mathbf{w}_f = \\mathbf{r}_{kp}^H(\\mathbf{R}_{pp} + \\sigma^2 \\mathbf{I})^{-1}",
                    lb2, "相比简单线性插值，频域 Wiener 滤波可在中等 SNR 下降低 4~6 dB 信道估计误差。");
                if (st >= 3) draw_deriv_step_card(3, "第 2 级：时域 4 符号 CRS (l=0,4,7,11) Jakes-Wiener 内插",
                    "结合最大多普勒频移 f_d 对应的零阶贝塞尔自相关 J_0(2πf_d Δt)，对 l=0,4,7,11 四列 CRS 做最优加权内插得到其余 10 个数据符号的信道。",
                    "R_t(\\Delta l) = J_0(2\\pi f_d \\cdot \\Delta l \\cdot T_{sym}),\\quad l_{CRS}\\in\\{0,4,7,11\\}",
                    lb3, "密集的 4 列 CRS 使 LTE 天然具备极强的高铁 350 km/h 快衰落跟踪能力。");
                if (st >= 4) draw_deriv_step_card(4, "4Tx 场景下 Port 2/3 (l=1,8) 时域密度减半补偿",
                    "4×4 MIMO 中 Port 2/3 仅在 l=1,8 发射（每个子帧仅 2 符号），高速移动时必须跨子帧联合前/后子帧的 l=8/l=1 进行多子帧时域插值。",
                    "l_{Port2/3} \\in \\{1, 8\\}\\;(\\text{2 symbols/subframe})",
                    lb4, "这也是 4G LTE 4×4 在高速场景下 Port 2/3 估计精度略低于 Port 0/1 的协议根源。");
            } else if (g_quest_idx == 6) {
                handled_lte_deriv = true;
                snprintf(lb3, sizeof(lb3), "\\text{Array}=%d\\times%d,\\quad \\text{Post-SINR}=%+.1f\\,\\text{dB}", g_nrcfg.n_rx, g_nrcfg.n_layers, g_nr.post_sinr_db);
                snprintf(lb4, sizeof(lb4), "\\text{EVM}=%.1f\\%%,\\quad \\text{BER}=%.2e", g_nr.evm_pct, g_nr.ber);
                if (st >= 1) draw_deriv_step_card(1, "TM2 发射分集：2×2 Alamouti 空频分组码 SFBC (TS 36.211 §6.3.4.3)",
                    "低 SNR 或小区边缘场景采用 TM2，将相邻两个子载波上的符号 (s0, s1) 编码为正交矩阵发射，收端仅需线性共轭合并即可获得满 2 阶分集。",
                    "\\mathbf{X}_{SFBC} = \\frac{1}{\\sqrt{2}}\\begin{bmatrix} s_0 & -s_1^* \\\\ s_1 & s_0^* \\end{bmatrix},\\quad \\hat{s}_0 = h_0^* y_0 + h_1 y_1^*",
                    "\\text{2nd-order Tx Diversity, No PMI required}",
                    "TM2 牺牲了双流峰值速率，换取小区边缘最稳健的覆盖与极低解调复杂度。");
                if (st >= 2) draw_deriv_step_card(2, "TM3 开环空分复用：大延迟 CDD (TS 36.211 §6.3.4.2.2)",
                    "高铁高速场景 PMI 反馈严重滞后，TM3 在发端施加逐子载波循环相位旋转矩阵 D(i) 与酉矩阵 U，把空间相关性打散为频率分集。",
                    "\\mathbf{y}(i) = \\mathbf{H}(i)\\,\\mathbf{W}(i)\\,\\mathbf{D}(i)\\,\\mathbf{U}\\,\\mathbf{x}(i) + \\mathbf{n}(i)",
                    "\\mathbf{D}(i)=\\text{diag}(1, e^{-j2\\pi i/2})",
                    "TM3 兼顾高移动性与多流峰值速率，是 4G 高铁专网最核心的 MIMO 模式。");
                if (st >= 3) draw_deriv_step_card(3, "TM4 闭环码本预编码与双码字 (CW0+CW1) 层映射",
                    "中低速高 SNR 下切换 TM4，基站按 UE 上报的 PMI 应用闭环预编码 W，2~4 层采用双码字（CW0 映射层 0/1，CW1 映射层 2/3）分别独立做 Turbo 编码与 HARQ。",
                    "\\mathbf{H}_{eff} = \\mathbf{H}\\cdot\\mathbf{W}_{PMI},\\quad \\mathbf{y}_w = \\mathbf{L}^{-1}\\mathbf{H}_{eff}\\mathbf{x} + \\tilde{\\mathbf{n}}",
                    lb3, "接收端经 Cholesky 白化后，完全复用增广 Givens QRD + MMSE / MMSE-SIC / RML 树搜索完成多流解调。");
                if (st >= 4) draw_deriv_step_card(4, "白化增广 QRD 与 RML 树搜索输出软 LLR",
                    "对白化信道做增广 QR 分解并结合超球半径剪枝，输出各层每比特的最大似然软信息 LLR 送入后续 Turbo 译码器。",
                    "\\begin{bmatrix}\\mathbf{H}_w\\\\ \\sigma\\mathbf{I}\\end{bmatrix}=\\mathbf{Q}\\mathbf{R},\\quad \\text{LLR}(b_k) = \\frac{1}{2\\sigma^2}\\left(\\min_{b_k=1}d^2 - \\min_{b_k=0}d^2\\right)",
                    lb4, "MIMO 检测器的软信息精度直接决定了后续 Turbo 双 BCJR 迭代的收敛速度。");
            } else if (g_quest_idx == 7) {
                handled_lte_deriv = true;
                float q8_llr_now = (q8_d1_sq - q8_d0_sq) / (2.0f * std::max(0.005f, g_sb_sigma * g_sb_sigma));
                snprintf(lb1, sizeof(lb1), "r_I=%+.2f,\\; \\sigma=%.2f \\Rightarrow \\text{LLR}=%+.2f", g_sb_pt_x, g_sb_sigma, q8_llr_now);
                snprintf(lb4, sizeof(lb4), "\\text{BitErrors}=%d,\\quad \\text{CRC}=%s", g_nr.bit_errors, g_nr.crc_ok ? "PASS" : "FAIL");
                if (st >= 1) draw_deriv_step_card(1, "Gray-QAM 分段线性折叠 LLR 软解调（与 5G 复用）",
                    "无论是 LTE Turbo 还是 5G LDPC，均衡后的复数星座符号都必须先转化为精确的 Max-Log-MAP 比特对数似然比 LLR。",
                    "\\text{LLR}(b_k) = \\frac{1}{2\\sigma_{axis}^2}\\left(\\min_{s\\in S_1}|r-s|^2 - \\min_{s\\in S_0}|r-s|^2\\right)",
                    lb1, "硬判决会直接损失 2~3 dB 编码增益，软 LLR 是 Turbo 迭代发挥威力的前提。");
                if (st >= 2) draw_deriv_step_card(2, "双 RSC Max-Log-MAP (BCJR) 前向 α 与后向 β 状态递归",
                    "每个分量译码器在 8 状态网格图上执行前向递归 α_k(s) 与后向递归 β_k(s)，由分支度量 γ_k(s',s) 算出每比特的后验对数似然比 L_app。",
                    "L_{app}(u_k) = \\max^*_{u_k=0}(\\alpha_{k-1}+\\gamma_k+\\beta_k) - \\max^*_{u_k=1}(\\alpha_{k-1}+\\gamma_k+\\beta_k)",
                    "\\text{8-State RSC: } g_0=13_8,\\; g_1=15_8",
                    "工程芯片常用 Max-Log-MAP（省略修正项并乘 0.75 外信息缩放因子）兼顾性能与面积。");
                if (st >= 3) draw_deriv_step_card(3, "QPP 无冲突二次置换多项式交织器 (TS 36.212 Table 5.1.3-3)",
                    "DEC1 算出的外信息经 QPP 交织器打乱后作为先验信息送入 DEC2，代数无冲突特性允许多个并行滑窗核同时读写内存。",
                    "\\Pi(i) = (f_1\\cdot i + f_2\\cdot i^2)\\bmod K,\\quad i=0,1,\\dots,K-1",
                    "K=40\\Rightarrow (3,10);\\quad K=6144\\Rightarrow (263,480)",
                    "这是 LTE Turbo 能跑到百兆级吞吐的核心硬件创新，彻底取代了 3G 易冲突的矩阵交织器。");
                if (st >= 4) draw_deriv_step_card(4, "外信息扣除与乒乓迭代收敛 (L_e = L_app - L_sys - L_a)",
                    "每次半迭代传给对方的只能是“新发现的证据”（外信息），必须严格减去系统位 LLR 与对方刚传来的先验 LLR，通常 6~8 次整迭代即可收敛。",
                    "L_{e,1\\to 2} = L_{app,1} - L_{sys} - L_{a,1},\\qquad L_{a,2} = \\Pi(L_{e,1\\to 2})",
                    lb4, "若忘记扣除 L_sys 和 L_a，正反馈自激会在 2 轮内让外信息爆炸发散。");
            } else if (g_quest_idx == 8) {
                handled_lte_deriv = true;
                snprintf(lb2, sizeof(lb2), "\\text{WAVA 2-Pass: DCI BitErrors}=%d", g_nr.pdcch_bit_errors);
                snprintf(lb3, sizeof(lb3), "\\text{CRC16-RNTI}=%s", g_nr.pdcch_crc_ok ? "PASS" : "FAIL");
                snprintf(lb4, sizeof(lb4), "\\text{HARQ Tx Used}=%d", g_nr.tx_used);
                if (st >= 1) draw_deriv_step_card(1, "LTE PDCCH 咬尾卷积码 TBCC 编码 (TS 36.212 §5.1.3.1)",
                    "为了避免 30~50 bit 的短控制信息（DCI）因补 6 个归零尾比特损失 >12% 码率，TBCC 将信息最后 6 比特预装入移位寄存器作为初始状态，使首尾状态完全一致。",
                    "S_{start} = S_{end} = [u_{K-1}, \\dots, u_{K-6}],\\quad G=[133_8,\\,171_8,\\,165_8]",
                    "K=48\\,\\text{bit}\\Rightarrow 3K=144\\,\\text{bit}\\,(R=1/3)",
                    "约束长度 K=7 对应 2^6 = 64 个状态，兼顾极强短包纠错与硬件可实现性。");
                if (st >= 2) draw_deriv_step_card(2, "64 状态环绕式维特比译码 WAVA (Wrap-Around Viterbi)",
                    "因为接收端不知道起始状态 S_start，WAVA 将所有 64 状态初态度量清零后，沿着 144 bit 软 LLR 环绕跑 2 轮 ACS（加-比-选），第 2 轮结束时从最大度量状态回溯。",
                    "PM_{t}(s') = \\max_{s\\to s'}\\!\\left(PM_{t-1}(s) + \\sum_{j=0}^{2} L_{3t+j}(1-2c_j)\\right)",
                    lb2, "本模拟器在 LTE 模式下已直接运行真实 64 状态 2 轮 WAVA 维特比译码器！");
                if (st >= 3) draw_deriv_step_card(3, "16-bit CRC-CCITT 与 UE 专属 C-RNTI 掩码盲检",
                    "LTE PDCCH 不传明文用户 ID，而是将 16 位 CRC 与目标手机的 16 位 C-RNTI 异或加扰；手机盲检候选项，只有用本机 RNTI 解掩码通过 CRC 的才是发给自己的指令！",
                    "g_{CRC16}(D)=D^{16}+D^{12}+D^5+1,\\quad p'_k = p_k \\oplus \\text{RNTI}_k",
                    lb3, "16-bit CRC 仍有 2^-16 的虚警概率，因此 5G NR 升级为 24-bit CRC24C + Polar 码。");
                if (st >= 4) draw_deriv_step_card(4, "LTE 异步自适应 HARQ-IR 软合并（与 5G 环形缓冲思想一脉相承）",
                    "下行 PDSCH 译码失败时上报 NACK，eNodeB 按 RV0→2→3→1 补发新的 Turbo 校验位，终端在虚拟环形缓冲中将软 LLR 逐比特相加合并。",
                    "L_{comb}[m] = L_{prev}[m] + L_{new}[m],\\quad m=(k_0(RV)+j)\\bmod N_{cb}",
                    lb4, "HARQ-IR 同时带来能量合并增益与码率降低的编码增益。");
            } else if (g_quest_idx == 9) {
                handled_lte_deriv = true;
                snprintf(lb1, sizeof(lb1), "\\text{RI}=%d,\\quad \\kappa(\\mathbf{H})=%.1f", g_nr.csi_ri, g_nr.mimo_cond_num);
                snprintf(lb2, sizeof(lb2), "\\text{Best PMI}=%d,\\quad \\text{Gain}=%+.1f\\,\\text{dB}", g_nr.csi_pmi, g_nr.csi_pmi_gain_db);
                snprintf(lb3, sizeof(lb3), "\\text{SINR}=%+.1f\\,\\text{dB}\\Rightarrow \\text{CQI}=%d\\,(\\text{MCS}=%d)", g_nr.post_sinr_db, g_nr.csi_cqi, g_nr.csi_rec_mcs);
                snprintf(lb4, sizeof(lb4), "\\text{Throughput}=%.1f\\,\\text{Mbps}", g_nr.throughput_mbps);
                if (st >= 1) draw_deriv_step_card(1, "基于全带 CRS 的信道 SVD 分解与秩指示 RI",
                    "UE 利用常开 CRS 测出全带多天线信道矩阵 H，通过奇异值分解判断空间并行通道数，上报秩指示 RI (1~4)。",
                    "\\mathbf{H} = \\mathbf{U}\\mathbf{\\Sigma}\\mathbf{V}^H,\\quad \\kappa(\\mathbf{H})=\\sigma_1/\\sigma_{min}",
                    lb1, "条件数过大时果断降秩上报 RI=1，把发射功率集中到主特征波束上。");
                if (st >= 2) draw_deriv_step_card(2, "TS 36.211 2Tx 4 阶与 4Tx 16 阶 Householder 预编码码本",
                    "4G LTE 4Tx 码本由 16 个极简反射向量 u_n 构造 Householder 酉矩阵，元素具备恒模特性，几乎不需要浮点乘法即可完成预编码！",
                    "\\mathbf{W}_n = \\mathbf{I}_4 - \\frac{2\\,\\mathbf{u}_n\\mathbf{u}_n^H}{\\mathbf{u}_n^H\\mathbf{u}_n},\\quad n\\in\\{0,1,\\dots,15\\}",
                    lb2, "Householder 码本是 4G 时代兼顾低 PAPR 与超低功耗的经典数学设计。");
                if (st >= 3) draw_deriv_step_card(3, "4-bit LTE CQI 查表（TS 36.213 Table 7.2.3-1, 10% BLER 门限）",
                    "UE 根据均衡后有效 SINR 查表上报 0~15 的 4-bit CQI，锚定初传 10% BLER 以最大化 HARQ 闭环有效吞吐。",
                    "\\text{CQI} = \\arg\\max_{q\\in[1..15]}\\{\\text{SINR}_{eff} \\ge \\gamma_{10\\%}(q)\\}",
                    lb3, "锚定 10% 初传误块率配合 1 次 HARQ 重传，可将残余误块率压低至 10^-3 以下同时跑满频谱效率。");
                if (st >= 4) draw_deriv_step_card(4, "PUCCH/PUSCH 周期与非周期 CSI 上报闭环生效",
                    "UE 通过上行控制信道回传 (RI, PMI, CQI) 三元组，eNodeB 在下一调度周期立即更新 TM4 预编码矩阵与 MCS 档位。",
                    "\\text{CSI Feedback} = (\\text{RI},\\; \\text{PMI},\\; \\text{CQI}) \\xrightarrow{\\text{PUCCH}} \\text{eNodeB}",
                    lb4, "从无线信道测量到发端自适应预编码，完整闭环构成 4G LTE 高效空口运转的心脏。");
            }
        }
        if (handled_lte_deriv) {
            /* LTE 专属推导已渲染完毕 */
        } else if (g_quest_idx == 0) {
            int scram = (g_sb_tx_b0 ^ g_sb_tx_gold);
            float sqnr = 6.02f * (float)g_sb_adc_b + 1.76f;
            if (st >= 1) {
                snprintf(nb, sizeof(nb), R"(c_{\mathrm{scram}} = (%d + %d) \bmod 2 = %d \quad (\mathrm{TBS}=%d\text{ bits, BG}%d, Z_c=%d))",
                         g_sb_tx_b0, g_sb_tx_gold, scram, g_nr.tbs, g_nr.bg, g_nr.zc);
                draw_deriv_step_card(1, "31 阶 Gold 序列加扰：打散连 0/连 1 防止频谱尖峰",
                    "【为什么要加扰】原始业务数据经常出现大片连 0 或连 1，直接调制会导致发射信号长期停在同一个星座点，产生剧烈频谱尖峰并破坏接收端时钟恢复。\n【推导逻辑】用 3GPP 规定的 31 阶 Gold 伪随机序列 c_Gold（由小区 ID 和 RNTI 初始化）与编码比特逐位异或（模 2 加）：发送端异或一次打散规律，接收端用同一个 c_Gold 再乘以 (1-2c) 即可无损还原，同时把邻区干扰变成白噪声。",
                    R"(c_{\mathrm{scram}}(i) = \left(b_{\mathrm{RM}}(i) + c_{\mathrm{Gold}}(i)\right) \bmod 2)", nb,
                    "切换左侧原比特 b 与 Gold 比特 c，直接核对异或结果。");
            }
            if (st >= 2) {
                int qm_live = (g_nr.qm > 0) ? g_nr.qm : 4;
                const char *mname = (qm_live == 2) ? "QPSK" : (qm_live == 4) ? "16QAM" : (qm_live == 6) ? "64QAM" : "256QAM";
                int e_avg = (qm_live == 2) ? 2 : (qm_live == 4) ? 10 : (qm_live == 6) ? 42 : 170;
                snprintf(nb, sizeof(nb), R"(\text{当前 } %s\;(Q_m=%d): \; E_{\mathrm{avg}} = %d \Rightarrow s = \frac{I + jQ}{\sqrt{%d}} = %.4f\,(I+jQ))",
                         mname, qm_live, e_avg, e_avg, 1.0f / sqrtf((float)e_avg));
                draw_deriv_step_card(2, "3GPP 嵌套 Gray-QAM 星座映射与单位功率归一化",
                    "【为什么要 Gray 映射与归一化】高阶调制（QPSK/16QAM/64QAM/256QAM，每 Q_m 比特合成 1 个复数点 I+jQ）中，如果按自然二进制编号，跨过 0 轴时会一次错多位！Gray 映射保证任意两个相邻点只差 1 个比特。\n【推导逻辑】TS 38.211 规定 QPSK/16/64/256QAM 平均能量 E_QAM 分别为 2/10/42/170，映射后统一除以 √E_QAM，使所有调制阶数的平均发射功率严格归一化为 1。",
                    R"(s(k) = \frac{1}{\sqrt{E_{\mathrm{QAM}}}}\left(I_{\mathrm{Gray}} + j\,Q_{\mathrm{Gray}}\right))", nb,
                    "相邻星座点仅差 1 比特，高 SNR 下 1 次符号误判只产生 1 比特错误。");
            }
            if (st >= 3) {
                float scs = (float)std::max(15.0, g_nrcfg.scs_khz);
                float tu_us = 1000.0f / scs;
                float tcp_us = tu_us * (18.0f / 256.0f);
                snprintf(nb, sizeof(nb), R"(\Delta f=%.0f\,\mathrm{kHz}, \; T_u=%.2f\,\mu\mathrm{s}, \; T_{\mathrm{cp}}=%.2f\,\mu\mathrm{s}, \; \text{实测 }\mathrm{PAPR}=%.1f\,\mathrm{dB})",
                         scs, tu_us, tcp_us, g_nr.papr_db);
                draw_deriv_step_card(3, "OFDM IFFT 调制与循环前缀 CP（化线性卷积为循环卷积）",
                    "【物理痛点】无线多径会让上一个 OFDM 符号的“尾巴”拖进当前符号，造成符号间干扰 (ISI) 并破坏子载波正交性。\n【推导逻辑】发射端经 IFFT 把频域数据 X[k] 变成时域波形 x[n]，再把末尾 N_cp=18 个样点原样复制到开头。在接收端切掉 CP 后，多径信道与信号的“线性卷积”在有效窗口内严格变成了“循环卷积”；由傅里叶卷积定理，时域循环卷积在频域等价于逐点相乘 Y[k]=H[k]X[k]，彻底消灭了子载波间干扰！",
                    R"(x[n] = \frac{1}{\sqrt{N}}\sum_{k=0}^{N-1} X[k]\,e^{j2\pi kn/N}, \quad y = h \circledast x \iff Y[k] = H[k]X[k])", nb,
                    "代价是多个独立子载波同相叠加产生高峰均比，上方实时接收端频谱与 PAPR 读数随当前链路同步刷新。");
                vdiag_ofdm_cp();
            }
            if (st >= 4) {
                snprintf(nb, sizeof(nb), R"(B = %d \Rightarrow \Delta = \frac{2}{2^{%d}} = %.5f, \quad \mathrm{SQNR} = 6.02 \cdot %d + 1.76 = %.1f\,\mathrm{dB})",
                         g_sb_adc_b, g_sb_adc_b, 2.0f / (float)(1 << g_sb_adc_b), g_sb_adc_b, sqnr);
                draw_deriv_step_card(4, "ADC B-bit 定点量化与量化信噪比 SQNR 推导",
                    "【为什么芯片 ADC 不能无限精确】天线收到的是连续模拟电压，必须经 B-bit ADC 量化为 2^B 个离散台阶（步长 Δ=2/2^B）。\n【推导逻辑】设量化误差 e 在 [-Δ/2, +Δ/2] 上均匀分布，其平均噪声功率为 ∫ e²/Δ de = Δ²/12；满量程正弦波信号功率为 A²/2 = (2^{B-1}Δ)²/2。两者相除取 10·log10，正好得到通信工程最著名的经验公式：SQNR ≈ 6.02B + 1.76 dB（每省 1 bit 功耗，信噪比上限就掉 6 dB）。",
                    R"(\mathrm{SQNR}_{\mathrm{ADC}} = 10\log_{10}\left(\frac{P_{\mathrm{sig}}}{\Delta^2/12}\right) \approx 6.02\,B + 1.76\,\mathrm{dB})", nb,
                    "把左侧 ADC 位宽拖到 4 bit，看量化台阶变粗、高阶 64/256QAM 出现底噪墙！");
            }
        } else if (g_quest_idx == 1) {
            float fc = std::max(0.1f, g_cfg.freq_ghz), lam = 0.299792458f / fc;
            float fspl = 20.0f * log10f(4.0f * 3.14159265f * g_sb_d_m / lam);
            float xpd_a = powf(10.0f, -g_sb_xpd_db / 20.0f);
            float cond_xpol = (1.0f + xpd_a) / std::max(1e-4f, 1.0f - xpd_a);
            float tau_ns = g_sb_delta_d / 0.299792458f;
            float phase_deg = -360.0f * g_sb_fk_mhz * 1e-3f * tau_ns;
            float phi = phase_deg * 3.14159265f / 180.0f;
            float h_mag = hypotf(g_sb_a1 + g_sb_a2 * cosf(phi), g_sb_a2 * sinf(phi));
            float p1 = g_sb_a1 * g_sb_a1, p2 = g_sb_a2 * g_sb_a2;
            float tau_rms = (p1 + p2 > 1e-6f) ? (sqrtf(p1 * p2) / (p1 + p2) * tau_ns) : 0.0f;
            float bc_mhz = (tau_rms > 0.2f) ? (1000.0f / (5.0f * tau_rms)) : 99.9f;
            if (st >= 1) {
                float d3d = sqrtf((g_rb.x - g_cfg.tx.x) * (g_rb.x - g_cfg.tx.x) +
                                  (g_rb.y - g_cfg.tx.y) * (g_rb.y - g_cfg.tx.y) +
                                  (g_rb.z - g_cfg.tx.z) * (g_rb.z - g_cfg.tx.z));
                snprintf(nb, sizeof(nb), R"(\lambda = %.4f\,\mathrm{m},\; \mathrm{PL}_{\mathrm{沙盒}}(%.0f\mathrm{m})=%.1f\,\mathrm{dB} \;\mid\; \text{3D实测 } d=%.1f\mathrm{m},\; N_{\mathrm{path}}=%d)",
                         lam, g_sb_d_m, fspl, d3d, g_probe.n);
                draw_deriv_step_card(1, "波长与 Friis 自由空间路损", "【物理直觉】想象在空中点亮一盏灯泡，光能均匀铺在半径为 d 的球面上，球面积 4πd² 随距离平方增大，所以单位面积功率密度为 P_tx/(4πd²)。\n【推导逻辑】电磁学证明各向同性接收天线的有效捕获面积 A_eff = λ²/(4π)（频率越高波长 λ 越短，天线“网口”越小）。将功率密度乘以 A_eff 得接收功率 P_rx = P_tx · (λ/(4πd))²，取倒数转成分贝 10·log10 即得 Friis 自由空间路损公式 PL = 20·log10(4πd/λ)。",
                    R"(\lambda = \frac{c}{f_c}, \quad \mathrm{PL}_{\mathrm{FSPL}} = 20\log_{10}\left(\frac{4\pi d}{\lambda}\right))", nb, "距离或频率翻倍，路损均增加 6.02 dB（右侧同步显示当前 3D 场景真实 TX→RX 距离与多径条数）。");
            }
            if (st >= 2) {
                snprintf(a00, 28, "+1.000"); snprintf(a01, 28, "+1.000"); snprintf(a10, 28, "+1.000"); snprintf(a11, 28, "+1.000");
                snprintf(b00, 28, "+1.000"); snprintf(b01, 28, "%+.3f", xpd_a); snprintf(b10, 28, "%+.3f", -xpd_a); snprintf(b11, 28, "+1.000");
                snprintf(nb, sizeof(nb), R"(\mathrm{XPD} = %.1f\,\mathrm{dB} \Rightarrow \chi = 10^{-%.1f/20} = %.3f \Rightarrow \kappa(\mathbf{H}_{\mathrm{XPol}}) = %.2f)", g_sb_xpd_db, g_sb_xpd_db, xpd_a, cond_xpol);
                draw_deriv_step_card(2, "±45° 双极化矩阵（为什么纯 LOS 下 2×2 MIMO 不会秩塌缩？）",
                    "【初学者最易踩的坑】很多人以为只要发射有 2 根天线、接收有 2 根天线就能发 2 路并行数据。但在只有 1 条直射径的空旷 LOS 场景，如果 2 根天线极化方向相同，两路电磁波路径几乎重合，2×2 信道矩阵的两行完全成比例（行列式 det=0，秩塌缩为 1），强行发双流会导致两路信号互相打架、EVM 飙破 100%！\n【工程解法】3GPP 规定基站与手机采用 +45° 与 -45° 正交双极化天线，两个极化通道天然垂直隔离（交叉极化鉴别度 XPD≈15 dB），即使只有 1 条直射径，信道矩阵对角占优、保持满秩 Rank-2。",
                    R"(\mathbf{H}_{\mathrm{XPol}} = \frac{1}{\sqrt{1+\chi^2}} \begin{bmatrix} 1 & \chi \\ -\chi & 1 \end{bmatrix}, \quad \chi = 10^{-\mathrm{XPD}/20})", nb,
                    "把 XPD 拖到 0 dB vs 15 dB，对比下面两个完整 2×2 矩阵的秩与条件数！");
                vdiag_xpol_antennas(g_sb_xpd_db);
                draw_mat2_pair(R"(\mathbf{H}_{\mathrm{ULA,LOS}}(\text{秩1})=)", a00, a01, a10, a11,
                               R"(\mathbf{H}_{\mathrm{XPol}}(\text{满秩2})=)", b00, b01, b10, b11);
            }
            if (st >= 3) {
                snprintf(nb, sizeof(nb), R"(\Delta\tau = \frac{%.1f}{0.300} = %.1f\,\mathrm{ns}, \quad h(\tau) = %.2f\,\delta(\tau) + %.2f\,\delta(\tau - %.1f))", g_sb_delta_d, tau_ns, g_sb_a1, g_sb_a2, tau_ns);
                draw_deriv_step_card(3, "多径路程差 → 时域脉冲响应", "【物理画面】电磁波在城市里遇到玻璃幕墙或地面发生反射，到达手机的路径比直射波多绕行了 Δd 米。因为光速 c ≈ 0.3 米/纳秒，所以反射波晚到 Δτ = Δd/c 纳秒，幅度衰减为 a2。\n【数学建模】用冲击函数 δ(τ) 表示瞬时到达的回波，两径叠加就写成了时域信道脉冲响应 h(τ) = a1·δ(τ) + a2·δ(τ - Δτ)。",
                    R"(\Delta\tau = \frac{\Delta d}{c}, \quad h(\tau) = a_1\delta(\tau) + a_2\delta(\tau - \Delta\tau))", nb, "每绕行 3 米，晚到 10 纳秒。");
            }
            if (st >= 4) {
                snprintf(nb, sizeof(nb), R"(\Delta\phi = %.1f^\circ \Rightarrow |H(%.1f\,\mathrm{MHz})| = %.3f)", phase_deg, g_sb_fk_mhz, h_mag);
                draw_deriv_step_card(4, "傅里叶变换 → 频域复矢量旋转叠加", "【为什么宽带信号会出现深衰落凹坑】对时域脉冲响应 h(τ) 做傅里叶变换：延时 Δτ 变成复指数旋转因子 e^{-j2πf_kΔτ}。注意旋转角度 Δφ = -2πf_kΔτ 随子载波频率 f_k 线性变化！\n【推导逻辑】当某频点正好满足 f_k·Δτ = 0.5, 1.5, 2.5... 时，反射波与直射波相位差恰好为 180°（cosΔφ = -1），两股波反相抵消，该频点信号能量骤降至 |a1-a2|，这就是“频率选择性深衰落”。",
                    R"(H(f_k) = a_1 + a_2\,e^{-j2\pi f_k\Delta\tau})", nb, "拖动左侧「观察频点 f_k」看矢量转到 180° 出现衰落谷。");
            }
            if (st >= 5) {
                float real_trms = (g_cst.rms_delay_ns > 0.05f) ? g_cst.rms_delay_ns : g_nr.ce_tau_rms_est_ns;
                float real_bc = (real_trms > 0.2f) ? (1000.0f / (5.0f * real_trms)) : 99.9f;
                snprintf(nb, sizeof(nb), R"(\text{沙盒 } \tau_{\mathrm{rms}}=%.1f\,\mathrm{ns} \Rightarrow B_c=%.1f\,\mathrm{MHz} \;\mid\; \text{3D实测 } \tau_{\mathrm{rms}}=%.1f\,\mathrm{ns},\; B_c=%.1f\,\mathrm{MHz})",
                         tau_rms, bc_mhz, real_trms, real_bc);
                draw_deriv_step_card(5, "均方根时延扩展与相干带宽", "【如何量化多径严重程度】把每条路径的功率当作概率权重，计算到达时延的标准差，就是均方根时延扩展 τ_rms。\n【物理意义】τ_rms 越大，说明多径拖尾越长，频域上相邻衰落谷的间隔越密，信道能够近似保持“平坦不变”的最大频率宽度——相干带宽 B_c ≈ 1/(5·τ_rms) 就越窄，基带接收机也就需要更密的导频来追踪信道变化。",
                    R"(B_c \approx \frac{1}{5\,\tau_{\mathrm{rms}}})", nb, "实测 3D 场景多径扩展直接决定信道插值滤波器的带宽。");
            }
        } else if (g_quest_idx == 2) {
            double scs_hz = g_nrcfg.scs_khz * 1e3, ts_ns = 1e9 / (256.0 * scs_hz);
            double dt_dmrs_us = 9.0 * (256.0 + 18.0) * ts_ns * 1e-3;
            double dphi_dmrs = 2.0 * 3.14159265 * g_nr.cfo_fine_hz * (dt_dmrs_us * 1e-6);
            if (st >= 1) {
                snprintf(nb, sizeof(nb), R"(T_s = %.1f\,\mathrm{ns}, \; \Delta\tau = %+.2f\,\mathrm{samp}, \; \Delta f = %+.0f\,\mathrm{Hz})", ts_ns, g_nrcfg.sto_samples, g_nrcfg.cfo_hz);
                draw_deriv_step_card(1, "CFO 与 STO 接收失真模型", "【两种硬件不完美】① 手机与基站晶振存在微小频差 Δf（加上高速移动多普勒），导致每个采样点累积相移 2πΔf·nT_s，表现为 14 个 OFDM 符号的星座图一圈圈旋转；② 接收机不知道精确的帧头起点，FFT 窗口偏移了 Δτ 个样点（时偏 STO），根据傅里叶时移定理，时域偏移 Δτ 会在频域引入线性相位斜坡 e^{-j2πkΔτ/N_fft}。",
                    R"(r[n] = x[n-\Delta\tau]\,e^{j2\pi\Delta f\,n\,T_s} + w[n])", nb, "拖动左侧 Δf 和 Δτ 滑块实时观察两者几何区别。");
            }
            if (st >= 2) {
                int pk = (g_nr.sto_cp_peak_idx >= 0 && g_nr.sto_cp_peak_idx < 64) ? g_nr.sto_cp_peak_idx : 28;
                snprintf(nb, sizeof(nb), R"(\Lambda(%d) = %.3f \Rightarrow \hat{\tau}_{\mathrm{coarse}} = %+.1f, \; \hat{f}_{\mathrm{coarse}} = %+.1f\,\mathrm{Hz})", pk, g_nr.cp_corr[pk], g_nr.sto_coarse_samp, g_nr.cfo_coarse_hz);
                if (g_sb_sync_alg == 1) {
                    snprintf(nb, sizeof(nb), R"(L = N_{\mathrm{fft}}/2 = 128 \Rightarrow M(d^*) = \frac{|P(d^*)|^2}{R^2(d^*)} \approx %.3f, \; \hat{f} = \frac{\arg P(d^*)}{\pi T})", g_nr.cp_corr[pk] * g_nr.cp_corr[pk]);
                    draw_deriv_step_card(2, "经典算法 · Schmidl & Cox 重复前导同步",
                        "发射端构造前后两半完全相同的训练符号 [A, A]（长度各 L），接收端滑窗计算自相关 P(d) 与能量 R(d)，无需信道先验但峰值存在 CP 平台。",
                        R"(P(d) = \sum_{m=0}^{L-1} r^*[d+m]\,r[d+m+L], \quad M(d) = \frac{|P(d)|^2}{R^2(d)})", nb,
                        "递推形式 P(d+1)=P(d)+r*[d+L]r[d+2L]-r*[d]r[d+L] 仅需 2 次复乘，极适合硬件流水线！");
                } else {
                    draw_deriv_step_card(2, "经典算法 · van de Beek CP 最大似然粗同步", "【van de Beek 核心思想】OFDM 符号开头的 CP 是末尾样点的精确复制品。接收机用相距 N_fft 的两个滑窗逐点做共轭相关 γ(d) = Σ r[d+m]r*[d+m+N_fft]。\n【推导逻辑】只有当滑窗恰好对准 CP 与符号尾部时，信号部分完全同相叠加使相关性 Λ(d) 冲出尖峰（锁定粗符号边界 d*）；同时由于两段信号相隔整整 1 个有效符号周期 T_u，相关值的相位 arg(γ(d*)) 正好等于 -2πΔf·T_u，顺带就把粗频偏也估出来了！",
                        R"(\Lambda(d) = \frac{\left|\sum_m r[d+m]\,r^*[d+m+N_{\mathrm{fft}}]\right|}{\frac{1}{2}\sum_m(|r[d+m]|^2 + |r[d+m+N_{\mathrm{fft}}]|^2)})", nb, "捕获范围宽 (±0.5 SCS)，负责把大偏差压入 DM-RS 无模糊区间。");
                }
            }
            if (st >= 3) {
                snprintf(nb, sizeof(nb), R"(\hat{f}_{\mathrm{fine}} = \frac{%+.3f}{2\pi\cdot %.1f\,\mu\mathrm{s}} = %+.1f\,\mathrm{Hz} \quad (\text{残余 } %+.1f\,\mathrm{Hz}))", dphi_dmrs, dt_dmrs_us, g_nr.cfo_fine_hz, g_nr.cfo_res_hz);
                draw_deriv_step_card(3, "第 2 级：双 DM-RS 共轭相关细 CFO", "【为什么要做第 2 级细频偏】CP 粗同步受噪声影响，通常还残余几十到几百 Hz 频偏。\n【推导逻辑】5G NR 在一个时隙的符号 l=2 和 l=11 放了两列已知 DM-RS 导频。解扰后得到 H^(2) = H·e^{jθ0} 和 H^(11) = H·e^{j(θ0 + 2πΔf·ΔT)}。把两者共轭相乘 H^(11)·H^(2)* = |H|²·e^{j2πΔf·ΔT}，未知的真实信道相位 θ0 完美抵消！对全部导频求和降噪后取相角再除以 2πΔT_DMRS，就能把频偏锁定到几 Hz 精度。",
                    R"(\hat{f}_{\mathrm{fine}} = \frac{\arg(\sum H^{(l_1)} H^{(l_0)*})}{2\pi\,\Delta T_{\mathrm{DMRS}}})", nb, "开启 CFO 补偿后，星座停止转圈。");
                vdiag_sync_grid();
            }
            if (st >= 4) {
                snprintf(nb, sizeof(nb), R"(\hat{\tau}_{\mathrm{fine}} = %+.2f\,\mathrm{samp} \quad (\text{残余 } %+.2f\,\mathrm{samp}))", g_nr.sto_fine_samp, g_nr.sto_res_samp);
                draw_deriv_step_card(4, "第 2 级：导频频域相位斜率细 STO", "【细 STO 推导】在频域中，相邻两个 DM-RS 导频间隔 Δf_pil = 2·SCS。受残余时偏 Δτ 影响，第 p+1 个导频比第 p 个导频多旋转了 -2π·Δf_pil·Δτ 弧度。\n【工程关键】把所有相邻导频共轭相乘 H_{p+1}H_p* 求平均相角，即可线性反推出小数样点级时偏 τ_fine；最后给全带宽每个子载波乘上反向相位斜坡 e^{+j2πk·τ_fine/N_fft}，把歪斜的频域相位彻底拉平！",
                    R"(\hat{\tau}_{\mathrm{fine}} = -\frac{\mathrm{slope}(\arg(H_{p+1}H_p^*))}{2\pi\,\Delta f_{\mathrm{pil}}})", nb, "须在 CDM2 解正交前先用粗 STO 预去旋。");
            }
        } else if (g_quest_idx == 3) {
            float dphi = -6.2831853f * 2.0f * g_sb_cdm_sto / 256.0f;
            Mc2 e_sto = { cosf(dphi), sinf(dphi) };
            Mc2 d0 = { g_sb_cdm_h0 + g_sb_cdm_h1, 0.0f };
            Mc2 d1 = mc_mul({ g_sb_cdm_h0 - g_sb_cdm_h1, 0.0f }, e_sto);
            Mc2 p0_e = { 0.5f * (d0.re + d1.re), 0.5f * (d0.im + d1.im) };
            Mc2 p1_e = { 0.5f * (d0.re - d1.re), 0.5f * (d0.im - d1.im) };
            if (st >= 1) {
                snprintf(nb, sizeof(nb), R"(\frac{181}{256} = 0.707031 \;\text{vs}\; \frac{1}{\sqrt{2}} = 0.707107 \Rightarrow \text{量化误差 } = -82.4\,\mathrm{dB})", 0);
                draw_deriv_step_card(1, "ALL RAWCE 定点导频解扰：用 ×181 >> 8 替代浮点除法",
                    "【数字 IC 视角】DM-RS 导频是功率归一化的 QPSK 符号 r(p) = (±1 ± j)/√2。在基带芯片里如果直接做浮点除法 y(p)/r(p) 会消耗大量门电路面积。\n【推导逻辑】因为 |r(p)|²=1，除以 r(p) 等价于乘共轭 r*(p)，只需加减 I/Q 两路再乘 1/√2 ≈ 0.707107。硬件用定点数 181/256 = 0.707031（即乘 181 后算术右移 8 位）替代，相对误差低至 -82.4 dB，既省面积又无损精度！",
                    R"(H_{\mathrm{raw}}(p) = y(p)\cdot r^*(p), \quad \frac{1}{\sqrt{2}} \approx \frac{181}{256} \;\; (\times 181 \gg 8))", nb,
                    "基带 ASIC 设计常用“定点移位逼近”换取极低功耗。");
            }
            if (st >= 2) {
                snprintf(a00, 28, "+0.500"); snprintf(a01, 28, "+0.500"); snprintf(a10, 28, "+0.500"); snprintf(a11, 28, "-0.500");
                snprintf(nb, sizeof(nb), R"(d_0 = %+.2f, \; d_1 = %+.2f%+.2fj \Rightarrow \hat{H}_0 = %+.2f%+.2fj, \; \hat{H}_1 = %+.2f%+.2fj)",
                         d0.re, d1.re, d1.im, p0_e.re, p0_e.im, p1_e.re, p1_e.im);
                draw_deriv_step_card(2, "FD-CDM2 正交覆盖码（OCC）分离 2 路共享导频",
                    "【多流导频如何共享资源】2×2 MIMO 需要同时测量两根发射天线的信道 H0 和 H1。5G NR 让端口 0 在相邻两导频上乘 [+1, +1]，端口 1 乘 [+1, -1]，于是接收端看到 d0 = H0 + H1，d1 = H0 - H1。\n【推导逻辑】两式相加除以 2 得 (d0+d1)/2 = H0（H1 正负抵消！）；两式相减除以 2 得 (d0-d1)/2 = H1（H0 正负抵消！）。写成矩阵就是乘以 2×2 Hadamard 逆矩阵 W_CDM2。",
                    R"(\begin{bmatrix}\hat{H}_0 \\ \hat{H}_1\end{bmatrix} = \frac{1}{2}\begin{bmatrix}1 & 1 \\ 1 & -1\end{bmatrix} \begin{bmatrix}d_0 \\ d_1\end{bmatrix})", nb,
                    "先保持左侧 STO=0，验证解出的 H0、H1 与真实值分毫不差！");
                draw_math_mat2(R"(\mathbf{W}_{\mathrm{CDM2}} =)", a00, a01, a10, a11);
            }
            if (st >= 3) {
                snprintf(nb, sizeof(nb), R"(\Delta\phi_{\mathrm{pil}} = %.1f^\circ \Rightarrow \text{端口0误差} = %.3f, \; \text{端口1误差} = %.3f)",
                         dphi * 180.0f / 3.14159265f, hypotf(p0_e.re - g_sb_cdm_h0, p0_e.im), hypotf(p1_e.re - g_sb_cdm_h1, p1_e.im));
                draw_deriv_step_card(3, "大 STO 破坏 CDM2 正交性的物理根因（为什么必须预去旋）",
                    "【为什么大 STO 会让整个 2×2 链路崩溃】上面无损分离的前提是“相邻两导频的信道几乎相同”。但如果存在 +6 samp 未补偿时偏，d1 相对 d0 会额外转过约 34°（e^{-j34°}），导致 (d0+d1)/2 中 H1 无法抵消，约 30% 的能量泄漏到 H0 里！\n【修复之道】因此真实基带架构必须在 CDM2 解正交之前，先用第 1 级 CP 粗 STO 做频域预去旋，把大相移压小后再解正交。",
                    R"(d_1 = (H_0 - H_1)\,e^{-j2\pi \frac{2\cdot\mathrm{STO}}{N_{\mathrm{fft}}}} \;\Rightarrow\; \text{解正交串扰 } \propto \sin(\Delta\phi/2))", nb,
                    "把左侧 STO 拖到 +6.0 samp，亲眼看 H0 和 H1 互相串扰偏离真实值！");
            }
            if (st >= 4) {
                snprintf(nb, sizeof(nb), R"(\text{CP 窗长 } N_{\mathrm{cp}}=18 \ll N_{\mathrm{fft}}=256 \Rightarrow \text{时域截断降噪增益} \approx 10\log_{10}\left(\frac{256}{18}\right) = 11.5\,\mathrm{dB})");
                draw_deriv_step_card(4, "DFT-CE 时延域加窗去噪（频域白噪 → 时域能量集中在 CP 内）",
                    "【时频对偶的威力】频域上导频的噪声是白噪声，和信道混在一起分不清；但做一次 IFFT 变换到“时延域”后，两者瞬间泾渭分明：真实物理多径全挤在前 18 个 CP 样点里，而白噪声均匀散落在全部 256 个样点上！\n【推导逻辑】直接把 18~255 点清零（乘以矩形窗 W_CP），瞬间扔掉了 (256-18)/256 ≈ 93% 的噪声能量（理论降噪增益 11.5 dB），再 FFT 变回频域就得到极其光滑的信道估计！",
                    R"(\mathbf{H}_{\mathrm{DFT}} = \FFT\left(\mathbf{W}_{\mathrm{CP}} \cdot \IFFT(\mathbf{H}_{\mathrm{LS}})\right))", nb,
                    "这是芯片里最常用的低复杂度近最优信道估计算法之一。");
                vdiag_dft_window();
            }
        } else if (g_quest_idx == 4) {
            float sig2 = powf(10.0f, -g_sb_ce_snr / 10.0f), rm = sqrtf(g_sb_ce_rho);
            float d_mat = (1.0f + sig2) * (1.0f + sig2) - g_sb_ce_rho * g_sb_ce_rho;
            float inv_d = (1.0f + sig2) / std::max(1e-6f, d_mat);
            float inv_o = -g_sb_ce_rho / std::max(1e-6f, d_mat);
            float w_opt = rm / (1.0f + g_sb_ce_rho + sig2);
            if (st >= 1) {
                snprintf(nb, sizeof(nb), R"(\sigma_n^2 = 10^{-%.1f/10} = %.4f, \quad H_{\mathrm{raw}}[0] = %+.3f%+.3fj)", g_sb_ce_snr, sig2, g_nr.pil0_raw_re, g_nr.pil0_raw_im);
                draw_deriv_step_card(1, "导频 LS 粗估计与噪声方差", "【LS 的局限】在导频位置用 y(p)·r*(p) 只能得到含噪的 H_raw(p) = H(p) + n(p)。当信噪比 SNR 较低时，噪声方差 σ_n² = 10^{-SNR/10} 很大，如果直接用两点连直线（LS-Linear）去猜中间数据子载波，不仅无法去噪，在衰落波峰波谷处还会产生严重的折线失真。",
                    R"(H_{\mathrm{raw}}(p) = y(p)r^*(p) = H(p) + n(p)r^*(p))", nb, "拖低左侧 SNR 看 σ_n² 迅速变大。");
            }
            if (st >= 2) {
                snprintf(a00, 28, "%.4f", 1.0f + sig2); snprintf(a01, 28, "%.4f", g_sb_ce_rho);
                snprintf(a10, 28, "%.4f", g_sb_ce_rho); snprintf(a11, 28, "%.4f", 1.0f + sig2);
                snprintf(b00, 28, "%.4f", inv_d); snprintf(b01, 28, "%+.4f", inv_o);
                snprintf(b10, 28, "%+.4f", inv_o); snprintf(b11, 28, "%.4f", inv_d);
                snprintf(nb, sizeof(nb), R"(\det(\mathbf{R}_{pp} + \sigma_n^2\mathbf{I}) = (%.4f)^2 - (%.2f)^2 = %.4f)", 1.0f + sig2, g_sb_ce_rho, d_mat);
                draw_deriv_step_card(2, "完整展开 2×2 相关加噪矩阵与它的逆矩阵",
                    "【如何推导出最优线性滤波器】设我们用周围导频的加权和 H_hat(k) = w^H h_raw 去估计目标子载波 H(k)，目标是让均方误差 J(w) = E[|H(k) - w^H h_raw|²] 最小。\n【求导步骤】把平方展开得 J(w) = 1 - w^H r_kp - r_kp^H w + w^H (R_pp + σ_n²I) w。对复向量 w* 求 Wirtinger 梯度并令其为 0，立刻得到 (R_pp + σ_n²I) w = r_kp！矩阵 M = R_pp + σ_n²I 同时编码了“信道自身相关性 ρ_f”与“噪声强度 σ_n²”。",
                    R"(\mathbf{M} = \mathbf{R}_{pp} + \sigma_n^2 \mathbf{I} \;\Rightarrow\; \mathbf{M}^{-1} = \frac{1}{\det(\mathbf{M})}\begin{bmatrix}1+\sigma_n^2 & -\rho_f \\ -\rho_f & 1+\sigma_n^2\end{bmatrix})", nb,
                    "注意逆矩阵对角为正、非对角为负，负责消除两导频间的冗余相关。");
                draw_mat2_pair(R"(\mathbf{R}_{pp}+\sigma_n^2\mathbf{I}=)", a00, a01, a10, a11,
                               R"((\mathbf{R}_{pp}+\sigma_n^2\mathbf{I})^{-1}=)", b00, b01, b10, b11);
            }
            if (st >= 3) {
                snprintf(nb, sizeof(nb), R"(w_{\mathrm{2tap}}=%.4f \;\mid\; \text{链路实测 } \hat{\tau}_{\mathrm{rms}}=%.1f\,\mathrm{ns},\; B_c=%.1f\,\mathrm{MHz},\; \mathbf{w}_{\mathrm{LMMSE}}[0..2]=[%.3f,%.3f,%.3f])",
                         w_opt, g_nr.ce_tau_rms_est_ns, g_nr.ce_coh_bw_mhz,
                         g_nr.ce_w_lmmse[0], g_nr.ce_w_lmmse[1], g_nr.ce_w_lmmse[2]);
                draw_deriv_step_card(3, "乘以互相关向量 r_kp 得到最优 Wiener 权重",
                    "【物理直觉太美妙了】把 2×2 逆矩阵乘以互相关向量 [r_m, r_m]^T，由于对称性，上下两项化简为同一个极简公式 w0 = w1 = r_m / (1 + ρ_f + σ_n²)。\n【自适应行为】当信道噪声很大（SNR 低 → σ_n² 大）时，分母变大，权重自动收缩变小，相当于自动加大滤波强度把噪声压下去；当 SNR 很高（σ_n²→0）时，权重自动放大逼近精确无偏插值，这就是 Wiener/LMMSE 永远碾压 LS 的数学本质！",
                    R"(\mathbf{w}_f = (\mathbf{R}_{pp}+\sigma_n^2\mathbf{I})^{-1}\mathbf{r}_{kp} = \left[\frac{r_m}{1+\rho_f+\sigma_n^2},\; \frac{r_m}{1+\rho_f+\sigma_n^2}\right]^T)", nb,
                    "低 SNR 时权重自动收缩抑噪，高 SNR 时自动贴近真实插值曲线。");
            }
            if (st >= 4) {
                snprintf(nb, sizeof(nb), R"(w_{t0}(6)=%.3f, \; w_{t1}(6)=%.3f \Rightarrow \text{全链路 12-tap NMSE} = %.2f\,\mathrm{dB})", g_nr.ce_wt_d0[6], g_nr.ce_wt_d1[6], g_nr.ce_mse_db);
                draw_deriv_step_card(4, "时域 14 符号 Jakes-Wiener 内插", "【从 1D 扩展到 2D】一个 5G NR 时隙有 14 个 OFDM 符号，但导频只在 l=2 和 l=11 两列上。高速移动会产生多普勒频移 f_d，信道在时间上的自相关服从 0 阶贝塞尔函数 J_0(2πf_d·Δt)。\n【推导逻辑】用与频域完全相同的 Wiener 原理，在时间轴上对 2 列导频求解 2×2 方程，得到每个符号 l∈[0..13] 的最优时域权重 w_t0(l), w_t1(l)，加权合成完整的 14×N_sc 二维信道网格 H_2D(l,k)。",
                    R"(\mathbf{H}_{\mathrm{2D}}(l,k) = w_{t0}(l)\mathbf{H}^{(2)}(k) + w_{t1}(l)\mathbf{H}^{(11)}(k))", nb, "切换左侧 LS / DFT / 2D LMMSE 观察左图曲线差异。");
                vdiag_2d_interp(w_opt);
            }
        } else if (g_quest_idx == 5) {
            float r00 = std::max(1e-6f, g_nr.ne_rn00), r11 = std::max(1e-6f, g_nr.ne_rn11);
            float r01_abs = hypotf(g_nr.ne_rn01_re, g_nr.ne_rn01_im);
            float rho = r01_abs / sqrtf(r00 * r11);
            float l00 = sqrtf(r00);
            Mc2 l10 = { g_nr.ne_rn01_re / l00, -g_nr.ne_rn01_im / l00 };
            float l11 = sqrtf(std::max(1e-7f, r11 - mc_abs2(l10)));
            /* 显式求 L^{-1} */
            float li00 = 1.0f / l00, li11 = 1.0f / l11;
            Mc2 li10 = { -l10.re / (l00 * l11), -l10.im / (l00 * l11) };
            if (st >= 1) {
                snprintf(a00, 28, "%.4f", r00); snprintf(a01, 28, "%+.3f%+.3fj", g_nr.ne_rn01_re, g_nr.ne_rn01_im);
                snprintf(a10, 28, "%+.3f%+.3fj", g_nr.ne_rn01_re, -g_nr.ne_rn01_im); snprintf(a11, 28, "%.4f", r11);
                snprintf(nb, sizeof(nb), R"(\text{RB0 实测: } R_{00}=%.4f, \; R_{11}=%.4f, \; |R_{01}|=%.4f)", r00, r11, r01_abs);
                draw_deriv_step_card(1, "导频残差提取 2×2 空间噪声协方差矩阵 R_nn",
                    "【如何在没有静默期时测量噪声与干扰？】在导频位置上，H_raw = 真实信道 + 噪声干扰，而经过 Wiener 平滑后的 H_est ≈ 真实信道。两者一减 n_p = H_raw - H_est，就把有用的无线信道干净地剥离掉了，只剩下纯噪声+邻区干扰残差！\n【工程细节】对一个 RB 内所有导频残差求 2×2 外积平均，再做 [1,2,2,1]/6 频域滑窗降方差，并乘以 c_comp 补偿 MMSE 滤波带来的残差偏小效应，就得到精确的空间协方差矩阵 R_nn。",
                    R"(\mathbf{R}_{nn} = \frac{c_{\mathrm{comp}}}{N_{\mathrm{pil}}}\sum_p (\mathbf{H}_{\mathrm{raw}}-\mathbf{H}_{\mathrm{est}})(\mathbf{H}_{\mathrm{raw}}-\mathbf{H}_{\mathrm{est}})^H)", nb,
                    "拖动左侧 INR 观察下方 R_nn 非对角项急剧增大！");
                vdiag_ne_residual();
                if (g_nrcfg.n_rx >= 4) {
                    const NrScProbe &sp6 = g_nr.sc_probe;
                    ImGui::TextColored(ImVec4(0.35f, 0.95f, 0.85f, 1.0f), "实测 4×4 空间噪声协方差矩阵 R_nn (SC k=%d):", sp6.sc);
                    if (ImGui::BeginTable("##Rnn4x4Tbl", 5, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
                        ImGui::TableSetupColumn("R_nn"); ImGui::TableSetupColumn("Rx0"); ImGui::TableSetupColumn("Rx1");
                        ImGui::TableSetupColumn("Rx2"); ImGui::TableSetupColumn("Rx3");
                        ImGui::TableHeadersRow();
                        for (int r = 0; r < 4; r++) {
                            ImGui::TableNextRow();
                            ImGui::TableSetColumnIndex(0); ImGui::Text("Rx%d", r);
                            for (int c = 0; c < 4; c++) {
                                ImGui::TableSetColumnIndex(c + 1);
                                ImGui::Text("%+.3f%+.3fj", sp6.rn4_re[r * 4 + c], sp6.rn4_im[r * 4 + c]);
                            }
                        }
                        ImGui::EndTable();
                    }
                } else {
                    draw_math_mat2(R"(\mathbf{R}_{nn} =)", a00, a01, a10, a11);
                }
            }
            if (st >= 2) {
                snprintf(nb, sizeof(nb), R"(\rho_{\mathrm{off}} = \frac{%.4f}{\sqrt{%.4f\cdot %.4f}} = %.3f \quad (%s))", r01_abs, r00, r11, rho, rho > 0.25f ? "\\text{色噪}" : "\\text{白噪}");
                draw_deriv_step_card(2, "非对角相关度判据（识别受扰 RB）", "【白噪声 vs 色噪声的几何区别】手机自身电路产生的热噪声在两根天线上完全随机独立，所以协方差非对角项 R_01 ≈ 0（白噪声，误差轮廓是个正圆）。但邻区基站发来的同频干扰是从特定方向射来的，两根接收天线收到的干扰波形只差一个固定相位，高度相关，导致 |R_01| 急剧变大、空间相关度 ρ_off = |R_01|/√(R_00 R_11) 远超 0.25（误差轮廓被拉成倾斜的扁椭圆）！",
                    R"(\rho_{\mathrm{off}} = \frac{|R_{01}|}{\sqrt{R_{00}\cdot R_{11}}})", nb, "Fused NE 自动标记受扰 RB 并向邻域扩边。");
            }
            if (st >= 3) {
                snprintf(a00, 28, "%.4f", l00); snprintf(a01, 28, "0.0000"); fmt_mc(a10, 28, l10); snprintf(a11, 28, "%.4f", l11);
                snprintf(b00, 28, "%.3f", li00); snprintf(b01, 28, "0.000"); fmt_mc(b10, 28, li10); snprintf(b11, 28, "%.3f", li11);
                snprintf(nb, sizeof(nb), R"(L_{00}=%.3f, \; L_{11}=%.3f \;\Rightarrow\; L^{-1}_{00}=%.2f, \; L^{-1}_{11}=%.2f)", l00, l11, li00, li11);
                draw_deriv_step_card(3, "完整展开 Cholesky 下三角 L 与白化逆矩阵 L⁻¹",
                    "【为什么要做 Cholesky 分解】因为 R_nn 是厄米正定矩阵，可以唯一拆成下三角矩阵 L 乘以其共轭转置 L^H（R_nn = L·L^H）。\n【2×2 显式推导】把 L·L^H 逐项展开对比 R_nn：左上角 L_00² = R_00 ⇒ L_00 = √R_00；左下角 L_10·L_00 = R_10 ⇒ L_10 = R_10/L_00；右下角 |L_10|² + L_11² = R_11 ⇒ L_11 = √(R_11 - |L_10|²)。整个分解只需 2 次开方 + 1 次除法，硬件开销极小！",
                    R"(\mathbf{L} = \begin{bmatrix}\sqrt{R_{00}} & 0 \\ R_{10}/L_{00} & \sqrt{R_{11}-|L_{10}|^2}\end{bmatrix}, \quad \mathbf{L}^{-1} = \begin{bmatrix}1/L_{00} & 0 \\ -L_{10}/(L_{00}L_{11}) & 1/L_{11}\end{bmatrix})", nb,
                    "下方并排展示实测 L 与 L⁻¹ 完整元素。");
                if (g_nrcfg.n_rx >= 4) {
                    const NrScProbe &sp6 = g_nr.sc_probe;
                    ImGui::TextColored(ImVec4(0.35f, 0.95f, 0.85f, 1.0f), "实测 4×4 下三角 Cholesky 因子 L (满足 L·L^H = R_nn):");
                    if (ImGui::BeginTable("##Chol4x4Tbl", 5, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
                        ImGui::TableSetupColumn("L"); ImGui::TableSetupColumn("Col0"); ImGui::TableSetupColumn("Col1");
                        ImGui::TableSetupColumn("Col2"); ImGui::TableSetupColumn("Col3");
                        ImGui::TableHeadersRow();
                        for (int r = 0; r < 4; r++) {
                            ImGui::TableNextRow();
                            ImGui::TableSetColumnIndex(0); ImGui::Text("Row%d", r);
                            for (int c = 0; c < 4; c++) {
                                ImGui::TableSetColumnIndex(c + 1);
                                if (c > r) ImGui::TextDisabled("0");
                                else ImGui::Text("%+.3f%+.3fj", sp6.chol4_re[r * 4 + c], sp6.chol4_im[r * 4 + c]);
                            }
                        }
                        ImGui::EndTable();
                    }
                } else {
                    draw_mat2_pair(R"(\mathbf{L}=)", a00, a01, a10, a11, R"(\mathbf{L}^{-1}=)", b00, b01, b10, b11);
                }
            }
            if (st >= 4) {
                snprintf(a00, 28, "1.000"); snprintf(a01, 28, "0.000"); snprintf(a10, 28, "0.000"); snprintf(a11, 28, "1.000");
                snprintf(nb, sizeof(nb), R"(\mathbf{L}^{-1}\mathbf{R}_{nn}\mathbf{L}^{-H} = \mathbf{I} \;\Rightarrow\; \text{实测 SINR}=%.2f\,\mathrm{dB}, \; \mathrm{CRC}=\text{%s})", g_nr.post_sinr_db, g_nr.crc_ok ? "PASS" : "FAIL");
                draw_deriv_step_card(4, "空间白化验算与进入下一关 MIMO 检测",
                    "【空间白化的魔法】把接收方程 y = Hs + n 两边同时左乘 L⁻¹，得到白化模型 y_w = H_w s + n_w。我们来验算新噪声 n_w = L⁻¹ n 的协方差：E[n_w n_w^H] = L⁻¹ E[n n^H] L^{-H} = L⁻¹ (L L^H) L^{-H} = I！\n【物理直觉】在几何上，L⁻¹ 就像把倾斜拉扁的色噪椭圆反向挤压旋转，严丝合缝地变回各向同性的标准单位圆！在白化空间里做检测，就自动在强干扰方向形成了深零陷（IRC 干扰抑制合并）。",
                    R"(\mathbf{H}_w = \mathbf{L}^{-1}\mathbf{H}, \quad \mathbf{y}_w = \mathbf{L}^{-1}\mathbf{y}, \quad \mathbb{E}[\mathbf{n}_w\mathbf{n}_w^H] = \mathbf{I})", nb,
                    "点击顶部「7.MIMO检测全过程」继续追踪白化后的多流解耦！");
                draw_math_mat2(R"(\mathbf{L}^{-1}\mathbf{R}_{nn}\mathbf{L}^{-H}=)", a00, a01, a10, a11);
            }
        } else if (g_quest_idx == 6) {
            draw_deriv_q7_mimo(st, mimo_c);
        } else if (g_quest_idx == 7) {
            float var2 = std::max(0.005f, 2.0f * g_sb_sigma * g_sb_sigma);
            float llr_exact = (q8_d1_sq - q8_d0_sq) / var2;
            float p0_prob = 1.0f / (1.0f + expf(-clampf(llr_exact, -20.0f, 20.0f)));
            float lam_fold = (g_sb_bit_sel == 0) ? g_sb_pt_x : (0.6324555f - fabsf(g_sb_pt_x));
            float llr_fold = (4.0f * 0.3162278f / std::max(0.005f, g_sb_sigma * g_sb_sigma)) * lam_fold;
            float llr_q = clampf(roundf(llr_fold * 8.0f) / 8.0f, -16.0f, 15.875f);
            float sgn_prod = ((g_sb_q1 >= 0.0f) ? 1.0f : -1.0f) * ((g_sb_q2 >= 0.0f) ? 1.0f : -1.0f);
            float min_abs = std::min(fabsf(g_sb_q1), fabsf(g_sb_q2));
            float m_c2v = sgn_prod * std::max(0.0f, min_abs - 0.5f);
            if (st >= 1) {
                snprintf(nb, sizeof(nb), R"(\mathrm{LLR} = %+.2f \iff P(b=0 \mid r) = \frac{1}{1+e^{-(%+.2f)}} = %.1f%%)", llr_exact, llr_exact, p0_prob * 100.0f);
                draw_deriv_step_card(1, "软判决 LLR 定义", "【为什么硬判决会损失 2~3 dB？】如果解调器只输出硬比特 0 或 1，那么落在星座点正中心的“99.9% 把握”和落在判决边界旁边的“51% 勉强猜测”会被 LDPC 当成同等可信！\n【LLR 定义】对数似然比 LLR = ln(P(b=0|r) / P(b=1|r)) 用一个实数同时传递两件事：正号表示更可能是 0、负号表示更可能是 1；绝对值 |LLR| 越大说明越确信，|LLR|≈0 说明模棱两可，译码器可以放心让校验方程去修改它。",
                    R"(\mathrm{LLR}(b_k) = \ln\frac{P(b_k=0\mid r)}{P(b_k=1\mid r)})", nb, "拖动左图蓝点到边界处看 LLR→0。");
            }
            if (st >= 2) {
                snprintf(nb, sizeof(nb), R"(\mathrm{LLR} = \frac{%.3f - %.3f}{2\cdot %.2f^2} = %+.2f)", q8_d1_sq, q8_d0_sq, g_sb_sigma, llr_exact);
                draw_deriv_step_card(2, "Max-Log-MAP 最近邻平方距离差", "【从贝叶斯公式一步步推出来】加性高斯噪声下，已知发 s 收到 r 的概率密度正比于 exp(-|r-s|² / (2σ²))。\n【Max-Log 近似】把所有对应比特为 0 的星座点集合记为 S_0、比特为 1 的记为 S_1，总概率之和近似由距离最近的那 1 个点主导（log(Σ e^{-d}) ≈ -min d）。分子分母相除取对数，指数直接消掉，完美化简为：(到最近 1 点的平方距离 - 到最近 0 点的平方距离) / (2σ²)！",
                    R"(\mathrm{LLR}(b_k) \approx \frac{\min_{s\in S_1}|r-s|^2 - \min_{s\in S_0}|r-s|^2}{2\,\sigma_{\mathrm{axis}}^2})", nb, "对比左图绿线和红线的长短。");
            }
            if (st >= 3) {
                snprintf(nb, sizeof(nb), R"(\lambda = %+.3f \Rightarrow \mathrm{LLR}_{\mathrm{fold}} = %+.2f \Rightarrow \mathrm{Sat}_{S(8,3)} = %+.3f)", lam_fold, llr_fold, llr_q);
                draw_deriv_step_card(3, "Gray 映射折叠与 S(8,3) 硬件定点量化", "【芯片里的“折叠”黑科技】256QAM 有 256 个星座点，每个子载波都要遍历 256 次算距离会耗光手机电量。\n【推导逻辑】3GPP 嵌套 Gray 映射中，最高位 b0 以原点 0 为界（LLR 正比于 r_I），次高位 b1 以 ±2/√10 为界且关于 0 轴完全对称（LLR 正比于 2/√10 - |r_I|）！高阶比特只需把上一级的软值反复取绝对值再减门限（像折纸一样对折），就能用极少数加减法算出与精确 Max-Log-MAP 数学完全等价的 LLR，最后截断量化到 S(8,3) 定点格式节省 HARQ SRAM。",
                    R"(\lambda_1 = \frac{2}{\sqrt{10}} - |r_I|, \quad \mathrm{LLR}_Q = \mathrm{Sat}_{S(8,3)}(\mathrm{LLR}))", nb, "调节 σ_axis 观察 LLR 信心随噪声按 1/σ² 缩放。");
            }
            if (st >= 4) {
                float m_spa = 2.0f * atanhf(clampf(tanhf(0.5f * g_sb_q1) * tanhf(0.5f * g_sb_q2), -0.9999f, 0.9999f));
                float m_msa = sgn_prod * min_abs;
                float m_nms = sgn_prod * (0.75f * min_abs);
                float m_sel = (g_sb_ldpc_alg == 0) ? m_spa : ((g_sb_ldpc_alg == 1) ? m_msa : ((g_sb_ldpc_alg == 2) ? m_nms : m_c2v));
                float app_sel = g_sb_q0 + m_sel;
                if (g_sb_ldpc_alg == 0) {
                    snprintf(nb, sizeof(nb), R"(m_{\mathrm{SPA}} = 2\,\mathrm{atanh}(\tanh(%.1f)\tanh(%.1f)) = %+.2f \Rightarrow \mathrm{APP}' = %+.2f)", 0.5f*g_sb_q1, 0.5f*g_sb_q2, m_spa, app_sel);
                    draw_deriv_step_card(4, "经典 LDPC · SPA 精确和积算法 (Belief Propagation)",
                        "严格按概率因子图推导出的最优校验更新公式，精度最高，但双曲正切 tanh/atanh 硬件开销极高。",
                        R"(m_{c\to v} = 2\,\mathrm{atanh}\left(\prod_{v'\ne v} \tanh\left(\frac{q_{v'}}{2}\right)\right))", nb,
                        tk);
                } else if (g_sb_ldpc_alg == 1) {
                    snprintf(nb, sizeof(nb), R"(m_{\mathrm{MSA}} = (%+.0f)\cdot\min(|%.1f|,|%.1f|) = %+.2f \;\;(\text{精确SPA}=%+.2f))", sgn_prod, g_sb_q1, g_sb_q2, m_msa, m_spa);
                    draw_deriv_step_card(4, "经典 LDPC · MSA 标准最小和算法",
                        "用最小幅值近似 tanh 乘积，彻底消除非线性运算，但会系统性高估外信息幅值（需用 NMS/OMS 修正）。",
                        R"(m_{c\to v} = \left(\prod_{v'\ne v}\sgn(q_{v'})\right)\min_{v'\ne v}|q_{v'}|)", nb, "看代入值: MSA 总是略大于精确 SPA。");
                } else if (g_sb_ldpc_alg == 2) {
                    snprintf(nb, sizeof(nb), R"(m_{\mathrm{NMS}} = (%+.0f)\cdot 0.75\cdot %.1f = %+.2f \;\;(\text{精确SPA}=%+.2f))", sgn_prod, min_abs, m_nms, m_spa);
                    draw_deriv_step_card(4, "经典 LDPC · NMS 归一化最小和 (α=0.75)",
                        "对最小和结果乘以衰减因子 α=0.75（硬件移位 1/2 + 1/4），有效消除幅值高估，逼近 SPA 性能。",
                        R"(m_{c\to v} = \alpha\left(\prod_{v'\ne v}\sgn(q_{v'})\right)\min_{v'\ne v}|q_{v'}|, \quad \alpha=0.75)", nb, "NMS 与 OMS 是 5G NR 商用基带芯片的两大主力译码核。");
                } else {
                    snprintf(nb, sizeof(nb), R"(m_{\mathrm{OMS}} = (%+.0f)\cdot\max(0, %.1f-0.5) = %+.2f \;\;(\text{精确SPA}=%+.2f) \Rightarrow \mathrm{APP}'=%+.2f)", sgn_prod, min_abs, m_c2v, m_spa, app_sel);
                    snprintf(tk, sizeof(tk), "噪翻比特 q0=%+.1f 经 OMS 投票更新为 %+.2f（%s）！对比 SPA=%+.2f。", g_sb_q0, app_sel, app_sel >= 0 ? "成功翻正!" : "仍为负", m_spa);
                    draw_deriv_step_card(4, "经典 LDPC · 分层 OMS 偏置最小和 (β=0.5)",
                        "从最小幅值中减去固定偏置 β=0.5，硬件只需比较器与减法器，即可达到几乎与 SPA 相同的 BLER！",
                        R"(m_{c\to v} = \left(\prod_{v'\ne v}\sgn(q_{v'})\right)\max(0, \min_{v'\ne v}|q_{v'}|-\beta), \quad \mathrm{APP}' = q_0 + m_{c\to v})", nb, tk);
                }
                vdiag_ldpc_tanner(g_sb_q0, g_sb_q1, g_sb_q2, m_sel, app_sel);
            }
        } else if (g_quest_idx == 8) {
            float f_val = ((g_sb_pol_l0 >= 0 ? 1.0f : -1.0f) * (g_sb_pol_l1 >= 0 ? 1.0f : -1.0f)) * std::min(fabsf(g_sb_pol_l0), fabsf(g_sb_pol_l1));
            float g_val = ((g_sb_pol_u0 == 0) ? g_sb_pol_l0 : -g_sb_pol_l0) + g_sb_pol_l1;
            if (st >= 1) {
                snprintf(nb, sizeof(nb), R"(\text{实测 HARQ-IR: } %d\text{次传输}, \; \text{均}|LLR|=[%.1f,\;%.1f,\;%.1f,\;%.1f])",
                         g_nr.tx_used, g_nr.harq_tx_llr_abs[0], g_nr.harq_tx_llr_abs[1], g_nr.harq_tx_llr_abs[2], g_nr.harq_tx_llr_abs[3]);
                draw_deriv_step_card(1, "HARQ-IR 增量冗余软合并（环形缓冲 RV 0→2→3→1）",
                    "【HARQ-CC vs HARQ-IR 的本质区别】当某次传输 CRC 校验失败时，接收端并不会丢弃这份含噪数据，而是把它的软 LLR 存进环形缓冲区，请求基站重传。\n【推导逻辑】追赶合并 (CC) 每次重发相同的 RV0 比特，软 LLR 相加只获得能量合并增益；而增量冗余 (IR) 按 RV 0→2→3→1 轮换发送全新的 LDPC 校验比特，叠加进环形缓冲后既提升了有效信噪比，又把等效码率越拉越低，额外赚取可观的编码增益！",
                    R"(\mathrm{LLR}_{\mathrm{cb}}[n] \leftarrow \mathrm{LLR}_{\mathrm{cb}}[n] + \mathrm{LLR}_{\mathrm{rx}}[n] \quad (\mathrm{RV} \in \{0,2,3,1\}))", nb,
                    "边缘低 SNR 单次失败时，IR 重传能靠软合并把码块救活。");
                vdiag_harq_ring(g_nr.tx_used);
            }
            if (st >= 2) {
                snprintf(nb, sizeof(nb), R"(\mathrm{RNTI}=%d \Rightarrow Y_p = %d, \; \text{唯一 CCE}=%d/48 \;(\text{去重省 }%d\text{次}), \; \mathrm{CR}_{\mathrm{eq}}=%.1f)",
                         g_pdcch_rnti, g_pdcch_yp, g_pdcch_uniq, g_pdcch_saved, g_nr.pdcch_et_cr_eq);
                draw_deriv_step_card(2, "PDCCH 搜索空间哈希与 Candi-SNR 免除法早停",
                    "【什么是 PDCCH 盲检】基站给手机发调度指令（DCI）时，不会提前告诉手机它放在哪几个 CCE 资源上，手机必须按 3GPP 哈希公式 Y_p = (39827·Y_{p-1}) mod 65537 算出若干候选位置逐个尝试译码。\n【芯片省电绝招】① Non-ovlp CCE 去重：不同聚合等级 AL 的候选常共享相同 CCE，缓存去重避免重复解调；② Candi-SNR 早停：用移位 K >> log2(AL) 免除法算出等效码率，若当前候选信噪比远低于译码门限，直接跳过 Polar 译码省电！",
                    R"(Y_p = (39827\cdot Y_{p-1})\bmod 65537, \quad \mathrm{CR}_{\mathrm{eq}} = \frac{K}{2^{\log_2 \mathrm{AL}}} = K \gg \mathrm{al\_type})", nb,
                    "极差候选直接跳过 Polar 译码，节省基带能耗。");
            }
            if (st >= 3) {
                snprintf(a00, 28, "1"); snprintf(a01, 28, "0"); snprintf(a10, 28, "1"); snprintf(a11, 28, "1");
                snprintf(nb, sizeof(nb), R"(f = \sgn(%+.1f)\sgn(%+.1f)\min(|%.1f|,|%.1f|) = %+.2f, \quad g = %+.2f)",
                         g_sb_pol_l0, g_sb_pol_l1, g_sb_pol_l0, g_sb_pol_l1, f_val, g_val);
                draw_deriv_step_card(3, "Polar 极化码 2×2 蝶形核 G₂ 与 SC 译码 f/g 递推",
                    "【信道极化的惊人直觉】Arıkan 发现，如果把两个独立比特 u0, u1 经 2×2 矩阵 G2 混合成 x0 = u0⊕u1, x1 = u1 再发出去：\n【推导逻辑】接收端先译 u0 时不知道 u1，只能把两路 LLR 串联做异或运算 f(L0,L1) ≈ sgn(L0L1)·min(|L0|,|L1|)，幅值被拉低（信道变差，专门放已知的“冻结比特 0”）；一旦 u0 确定，译 u1 时两路观测直接同相相加 g = (1-2u_hat0)L0 + L1，信噪比翻倍（信道变强，专门传宝贵的信息比特）！递归做 N=256 次，好信道趋近无差错！",
                    R"(\mathbf{G}_2 = \begin{bmatrix}1 & 0 \\ 1 & 1\end{bmatrix}, \quad f(L_0,L_1) \approx \sgn(L_0L_1)\min(|L_0|,|L_1|), \quad g = (1-2\hat{u}_0)L_0 + L_1)", nb,
                    "拖动左侧 L0、L1，看 f 变弱而 g 叠加变强（这就是“信道极化”本质）！");
                draw_math_mat2(R"(\mathbf{G}_2 =)", a00, a01, a10, a11);
            }
            if (st >= 4) {
                snprintf(nb, sizeof(nb), R"(\text{Polar } N=%d, \; \mathrm{CRC24C}=\text{%s}, \; \text{FA 不一致比特 } \mathrm{IBC}=%d)",
                         g_nr.pdcch_polar_N, g_nr.pdcch_crc_ok ? "PASS" : "FAIL", g_nr.pdcch_fa_ibc);
                if (g_sb_polar_alg == 1) {
                    float pm_pen = (f_val >= 0.0f) ? fabsf(f_val) : 0.0f;
                    snprintf(nb, sizeof(nb), R"(\text{保留 } L=8\text{ 条最优路径: 若硬判与 } f=%+.2f\text{ 相反则惩罚 } \Delta\mathrm{PM} = |f| = %.2f)", f_val, fabsf(f_val));
                    draw_deriv_step_card(4, "经典算法 · CA-SCL (CRC 辅助列表译码) 与 FA Checker",
                        "SC 单路径一旦某位判错就会一路错到底；CA-SCL 同时保留 L=8 条路径并按路径度量 PM 剪枝，最后用 CRC24C 挑出唯一正确路径！",
                        R"(\mathrm{PM}_i^{(l)} = \mathrm{PM}_{i-1}^{(l)} + \begin{cases} 0, & \hat{u}_i = \mathrm{sign}(L_i) \\ |L_i|, & \hat{u}_i \ne \mathrm{sign}(L_i) \end{cases})", nb,
                        "5G NR 控制信道普遍采用 CA-SCL (L=8)，比 SC 获得约 1.5~2.5 dB 编码增益！");
                    (void)pm_pen;
                } else {
                    draw_deriv_step_card(4, "CRC24C 校验与重编码 FA Checker 虚警剔除",
                        "【为什么过了 CRC 还会是假的？】手机每次盲检要试几十个候选位置，即使当前位置根本没发给自己的指令（全是纯噪声），24-bit CRC 也有 2^{-24} 概率偶然蒙对（虚警），一旦误信虚假调度就会导致整帧数据错乱！\n【FA Checker 原理】把译出的信息位重新做一次 Polar 编码得到重建码字 x_hat，逐比特检查它与原始接收 LLR 的符号是否一致。如果是真信号，不一致比特数 IBC 极小；如果是纯噪声蒙对的，约一半比特符号相反（IBC 极大），一眼即可剔除虚警！",
                        R"(\mathrm{IBC} = \sum_{n=0}^{N-1} \mathbb{I}\left(\mathrm{sign}(\mathrm{LLR}_n) \ne (1 - 2\hat{x}_n)\right))", nb,
                        "防止纯噪声盲检时因 CRC 偶然碰撞误解出虚假调度指令。");
                }
            }
        } else {
            float s1 = std::max(0.01f, g_nr.singular_s1), s2 = std::max(0.001f, g_nr.singular_s2);
            float kap = s1 / s2;
            if (st >= 1) {
                if (g_nrcfg.n_rx >= 4) {
                    snprintf(nb, sizeof(nb), R"(\boldsymbol{\Sigma}=\mathrm{diag}(%.3f,\;%.3f,\;%.3f,\;%.3f) \;\Rightarrow\; \kappa(\mathbf{H}) = %.2f)",
                             g_nr.singular_s[0], g_nr.singular_s[1], g_nr.singular_s[2], g_nr.singular_s[3], g_nr.mimo_cond_num);
                    draw_deriv_step_card(1, "4×4 MIMO 信道 Jacobi SVD 奇异值分解与条件数 κ(H)",
                        "【把 4×4 耦合矩阵变成 4 条独立水管】对 4×4 复信道矩阵 H 做 4 阶 Hermitian Jacobi SVD（H = U Σ V^H），对角矩阵 Σ = diag(σ1, σ2, σ3, σ4) 揭示了 4 条正交空间特征流。\n【关键指标】只有当 σ3、σ4 同样足够强（富散射多径环境）时才支撑 RI=4；若在纯远场 LOS 下 σ3,σ4≈0，则系统自动降秩为 RI=2。",
                        R"(\mathbf{H} = \mathbf{U}\boldsymbol{\Sigma}\mathbf{V}^H, \quad \boldsymbol{\Sigma} = \mathrm{diag}(\sigma_1,\sigma_2,\sigma_3,\sigma_4), \quad \kappa(\mathbf{H}) = \frac{\sigma_1}{\sigma_{\min}})", nb,
                        "下方为当前 3D 实测 4×4 信道的全部 4 个奇异值分量：");
                    if (ImGui::BeginTable("##Svd4Tbl", 4, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
                        ImGui::TableSetupColumn("σ1 (主特征流)"); ImGui::TableSetupColumn("σ2 (双极化流)");
                        ImGui::TableSetupColumn("σ3 (第3空间流)"); ImGui::TableSetupColumn("σ4 (第4空间流)");
                        ImGui::TableHeadersRow();
                        ImGui::TableNextRow();
                        for (int k = 0; k < 4; k++) {
                            ImGui::TableSetColumnIndex(k);
                            ImGui::Text("%.4f", g_nr.singular_s[k]);
                        }
                        ImGui::EndTable();
                    }
                } else {
                    snprintf(a00, 28, "%.3f", s1); snprintf(a01, 28, "0.000"); snprintf(a10, 28, "0.000"); snprintf(a11, 28, "%.3f", s2);
                    snprintf(nb, sizeof(nb), R"(\sigma_1 = %.3f, \; \sigma_2 = %.3f \;\Rightarrow\; \kappa(\mathbf{H}) = \frac{\sigma_1}{\sigma_2} = %.2f)", s1, s2, kap);
                    draw_deriv_step_card(1, "MIMO 信道 SVD 奇异值分解与条件数 κ(H)",
                        "【把抽象矩阵变成直观水管】对任意 2×2 复信道矩阵做奇异值分解 H = U Σ V^H：右乘 V 相当于发端对准特征方向，左乘 U^H 相当于收端解耦，中间的对角矩阵 Σ = diag(σ1, σ2) 说明复杂的空间耦合信道本质上等价于两条互不干扰的独立平行管道！\n【关键指标】σ1 ≥ σ2 是两条管道的振幅增益，条件数 κ(H) = σ1/σ2 衡量两条管道有多不均衡：κ≈1 代表两条都粗壮（适合发双流），κ≫1 代表第二条几乎堵死。",
                        R"(\mathbf{H} = \mathbf{U}\boldsymbol{\Sigma}\mathbf{V}^H, \quad \boldsymbol{\Sigma} = \begin{bmatrix}\sigma_1 & 0 \\ 0 & \sigma_2\end{bmatrix}, \quad \kappa(\mathbf{H}) = \frac{\sigma_1}{\sigma_2})", nb,
                        "下方展示当前 3D 实测信道的奇异值对角矩阵 Σ。");
                    draw_math_mat2(R"(\boldsymbol{\Sigma}_{\mathrm{SVD}} =)", a00, a01, a10, a11);
                }
            }
            if (st >= 2) {
                float kap_live = (g_nrcfg.n_rx >= 4) ? g_nr.mimo_cond_num : kap;
                snprintf(nb, sizeof(nb), R"(\kappa(\mathbf{H}) = %.2f \Rightarrow \text{建议秩 } \mathrm{RI} = %d \;(\text{当前 } \mathrm{CQI}=%d))", kap_live, g_nr.csi_ri, g_nr.csi_cqi);
                draw_deriv_step_card(2, "秩指示 RI 判决准则（何时发 2 流、何时降秩发 1 流？）",
                    "【为什么有时少发一路反而更快？】发双流时发射总功率必须平分给两路，而且接收端为了拆开弱流会产生严重噪声放大。\n【判决逻辑】UE 分别估算发 Rank-1 与 Rank-2 的等效信道总容量（香农公式求和），当条件数 κ(H) 过大导致双流有效吞吐反而不如单流时，立刻上报秩指示 RI=1，通知基站把全部能量集中到最粗的 σ1 管道上！",
                    R"(\mathrm{RI} = \begin{cases} 2, & \text{if } \kappa(\mathbf{H}) \text{ 小且双流总容量更高} \\ 1, & \text{otherwise} \end{cases})", nb,
                    "双极化天线就是为了让 σ2 保持强劲，从而在纯 LOS 下也能稳定 RI=2。");
            }
            if (st >= 3) {
                snprintf(a00, 28, "+0.707"); snprintf(a01, 28, "+0.707"); snprintf(a10, 28, "+0.707"); snprintf(a11, 28, "-0.707");
                snprintf(b00, 28, "+0.707"); snprintf(b01, 28, "+0.707"); snprintf(b10, 28, "+0.707j"); snprintf(b11, 28, "-0.707j");
                snprintf(nb, sizeof(nb), R"(\text{4码字容量}= [%.2f,\;%.2f,\;%.2f,\;%.2f]\,\mathrm{bps/Hz} \Rightarrow \mathrm{PMI}^* = %d)",
                         q10_caps[0], q10_caps[1], q10_caps[2], q10_caps[3], q10_best);
                draw_deriv_step_card(3, "3GPP TS 38.214 Type I 码本矩阵与波束遍历搜索",
                    "【为什么不直接把整个信道矩阵 H 发回给基站？】FDD 系统中把每个子载波的复矩阵 H 传回基站开销太大。\n【Type I 码本原理】3GPP 预先规定了一本极小的公共密码本（2 端口仅 4 个酉矩阵 W0..W3，对应 0°/90°/180°/270° 四种相位对齐）。手机在本地逐个试乘 H·W_i，算出每个码字的互信息容量 log2 det(I + SNR·W^H H^H H W)，只用 2 个比特把最优编号 PMI 发回基站即可实现闭环波束赋形！",
                    R"(\mathbf{W}^* = \arg\max_{\mathbf{W} \in \mathcal{C}_{\mathrm{TypeI}}} \log_2\det\left(\mathbf{I} + \mathrm{SNR}\cdot\mathbf{W}^H\mathbf{H}^H\mathbf{H}\mathbf{W}\right))", nb,
                    "拖动左侧「天线相位差 φ」，看左图 4 个码字容量柱状图随相位自动切换最优 PMI！");
                vdiag_pmi_beam_polar(g_sb_pmi_phi, q10_best);
                draw_mat2_pair(R"(\mathbf{W}_{\mathrm{R2},0}=)", a00, a01, a10, a11,
                               R"(\mathbf{W}_{\mathrm{R2},1}=)", b00, b01, b10, b11);
            }
            if (st >= 4) {
                snprintf(nb, sizeof(nb), R"(\text{全链路闭环反馈: PMI}=%d \;(%+.2f\,\mathrm{dB}), \; \mathrm{CQI}=%d, \; \text{推荐 MCS}=%d)",
                         g_nr.csi_pmi, g_nr.csi_pmi_gain_db, g_nr.csi_cqi, g_nr.csi_rec_mcs);
                draw_deriv_step_card(4, "闭环反馈生效：发射端应用预编码与自适应 MCS",
                    "【完整闭环的形成】手机把测量结果压缩成三个核心反馈量发给基站：① RI（发几路流）、② PMI（用哪个预编码波束矩阵对齐发射相位）、③ CQI（0~15 级信道质量指示，对应目标 BLER≤10% 下的最高调制编码阶数 MCS）。下一时隙基站立刻按此调整发射参数，让整个无线链路时刻贴近香农容量极限运行！",
                    R"(\mathbf{H}_{\mathrm{eff}} = \mathbf{H}\cdot\mathbf{W}_{\mathrm{PMI}}, \quad \mathrm{MCS}_{\mathrm{next}} = f(\mathrm{CQI}))", nb,
                    "勾选左侧「全链路开启 Type I PMI 闭环预编码」，观察后均衡 SINR 直接抬升！");
            }
        }

        /* 【本关随堂自测】巩固掌握度并自动点亮通关进度 */
        ImGui::Spacing();
        ImGui::Separator();
        {
            const TeachInsight &ins = is_lte_r ? g_teach_insights_lte[g_quest_idx] : g_teach_insights[g_quest_idx];
            char qhdr[96];
            snprintf(qhdr, sizeof(qhdr), " %s 第 %d 关随堂自测 (%s)##Quiz%d_%d",
                     is_lte_r ? "[LTE]" : "[NR]", g_quest_idx + 1, qdone_arr[g_quest_idx] ? "已掌握 ✓" : "点击作答", is_lte_r ? 1 : 0, g_quest_idx);
            if (ImGui::CollapsingHeader(qhdr, ImGuiTreeNodeFlags_DefaultOpen)) {
                ImGui::TextWrapped("题目: %s", ins.q_text);
                for (int oi = 0; oi < 3; oi++) {
                    bool sel = (qsel_arr[g_quest_idx] == oi);
                    char oid[128];
                    snprintf(oid, sizeof(oid), "%s##q%d_%d_%d", ins.opts[oi], is_lte_r ? 1 : 0, g_quest_idx, oi);
                    if (ImGui::RadioButton(oid, sel)) {
                        qsel_arr[g_quest_idx] = oi;
                        if (oi == ins.ans) qdone_arr[g_quest_idx] = true;
                    }
                }
                if (qsel_arr[g_quest_idx] >= 0) {
                    bool ok = (qsel_arr[g_quest_idx] == ins.ans);
                    ImGui::TextColored(ok ? ImVec4(0.32f, 0.96f, 0.62f, 1.0f) : ImVec4(0.98f, 0.45f, 0.45f, 1.0f),
                                       ok ? "✓ 回答正确！解析：" : "✗ 再想一下~ 解析：");
                    ImGui::TextWrapped("%s", ins.q_exp);
                }
            }
        }
    }
    ImGui::EndChild();

    /* 4. 底部常驻条: 追踪一个比特的一生 (Follow One Bit) */
    {
        ImGui::BeginChild("##FollowOneBit", ImVec2(-1, bit_bar_h), true, ImGuiWindowFlags_NoScrollbar);
        const NrScProbe &sp = g_nr.sc_probe;
        ImGui::TextColored(ImVec4(0.30f, 0.94f, 0.72f, 1.0f), "【追踪一个比特的一生 · %s | %d×%d MIMO | SC k=%d (RB %d) 第 0 号比特】",
                           (g_nrcfg.rat_mode == 1) ? "4G LTE Turbo" : "5G NR LDPC",
                           g_nrcfg.n_rx, g_nrcfg.n_layers, sp.sc, sp.rb);
        ImGui::SameLine();
        if (ImGui::SmallButton("进入 ⑤ 数字IC · 单子载波矩阵审计 →")) g_active_workspace = 4;
        if (sp.valid) {
            char b0[64], b1[64], b2[64], b3[64], b4[64], b5[64], b6[64];
            snprintf(b0, sizeof(b0), "1.编码比特\nb0=%d (扰%d)", sp.tx_coded_bits[0], sp.scram_bits[0]);
            snprintf(b1, sizeof(b1), "2.Gray-QAM\ns=%+.2f%+.2fj", sp.tx_sym_re[0], sp.tx_sym_im[0]);
            snprintf(b2, sizeof(b2), "3.3D信道\nH00=%+.2f%+.2fj", sp.h_true_re[0], sp.h_true_im[0]);
            snprintf(b3, sizeof(b3), "4.加噪接收\ny0=%+.2f%+.2fj", sp.y_dfe_re[0], sp.y_dfe_im[0]);
            snprintf(b4, sizeof(b4), "5.MIMO均衡\ns_hat=%+.2f%+.2fj", sp.s_hat_re[0], sp.s_hat_im[0]);
            snprintf(b5, sizeof(b5), "6.解扰LLR\nLLR=%+.2f", sp.llr_descr[0]);
            snprintf(b6, sizeof(b6), "7.译码还原\nb_hat=%d (%s)", sp.hard_bits[0], (sp.hard_bits[0] == sp.tx_coded_bits[0]) ? "正确" : "翻转");
            const char *nodes[7] = { b0, b1, b2, b3, b4, b5, b6 };
            ImDrawList *dl = ImGui::GetWindowDrawList();
            ImVec2 bp = ImGui::GetCursorScreenPos();
            float bw = (avail_w - S(26.0f) - 6.0f * S(12.0f)) / 7.0f, bh = S(42.0f);
            for (int i = 0; i < 7; i++) {
                float x = bp.x + i * (bw + S(12.0f));
                bool err = (i == 6 && sp.hard_bits[0] != sp.tx_coded_bits[0]);
                dl->AddRectFilled(ImVec2(x, bp.y), ImVec2(x + bw, bp.y + bh), err ? IM_COL32(120, 32, 36, 230) : (i == 6 ? IM_COL32(18, 92, 62, 230) : IM_COL32(18, 32, 54, 235)), S(5.0f));
                dl->AddRect(ImVec2(x, bp.y), ImVec2(x + bw, bp.y + bh), err ? IM_COL32(248, 113, 113, 255) : IM_COL32(62, 165, 225, 220), S(5.0f));
                dl->AddText(ImVec2(x + S(6.0f), bp.y + S(4.0f)), IM_COL32(236, 244, 255, 255), nodes[i]);
                if (i < 6) dl->AddLine(ImVec2(x + bw, bp.y + bh * 0.5f), ImVec2(x + bw + S(12.0f), bp.y + bh * 0.5f), IM_COL32(90, 210, 245, 220), 1.8f);
            }
            ImGui::Dummy(ImVec2(avail_w - S(16.0f), bh));
        } else {
            ImGui::TextDisabled("等待链路计算完成后显示第 0 号比特的完整流转过程...");
        }
        ImGui::EndChild();
    }
}

#endif /* EM3D_BEGINNER_CLASSROOM_HPP */
