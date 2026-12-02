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
    ImGui::TextColored(ImVec4(0.32f, 0.88f, 1.0f, 1.0f), "第 %d 步 · %s", step_no, title);
    ImGui::PushStyleColor(ImGuiCol_Text, g_dark_theme ? ImVec4(0.84f, 0.89f, 0.96f, 1.0f) : ImVec4(0.15f, 0.22f, 0.34f, 1.0f));
    ImGui::TextWrapped("%s", why_explain);
    ImGui::PopStyleColor();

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
static void draw_beginner_classroom_view() {
    float avail_h = ImGui::GetContentRegionAvail().y;
    float avail_w = ImGui::GetContentRegionAvail().x;

    /* 1. 顶部 10 关两行导航栏 */
    {
        ImGui::BeginChild("##QuestBar10", ImVec2(-1, S(82.0f)), true, ImGuiWindowFlags_NoScrollbar);
        const char *qnames[10] = {
            "1.发射与OFDM/ADC", "2.多径与双极化信道", "3.两级CFO/STO同步", "4.RAWCE与CDM2解正交", "5.2D Wiener信道估计",
            "6.Fused NE与Cholesky", "7.MIMO检测全过程", "8.折叠LLR与LDPC", "9.HARQ与PDCCH Polar", "10.闭环CSI/SVD/PMI"
        };
        float gap = S(20.0f);
        float bw = (avail_w - S(26.0f) - 4.0f * gap) / 5.0f;
        ImDrawList *qdl = ImGui::GetWindowDrawList();
        for (int i = 0; i < 10; i++) {
            bool sel = (g_quest_idx == i);
            ImVec4 col = sel ? ImVec4(0.08f, 0.56f, 0.78f, 1.0f)
                             : (i == 6 ? ImVec4(0.32f, 0.22f, 0.52f, 1.0f) : ImVec4(0.15f, 0.22f, 0.34f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_Button, col);
            if (ImGui::Button(qnames[i], ImVec2(bw, S(28.0f)))) g_quest_idx = i;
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

    float bit_bar_h = S(78.0f);
    float body_h = std::max(S(320.0f), avail_h - S(84.0f) - bit_bar_h);
    float left_w = avail_w * 0.46f;

    MimoTeachCalc mimo_c = {};
    if (g_quest_idx == 6) compute_mimo_teach(mimo_c);
    float q8_d0_sq = 0.0f, q8_d1_sq = 0.0f;
    float q10_caps[4] = {0}; int q10_best = 0;

    /* 2. 左栏 (46%): 可调滑块 + 物理直觉微沙盒 */
    ImGui::BeginChild("##BegLeftSandbox", ImVec2(left_w, body_h), true);
    {
        ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.65f, 1.0f), "【互动参数调节与物理直觉画布 · 右侧全部公式与矩阵同步重算】");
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
            ImGui::SliderFloat("端口0 真实信道 H0", &g_sb_cdm_h0, -1.0f, 1.0f, "%+.2f");
            ImGui::SliderFloat("端口1 真实信道 H1", &g_sb_cdm_h1, -1.0f, 1.0f, "%+.2f");
            ImGui::SliderFloat("未补偿残余 STO (samp)", &g_sb_cdm_sto, -8.0f, 8.0f, "%+.1f samp");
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
                if (g_sb_mimo_alg == 0) { g_nrcfg.eq_mode = MIMO_ALG_ZF; start_nr(); }
                else if (g_sb_mimo_alg == 1 || g_sb_mimo_alg == 2) { g_nrcfg.eq_mode = MIMO_ALG_MMSE; start_nr(); }
                else { g_nrcfg.eq_mode = MIMO_ALG_RML; start_nr(); }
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
            const char *lalgs[4] = { "SPA (精确和积 tanh)", "MSA (标准最小和)", "NMS (归一化最小和 α=0.75)", "OMS (偏置最小和 β=0.5)" };
            if (ImGui::Combo("经典LDPC算法##la", &g_sb_ldpc_alg, lalgs, 4)) {
                g_nrcfg.ldpc_offset = (g_sb_ldpc_alg == 1) ? 0.0f : 0.5f;
                start_nr();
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
            const char *palgs[2] = { "SC (连续消除译码)", "CA-SCL (CRC辅助列表译码 L=8)" };
            ImGui::Combo("经典Polar算法##pa", &g_sb_polar_alg, palgs, 2);
            ImGui::SliderFloat("Polar 输入 L0", &g_sb_pol_l0, -6.0f, 6.0f, "%+.2f");
            ImGui::SliderFloat("Polar 输入 L1", &g_sb_pol_l1, -6.0f, 6.0f, "%+.2f");
            ImGui::RadioButton("u0 = 0", &g_sb_pol_u0, 0); ImGui::SameLine(); ImGui::RadioButton("u0 = 1", &g_sb_pol_u0, 1);
            draw_sandbox_q9_polar(ImGui::GetContentRegionAvail().x, std::max(S(220.0f), ImGui::GetContentRegionAvail().y - S(6.0f)));
        } else {
            ImGui::SliderFloat("天线间信道相位差 φ (°)", &g_sb_pmi_phi, -180.0f, 180.0f, "%+.0f°");
            ImGui::SliderFloat("链路 SNR (dB)", &g_sb_pmi_snr, 0.0f, 24.0f, "%.1f dB");
            bool pe = g_nrcfg.pmi_precoding_en != 0;
            if (ImGui::Checkbox("全链路开启 Type I PMI 闭环预编码", &pe)) { g_nrcfg.pmi_precoding_en = pe ? 1 : 0; start_nr(); }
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
        if (ImGui::SmallButton("从第1步重来")) st = 1;
        ImGui::Separator();

        char nb[280], tk[220];
        char a00[28], a01[28], a10[28], a11[28], b00[28], b01[28], b10[28], b11[28];

        if (g_quest_idx == 0) {
            int scram = (g_sb_tx_b0 ^ g_sb_tx_gold);
            float sqnr = 6.02f * (float)g_sb_adc_b + 1.76f;
            if (st >= 1) {
                snprintf(nb, sizeof(nb), R"(c_{\mathrm{scram}} = (%d + %d) \bmod 2 = %d \quad (\mathrm{TBS}=%d\text{ bits, BG}%d, Z_c=%d))",
                         g_sb_tx_b0, g_sb_tx_gold, scram, g_nr.tbs, g_nr.bg, g_nr.zc);
                draw_deriv_step_card(1, "31 阶 Gold 序列加扰：打散连 0/连 1 防止频谱尖峰",
                    "LDPC 编码后的比特与小区专属伪随机序列模 2 加（异或），随机化信号统计特性并隔离邻区干扰。",
                    R"(c_{\mathrm{scram}}(i) = \left(b_{\mathrm{RM}}(i) + c_{\mathrm{Gold}}(i)\right) \bmod 2)", nb,
                    "切换左侧原比特 b 与 Gold 比特 c，直接核对异或结果。");
            }
            if (st >= 2) {
                snprintf(nb, sizeof(nb), R"(16\mathrm{QAM}: E_{\mathrm{avg}} = \frac{1^2+3^2}{2}\cdot 2 = 10 \Rightarrow s = \frac{I + jQ}{\sqrt{10}} = 0.3162\,(I+jQ))");
                draw_deriv_step_card(2, "3GPP 嵌套 Gray-QAM 星座映射与单位功率归一化",
                    "将每 Qm 个加扰比特映射为复数符号，并除以平均能量平方根确保平均发射功率 E[|s|²] = 1。",
                    R"(s(k) = \frac{1}{\sqrt{E_{\mathrm{QAM}}}}\left(I_{\mathrm{Gray}} + j\,Q_{\mathrm{Gray}}\right))", nb,
                    "相邻星座点仅差 1 比特，高 SNR 下 1 次符号误判只产生 1 比特错误。");
            }
            if (st >= 3) {
                snprintf(nb, sizeof(nb), R"(N_{\mathrm{fft}}=256, \; N_{\mathrm{cp}}=18 \Rightarrow T_{\mathrm{cp}} = 2.34\,\mu\mathrm{s} > \tau_{\max} \Rightarrow Y(k) = H(k)X(k))");
                draw_deriv_step_card(3, "OFDM IFFT 调制与循环前缀 CP（化线性卷积为循环卷积）",
                    "把符号末尾 N_cp 个样点复制到开头，只要多径最大时延小于 CP，频域每个子载波就完全独立无符号间干扰！",
                    R"(x[n] = \frac{1}{\sqrt{N}}\sum_{k=0}^{N-1} X[k]\,e^{j2\pi kn/N}, \quad y = h \circledast x \iff Y[k] = H[k]X[k])", nb,
                    "代价是多个独立子载波同相叠加产生高峰均比（实测 PAPR ≈ 7~10 dB）。");
                vdiag_ofdm_cp();
            }
            if (st >= 4) {
                snprintf(nb, sizeof(nb), R"(B = %d \Rightarrow \Delta = \frac{2}{2^{%d}} = %.5f, \quad \mathrm{SQNR} = 6.02 \cdot %d + 1.76 = %.1f\,\mathrm{dB})",
                         g_sb_adc_b, g_sb_adc_b, 2.0f / (float)(1 << g_sb_adc_b), g_sb_adc_b, sqnr);
                draw_deriv_step_card(4, "ADC B-bit 定点量化与量化信噪比 SQNR 推导",
                    "均匀量化误差近似服从 [-Δ/2, +Δ/2] 均匀分布，方差为 Δ²/12，因此每增加 1 bit 位宽，SQNR 提升 6.02 dB。",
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
                snprintf(nb, sizeof(nb), R"(\lambda = \frac{3.00\times 10^8}{%.2f\times 10^9} = %.4f\,\mathrm{m} \Rightarrow \mathrm{PL} = 20\log_{10}\left(\frac{4\pi\cdot %.1f}{%.4f}\right) = %.2f\,\mathrm{dB})", fc, lam, g_sb_d_m, lam, fspl);
                draw_deriv_step_card(1, "波长与 Friis 自由空间路损", "功率扩散到球面 4πd²，有效接收面积正比于 λ²。",
                    R"(\lambda = \frac{c}{f_c}, \quad \mathrm{PL}_{\mathrm{FSPL}} = 20\log_{10}\left(\frac{4\pi d}{\lambda}\right))", nb, "距离或频率翻倍，路损均增加 6.02 dB。");
            }
            if (st >= 2) {
                snprintf(a00, 28, "+1.000"); snprintf(a01, 28, "+1.000"); snprintf(a10, 28, "+1.000"); snprintf(a11, 28, "+1.000");
                snprintf(b00, 28, "+1.000"); snprintf(b01, 28, "%+.3f", xpd_a); snprintf(b10, 28, "%+.3f", -xpd_a); snprintf(b11, 28, "+1.000");
                snprintf(nb, sizeof(nb), R"(\mathrm{XPD} = %.1f\,\mathrm{dB} \Rightarrow \chi = 10^{-%.1f/20} = %.3f \Rightarrow \kappa(\mathbf{H}_{\mathrm{XPol}}) = %.2f)", g_sb_xpd_db, g_sb_xpd_db, xpd_a, cond_xpol);
                draw_deriv_step_card(2, "±45° 双极化矩阵（为什么纯 LOS 下 2×2 MIMO 不会秩塌缩？）",
                    "左矩阵为单极化纯 LOS（两行完全相同，det=0 退化为 Rank-1 崩溃）；右矩阵为 3GPP TR 38.901 ±45° 双极化，满秩稳定承载双流！",
                    R"(\mathbf{H}_{\mathrm{XPol}} = \frac{1}{\sqrt{1+\chi^2}} \begin{bmatrix} 1 & \chi \\ -\chi & 1 \end{bmatrix}, \quad \chi = 10^{-\mathrm{XPD}/20})", nb,
                    "把 XPD 拖到 0 dB vs 15 dB，对比下面两个完整 2×2 矩阵的秩与条件数！");
                vdiag_xpol_antennas(g_sb_xpd_db);
                draw_mat2_pair(R"(\mathbf{H}_{\mathrm{ULA,LOS}}(\text{秩1})=)", a00, a01, a10, a11,
                               R"(\mathbf{H}_{\mathrm{XPol}}(\text{满秩2})=)", b00, b01, b10, b11);
            }
            if (st >= 3) {
                snprintf(nb, sizeof(nb), R"(\Delta\tau = \frac{%.1f}{0.300} = %.1f\,\mathrm{ns}, \quad h(\tau) = %.2f\,\delta(\tau) + %.2f\,\delta(\tau - %.1f))", g_sb_delta_d, tau_ns, g_sb_a1, g_sb_a2, tau_ns);
                draw_deriv_step_card(3, "多径路程差 → 时域脉冲响应", "反射波多走 Δd 米，晚到 Δτ = Δd/c 纳秒。",
                    R"(\Delta\tau = \frac{\Delta d}{c}, \quad h(\tau) = a_1\delta(\tau) + a_2\delta(\tau - \Delta\tau))", nb, "每绕行 3 米，晚到 10 纳秒。");
            }
            if (st >= 4) {
                snprintf(nb, sizeof(nb), R"(\Delta\phi = %.1f^\circ \Rightarrow |H(%.1f\,\mathrm{MHz})| = %.3f)", phase_deg, g_sb_fk_mhz, h_mag);
                draw_deriv_step_card(4, "傅里叶变换 → 频域复矢量旋转叠加", "时延变成频域相位旋转 e^{-j2πf_kΔτ}，反相时发生深衰落。",
                    R"(H(f_k) = a_1 + a_2\,e^{-j2\pi f_k\Delta\tau})", nb, "拖动左侧「观察频点 f_k」看矢量转到 180° 出现衰落谷。");
            }
            if (st >= 5) {
                snprintf(nb, sizeof(nb), R"(\tau_{\mathrm{rms}} = %.2f\,\mathrm{ns} \Rightarrow B_c \approx \frac{1000}{5\cdot %.2f} = %.2f\,\mathrm{MHz})", tau_rms, std::max(0.1f, tau_rms), bc_mhz);
                draw_deriv_step_card(5, "均方根时延扩展与相干带宽", "多径弥散越宽，频域起伏越密，相干带宽 Bc 越窄。",
                    R"(B_c \approx \frac{1}{5\,\tau_{\mathrm{rms}}})", nb, "实测 3D 场景多径扩展直接决定信道插值滤波器的带宽。");
            }
        } else if (g_quest_idx == 2) {
            double scs_hz = g_nrcfg.scs_khz * 1e3, ts_ns = 1e9 / (256.0 * scs_hz);
            double dt_dmrs_us = 9.0 * (256.0 + 18.0) * ts_ns * 1e-3;
            double dphi_dmrs = 2.0 * 3.14159265 * g_nr.cfo_fine_hz * (dt_dmrs_us * 1e-6);
            if (st >= 1) {
                snprintf(nb, sizeof(nb), R"(T_s = %.1f\,\mathrm{ns}, \; \Delta\tau = %+.2f\,\mathrm{samp}, \; \Delta f = %+.0f\,\mathrm{Hz})", ts_ns, g_nrcfg.sto_samples, g_nrcfg.cfo_hz);
                draw_deriv_step_card(1, "CFO 与 STO 接收失真模型", "频偏导致逐符号相位旋转，时偏导致频域线性相位斜坡。",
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
                    draw_deriv_step_card(2, "经典算法 · van de Beek CP 最大似然粗同步", "利用 CP 与符号尾部的重复性盲捕获边界和粗频偏，完全不占用额外前导开销。",
                        R"(\Lambda(d) = \frac{\left|\sum_m r[d+m]\,r^*[d+m+N_{\mathrm{fft}}]\right|}{\frac{1}{2}\sum_m(|r[d+m]|^2 + |r[d+m+N_{\mathrm{fft}}]|^2)})", nb, "捕获范围宽 (±0.5 SCS)，负责把大偏差压入 DM-RS 无模糊区间。");
                }
            }
            if (st >= 3) {
                snprintf(nb, sizeof(nb), R"(\hat{f}_{\mathrm{fine}} = \frac{%+.3f}{2\pi\cdot %.1f\,\mu\mathrm{s}} = %+.1f\,\mathrm{Hz} \quad (\text{残余 } %+.1f\,\mathrm{Hz}))", dphi_dmrs, dt_dmrs_us, g_nr.cfo_fine_hz, g_nr.cfo_res_hz);
                draw_deriv_step_card(3, "第 2 级：双 DM-RS 共轭相关细 CFO", "l=11 与 l=2 导频共轭相乘抵消信道相位，只留纯频偏相位差。",
                    R"(\hat{f}_{\mathrm{fine}} = \frac{\arg(\sum H^{(l_1)} H^{(l_0)*})}{2\pi\,\Delta T_{\mathrm{DMRS}}})", nb, "开启 CFO 补偿后，星座停止转圈。");
                vdiag_sync_grid();
            }
            if (st >= 4) {
                snprintf(nb, sizeof(nb), R"(\hat{\tau}_{\mathrm{fine}} = %+.2f\,\mathrm{samp} \quad (\text{残余 } %+.2f\,\mathrm{samp}))", g_nr.sto_fine_samp, g_nr.sto_res_samp);
                draw_deriv_step_card(4, "第 2 级：导频频域相位斜率细 STO", "测量相邻导频相位斜率即可反推亚样点级时偏并做频域去旋。",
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
                    "芯片里没有廉价的 1/√2 浮点乘法器，用整数 181 乘完右移 8 位，精度高达 -82.4 dB 且零除法器面积！",
                    R"(H_{\mathrm{raw}}(p) = y(p)\cdot r^*(p), \quad \frac{1}{\sqrt{2}} \approx \frac{181}{256} \;\; (\times 181 \gg 8))", nb,
                    "基带 ASIC 设计常用“定点移位逼近”换取极低功耗。");
            }
            if (st >= 2) {
                snprintf(a00, 28, "+0.500"); snprintf(a01, 28, "+0.500"); snprintf(a10, 28, "+0.500"); snprintf(a11, 28, "-0.500");
                snprintf(nb, sizeof(nb), R"(d_0 = %+.2f, \; d_1 = %+.2f%+.2fj \Rightarrow \hat{H}_0 = %+.2f%+.2fj, \; \hat{H}_1 = %+.2f%+.2fj)",
                         d0.re, d1.re, d1.im, p0_e.re, p0_e.im, p1_e.re, p1_e.im);
                draw_deriv_step_card(2, "FD-CDM2 正交覆盖码（OCC）分离 2 路共享导频",
                    "端口 0 用码 [+1,+1]、端口 1 用码 [+1,-1] 同时发在相邻两个导频上；接收端左乘 Hadamard 逆矩阵即可无损分离！",
                    R"(\begin{bmatrix}\hat{H}_0 \\ \hat{H}_1\end{bmatrix} = \frac{1}{2}\begin{bmatrix}1 & 1 \\ 1 & -1\end{bmatrix} \begin{bmatrix}d_0 \\ d_1\end{bmatrix})", nb,
                    "先保持左侧 STO=0，验证解出的 H0、H1 与真实值分毫不差！");
                draw_math_mat2(R"(\mathbf{W}_{\mathrm{CDM2}} =)", a00, a01, a10, a11);
            }
            if (st >= 3) {
                snprintf(nb, sizeof(nb), R"(\Delta\phi_{\mathrm{pil}} = %.1f^\circ \Rightarrow \text{端口0误差} = %.3f, \; \text{端口1误差} = %.3f)",
                         dphi * 180.0f / 3.14159265f, hypotf(p0_e.re - g_sb_cdm_h0, p0_e.im), hypotf(p1_e.re - g_sb_cdm_h1, p1_e.im));
                draw_deriv_step_card(3, "大 STO 破坏 CDM2 正交性的物理根因（为什么必须预去旋）",
                    "当存在未补偿大时偏 STO 时，d1 相对 d0 额外旋转了 e^{jΔφ}，导致 [+1,+1] 与 [+1,-1] 不再正交，发生严重层间串扰！",
                    R"(d_1 = (H_0 - H_1)\,e^{-j2\pi \frac{2\cdot\mathrm{STO}}{N_{\mathrm{fft}}}} \;\Rightarrow\; \text{解正交串扰 } \propto \sin(\Delta\phi/2))", nb,
                    "把左侧 STO 拖到 +6.0 samp，亲眼看 H0 和 H1 互相串扰偏离真实值！");
            }
            if (st >= 4) {
                snprintf(nb, sizeof(nb), R"(\text{CP 窗长 } N_{\mathrm{cp}}=18 \ll N_{\mathrm{fft}}=256 \Rightarrow \text{时域截断降噪增益} \approx 10\log_{10}\left(\frac{256}{18}\right) = 11.5\,\mathrm{dB})");
                draw_deriv_step_card(4, "DFT-CE 时延域加窗去噪（频域白噪 → 时域能量集中在 CP 内）",
                    "真实多径能量全部集中在时延 0..N_cp 内，而白噪声均匀铺满整个 256 点；IFFT 后把窗外清零再 FFT 回去即大幅去噪。",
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
                draw_deriv_step_card(1, "导频 LS 粗估计与噪声方差", "剥离导频后噪声完整保留，直接线性插值会放大噪声。",
                    R"(H_{\mathrm{raw}}(p) = y(p)r^*(p) = H(p) + n(p)r^*(p))", nb, "拖低左侧 SNR 看 σ_n² 迅速变大。");
            }
            if (st >= 2) {
                snprintf(a00, 28, "%.4f", 1.0f + sig2); snprintf(a01, 28, "%.4f", g_sb_ce_rho);
                snprintf(a10, 28, "%.4f", g_sb_ce_rho); snprintf(a11, 28, "%.4f", 1.0f + sig2);
                snprintf(b00, 28, "%.4f", inv_d); snprintf(b01, 28, "%+.4f", inv_o);
                snprintf(b10, 28, "%+.4f", inv_o); snprintf(b11, 28, "%.4f", inv_d);
                snprintf(nb, sizeof(nb), R"(\det(\mathbf{R}_{pp} + \sigma_n^2\mathbf{I}) = (%.4f)^2 - (%.2f)^2 = %.4f)", 1.0f + sig2, g_sb_ce_rho, d_mat);
                draw_deriv_step_card(2, "完整展开 2×2 相关加噪矩阵与它的逆矩阵",
                    "下面直接展示 Wiener 方程里 (R_pp + σ²I) 及其逆矩阵的每一个元素，拖动 SNR 与 ρ_f 实时重算！",
                    R"(\mathbf{M} = \mathbf{R}_{pp} + \sigma_n^2 \mathbf{I} \;\Rightarrow\; \mathbf{M}^{-1} = \frac{1}{\det(\mathbf{M})}\begin{bmatrix}1+\sigma_n^2 & -\rho_f \\ -\rho_f & 1+\sigma_n^2\end{bmatrix})", nb,
                    "注意逆矩阵对角为正、非对角为负，负责消除两导频间的冗余相关。");
                draw_mat2_pair(R"(\mathbf{R}_{pp}+\sigma_n^2\mathbf{I}=)", a00, a01, a10, a11,
                               R"((\mathbf{R}_{pp}+\sigma_n^2\mathbf{I})^{-1}=)", b00, b01, b10, b11);
            }
            if (st >= 3) {
                snprintf(nb, sizeof(nb), R"(w_0 = w_1 = (%.4f %+.4f) \cdot %.3f = %.4f \quad (\text{等价 } \frac{%.3f}{1+%.2f+%.4f}))", inv_d, inv_o, rm, w_opt, rm, g_sb_ce_rho, sig2);
                draw_deriv_step_card(3, "乘以互相关向量 r_kp 得到最优 Wiener 权重",
                    "将上一步的逆矩阵乘以目标子载波与两导频的互相关向量 [r_m, r_m]^T，即得最优权重！",
                    R"(\mathbf{w}_f = (\mathbf{R}_{pp}+\sigma_n^2\mathbf{I})^{-1}\mathbf{r}_{kp} = \left[\frac{r_m}{1+\rho_f+\sigma_n^2},\; \frac{r_m}{1+\rho_f+\sigma_n^2}\right]^T)", nb,
                    "低 SNR 时权重自动收缩抑噪，高 SNR 时自动贴近真实插值曲线。");
            }
            if (st >= 4) {
                snprintf(nb, sizeof(nb), R"(w_{t0}(6)=%.3f, \; w_{t1}(6)=%.3f \Rightarrow \text{全链路 12-tap NMSE} = %.2f\,\mathrm{dB})", g_nr.ce_wt_d0[6], g_nr.ce_wt_d1[6], g_nr.ce_mse_db);
                draw_deriv_step_card(4, "时域 14 符号 Jakes-Wiener 内插", "由 l=2 和 l=11 两列导频按多普勒相关性内插出全部 14 个符号。",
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
                    "将含噪导频 H_raw 减去平滑信道 H_est 剥离信号，对外积平均并经 [1,2,2,1]/6 频域平滑与 MMSE 偏差补偿得完整 R_nn。",
                    R"(\mathbf{R}_{nn} = \frac{c_{\mathrm{comp}}}{N_{\mathrm{pil}}}\sum_p (\mathbf{H}_{\mathrm{raw}}-\mathbf{H}_{\mathrm{est}})(\mathbf{H}_{\mathrm{raw}}-\mathbf{H}_{\mathrm{est}})^H)", nb,
                    "拖动左侧 INR 观察下方 R_nn 非对角项急剧增大！");
                vdiag_ne_residual();
                draw_math_mat2(R"(\mathbf{R}_{nn} =)", a00, a01, a10, a11);
            }
            if (st >= 2) {
                snprintf(nb, sizeof(nb), R"(\rho_{\mathrm{off}} = \frac{%.4f}{\sqrt{%.4f\cdot %.4f}} = %.3f \quad (%s))", r01_abs, r00, r11, rho, rho > 0.25f ? "\\text{色噪}" : "\\text{白噪}");
                draw_deriv_step_card(2, "非对角相关度判据（识别受扰 RB）", "定向干扰在多天线间有确定到达相位差，使 ρ_off > 0.25。",
                    R"(\rho_{\mathrm{off}} = \frac{|R_{01}|}{\sqrt{R_{00}\cdot R_{11}}})", nb, "Fused NE 自动标记受扰 RB 并向邻域扩边。");
            }
            if (st >= 3) {
                snprintf(a00, 28, "%.4f", l00); snprintf(a01, 28, "0.0000"); fmt_mc(a10, 28, l10); snprintf(a11, 28, "%.4f", l11);
                snprintf(b00, 28, "%.3f", li00); snprintf(b01, 28, "0.000"); fmt_mc(b10, 28, li10); snprintf(b11, 28, "%.3f", li11);
                snprintf(nb, sizeof(nb), R"(L_{00}=%.3f, \; L_{11}=%.3f \;\Rightarrow\; L^{-1}_{00}=%.2f, \; L^{-1}_{11}=%.2f)", l00, l11, li00, li11);
                draw_deriv_step_card(3, "完整展开 Cholesky 下三角 L 与白化逆矩阵 L⁻¹",
                    "下三角矩阵求逆无需高斯消元，直接按解析式算出全部 4 个元素！",
                    R"(\mathbf{L} = \begin{bmatrix}\sqrt{R_{00}} & 0 \\ R_{10}/L_{00} & \sqrt{R_{11}-|L_{10}|^2}\end{bmatrix}, \quad \mathbf{L}^{-1} = \begin{bmatrix}1/L_{00} & 0 \\ -L_{10}/(L_{00}L_{11}) & 1/L_{11}\end{bmatrix})", nb,
                    "下方并排展示实测 L 与 L⁻¹ 完整元素。");
                draw_mat2_pair(R"(\mathbf{L}=)", a00, a01, a10, a11, R"(\mathbf{L}^{-1}=)", b00, b01, b10, b11);
            }
            if (st >= 4) {
                snprintf(a00, 28, "1.000"); snprintf(a01, 28, "0.000"); snprintf(a10, 28, "0.000"); snprintf(a11, 28, "1.000");
                snprintf(nb, sizeof(nb), R"(\mathbf{L}^{-1}\mathbf{R}_{nn}\mathbf{L}^{-H} = \mathbf{I} \;\Rightarrow\; \text{实测 SINR}=%.2f\,\mathrm{dB}, \; \mathrm{CRC}=\text{%s})", g_nr.post_sinr_db, g_nr.crc_ok ? "PASS" : "FAIL");
                draw_deriv_step_card(4, "空间白化验算与进入下一关 MIMO 检测",
                    "左乘 L⁻¹ 后色噪声彻底变成各向同性的单位阵 I，接下来即可送入第 7 关做 ZF / MMSE / QR / RML 多流检测！",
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
            float app_new = g_sb_q0 + m_c2v;
            if (st >= 1) {
                snprintf(nb, sizeof(nb), R"(\mathrm{LLR} = %+.2f \iff P(b=0 \mid r) = \frac{1}{1+e^{-(%+.2f)}} = %.1f%%)", llr_exact, llr_exact, p0_prob * 100.0f);
                draw_deriv_step_card(1, "软判决 LLR 定义", "正负判 0/1，绝对值表示确信度。",
                    R"(\mathrm{LLR}(b_k) = \ln\frac{P(b_k=0\mid r)}{P(b_k=1\mid r)})", nb, "拖动左图蓝点到边界处看 LLR→0。");
            }
            if (st >= 2) {
                snprintf(nb, sizeof(nb), R"(\mathrm{LLR} = \frac{%.3f - %.3f}{2\cdot %.2f^2} = %+.2f)", q8_d1_sq, q8_d0_sq, g_sb_sigma, llr_exact);
                draw_deriv_step_card(2, "Max-Log-MAP 最近邻平方距离差", "高斯概率密度取对数后化简为到最近 1 点与最近 0 点的距离差。",
                    R"(\mathrm{LLR}(b_k) \approx \frac{\min_{s\in S_1}|r-s|^2 - \min_{s\in S_0}|r-s|^2}{2\,\sigma_{\mathrm{axis}}^2})", nb, "对比左图绿线和红线的长短。");
            }
            if (st >= 3) {
                snprintf(nb, sizeof(nb), R"(\lambda = %+.3f \Rightarrow \mathrm{LLR}_{\mathrm{fold}} = %+.2f \Rightarrow \mathrm{Sat}_{S(8,3)} = %+.3f)", lam_fold, llr_fold, llr_q);
                draw_deriv_step_card(3, "Gray 映射折叠与 S(8,3) 硬件定点量化", "利用对称性反复取绝对值加门限，硬件零枚举。",
                    R"(\lambda_1 = \frac{2}{\sqrt{10}} - |r_I|, \quad \mathrm{LLR}_Q = \mathrm{Sat}_{S(8,3)}(\mathrm{LLR}))", nb, "调节 σ_axis 观察 LLR 信心随噪声按 1/σ² 缩放。");
            }
            if (st >= 4) {
                float m_spa = 2.0f * atanhf(clampf(tanhf(0.5f * g_sb_q1) * tanhf(0.5f * g_sb_q2), -0.9999f, 0.9999f));
                float m_msa = sgn_prod * min_abs;
                float m_nms = sgn_prod * (0.75f * min_abs);
                float m_sel = (g_sb_ldpc_alg == 0) ? m_spa : ((g_sb_ldpc_alg == 1) ? m_msa : ((g_sb_ldpc_alg == 2) ? m_nms : m_c2v));
                float app_sel = g_sb_q0 + m_sel;
                if (g_sb_ldpc_alg == 0) {
                    snprintf(nb, sizeof(nb), R"(m_{\mathrm{SPA}} = 2\,\mathrm{atanh}(	anh(%.1f)	anh(%.1f)) = %+.2f \Rightarrow \mathrm{APP}' = %+.2f)", 0.5f*g_sb_q1, 0.5f*g_sb_q2, m_spa, app_sel);
                    draw_deriv_step_card(4, "经典 LDPC · SPA 精确和积算法 (Belief Propagation)",
                        "严格按概率因子图推导出的最优校验更新公式，精度最高，但双曲正切 tanh/atanh 硬件开销极高。",
                        R"(m_{c	o v} = 2\,\mathrm{atanh}\left(\prod_{v'
e v} 	anh\left(rac{q_{v'}}{2}ight)ight))", nb,
                        "对比其余 3 种硬件近似: MSA=%+.2f, NMS=%+.2f, OMS=%+.2f（OMS 最逼近 SPA 且仅需减法器）！");
                } else if (g_sb_ldpc_alg == 1) {
                    snprintf(nb, sizeof(nb), R"(m_{\mathrm{MSA}} = (%+.0f)\cdot\min(|%.1f|,|%.1f|) = %+.2f \;\;(	ext{精确SPA}=%+.2f))", sgn_prod, g_sb_q1, g_sb_q2, m_msa, m_spa);
                    draw_deriv_step_card(4, "经典 LDPC · MSA 标准最小和算法",
                        "用最小幅值近似 tanh 乘积，彻底消除非线性运算，但会系统性高估外信息幅值（需用 NMS/OMS 修正）。",
                        R"(m_{c	o v} = \left(\prod_{v'
e v}\sgn(q_{v'})ight)\min_{v'
e v}|q_{v'}|)", nb, "看代入值: MSA 总是略大于精确 SPA。");
                } else if (g_sb_ldpc_alg == 2) {
                    snprintf(nb, sizeof(nb), R"(m_{\mathrm{NMS}} = (%+.0f)\cdot 0.75\cdot %.1f = %+.2f \;\;(	ext{精确SPA}=%+.2f))", sgn_prod, min_abs, m_nms, m_spa);
                    draw_deriv_step_card(4, "经典 LDPC · NMS 归一化最小和 (α=0.75)",
                        "对最小和结果乘以衰减因子 α=0.75（硬件移位 1/2 + 1/4），有效消除幅值高估，逼近 SPA 性能。",
                        R"(m_{c	o v} = lpha\left(\prod_{v'
e v}\sgn(q_{v'})ight)\min_{v'
e v}|q_{v'}|, \quad lpha=0.75)", nb, "NMS 与 OMS 是 5G NR 商用基带芯片的两大主力译码核。");
                } else {
                    snprintf(nb, sizeof(nb), R"(m_{\mathrm{OMS}} = (%+.0f)\cdot\max(0, %.1f-0.5) = %+.2f \;\;(	ext{精确SPA}=%+.2f) \Rightarrow \mathrm{APP}'=%+.2f)", sgn_prod, min_abs, m_c2v, m_spa, app_sel);
                    snprintf(tk, sizeof(tk), "噪翻比特 q0=%+.1f 经 OMS 投票更新为 %+.2f（%s）！对比 SPA=%+.2f。", g_sb_q0, app_sel, app_sel >= 0 ? "成功翻正!" : "仍为负", m_spa);
                    draw_deriv_step_card(4, "经典 LDPC · 分层 OMS 偏置最小和 (β=0.5)",
                        "从最小幅值中减去固定偏置 β=0.5，硬件只需比较器与减法器，即可达到几乎与 SPA 相同的 BLER！",
                        R"(m_{c	o v} = \left(\prod_{v'
e v}\sgn(q_{v'})ight)\max(0, \min_{v'
e v}|q_{v'}|-eta), \quad \mathrm{APP}' = q_0 + m_{c	o v})", nb, tk);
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
                    "每次重传发送新的校验位，并在同一码块软缓冲中把 LLR 直接相加，既提升能量又降低等效码率！",
                    R"(\mathrm{LLR}_{\mathrm{cb}}[n] \leftarrow \mathrm{LLR}_{\mathrm{cb}}[n] + \mathrm{LLR}_{\mathrm{rx}}[n] \quad (\mathrm{RV} \in \{0,2,3,1\}))", nb,
                    "边缘低 SNR 单次失败时，IR 重传能靠软合并把码块救活。");
                vdiag_harq_ring(g_nr.tx_used);
            }
            if (st >= 2) {
                snprintf(nb, sizeof(nb), R"(\mathrm{RNTI}=%d \Rightarrow Y_p = %d, \; \text{唯一 CCE}=%d/48 \;(\text{去重省 }%d\text{次}), \; \mathrm{CR}_{\mathrm{eq}}=%.1f)",
                         g_pdcch_rnti, g_pdcch_yp, g_pdcch_uniq, g_pdcch_saved, g_nr.pdcch_et_cr_eq);
                draw_deriv_step_card(2, "PDCCH 搜索空间哈希与 Candi-SNR 免除法早停",
                    "手机按 RNTI 哈希定位控制信道候选 CCE，并做 Non-ovlp 去重和移位早停，大幅降低盲检功耗。",
                    R"(Y_p = (39827\cdot Y_{p-1})\bmod 65537, \quad \mathrm{CR}_{\mathrm{eq}} = \frac{K}{2^{\log_2 \mathrm{AL}}} = K \gg \mathrm{al\_type})", nb,
                    "极差候选直接跳过 Polar 译码，节省基带能耗。");
            }
            if (st >= 3) {
                snprintf(a00, 28, "1"); snprintf(a01, 28, "0"); snprintf(a10, 28, "1"); snprintf(a11, 28, "1");
                snprintf(nb, sizeof(nb), R"(f = \sgn(%+.1f)\sgn(%+.1f)\min(|%.1f|,|%.1f|) = %+.2f, \quad g = %+.2f)",
                         g_sb_pol_l0, g_sb_pol_l1, g_sb_pol_l0, g_sb_pol_l1, f_val, g_val);
                draw_deriv_step_card(3, "Polar 极化码 2×2 蝶形核 G₂ 与 SC 译码 f/g 递推",
                    "通过 G₂ 矩阵把两个相同信道极化成“一个极差(f 放冻结比特)、一个极强(g 放信息比特)”！",
                    R"(\mathbf{G}_2 = \begin{bmatrix}1 & 0 \\ 1 & 1\end{bmatrix}, \quad f(L_0,L_1) \approx \sgn(L_0L_1)\min(|L_0|,|L_1|), \quad g = (1-2\hat{u}_0)L_0 + L_1)", nb,
                    "拖动左侧 L0、L1，看 f 变弱而 g 叠加变强（这就是“信道极化”本质）！");
                draw_math_mat2(R"(\mathbf{G}_2 =)", a00, a01, a10, a11);
            }
            if (st >= 4) {
                snprintf(nb, sizeof(nb), R"(\text{Polar } N=%d, \; \mathrm{CRC24C}=\text{%s}, \; \text{FA 不一致比特 } \mathrm{IBC}=%d)",
                         g_nr.pdcch_polar_N, g_nr.pdcch_crc_ok ? "PASS" : "FAIL", g_nr.pdcch_fa_ibc);
                if (g_sb_polar_alg == 1) {
                    float pm_pen = (f_val >= 0.0f) ? fabsf(f_val) : 0.0f;
                    snprintf(nb, sizeof(nb), R"(	ext{保留 } L=8	ext{ 条最优路径: 若硬判与 } f=%+.2f	ext{ 相反则惩罚 } \Delta\mathrm{PM} = |f| = %.2f)", f_val, fabsf(f_val));
                    draw_deriv_step_card(4, "经典算法 · CA-SCL (CRC 辅助列表译码) 与 FA Checker",
                        "SC 单路径一旦某位判错就会一路错到底；CA-SCL 同时保留 L=8 条路径并按路径度量 PM 剪枝，最后用 CRC24C 挑出唯一正确路径！",
                        R"(\mathrm{PM}_i^{(l)} = \mathrm{PM}_{i-1}^{(l)} + egin{cases} 0, & \hat{u}_i = \mathrm{sign}(L_i) \ |L_i|, & \hat{u}_i 
e \mathrm{sign}(L_i) \end{cases})", nb,
                        "5G NR 控制信道普遍采用 CA-SCL (L=8)，比 SC 获得约 1.5~2.5 dB 编码增益！");
                    (void)pm_pen;
                } else {
                    draw_deriv_step_card(4, "CRC24C 校验与重编码 FA Checker 虚警剔除",
                        "译码通过 CRC 后再重编码与原始接收 LLR 逐比特比对符号，若不一致比特数 IBC 过高则判为虚警！",
                        R"(\mathrm{IBC} = \sum_{n=0}^{N-1} \mathbb{I}\left(\mathrm{sign}(\mathrm{LLR}_n) 
e (1 - 2\hat{x}_n)ight))", nb,
                        "防止纯噪声盲检时因 CRC 偶然碰撞误解出虚假调度指令。");
                }
            }
        } else {
            float s1 = std::max(0.01f, g_nr.singular_s1), s2 = std::max(0.001f, g_nr.singular_s2);
            float kap = s1 / s2;
            if (st >= 1) {
                snprintf(a00, 28, "%.3f", s1); snprintf(a01, 28, "0.000"); snprintf(a10, 28, "0.000"); snprintf(a11, 28, "%.3f", s2);
                snprintf(nb, sizeof(nb), R"(\sigma_1 = %.3f, \; \sigma_2 = %.3f \;\Rightarrow\; \kappa(\mathbf{H}) = \frac{\sigma_1}{\sigma_2} = %.2f)", s1, s2, kap);
                draw_deriv_step_card(1, "MIMO 信道 SVD 奇异值分解与条件数 κ(H)",
                    "任何 2×2 MIMO 信道经 SVD 均可看作两条正交空间子管道，增益分别为 σ1 和 σ2！",
                    R"(\mathbf{H} = \mathbf{U}\boldsymbol{\Sigma}\mathbf{V}^H, \quad \boldsymbol{\Sigma} = \begin{bmatrix}\sigma_1 & 0 \\ 0 & \sigma_2\end{bmatrix}, \quad \kappa(\mathbf{H}) = \frac{\sigma_1}{\sigma_2})", nb,
                    "下方展示当前 3D 实测信道的奇异值对角矩阵 Σ。");
                draw_math_mat2(R"(\boldsymbol{\Sigma}_{\mathrm{SVD}} =)", a00, a01, a10, a11);
            }
            if (st >= 2) {
                snprintf(nb, sizeof(nb), R"(\kappa(\mathbf{H}) = %.2f \Rightarrow \text{建议秩 } \mathrm{RI} = %d \;(\text{当前 } \mathrm{CQI}=%d))", kap, g_nr.csi_ri, g_nr.csi_cqi);
                draw_deriv_step_card(2, "秩指示 RI 判决准则（何时发 2 流、何时降秩发 1 流？）",
                    "当第二特征管道 σ2 太弱（条件数过大）时，强行发 2 流会导致严重串扰，UE 反馈 RI=1 让基站集中功率发单流。",
                    R"(\mathrm{RI} = \begin{cases} 2, & \text{if } \kappa(\mathbf{H}) \text{ 小且双流总容量更高} \\ 1, & \text{otherwise} \end{cases})", nb,
                    "双极化天线就是为了让 σ2 保持强劲，从而在纯 LOS 下也能稳定 RI=2。");
            }
            if (st >= 3) {
                snprintf(a00, 28, "+0.707"); snprintf(a01, 28, "+0.707"); snprintf(a10, 28, "+0.707"); snprintf(a11, 28, "-0.707");
                snprintf(b00, 28, "+0.707"); snprintf(b01, 28, "+0.707"); snprintf(b10, 28, "+0.707j"); snprintf(b11, 28, "-0.707j");
                snprintf(nb, sizeof(nb), R"(\text{4码字容量}= [%.2f,\;%.2f,\;%.2f,\;%.2f]\,\mathrm{bps/Hz} \Rightarrow \mathrm{PMI}^* = %d)",
                         q10_caps[0], q10_caps[1], q10_caps[2], q10_caps[3], q10_best);
                draw_deriv_step_card(3, "3GPP TS 38.214 Type I 码本矩阵与波束遍历搜索",
                    "UE 遍历全部 4 个预编码码字矩阵，找出让等效信道容量最大的 PMI 编号反馈给基站（所有码字严格酉归一化 W^H W = I）！",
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
                    "下一时隙基站用反馈的 W_PMI 对齐波束（H_eff = H·W），并按 CQI 选择最高可靠 MCS，形成完整闭环！",
                    R"(\mathbf{H}_{\mathrm{eff}} = \mathbf{H}\cdot\mathbf{W}_{\mathrm{PMI}}, \quad \mathrm{MCS}_{\mathrm{next}} = f(\mathrm{CQI}))", nb,
                    "勾选左侧「全链路开启 Type I PMI 闭环预编码」，观察后均衡 SINR 直接抬升！");
            }
        }
    }
    ImGui::EndChild();

    /* 4. 底部常驻条: 追踪一个比特的一生 (Follow One Bit) */
    {
        ImGui::BeginChild("##FollowOneBit", ImVec2(-1, bit_bar_h), true, ImGuiWindowFlags_NoScrollbar);
        const NrScProbe &sp = g_nr.sc_probe;
        ImGui::TextColored(ImVec4(0.30f, 0.94f, 0.72f, 1.0f), "【追踪一个比特的一生 · 子载波 k=%d (RB %d) 第 0 号比特实测流转】", sp.sc, sp.rb);
        ImGui::SameLine();
        if (ImGui::SmallButton("进入 ④ 单子载波完整矩阵审计 →")) g_active_workspace = 3;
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
