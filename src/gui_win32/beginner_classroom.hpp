/* beginner_classroom.hpp — 零基础交互式教学模式
 * 核心理念: 从头推导 + 每步通俗讲解 + 每条公式附真实可调节数值代入 + 物理直觉微沙盒 + 追踪一个比特的一生
 */
#ifndef EM3D_BEGINNER_CLASSROOM_HPP
#define EM3D_BEGINNER_CLASSROOM_HPP

#include <math.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <algorithm>

static bool  g_beginner_mode   = false; /* false = 专家工作台, true = 零基础教学模式 */
static int   g_quest_idx       = 0;     /* 0..4 对应第1~5关 */
static int   g_deriv_step[5]   = { 1, 1, 1, 1, 1 }; /* 默认从第1步开始，支持逐级展开或一键全展开 */
static int   g_deriv_max[5]    = { 5, 4, 4, 4, 4 };

/* 各关卡交互可调数值参数 (直接联动公式代入计算与左侧微沙盒) */
/* Q1: 多径传播与相干带宽 */
static float g_sb_d_m          = 40.0f;  /* 收发距离 d (m) */
static float g_sb_delta_d      = 12.0f;  /* 两径路程差 Δd (m) */
static float g_sb_a1           = 0.65f;  /* 直射径幅度 a1 */
static float g_sb_a2           = 0.45f;  /* 反射径幅度 a2 */
static float g_sb_fk_mhz       = 4.0f;   /* 观察频点 f_k (MHz) */

/* Q3: Wiener / LMMSE 信道估计可调参数 */
static float g_sb_ce_rho       = 0.90f;  /* 相邻导频频域相关系数 ρ_f */
static float g_sb_ce_snr       = 10.0f;  /* 导频局部信噪比 (dB) */

/* Q4: Cholesky 白化动画进度 */
static float g_sb_morph_t      = 1.0f;   /* 0=未白化色噪椭圆, 1=已白化单位圆 */
static bool  g_sb_morph_play   = false;

/* Q5: 星座图折叠 LLR 与 LDPC 校验节点手算微调参数 */
static float g_sb_pt_x         = 0.45f;  /* 星座接收点 Re */
static float g_sb_pt_y         = 0.35f;  /* 星座接收点 Im */
static float g_sb_sigma        = 0.25f;  /* 轴向噪声标准差 σ_axis */
static int   g_sb_bit_sel      = 1;      /* 0=符号位 b0, 1=折叠位 b1 */
static float g_sb_q0           = -0.8f;  /* 被噪翻错的目标比特先验 LLR */
static float g_sb_q1           = +3.6f;  /* 同校验方程相邻比特 1 的 LLR */
static float g_sb_q2           = +2.8f;  /* 同校验方程相邻比特 2 的 LLR */

/* 渲染一步完整推导卡片: 标题 + 为什么这样推 + LaTeX符号公式 + 绿色实时数值代入LaTeX盒 + 观察结论 */
static void draw_deriv_step_card(int step_no, const char *title, const char *why_explain,
                                 const char *sym_tex, const char *num_tex, const char *takeaway) {
    ImGui::PushID(step_no);
    ImU32 accent = IM_COL32(56, 189, 248, 255);
    ImGui::TextColored(ImVec4(0.32f, 0.88f, 1.0f, 1.0f), "第 %d 步 · %s", step_no, title);
    ImGui::PushStyleColor(ImGuiCol_Text, g_dark_theme ? ImVec4(0.84f, 0.89f, 0.96f, 1.0f) : ImVec4(0.15f, 0.22f, 0.34f, 1.0f));
    ImGui::TextWrapped("%s", why_explain);
    ImGui::PopStyleColor();

    /* 1. 符号推导公式盒 */
    char eq_id[16];
    snprintf(eq_id, sizeof(eq_id), "(S%d)", step_no);
    draw_latex_eq_box(eq_id, sym_tex, "");

    /* 2. 真实可调数值代入计算盒 (绿色高亮边框 + 真正 2D LaTeX 排版) */
    if (num_tex && num_tex[0]) {
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float box_w = std::max(S(240.0f), ImGui::GetContentRegionAvail().x);
        float fsz = S(17.5f);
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
    (void)accent;
}

/* 第 1 关沙盒: 两径复矢量旋转叠加 + 宽带频率选择性衰落 */
static void draw_sandbox_q1(float w, float h) {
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

    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(8)), IM_COL32(80, 225, 250, 255), "① 复矢量叠加 (绿=a1直射, 黄=a2反射, 粉=合成H)");
    dl->AddCircle(ImVec2(cx, cy), rad * 0.98f, IM_COL32(60, 85, 118, 90), 40, 1.0f);
    dl->AddLine(ImVec2(cx - rad, cy), ImVec2(cx + rad, cy), IM_COL32(60, 85, 118, 90));
    dl->AddLine(ImVec2(cx, cy - rad), ImVec2(cx, cy + rad), IM_COL32(60, 85, 118, 90));

    dl->AddLine(ImVec2(cx, cy), v1, IM_COL32(52, 211, 153, 255), 2.6f);
    dl->AddCircleFilled(v1, S(4.0f), IM_COL32(52, 211, 153, 255));
    dl->AddLine(v1, v2, IM_COL32(251, 191, 36, 255), 2.6f);
    dl->AddCircleFilled(v2, S(4.0f), IM_COL32(251, 191, 36, 255));
    dl->AddLine(ImVec2(cx, cy), v2, IM_COL32(244, 114, 182, 255), 3.0f);
    dl->AddCircleFilled(v2, S(5.0f), IM_COL32(244, 114, 182, 255));

    float h_mag = hypotf(g_sb_a1 + g_sb_a2 * cosf(phi), g_sb_a2 * sinf(phi));
    char mtxt[96];
    snprintf(mtxt, sizeof(mtxt), "|H(f_k)| = %.3f (%s)", h_mag, h_mag < fabsf(g_sb_a1 - g_sb_a2) + 0.18f ? "反相抵消深衰落!" : "同相增强");
    dl->AddText(ImVec2(p0.x + S(12), p0.y + h - S(24)), h_mag < fabsf(g_sb_a1 - g_sb_a2) + 0.18f ? IM_COL32(248, 113, 113, 255) : IM_COL32(74, 222, 128, 255), mtxt);

    /* 右半区: 宽带频响 |H(f)| 曲线 (0..24 MHz) */
    float gx0 = split_x + S(16.0f), gx1 = p0.x + w - S(18.0f);
    float gy0 = p0.y + S(36.0f), gy1 = p0.y + h - S(34.0f);
    dl->AddText(ImVec2(gx0, p0.y + S(8)), IM_COL32(80, 225, 250, 255), "② 频域选择性衰落 |H(f)| (路程差 Δd 越大, 凹坑越密)");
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
    snprintf(binfo, sizeof(binfo), "两径: Δτ=%.1fns → τ_rms=%.1fns → Bc=%.2fMHz | 3D实测: %d径 (%s, %.1fdBm)",
             tau_ns, tau_rms, bc_mhz, g_has_probe ? g_probe.n : 0, (g_has_probe && g_cst.has_los) ? "LOS" : "NLOS",
             (g_has_probe && isfinite(g_probe.total_dbm)) ? g_probe.total_dbm : -140.0);
    dl->AddText(ImVec2(gx0, gy1 + S(8)), IM_COL32(205, 228, 250, 235), binfo);
    ImGui::Dummy(ImVec2(w, h + S(4.0f)));
}

/* 第 2 关沙盒: STO (频域斜坡) vs CFO (跨符号旋转) 并排几何对比 */
static void draw_sandbox_q2(float w, float h) {
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImU32 bg = g_dark_theme ? IM_COL32(9, 15, 27, 245) : IM_COL32(248, 251, 255, 255);
    ImU32 bd = g_dark_theme ? IM_COL32(42, 70, 110, 210) : IM_COL32(190, 206, 226, 255);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), bg, S(8.0f));
    dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), bd, S(8.0f));

    float mid_x = p0.x + w * 0.50f;
    dl->AddLine(ImVec2(mid_x, p0.y + S(10)), ImVec2(mid_x, p0.y + h - S(10)), IM_COL32(50, 75, 110, 140));

    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(8)), IM_COL32(251, 191, 36, 255), "① 时偏 STO → 跨子载波线性相位斜坡");
    float res_sto = g_nrcfg.sto_comp_en ? (float)g_nr.sto_res_samp : (float)g_nrcfg.sto_samples;
    float sc_y = p0.y + h * 0.45f;
    float r_arr = S(16.0f);
    for (int k = 0; k < 8; k++) {
        float ax = p0.x + S(32.0f) + k * ((mid_x - p0.x - S(64.0f)) / 7.0f);
        float ang = -0.32f * res_sto * (float)k;
        dl->AddCircle(ImVec2(ax, sc_y), r_arr, IM_COL32(60, 85, 120, 130), 20, 1.0f);
        dl->AddLine(ImVec2(ax, sc_y), ImVec2(ax + r_arr * 0.88f * cosf(ang), sc_y - r_arr * 0.88f * sinf(ang)),
                    fabsf(res_sto) < 0.35f ? IM_COL32(74, 222, 128, 255) : IM_COL32(251, 191, 36, 255), 2.4f);
        char kl[8]; snprintf(kl, sizeof(kl), "k%d", k * 12);
        dl->AddText(ImVec2(ax - S(8), sc_y + r_arr + S(4)), IM_COL32(150, 175, 205, 210), kl);
    }
    char stot[96];
    snprintf(stot, sizeof(stot), "注入 STO=%+.2f samp | 残余=%+.2f samp (%s)",
             g_nrcfg.sto_samples, res_sto, g_nrcfg.sto_comp_en ? "已去旋" : "未补偿!");
    dl->AddText(ImVec2(p0.x + S(12), p0.y + h - S(26)), fabsf(res_sto) < 0.35f ? IM_COL32(74, 222, 128, 255) : IM_COL32(248, 113, 113, 255), stot);

    dl->AddText(ImVec2(mid_x + S(12), p0.y + S(8)), IM_COL32(56, 189, 248, 255), "② 频偏 CFO → 跨符号旋转 (实测IQ星座)");
    float ccx = mid_x + (p0.x + w - mid_x) * 0.50f;
    float ccy = p0.y + h * 0.50f;
    float crad = std::min((p0.x + w - mid_x) * 0.34f, h * 0.34f);
    dl->AddRect(ImVec2(ccx - crad, ccy - crad), ImVec2(ccx + crad, ccy + crad), IM_COL32(55, 80, 115, 160), S(4.0f));
    dl->AddLine(ImVec2(ccx - crad, ccy), ImVec2(ccx + crad, ccy), IM_COL32(55, 80, 115, 110));
    dl->AddLine(ImVec2(ccx, ccy - crad), ImVec2(ccx, ccy + crad), IM_COL32(55, 80, 115, 110));
    int n_pts = std::min(160, g_nr.n_const);
    for (int i = 0; i < n_pts; i++) {
        float px = ccx + clampf(g_nr.const_i[i] / 1.55f, -0.96f, 0.96f) * crad;
        float py = ccy - clampf(g_nr.const_q[i] / 1.55f, -0.96f, 0.96f) * crad;
        dl->AddCircleFilled(ImVec2(px, py), S(2.6f), g_nr.crc_ok ? IM_COL32(56, 220, 248, 215) : IM_COL32(251, 146, 60, 220));
    }
    char cfot[96];
    snprintf(cfot, sizeof(cfot), "CFO=%.0fHz | 细估=%+.1fHz | 残余=%+.1fHz | EVM=%.1f%%",
             g_nrcfg.cfo_hz, g_nr.cfo_fine_hz, g_nr.cfo_res_hz, g_nr.evm_pct);
    dl->AddText(ImVec2(mid_x + S(12), p0.y + h - S(26)), fabs(g_nr.cfo_res_hz) < 25.0 ? IM_COL32(74, 222, 128, 255) : IM_COL32(248, 113, 113, 255), cfot);
    ImGui::Dummy(ImVec2(w, h + S(4.0f)));
}

/* 第 3 关沙盒: 稀疏导频 -> CE 重建曲线对比 */
static void draw_sandbox_q3(float w, float h) {
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImU32 bg = g_dark_theme ? IM_COL32(9, 15, 27, 245) : IM_COL32(248, 251, 255, 255);
    ImU32 bd = g_dark_theme ? IM_COL32(42, 70, 110, 210) : IM_COL32(190, 206, 226, 255);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), bg, S(8.0f));
    dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), bd, S(8.0f));

    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(8)), IM_COL32(52, 211, 153, 255), "稀疏导频重建全网信道: 灰虚线=真实 |H(f)|  ·  黄点=导频  ·  青线=当前算法重建");
    float gx0 = p0.x + S(24.0f), gx1 = p0.x + w - S(20.0f);
    float gy0 = p0.y + S(36.0f), gy1 = p0.y + h - S(34.0f);
    dl->AddRect(ImVec2(gx0, gy0), ImVec2(gx1, gy1), IM_COL32(55, 80, 115, 160), S(4.0f));

    int n = std::min(96, std::max(12, g_nr.n_sc_vis));
    float mx = 0.05f;
    for (int i = 0; i < n; i++) {
        mx = std::max(mx, g_nr.h_true_mag[i]);
        mx = std::max(mx, g_nr.h_est_mag[i]);
    }
    mx *= 1.15f;
    ImVec2 pt_true[96], pt_est[96];
    for (int i = 0; i < n; i++) {
        float x = gx0 + (gx1 - gx0) * (float)i / (float)(n - 1);
        pt_true[i] = ImVec2(x, gy1 - (g_nr.h_true_mag[i] / mx) * (gy1 - gy0));
        pt_est[i]  = ImVec2(x, gy1 - (g_nr.h_est_mag[i]  / mx) * (gy1 - gy0));
    }
    for (int i = 0; i + 1 < n; i += 2) dl->AddLine(pt_true[i], pt_true[i + 1], IM_COL32(165, 180, 200, 160), 1.6f);
    dl->AddPolyline(pt_est, n, IM_COL32(34, 211, 238, 255), 0, 2.4f);
    for (int i = 0; i < n; i += 2) dl->AddCircleFilled(pt_est[i], S(3.2f), IM_COL32(251, 191, 36, 230));

    const char *ce_nm[4] = { "Ideal", "LS-Linear (不过滤噪声)", "DFT-RAWCE (窗去噪)", "2D LMMSE/Wiener (最优)" };
    char info[128];
    snprintf(info, sizeof(info), "当前 CE 模式: %s | 实测 NMSE = %.2f dB | 时延扩展 τ_rms = %.1f ns",
             ce_nm[g_nrcfg.ce_mode & 3], g_nr.ce_mse_db, g_nr.ce_tau_rms_est_ns);
    dl->AddText(ImVec2(gx0, gy1 + S(8)), g_nr.ce_mse_db < -12.0 ? IM_COL32(74, 222, 128, 255) : IM_COL32(251, 191, 36, 255), info);
    ImGui::Dummy(ImVec2(w, h + S(4.0f)));
}

/* 第 4 关沙盒: Cholesky L^-1 动态白化几何变换 */
static void draw_sandbox_q4(float w, float h) {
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

    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(8)), IM_COL32(248, 113, 113, 255), "Cholesky 白化几何直觉: 拖动/播放白化因子, 把倾斜色噪椭圆掰回单位圆 I");

    float cx = p0.x + w * 0.30f;
    float cy = p0.y + h * 0.54f;
    float r00 = std::max(1e-5f, g_nr.ne_rn00), r11 = std::max(1e-5f, g_nr.ne_rn11);
    float off = hypotf(g_nr.ne_rn01_re, g_nr.ne_rn01_im);
    float tr = r00 + r11;
    float det = std::max(1e-9f, r00 * r11 - off * off);
    float disc = sqrtf(std::max(0.0f, tr * tr - 4.0f * det));
    float l1 = sqrtf(std::max(1e-6f, 0.5f * (tr + disc)));
    float l2 = sqrtf(std::max(1e-6f, 0.5f * (tr - disc)));
    float rad = std::min(w * 0.19f, h * 0.32f);
    float a_raw = rad * 1.15f;
    float b_raw = std::max(S(10.0f), rad * 1.15f * (l2 / std::max(1e-4f, l1)));
    float th_raw = 0.5f * atan2f(2.0f * g_nr.ne_rn01_re, r00 - r11);

    float t = g_sb_morph_t;
    float a = a_raw * (1.0f - t) + rad * 0.78f * t;
    float b = b_raw * (1.0f - t) + rad * 0.78f * t;
    float th = th_raw * (1.0f - t);

    dl->AddCircle(ImVec2(cx, cy), rad * 0.78f, IM_COL32(74, 222, 128, 85), 40, 1.2f);
    ImVec2 pts[49];
    for (int i = 0; i <= 48; i++) {
        float ang = (float)i * 6.2831853f / 48.0f;
        float ex = a * cosf(ang), ey = b * sinf(ang);
        pts[i] = ImVec2(cx + ex * cosf(th) - ey * sinf(th), cy - (ex * sinf(th) + ey * cosf(th)));
    }
    ImU32 ecol = (t > 0.85f) ? IM_COL32(74, 222, 128, 255) : IM_COL32(251, 146, 60, 255);
    dl->AddPolyline(pts, 49, ecol, 0, 2.8f);
    latex_math::draw_tex_at(dl, cx - S(58.0f), p0.y + h - S(20.0f), S(14.0f), ecol,
                            (t > 0.85f) ? R"(\mathbf{L}^{-1}\mathbf{R}_{nn}\mathbf{L}^{-H} = \mathbf{I})" : R"(\text{色噪椭圆 } \mathbf{R}_{nn})", true);

    float rx = p0.x + w * 0.54f;
    char s1[96], s2[96], s3[96];
    snprintf(s1, sizeof(s1), "空间相关系数 ρ_off = %.3f (%s)", g_nr.ne_rho_off, g_nr.ne_rho_off > 0.25f ? "强色噪!" : "近似白噪");
    snprintf(s2, sizeof(s2), "Fused NE 检出受扰 RB = %d 个 | INR = %.1f dB", g_nr.ne_diag.n_interf_rb, g_nrcfg.interf_inr_db);
    snprintf(s3, sizeof(s3), "均衡模式: %s | SINR = %.2f dB | CRC = %s",
             g_nrcfg.mrc_en ? "MRC (未白化)" : "Cholesky+IRC", g_nr.post_sinr_db, g_nr.crc_ok ? "PASS" : "FAIL");
    dl->AddText(ImVec2(rx, p0.y + S(54)), g_nr.ne_rho_off > 0.25f ? IM_COL32(251, 191, 36, 255) : IM_COL32(140, 220, 255, 255), s1);
    dl->AddText(ImVec2(rx, p0.y + S(84)), IM_COL32(205, 228, 250, 240), s2);
    dl->AddText(ImVec2(rx, p0.y + S(114)), g_nr.crc_ok ? IM_COL32(74, 222, 128, 255) : IM_COL32(248, 113, 113, 255), s3);
    ImGui::Dummy(ImVec2(w, h + S(4.0f)));
}

/* 第 5 关沙盒: 鼠标拖曳星座点计算 16QAM 折叠 LLR + 最近距离线 */
static void draw_sandbox_q5(float w, float h, float *out_d0_sq, float *out_d1_sq) {
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImU32 bg = g_dark_theme ? IM_COL32(9, 15, 27, 245) : IM_COL32(248, 251, 255, 255);
    ImU32 bd = g_dark_theme ? IM_COL32(42, 70, 110, 210) : IM_COL32(190, 206, 226, 255);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), bg, S(8.0f));
    dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), bd, S(8.0f));

    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(8)), IM_COL32(45, 212, 191, 255), "左图点击/拖动蓝色接收点 r (绿点=比特0, 红点=比特1), 右图实时看折叠 LLR");

    float split_x = p0.x + w * 0.48f;
    float cx = p0.x + (split_x - p0.x) * 0.50f;
    float cy = p0.y + h * 0.53f;
    float rad = std::min((split_x - p0.x) * 0.36f, h * 0.34f);

    ImVec2 mpos = ImGui::GetMousePos();
    if (ImGui::IsMouseDown(0) && ImGui::IsWindowHovered() &&
        mpos.x >= cx - rad && mpos.x <= cx + rad && mpos.y >= cy - rad && mpos.y <= cy + rad) {
        g_sb_pt_x = clampf((mpos.x - cx) / rad * 1.35f, -1.30f, 1.30f);
        g_sb_pt_y = clampf(-(mpos.y - cy) / rad * 1.35f, -1.30f, 1.30f);
    }

    dl->AddRect(ImVec2(cx - rad, cy - rad), ImVec2(cx + rad, cy + rad), IM_COL32(55, 80, 115, 160), S(4.0f));
    dl->AddLine(ImVec2(cx - rad, cy), ImVec2(cx + rad, cy), IM_COL32(55, 80, 115, 110));
    dl->AddLine(ImVec2(cx, cy - rad), ImVec2(cx, cy + rad), IM_COL32(55, 80, 115, 110));

    static const float pam4[4] = { -0.9487f, -0.3162f, +0.3162f, +0.9487f };
    static const int b0_tbl[4] = { 1, 1, 0, 0 };
    static const int b1_tbl[4] = { 1, 0, 0, 1 };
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
    float gy0 = p0.y + S(40.0f), gy1 = p0.y + h - S(42.0f);
    dl->AddRect(ImVec2(gx0, gy0), ImVec2(gx1, gy1), IM_COL32(55, 80, 115, 160), S(4.0f));
    float mid_y = 0.5f * (gy0 + gy1);
    dl->AddLine(ImVec2(gx0, mid_y), ImVec2(gx1, mid_y), IM_COL32(90, 115, 150, 130));
    float inv_2v = 1.0f / std::max(0.01f, 2.0f * g_sb_sigma * g_sb_sigma);
    float scale_y = std::max(8.0f, 1.3f * inv_2v);
    ImVec2 fpts[64];
    for (int i = 0; i < 64; i++) {
        float x = -1.35f + 2.70f * (float)i / 63.0f;
        float lam = (g_sb_bit_sel == 0) ? x : (0.6324555f - fabsf(x));
        float llr = (4.0f * 0.3162278f / std::max(0.005f, g_sb_sigma * g_sb_sigma)) * lam;
        float ny = mid_y - clampf(llr / scale_y, -0.95f, 0.95f) * (gy1 - gy0) * 0.46f;
        fpts[i] = ImVec2(gx0 + (gx1 - gx0) * (float)i / 63.0f, ny);
    }
    dl->AddPolyline(fpts, 64, IM_COL32(45, 212, 191, 255), 0, 2.4f);
    float cur_llr = (best_d1 - best_d0) * inv_2v;
    float px_m = gx0 + (gx1 - gx0) * ((g_sb_pt_x + 1.35f) / 2.70f);
    float py_m = mid_y - clampf(cur_llr / scale_y, -0.95f, 0.95f) * (gy1 - gy0) * 0.46f;
    dl->AddCircleFilled(ImVec2(px_m, py_m), S(5.5f), IM_COL32(251, 191, 36, 255));

    char linfo[128];
    snprintf(linfo, sizeof(linfo), "r_I=%+.2f, σ=%.2f → LLR=%+.2f (%s) | 实测LDPC: HARQ=%d次 %s",
             g_sb_pt_x, g_sb_sigma, cur_llr, cur_llr >= 0 ? "判0" : "判1", g_nr.tx_used, g_nr.crc_ok ? "CRC PASS" : "CRC FAIL");
    dl->AddText(ImVec2(gx0, gy1 + S(8)), cur_llr >= 0 ? IM_COL32(52, 211, 153, 255) : IM_COL32(248, 113, 113, 255), linfo);
    ImGui::Dummy(ImVec2(w, h + S(4.0f)));
}

/* 主函数: 零基础教学模式双栏课堂 + 5大闯关 + 每步实时可调数值推导 + 追踪一个比特的一生 */
static void draw_beginner_classroom_view() {
    float avail_h = ImGui::GetContentRegionAvail().y;
    float avail_w = ImGui::GetContentRegionAvail().x;

    bool pass[5] = {
        g_has_probe && g_probe.n >= 2 && g_nr_ok && g_nr.crc_ok,
        g_nr_ok && g_nrcfg.cfo_comp_en && g_nrcfg.sto_comp_en && fabs(g_nr.cfo_res_hz) < 25.0 && fabs(g_nr.sto_res_samp) < 0.3 && g_nr.crc_ok,
        g_nr_ok && g_nrcfg.ce_mode == NR_CE_LMMSE && g_nr.ce_mse_db < -12.0 && g_nr.crc_ok,
        g_nr_ok && !g_nrcfg.mrc_en && g_nr.ne_diag.n_interf_rb > 0 && g_nr.crc_ok,
        g_nr_ok && g_nr.crc_ok
    };

    /* 1. 顶部 5 大闯关任务栏 */
    {
        ImGui::BeginChild("##QuestBar", ImVec2(-1, S(46.0f)), true, ImGuiWindowFlags_NoScrollbar);
        const char *qnames[5] = {
            "第1关·电磁波怎么拐弯",
            "第2关·拯救旋转的星座",
            "第3关·稀疏导频猜全网",
            "第4关·强干扰空间白化",
            "第5关·折叠LLR与纠错"
        };
        float bw = (avail_w - S(58.0f)) / 5.0f;
        for (int i = 0; i < 5; i++) {
            bool sel = (g_quest_idx == i);
            ImVec4 col = sel ? ImVec4(0.08f, 0.56f, 0.78f, 1.0f)
                             : (pass[i] ? ImVec4(0.06f, 0.45f, 0.32f, 1.0f) : ImVec4(0.16f, 0.22f, 0.34f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_Button, col);
            char lbl[64];
            snprintf(lbl, sizeof(lbl), "%s %s", pass[i] ? "[已通关]" : "[待挑战]", qnames[i]);
            if (ImGui::Button(lbl, ImVec2(bw, S(28.0f)))) g_quest_idx = i;
            ImGui::PopStyleColor();
            if (i < 4) ImGui::SameLine();
        }
        ImGui::EndChild();
    }

    float bit_bar_h = S(80.0f);
    float body_h = std::max(S(340.0f), avail_h - S(54.0f) - bit_bar_h);
    float left_w = avail_w * 0.48f;
    float q5_d0_sq = 0.0f, q5_d1_sq = 0.0f;

    /* 2. 左栏 (48%): 可调参数 + 故障/通关一键按钮 + 物理直觉互动画布 */
    ImGui::BeginChild("##BegLeftSandbox", ImVec2(left_w, body_h), true);
    {
        const char *why_txt[5] = {
            "问题动机: 城市里信号经多条路径到达手机，路程差造成特定频率互相抵消（频率选择性深衰落）。",
            "问题动机: 晶振频偏(CFO)让星座图转圈，定时偏差(STO)让频域相位呈线性斜坡，必须两级同步。",
            "问题动机: 导频稀疏且含噪，直接连线(LS)会放大噪声，必须利用相关性做 2D Wiener/LMMSE 滤波。",
            "问题动机: 邻区同频定向干扰产生跨天线强相关的色噪椭圆，需用 Cholesky 因子把椭圆掰回单位圆。",
            "问题动机: 硬判(0/1)丢掉置信度信息；软 LLR 配合 LDPC 校验节点投票，能把被噪声翻错的比特救回。"
        };
        ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.35f, 1.0f), "%s", why_txt[g_quest_idx]);

        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.28f, 0.16f, 1.0f));
        if (g_quest_idx == 0 && ImGui::Button("看故障: 关闭直射径(NLOS)")) { g_p_los = false; sync_prop_mask(); run_probe_at(g_rb); }
        else if (g_quest_idx == 1 && ImGui::Button("看故障: 注入CFO/STO且关同步")) { g_nrcfg.cfo_hz = 450.0; g_nrcfg.sto_samples = 3.5; g_nrcfg.cfo_comp_en = 0; g_nrcfg.sto_comp_en = 0; start_nr(); }
        else if (g_quest_idx == 2 && ImGui::Button("看故障: 退化为LS(SNR=8dB)")) { g_nrcfg.snr_from_rt3 = 0; g_nrcfg.snr_db = 8.0; g_sb_ce_snr = 8.0f; g_nrcfg.ce_mode = NR_CE_LS_LINEAR; start_nr(); }
        else if (g_quest_idx == 3 && ImGui::Button("看故障: 12dB色噪且关IRC")) { g_nrcfg.interf_inr_db = 12.0; g_nrcfg.interf_rb_start = 4; g_nrcfg.interf_rb_count = 4; g_nrcfg.mrc_en = 1; g_sb_morph_t = 0.0f; start_nr(); }
        else if (g_quest_idx == 4 && ImGui::Button("看故障: 3.5dB单次传输失败")) { g_nrcfg.snr_from_rt3 = 0; g_nrcfg.snr_db = 3.5; g_nrcfg.mcs = 6; g_nrcfg.max_retx = 1; start_nr(); }
        ImGui::PopStyleColor();
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.06f, 0.58f, 0.38f, 1.0f));
        if (g_quest_idx == 0 && ImGui::Button("一键通关: 恢复LOS+多径")) { g_p_los = true; g_p_ref1 = true; sync_prop_mask(); run_probe_at(g_rb); }
        else if (g_quest_idx == 1 && ImGui::Button("一键通关: 开启两级CP+DMRS同步")) { g_nrcfg.cfo_comp_en = 1; g_nrcfg.sto_comp_en = 1; start_nr(); }
        else if (g_quest_idx == 2 && ImGui::Button("一键通关: 开启2D LMMSE/Wiener")) { g_nrcfg.ce_mode = NR_CE_LMMSE; start_nr(); }
        else if (g_quest_idx == 3 && ImGui::Button("一键通关: 开启Fused NE+IRC白化")) { g_nrcfg.mrc_en = 0; g_sb_morph_t = 0.0f; g_sb_morph_play = true; start_nr(); }
        else if (g_quest_idx == 4 && ImGui::Button("一键通关: 开启HARQ-IR 4次救活")) { g_nrcfg.harq_mode = NR_HARQ_IR; g_nrcfg.max_retx = 4; start_nr(); }
        ImGui::PopStyleColor();

        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.65f, 1.0f), "【拖动调节公式数值参数 · 右侧每步算式实时同步重算】");

        if (g_quest_idx == 0) {
            ImGui::SliderFloat("距离 d (m)", &g_sb_d_m, 5.0f, 200.0f, "%.1f m");
            if (ImGui::SliderFloat("载频 f_c (GHz)", &g_cfg.freq_ghz, 0.7f, 28.0f, "%.2f GHz")) { run_probe_at(g_rb); }
            ImGui::SliderFloat("两径路程差 Δd (m)", &g_sb_delta_d, 1.0f, 35.0f, "%.1f m");
            ImGui::SliderFloat("观察频点 f_k (MHz)", &g_sb_fk_mhz, 0.0f, 24.0f, "%.2f MHz");
            ImGui::Columns(2, nullptr, false);
            ImGui::SliderFloat("直射幅度 a1", &g_sb_a1, 0.2f, 1.0f, "%.2f");
            ImGui::NextColumn();
            ImGui::SliderFloat("反射幅度 a2", &g_sb_a2, 0.05f, 0.9f, "%.2f");
            ImGui::Columns(1);
            draw_sandbox_q1(ImGui::GetContentRegionAvail().x, std::max(S(210.0f), ImGui::GetContentRegionAvail().y - S(6.0f)));
        } else if (g_quest_idx == 1) {
            float cfo = (float)g_nrcfg.cfo_hz, sto = (float)g_nrcfg.sto_samples;
            bool ch = false;
            ch |= ImGui::SliderFloat("注入频偏 Δf (Hz)", &cfo, -600.0f, 600.0f, "%+.0f Hz");
            ch |= ImGui::SliderFloat("注入时偏 Δτ (samp)", &sto, -6.0f, 6.0f, "%+.2f samp");
            bool ce = g_nrcfg.cfo_comp_en != 0, se = g_nrcfg.sto_comp_en != 0;
            if (ImGui::Checkbox("开启 CFO 补偿", &ce)) { g_nrcfg.cfo_comp_en = ce ? 1 : 0; ch = true; }
            ImGui::SameLine();
            if (ImGui::Checkbox("开启 STO 补偿", &se)) { g_nrcfg.sto_comp_en = se ? 1 : 0; ch = true; }
            if (ch) { g_nrcfg.cfo_hz = cfo; g_nrcfg.sto_samples = sto; start_nr(); }
            draw_sandbox_q2(ImGui::GetContentRegionAvail().x, std::max(S(220.0f), ImGui::GetContentRegionAvail().y - S(6.0f)));
        } else if (g_quest_idx == 2) {
            if (ImGui::SliderFloat("导频 SNR (dB)", &g_sb_ce_snr, 0.0f, 26.0f, "%.1f dB")) {
                g_nrcfg.snr_from_rt3 = 0; g_nrcfg.snr_db = g_sb_ce_snr; start_nr();
            }
            ImGui::SliderFloat("导频频域相关系数 ρ_f", &g_sb_ce_rho, 0.50f, 0.99f, "%.2f");
            int cm = g_nrcfg.ce_mode;
            if (ImGui::RadioButton("LS-Linear", &cm, NR_CE_LS_LINEAR) |
                (ImGui::SameLine(), ImGui::RadioButton("DFT-RAWCE", &cm, NR_CE_DFT)) |
                (ImGui::SameLine(), ImGui::RadioButton("2D LMMSE/Wiener", &cm, NR_CE_LMMSE))) {
                g_nrcfg.ce_mode = cm; start_nr();
            }
            draw_sandbox_q3(ImGui::GetContentRegionAvail().x, std::max(S(230.0f), ImGui::GetContentRegionAvail().y - S(6.0f)));
        } else if (g_quest_idx == 3) {
            float inr = (float)g_nrcfg.interf_inr_db;
            if (ImGui::SliderFloat("同频干扰强度 INR (dB)", &inr, -10.0f, 20.0f, "%.1f dB")) {
                g_nrcfg.interf_inr_db = inr; g_nrcfg.interf_rb_start = 4; g_nrcfg.interf_rb_count = 4; start_nr();
            }
            bool irc = (g_nrcfg.mrc_en == 0);
            if (ImGui::Checkbox("开启 Cholesky+IRC 空间白化", &irc)) { g_nrcfg.mrc_en = irc ? 0 : 1; start_nr(); }
            ImGui::SameLine();
            if (ImGui::SmallButton("▶ 播放白化动画")) { g_sb_morph_t = 0.0f; g_sb_morph_play = true; }
            ImGui::SliderFloat("白化变换进度 L^{-1}", &g_sb_morph_t, 0.0f, 1.0f, "%.2f");
            draw_sandbox_q4(ImGui::GetContentRegionAvail().x, std::max(S(230.0f), ImGui::GetContentRegionAvail().y - S(6.0f)));
        } else {
            ImGui::SliderFloat("接收点 Re(r)", &g_sb_pt_x, -1.30f, 1.30f, "%+.2f");
            ImGui::SliderFloat("噪声标准差 σ_axis", &g_sb_sigma, 0.08f, 0.60f, "%.2f");
            ImGui::RadioButton("b0 (符号位)", &g_sb_bit_sel, 0); ImGui::SameLine();
            ImGui::RadioButton("b1 (折叠位)", &g_sb_bit_sel, 1);
            ImGui::Columns(3, nullptr, false);
            ImGui::SliderFloat("q0(误)", &g_sb_q0, -4.0f, 4.0f, "%+.1f"); ImGui::NextColumn();
            ImGui::SliderFloat("q1(邻)", &g_sb_q1, -8.0f, 8.0f, "%+.1f"); ImGui::NextColumn();
            ImGui::SliderFloat("q2(邻)", &g_sb_q2, -8.0f, 8.0f, "%+.1f");
            ImGui::Columns(1);
            draw_sandbox_q5(ImGui::GetContentRegionAvail().x, std::max(S(215.0f), ImGui::GetContentRegionAvail().y - S(6.0f)), &q5_d0_sq, &q5_d1_sq);
        }
    }
    ImGui::EndChild();

    ImGui::SameLine();

    /* 3. 右栏 (52%): 从头开始的交互式推导 + 每步讲解 + 实时可调数值代入 */
    ImGui::BeginChild("##BegRightDeriv", ImVec2(-1, body_h), true);
    {
        int &st = g_deriv_step[g_quest_idx];
        int smax = g_deriv_max[g_quest_idx];
        ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f), "【从头推导 · 每步讲解与真实数值代入】第 %d / %d 步", st, smax);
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

        char nb[256], tk[192];

        if (g_quest_idx == 0) {
            float fc = std::max(0.1f, g_cfg.freq_ghz);
            float lam = 0.299792458f / fc;
            float fspl = 20.0f * log10f(4.0f * 3.14159265f * g_sb_d_m / lam);
            float tau_ns = g_sb_delta_d / 0.299792458f;
            float phase_deg = -360.0f * g_sb_fk_mhz * 1e-3f * tau_ns;
            float phi = phase_deg * 3.14159265f / 180.0f;
            float h_mag = hypotf(g_sb_a1 + g_sb_a2 * cosf(phi), g_sb_a2 * sinf(phi));
            float p1 = g_sb_a1 * g_sb_a1, p2 = g_sb_a2 * g_sb_a2;
            float tau_rms = (p1 + p2 > 1e-6f) ? (sqrtf(p1 * p2) / (p1 + p2) * tau_ns) : 0.0f;
            float bc_mhz = (tau_rms > 0.2f) ? (1000.0f / (5.0f * tau_rms)) : 99.9f;

            if (st >= 1) {
                snprintf(nb, sizeof(nb), R"(\lambda = \frac{3.00 \times 10^8}{%.2f \times 10^9} = %.4f\,\mathrm{m} = %.2f\,\mathrm{cm})", fc, lam, lam * 100.0f);
                draw_deriv_step_card(1, "电磁波波长尺度",
                    "电磁波以光速 c 传播，频率 f 越高，单个周期的波长越短，有效接收天线口径越小。",
                    R"(\lambda = \frac{c}{f_c})", nb, "试着拖动左侧「载频 f_c」到 28 GHz，看波长缩到约 1 cm。");
            }
            if (st >= 2) {
                snprintf(nb, sizeof(nb), R"(\mathrm{PL} = 20\log_{10}\left(\frac{4\pi \cdot %.1f}{%.4f}\right) = %.2f\,\mathrm{dB})", g_sb_d_m, lam, fspl);
                draw_deriv_step_card(2, "从球面能量扩散推出 Friis 自由空间路损",
                    "发射功率均匀铺在半径为 d 的球面 4πd² 上，接收有效面积正比于 λ²/(4π)，两者相除取 dB 即得路损。",
                    R"(\mathrm{PL}_{\mathrm{FSPL}} = 10\log_{10}\left(\frac{4\pi d}{\lambda}\right)^2 = 20\log_{10}\left(\frac{4\pi d}{\lambda}\right))",
                    nb, "距离 d 翻倍时路损严格增加 6.02 dB；载频翻倍同样多损 6.02 dB。");
            }
            if (st >= 3) {
                snprintf(nb, sizeof(nb), R"(\Delta\tau = \frac{%.1f\,\mathrm{m}}{0.300\,\mathrm{m/ns}} = %.1f\,\mathrm{ns}, \quad h(\tau) = %.2f\,\delta(\tau) + %.2f\,\delta(\tau - %.1f))",
                         g_sb_delta_d, tau_ns, g_sb_a1, g_sb_a2, tau_ns);
                draw_deriv_step_card(3, "多径路程差 → 时域脉冲响应",
                    "反射波比直射波多走了 Δd 米，因此晚到 Δτ = Δd/c 纳秒，接收端看到的是两个先后到达的回波。",
                    R"(\Delta\tau = \frac{\Delta d}{c}, \quad h(\tau) = a_1\,\delta(\tau) + a_2\,\delta(\tau - \Delta\tau))",
                    nb, "每多绕行 3 米，反射波就晚到 10 纳秒。");
            }
            if (st >= 4) {
                snprintf(nb, sizeof(nb), R"(\Delta\phi = %.1f^\circ \Rightarrow |H(%.1f\,\mathrm{MHz})| = \sqrt{%.2f^2 + %.2f^2 + 2(%.2f)(%.2f)\cos(%.1f^\circ)} = %.3f)",
                         phase_deg, g_sb_fk_mhz, g_sb_a1, g_sb_a2, g_sb_a1, g_sb_a2, phase_deg, h_mag);
                draw_deriv_step_card(4, "傅里叶变换 → 频域复矢量旋转叠加",
                    "时域延迟 Δτ 经傅里叶变换变成频域相位旋转 e^{-j2πf_kΔτ}。不同频率旋转角度不同，导致有的频点同相相加、有的反相抵消！",
                    R"(H(f_k) = a_1 + a_2\,e^{-j2\pi f_k \Delta\tau}, \quad |H(f_k)| = \sqrt{a_1^2 + a_2^2 + 2a_1 a_2 \cos(2\pi f_k \Delta\tau)})",
                    nb, "微调左侧「观察频点 f_k」，亲眼看左图黄色矢量转到 180° 时出现深衰落谷！");
            }
            if (st >= 5) {
                snprintf(nb, sizeof(nb), R"(\tau_{\mathrm{rms}} = \frac{%.2f \cdot %.2f}{%.2f^2 + %.2f^2} \cdot %.1f = %.2f\,\mathrm{ns} \Rightarrow B_c \approx \frac{1000}{5 \cdot %.2f} = %.2f\,\mathrm{MHz})",
                         g_sb_a1, g_sb_a2, g_sb_a1, g_sb_a2, tau_ns, tau_rms, std::max(0.1f, tau_rms), bc_mhz);
                snprintf(tk, sizeof(tk), "两径 Δd 越大 → τ_rms 越大 → 相干带宽 Bc 越窄（相邻凹坑间隔 1/Δτ = %.2f MHz）。", 1000.0f / std::max(1.0f, tau_ns));
                draw_deriv_step_card(5, "均方根时延扩展与相干带宽",
                    "用功率加权标准差衡量多径弥散程度 τ_rms，其倒数决定了信道保持近似平坦的最大带宽 Bc。",
                    R"(\tau_{\mathrm{rms}} = \frac{a_1 a_2}{a_1^2 + a_2^2}\Delta\tau, \quad B_c \approx \frac{1}{5\,\tau_{\mathrm{rms}}})",
                    nb, tk);
            }
        } else if (g_quest_idx == 1) {
            double scs_hz = g_nrcfg.scs_khz * 1e3;
            double ts_ns = 1e9 / (256.0 * scs_hz);
            double tsym_us = (256.0 + 18.0) * ts_ns * 1e-3;
            double dt_dmrs_us = 9.0 * tsym_us;
            double dtheta_sym = 360.0 * g_nrcfg.cfo_hz * (tsym_us * 1e-6);
            double dphi_dmrs = 2.0 * 3.14159265 * g_nr.cfo_fine_hz * (dt_dmrs_us * 1e-6);
            double sto_ns = g_nrcfg.sto_samples * ts_ns;
            double slope_deg_per_pil = -360.0 * (2.0 * scs_hz) * (sto_ns * 1e-9);

            if (st >= 1) {
                snprintf(nb, sizeof(nb), R"(T_s = %.1f\,\mathrm{ns}, \; \Delta\tau = %+.2f\,\mathrm{samp} = %+.0f\,\mathrm{ns}, \; \Delta\theta_{\mathrm{sym}} = %+.2f^\circ/\text{符号})",
                         ts_ns, g_nrcfg.sto_samples, sto_ns, dtheta_sym);
                draw_deriv_step_card(1, "时偏 STO 与频偏 CFO 的时域数学模型",
                    "发射机与手机晶振频率差 Δf 让每个采样点持续累积相移；定时起点误差 Δτ 让接收窗口整体平移。",
                    R"(r[n] = x[n - \Delta\tau]\,e^{j2\pi \Delta f\,n\,T_s} + w[n])",
                    nb, "拖动左侧「注入频偏/时偏」，观察单符号相移和左侧相位斜坡立刻变化。");
            }
            if (st >= 2) {
                int pk = (g_nr.sto_cp_peak_idx >= 0 && g_nr.sto_cp_peak_idx < 64) ? g_nr.sto_cp_peak_idx : 28;
                snprintf(nb, sizeof(nb), R"(\Lambda(%d) = %.3f \Rightarrow \hat{\tau}_{\mathrm{coarse}} = %+.1f\,\mathrm{samp}, \; \hat{f}_{\mathrm{coarse}} = %+.1f\,\mathrm{Hz})",
                         pk, g_nr.cp_corr[pk], g_nr.sto_coarse_samp, g_nr.cfo_coarse_hz);
                draw_deriv_step_card(2, "第 1 级：CP 循环前缀自相关粗同步",
                    "OFDM 把符号尾部复制到开头形成 CP，因此相距 N_fft 的两段信号完全相同；滑窗求相关性峰值即可捕获边界。",
                    R"(\Lambda(d) = \frac{\left|\sum_m r[d+m]\,r^*[d+m+N_{\mathrm{fft}}]\right|}{\frac{1}{2}\sum_m\left(|r[d+m]|^2 + |r[d+m+N_{\mathrm{fft}}]|^2\right)})",
                    nb, "CP 捕获范围宽（±半个子载波间隔），但受噪声影响只能粗定位，需要第 2 级精修。");
            }
            if (st >= 3) {
                snprintf(nb, sizeof(nb), R"(\hat{f}_{\mathrm{fine}} = \frac{%+.3f\,\mathrm{rad}}{2\pi \cdot %.1f\,\mu\mathrm{s}} = %+.1f\,\mathrm{Hz} \quad (\text{残余 } %+.1f\,\mathrm{Hz}))",
                         dphi_dmrs, dt_dmrs_us, g_nr.cfo_fine_hz, g_nr.cfo_res_hz);
                draw_deriv_step_card(3, "第 2 级：双 DM-RS 共轭相关细频偏估计",
                    "将 l=11 与 l=2 两个导频符号共轭相乘，信道自身相位正好抵消，只剩下 9 个符号积累的纯频偏相位差！",
                    R"(\hat{f}_{\mathrm{fine}} = \frac{\arg\left(\sum H_{\mathrm{raw}}^{(l_1)} \cdot H_{\mathrm{raw}}^{(l_0)*}\right)}{2\pi \cdot \Delta T_{\mathrm{DMRS}}})",
                    nb, "开启 CFO 补偿后，右图转圈的星座立刻收敛成清晰网格。");
            }
            if (st >= 4) {
                snprintf(nb, sizeof(nb), R"(\text{相邻导频斜率 } = %+.2f^\circ/\mathrm{pil} \Rightarrow \hat{\tau}_{\mathrm{fine}} = %+.2f\,\mathrm{samp} \quad (\text{残余 } %+.2f))",
                         slope_deg_per_pil, g_nr.sto_fine_samp, g_nr.sto_res_samp);
                draw_deriv_step_card(4, "第 2 级：导频频域相位斜率细时偏估计",
                    "由傅里叶时移定理，时域延迟 Δτ 严格对应频域的线性相位斜坡，测出相邻导频的相位步长即可反推亚样点级时偏。",
                    R"(\hat{\tau}_{\mathrm{fine}} = -\frac{\mathrm{slope}\left(\arg(H_{p+1} H_p^*)\right)}{2\pi \cdot \Delta f_{\mathrm{pil}}})",
                    nb, "必须在 RAWCE/CDM2 解正交之前先做粗 STO 预去旋，防止大时偏破坏导频正交性。");
            }
        } else if (g_quest_idx == 2) {
            float sig2 = powf(10.0f, -g_sb_ce_snr / 10.0f);
            float rm = sqrtf(g_sb_ce_rho);
            float w_opt = rm / (1.0f + g_sb_ce_rho + sig2);
            float mmse_var = std::max(1e-5f, 1.0f - 2.0f * w_opt * rm);
            float mmse_db = 10.0f * log10f(mmse_var);
            float ls_db = 10.0f * log10f(std::max(1e-5f, sig2));

            if (st >= 1) {
                snprintf(nb, sizeof(nb), R"(\mathrm{SNR} = %.1f\,\mathrm{dB} \Rightarrow \sigma_n^2 = 10^{-%.1f/10} = %.4f, \quad H_{\mathrm{raw}}[0] = %+.3f%+.3fj)",
                         g_sb_ce_snr, g_sb_ce_snr, sig2, g_nr.pil0_raw_re, g_nr.pil0_raw_im);
                draw_deriv_step_card(1, "导频解扰 (LS 粗估计)：为什么直接用会带满噪声",
                    "接收端已知发送导频 r(p) 且 |r(p)|²=1，两边同乘 r*(p) 即剥离导频，但噪声项也原封不动留了下来。",
                    R"(H_{\mathrm{raw}}(p) = y(p) \cdot r^*(p) = H(p) + n(p)\,r^*(p))",
                    nb, "低 SNR 下 σ_n² 很大，直接把 LS 导频连线会剧烈抖动。");
            }
            if (st >= 2) {
                snprintf(nb, sizeof(nb), R"(\mathbf{R}_{pp} = \left[\;1,\;%.2f\;;\;%.2f,\;1\;\right], \quad r_m = \sqrt{%.2f} = %.3f)",
                         g_sb_ce_rho, g_sb_ce_rho, g_sb_ce_rho, rm);
                draw_deriv_step_card(2, "建立最小均方误差目标函数",
                    "用周围导频加权线性组合去猜目标子载波 H(k)，寻找让平均平方误差 J(w) 最小的最优权重 w。",
                    R"(J(\mathbf{w}) = \mathbb{E}\left[\left|H(k) - \mathbf{w}^H \mathbf{h}_{\mathrm{raw}}\right|^2\right])",
                    nb, "导频相关系数 ρ_f 越接近 1，说明信道越平坦，借用邻近导频降噪的效果越好。");
            }
            if (st >= 3) {
                snprintf(nb, sizeof(nb), R"(w_0 = w_1 = \frac{%.3f}{1 + %.2f + %.4f} = %.4f \Rightarrow \mathrm{NMSE}_{\mathrm{2tap}} = %.2f\,\mathrm{dB} \;\text{vs LS } %.2f\,\mathrm{dB})",
                         rm, g_sb_ce_rho, sig2, w_opt, mmse_db, ls_db);
                draw_deriv_step_card(3, "求导令梯度为 0 → Wiener/LMMSE 显式闭式解",
                    "对 J(w) 求偏导置零即得经典维纳解。对于目标中点两导频，矩阵求逆可直接化简为单行分数！",
                    R"(\mathbf{w}_f = \left(\mathbf{R}_{pp} + \sigma_n^2 \mathbf{I}\right)^{-1}\mathbf{r}_{kp} \;\Rightarrow\; w_0 = w_1 = \frac{r_m}{1 + \rho_f + \sigma_n^2})",
                    nb, "拖动左侧「导频 SNR」：低 SNR 时分母 σ_n² 变大，权重自动变小压制噪声！");
            }
            if (st >= 4) {
                snprintf(nb, sizeof(nb), R"(w_{t0}(6) = %.3f, \; w_{t1}(6) = %.3f \Rightarrow \text{全链路 12-tap 实测 } \mathrm{NMSE} = %.2f\,\mathrm{dB})",
                         g_nr.ce_wt_d0[6], g_nr.ce_wt_d1[6], g_nr.ce_mse_db);
                draw_deriv_step_card(4, "时域 14 符号 Jakes-Wiener 内插重建全时隙",
                    "导频只在符号 l=2 和 l=11 上，利用多普勒贝塞尔自相关 J_0(2πf_dΔt) 算出时域权重，内插出全部 14 个符号。",
                    R"(\mathbf{H}_{\mathrm{2D}}(l,k) = w_{t0}(l)\,\mathbf{H}_{\mathrm{est}}^{(2)}(k) + w_{t1}(l)\,\mathbf{H}_{\mathrm{est}}^{(11)}(k))",
                    nb, "切换左侧 LS / DFT / 2D LMMSE 单选按钮，直接对比全网重建曲线贴合度。");
            }
        } else if (g_quest_idx == 3) {
            float r00 = std::max(1e-6f, g_nr.ne_rn00);
            float r11 = std::max(1e-6f, g_nr.ne_rn11);
            float r01_abs = hypotf(g_nr.ne_rn01_re, g_nr.ne_rn01_im);
            float rho = r01_abs / sqrtf(r00 * r11);
            float l00 = sqrtf(r00);
            float l10_re = g_nr.ne_rn01_re / l00;
            float l10_im = -g_nr.ne_rn01_im / l00;
            float l11 = sqrtf(std::max(1e-7f, r11 - (l10_re * l10_re + l10_im * l10_im)));

            if (st >= 1) {
                snprintf(nb, sizeof(nb), R"(R_{00} = %.4f, \; R_{11} = %.4f, \; R_{01} = %+.4f%+.4fj)",
                         r00, r11, g_nr.ne_rn01_re, g_nr.ne_rn01_im);
                draw_deriv_step_card(1, "导频残差提取噪声+干扰协方差矩阵",
                    "将含噪导频 H_raw 减去平滑信道 H_est，有用信号被减掉，剩下的残差外积平均就是 2×2 空间噪声协方差 R_nn。",
                    R"(\mathbf{n}_p = \mathbf{H}_{\mathrm{raw}} - \mathbf{H}_{\mathrm{est}}, \quad \mathbf{R}_{nn} = \frac{c_{\mathrm{comp}}}{N_{\mathrm{pil}}}\sum_p \mathbf{n}_p \mathbf{n}_p^H)",
                    nb, "拖动左侧「同频干扰强度 INR」，观察非对角项 R_01 随定向干扰剧烈增大！");
            }
            if (st >= 2) {
                snprintf(nb, sizeof(nb), R"(\rho_{\mathrm{off}} = \frac{%.4f}{\sqrt{%.4f \cdot %.4f}} = %.3f \quad (%s))",
                         r01_abs, r00, r11, rho, rho > 0.25f ? "\\text{超过 } 0.25 \\Rightarrow \\text{色噪声!}" : "\\le 0.25 \\Rightarrow \\text{白噪声}");
                draw_deriv_step_card(2, "非对角相关系数判别色噪声",
                    "热噪声在两根天线上互相独立 (R_01≈0)，而定向邻区干扰在两根天线上有固定相位差，导致 |R_01| 显著增大。",
                    R"(\rho_{\mathrm{off}} = \frac{|R_{01}|}{\sqrt{R_{00} \cdot R_{11}}})",
                    nb, "当 ρ_off > 0.25 时，Fused NE 自动标记该 RB 为受扰 RB 并向邻域扩边。");
            }
            if (st >= 3) {
                snprintf(nb, sizeof(nb), R"(L_{00} = \sqrt{%.4f} = %.3f, \; L_{10} = %+.3f%+.3fj, \; L_{11} = %.3f)",
                         r00, l00, l10_re, l10_im, l11);
                draw_deriv_step_card(3, "2×2 Cholesky 分解：手算下三角白化因子 L",
                    "任何厄米正定矩阵 R_nn 都能唯一拆成下三角 L 与 L^H 的乘积，硬件只需 2 次开方和 1 次除法就能实时算出 L！",
                    R"(L_{00} = \sqrt{R_{00}}, \quad L_{10} = \frac{R_{10}}{L_{00}}, \quad L_{11} = \sqrt{R_{11} - |L_{10}|^2})",
                    nb, "左乘 L^{-1} 后，新噪声协方差严格等于 L^{-1}(L L^H)L^{-H} = I（标准单位圆）！");
            }
            if (st >= 4) {
                snprintf(nb, sizeof(nb), R"(\kappa(\mathbf{H}) = %.2f \Rightarrow \mathrm{SINR} = %.2f\,\mathrm{dB}, \; \mathrm{EVM} = %.1f%%, \; \mathrm{CRC} = \text{%s})",
                         g_nr.mimo_cond_num, g_nr.post_sinr_db, g_nr.evm_pct, g_nr.crc_ok ? "PASS" : "FAIL");
                draw_deriv_step_card(4, "白化空间 MMSE 均衡 = 最优 IRC 抗干扰零陷",
                    "在白化后的坐标系里执行普通 MMSE，数学上严格等价于在干扰到达方向自动对准空间零陷的 MMSE-IRC！",
                    R"(\mathbf{H}_w = \mathbf{L}^{-1}\mathbf{H}, \; \mathbf{y}_w = \mathbf{L}^{-1}\mathbf{y} \;\Rightarrow\; \mathbf{W}_{\mathrm{IRC}} = \left(\mathbf{H}_w^H\mathbf{H}_w + \mathbf{I}\right)^{-1}\mathbf{H}_w^H)",
                    nb, "勾选/取消左侧「开启 Cholesky+IRC」，亲眼对比 SINR 与 CRC 的天壤之别！");
            }
        } else {
            float var2 = std::max(0.005f, 2.0f * g_sb_sigma * g_sb_sigma);
            float llr_exact = (q5_d1_sq - q5_d0_sq) / var2;
            float p0_prob = 1.0f / (1.0f + expf(-clampf(llr_exact, -20.0f, 20.0f)));
            float lam_fold = (g_sb_bit_sel == 0) ? g_sb_pt_x : (0.6324555f - fabsf(g_sb_pt_x));
            float llr_fold = (4.0f * 0.3162278f / std::max(0.005f, g_sb_sigma * g_sb_sigma)) * lam_fold;
            float llr_q = clampf(roundf(llr_fold * 8.0f) / 8.0f, -16.0f, 15.875f);
            float sgn_prod = ((g_sb_q1 >= 0.0f) ? 1.0f : -1.0f) * ((g_sb_q2 >= 0.0f) ? 1.0f : -1.0f);
            float min_abs = std::min(fabsf(g_sb_q1), fabsf(g_sb_q2));
            float m_c2v = sgn_prod * std::max(0.0f, min_abs - 0.5f);
            float app_new = g_sb_q0 + m_c2v;

            if (st >= 1) {
                snprintf(nb, sizeof(nb), R"(\mathrm{LLR} = %+.2f \iff P(b=0 \mid r) = \frac{1}{1+e^{-(%+.2f)}} = %.1f%%)",
                         llr_exact, llr_exact, p0_prob * 100.0f);
                draw_deriv_step_card(1, "软判决 LLR 定义：符号判 0/1，绝对值表信心",
                    "如果只输出 0 或 1，靠近判决边界的“勉强猜测”和远离边界的“十拿九稳”会被一视同仁；LLR 保留了完整的概率信息。",
                    R"(\mathrm{LLR}(b_k) = \ln\frac{P(b_k=0 \mid r)}{P(b_k=1 \mid r)})",
                    nb, "在左图星座上把蓝点拖到中轴线附近，看 LLR 趋近 0（概率 50%/50%）。");
            }
            if (st >= 2) {
                snprintf(nb, sizeof(nb), R"(\mathrm{LLR} = \frac{%.3f - %.3f}{2 \cdot %.2f^2} = \frac{%+.3f}{%.4f} = %+.2f)",
                         q5_d1_sq, q5_d0_sq, g_sb_sigma, q5_d1_sq - q5_d0_sq, var2, llr_exact);
                draw_deriv_step_card(2, "高斯噪声取对数 → 最近 1 点与最近 0 点距离差",
                    "高斯概率密度带指数 e^{-|r-s|²/(2σ²)}，取 ln 后只剩二次距离；用最近邻近似即可得到经典的 Max-Log-MAP 公式。",
                    R"(\mathrm{LLR}(b_k) \approx \frac{\min_{s\in S_1}|r-s|^2 - \min_{s\in S_0}|r-s|^2}{2\,\sigma_{\mathrm{axis}}^2})",
                    nb, "左图绿线=到最近 0 点距离，红线=到最近 1 点距离；谁更短，LLR 就偏向谁！");
            }
            if (st >= 3) {
                snprintf(nb, sizeof(nb), R"(\lambda = %+.3f \Rightarrow \mathrm{LLR}_{\mathrm{fold}} = %+.2f \Rightarrow \mathrm{Sat}_{S(8,3)} = %+.3f)",
                         lam_fold, llr_fold, llr_q);
                draw_deriv_step_card(3, "3GPP Gray 映射折叠：芯片零枚举计算 LLR",
                    "Gray 映射的 0/1 区域关于原点对称，高阶比特只需对上一级取绝对值加门限即可直接算出软值，无需遍历 256 个点！",
                    R"(\lambda_1 = \frac{2}{\sqrt{10}} - |r_I| \approx 0.6325 - |r_I|, \quad \mathrm{LLR}_Q = \mathrm{Sat}_{S(8,3)}(\mathrm{LLR}))",
                    nb, "拖动左侧「噪声 σ_axis」变大，看 LLR 整体信心值按 1/σ² 比例收缩。");
            }
            if (st >= 4) {
                snprintf(nb, sizeof(nb), R"(m_{c\to v} = (%+.0f)\cdot\max(0,\;%.1f - 0.5) = %+.1f \;\Rightarrow\; \mathrm{APP}' = (%+.1f) + (%+.1f) = %+.1f)",
                         sgn_prod, min_abs, m_c2v, g_sb_q0, m_c2v, app_new);
                snprintf(tk, sizeof(tk), "目标比特原本被噪翻为 %+.1f，经校验节点投票更新后变为 %+.1f（%s）！全链路实测伴随式 %d→%d。",
                         g_sb_q0, app_new, (app_new >= 0.0f) ? "成功翻正判0!" : "仍为负判1",
                         g_nr.conv_n > 0 ? g_nr.conv_wts[0] : 0, g_nr.conv_n > 0 ? g_nr.conv_wts[g_nr.conv_n - 1] : 0);
                draw_deriv_step_card(4, "LDPC 分层 OMS 校验节点投票：手算纠错瞬间",
                    "校验方程要求相连比特异或为 0。当邻居 q1、q2 都很确定时，它们把符号积与次小幅值投给 q0，把噪翻的弱比特硬拉回正轨！",
                    R"(m_{c\to v} = \left(\prod_{v'\ne v}\sgn(q_{v'})\right)\cdot\max\left(0,\; \min_{v'\ne v}|q_{v'}| - \beta\right), \quad \mathrm{APP}' = q_0 + m_{c\to v})",
                    nb, tk);
            }
        }
    }
    ImGui::EndChild();

    /* 4. 底部常驻条: 追踪一个比特的一生 (Follow One Bit) */
    {
        ImGui::BeginChild("##FollowOneBit", ImVec2(-1, bit_bar_h), true, ImGuiWindowFlags_NoScrollbar);
        const NrScProbe &sp = g_nr.sc_probe;
        ImGui::TextColored(ImVec4(0.30f, 0.94f, 0.72f, 1.0f), "【追踪一个比特的一生 · 子载波 k=%d (RB %d) 第 0 号比特实测流转】", sp.sc, sp.rb);
        if (sp.valid) {
            char b0[64], b1[64], b2[64], b3[64], b4[64], b5[64], b6[64];
            snprintf(b0, sizeof(b0), "1.编码比特\nb0 = %d (加扰%d)", sp.tx_coded_bits[0], sp.scram_bits[0]);
            snprintf(b1, sizeof(b1), "2.Gray-QAM\ns = %+.2f%+.2fj", sp.tx_sym_re[0], sp.tx_sym_im[0]);
            snprintf(b2, sizeof(b2), "3.3D信道\nH00 = %+.2f%+.2fj", sp.h_true_re[0], sp.h_true_im[0]);
            snprintf(b3, sizeof(b3), "4.加噪接收\ny0 = %+.2f%+.2fj", sp.y_dfe_re[0], sp.y_dfe_im[0]);
            snprintf(b4, sizeof(b4), "5.白化均衡\ns_hat = %+.2f%+.2fj", sp.s_hat_re[0], sp.s_hat_im[0]);
            snprintf(b5, sizeof(b5), "6.解扰LLR\nLLR = %+.2f", sp.llr_descr[0]);
            snprintf(b6, sizeof(b6), "7.硬判/译码\nb_hat=%d (%s)", sp.hard_bits[0], (sp.hard_bits[0] == sp.tx_coded_bits[0]) ? "还原正确" : "单比特翻转");
            const char *nodes[7] = { b0, b1, b2, b3, b4, b5, b6 };
            ImDrawList *dl = ImGui::GetWindowDrawList();
            ImVec2 bp = ImGui::GetCursorScreenPos();
            float bw = (avail_w - S(26.0f) - 6.0f * S(14.0f)) / 7.0f;
            float bh = S(44.0f);
            for (int i = 0; i < 7; i++) {
                float x = bp.x + i * (bw + S(14.0f));
                bool err = (i == 6 && sp.hard_bits[0] != sp.tx_coded_bits[0]);
                ImU32 bgc = err ? IM_COL32(120, 32, 36, 230) : (i == 6 ? IM_COL32(18, 92, 62, 230) : IM_COL32(18, 32, 54, 235));
                ImU32 bdc = err ? IM_COL32(248, 113, 113, 255) : IM_COL32(62, 165, 225, 220);
                dl->AddRectFilled(ImVec2(x, bp.y), ImVec2(x + bw, bp.y + bh), bgc, S(5.0f));
                dl->AddRect(ImVec2(x, bp.y), ImVec2(x + bw, bp.y + bh), bdc, S(5.0f));
                dl->AddText(ImVec2(x + S(7.0f), bp.y + S(5.0f)), IM_COL32(236, 244, 255, 255), nodes[i]);
                if (i < 6) {
                    dl->AddLine(ImVec2(x + bw, bp.y + bh * 0.5f), ImVec2(x + bw + S(14.0f), bp.y + bh * 0.5f), IM_COL32(90, 210, 245, 220), 1.8f);
                }
            }
            ImGui::Dummy(ImVec2(avail_w - S(16.0f), bh));
        } else {
            ImGui::TextDisabled("等待链路计算完成后显示第 0 号比特的完整流转过程...");
        }
        ImGui::EndChild();
    }
}

#endif /* EM3D_BEGINNER_CLASSROOM_HPP */
