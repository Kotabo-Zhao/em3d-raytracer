/* beginner_classroom.hpp — 零基础交互式教学模式 (5大闯关任务 + 物理直觉微沙盒 + 4步交互推导 + 追踪一个比特的一生) */
#ifndef EM3D_BEGINNER_CLASSROOM_HPP
#define EM3D_BEGINNER_CLASSROOM_HPP

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <algorithm>

static bool  g_beginner_mode   = false; /* false = 专家工作台, true = 零基础教学模式 */
static int   g_quest_idx       = 0;     /* 0..4 对应第1~5关 */
static int   g_deriv_step[5]   = { 4, 4, 4, 4, 4 }; /* 每关当前展开到第几步推导 (1..4) */

/* 沙盒交互局部状态 */
static float g_sb_delta_d      = 12.0f; /* Q1: 两径路程差 Δd (m) */
static float g_sb_fk_mhz       = 4.0f;  /* Q1: 观察子载波频偏 (MHz) */
static float g_sb_morph_t      = 1.0f;  /* Q4: Cholesky 白化动画进度 (0=未白化, 1=已白化) */
static bool  g_sb_morph_play   = false;
static float g_sb_pt_x         = 0.45f; /* Q5: 星座图交互拖曳点 Re */
static float g_sb_pt_y         = 0.35f; /* Q5: 星座图交互拖曳点 Im */
static int   g_sb_bit_sel      = 1;     /* Q5: 0=符号位 b0, 1=折叠位 b1 */

/* 绘制可悬停提示的 LaTeX 符号胶囊 */
static void symbol_pill(const char *tex, const char *tip_fmt, ...) {
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p = ImGui::GetCursorScreenPos();
    float sz = S(13.5f);
    latex_math::Metrics m = latex_math::measure_tex(tex, sz, true);
    float pw = m.w + S(14.0f), ph = S(22.0f);
    ImGui::InvisibleButton(tex, ImVec2(pw, ph));
    bool hov = ImGui::IsItemHovered();
    ImU32 bg = hov ? IM_COL32(24, 78, 122, 235) : (g_dark_theme ? IM_COL32(16, 30, 52, 220) : IM_COL32(232, 240, 250, 240));
    ImU32 bd = hov ? IM_COL32(56, 218, 245, 255) : IM_COL32(62, 100, 145, 190);
    dl->AddRectFilled(p, ImVec2(p.x + pw, p.y + ph), bg, S(11.0f));
    dl->AddRect(p, ImVec2(p.x + pw, p.y + ph), bd, S(11.0f));
    latex_math::draw_tex_at(dl, p.x + S(7.0f), p.y + ph * 0.52f, sz,
                            g_dark_theme ? IM_COL32(125, 230, 255, 255) : IM_COL32(16, 86, 156, 255), tex, true);
    if (hov && tip_fmt) {
        char buf[256];
        va_list ap;
        va_start(ap, tip_fmt);
        vsnprintf(buf, sizeof(buf), tip_fmt, ap);
        va_end(ap);
        ImGui::BeginTooltip();
        ImGui::PushTextWrapPos(S(320.0f));
        ImGui::TextUnformatted(buf);
        ImGui::PopTextWrapPos();
        ImGui::EndTooltip();
    }
}

/* 第 1 关沙盒: 两径复矢量旋转叠加 + 相干带宽 */
static void draw_sandbox_q1(float w, float h) {
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImU32 bg = g_dark_theme ? IM_COL32(9, 15, 27, 245) : IM_COL32(248, 251, 255, 255);
    ImU32 bd = g_dark_theme ? IM_COL32(42, 70, 110, 210) : IM_COL32(190, 206, 226, 255);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), bg, S(8.0f));
    dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), bd, S(8.0f));

    float split_x = p0.x + w * 0.42f;
    float cx = p0.x + (split_x - p0.x) * 0.5f;
    float cy = p0.y + h * 0.50f;
    float rad = std::min((split_x - p0.x) * 0.36f, h * 0.34f);

    float tau_ns = g_sb_delta_d / 0.299792458f;
    float phi = -6.2831853f * (g_sb_fk_mhz * 1e6f) * (tau_ns * 1e-9f);
    float a1 = 0.62f, a2 = 0.42f;
    ImVec2 v1(cx + rad * a1, cy);
    ImVec2 v2(v1.x + rad * a2 * cosf(phi), v1.y - rad * a2 * sinf(phi));

    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(8)), IM_COL32(80, 225, 250, 255), "① 复矢量叠加 (拖动 Δd 或频率 f_k 看矢量转圈)");
    dl->AddCircle(ImVec2(cx, cy), rad * 0.95f, IM_COL32(60, 85, 118, 90), 40, 1.0f);
    dl->AddLine(ImVec2(cx - rad, cy), ImVec2(cx + rad, cy), IM_COL32(60, 85, 118, 90));
    dl->AddLine(ImVec2(cx, cy - rad), ImVec2(cx, cy + rad), IM_COL32(60, 85, 118, 90));

    /* a1 (LOS) */
    dl->AddLine(ImVec2(cx, cy), v1, IM_COL32(52, 211, 153, 255), 2.6f);
    dl->AddCircleFilled(v1, S(4.0f), IM_COL32(52, 211, 153, 255));
    /* a2 (NLOS) */
    dl->AddLine(v1, v2, IM_COL32(251, 191, 36, 255), 2.6f);
    dl->AddCircleFilled(v2, S(4.0f), IM_COL32(251, 191, 36, 255));
    /* Sum H(f_k) */
    dl->AddLine(ImVec2(cx, cy), v2, IM_COL32(244, 114, 182, 255), 3.0f);
    dl->AddCircleFilled(v2, S(5.0f), IM_COL32(244, 114, 182, 255));

    float h_mag = hypotf(a1 + a2 * cosf(phi), a2 * sinf(phi));
    char mtxt[96];
    snprintf(mtxt, sizeof(mtxt), "|H(f_k)| = %.2f (%s)", h_mag, h_mag < 0.45f ? "反相抵消深衰落!" : "同相增强");
    dl->AddText(ImVec2(p0.x + S(12), p0.y + h - S(24)), h_mag < 0.45f ? IM_COL32(248, 113, 113, 255) : IM_COL32(74, 222, 128, 255), mtxt);

    /* 右半区: 宽带频响 |H(f)| 曲线 (0..24 MHz) */
    float gx0 = split_x + S(16.0f), gx1 = p0.x + w - S(18.0f);
    float gy0 = p0.y + S(36.0f), gy1 = p0.y + h - S(34.0f);
    dl->AddText(ImVec2(gx0, p0.y + S(8)), IM_COL32(80, 225, 250, 255), "② 频域选择性衰落 |H(f)| (路程差越大, 凹坑越密)");
    dl->AddRect(ImVec2(gx0, gy0), ImVec2(gx1, gy1), IM_COL32(55, 80, 115, 160), S(4.0f));
    ImVec2 pts[96];
    for (int i = 0; i < 96; i++) {
        float fmhz = 24.0f * (float)i / 95.0f;
        float ph = -6.2831853f * (fmhz * 1e6f) * (tau_ns * 1e-9f);
        float mg = hypotf(a1 + a2 * cosf(ph), a2 * sinf(ph));
        float ny = gy1 - (mg / 1.15f) * (gy1 - gy0);
        pts[i] = ImVec2(gx0 + (gx1 - gx0) * (float)i / 95.0f, std::max(gy0 + 2.0f, std::min(gy1 - 2.0f, ny)));
    }
    dl->AddPolyline(pts, 96, IM_COL32(56, 189, 248, 245), 0, 2.2f);
    float fx = gx0 + (gx1 - gx0) * (g_sb_fk_mhz / 24.0f);
    dl->AddLine(ImVec2(fx, gy0), ImVec2(fx, gy1), IM_COL32(244, 114, 182, 210), 1.8f);

    float tau_rms = tau_ns * 0.49f;
    float bc_mhz = (tau_rms > 0.5f) ? (1000.0f / (5.0f * tau_rms)) : 24.0f;
    char binfo[96];
    snprintf(binfo, sizeof(binfo), "Δd=%.1fm → Δτ=%.1fns | 相干带宽 Bc≈%.2f MHz | 3D实测: %d径 (%s)",
             g_sb_delta_d, tau_ns, bc_mhz, g_has_probe ? g_probe.n : 0, (g_has_probe && g_cst.has_los) ? "LOS" : "NLOS");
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

    /* 左半区: STO 跨子载波相位斜坡 */
    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(8)), IM_COL32(251, 191, 36, 255), "① 时偏 STO → 跨子载波线性相位斜坡");
    float res_sto = g_nrcfg.sto_comp_en ? (float)g_nr.sto_res_samp : (float)g_nrcfg.sto_samples;
    float sc_y = p0.y + h * 0.44f;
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
             g_nrcfg.sto_samples, res_sto, g_nrcfg.sto_comp_en ? "已相位斜坡去旋" : "未补偿→斜坡卷绕!");
    dl->AddText(ImVec2(p0.x + S(12), p0.y + h - S(26)), fabsf(res_sto) < 0.35f ? IM_COL32(74, 222, 128, 255) : IM_COL32(248, 113, 113, 255), stot);

    /* 右半区: CFO 跨符号旋转 + 实测 IQ 星座 */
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

    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(8)), IM_COL32(52, 211, 153, 255), "稀疏导频重建全网信道: 灰虚线=真实 |H(f)|  ·  黄点=含噪导频  ·  青线=当前算法重建");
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
    snprintf(info, sizeof(info), "当前 CE 模式: %s | 信道估计误差 NMSE = %.2f dB | 时延扩展估计 τ_rms = %.1f ns",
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

    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(8)), IM_COL32(248, 113, 113, 255), "Cholesky 白化几何直觉: 拖动/播放白化因子 L^{-1}, 把倾斜色噪椭圆掰回单位圆 I");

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

    /* 右半区: 实时指标对比 */
    float rx = p0.x + w * 0.56f;
    char s1[96], s2[96], s3[96];
    snprintf(s1, sizeof(s1), "空间相关系数 ρ_off = %.3f (%s)", g_nr.ne_rho_off, g_nr.ne_rho_off > 0.25f ? "强色噪!" : "近似白噪");
    snprintf(s2, sizeof(s2), "Fused NE 检出受扰 RB = %d 个", g_nr.ne_diag.n_interf_rb);
    snprintf(s3, sizeof(s3), "当前模式: %s | SINR = %.2f dB | CRC = %s",
             g_nrcfg.mrc_en ? "MRC (未白化)" : "Cholesky+IRC (白化抗扰)", g_nr.post_sinr_db, g_nr.crc_ok ? "PASS" : "FAIL");
    dl->AddText(ImVec2(rx, p0.y + S(54)), g_nr.ne_rho_off > 0.25f ? IM_COL32(251, 191, 36, 255) : IM_COL32(140, 220, 255, 255), s1);
    dl->AddText(ImVec2(rx, p0.y + S(84)), IM_COL32(205, 228, 250, 240), s2);
    dl->AddText(ImVec2(rx, p0.y + S(114)), g_nr.crc_ok ? IM_COL32(74, 222, 128, 255) : IM_COL32(248, 113, 113, 255), s3);
    ImGui::Dummy(ImVec2(w, h + S(4.0f)));
}

/* 第 5 关沙盒: 鼠标拖曳星座点计算 16QAM 折叠 LLR + 距离可视化 */
static void draw_sandbox_q5(float w, float h) {
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImU32 bg = g_dark_theme ? IM_COL32(9, 15, 27, 245) : IM_COL32(248, 251, 255, 255);
    ImU32 bd = g_dark_theme ? IM_COL32(42, 70, 110, 210) : IM_COL32(190, 206, 226, 255);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), bg, S(8.0f));
    dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), bd, S(8.0f));

    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(8)), IM_COL32(45, 212, 191, 255), "在左图内点击/拖动蓝色接收点 r, 直观感受「到最近 0/1 星座点距离差 → 折叠 LLR」");

    float split_x = p0.x + w * 0.48f;
    float cx = p0.x + (split_x - p0.x) * 0.50f;
    float cy = p0.y + h * 0.53f;
    float rad = std::min((split_x - p0.x) * 0.36f, h * 0.34f);

    /* 交互拖动点 */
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
    dl->AddLine(pt_scr, p_best0, IM_COL32(52, 211, 153, 220), 2.0f);
    dl->AddLine(pt_scr, p_best1, IM_COL32(248, 113, 113, 220), 2.0f);
    dl->AddCircleFilled(pt_scr, S(6.0f), IM_COL32(56, 189, 248, 255));

    /* 右半区: 折叠 LLR 折线 + 当前点投影 */
    float gx0 = split_x + S(18.0f), gx1 = p0.x + w - S(20.0f);
    float gy0 = p0.y + S(40.0f), gy1 = p0.y + h - S(42.0f);
    dl->AddRect(ImVec2(gx0, gy0), ImVec2(gx1, gy1), IM_COL32(55, 80, 115, 160), S(4.0f));
    float mid_y = 0.5f * (gy0 + gy1);
    dl->AddLine(ImVec2(gx0, mid_y), ImVec2(gx1, mid_y), IM_COL32(90, 115, 150, 130));
    ImVec2 fpts[64];
    for (int i = 0; i < 64; i++) {
        float x = -1.35f + 2.70f * (float)i / 63.0f;
        float llr = (g_sb_bit_sel == 0) ? (4.0f * x) : (4.0f * (0.63245f - fabsf(x)));
        float ny = mid_y - clampf(llr / 6.0f, -0.95f, 0.95f) * (gy1 - gy0) * 0.46f;
        fpts[i] = ImVec2(gx0 + (gx1 - gx0) * (float)i / 63.0f, ny);
    }
    dl->AddPolyline(fpts, 64, IM_COL32(45, 212, 191, 255), 0, 2.4f);
    float cur_llr = (g_sb_bit_sel == 0) ? (4.0f * g_sb_pt_x) : (4.0f * (0.63245f - fabsf(g_sb_pt_x)));
    float px_m = gx0 + (gx1 - gx0) * ((g_sb_pt_x + 1.35f) / 2.70f);
    float py_m = mid_y - clampf(cur_llr / 6.0f, -0.95f, 0.95f) * (gy1 - gy0) * 0.46f;
    dl->AddCircleFilled(ImVec2(px_m, py_m), S(5.5f), IM_COL32(251, 191, 36, 255));

    char linfo[128];
    snprintf(linfo, sizeof(linfo), "r_I=%+.2f → LLR=%+.2f (%s, 确信度=%.2f) | 实测LDPC: HARQ=%d次 %s",
             g_sb_pt_x, cur_llr, cur_llr >= 0 ? "判0" : "判1", fabsf(cur_llr), g_nr.tx_used, g_nr.crc_ok ? "CRC PASS" : "CRC FAIL");
    dl->AddText(ImVec2(gx0, gy1 + S(8)), cur_llr >= 0 ? IM_COL32(52, 211, 153, 255) : IM_COL32(248, 113, 113, 255), linfo);
    ImGui::Dummy(ImVec2(w, h + S(4.0f)));
}

/* 主函数: 零基础教学模式双栏课堂 + 5大闯关 + 追踪一个比特的一生 */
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
        float bw = (avail_w - S(26.0f) - S(32.0f)) / 5.0f;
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

    float bit_bar_h = S(82.0f);
    float body_h = std::max(S(320.0f), avail_h - S(54.0f) - bit_bar_h);
    float left_w = avail_w * 0.58f;

    /* 2. 左栏 (58%): 当前关卡专属物理直觉互动画布 + 症状/治愈一键按钮 */
    ImGui::BeginChild("##BegLeftSandbox", ImVec2(left_w, body_h), true);
    {
        const char *why_txt[5] = {
            "问题动机: 城市里信号经多条路径到达手机，路程差会造成特定频率信号互相抵消（深衰落）。",
            "问题动机: 晶振频偏(CFO)让星座图不断转圈，定时偏差(STO)让高频相位线性斜坡卷绕。",
            "问题动机: 导频只占极少数子载波且带噪声，直接连线(LS)会放大噪声，必须利用相关性滤波。",
            "问题动机: 邻区同频定向干扰会让多天线噪声高度相关(色噪椭圆)，普通MRC均衡会直接崩溃。",
            "问题动机: 硬判决(0/1)会丢掉“有多确定”的信息，LDPC 需要软似然比 LLR 才能发挥全部纠错威力。"
        };
        ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.35f, 1.0f), "%s", why_txt[g_quest_idx]);

        /* 故障现场 vs 一键解决按钮 + 专属微调控件 */
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.28f, 0.16f, 1.0f));
        if (g_quest_idx == 0 && ImGui::Button("看故障: 关闭直射径(NLOS深衰落)")) { g_p_los = false; sync_prop_mask(); run_probe_at(g_rb); }
        else if (g_quest_idx == 1 && ImGui::Button("看故障: 注入CFO/STO并关闭同步")) { g_nrcfg.cfo_hz = 450.0; g_nrcfg.sto_samples = 3.5; g_nrcfg.cfo_comp_en = 0; g_nrcfg.sto_comp_en = 0; start_nr(); }
        else if (g_quest_idx == 2 && ImGui::Button("看故障: 退化为LS线性插值(SNR=8dB)")) { g_nrcfg.snr_from_rt3 = 0; g_nrcfg.snr_db = 8.0; g_nrcfg.ce_mode = NR_CE_LS_LINEAR; start_nr(); }
        else if (g_quest_idx == 3 && ImGui::Button("看故障: 注入12dB色噪并关闭IRC")) { g_nrcfg.interf_inr_db = 12.0; g_nrcfg.interf_rb_start = 4; g_nrcfg.interf_rb_count = 4; g_nrcfg.mrc_en = 1; g_sb_morph_t = 0.0f; start_nr(); }
        else if (g_quest_idx == 4 && ImGui::Button("看故障: 低SNR(3.5dB)单次硬抗失败")) { g_nrcfg.snr_from_rt3 = 0; g_nrcfg.snr_db = 3.5; g_nrcfg.mcs = 6; g_nrcfg.max_retx = 1; start_nr(); }
        ImGui::PopStyleColor();
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.06f, 0.58f, 0.38f, 1.0f));
        if (g_quest_idx == 0 && ImGui::Button("一键通关: 恢复LOS+多径")) { g_p_los = true; g_p_ref1 = true; sync_prop_mask(); run_probe_at(g_rb); }
        else if (g_quest_idx == 1 && ImGui::Button("一键通关: 开启两级CP+DMRS同步")) { g_nrcfg.cfo_comp_en = 1; g_nrcfg.sto_comp_en = 1; start_nr(); }
        else if (g_quest_idx == 2 && ImGui::Button("一键通关: 切换2D Wiener/LMMSE")) { g_nrcfg.ce_mode = NR_CE_LMMSE; start_nr(); }
        else if (g_quest_idx == 3 && ImGui::Button("一键通关: 开启Fused NE + IRC白化")) { g_nrcfg.mrc_en = 0; g_sb_morph_t = 0.0f; g_sb_morph_play = true; start_nr(); }
        else if (g_quest_idx == 4 && ImGui::Button("一键通关: 开启HARQ-IR 4次增量冗余")) { g_nrcfg.harq_mode = NR_HARQ_IR; g_nrcfg.max_retx = 4; start_nr(); }
        ImGui::PopStyleColor();

        if (g_quest_idx == 0) {
            ImGui::SliderFloat("两径路程差 Δd (m)", &g_sb_delta_d, 1.0f, 35.0f, "%.1f m");
            ImGui::SliderFloat("观察频点 f_k (MHz)", &g_sb_fk_mhz, 0.0f, 24.0f, "%.2f MHz");
            draw_sandbox_q1(ImGui::GetContentRegionAvail().x, std::max(S(240.0f), ImGui::GetContentRegionAvail().y - S(8.0f)));
        } else if (g_quest_idx == 1) {
            float cfo = (float)g_nrcfg.cfo_hz, sto = (float)g_nrcfg.sto_samples;
            bool ch = false;
            ch |= ImGui::SliderFloat("注入 CFO (Hz)", &cfo, -600.0f, 600.0f, "%.0f Hz");
            ch |= ImGui::SliderFloat("注入 STO (samp)", &sto, -6.0f, 6.0f, "%+.2f");
            if (ch) { g_nrcfg.cfo_hz = cfo; g_nrcfg.sto_samples = sto; start_nr(); }
            draw_sandbox_q2(ImGui::GetContentRegionAvail().x, std::max(S(240.0f), ImGui::GetContentRegionAvail().y - S(8.0f)));
        } else if (g_quest_idx == 2) {
            int cm = g_nrcfg.ce_mode;
            if (ImGui::RadioButton("LS-Linear", &cm, NR_CE_LS_LINEAR) |
                (ImGui::SameLine(), ImGui::RadioButton("DFT-RAWCE", &cm, NR_CE_DFT)) |
                (ImGui::SameLine(), ImGui::RadioButton("2D LMMSE/Wiener", &cm, NR_CE_LMMSE))) {
                g_nrcfg.ce_mode = cm; start_nr();
            }
            draw_sandbox_q3(ImGui::GetContentRegionAvail().x, std::max(S(260.0f), ImGui::GetContentRegionAvail().y - S(8.0f)));
        } else if (g_quest_idx == 3) {
            ImGui::SliderFloat("白化变换进度 L^{-1}", &g_sb_morph_t, 0.0f, 1.0f, "%.2f");
            ImGui::SameLine();
            if (ImGui::SmallButton("▶ 播放白化动画")) { g_sb_morph_t = 0.0f; g_sb_morph_play = true; }
            draw_sandbox_q4(ImGui::GetContentRegionAvail().x, std::max(S(260.0f), ImGui::GetContentRegionAvail().y - S(8.0f)));
        } else {
            ImGui::RadioButton("b0 (符号位)", &g_sb_bit_sel, 0); ImGui::SameLine();
            ImGui::RadioButton("b1 (折叠位)", &g_sb_bit_sel, 1);
            draw_sandbox_q5(ImGui::GetContentRegionAvail().x, std::max(S(260.0f), ImGui::GetContentRegionAvail().y - S(8.0f)));
        }
    }
    ImGui::EndChild();

    ImGui::SameLine();

    /* 3. 右栏 (42%): 交互式 4 步公式推导链 + 符号悬停胶囊 */
    ImGui::BeginChild("##BegRightDeriv", ImVec2(-1, body_h), true);
    {
        int &st = g_deriv_step[g_quest_idx];
        ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f), "【步进式公式推导】已展开 %d / 4 步", st);
        ImGui::SameLine();
        if (ImGui::SmallButton("下一步推导 ▶") && st < 4) st++;
        ImGui::SameLine();
        if (ImGui::SmallButton("收起") && st > 1) st--;
        ImGui::Separator();

        struct DerivItem { const char *why; const char *tex; };
        static const DerivItem DERIVS[5][4] = {
            {
                { "第1步 · 自由空间随距离呈平方衰减，波长越短路损越大：", R"(\mathrm{PL}_{\mathrm{FSPL}} = 20\log_{10}\left(\frac{4\pi d}{\lambda}\right))" },
                { "第2步 · 多条路径在不同时刻到达，写成时域脉冲叠加：", R"(h(\tau) = \sum_{l} \alpha_l\,e^{j\phi_l}\,\delta(\tau - \tau_l))" },
                { "第3步 · 对时域做傅里叶变换，时延变成频域复指数旋转：", R"(H(f_k) = \sum_{l} \alpha_l\,e^{j\phi_l - j2\pi f_k(\tau_l - \tau_0)})" },
                { "第4步 · 时延扩展越大，频率相干宽度越窄，深衰落越密集：", R"(B_c \approx \frac{1}{5\,\tau_{\mathrm{rms}}})" }
            },
            {
                { "第1步 · 硬件不完美导致接收样点同时带定时偏移与频偏：", R"(r[n] = x[n - \Delta\tau]\,e^{j2\pi \Delta f\,n\,T_s} + w[n])" },
                { "第2步 · 利用循环前缀与符号尾部相同的特性，粗捕获边界：", R"(\Lambda(d) = \frac{\left|\sum_m r[d+m]\,r^*[d+m+N_{\mathrm{fft}}]\right|}{\frac{1}{2}\sum_m\left(|r[d+m]|^2 + |r[d+m+N_{\mathrm{fft}}]|^2\right)})" },
                { "第3步 · 比较两个 DM-RS 符号的相位差，精确算出残余频偏：", R"(\hat{f}_{\mathrm{fine}} = \frac{\arg\left(\sum H_{\mathrm{raw}}^{(l_1)} \cdot H_{\mathrm{raw}}^{(l_0)*}\right)}{2\pi \cdot \Delta T_{\mathrm{DMRS}}})" },
                { "第4步 · 消除频域相邻导频相位斜率，锁定亚样点级时偏：", R"(\hat{\tau}_{\mathrm{fine}} = -\frac{\mathrm{slope}\left(\arg(H_{p+1} H_p^*)\right)}{2\pi \cdot \Delta f_{\mathrm{pil}}})" }
            },
            {
                { "第1步 · 用已知导频共轭相乘，剥离导频序列得到含噪粗估计：", R"(H_{\mathrm{raw}}(p) = y(p) \cdot r^*(p) = H(p) + n(p))" },
                { "第2步 · 构造线性插值器，目标是最小化与真实信道的均方误差：", R"(J(\mathbf{w}) = \mathbb{E}\left[\left|H(k) - \mathbf{w}^H \mathbf{h}_{\mathrm{raw}}\right|^2\right])" },
                { "第3步 · 对权重求导并令其为零，得到经典的 Wiener/LMMSE 解：", R"(\mathbf{w}_f(k) = \left(\mathbf{R}_{pp} + \sigma_n^2 \mathbf{I}\right)^{-1} \mathbf{r}_{kp})" },
                { "第4步 · 再沿时间轴用 Jakes 相关性内插出全部 14 个符号：", R"(\mathbf{H}_{\mathrm{2D}}(l,k) = w_{t0}(l)\,\mathbf{H}^{(l_0)}(k) + w_{t1}(l)\,\mathbf{H}^{(l_1)}(k))" }
            },
            {
                { "第1步 · 用含噪导频减去平滑信道，精准剥离信号只留噪声+干扰：", R"(\mathbf{n}_p = \mathbf{H}_{\mathrm{raw}}(p) - \mathbf{H}_{\mathrm{est}}(p))" },
                { "第2步 · 计算天线间空间协方差，若非对角相关高则为色噪：", R"(\mathbf{R}_{nn} = \mathbb{E}\left[\mathbf{n}\mathbf{n}^H\right], \quad \rho_{\mathrm{off}} = \frac{|R_{01}|}{\sqrt{R_{00}\,R_{11}}})" },
                { "第3步 · 做 Cholesky 分解并左乘逆因子，将色噪白化为单位阵：", R"(\mathbf{R}_{nn} = \mathbf{L}\mathbf{L}^H \Rightarrow \mathbf{H}_w = \mathbf{L}^{-1}\mathbf{H}, \; \mathbf{y}_w = \mathbf{L}^{-1}\mathbf{y})" },
                { "第4步 · 在白化空间执行标准 MMSE，即自动拥有 IRC 抗扰零陷：", R"(\mathbf{W}_{\mathrm{IRC}} = \left(\mathbf{H}_w^H \mathbf{H}_w + \mathbf{I}\right)^{-1} \mathbf{H}_w^H)" }
            },
            {
                { "第1步 · 定义软比特对数似然比，正负判0/1，大小代表置信度：", R"(\mathrm{LLR}(b_k) = \ln\frac{P(b_k=0 \mid r)}{P(b_k=1 \mid r)})" },
                { "第2步 · 高斯噪声下取对数，化简为最近 1 点与最近 0 点距离差：", R"(\mathrm{LLR}(b_k) \approx \frac{\min_{s\in S_1}|r-s|^2 - \min_{s\in S_0}|r-s|^2}{2\,\sigma_{\mathrm{axis}}^2})" },
                { "第3步 · 利用 Gray 映射对称性，硬件只需反复取绝对值折半计算：", R"(\lambda_j = -|\lambda_{j-1}| + \mathrm{thr}_j, \quad \mathrm{LLR}_Q = \Sat_{S(8,3)}(\mathrm{LLR}))" },
                { "第4步 · 送入 LDPC 迭代消除校验伴随式，伴随式全零即提前收敛：", R"(\mathbf{s} = \mathbf{H}\cdot\hat{\mathbf{u}}^T \pmod 2, \quad w(\mathbf{s}) = 0)" }
            }
        };

        for (int i = 0; i < st; i++) {
            ImGui::TextWrapped("%s", DERIVS[g_quest_idx][i].why);
            draw_latex_eq_box("", DERIVS[g_quest_idx][i].tex, "");
        }

        ImGui::Separator();
        ImGui::TextDisabled("悬停下方符号胶囊查看实时数值:");
        if (g_quest_idx == 0) {
            symbol_pill(R"(\tau_{\mathrm{rms}})", "均方根时延扩展 = %.2f ns", g_has_probe ? g_cst.rms_delay_ns : 0.0f); ImGui::SameLine();
            symbol_pill(R"(B_c)", "50%%相干带宽 = %.2f MHz", g_has_probe ? g_cst.coh_bw_mhz : 0.0f);
        } else if (g_quest_idx == 1) {
            symbol_pill(R"(\hat{f}_{\mathrm{fine}})", "双DM-RS细CFO = %+.1f Hz (残余 %+.1f Hz)", g_nr.cfo_fine_hz, g_nr.cfo_res_hz); ImGui::SameLine();
            symbol_pill(R"(\hat{\tau}_{\mathrm{fine}})", "细STO = %+.2f samp (残余 %+.2f)", g_nr.sto_fine_samp, g_nr.sto_res_samp);
        } else if (g_quest_idx == 2) {
            symbol_pill(R"(\mathbf{w}_f)", "频域LMMSE中心抽头 = %.3f | NMSE = %.2f dB", g_nr.ce_w_n > 0 ? g_nr.ce_w_lmmse[g_nr.ce_w_n/2] : 0.0f, g_nr.ce_mse_db);
        } else if (g_quest_idx == 3) {
            symbol_pill(R"(\mathbf{R}_{nn})", "R00=%.4f, R11=%.4f, ρ_off=%.3f", g_nr.ne_rn00, g_nr.ne_rn11, g_nr.ne_rho_off); ImGui::SameLine();
            symbol_pill(R"(\mathbf{L}^{-1})", "L00=%.3f, L11=%.3f | 均衡SINR=%.2f dB", g_nr.chol_l00, g_nr.chol_l11, g_nr.post_sinr_db);
        } else {
            symbol_pill(R"(\mathrm{LLR}_Q)", "实测均|LLR|=%.2f | 截断率=%.1f%%", g_nr.llr_mean_abs, g_nr.llr_clip_pct); ImGui::SameLine();
            symbol_pill(R"(w(\mathbf{s}))", "首轮伴随式=%d → 末轮=%d", g_nr.conv_n > 0 ? g_nr.conv_wts[0] : 0, g_nr.conv_n > 0 ? g_nr.conv_wts[g_nr.conv_n - 1] : 0);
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
            float bh = S(46.0f);
            for (int i = 0; i < 7; i++) {
                float x = bp.x + i * (bw + S(14.0f));
                bool err = (i == 6 && sp.hard_bits[0] != sp.tx_coded_bits[0]);
                ImU32 bgc = err ? IM_COL32(120, 32, 36, 230) : (i == 6 ? IM_COL32(18, 92, 62, 230) : IM_COL32(18, 32, 54, 235));
                ImU32 bdc = err ? IM_COL32(248, 113, 113, 255) : IM_COL32(62, 165, 225, 220);
                dl->AddRectFilled(ImVec2(x, bp.y), ImVec2(x + bw, bp.y + bh), bgc, S(5.0f));
                dl->AddRect(ImVec2(x, bp.y), ImVec2(x + bw, bp.y + bh), bdc, S(5.0f));
                dl->AddText(ImVec2(x + S(7.0f), bp.y + S(6.0f)), IM_COL32(236, 244, 255, 255), nodes[i]);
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
