/* pipeline_inspector.hpp — ⑥ 全流程深度透视 (全算法图形化解说 + 60FPS 实时动画 + 主仿真联动) */
#ifndef EM3D_PIPELINE_INSPECTOR_HPP
#define EM3D_PIPELINE_INSPECTOR_HPP

#include <math.h>
#include <stdio.h>
#include <algorithm>

static int   g_pi_fft_win_off = 0;     /* 可拖动 FFT 窗口偏移 (-12..+12 样点, 演示 ISI 与相位斜坡) */
static int   g_pi_tanner_step = 0;     /* LDPC Tanner 节点单步消息传递解剖 (0..3) */
static int   g_pi_sel_path    = 0;     /* 3D 射线追踪逐跳物理账本选中的路径索引 */
static bool  g_pi_anim_play   = true;  /* 全局算法流程动画播放开关 */
static float g_pi_anim_speed  = 1.0f;  /* 动画倍速 (0.3x ~ 2.5x) */
static float g_pi_anim_t      = 0.0f;  /* 累计动画相位时间 (秒) */

/* 辅助: 在线段 a->b 上绘制发光脉冲数据球 (进度 u in [0,1]) */
static void pi_draw_pulse(ImDrawList *dl, ImVec2 a, ImVec2 b, float u, ImU32 col) {
    u = clampf(u, 0.0f, 1.0f);
    ImVec2 p(a.x + (b.x - a.x) * u, a.y + (b.y - a.y) * u);
    dl->AddCircleFilled(p, S(7.5f), (col & 0x00FFFFFFu) | 0x45000000u);
    dl->AddCircleFilled(p, S(4.2f), col);
}

/* Tab 1: 同步全流程图形化解说与滑窗动画 (SSB PSS/SSS + van de Beek CP 动画 + FFT 窗/ISI + 双 DM-RS) */
static void draw_pi_tab_sync() {
    float avail_h = ImGui::GetContentRegionAvail().y;
    float plot_h  = std::max(S(150.0f), (avail_h - S(110.0f)) * 0.42f);

    /* 1. 顶部 SSB 小区搜索 (PSS + SSS -> PCI) 状态卡 + 图形化说明 */
    ImGui::BeginChild("##PiSsbCard", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f),
        "1. 3GPP TS 38.211 SSB 小区搜索图形解说 (127点 PSS m-序列相关 → N_ID^(2) → SSS Gold → PCI)");
    ImGui::SameLine();
    ImGui::TextColored(g_nr.pci_ok ? ImVec4(0.30f, 0.96f, 0.62f, 1.0f) : ImVec4(0.98f, 0.45f, 0.45f, 1.0f),
        "  [%s] 检出 PCI = %d (3×%d + %d) | 真实 n_id = %d",
        g_nr.pci_ok ? "小区锁定 PASS" : "失锁", g_nr.pci_est, g_nr.sss_nid1_est, g_nr.pss_nid2_est, g_nrcfg.n_id);
    {
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x, h = S(50.0f);
        float bw = (w - S(24.0f)) / 3.0f;
        float pulse = 0.5f + 0.5f * sinf(g_pi_anim_t * 4.5f);
        for (int i = 0; i < 3; i++) {
            float x = p0.x + (float)i * (bw + S(12.0f));
            bool win = (i == g_nr.pss_nid2_est);
            float frac = clampf(g_nr.pss_corr[i], 0.0f, 1.25f) / 1.25f;
            dl->AddRectFilled(ImVec2(x, p0.y), ImVec2(x + bw, p0.y + h), IM_COL32(14, 22, 36, 230), S(5.0f));
            dl->AddRectFilled(ImVec2(x + S(4), p0.y + h - S(15)), ImVec2(x + S(4) + (bw - S(8)) * frac, p0.y + h - S(4)),
                              win ? IM_COL32(34, (int)(200 + 45 * pulse), 153, 240) : IM_COL32(75, 110, 155, 190), S(3.0f));
            dl->AddRect(ImVec2(x, p0.y), ImVec2(x + bw, p0.y + h), win ? IM_COL32(52, 245, 185, 255) : IM_COL32(55, 78, 112, 180), S(5.0f), 0, win ? 2.0f : 1.0f);
            char lb[96];
            snprintf(lb, sizeof(lb), "PSS N_ID^(2)=%d  相关峰=%.3f %s", i, g_nr.pss_corr[i], win ? "★锁定" : "");
            dl->AddText(ImVec2(x + S(8), p0.y + S(6)), win ? IM_COL32(100, 255, 200, 255) : IM_COL32(195, 212, 235, 235), lb);
        }
        ImGui::Dummy(ImVec2(w, h + S(4.0f)));
    }
    ImGui::EndChild();

    /* 2. 中排左: van de Beek 三曲线 + 实时扫窗指针; 中排右: 动画双窗 CP 相关 + FFT 窗/ISI 交互图解 */
    ImGui::Columns(2, "##PiSyncRow1", false);
    float scan_u = fmodf(g_pi_anim_t * 0.28f, 1.0f);
    double scan_d = (double)(scan_u * 63.0f);
    if (ImPlot::BeginPlot("2. van de Beek CP 滑窗三曲线 (动态扫描指针 + 峰值锁定)", ImVec2(-1, plot_h))) {
        static float xs64[64];
        for (int i = 0; i < 64; i++) xs64[i] = (float)i;
        float gmax = 1e-4f, pmax = 1e-4f;
        for (int i = 0; i < 64; i++) {
            if (g_nr.cp_gamma[i] > gmax) gmax = g_nr.cp_gamma[i];
            if (g_nr.cp_phi[i] > pmax)   pmax = g_nr.cp_phi[i];
        }
        static float gn[64], pn[64];
        for (int i = 0; i < 64; i++) { gn[i] = g_nr.cp_gamma[i] / gmax; pn[i] = g_nr.cp_phi[i] / pmax; }
        ImPlot::SetupAxes("滑窗位置 d (样点)", "归一化幅值", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
        ImPlot::PlotLine("Λ(d)=|γ|/Φ (ML峰)", xs64, g_nr.cp_corr, 64);
        ImPlot::PlotLine("|γ(d)| 共轭相关", xs64, gn, 64);
        ImPlot::PlotLine("Φ(d) 窗口能量", xs64, pn, 64);
        double pk = (double)g_nr.sto_cp_peak_idx;
        ImPlot::DragLineX(1, &pk, ImVec4(0.30f, 0.96f, 0.62f, 0.95f), 2.0f, ImPlotDragToolFlags_NoInputs);
        ImPlot::DragLineX(2, &scan_d, ImVec4(1.0f, 0.80f, 0.20f, 0.85f), 1.5f, ImPlotDragToolFlags_NoInputs);
        ImPlot::EndPlot();
    }
    ImGui::TextColored(ImVec4(0.98f, 0.82f, 0.32f, 1.0f),
        "绿线=锁定峰 d*=%d (粗STO=%+.1f) | ∠γ(d*)=%+.3f rad → 粗CFO=%+.1f Hz",
        g_nr.sto_cp_peak_idx, g_nr.sto_coarse_samp, g_nr.cp_phase_rad, g_nr.cfo_coarse_hz);

    ImGui::NextColumn();
    ImGui::SetNextItemWidth(clampf(ImGui::GetContentRegionAvail().x * 0.50f, S(110.0f), S(240.0f)));
    ImGui::SliderInt("FFT 窗偏置 Δn", &g_pi_fft_win_off, -12, 12);
    ImGui::SameLine();
    bool isi_safe = (g_pi_fft_win_off >= -10 && g_pi_fft_win_off <= 0);
    ImGui::TextColored(isi_safe ? ImVec4(0.30f, 0.96f, 0.62f, 1.0f) : ImVec4(0.98f, 0.42f, 0.42f, 1.0f),
        isi_safe ? "✓ 无ISI保护区" : "✗ 踩入相邻符号ISI!");
    {
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x;
        float h = std::max(S(115.0f), plot_h - ImGui::GetFrameHeightWithSpacing());
        dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(12, 18, 30, 235), S(6.0f));
        dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(55, 82, 118, 190), S(6.0f));
        float y0 = p0.y + S(32.0f), bh = S(34.0f);
        float x_pad = S(10.0f), bw = w - 2.0f * x_pad;
        float x_prev = p0.x + x_pad;
        float x_cp   = x_prev + bw * 0.12f;
        float x_sym  = x_cp   + bw * 0.15f;
        float x_tail = x_sym  + bw * 0.46f;
        float x_next = x_tail + bw * 0.15f;
        dl->AddRectFilled(ImVec2(x_prev, y0), ImVec2(x_cp, y0 + bh), IM_COL32(140, 48, 48, 175), S(3.0f));
        dl->AddRectFilled(ImVec2(x_cp, y0), ImVec2(x_sym, y0 + bh), IM_COL32(235, 165, 30, 200), S(3.0f));
        dl->AddRectFilled(ImVec2(x_sym, y0), ImVec2(x_tail, y0 + bh), IM_COL32(28, 110, 160, 200), S(3.0f));
        dl->AddRectFilled(ImVec2(x_tail, y0), ImVec2(x_next, y0 + bh), IM_COL32(235, 165, 30, 190), S(3.0f));
        dl->AddRectFilled(ImVec2(x_next, y0), ImVec2(p0.x + w - x_pad, y0 + bh), IM_COL32(140, 48, 48, 175), S(3.0f));
        dl->AddText(ImVec2(x_cp + S(3), y0 + S(9)), IM_COL32(15, 20, 30, 255), "CP");
        dl->AddText(ImVec2(x_sym + bw * 0.12f, y0 + S(9)), IM_COL32(235, 246, 255, 255), "OFDM 主体");
        dl->AddText(ImVec2(x_tail + S(3), y0 + S(9)), IM_COL32(15, 20, 30, 255), "尾部复制");

        /* 动画双滑窗 [d, d+L) 与 [d+N, d+N+L) 同步扫过 CP 和 尾部 */
        float win_w = x_sym - x_cp;
        float sw_x1 = x_prev + (x_cp - x_prev) * 0.2f + scan_u * (bw * 0.22f);
        float sw_x2 = sw_x1 + (x_tail - x_cp);
        bool peak_hit = (fabsf(sw_x1 - x_cp) < win_w * 0.35f);
        ImU32 swc = peak_hit ? IM_COL32(52, 245, 175, 255) : IM_COL32(251, 191, 36, 210);
        dl->AddRect(ImVec2(sw_x1, y0 - S(3)), ImVec2(sw_x1 + win_w, y0 + bh + S(3)), swc, S(3.0f), 0, 2.0f);
        dl->AddRect(ImVec2(sw_x2, y0 - S(3)), ImVec2(sw_x2 + win_w, y0 + bh + S(3)), swc, S(3.0f), 0, 2.0f);
        dl->AddLine(ImVec2(sw_x1 + win_w * 0.5f, y0 - S(3)), ImVec2(sw_x2 + win_w * 0.5f, y0 - S(3)), swc, 1.6f);
        pi_draw_pulse(dl, ImVec2(sw_x1 + win_w * 0.5f, y0 - S(3)), ImVec2(sw_x2 + win_w * 0.5f, y0 - S(3)), fmodf(g_pi_anim_t * 1.4f, 1.0f), swc);
        dl->AddText(ImVec2(p0.x + x_pad, p0.y + S(6)), swc,
                    peak_hit ? "★ 双窗对齐 CP 与尾部 → 相关峰 γ(d*) 爆发！" : "动画: 双相关窗间隔 N_fft 同步扫过寻找 CP 拷贝...");

        /* 手动 FFT 窗框 */
        float shift_px = ((float)g_pi_fft_win_off / 16.0f) * win_w;
        float wx0 = x_sym + shift_px, wx1 = x_next + shift_px;
        ImU32 wcol = isi_safe ? IM_COL32(56, 200, 248, 255) : IM_COL32(252, 85, 85, 255);
        dl->AddRect(ImVec2(wx0, y0 + S(2)), ImVec2(wx1, y0 + bh - S(2)), wcol, S(3.0f), 0, 2.0f);
        char ftxt[160];
        snprintf(ftxt, sizeof(ftxt), "FFT窗 Δn=%+d → 频域相位斜坡 Δφ = %+.3f rad/SC | 细STO残差=%+.2f 样点",
                 g_pi_fft_win_off, -2.0f * 3.1415926f * (float)g_pi_fft_win_off / 128.0f, g_nr.sto_res_samp);
        dl->AddText(ImVec2(p0.x + x_pad, y0 + bh + S(12)), IM_COL32(210, 228, 248, 240), ftxt);
        ImGui::Dummy(ImVec2(w, h + S(4.0f)));
    }
    ImGui::Columns(1);

    /* 3. 下排: 双 DM-RS 细 STO 相位斜坡闭环 + 14 符号细 CFO 相位旋转轨迹 */
    ImGui::Columns(2, "##PiSyncRow2", false);
    if (ImPlot::BeginPlot("3. 双DM-RS 细STO 解卷绕相位斜坡 (去旋转前 vs 后)", ImVec2(-1, plot_h))) {
        int np = g_nr.sto_phase_n > 0 ? g_nr.sto_phase_n : 1;
        static float px[64];
        for (int i = 0; i < np && i < 64; i++) px[i] = (float)(i * 2);
        ImPlot::SetupAxes("导频子载波索引", "相位 (rad)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
        ImPlot::PlotLine("补偿前斜坡", px, g_nr.sto_phase_raw, np);
        ImPlot::PlotLine("闭环去旋转后", px, g_nr.sto_phase_comp, np);
        ImPlot::EndPlot();
    }
    ImGui::NextColumn();
    if (ImPlot::BeginPlot("4. 14符号细CFO 公共相位误差轨迹 (NCO 补偿前 vs 后)", ImVec2(-1, plot_h))) {
        static float sx14[14] = {0,1,2,3,4,5,6,7,8,9,10,11,12,13};
        ImPlot::SetupAxes("OFDM 符号索引 (l0=2, l1=11)", "相位 (rad)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
        ImPlot::PlotLine("未补偿CFO漂移", sx14, g_nr.cfo_sym_phase_raw, 14);
        ImPlot::PlotLine("NCO闭环补偿后", sx14, g_nr.cfo_sym_phase_comp, 14);
        ImPlot::EndPlot();
    }
    ImGui::Columns(1);
}

/* Tab 2: 发端编码、分段、动态旋转环形缓冲 RM 与 14×N 交互资源网格 */
static void draw_pi_tab_tx_grid() {
    ImGui::BeginChild("##PiTxSeg", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    int crc_b = (g_nr.tbs <= 3824) ? 16 : 24;
    int filler = std::max(0, g_nr.tx_cb_k - g_nr.tx_cb_kp);
    ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f),
        "1. TS 38.212 发端编码流程解说: TBS=%d + CRC%d → C=%d 码块 | BG%d, Zc=%d, K=%d (有效K'=%d + Filler=%d), N_cb=%d",
        g_nr.tbs, crc_b, g_nr.n_cb, g_nr.bg, g_nr.zc, g_nr.tx_cb_k, g_nr.tx_cb_kp, filler, g_nr.tx_cb_ncb);
    {
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x, h = S(30.0f);
        int nb = (g_nr.bg == 1) ? 68 : 52;
        int kb = (g_nr.bg == 1) ? 22 : 10;
        float x = p0.x;
        float w_punc = w * (2.0f / (float)nb);
        float w_sys  = w * ((float)(kb - 2) / (float)nb);
        float w_core = w * (4.0f / (float)nb);
        float w_ext  = w - w_punc - w_sys - w_core;
        dl->AddRectFilled(ImVec2(x, p0.y), ImVec2(x + w_punc, p0.y + h), IM_COL32(239, 68, 68, 210), S(3.0f));
        dl->AddText(ImVec2(x + S(3), p0.y + S(6)), IM_COL32(255,255,255,255), "2Zc打孔");
        x += w_punc;
        dl->AddRectFilled(ImVec2(x, p0.y), ImVec2(x + w_sys, p0.y + h), IM_COL32(16, 165, 118, 210), S(3.0f));
        dl->AddText(ImVec2(x + S(6), p0.y + S(6)), IM_COL32(255,255,255,255), "系统信息位 (含CRC/Filler)");
        x += w_sys;
        dl->AddRectFilled(ImVec2(x, p0.y), ImVec2(x + w_core, p0.y + h), IM_COL32(245, 158, 11, 215), S(3.0f));
        dl->AddText(ImVec2(x + S(2), p0.y + S(6)), IM_COL32(15,20,30,255), "4Zc双对角");
        x += w_core;
        dl->AddRectFilled(ImVec2(x, p0.y), ImVec2(x + w_ext, p0.y + h), IM_COL32(59, 130, 246, 200), S(3.0f));
        dl->AddText(ImVec2(x + S(8), p0.y + S(6)), IM_COL32(240,248,255,255), "扩展校验位 (HARQ-IR RV1/2/3)");
        /* 动画比特流光球掠过编码码字 */
        pi_draw_pulse(dl, ImVec2(p0.x, p0.y + h * 0.5f), ImVec2(p0.x + w, p0.y + h * 0.5f), fmodf(g_pi_anim_t * 0.45f, 1.0f), IM_COL32(255, 245, 130, 255));
        ImGui::Dummy(ImVec2(w, h + S(4.0f)));
    }
    ImGui::EndChild();

    ImGui::Columns(2, "##PiTxRow2", false);
    float body_h = std::max(S(240.0f), ImGui::GetContentRegionAvail().y - S(8.0f));
    ImGui::BeginChild("##PiCircBuf", ImVec2(-1, body_h), true, ImGuiWindowFlags_NoScrollbar);
    ImGui::TextColored(ImVec4(0.98f, 0.78f, 0.30f, 1.0f), "2. 环形缓冲区速率匹配动画 (读指针按 RV0→RV2→RV3→RV1 旋转读取)");
    {
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x, h = ImGui::GetContentRegionAvail().y;
        float cx = p0.x + w * 0.5f, cy = p0.y + h * 0.52f;
        float R = std::min(w, h) * 0.35f;
        dl->AddCircle(ImVec2(cx, cy), R, IM_COL32(55, 82, 120, 220), 64, S(10.0f));
        float ncb = (float)(g_nr.tx_cb_ncb > 0 ? g_nr.tx_cb_ncb : 1);
        const char *rvn[4] = { "RV0", "RV1", "RV2", "RV3" };
        ImU32 rvc[4] = { IM_COL32(52,211,153,255), IM_COL32(248,113,113,255), IM_COL32(56,189,248,255), IM_COL32(251,191,36,255) };
        /* 动态高亮当前 RV 读取弧段与旋转指针 */
        static const int rv_seq[4] = { 0, 2, 3, 1 };
        int cur_slot = ((int)(g_pi_anim_t * 0.45f)) & 3;
        int cur_rv   = rv_seq[cur_slot];
        float sweep  = fmodf(g_pi_anim_t * 0.45f, 1.0f);
        float a0     = -1.5707963f + 6.2831853f * ((float)g_nr.tx_rm_k0[cur_rv] / ncb);
        float arc_len = 6.2831853f * clampf(0.42f, 0.15f, 0.85f) * sweep;
        for (int seg = 0; seg < 24; seg++) {
            float t0 = a0 + arc_len * ((float)seg / 24.0f);
            float t1 = a0 + arc_len * ((float)(seg + 1) / 24.0f);
            dl->AddLine(ImVec2(cx + cosf(t0) * R, cy + sinf(t0) * R),
                        ImVec2(cx + cosf(t1) * R, cy + sinf(t1) * R), rvc[cur_rv], S(10.0f));
        }
        float a_head = a0 + arc_len;
        ImVec2 head(cx + cosf(a_head) * R, cy + sinf(a_head) * R);
        dl->AddLine(ImVec2(cx, cy), head, rvc[cur_rv], 2.2f);
        dl->AddCircleFilled(head, S(7.0f), IM_COL32(255, 255, 255, 255));

        for (int rv = 0; rv < 4; rv++) {
            float ang = -1.5707963f + 6.2831853f * ((float)g_nr.tx_rm_k0[rv] / ncb);
            ImVec2 pt(cx + cosf(ang) * R, cy + sinf(ang) * R);
            ImVec2 lb(cx + cosf(ang) * (R + S(26.0f)) - S(20.0f), cy + sinf(ang) * (R + S(18.0f)) - S(6.0f));
            dl->AddCircleFilled(pt, S(5.5f), rvc[rv]);
            char buf[40]; snprintf(buf, sizeof(buf), "%s(k0=%d)", rvn[rv], g_nr.tx_rm_k0[rv]);
            dl->AddText(lb, rvc[rv], buf);
        }
        char ctr[80]; snprintf(ctr, sizeof(ctr), "演示 %s\nN_cb=%d\nR=%.2f", rvn[cur_rv], g_nr.tx_cb_ncb, g_nr.code_rate);
        dl->AddText(ImVec2(cx - S(28.0f), cy - S(20.0f)), IM_COL32(235, 244, 255, 255), ctr);
        ImGui::Dummy(ImVec2(w, h));
    }
    ImGui::EndChild();

    ImGui::NextColumn();
    ImGui::BeginChild("##PiReGrid", ImVec2(-1, body_h), true, ImGuiWindowFlags_NoScrollbar);
    ImGui::TextColored(ImVec4(0.32f, 0.94f, 0.72f, 1.0f), "3. 14 符号 × %d PRB 交互式时频资源网格 (含动态符号发射扫频波)", g_nr.n_rb_vis);
    {
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x, h = ImGui::GetContentRegionAvail().y - S(20.0f);
        int nrb = g_nr.n_rb_vis > 0 ? g_nr.n_rb_vis : 12;
        float cw = w / 14.0f, ch = h / (float)nrb;
        int anim_sym = ((int)(g_pi_anim_t * 4.0f)) % 14;
        ImVec2 mp = ImGui::GetIO().MousePos;
        for (int s = 0; s < 14; s++) {
            for (int rb = 0; rb < nrb; rb++) {
                float x0 = p0.x + (float)s * cw, y0 = p0.y + (float)(nrb - 1 - rb) * ch;
                int code = (int)g_nr.grid_pwr[s * 24 + rb];
                ImU32 col = (code == 1) ? IM_COL32(168, 85, 247, 215)
                          : (code == 2) ? IM_COL32(251, 191, 36, 235)
                          : (code == 4) ? IM_COL32(239, 68, 68, 225)
                                        : IM_COL32(28, 128, 178, 195);
                dl->AddRectFilled(ImVec2(x0 + 0.8f, y0 + 0.8f), ImVec2(x0 + cw - 0.8f, y0 + ch - 0.8f), col, 2.0f);
                if (s == anim_sym)
                    dl->AddRectFilled(ImVec2(x0 + 0.8f, y0 + 0.8f), ImVec2(x0 + cw - 0.8f, y0 + ch - 0.8f), IM_COL32(255, 255, 255, 55), 2.0f);
                if (mp.x >= x0 && mp.x <= x0 + cw && mp.y >= y0 && mp.y <= y0 + ch) {
                    dl->AddRect(ImVec2(x0, y0), ImVec2(x0 + cw, y0 + ch), IM_COL32(255, 255, 255, 255), 2.0f, 0, 2.0f);
                    const char *tname = (code == 1) ? "PDCCH 控制信道" : (code == 2) ? "DM-RS 导频 (Port 0/1)" : (code == 4) ? "PDSCH (色噪受扰 RB!)" : "PDSCH 数据 RE";
                    int sc_mid = rb * 12 + 6;
                    float hmag = (sc_mid < g_nr.n_sc_vis) ? g_nr.h_true_mag[sc_mid] : 1.0f;
                    float sinr = (sc_mid < g_nr.n_sc_vis) ? g_nr.sc_sinr_db[sc_mid] : (float)g_nr.post_sinr_db;
                    ImGui::SetTooltip("符号 l=%d | RB=%d (SC %d..%d)\n类型: %s\n实测 |H|=%.3f | 局部SINR=%+.1f dB | RB噪声=%.1f dB",
                                      s, rb, rb*12, rb*12+11, tname, hmag, sinr, g_nr.ne_rb_var[rb]);
                }
            }
        }
        ImGui::Dummy(ImVec2(w, h + S(2.0f)));
        ImGui::TextDisabled("图例: 紫=PDCCH | 黄=DM-RS(l=2,11) | 蓝=PDSCH | 红=色噪受扰 | 白闪=当前发射符号 l=%d", anim_sym);
    }
    ImGui::EndChild();
    ImGui::Columns(1);
}

/* Tab 3: RAWCE 蝶形解扩动画 + Fused NE 状态机 + 主仿真 MIMO 5算法与 RML 搜索树动画 */
static void draw_pi_tab_mimo_ne() {
    ImGui::BeginChild("##PiMimoBar", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f), "主仿真真实 MIMO 检测器:");
    ImGui::SameLine();
    const char *malgs[5] = { "ZF (迫零)", "MMSE (线性)", "RML (化简树搜索)", "MMSE-SIC (V-BLAST)", "MLD (精确穷举)" };
    ImGui::SetNextItemWidth(clampf(ImGui::GetContentRegionAvail().x * 0.28f, S(150.0f), S(240.0f)));
    if (ImGui::Combo("##PiMimoAlg", &g_nrcfg.eq_mode, malgs, 5)) start_nr();
    ImGui::SameLine();
    ImGui::TextColored(ImVec4(0.32f, 0.96f, 0.62f, 1.0f),
        "  实测后均衡 SINR=%+.2f dB | EVM=%.2f%% | κ(H)=%.2f | CRC=%s",
        g_nr.post_sinr_db, g_nr.evm_pct, g_nr.mimo_cond_num, g_nr.crc_ok ? "PASS" : "FAIL");
    ImGui::EndChild();

    float avail_h = std::max(S(240.0f), ImGui::GetContentRegionAvail().y - S(8.0f));
    ImGui::Columns(2, "##PiMimoCols", false);
    float top_h = avail_h * 0.50f;
    if (ImPlot::BeginPlot("1. Fused NE 逐 RB 噪声功率与色噪干扰掩码状态机", ImVec2(-1, top_h))) {
        int nrb = g_nr.n_rb_vis > 0 ? g_nr.n_rb_vis : 12;
        static float rx[24], clean_y[24], intf_y[24];
        for (int i = 0; i < nrb; i++) {
            rx[i] = (float)i;
            clean_y[i] = g_nr.ne_rb_interf[i] ? -60.0f : g_nr.ne_rb_var[i];
            intf_y[i]  = g_nr.ne_rb_interf[i] ? g_nr.ne_rb_var[i] : -60.0f;
        }
        ImPlot::SetupAxes("PRB 索引", "估计噪声功率 (dB)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
        ImPlot::PlotBars("洁净 RB", rx, clean_y, nrb, 0.65);
        ImPlot::PlotBars("检出色噪干扰 RB", rx, intf_y, nrb, 0.65);
        ImPlot::EndPlot();
    }
    /* RAWCE FD-CDM2 蝶形正交解扩图形动画 */
    ImGui::BeginChild("##PiRawceBox", ImVec2(-1, avail_h - top_h - S(6.0f)), true, ImGuiWindowFlags_NoScrollbar);
    const NrScProbe &sp = g_nr.sc_probe;
    ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.30f, 1.0f), "2. RAWCE FD-CDM2 蝶形正交解扩动画 (导频 p=%d, %s)",
                       sp.pil_sc, g_nrcfg.rawce_fixed ? "×181>>8 定点" : "浮点");
    {
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x, h = ImGui::GetContentRegionAvail().y;
        ImVec2 in0(p0.x + S(64), p0.y + h * 0.28f), in1(p0.x + S(64), p0.y + h * 0.72f);
        ImVec2 out0(p0.x + w - S(96), p0.y + h * 0.28f), out1(p0.x + w - S(96), p0.y + h * 0.72f);
        float u = fmodf(g_pi_anim_t * 0.75f, 1.0f);
        /* 4 条蝶形连线 + 发光信号球 */
        dl->AddLine(in0, out0, IM_COL32(52, 211, 153, 210), 2.0f);
        dl->AddLine(in1, out0, IM_COL32(52, 211, 153, 180), 1.8f);
        dl->AddLine(in0, out1, IM_COL32(56, 189, 248, 210), 2.0f);
        dl->AddLine(in1, out1, IM_COL32(248, 113, 113, 210), 1.8f);
        pi_draw_pulse(dl, in0, out0, u, IM_COL32(52, 235, 165, 255));
        pi_draw_pulse(dl, in1, out0, u, IM_COL32(52, 235, 165, 255));
        pi_draw_pulse(dl, in0, out1, u, IM_COL32(56, 200, 248, 255));
        pi_draw_pulse(dl, in1, out1, u, IM_COL32(252, 115, 115, 255));
        dl->AddCircleFilled(in0, S(9), IM_COL32(251, 191, 36, 240));
        dl->AddCircleFilled(in1, S(9), IM_COL32(251, 191, 36, 240));
        dl->AddCircleFilled(out0, S(9), IM_COL32(52, 211, 153, 240));
        dl->AddCircleFilled(out1, S(9), IM_COL32(56, 189, 248, 240));
        dl->AddText(ImVec2(p0.x + S(4), in0.y - S(8)), IM_COL32(251, 215, 110, 255), "d0=H0+H1");
        dl->AddText(ImVec2(p0.x + S(4), in1.y - S(8)), IM_COL32(251, 215, 110, 255), "d1=H0-H1");
        char o0[48], o1[48];
        snprintf(o0, sizeof(o0), "P0:%+.2f%+.2fj", sp.pil_raw_re[0], sp.pil_raw_im[0]);
        snprintf(o1, sizeof(o1), "P1:%+.2f%+.2fj", sp.pil_raw_re[1], sp.pil_raw_im[1]);
        dl->AddText(ImVec2(out0.x + S(12), out0.y - S(8)), IM_COL32(95, 250, 190, 255), o0);
        dl->AddText(ImVec2(out1.x + S(12), out1.y - S(8)), IM_COL32(115, 215, 255, 255), o1);
        dl->AddText(ImVec2(p0.x + w * 0.42f, p0.y + S(4)), IM_COL32(165, 230, 200, 230), "+1/+1 加法消H1");
        dl->AddText(ImVec2(p0.x + w * 0.42f, p0.y + h - S(18)), IM_COL32(248, 165, 165, 230), "+1/-1 减法消H0");
        ImGui::Dummy(ImVec2(w, h));
    }
    ImGui::EndChild();

    ImGui::NextColumn();
    /* 右: Givens QR + RML 球形树搜索动态遍历与剪枝动画 */
    ImGui::BeginChild("##PiRmlTree", ImVec2(-1, avail_h), true, ImGuiWindowFlags_NoScrollbar);
    ImGui::TextColored(ImVec4(0.32f, 0.94f, 0.72f, 1.0f), "3. Givens QR + RML 球形树搜索实时遍历动画 (实测白化信道 H_w)");
    {
        MimoTeachCalc mc; compute_mimo_teach(mc);
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x, h = ImGui::GetContentRegionAvail().y;
        ImVec2 root(p0.x + w * 0.5f, p0.y + S(28.0f));
        float y_l1 = p0.y + h * 0.44f, y_l0 = p0.y + h * 0.78f;
        int cur_k = ((int)(g_pi_anim_t * 1.1f)) & 3;
        float sub_u = fmodf(g_pi_anim_t * 1.1f, 1.0f);

        dl->AddCircleFilled(root, S(13.0f), IM_COL32(56, 189, 248, 240));
        dl->AddText(ImVec2(root.x - S(10), root.y - S(7)), IM_COL32(10, 16, 26, 255), "QR");
        float best_d = mc.cand_dtot[mc.best_idx];
        float thresh = best_d * 2.2f + 0.8f;
        for (int k = 0; k < 4; k++) {
            float xk = p0.x + w * (0.14f + 0.24f * (float)k);
            bool is_best = (k == mc.best_idx);
            bool pruned  = (mc.cand_dtot[k] > thresh && !is_best);
            bool active  = (k == cur_k);
            ImU32 col = is_best ? IM_COL32(52, 235, 165, 255) : (pruned ? IM_COL32(110, 125, 145, 150) : IM_COL32(251, 191, 36, 225));
            ImVec2 n1(xk, y_l1), n0(xk, y_l0);
            dl->AddLine(root, n1, col, (is_best || active) ? 2.8f : 1.5f);
            if (active && sub_u < 0.5f) pi_draw_pulse(dl, root, n1, sub_u * 2.0f, IM_COL32(255, 240, 120, 255));
            dl->AddCircleFilled(n1, active ? S(12.0f) : S(10.0f), col);
            char b1[48]; snprintf(b1, sizeof(b1), "s1[%d] d1=%.2f", k, mc.cand_d1[k]);
            dl->AddText(ImVec2(xk - S(34), y_l1 - S(26)), col, b1);
            if (!pruned) {
                dl->AddLine(ImVec2(xk, y_l1 + S(10)), ImVec2(xk, y_l0 - S(10)), col, (is_best || active) ? 2.8f : 1.5f);
                if (active && sub_u >= 0.5f) pi_draw_pulse(dl, n1, n0, (sub_u - 0.5f) * 2.0f, IM_COL32(100, 255, 200, 255));
                dl->AddCircleFilled(n0, S(10.0f), col);
                char b0[48]; snprintf(b0, sizeof(b0), "d=%.2f %s", mc.cand_dtot[k], is_best ? "★ML最优" : "");
                dl->AddText(ImVec2(xk - S(30), y_l0 + S(14)), col, b0);
            } else {
                dl->AddText(ImVec2(xk - S(28), y_l1 + S(16)), IM_COL32(248, 113, 113, 240), "✂ 超球剪枝");
            }
        }
        char sumt[140];
        snprintf(sumt, sizeof(sumt), "正在遍历分支 #%d | R00=%.2f, R11=%.2f | 最优=#%d (d_min=%.3f) | ZF=%.1fdB vs MMSE=%.1fdB",
                 cur_k, mc.R[0][0].re, mc.R[1][1].re, mc.best_idx, best_d, mc.sinr_zf_db, mc.sinr_mmse_db);
        dl->AddText(ImVec2(p0.x + S(8), p0.y + h - S(20)), IM_COL32(205, 228, 250, 240), sumt);
        ImGui::Dummy(ImVec2(w, h));
    }
    ImGui::EndChild();
    ImGui::Columns(1);
}

/* Tab 4: LDPC 四译码器 + Tanner 动画 + HARQ 软合并 + Polar 二叉树波浪动画 */
static void draw_pi_tab_decoders() {
    ImGui::BeginChild("##PiDecBar", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f), "主仿真 LDPC:");
    ImGui::SameLine();
    const char *lalgs[4] = { "Layered OMS (偏置)", "Layered NMS (0.75)", "MSA (纯最小和)", "精确 SPA (tanh)" };
    ImGui::SetNextItemWidth(clampf(ImGui::GetContentRegionAvail().x * 0.24f, S(140.0f), S(210.0f)));
    if (ImGui::Combo("##PiLdpcAlg", &g_nrcfg.ldpc_algo, lalgs, 4)) start_nr();
    ImGui::SameLine();
    ImGui::TextColored(ImVec4(0.98f, 0.78f, 0.30f, 1.0f), "  主仿真 Polar:");
    ImGui::SameLine();
    const char *palgs[2] = { "SC 连续消除", "CA-SCL (L=8+CRC)" };
    ImGui::SetNextItemWidth(clampf(ImGui::GetContentRegionAvail().x * 0.22f, S(130.0f), S(195.0f)));
    if (ImGui::Combo("##PiPolarAlg", &g_nrcfg.polar_algo, palgs, 2)) start_nr();
    ImGui::SameLine();
    ImGui::TextColored(ImVec4(0.32f, 0.96f, 0.62f, 1.0f),
        "  迭代=%.1f | PDSCH=%s | PDCCH=%s",
        g_nr.avg_iters, g_nr.crc_ok ? "PASS" : "FAIL", g_nr.pdcch_crc_ok ? "PASS" : "FAIL");
    ImGui::EndChild();

    float avail_h = std::max(S(240.0f), ImGui::GetContentRegionAvail().y - S(8.0f));
    ImGui::Columns(2, "##PiDecCols", false);

    /* 左: LDPC Tanner 因子图消息传递 60FPS 动画 */
    ImGui::BeginChild("##PiTanner", ImVec2(-1, avail_h), true);
    ImGui::TextColored(ImVec4(0.32f, 0.94f, 0.72f, 1.0f), "1. LDPC Tanner 图消息传递动画 (V2C ⇄ CN ⇄ C2V ⇄ APP)");
    int auto_st = g_pi_anim_play ? (((int)(g_pi_anim_t * 0.75f)) & 3) : g_pi_tanner_step;
    float sub_u = fmodf(g_pi_anim_t * 0.75f, 1.0f);
    const char *tsteps[4] = { "① V2C下行", "② CN求min1/2", "③ C2V回传", "④ 伴随式校验" };
    for (int st = 0; st < 4; st++) {
        if (st > 0) ImGui::SameLine();
        bool act = (auto_st == st);
        ImGui::PushStyleColor(ImGuiCol_Button, act ? ImVec4(0.08f, 0.56f, 0.78f, 1.0f) : ImVec4(0.16f, 0.22f, 0.34f, 1.0f));
        if (ImGui::SmallButton(tsteps[st])) { g_pi_tanner_step = st; g_pi_anim_play = false; }
        ImGui::PopStyleColor();
    }
    {
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x, h = std::max(S(165.0f), ImGui::GetContentRegionAvail().y * 0.54f);
        dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(12, 18, 30, 235), S(6.0f));
        float yv = p0.y + S(36.0f), yc = p0.y + h - S(34.0f);
        ImVec2 cn(p0.x + w * 0.5f, yc);
        float app_v[4] = { +3.2f, -1.8f, +0.9f, +2.5f };
        for (int i = 0; i < 4; i++) {
            float xv = p0.x + w * (0.14f + 0.24f * (float)i);
            ImVec2 vn(xv, yv);
            ImU32 ecol = (auto_st == 0) ? IM_COL32(251, 191, 36, 235)
                       : (auto_st == 2) ? IM_COL32(52, 235, 165, 235) : IM_COL32(95, 125, 165, 175);
            dl->AddLine(ImVec2(xv, yv + S(14)), ImVec2(cn.x, cn.y - S(14)), ecol, 2.0f);
            if (auto_st == 0) pi_draw_pulse(dl, vn, cn, sub_u, IM_COL32(251, 191, 36, 255));
            if (auto_st == 2) pi_draw_pulse(dl, cn, vn, sub_u, IM_COL32(52, 235, 165, 255));
            ImU32 vcol = (auto_st == 3) ? IM_COL32(52, 235, 165, 255) : IM_COL32(56, 189, 248, 225);
            dl->AddCircleFilled(vn, S(14.0f), vcol);
            char vb[16]; snprintf(vb, sizeof(vb), "v%d", i);
            dl->AddText(ImVec2(xv - S(6), yv - S(7)), IM_COL32(10, 15, 25, 255), vb);
            char lv[24]; snprintf(lv, sizeof(lv), "%+.1f", app_v[i]);
            dl->AddText(ImVec2(xv - S(14), yv - S(28)), IM_COL32(220, 238, 255, 245), lv);
        }
        float cp = (auto_st == 1) ? (S(17.0f) + S(3.0f) * sinf(g_pi_anim_t * 8.0f)) : S(15.0f);
        ImU32 ccol = (auto_st == 1) ? IM_COL32(245, 158, 11, 255) : IM_COL32(168, 85, 247, 235);
        dl->AddRectFilled(ImVec2(cn.x - cp, cn.y - S(14)), ImVec2(cn.x + cp, cn.y + S(14)), ccol, S(4.0f));
        dl->AddText(ImVec2(cn.x - S(8), cn.y - S(7)), IM_COL32(255, 255, 255, 255), "CN");
        ImGui::Dummy(ImVec2(w, h + S(4.0f)));
        const char *texp[4] = {
            "① V2C下行: 各变量节点减去旧 C2V 外信息，发送 q=[+3.2, -1.8, +0.9, +2.5] 沿连线汇入校验节点 CN。",
            "② CN计算: 统计整行符号异或 sgn=(-)，找出最小 min1=0.9 (v2) 与次小 min2=1.8 (v1)，按所选译码器(OMS/NMS/SPA)缩放。",
            "③ C2V回传: 对最小者 v2 回传次小值 (1.8-β)，其余回传最小值 (0.9-β)，光球沿边上行原地更新 APP。",
            "④ 伴随式校验: 扫描全部校验行后硬判 b=(APP<0)，若 H·b^T = 0 立即提前早停收敛！"
        };
        ImGui::TextWrapped("%s", texp[auto_st]);
    }
    ImGui::EndChild();

    ImGui::NextColumn();
    /* 右: Polar 二叉递归树波浪动画 + HARQ 软合并对比 */
    ImGui::BeginChild("##PiPolarTree", ImVec2(-1, avail_h), true);
    ImGui::TextColored(ImVec4(0.98f, 0.78f, 0.30f, 1.0f),
        "2. Polar 递归二叉树动画 (%s, N=%d, %s, FA-IBC=%d)",
        g_nrcfg.polar_algo == 1 ? "CA-SCL L=8" : "SC", g_nr.pdcch_polar_N,
        g_nr.pdcch_polar_mode == 0 ? "Puncturing" : (g_nr.pdcch_polar_mode == 1 ? "Shortening" : "Repetition"),
        g_nr.pdcch_fa_ibc);
    {
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x, h = std::max(S(150.0f), avail_h * 0.48f);
        dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(12, 18, 30, 235), S(6.0f));
        ImVec2 r0(p0.x + w * 0.5f, p0.y + S(22.0f));
        ImVec2 l1(p0.x + w * 0.25f, p0.y + h * 0.46f), r1(p0.x + w * 0.75f, p0.y + h * 0.46f);
        int ph = ((int)(g_pi_anim_t * 1.1f)) & 3;
        float pu = fmodf(g_pi_anim_t * 1.1f, 1.0f);
        dl->AddLine(r0, l1, IM_COL32(56, 189, 248, 220), 2.0f);
        dl->AddLine(r0, r1, IM_COL32(251, 191, 36, 220), 2.0f);
        if (ph == 0) pi_draw_pulse(dl, r0, l1, pu, IM_COL32(56, 220, 255, 255));
        if (ph == 1) pi_draw_pulse(dl, l1, r0, pu, IM_COL32(100, 255, 190, 255));
        if (ph == 2) pi_draw_pulse(dl, r0, r1, pu, IM_COL32(251, 200, 50, 255));
        dl->AddText(ImVec2(p0.x + w * 0.28f, p0.y + h * 0.22f), IM_COL32(56, 189, 248, 255), "① f(a,b) 左下行");
        dl->AddText(ImVec2(p0.x + w * 0.57f, p0.y + h * 0.22f), IM_COL32(251, 191, 36, 255), "③ g(a,b,β) 右下行");
        dl->AddCircleFilled(r0, S(10), IM_COL32(168, 85, 247, 240));
        dl->AddCircleFilled(l1, S(9),  IM_COL32(56, 189, 248, 240));
        dl->AddCircleFilled(r1, S(9),  IM_COL32(251, 191, 36, 240));
        const char *leaf[4] = { "u0 冻结", "u1 冻结", "u2 信息", "u3 CRC" };
        ImU32 lcol[4] = { IM_COL32(120,135,155,220), IM_COL32(120,135,155,220), IM_COL32(52,235,165,245), IM_COL32(248,113,113,245) };
        for (int i = 0; i < 4; i++) {
            float xl = p0.x + w * (0.125f + 0.25f * (float)i), yl = p0.y + h - S(26.0f);
            ImVec2 par = (i < 2) ? l1 : r1, lf(xl, yl);
            dl->AddLine(par, lf, lcol[i], 1.8f);
            if (ph == 3 && i >= 2) pi_draw_pulse(dl, par, lf, pu, lcol[i]);
            dl->AddCircleFilled(lf, S(8), lcol[i]);
            dl->AddText(ImVec2(xl - S(22), yl + S(10)), lcol[i], leaf[i]);
        }
        ImGui::Dummy(ImVec2(w, h + S(4.0f)));
    }
    if (ImPlot::BeginPlot("3. HARQ-IR 逐次重传软合并平均 |LLR| 增长", ImVec2(-1, std::max(S(110.0f), ImGui::GetContentRegionAvail().y)))) {
        static float tx_x[4] = { 1, 2, 3, 4 };
        ImPlot::SetupAxes("重传次数 (RV 0→2→3→1)", "平均 |LLR|", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
        ImPlot::PlotBars("合并后 |LLR|", tx_x, g_nr.harq_tx_llr_abs, 4, 0.55);
        ImPlot::EndPlot();
    }
    ImGui::EndChild();
    ImGui::Columns(1);
}

/* Tab 5: 3D 射线追踪逐跳电磁波动画图解 + 物理账本 & SAH-BVH 加速统计 */
static void draw_pi_tab_rt3_ledger() {
    ImGui::BeginChild("##PiBvhBar", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    float brute_ops = (float)g_sc.ntri;
    float bvh_est   = (g_sc.ntri > 1) ? (2.2f * log2f((float)g_sc.ntri) + 4.0f) : 1.0f;
    float speedup   = brute_ops / std::max(1.0f, bvh_est);
    ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f),
        "SAH-BVH (16-bin 3轴全划分 + Any-Hit) 统计: 三角面=%d | BVH节点=%d | 单射线均值求交≈%.1f次 | 较暴力求交加速 ≈ %.1f×",
        g_sc.ntri, g_sc.nbvh, bvh_est, speedup);
    ImGui::EndChild();

    float avail_h = std::max(S(240.0f), ImGui::GetContentRegionAvail().y - S(8.0f));
    ImGui::Columns(2, "##PiRtCols", false);
    ImGui::BeginChild("##PiPathList", ImVec2(-1, avail_h), true);
    ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.30f, 1.0f), "到达多径列表 (共 %d 条, 点击查看电磁波逐跳动画与账本):", g_probe.n);
    if (g_pi_sel_path >= g_probe.n) g_pi_sel_path = 0;
    for (int i = 0; i < g_probe.n && i < 64; i++) {
        const PathRec &p = g_probe.p[i];
        const char *tag = p.nscat ? "漫散射" : (p.ndiff >= 2 ? "双刃绕射" : (p.ndiff == 1 ? "单刃绕射" : (p.ntrans > 0 ? "墙体穿透" : (p.nref > 0 ? "镜面反射" : "LOS直达"))));
        char row[128];
        snprintf(row, sizeof(row), "#%02d [%s] τ=%.1fns | %.1fdB | %d跳##pr%d", i, tag, p.delay_ns, p.amp_db, std::max(1, p.npts - 1), i);
        if (ImGui::Selectable(row, g_pi_sel_path == i)) g_pi_sel_path = i;
    }
    ImGui::EndChild();

    ImGui::NextColumn();
    ImGui::BeginChild("##PiHopLedger", ImVec2(-1, avail_h), true);
    if (g_probe.n > 0 && g_pi_sel_path >= 0 && g_pi_sel_path < g_probe.n) {
        const PathRec &p = g_probe.p[g_pi_sel_path];
        double lam = 0.299792458 / std::max(0.1, (double)g_cfg.freq_ghz);
        int nsegs = (p.npts >= 2) ? (p.npts - 1) : 1;
        /* 动画: 电磁波逐跳传播矢量图解 */
        {
            ImDrawList *dl = ImGui::GetWindowDrawList();
            ImVec2 p0 = ImGui::GetCursorScreenPos();
            float w = ImGui::GetContentRegionAvail().x, h = S(105.0f);
            dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(10, 16, 28, 240), S(6.0f));
            dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(55, 85, 125, 190), S(6.0f));
            float phase_all = fmodf(g_pi_anim_t * 0.55f, 1.0f) * (float)nsegs;
            int act_hop = std::min(nsegs - 1, (int)phase_all);
            float hop_u = phase_all - (float)act_hop;
            ImVec2 pts2[EM3D_PATH_MAX_PTS];
            for (int k = 0; k <= nsegs && k < EM3D_PATH_MAX_PTS; k++) {
                float fx = p0.x + S(32) + (w - S(64)) * ((float)k / (float)nsegs);
                float fy = (k == 0 || k == nsegs) ? (p0.y + h * 0.68f) : (p0.y + ((k & 1) ? h * 0.28f : h * 0.42f));
                pts2[k] = ImVec2(fx, fy);
            }
            for (int k = 0; k < nsegs; k++) {
                dl->AddLine(pts2[k], pts2[k + 1], k == act_hop ? IM_COL32(56, 220, 255, 255) : IM_COL32(80, 130, 185, 190), k == act_hop ? 2.8f : 1.8f);
                if (k == act_hop) pi_draw_pulse(dl, pts2[k], pts2[k + 1], hop_u, IM_COL32(255, 215, 70, 255));
            }
            for (int k = 0; k <= nsegs; k++) {
                ImU32 ncol = (k == 0) ? IM_COL32(251, 146, 60, 255) : (k == nsegs ? IM_COL32(52, 235, 165, 255) : IM_COL32(168, 85, 247, 255));
                dl->AddCircleFilled(pts2[k], S(7.5f), ncol);
                const char *nl = (k == 0) ? "TX" : (k == nsegs ? "RX" : (p.ndiff ? "绕射棱" : (p.nscat ? "散射面" : (p.ntrans ? "穿透面" : "反射面"))));
                dl->AddText(ImVec2(pts2[k].x - S(14), pts2[k].y + S(10)), ncol, nl);
            }
            dl->AddText(ImVec2(p0.x + S(10), p0.y + S(6)), IM_COL32(215, 235, 255, 240),
                        "电磁波逐跳传播动画 (黄光球 = 当前波前位置，每跳计入球面扩展 + Fresnel/UTD 损耗)");
            ImGui::Dummy(ImVec2(w, h + S(4.0f)));
        }

        double tot_L = 0.0;
        if (ImGui::BeginTable("##HopTbl", 5, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
            ImGui::TableSetupColumn("跳次");
            ImGui::TableSetupColumn("起点 → 终点 (m)");
            ImGui::TableSetupColumn("段长 d_k");
            ImGui::TableSetupColumn("时延 Δτ");
            ImGui::TableSetupColumn("累计相位");
            ImGui::TableHeadersRow();
            for (int h = 0; h < nsegs; h++) {
                V3 a = (p.npts >= 2) ? p.pts[h] : g_cfg.tx;
                V3 b = (p.npts >= 2) ? p.pts[h + 1] : g_probe.rx;
                double d = ln(sb(b, a));
                tot_L += d;
                double ph = fmod(-2.0 * 3.1415926535 * tot_L / lam, 6.2831853);
                ImGui::TableNextRow();
                ImGui::TableNextColumn(); ImGui::Text("Hop %d", h + 1);
                ImGui::TableNextColumn(); ImGui::Text("(%.1f,%.1f,%.1f)→(%.1f,%.1f,%.1f)", a.x, a.y, a.z, b.x, b.y, b.z);
                ImGui::TableNextColumn(); ImGui::Text("%.2f m", d);
                ImGui::TableNextColumn(); ImGui::Text("%.2f ns", d / 0.299792458);
                ImGui::TableNextColumn(); ImGui::Text("%+.2f rad", ph);
            }
            ImGui::EndTable();
        }
        double fspl_tot = 20.0 * log10(4.0 * 3.1415926535 * std::max(0.05, tot_L) / lam);
        double excess = -p.amp_db - fspl_tot + (double)g_cfg.tx_gain + (double)g_cfg.rx_gain;
        ImGui::Spacing();
        ImGui::Text("总路径长度 L = %.2f m | 自由空间损耗 FSPL(L) = %.2f dB", tot_L, fspl_tot);
        ImGui::Text("交互附加损耗 = %+.2f dB | 最终净增益 = %.2f dB | AoD=(%+.1f°,%+.1f°) AoA=(%+.1f°,%+.1f°)",
            excess, p.amp_db, p.aod_az * 57.2958f, p.aod_el * 57.2958f, p.aoa_az * 57.2958f, p.aoa_el * 57.2958f);
    } else {
        ImGui::TextDisabled("当前接收点无到达路径，请先运行 3D 仿真或移动 RX。");
    }
    ImGui::EndChild();
    ImGui::Columns(1);
}

static void draw_pipeline_inspector_workspace() {
    if (g_pi_anim_play) g_pi_anim_t += ImGui::GetIO().DeltaTime * g_pi_anim_speed;
    ImGui::BeginChild("##PipelineInspectorRoot", ImVec2(-1, -1), true);
    /* 全局动画播放控制条 */
    ImGui::PushStyleColor(ImGuiCol_Button, g_pi_anim_play ? ImVec4(0.84f, 0.34f, 0.16f, 1.0f) : ImVec4(0.08f, 0.60f, 0.42f, 1.0f));
    if (ImGui::SmallButton(g_pi_anim_play ? "⏸ 暂停流程动画" : "▶ 播放流程动画")) g_pi_anim_play = !g_pi_anim_play;
    ImGui::PopStyleColor();
    ImGui::SameLine();
    ImGui::SetNextItemWidth(S(110.0f));
    ImGui::SliderFloat("动画倍速", &g_pi_anim_speed, 0.3f, 2.5f, "%.1fx");
    ImGui::SameLine();
    ImGui::TextDisabled("  提示: 所有图形与动画均与当前 3D 场景 + 5G NR 主仿真数据实时同步");
    ImGui::Separator();

    if (ImGui::BeginTabBar("##PiTabs")) {
        if (ImGui::BeginTabItem("① 同步全流程动画 (PSS/SSS + CP双窗 + FFT窗 + 双DM-RS)")) { draw_pi_tab_sync(); ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("② 发端编码 / 旋转环形缓冲RM / 14×N资源格"))              { draw_pi_tab_tx_grid(); ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("③ RAWCE蝶形动画 / NE状态机 / MIMO RML树动画"))          { draw_pi_tab_mimo_ne(); ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("④ LDPC Tanner动画 / HARQ / Polar二叉树动画"))          { draw_pi_tab_decoders(); ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("⑤ 3D射线逐跳动画 & 物理账本 & SAH-BVH"))               { draw_pi_tab_rt3_ledger(); ImGui::EndTabItem(); }
        ImGui::EndTabBar();
    }
    ImGui::EndChild();
}

#endif /* EM3D_PIPELINE_INSPECTOR_HPP */
