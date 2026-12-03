/* pipeline_inspector.hpp — 融合进「② 10关原理推导」的阶段感知 14×N 资源网格标注 + 5G NR / 4G LTE 双制式全算法 60FPS 动画模块
 * 设计原则: 物理与共性算法(3D射线、2D插值框架、Cholesky白化、QR/RML、CSI波束扫描)复用参数化组件;
 *          制式本质差异算法(LTE Type-1帧/Turbo子块交织、63点ZC-PSS、CRS菱形打孔、TM2/TM3/TM4、Turbo双BCJR+QPP、TBCC环绕维特比)单独独立实现。
 */
#ifndef EM3D_PIPELINE_INSPECTOR_HPP
#define EM3D_PIPELINE_INSPECTOR_HPP

#include <math.h>
#include <stdio.h>
#include <algorithm>

static int   g_pi_fft_win_off = 0;     /* 可拖动 FFT 窗口偏移 (-12..+12 样点, 演示 ISI 与相位斜坡) */
static int   g_pi_tanner_step = 0;     /* LDPC Tanner 节点单步消息传递解剖 (0..3) */
static int   g_pi_sel_path    = 0;     /* 3D 射线追踪逐跳物理账本选中的路径索引 */
static int   g_pi_lte_tm      = 2;     /* LTE MIMO 传输模式动画选择: 0=TM2(SFBC), 1=TM3(CDD), 2=TM4(闭环码本) */
static bool  g_pi_anim_play   = true;  /* 全局算法流程动画播放开关 */
static float g_pi_anim_speed  = 1.0f;  /* 动画倍速 (0.3x ~ 2.5x) */
static float g_pi_anim_t      = 0.0f;  /* 累计动画相位时间 (秒) */

/* 辅助: 在线段 a->b 上绘制发光脉冲数据球 (进度 u in [0,1]) */
static void pi_draw_pulse(ImDrawList *dl, ImVec2 a, ImVec2 b, float u, ImU32 col) {
    u = clampf(u, 0.0f, 1.0f);
    ImVec2 p(a.x + (b.x - a.x) * u, a.y + (b.y - a.y) * u);
    dl->AddCircleFilled(p, S(7.0f), (col & 0x00FFFFFFu) | 0x45000000u);
    dl->AddCircleFilled(p, S(3.8f), col);
}

/* ==================== 阶段感知 14 符号 × N PRB 交互资源网格 (NR/LTE 双制式自适应标注) ==================== */
static void draw_stage_re_grid_annotated(int q) {
    static const char *stage_res_title_nr[10] = {
        "5G NR 网格 [第1关 发端]: 蓝=PDSCH | 黄=DM-RS(l=2,11) | 紫=PDCCH | 白闪=当前发射符号",
        "5G NR 网格 [第2关 3D信道]: 按各RB实测|H(f)|着色 | 脉冲青框=当前追踪子载波所在RB",
        "5G NR 网格 [第3关 同步]: 绿框=SSB(127点m-PSS/SSS)中心RB | 黄框=双DM-RS(l=2,11)细同步",
        "5G NR 网格 [第4关 RAWCE]: 黄框=全带DM-RS导频 | 亮青框=当前RB配对FD-CDM2/4解扩导频",
        "5G NR 网格 [第5关 2D CE]: 黄框=DM-RS(l=2,11)导频窗 | 绿框=2D插值目标RE (含插值连线)",
        "5G NR 网格 [第6关 NE白化]: 黄=DM-RS残差提取 | 红框=检出色噪干扰RB | 青=洁净宽带RB",
        "5G NR 网格 [第7关 MIMO]: 蓝=参与MIMO均衡PDSCH RE | 亮青框=当前白化检测子载波RB",
        "5G NR 网格 [第8关 LDPC]: 亮绿=参与解扰/QC-LDPC译码PDSCH RE | 脉冲框=当前审计RE",
        "5G NR 网格 [第9关 HARQ/Polar]: 紫框=PDCCH(l=0,1) Polar盲检RE | 青=HARQ-IR软合并PDSCH",
        "5G NR 网格 [第10关 闭环CSI]: 全带宽扫频高亮=参与SVD/Type I PMI/CQI宽带测量的PRB"
    };
    static const char *stage_res_title_lte[10] = {
        "4G LTE 子帧网格 [第1关 发端]: 固定15kHz | 紫=PCFICH/PDCCH | 黄=CRS(l=0,4,7,11) | 蓝=Turbo PDSCH",
        "4G LTE 子帧网格 [第2关 3D信道]: 按各RB实测|H(f)|着色 | 脉冲青框=当前追踪子载波所在RB",
        "4G LTE 子帧网格 [第3关 同步]: 绿框=SSS(l=5)+ZC-PSS(l=6)中心6RB | 青=PBCH(l=7..10) | 黄=CRS",
        "4G LTE 子帧网格 [第4关 CRS]: 黄框=Port0/1 CRS(l=0,4,7,11) | 4Tx含Port2/3(l=1,8) | 频移v_shift",
        "4G LTE 子帧网格 [第5关 2D CE]: 黄框=4符号CRS(l=0,4,7,11)导频窗 | 绿框=4路菱形插值目标RE",
        "4G LTE 子帧网格 [第6关 CRS-IC/IRC]: 黄=CRS残差提取R_nn | 红框=色噪/邻区CRS碰撞干扰RB",
        "4G LTE 子帧网格 [第7关 TM2/3/4]: 蓝=参与SFBC/CDD/TM4双码字检测PDSCH | 亮青框=当前RB",
        "4G LTE 子帧网格 [第8关 Turbo]: 亮绿=参与解扰/Turbo双RSC迭代译码PDSCH | 脉冲框=审计RE",
        "4G LTE 子帧网格 [第9关 TBCC]: 紫框=PDCCH(l=0,1) TBCC咬尾卷积码盲检 | 青=HARQ软合并PDSCH",
        "4G LTE 子帧网格 [第10关 LTE CSI]: 全带CRS扫频测量=参与Householder码本PMI/4-bit CQI反馈PRB"
    };

    bool is_lte_g = (g_nr.rat_mode == 1 || g_nrcfg.rat_mode == 1);
    int qi = (q >= 0 && q < 10) ? q : 0;

    ImGui::BeginChild("##StageReGrid", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    ImGui::TextColored(is_lte_g ? ImVec4(0.98f, 0.78f, 0.30f, 1.0f) : ImVec4(0.38f, 0.94f, 0.78f, 1.0f),
                       "%s", is_lte_g ? stage_res_title_lte[qi] : stage_res_title_nr[qi]);
    {
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x;
        int nrb = g_nr.n_rb_vis > 0 ? g_nr.n_rb_vis : 12;
        float h = clampf(S(112.0f), S(96.0f), S(140.0f));
        float cw = w / 14.0f, ch = h / (float)nrb;
        float pulse = 0.55f + 0.45f * sinf(g_pi_anim_t * 5.0f);
        int anim_sym = ((int)(g_pi_anim_t * 4.0f)) % 14;
        int anim_rb  = ((int)(g_pi_anim_t * 6.0f)) % nrb;
        int probe_rb = (g_nr.sc_probe.valid && g_nr.sc_probe.rb >= 0 && g_nr.sc_probe.rb < nrb) ? g_nr.sc_probe.rb : (nrb / 2);
        int ssb_lo = std::max(0, nrb / 2 - 2), ssb_hi = std::min(nrb - 1, nrb / 2 + 2);
        int lte_sync_lo = std::max(0, nrb / 2 - 3), lte_sync_hi = std::min(nrb - 1, nrb / 2 + 2);
        bool is_4tx = (g_nrcfg.n_layers >= 4);

        /* 计算第 5 关导频窗覆盖的 RB 区间 */
        int ce_rb_lo = std::max(0, probe_rb - 1), ce_rb_hi = std::min(nrb - 1, probe_rb + 1);
        if (g_nr.ce_w_n > 0) {
            ce_rb_lo = g_nr.ce_w_pil_sc[0] / 12;
            ce_rb_hi = g_nr.ce_w_pil_sc[g_nr.ce_w_n - 1] / 12;
        }

        ImVec2 mp = ImGui::GetIO().MousePos;
        ImVec2 ce_tgt_pos(0, 0);
        for (int s = 0; s < 14; s++) {
            for (int rb = 0; rb < nrb; rb++) {
                float x0 = p0.x + (float)s * cw, y0 = p0.y + (float)(nrb - 1 - rb) * ch;
                bool is_pdcch = (s <= 1);
                bool is_crs01 = is_lte_g && (s == 0 || s == 4 || s == 7 || s == 11);
                bool is_crs23 = is_lte_g && is_4tx && (s == 1 || s == 8);
                bool is_dmrs  = is_lte_g ? (is_crs01 || is_crs23) : (s == 2 || s == 11);
                bool is_intf  = (g_nr.ne_rb_interf[rb] != 0);
                bool is_ssb   = !is_lte_g && (s >= 4 && s <= 7 && rb >= ssb_lo && rb <= ssb_hi);
                bool is_lte_sss = is_lte_g && (s == 5 && rb >= lte_sync_lo && rb <= lte_sync_hi);
                bool is_lte_pss = is_lte_g && (s == 6 && rb >= lte_sync_lo && rb <= lte_sync_hi);
                bool is_lte_pbch = is_lte_g && (s >= 7 && s <= 10 && rb >= lte_sync_lo && rb <= lte_sync_hi);

                /* 决定底色与参与高亮 */
                ImU32 col = is_crs01 ? IM_COL32(232, 168, 24, 195)
                          : is_crs23 ? IM_COL32(235, 128, 38, 190)
                          : is_pdcch ? IM_COL32(130, 68, 195, 165)
                          : is_dmrs  ? IM_COL32(225, 168, 28, 185)
                          : is_intf  ? IM_COL32(205, 58, 58, 175)
                                     : IM_COL32(24, 98, 145, 160);
                bool participating = false;
                ImU32 hi_col = IM_COL32(255, 255, 255, 220);

                if (qi == 0) {
                    participating = (s == anim_sym);
                    hi_col = IM_COL32(255, 255, 255, 180);
                } else if (qi == 1) {
                    int sc_mid = rb * 12 + 6;
                    float hm = (sc_mid < g_nr.n_sc_vis) ? clampf(g_nr.h_true_mag[sc_mid] * 0.65f, 0.15f, 1.0f) : 0.6f;
                    col = IM_COL32((int)(25 + 35 * hm), (int)(70 + 145 * hm), (int)(120 + 125 * hm), 215);
                    if (rb == probe_rb) { participating = true; hi_col = IM_COL32(56, 235, 255, (int)(180 + 75 * pulse)); }
                } else if (qi == 2) {
                    if (is_lte_g) {
                        if (is_lte_pss) { col = IM_COL32(16, 205, 138, 240); participating = true; hi_col = IM_COL32(95, 255, 200, (int)(175 + 80 * pulse)); }
                        else if (is_lte_sss) { col = IM_COL32(34, 168, 235, 235); participating = true; hi_col = IM_COL32(110, 225, 255, (int)(170 + 85 * pulse)); }
                        else if (is_lte_pbch) { col = IM_COL32(95, 118, 215, 190); }
                        else if (is_dmrs) { participating = true; hi_col = IM_COL32(255, 215, 50, (int)(140 + 75 * pulse)); }
                    } else {
                        if (is_ssb) { col = IM_COL32(22, 185, 128, 225); participating = true; hi_col = IM_COL32(80, 255, 195, (int)(170 + 85 * pulse)); }
                        else if (is_dmrs) { participating = true; hi_col = IM_COL32(255, 215, 50, (int)(175 + 80 * pulse)); }
                    }
                } else if (qi == 3) {
                    if (is_dmrs) {
                        participating = true;
                        hi_col = (rb == probe_rb) ? IM_COL32(56, 235, 255, 255) : IM_COL32(255, 205, 45, (int)(150 + 80 * pulse));
                    } else col = IM_COL32(22, 34, 52, 130);
                } else if (qi == 4) {
                    if (is_dmrs && rb >= ce_rb_lo && rb <= ce_rb_hi) {
                        col = IM_COL32(248, 195, 32, 240); participating = true; hi_col = IM_COL32(255, 235, 90, 255);
                    } else if (s == 6 && rb == probe_rb) {
                        col = IM_COL32(24, 215, 145, 245); participating = true; hi_col = IM_COL32(110, 255, 205, 255);
                        ce_tgt_pos = ImVec2(x0 + cw * 0.5f, y0 + ch * 0.5f);
                    } else if (!is_dmrs) col = IM_COL32(22, 36, 56, 135);
                } else if (qi == 5) {
                    if (is_intf) { col = IM_COL32(235, 58, 58, 235); participating = true; hi_col = IM_COL32(255, 110, 110, (int)(160 + 95 * pulse)); }
                    else if (is_dmrs) { participating = true; hi_col = IM_COL32(251, 191, 36, 210); }
                } else if (qi == 6) {
                    if (!is_pdcch && !is_dmrs) {
                        if (rb == probe_rb) { col = IM_COL32(36, 185, 238, 235); participating = true; hi_col = IM_COL32(110, 245, 255, (int)(175 + 80 * pulse)); }
                    } else col = IM_COL32(24, 34, 52, 130);
                } else if (qi == 7) {
                    if (!is_pdcch && !is_dmrs) {
                        col = is_lte_g ? IM_COL32(168, 128, 28, 205) : IM_COL32(20, 148, 118, 205);
                        if (rb == probe_rb && s == 3) { participating = true; hi_col = IM_COL32(110, 255, 195, 255); }
                    } else col = IM_COL32(24, 34, 52, 130);
                } else if (qi == 8) {
                    if (is_pdcch) { col = IM_COL32(175, 85, 248, 235); participating = true; hi_col = IM_COL32(220, 150, 255, (int)(170 + 85 * pulse)); }
                    else if (!is_dmrs) { col = IM_COL32(24, 135, 165, 190); }
                } else if (qi == 9) {
                    if (rb == anim_rb) { participating = true; hi_col = IM_COL32(56, 235, 255, 235); }
                }

                dl->AddRectFilled(ImVec2(x0 + 0.7f, y0 + 0.7f), ImVec2(x0 + cw - 0.7f, y0 + ch - 0.7f), col, 1.5f);
                if (participating)
                    dl->AddRect(ImVec2(x0 + 0.5f, y0 + 0.5f), ImVec2(x0 + cw - 0.5f, y0 + ch - 0.5f), hi_col, 1.5f, 0, 1.6f);

                if (mp.x >= x0 && mp.x <= x0 + cw && mp.y >= y0 && mp.y <= y0 + ch) {
                    dl->AddRect(ImVec2(x0, y0), ImVec2(x0 + cw, y0 + ch), IM_COL32(255, 255, 255, 255), 1.5f, 0, 2.0f);
                    const char *role = "PDSCH 数据 RE";
                    if (is_lte_g) {
                        if (qi == 2 && is_lte_pss) role = "4G LTE PSS (63点 Zadoff-Chu, l=6)";
                        else if (qi == 2 && is_lte_sss) role = "4G LTE SSS (双31点 m-序列, l=5)";
                        else if (qi == 2 && is_lte_pbch) role = "4G LTE PBCH 广播信道 (MIB, l=7..10)";
                        else if (is_crs01) role = "4G LTE CRS Port 0/1 (TS 36.211 l=0,4,7,11)";
                        else if (is_crs23) role = "4G LTE CRS Port 2/3 (4Tx 附加导频 l=1,8)";
                        else if (is_pdcch) role = "4G LTE PCFICH/PHICH/PDCCH (TBCC 咬尾卷积码)";
                        else if (is_intf)  role = "4G LTE PDSCH (受邻区色噪/CRS碰撞干扰 RB)";
                        else role = "4G LTE PDSCH 数据 RE (1/3 Turbo 码)";
                    } else {
                        if (is_pdcch) role = "5G NR PDCCH 控制信道 (Polar 码)";
                        else if (is_dmrs) role = "5G NR DM-RS 导频 (l=2,11, FD-CDM2/4)";
                        else if (qi == 2 && is_ssb) role = "5G NR SSB 同步块 (127点 m-PSS/SSS)";
                        else if (is_intf) role = "5G NR PDSCH 数据 (受色噪干扰 RB)";
                        else role = "5G NR PDSCH 数据 RE (QC-LDPC)";
                    }
                    int sc_mid = rb * 12 + 6;
                    float hmag = (sc_mid < g_nr.n_sc_vis) ? g_nr.h_true_mag[sc_mid] : 1.0f;
                    float sinr = (sc_mid < g_nr.n_sc_vis) ? g_nr.sc_sinr_db[sc_mid] : (float)g_nr.post_sinr_db;
                    ImGui::SetTooltip("符号 l=%d | PRB=%d (子载波 %d..%d) | 制式=%s\n资源角色: %s\n实测 |H|=%.3f | 局部SINR=%+.1f dB | RB噪声=%.1f dB",
                                      s, rb, rb*12, rb*12+11, is_lte_g ? "4G LTE (15kHz)" : "5G NR", role, hmag, sinr, g_nr.ne_rb_var[rb]);
                }
            }
        }
        /* 第 5 关 2D CE 动画: NR 从 l=2,11 两符号流出; LTE 从 l=0,4,7,11 四符号 CRS 同时流出 */
        if (qi == 4 && ce_tgt_pos.x > 0.0f) {
            float u = fmodf(g_pi_anim_t * 0.85f, 1.0f);
            static const int nr_psyms[2]  = { 2, 11 };
            static const int lte_psyms[4] = { 0, 4, 7, 11 };
            int np = is_lte_g ? 4 : 2;
            const int *ps = is_lte_g ? lte_psyms : nr_psyms;
            for (int i = 0; i < np; i++) {
                ImVec2 src(p0.x + ((float)ps[i] + 0.5f) * cw, p0.y + ((float)(nrb - 1 - probe_rb) + 0.5f) * ch);
                dl->AddLine(src, ce_tgt_pos, IM_COL32(255, 220, 60, 200), 1.6f);
                pi_draw_pulse(dl, src, ce_tgt_pos, u, IM_COL32(100, 255, 190, 255));
            }
        }
        ImGui::Dummy(ImVec2(w, h + S(2.0f)));
    }
    ImGui::EndChild();
}

/* ==================== 共性/参数化动画辅助 (NR 与 LTE 复用) ==================== */

/* 共用 Q2: 3D 射线逐跳波前动画 (物理定律通用，区分 LTE/NR CP 裕量标注) */
static void pi_anim_ray_trace_hop(bool is_lte) {
    ImGui::BeginChild("##AnimQ2", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    float bvh_est = (g_sc.ntri > 1) ? (2.2f * log2f((float)g_sc.ntri) + 4.0f) : 1.0f;
    float bvh_spd = (float)g_sc.ntri / std::max(1.0f, bvh_est);
    if (is_lte)
        ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.30f, 1.0f),
            "▶ [LTE 复用] 3D 射线逐跳波前 & SAH-BVH (15kHz Normal CP=4.69μs | 加速≈%.1f×)", bvh_spd);
    else
        ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f),
            "▶ 3D 射线逐跳波前动画 & SAH-BVH (面=%d, 节点=%d, 加速≈%.1f×)", g_sc.ntri, g_sc.nbvh, bvh_spd);
    if (g_probe.n > 0) {
        if (g_pi_sel_path >= g_probe.n) g_pi_sel_path = 0;
        ImGui::SetNextItemWidth(clampf(ImGui::GetContentRegionAvail().x * 0.65f, S(140.0f), S(280.0f)));
        ImGui::SliderInt("选择查看路径 #", &g_pi_sel_path, 0, g_probe.n - 1);
        const PathRec &p = g_probe.p[g_pi_sel_path];
        int nsegs = (p.npts >= 2) ? (p.npts - 1) : 1;
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x, h = S(86.0f);
        dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(10, 16, 28, 235), S(5.0f));
        float phase_all = fmodf(g_pi_anim_t * 0.55f, 1.0f) * (float)nsegs;
        int act_hop = std::min(nsegs - 1, (int)phase_all);
        float hop_u = phase_all - (float)act_hop;
        ImVec2 pts2[EM3D_PATH_MAX_PTS];
        for (int k = 0; k <= nsegs && k < EM3D_PATH_MAX_PTS; k++) {
            float fx = p0.x + S(28) + (w - S(56)) * ((float)k / (float)nsegs);
            float fy = (k == 0 || k == nsegs) ? (p0.y + h * 0.66f) : (p0.y + ((k & 1) ? h * 0.28f : h * 0.42f));
            pts2[k] = ImVec2(fx, fy);
        }
        for (int k = 0; k < nsegs; k++) {
            dl->AddLine(pts2[k], pts2[k + 1], k == act_hop ? IM_COL32(56, 220, 255, 255) : IM_COL32(80, 130, 185, 190), k == act_hop ? 2.6f : 1.6f);
            if (k == act_hop) pi_draw_pulse(dl, pts2[k], pts2[k + 1], hop_u, IM_COL32(255, 215, 70, 255));
        }
        for (int k = 0; k <= nsegs; k++) {
            ImU32 nc = (k == 0) ? IM_COL32(251, 146, 60, 255) : (k == nsegs ? IM_COL32(52, 235, 165, 255) : IM_COL32(168, 85, 247, 255));
            dl->AddCircleFilled(pts2[k], S(6.5f), nc);
            const char *nl = (k == 0) ? (is_lte ? "eNB" : "gNB") : (k == nsegs ? "UE" : (p.ndiff ? "绕射棱" : (p.nscat ? "散射面" : (p.ntrans ? "穿透面" : "反射面"))));
            dl->AddText(ImVec2(pts2[k].x - S(14), pts2[k].y + S(8)), nc, nl);
        }
        char lb[160];
        snprintf(lb, sizeof(lb), "路径#%d: 反射=%d 透射=%d 绕射=%d 散射=%d | τ=%.1fns (CP裕量=%s) | 净增益=%.1fdB",
                 g_pi_sel_path, p.nref, p.ntrans, p.ndiff, p.nscat, p.delay_ns,
                 (p.delay_ns < (is_lte ? 4690.0f : 2340.0f)) ? "安全" : "超CP!", p.amp_db);
        dl->AddText(ImVec2(p0.x + S(8), p0.y + S(4)), IM_COL32(215, 235, 255, 240), lb);
        ImGui::Dummy(ImVec2(w, h + S(2.0f)));
    }
    ImGui::EndChild();
}

/* 参数化 Q5: 2D 信道估计插值动画 (LTE=4符号CRS Comb-6双级菱形插值; NR=2符号DM-RS Comb-2 12-Tap Wiener) */
static void pi_anim_2d_ce(bool is_lte) {
    ImGui::BeginChild("##AnimQ5", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    ImGui::TextColored(is_lte ? ImVec4(0.98f, 0.80f, 0.30f, 1.0f) : ImVec4(0.35f, 0.92f, 0.82f, 1.0f),
        is_lte ? "▶ LTE CRS 4符号双级 2D 菱形插值动画 (先频域6-SC→再时域l=0,4,7,11 | CE NMSE=%.2f dB)"
               : "▶ 5G NR 2D Wiener 12-Tap 分离插值动画 (Comb-2频域去噪→双DM-RS时域内插 | NMSE=%.2f dB)",
        g_nr.ce_mse_db);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    float w = ImGui::GetContentRegionAvail().x, h = S(96.0f);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(12, 18, 30, 235), S(5.0f));
    float ph = fmodf(g_pi_anim_t * 0.65f, 2.0f); /* 0..1 频域阶段, 1..2 时域阶段 */
    bool stage_time = (ph >= 1.0f);
    float u = stage_time ? (ph - 1.0f) : ph;

    /* 左侧: 频域滤波节点; 右侧: 时域符号内插节点 */
    float lx0 = p0.x + S(14), lx1 = p0.x + w * 0.46f;
    float rx0 = p0.x + w * 0.54f, rx1 = p0.x + w - S(14);
    float ym = p0.y + h * 0.56f;
    dl->AddText(ImVec2(lx0, p0.y + S(4)), !stage_time ? IM_COL32(251, 215, 80, 255) : IM_COL32(150, 175, 200, 200),
                is_lte ? "① 频域 Comb-6 CRS 插值 (每6 SC)" : "① 频域 Comb-2 12-Tap Wiener");
    dl->AddText(ImVec2(rx0, p0.y + S(4)), stage_time ? IM_COL32(80, 245, 195, 255) : IM_COL32(150, 175, 200, 200),
                is_lte ? "② 时域 4-CRS (l=0,4,7,11) 内插" : "② 时域双 DM-RS (l=2,11) 内插");

    /* 频域导频点与目标点 */
    int nfp = is_lte ? 4 : 6;
    ImVec2 ftgt(0.5f * (lx0 + lx1), ym + S(16));
    for (int i = 0; i < nfp; i++) {
        float px = lx0 + S(12) + (lx1 - lx0 - S(24)) * ((float)i / (float)(nfp - 1));
        ImVec2 pn(px, ym - S(12));
        dl->AddLine(pn, ftgt, !stage_time ? IM_COL32(251, 191, 36, 215) : IM_COL32(90, 115, 145, 130), 1.5f);
        if (!stage_time) pi_draw_pulse(dl, pn, ftgt, u, IM_COL32(255, 225, 85, 255));
        dl->AddCircleFilled(pn, S(5.5f), IM_COL32(251, 191, 36, 240));
    }
    dl->AddCircleFilled(ftgt, S(6.5f), IM_COL32(56, 189, 248, 245));

    /* 时域导频符号与数据符号 */
    static const int lte_ts[4] = { 0, 4, 7, 11 };
    static const int nr_ts[2]  = { 2, 11 };
    int ntp = is_lte ? 4 : 2;
    const int *ts = is_lte ? lte_ts : nr_ts;
    ImVec2 ttgt(rx0 + (rx1 - rx0) * (6.0f / 13.0f), ym + S(16));
    for (int i = 0; i < ntp; i++) {
        float px = rx0 + S(10) + (rx1 - rx0 - S(20)) * ((float)ts[i] / 13.0f);
        ImVec2 pn(px, ym - S(12));
        dl->AddLine(pn, ttgt, stage_time ? IM_COL32(52, 235, 165, 225) : IM_COL32(90, 115, 145, 130), 1.6f);
        if (stage_time) pi_draw_pulse(dl, pn, ttgt, u, IM_COL32(80, 255, 195, 255));
        dl->AddCircleFilled(pn, S(6.0f), IM_COL32(251, 191, 36, 245));
        char sl[8]; snprintf(sl, sizeof(sl), "l=%d", ts[i]);
        dl->AddText(ImVec2(px - S(10), ym - S(28)), IM_COL32(251, 215, 110, 235), sl);
    }
    dl->AddCircleFilled(ttgt, S(7.0f), IM_COL32(52, 235, 165, 255));
    dl->AddText(ImVec2(ttgt.x - S(12), ttgt.y + S(7)), IM_COL32(120, 255, 210, 245), "H_est");
    ImGui::Dummy(ImVec2(w, h + S(2.0f)));
    ImGui::EndChild();
}

/* 复用 Q6: 残差 R_nn + Cholesky L^-1 空间白化动画 (LTE=CRS残差+CRS-IC; NR=DM-RS残差+Fused NE) */
static void pi_anim_ne_cholesky(bool is_lte) {
    ImGui::BeginChild("##AnimQ6", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    int n_ir = 0;
    for (int r = 0; r < (g_nr.n_rb_vis > 0 ? g_nr.n_rb_vis : 12) && r < 24; r++)
        if (g_nr.ne_rb_interf[r] != 0) n_ir++;
    int nrx_q6 = g_nrcfg.n_rx;
    ImGui::TextColored(ImVec4(0.98f, 0.55f, 0.45f, 1.0f),
        is_lte ? "▶ [LTE %dRx] CRS 残差 %d×%d R_nn + CRS-IC & Cholesky 白化 (受扰RB=%d, 可零陷%d干扰)"
               : "▶ [%dRx] Fused NE 残差 %d×%d R_nn + Cholesky L^-1 白化 (受扰RB=%d, 可零陷%d干扰)",
        nrx_q6, nrx_q6, nrx_q6, n_ir, std::max(0, nrx_q6 - 1));
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    float w = ImGui::GetContentRegionAvail().x, h = S(88.0f);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(12, 18, 30, 235), S(5.0f));
    float morph = 0.5f - 0.5f * cosf(g_pi_anim_t * 2.2f);
    ImVec2 c1(p0.x + w * 0.22f, p0.y + h * 0.54f), c2(p0.x + w * 0.78f, p0.y + h * 0.54f);
    float r0 = S(22.0f);
    /* 左: 有色干扰倾斜椭圆; 右: 经 L^-1 实时变形为正圆 */
    for (int k = 0; k < 2; k++) {
        ImVec2 cc = (k == 0) ? c1 : c2;
        float t = (k == 0) ? 0.0f : morph;
        float a = r0 * (1.55f - 0.55f * t), b = r0 * (0.48f + 0.52f * t);
        float rot = 0.62f * (1.0f - t);
        ImVec2 pts[33];
        for (int i = 0; i <= 32; i++) {
            float th = 6.2831853f * (float)i / 32.0f;
            float ex = a * cosf(th), ey = b * sinf(th);
            pts[i] = ImVec2(cc.x + ex * cosf(rot) - ey * sinf(rot), cc.y + ex * sinf(rot) + ey * cosf(rot));
        }
        ImU32 ec = (k == 0) ? IM_COL32(248, 113, 113, 235) : IM_COL32(52, 235, 165, 240);
        dl->AddPolyline(pts, 33, ec, 0, 2.2f);
    }
    ImVec2 mid_a(c1.x + S(38), c1.y), mid_b(c2.x - S(38), c2.y);
    dl->AddLine(mid_a, mid_b, IM_COL32(56, 189, 248, 220), 2.0f);
    pi_draw_pulse(dl, mid_a, mid_b, fmodf(g_pi_anim_t * 0.85f, 1.0f), IM_COL32(251, 215, 70, 255));
    dl->AddText(ImVec2(p0.x + w * 0.42f, c1.y - S(22)), IM_COL32(110, 225, 255, 255), "左乘 L^-1");
    dl->AddText(ImVec2(c1.x - S(36), p0.y + S(4)), IM_COL32(252, 130, 130, 245), is_lte ? "邻区CRS色噪椭圆" : "有色干扰 R_nn");
    dl->AddText(ImVec2(c2.x - S(36), p0.y + S(4)), IM_COL32(95, 245, 190, 245), "白化后 σ²I 正圆");
    ImGui::Dummy(ImVec2(w, h + S(2.0f)));
    ImGui::EndChild();
}

/* 复用核心: Givens QR + RML 球形树搜索剪枝动画 (NR Q7 与 LTE TM4 共用) */
static void pi_anim_mimo_rml_tree(bool is_lte_tm4) {
    ImGui::TextColored(ImVec4(0.32f, 0.94f, 0.72f, 1.0f),
        is_lte_tm4 ? "▶ LTE TM4 [%d×%d MIMO] 双码字 (CW0+CW1) Givens QR + RML 球形树搜索与剪枝"
                   : "▶ 5G NR [%d×%d MIMO] Givens QR + RML 球形树搜索遍历与剪枝动画",
        g_nrcfg.n_rx, g_nrcfg.n_layers);
    MimoTeachCalc mc; compute_mimo_teach(mc);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    float w = ImGui::GetContentRegionAvail().x, h = S(114.0f);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(12, 18, 30, 235), S(5.0f));
    ImVec2 root(p0.x + w * 0.5f, p0.y + S(16.0f));
    float y1 = p0.y + h * 0.46f, y0 = p0.y + h * 0.80f;
    int cur_k = ((int)(g_pi_anim_t * 1.1f)) & 3;
    float sub_u = fmodf(g_pi_anim_t * 1.1f, 1.0f);
    dl->AddCircleFilled(root, S(8.5f), IM_COL32(56, 189, 248, 240));
    float best_d = mc.cand_dtot[mc.best_idx], thr = best_d * 2.2f + 0.8f;
    for (int k = 0; k < 4; k++) {
        float xk = p0.x + w * (0.14f + 0.24f * (float)k);
        bool is_best = (k == mc.best_idx), pruned = (mc.cand_dtot[k] > thr && !is_best), act = (k == cur_k);
        ImU32 col = is_best ? IM_COL32(52, 235, 165, 255) : (pruned ? IM_COL32(110, 125, 145, 150) : IM_COL32(251, 191, 36, 225));
        ImVec2 n1(xk, y1), n0(xk, y0);
        dl->AddLine(root, n1, col, (is_best || act) ? 2.4f : 1.3f);
        if (act && sub_u < 0.5f) pi_draw_pulse(dl, root, n1, sub_u * 2.0f, IM_COL32(255, 240, 120, 255));
        dl->AddCircleFilled(n1, act ? S(8.0f) : S(6.5f), col);
        if (!pruned) {
            dl->AddLine(n1, n0, col, (is_best || act) ? 2.4f : 1.3f);
            if (act && sub_u >= 0.5f) pi_draw_pulse(dl, n1, n0, (sub_u - 0.5f) * 2.0f, IM_COL32(100, 255, 200, 255));
            dl->AddCircleFilled(n0, S(6.5f), col);
            char b0[32]; snprintf(b0, sizeof(b0), "%.2f%s", mc.cand_dtot[k], is_best ? "★" : "");
            dl->AddText(ImVec2(xk - S(16), y0 + S(7)), col, b0);
        } else {
            dl->AddText(ImVec2(xk - S(18), y1 + S(9)), IM_COL32(248, 113, 113, 240), "✂剪枝");
        }
    }
    ImGui::Dummy(ImVec2(w, h + S(2.0f)));
}

/* 参数化 Q10: 闭环 CSI / PMI 码本波束扫描动画 (LTE Householder 码本 vs NR Type I 码本) */
static void pi_anim_csi_pmi(bool is_lte) {
    ImGui::BeginChild("##AnimQ10", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    int n_cb = (is_lte && g_nrcfg.n_layers >= 4) ? 16 : 4;
    ImGui::TextColored(is_lte ? ImVec4(0.98f, 0.80f, 0.30f, 1.0f) : ImVec4(0.35f, 0.92f, 0.82f, 1.0f),
        is_lte ? "▶ LTE TS 36.211 %s码本 PMI 波束扫描 & 4-bit CQI 反馈 (RI=%d, CQI=%d)"
               : "▶ 5G NR Type I 单面板码本 PMI 波束扫描 & 256QAM CQI 反馈 (RI=%d, CQI=%d)",
        is_lte ? (n_cb == 16 ? "4Tx Householder 16阶" : "2Tx 4阶") : "",
        g_nr.csi_ri, g_nr.csi_cqi);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    float w = ImGui::GetContentRegionAvail().x, h = S(92.0f);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(12, 18, 30, 235), S(5.0f));
    ImVec2 orig(p0.x + w * 0.24f, p0.y + h * 0.82f);
    float rad = S(58.0f);
    int cur_i = ((int)(g_pi_anim_t * 2.2f)) % n_cb;
    int best_i = g_nr.csi_pmi % n_cb;
    for (int i = 0; i < n_cb; i++) {
        float ang = -3.1415926f * (0.12f + 0.76f * ((float)i / (float)std::max(1, n_cb - 1)));
        ImVec2 tip(orig.x + cosf(ang) * rad, orig.y + sinf(ang) * rad);
        bool is_b = (i == best_i), is_c = (i == cur_i);
        ImU32 col = is_b ? IM_COL32(52, 235, 165, 255) : (is_c ? IM_COL32(251, 191, 36, 240) : IM_COL32(70, 105, 145, 120));
        dl->AddLine(orig, tip, col, (is_b || is_c) ? 2.4f : 1.1f);
        if (is_c) pi_draw_pulse(dl, orig, tip, fmodf(g_pi_anim_t * 2.2f, 1.0f), IM_COL32(255, 230, 90, 255));
    }
    dl->AddCircleFilled(orig, S(6.0f), IM_COL32(56, 189, 248, 255));
    char info[180];
    snprintf(info, sizeof(info), "%s\n当前轮询: W_%d  |  最优反馈: PMI=%d★\n秩指示 RI=%d  |  CQI=%d (推荐MCS=%d)",
             is_lte ? (n_cb == 16 ? "W_n = I - 2·u_n·u_n^H / ||u_n||²" : "TS 36.211 Table 6.3.4.2.3-1")
                    : "TS 38.214 Type I Single-Panel",
             cur_i, best_i, g_nr.csi_ri, g_nr.csi_cqi, g_nr.csi_rec_mcs);
    dl->AddText(ImVec2(p0.x + w * 0.48f, p0.y + S(14)), IM_COL32(215, 235, 255, 245), info);
    ImGui::Dummy(ImVec2(w, h + S(2.0f)));
    ImGui::EndChild();
}

/* ==================== 4G LTE 专属独立算法动画 (与 5G NR 本质不同，单独实现) ==================== */

/* LTE 专属 Q1: Type-1 10ms FDD 无线帧 (10×1ms 子帧) + 1/3 码率 Turbo 3路子块交织环形缓冲动画 */
static void pi_anim_lte_q1_frame_turbo() {
    ImGui::BeginChild("##AnimLTEQ1", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.30f, 1.0f),
        "▶ [LTE 专属] Type-1 10ms 无线帧 (固定15kHz) & Turbo 3路子块交织环形缓冲 (TS 36.212)");
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    float w = ImGui::GetContentRegionAvail().x, h = S(142.0f);
    /* 顶部: 10个 1ms 子帧 (SF0..SF9), 高亮 SF0/SF5 (PSS/SSS) + 当前扫过子帧 */
    float bh = S(24.0f), sfw = w / 10.0f;
    int cur_sf = ((int)(g_pi_anim_t * 2.5f)) % 10;
    for (int sf = 0; sf < 10; sf++) {
        float x = p0.x + sf * sfw;
        bool has_sync = (sf == 0 || sf == 5);
        ImU32 c = (sf == cur_sf) ? IM_COL32(56, 215, 255, 235)
                : has_sync ? IM_COL32(22, 168, 118, 210) : IM_COL32(36, 68, 112, 200);
        dl->AddRectFilled(ImVec2(x + 1, p0.y), ImVec2(x + sfw - 1, p0.y + bh), c, S(3));
        char sfl[12]; snprintf(sfl, sizeof(sfl), has_sync ? "SF%d*" : "SF%d", sf);
        dl->AddText(ImVec2(x + S(4), p0.y + S(4)), IM_COL32(255, 255, 255, 245), sfl);
    }
    /* 下左: Turbo 3路子块交织 (Sys d0 + P1 d1 + P2 d2) 流向环形缓冲 */
    float y_mid = p0.y + bh + S(14);
    const char *st_n[3] = { "d(0) 系统位", "d(1) RSC1校验", "d(2) RSC2校验" };
    ImU32 st_c[3] = { IM_COL32(52, 211, 153, 225), IM_COL32(251, 191, 36, 225), IM_COL32(56, 189, 248, 225) };
    ImVec2 cb_c(p0.x + w * 0.56f, p0.y + bh + (h - bh) * 0.54f);
    float R = std::min(w * 0.14f, (h - bh) * 0.36f);
    float u = fmodf(g_pi_anim_t * 0.75f, 1.0f);
    for (int k = 0; k < 3; k++) {
        float yk = y_mid + k * S(32);
        ImVec2 box_r(p0.x + w * 0.30f, yk + S(10));
        dl->AddRectFilled(ImVec2(p0.x + S(4), yk), ImVec2(box_r.x, yk + S(20)), st_c[k], S(3));
        dl->AddText(ImVec2(p0.x + S(8), yk + S(3)), IM_COL32(10, 18, 28, 255), st_n[k]);
        dl->AddLine(box_r, ImVec2(cb_c.x - R, cb_c.y), st_c[k], 1.6f);
        pi_draw_pulse(dl, box_r, ImVec2(cb_c.x - R, cb_c.y), u, st_c[k]);
    }
    /* 下中: 32列子块交织虚拟环形缓冲旋转读指针 */
    dl->AddCircle(cb_c, R, IM_COL32(60, 88, 128, 220), 40, S(6.5f));
    static const int rv_seq[4] = { 0, 2, 3, 1 };
    ImU32 rvc[4] = { IM_COL32(52,211,153,255), IM_COL32(248,113,113,255), IM_COL32(56,189,248,255), IM_COL32(251,191,36,255) };
    int cur_rv = rv_seq[((int)(g_pi_anim_t * 0.5f)) & 3];
    float a0 = -1.5707963f + 6.2831853f * (0.25f * (float)cur_rv);
    float arc = 6.2831853f * 0.36f * fmodf(g_pi_anim_t * 0.5f, 1.0f);
    ImVec2 hd(cb_c.x + cosf(a0 + arc) * R, cb_c.y + sinf(a0 + arc) * R);
    dl->AddLine(cb_c, hd, rvc[cur_rv], 2.2f);
    dl->AddCircleFilled(hd, S(5.0f), IM_COL32(255, 255, 255, 255));
    char lb[160];
    snprintf(lb, sizeof(lb), "Turbo 1/3 码率环形缓冲\n当前读指针: RV%d\nNormal CP: l0=160, l1..6=144\nSF0/SF5 携带 PSS/SSS*", cur_rv);
    dl->AddText(ImVec2(p0.x + w * 0.72f, y_mid + S(6)), IM_COL32(215, 232, 250, 245), lb);
    ImGui::Dummy(ImVec2(w, h));
    ImGui::EndChild();
}

/* LTE 专属 Q3: 63点 Zadoff-Chu 复平面单位圆相位轨迹 + 3根序列相关柱 + FDD SSS(l=5)/PSS(l=6) 同步 */
static void pi_anim_lte_q3_zc_pss() {
    ImGui::BeginChild("##AnimLTEQ3", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    ImGui::TextColored(g_nr.pci_ok ? ImVec4(0.32f, 0.96f, 0.62f, 1.0f) : ImVec4(0.98f, 0.45f, 0.45f, 1.0f),
        "▶ [LTE 专属] 63点 Zadoff-Chu PSS 复平面相位 & PCI=%d (N2=%d, N1=%d) [%s]",
        g_nr.pci_est, g_nr.pss_nid2_est, g_nr.sss_nid1_est, g_nr.pci_ok ? "锁定" : "失锁");
    ImGui::SetNextItemWidth(clampf(ImGui::GetContentRegionAvail().x * 0.50f, S(110.0f), S(210.0f)));
    ImGui::SliderInt("FFT 窗偏置 Δn", &g_pi_fft_win_off, -12, 12);
    ImGui::SameLine();
    bool isi_safe = (g_pi_fft_win_off >= -10 && g_pi_fft_win_off <= 0);
    ImGui::TextColored(isi_safe ? ImVec4(0.30f, 0.96f, 0.62f, 1.0f) : ImVec4(0.98f, 0.42f, 0.42f, 1.0f),
        isi_safe ? "✓ 4.69μs Normal CP 无ISI" : "✗ 踩入ISI!");
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    float w = ImGui::GetContentRegionAvail().x, h = S(116.0f);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(12, 18, 30, 235), S(5.0f));

    /* 左侧: Zadoff-Chu 复平面单位圆 CAZAC 恒包络轨迹 (u=25/29/34) */
    static const int zc_roots[3] = { 25, 29, 34 };
    int u_idx = (g_nr.pss_nid2_est >= 0 && g_nr.pss_nid2_est < 3) ? g_nr.pss_nid2_est : 0;
    int u_root = zc_roots[u_idx];
    ImVec2 uc(p0.x + w * 0.20f, p0.y + h * 0.56f);
    float ur = S(38.0f);
    dl->AddCircle(uc, ur, IM_COL32(55, 85, 125, 190), 40, 1.4f);
    dl->AddLine(ImVec2(uc.x - ur - S(4), uc.y), ImVec2(uc.x + ur + S(4), uc.y), IM_COL32(60, 80, 110, 120));
    dl->AddLine(ImVec2(uc.x, uc.y - ur - S(4)), ImVec2(uc.x, uc.y + ur + S(4)), IM_COL32(60, 80, 110, 120));
    int n_cur = ((int)(g_pi_anim_t * 14.0f)) % 62;
    for (int k = 0; k < 10; k++) {
        int n = (n_cur - k + 62) % 62;
        int nn = (n < 31) ? n : (n + 1);
        float ang = -3.1415926f * (float)u_root * (float)(nn * (nn + 1)) / 63.0f;
        ImVec2 pt(uc.x + cosf(ang) * ur, uc.y + sinf(ang) * ur);
        int al = 255 - k * 22;
        if (k == 0) {
            dl->AddLine(uc, pt, IM_COL32(52, 235, 165, 240), 2.0f);
            dl->AddCircleFilled(pt, S(5.5f), IM_COL32(255, 235, 90, 255));
        } else {
            dl->AddCircleFilled(pt, S(3.2f), IM_COL32(56, 200, 248, al));
        }
    }
    char zlb[48]; snprintf(zlb, sizeof(zlb), "ZC u=%d (n=%d)", u_root, n_cur);
    dl->AddText(ImVec2(p0.x + S(8), p0.y + S(4)), IM_COL32(100, 245, 195, 250), zlb);

    /* 右侧上: 3 根序列 (u=25, 29, 34) 实时相关峰柱状图 */
    float bx0 = p0.x + w * 0.42f, bw = w * 0.54f;
    dl->AddText(ImVec2(bx0, p0.y + S(4)), IM_COL32(251, 215, 100, 245), "3 根序列 ZC-PSS 匹配滤波相关峰:");
    for (int i = 0; i < 3; i++) {
        float y = p0.y + S(22) + i * S(18);
        float cval = clampf((float)g_nr.pss_corr[i], 0.05f, 1.0f);
        bool win = (i == u_idx);
        dl->AddRectFilled(ImVec2(bx0, y), ImVec2(bx0 + bw * 0.65f, y + S(13)), IM_COL32(24, 38, 58, 220), S(2));
        dl->AddRectFilled(ImVec2(bx0, y), ImVec2(bx0 + bw * 0.65f * cval, y + S(13)),
                          win ? IM_COL32(52, 235, 165, 240) : IM_COL32(85, 135, 185, 200), S(2));
        char cl[40]; snprintf(cl, sizeof(cl), "u=%d: %.2f%s", zc_roots[i], g_nr.pss_corr[i], win ? "★" : "");
        dl->AddText(ImVec2(bx0 + bw * 0.68f, y), win ? IM_COL32(95, 255, 195, 255) : IM_COL32(190, 210, 235, 220), cl);
    }
    /* 右侧下: FDD Slot0 SSS(l=5) → PSS(l=6) 锁定条 */
    float sy = p0.y + S(82);
    float sw = bw / 7.0f;
    for (int s = 0; s < 7; s++) {
        float sx = bx0 + s * sw;
        ImU32 sc = (s == 5) ? IM_COL32(34, 168, 235, 230) : (s == 6 ? IM_COL32(16, 205, 138, 240) : IM_COL32(35, 52, 78, 190));
        dl->AddRectFilled(ImVec2(sx + 1, sy), ImVec2(sx + sw - 1, sy + S(22)), sc, S(2));
        dl->AddText(ImVec2(sx + S(3), sy + S(4)), IM_COL32(255, 255, 255, 240), (s == 5) ? "SSS" : (s == 6 ? "PSS" : "l"));
    }
    pi_draw_pulse(dl, ImVec2(bx0 + 6.5f * sw, sy + S(11)), ImVec2(bx0 + 5.5f * sw, sy + S(11)), fmodf(g_pi_anim_t * 0.9f, 1.0f), IM_COL32(255, 235, 90, 255));
    ImGui::Dummy(ImVec2(w, h + S(2.0f)));
    ImGui::EndChild();
}

/* LTE 专属 Q4: 1 PRB (14×12) CRS 菱形时频图样 + 频移 v_shift = PCI mod 6 + 端口正交 DTX 打孔动画 */
static void pi_anim_lte_q4_crs_grid() {
    ImGui::BeginChild("##AnimLTEQ4", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    int v_shift = g_nr.pci_est % 6;
    bool is_4tx = (g_nrcfg.n_layers >= 4);
    int n_ports = is_4tx ? 4 : (g_nrcfg.n_layers >= 2 ? 2 : 1);
    int act_port = ((int)(g_pi_anim_t * 0.8f)) % n_ports;
    ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.30f, 1.0f),
        "▶ [LTE 专属] 1 PRB CRS 菱形图样 (v_shift=%d, 当前高亮发射端口=Port %d, 其他端口该RE静默DTX)",
        v_shift, act_port);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    float w = ImGui::GetContentRegionAvail().x, h = S(106.0f);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(12, 18, 30, 235), S(5.0f));
    float gw = w * 0.66f, cw = gw / 14.0f, ch = (h - S(10)) / 12.0f;
    float gx0 = p0.x + S(6), gy0 = p0.y + S(5);
    float pulse = 0.55f + 0.45f * sinf(g_pi_anim_t * 6.0f);
    for (int s = 0; s < 14; s++) {
        for (int k = 0; k < 12; k++) {
            float x0 = gx0 + s * cw, y0 = gy0 + (11 - k) * ch;
            int owner = -1;
            /* TS 36.211 §6.10.1.2 精确 CRS 映射 */
            if (s == 0 || s == 7) {
                if ((k - v_shift + 12) % 6 == 0) owner = 0;
                else if ((k - (3 + v_shift) + 12) % 6 == 0 && n_ports >= 2) owner = 1;
            } else if (s == 4 || s == 11) {
                if ((k - (3 + v_shift) + 12) % 6 == 0) owner = 0;
                else if ((k - v_shift + 12) % 6 == 0 && n_ports >= 2) owner = 1;
            } else if (is_4tx && s == 1) {
                if ((k - v_shift + 12) % 6 == 0) owner = 2;
                else if ((k - (3 + v_shift) + 12) % 6 == 0) owner = 3;
            } else if (is_4tx && s == 8) {
                if ((k - (3 + v_shift) + 12) % 6 == 0) owner = 2;
                else if ((k - v_shift + 12) % 6 == 0) owner = 3;
            }
            ImU32 c = IM_COL32(22, 42, 68, 175);
            if (owner == act_port) c = IM_COL32(52, 235, 165, (int)(185 + 70 * pulse));
            else if (owner >= 0)   c = IM_COL32(180, 52, 52, 210); /* DTX 静默打孔! */
            dl->AddRectFilled(ImVec2(x0 + 0.6f, y0 + 0.6f), ImVec2(x0 + cw - 0.6f, y0 + ch - 0.6f), c, 1.0f);
        }
    }
    char leg[220];
    snprintf(leg, sizeof(leg), "Port %d 正在发射 CRS (绿)\n其余端口位置打孔静默 (红DTX)\nk = 6m + (v + %d) mod 6\n无CDM解扩, 靠频分正交分离!\n4Tx 时 l=1,8 增加 Port2/3",
             act_port, v_shift);
    dl->AddText(ImVec2(gx0 + gw + S(10), gy0 + S(6)), IM_COL32(215, 235, 255, 245), leg);
    ImGui::Dummy(ImVec2(w, h + S(2.0f)));
    ImGui::EndChild();
}

/* LTE 专属 Q7: TM2 (SFBC Alamouti) / TM3 (大延迟 CDD) / TM4 (闭环双码字码本 + 复用 QR/RML 树) */
static void pi_anim_lte_q7_tm_mimo() {
    ImGui::BeginChild("##AnimLTEQ7", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.30f, 1.0f), "▶ [LTE 专属] 传输模式 (Transmission Mode) 动画:");
    ImGui::SameLine();
    ImGui::RadioButton("TM2 SFBC", &g_pi_lte_tm, 0); ImGui::SameLine();
    ImGui::RadioButton("TM3 CDD", &g_pi_lte_tm, 1); ImGui::SameLine();
    ImGui::RadioButton("TM4 闭环码本", &g_pi_lte_tm, 2);

    if (g_pi_lte_tm == 2) {
        /* TM4 复用 Givens QR + RML 树搜索核心! */
        pi_anim_mimo_rml_tree(true);
    } else if (g_pi_lte_tm == 0) {
        /* TM2: Alamouti 2x2 空频分组码 SFBC 正交合并动画 */
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x, h = S(98.0f);
        dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(12, 18, 30, 235), S(5.0f));
        float u = fmodf(g_pi_anim_t * 0.7f, 1.0f);
        ImVec2 a0(p0.x + S(74), p0.y + h * 0.30f), a1(p0.x + S(74), p0.y + h * 0.72f);
        ImVec2 r0(p0.x + w * 0.56f, p0.y + h * 0.30f), r1(p0.x + w * 0.56f, p0.y + h * 0.72f);
        dl->AddLine(a0, r0, IM_COL32(52, 235, 165, 220), 2.0f);
        dl->AddLine(a1, r0, IM_COL32(251, 191, 36, 200), 1.6f);
        dl->AddLine(a0, r1, IM_COL32(248, 113, 113, 200), 1.6f);
        dl->AddLine(a1, r1, IM_COL32(56, 189, 248, 220), 2.0f);
        pi_draw_pulse(dl, a0, r0, u, IM_COL32(52, 235, 165, 255));
        pi_draw_pulse(dl, a1, r0, u, IM_COL32(251, 191, 36, 255));
        pi_draw_pulse(dl, a0, r1, u, IM_COL32(248, 113, 113, 255));
        pi_draw_pulse(dl, a1, r1, u, IM_COL32(56, 189, 248, 255));
        dl->AddText(ImVec2(p0.x + S(8), a0.y - S(8)), IM_COL32(100, 250, 195, 255), "Tx0:[s0,-s1*]");
        dl->AddText(ImVec2(p0.x + S(8), a1.y - S(8)), IM_COL32(115, 215, 255, 255), "Tx1:[s1, s0*]");
        dl->AddText(ImVec2(r0.x + S(10), p0.y + S(14)), IM_COL32(220, 238, 255, 245),
                    "Alamouti 正交合并:\nŝ0 = h0*·y0 + h1·y1*\nŝ1 = h1*·y0 - h0·y1*\n满2阶发送分集 (无需PMI)");
        ImGui::Dummy(ImVec2(w, h + S(2.0f)));
    } else {
        /* TM3: 开环大延迟 CDD 相位旋转动画 */
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x, h = S(98.0f);
        dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(12, 18, 30, 235), S(5.0f));
        float u = fmodf(g_pi_anim_t * 0.75f, 1.0f);
        const char *blks[3] = { "预编码 W(i)\n(循环轮换)", "相位矩阵 D(i)\n(e^-j2πi/N)", "酉矩阵 U\n(DFT 混合)" };
        ImU32 bc[3] = { IM_COL32(56, 189, 248, 220), IM_COL32(251, 191, 36, 225), IM_COL32(168, 85, 247, 225) };
        float bw = w * 0.25f, gap = w * 0.08f, x0 = p0.x + S(12), y0 = p0.y + S(24);
        for (int i = 0; i < 3; i++) {
            float bx = x0 + i * (bw + gap);
            dl->AddRectFilled(ImVec2(bx, y0), ImVec2(bx + bw, y0 + S(44)), bc[i], S(5));
            dl->AddText(ImVec2(bx + S(6), y0 + S(8)), IM_COL32(10, 18, 28, 255), blks[i]);
            if (i < 2) {
                ImVec2 a(bx + bw, y0 + S(22)), b(bx + bw + gap, y0 + S(22));
                dl->AddLine(a, b, IM_COL32(220, 240, 255, 220), 2.0f);
                pi_draw_pulse(dl, a, b, u, IM_COL32(95, 255, 195, 255));
            }
        }
        dl->AddText(ImVec2(p0.x + S(12), p0.y + S(74)), IM_COL32(205, 228, 250, 240),
                    "TM3 开环空分复用 (高铁场景): 逐子载波轮换 W(i)·D(i)·U，把空间相关性打散为频率分集");
        ImGui::Dummy(ImVec2(w, h + S(2.0f)));
    }
    ImGui::EndChild();
}

/* LTE 专属 Q8: 1/3 码率 Turbo 译码器双 BCJR (Max-Log-MAP) 软外信息乒乓迭代 + QPP 交织器动画 */
static void pi_anim_lte_q8_turbo_bcjr() {
    ImGui::BeginChild("##AnimLTEQ8", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    int half_it = ((int)(g_pi_anim_t * 1.1f)) % 8;
    float u = fmodf(g_pi_anim_t * 1.1f, 1.0f);
    bool top_pass = ((half_it & 1) == 0);
    ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.30f, 1.0f),
        "▶ [LTE 专属] Turbo 双 BCJR 软外信息乒乓迭代动画 (半迭代 #%d/8: %s)",
        half_it + 1, top_pass ? "DEC1→QPP交织→DEC2" : "DEC2→QPP解交织→DEC1");
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    float w = ImGui::GetContentRegionAvail().x, h = S(116.0f);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(12, 18, 30, 235), S(5.0f));

    ImVec2 d1_min(p0.x + S(12), p0.y + S(26)), d1_max(p0.x + w * 0.28f, p0.y + h - S(26));
    ImVec2 d2_min(p0.x + w * 0.72f, p0.y + S(26)), d2_max(p0.x + w - S(12), p0.y + h - S(26));
    ImVec2 q1_min(p0.x + w * 0.38f, p0.y + S(12)), q1_max(p0.x + w * 0.62f, p0.y + S(40));
    ImVec2 q2_min(p0.x + w * 0.38f, p0.y + h - S(40)), q2_max(p0.x + w * 0.62f, p0.y + h - S(12));

    dl->AddRectFilled(d1_min, d1_max, top_pass ? IM_COL32(28, 155, 195, 240) : IM_COL32(34, 72, 110, 210), S(5));
    dl->AddRectFilled(d2_min, d2_max, !top_pass ? IM_COL32(16, 175, 128, 240) : IM_COL32(34, 72, 110, 210), S(5));
    dl->AddRectFilled(q1_min, q1_max, IM_COL32(215, 150, 24, 230), S(4));
    dl->AddRectFilled(q2_min, q2_max, IM_COL32(150, 82, 225, 230), S(4));

    dl->AddText(ImVec2(d1_min.x + S(8), d1_min.y + S(14)), IM_COL32(255,255,255,255), "DEC1 (RSC1)\nMax-Log-MAP");
    dl->AddText(ImVec2(d2_min.x + S(8), d2_min.y + S(14)), IM_COL32(255,255,255,255), "DEC2 (RSC2)\nMax-Log-MAP");
    dl->AddText(ImVec2(q1_min.x + S(8), q1_min.y + S(6)), IM_COL32(10,18,28,255), "QPP交织 Π(i)");
    dl->AddText(ImVec2(q2_min.x + S(8), q2_min.y + S(6)), IM_COL32(255,255,255,255), "QPP解交织 Π^-1");

    /* 顺时针外信息流光连线 */
    ImVec2 t1(d1_max.x, q1_min.y + S(14)), t2(q1_min.x, q1_min.y + S(14));
    ImVec2 t3(q1_max.x, q1_min.y + S(14)), t4(d2_min.x, q1_min.y + S(14));
    ImVec2 b1(d2_min.x, q2_min.y + S(14)), b2(q2_max.x, q2_min.y + S(14));
    ImVec2 b3(q2_min.x, q2_min.y + S(14)), b4(d1_max.x, q2_min.y + S(14));
    dl->AddLine(t1, t2, IM_COL32(251, 191, 36, 220), 2.0f); dl->AddLine(t3, t4, IM_COL32(251, 191, 36, 220), 2.0f);
    dl->AddLine(b1, b2, IM_COL32(180, 120, 255, 220), 2.0f); dl->AddLine(b3, b4, IM_COL32(180, 120, 255, 220), 2.0f);
    if (top_pass) {
        if (u < 0.5f) pi_draw_pulse(dl, t1, t2, u * 2.0f, IM_COL32(255, 235, 85, 255));
        else          pi_draw_pulse(dl, t3, t4, (u - 0.5f) * 2.0f, IM_COL32(255, 235, 85, 255));
    } else {
        if (u < 0.5f) pi_draw_pulse(dl, b1, b2, u * 2.0f, IM_COL32(210, 155, 255, 255));
        else          pi_draw_pulse(dl, b3, b4, (u - 0.5f) * 2.0f, IM_COL32(210, 155, 255, 255));
    }
    dl->AddText(ImVec2(p0.x + w * 0.36f, p0.y + h * 0.45f), IM_COL32(130, 235, 200, 240), "Π(i)=(f1·i+f2·i²) mod K");
    ImGui::Dummy(ImVec2(w, h + S(2.0f)));
    ImGui::EndChild();
}

/* LTE 专属 Q9: PDCCH 咬尾卷积码 (TBCC, K=7, G=133/171/165) 网格图 + 环绕式维特比 (Wrap-Around Viterbi) 动画 */
static void pi_anim_lte_q9_tbcc_viterbi() {
    ImGui::BeginChild("##AnimLTEQ9", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    int ph = ((int)(g_pi_anim_t * 0.85f)) % 3; /* 0=首轮ACS前向, 1=咬尾环绕第2轮, 2=绿线幸存回溯+CRC16-RNTI */
    float u = fmodf(g_pi_anim_t * 0.85f, 1.0f);
    const char *pstr[3] = { "① 第1轮 ACS 加比选前向", "② 咬尾环绕 (S_end→S_start) 第2轮", "③ 幸存路径回溯 + CRC16-RNTI 解掩码" };
    ImGui::TextColored(ImVec4(0.98f, 0.78f, 0.30f, 1.0f),
        "▶ [LTE 专属] PDCCH TBCC (K=7, 64状态) 环绕维特比动画: %s", pstr[ph]);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    float w = ImGui::GetContentRegionAvail().x, h = S(112.0f);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(12, 18, 30, 235), S(5.0f));

    const int cols = 6, rows = 4;
    float x0 = p0.x + S(32), dx = (w - S(64)) / (float)(cols - 1);
    float y0 = p0.y + S(20), dy = (h - S(42)) / (float)(rows - 1);
    static const int surv[6] = { 1, 2, 0, 3, 2, 1 }; /* S_start=1 == S_end=1 (咬尾闭环!) */
    for (int c = 0; c < cols - 1; c++) {
        for (int r = 0; r < rows; r++) {
            ImVec2 a(x0 + c * dx, y0 + r * dy);
            int n0 = (r * 2) % rows, n1 = (r * 2 + 1) % rows;
            dl->AddLine(a, ImVec2(x0 + (c + 1) * dx, y0 + n0 * dy), IM_COL32(60, 88, 125, 130), 1.0f);
            dl->AddLine(a, ImVec2(x0 + (c + 1) * dx, y0 + n1 * dy), IM_COL32(60, 88, 125, 130), 1.0f);
        }
    }
    /* 绘制幸存路径与环绕闭环线 */
    for (int c = 0; c < cols - 1; c++) {
        ImVec2 a(x0 + c * dx, y0 + surv[c] * dy), b(x0 + (c + 1) * dx, y0 + surv[c + 1] * dy);
        ImU32 sc = (ph == 2) ? IM_COL32(52, 235, 165, 255) : IM_COL32(251, 191, 36, 215);
        dl->AddLine(a, b, sc, (ph == 2) ? 2.6f : 1.8f);
    }
    if (ph < 2) {
        float cf = u * (float)(cols - 1);
        int ci = std::min(cols - 2, (int)cf);
        float cu = cf - (float)ci;
        pi_draw_pulse(dl, ImVec2(x0 + ci * dx, y0 + surv[ci] * dy), ImVec2(x0 + (ci + 1) * dx, y0 + surv[ci + 1] * dy), cu,
                      ph == 0 ? IM_COL32(56, 220, 255, 255) : IM_COL32(251, 200, 60, 255));
    } else {
        /* 从右向左绿色幸存回溯 */
        float cf = (1.0f - u) * (float)(cols - 1);
        int ci = std::min(cols - 2, std::max(0, (int)cf));
        float cu = 1.0f - (cf - (float)ci);
        pi_draw_pulse(dl, ImVec2(x0 + (ci + 1) * dx, y0 + surv[ci + 1] * dy), ImVec2(x0 + ci * dx, y0 + surv[ci] * dy), cu, IM_COL32(80, 255, 195, 255));
    }
    for (int c = 0; c < cols; c++) {
        for (int r = 0; r < rows; r++) {
            bool on_s = (surv[c] == r);
            dl->AddCircleFilled(ImVec2(x0 + c * dx, y0 + r * dy), on_s ? S(4.8f) : S(3.2f),
                                on_s ? IM_COL32(52, 235, 165, 255) : IM_COL32(95, 125, 165, 200));
        }
    }
    dl->AddText(ImVec2(p0.x + S(8), p0.y + h - S(16)), IM_COL32(190, 225, 250, 240),
                "咬尾闭环: S_start = S_end (省6 bit归零尾开销) | G0=133, G1=171, G2=165 (八进制)");
    ImGui::Dummy(ImVec2(w, h + S(2.0f)));
    ImGui::EndChild();
}

/* ==================== 每关专属 60FPS 动画统一分发入口 (自动按 5G NR / 4G LTE 切换) ==================== */
static void draw_stage_anim_embed(int q) {
    bool is_lte = (g_nr.rat_mode == 1 || g_nrcfg.rat_mode == 1);

    /* ---- 1. 优先处理 4G LTE 专属独立动画 + 共用参数化动画 ---- */
    if (is_lte) {
        if (q == 0)      { pi_anim_lte_q1_frame_turbo(); return; }
        else if (q == 1) { pi_anim_ray_trace_hop(true);  return; }
        else if (q == 2) { pi_anim_lte_q3_zc_pss();      return; }
        else if (q == 3) { pi_anim_lte_q4_crs_grid();    return; }
        else if (q == 4) { pi_anim_2d_ce(true);          return; }
        else if (q == 5) { pi_anim_ne_cholesky(true);    return; }
        else if (q == 6) { pi_anim_lte_q7_tm_mimo();     return; }
        else if (q == 7) { pi_anim_lte_q8_turbo_bcjr();  return; }
        else if (q == 8) { pi_anim_lte_q9_tbcc_viterbi();return; }
        else if (q == 9) { pi_anim_csi_pmi(true);        return; }
        return;
    }

    /* ---- 2. 5G NR 全 10 关 60FPS 动画 ---- */
    if (q == 0) {
        /* NR 第 1 关: TB->CRC->CB 分段流光条 + 旋转环形缓冲速率匹配 (RV0->RV2->RV3->RV1) 动画 */
        ImGui::BeginChild("##AnimQ1", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
        int crc_b = (g_nr.tbs <= 3824) ? 16 : 24;
        ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.30f, 1.0f),
            "▶ 动态图解: 5G NR 发端分段 (TBS=%d+CRC%d→C=%d块, BG%d, Zc=%d) & 环形缓冲速率匹配旋转读指针",
            g_nr.tbs, crc_b, g_nr.n_cb, g_nr.bg, g_nr.zc);
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x, h = S(138.0f);
        float bh = S(22.0f), x = p0.x;
        int nb = (g_nr.bg == 1) ? 68 : 52, kb = (g_nr.bg == 1) ? 22 : 10;
        float w1 = w * (2.0f / (float)nb), w2 = w * ((float)(kb - 2) / (float)nb), w3 = w * (4.0f / (float)nb), w4 = w - w1 - w2 - w3;
        dl->AddRectFilled(ImVec2(x, p0.y), ImVec2(x + w1, p0.y + bh), IM_COL32(239, 68, 68, 210), S(3)); x += w1;
        dl->AddRectFilled(ImVec2(x, p0.y), ImVec2(x + w2, p0.y + bh), IM_COL32(16, 165, 118, 210), S(3));
        dl->AddText(ImVec2(x + S(4), p0.y + S(3)), IM_COL32(255,255,255,255), "系统位+CRC"); x += w2;
        dl->AddRectFilled(ImVec2(x, p0.y), ImVec2(x + w3, p0.y + bh), IM_COL32(245, 158, 11, 215), S(3)); x += w3;
        dl->AddRectFilled(ImVec2(x, p0.y), ImVec2(x + w4, p0.y + bh), IM_COL32(59, 130, 246, 200), S(3));
        dl->AddText(ImVec2(x + S(6), p0.y + S(3)), IM_COL32(240,248,255,255), "扩展校验位 (HARQ-IR)");
        pi_draw_pulse(dl, ImVec2(p0.x, p0.y + bh * 0.5f), ImVec2(p0.x + w, p0.y + bh * 0.5f), fmodf(g_pi_anim_t * 0.45f, 1.0f), IM_COL32(255, 245, 120, 255));
        float cx = p0.x + w * 0.28f, cy = p0.y + bh + (h - bh) * 0.54f;
        float R = std::min(w * 0.18f, (h - bh) * 0.38f);
        dl->AddCircle(ImVec2(cx, cy), R, IM_COL32(55, 82, 120, 220), 48, S(7.0f));
        float ncb = (float)(g_nr.tx_cb_ncb > 0 ? g_nr.tx_cb_ncb : 1);
        static const int rv_seq[4] = { 0, 2, 3, 1 };
        const char *rvn[4] = { "RV0", "RV1", "RV2", "RV3" };
        ImU32 rvc[4] = { IM_COL32(52,211,153,255), IM_COL32(248,113,113,255), IM_COL32(56,189,248,255), IM_COL32(251,191,36,255) };
        int cur_rv = rv_seq[((int)(g_pi_anim_t * 0.45f)) & 3];
        float sweep = fmodf(g_pi_anim_t * 0.45f, 1.0f);
        float a0 = -1.5707963f + 6.2831853f * ((float)g_nr.tx_rm_k0[cur_rv] / ncb);
        float arc = 6.2831853f * 0.42f * sweep;
        for (int seg = 0; seg < 18; seg++) {
            float t0 = a0 + arc * ((float)seg / 18.0f), t1 = a0 + arc * ((float)(seg + 1) / 18.0f);
            dl->AddLine(ImVec2(cx + cosf(t0) * R, cy + sinf(t0) * R), ImVec2(cx + cosf(t1) * R, cy + sinf(t1) * R), rvc[cur_rv], S(7.0f));
        }
        ImVec2 hd(cx + cosf(a0 + arc) * R, cy + sinf(a0 + arc) * R);
        dl->AddLine(ImVec2(cx, cy), hd, rvc[cur_rv], 2.0f);
        dl->AddCircleFilled(hd, S(5.0f), IM_COL32(255, 255, 255, 255));
        for (int rv = 0; rv < 4; rv++) {
            float ang = -1.5707963f + 6.2831853f * ((float)g_nr.tx_rm_k0[rv] / ncb);
            dl->AddCircleFilled(ImVec2(cx + cosf(ang) * R, cy + sinf(ang) * R), S(4.5f), rvc[rv]);
        }
        char txt[180];
        snprintf(txt, sizeof(txt), "当前读取: %s (起始地址 k0=%d)\n环形缓冲 N_cb=%d | 码率 R=%.2f\nRV0=%d  RV2=%d  RV3=%d  RV1=%d",
                 rvn[cur_rv], g_nr.tx_rm_k0[cur_rv], g_nr.tx_cb_ncb, g_nr.code_rate,
                 g_nr.tx_rm_k0[0], g_nr.tx_rm_k0[2], g_nr.tx_rm_k0[3], g_nr.tx_rm_k0[1]);
        dl->AddText(ImVec2(p0.x + w * 0.50f, p0.y + bh + S(16.0f)), IM_COL32(215, 232, 250, 245), txt);
        ImGui::Dummy(ImVec2(w, h));
        ImGui::EndChild();
    } else if (q == 1) {
        pi_anim_ray_trace_hop(false);
    } else if (q == 2) {
        /* NR 第 3 关: SSB PSS/SSS 锁定 + van de Beek 双相关窗扫过 CP 爆峰动画 + FFT 窗偏置 */
        ImGui::BeginChild("##AnimQ3", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
        ImGui::TextColored(g_nr.pci_ok ? ImVec4(0.32f, 0.96f, 0.62f, 1.0f) : ImVec4(0.98f, 0.45f, 0.45f, 1.0f),
            "▶ 5G NR SSB 小区搜索 (127点m-PSS, PCI 0..1007) [%s] PCI=%d (N2=%d: [%.2f, %.2f, %.2f] | N1=%d)",
            g_nr.pci_ok ? "锁定" : "失锁", g_nr.pci_est, g_nr.pss_nid2_est,
            g_nr.pss_corr[0], g_nr.pss_corr[1], g_nr.pss_corr[2], g_nr.sss_nid1_est);
        ImGui::SetNextItemWidth(clampf(ImGui::GetContentRegionAvail().x * 0.52f, S(110.0f), S(220.0f)));
        ImGui::SliderInt("FFT 窗偏置 Δn", &g_pi_fft_win_off, -12, 12);
        ImGui::SameLine();
        bool isi_safe = (g_pi_fft_win_off >= -10 && g_pi_fft_win_off <= 0);
        ImGui::TextColored(isi_safe ? ImVec4(0.30f, 0.96f, 0.62f, 1.0f) : ImVec4(0.98f, 0.42f, 0.42f, 1.0f),
            isi_safe ? "✓ 无ISI保护区" : "✗ 踩入ISI!");
        {
            ImDrawList *dl = ImGui::GetWindowDrawList();
            ImVec2 p0 = ImGui::GetCursorScreenPos();
            float w = ImGui::GetContentRegionAvail().x, h = S(86.0f);
            dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(12, 18, 30, 235), S(5.0f));
            float y0 = p0.y + S(26.0f), bh = S(30.0f), x_pad = S(8.0f), bw = w - 2.0f * x_pad;
            float x_prev = p0.x + x_pad, x_cp = x_prev + bw * 0.12f, x_sym = x_cp + bw * 0.15f, x_tail = x_sym + bw * 0.46f, x_next = x_tail + bw * 0.15f;
            dl->AddRectFilled(ImVec2(x_prev, y0), ImVec2(x_cp, y0 + bh), IM_COL32(140, 48, 48, 175), S(3));
            dl->AddRectFilled(ImVec2(x_cp, y0), ImVec2(x_sym, y0 + bh), IM_COL32(235, 165, 30, 200), S(3));
            dl->AddRectFilled(ImVec2(x_sym, y0), ImVec2(x_tail, y0 + bh), IM_COL32(28, 110, 160, 200), S(3));
            dl->AddRectFilled(ImVec2(x_tail, y0), ImVec2(x_next, y0 + bh), IM_COL32(235, 165, 30, 190), S(3));
            dl->AddRectFilled(ImVec2(x_next, y0), ImVec2(p0.x + w - x_pad, y0 + bh), IM_COL32(140, 48, 48, 175), S(3));
            float scan_u = fmodf(g_pi_anim_t * 0.30f, 1.0f);
            float win_w = x_sym - x_cp;
            float sw1 = x_prev + (x_cp - x_prev) * 0.2f + scan_u * (bw * 0.22f);
            float sw2 = sw1 + (x_tail - x_cp);
            bool hit = (fabsf(sw1 - x_cp) < win_w * 0.35f);
            ImU32 swc = hit ? IM_COL32(52, 245, 175, 255) : IM_COL32(251, 191, 36, 215);
            dl->AddRect(ImVec2(sw1, y0 - S(2)), ImVec2(sw1 + win_w, y0 + bh + S(2)), swc, S(3), 0, 2.0f);
            dl->AddRect(ImVec2(sw2, y0 - S(2)), ImVec2(sw2 + win_w, y0 + bh + S(2)), swc, S(3), 0, 2.0f);
            dl->AddLine(ImVec2(sw1 + win_w * 0.5f, y0 - S(2)), ImVec2(sw2 + win_w * 0.5f, y0 - S(2)), swc, 1.5f);
            pi_draw_pulse(dl, ImVec2(sw1 + win_w * 0.5f, y0 - S(2)), ImVec2(sw2 + win_w * 0.5f, y0 - S(2)), fmodf(g_pi_anim_t * 1.4f, 1.0f), swc);
            dl->AddText(ImVec2(p0.x + x_pad, p0.y + S(4)), swc, hit ? "★ 双窗对齐 CP 与尾部 → 相关峰 γ(d*) 爆发！" : "van de Beek 双窗扫过 CP 动画...");
            float sh = ((float)g_pi_fft_win_off / 16.0f) * win_w;
            dl->AddRect(ImVec2(x_sym + sh, y0 + S(2)), ImVec2(x_next + sh, y0 + bh - S(2)), isi_safe ? IM_COL32(56,210,255,255) : IM_COL32(252,85,85,255), S(2), 0, 2.0f);
            char bt[120]; snprintf(bt, sizeof(bt), "粗STO=%+.1f样点 | 粗CFO=%+.1fHz (∠γ=%+.2frad) | 细STO残差=%+.2f",
                                   g_nr.sto_coarse_samp, g_nr.cfo_coarse_hz, g_nr.cp_phase_rad, g_nr.sto_res_samp);
            dl->AddText(ImVec2(p0.x + x_pad, y0 + bh + S(8)), IM_COL32(205, 228, 248, 240), bt);
            ImGui::Dummy(ImVec2(w, h + S(2.0f)));
        }
        ImGui::EndChild();
    } else if (q == 3) {
        /* NR 第 4 关: RAWCE FD-CDM2 / FD-CDM4 蝶形正交解扩发光信号球动画 */
        ImGui::BeginChild("##AnimQ4", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
        const NrScProbe &sp = g_nr.sc_probe;
        bool cdm4 = (g_nrcfg.n_layers >= 4);
        ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.30f, 1.0f),
            "▶ RAWCE %s 蝶形正交解扩实时动画 (导频 p=%d)", cdm4 ? "FD-CDM4 (4×4 Walsh)" : "FD-CDM2 (2×2)", sp.pil_sc);
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x, h = cdm4 ? S(116.0f) : S(86.0f);
        dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(12, 18, 30, 235), S(5.0f));
        float u = fmodf(g_pi_anim_t * 0.75f, 1.0f);
        if (cdm4) {
            /* 真正 4×4 Walsh-Hadamard FD-CDM4 4点蝶形解扩动画 */
            const char *in_l[4]  = { "d0(p)", "d1(p+1)", "d2(p+2)", "d3(p+3)" };
            const char *out_l[4] = { "P0:[++++]/4", "P1:[+-+-]/4", "P2:[++--]/4", "P3:[+--+]/4" };
            ImU32 oc[4] = { IM_COL32(52,235,165,255), IM_COL32(56,200,248,255), IM_COL32(251,191,36,255), IM_COL32(192,132,252,255) };
            int act_l = ((int)(g_pi_anim_t * 0.75f)) & 3;
            ImVec2 ins[4], outs[4];
            for (int k = 0; k < 4; k++) {
                float yk = p0.y + S(16) + (h - S(32)) * ((float)k / 3.0f);
                ins[k]  = ImVec2(p0.x + S(64), yk);
                outs[k] = ImVec2(p0.x + w - S(94), yk);
            }
            for (int i = 0; i < 4; i++) {
                for (int j = 0; j < 4; j++) {
                    bool hi = (j == act_l);
                    dl->AddLine(ins[i], outs[j], hi ? oc[j] : IM_COL32(70, 95, 130, 90), hi ? 2.0f : 1.0f);
                    if (hi) pi_draw_pulse(dl, ins[i], outs[j], u, oc[j]);
                }
            }
            for (int k = 0; k < 4; k++) {
                dl->AddCircleFilled(ins[k], S(5.5f), IM_COL32(251, 191, 36, 240));
                dl->AddCircleFilled(outs[k], S(6.0f), oc[k]);
                dl->AddText(ImVec2(p0.x + S(6), ins[k].y - S(7)), IM_COL32(251, 215, 110, 245), in_l[k]);
                dl->AddText(ImVec2(outs[k].x + S(10), outs[k].y - S(7)), oc[k], out_l[k]);
            }
        } else {
            ImVec2 in0(p0.x + S(72), p0.y + h * 0.28f), in1(p0.x + S(72), p0.y + h * 0.72f);
            ImVec2 out0(p0.x + w - S(98), p0.y + h * 0.28f), out1(p0.x + w - S(98), p0.y + h * 0.72f);
            dl->AddLine(in0, out0, IM_COL32(52, 211, 153, 210), 2.0f);
            dl->AddLine(in1, out0, IM_COL32(52, 211, 153, 180), 1.6f);
            dl->AddLine(in0, out1, IM_COL32(56, 189, 248, 210), 2.0f);
            dl->AddLine(in1, out1, IM_COL32(248, 113, 113, 210), 1.6f);
            pi_draw_pulse(dl, in0, out0, u, IM_COL32(52, 235, 165, 255));
            pi_draw_pulse(dl, in1, out0, u, IM_COL32(52, 235, 165, 255));
            pi_draw_pulse(dl, in0, out1, u, IM_COL32(56, 200, 248, 255));
            pi_draw_pulse(dl, in1, out1, u, IM_COL32(252, 115, 115, 255));
            dl->AddCircleFilled(in0, S(7), IM_COL32(251, 191, 36, 240));
            dl->AddCircleFilled(in1, S(7), IM_COL32(251, 191, 36, 240));
            dl->AddCircleFilled(out0, S(7), IM_COL32(52, 211, 153, 240));
            dl->AddCircleFilled(out1, S(7), IM_COL32(56, 189, 248, 240));
            dl->AddText(ImVec2(p0.x + S(6), in0.y - S(7)), IM_COL32(251, 215, 110, 255), "d0=H0+H1");
            dl->AddText(ImVec2(p0.x + S(6), in1.y - S(7)), IM_COL32(251, 215, 110, 255), "d1=H0-H1");
            char o0[48], o1[48];
            snprintf(o0, sizeof(o0), "P0:%+.2f%+.2fj", sp.pil_raw_re[0], sp.pil_raw_im[0]);
            snprintf(o1, sizeof(o1), "P1:%+.2f%+.2fj", sp.pil_raw_re[1], sp.pil_raw_im[1]);
            dl->AddText(ImVec2(out0.x + S(10), out0.y - S(7)), IM_COL32(95, 250, 190, 255), o0);
            dl->AddText(ImVec2(out1.x + S(10), out1.y - S(7)), IM_COL32(115, 215, 255, 255), o1);
        }
        ImGui::Dummy(ImVec2(w, h + S(2.0f)));
        ImGui::EndChild();
    } else if (q == 4) {
        pi_anim_2d_ce(false);
    } else if (q == 5) {
        pi_anim_ne_cholesky(false);
    } else if (q == 6) {
        ImGui::BeginChild("##AnimQ7", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
        pi_anim_mimo_rml_tree(false);
        ImGui::EndChild();
    } else if (q == 7) {
        /* NR 第 8 关: LDPC Tanner 因子图 60FPS 消息传递动画 */
        ImGui::BeginChild("##AnimQ8", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
        int auto_st = g_pi_anim_play ? (((int)(g_pi_anim_t * 0.75f)) & 3) : g_pi_tanner_step;
        float sub_u = fmodf(g_pi_anim_t * 0.75f, 1.0f);
        static const char *st_lbl[4] = { "① V2C下行", "② CN求min1/min2", "③ C2V上行更新APP", "④ 伴随式H·b^T=0" };
        ImGui::TextColored(ImVec4(0.32f, 0.94f, 0.72f, 1.0f), "▶ LDPC Tanner 消息传递动画: %s (迭代=%.1f)", st_lbl[auto_st], g_nr.avg_iters);
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x, h = S(104.0f);
        dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(12, 18, 30, 235), S(5.0f));
        float yv = p0.y + S(26.0f), yc = p0.y + h - S(22.0f);
        ImVec2 cn(p0.x + w * 0.5f, yc);
        float app_v[4] = { +3.2f, -1.8f, +0.9f, +2.5f };
        for (int i = 0; i < 4; i++) {
            float xv = p0.x + w * (0.14f + 0.24f * (float)i);
            ImVec2 vn(xv, yv);
            dl->AddLine(vn, cn, auto_st == 0 ? IM_COL32(251,191,36,220) : (auto_st == 2 ? IM_COL32(52,235,165,220) : IM_COL32(95,125,165,160)), 1.8f);
            if (auto_st == 0) pi_draw_pulse(dl, vn, cn, sub_u, IM_COL32(251, 191, 36, 255));
            if (auto_st == 2) pi_draw_pulse(dl, cn, vn, sub_u, IM_COL32(52, 235, 165, 255));
            dl->AddCircleFilled(vn, S(10.0f), auto_st == 3 ? IM_COL32(52,235,165,255) : IM_COL32(56,189,248,230));
            char lv[24]; snprintf(lv, sizeof(lv), "v%d(%+.1f)", i, app_v[i]);
            dl->AddText(ImVec2(xv - S(22), p0.y + S(3)), IM_COL32(220, 238, 255, 240), lv);
        }
        float cp = (auto_st == 1) ? (S(15.0f) + S(2.5f) * sinf(g_pi_anim_t * 8.0f)) : S(13.0f);
        dl->AddRectFilled(ImVec2(cn.x - cp, cn.y - S(11)), ImVec2(cn.x + cp, cn.y + S(11)), auto_st == 1 ? IM_COL32(245,158,11,255) : IM_COL32(168,85,247,235), S(4));
        dl->AddText(ImVec2(cn.x - S(8), cn.y - S(6)), IM_COL32(255,255,255,255), "CN");
        ImGui::Dummy(ImVec2(w, h + S(2.0f)));
        ImGui::EndChild();
    } else if (q == 8) {
        /* NR 第 9 关: Polar 二叉递归树 f/g/beta 波浪动画 */
        ImGui::BeginChild("##AnimQ9", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
        ImGui::TextColored(ImVec4(0.98f, 0.78f, 0.30f, 1.0f), "▶ Polar 二叉递归树动画 (%s, N=%d, FA-IBC=%d)",
            g_nrcfg.polar_algo == 1 ? "CA-SCL L=8" : "SC", g_nr.pdcch_polar_N, g_nr.pdcch_fa_ibc);
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x, h = S(104.0f);
        dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(12, 18, 30, 235), S(5.0f));
        ImVec2 r0(p0.x + w * 0.5f, p0.y + S(16.0f));
        ImVec2 l1(p0.x + w * 0.25f, p0.y + h * 0.48f), r1(p0.x + w * 0.75f, p0.y + h * 0.48f);
        int ph = ((int)(g_pi_anim_t * 1.1f)) & 3;
        float pu = fmodf(g_pi_anim_t * 1.1f, 1.0f);
        dl->AddLine(r0, l1, IM_COL32(56, 189, 248, 220), 2.0f);
        dl->AddLine(r0, r1, IM_COL32(251, 191, 36, 220), 2.0f);
        if (ph == 0) pi_draw_pulse(dl, r0, l1, pu, IM_COL32(56, 220, 255, 255));
        if (ph == 1) pi_draw_pulse(dl, l1, r0, pu, IM_COL32(100, 255, 190, 255));
        if (ph == 2) pi_draw_pulse(dl, r0, r1, pu, IM_COL32(251, 200, 50, 255));
        dl->AddCircleFilled(r0, S(8), IM_COL32(168, 85, 247, 240));
        dl->AddCircleFilled(l1, S(7), IM_COL32(56, 189, 248, 240));
        dl->AddCircleFilled(r1, S(7), IM_COL32(251, 191, 36, 240));
        const char *lf[4] = { "u0冻", "u1冻", "u2信", "u3CRC" };
        ImU32 lc[4] = { IM_COL32(120,135,155,220), IM_COL32(120,135,155,220), IM_COL32(52,235,165,245), IM_COL32(248,113,113,245) };
        for (int i = 0; i < 4; i++) {
            float xl = p0.x + w * (0.125f + 0.25f * (float)i), yl = p0.y + h - S(22.0f);
            ImVec2 par = (i < 2) ? l1 : r1, pt(xl, yl);
            dl->AddLine(par, pt, lc[i], 1.6f);
            if (ph == 3 && i >= 2) pi_draw_pulse(dl, par, pt, pu, lc[i]);
            dl->AddCircleFilled(pt, S(6), lc[i]);
            dl->AddText(ImVec2(xl - S(14), yl + S(7)), lc[i], lf[i]);
        }
        ImGui::Dummy(ImVec2(w, h + S(2.0f)));
        ImGui::EndChild();
    } else if (q == 9) {
        pi_anim_csi_pmi(false);
    }
}

#endif /* EM3D_PIPELINE_INSPECTOR_HPP */
