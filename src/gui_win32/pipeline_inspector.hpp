/* pipeline_inspector.hpp — 融合进「② 10关原理推导」的阶段感知 14×N 资源网格标注 + 全算法 60FPS 动画模块 */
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
    dl->AddCircleFilled(p, S(7.0f), (col & 0x00FFFFFFu) | 0x45000000u);
    dl->AddCircleFilled(p, S(3.8f), col);
}

/* ==================== 阶段感知 14 符号 × N PRB 交互资源网格 (标注当前关卡所有参与计算的资源!) ==================== */
static void draw_stage_re_grid_annotated(int q) {
    static const char *stage_res_title[10] = {
        "网格标注 [第1关 发端]: 蓝=PDSCH数据RE | 黄=DM-RS | 紫=PDCCH | 白闪=当前发射符号",
        "网格标注 [第2关 3D信道]: 按各RB实测|H(f)|着色 | 脉冲青框=当前追踪子载波所在RB",
        "网格标注 [第3关 同步]: 绿框=SSB(PSS/SSS)中心RB | 脉冲黄框=双DM-RS(l=2,11)细同步导频",
        "网格标注 [第4关 RAWCE]: 脉冲黄框=全带DM-RS导频 | 亮青框=当前RB配对FD-CDM2解扩导频",
        "网格标注 [第5关 2D CE]: 脉冲黄框=12-Tap参算导频窗 | 绿框=2D插值目标RE (含插值连线)",
        "网格标注 [第6关 NE白化]: 黄=DM-RS残差提取 | 脉冲红框=检出色噪干扰RB | 青=洁净宽带RB",
        "网格标注 [第7关 MIMO]: 蓝=参与MIMO均衡的PDSCH RE | 脉冲亮青框=当前白化检测子载波RB",
        "网格标注 [第8关 LDPC]: 亮绿=参与解扰/LDPC码块译码的全部PDSCH RE | 脉冲框=当前审计RE",
        "网格标注 [第9关 HARQ/Polar]: 脉冲紫框=PDCCH(l=0,1) Polar盲检RE | 青=HARQ-IR软合并PDSCH",
        "网格标注 [第10关 闭环CSI]: 全带宽扫频高亮=参与SVD/PMI/CQI宽带反馈测量的全部PRB"
    };

    ImGui::BeginChild("##StageReGrid", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    ImGui::TextColored(ImVec4(0.38f, 0.94f, 0.78f, 1.0f), "%s", stage_res_title[q >= 0 && q < 10 ? q : 0]);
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

        /* 计算第 5 关 12-Tap 导频窗覆盖的 RB 区间 */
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
                int code = (int)g_nr.grid_pwr[s * 24 + rb];
                bool is_pdcch = (s <= 1);
                bool is_lte_g = (g_nr.rat_mode == 1);
                bool is_dmrs  = is_lte_g ? (s == 0 || s == 4 || s == 7 || s == 11) : (s == 2 || s == 11);
                bool is_intf  = (g_nr.ne_rb_interf[rb] != 0);
                bool is_ssb   = (s >= 4 && s <= 7 && rb >= ssb_lo && rb <= ssb_hi);

                /* 决定底色与参与高亮 */
                ImU32 col = is_pdcch ? IM_COL32(130, 68, 195, 165)
                          : is_dmrs  ? IM_COL32(225, 168, 28, 185)
                          : is_intf  ? IM_COL32(205, 58, 58, 175)
                                     : IM_COL32(24, 98, 145, 160);
                bool participating = false;
                ImU32 hi_col = IM_COL32(255, 255, 255, 220);

                if (q == 0) {
                    participating = (s == anim_sym);
                    hi_col = IM_COL32(255, 255, 255, 180);
                } else if (q == 1) {
                    int sc_mid = rb * 12 + 6;
                    float hm = (sc_mid < g_nr.n_sc_vis) ? clampf(g_nr.h_true_mag[sc_mid] * 0.65f, 0.15f, 1.0f) : 0.6f;
                    col = IM_COL32((int)(25 + 35 * hm), (int)(70 + 145 * hm), (int)(120 + 125 * hm), 215);
                    if (rb == probe_rb) { participating = true; hi_col = IM_COL32(56, 235, 255, (int)(180 + 75 * pulse)); }
                } else if (q == 2) {
                    if (is_ssb) { col = IM_COL32(22, 185, 128, 225); participating = true; hi_col = IM_COL32(80, 255, 195, (int)(170 + 85 * pulse)); }
                    else if (is_dmrs) { participating = true; hi_col = IM_COL32(255, 215, 50, (int)(175 + 80 * pulse)); }
                } else if (q == 3) {
                    if (is_dmrs) {
                        participating = true;
                        hi_col = (rb == probe_rb) ? IM_COL32(56, 235, 255, 255) : IM_COL32(255, 205, 45, (int)(150 + 80 * pulse));
                    } else col = IM_COL32(22, 34, 52, 130);
                } else if (q == 4) {
                    if (is_dmrs && rb >= ce_rb_lo && rb <= ce_rb_hi) {
                        col = IM_COL32(248, 195, 32, 240); participating = true; hi_col = IM_COL32(255, 235, 90, 255);
                    } else if (s == 6 && rb == probe_rb) {
                        col = IM_COL32(24, 215, 145, 245); participating = true; hi_col = IM_COL32(110, 255, 205, 255);
                        ce_tgt_pos = ImVec2(x0 + cw * 0.5f, y0 + ch * 0.5f);
                    } else if (!is_dmrs) col = IM_COL32(22, 36, 56, 135);
                } else if (q == 5) {
                    if (is_intf) { col = IM_COL32(235, 58, 58, 235); participating = true; hi_col = IM_COL32(255, 110, 110, (int)(160 + 95 * pulse)); }
                    else if (is_dmrs) { participating = true; hi_col = IM_COL32(251, 191, 36, 210); }
                } else if (q == 6) {
                    if (!is_pdcch && !is_dmrs) {
                        if (rb == probe_rb) { col = IM_COL32(36, 185, 238, 235); participating = true; hi_col = IM_COL32(110, 245, 255, (int)(175 + 80 * pulse)); }
                    } else col = IM_COL32(24, 34, 52, 130);
                } else if (q == 7) {
                    if (!is_pdcch && !is_dmrs) {
                        col = IM_COL32(20, 148, 118, 205);
                        if (rb == probe_rb && s == 3) { participating = true; hi_col = IM_COL32(110, 255, 195, 255); }
                    } else col = IM_COL32(24, 34, 52, 130);
                } else if (q == 8) {
                    if (is_pdcch) { col = IM_COL32(175, 85, 248, 235); participating = true; hi_col = IM_COL32(220, 150, 255, (int)(170 + 85 * pulse)); }
                    else if (!is_dmrs) { col = IM_COL32(24, 135, 165, 190); }
                } else if (q == 9) {
                    if (rb == anim_rb) { participating = true; hi_col = IM_COL32(56, 235, 255, 235); }
                }

                dl->AddRectFilled(ImVec2(x0 + 0.7f, y0 + 0.7f), ImVec2(x0 + cw - 0.7f, y0 + ch - 0.7f), col, 1.5f);
                if (participating)
                    dl->AddRect(ImVec2(x0 + 0.5f, y0 + 0.5f), ImVec2(x0 + cw - 0.5f, y0 + ch - 0.5f), hi_col, 1.5f, 0, 1.6f);

                if (mp.x >= x0 && mp.x <= x0 + cw && mp.y >= y0 && mp.y <= y0 + ch) {
                    dl->AddRect(ImVec2(x0, y0), ImVec2(x0 + cw, y0 + ch), IM_COL32(255, 255, 255, 255), 1.5f, 0, 2.0f);
                    const char *role = is_pdcch ? "PDCCH 控制信道 (Polar)"
                                     : is_dmrs  ? (is_lte_g ? "4G LTE CRS 小区参考信号 (l=0,4,7,11)" : "5G NR DM-RS 导频 (l=2,11)")
                                     : (q == 2 && is_ssb) ? "SSB 同步块 (PSS/SSS 小区搜索)"
                                     : is_intf  ? "PDSCH 数据 (受色噪干扰 RB)" : "PDSCH 数据 RE";
                    int sc_mid = rb * 12 + 6;
                    float hmag = (sc_mid < g_nr.n_sc_vis) ? g_nr.h_true_mag[sc_mid] : 1.0f;
                    float sinr = (sc_mid < g_nr.n_sc_vis) ? g_nr.sc_sinr_db[sc_mid] : (float)g_nr.post_sinr_db;
                    ImGui::SetTooltip("符号 l=%d | PRB=%d (子载波 %d..%d)\n资源角色: %s\n实测 |H|=%.3f | 局部SINR=%+.1f dB | RB噪声=%.1f dB",
                                      s, rb, rb*12, rb*12+11, role, hmag, sinr, g_nr.ne_rb_var[rb]);
                }
            }
        }
        /* 第 5 关 2D CE 动画: 绘制从 l=2 与 l=11 参算导频流向插值目标 RE 的发光脉冲线 */
        if (q == 4 && ce_tgt_pos.x > 0.0f) {
            float u = fmodf(g_pi_anim_t * 0.85f, 1.0f);
            for (int psym = 0; psym < 2; psym++) {
                int s = (psym == 0) ? 2 : 11;
                ImVec2 src(p0.x + ((float)s + 0.5f) * cw, p0.y + ((float)(nrb - 1 - probe_rb) + 0.5f) * ch);
                dl->AddLine(src, ce_tgt_pos, IM_COL32(255, 220, 60, 210), 1.8f);
                pi_draw_pulse(dl, src, ce_tgt_pos, u, IM_COL32(100, 255, 190, 255));
            }
        }
        ImGui::Dummy(ImVec2(w, h + S(2.0f)));
    }
    ImGui::EndChild();
}

/* ==================== 每关专属 60FPS 动画图形化解说 (直接嵌入对应关卡内部) ==================== */
static void draw_stage_anim_embed(int q) {
    if (q == 0) {
        /* 第 1 关: TB->CRC->CB 分段流光条 + 旋转环形缓冲速率匹配 (RV0->RV2->RV3->RV1) 动画 */
        ImGui::BeginChild("##AnimQ1", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
        int crc_b = (g_nr.tbs <= 3824) ? 16 : 24;
        ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.30f, 1.0f),
            "▶ 动态图解: 发端分段 (TBS=%d+CRC%d→C=%d块, BG%d, Zc=%d) & 环形缓冲速率匹配旋转读指针",
            g_nr.tbs, crc_b, g_nr.n_cb, g_nr.bg, g_nr.zc);
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x, h = S(138.0f);
        /* 顶部流光分段条 */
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
        /* 下方环形缓冲旋转刻度盘 */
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
        /* 第 2 关: 3D 射线逐跳电磁波波前动画 + 逐跳物理衰落账本 + SAH-BVH 加速比 */
        ImGui::BeginChild("##AnimQ2", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
        float bvh_est = (g_sc.ntri > 1) ? (2.2f * log2f((float)g_sc.ntri) + 4.0f) : 1.0f;
        ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f),
            "▶ 3D 射线逐跳波前动画 & SAH-BVH (面=%d, 节点=%d, 加速≈%.1f×)",
            g_sc.ntri, g_sc.nbvh, (float)g_sc.ntri / std::max(1.0f, bvh_est));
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
                const char *nl = (k == 0) ? "TX" : (k == nsegs ? "RX" : (p.ndiff ? "绕射棱" : (p.nscat ? "散射面" : (p.ntrans ? "穿透面" : "反射面"))));
                dl->AddText(ImVec2(pts2[k].x - S(14), pts2[k].y + S(8)), nc, nl);
            }
            char lb[140];
            snprintf(lb, sizeof(lb), "路径#%d: 反射=%d 透射=%d 绕射=%d 散射=%d | τ=%.1fns | 净增益=%.1fdB",
                     g_pi_sel_path, p.nref, p.ntrans, p.ndiff, p.nscat, p.delay_ns, p.amp_db);
            dl->AddText(ImVec2(p0.x + S(8), p0.y + S(4)), IM_COL32(215, 235, 255, 240), lb);
            ImGui::Dummy(ImVec2(w, h + S(2.0f)));
        }
        ImGui::EndChild();
    } else if (q == 2) {
        /* 第 3 关: SSB PSS/SSS 锁定 + van de Beek 双相关窗扫过 CP 爆峰动画 + FFT 窗偏置 */
        ImGui::BeginChild("##AnimQ3", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
        ImGui::TextColored(g_nr.pci_ok ? ImVec4(0.32f, 0.96f, 0.62f, 1.0f) : ImVec4(0.98f, 0.45f, 0.45f, 1.0f),
            (g_nr.rat_mode == 1 ? "▶ 4G LTE 小区搜索 (63点ZC-PSS, PCI 0..503) [%s] PCI=%d (N2=%d: [%.2f, %.2f, %.2f] | N1=%d)" : "▶ 5G NR SSB 小区搜索 (127点m-PSS, PCI 0..1007) [%s] PCI=%d (N2=%d: [%.2f, %.2f, %.2f] | N1=%d)"),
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
        /* 第 4 关: RAWCE FD-CDM2 蝶形正交解扩发光信号球动画 */
        ImGui::BeginChild("##AnimQ4", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
        const NrScProbe &sp = g_nr.sc_probe;
        ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.30f, 1.0f), "▶ RAWCE FD-CDM2 蝶形正交解扩实时动画 (导频 p=%d)", sp.pil_sc);
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x, h = S(86.0f);
        dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(12, 18, 30, 235), S(5.0f));
        ImVec2 in0(p0.x + S(72), p0.y + h * 0.28f), in1(p0.x + S(72), p0.y + h * 0.72f);
        ImVec2 out0(p0.x + w - S(98), p0.y + h * 0.28f), out1(p0.x + w - S(98), p0.y + h * 0.72f);
        float u = fmodf(g_pi_anim_t * 0.75f, 1.0f);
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
        ImGui::Dummy(ImVec2(w, h + S(2.0f)));
        ImGui::EndChild();
    } else if (q == 6) {
        /* 第 7 关: Givens QR + RML 球形树逐分支遍历与超球剪枝动画 */
        ImGui::BeginChild("##AnimQ7", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
        ImGui::TextColored(ImVec4(0.32f, 0.94f, 0.72f, 1.0f), "▶ Givens QR + RML 球形树搜索遍历与剪枝动画 (实测白化信道)");
        MimoTeachCalc mc; compute_mimo_teach(mc);
        ImDrawList *dl = ImGui::GetWindowDrawList();
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float w = ImGui::GetContentRegionAvail().x, h = S(118.0f);
        dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(12, 18, 30, 235), S(5.0f));
        ImVec2 root(p0.x + w * 0.5f, p0.y + S(18.0f));
        float y1 = p0.y + h * 0.46f, y0 = p0.y + h * 0.80f;
        int cur_k = ((int)(g_pi_anim_t * 1.1f)) & 3;
        float sub_u = fmodf(g_pi_anim_t * 1.1f, 1.0f);
        dl->AddCircleFilled(root, S(9.0f), IM_COL32(56, 189, 248, 240));
        float best_d = mc.cand_dtot[mc.best_idx], thr = best_d * 2.2f + 0.8f;
        for (int k = 0; k < 4; k++) {
            float xk = p0.x + w * (0.14f + 0.24f * (float)k);
            bool is_best = (k == mc.best_idx), pruned = (mc.cand_dtot[k] > thr && !is_best), act = (k == cur_k);
            ImU32 col = is_best ? IM_COL32(52, 235, 165, 255) : (pruned ? IM_COL32(110, 125, 145, 150) : IM_COL32(251, 191, 36, 225));
            ImVec2 n1(xk, y1), n0(xk, y0);
            dl->AddLine(root, n1, col, (is_best || act) ? 2.4f : 1.3f);
            if (act && sub_u < 0.5f) pi_draw_pulse(dl, root, n1, sub_u * 2.0f, IM_COL32(255, 240, 120, 255));
            dl->AddCircleFilled(n1, act ? S(8.5f) : S(7.0f), col);
            if (!pruned) {
                dl->AddLine(n1, n0, col, (is_best || act) ? 2.4f : 1.3f);
                if (act && sub_u >= 0.5f) pi_draw_pulse(dl, n1, n0, (sub_u - 0.5f) * 2.0f, IM_COL32(100, 255, 200, 255));
                dl->AddCircleFilled(n0, S(7.0f), col);
                char b0[32]; snprintf(b0, sizeof(b0), "%.2f%s", mc.cand_dtot[k], is_best ? "★" : "");
                dl->AddText(ImVec2(xk - S(16), y0 + S(8)), col, b0);
            } else {
                dl->AddText(ImVec2(xk - S(18), y1 + S(10)), IM_COL32(248, 113, 113, 240), "✂剪枝");
            }
        }
        ImGui::Dummy(ImVec2(w, h + S(2.0f)));
        ImGui::EndChild();
    } else if (q == 7) {
        /* 第 8 关: LDPC Tanner 因子图 60FPS 消息传递动画 */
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
        /* 第 9 关: Polar 二叉递归树 f/g/beta 波浪动画 */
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
    }
}

#endif /* EM3D_PIPELINE_INSPECTOR_HPP */
