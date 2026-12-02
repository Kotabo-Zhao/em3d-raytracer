/* visual_diagrams.hpp — 教学模式每一步专属交互式矢量原理图库 (12 组实时联动图形) */
#ifndef EM3D_VISUAL_DIAGRAMS_HPP
#define EM3D_VISUAL_DIAGRAMS_HPP

#include <math.h>
#include <stdio.h>
#include <algorithm>

static inline void vdiag_begin_box(ImVec2 &p0, float &w, float h, const char *title, ImU32 title_col) {
    ImDrawList *dl = ImGui::GetWindowDrawList();
    p0 = ImGui::GetCursorScreenPos();
    w = std::max(S(240.0f), ImGui::GetContentRegionAvail().x);
    ImU32 bg = g_dark_theme ? IM_COL32(11, 19, 34, 240) : IM_COL32(246, 250, 255, 255);
    ImU32 bd = g_dark_theme ? IM_COL32(46, 78, 122, 200) : IM_COL32(185, 204, 228, 255);
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), bg, S(6.0f));
    dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), bd, S(6.0f));
    if (title && title[0]) dl->AddText(ImVec2(p0.x + S(10), p0.y + S(5)), title_col, title);
}

/* 1. Q1: OFDM 循环前缀 CP“尾贴头”物理防拖尾示意图 */
static void vdiag_ofdm_cp() {
    ImVec2 p0; float w, h = S(86.0f);
    vdiag_begin_box(p0, w, h, "图解: OFDM 循环前缀 CP (把符号尾部复制到开头，挡住多径拖尾 ISI)", IM_COL32(56, 189, 248, 255));
    ImDrawList *dl = ImGui::GetWindowDrawList();
    float y0 = p0.y + S(38), bh = S(32);
    float cp_w = w * 0.16f, body_w = w * 0.62f, x0 = p0.x + w * 0.11f;
    /* CP 块 */
    dl->AddRectFilled(ImVec2(x0, y0), ImVec2(x0 + cp_w, y0 + bh), IM_COL32(245, 158, 11, 185), S(4.0f));
    dl->AddRect(ImVec2(x0, y0), ImVec2(x0 + cp_w, y0 + bh), IM_COL32(251, 191, 36, 255), S(4.0f), 0, 1.5f);
    dl->AddText(ImVec2(x0 + cp_w * 0.22f, y0 + S(8)), IM_COL32(15, 20, 30, 255), "CP 复制");
    /* 有效符号体 */
    dl->AddRectFilled(ImVec2(x0 + cp_w + S(2), y0), ImVec2(x0 + cp_w + body_w, y0 + bh), IM_COL32(24, 92, 138, 200), S(4.0f));
    dl->AddRect(ImVec2(x0 + cp_w + S(2), y0), ImVec2(x0 + cp_w + body_w, y0 + bh), IM_COL32(56, 189, 248, 240), S(4.0f));
    dl->AddText(ImVec2(x0 + cp_w + body_w * 0.25f, y0 + S(8)), IM_COL32(236, 244, 255, 255), "有效 OFDM 符号 (N_fft = 256 点)");
    /* 尾部高亮源块 */
    float tx0 = x0 + cp_w + body_w - cp_w;
    dl->AddRectFilled(ImVec2(tx0, y0), ImVec2(tx0 + cp_w, y0 + bh), IM_COL32(245, 158, 11, 185), S(4.0f));
    dl->AddText(ImVec2(tx0 + cp_w * 0.22f, y0 + S(8)), IM_COL32(15, 20, 30, 255), "尾部18点");
    /* 顶部弧线拷贝箭头 */
    ImVec2 a0(tx0 + cp_w * 0.5f, y0), a3(x0 + cp_w * 0.5f, y0);
    ImVec2 a1(tx0 + cp_w * 0.5f, y0 - S(18)), a2(x0 + cp_w * 0.5f, y0 - S(18));
    dl->AddBezierCubic(a0, a1, a2, a3, IM_COL32(251, 191, 36, 240), 1.8f);
    dl->AddTriangleFilled(a3, ImVec2(a3.x - S(4), a3.y - S(7)), ImVec2(a3.x + S(4), a3.y - S(7)), IM_COL32(251, 191, 36, 255));
    ImGui::Dummy(ImVec2(w, h + S(4)));
}

/* 2. Q2: 同极化 ULA (秩1崩溃) vs ±45° X-Pol 双极化 (满秩2) 天线对比图 */
static void vdiag_xpol_antennas(float xpd_db) {
    ImVec2 p0; float w, h = S(96.0f);
    vdiag_begin_box(p0, w, h, "图解: 为什么纯 LOS 下同极化 ULA 会秩塌缩，而 ±45° 双极化仍保双流？", IM_COL32(34, 211, 238, 255));
    ImDrawList *dl = ImGui::GetWindowDrawList();
    float mid = p0.x + w * 0.48f;
    dl->AddLine(ImVec2(mid, p0.y + S(26)), ImVec2(mid, p0.y + h - S(8)), IM_COL32(60, 88, 125, 140));
    /* 左: 同极化 ULA */
    float lx = p0.x + S(32), ly = p0.y + S(58);
    dl->AddLine(ImVec2(lx, ly - S(16)), ImVec2(lx, ly + S(16)), IM_COL32(248, 113, 113, 255), 3.0f);
    dl->AddLine(ImVec2(lx + S(18), ly - S(16)), ImVec2(lx + S(18), ly + S(16)), IM_COL32(248, 113, 113, 255), 3.0f);
    dl->AddLine(ImVec2(lx + S(28), ly - S(6)), ImVec2(mid - S(44), ly - S(6)), IM_COL32(248, 113, 113, 210), 2.0f);
    dl->AddLine(ImVec2(lx + S(28), ly + S(6)), ImVec2(mid - S(44), ly + S(6)), IM_COL32(248, 113, 113, 210), 2.0f);
    dl->AddText(ImVec2(lx + S(30), ly - S(24)), IM_COL32(248, 130, 130, 255), "同极化: 两路完全平行 → 秩1崩溃!");
    /* 右: ±45° X-Pol */
    float rx = mid + S(32);
    dl->AddLine(ImVec2(rx - S(12), ly + S(12)), ImVec2(rx + S(12), ly - S(12)), IM_COL32(52, 211, 153, 255), 3.0f);
    dl->AddLine(ImVec2(rx - S(12), ly - S(12)), ImVec2(rx + S(12), ly + S(12)), IM_COL32(56, 189, 248, 255), 3.0f);
    dl->AddLine(ImVec2(rx + S(22), ly - S(8)), ImVec2(p0.x + w - S(26), ly - S(8)), IM_COL32(52, 211, 153, 235), 2.4f);
    dl->AddLine(ImVec2(rx + S(22), ly + S(8)), ImVec2(p0.x + w - S(26), ly + S(8)), IM_COL32(56, 189, 248, 235), 2.4f);
    char xt[64]; snprintf(xt, sizeof(xt), "±45°正交双极化 (XPD=%.0fdB) → 满秩2!", xpd_db);
    dl->AddText(ImVec2(rx + S(24), ly - S(24)), IM_COL32(74, 222, 128, 255), xt);
    ImGui::Dummy(ImVec2(w, h + S(4)));
}

/* 3. Q3: 14 符号 × 导频时频栅格 (横向测 CFO, 纵向测 STO) */
static void vdiag_sync_grid() {
    ImVec2 p0; float w, h = S(96.0f);
    vdiag_begin_box(p0, w, h, "图解: 5G NR 时频栅格导频 (横向跨9符号测CFO, 纵向相邻导频测STO)", IM_COL32(251, 191, 36, 255));
    ImDrawList *dl = ImGui::GetWindowDrawList();
    float gx = p0.x + S(18), gy = p0.y + S(30);
    float cw = (w - S(160)) / 14.0f, ch = S(11.0f);
    for (int s = 0; s < 14; s++) {
        for (int k = 0; k < 5; k++) {
            bool is_pil = (s == 2 || s == 11) && (k % 2 == 0);
            ImU32 col = is_pil ? IM_COL32(251, 191, 36, 240) : IM_COL32(28, 44, 70, 210);
            dl->AddRectFilled(ImVec2(gx + s * cw, gy + k * ch), ImVec2(gx + (s + 1) * cw - 1.5f, gy + (k + 1) * ch - 1.5f), col, 2.0f);
        }
    }
    /* 横向 CFO 箭弧 l=2 -> l=11 */
    float x2 = gx + 2.5f * cw, x11 = gx + 11.5f * cw, ya = gy + 5.0f * ch + S(4);
    dl->AddLine(ImVec2(x2, ya), ImVec2(x11, ya), IM_COL32(56, 220, 248, 245), 2.0f);
    dl->AddText(ImVec2(0.5f * (x2 + x11) - S(42), ya + S(2)), IM_COL32(56, 220, 248, 255), "ΔT_DMRS → 细CFO");
    /* 纵向 STO 标注 */
    float sx = gx + 14.0f * cw + S(10);
    dl->AddLine(ImVec2(sx, gy + S(4)), ImVec2(sx, gy + 4.5f * ch), IM_COL32(251, 191, 36, 245), 2.0f);
    dl->AddText(ImVec2(sx + S(6), gy + S(14)), IM_COL32(251, 191, 36, 255), "Δf_pil\n→ 细STO");
    ImGui::Dummy(ImVec2(w, h + S(4)));
}

/* 4. Q4: DFT-CE 时延域加窗截断去噪示意图 */
static void vdiag_dft_window() {
    ImVec2 p0; float w, h = S(92.0f);
    vdiag_begin_box(p0, w, h, "图解: DFT-CE 时延域加窗 (真实多径集中在 CP 内, 窗外白噪一键清零!)", IM_COL32(52, 211, 153, 255));
    ImDrawList *dl = ImGui::GetWindowDrawList();
    float gx0 = p0.x + S(16), gx1 = p0.x + w - S(16), gy0 = p0.y + S(30), gy1 = p0.y + h - S(12);
    float cp_x = gx0 + (gx1 - gx0) * 0.24f;
    dl->AddRectFilled(ImVec2(gx0, gy0), ImVec2(cp_x, gy1), IM_COL32(16, 120, 82, 70), S(3.0f));
    dl->AddRect(ImVec2(gx0, gy0), ImVec2(cp_x, gy1), IM_COL32(52, 211, 153, 220), S(3.0f), 0, 1.5f);
    dl->AddText(ImVec2(gx0 + S(6), gy0 + S(2)), IM_COL32(74, 222, 128, 255), "保留 CP 窗");
    dl->AddText(ImVec2(cp_x + S(14), gy0 + S(2)), IM_COL32(248, 113, 113, 220), "窗外纯白噪声 → 全部置零 (×0)");
    for (int i = 0; i < 48; i++) {
        float x = gx0 + (gx1 - gx0) * (float)i / 47.0f;
        float mh = (i == 2) ? 0.85f : (i == 5 ? 0.58f : (i == 8 ? 0.35f : (0.12f + 0.08f * sinf(i * 2.3f))));
        ImU32 col = (x <= cp_x) ? IM_COL32(56, 220, 248, 245) : IM_COL32(248, 113, 113, 130);
        dl->AddLine(ImVec2(x, gy1), ImVec2(x, gy1 - mh * (gy1 - gy0 - S(14))), col, 2.2f);
    }
    ImGui::Dummy(ImVec2(w, h + S(4)));
}

/* 5. Q5: 2D 时频插值权重星形连线图 */
static void vdiag_2d_interp(float wf_center) {
    ImVec2 p0; float w, h = S(92.0f);
    vdiag_begin_box(p0, w, h, "图解: 2D Wiener/Jakes 插值 (周围稀疏导频按权重汇聚重建目标点 H(l,k))", IM_COL32(52, 211, 153, 255));
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 tgt(p0.x + w * 0.50f, p0.y + S(58));
    ImVec2 pils[4] = {
        ImVec2(p0.x + w * 0.20f, p0.y + S(36)), ImVec2(p0.x + w * 0.80f, p0.y + S(36)),
        ImVec2(p0.x + w * 0.20f, p0.y + S(78)), ImVec2(p0.x + w * 0.80f, p0.y + S(78))
    };
    float thick = clampf(wf_center * 5.0f, 1.4f, 4.0f);
    for (int i = 0; i < 4; i++) {
        dl->AddLine(pils[i], tgt, IM_COL32(56, 189, 248, 200), thick);
        dl->AddCircleFilled(pils[i], S(5.5f), IM_COL32(251, 191, 36, 245));
    }
    dl->AddCircleFilled(tgt, S(7.0f), IM_COL32(52, 211, 153, 255));
    dl->AddText(ImVec2(tgt.x - S(26), tgt.y - S(22)), IM_COL32(110, 252, 195, 255), "H_2D(l,k)");
    dl->AddText(ImVec2(p0.x + w * 0.04f, p0.y + S(50)), IM_COL32(251, 191, 36, 230), "导频 l=2");
    dl->AddText(ImVec2(p0.x + w * 0.83f, p0.y + S(50)), IM_COL32(251, 191, 36, 230), "导频 l=11");
    ImGui::Dummy(ImVec2(w, h + S(4)));
}

/* 6. Q7: ZF 噪声球爆炸 vs MMSE 稳态压缩对比图 */
static void vdiag_zf_vs_mmse_sphere(float cond_k) {
    ImVec2 p0; float w, h = S(98.0f);
    vdiag_begin_box(p0, w, h, "图解: 噪声球放大对比 (条件数 κ 越大, ZF 把噪声球拉成巨型椭圆, MMSE 稳住半径!)", IM_COL32(192, 132, 252, 255));
    ImDrawList *dl = ImGui::GetWindowDrawList();
    float mid = p0.x + w * 0.50f, cy = p0.y + S(60);
    dl->AddLine(ImVec2(mid, p0.y + S(26)), ImVec2(mid, p0.y + h - S(8)), IM_COL32(60, 88, 125, 140));

    float r_base = S(12.0f);
    float zf_a = std::min(w * 0.21f, r_base * std::min(5.0f, cond_k));
    float mm_a = std::min(w * 0.16f, r_base * std::min(2.2f, 0.8f + 0.35f * cond_k));
    /* 左: ZF */
    ImVec2 c1(p0.x + w * 0.25f, cy);
    dl->AddCircle(c1, r_base, IM_COL32(120, 145, 180, 120), 24, 1.0f);
    ImVec2 e1[37];
    for (int i = 0; i <= 36; i++) {
        float t = (float)i * 6.2831853f / 36.0f;
        e1[i] = ImVec2(c1.x + zf_a * cosf(t), c1.y + r_base * 0.85f * sinf(t));
    }
    dl->AddPolyline(e1, 37, IM_COL32(248, 113, 113, 255), 0, 2.4f);
    dl->AddText(ImVec2(p0.x + S(12), p0.y + S(26)), IM_COL32(248, 130, 130, 255), "ZF: 噪声被拉长爆炸");
    /* 右: MMSE */
    ImVec2 c2(p0.x + w * 0.75f, cy);
    dl->AddCircle(c2, r_base, IM_COL32(120, 145, 180, 120), 24, 1.0f);
    ImVec2 e2[37];
    for (int i = 0; i <= 36; i++) {
        float t = (float)i * 6.2831853f / 36.0f;
        e2[i] = ImVec2(c2.x + mm_a * cosf(t), c2.y + r_base * 0.85f * sinf(t));
    }
    dl->AddPolyline(e2, 37, IM_COL32(52, 211, 153, 255), 0, 2.4f);
    dl->AddText(ImVec2(mid + S(12), p0.y + S(26)), IM_COL32(74, 222, 128, 255), "MMSE: +σ²I 压住噪声球");
    ImGui::Dummy(ImVec2(w, h + S(4)));
}

/* 7. Q8: LDPC Tanner 二分图实时消息投票纠错动画 */
static void vdiag_ldpc_tanner(float q0, float q1, float q2, float m_c2v, float app_new) {
    ImVec2 p0; float w, h = S(104.0f);
    vdiag_begin_box(p0, w, h, "图解: LDPC Tanner 校验节点投票 (绿邻居 q1,q2 把噪翻的红比特 q0 翻正!)", IM_COL32(74, 222, 128, 255));
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 cn(p0.x + w * 0.50f, p0.y + S(78));
    ImVec2 v0(p0.x + w * 0.18f, p0.y + S(44));
    ImVec2 v1(p0.x + w * 0.50f, p0.y + S(38));
    ImVec2 v2(p0.x + w * 0.82f, p0.y + S(44));
    dl->AddLine(v1, cn, IM_COL32(52, 211, 153, 220), 2.0f);
    dl->AddLine(v2, cn, IM_COL32(52, 211, 153, 220), 2.0f);
    dl->AddLine(cn, v0, IM_COL32(251, 191, 36, 255), 2.8f);

    bool fixed = (app_new >= 0.0f);
    ImU32 c0 = fixed ? IM_COL32(34, 197, 94, 235) : IM_COL32(239, 68, 68, 235);
    dl->AddCircleFilled(v0, S(16), c0);
    dl->AddCircleFilled(v1, S(14), q1 >= 0 ? IM_COL32(22, 145, 102, 235) : IM_COL32(215, 75, 75, 235));
    dl->AddCircleFilled(v2, S(14), q2 >= 0 ? IM_COL32(22, 145, 102, 235) : IM_COL32(215, 75, 75, 235));
    dl->AddRectFilled(ImVec2(cn.x - S(16), cn.y - S(12)), ImVec2(cn.x + S(16), cn.y + S(12)), IM_COL32(56, 130, 210, 240), S(4.0f));
    dl->AddText(ImVec2(cn.x - S(11), cn.y - S(7)), IM_COL32(255, 255, 255, 255), "⊕");

    char s0[32], s1[24], s2[24], sm[40];
    snprintf(s0, sizeof(s0), "APP'=%+.1f", app_new);
    snprintf(s1, sizeof(s1), "%+.1f", q1);
    snprintf(s2, sizeof(s2), "%+.1f", q2);
    snprintf(sm, sizeof(sm), "投票 m=%+.1f", m_c2v);
    dl->AddText(ImVec2(v0.x - S(26), v0.y + S(18)), fixed ? IM_COL32(74, 222, 128, 255) : IM_COL32(248, 113, 113, 255), s0);
    dl->AddText(ImVec2(v1.x - S(12), v1.y - S(7)), IM_COL32(255, 255, 255, 255), s1);
    dl->AddText(ImVec2(v2.x - S(12), v2.y - S(7)), IM_COL32(255, 255, 255, 255), s2);
    dl->AddText(ImVec2(p0.x + w * 0.24f, p0.y + S(74)), IM_COL32(251, 191, 36, 255), sm);
    ImGui::Dummy(ImVec2(w, h + S(4)));
}

/* 8. Q10: 2阵元极坐标波束方向图 (Beamforming Polar Pattern) + SVD 管道图 */
static void vdiag_pmi_beam_polar(float phi_deg, int best_pmi) {
    ImVec2 p0; float w, h = S(112.0f);
    vdiag_begin_box(p0, w, h, "图解: Type I PMI 波束方向图 (绿瓣=选中码字波束, 红箭=UE方向自动对齐!)", IM_COL32(244, 114, 182, 255));
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 c(p0.x + w * 0.28f, p0.y + S(68));
    float rad = S(36.0f);
    dl->AddCircle(c, rad, IM_COL32(60, 88, 125, 110), 32, 1.0f);
    static const float w_ang[4] = { 0.0f, 1.5707963f, 3.1415926f, -1.5707963f };
    float wa = w_ang[best_pmi & 3];
    ImVec2 lobe[65];
    for (int i = 0; i <= 64; i++) {
        float th = (float)i * 6.2831853f / 64.0f;
        float gain = 0.5f * sqrtf(std::max(0.0f, 2.0f + 2.0f * cosf(th + wa)));
        lobe[i] = ImVec2(c.x + rad * gain * cosf(th), c.y - rad * gain * sinf(th));
    }
    dl->AddPolyline(lobe, 65, IM_COL32(52, 211, 153, 255), 0, 2.4f);
    float phi_r = phi_deg * 3.14159265f / 180.0f;
    ImVec2 ue(c.x + rad * 0.95f * cosf(phi_r), c.y - rad * 0.95f * sinf(phi_r));
    dl->AddLine(c, ue, IM_COL32(248, 113, 113, 255), 2.4f);
    dl->AddCircleFilled(ue, S(4.0f), IM_COL32(248, 113, 113, 255));

    /* 右半区: SVD 两条空间子管道 */
    float px0 = p0.x + w * 0.54f, px1 = p0.x + w - S(18);
    float s1 = std::max(0.1f, g_nr.singular_s1), s2 = std::max(0.02f, g_nr.singular_s2);
    float h1 = S(18.0f), h2 = std::max(S(4.0f), h1 * (s2 / s1));
    dl->AddText(ImVec2(px0, p0.y + S(26)), IM_COL32(140, 225, 255, 255), "SVD 空间子管道宽度 (σ1 vs σ2):");
    dl->AddRectFilled(ImVec2(px0, p0.y + S(48)), ImVec2(px1, p0.y + S(48) + h1), IM_COL32(52, 211, 153, 190), S(4.0f));
    dl->AddText(ImVec2(px0 + S(6), p0.y + S(49)), IM_COL32(10, 20, 30, 255), "流 0 (强管道 σ1)");
    dl->AddRectFilled(ImVec2(px0, p0.y + S(76)), ImVec2(px1, p0.y + S(76) + h2), IM_COL32(251, 191, 36, 190), S(3.0f));
    dl->AddText(ImVec2(px0 + S(6), p0.y + S(76) + h2 + S(2)), IM_COL32(251, 191, 36, 240), "流 1 (弱管道 σ2)");
    ImGui::Dummy(ImVec2(w, h + S(4)));
}


/* 9. Q6: Fused NE 信号剥离示意图 (H_raw - H_est = 纯噪声+干扰残差) */
static void vdiag_ne_residual() {
    ImVec2 p0; float w, h = S(88.0f);
    vdiag_begin_box(p0, w, h, "图解: Fused NE 残差提取 (含噪导频 H_raw 减去平滑 H_est = 纯噪声/干扰 n_p)", IM_COL32(248, 113, 113, 255));
    ImDrawList *dl = ImGui::GetWindowDrawList();
    float bw = (w - S(52)) / 3.0f, y0 = p0.y + S(32), bh = S(44);
    const char *lbl[3] = { "含噪 H_raw", "平滑 H_est", "纯残差 n_p" };
    ImU32 cols[3] = { IM_COL32(251, 191, 36, 235), IM_COL32(56, 220, 248, 235), IM_COL32(248, 113, 113, 245) };
    for (int k = 0; k < 3; k++) {
        float x0 = p0.x + S(12) + k * (bw + S(14));
        dl->AddRect(ImVec2(x0, y0), ImVec2(x0 + bw, y0 + bh), IM_COL32(55, 82, 118, 150), S(3.0f));
        ImVec2 pts[20];
        for (int i = 0; i < 20; i++) {
            float t = (float)i / 19.0f;
            float base = 0.5f + 0.25f * sinf(t * 5.0f);
            float noise = 0.18f * sinf(i * 4.7f + 0.8f);
            float v = (k == 0) ? (base + noise) : ((k == 1) ? base : (0.5f + noise * 1.4f));
            pts[i] = ImVec2(x0 + 3.0f + (bw - 6.0f) * t, y0 + bh - 4.0f - clampf(v, 0.08f, 0.92f) * (bh - 8.0f));
        }
        dl->AddPolyline(pts, 20, cols[k], 0, 2.0f);
        dl->AddText(ImVec2(x0 + S(4), y0 + S(2)), cols[k], lbl[k]);
        if (k < 2) dl->AddText(ImVec2(x0 + bw + S(3), y0 + bh * 0.35f), IM_COL32(220, 235, 250, 240), k == 0 ? "-" : "=");
    }
    ImGui::Dummy(ImVec2(w, h + S(4)));
}

/* 10. Q9: HARQ-IR 环形缓冲区 RV 0->2->3->1 增量冗余软合并图 */
static void vdiag_harq_ring(int tx_used) {
    ImVec2 p0; float w, h = S(96.0f);
    vdiag_begin_box(p0, w, h, "图解: HARQ-IR 环形软缓冲 (每次重传发新校验位, LLR 能量逐轮叠加!)", IM_COL32(74, 222, 128, 255));
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 c(p0.x + w * 0.24f, p0.y + S(60));
    float r = S(26.0f);
    dl->AddCircle(c, r, IM_COL32(60, 88, 125, 160), 32, 4.0f);
    ImU32 rcols[4] = { IM_COL32(56, 189, 248, 255), IM_COL32(52, 211, 153, 255), IM_COL32(251, 191, 36, 255), IM_COL32(244, 114, 182, 255) };
    const char *rnm[4] = { "1st: RV0 (系统+校验)", "2nd: RV2 (新校验位)", "3rd: RV3 (新校验位)", "4th: RV1 (补全合并)" };
    int used = std::max(1, std::min(4, tx_used));
    for (int k = 0; k < used; k++) {
        float a0 = k * 1.5707963f, a1 = a0 + 1.45f;
        dl->PathArcTo(c, r, a0, a1, 16);
        dl->PathStroke(rcols[k], 0, 5.0f);
    }
    for (int k = 0; k < 4; k++) {
        float y = p0.y + S(28) + k * S(16);
        bool on = (k < used);
        dl->AddCircleFilled(ImVec2(p0.x + w * 0.48f, y + S(6)), S(4.0f), on ? rcols[k] : IM_COL32(65, 78, 98, 180));
        dl->AddText(ImVec2(p0.x + w * 0.51f, y), on ? IM_COL32(236, 244, 255, 255) : IM_COL32(120, 138, 165, 180), rnm[k]);
    }
    ImGui::Dummy(ImVec2(w, h + S(4)));
}

#endif /* EM3D_VISUAL_DIAGRAMS_HPP */

