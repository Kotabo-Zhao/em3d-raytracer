/* ws_edu.hpp — ⑤ 课程与交互实验工作区 (统一 M01~M14 体系目录: 原理+10关交互沙盒+步进动画+排障+自动评分) */
#ifndef EM3D_WS_EDU_HPP
#define EM3D_WS_EDU_HPP

static int edu_mod_primary_quest(int mod_idx) {
    static const int map_q[14] = {
        7,  /* M01: 调制与 AWGN 下的 LLR -> Q8 折叠LLR与LDPC */
        0,  /* M02: CRC 与 Gold 加扰 -> Q1 发射与OFDM/ADC */
        7,  /* M03: LDPC 分层 min-sum 译码 -> Q8 折叠LLR与LDPC */
        8,  /* M04: 速率匹配与 HARQ -> Q9 HARQ与PDCCH Polar */
        0,  /* M05: OFDM 参数集与资源网格 -> Q1 发射与OFDM/ADC */
        1,  /* M06: TR 38.901 信道与路损 -> Q2 多径与双极化信道 */
        2,  /* M07: 冷启动小区搜索与 CFO -> Q3 两级CFO/STO同步 */
        4,  /* M08: 信道估计 LS/DFT/LMMSE -> Q5 2D Wiener信道估计 (旁挂 Q4 RAWCE) */
        6,  /* M09: MIMO 检测与 IRC -> Q7 MIMO检测全过程 (旁挂 Q6 Fused NE) */
        9,  /* M10: 外环链路自适应 OLLA -> Q10 闭环CSI/SVD/PMI */
        -1, /* M11: 射频损伤与 DPD -> 联动 ② 射频前端 DFE */
        -1, /* M12: 定点化与 bit-true -> 联动 ④ 数字IC/RTL */
        -1, /* M13: 系统级网规 -> 联动 ③ 系统级网规 */
        -1  /* M14: BLER 统计与置信区间 -> 联动 ② SNR扫频 */
    };
    return (mod_idx >= 0 && mod_idx < 14) ? map_q[mod_idx] : -1;
}

static void draw_edu_workspace(void) {
    static int s_prob = 0, s_cause = 0, s_ntb = 10;
    static int s_quiz_sel[64][EDU_MAX_QUIZ];
    static char s_quiz_num[64][EDU_MAX_QUIZ][24];
    static int s_fault_ans[32];
    static bool s_init = false;
    static bool s_have_sym = false;
    static EduSymptom s_sym[2];
    static int s_sym_prob = -1;
    static double s_score = -1, s_max = 0;
    static char s_grade_msg[160] = "";
    static int s_sub_quest_alt = 0;
    if (!s_init) {
        memset(s_quiz_sel, -1, sizeof(s_quiz_sel));
        memset(s_quiz_num, 0, sizeof(s_quiz_num));
        memset(s_fault_ans, 0, sizeof(s_fault_ans));
        s_init = true;
    }

    const int nm = edu_module_count() < 64 ? edu_module_count() : 64;
    const int np = edu_problem_count() < 32 ? edu_problem_count() : 32;
    if (g_edu_sel_mod < 0) g_edu_sel_mod = 0;
    if (g_edu_sel_mod >= nm) g_edu_sel_mod = nm - 1;

    float avail_w = ImGui::GetContentRegionAvail().x;
    float avail_h = ImGui::GetContentRegionAvail().y;
    float left_w  = clampf(avail_w * 0.22f, S(230.0f), S(300.0f));

    ImGui::BeginChild("##EduModDir", ImVec2(left_w, avail_h), true);
    ImGui::TextColored(ImVec4(0.45f, 0.88f, 1.0f, 1.0f), "通信全栈课程目录 (M01~M14)");
    ImGui::TextDisabled("统一融合 10 关交互实验 + 步进动画");
    ImGui::Separator();
    for (int i = 0; i < nm; i++) {
        const EduModule *mi = edu_module(i);
        bool sel = (g_edu_sel_mod == i);
        int pq = edu_mod_primary_quest(i);
        char lbl[160];
        snprintf(lbl, sizeof(lbl), "%s [%s] %s%s", mi->id, mi->level, mi->title, (pq >= 0) ? " [实验]" : " [实操]");
        if (ImGui::Selectable(lbl, sel)) {
            g_edu_sel_mod = i;
            s_sub_quest_alt = 0;
        }
    }
    ImGui::EndChild();

    ImGui::SameLine();

    ImGui::BeginChild("##EduModDetail", ImVec2(0, avail_h), true);
    const EduModule *m = edu_module(g_edu_sel_mod);
    ImGui::TextColored(ImVec4(0.32f, 0.94f, 0.72f, 1.0f), "%s [%s] %s", m->id, m->level, m->title);
    if (g_edu_sel_mod == 10) {
        ImGui::SameLine();
        if (ImGui::SmallButton("前往 ② 射频前端 DFE 实操 ->")) { g_rf_link_tab_req = 0; g_active_workspace = 1; }
    } else if (g_edu_sel_mod == 11) {
        ImGui::SameLine();
        if (ImGui::SmallButton("前往 ④ 数字IC/RTL 定点验证 ->")) { g_ic_rtl_tab_req = 1; g_active_workspace = 3; }
    } else if (g_edu_sel_mod == 12) {
        ImGui::SameLine();
        if (ImGui::SmallButton("前往 ③ 系统级网规实操 ->")) { g_active_workspace = 2; }
    } else if (g_edu_sel_mod == 13) {
        ImGui::SameLine();
        if (ImGui::SmallButton("前往 ② SNR 扫频统计 ->")) { g_rf_link_tab_req = 3; g_active_workspace = 1; }
    }
    ImGui::Separator();

    if (ImGui::BeginTabBar("##EduModTabs")) {
        int pq = edu_mod_primary_quest(g_edu_sel_mod);

        if (ImGui::BeginTabItem("原理、交互实验与步进动画")) {
            ImGui::BeginChild("##EduTab1Body", ImVec2(-1, -1), false);
            if (ImGui::CollapsingHeader("模块讲义 (原理 / 公式 / 代码 / CLI 实验 / 随堂自测)", (pq < 0) ? ImGuiTreeNodeFlags_DefaultOpen : 0)) {
                ImGui::TextWrapped("原理: %s", m->principle);
                ImGui::TextWrapped("公式: %s", m->formula);
                ImGui::TextWrapped("代码: %s", m->code);
                ImGui::TextWrapped("可视化: %s", m->visual);
                ImGui::TextWrapped("实验: %s", m->lab_cmd);
                ImGui::SameLine(); if (ImGui::SmallButton("复制命令##edulab")) ImGui::SetClipboardText(m->lab_cmd);
                ImGui::TextWrapped("预期: %s", m->lab_expect);
                for (int q = 0; q < m->n_quiz; q++) {
                    const EduQuiz *z = &m->quiz[q];
                    ImGui::PushID(g_edu_sel_mod * 8 + q);
                    ImGui::TextWrapped("自测 %s: %s", z->id, z->question);
                    if (z->options) {
                        char opts[512]; snprintf(opts, sizeof(opts), "%s", z->options);
                        const char *items[8]; int n = 0;
                        for (char *t = strtok(opts, "|"); t && n < 8; t = strtok(NULL, "|")) items[n++] = t;
                        ImGui::Combo("##q", &s_quiz_sel[g_edu_sel_mod][q], items, n);
                    } else {
                        ImGui::InputText("数值##qn", s_quiz_num[g_edu_sel_mod][q], sizeof(s_quiz_num[0][0]));
                    }
                    ImGui::PopID();
                }
            }
            draw_anim_module_section(m->id);

            if (pq >= 0) {
                ImGui::Separator();
                int active_q = pq;
                if (g_edu_sel_mod == 7) {
                    ImGui::RadioButton("实验 A: 2D Wiener 信道估计 (Q5)##m8a", &s_sub_quest_alt, 0); ImGui::SameLine();
                    ImGui::RadioButton("实验 B: RAWCE 与 CDM2/4 解扩 (Q4)##m8b", &s_sub_quest_alt, 1);
                    active_q = s_sub_quest_alt ? 3 : 4;
                } else if (g_edu_sel_mod == 8) {
                    ImGui::RadioButton("实验 A: MIMO 检测全过程 (Q7)##m9a", &s_sub_quest_alt, 0); ImGui::SameLine();
                    ImGui::RadioButton("实验 B: Fused NE 与 Cholesky 白化 (Q6)##m9b", &s_sub_quest_alt, 1);
                    active_q = s_sub_quest_alt ? 5 : 6;
                }
                draw_quest_body_embedded(active_q);
            }
            ImGui::EndChild();
            ImGui::EndTabItem();
        }

        if (ImGui::BeginTabItem("排障实战 (隐藏故障注入)")) {
            ImGui::BeginChild("##EduTab2Body", ImVec2(-1, -1), false);
            ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.35f, 1.0f), "排障题库 (%d 道, 隐藏故障注入接收端并测量症状)", np);
            char lbl[160];
            const EduProblem *p = edu_problem(s_prob);
            snprintf(lbl, sizeof(lbl), "%s [%s] %s", p->id, p->level, p->title);
            if (ImGui::BeginCombo("选择排障题##eduprob", lbl)) {
                for (int i = 0; i < np; i++) {
                    const EduProblem *pi = edu_problem(i);
                    snprintf(lbl, sizeof(lbl), "%s [%s] %s", pi->id, pi->level, pi->title);
                    if (ImGui::Selectable(lbl, i == s_prob)) s_prob = i;
                }
                ImGui::EndCombo();
            }
            p = edu_problem(s_prob);
            ImGui::TextWrapped("现象: %s", p->symptom);
            ImGui::TextWrapped("场景: %s", p->setup);
            ImGui::SliderInt("测量 TB 数##eduntb", &s_ntb, 4, 60);
            if (ImGui::Button("测量症状 (故障 vs 参考)##edumeas")) {
                s_have_sym = edu_problem_measure(p, 1, s_ntb, &s_sym[0]) == 0 && edu_problem_measure(p, 0, s_ntb, &s_sym[1]) == 0;
                s_sym_prob = s_prob;
            }
            if (s_have_sym && s_sym_prob == s_prob && ImGui::BeginTable("##edusym", 3, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingStretchSame)) {
                ImGui::TableSetupColumn("指标"); ImGui::TableSetupColumn("带故障"); ImGui::TableSetupColumn("参考");
                ImGui::TableHeadersRow();
                const char *names[] = { "BLER", "首传 BLER", "EVM (%)", "后均衡 SINR (dB)", "CE MSE (dB)", "噪声估计", "|LLR| 均值" };
                for (int r = 0; r < 7; r++) {
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn(); ImGui::TextUnformatted(names[r]);
                    for (int k = 0; k < 2; k++) {
                        const EduSymptom &s = s_sym[k];
                        const double v[] = { s.bler, s.bler_first_tx, s.evm_pct, s.post_sinr_db, s.ce_mse_db, s.ne_est_var, s.llr_mean_abs };
                        ImGui::TableNextColumn(); ImGui::Text("%.4g", v[r]);
                    }
                }
                ImGui::EndTable();
            }
            if (ImGui::TreeNode("症状提示##eduhint")) { ImGui::TextWrapped("%s", p->hint); ImGui::TreePop(); }
            const char *causes[NR_FAULT_COUNT];
            causes[0] = "(未作答)";
            for (int f = 1; f < NR_FAULT_COUNT; f++) causes[f] = nr_fault_name(f);
            s_cause = s_fault_ans[s_prob];
            if (ImGui::Combo("提交根因判断##educause", &s_cause, causes, NR_FAULT_COUNT)) s_fault_ans[s_prob] = s_cause;
            if (s_cause > 0) {
                if (s_cause == p->fault) ImGui::TextColored(ImVec4(0.32f, 0.96f, 0.62f, 1.0f), "✓ 正确。%s", p->fix);
                else ImGui::TextColored(ImVec4(0.98f, 0.45f, 0.45f, 1.0f), "✗ 不对, 对比带故障/参考两列再找找");
            }
            ImGui::EndChild();
            ImGui::EndTabItem();
        }

        if (ImGui::BeginTabItem("自动评分与作业导出")) {
            ImGui::BeginChild("##EduTab3Body", ImVec2(-1, -1), false);
            ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.65f, 1.0f), "汇总所有模块自测、排障题与学员算法插槽，一键自动评分并导出 JSON 报告");
            ImGui::Separator();
            if (ImGui::Button("一键评分 → edu_grade.json##edugrade")) {
                std::string a = "{\"student\":\"gui\",\"faults\":{";
                bool first = true;
                for (int i = 0; i < np; i++) if (s_fault_ans[i] > 0) {
                    a += first ? "" : ","; first = false;
                    a += "\""; a += edu_problem(i)->id; a += "\":\""; a += nr_fault_name(s_fault_ans[i]); a += "\"";
                }
                a += "},\"quiz\":{"; first = true;
                for (int i = 0; i < nm; i++) {
                    const EduModule *mi = edu_module(i);
                    for (int q = 0; q < mi->n_quiz; q++) {
                        std::string v;
                        if (mi->quiz[q].options) { if (s_quiz_sel[i][q] >= 0) v = std::string(1, (char)('A' + s_quiz_sel[i][q])); }
                        else v = s_quiz_num[i][q];
                        if (v.empty() || v.find('"') != std::string::npos || v.find('\\') != std::string::npos) continue;
                        a += first ? "" : ","; first = false;
                        a += "\""; a += mi->quiz[q].id; a += "\":\""; a += v; a += "\"";
                    }
                }
                a += "}}";
                std::vector<char> out(1 << 18);
                int n = edu_grade_all(a.c_str(), 10, out.data(), out.size(), &s_score, &s_max);
                if (n < 0) snprintf(s_grade_msg, sizeof(s_grade_msg), "评分失败 (答案 JSON 无效)");
                else {
                    FILE *f = fopen("edu_grade.json", "wb");
                    if (f) { fwrite(out.data(), 1, strlen(out.data()), f); fclose(f); }
                    snprintf(s_grade_msg, sizeof(s_grade_msg), "得分 %.1f / %.0f%s", s_score, s_max, f ? " (已写 edu_grade.json)" : " (写文件失败)");
                }
            }
            if (s_grade_msg[0]) ImGui::TextColored(ImVec4(0.32f, 0.95f, 0.65f, 1.0f), "%s", s_grade_msg);
            ImGui::TextDisabled("学员插槽: 用 em3d_cli edu grade --slot-lib 或 Python 绑定注册 student_<slot> 后评分");
            ImGui::EndChild();
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
    ImGui::EndChild();
}

#endif /* EM3D_WS_EDU_HPP */
