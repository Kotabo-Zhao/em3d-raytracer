/* test_edu.c — P7 教学平台: 课程模块六段式 / 排障题库 (每个故障都有可测症状) / 学员插槽三层评分 / 一键评分 JSON */
#include "test_harness.h"
#include "em3d/edu.h"
#include "em3d/nr_phy.h"
#include "em3d/channel.h"
#include "em3d/json.h"
#include <string.h>
#include <stdlib.h>

static int nonempty(const char *s) { return s && *s; }

static void test_modules(void) {
    const int n = edu_module_count();
    CHECK("modules: >= 12 course modules", n >= 12);
    int six = 1, quiz_ok = 1, uniq = 1, nq = 0, lab_cli = 1;
    for (int i = 0; i < n; i++) {
        const EduModule *m = edu_module(i);
        six &= nonempty(m->id) && nonempty(m->title) && nonempty(m->level) && nonempty(m->principle) && nonempty(m->formula)
            && nonempty(m->code) && nonempty(m->visual) && nonempty(m->lab_cmd) && nonempty(m->lab_expect);
        lab_cli &= !strncmp(m->lab_cmd, "em3d_cli ", 9);
        quiz_ok &= m->n_quiz >= 1 && m->n_quiz <= EDU_MAX_QUIZ;
        for (int q = 0; q < m->n_quiz; q++) {
            const EduQuiz *z = &m->quiz[q];
            nq++;
            quiz_ok &= nonempty(z->id) && nonempty(z->question) && nonempty(z->answer) && !strncmp(z->id, m->id, strlen(m->id));
            if (z->options) {   /* 选择题: 答案字母必须出现在选项里 */
                char key[4] = { z->answer[0], '.', 0, 0 };
                quiz_ok &= z->answer[1] == 0 && strstr(z->options, key) != NULL;
            } else {
                quiz_ok &= strstr(z->answer, "±") != NULL;
            }
        }
        for (int j = 0; j < i; j++) uniq &= strcmp(edu_module(j)->id, m->id) != 0;
    }
    CHECK("modules: every module has all six parts (principle/formula/code/visual/lab/expect)", six);
    CHECK("modules: lab step is a runnable em3d_cli command", lab_cli);
    CHECK("modules: quizzes well-formed (choice letter in options, numeric has ±tol)", quiz_ok && nq >= n);
    CHECK("modules: ids unique", uniq);
    CHECK("modules: out-of-range index -> NULL", edu_module(-1) == NULL && edu_module(n) == NULL);
}

/* 症状显著: BLER 变化 >= 0.25, 或 EVM / 噪声估计 / LLR 幅度变化 >= 1.5 倍, 或 CE NMSE 变化 >= 3 dB */
static int distinct(const EduSymptom *a, const EduSymptom *b) {
    double r_evm = (b->evm_pct + 1e-9) / (a->evm_pct + 1e-9), r_nv = (b->ne_est_var + 1e-9) / (a->ne_est_var + 1e-9);
    double r_llr = (b->llr_mean_abs + 1e-9) / (a->llr_mean_abs + 1e-9);
    return fabs(b->bler - a->bler) >= 0.25 || r_evm >= 1.5 || r_evm <= 1 / 1.5 || r_nv >= 1.5 || r_nv <= 1 / 1.5
        || r_llr >= 1.5 || r_llr <= 1 / 1.5 || fabs(b->ce_mse_db - a->ce_mse_db) >= 3.0;
}

static void test_problems(void) {
    const int n = edu_problem_count();
    CHECK("faults: >= 15 troubleshooting problems", n >= 15);
    int covered[NR_FAULT_COUNT] = { 0 }, fields = 1, names = 1;
    for (int i = 0; i < n; i++) {
        const EduProblem *p = edu_problem(i);
        fields &= nonempty(p->id) && nonempty(p->title) && nonempty(p->symptom) && nonempty(p->setup) && nonempty(p->hint) && nonempty(p->fix);
        names &= p->fault > 0 && p->fault < NR_FAULT_COUNT && nr_fault_name(p->fault) != NULL;
        if (p->fault > 0 && p->fault < NR_FAULT_COUNT) covered[p->fault]++;
    }
    int all = 1;
    for (int f = 1; f < NR_FAULT_COUNT; f++) all &= covered[f] > 0;
    CHECK("faults: every problem has symptom/setup/hint/fix and a valid fault", fields && names);
    CHECK("faults: all fault types are used by at least one problem", all);
    CHECK("faults: fault names in range, none/out-of-range handled",
          !strcmp(nr_fault_name(0), "none") && nr_fault_name(NR_FAULT_COUNT) == NULL && nr_fault_name(-1) == NULL);

    int setup_ok = 1, n_distinct = 0, ref_clean = 1;
    char bad[128] = "";
    for (int i = 0; i < n; i++) {
        const EduProblem *p = edu_problem(i);
        NrCfg c; PathList pl;
        setup_ok &= edu_problem_setup(p, 1, &c, &pl) == 0 && c.fault == p->fault;
        setup_ok &= edu_problem_setup(p, 0, &c, &pl) == 0 && c.fault == 0;
        EduSymptom a, b;
        if (edu_problem_measure(p, 0, 6, &a) || edu_problem_measure(p, 1, 6, &b)) { setup_ok = 0; continue; }
        if (distinct(&a, &b)) n_distinct++;
        else snprintf(bad + strlen(bad), sizeof(bad) - strlen(bad), " %s", p->id);
        /* 除 HARQ 题 (参考首传即失败, 靠重传) 外, 参考场景应能正常通过 */
        if (p->fault != NR_FAULT_RV_ORDER && p->fault != NR_FAULT_HARQ_NO_COMBINE) ref_clean &= a.bler <= 0.2;
    }
    CHECK("faults: every scenario builds (with / without fault)", setup_ok);
    if (n_distinct != n) printf("  no symptom:%s\n", bad);
    CHECK("faults: every injected fault has a measurable symptom vs reference", n_distinct == n);
    CHECK("faults: reference (fault-free) scenarios decode (BLER <= 0.2)", ref_clean);

    EduProblem q = *edu_problem(0);
    NrCfg c; PathList pl;
    q.setup = "chan=awgn;no_such_field=1"; int e1 = edu_problem_setup(&q, 0, &c, &pl);
    q.setup = "chan=mars"; int e2 = edu_problem_setup(&q, 0, &c, &pl);
    q.setup = "mcs"; int e3 = edu_problem_setup(&q, 0, &c, &pl);
    q.setup = "chan=awgn;delay_ns=500"; int e4 = edu_problem_setup(&q, 0, &c, &pl);
    CHECK("faults: setup rejects unknown key / channel / malformed token", e1 < 0 && e2 < 0 && e3 < 0);
    PathList p0; chan_make_preset(CHAN_PRESET_AWGN, 3.5, 42, &p0);
    CHECK("faults: delay_ns shifts every path and tau0 by the extra delay", e4 == 0 && pl.n == p0.n && pl.n >= 1
          && fabs(pl.p[0].delay_ns - p0.p[0].delay_ns - 500.0) < 1e-9 && fabs(pl.tau0_ns - p0.tau0_ns - 500.0) < 1e-9);
}

/* ---- 故意写错的学员实现 ---- */
static uint32_t bad_crc(const uint8_t *b, int n) { return edu_ref_crc24a(b, n > 0 ? n - 1 : 0); }   /* 循环少算最后一位 */
static void bad_gold(uint32_t ci, int n, uint8_t *o) { edu_ref_gold(ci + 1, n, o); }
static void bad_llr(const float *iq, int ns, int qm, float nv, float *l) { edu_ref_llr(iq, ns, qm, nv, l); for (int i = 0; i < ns * qm; i++) l[i] = -l[i]; }
static void bad_fft(const float *in, float *out, int n) { edu_ref_fft(in, out, n); for (int i = 0; i < n; i++) out[2 * i + 1] = -out[2 * i + 1]; }
static void bad_cnu(const float *in, int d, float off, float *out) { (void)off; edu_ref_cnu(in, d, 0.0f, out); }

static void test_slots(void) {
    CHECK("slots: 5 student slots with docs", edu_slot_count() == 5 && nonempty(edu_slot_doc(0)) && edu_slot_name(5) == NULL);
    CHECK("slots: unknown slot name rejected", edu_slot_set("no_such_slot", NULL) < 0);
    edu_slot_reset_all();
    int full = 1;
    for (int i = 0; i < edu_slot_count(); i++) {
        EduSlotGrade g;
        full &= edu_grade_slot(i, 3, &g) == 0 && fabs(g.score - g.max_score) < 1e-9 && g.l2_first_bad < 0;
    }
    CHECK("slots: reference implementations get full marks on L1/L2/L3", full);
    CHECK("slots: crc24a/gold not registered -> nr_phy uses built-in", edu_slot_crc24a() == NULL && edu_slot_gold() == NULL);

    EduSlotGrade g;
    edu_slot_set("crc24a", (void *)bad_crc); edu_grade_slot(0, 3, &g);
    CHECK("slots: wrong CRC caught at L2 (first mismatch reported) and L3 (link BLER)", g.l2_pass < g.l2_total && g.l2_first_bad >= 0 && !g.l3_pass && g.l3_bler > g.l3_ref_bler);
    edu_slot_set("gold", (void *)bad_gold); edu_grade_slot(1, 3, &g);
    CHECK("slots: wrong c_init in Gold caught at L2 and L3 (BLER -> 1)", g.l2_pass < g.l2_total && !g.l3_pass && g.l3_bler > 0.9);
    edu_slot_set("qam_llr", (void *)bad_llr); edu_grade_slot(2, 3, &g);
    CHECK("slots: LLR sign convention error caught at L1", g.l1_pass < g.l1_total && g.score < 5.0);
    edu_slot_set("fft", (void *)bad_fft); edu_grade_slot(3, 3, &g);
    CHECK("slots: conjugated FFT caught at L2", g.l2_pass < g.l2_total && g.score < 10.0);
    edu_slot_set("cnu_minsum", (void *)bad_cnu); edu_grade_slot(4, 3, &g);
    CHECK("slots: min-sum without offset caught at L1/L2", g.l1_pass < g.l1_total && g.l2_pass < g.l2_total);
    edu_slot_reset_all();
    edu_grade_slot(0, 3, &g);
    CHECK("slots: reset restores reference", fabs(g.score - 10.0) < 1e-9);
}

static void test_grade_json(void) {
    static char tmpl[16384], ans[16384], out[65536];
    int nt = edu_answers_template(tmpl, sizeof(tmpl));
    char err[128];
    Em3dJson *d = em3d_json_parse(tmpl, (size_t)nt, err, sizeof(err));
    const Em3dJsonNode *r = d ? em3d_json_root(d) : NULL;
    const Em3dJsonNode *jf = r ? em3d_json_get(r, "faults") : NULL, *jq = r ? em3d_json_get(r, "quiz") : NULL;
    CHECK("grade: answers template is valid JSON with every problem / quiz id",
          jf && jq && jf->n_child == edu_problem_count() && em3d_json_get(jq, "M01.1") != NULL);
    if (d) em3d_json_free(d);

    /* 全对答卷 */
    size_t k = 0;
    k += (size_t)snprintf(ans + k, sizeof(ans) - k, "{\"student\":\"ref \\\"bot\\\"\",\"faults\":{");
    for (int i = 0; i < edu_problem_count(); i++)
        k += (size_t)snprintf(ans + k, sizeof(ans) - k, "%s\"%s\":\"%s\"", i ? "," : "", edu_problem(i)->id, nr_fault_name(edu_problem(i)->fault));
    k += (size_t)snprintf(ans + k, sizeof(ans) - k, "},\"quiz\":{");
    int first = 1;
    for (int m = 0; m < edu_module_count(); m++)
        for (int q = 0; q < edu_module(m)->n_quiz; q++) {
            const EduQuiz *z = &edu_module(m)->quiz[q];
            char a[64]; snprintf(a, sizeof(a), "%s", z->answer);
            char *pm = strstr(a, "±"); if (pm) *pm = 0;
            if (z->options) k += (size_t)snprintf(ans + k, sizeof(ans) - k, "%s\"%s\":\"%c\"", first ? "" : ",", z->id, a[0] + 32);   /* 小写也算对 */
            else            k += (size_t)snprintf(ans + k, sizeof(ans) - k, "%s\"%s\":%s", first ? "" : ",", z->id, a);              /* 数值题给 JSON number */
            first = 0;
        }
    snprintf(ans + k, sizeof(ans) - k, "}}");
    double sc = 0, mx = 0;
    int n = edu_grade_all(ans, 3, out, sizeof(out), &sc, &mx);
    d = n > 0 ? em3d_json_parse(out, (size_t)n, err, sizeof(err)) : NULL;
    r = d ? em3d_json_root(d) : NULL;
    const Em3dJsonNode *js = r ? em3d_json_get(r, "score") : NULL, *jst = r ? em3d_json_get(r, "student") : NULL;
    CHECK("grade: all-correct answers + reference slots -> full score", n > 0 && mx > 50 && fabs(sc - mx) < 1e-6);
    CHECK("grade: output is valid JSON, score field matches, student string escaped",
          js && fabs(js->num - sc) < 1e-3 && jst && !strcmp(jst->str, "ref \"bot\""));
    const Em3dJsonNode *jsl = r ? em3d_json_get(r, "slots") : NULL;
    CHECK("grade: per-slot L1/L2/L3 breakdown present", jsl && jsl->n_child == 5);
    if (d) em3d_json_free(d);

    n = edu_grade_all("{\"faults\":{\"F01\":\"llr_sign\"},\"quiz\":{\"M01.1\":\"A\"}}", 3, out, sizeof(out), &sc, &mx);
    CHECK("grade: wrong answers score only the slots (50 points)", n > 0 && fabs(sc - 50.0) < 1e-6);
    CHECK("grade: invalid JSON -> -1", edu_grade_all("{faults:", 3, out, sizeof(out), &sc, &mx) < 0 && edu_grade_all("[1]", 3, out, sizeof(out), NULL, NULL) < 0);
    char small[64];
    n = edu_grade_all(NULL, 2, small, sizeof(small), &sc, NULL);
    CHECK("grade: small buffer truncates safely and still returns full length", n > (int)sizeof(small) && small[sizeof(small) - 1] == 0);
}

/* P7 排障时发现的两处链路问题的回归 */
static void test_link_regressions(void) {
    static NrResult r;
    PathList pl; chan_make_preset(CHAN_PRESET_AWGN, 3.5, 42, &pl);
    NrCfg c; nr_default_cfg(&c);
    c.mcs = 9; c.n_prb = 12; c.snr_db = -30.0; c.rv = 2;
    int fp = 0, ok = 0;
    for (int i = 0; i < 4; i++) { c.seed = 77 + (uint64_t)i * 7919; nr_run(&c, &pl, &r); fp += r.crc_false_pass; ok += r.crc_ok; }
    CHECK("regress: RV2 first tx at -30 dB (systematic bits all punctured) is never counted as success", ok == 0 && fp > 0);
    nr_default_cfg(&c);
    c.mcs = 9; c.n_prb = 12; c.snr_db = 4.0;
    int err = 0;
    for (int i = 0; i < 30; i++) { c.seed = 1000 + (uint64_t)i * 7919; nr_run(&c, &pl, &r); err += !r.crc_ok; }
    CHECK("regress: CP sync accumulated over 14 symbols -> no CFO-wrap error floor at 4 dB (BLER <= 1/30)", err <= 1);
    c.snr_db = 0.0; c.harq_mode = NR_HARQ_CC; c.max_retx = 4;
    err = 0;
    for (int i = 0; i < 20; i++) { c.seed = 1000 + (uint64_t)i * 7919; nr_run(&c, &pl, &r); err += !r.crc_ok; }
    CHECK("regress: Chase combining 4 tx at 0 dB (≈ +6 dB) decodes", err <= 1);
}

int main(void) {
    test_modules();
    test_problems();
    test_slots();
    test_grade_json();
    test_link_regressions();
    TEST_SUMMARY("test_edu");
}
