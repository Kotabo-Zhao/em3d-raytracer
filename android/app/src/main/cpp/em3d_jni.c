/* em3d_jni.c — Android NDK JNI bridge directly invoking EM3D C11 PHY / RF / SLS / Edu engines */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "em3d/nr_phy.h"
#include "em3d/nr_rf.h"
#include "em3d/nr_sls.h"
#include "em3d/chan38901.h"
#include "em3d/edu.h"

#ifndef EM3D_JNI_HOST_TEST
#include <jni.h>
#endif

typedef struct {
    char  *buf;
    size_t len, cap;
} StrBuf;

static void sb_init(StrBuf *sb, size_t cap) {
    sb->buf = (char *)malloc(cap);
    sb->len = 0;
    sb->cap = sb->buf ? cap : 0;
    if (sb->buf) sb->buf[0] = '\0';
}

static void sb_grow(StrBuf *sb, size_t add) {
    if (sb->len + add + 1 <= sb->cap) return;
    size_t ncap = sb->cap ? sb->cap * 2 : 4096;
    while (ncap < sb->len + add + 1) ncap *= 2;
    char *nb = (char *)realloc(sb->buf, ncap);
    if (!nb) return;
    sb->buf = nb;
    sb->cap = ncap;
}

static void sb_puts(StrBuf *sb, const char *s) {
    if (!s) return;
    size_t n = strlen(s);
    sb_grow(sb, n);
    if (sb->len + n + 1 <= sb->cap) {
        memcpy(sb->buf + sb->len, s, n);
        sb->len += n;
        sb->buf[sb->len] = '\0';
    }
}

static void sb_json_str(StrBuf *sb, const char *s) {
    sb_puts(sb, "\"");
    if (s) {
        for (const unsigned char *p = (const unsigned char *)s; *p; p++) {
            if (*p == '"')       sb_puts(sb, "\\\"");
            else if (*p == '\\') sb_puts(sb, "\\\\");
            else if (*p == '\n') sb_puts(sb, "\\n");
            else if (*p == '\r') sb_puts(sb, "\\r");
            else if (*p == '\t') sb_puts(sb, "\\t");
            else if (*p < 0x20)  sb_puts(sb, " ");
            else {
                sb_grow(sb, 1);
                if (sb->len + 2 <= sb->cap) {
                    sb->buf[sb->len++] = (char)*p;
                    sb->buf[sb->len] = '\0';
                }
            }
        }
    }
    sb_puts(sb, "\"");
}

static void sb_farr(StrBuf *sb, const float *a, int n, int digits) {
    char tmp[32];
    sb_puts(sb, "[");
    for (int i = 0; i < n; i++) {
        if (i) sb_puts(sb, ",");
        double v = isfinite(a[i]) ? (double)a[i] : 0.0;
        snprintf(tmp, sizeof(tmp), "%.*f", digits, v);
        sb_puts(sb, tmp);
    }
    sb_puts(sb, "]");
}

static void sb_darr(StrBuf *sb, const double *a, int n, int digits) {
    char tmp[32];
    sb_puts(sb, "[");
    for (int i = 0; i < n; i++) {
        if (i) sb_puts(sb, ",");
        double v = isfinite(a[i]) ? a[i] : 0.0;
        snprintf(tmp, sizeof(tmp), "%.*f", digits, v);
        sb_puts(sb, tmp);
    }
    sb_puts(sb, "]");
}

static char *em3d_run_link_json_c(int mcs, double snr_db, double inr_db, int n_rx, int n_lay,
                                  int ce_mode, int mrc_en, int chan_idx, double pa_ibo_db,
                                  int dpd_en, double oob_dbm, double oob_mhz, int adc_bits, int seed_in) {
    NrCfg cfg;
    nr_default_cfg(&cfg);
    cfg.mcs = mcs < 0 ? 0 : (mcs > 27 ? 27 : mcs);
    cfg.n_prb = 12;
    cfg.snr_from_rt3 = 0;
    cfg.snr_db = snr_db;
    cfg.interf_inr_db = (inr_db > 0.5) ? inr_db : -100.0;
    cfg.n_rx = (n_rx == 1 || n_rx == 2 || n_rx == 4) ? n_rx : 2;
    cfg.n_layers = (n_lay >= 1 && n_lay <= cfg.n_rx) ? n_lay : (cfg.n_rx >= 2 ? 2 : 1);
    cfg.ce_mode = ce_mode;
    cfg.mrc_en = mrc_en ? 1 : 0;
    cfg.pa_ibo_db = pa_ibo_db > 0.1 ? pa_ibo_db : 0.0;
    cfg.dpd_en = dpd_en ? 1 : 0;
    cfg.cfr_en = dpd_en ? 1 : 0;
    cfg.oob_interf_dbm = (oob_dbm < -10.0 && oob_dbm > -129.0) ? oob_dbm : 0.0;
    cfg.oob_interf_offset_mhz = oob_mhz;
    cfg.adc_bits = adc_bits >= 4 ? (adc_bits <= 16 ? adc_bits : 16) : 12;
    cfg.seed = (uint64_t)(seed_in > 0 ? seed_in : 2026);

    static const char *ch_names[5] = { "tdl-c", "tdl-a", "tdl-d", "cdl-c", "cdl-d" };
    int ci = (chan_idx >= 0 && chan_idx < 5) ? chan_idx : 0;
    PathList pl;
    memset(&pl, 0, sizeof(pl));
    c38_make_pathlist(ch_names[ci], (ci == 2 || ci == 4) ? 30.0 : 200.0, 3.5, cfg.seed, &pl);

    NrResult r;
    memset(&r, 0, sizeof(r));
    nr_run(&cfg, &pl, &r);

    StrBuf sb;
    sb_init(&sb, 16384);
    char head[512];
    snprintf(head, sizeof(head),
             "{\"sinr\":%.2f,\"evm\":%.2f,\"ceNmse\":%.2f,\"bler\":%.3f,\"tput\":%.2f,"
             "\"papr\":%.2f,\"cqi\":%d,\"ri\":%d,\"pmi\":%d,\"aclr\":%.1f,"
             "\"psdSpan\":%.2f,\"psdObw\":%.2f,\"psdNoise\":%.1f,\"constI\":",
             (double)r.post_sinr_db, (double)r.evm_pct, (double)r.ce_mse_db,
             (double)r.bler, (double)r.throughput_mbps, (double)r.papr_db,
             r.csi_cqi, r.csi_ri, r.csi_pmi, (double)r.pa_aclr_db,
             (double)r.rx_psd_span_mhz, (double)r.rx_psd_obw_mhz, (double)r.rx_psd_noise_dbm);
    sb_puts(&sb, head);
    sb_farr(&sb, r.const_i, 128, 3);
    sb_puts(&sb, ",\"constQ\":");
    sb_farr(&sb, r.const_q, 128, 3);
    int nsc = r.n_sc_vis > 64 ? 64 : (r.n_sc_vis > 0 ? r.n_sc_vis : 64);
    sb_puts(&sb, ",\"hTrue\":");
    sb_farr(&sb, r.h_true_mag, nsc, 3);
    sb_puts(&sb, ",\"hEst\":");
    sb_farr(&sb, r.h_est_mag, nsc, 3);
    sb_puts(&sb, ",\"psd\":");
    sb_farr(&sb, r.rx_psd_256_dbm, 256, 1);
    float ly[24];
    for (int i = 0; i < 24; i++) ly[i] = (float)r.llr_hist_y[i];
    sb_puts(&sb, ",\"llrX\":");
    sb_farr(&sb, r.llr_hist_x, 24, 1);
    sb_puts(&sb, ",\"llrY\":");
    sb_farr(&sb, ly, 24, 0);
    sb_puts(&sb, "}");
    return sb.buf;
}

static char *em3d_run_rf_json_c(double backoff_db, int pn_tpl, double iq_g, double iq_ph, double sfo_ppm) {
    NrRfChainCfg c;
    nr_rf_chain_default(&c);
    c.backoff_db = backoff_db;
    c.pn_template = pn_tpl;
    c.iq.gain_db = iq_g;
    c.iq.phase_deg = iq_ph;
    c.sfo_ppm = sfo_ppm;
    c.dpd_iter = 2;

    double p0[256] = {0}, p1[256] = {0};
    NrRfChainResult r0, r1;
    memset(&r0, 0, sizeof(r0));
    memset(&r1, 0, sizeof(r1));
    c.dpd_en = 0; nr_rf_chain_run(&c, &r0, p0, 256);
    c.dpd_en = 1; nr_rf_chain_run(&c, &r1, p1, 256);

    StrBuf sb;
    sb_init(&sb, 8192);
    char head[384];
    snprintf(head, sizeof(head),
             "{\"evm0\":%.2f,\"evm1\":%.2f,\"aclr0\":%.1f,\"aclr1\":%.1f,"
             "\"papr\":%.2f,\"irr\":%.1f,\"pnRms\":%.2f,\"psd0\":",
             r0.evm_pct, r1.evm_pct, fmin(r0.aclr_lo_db, r0.aclr_hi_db), fmin(r1.aclr_lo_db, r1.aclr_hi_db),
             r0.papr_db, r0.irr_db, r0.pn_rms_deg);
    sb_puts(&sb, head);
    sb_darr(&sb, p0, 256, 1);
    sb_puts(&sb, ",\"psd1\":");
    sb_darr(&sb, p1, 256, 1);
    sb_puts(&sb, "}");
    return sb.buf;
}

static int cmp_dbl_asc(const void *a, const void *b) {
    double da = *(const double *)a, db = *(const double *)b;
    return (da > db) - (da < db);
}

static char *em3d_run_sls_json_c(int n_rings, double isd_m, double tilt_deg) {
    NrSlsCfg c;
    nr_sls_default(&c);
    c.n_rings = (n_rings == 2) ? 2 : 1;
    c.isd_m = isd_m >= 100.0 ? isd_m : 500.0;
    c.tilt_deg = tilt_deg;
    c.ue_per_cell = 6;
    NrSlsResult r;
    memset(&r, 0, sizeof(r));
    nr_sls_drop(&c, &r);

    StrBuf sb;
    sb_init(&sb, 16384);
    char head[256];
    snprintf(head, sizeof(head), "{\"p5\":%.2f,\"p50\":%.2f,\"p95\":%.2f,\"nSite\":%d,\"nUe\":%d,\"cdfX\":",
             r.sinr_p5, r.sinr_p50, r.sinr_p95, r.n_site, r.n_ue);
    sb_puts(&sb, head);

    int n = r.n_ue > 0 ? r.n_ue : 1;
    double *tmp = (double *)malloc((size_t)n * sizeof(double));
    for (int i = 0; i < r.n_ue; i++) tmp[i] = r.geo_sinr_db[i];
    qsort(tmp, (size_t)r.n_ue, sizeof(double), cmp_dbl_asc);
    double cx[64], cy[64];
    int m = r.n_ue < 64 ? r.n_ue : 64;
    for (int i = 0; i < m; i++) {
        int idx = (m > 1) ? (int)((long long)i * (r.n_ue - 1) / (m - 1)) : 0;
        cx[i] = tmp[idx];
        cy[i] = (double)(idx + 1) / (double)r.n_ue;
    }
    free(tmp);
    sb_darr(&sb, cx, m, 2);
    sb_puts(&sb, ",\"cdfY\":");
    sb_darr(&sb, cy, m, 3);
    sb_puts(&sb, ",\"sites\":");
    sb_darr(&sb, r.site_xy, r.n_site * 2, 1);
    int ulim = r.n_ue > 180 ? 180 : r.n_ue;
    sb_puts(&sb, ",\"ues\":");
    sb_darr(&sb, r.ue_xy, ulim * 2, 1);
    sb_puts(&sb, ",\"ueSinr\":");
    sb_darr(&sb, r.geo_sinr_db, ulim, 1);
    sb_puts(&sb, "}");
    nr_sls_free(&r);
    return sb.buf;
}

static char *em3d_get_edu_json_c(void) {
    StrBuf sb;
    sb_init(&sb, 32768);
    sb_puts(&sb, "{\"modules\":[");
    int nm = edu_module_count();
    for (int i = 0; i < nm; i++) {
        const EduModule *m = edu_module(i);
        if (i) sb_puts(&sb, ",");
        sb_puts(&sb, "{\"id\":"); sb_json_str(&sb, m->id);
        sb_puts(&sb, ",\"title\":"); sb_json_str(&sb, m->title);
        sb_puts(&sb, ",\"level\":"); sb_json_str(&sb, m->level);
        sb_puts(&sb, ",\"principle\":"); sb_json_str(&sb, m->principle);
        sb_puts(&sb, ",\"formula\":"); sb_json_str(&sb, m->formula);
        sb_puts(&sb, ",\"quiz\":[");
        for (int q = 0; q < m->n_quiz; q++) {
            const EduQuiz *z = &m->quiz[q];
            if (q) sb_puts(&sb, ",");
            sb_puts(&sb, "{\"id\":"); sb_json_str(&sb, z->id);
            sb_puts(&sb, ",\"q\":"); sb_json_str(&sb, z->question);
            sb_puts(&sb, ",\"opts\":"); sb_json_str(&sb, z->options ? z->options : "");
            sb_puts(&sb, ",\"ans\":"); sb_json_str(&sb, z->answer ? z->answer : "");
            sb_puts(&sb, "}");
        }
        sb_puts(&sb, "]}");
    }
    sb_puts(&sb, "],\"problems\":[");
    int np = edu_problem_count();
    for (int i = 0; i < np; i++) {
        const EduProblem *p = edu_problem(i);
        if (i) sb_puts(&sb, ",");
        sb_puts(&sb, "{\"id\":"); sb_json_str(&sb, p->id);
        sb_puts(&sb, ",\"title\":"); sb_json_str(&sb, p->title);
        sb_puts(&sb, ",\"level\":"); sb_json_str(&sb, p->level);
        sb_puts(&sb, ",\"symptom\":"); sb_json_str(&sb, p->symptom);
        sb_puts(&sb, ",\"hint\":"); sb_json_str(&sb, p->hint);
        sb_puts(&sb, ",\"fix\":"); sb_json_str(&sb, p->fix);
        sb_puts(&sb, ",\"fault\":"); sb_json_str(&sb, nr_fault_name(p->fault));
        sb_puts(&sb, "}");
    }
    sb_puts(&sb, "],\"faultNames\":[");
    for (int f = 1; f < NR_FAULT_COUNT; f++) {
        if (f > 1) sb_puts(&sb, ",");
        sb_json_str(&sb, nr_fault_name(f));
    }
    sb_puts(&sb, "]}");
    return sb.buf;
}

static char *em3d_run_fault_json_c(int prob_idx) {
    int np = edu_problem_count();
    if (prob_idx < 0 || prob_idx >= np) prob_idx = 0;
    const EduProblem *p = edu_problem(prob_idx);
    NrCfg cf, cr; PathList plf, plr;
    NrResult rf, rr;
    memset(&rf, 0, sizeof(rf));
    memset(&rr, 0, sizeof(rr));
    if (edu_problem_setup(p, 1, &cf, &plf) == 0) nr_run(&cf, &plf, &rf);
    if (edu_problem_setup(p, 0, &cr, &plr) == 0) nr_run(&cr, &plr, &rr);

    StrBuf sb;
    sb_init(&sb, 16384);
    char head[384];
    snprintf(head, sizeof(head),
             "{\"fSinr\":%.2f,\"rSinr\":%.2f,\"fEvm\":%.2f,\"rEvm\":%.2f,"
             "\"fCe\":%.2f,\"rCe\":%.2f,\"fBler\":%.2f,\"rBler\":%.2f,\"fCI\":",
             (double)rf.post_sinr_db, (double)rr.post_sinr_db,
             (double)rf.evm_pct, (double)rr.evm_pct,
             (double)rf.ce_mse_db, (double)rr.ce_mse_db,
             (double)rf.bler, (double)rr.bler);
    sb_puts(&sb, head);
    sb_farr(&sb, rf.const_i, 128, 3);
    sb_puts(&sb, ",\"fCQ\":"); sb_farr(&sb, rf.const_q, 128, 3);
    sb_puts(&sb, ",\"rCI\":"); sb_farr(&sb, rr.const_i, 128, 3);
    sb_puts(&sb, ",\"rCQ\":"); sb_farr(&sb, rr.const_q, 128, 3);
    int nsc = rr.n_sc_vis > 64 ? 64 : (rr.n_sc_vis > 0 ? rr.n_sc_vis : 64);
    sb_puts(&sb, ",\"hTrue\":"); sb_farr(&sb, rr.h_true_mag, nsc, 3);
    sb_puts(&sb, ",\"fHEst\":"); sb_farr(&sb, rf.h_est_mag, nsc, 3);
    sb_puts(&sb, ",\"rHEst\":"); sb_farr(&sb, rr.h_est_mag, nsc, 3);
    sb_puts(&sb, "}");
    return sb.buf;
}

#ifndef EM3D_JNI_HOST_TEST
static jstring to_jstr_and_free(JNIEnv *env, char *s) {
    jstring js = (*env)->NewStringUTF(env, s ? s : "{}");
    free(s);
    return js;
}

JNIEXPORT jstring JNICALL
Java_com_em3d_studio_Em3dNative_runLinkJson(JNIEnv *env, jobject thiz,
    jint mcs, jdouble snrDb, jdouble inrDb, jint nRx, jint nLay,
    jint ceMode, jint mrcEn, jint chanIdx, jdouble paIboDb,
    jint dpdEn, jdouble oobDbm, jdouble oobMhz, jint adcBits, jint seed) {
    (void)thiz;
    return to_jstr_and_free(env, em3d_run_link_json_c(
        mcs, snrDb, inrDb, nRx, nLay, ceMode, mrcEn, chanIdx,
        paIboDb, dpdEn, oobDbm, oobMhz, adcBits, seed));
}

JNIEXPORT jstring JNICALL
Java_com_em3d_studio_Em3dNative_runRfJson(JNIEnv *env, jobject thiz,
    jdouble backoffDb, jint pnTpl, jdouble iqG, jdouble iqPh, jdouble sfoPpm) {
    (void)thiz;
    return to_jstr_and_free(env, em3d_run_rf_json_c(backoffDb, pnTpl, iqG, iqPh, sfoPpm));
}

JNIEXPORT jstring JNICALL
Java_com_em3d_studio_Em3dNative_runSlsJson(JNIEnv *env, jobject thiz,
    jint nRings, jdouble isdM, jdouble tiltDeg) {
    (void)thiz;
    return to_jstr_and_free(env, em3d_run_sls_json_c(nRings, isdM, tiltDeg));
}

JNIEXPORT jstring JNICALL
Java_com_em3d_studio_Em3dNative_getEduJson(JNIEnv *env, jobject thiz) {
    (void)thiz;
    return to_jstr_and_free(env, em3d_get_edu_json_c());
}

JNIEXPORT jstring JNICALL
Java_com_em3d_studio_Em3dNative_runFaultJson(JNIEnv *env, jobject thiz, jint probIdx) {
    (void)thiz;
    return to_jstr_and_free(env, em3d_run_fault_json_c(probIdx));
}
#else
int main(void) {
    char *a = em3d_run_link_json_c(16, 16.0, 10.0, 2, 2, 2, 0, 0, 6.0, 1, -60.0, 3.2, 12, 2026);
    char *b = em3d_run_rf_json_c(10.0, 1, 0.5, 2.0, 20.0);
    char *c = em3d_run_sls_json_c(1, 500.0, 10.0);
    char *d = em3d_get_edu_json_c();
    char *e = em3d_run_fault_json_c(0);
    printf("JNI host smoke OK: link=%zuB rf=%zuB sls=%zuB edu=%zuB fault=%zuB\n",
           strlen(a), strlen(b), strlen(c), strlen(d), strlen(e));
    free(a); free(b); free(c); free(d); free(e);
    return 0;
}
#endif
