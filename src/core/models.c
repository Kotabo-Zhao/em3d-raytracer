/* 标准传播模型实现。纯 C11, 仅依赖 <math.h>/<wchar.h>, 不耦合 rt3/scene。
 * 公式来源: COST231-Hata; 3GPP TR 38.901 Table 7.4.1-1; ITU-R P.1411 (LOS 双射线)。 */
#include "em3d/models.h"
#include <math.h>
#include <stddef.h>

#define MODEL_PI 3.14159265358979323846
#define C_LIGHT  299792458.0   /* 精确光速, 与 rt3 (C0) 一致: 自由空间 / P.1411 */
#define C_3GPP   3.0e8         /* TR 38.901 断点公式约定光速 */

/* ---------------- UI 名称 / 适用域 ---------------- */
static const char *const g_names[MODEL_COUNT] = {
    "COST231-Hata",
    "3GPP UMa",
    "3GPP UMi",
    "ITU-R P.1411",
    "自由空间"
};

static const char *const g_domains[MODEL_COUNT] = {
    "COST231-Hata: 1500-2000 MHz (超域钳制), 基站高 30-200 m, 终端高 1-10 m, "
    "距离 1-20 km, 城市宏站/郊区; 大都市 +3 dB",
    "3GPP TR 38.901 UMa: 0.5-100 GHz, 3D 距离 10 m-5 km, 城市宏站, LOS/NLOS",
    "3GPP TR 38.901 UMi 街道峡谷: 0.5-100 GHz, 3D 距离 10 m-5 km, 城市微站, LOS/NLOS",
    "ITU-R P.1411: 300 MHz-100 GHz, 距离 < 1 km, 短距离室外街道峡谷 LOS (双射线下界)",
    "自由空间 (Friis): 全频段, 任意距离, 理想无反射/绕射"
};

const char *const *model_names(void)   { return g_names; }
const char *const *model_domains(void) { return g_domains; }
int model_count(void) { return MODEL_COUNT; }

/* ---------------- 输入校验 ---------------- */
static int pos_finite(float x) { return isfinite(x) && x > 0.0f; }

static int ctx_ok(const ModelCtx *c) {
    return c != NULL && pos_finite(c->freq_ghz);
}

/* 需要高度的模型额外校验 hb/hm */
static int heights_ok(const ModelCtx *c) {
    return pos_finite(c->hb_m) && pos_finite(c->hm_m);
}

static double clampd(double x, double lo, double hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

/* ---------------- 自由空间 ---------------- */
float model_free_space(const ModelCtx *c, float d_m) {
    if (!ctx_ok(c) || !pos_finite(d_m)) return NAN;
    double f = (double)c->freq_ghz * 1e9;
    double lambda = C_LIGHT / f;
    return (float)(20.0 * log10(4.0 * MODEL_PI * (double)d_m / lambda));
}

/* ---------------- COST231-Hata ---------------- */
float model_cost231_hata(const ModelCtx *c, float d_m, int metropolitan) {
    if (!ctx_ok(c) || !pos_finite(d_m) || !heights_ok(c)) return NAN;
    double f_mhz = clampd((double)c->freq_ghz * 1000.0, 1500.0, 2000.0);
    double hb = (double)c->hb_m, hm = (double)c->hm_m;
    double d_km = (double)d_m / 1000.0;
    double lf = log10(f_mhz), lh = log10(hb);
    double a_hm = (1.1 * lf - 0.7) * hm - (1.56 * lf - 0.8);
    double cm = metropolitan ? 3.0 : 0.0;
    double pl = 46.3 + 33.9 * lf - 13.82 * lh - a_hm
              + (44.9 - 6.55 * lh) * log10(d_km) + cm;
    return (float)pl;
}

/* ---------------- 3GPP TR 38.901 ---------------- */
/* 3GPP TR 38.901 Table 7.4.1-1 Note 1:
 * d'_BP = 4 * h'_BS * h'_UT * fc / c, 其中 h'_BS = hb - h_E, h'_UT = hm - h_E, h_E = 1.0 m (c = 3e8)。 */
static double dbp_3gpp(double hb, double hm, double fc_ghz) {
    double hb_eff = hb > 1.5 ? (hb - 1.0) : (0.5 * hb);
    double hm_eff = hm > 1.2 ? (hm - 1.0) : (0.5 * hm);
    return 4.0 * hb_eff * hm_eff * (fc_ghz * 1e9) / C_3GPP;
}

float model_3gpp_dbp(const ModelCtx *c) {
    if (!ctx_ok(c) || !heights_ok(c)) return NAN;
    double fc = clampd((double)c->freq_ghz, 0.5, 100.0);
    return (float)dbp_3gpp((double)c->hb_m, (double)c->hm_m, fc);
}

static double uma_los(double d3d, double fc, double hb, double hm) {
    double dbp = dbp_3gpp(hb, hm, fc);
    double lf = log10(fc), ld = log10(d3d);
    double pl1 = 28.0 + 22.0 * ld + 20.0 * lf;
    double pl2 = 28.0 + 40.0 * ld + 20.0 * lf
               - 9.0 * log10(dbp * dbp + (hb - hm) * (hb - hm));
    return d3d < dbp ? pl1 : pl2;
}

float model_3gpp_uma(const ModelCtx *c, float d_m, int los) {
    if (!ctx_ok(c) || !pos_finite(d_m) || !heights_ok(c)) return NAN;
    double fc = clampd((double)c->freq_ghz, 0.5, 100.0);
    double d3d = (double)d_m, hb = (double)c->hb_m, hm = (double)c->hm_m;
    double pl_los = uma_los(d3d, fc, hb, hm);
    if (los) return (float)pl_los;
    double pl_nlos = 13.54 + 39.08 * log10(d3d) + 20.0 * log10(fc) - 0.6 * (hm - 1.5);
    return (float)(pl_nlos > pl_los ? pl_nlos : pl_los);
}

static double umi_los(double d3d, double fc, double hb, double hm) {
    double dbp = dbp_3gpp(hb, hm, fc);
    double lf = log10(fc), ld = log10(d3d);
    double pl1 = 32.4 + 21.0 * ld + 20.0 * lf;
    double pl2 = 32.4 + 40.0 * ld + 20.0 * lf
               - 9.5 * log10(dbp * dbp + (hb - hm) * (hb - hm));
    return d3d < dbp ? pl1 : pl2;
}

float model_3gpp_umi(const ModelCtx *c, float d_m, int los) {
    if (!ctx_ok(c) || !pos_finite(d_m) || !heights_ok(c)) return NAN;
    double fc = clampd((double)c->freq_ghz, 0.5, 100.0);
    double d3d = (double)d_m, hb = (double)c->hb_m, hm = (double)c->hm_m;
    double pl_los = umi_los(d3d, fc, hb, hm);
    if (los) return (float)pl_los;
    double pl_nlos = 22.4 + 35.3 * log10(d3d) + 21.3 * log10(fc) - 0.3 * (hm - 1.5);
    return (float)(pl_nlos > pl_los ? pl_nlos : pl_los);
}

/* ---------------- ITU-R P.1411 (LOS 双射线下界) ---------------- */
float model_itu_p1411(const ModelCtx *c, float d_m, int los) {
    (void)los;   /* NLOS 越屋顶模型需额外几何参数, 返回 LOS 下界 (见头文件) */
    if (!ctx_ok(c) || !pos_finite(d_m) || !heights_ok(c)) return NAN;
    double f = clampd((double)c->freq_ghz * 1e9, 300e6, 100e9);
    double lambda = C_LIGHT / f;
    double hb = (double)c->hb_m, hm = (double)c->hm_m, d = (double)d_m;
    double rbp = 4.0 * hb * hm / lambda;
    double lbp = -20.0 * log10(lambda * lambda / (8.0 * MODEL_PI * hb * hm));
    double pl = (d <= rbp) ? lbp + 20.0 * log10(d / rbp)
                           : lbp + 40.0 * log10(d / rbp);
    return (float)pl;
}

/* ---------------- 统一入口 ---------------- */
float model_eval(ModelId id, const ModelCtx *c, float d_m, int flag) {
    switch (id) {
    case MODEL_COST231: return model_cost231_hata(c, d_m, flag);
    case MODEL_UMA:     return model_3gpp_uma(c, d_m, flag);
    case MODEL_UMI:     return model_3gpp_umi(c, d_m, flag);
    case MODEL_P1411:   return model_itu_p1411(c, d_m, flag);
    case MODEL_FS:      return model_free_space(c, d_m);
    default:            return NAN;
    }
}