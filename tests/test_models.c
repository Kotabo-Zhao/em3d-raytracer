/* 标准传播模型自检。仅依赖 src3/models.c, 不链接 rt3/scene。
 * 参考值均为手算 (double), 与实现逐点对照。 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "models.h"

#define T_PI 3.14159265358979323846
#define T_C  299792458.0   /* 与 models.c 的 C_LIGHT 一致 */

static int fails = 0;
static void chk(const char *name, int ok, const char *detail) {
    printf("[%s] %-34s %s\n", ok ? "PASS" : "FAIL", name, detail);
    if (!ok) fails++;
}

static ModelCtx mk(float f, float hb, float hm) {
    ModelCtx c;
    c.freq_ghz = f; c.hb_m = hb; c.hm_m = hm; c.scenario = SC_URBAN_MACRO;
    return c;
}

/* 距离扫描中的最大回落 (prev-cur); 单调不减要求 <= 容差 */
static double mono_max_drop(ModelId id, const ModelCtx *c,
                            double dlo, double dhi, int n, int flag) {
    double prev = model_eval(id, c, (float)dlo, flag), maxdrop = 0.0;
    for (int i = 1; i <= n; i++) {
        double d = dlo * pow(dhi / dlo, (double)i / n);
        double cur = model_eval(id, c, (float)d, flag);
        double drop = prev - cur;
        if (drop > maxdrop) maxdrop = drop;
        prev = cur;
    }
    return maxdrop;
}

/* 频率扫描中的最大回落 (要求频率越高损耗越大) */
static double freq_max_drop(ModelId id, float hb, float hm, float d,
                            const float *fs, int n, int flag) {
    double prev = 0.0, maxdrop = 0.0;
    for (int i = 0; i < n; i++) {
        ModelCtx c = mk(fs[i], hb, hm);
        double cur = model_eval(id, &c, d, flag);
        if (i > 0) { double drop = prev - cur; if (drop > maxdrop) maxdrop = drop; }
        prev = cur;
    }
    return maxdrop;
}

int main(void) {
    char buf[256];

    /* --- 1. 自由空间逐点 = 20log10(4*pi*d/lambda) --- */
    {
        const float fs[] = {0.5f, 1.8f, 2.4f, 3.5f, 6.0f, 28.0f};
        const float ds[] = {1, 5, 10, 50, 100, 500, 1000, 5000};
        double maxerr = 0;
        for (int a = 0; a < 6; a++)
            for (int b = 0; b < 8; b++) {
                ModelCtx c = mk(fs[a], 25, 1.5f);
                double lambda = T_C / ((double)fs[a] * 1e9);
                double ref = 20.0 * log10(4.0 * T_PI * ds[b] / lambda);
                double e = fabs(model_free_space(&c, ds[b]) - ref);
                if (e > maxerr) maxerr = e;
            }
        snprintf(buf, sizeof buf, "48 点最大误差 %.6f dB", maxerr);
        chk("自由空间 = 20log10(4pi d/lambda)", maxerr < 1e-3, buf);
    }

    /* --- 2. P.1411 LOS 下界 (断点内) = 自由空间 - 6.02 dB (双射线) --- */
    {
        ModelCtx c = mk(2.4f, 10, 1.5f);
        const float ds[] = {1, 5, 10, 50, 100};   /* 均 < R_bp≈480 m */
        double maxerr = 0;
        for (int i = 0; i < 5; i++) {
            double ref = model_free_space(&c, ds[i]) - 20.0 * log10(2.0);
            double e = fabs(model_itu_p1411(&c, ds[i], 1) - ref);
            if (e > maxerr) maxerr = e;
        }
        snprintf(buf, sizeof buf, "断点内最大偏差 %.6f dB", maxerr);
        chk("P.1411 LOS 下界 = FSPL-6dB", maxerr < 0.01, buf);
    }

    /* --- 3. COST231-Hata 手算参考: f1800,hb30,hm1.5,d1km,中等城市 --- */
    {
        ModelCtx c = mk(1.8f, 30, 1.5f);
        double pl = model_cost231_hata(&c, 1000.0f, 0);
        /* 手算: lf=log10(1800)=3.2552725, a(hm)=0.0429745,
         * PL=46.3+33.9*lf-13.82*log10(30)-a(hm)+0 = 136.19695 dB */
        snprintf(buf, sizeof buf, "PL=%.5f dB (手算 136.19695)", pl);
        chk("COST231-Hata 参考值", fabs(pl - 136.19695) < 0.01, buf);
    }

    /* --- 4. COST231-Hata 大都市 +3 dB --- */
    {
        ModelCtx c = mk(1.8f, 30, 1.5f);
        double p0 = model_cost231_hata(&c, 1000.0f, 0);
        double p1 = model_cost231_hata(&c, 1000.0f, 1);
        snprintf(buf, sizeof buf, "中等 %.4f / 大都市 %.4f, 差 %.4f dB", p0, p1, p1 - p0);
        chk("COST231-Hata Cm=3dB", fabs((p1 - p0) - 3.0) < 1e-3, buf);
    }

    /* --- 5. COST231-Hata 频率钳制 (2.4GHz 与 2.0GHz 同值) --- */
    {
        ModelCtx a = mk(2.4f, 30, 1.5f), b = mk(2.0f, 30, 1.5f);
        double pa = model_cost231_hata(&a, 2000.0f, 0);
        double pb = model_cost231_hata(&b, 2000.0f, 0);
        snprintf(buf, sizeof buf, "f2.4->%.4f, f2.0->%.4f (应相等)", pa, pb);
        chk("COST231-Hata 频率钳制", fabs(pa - pb) < 1e-4, buf);
    }

    /* --- 6. UMa 断点 d'BP 左右极限连续 (<0.01 dB) --- */
    {
        const float pf[][3] = {{3.5f,25,1.5f},{2.4f,10,1.5f},{28,10,1.5f},{6,25,1.5f}};
        double maxjump = 0;
        for (int i = 0; i < 4; i++) {
            ModelCtx c = mk(pf[i][0], pf[i][1], pf[i][2]);
            double dbp = model_3gpp_dbp(&c);
            double l = model_3gpp_uma(&c, (float)(dbp * (1 - 1e-5)), 1);
            double r = model_3gpp_uma(&c, (float)(dbp * (1 + 1e-5)), 1);
            double j = fabs(l - r);
            if (j > maxjump) maxjump = j;
        }
        snprintf(buf, sizeof buf, "4 组参数最大跳变 %.6f dB", maxjump);
        chk("UMa 断点连续", maxjump < 0.01, buf);
    }

    /* --- 7. UMi 断点 d'BP 左右极限连续 (<0.01 dB) --- */
    {
        const float pf[][3] = {{3.5f,10,1.5f},{2.4f,10,1.5f},{28,10,1.5f},{6,25,1.5f}};
        double maxjump = 0;
        for (int i = 0; i < 4; i++) {
            ModelCtx c = mk(pf[i][0], pf[i][1], pf[i][2]);
            double dbp = model_3gpp_dbp(&c);
            double l = model_3gpp_umi(&c, (float)(dbp * (1 - 1e-5)), 1);
            double r = model_3gpp_umi(&c, (float)(dbp * (1 + 1e-5)), 1);
            double j = fabs(l - r);
            if (j > maxjump) maxjump = j;
        }
        snprintf(buf, sizeof buf, "4 组参数最大跳变 %.6f dB", maxjump);
        chk("UMi 断点连续", maxjump < 0.01, buf);
    }

    /* --- 8. model_3gpp_dbp 与手算一致 --- */
    {
        ModelCtx c = mk(3.5f, 25, 1.5f);
        double ref = 2.0 * T_PI * 25 * 1.5 * (3.5 * 1e9) / 3.0e8;  /* 2748.89 m */
        double got = model_3gpp_dbp(&c);
        snprintf(buf, sizeof buf, "d'BP=%.3f m (手算 %.3f)", got, ref);
        chk("3GPP 断点距离公式", fabs(got - ref) < 0.5, buf);
    }

    /* --- 9. NLOS >= LOS 恒成立 (UMa/UMi/P.1411) --- */
    {
        const float ds[] = {10, 50, 100, 300, 800, 1500, 3000, 5000};
        ModelCtx c = mk(3.5f, 25, 1.5f);
        int ok = 1; double minmargin = 1e9;
        for (int i = 0; i < 8; i++) {
            double ml = model_3gpp_uma(&c, ds[i], 1), mn = model_3gpp_uma(&c, ds[i], 0);
            double il = model_3gpp_umi(&c, ds[i], 1), in = model_3gpp_umi(&c, ds[i], 0);
            double pl = model_itu_p1411(&c, ds[i], 1), pn = model_itu_p1411(&c, ds[i], 0);
            if (mn < ml || in < il || pn < pl) ok = 0;
            double m = mn - ml; if (m < minmargin) minmargin = m;
        }
        snprintf(buf, sizeof buf, "UMa 最小裕量 %.3f dB (NLOS-LOS)", minmargin);
        chk("NLOS >= LOS", ok, buf);
    }

    /* --- 10. 距离单调 (FS/Hata/P.1411 严格) --- */
    {
        ModelCtx cf = mk(2.4f, 25, 1.5f);
        ModelCtx ch = mk(1.8f, 30, 1.5f);
        ModelCtx cp = mk(2.4f, 10, 1.5f);
        double df = mono_max_drop(MODEL_FS, &cf, 1, 10000, 400, 1);
        double dh = mono_max_drop(MODEL_COST231, &ch, 1000, 20000, 400, 0);
        double dp = mono_max_drop(MODEL_P1411, &cp, 1, 900, 400, 1);
        snprintf(buf, sizeof buf, "最大回落 FS=%.2e Hata=%.2e P1411=%.2e dB", df, dh, dp);
        chk("距离单调 (FS/Hata/P1411)", df < 1e-3 && dh < 1e-3 && dp < 1e-3, buf);
    }

    /* --- 11. 距离单调 (UMa/UMi, 断点固有微降容差 0.01 dB) --- */
    {
        ModelCtx c = mk(3.5f, 25, 1.5f);
        double du_l = mono_max_drop(MODEL_UMA, &c, 10, 5000, 600, 1);
        double du_n = mono_max_drop(MODEL_UMA, &c, 10, 5000, 600, 0);
        ModelCtx ci = mk(3.5f, 10, 1.5f);
        double di_l = mono_max_drop(MODEL_UMI, &ci, 10, 5000, 600, 1);
        double di_n = mono_max_drop(MODEL_UMI, &ci, 10, 5000, 600, 0);
        snprintf(buf, sizeof buf, "最大回落 UMa LOS=%.4f NLOS=%.4f / UMi LOS=%.4f NLOS=%.4f",
                 du_l, du_n, di_l, di_n);
        chk("距离单调 (UMa/UMi)",
            du_l < 0.01 && du_n < 0.01 && di_l < 0.01 && di_n < 0.01, buf);
    }

    /* --- 12. 频率越高损耗越大 (各模型取单调区) --- */
    {
        const float fwide[] = {0.7f, 1.8f, 3.5f, 6.0f, 28.0f};
        const float fhata[] = {1.5f, 1.8f, 2.0f};          /* Hata 适用域内 */
        const float fp1411[] = {0.5f, 1.0f, 2.0f, 3.0f};   /* d=10m 均 < R_bp */
        double df = freq_max_drop(MODEL_FS, 25, 1.5f, 100, fwide, 5, 1);
        double dh = freq_max_drop(MODEL_COST231, 30, 1.5f, 2000, fhata, 3, 0);
        double dul = freq_max_drop(MODEL_UMA, 25, 1.5f, 100, fwide, 5, 1);
        double dun = freq_max_drop(MODEL_UMA, 25, 1.5f, 100, fwide, 5, 0);
        double dil = freq_max_drop(MODEL_UMI, 10, 1.5f, 100, fwide, 5, 1);
        double dp = freq_max_drop(MODEL_P1411, 10, 1.5f, 10, fp1411, 4, 1);
        snprintf(buf, sizeof buf, "最大回落 FS=%.2e Hata=%.2e UMaL=%.2e UMaN=%.2e UMi=%.2e P1411=%.2e",
                 df, dh, dul, dun, dil, dp);
        chk("频率单调递增",
            df < 1e-3 && dh < 1e-3 && dul < 1e-3 && dun < 1e-3 && dil < 1e-3 && dp < 1e-3, buf);
    }

    /* --- 13. 3GPP UMa LOS 公开值: fc3.5,d100,hb25,hm1.5 --- */
    {
        ModelCtx c = mk(3.5f, 25, 1.5f);
        double pl = model_3gpp_uma(&c, 100.0f, 1);
        /* 手算 PL1=28+22*log10(100)+20*log10(3.5)=28+44+10.8814=82.8814 dB */
        int precise = fabs(pl - 82.8814) < 0.05;
        int magnitude = pl > 70.0 && pl < 110.0;   /* 量级断言 (~90 dB 量级) */
        snprintf(buf, sizeof buf, "PL=%.4f dB (手算 82.8814, 量级带 70~110)", pl);
        chk("UMa LOS 公开值对照", precise && magnitude, buf);
    }

    /* --- 14. 3GPP UMi LOS 参考: fc3.5,d100,hb10,hm1.5 --- */
    {
        ModelCtx c = mk(3.5f, 10, 1.5f);
        double pl = model_3gpp_umi(&c, 100.0f, 1);
        /* PL1=32.4+21*2+20*log10(3.5)=32.4+42+10.8814=85.2814 dB */
        snprintf(buf, sizeof buf, "PL=%.4f dB (手算 85.2814)", pl);
        chk("UMi LOS 参考值", fabs(pl - 85.2814) < 0.05, buf);
    }

    /* --- 15. 非法输入返回 NAN 且不崩溃 --- */
    {
        ModelCtx g = mk(2.4f, 25, 1.5f);
        ModelCtx bf = g; bf.freq_ghz = 0.0f;
        ModelCtx bn = g; bn.freq_ghz = NAN;
        ModelCtx bh = g; bh.hb_m = 0.0f;
        ModelCtx bm = g; bm.hm_m = -1.0f;
        int ok = 1;
        for (int id = 0; id < MODEL_COUNT; id++) {
            ModelId m = (ModelId)id;
            ok &= isnan(model_eval(m, &g, 0.0f, 1));
            ok &= isnan(model_eval(m, &g, -10.0f, 1));
            ok &= isnan(model_eval(m, &g, NAN, 1));
            ok &= isnan(model_eval(m, &bf, 100.0f, 1));
            ok &= isnan(model_eval(m, &bn, 100.0f, 1));
            ok &= isnan(model_eval(m, NULL, 100.0f, 1));
            if (id != MODEL_FS) {   /* 自由空间不使用高度 */
                ok &= isnan(model_eval(m, &bh, 100.0f, 1));
                ok &= isnan(model_eval(m, &bm, 100.0f, 1));
            }
            ok &= isfinite(model_eval(m, &g, 100.0f, 1));   /* 合法输入有限 */
        }
        ok &= isnan(model_eval((ModelId)999, &g, 100.0f, 1));
        snprintf(buf, sizeof buf, "d<=0/f<=0/NAN/NULL/非法高度 均返回 NAN");
        chk("非法输入鲁棒性", ok, buf);
    }

    /* --- 16. model_eval 与直接调用一致 --- */
    {
        ModelCtx c = mk(3.5f, 25, 1.5f);
        int ok = 1;
        ok &= model_eval(MODEL_COST231, &c, 1000, 1) == model_cost231_hata(&c, 1000, 1);
        ok &= model_eval(MODEL_UMA, &c, 500, 0) == model_3gpp_uma(&c, 500, 0);
        ok &= model_eval(MODEL_UMI, &c, 500, 1) == model_3gpp_umi(&c, 500, 1);
        ok &= model_eval(MODEL_P1411, &c, 50, 1) == model_itu_p1411(&c, 50, 1);
        ok &= model_eval(MODEL_FS, &c, 500, 1) == model_free_space(&c, 500);
        snprintf(buf, sizeof buf, "5 模型逐位一致");
        chk("model_eval 统一入口", ok, buf);
    }

    /* --- 17. UI 名称 / 适用域宽字符串数组 --- */
    {
        const wchar_t *const *nm = model_names();
        const wchar_t *const *dm = model_domains();
        int ok = (model_count() == MODEL_COUNT) && nm && dm;
        for (int i = 0; i < MODEL_COUNT && ok; i++)
            ok &= nm[i] && wcslen(nm[i]) > 0 && dm[i] && wcslen(dm[i]) > 0;
        ok &= wcscmp(nm[MODEL_COST231], L"COST231-Hata") == 0;
        ok &= wcscmp(nm[MODEL_UMA], L"3GPP UMa") == 0;
        ok &= wcscmp(nm[MODEL_UMI], L"3GPP UMi") == 0;
        ok &= wcscmp(nm[MODEL_FS], L"自由空间") == 0;
        snprintf(buf, sizeof buf, "count=%d, 名称/适用域非空且匹配 (含中文宽串)", model_count());
        chk("UI 名称/适用域数组", ok, buf);
    }

    printf("\n%s (%d 项失败)\n", fails ? "存在失败" : "全部通过", fails);
    return fails ? 1 : 0;
}