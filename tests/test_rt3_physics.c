#include "test_harness.h"
#include "em3d/scene.h"
#include "em3d/rt3.h"
#include "em3d/channel.h"
#include "em3d/models.h"
#include "em3d/phy_legacy.h"
#include <string.h>

int main(void) {
    /* 1. 自由空间相干 vs 非相干功率一致性 (验证 W0^2 归一化修复!) */
    Scene sc;
    scene_init(&sc, 100.0f);
    scene_generate(&sc, SC_RANDOM, 1, 0.0f); /* 空场景 + 地面 */
    Rt3Cfg cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.tx = v3(20.0f, 50.0f, 15.0f);
    cfg.freq_ghz = 3.5f; cfg.tx_dbm = 30.0f; cfg.tx_gain = 0.0f; cfg.rx_gain = 0.0f;
    cfg.nrays = 8000; cfg.max_ref = 0; cfg.max_trans = 0; /* 仅直达径 */
    cfg.capture = 1.0f; cfg.thresh_db = -60.0f; cfg.rx_h = 15.0f;

    cfg.coherent = 0;
    Rt3 *r0 = rt3_create(&sc, &cfg);
    V3 pt = v3(60.0f, 50.0f, 15.0f); /* d = 40 m */
    rt3_rx_points(r0, &pt, 1);
    rt3_run(r0, NULL);
    float pl_incoh = rt3_rx(r0)->pl[0];
    float pl_fspl  = rt3_fspl(r0, 40.0f);
    rt3_destroy(r0);

    cfg.coherent = 1;
    Rt3 *r1 = rt3_create(&sc, &cfg);
    rt3_rx_points(r1, &pt, 1);
    rt3_run(r1, NULL);
    float pl_coh = rt3_rx(r1)->pl[0];
    rt3_destroy(r1);

    CHECK("Free-space incoherent PL matches Friis within 0.5 dB", fabsf(pl_incoh - pl_fspl) < 0.5f);
    CHECK("Free-space coherent PL matches Friis within 0.5 dB (W0^2 fix)", fabsf(pl_coh - pl_fspl) < 0.5f);

    /* 2. rt3_probe 保留 Fresnel 反射相移与 AoD / tau0 */
    cfg.max_ref = 1; cfg.coherent = 1;
    PathList pl;
    rt3_probe(&sc, &cfg, pt, &pl);
    CHECK("rt3_probe finds >= 2 paths (LOS + ground reflection)", pl.n >= 2);
    CHECK("rt3_probe records tau0_ns = p[0].delay_ns", fabs(pl.tau0_ns - pl.p[0].delay_ns) < 1e-6);

    /* 3. chan_cfr 首径定时同步 (remove_tau0=1 消除单径 LOS 频域相位卷绕) */
    PathList los;
    chan_make_preset(CHAN_PRESET_AWGN, 3.5, 1, &los);
    los.p[0].delay_ns = 1000.0; /* 300 m */
    float hI[64], hQ[64];
    chan_cfr(&los, 64, 30e3, 1, 1, hI, hQ);
    double max_im = 0.0;
    for (int i = 0; i < 64; i++) if (fabs(hQ[i]) > max_im) max_im = fabs(hQ[i]);
    CHECK("chan_cfr(remove_tau0=1) eliminates LOS phase wrap", max_im < 1e-5);

    /* 4. phy_ofdm 功率口径修复 (含天线增益与 1/nsc 分摊) */
    OfdmCfg ocfg = { 64, 30.0f, 2.34f, -110.0f, MOD_QPSK };
    OfdmResult ores;
    CHECK("phy_ofdm succeeds with unified chan_cfr", phy_ofdm(&los, &ocfg, 30.0f, &ores) == 0);
    /* total_dbm = -50 dBm, 64 subcarriers => per-SC = -50 - 18.06 = -68.06 dBm, noise = -110 => SNR ≈ 41.94 dB */
    CHECK("phy_ofdm SNR accounts for 1/Nsc subcarrier power split", fabsf(ores.snr_mean_db - 41.94f) < 0.3f);
    phy_ofdm_free(&ores);

    /* 5. ITU-R P.1411 修复符号 (不再使用 fabs) */
    ModelCtx mctx = { 3.5f, 10.0f, 1.5f, SC_URBAN_MICRO };
    float p1411 = model_itu_p1411(&mctx, 100.0f, 1);
    CHECK("ITU-R P.1411 finite & positive at 100m", isfinite(p1411) && p1411 > 50.0f && p1411 < 120.0f);

    /* 6. 传播机制任意组合位掩码验证 (LOS/REFL1/REFL2/TRANS/DIFF/SCAT) */
    Scene sc_city;
    scene_init(&sc_city, 160.0f);
    scene_generate(&sc_city, SC_CITY, 42, 0.45f);
    Rt3Cfg pcfg = {0};
    pcfg.tx = v3(30.0f, 30.0f, 18.0f);
    pcfg.freq_ghz = 3.5f;
    pcfg.tx_dbm = 23.0f;
    pcfg.nrays = 2400;
    pcfg.max_ref = 2;
    pcfg.max_trans = 1;
    pcfg.capture = 1.0f;
    pcfg.thresh_db = -140.0f;
    pcfg.diffraction = 1;

    PathList pl_all, pl_scat, pl_refl;
    pcfg.prop_mask = RT3_PROP_ALL;
    rt3_probe(&sc_city, &pcfg, v3(95.0f, 85.0f, 1.5f), &pl_all);
    pcfg.prop_mask = RT3_PROP_SCAT;
    rt3_probe(&sc_city, &pcfg, v3(95.0f, 85.0f, 1.5f), &pl_scat);
    pcfg.prop_mask = RT3_PROP_REFL1 | RT3_PROP_REFL2;
    rt3_probe(&sc_city, &pcfg, v3(95.0f, 85.0f, 1.5f), &pl_refl);

    CHECK("RT3_PROP_SCAT produces Lambertian diffuse paths", pl_scat.n > 0);
    CHECK("RT3_PROP_ALL combines >= reflection-only path count", pl_all.n >= pl_refl.n);
    scene_free(&sc_city);

    scene_free(&sc);
    /* 验证 rt3_probe 精确记录 TX->RX 三维射线顶点与散射标记 */
    int has_valid_3d = (pl_all.n > 0 && pl_all.p[0].npts >= 2 &&
                        ln(sb(pl_all.p[0].pts[0], pcfg.tx)) < 0.05f &&
                        ln(sb(pl_all.p[0].pts[pl_all.p[0].npts - 1], pl_all.rx)) < 0.05f);
    int has_scat_tag = 0;
    for (int i = 0; i < pl_all.n; i++) if (pl_all.p[i].nscat > 0 && pl_all.p[i].npts == 3) has_scat_tag = 1;
    CHECK("rt3_probe records exact 3D TX->RX polyline vertices & distinct nscat flag",
          has_valid_3d && has_scat_tag);

    TEST_SUMMARY("test_rt3_physics");
}
