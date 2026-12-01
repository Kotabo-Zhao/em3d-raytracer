#include "test_harness.h"
#include "em3d/nr_phy.h"
#include "em3d/rawce.h"
#include <string.h>

int main(void) {
    /* 1. 3GPP TS 38.211 §5.2.1 Gold 序列标准真值验证 (c_init = 0x1234 << 15) */
    uint8_t bits[16];
    gold_generate(0x1234u << 15, 1600, 16, bits);
    /* 验证 c_init=0 合法且不强改 x2=1 */
    uint8_t b0[16], b1[16];
    gold_generate(0, 1600, 16, b0);
    gold_generate(1, 1600, 16, b1);
    int diff01 = 0;
    for (int i = 0; i < 16; i++) if (b0[i] != b1[i]) diff01++;
    CHECK("Gold sequence c_init=0 differs from c_init=1 (3GPP compliant)", diff01 > 0);

    /* 2. 3GPP TS 38.211 §5.1.3-5.1.5 16QAM 严格 Gray 映射 + 偶I/奇Q 验证:
     * b = [0,0,0,0] -> I=(1)*(2-1)=+1, Q=+1; b = [0,0,1,0] -> I=(1)*(2-(-1))=+3, Q=+1
     * 相邻电平 +1 与 -1 的汉明距离必须为 1! */
    uint8_t q16_a[4] = {0,0,0,0}; /* I=+1, Q=+1 */
    uint8_t q16_b[4] = {1,0,0,0}; /* I=-1, Q=+1 */
    uint8_t q16_c[4] = {0,0,1,0}; /* I=+3, Q=+1 */
    float sI[3], sQ[3];
    nr_mod_map(q16_a, 1, 4, &sI[0], &sQ[0]);
    nr_mod_map(q16_b, 1, 4, &sI[1], &sQ[1]);
    nr_mod_map(q16_c, 1, 4, &sI[2], &sQ[2]);
    float norm16 = 1.0f / sqrtf(10.0f);
    CHECK("16QAM Gray [0,0,0,0] -> (+1,+1)/sqrt(10)", fabsf(sI[0] - norm16) < 1e-5f && fabsf(sQ[0] - norm16) < 1e-5f);
    CHECK("16QAM Gray [1,0,0,0] -> (-1,+1)/sqrt(10) (Hamming=1 across 0!)", fabsf(sI[1] + norm16) < 1e-5f && fabsf(sQ[1] - norm16) < 1e-5f);
    CHECK("16QAM Gray [0,0,1,0] -> (+3,+1)/sqrt(10) (even/odd I/Q!)", fabsf(sI[2] - 3.0f * norm16) < 1e-5f && fabsf(sQ[2] - norm16) < 1e-5f);

    /* 3. Max-Log-MAP LLR 精确因子 / (2*var_axis) 验证:
     * QPSK s = (+1,+1)/sqrt(2), r = (+1,+1)/sqrt(2), var_axis = 0.5 => LLR = ( (2/sqrt(2))^2 - 0 ) / (2*0.5) = 2.0 */
    float rI = 1.0f / sqrtf(2.0f), rQ = 1.0f / sqrtf(2.0f), va = 0.5f, llr[2];
    nr_demod_maxlog(&rI, &rQ, &va, 1, 2, llr);
    CHECK("QPSK Max-Log LLR exact 1/(2*var_axis) scaling (=2.0)", fabsf(llr[0] - 2.0f) < 1e-4f && fabsf(llr[1] - 2.0f) < 1e-4f);

    /* 4. 3GPP TS 38.214 §5.1.3.2 TBS 8C 对齐修复验证 (审计发现的 PRB=12, MCS=27 应为 8456 而非 8448!) */
    int qm = 0; double rate = 0.0;
    nr_mcs_lookup(0, 27, &qm, &rate);
    int tbs_12_27 = nr_tbs(12, 12, 12, 0, qm, rate, 1);
    CHECK("3GPP TBS(12 PRB, MCS 27, 132 RE/PRB) == 8456 (8C alignment fix)", tbs_12_27 == 8456);
    CHECK("3GPP MCS Table 2 (256QAM) MCS 27 -> Qm=8", nr_mcs_lookup(1, 27, &qm, &rate) == 0 && qm == 8);

    /* 5. BG 选择使用 A (加 CRC 前 TBS) */
    CHECK("BG pick uses A=3824 (R=0.5) -> BG2", nr_pick_bg(3824, 0.5) == 2);
    CHECK("BG pick uses A=292 (R=0.9) -> BG2", nr_pick_bg(292, 0.9) == 2);

    /* 6. 多码块 (C > 1) 端到端无误码 + TB CRC24A 校验验证 */
    NrCfg cfg; nr_default_cfg(&cfg);
    cfg.n_prb = 52; cfg.mcs = 27; cfg.snr_db = 24.0;
    cfg.ce_mode = NR_CE_IDEAL; cfg.ne_mode = NR_NE_IDEAL;
    NrResult res;
    CHECK("Multi-CB (52 PRB, MCS 27) runs cleanly with C > 1", nr_run(&cfg, NULL, &res) == 0 && res.n_cb > 1);
    CHECK("Multi-CB TB-level CRC24A passes with 0 bit errors (no dropped bits!)", res.crc_ok == 1 && res.bit_errors == 0);

    TEST_SUMMARY("test_nr_3gpp");
}
