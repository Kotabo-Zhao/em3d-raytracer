/* algo.h — 算法步进动画 (P11): 把算法级 trace 接到现有 anim 总线 / 时间轴 / CLI `anim`
 *
 * 每个算法动画的 run 函数调用仓库里的同一份实现 (教学规模与真实规模不另写一套),
 * 经 EM3D_STEP 记录中间变量, 再转成 AnimBus 帧。GUI 时间轴在原窗口里加伪代码高亮、
 * 公式代入、变量监视、条件断点和学员/参考对拍; HTML 只作为导出格式。
 */
#ifndef EM3D_ALGO_H
#define EM3D_ALGO_H

#include "em3d/anim.h"
#include "em3d/trace.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    const char *anim_id;
    const char *algo_id;
    const char *pitfall;     /* 走到相关步骤时提示的常见误解, 可 NULL */
    const char **lines;      /* 伪代码 */
    int          n_lines;
} AlgoScript;

const AlgoScript *algo_script(const char *anim_id);
/* 锚点对应的伪代码行 (0-based), 未知返回 -1 */
int  algo_pseudo_line(const char *anchor);
/* 用第 k 步的变量填该锚点的公式模板 */
int  algo_formula(const Em3dTrace *t, long k, char *out, size_t cap);
/* 把 trace 转成动画总线: 每步一帧, 每个被监视变量一条轨道, 另有 step.line/iter/idx/div */
int  algo_trace_to_bus(const Em3dTrace *t, AnimBus *b);

/* 把 run / 参考 trace 绑到总线上 (取得所有权); 下次绑定或 algo_forget 时释放 */
void       algo_bind(AnimBus *b, Em3dTrace *run, Em3dTrace *ref, long diverge, int dvar, int delem);
void       algo_forget(AnimBus *b);
Em3dTrace *algo_trace(const AnimBus *b);
Em3dTrace *algo_trace_ref(const AnimBus *b);
long       algo_diverge(const AnimBus *b, int *var, int *elem);

/* 登记表用的 run 函数 (见 anim_lib.c) */
/* Hamming(7,4) 分层 min-sum: 供测试与动画共用同一实现 */
void algo_ldpc74_encode(const int d[4], int c[7]);
int  algo_ldpc74_decode(const float *lch, float beta, int max_it,
                        float *app_out, float *app_hist, int *n_hist);

int algo_run_fft8(const AnimArgs *a, AnimBus *b);
int algo_run_ldpc74(const AnimArgs *a, AnimBus *b);
int algo_run_crc(const AnimArgs *a, AnimBus *b);
int algo_run_gold(const AnimArgs *a, AnimBus *b);
int algo_run_rm(const AnimArgs *a, AnimBus *b);
int algo_run_llr(const AnimArgs *a, AnimBus *b);
int algo_run_bvh(const AnimArgs *a, AnimBus *b);
int algo_run_tri(const AnimArgs *a, AnimBus *b);
int algo_run_traverse(const AnimArgs *a, AnimBus *b);
int algo_run_ldpc(const AnimArgs *a, AnimBus *b);
int algo_run_polar(const AnimArgs *a, AnimBus *b);
int algo_run_pss(const AnimArgs *a, AnimBus *b);
int algo_run_mmse(const AnimArgs *a, AnimBus *b);
int algo_run_olla(const AnimArgs *a, AnimBus *b);
int algo_run_quant(const AnimArgs *a, AnimBus *b);
int algo_run_cordic(const AnimArgs *a, AnimBus *b);
int algo_run_sbr(const AnimArgs *a, AnimBus *b);
int algo_run_ce(const AnimArgs *a, AnimBus *b);
int algo_run_turbo(const AnimArgs *a, AnimBus *b);
int algo_run_chol(const AnimArgs *a, AnimBus *b);
int algo_run_qr(const AnimArgs *a, AnimBus *b);
int algo_run_kbest(const AnimArgs *a, AnimBus *b);
int algo_run_pmi(const AnimArgs *a, AnimBus *b);
int algo_run_pf(const AnimArgs *a, AnimBus *b);
int algo_run_dpd(const AnimArgs *a, AnimBus *b);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_ALGO_H */
