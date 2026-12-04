/* trace.h — 算法级 trace 接口 (P11): 算法步进动画、逐步对拍与排障共用
 *
 * 用法 (在算法源码里):
 *     EM3D_WATCH("app", app, EM3D_TV_F32, nv);                 登记被监视数组 (同名再登记 = 换指针, ptr = NULL 解除)
 *     /- @step ldpc.layer.q -/ ... EM3D_STEP("ldpc.layer.q", it, r);   在关键行记一步
 * 锚点注释 "@step <标签>" 与 EM3D_STEP 写在同一行, tools/gen_algo_map.py 扫描源码生成 docs/algo_map.json
 * (伪代码行 ↔ 文件:行 ↔ 步标签), CI 重新生成并比对, 保证锚点与源码行一致。
 *
 * 开关: 编译期 EM3D_TRACE=0 时 EM3D_STEP / EM3D_WATCH 展开为空 (Release 可完全去掉);
 * 默认 EM3D_TRACE=1, 运行期没有打开的 trace 时只多一次全局变量读和一个可预测分支。
 * 当前线程用 em3d_trace_begin 绑定一个 trace, 只记录本线程 (trace 模式下调用方应固定单线程和种子)。
 *
 * 存储: 每步只存变化了的变量 (差量), 每 EM3D_TRACE_SNAP 步存一次全量快照; 取第 k 步状态 = 最近快照 + 重放差量。
 * 超过内存上限时降级为 "只记每轮迭代的最后一步" (em3d_trace_degraded 返回 1)。
 */
#ifndef EM3D_TRACE_H
#define EM3D_TRACE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef EM3D_TRACE
#define EM3D_TRACE 1
#endif
#define EM3D_TRACE_SNAP 64

typedef enum {
    EM3D_TV_F32 = 0, EM3D_TV_F64, EM3D_TV_I32, EM3D_TV_U8, EM3D_TV_I8, EM3D_TV_I16, EM3D_TV_U32, EM3D_TV_I64,
    EM3D_TV_C32,     /* 交错复数 float (re, im), n = 复数个数 */
    EM3D_TV_C64      /* 交错复数 double */
} Em3dTvType;

typedef struct Em3dTrace Em3dTrace;

Em3dTrace  *em3d_trace_open(const char *algo_id, const char *cfg_json, uint64_t seed);
void        em3d_trace_free(Em3dTrace *t);
void        em3d_trace_set_limit(Em3dTrace *t, size_t max_bytes);   /* 默认 256 MiB */
/* 只记录锚点以这些前缀开头的步 (逗号分隔, 如 "sbr.,bvh.pop"); NULL / "" = 全记。嵌套调用的子算法用它屏蔽 */
void        em3d_trace_set_filter(Em3dTrace *t, const char *prefixes);
/* 把 t 绑定到当前线程 (NULL = 解绑); 返回之前绑定的 trace */
Em3dTrace  *em3d_trace_begin(Em3dTrace *t);
Em3dTrace  *em3d_trace_active(void);
void        em3d_trace_watch(Em3dTrace *t, const char *name, const void *ptr, Em3dTvType type, int n);
void        em3d_trace_step(Em3dTrace *t, const char *anchor, int iter, int idx);
/* 运行期给某一步附加一个标量 (如最小值下标), 名字当作一个长度 1 的被监视变量 */
void        em3d_trace_scalar(Em3dTrace *t, const char *name, double v);

/* ---- 读取 ---- */
const char *em3d_trace_algo(const Em3dTrace *t);
const char *em3d_trace_cfg(const Em3dTrace *t);
uint64_t    em3d_trace_seed(const Em3dTrace *t);
long        em3d_trace_nsteps(const Em3dTrace *t);
int         em3d_trace_degraded(const Em3dTrace *t);
size_t      em3d_trace_bytes(const Em3dTrace *t);
const char *em3d_trace_anchor(const Em3dTrace *t, long k);     /* 第 k 步的锚点标签 */
int         em3d_trace_iter(const Em3dTrace *t, long k);
int         em3d_trace_idx(const Em3dTrace *t, long k);
int         em3d_trace_nvars(const Em3dTrace *t);
const char *em3d_trace_var_name(const Em3dTrace *t, int v);
int         em3d_trace_var_find(const Em3dTrace *t, const char *name);
int         em3d_trace_var_len(const Em3dTrace *t, int v);     /* 元素数 (复数算 2 个 double) */
int         em3d_trace_var_complex(const Em3dTrace *t, int v);
int         em3d_trace_var_exact(const Em3dTrace *t, int v);   /* 整数类型: 对拍要求完全相等 */
/* 第 k 步时变量 v 的值 (double), 返回写入个数; 该步之前从未出现过返回 0 */
int         em3d_trace_get(const Em3dTrace *t, long k, int v, double *out, int cap);
/* 第 k 步是否改动了变量 v */
int         em3d_trace_changed(const Em3dTrace *t, long k, int v);
uint64_t    em3d_trace_hash(const Em3dTrace *t);

/* ---- 条件断点表达式: "<项> <op> <数>" 用 && / || 连接 (左结合, 无括号)
 * 项: 变量名 | 变量名[i] | abs(变量名[i]) | max_abs(变量名) | sum(变量名) | iter | idx | step
 * op: == != < <= > >= ; 变量不存在或越界时为假。返回 1/0, 语法错误 -1 */
int         em3d_trace_eval(const Em3dTrace *t, long k, const char *expr);

/* ---- 逐步对拍: 两份 trace 按步标签 (锚点, iter, idx) 对齐, 逐变量比较 (整数完全相等, 浮点 |a-b| <= atol + rtol|b|)
 * 返回第一处分叉的步号 (在 a 中), 全一致返回 -1; *var / *elem 写分叉变量和元素 (标签不一致时 var = -1) */
long        em3d_trace_diff(const Em3dTrace *a, const Em3dTrace *b, double atol, double rtol, int *var, int *elem);

/* ---- 写出 JSON (步表 + 每步改动的变量), 供独立 Python 参考与 Web 播放器 ---- */
int         em3d_trace_save_json(const Em3dTrace *t, const char *path);

/* ---- 宏 ---- */
extern volatile int em3d_trace_on;   /* 打开的 trace 个数 (> 0 时宏才去查当前线程) */
#if EM3D_TRACE
#  define EM3D_STEP(anchor, it, i) do { if (em3d_trace_on) { Em3dTrace *t_ = em3d_trace_active(); if (t_) em3d_trace_step(t_, (anchor), (it), (i)); } } while (0)
#  define EM3D_WATCH(name, ptr, type, n) do { if (em3d_trace_on) { Em3dTrace *t_ = em3d_trace_active(); if (t_) em3d_trace_watch(t_, (name), (ptr), (type), (n)); } } while (0)
#  define EM3D_SCALAR(name, v) do { if (em3d_trace_on) { Em3dTrace *t_ = em3d_trace_active(); if (t_) em3d_trace_scalar(t_, (name), (double)(v)); } } while (0)
#else
#  define EM3D_STEP(anchor, it, i) ((void)0)
#  define EM3D_WATCH(name, ptr, type, n) ((void)0)
#  define EM3D_SCALAR(name, v) ((void)0)
#endif

#ifdef __cplusplus
}
#endif
#endif /* EM3D_TRACE_H */
