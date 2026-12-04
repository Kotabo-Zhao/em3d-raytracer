/* edu.h — 教学平台层 (P7): 课程模块 (六段模板)、学员插槽、故障注入排障题库、三层自动评分
 *
 *   课程模块: 每个模块 = 原理 / 公式 / 代码 (源文件:函数 锚点) / 可视化 (GUI 页或 CLI 输出) / 动手实验 (CLI 命令 + 预期现象) / 自测题
 *   学员插槽: 稳定 C 接口的可替换模块 (crc24a / gold / qam_llr / fft / cnu_minsum); 学员用 C 动态库或 Python ctypes 回调注册,
 *             crc24a 与 gold 同时接入 nr_phy 接收端 (TB CRC 校验 / 解扰序列), 可以跑端到端 BLER
 *   排障题库: 每题 = 场景配置 + 隐藏故障 (NrCfg.fault) + 现象描述 + 提示 (看哪个探针) + 修复说明; 学员提交根因
 *   评分器:   插槽三层 (接口单测 → 黄金向量逐个对比, 报第一处不一致 → 链路 BLER 门限) + 排障题 + 自测题, 输出成绩 JSON
 */
#ifndef EM3D_EDU_H
#define EM3D_EDU_H

#include <stddef.h>
#include <stdint.h>
#include "em3d/nr_phy.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------- 学员插槽 ---------- */
typedef uint32_t (*EduCrcFn)(const uint8_t *bits, int n);                                   /* TS 38.212 §5.1 CRC24A */
typedef void     (*EduGoldFn)(uint32_t c_init, int n, uint8_t *out);                          /* TS 38.211 §5.2.1, Nc = 1600 */
typedef void     (*EduLlrFn)(const float *iq, int n_sym, int qm, float noise_var, float *llr);   /* Gray QAM max-log, LLR = ln P(0)/P(1) */
typedef void     (*EduFftFn)(const float *in, float *out, int n);                             /* 正向 DFT, 不归一化, 交错复数 */
typedef void     (*EduCnuFn)(const float *in, int deg, float offset, float *out);             /* offset min-sum 校验节点外信息 */

int         edu_slot_count(void);
const char *edu_slot_name(int i);
const char *edu_slot_doc(int i);                /* 接口说明 */
int         edu_slot_set(const char *name, void *fn);   /* fn = NULL 恢复参考实现; 未知名字返回 -1 (非线程安全: 跑链路前设置) */
void        edu_slot_reset_all(void);
EduCrcFn    edu_slot_crc24a(void);              /* 未注册返回 NULL (nr_phy 用内置实现) */
EduGoldFn   edu_slot_gold(void);
/* 参考实现 (评分器的标准答案, 学员也可以调来对比) */
uint32_t edu_ref_crc24a(const uint8_t *bits, int n);
void     edu_ref_gold(uint32_t c_init, int n, uint8_t *out);
void     edu_ref_llr(const float *iq, int n_sym, int qm, float noise_var, float *llr);
void     edu_ref_fft(const float *in, float *out, int n);
void     edu_ref_cnu(const float *in, int deg, float offset, float *out);

/* ---------- 课程模块 ---------- */
typedef struct {
    const char *id;        /* "M01.1" */
    const char *question;
    const char *options;   /* 选择题 "A. ...|B. ...|..."; 数值题为 NULL */
    const char *answer;    /* 选择题 "B"; 数值题 "值±容差" */
} EduQuiz;

#define EDU_MAX_QUIZ 3
typedef struct {
    const char *id, *title, *level;
    const char *principle;   /* 原理 (含规范出处) */
    const char *formula;     /* 公式 */
    const char *code;        /* 代码锚点 "src/core/x.c:func; ..." */
    const char *visual;      /* 可视化 (GUI 页 / CLI 输出) */
    const char *lab_cmd;     /* 动手实验: em3d_cli 命令 (参数用教学规模, 可直接运行) */
    const char *lab_expect;  /* 预期现象与需要提交的图/数据 */
    int         n_quiz;
    EduQuiz     quiz[EDU_MAX_QUIZ];
} EduModule;

int              edu_module_count(void);
const EduModule *edu_module(int i);

/* ---------- 排障题库 ---------- */
typedef struct {
    const char *id, *title, *level;
    const char *symptom;    /* 只描述现象 */
    const char *setup;      /* 场景: "key=value;key=value" (NrCfg 字段), 另有 chan=awgn|two_ray|tdl_a|tdl_c */
    int         fault;      /* NrFault */
    const char *hint;       /* 建议看的探针 / 指标 */
    const char *fix;        /* 根因与修复 */
} EduProblem;

int               edu_problem_count(void);
const EduProblem *edu_problem(int i);
/* 根因选项 = 全部故障名 (nr_fault_name(1..NR_FAULT_COUNT-1)), 学员提交其中之一 */

typedef struct {
    double bler, evm_pct, post_sinr_db, ce_mse_db, ne_est_var, llr_mean_abs;
    double bler_first_tx;   /* 首传失败率 (HARQ 题看重传增益) */
    int    n_tb;
} EduSymptom;
/* 按题目场景构造配置与信道 (with_fault = 0 为无故障参考) */
int edu_problem_setup(const EduProblem *p, int with_fault, NrCfg *cfg, PathList *pl);
int edu_problem_measure(const EduProblem *p, int with_fault, int n_tb, EduSymptom *s);

/* ---------- 评分 ---------- */
typedef struct {
    int    l1_pass, l1_total;           /* 接口单测 */
    int    l2_pass, l2_total;           /* 黄金向量 */
    int    l2_first_bad;                /* 第一处不一致的向量序号 (-1 = 无) */
    double l2_got, l2_want;             /* 第一处不一致的值 */
    int    l3_applicable;               /* 1: 该插槽接入链路 */
    double l3_bler, l3_ref_bler;        /* 链路 BLER (学员 / 参考) */
    int    l3_pass;
    double score, max_score;
} EduSlotGrade;
/* 用当前注册的实现 (未注册 = 参考实现) 给插槽 i 评分 */
int edu_grade_slot(int i, int n_tb, EduSlotGrade *g);
/* 一键评分: answers_json (可为 NULL = 只评插槽) 形如 {"student":"..","faults":{"F01":"timing_off"},"quiz":{"M01.1":"B"}};
   结果写成 JSON 到 out (返回写入长度, 不足时截断; 错误返回 -1); *score / *max_score 可为 NULL */
int edu_grade_all(const char *answers_json, int n_tb, char *out, size_t cap, double *score, double *max_score);
/* 答题模板 JSON (全部题号, 答案留空) */
int edu_answers_template(char *out, size_t cap);

#ifdef __cplusplus
}
#endif
#endif
