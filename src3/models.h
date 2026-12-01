#ifndef MODELS_H
#define MODELS_H

#include <wchar.h>

/* 标准传播模型模块: 为 3D 射线追踪 (rt3) 提供经验/半确定性对照基准。
 *
 * 约定 (所有模型一致):
 *  - 返回值 = 路径损耗 dB (不含天线增益)。
 *  - d_m = 收发两端 3D 欧氏距离 (米), 与 rt3 的 Rx3.dist 同义, 便于逐点对照。
 *    COST231-Hata 为宏观经验模型, 将 d_m 直接视为传播距离 (km 换算)。
 *  - 非法输入一律返回 NAN: c==NULL、freq_ghz<=0/非有限、d_m<=0/非有限,
 *    以及用到高度的模型中 hb_m<=0 或 hm_m<=0/非有限。
 *  - 频率超出适用域时钳制到边界 (见各模型说明), 不返回错误。
 *  - 内部以 double 计算, 返回 float。断点处连续 (3GPP 残差 < 0.01 dB)。
 */

typedef enum {
    MODEL_COST231 = 0,   /* COST231-Hata */
    MODEL_UMA,           /* 3GPP TR 38.901 UMa */
    MODEL_UMI,           /* 3GPP TR 38.901 UMi 街道峡谷 */
    MODEL_P1411,         /* ITU-R P.1411 短距离室外 LOS */
    MODEL_FS,            /* 自由空间 (Friis) */
    MODEL_COUNT
} ModelId;

typedef enum {
    SC_URBAN_MACRO = 0,  /* 城市宏站 */
    SC_URBAN_MICRO,      /* 城市微站 */
    SC_SUBURBAN          /* 郊区 */
} ModelScenario;

typedef struct {
    float freq_ghz;      /* 载频 GHz */
    float hb_m;          /* 发射机 (基站) 天线高度 m */
    float hm_m;          /* 接收机 (终端) 天线高度 m */
    int   scenario;      /* ModelScenario: 供 UI 选择模型, 公式本身不据此分支 */
} ModelCtx;

/* COST231-Hata。适用域: 1500-2000 MHz (超域钳制频率), hb 30-200 m,
 * hm 1-10 m, d 1-20 km, 城市宏站/郊区。
 * metropolitan: 0 = 中等城市 (Cm=0 dB), 非 0 = 大都市 (Cm=3 dB)。 */
float model_cost231_hata(const ModelCtx *c, float d_m, int metropolitan);

/* 3GPP TR 38.901 UMa。适用域: 0.5-100 GHz (超域钳制), d3D 10 m-5 km, 城市宏站。
 * los: 非 0 = LOS, 0 = NLOS (取 max(PL_LOS, PL_NLOS))。
 * 断点 d'BP = 2*pi*hb*hm*fc/c (c=3e8), 公式以 d3D 与 d'BP 比较分段。 */
float model_3gpp_uma(const ModelCtx *c, float d_m, int los);

/* 3GPP TR 38.901 UMi 街道峡谷。适用域: 0.5-100 GHz (超域钳制), d3D 10 m-5 km,
 * 城市微站。los 含义同 UMa。 */
float model_3gpp_umi(const ModelCtx *c, float d_m, int los);

/* ITU-R P.1411 短距离室外 LOS (街道峡谷双射线地面反射下界模型)。
 * 适用域: 300 MHz-100 GHz (超域钳制), d < 1 km。断点 R_bp = 4*hb*hm/lambda。
 * 注: P.1411 的 NLOS 越屋顶模型需建筑高度/街道宽度等额外几何参数, 超出
 * ModelCtx 范围; 故 los=0 时仍返回该 LOS 下界 (实际 NLOS 应不低于此值)。 */
float model_itu_p1411(const ModelCtx *c, float d_m, int los);

/* 自由空间: PL = 20*log10(4*pi*d/lambda), lambda = c/f (c=299792458, 与 rt3 一致)。
 * 全频段、任意距离, 理想无反射/绕射。不使用高度。 */
float model_free_space(const ModelCtx *c, float d_m);

/* 统一入口, 便于 UI 遍历所有模型。
 * flag: 对 COST231 为 metropolitan, 对 UMa/UMi/P.1411 为 los, 对自由空间忽略。
 * 非法 id 返回 NAN。 */
float model_eval(ModelId id, const ModelCtx *c, float d_m, int flag);

/* 3GPP 断点距离 d'BP (米), 供 UI 标注/测试。非法输入返回 NAN。 */
float model_3gpp_dbp(const ModelCtx *c);

/* UI 下拉名称 (宽字符串, 中文), 数组长度 MODEL_COUNT, 类型与 ui_combo 的
 * items 参数 (const wchar_t *const *) 直接兼容。 */
const wchar_t *const *model_names(void);

/* 各模型适用域描述 (宽字符串), 数组长度 MODEL_COUNT, 供 UI 提示。 */
const wchar_t *const *model_domains(void);

/* 模型数量 (= MODEL_COUNT), 供 UI 运行时使用。 */
int model_count(void);

#endif