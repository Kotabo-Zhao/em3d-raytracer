/* models.h — 标准无线传播路径损耗模型 (UTF-8, 纯 C11) */
#ifndef EM3D_MODELS_H
#define EM3D_MODELS_H

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MODEL_COST231 = 0,
    MODEL_UMA,
    MODEL_UMI,
    MODEL_P1411,
    MODEL_FS,
    MODEL_COUNT
} ModelId;

typedef enum {
    SC_URBAN_MACRO = 0,
    SC_URBAN_MICRO,
    SC_SUBURBAN
} ModelScenario;

typedef struct {
    float freq_ghz;
    float hb_m;
    float hm_m;
    int   scenario;
} ModelCtx;

float model_cost231_hata(const ModelCtx *c, float d_m, int metropolitan);
float model_3gpp_uma(const ModelCtx *c, float d_m, int los);
float model_3gpp_umi(const ModelCtx *c, float d_m, int los);
float model_itu_p1411(const ModelCtx *c, float d_m, int los);
float model_free_space(const ModelCtx *c, float d_m);
float model_eval(ModelId id, const ModelCtx *c, float d_m, int flag);
float model_3gpp_dbp(const ModelCtx *c);
const char *const *model_names(void);
const char *const *model_domains(void);
int model_count(void);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_MODELS_H */
