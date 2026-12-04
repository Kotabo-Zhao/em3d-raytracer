/* json.h — 零依赖最小 JSON 解析器 (RFC 8259 子集, 供配置文件使用)
 *
 * 一次解析成一棵只读的节点树, 所有内存挂在 Em3dJson 文档上, em3d_json_free 一次释放。
 * 支持: object / array / string(含 \uXXXX, 只接受 BMP 与代理对) / number / true / false / null。
 * 出错时返回 NULL, 并在 err 中写入 "行:列: 原因"。
 */
#ifndef EM3D_JSON_H
#define EM3D_JSON_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    EM3D_JSON_NULL = 0,
    EM3D_JSON_BOOL,
    EM3D_JSON_NUMBER,
    EM3D_JSON_STRING,
    EM3D_JSON_ARRAY,
    EM3D_JSON_OBJECT
} Em3dJsonType;

typedef struct Em3dJsonNode Em3dJsonNode;
struct Em3dJsonNode {
    Em3dJsonType  type;
    const char   *key;      /* 作为 object 成员时的键名, 否则 NULL */
    double        num;      /* NUMBER / BOOL(0/1) */
    const char   *str;      /* STRING (UTF-8, NUL 结尾) */
    int           is_int;   /* NUMBER 文本不含小数点/指数 */
    long long     ival;     /* is_int 时的精确整数值 (可表示 64 位种子) */
    int           line, col;/* 节点在源文本中的位置 (object 成员为键名位置), 用于报错 */
    Em3dJsonNode *child;    /* ARRAY / OBJECT 的第一个子节点 */
    Em3dJsonNode *next;     /* 兄弟节点 */
    int           n_child;
};

typedef struct Em3dJson Em3dJson;

/* 解析文本。成功返回文档, root 通过 em3d_json_root 取得。 */
Em3dJson           *em3d_json_parse(const char *text, size_t len, char *err, size_t err_cap);
/* 读文件并解析 (文件上限 4 MiB) */
Em3dJson           *em3d_json_parse_file(const char *path, char *err, size_t err_cap);
const Em3dJsonNode *em3d_json_root(const Em3dJson *doc);
void                em3d_json_free(Em3dJson *doc);

/* object 中按键查找 (线性, 配置文件很小); 不存在返回 NULL */
const Em3dJsonNode *em3d_json_get(const Em3dJsonNode *obj, const char *key);
const char         *em3d_json_type_name(Em3dJsonType t);


#ifdef __cplusplus
}
#endif
#endif /* EM3D_JSON_H */
