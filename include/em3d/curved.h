/* curved.h — 解析曲面图元 (纯 C11, 零 Win32 依赖) */
#ifndef EM3D_CURVED_H
#define EM3D_CURVED_H

#include "em3d/math3.h"
#include "em3d/scene.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CURV_SPHERE = 0,
    CURV_ELLIPSOID,
    CURV_CYLINDER,
    CURV_CONE,
    CURV_COUNT
} CurvKind;

typedef struct {
    int   kind;
    V3    c;
    V3    axis;
    float r;
    float r2;
    float h;
    float rx, ry, rz;
    int   mat;
    int   capped;
} Curved;

int   curved_hit(const Curved *s, V3 o, V3 d, float tmax, float *t, V3 *n);
int   curved_inside(const Curved *s, V3 p);
float curved_area(const Curved *s);
int   curved_mesh(const Curved *s, int seg, Vert3 *verts, int vcap,
                  unsigned *idx, int icap, int *nv, int *ni);
int   curved_append(Scene *sc, const Curved *s, int seg);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_CURVED_H */
