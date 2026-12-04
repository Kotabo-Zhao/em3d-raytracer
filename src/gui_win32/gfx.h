#ifndef GFX_H
#define GFX_H

#include "glcore.h"
#include "em3d/math3.h"

/* ---------- 着色器 ---------- */
GLuint gfx_program(const char *vs_src, const char *fs_src);
GLint  gfx_u(GLuint prog, const char *name);

/* ---------- 静态网格 ---------- */
typedef struct {
    GLuint vao, vbo, ebo;
    int nidx, nvert;
} GMesh;

/* attrs: 每个属性的 float 个数, 以 0 结尾。例如 {3,3,3,2,0} */
GMesh gfx_mesh(const void *verts, int nvert, int stride,
               const unsigned *idx, int nidx, const int *attrs);
void  gfx_mesh_free(GMesh *m);
void  gfx_mesh_draw(const GMesh *m);

/* ---------- 纹理 ---------- */
GLuint gfx_tex(int w, int h, const void *data, GLenum fmt, int mipmaps);
void   gfx_tex_update(GLuint tex, int w, int h, const void *data, GLenum fmt);

/* ---------- 3D 彩色顶点 (射线 / 标记) ---------- */
typedef struct { float x, y, z, r, g, b, a; } V3C;
void gfx_set3_mvp(M4 mvp);                         /* 每帧由 render 设置 */
void gfx_lines3(const V3C *v, int nvert);          /* nvert 必须为偶数 */
void gfx_tris3(const V3C *v, int nvert);

#endif