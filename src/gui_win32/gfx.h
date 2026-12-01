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
void gfx_points3(const V3C *v, int nvert, float px);
void gfx_tris3(const V3C *v, int nvert);

/* ---------- 2D 批绘制 (像素坐标, 原点左上, y 向下) ---------- */
void  gfx2_begin(int w, int h);
void  gfx2_end(void);
void  gfx2_scissor(int x, int y, int w, int h);     /* y 为顶部 */
void  gfx2_noscissor(void);
void  gfx2_rect(float x, float y, float w, float h, float r, float g, float b, float a);
void  gfx2_round(float x, float y, float w, float h, float rad,
                 float r, float g, float b, float a);
void  gfx2_round_border(float x, float y, float w, float h, float rad, float thick,
                        float r, float g, float b, float a);
void  gfx2_line(float x0, float y0, float x1, float y1, float w,
                float r, float g, float b, float a);
void  gfx2_poly(const float *xy, int npt, float r, float g, float b, float a);
void  gfx2_grad_v(float x, float y, float w, float h,
                  float r0, float g0, float b0, float a0,
                  float r1, float g1, float b1, float a1);
void  gfx2_circle(float cx, float cy, float rad, float r, float g, float b, float a);
void  gfx2_ring(float cx, float cy, float rad, float thick, float r, float g, float b, float a);

/* ---------- 字体 ---------- */
/* extra: 需要收录的额外字符(中文等), ASCII 32..126 自动收录 */
int   gfx_font_init(const wchar_t *extra);
void  gfx_font_free(void);
float gfx_text_w(const wchar_t *s, float size);
float gfx_text_h(float size);
/* x,y 为文本左上角 */
void  gfx_text(float x, float y, const wchar_t *s, float size,
               float r, float g, float b, float a);
void  gfx_text_clip(float x, float y, float maxw, const wchar_t *s, float size,
                    float r, float g, float b, float a);

#endif