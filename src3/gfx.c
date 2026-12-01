#include "gfx.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ================= 着色器 ================= */
static GLuint compile(GLenum type, const char *src) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, NULL);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[4096];
        glGetShaderInfoLog(s, sizeof log, NULL, log);
        fprintf(stderr, "[shader %s] %s\n", type == GL_VERTEX_SHADER ? "VS" : "FS", log);
        glDeleteShader(s);
        return 0;
    }
    return s;
}

GLuint gfx_program(const char *vs_src, const char *fs_src) {
    GLuint vs = compile(GL_VERTEX_SHADER, vs_src);
    GLuint fs = compile(GL_FRAGMENT_SHADER, fs_src);
    if (!vs || !fs) return 0;
    GLuint p = glCreateProgram();
    glAttachShader(p, vs);
    glAttachShader(p, fs);
    glLinkProgram(p);
    GLint ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[4096];
        glGetProgramInfoLog(p, sizeof log, NULL, log);
        fprintf(stderr, "[link] %s\n", log);
        glDeleteProgram(p);
        p = 0;
    }
    glDeleteShader(vs);
    glDeleteShader(fs);
    return p;
}

GLint gfx_u(GLuint p, const char *name) { return glGetUniformLocation(p, name); }

/* ================= 网格 ================= */
GMesh gfx_mesh(const void *verts, int nvert, int stride,
               const unsigned *idx, int nidx, const int *attrs) {
    GMesh m; memset(&m, 0, sizeof m);
    m.nidx = nidx; m.nvert = nvert;
    glGenVertexArrays(1, &m.vao);
    glBindVertexArray(m.vao);
    glGenBuffers(1, &m.vbo);
    glBindBuffer(GL_ARRAY_BUFFER, m.vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)nvert * stride, verts, GL_STATIC_DRAW);
    int off = 0, loc = 0;
    for (int i = 0; attrs[i]; i++) {
        glVertexAttribPointer((GLuint)loc, attrs[i], GL_FLOAT, GL_FALSE, stride, (const void *)(intptr_t)off);
        glEnableVertexAttribArray((GLuint)loc);
        off += attrs[i] * 4;
        loc++;
    }
    if (idx && nidx) {
        glGenBuffers(1, &m.ebo);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m.ebo);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, (GLsizeiptr)nidx * sizeof(unsigned), idx, GL_STATIC_DRAW);
    }
    glBindVertexArray(0);
    return m;
}

void gfx_mesh_free(GMesh *m) {
    if (m->vao) glDeleteVertexArrays(1, &m->vao);
    if (m->vbo) glDeleteBuffers(1, &m->vbo);
    if (m->ebo) glDeleteBuffers(1, &m->ebo);
    memset(m, 0, sizeof *m);
}

void gfx_mesh_draw(const GMesh *m) {
    glBindVertexArray(m->vao);
    if (m->ebo) glDrawElements(GL_TRIANGLES, m->nidx, GL_UNSIGNED_INT, NULL);
    else glDrawArrays(GL_TRIANGLES, 0, m->nvert);
    glBindVertexArray(0);
}

/* ================= 纹理 ================= */
GLuint gfx_tex(int w, int h, const void *data, GLenum fmt, int mipmaps) {
    GLuint t = 0;
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_2D, t);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    GLenum infmt = (fmt == GL_RED) ? GL_RED : GL_RGBA;
    glTexImage2D(GL_TEXTURE_2D, 0, (GLint)infmt, w, h, 0, fmt, GL_UNSIGNED_BYTE, data);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, mipmaps ? GL_LINEAR_MIPMAP_LINEAR : GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    if (mipmaps) glGenerateMipmap(GL_TEXTURE_2D);
    return t;
}

void gfx_tex_update(GLuint tex, int w, int h, const void *data, GLenum fmt) {
    glBindTexture(GL_TEXTURE_2D, tex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, w, h, fmt, GL_UNSIGNED_BYTE, data);
}

/* ================= 3D 彩色图元 ================= */
static GLuint g_prog3 = 0;
static GLint  g3_mvp, g3_px;
static GLuint g3_vao, g3_vbo;
static int    g3_cap = 0;

static const char *VS3 =
    "#version 330 core\n"
    "layout(location=0) in vec3 aPos;"
    "layout(location=1) in vec4 aCol;"
    "uniform mat4 uMVP; uniform float uPx;"
    "out vec4 vCol;"
    "void main(){ gl_Position = uMVP * vec4(aPos,1.0); vCol = aCol; gl_PointSize = uPx; }";
static const char *FS3 =
    "#version 330 core\n"
    "in vec4 vCol; out vec4 o;"
    "void main(){ o = vCol; }";

static void ensure3(int need) {
    if (!g_prog3) {
        g_prog3 = gfx_program(VS3, FS3);
        g3_mvp = gfx_u(g_prog3, "uMVP");
        g3_px = gfx_u(g_prog3, "uPx");
        glGenVertexArrays(1, &g3_vao);
        glBindVertexArray(g3_vao);
        glGenBuffers(1, &g3_vbo);
        glBindBuffer(GL_ARRAY_BUFFER, g3_vbo);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(V3C), (void *)0);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(V3C), (void *)(3 * sizeof(float)));
        glEnableVertexAttribArray(1);
        glBindVertexArray(0);
    }
    if (need > g3_cap) {
        g3_cap = need > g3_cap * 2 ? need : g3_cap * 2;
        if (g3_cap < 4096) g3_cap = 4096;
        glBindBuffer(GL_ARRAY_BUFFER, g3_vbo);
        glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)g3_cap * sizeof(V3C), NULL, GL_DYNAMIC_DRAW);
    }
}

/* 由 render 模块每帧设置当前 MVP */
static M4 g3_mvp_mat;
void gfx_set3_mvp(M4 m) { g3_mvp_mat = m; }

static void draw3(const V3C *v, int n, GLenum mode, float px) {
    if (n <= 0) return;
    ensure3(n);
    glBindBuffer(GL_ARRAY_BUFFER, g3_vbo);
    glBufferSubData(GL_ARRAY_BUFFER, 0, (GLsizeiptr)n * sizeof(V3C), v);
    glUseProgram(g_prog3);
    glUniformMatrix4fv(g3_mvp, 1, GL_FALSE, g3_mvp_mat.m);
    glUniform1f(g3_px, px);
    glBindVertexArray(g3_vao);
    glDrawArrays(mode, 0, n);
    glBindVertexArray(0);
}

void gfx_lines3(const V3C *v, int n) { draw3(v, n & ~1, GL_LINES, 1.0f); }
void gfx_points3(const V3C *v, int n, float px) { draw3(v, n, GL_POINTS, px); }
void gfx_tris3(const V3C *v, int n) { draw3(v, n, GL_TRIANGLES, 1.0f); }

/* ================= 字体图集 ================= */
/* 2048/48 = 42 列 → 1764 槽位. ASCII 95 + CHARSET 汉字约 400, 仍留足余量;
   曾用 1024 时只有 440 槽位, 超出的字符被静默丢弃, 界面上表现为整字消失. */
#define ATLAS_SZ 2048
#define CELL     48
#define FONT_PX  30
#define COLS     (ATLAS_SZ / CELL)

typedef struct { float u0, v0, u1, v1, adv; int valid; } Glyph;
static Glyph g_glyph[65536];
static GLuint g_atlas = 0;
static int g_font_ready = 0;

int gfx_font_init(const wchar_t *extra) {
    if (g_font_ready) return 0;
    memset(g_glyph, 0, sizeof g_glyph);

    unsigned char *bits = NULL;
    BITMAPINFO bi; memset(&bi, 0, sizeof bi);
    bi.bmiHeader.biSize = sizeof(bi.bmiHeader);
    bi.bmiHeader.biWidth = ATLAS_SZ;
    bi.bmiHeader.biHeight = -ATLAS_SZ;
    bi.bmiHeader.biPlanes = 1;
    bi.bmiHeader.biBitCount = 32;
    bi.bmiHeader.biCompression = BI_RGB;
    HDC scr = GetDC(NULL);
    HDC dc = CreateCompatibleDC(scr);
    HBITMAP dib = CreateDIBSection(scr, &bi, DIB_RGB_COLORS, (void **)&bits, NULL, 0);
    ReleaseDC(NULL, scr);
    if (!dib || !bits) { DeleteDC(dc); return -1; }
    HBITMAP old = (HBITMAP)SelectObject(dc, dib);
    memset(bits, 0, (size_t)ATLAS_SZ * ATLAS_SZ * 4);

    HFONT f = CreateFontW(-FONT_PX, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE,
                          DEFAULT_CHARSET, OUT_TT_PRECIS, CLIP_DEFAULT_PRECIS,
                          ANTIALIASED_QUALITY, DEFAULT_PITCH, L"Microsoft YaHei");
    HFONT of = (HFONT)SelectObject(dc, f);
    SetTextColor(dc, RGB(255, 255, 255));
    SetBkColor(dc, RGB(0, 0, 0));
    SetBkMode(dc, TRANSPARENT);
   SetTextAlign(dc, TA_TOP | TA_LEFT);

    /* slot 0: 纯白块, 供实心图形使用 */
    for (int y = 0; y < CELL; y++)
        for (int x = 0; x < CELL; x++) {
            int o = (y * ATLAS_SZ + x) * 4;
            bits[o] = bits[o + 1] = bits[o + 2] = 255; bits[o + 3] = 255;
        }

    wchar_t set[4096];
    int ns = 0;
    for (int c = 32; c <= 126; c++) set[ns++] = (wchar_t)c;
    if (extra) {
        for (const wchar_t *p = extra; *p; p++) {
            int dup = 0;
            for (int i = 0; i < ns; i++) if (set[i] == *p) { dup = 1; break; }
            if (!dup && ns < 4090) set[ns++] = *p;
        }
    }

    int cap = COLS * COLS - 1;          /* 槽 0 为纯白块 */
    if (ns > cap)
        fprintf(stderr, "[font] 字符集需要 %d 槽, 图集仅 %d 槽, 末尾 %d 字将无法显示\n",
                ns, cap, ns - cap);

    int slot = 1;
    for (int i = 0; i < ns && slot <= cap; i++, slot++) {
        wchar_t ch = set[i];
        int cx = (slot % COLS) * CELL, cy = (slot / COLS) * CELL;
        TextOutW(dc, cx, cy, &ch, 1);
        SIZE sz;
        GetTextExtentPoint32W(dc, &ch, 1, &sz);
        Glyph *g = &g_glyph[(unsigned)ch];
        g->u0 = (float)cx / ATLAS_SZ;
        g->v0 = (float)cy / ATLAS_SZ;
        g->u1 = (float)(cx + CELL) / ATLAS_SZ;
        g->v1 = (float)(cy + CELL) / ATLAS_SZ;
        g->adv = (float)sz.cx;
        g->valid = 1;
    }

    SelectObject(dc, of);
    SelectObject(dc, old);
    DeleteObject(f);

    unsigned char *alpha = (unsigned char *)malloc((size_t)ATLAS_SZ * ATLAS_SZ);
    for (int i = 0; i < ATLAS_SZ * ATLAS_SZ; i++) alpha[i] = bits[i * 4];
    g_atlas = gfx_tex(ATLAS_SZ, ATLAS_SZ, alpha, GL_RED, 0);
    free(alpha);

    DeleteObject(dib);
    DeleteDC(dc);
    g_font_ready = 1;
    return 0;
}

void gfx_font_free(void) {
    if (g_atlas) glDeleteTextures(1, &g_atlas);
    g_atlas = 0; g_font_ready = 0;
}

float gfx_text_w(const wchar_t *s, float size) {
    if (!s) return 0;
    float sc = size / (float)FONT_PX, w = 0;
    for (const wchar_t *p = s; *p; p++) {
        Glyph *g = &g_glyph[(unsigned)*p];
        w += (g->valid ? g->adv : (float)FONT_PX * 0.5f) * sc;
    }
    return w;
}

float gfx_text_h(float size) { return size * 1.35f; }

/* ================= 2D 批绘制 ================= */
typedef struct { float x, y, u, v, r, g, b, a; } V2V;
#define BATCH_MAX 65536
static V2V g_batch[BATCH_MAX];
static int g_bn = 0;
static GLuint g_prog2 = 0, g2_vao, g2_vbo;
static GLint g2_proj, g2_tex;
static M4 g2_proj_mat;
static int g2_w, g2_h;
static float g_white_u, g_white_v;

static const char *VS2 =
    "#version 330 core\n"
    "layout(location=0) in vec2 aPos;"
    "layout(location=1) in vec2 aUV;"
    "layout(location=2) in vec4 aCol;"
    "uniform mat4 uProj;"
    "out vec2 vUV; out vec4 vCol;"
    "void main(){ gl_Position = uProj * vec4(aPos,0.0,1.0); vUV=aUV; vCol=aCol; }";
static const char *FS2 =
    "#version 330 core\n"
    "in vec2 vUV; in vec4 vCol;"
    "uniform sampler2D uTex;"
    "out vec4 o;"
    "void main(){ o = vec4(vCol.rgb, vCol.a * texture(uTex, vUV).r); }";

static void flush2(void) {
    if (!g_bn) return;
    glBindBuffer(GL_ARRAY_BUFFER, g2_vbo);
    glBufferSubData(GL_ARRAY_BUFFER, 0, (GLsizeiptr)g_bn * sizeof(V2V), g_batch);
    glBindVertexArray(g2_vao);
    glDrawArrays(GL_TRIANGLES, 0, g_bn);
    glBindVertexArray(0);
    g_bn = 0;
}

static void need2(int n) { if (g_bn + n > BATCH_MAX) flush2(); }

static void quad2(float x0, float y0, float x1, float y1,
                  float u0, float v0, float u1, float v1,
                  float r, float g, float b, float a) {
    need2(6);
    V2V *q = g_batch + g_bn;
    q[0] = (V2V){ x0, y0, u0, v0, r, g, b, a };
    q[1] = (V2V){ x1, y0, u1, v0, r, g, b, a };
    q[2] = (V2V){ x1, y1, u1, v1, r, g, b, a };
    q[3] = (V2V){ x0, y0, u0, v0, r, g, b, a };
    q[4] = (V2V){ x1, y1, u1, v1, r, g, b, a };
    q[5] = (V2V){ x0, y1, u0, v1, r, g, b, a };
    g_bn += 6;
}

void gfx2_begin(int w, int h) {
    g2_w = w; g2_h = h;
    if (!g_prog2) {
        g_prog2 = gfx_program(VS2, FS2);
        g2_proj = gfx_u(g_prog2, "uProj");
        g2_tex = gfx_u(g_prog2, "uTex");
        glGenVertexArrays(1, &g2_vao);
        glBindVertexArray(g2_vao);
        glGenBuffers(1, &g2_vbo);
        glBindBuffer(GL_ARRAY_BUFFER, g2_vbo);
        glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)BATCH_MAX * sizeof(V2V), NULL, GL_DYNAMIC_DRAW);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(V2V), (void *)0);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(V2V), (void *)(2 * sizeof(float)));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, sizeof(V2V), (void *)(4 * sizeof(float)));
        glEnableVertexAttribArray(2);
        glBindVertexArray(0);
        g_white_u = (CELL * 0.5f) / ATLAS_SZ;
        g_white_v = (CELL * 0.5f) / ATLAS_SZ;
    }
    g2_proj_mat = m4ortho(0, (float)w, (float)h, 0, -1, 1);
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glBlendEquation(GL_FUNC_ADD);
    glDisable(GL_CULL_FACE);
    glUseProgram(g_prog2);
    glUniformMatrix4fv(g2_proj, 1, GL_FALSE, g2_proj_mat.m);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, g_atlas);
    glUniform1i(g2_tex, 0);
    g_bn = 0;
}

void gfx2_end(void) { flush2(); glDepthMask(GL_TRUE); }

void gfx2_scissor(int x, int y, int w, int h) {
    flush2();
    glEnable(GL_SCISSOR_TEST);
    glScissor(x, g2_h - (y + h), w, h);
}
void gfx2_noscissor(void) { flush2(); glDisable(GL_SCISSOR_TEST); }

void gfx2_rect(float x, float y, float w, float h, float r, float g, float b, float a) {
    quad2(x, y, x + w, y + h, g_white_u, g_white_v, g_white_u, g_white_v, r, g, b, a);
}

void gfx2_grad_v(float x, float y, float w, float h,
                 float r0, float g0, float b0, float a0,
                 float r1, float g1, float b1, float a1) {
    need2(6);
    V2V *q = g_batch + g_bn;
    float u = g_white_u, v = g_white_v;
    q[0] = (V2V){ x,     y,     u, v, r0, g0, b0, a0 };
    q[1] = (V2V){ x + w, y,     u, v, r0, g0, b0, a0 };
    q[2] = (V2V){ x + w, y + h, u, v, r1, g1, b1, a1 };
    q[3] = (V2V){ x,     y,     u, v, r0, g0, b0, a0 };
    q[4] = (V2V){ x + w, y + h, u, v, r1, g1, b1, a1 };
    q[5] = (V2V){ x,     y + h, u, v, r1, g1, b1, a1 };
    g_bn += 6;
}

void gfx2_poly(const float *xy, int npt, float r, float g, float b, float a) {
    if (npt < 3) return;
    need2((npt - 2) * 3);
    for (int i = 1; i < npt - 1; i++) {
        V2V *q = g_batch + g_bn;
        q[0] = (V2V){ xy[0], xy[1], g_white_u, g_white_v, r, g, b, a };
        q[1] = (V2V){ xy[i * 2], xy[i * 2 + 1], g_white_u, g_white_v, r, g, b, a };
        q[2] = (V2V){ xy[(i + 1) * 2], xy[(i + 1) * 2 + 1], g_white_u, g_white_v, r, g, b, a };
        g_bn += 3;
    }
}

static void round_pts(float x, float y, float w, float h, float rad, float *xy, int *n) {
    if (rad < 0.5f) {
        xy[0] = x; xy[1] = y; xy[2] = x + w; xy[3] = y;
        xy[4] = x + w; xy[5] = y + h; xy[6] = x; xy[7] = y + h;
        *n = 4; return;
    }
    if (rad > w * 0.5f) rad = w * 0.5f;
    if (rad > h * 0.5f) rad = h * 0.5f;
    const int seg = 6;
    /* 顺序: 右上 → 右下 → 左下 → 左上 (屏幕坐标 y 向下) */
    float cx[4] = { x + w - rad, x + w - rad, x + rad, x + rad };
    float cy[4] = { y + rad, y + h - rad, y + h - rad, y + rad };
    float a0[4] = { -PI3 * 0.5f, 0.0f, PI3 * 0.5f, PI3 };
    int k = 0;
    for (int c = 0; c < 4; c++)
        for (int s = 0; s <= seg; s++) {
            float a = a0[c] + (PI3 * 0.5f) * s / seg;
            xy[k * 2] = cx[c] + cosf(a) * rad;
            xy[k * 2 + 1] = cy[c] + sinf(a) * rad;
            k++;
        }
    *n = k;
}

void gfx2_round(float x, float y, float w, float h, float rad,
                float r, float g, float b, float a) {
    float xy[128]; int n;
    round_pts(x, y, w, h, rad, xy, &n);
    gfx2_poly(xy, n, r, g, b, a);
}

void gfx2_round_border(float x, float y, float w, float h, float rad, float t,
                       float r, float g, float b, float a) {
    float o[128], in[128]; int no, ni;
    round_pts(x, y, w, h, rad, o, &no);
    round_pts(x + t, y + t, w - 2 * t, h - 2 * t, rad - t, in, &ni);
    if (ni < 3) return;
    need2(no * 6);
    for (int i = 0; i < no; i++) {
        int j = (i + 1) % no;
        int i2 = i % ni, j2 = j % ni;
        V2V *q = g_batch + g_bn;
        float u = g_white_u, v = g_white_v;
        q[0] = (V2V){ o[i * 2], o[i * 2 + 1], u, v, r, g, b, a };
        q[1] = (V2V){ o[j * 2], o[j * 2 + 1], u, v, r, g, b, a };
        q[2] = (V2V){ in[j2 * 2], in[j2 * 2 + 1], u, v, r, g, b, a };
        q[3] = (V2V){ o[i * 2], o[i * 2 + 1], u, v, r, g, b, a };
        q[4] = (V2V){ in[j2 * 2], in[j2 * 2 + 1], u, v, r, g, b, a };
        q[5] = (V2V){ in[i2 * 2], in[i2 * 2 + 1], u, v, r, g, b, a };
        g_bn += 6;
    }
}

void gfx2_line(float x0, float y0, float x1, float y1, float w,
               float r, float g, float b, float a) {
    float dx = x1 - x0, dy = y1 - y0;
    float L = sqrtf(dx * dx + dy * dy);
    if (L < 1e-6f) return;
    float nx = -dy / L * w * 0.5f, ny = dx / L * w * 0.5f;
    need2(6);
    V2V *q = g_batch + g_bn;
    float u = g_white_u, v = g_white_v;
    q[0] = (V2V){ x0 + nx, y0 + ny, u, v, r, g, b, a };
    q[1] = (V2V){ x1 + nx, y1 + ny, u, v, r, g, b, a };
    q[2] = (V2V){ x1 - nx, y1 - ny, u, v, r, g, b, a };
    q[3] = (V2V){ x0 + nx, y0 + ny, u, v, r, g, b, a };
    q[4] = (V2V){ x1 - nx, y1 - ny, u, v, r, g, b, a };
    q[5] = (V2V){ x0 - nx, y0 - ny, u, v, r, g, b, a };
    g_bn += 6;
}

void gfx2_circle(float cx, float cy, float rad, float r, float g, float b, float a) {
    const int seg = 24;
    float xy[128];
    for (int i = 0; i < seg; i++) {
        float t = 2 * PI3 * i / seg;
        xy[i * 2] = cx + cosf(t) * rad;
        xy[i * 2 + 1] = cy + sinf(t) * rad;
    }
    gfx2_poly(xy, seg, r, g, b, a);
}

void gfx2_ring(float cx, float cy, float rad, float t, float r, float g, float b, float a) {
    const int seg = 32;
    need2(seg * 6);
    for (int i = 0; i < seg; i++) {
        float a0 = 2 * PI3 * i / seg, a1 = 2 * PI3 * (i + 1) / seg;
        float c0 = cosf(a0), s0 = sinf(a0), c1 = cosf(a1), s1 = sinf(a1);
        float ri = rad - t;
        V2V *q = g_batch + g_bn;
        float u = g_white_u, v = g_white_v;
        q[0] = (V2V){ cx + c0 * rad, cy + s0 * rad, u, v, r, g, b, a };
        q[1] = (V2V){ cx + c1 * rad, cy + s1 * rad, u, v, r, g, b, a };
        q[2] = (V2V){ cx + c1 * ri,  cy + s1 * ri,  u, v, r, g, b, a };
        q[3] = (V2V){ cx + c0 * rad, cy + s0 * rad, u, v, r, g, b, a };
        q[4] = (V2V){ cx + c1 * ri,  cy + s1 * ri,  u, v, r, g, b, a };
        q[5] = (V2V){ cx + c0 * ri,  cy + s0 * ri,  u, v, r, g, b, a };
        g_bn += 6;
    }
}

void gfx_text(float x, float y, const wchar_t *s, float size,
              float r, float g, float b, float a) {
    if (!s || !g_font_ready) return;
    float sc = size / (float)FONT_PX;
    float pen = x;
    for (const wchar_t *p = s; *p; p++) {
        Glyph *gl = &g_glyph[(unsigned)*p];
        if (!gl->valid) { pen += FONT_PX * 0.5f * sc; continue; }
        float cw = CELL * sc, chh = CELL * sc;
        quad2(pen, y, pen + cw, y + chh, gl->u0, gl->v0, gl->u1, gl->v1, r, g, b, a);
        pen += gl->adv * sc;
    }
}

void gfx_text_clip(float x, float y, float maxw, const wchar_t *s, float size,
                   float r, float g, float b, float a) {
    if (!s) return;
    if (gfx_text_w(s, size) <= maxw) { gfx_text(x, y, s, size, r, g, b, a); return; }
    wchar_t buf[512];
    int n = 0;
    float ell = gfx_text_w(L"…", size);
    while (s[n] && n < 500) {
        buf[n] = s[n]; buf[n + 1] = 0;
        if (gfx_text_w(buf, size) + ell > maxw) break;
        n++;
    }
    buf[n] = L'…'; buf[n + 1] = 0;
    gfx_text(x, y, buf, size, r, g, b, a);
}