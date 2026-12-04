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
void gfx_tris3(const V3C *v, int n) { draw3(v, n, GL_TRIANGLES, 1.0f); }
