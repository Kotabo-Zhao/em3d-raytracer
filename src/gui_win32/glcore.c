#include "glcore.h"
#include <stdio.h>

#define GLFN(ret, name, args) ret (WINAPI *name) args = NULL
GLFN(const unsigned char*, glGetString, (GLenum));
GLFN(void, glGetIntegerv, (GLenum, GLint*));
GLFN(GLenum, glGetError, (void));
GLFN(void, glEnable, (GLenum));
GLFN(void, glDisable, (GLenum));
GLFN(void, glClear, (GLbitfield));
GLFN(void, glClearColor, (GLfloat, GLfloat, GLfloat, GLfloat));
GLFN(void, glViewport, (GLint, GLint, GLsizei, GLsizei));
GLFN(void, glScissor, (GLint, GLint, GLsizei, GLsizei));
GLFN(void, glDepthFunc, (GLenum));
GLFN(void, glDepthMask, (GLboolean));
GLFN(void, glBlendFunc, (GLenum, GLenum));
GLFN(void, glBlendEquation, (GLenum));
GLFN(void, glCullFace, (GLenum));
GLFN(void, glFrontFace, (GLenum));
GLFN(void, glLineWidth, (GLfloat));
GLFN(void, glPolygonOffset, (GLfloat, GLfloat));
GLFN(void, glGenBuffers, (GLsizei, GLuint*));
GLFN(void, glBindBuffer, (GLenum, GLuint));
GLFN(void, glBufferData, (GLenum, GLsizeiptr, const void*, GLenum));
GLFN(void, glBufferSubData, (GLenum, GLintptr, GLsizeiptr, const void*));
GLFN(void, glDeleteBuffers, (GLsizei, const GLuint*));
GLFN(void, glGenVertexArrays, (GLsizei, GLuint*));
GLFN(void, glBindVertexArray, (GLuint));
GLFN(void, glDeleteVertexArrays, (GLsizei, const GLuint*));
GLFN(void, glVertexAttribPointer, (GLuint, GLint, GLenum, GLboolean, GLsizei, const void*));
GLFN(void, glEnableVertexAttribArray, (GLuint));
GLFN(GLuint, glCreateShader, (GLenum));
GLFN(void, glShaderSource, (GLuint, GLsizei, const GLchar* const*, const GLint*));
GLFN(void, glCompileShader, (GLuint));
GLFN(void, glGetShaderiv, (GLuint, GLenum, GLint*));
GLFN(void, glGetShaderInfoLog, (GLuint, GLsizei, GLsizei*, GLchar*));
GLFN(GLuint, glCreateProgram, (void));
GLFN(void, glAttachShader, (GLuint, GLuint));
GLFN(void, glLinkProgram, (GLuint));
GLFN(void, glGetProgramiv, (GLuint, GLenum, GLint*));
GLFN(void, glGetProgramInfoLog, (GLuint, GLsizei, GLsizei*, GLchar*));
GLFN(void, glUseProgram, (GLuint));
GLFN(void, glDeleteShader, (GLuint));
GLFN(void, glDeleteProgram, (GLuint));
GLFN(GLint, glGetUniformLocation, (GLuint, const GLchar*));
GLFN(void, glUniform1i, (GLint, GLint));
GLFN(void, glUniform1f, (GLint, GLfloat));
GLFN(void, glUniform2f, (GLint, GLfloat, GLfloat));
GLFN(void, glUniform3f, (GLint, GLfloat, GLfloat, GLfloat));
GLFN(void, glUniform4f, (GLint, GLfloat, GLfloat, GLfloat, GLfloat));
GLFN(void, glUniformMatrix4fv, (GLint, GLsizei, GLboolean, const GLfloat*));
GLFN(void, glGenTextures, (GLsizei, GLuint*));
GLFN(void, glBindTexture, (GLenum, GLuint));
GLFN(void, glTexImage2D, (GLenum, GLint, GLint, GLsizei, GLsizei, GLint, GLenum, GLenum, const void*));
GLFN(void, glTexSubImage2D, (GLenum, GLint, GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, const void*));
GLFN(void, glTexParameteri, (GLenum, GLenum, GLint));
GLFN(void, glGenerateMipmap, (GLenum));
GLFN(void, glActiveTexture, (GLenum));
GLFN(void, glDeleteTextures, (GLsizei, const GLuint*));
GLFN(void, glPixelStorei, (GLenum, GLint));
GLFN(void, glGenFramebuffers, (GLsizei, GLuint*));
GLFN(void, glBindFramebuffer, (GLenum, GLuint));
GLFN(void, glFramebufferTexture2D, (GLenum, GLenum, GLenum, GLuint, GLint));
GLFN(GLenum, glCheckFramebufferStatus, (GLenum));
GLFN(void, glDeleteFramebuffers, (GLsizei, const GLuint*));
GLFN(void, glDrawArrays, (GLenum, GLint, GLsizei));
GLFN(void, glDrawElements, (GLenum, GLsizei, GLenum, const void*));
GLFN(void, glDispatchCompute, (GLuint, GLuint, GLuint));
GLFN(void, glMemoryBarrier, (GLbitfield));
GLFN(void, glBindBufferBase, (GLenum, GLuint, GLuint));
GLFN(void, glGetBufferSubData, (GLenum, GLintptr, GLsizeiptr, void*));
#undef GLFN

PF_wglCreateContextAttribsARB p_wglCreateContextAttribsARB = NULL;
PF_wglSwapIntervalEXT       p_wglSwapIntervalEXT = NULL;
PF_wglChoosePixelFormatARB  p_wglChoosePixelFormatARB = NULL;

static void *proc(const char *n) {
    void *p = (void *)wglGetProcAddress(n);
    if (!p) p = (void *)GetProcAddress(GetModuleHandleA("opengl32.dll"), n);
    return p;
}

int gl_load(void) {
    int missing = 0;
    #define GLFN(ret, name, args) \
        name = (ret (WINAPI *)args)proc(#name); \
        if (!name) { missing++; fprintf(stderr, "missing GL: %s\n", #name); }
    GLFN(const unsigned char*, glGetString, (GLenum));
    GLFN(void, glGetIntegerv, (GLenum, GLint*));
    GLFN(GLenum, glGetError, (void));
    GLFN(void, glEnable, (GLenum));
    GLFN(void, glDisable, (GLenum));
    GLFN(void, glClear, (GLbitfield));
    GLFN(void, glClearColor, (GLfloat, GLfloat, GLfloat, GLfloat));
    GLFN(void, glViewport, (GLint, GLint, GLsizei, GLsizei));
    GLFN(void, glScissor, (GLint, GLint, GLsizei, GLsizei));
    GLFN(void, glDepthFunc, (GLenum));
    GLFN(void, glDepthMask, (GLboolean));
    GLFN(void, glBlendFunc, (GLenum, GLenum));
    GLFN(void, glBlendEquation, (GLenum));
    GLFN(void, glCullFace, (GLenum));
    GLFN(void, glFrontFace, (GLenum));
    GLFN(void, glLineWidth, (GLfloat));
    GLFN(void, glPolygonOffset, (GLfloat, GLfloat));
    GLFN(void, glGenBuffers, (GLsizei, GLuint*));
    GLFN(void, glBindBuffer, (GLenum, GLuint));
    GLFN(void, glBufferData, (GLenum, GLsizeiptr, const void*, GLenum));
    GLFN(void, glBufferSubData, (GLenum, GLintptr, GLsizeiptr, const void*));
    GLFN(void, glDeleteBuffers, (GLsizei, const GLuint*));
    GLFN(void, glGenVertexArrays, (GLsizei, GLuint*));
    GLFN(void, glBindVertexArray, (GLuint));
    GLFN(void, glDeleteVertexArrays, (GLsizei, const GLuint*));
    GLFN(void, glVertexAttribPointer, (GLuint, GLint, GLenum, GLboolean, GLsizei, const void*));
    GLFN(void, glEnableVertexAttribArray, (GLuint));
    GLFN(GLuint, glCreateShader, (GLenum));
    GLFN(void, glShaderSource, (GLuint, GLsizei, const GLchar* const*, const GLint*));
    GLFN(void, glCompileShader, (GLuint));
    GLFN(void, glGetShaderiv, (GLuint, GLenum, GLint*));
    GLFN(void, glGetShaderInfoLog, (GLuint, GLsizei, GLsizei*, GLchar*));
    GLFN(GLuint, glCreateProgram, (void));
    GLFN(void, glAttachShader, (GLuint, GLuint));
    GLFN(void, glLinkProgram, (GLuint));
    GLFN(void, glGetProgramiv, (GLuint, GLenum, GLint*));
    GLFN(void, glGetProgramInfoLog, (GLuint, GLsizei, GLsizei*, GLchar*));
    GLFN(void, glUseProgram, (GLuint));
    GLFN(void, glDeleteShader, (GLuint));
    GLFN(void, glDeleteProgram, (GLuint));
    GLFN(GLint, glGetUniformLocation, (GLuint, const GLchar*));
    GLFN(void, glUniform1i, (GLint, GLint));
    GLFN(void, glUniform1f, (GLint, GLfloat));
    GLFN(void, glUniform2f, (GLint, GLfloat, GLfloat));
    GLFN(void, glUniform3f, (GLint, GLfloat, GLfloat, GLfloat));
    GLFN(void, glUniform4f, (GLint, GLfloat, GLfloat, GLfloat, GLfloat));
    GLFN(void, glUniformMatrix4fv, (GLint, GLsizei, GLboolean, const GLfloat*));
    GLFN(void, glGenTextures, (GLsizei, GLuint*));
    GLFN(void, glBindTexture, (GLenum, GLuint));
    GLFN(void, glTexImage2D, (GLenum, GLint, GLint, GLsizei, GLsizei, GLint, GLenum, GLenum, const void*));
    GLFN(void, glTexSubImage2D, (GLenum, GLint, GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, const void*));
    GLFN(void, glTexParameteri, (GLenum, GLenum, GLint));
    GLFN(void, glGenerateMipmap, (GLenum));
    GLFN(void, glActiveTexture, (GLenum));
    GLFN(void, glDeleteTextures, (GLsizei, const GLuint*));
    GLFN(void, glPixelStorei, (GLenum, GLint));
    GLFN(void, glGenFramebuffers, (GLsizei, GLuint*));
    GLFN(void, glBindFramebuffer, (GLenum, GLuint));
    GLFN(void, glFramebufferTexture2D, (GLenum, GLenum, GLenum, GLuint, GLint));
    GLFN(GLenum, glCheckFramebufferStatus, (GLenum));
    GLFN(void, glDeleteFramebuffers, (GLsizei, const GLuint*));
    GLFN(void, glDrawArrays, (GLenum, GLint, GLsizei));
    GLFN(void, glDrawElements, (GLenum, GLsizei, GLenum, const void*));
    #undef GLFN
    /* OpenGL 4.3 Compute Shader 扩展为可选加载 (老驱动自动回退 CPU) */
    glDispatchCompute  = (void (WINAPI *)(GLuint, GLuint, GLuint))proc("glDispatchCompute");
    glMemoryBarrier    = (void (WINAPI *)(GLbitfield))proc("glMemoryBarrier");
    glBindBufferBase   = (void (WINAPI *)(GLenum, GLuint, GLuint))proc("glBindBufferBase");
    glGetBufferSubData = (void (WINAPI *)(GLenum, GLintptr, GLsizeiptr, void*))proc("glGetBufferSubData");
    return missing ? -1 : 0;
}

int gl_has_compute(void) {
    return (glDispatchCompute && glMemoryBarrier && glBindBufferBase && glGetBufferSubData) ? 1 : 0;
}

void gl_load_wgl(HDC dc) {
    (void)dc;
    p_wglCreateContextAttribsARB = (PF_wglCreateContextAttribsARB)proc("wglCreateContextAttribsARB");
    p_wglSwapIntervalEXT = (PF_wglSwapIntervalEXT)proc("wglSwapIntervalEXT");
    p_wglChoosePixelFormatARB = (PF_wglChoosePixelFormatARB)proc("wglChoosePixelFormatARB");
}