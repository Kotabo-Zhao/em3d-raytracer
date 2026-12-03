#ifndef GLCORE_H
#define GLCORE_H

#include <windows.h>
#include <stddef.h>

typedef unsigned int   GLenum;
typedef unsigned int   GLuint;
typedef int            GLint;
typedef int            GLsizei;
typedef float          GLfloat;
typedef unsigned char  GLboolean;
typedef char           GLchar;
typedef ptrdiff_t      GLintptr;
typedef ptrdiff_t      GLsizeiptr;
typedef unsigned int   GLbitfield;

#define GL_FALSE 0
#define GL_TRUE  1
#define GL_NO_ERROR 0
#define GL_TRIANGLES 0x0004
#define GL_LINES 0x0001
#define GL_LINE_STRIP 0x0003
#define GL_POINTS 0x0000
#define GL_FLOAT 0x1406
#define GL_UNSIGNED_INT 0x1405
#define GL_UNSIGNED_SHORT 0x1403
#define GL_DEPTH_TEST 0x0B71
#define GL_CULL_FACE 0x0B44
#define GL_BLEND 0x0BE2
#define GL_MULTISAMPLE 0x809D
#define GL_PROGRAM_POINT_SIZE 0x8642
#define GL_LESS 0x0201
#define GL_LEQUAL 0x0203
#define GL_BACK 0x0405
#define GL_FRONT 0x0404
#define GL_CCW 0x0901
#define GL_CW 0x0900
#define GL_SRC_ALPHA 0x0302
#define GL_ONE_MINUS_SRC_ALPHA 0x0303
#define GL_ONE 1
#define GL_ZERO 0
#define GL_FUNC_ADD 0x8006
#define GL_COLOR_BUFFER_BIT 0x4000
#define GL_DEPTH_BUFFER_BIT 0x0100
#define GL_ARRAY_BUFFER 0x8892
#define GL_ELEMENT_ARRAY_BUFFER 0x8893
#define GL_STATIC_DRAW 0x88E4
#define GL_DYNAMIC_DRAW 0x88E8
#define GL_STREAM_DRAW 0x88E0
#define GL_FRAGMENT_SHADER 0x8B30
#define GL_VERTEX_SHADER 0x8B31
#define GL_COMPUTE_SHADER 0x91B9
#define GL_SHADER_STORAGE_BUFFER 0x90D2
#define GL_SHADER_STORAGE_BARRIER_BIT 0x00002000
#define GL_RENDERER 0x1F01
#define GL_VERSION 0x1F02
#define GL_COMPILE_STATUS 0x8B81
#define GL_LINK_STATUS 0x8B82
#define GL_INFO_LOG_LENGTH 0x8B84
#define GL_TEXTURE_2D 0x0DE1
#define GL_TEXTURE0 0x84C0
#define GL_TEXTURE_MIN_FILTER 0x2801
#define GL_TEXTURE_MAG_FILTER 0x2800
#define GL_TEXTURE_WRAP_S 0x2802
#define GL_TEXTURE_WRAP_T 0x2803
#define GL_LINEAR 0x2601
#define GL_NEAREST 0x2600
#define GL_LINEAR_MIPMAP_LINEAR 0x2703
#define GL_CLAMP_TO_EDGE 0x812F
#define GL_REPEAT 0x2901
#define GL_RGBA 0x1908
#define GL_RED 0x1903
#define GL_RGB 0x1907
#define GL_UNSIGNED_BYTE 0x1401
#define GL_DEPTH_COMPONENT 0x1902
#define GL_DEPTH_COMPONENT24 0x81A6
#define GL_FRAMEBUFFER 0x8D40
#define GL_DEPTH_ATTACHMENT 0x8D00
#define GL_FRAMEBUFFER_COMPLETE 0x8CD5
#define GL_TEXTURE_COMPARE_MODE 0x884C
#define GL_COMPARE_REF_TO_TEXTURE 0x884E
#define GL_MAX_TEXTURE_SIZE 0x0D33
#define GL_SAMPLES 0x80A9
#define GL_POLYGON_OFFSET_FILL 0x8037
#define GL_SCISSOR_TEST 0x0C11
#define GL_UNPACK_ALIGNMENT 0x0CF5

#define WGL_DRAW_TO_WINDOW_ARB   0x2001
#define WGL_SUPPORT_OPENGL_ARB   0x2010
#define WGL_DOUBLE_BUFFER_ARB    0x2011
#define WGL_PIXEL_TYPE_ARB       0x2013
#define WGL_TYPE_RGBA_ARB        0x202B
#define WGL_COLOR_BITS_ARB       0x2014
#define WGL_DEPTH_BITS_ARB       0x2022
#define WGL_STENCIL_BITS_ARB     0x2023
#define WGL_SAMPLE_BUFFERS_ARB   0x2041
#define WGL_SAMPLES_ARB          0x2042
#define WGL_CONTEXT_MAJOR_VERSION_ARB 0x2091
#define WGL_CONTEXT_MINOR_VERSION_ARB 0x2092
#define WGL_CONTEXT_PROFILE_MASK_ARB  0x9126
#define WGL_CONTEXT_CORE_PROFILE_BIT_ARB 0x00000001

/* ---- 函数指针 ---- */
#define GLFN(ret, name, args) extern ret (WINAPI *name) args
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

typedef HGLRC (WINAPI *PF_wglCreateContextAttribsARB)(HDC, HGLRC, const int*);
typedef BOOL  (WINAPI *PF_wglSwapIntervalEXT)(int);
typedef BOOL  (WINAPI *PF_wglChoosePixelFormatARB)(HDC, const int*, const float*, UINT, int*, UINT*);
extern PF_wglCreateContextAttribsARB p_wglCreateContextAttribsARB;
extern PF_wglSwapIntervalEXT       p_wglSwapIntervalEXT;
extern PF_wglChoosePixelFormatARB  p_wglChoosePixelFormatARB;

int  gl_load(void);          /* 返回 0 成功 */
int  gl_has_compute(void);   /* 返回 1 表示支持 OpenGL 4.3 Compute Shader */
void gl_load_wgl(HDC dc);

#endif