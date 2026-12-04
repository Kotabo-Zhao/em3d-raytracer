/* gui_port.h — GUI 平台适配层 (P8)
 * Windows: 直接用 Win32 (windows.h / commdlg / dwmapi), 行为与原来一致。
 * Linux / macOS: 用 POSIX 实现 GUI 代码里用到的那一小组 Win32 接口 (后台线程、PostMessage 投递到主循环、
 * 文件对话框、文件属性、建目录、Sleep), 窗口与 GL 上下文由 GLFW 提供 (见 main_glfw.inc)。
 * 只覆盖本仓库 GUI 用到的子集, 不是通用 Win32 仿真。 */
#ifndef EM3D_GUI_PORT_H
#define EM3D_GUI_PORT_H

#ifdef _WIN32
#include <windows.h>
#include <commdlg.h>
#include <dwmapi.h>
#else
#include <pthread.h>
#include <unistd.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

#define WINAPI
#define CALLBACK
#define MAX_PATH 4096
typedef unsigned long DWORD;
typedef void *LPVOID;
typedef void *HANDLE;
typedef void *HWND;
typedef unsigned int UINT;
typedef uintptr_t WPARAM;
typedef intptr_t LPARAM;
typedef intptr_t LRESULT;
typedef int BOOL;
typedef long LONG;
#define WM_APP 0x8000u

/* ---- 线程: CreateThread / WaitForSingleObject / CloseHandle ---- */
typedef DWORD (*GuiThreadProc)(LPVOID);
typedef struct { pthread_t th; GuiThreadProc fn; LPVOID arg; int joined; } GuiThread;
static void *gui_thread_tramp(void *p) { GuiThread *t = (GuiThread *)p; t->fn(t->arg); return NULL; }
static inline HANDLE CreateThread(void *, size_t stack, GuiThreadProc fn, LPVOID arg, DWORD, DWORD *) {
    GuiThread *t = (GuiThread *)calloc(1, sizeof(GuiThread));
    if (!t) return NULL;
    t->fn = fn; t->arg = arg;
    pthread_attr_t a; pthread_attr_init(&a);
    if (stack) pthread_attr_setstacksize(&a, stack < 65536 ? 65536 : stack);
    int rc = pthread_create(&t->th, &a, gui_thread_tramp, t);
    pthread_attr_destroy(&a);
    if (rc) { free(t); return NULL; }
    return t;
}
static inline DWORD WaitForSingleObject(HANDLE h, DWORD) {   /* 超时参数被忽略: 只在退出时等待, 工作线程看 g_cancel 退出 */
    GuiThread *t = (GuiThread *)h;
    if (t && !t->joined) { pthread_join(t->th, NULL); t->joined = 1; }
    return 0;
}
static inline BOOL CloseHandle(HANDLE h) {
    GuiThread *t = (GuiThread *)h;
    if (!t) return 0;
    if (!t->joined) pthread_detach(t->th);
    free(t);
    return 1;
}
static inline void Sleep(DWORD ms) { usleep((useconds_t)ms * 1000u); }

/* ---- PostMessageW: 工作线程 → 主循环的消息队列 (main_glfw.inc 每帧取出交给 on_app_message) ---- */
typedef struct { UINT msg; WPARAM wp; LPARAM lp; } GuiMsg;
static pthread_mutex_t g_port_mq_mu = PTHREAD_MUTEX_INITIALIZER;
static GuiMsg g_port_mq[256];
static int g_port_mq_n = 0;
static inline BOOL PostMessageW(HWND, UINT msg, WPARAM wp, LPARAM lp) {
    pthread_mutex_lock(&g_port_mq_mu);
    int ok = g_port_mq_n < 256;
    if (ok) { g_port_mq[g_port_mq_n].msg = msg; g_port_mq[g_port_mq_n].wp = wp; g_port_mq[g_port_mq_n].lp = lp; g_port_mq_n++; }
    pthread_mutex_unlock(&g_port_mq_mu);
    return ok;
}
static inline int gui_port_take_messages(GuiMsg *out, int cap) {
    pthread_mutex_lock(&g_port_mq_mu);
    int n = g_port_mq_n < cap ? g_port_mq_n : cap;
    memcpy(out, g_port_mq, sizeof(GuiMsg) * (size_t)n);
    memmove(g_port_mq, g_port_mq + n, sizeof(GuiMsg) * (size_t)(g_port_mq_n - n));
    g_port_mq_n -= n;
    pthread_mutex_unlock(&g_port_mq_mu);
    return n;
}

/* ---- 文件 ---- */
#define INVALID_FILE_ATTRIBUTES ((DWORD)-1)
static inline DWORD GetFileAttributesA(const char *p) { struct stat st; return stat(p, &st) == 0 ? 0u : INVALID_FILE_ATTRIBUTES; }
static inline BOOL CreateDirectoryA(const char *p, void *) { return mkdir(p, 0755) == 0; }

/* ---- 文件对话框: zenity (Linux) / osascript (macOS); 都没有时返回 0 (调用方当作取消) ---- */
#define OFN_PATHMUSTEXIST   0x800u
#define OFN_FILEMUSTEXIST   0x1000u
#define OFN_OVERWRITEPROMPT 0x2u
#define OFN_NOCHANGEDIR     0x8u
typedef struct {
    DWORD lStructSize; HWND hwndOwner; const char *lpstrFilter; char *lpstrFile; DWORD nMaxFile;
    DWORD Flags; const char *lpstrDefExt; const char *lpstrTitle;
} OPENFILENAMEA;
static inline BOOL gui_port_file_dialog(OPENFILENAMEA *o, int save) {
    if (!o || !o->lpstrFile || !o->nMaxFile) return 0;
    char cmd[1024];
#ifdef __APPLE__
    snprintf(cmd, sizeof(cmd), save ? "osascript -e 'POSIX path of (choose file name)' 2>/dev/null"
                                    : "osascript -e 'POSIX path of (choose file)' 2>/dev/null");
#else
    snprintf(cmd, sizeof(cmd), "zenity --file-selection %s 2>/dev/null", save ? "--save --confirm-overwrite" : "");
#endif
    FILE *p = popen(cmd, "r");
    if (!p) return 0;
    char buf[MAX_PATH] = "";
    char *r = fgets(buf, sizeof(buf), p);
    int rc = pclose(p);
    if (!r || rc != 0) return 0;
    buf[strcspn(buf, "\r\n")] = 0;
    if (!buf[0]) return 0;
    snprintf(o->lpstrFile, o->nMaxFile, "%s", buf);
    return 1;
}
static inline BOOL GetOpenFileNameA(OPENFILENAMEA *o) { return gui_port_file_dialog(o, 0); }
static inline BOOL GetSaveFileNameA(OPENFILENAMEA *o) { return gui_port_file_dialog(o, 1); }
#endif /* !_WIN32 */

#endif /* EM3D_GUI_PORT_H */
