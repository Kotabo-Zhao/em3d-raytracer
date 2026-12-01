#if !defined(_WIN32)
#define _POSIX_C_SOURCE 200809L
#endif
/* platform.c — POSIX / Win32 线程与单调时钟实现 */
#include "em3d/platform.h"
#include <stdlib.h>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <process.h>

struct Em3dThread {
    HANDLE handle;
    em3d_thread_fn fn;
    void *arg;
};

static unsigned __stdcall win_trampoline(void *p) {
    Em3dThread *t = (Em3dThread *)p;
    t->fn(t->arg);
    return 0;
}

double em3d_time_ms(void) {
    static LARGE_INTEGER freq = {0};
    if (freq.QuadPart == 0) QueryPerformanceFrequency(&freq);
    LARGE_INTEGER now;
    QueryPerformanceCounter(&now);
    return 1000.0 * (double)now.QuadPart / (double)freq.QuadPart;
}

int em3d_cpu_count(void) {
    SYSTEM_INFO si;
    GetSystemInfo(&si);
    return si.dwNumberOfProcessors > 0 ? (int)si.dwNumberOfProcessors : 1;
}

Em3dThread *em3d_thread_create(em3d_thread_fn fn, void *arg) {
    Em3dThread *t = (Em3dThread *)malloc(sizeof(Em3dThread));
    if (!t) return NULL;
    t->fn = fn;
    t->arg = arg;
    uintptr_t h = _beginthreadex(NULL, 0, win_trampoline, t, 0, NULL);
    if (!h) { free(t); return NULL; }
    t->handle = (HANDLE)h;
    return t;
}

void em3d_thread_join(Em3dThread *t) {
    if (!t) return;
    WaitForSingleObject(t->handle, INFINITE);
    CloseHandle(t->handle);
    free(t);
}

#else /* POSIX (Linux / macOS) */
#include <pthread.h>
#include <time.h>
#include <unistd.h>

struct Em3dThread {
    pthread_t tid;
    em3d_thread_fn fn;
    void *arg;
};

static void *posix_trampoline(void *p) {
    Em3dThread *t = (Em3dThread *)p;
    t->fn(t->arg);
    return NULL;
}

double em3d_time_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1000.0 + (double)ts.tv_nsec * 1e-6;
}

int em3d_cpu_count(void) {
    long n = sysconf(_SC_NPROCESSORS_ONLN);
    return n > 0 ? (int)n : 1;
}

Em3dThread *em3d_thread_create(em3d_thread_fn fn, void *arg) {
    Em3dThread *t = (Em3dThread *)malloc(sizeof(Em3dThread));
    if (!t) return NULL;
    t->fn = fn;
    t->arg = arg;
    if (pthread_create(&t->tid, NULL, posix_trampoline, t) != 0) {
        free(t);
        return NULL;
    }
    return t;
}

void em3d_thread_join(Em3dThread *t) {
    if (!t) return;
    pthread_join(t->tid, NULL);
    free(t);
}
#endif
