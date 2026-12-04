#if !defined(_WIN32)
#define _POSIX_C_SOURCE 200809L
#if defined(__APPLE__)
#define _DARWIN_C_SOURCE 1   /* macOS: _POSIX_C_SOURCE 会隐藏 _SC_NPROCESSORS_ONLN */
#endif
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

_Static_assert(sizeof(INIT_ONCE) == sizeof(em3d_once_t), "em3d_once_t must match INIT_ONCE");
_Static_assert(sizeof(SRWLOCK) == sizeof(em3d_mutex_t), "em3d_mutex_t must match SRWLOCK");

static BOOL CALLBACK win_once_trampoline(PINIT_ONCE once, PVOID param, PVOID *ctx) {
    (void)once; (void)ctx;
    em3d_once_fn fn = *(const em3d_once_fn *)param;
    fn();
    return TRUE;
}

void em3d_once(em3d_once_t *once, em3d_once_fn fn) {
    InitOnceExecuteOnce((PINIT_ONCE)once, win_once_trampoline, (PVOID)&fn, NULL);
}

void em3d_mutex_lock(em3d_mutex_t *m)   { AcquireSRWLockExclusive((PSRWLOCK)m); }
void em3d_mutex_unlock(em3d_mutex_t *m) { ReleaseSRWLockExclusive((PSRWLOCK)m); }

static LARGE_INTEGER g_qpc_freq;
static em3d_once_t   g_qpc_once = EM3D_ONCE_INIT;
static void qpc_init(void) { QueryPerformanceFrequency(&g_qpc_freq); }

double em3d_time_ms(void) {
    em3d_once(&g_qpc_once, qpc_init);
    LARGE_INTEGER freq = g_qpc_freq;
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

void em3d_once(em3d_once_t *once, em3d_once_fn fn) { pthread_once(once, fn); }
void em3d_mutex_lock(em3d_mutex_t *m)   { pthread_mutex_lock(m); }
void em3d_mutex_unlock(em3d_mutex_t *m) { pthread_mutex_unlock(m); }
#endif

#ifndef EM3D_GIT_HASH
#define EM3D_GIT_HASH "unknown"
#endif
const char *em3d_git_hash(void) { return EM3D_GIT_HASH; }
