/* platform.h — 跨平台线程、原子与高精度计时抽象层 (POSIX / Win32, 零第三方依赖) */
#ifndef EM3D_PLATFORM_H
#define EM3D_PLATFORM_H

#include <stdint.h>
#include <stddef.h>
#ifndef __cplusplus
#include <stdatomic.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

#ifdef __cplusplus
typedef volatile int em3d_atomic_int;
static inline void em3d_atomic_store(em3d_atomic_int *a, int v) { *a = v; }
static inline int em3d_atomic_load(const em3d_atomic_int *a) { return *a; }
#else
typedef atomic_int em3d_atomic_int;
static inline void em3d_atomic_store(em3d_atomic_int *a, int v) {
    atomic_store_explicit(a, v, memory_order_release);
}
static inline int em3d_atomic_load(const em3d_atomic_int *a) {
    return atomic_load_explicit(a, memory_order_acquire);
}
#endif

/* 高精度单调时钟（毫秒） */
double em3d_time_ms(void);

/* 构建时的源码版本 (git describe --always --dirty, 构建系统通过 -DEM3D_GIT_HASH 注入;
   未注入时为 "unknown")。所有结果文件的元数据都带上它, 用于追溯与复现。 */
const char *em3d_git_hash(void);

/* 逻辑 CPU 核心数（至少返回 1） */
int em3d_cpu_count(void);

/* 轻量跨平台线程句柄 */
typedef struct Em3dThread Em3dThread;
typedef void (*em3d_thread_fn)(void *arg);

Em3dThread *em3d_thread_create(em3d_thread_fn fn, void *arg);
void        em3d_thread_join(Em3dThread *t);

/* 一次性初始化 (call_once 语义) 与互斥锁。
   两者都支持静态初始化 (EM3D_ONCE_INIT / EM3D_MUTEX_INIT), 无需显式创建/销毁,
   适合保护库内部的懒初始化表与全局缓存。
   Win32: INIT_ONCE / SRWLOCK (均为单指针尺寸, 零初始化即合法初值, 头文件不引入 <windows.h>);
   POSIX: pthread_once / pthread_mutex。 */
#if defined(_WIN32)
typedef struct { void *opaque_; } em3d_once_t;
typedef struct { void *opaque_; } em3d_mutex_t;
#define EM3D_ONCE_INIT  { 0 }
#define EM3D_MUTEX_INIT { 0 }
#else
#include <pthread.h>
typedef pthread_once_t  em3d_once_t;
typedef pthread_mutex_t em3d_mutex_t;
#define EM3D_ONCE_INIT  PTHREAD_ONCE_INIT
#define EM3D_MUTEX_INIT PTHREAD_MUTEX_INITIALIZER
#endif

typedef void (*em3d_once_fn)(void);
void em3d_once(em3d_once_t *once, em3d_once_fn fn);
void em3d_mutex_lock(em3d_mutex_t *m);
void em3d_mutex_unlock(em3d_mutex_t *m);

/* 跨平台尾零计数 (兼容 GCC/Clang/MSVC) */
static inline int em3d_ctz64(uint64_t v) {
#if defined(__GNUC__) || defined(__clang__)
    return __builtin_ctzll(v);
#elif defined(_MSC_VER)
    unsigned long idx = 0;
    _BitScanForward64(&idx, v);
    return (int)idx;
#else
    int n = 0;
    while ((v & 1ULL) == 0ULL) { v >>= 1; n++; }
    return n;
#endif
}

#ifdef __cplusplus
}
#endif
#endif /* EM3D_PLATFORM_H */
