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

/* 逻辑 CPU 核心数（至少返回 1） */
int em3d_cpu_count(void);

/* 轻量跨平台线程句柄 */
typedef struct Em3dThread Em3dThread;
typedef void (*em3d_thread_fn)(void *arg);

Em3dThread *em3d_thread_create(em3d_thread_fn fn, void *arg);
void        em3d_thread_join(Em3dThread *t);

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
