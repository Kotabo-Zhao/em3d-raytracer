/* npy.h — NumPy .npy v1.0 读写 (小端, C 顺序), 供探针转储与 GUI 回放使用
 *
 * 格式: "\x93NUMPY" + 版本 1.0 + uint16 头长 + Python 字面量字典头 (按 64 字节对齐, '\n' 结尾) + 原始数据。
 * numpy.load / MATLAB(readNPY) / 本库 em3d_npy_read 都能直接读。
 */
#ifndef EM3D_NPY_H
#define EM3D_NPY_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    EM3D_NPY_U8  = 0,  /* '|u1' */
    EM3D_NPY_I32 = 1,  /* '<i4' */
    EM3D_NPY_F32 = 2,  /* '<f4' */
    EM3D_NPY_F64 = 3,  /* '<f8' */
    EM3D_NPY_C64 = 4,  /* '<c8'  复数: 交错的 float32 (re, im) */
    EM3D_NPY_C128 = 5  /* '<c16' 复数: 交错的 float64 (re, im) */
} Em3dNpyType;

#define EM3D_NPY_MAX_DIM 4

typedef struct {
    Em3dNpyType dtype;
    int    ndim;
    int    shape[EM3D_NPY_MAX_DIM];
    size_t count;   /* 元素个数 (复数算 1 个) */
    void  *data;    /* malloc 分配, em3d_npy_free 释放 */
} Em3dNpyArray;

size_t      em3d_npy_elem_size(Em3dNpyType t);
const char *em3d_npy_descr(Em3dNpyType t);

/* 写 .npy 文件; 成功返回 0 */
int  em3d_npy_write(const char *path, Em3dNpyType dtype, int ndim, const int *shape, const void *data);
/* 读 .npy 文件 (仅支持上面 6 种 dtype、fortran_order=False、ndim<=4); 成功返回 0 */
int  em3d_npy_read(const char *path, Em3dNpyArray *out, char *err, size_t err_cap);
void em3d_npy_free(Em3dNpyArray *a);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_NPY_H */
