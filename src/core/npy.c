/* npy.c — NumPy .npy v1.0 读写, 见 include/em3d/npy.h */
#include "em3d/npy.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *const k_descr[] = { "|u1", "<i4", "<f4", "<f8", "<c8", "<c16" };
static const size_t k_size[] = { 1, 4, 4, 8, 8, 16 };

size_t em3d_npy_elem_size(Em3dNpyType t) {
    return ((unsigned)t < 6u) ? k_size[t] : 0;
}
const char *em3d_npy_descr(Em3dNpyType t) {
    return ((unsigned)t < 6u) ? k_descr[t] : "?";
}

static int host_is_le(void) {
    const uint16_t one = 1;
    unsigned char b;
    memcpy(&b, &one, 1);
    return b == 1;
}

int em3d_npy_write(const char *path, Em3dNpyType dtype, int ndim, const int *shape, const void *data) {
    if (!path || (unsigned)dtype >= 6u || ndim < 0 || ndim > EM3D_NPY_MAX_DIM || (ndim > 0 && !shape)) return -1;
    if (!host_is_le()) return -1;   /* 本项目只面向小端平台 (x86 / ARM LE) */
    size_t count = 1;
    char shp[128];
    size_t sl = 0;
    shp[sl++] = '(';
    for (int i = 0; i < ndim; i++) {
        if (shape[i] < 0) return -1;
        count *= (size_t)shape[i];
        sl += (size_t)snprintf(shp + sl, sizeof(shp) - sl, "%s%d", i ? ", " : "", shape[i]);
    }
    if (ndim == 1) shp[sl++] = ',';   /* 1 维元组写成 (n,) 与 numpy 一致 */
    shp[sl++] = ')';
    shp[sl] = 0;
    char hdr[256];
    int hl = snprintf(hdr, sizeof(hdr), "{'descr': '%s', 'fortran_order': False, 'shape': %s, }",
                      k_descr[dtype], shp);
    if (hl < 0 || hl > 200) return -1;
    size_t total = 10 + (size_t)hl + 1;             /* magic(6)+ver(2)+len(2) + 头 + '\n' */
    size_t pad = (64 - (total % 64)) % 64;
    size_t hlen = (size_t)hl + pad + 1;
    FILE *f = fopen(path, "wb");
    if (!f) return -1;
    unsigned char pre[10] = { 0x93, 'N', 'U', 'M', 'P', 'Y', 1, 0, (unsigned char)(hlen & 0xFF), (unsigned char)(hlen >> 8) };
    int ok = fwrite(pre, 1, 10, f) == 10 && fwrite(hdr, 1, (size_t)hl, f) == (size_t)hl;
    for (size_t i = 0; ok && i < pad; i++) ok = fputc(' ', f) != EOF;
    if (ok) ok = fputc('\n', f) != EOF;
    size_t nbytes = count * k_size[dtype];
    if (ok && nbytes) ok = data && fwrite(data, 1, nbytes, f) == nbytes;
    if (fclose(f) != 0) ok = 0;
    return ok ? 0 : -1;
}

static int set_err(char *err, size_t cap, const char *msg) {
    if (err && cap) snprintf(err, cap, "%s", msg);
    return -1;
}

int em3d_npy_read(const char *path, Em3dNpyArray *out, char *err, size_t err_cap) {
    if (!out) return -1;
    memset(out, 0, sizeof(*out));
    if (!host_is_le()) return set_err(err, err_cap, "big-endian host not supported");
    FILE *f = fopen(path, "rb");
    if (!f) return set_err(err, err_cap, "cannot open file");
    unsigned char pre[12];
    if (fread(pre, 1, 10, f) != 10 || memcmp(pre, "\x93NUMPY", 6) != 0) { fclose(f); return set_err(err, err_cap, "not a .npy file"); }
    size_t hlen;
    if (pre[6] == 1) hlen = (size_t)pre[8] | ((size_t)pre[9] << 8);
    else if (pre[6] == 2 || pre[6] == 3) {
        if (fread(pre + 10, 1, 2, f) != 2) { fclose(f); return set_err(err, err_cap, "truncated header"); }
        hlen = (size_t)pre[8] | ((size_t)pre[9] << 8) | ((size_t)pre[10] << 16) | ((size_t)pre[11] << 24);
    } else { fclose(f); return set_err(err, err_cap, "unsupported .npy version"); }
    if (hlen == 0 || hlen > 65536) { fclose(f); return set_err(err, err_cap, "bad header length"); }
    char *hdr = (char *)malloc(hlen + 1);
    if (!hdr) { fclose(f); return set_err(err, err_cap, "out of memory"); }
    if (fread(hdr, 1, hlen, f) != hlen) { free(hdr); fclose(f); return set_err(err, err_cap, "truncated header"); }
    hdr[hlen] = 0;
    /* descr */
    int dtype = -1;
    const char *d = strstr(hdr, "'descr':");
    if (d) {
        d += 8;
        while (*d == ' ') d++;
        for (int t = 0; t < 6; t++) {
            char q[16];
            snprintf(q, sizeof(q), "'%s'", k_descr[t]);
            if (!strncmp(d, q, strlen(q))) { dtype = t; break; }
        }
        if (dtype < 0 && !strncmp(d, "'<u1'", 5)) dtype = EM3D_NPY_U8;
    }
    if (dtype < 0) { free(hdr); fclose(f); return set_err(err, err_cap, "unsupported dtype"); }
    const char *fo = strstr(hdr, "'fortran_order':");
    if (!fo || strncmp(fo + 16 + strspn(fo + 16, " "), "False", 5) != 0) {
        free(hdr); fclose(f); return set_err(err, err_cap, "fortran_order arrays not supported");
    }
    const char *sp = strstr(hdr, "'shape':");
    if (!sp || !(sp = strchr(sp, '('))) { free(hdr); fclose(f); return set_err(err, err_cap, "missing shape"); }
    sp++;
    int ndim = 0;
    size_t count = 1;
    while (*sp && *sp != ')') {
        while (*sp == ' ' || *sp == ',') sp++;
        if (*sp == ')') break;
        char *e;
        long v = strtol(sp, &e, 10);
        if (e == sp || v < 0 || v > 0x7FFFFFFF || ndim >= EM3D_NPY_MAX_DIM) { free(hdr); fclose(f); return set_err(err, err_cap, "bad shape"); }
        out->shape[ndim++] = (int)v;
        count *= (size_t)v;
        sp = e;
    }
    free(hdr);
    size_t nbytes = count * k_size[dtype];
    void *buf = malloc(nbytes ? nbytes : 1);
    if (!buf) { fclose(f); return set_err(err, err_cap, "out of memory"); }
    if (nbytes && fread(buf, 1, nbytes, f) != nbytes) { free(buf); fclose(f); return set_err(err, err_cap, "truncated data"); }
    fclose(f);
    out->dtype = (Em3dNpyType)dtype;
    out->ndim = ndim;
    out->count = count;
    out->data = buf;
    return 0;
}

void em3d_npy_free(Em3dNpyArray *a) {
    if (!a) return;
    free(a->data);
    memset(a, 0, sizeof(*a));
}
