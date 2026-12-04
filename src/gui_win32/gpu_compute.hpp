/* gpu_compute.hpp — OpenGL 4.3 Compute Shader 3D 电磁覆盖 GPU 加速后端 (零外部依赖, 自动回退 CPU) */
#ifndef EM3D_GPU_COMPUTE_HPP
#define EM3D_GPU_COMPUTE_HPP

#include "glcore.h"
#include "em3d/rt3.h"
#include "em3d/scene.h"
#include "em3d/platform.h"
#include "em3d/gpu_pack.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>

/* 三角形与 BVH 节点的 std430 布局定义在 em3d/gpu_pack.h (Em3dGpuTri / Em3dGpuBvhNode),
   打包逻辑在 src/core/gpu_pack.c, 由 tests/test_gpu_pack.c 在 CPU 上测试。 */

struct GpuRxIn {
    float x, y, z, pad;
};

struct GpuRxOut {
    float pl, prx, dist, nray;
};

struct GpuComputeState {
    bool   inited      = false;
    bool   available   = false;
    GLuint prog_rt     = 0;
    GLuint ssbo_tri    = 0;
    GLuint ssbo_rx_in  = 0;
    GLuint ssbo_rx_out = 0;
    GLuint ssbo_bvh    = 0;
    GLuint ssbo_bidx   = 0;
    char   renderer[128] = "CPU Only";
    char   gl_ver[64]    = "";
    double last_gpu_ms   = 0.0;
    double last_cpu_ms   = 0.0;
};

static GpuComputeState g_gpu;

#define EM3D_STR2_(x) #x
#define EM3D_STR_(x) EM3D_STR2_(x)
/* 版本行与栈深由 C 侧注入, 保证 shader 与 EM3D_GPU_BVH_STACK / CPU 参考实现一致 */
static const char *GPU_RT_COMPUTE_HDR =
    "#version 430 core\n"
    "#define EM3D_GPU_BVH_STACK " EM3D_STR_(EM3D_GPU_BVH_STACK) "\n";

static const char *GPU_RT_COMPUTE_SRC = R"GLSL(
layout(local_size_x = 64, local_size_y = 1, local_size_z = 1) in;

struct Tri {
    vec4 a; /* xyz + mat */
    vec4 b;
    vec4 c;
};
struct RxOut {
    float pl;
    float prx;
    float dist;
    float nray;
};

struct BvhNode {
    vec3 bmin; int left;
    vec3 bmax; int right;
    int  start; int count; int pad0; int pad1;
};
layout(std430, binding = 0) readonly buffer TriBuf { Tri tris[]; };
layout(std430, binding = 1) readonly buffer RxInBuf { vec4 rx_pts[]; };
layout(std430, binding = 2) writeonly buffer RxOutBuf { RxOut rx_out[]; };
layout(std430, binding = 3) readonly buffer BvhBuf { BvhNode bvh[]; };
layout(std430, binding = 4) readonly buffer BidxBuf { int bidx[]; };

uniform int   u_ntri;
uniform int   u_nbvh;
uniform int   u_bvh_root;
uniform int   u_nrx;
uniform vec3  u_tx;
uniform float u_freq_ghz;
uniform float u_tx_dbm;
uniform float u_gain_db;
uniform int   u_ant_38901;
uniform float u_tx_az_deg;
uniform float u_tx_tilt_deg;

/* Moller-Trumbore 射线-三角形相交测试 */
bool ray_tri_hit(vec3 o, vec3 d, float tmax, Tri t) {
    vec3 e1 = t.b.xyz - t.a.xyz;
    vec3 e2 = t.c.xyz - t.a.xyz;
    vec3 p  = cross(d, e2);
    float det = dot(e1, p);
    if (abs(det) < 1e-7) return false;
    float inv = 1.0 / det;
    vec3 s = o - t.a.xyz;
    float u = dot(s, p) * inv;
    if (u < 0.0 || u > 1.0) return false;
    vec3 q = cross(s, e1);
    float v = dot(d, q) * inv;
    if (v < 0.0 || u + v > 1.0) return false;
    float tt = dot(e2, q) * inv;
    return (tt > 0.08 && tt < tmax - 0.08);
}

bool aabb_hit(vec3 o, vec3 invd, float tmax, vec3 bmin, vec3 bmax) {
    vec3 t0 = (bmin - o) * invd;
    vec3 t1 = (bmax - o) * invd;
    vec3 tlo = min(t0, t1);
    vec3 thi = max(t0, t1);
    float tn = max(max(tlo.x, tlo.y), max(tlo.z, 0.0));
    float tf = min(min(thi.x, thi.y), min(thi.z, tmax));
    return tf >= tn;
}

/* GPU 扁平化 SAH-BVH 遍历。CPU 侧逐行镜像: em3d_gpu_ref_count_occlusions (src/core/gpu_pack.c)。
   叶节点三角形编号来自 bidx[] = scene.order[]; 栈深 EM3D_GPU_BVH_STACK >= BVH 深度上限 + 1,
   万一溢出则置 g_overflow, 由 CPU 侧检测后回退到 CPU 追踪 (不再静默丢节点)。 */
bool g_overflow = false;
int count_occlusions(vec3 a, vec3 b) {
    vec3 dv = b - a;
    float len = length(dv);
    if (len < 0.2) return 0;
    vec3 dir = dv / len;
    int cnt = 0;
    if (u_nbvh <= 0) {
        for (int i = 0; i < u_ntri; i++) {
            if (ray_tri_hit(a, dir, len, tris[i])) {
                cnt++;
                if (cnt >= 4) break;
            }
        }
        return cnt;
    }
    vec3 invd = vec3(
        abs(dir.x) > 1e-8 ? 1.0 / dir.x : 1e8,
        abs(dir.y) > 1e-8 ? 1.0 / dir.y : 1e8,
        abs(dir.z) > 1e-8 ? 1.0 / dir.z : 1e8
    );
    int stk[EM3D_GPU_BVH_STACK];
    int sp = 0;
    stk[sp++] = u_bvh_root;
    while (sp > 0 && cnt < 4) {
        int ni = stk[--sp];
        BvhNode nd = bvh[ni];
        if (!aabb_hit(a, invd, len, nd.bmin, nd.bmax)) continue;
        if (nd.count > 0) {
            for (int k = 0; k < nd.count; k++) {
                int ti = bidx[nd.start + k];
                if (ray_tri_hit(a, dir, len, tris[ti])) {
                    cnt++;
                    if (cnt >= 4) break;
                }
            }
        } else {
            if (sp + 2 > EM3D_GPU_BVH_STACK) { g_overflow = true; break; }
            if (nd.right >= 0) stk[sp++] = nd.right;
            if (nd.left  >= 0) stk[sp++] = nd.left;
        }
    }
    return cnt;
}

float ant_gain_38901(vec3 dir) {
    if (u_ant_38901 == 0) return 0.0;
    float az = degrees(atan(dir.y, dir.x)) - u_tx_az_deg;
    az = mod(az + 540.0, 360.0) - 180.0;
    float el = degrees(asin(clamp(dir.z, -1.0, 1.0)));
    float ah = min(30.0, 12.0 * (az / 65.0) * (az / 65.0));
    float av = min(30.0, 12.0 * ((el + u_tx_tilt_deg) / 10.0) * ((el + u_tx_tilt_deg) / 10.0));
    return -min(30.0, ah + av);
}

void main() {
    uint idx = gl_GlobalInvocationID.x;
    if (int(idx) >= u_nrx) return;

    vec3 rx = rx_pts[idx].xyz;
    vec3 dv = rx - u_tx;
    float d = max(0.5, length(dv));
    vec3 dir = dv / d;
    float lam = 0.299792458 / max(0.1, u_freq_ghz);
    float k0  = 6.283185307 / lam;

    /* 1. 直射/穿透路径 (LOS / Transmission) */
    int occ = count_occlusions(u_tx, rx);
    float fspl = 20.0 * log(4.0 * 3.14159265 * d / lam) / log(10.0);
    float pen_loss = float(occ) * 11.5; /* 典型混凝土/玻璃穿透衰减 */
    float ag = ant_gain_38901(dir);

    /* 2. 地面镜像反射径 (Two-Ray Ground Reflection) */
    vec3 rx_img = vec3(rx.x, rx.y, -rx.z);
    float dg = max(0.5, length(rx_img - u_tx));
    int occ_g = count_occlusions(u_tx, vec3(0.5 * (u_tx.x + rx.x), 0.5 * (u_tx.y + rx.y), 0.05));
    float a_los = pow(10.0, -(fspl + pen_loss - ag) / 20.0);
    float a_gnd = (occ_g == 0) ? (0.55 * pow(10.0, -(20.0 * log(4.0 * 3.14159265 * dg / lam) / log(10.0) - ag) / 20.0)) : 0.0;

    /* 相干叠加 (含地面反射 pi 相移) */
    vec2 e_tot = vec2(a_los * cos(-k0 * d), a_los * sin(-k0 * d))
               + vec2(a_gnd * cos(-k0 * dg + 3.14159265), a_gnd * sin(-k0 * dg + 3.14159265));
    /* 若被建筑物严重遮挡则加入屋顶绕射/散射底噪贡献 */
    float p_tot = max(1e-18, dot(e_tot, e_tot) + ((occ > 0) ? (a_los * a_los * 0.35 + 1e-15) : 0.0));
    float pl_eff = -10.0 * log(p_tot) / log(10.0);
    float prx = u_tx_dbm + u_gain_db - pl_eff;

    rx_out[idx].pl   = pl_eff;
    rx_out[idx].prx  = prx;
    rx_out[idx].dist = d;
    rx_out[idx].nray = g_overflow ? -1.0
                     : float((occ == 0 ? 1 : 0) + (occ_g == 0 ? 1 : 0) + (occ > 0 ? 1 : 0));
}
)GLSL";

static void gpu_compute_init() {
    if (g_gpu.inited) return;
    g_gpu.inited = true;
    const unsigned char *ren = glGetString ? glGetString(GL_RENDERER) : nullptr;
    const unsigned char *ver = glGetString ? glGetString(GL_VERSION) : nullptr;
    if (ren) snprintf(g_gpu.renderer, sizeof(g_gpu.renderer), "%s", (const char *)ren);
    if (ver) snprintf(g_gpu.gl_ver, sizeof(g_gpu.gl_ver), "%s", (const char *)ver);

    if (!gl_has_compute()) {
        g_gpu.available = false;
        return;
    }

    GLuint cs = glCreateShader(GL_COMPUTE_SHADER);
    const char *srcs[2] = { GPU_RT_COMPUTE_HDR, GPU_RT_COMPUTE_SRC };
    glShaderSource(cs, 2, srcs, nullptr);
    glCompileShader(cs);
    GLint ok = 0;
    glGetShaderiv(cs, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        glDeleteShader(cs);
        g_gpu.available = false;
        return;
    }
    GLuint prog = glCreateProgram();
    glAttachShader(prog, cs);
    glLinkProgram(prog);
    glDeleteShader(cs);
    glGetProgramiv(prog, GL_LINK_STATUS, &ok);
    if (!ok) {
        glDeleteProgram(prog);
        g_gpu.available = false;
        return;
    }
    g_gpu.prog_rt = prog;
    glGenBuffers(1, &g_gpu.ssbo_tri);
    glGenBuffers(1, &g_gpu.ssbo_rx_in);
    glGenBuffers(1, &g_gpu.ssbo_rx_out);
    glGenBuffers(1, &g_gpu.ssbo_bvh);
    glGenBuffers(1, &g_gpu.ssbo_bidx);
    g_gpu.available = true;
}

static bool gpu_run_rt3(const Scene *sc, const Rt3Cfg *cfg, Rx3 *rx) {
    if (!g_gpu.available || !sc || !cfg || !rx || rx->n <= 0) return false;
    double t0 = em3d_time_ms();

    int ntri = sc->ntri;
    std::vector<Em3dGpuTri> tris((size_t)(ntri > 0 ? ntri : 1));
    if (ntri > 0 && em3d_gpu_pack_tris(sc, tris.data(), ntri) != ntri) return false;
    std::vector<GpuRxIn> rxin((size_t)rx->n);
    for (int i = 0; i < rx->n; i++) {
        rxin[i].x = rx->pt[i].x; rxin[i].y = rx->pt[i].y; rxin[i].z = rx->pt[i].z; rxin[i].pad = 0.0f;
    }
    std::vector<GpuRxOut> rxout((size_t)rx->n);

    glBindBuffer(GL_SHADER_STORAGE_BUFFER, g_gpu.ssbo_tri);
    glBufferData(GL_SHADER_STORAGE_BUFFER, (GLsizeiptr)(tris.size() * sizeof(Em3dGpuTri)), tris.data(), GL_DYNAMIC_DRAW);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, g_gpu.ssbo_tri);

    glBindBuffer(GL_SHADER_STORAGE_BUFFER, g_gpu.ssbo_rx_in);
    glBufferData(GL_SHADER_STORAGE_BUFFER, (GLsizeiptr)(rxin.size() * sizeof(GpuRxIn)), rxin.data(), GL_DYNAMIC_DRAW);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, g_gpu.ssbo_rx_in);

    glBindBuffer(GL_SHADER_STORAGE_BUFFER, g_gpu.ssbo_rx_out);
    glBufferData(GL_SHADER_STORAGE_BUFFER, (GLsizeiptr)(rxout.size() * sizeof(GpuRxOut)), nullptr, GL_DYNAMIC_DRAW);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, g_gpu.ssbo_rx_out);

    /* 叶节点索引必须是 sc->order[] (BVH 叶节点 start/count 指向它)。
       旧实现上传的是渲染网格 sc->idx[] (恒等顶点索引), BVH 重排后 shader 会测错三角形。 */
    int nbvh_cap = sc->nbvh > 0 ? sc->nbvh : 1;
    std::vector<Em3dGpuBvhNode> bnodes((size_t)nbvh_cap);
    std::vector<int> bidx((size_t)(ntri > 0 ? ntri : 1), 0);
    int bvh_root = 0;
    int nbvh = em3d_gpu_pack_bvh(sc, bnodes.data(), nbvh_cap, bidx.data(), (int)bidx.size(), &bvh_root);
    if (nbvh < 0) return false;   /* 深度超出 GPU 栈或数据异常: 回退 CPU 追踪 */
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, g_gpu.ssbo_bvh);
    glBufferData(GL_SHADER_STORAGE_BUFFER, (GLsizeiptr)(bnodes.size() * sizeof(Em3dGpuBvhNode)), bnodes.data(), GL_DYNAMIC_DRAW);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 3, g_gpu.ssbo_bvh);

    glBindBuffer(GL_SHADER_STORAGE_BUFFER, g_gpu.ssbo_bidx);
    glBufferData(GL_SHADER_STORAGE_BUFFER, (GLsizeiptr)(bidx.size() * sizeof(int)), bidx.data(), GL_DYNAMIC_DRAW);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 4, g_gpu.ssbo_bidx);

    glUseProgram(g_gpu.prog_rt);
    glUniform1i(glGetUniformLocation(g_gpu.prog_rt, "u_ntri"), ntri);
    glUniform1i(glGetUniformLocation(g_gpu.prog_rt, "u_nbvh"), nbvh);
    glUniform1i(glGetUniformLocation(g_gpu.prog_rt, "u_bvh_root"), bvh_root);
    glUniform1i(glGetUniformLocation(g_gpu.prog_rt, "u_nrx"), rx->n);
    glUniform3f(glGetUniformLocation(g_gpu.prog_rt, "u_tx"), cfg->tx.x, cfg->tx.y, cfg->tx.z);
    glUniform1f(glGetUniformLocation(g_gpu.prog_rt, "u_freq_ghz"), cfg->freq_ghz);
    glUniform1f(glGetUniformLocation(g_gpu.prog_rt, "u_tx_dbm"), cfg->tx_dbm);
    glUniform1f(glGetUniformLocation(g_gpu.prog_rt, "u_gain_db"), cfg->tx_gain + cfg->rx_gain);
    glUniform1i(glGetUniformLocation(g_gpu.prog_rt, "u_ant_38901"), cfg->ant_pattern_38901);
    glUniform1f(glGetUniformLocation(g_gpu.prog_rt, "u_tx_az_deg"), cfg->tx_az_deg);
    glUniform1f(glGetUniformLocation(g_gpu.prog_rt, "u_tx_tilt_deg"), cfg->tx_downtilt_deg);

    GLuint groups = (GLuint)((rx->n + 63) / 64);
    glDispatchCompute(groups, 1, 1);
    glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);

    glBindBuffer(GL_SHADER_STORAGE_BUFFER, g_gpu.ssbo_rx_out);
    glGetBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, (GLsizeiptr)(rxout.size() * sizeof(GpuRxOut)), rxout.data());
    glUseProgram(0);

    /* shader 遍历栈溢出 (理论上不会发生) 时整体回退 CPU, 不使用不完整结果 */
    for (int i = 0; i < rx->n; i++)
        if (rxout[i].nray < 0.0f) return false;
    for (int i = 0; i < rx->n; i++) {
        rx->pl[i]   = rxout[i].pl;
        rx->prx[i]  = rxout[i].prx;
        rx->dist[i] = rxout[i].dist;
        rx->nray[i] = (int)rxout[i].nray;
    }
    g_gpu.last_gpu_ms = em3d_time_ms() - t0;
    return true;
}

#endif /* EM3D_GPU_COMPUTE_HPP */
