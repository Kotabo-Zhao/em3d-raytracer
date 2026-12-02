/* OpenGL 3.3 core renderer: sky / PBR-ish surfaces / shadow map / rays / heat. */
#include "render.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ===================== 常量与调色 ===================== */

#define SHADOW_SZ   2048
#define MAX_RAYSEG  120000
/* AAA 电影级 ACES Filmic 色调映射 (Narkowicz 2015 / UE5 标准曲线) */
#define TMGLSL \
    "vec3 tonemap(vec3 c, float e){\n" \
    "  vec3 x = max(c * e * 0.85, vec3(0.0));\n" \
    "  vec3 mapped = clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);\n" \
    "  return pow(mapped, vec3(1.0 / 2.2));\n" \
    "}\n"

/* AAA 黄金时刻物理光照常量 (高对比电影感天光 + 暖金太阳 + 冷蓝天穹) */
static const V3 C_ZENITH  = { 0.016f, 0.042f, 0.125f };
static const V3 C_HORIZON = { 0.220f, 0.245f, 0.340f };
static const V3 C_SUN     = { 5.200f, 3.850f, 2.550f };
static const V3 C_SKYAMB  = { 0.220f, 0.330f, 0.540f };
static const V3 C_GNDAMB  = { 0.085f, 0.088f, 0.110f };

static float smooth01(float x) { x = clampf(x, 0.0f, 1.0f); return x * x * (3.0f - 2.0f * x); }

void render_heatcolor(float t, float *r, float *g, float *b) {
    static const float st[5][3] = {
        { 0.09f, 0.24f, 0.86f }, { 0.05f, 0.74f, 0.92f }, { 0.16f, 0.80f, 0.32f },
        { 0.98f, 0.85f, 0.16f }, { 0.93f, 0.16f, 0.12f }
    };
    float x = clampf(t, 0.0f, 1.0f) * 4.0f;
    int i = (int)x; if (i > 3) i = 3;
    float f = smooth01(x - (float)i);
    if (r) *r = st[i][0] + (st[i + 1][0] - st[i][0]) * f;
    if (g) *g = st[i][1] + (st[i + 1][1] - st[i][1]) * f;
    if (b) *b = st[i][2] + (st[i + 1][2] - st[i][2]) * f;
}

/* 射线: 弱=暗紫红, 中=橙, 强=亮黄 (顶端刻意不去白, 保留色彩层次) */
static void ray_color(float t, float *r, float *g, float *b) {
    static const float st[5][3] = {
        { 0.16f, 0.02f, 0.14f }, { 0.55f, 0.08f, 0.20f }, { 0.95f, 0.30f, 0.08f },
        { 1.00f, 0.62f, 0.12f }, { 1.00f, 0.88f, 0.35f }
    };
    float x = clampf(t, 0.0f, 1.0f) * 4.0f;
    int i = (int)x; if (i > 3) i = 3;
    float f = smooth01(x - (float)i);
    *r = st[i][0] + (st[i + 1][0] - st[i][0]) * f;
    *g = st[i][1] + (st[i + 1][1] - st[i][1]) * f;
    *b = st[i][2] + (st[i + 1][2] - st[i][2]) * f;
}

/* ===================== 着色器 ===================== */

static const char *VS_SKY =
    "#version 330 core\n"
    "layout(location=0) in vec2 aPos;\n"
    "out vec2 vNdc;\n"
    "void main(){ vNdc = aPos; gl_Position = vec4(aPos, 0.0, 1.0); }\n";

static const char *FS_SKY =
    "#version 330 core\n"
    "in vec2 vNdc;\n"
    "uniform vec3 uFwd;\n"
    "uniform vec3 uRight;\n"
    "uniform vec3 uUp;\n"
    "uniform vec2 uTan;\n"
    "uniform vec3 uZenith;\n"
    "uniform vec3 uHorizon;\n"
    "uniform vec3 uSunDir;\n"
    "uniform vec3 uSunCol;\n"
    "uniform float uExposure;\n"
    "out vec4 o;\n"
    TMGLSL
    "float hash12(vec2 p){ return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }\n"
    "float vnoise(vec2 p){\n"
    "  vec2 i = floor(p), f = fract(p);\n"
    "  f = f * f * (3.0 - 2.0 * f);\n"
    "  float a = hash12(i), b = hash12(i + vec2(1.0, 0.0));\n"
    "  float c = hash12(i + vec2(0.0, 1.0)), d = hash12(i + vec2(1.0, 1.0));\n"
    "  return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);\n"
    "}\n"
    "void main(){\n"
    "  vec3 d = normalize(uFwd + uRight * (vNdc.x * uTan.x) + uUp * (vNdc.y * uTan.y));\n"
    "  float h = clamp(d.z, -1.0, 1.0);\n"
    /* 地平线以上: 地平线色 -> 天顶色 */
    "  vec3 col = mix(uHorizon, uZenith, pow(clamp(h, 0.0, 1.0), 0.22));\n"
    /* 地平线以下: 亮暖地平线带 -> 暗冷地面霾, 背景有层次 */
    "  float lum = dot(uHorizon, vec3(0.299, 0.587, 0.114));\n"
    "  vec3 haze = vec3(lum) * vec3(0.52, 0.60, 0.78) * 0.16;\n"
    "  col = mix(col, haze, smoothstep(0.02, 0.30, -h));\n"
    /* AAA 大气瑞利/米氏散射 + 多层立体阳光卷积云 */
    "  float sd = max(dot(d, uSunDir), 0.0);\n"
    "  vec3 mieWarm = vec3(1.0, 0.62, 0.28) * pow(sd, 4.0) * exp(-abs(h) * 4.5) * 0.38;\n"
    "  col += mieWarm;\n"
    "  if (h > 0.03) {\n"
    "    vec2 cp = d.xy / (d.z + 0.16) * 1.35;\n"
    "    float n = vnoise(cp * 1.4) * 0.52 + vnoise(cp * 3.0) * 0.27 + vnoise(cp * 6.3) * 0.14 + vnoise(cp * 13.1) * 0.07;\n"
    "    float cld = smoothstep(0.50, 0.84, n) * smoothstep(0.03, 0.26, h);\n"
    "    vec3 cldLit = mix(vec3(0.55, 0.66, 0.85), vec3(1.35, 0.98, 0.68), pow(sd, 2.5) * 0.85 + 0.15);\n"
    "    col = mix(col, cldLit, cld * 0.32);\n"
    "  }\n"
    "  col += uSunCol * (pow(sd, 1800.0) * 9.0 + pow(sd, 48.0) * 0.36 + pow(sd, 6.0) * 0.09);\n"
    "  col += uHorizon * 0.12 * exp(-abs(h) * 7.5);\n"
    "  vec3 c = tonemap(col, uExposure);\n"
    "  c += (hash12(gl_FragCoord.xy) - 0.5) * (1.0 / 255.0);\n"
    "  o = vec4(c, 1.0);\n"
    "}\n";

static const char *VS_MESH =
    "#version 330 core\n"
    "layout(location=0) in vec3 aPos;\n"
    "layout(location=1) in vec3 aNrm;\n"
    "layout(location=2) in vec3 aCol;\n"
    "layout(location=3) in vec2 aRM;\n"
    "layout(location=4) in float aTop;\n"
    "uniform mat4 uVP;\n"
    "uniform mat4 uLightVP;\n"
    "out vec3 vW;\n"
    "out vec3 vN;\n"
    "out vec3 vCol;\n"
    "out vec2 vRM;\n"
    "out float vTop;\n"
    "out vec4 vLight;\n"
    "void main(){\n"
    "  vec4 wp = vec4(aPos, 1.0);\n"
    "  vW = aPos; vN = aNrm; vCol = aCol; vRM = aRM; vTop = aTop;\n"
    "  vLight = uLightVP * wp;\n"
    "  gl_Position = uVP * wp;\n"
    "}\n";

static const char *FS_MESH =
    "#version 330 core\n"
    "in vec3 vW;\n"
    "in vec3 vN;\n"
    "in vec3 vCol;\n"
    "in vec2 vRM;\n"
    "in float vTop;\n"
    "in vec4 vLight;\n"
    "uniform vec3 uEye;\n"
    "uniform vec3 uSunDir;\n"
    "uniform vec3 uSunCol;\n"
    "uniform vec3 uSkyCol;\n"
    "uniform vec3 uGndCol;\n"
    "uniform vec3 uFogCol;\n"
    "uniform sampler2DShadow uShadow;\n"
    "uniform float uShadowOn;\n"
    "uniform float uTexel;\n"
    "uniform float uDepthRange;\n"
    "uniform float uShadowStr;\n"
    "uniform float uFogDens;\n"
    "uniform float uExposure;\n"
    "uniform float uGrid;\n"
    "uniform float uGridStep;\n"
    "uniform float uWorld;\n"
    "uniform float uAO;\n"
    "out vec4 o;\n"
    TMGLSL
    "float gridline(vec2 p, float st){\n"
    "  vec2 c = p / st;\n"
    "  vec2 w = max(fwidth(c), vec2(1e-6));\n"
    "  vec2 g = abs(fract(c - 0.5) - 0.5) / w;\n"
    "  return 1.0 - min(min(g.x, g.y), 1.0);\n"
    "}\n"
    "float hash12(vec2 p){ return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }\n"
    "void main(){\n"
    "  vec3 N = normalize(vN);\n"
    "  vec3 V = normalize(uEye - vW);\n"
    "  vec3 L = uSunDir;\n"
    "  vec3 H = normalize(V + L);\n"
    "  float NdL = max(dot(N, L), 0.0);\n"
    "  float NdV = max(dot(N, V), 1e-4);\n"
    "  float NdH = max(dot(N, H), 0.0);\n"
    "  float VdH = max(dot(V, H), 0.0);\n"
    "  float rough = clamp(vRM.x, 0.05, 1.0);\n"
    "  float metal = clamp(vRM.y, 0.0, 1.0);\n"
    "  vec3 alb = max(vCol, vec3(0.0));\n"
    "  float dist = length(uEye - vW);\n"
    "  vec3 emiss = vec3(0.0);\n"
    /* --- 程序化立面: 竖直面上的窗格 / 幕墙 / parapet --- */
    "  float vert = 1.0 - smoothstep(0.30, 0.60, abs(N.z));\n"
    "  float wallMat = (1.0 - step(0.15, metal)) * step(0.45, rough);\n"
    "  float curtain = step(0.35, metal);\n"
    "  if (vert > 0.01 && vTop > 4.0) {\n"
    "    float u = abs(N.x) > abs(N.y) ? vW.y : vW.x;\n"
    "    float fh = 3.2;\n"
    "    vec2 cell = vec2(u / 2.6, vW.z / fh);\n"
    "    vec2 fw = fwidth(cell);\n"
    "    vec2 f = fract(cell);\n"
    "    vec2 aa = fw * 1.25 + 1e-4;\n"
    "    float lodFade = 1.0 - smoothstep(0.18, 0.45, max(fw.x, fw.y));\n"
    "    float dz = vTop - vW.z;\n"
    "    float para = (1.0 - smoothstep(0.10, 0.65, dz)) * vert;\n"
    "    if (wallMat > 0.5) {\n"
    /* 混凝土/砖/木: 规整窗格, 窗区暗玻璃低粗糙度 */
    "      vec2 wlo = smoothstep(vec2(0.18, 0.30) - aa, vec2(0.18, 0.30) + aa, f);\n"
    "      vec2 whi = 1.0 - smoothstep(vec2(0.82, 0.84) - aa, vec2(0.82, 0.84) + aa, f);\n"
    "      float win = wlo.x * wlo.y * whi.x * whi.y * lodFade * vert;\n"
    "      float slab = (1.0 - smoothstep(0.02, 0.10 + aa.y, f.y)) * lodFade * vert;\n"
    "      alb *= 1.0 - 0.16 * slab;\n"
    "      vec3 glassAlb = vec3(0.035, 0.055, 0.075) + alb * 0.06;\n"
    "      alb = mix(alb, glassAlb, win);\n"
    "      rough = mix(rough, 0.07, win);\n"
    "      metal = mix(metal, 0.0, win);\n"
    /* AAA 建筑微纹理 + 窗框凹陷AO + 视差室内光感 (暖居室/冷白写字楼色温层次) */
    "      float brickNoise = hash12(floor(vec2(u * 3.5, vW.z * 5.0)));\n"
    "      alb *= 0.94 + 0.12 * brickNoise;\n"
    "      vec2 id = floor(cell);\n"
    "      float h1 = hash12(id + N.xy * 37.0);\n"
    "      float lit = step(0.68, h1) * win;\n"
    "      float h2 = hash12(id * 1.7 + 11.3);\n"
    "      float roomGrad = smoothstep(0.18, 0.85, f.y);\n"
    "      vec3 warmRoom = vec3(1.15, 0.76, 0.34);\n"
    "      vec3 coolRoom = vec3(0.58, 0.82, 1.08);\n"
    "      vec3 roomCol = mix(warmRoom, coolRoom, step(0.65, h2));\n"
    "      emiss += roomCol * lit * (0.35 + 0.85 * roomGrad) * (0.55 + 0.75 * h2);\n"
    "      alb *= 1.0 + 0.28 * para;\n"
    "    } else if (curtain > 0.5) {\n"
    /* 玻璃/金属幕墙: 整面高反射 + 层间挡板带 + 竖梃 */
    "      vec2 mc = vec2(u / 1.6, vW.z / fh);\n"
    "      vec2 mw = max(fwidth(mc), vec2(1e-5));\n"
    "      vec2 mg = abs(fract(mc - 0.5) - 0.5) / mw;\n"
    "      float clod = 1.0 - smoothstep(0.18, 0.45, max(mw.x, mw.y));\n"
    "      float mull = (1.0 - min(min(mg.x, mg.y), 1.0)) * clod * vert;\n"
    "      float spand = (1.0 - smoothstep(0.04, 0.16 + aa.y, f.y)) * clod * vert;\n"
    "      alb *= 1.0 - 0.38 * spand;\n"
    "      alb *= 1.0 - 0.30 * mull;\n"
    "      rough = clamp(rough + 0.15 * mull, 0.05, 1.0);\n"
    "      alb *= 1.0 + 0.25 * para;\n"
    "    }\n"
    "  }\n"
    /* 屋顶: 细微砾石噪声, 避免素色平板 */
    "  if (N.z > 0.75 && vTop > 4.0) {\n"
    "    float gn = hash12(floor(vW.xy * 1.7));\n"
    "    alb *= 0.88 + 0.16 * gn;\n"
    "  }\n"
    "  vec3 F0 = mix(vec3(0.04), alb, metal);\n"
    /* --- AAA 16-tap 旋转 Vogel-Disk 柔化 PCF 阴影 (消除锯齿, 细腻建筑半影) --- */
    "  float sh = 1.0;\n"
    "  if (uShadowOn > 0.5) {\n"
    "    vec3 pc = vLight.xyz / max(vLight.w, 1e-6);\n"
    "    pc = pc * 0.5 + 0.5;\n"
    "    if (pc.x > 0.002 && pc.x < 0.998 && pc.y > 0.002 && pc.y < 0.998 && pc.z < 1.0) {\n"
    "      float bias = (0.04 + 0.26 * (1.0 - NdL)) / max(uDepthRange, 1.0);\n"
    "      float rot = hash12(gl_FragCoord.xy) * 6.2831853;\n"
    "      float acc = 0.0;\n"
    "      for (int k = 0; k < 16; k++) {\n"
    "        float rad = sqrt((float(k) + 0.5) / 16.0) * 2.15 * uTexel;\n"
    "        float ang = float(k) * 2.3999632 + rot;\n"
    "        vec2 off = vec2(cos(ang), sin(ang)) * rad;\n"
    "        acc += texture(uShadow, vec3(pc.xy + off, pc.z - bias));\n"
    "      }\n"
    "      sh = acc / 16.0;\n"
    "    }\n"
    "  }\n"
    "  sh = mix(1.0, sh, uShadowStr);\n"
    /* --- GGX 直接光 --- */
    "  float a = rough * rough;\n"
    "  float a2 = a * a;\n"
    "  float dn = NdH * NdH * (a2 - 1.0) + 1.0;\n"
    "  float D = a2 / (3.14159265 * dn * dn + 1e-7);\n"
    "  float k = a * 0.5;\n"
    "  float G = (NdV / (NdV * (1.0 - k) + k)) * (NdL / (NdL * (1.0 - k) + k));\n"
    "  vec3 F = F0 + (vec3(1.0) - F0) * pow(1.0 - VdH, 5.0);\n"
    "  vec3 spec = (D * G * F) / (4.0 * NdV * max(NdL, 1e-4) + 1e-5);\n"
    "  vec3 kd = (vec3(1.0) - F) * (1.0 - metal);\n"
    "  vec3 col = (kd * alb / 3.14159265 + spec) * uSunCol * NdL * sh;\n"
    /* --- 半球环境 + 环境反射 --- */
    "  float ao = mix(0.58, 1.0, clamp(vW.z / max(uAO, 0.5), 0.0, 1.0));\n"
    "  ao = mix(ao, 1.0, clamp(N.z, 0.0, 1.0));\n"
    "  vec3 irr = mix(uGndCol, uSkyCol, 0.5 + 0.5 * N.z);\n"
    "  col += irr * alb * (1.0 - metal) * ao;\n"
    "  vec3 R = reflect(-V, N);\n"
    "  vec3 env = mix(uGndCol, uSkyCol, 0.5 + 0.5 * R.z) * 1.35;\n"
    "  vec3 Fe = F0 + (max(vec3(1.0 - rough), F0) - F0) * pow(1.0 - NdV, 5.0);\n"
    "  col += env * Fe * (1.0 - rough * 0.65) * ao;\n"
    /* --- AAA 叶片次表面透射光 + 湿润沥青微粗糙度反光 + 路灯/车灯 HDR 辉光 --- */
    "  float isFoliage = step(alb.r * 1.25, alb.g) * step(alb.b * 1.15, alb.g) * step(0.18, alb.g);\n"
    "  if (isFoliage > 0.5) {\n"
    "    float sss = pow(clamp(dot(V, -L), 0.0, 1.0), 3.0) * 0.55 + 0.12;\n"
    "    col += vec3(0.28, 0.58, 0.14) * uSunCol * sss * (0.35 + 0.65 * sh);\n"
    "  }\n"
    "  if (vW.z < 0.05 && N.z > 0.85) {\n"
    "    float aspN = hash12(floor(vW.xy * 4.5));\n"
    "    float puddle = smoothstep(0.62, 0.88, hash12(floor(vW.xy * 0.18)));\n"
    "    col *= 0.92 + 0.14 * aspN;\n"
    "    col += env * puddle * pow(1.0 - NdV, 3.0) * 0.45;\n"
    "  }\n"
    "  col += uSkyCol * pow(1.0 - NdV, 4.0) * 0.32 * (0.25 + 0.75 * metal);\n"
    "  if (alb.r > 0.92 && alb.g > 0.80 && alb.b < 0.65 && rough < 0.20) emiss += vec3(3.6, 2.65, 1.15);\n"
    "  col += emiss;\n"
    /* --- 地面程序化网格 --- */
    "  float gnd = step(vW.z, 0.06) * step(0.75, N.z);\n"
    "  if (uGrid > 0.5 && gnd > 0.5) {\n"
    "    float mi = gridline(vW.xy, uGridStep);\n"
    "    float ma = gridline(vW.xy, uGridStep * 5.0);\n"
    "    vec2 q = abs(vW.xy - vec2(uWorld * 0.5)) - vec2(uWorld * 0.5);\n"
    "    float mask = 1.0 - smoothstep(0.0, 8.0, max(q.x, q.y));\n"
    "    float df = 1.0 - smoothstep(uWorld * 0.7, uWorld * 2.0, dist);\n"
    "    float g = (mi * 0.10 + ma * 0.22) * mask * df;\n"
    "    col = mix(col, vec3(0.55, 0.72, 0.86), g);\n"
    "  }\n"
    /* --- 雾目标与天空同方向渐变一致: 地面远处无缝融入背景 --- */
    "  float lum = dot(uFogCol, vec3(0.299, 0.587, 0.114));\n"
    "  vec3 haze = vec3(lum) * vec3(0.52, 0.60, 0.78) * 0.16;\n"
    "  float vh = normalize(vW - uEye).z;\n"
    "  vec3 fogc = mix(uFogCol, haze, smoothstep(0.02, 0.30, -vh));\n"
    /* --- 地面边缘淡入, 消除硬边界 --- */
    "  if (gnd > 0.5) {\n"
    "    float edge = max(abs(vW.x - uWorld * 0.5), abs(vW.y - uWorld * 0.5)) - uWorld * 0.5;\n"
    "    float ef = smoothstep(-uWorld * 0.06, uWorld * 0.60, edge);\n"
    "    col = mix(col, fogc, ef);\n"
    "  }\n"
    /* --- 距离雾 + 曝光 + gamma --- */
    "  float fg = 1.0 - exp(-pow(dist * uFogDens, 2.0));\n"
    "  col = mix(col, fogc, clamp(fg, 0.0, 1.0));\n"
    "  o = vec4(tonemap(col, uExposure), 1.0);\n"
    "}\n";

static const char *VS_DEPTH =
    "#version 330 core\n"
    "layout(location=0) in vec3 aPos;\n"
    "uniform mat4 uLightVP;\n"
    "void main(){ gl_Position = uLightVP * vec4(aPos, 1.0); }\n";

static const char *FS_DEPTH =
    "#version 330 core\n"
    "void main(){ }\n";

static const char *VS_HEAT =
    "#version 330 core\n"
    "layout(location=0) in vec3 aPos;\n"
    "layout(location=1) in vec2 aUV;\n"
    "uniform mat4 uMVP;\n"
    "out vec2 vUV;\n"
    "void main(){ vUV = aUV; gl_Position = uMVP * vec4(aPos, 1.0); }\n";

static const char *FS_HEAT =
    "#version 330 core\n"
    "in vec2 vUV;\n"
    "uniform sampler2D uTex;\n"
    "uniform float uOpacity;\n"
    "out vec4 o;\n"
    "void main(){\n"
    "  vec4 t = texture(uTex, vUV);\n"
    "  vec2 e = smoothstep(vec2(0.0), vec2(0.012), vUV)\n"
    "         * smoothstep(vec2(0.0), vec2(0.012), vec2(1.0) - vUV);\n"
    "  float lum = dot(t.rgb, vec3(0.299, 0.587, 0.114));\n"
    "  float contour = 1.0 - smoothstep(0.0, 0.06, abs(fract(lum * 10.0) - 0.5));\n"
    "  vec3 c_out = mix(t.rgb, vec3(1.0), contour * 0.16);\n"
    "  o = vec4(c_out, t.a * uOpacity * 0.78 * e.x * e.y);\n"
    "}\n";

/* ===================== 状态 ===================== */

static int    g_ready = 0;
static GLuint p_sky, p_mesh, p_depth, p_heat;

static struct { GLint fwd, right, up, tan, zen, hor, sundir, suncol, expo; } us;
static struct {
    GLint vp, lightvp, eye, sundir, suncol, skycol, gndcol, fogcol, shadow;
    GLint shon, texel, drange, shstr, fogdens, expo, grid, gridstep, world, ao;
} um;
static struct { GLint lightvp; } ud;
static struct { GLint mvp, tex, opacity; } uh;

static GMesh m_sky, m_ground, m_heat, m_scene;
static float g_world = 200.0f, g_maxh = 20.0f, g_qsize = -1.0f;

static GLuint g_shtex = 0, g_shfbo = 0;
static int    g_shsz = SHADOW_SZ, g_shok = 0;

static GLuint g_heattex = 0;
static int    g_heatres = 0;
static unsigned g_heathash = 0;
static unsigned char *g_heatpix = NULL;
static int    g_heatpixcap = 0;

/* 覆盖热图的外部数据源 (SINR 等): 非空时替代 Rx3 路径损耗着色 */
static const float *g_heat_src = NULL;
static int   g_heat_srcres = 0;
static float g_heat_srclo = 0.0f, g_heat_srchi = 0.0f;
static int   g_heat_srcinv = 0;
static int   g_heat_srcdirty = 0;

static V3C *g_edge = NULL; static int g_nedge = 0, g_edgecap = 0;
static V3C *g_buf  = NULL; static int g_bufcap = 0;

static V3C *buf_need(int n) {
    if (n <= 0) return NULL;
    if (n > g_bufcap) {
        int c = n > g_bufcap * 2 ? n : g_bufcap * 2;
        if (c < 8192) c = 8192;
        V3C *p = (V3C *)realloc(g_buf, (size_t)c * sizeof(V3C));
        if (!p) return NULL;
        g_buf = p; g_bufcap = c;
    }
    return g_buf;
}

static void u3(GLint loc, V3 v) { glUniform3f(loc, v.x, v.y, v.z); }

/* ===================== 相机 ===================== */

V3 render_campos(const Camera *cam) {
    float p = clampf(cam->pitch, 0.05f, 1.5f);
    float d = cam->dist > 0.5f ? cam->dist : 0.5f;
    float cp = cosf(p);
    V3 off = v3(cp * sinf(cam->yaw), cp * cosf(cam->yaw), sinf(p));
    return ad(cam->target, ml(off, d));
}

static void cam_basis(const Camera *cam, V3 *eye, V3 *fwd, V3 *right, V3 *up) {
    V3 e = render_campos(cam);
    V3 f = nm(sb(cam->target, e));
    V3 r = nm(cr(f, v3(0, 0, 1)));
    V3 u = cr(r, f);
    *eye = e; *fwd = f; *right = r; *up = u;
}

M4 render_viewproj(int w, int h, const Camera *cam) {
    V3 eye = render_campos(cam);
    float asp = (h > 0) ? (float)w / (float)h : 1.0f;
    float zn = clampf(cam->dist * 0.01f, 0.05f, 4.0f);
    float zf = clampf(cam->dist * 4.0f + g_world * 4.0f + 500.0f, 1000.0f, 60000.0f);
    M4 view = m4look(eye, cam->target, v3(0, 0, 1));
    M4 proj = m4persp(cam->fov > 0.05f ? cam->fov : 0.9f, asp, zn, zf);
    return m4mul(proj, view);
}

void render_screen_ray(const Camera *cam, int w, int h, int mx, int my, V3 *o, V3 *d) {
    V3 eye, fwd, right, up;
    cam_basis(cam, &eye, &fwd, &right, &up);
    float asp = (h > 0) ? (float)w / (float)h : 1.0f;
    float th = tanf((cam->fov > 0.05f ? cam->fov : 0.9f) * 0.5f);
    float nx = (w > 0) ? (2.0f * (float)mx / (float)w - 1.0f) : 0.0f;
    float ny = (h > 0) ? (1.0f - 2.0f * (float)my / (float)h) : 0.0f;
    V3 dir = ad(fwd, ad(ml(right, nx * th * asp), ml(up, ny * th)));
    if (o) *o = eye;
    if (d) *d = nm(dir);
}

/* ===================== 静态网格 ===================== */

static void world_meshes(float size) {
    if (size < 1.0f) size = 1.0f;
    if (g_qsize > 0.0f && fabsf(g_qsize - size) < 1e-3f) return;
    g_qsize = size;

    /* 地面兜底四边形 (略低于 z=0, 场景自带地面会覆盖它) */
    gfx_mesh_free(&m_ground);
    float m = size * 8.0f;
    float z = -0.06f;
    Vert3 gv[4];
    memset(gv, 0, sizeof gv);
    const float px[4] = { -m, size + m, size + m, -m };
    const float py[4] = { -m, -m, size + m, size + m };
    for (int i = 0; i < 4; i++) {
        gv[i].px = px[i]; gv[i].py = py[i]; gv[i].pz = z;
        gv[i].nz = 1.0f;
        gv[i].r = 0.145f; gv[i].g = 0.150f; gv[i].b = 0.165f;
        gv[i].rough = 0.95f; gv[i].metal = 0.0f;
    }
    const unsigned gi[6] = { 0, 1, 2, 0, 2, 3 };
    const int ga[5] = { 3, 3, 3, 2, 0 };
    m_ground = gfx_mesh(gv, 4, (int)sizeof(Vert3), gi, 6, ga);

    /* 热图四边形 */
    gfx_mesh_free(&m_heat);
    float hv[4][5];
    const float hx[4] = { 0, size, size, 0 };
    const float hy[4] = { 0, 0, size, size };
    const float hu[4] = { 0, 1, 1, 0 };
    const float hvv[4] = { 0, 0, 1, 1 };
    for (int i = 0; i < 4; i++) {
        hv[i][0] = hx[i]; hv[i][1] = hy[i]; hv[i][2] = 0.05f;
        hv[i][3] = hu[i]; hv[i][4] = hvv[i];
    }
    const int ha[3] = { 3, 2, 0 };
    m_heat = gfx_mesh(hv, 4, 5 * (int)sizeof(float), gi, 6, ha);
}

static void build_edges(const Scene *sc) {
    g_nedge = 0;
    if (!sc || sc->nbld <= 0 || !sc->bld) return;
    int need = sc->nbld * 24;
    if (need > g_edgecap) {
        V3C *p = (V3C *)realloc(g_edge, (size_t)need * sizeof(V3C));
        if (!p) return;
        g_edge = p; g_edgecap = need;
    }
    float e = fmaxf(0.02f, sc->size * 0.0001f);
    int k = 0;
    for (int i = 0; i < sc->nbld; i++) {
        const Bld3 *b = &sc->bld[i];
        int mi = b->mat;
        if (mi < 0) mi = 0;
        if (mi >= MAT3_COUNT) mi = MAT3_COUNT - 1;
        float cr_ = MAT3[mi].r, cg = MAT3[mi].g, cb = MAT3[mi].b;
        /* 线性基色 -> 显示空间, 再提亮 */
        float r = clampf(powf(clampf(cr_ * 1.3f, 0.0f, 1.0f), 1.0f / 2.2f) + 0.10f, 0.0f, 1.0f);
        float g = clampf(powf(clampf(cg * 1.3f, 0.0f, 1.0f), 1.0f / 2.2f) + 0.10f, 0.0f, 1.0f);
        float bl = clampf(powf(clampf(cb * 1.3f, 0.0f, 1.0f), 1.0f / 2.2f) + 0.10f, 0.0f, 1.0f);
        float x0 = b->x0 - e, x1 = b->x1 + e, y0 = b->y0 - e, y1 = b->y1 + e;
        float z0 = 0.02f, z1 = b->h + e;
        const float cx[4] = { x0, x1, x1, x0 };
        const float cy[4] = { y0, y0, y1, y1 };
        for (int j = 0; j < 4; j++) {
            int j2 = (j + 1) & 3;
            g_edge[k++] = (V3C){ cx[j], cy[j], z0, r, g, bl, 0.42f };
            g_edge[k++] = (V3C){ cx[j2], cy[j2], z0, r, g, bl, 0.42f };
            g_edge[k++] = (V3C){ cx[j], cy[j], z1, r, g, bl, 0.62f };
            g_edge[k++] = (V3C){ cx[j2], cy[j2], z1, r, g, bl, 0.62f };
            g_edge[k++] = (V3C){ cx[j], cy[j], z0, r, g, bl, 0.30f };
            g_edge[k++] = (V3C){ cx[j], cy[j], z1, r, g, bl, 0.62f };
        }
    }
    g_nedge = k;
}

void render_upload(const Scene *sc) {
    gfx_mesh_free(&m_scene);
    g_nedge = 0;
    if (!sc) return;
    g_world = sc->size > 1.0f ? sc->size : 100.0f;
    g_maxh = sc->max_h > 0.0f ? sc->max_h : 1.0f;
    world_meshes(g_world);
    if (sc->vtx && sc->nvtx > 0) {
        const unsigned *idx = (sc->idx && sc->nidx > 0) ? sc->idx : NULL;
        /* 扩展顶点: 附加所属建筑顶高, 供立面 shader 画 parapet/窗格。
           地面兜底网格无此属性, 通用属性默认 0 -> 不画立面。 */
        typedef struct { Vert3 v; float top; } Vert3T;
        Vert3T *tmp = (Vert3T *)malloc((size_t)sc->nvtx * sizeof(Vert3T));
        if (tmp) {
            for (int i = 0; i < sc->nvtx; i++) {
                const Vert3 *v = &sc->vtx[i];
                tmp[i].v = *v;
                float top = 0.0f;
                if (sc->bld && v->pz > 0.05f) {
                    for (int j = 0; j < sc->nbld; j++) {
                        const Bld3 *b = &sc->bld[j];
                        if (v->px >= b->x0 - 0.02f && v->px <= b->x1 + 0.02f &&
                            v->py >= b->y0 - 0.02f && v->py <= b->y1 + 0.02f &&
                            b->h >= v->pz - 0.05f && b->h > top)
                            top = b->h;
                    }
                }
                tmp[i].top = top;
            }
            const int attrs[6] = { 3, 3, 3, 2, 1, 0 };
            m_scene = gfx_mesh(tmp, sc->nvtx, (int)sizeof(Vert3T), idx, sc->nidx, attrs);
            free(tmp);
        } else {
            const int attrs[5] = { 3, 3, 3, 2, 0 };
            m_scene = gfx_mesh(sc->vtx, sc->nvtx, (int)sizeof(Vert3), idx, sc->nidx, attrs);
        }
    }
    build_edges(sc);
}

/* ===================== 初始化 / 释放 ===================== */

static void shadow_init(void) {
    GLint maxsz = 2048;
    glGetIntegerv(GL_MAX_TEXTURE_SIZE, &maxsz);
    g_shsz = SHADOW_SZ;
    if (maxsz > 0 && maxsz < g_shsz) g_shsz = maxsz;

    glGenTextures(1, &g_shtex);
    glBindTexture(GL_TEXTURE_2D, g_shtex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, g_shsz, g_shsz, 0,
                 GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, NULL);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);

    glGenFramebuffers(1, &g_shfbo);
    glBindFramebuffer(GL_FRAMEBUFFER, g_shfbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, g_shtex, 0);
    GLenum st = glCheckFramebufferStatus(GL_FRAMEBUFFER);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (st != GL_FRAMEBUFFER_COMPLETE) {
        fprintf(stderr, "[render] shadow FBO incomplete (0x%x), shadows disabled\n", (unsigned)st);
        g_shok = 0;
    } else {
        g_shok = 1;
    }
    glBindTexture(GL_TEXTURE_2D, 0);
}

int render_init(void) {
    if (g_ready) return 0;

    p_sky   = gfx_program(VS_SKY, FS_SKY);
    p_mesh  = gfx_program(VS_MESH, FS_MESH);
    p_depth = gfx_program(VS_DEPTH, FS_DEPTH);
    p_heat  = gfx_program(VS_HEAT, FS_HEAT);
    if (!p_mesh) { fprintf(stderr, "[render] mesh program failed\n"); return -1; }

    us.fwd = gfx_u(p_sky, "uFwd");     us.right = gfx_u(p_sky, "uRight");
    us.up = gfx_u(p_sky, "uUp");       us.tan = gfx_u(p_sky, "uTan");
    us.zen = gfx_u(p_sky, "uZenith");  us.hor = gfx_u(p_sky, "uHorizon");
    us.sundir = gfx_u(p_sky, "uSunDir"); us.suncol = gfx_u(p_sky, "uSunCol");
    us.expo = gfx_u(p_sky, "uExposure");

    um.vp = gfx_u(p_mesh, "uVP");            um.lightvp = gfx_u(p_mesh, "uLightVP");
    um.eye = gfx_u(p_mesh, "uEye");          um.sundir = gfx_u(p_mesh, "uSunDir");
    um.suncol = gfx_u(p_mesh, "uSunCol");    um.skycol = gfx_u(p_mesh, "uSkyCol");
    um.gndcol = gfx_u(p_mesh, "uGndCol");    um.fogcol = gfx_u(p_mesh, "uFogCol");
    um.shadow = gfx_u(p_mesh, "uShadow");    um.shon = gfx_u(p_mesh, "uShadowOn");
    um.texel = gfx_u(p_mesh, "uTexel");      um.drange = gfx_u(p_mesh, "uDepthRange");
    um.shstr = gfx_u(p_mesh, "uShadowStr");  um.fogdens = gfx_u(p_mesh, "uFogDens");
    um.expo = gfx_u(p_mesh, "uExposure");    um.grid = gfx_u(p_mesh, "uGrid");
    um.gridstep = gfx_u(p_mesh, "uGridStep"); um.world = gfx_u(p_mesh, "uWorld");
    um.ao = gfx_u(p_mesh, "uAO");

    ud.lightvp = gfx_u(p_depth, "uLightVP");
    uh.mvp = gfx_u(p_heat, "uMVP"); uh.tex = gfx_u(p_heat, "uTex");
    uh.opacity = gfx_u(p_heat, "uOpacity");

    /* 全屏四边形 */
    const float sv[8] = { -1, -1, 1, -1, 1, 1, -1, 1 };
    const unsigned si[6] = { 0, 1, 2, 0, 2, 3 };
    const int sa[2] = { 2, 0 };
    m_sky = gfx_mesh(sv, 4, 2 * (int)sizeof(float), si, 6, sa);

    world_meshes(g_world);
    shadow_init();

    g_ready = 1;
    return 0;
}

void render_free(void) {
    if (p_sky) glDeleteProgram(p_sky);
    if (p_mesh) glDeleteProgram(p_mesh);
    if (p_depth) glDeleteProgram(p_depth);
    if (p_heat) glDeleteProgram(p_heat);
    p_sky = p_mesh = p_depth = p_heat = 0;
    gfx_mesh_free(&m_sky); gfx_mesh_free(&m_ground);
    gfx_mesh_free(&m_heat); gfx_mesh_free(&m_scene);
    if (g_shfbo) glDeleteFramebuffers(1, &g_shfbo);
    if (g_shtex) glDeleteTextures(1, &g_shtex);
    if (g_heattex) glDeleteTextures(1, &g_heattex);
    g_shfbo = g_shtex = g_heattex = 0; g_shok = 0;
    free(g_edge); g_edge = NULL; g_nedge = g_edgecap = 0;
    free(g_buf); g_buf = NULL; g_bufcap = 0;
    free(g_heatpix); g_heatpix = NULL; g_heatpixcap = 0;
    g_heatres = 0; g_heathash = 0; g_qsize = -1.0f;
    g_ready = 0;
}

/* ===================== 太阳 / 阴影矩阵 ===================== */

static V3 sun_dir(float az, float el) {
    el = clampf(el, 0.12f, 1.50f);
    float ce = cosf(el);
    return nm(v3(ce * sinf(az), ce * cosf(az), sinf(el)));
}

static M4 light_matrix(V3 sd, float *range) {
    float R = g_world * 1.6f + g_maxh * 2.0f;
    float E = g_world * 0.75f + g_maxh * 1.1f;
    V3 lc = v3(g_world * 0.5f, g_world * 0.5f, g_maxh * 0.35f);
    V3 le = ad(lc, ml(sd, R));
    M4 lv = m4look(le, lc, v3(0, 0, 1));
    float zn = 0.5f, zf = 2.0f * R + 2.0f * E;
    M4 lp = m4ortho(-E, E, -E, E, zn, zf);
    if (range) *range = zf - zn;
    return m4mul(lp, lv);
}

static float grid_step(float size) {
    float s = size / 40.0f;
    if (s < 0.1f) s = 0.1f;
    float mag = powf(10.0f, floorf(log10f(s)));
    float m = s / mag;
    float n = m < 1.5f ? 1.0f : (m < 3.5f ? 2.0f : (m < 7.5f ? 5.0f : 10.0f));
    return mag * n;
}

/* ===================== 热图 ===================== */

static int pl_range(const Rx3 *rx, float *lo, float *hi) {
    float a = 1e30f, b = -1e30f;
    int nv = 0;
    if (rx && rx->pl) {
        for (int i = 0; i < rx->n; i++) {
            float v = rx->pl[i];
            if (isfinite(v)) { if (v < a) a = v; if (v > b) b = v; nv++; }
        }
    }
    if (!nv) { *lo = 60.0f; *hi = 160.0f; return 0; }
    if (b - a < 15.0f) { float c = (a + b) * 0.5f; a = c - 7.5f; b = c + 7.5f; }
    *lo = a - 1.0f; *hi = b + 1.0f;
    return nv;
}

void render_heat_src(const float *vals, int res, float lo, float hi, int invert) {
    g_heat_src    = (vals && res > 0) ? vals : NULL;
    g_heat_srcres = g_heat_src ? res : 0;
    g_heat_srclo  = lo;
    g_heat_srchi  = hi;
    g_heat_srcinv = invert ? 1 : 0;
    g_heat_srcdirty = 1;          /* 数值/范围可能未变, 仍强制重传一次 */
}

int render_heat_active(void) { return g_heat_src ? 1 : 0; }

/* 着色并上传: vals 为 res*res 逐点数值, 与 rt3_rx_grid 的点序一致。 */
static void heat_upload(const Rx3 *rx) {
    const float *vals = NULL;
    int res = 0, invert = 0, force = 0, fixed = 0;
    float lo = 1e30f, hi = -1e30f;

    if (g_heat_src) {
        vals   = g_heat_src;
        res    = g_heat_srcres;
        invert = g_heat_srcinv;
        force  = g_heat_srcdirty;
        if (isfinite(g_heat_srchi) && isfinite(g_heat_srclo) && g_heat_srchi > g_heat_srclo) {
            lo = g_heat_srclo; hi = g_heat_srchi; fixed = 1;
        }
    } else if (rx && rx->pl && rx->n > 0) {
        vals = rx->pl;
        res  = (int)(sqrtf((float)rx->n) + 0.5f);
        if (res * res > rx->n) return;
    }
    if (!vals || res < 1) return;

    unsigned hs = 2166136261u;
    int nv = 0;
    for (int i = 0; i < res * res; i++) {
        float v = vals[i];
        unsigned bits;
        memcpy(&bits, &v, sizeof bits);
        hs = (hs ^ bits) * 16777619u;
        if (isfinite(v)) { if (v < lo) lo = v; if (v > hi) hi = v; nv++; }
    }
    if (g_heattex && res == g_heatres && hs == g_heathash && !force) return;
    if (!nv) { lo = invert ? -10.0f : 60.0f; hi = invert ? 30.0f : 160.0f; }
    if (!fixed) {
        float span = invert ? 20.0f : 15.0f;
        if (hi - lo < span) { float c = (hi + lo) * 0.5f; lo = c - span * 0.5f; hi = c + span * 0.5f; }
        lo -= 1.0f; hi += 1.0f;
    }
    float inv = 1.0f / (hi - lo);

    int need = res * res * 4;
    if (need > g_heatpixcap) {
        unsigned char *p = (unsigned char *)realloc(g_heatpix, (size_t)need);
        if (!p) return;
        g_heatpix = p; g_heatpixcap = need;
    }
    for (int i = 0; i < res * res; i++) {
        float v = vals[i];
        unsigned char *q = g_heatpix + i * 4;
        if (!isfinite(v)) {
            q[0] = 26; q[1] = 28; q[2] = 34; q[3] = 96;
        } else {
            float t = clampf((v - lo) * inv, 0.0f, 1.0f);
            if (invert) t = 1.0f - t;      /* 数值越大越好 → 冷色 */
            float r, g, b;
            render_heatcolor(t, &r, &g, &b);
            q[0] = (unsigned char)(clampf(r, 0, 1) * 255.0f + 0.5f);
            q[1] = (unsigned char)(clampf(g, 0, 1) * 255.0f + 0.5f);
            q[2] = (unsigned char)(clampf(b, 0, 1) * 255.0f + 0.5f);
            q[3] = (unsigned char)((0.46f + 0.30f * (1.0f - t)) * 255.0f);
        }
    }
    if (g_heattex && res == g_heatres) {
        gfx_tex_update(g_heattex, res, res, g_heatpix, GL_RGBA);
        glGenerateMipmap(GL_TEXTURE_2D);
    } else {
        if (g_heattex) glDeleteTextures(1, &g_heattex);
        g_heattex = gfx_tex(res, res, g_heatpix, GL_RGBA, 1);
        g_heatres = res;
    }
    g_heathash = hs;
    g_heat_srcdirty = 0;
}

/* =====================  billboard 工具 ===================== */

static void bb_basis(V3 eye, V3 p, V3 *r, V3 *u) {
    V3 f = nm(sb(p, eye));
    V3 rr = nm(cr(f, v3(0, 0, 1)));
    V3 uu = cr(rr, f);
    *r = rr; *u = uu;
}

static int glow_fan(V3C *v, V3 c, V3 r, V3 u, float rad,
                    float cr_, float cg, float cb, float a0) {
    const int N = 24;
    int k = 0;
    V3 mid = c;
    for (int i = 0; i < N; i++) {
        float a0_ = 2.0f * (float)PI3 * (float)i / (float)N;
        float a1_ = 2.0f * (float)PI3 * (float)(i + 1) / (float)N;
        V3 p0 = ad(c, ad(ml(r, cosf(a0_) * rad), ml(u, sinf(a0_) * rad)));
        V3 p1 = ad(c, ad(ml(r, cosf(a1_) * rad), ml(u, sinf(a1_) * rad)));
        V3 q0 = ad(c, ad(ml(r, cosf(a0_) * rad * 0.45f), ml(u, sinf(a0_) * rad * 0.45f)));
        V3 q1 = ad(c, ad(ml(r, cosf(a1_) * rad * 0.45f), ml(u, sinf(a1_) * rad * 0.45f)));
        float am = a0 * 0.42f;
        v[k++] = (V3C){ mid.x, mid.y, mid.z, cr_, cg, cb, a0 };
        v[k++] = (V3C){ q0.x, q0.y, q0.z, cr_, cg, cb, am };
        v[k++] = (V3C){ q1.x, q1.y, q1.z, cr_, cg, cb, am };
        v[k++] = (V3C){ q0.x, q0.y, q0.z, cr_, cg, cb, am };
        v[k++] = (V3C){ p0.x, p0.y, p0.z, cr_, cg, cb, 0.0f };
        v[k++] = (V3C){ p1.x, p1.y, p1.z, cr_, cg, cb, 0.0f };
        v[k++] = (V3C){ q0.x, q0.y, q0.z, cr_, cg, cb, am };
        v[k++] = (V3C){ p1.x, p1.y, p1.z, cr_, cg, cb, 0.0f };
        v[k++] = (V3C){ q1.x, q1.y, q1.z, cr_, cg, cb, am };
    }
    return k;
}

static V3 sph_pt(float th, float ph) {
    float st = sinf(th);
    return v3(st * cosf(ph), st * sinf(ph), cosf(th));
}

/* ===================== 发射机标记 ===================== */

/* cr/cg/cb 为主色; primary=1 画完整光柱/雷达环, 0 只画球与辉光 (次级基站) */
static void draw_tx(V3 eye, V3 tx, V3 sd, float t, float unit,
                    float cr_, float cg, float cb, int primary) {
    float rad = unit * (primary ? 1.1f : 0.85f);
    V3 toeye = nm(sb(eye, tx));

    /* 发光低模球 */
    const int NS = 16, NR = 10;
    V3C *v = buf_need(NS * NR * 6);
    if (v) {
        int k = 0;
        for (int j = 0; j < NR; j++) {
            float th0 = (float)PI3 * (float)j / (float)NR;
            float th1 = (float)PI3 * (float)(j + 1) / (float)NR;
            for (int i = 0; i < NS; i++) {
                float ph0 = 2.0f * (float)PI3 * (float)i / (float)NS;
                float ph1 = 2.0f * (float)PI3 * (float)(i + 1) / (float)NS;
                V3 n[4] = { sph_pt(th0, ph0), sph_pt(th1, ph0), sph_pt(th1, ph1), sph_pt(th0, ph1) };
                int tri[6] = { 0, 1, 2, 0, 2, 3 };
                for (int q = 0; q < 6; q++) {
                    V3 nn = n[tri[q]];
                    V3 p = ad(tx, ml(nn, rad));
                    float fc = clampf(dt(nn, toeye), 0.0f, 1.0f);
                    float lit = 0.22f + 0.78f * powf(fc, 1.6f);
                    float sun = 0.5f + 0.5f * clampf(dt(nn, sd), 0.0f, 1.0f);
                    float inten = lit * (0.65f + 0.5f * sun);
                    v[k++] = (V3C){ p.x, p.y, p.z,
                                    clampf(cr_ * inten, 0, 1), clampf(cg * inten, 0, 1),
                                    clampf(cb * inten, 0, 1), 0.62f };
                }
            }
        }
        gfx_tris3(v, k);
    }

    /* 外层辉光 billboard */
    V3 r, u;
    bb_basis(eye, tx, &r, &u);
    v = buf_need(24 * 9);
    if (v) {
        int k = glow_fan(v, tx, r, u, rad * 2.6f, cr_, cg, cb, primary ? 0.20f : 0.12f);
        gfx_tris3(v, k);
    }

    if (!primary) return;

    /* 垂直光柱 */
    float ztop = tx.z + fmaxf(10.0f, g_maxh * 1.3f);
    float zbot = 0.03f;
    V3 hr = nm(cr(nm(sb(tx, eye)), v3(0, 0, 1)));
    const int LV = 9;
    v = buf_need((LV - 1) * 6);
    if (v) {
        int k = 0;
        V3 prevL = v3(0, 0, 0), prevR = v3(0, 0, 0);
        float pa = 0;
        for (int i = 0; i < LV; i++) {
            float f = (float)i / (float)(LV - 1);
            float z = zbot + (ztop - zbot) * f;
            float w = unit * (0.85f - 0.62f * f);
            float rel = (z - tx.z) / fmaxf(ztop - tx.z, 1.0f);
            float a;
            if (z <= tx.z) a = 0.10f + 0.26f * (z - zbot) / fmaxf(tx.z - zbot, 0.5f);
            else a = 0.36f * (1.0f - clampf(rel, 0.0f, 1.0f)) * (1.0f - clampf(rel, 0.0f, 1.0f));
            V3 c = v3(tx.x, tx.y, z);
            V3 L = sb(c, ml(hr, w)), Rr = ad(c, ml(hr, w));
            if (i > 0) {
                v[k++] = (V3C){ prevL.x, prevL.y, prevL.z, cr_, cg * 0.95f, cb * 0.85f, pa };
                v[k++] = (V3C){ L.x, L.y, L.z, cr_, cg, cb, a };
                v[k++] = (V3C){ Rr.x, Rr.y, Rr.z, cr_, cg, cb, a };
                v[k++] = (V3C){ prevL.x, prevL.y, prevL.z, cr_, cg * 0.95f, cb * 0.85f, pa };
                v[k++] = (V3C){ Rr.x, Rr.y, Rr.z, cr_, cg, cb, a };
                v[k++] = (V3C){ prevR.x, prevR.y, prevR.z, cr_, cg * 0.95f, cb * 0.85f, pa };
            }
            prevL = L; prevR = Rr; pa = a;
        }
        gfx_tris3(v, k);
    }

    /* 脉动水平圆环 (雷达 ping) */
    const int RS = 64, NRING = 3;
    v = buf_need(RS * 2 * NRING);
    if (v) {
        int k = 0;
        float rmax = fmaxf(g_world * 0.08f, unit * 8.0f);
        float zr = tx.z > 0.4f ? tx.z : 0.07f;
        for (int n = 0; n < NRING; n++) {
            float ph = t * 0.45f + (float)n / (float)NRING;
            ph = ph - floorf(ph);
            float rr = unit * 1.4f + ph * rmax;
            float a = 0.65f * powf(1.0f - ph, 1.6f);
            for (int i = 0; i < RS; i++) {
                float a0 = 2.0f * (float)PI3 * (float)i / (float)RS;
                float a1 = 2.0f * (float)PI3 * (float)(i + 1) / (float)RS;
                v[k++] = (V3C){ tx.x + cosf(a0) * rr, tx.y + sinf(a0) * rr, zr,
                                cr_, cg, cb, a };
                v[k++] = (V3C){ tx.x + cosf(a1) * rr, tx.y + sinf(a1) * rr, zr,
                                cr_, cg, cb, a };
            }
        }
        gfx_lines3(v, k);
    }
}

/* ===================== 接收路径 ===================== */

static void draw_path(V3 eye, const Rx3 *rx, V3 ra, V3 rb, float unit) {
    V3 d = sb(rb, ra);
    float L = ln(d);
    V3 dir = L > 1e-5f ? ml(d, 1.0f / L) : v3(1, 0, 0);
    float dash = clampf(g_world * 0.006f, 0.6f, 3.0f);
    float gap = dash * 0.75f;
    int nd = (int)(L / (dash + gap)) + 1;
    if (nd > 4000) nd = 4000;

    V3C *v = buf_need(nd * 2 + 256);
    if (!v) return;
    int k = 0;
    for (int i = 0; i < nd; i++) {
        float s0 = (float)i * (dash + gap);
        float s1 = s0 + dash;
        if (s0 >= L) break;
        if (s1 > L) s1 = L;
        V3 a = ad(ra, ml(dir, s0)), b = ad(ra, ml(dir, s1));
        v[k++] = (V3C){ a.x, a.y, a.z, 0.78f, 0.85f, 0.95f, 0.40f };
        v[k++] = (V3C){ b.x, b.y, b.z, 0.78f, 0.85f, 0.95f, 0.40f };
    }
    /* 端点竖线 + 地面锚环 */
    v[k++] = (V3C){ ra.x, ra.y, 0.02f, 0.55f, 0.90f, 1.0f, 0.35f };
    v[k++] = (V3C){ ra.x, ra.y, ra.z, 0.55f, 0.90f, 1.0f, 0.75f };
    v[k++] = (V3C){ rb.x, rb.y, 0.02f, 0.55f, 0.90f, 1.0f, 0.35f };
    v[k++] = (V3C){ rb.x, rb.y, rb.z, 0.55f, 0.90f, 1.0f, 0.75f };
    const int ES = 32;
    for (int e = 0; e < 2; e++) {
        V3 c = e ? rb : ra;
        float rr = unit * 1.6f;
        for (int i = 0; i < ES; i++) {
            float a0 = 2.0f * (float)PI3 * (float)i / (float)ES;
            float a1 = 2.0f * (float)PI3 * (float)(i + 1) / (float)ES;
            v[k++] = (V3C){ c.x + cosf(a0) * rr, c.y + sinf(a0) * rr, 0.04f,
                            0.55f, 0.90f, 1.0f, 0.55f };
            v[k++] = (V3C){ c.x + cosf(a1) * rr, c.y + sinf(a1) * rr, 0.04f,
                            0.55f, 0.90f, 1.0f, 0.55f };
        }
    }
    gfx_lines3(v, k);

    if (!rx || !rx->pt || !rx->pl || rx->n <= 0) return;
    float lo, hi;
    pl_range(rx, &lo, &hi);
    float inv = 1.0f / (hi - lo);
    float sz = clampf(g_world * 0.0028f, 0.28f, 1.4f);
    int n = rx->n > 20000 ? 20000 : rx->n;
    v = buf_need(n * 6);
    if (!v) return;
    k = 0;
    for (int i = 0; i < n; i++) {
        float pl = rx->pl[i];
        if (!isfinite(pl)) continue;
        V3 p = rx->pt[i];
        float r, g, b;
        render_heatcolor(clampf((pl - lo) * inv, 0.0f, 1.0f), &r, &g, &b);
        V3 rr, uu;
        bb_basis(eye, p, &rr, &uu);
        V3 c0 = sb(sb(p, ml(rr, sz)), ml(uu, sz));
        V3 c1 = sb(ad(p, ml(rr, sz)), ml(uu, sz));
        V3 c2 = ad(ad(p, ml(rr, sz)), ml(uu, sz));
        V3 c3 = ad(sb(p, ml(rr, sz)), ml(uu, sz));
        v[k++] = (V3C){ c0.x, c0.y, c0.z, r, g, b, 0.92f };
        v[k++] = (V3C){ c1.x, c1.y, c1.z, r, g, b, 0.92f };
        v[k++] = (V3C){ c2.x, c2.y, c2.z, r, g, b, 0.92f };
        v[k++] = (V3C){ c0.x, c0.y, c0.z, r, g, b, 0.92f };
        v[k++] = (V3C){ c2.x, c2.y, c2.z, r, g, b, 0.92f };
        v[k++] = (V3C){ c3.x, c3.y, c3.z, r, g, b, 0.92f };
    }
    if (k) gfx_tris3(v, k);
}

/* ===================== 射线 ===================== */

static const PathList *g_probe_pl = NULL;
static int             g_only_tx_rx = 0;
static int             g_probe_sel = -1;

void render_set_probe_paths(const PathList *pl, int only_tx_rx, int sel_idx) {
    g_probe_pl   = pl;
    g_only_tx_rx = only_tx_rx;
    g_probe_sel  = sel_idx;
}

static void probe_path_color(const PathRec *p, int is_sel, float *r, float *g, float *b) {
    if (is_sel) { *r = 1.00f; *g = 0.94f; *b = 0.22f; return; }
    if (p->ndiff > 0)       { *r = 0.76f; *g = 0.42f; *b = 1.00f; } /* 棱角绕射: 紫罗兰 */
    else if (p->nscat > 0)  { *r = 0.96f; *g = 0.34f; *b = 0.66f; } /* 表面散射: 玫红 */
    else if (p->ntrans > 0) { *r = 0.22f; *g = 0.80f; *b = 1.00f; } /* 墙体穿透: 天青 */
    else if (p->nref == 0)  { *r = 0.10f; *g = 0.98f; *b = 0.58f; } /* LOS直达: 翠绿 */
    else if (p->nref == 1)  { *r = 1.00f; *g = 0.72f; *b = 0.12f; } /* 1阶反射: 琥珀金 */
    else                    { *r = 1.00f; *g = 0.38f; *b = 0.18f; } /* 2阶+反射: 橙红 */
}

static void draw_probe_paths(const PathList *pl, int sel_idx, float unit) {
    if (!pl || pl->n <= 0) return;
    int max_v = pl->n * 24 + 256;
    V3C *v = buf_need(max_v);
    if (!v) return;
    int k = 0;
    double pmax = -200.0;
    for (int i = 0; i < pl->n; i++) if (pl->p[i].amp_db > pmax) pmax = pl->p[i].amp_db;

    for (int i = 0; i < pl->n; i++) {
        const PathRec *pr = &pl->p[i];
        if (pr->npts < 2) continue;
        int is_sel = (i == sel_idx);
        float r, g, b;
        probe_path_color(pr, is_sel, &r, &g, &b);
        float rel = clampf((float)(1.0 + (pr->amp_db - pmax) / 38.0), 0.22f, 1.0f);
        float a = is_sel ? 1.0f : (0.35f + 0.60f * rel);
        /* 绘制精确 3D 折线段 */
        for (int j = 0; j + 1 < pr->npts; j++) {
            V3 p0 = pr->pts[j], p1 = pr->pts[j + 1];
            if (k + 2 < max_v) {
                v[k++] = (V3C){ p0.x, p0.y, p0.z, r, g, b, a };
                v[k++] = (V3C){ p1.x, p1.y, p1.z, r, g, b, a };
            }
            /* 选中路径或强路径做双线微偏移加粗增强视觉层次 */
            if (is_sel && k + 4 < max_v) {
                float off = unit * 0.18f;
                v[k++] = (V3C){ p0.x, p0.y, p0.z + off, 1.0f, 1.0f, 0.75f, 0.95f };
                v[k++] = (V3C){ p1.x, p1.y, p1.z + off, 1.0f, 1.0f, 0.75f, 0.95f };
            }
        }
        /* 在每个中间反射/绕射/透射/散射交互点绘制 3D 发光十字星标 */
        float ms = unit * (is_sel ? 0.95f : 0.58f);
        for (int j = 1; j + 1 < pr->npts; j++) {
            V3 c = pr->pts[j];
            if (k + 6 < max_v) {
                v[k++] = (V3C){ c.x - ms, c.y, c.z, r, g, b, 0.95f };
                v[k++] = (V3C){ c.x + ms, c.y, c.z, r, g, b, 0.95f };
                v[k++] = (V3C){ c.x, c.y - ms, c.z, r, g, b, 0.95f };
                v[k++] = (V3C){ c.x, c.y + ms, c.z, r, g, b, 0.95f };
                v[k++] = (V3C){ c.x, c.y, c.z - ms, r, g, b, 0.95f };
                v[k++] = (V3C){ c.x, c.y, c.z + ms, r, g, b, 0.95f };
            }
        }
    }
    if (k > 0) gfx_lines3(v, k);
}

static void draw_rays(const Viz3 *viz, int stride) {
    if (!viz || !viz->seg) return;
    int ns = (int)viz->nseg;
    if (ns > viz->cap) ns = viz->cap;
    if (ns <= 0) return;
    if (stride < 1) stride = 1;
    int count = (ns + stride - 1) / stride;
    if (count > MAX_RAYSEG) {
        stride = (ns + MAX_RAYSEG - 1) / MAX_RAYSEG;
        count = (ns + stride - 1) / stride;
    }
    /* depth-0 段拆成三段做二次淡入, 预留 6 顶点/段 */
    V3C *v = buf_need(count * 6);
    if (!v) return;
    /* 密度自适应: 射线越多单条越淡, 避免加法混合糊成白团 */
    float ascale = clampf(900.0f / (float)count, 0.10f, 1.0f);
    float fade = clampf(g_world * 0.15f, 12.0f, 45.0f);
    int k = 0;
    for (int i = 0; i < ns; i += stride) {
        const Seg3 *s = &viz->seg[i];
        float dx = s->bx - s->ax, dy = s->by - s->ay, dz = s->bz - s->az;
        float l2 = dx * dx + dy * dy + dz * dz;
        if (l2 < 1e-10f) continue;
        float t = clampf((s->db + 70.0f) / 70.0f, 0.0f, 1.0f);
        float r, g, b;
        ray_color(t, &r, &g, &b);
        /* 反射次数越多越偏冷/暗, 便于区分反射路径 */
        float dp = (float)s->depth; if (dp > 5.0f) dp = 5.0f;
        float cool = fminf(dp * 0.07f, 0.35f);
        r = r * (1.0f - cool) + 0.35f * cool;
        g = g * (1.0f - cool) + 0.45f * cool;
        b = b * (1.0f - cool) + 0.75f * cool;
        float a = (0.035f + 0.24f * t * t) * powf(0.75f, dp) * ascale;
        /* 反射段起点不在 Tx, 提亮以看清建筑上的反射路径 */
        if (dp >= 1.0f) a *= 1.8f;
        if (s->depth == 0) {
            /* 起点前若干米二次淡入: 消除发射机处加法叠加白团 */
            float len = sqrtf(l2);
            float f = fade < len * 0.6f ? fade : len * 0.6f;
            if (f > 0.05f) {
                float i1 = (f * 0.5f) / len, i2 = f / len;
                float m1x = s->ax + dx * i1, m1y = s->ay + dy * i1, m1z = s->az + dz * i1;
                float m2x = s->ax + dx * i2, m2y = s->ay + dy * i2, m2z = s->az + dz * i2;
                v[k++] = (V3C){ s->ax, s->ay, s->az, r, g, b, 0.0f };
                v[k++] = (V3C){ m1x, m1y, m1z, r, g, b, a * 0.25f };
                v[k++] = (V3C){ m1x, m1y, m1z, r, g, b, a * 0.25f };
                v[k++] = (V3C){ m2x, m2y, m2z, r, g, b, a };
                v[k++] = (V3C){ m2x, m2y, m2z, r, g, b, a };
                v[k++] = (V3C){ s->bx, s->by, s->bz, r, g, b, a * 0.85f };
                continue;
            }
        }
        v[k++] = (V3C){ s->ax, s->ay, s->az, r, g, b, a };
        v[k++] = (V3C){ s->bx, s->by, s->bz, r, g, b, a * 0.85f };
    }
    if (k) gfx_lines3(v, k);
}

/* ===================== 主帧 ===================== */

void render_frame(int w, int h, const Camera *cam, const Scene *sc,
                  const Viz3 *viz, const Rx3 *rx, int rxmode,
                  const ViewOpts *opt, const V3 *txs, int ntx,
                  V3 ra, V3 rb, float t) {
    render_frame_rect(0, 0, w, h, cam, sc, viz, rx, rxmode, opt, txs, ntx, ra, rb, t);
}

void render_frame_rect(int vx, int vy, int vw, int vh, const Camera *cam, const Scene *sc,
                       const Viz3 *viz, const Rx3 *rx, int rxmode,
                       const ViewOpts *opt, const V3 *txs, int ntx,
                       V3 ra, V3 rb, float t) {
    int w = vw, h = vh;
    if (!g_ready || !cam || w <= 0 || h <= 0) return;

    ViewOpts o;
    memset(&o, 0, sizeof o);
    o.sun_el = 0.85f; o.sun_az = 0.7f; o.ray_stride = 1; o.exposure = 1.0f;
    o.shadows = 1; o.show_grid = 1; o.show_edges = 1;
    if (opt) o = *opt;
    if (o.ray_stride < 1) o.ray_stride = 1;
    o.exposure = clampf(o.exposure, 0.05f, 5.0f);

    if (sc) {
        g_world = sc->size > 1.0f ? sc->size : 100.0f;
        g_maxh = sc->max_h > 0.0f ? sc->max_h : 1.0f;
        world_meshes(g_world);
    }

    V3 eye, fwd, right, up;
    cam_basis(cam, &eye, &fwd, &right, &up);
    M4 vp = render_viewproj(w, h, cam);
    V3 sd = sun_dir(o.sun_az, o.sun_el);
    float lrange = 1.0f;
    M4 lvp = light_matrix(sd, &lrange);
    int shadows = (o.shadows && g_shok && p_depth && m_scene.nvert > 0) ? 1 : 0;
    float unit = clampf(g_world * 0.004f, 0.35f, 2.5f);

    gfx_set3_mvp(vp);
    GLint prev_fbo = 0;
    glGetIntegerv(0x8CA6 /*GL_FRAMEBUFFER_BINDING*/, &prev_fbo);

    /* ---- 阴影 pass ---- */
    if (shadows) {
        glBindFramebuffer(GL_FRAMEBUFFER, g_shfbo);
        glViewport(0, 0, g_shsz, g_shsz);
        glDisable(GL_SCISSOR_TEST);
        glDisable(GL_BLEND);
        glDisable(GL_CULL_FACE);
        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LEQUAL);
        glDepthMask(GL_TRUE);
        glClear(GL_DEPTH_BUFFER_BIT);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, 0);
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(2.0f, 4.0f);
        glUseProgram(p_depth);
        glUniformMatrix4fv(ud.lightvp, 1, GL_FALSE, lvp.m);
        gfx_mesh_draw(&m_ground);
        gfx_mesh_draw(&m_scene);
        glDisable(GL_POLYGON_OFFSET_FILL);
        glBindFramebuffer(GL_FRAMEBUFFER, (GLuint)prev_fbo);
    }

    /* ---- 主 pass ---- */
    glViewport(vx, vy, vw, vh);
    glEnable(GL_SCISSOR_TEST);
    glScissor(vx, vy, vw, vh);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glDisable(GL_CULL_FACE);
    glClear(GL_DEPTH_BUFFER_BIT);

    /* 天空 */
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    if (p_sky) {
        float asp = (float)w / (float)h;
        float th = tanf((cam->fov > 0.05f ? cam->fov : 0.9f) * 0.5f);
        glUseProgram(p_sky);
        u3(us.fwd, fwd); u3(us.right, right); u3(us.up, up);
        glUniform2f(us.tan, th * asp, th);
        u3(us.zen, C_ZENITH); u3(us.hor, C_HORIZON);
        u3(us.sundir, sd); u3(us.suncol, C_SUN);
        glUniform1f(us.expo, o.exposure);
        gfx_mesh_draw(&m_sky);
    } else {
        glClearColor(0.05f, 0.08f, 0.14f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    }

    /* 不透明: 地面 + 建筑 */
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_TRUE);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    glFrontFace(GL_CCW);
    glUseProgram(p_mesh);
    glUniformMatrix4fv(um.vp, 1, GL_FALSE, vp.m);
    glUniformMatrix4fv(um.lightvp, 1, GL_FALSE, lvp.m);
    u3(um.eye, eye); u3(um.sundir, sd); u3(um.suncol, C_SUN);
    u3(um.skycol, C_SKYAMB); u3(um.gndcol, C_GNDAMB); u3(um.fogcol, C_HORIZON);
    glUniform1f(um.shon, shadows ? 1.0f : 0.0f);
    glUniform1f(um.texel, 1.0f / (float)g_shsz);
    glUniform1f(um.drange, lrange);
    glUniform1f(um.shstr, shadows ? 0.88f : 0.0f);
    glUniform1f(um.fogdens, 1.0f / (g_world * 4.0f));
    glUniform1f(um.expo, o.exposure);
    glUniform1f(um.grid, o.show_grid ? 1.0f : 0.0f);
    glUniform1f(um.gridstep, grid_step(g_world));
    glUniform1f(um.world, g_world);
    glUniform1f(um.ao, fmaxf(2.0f, g_maxh * 0.35f));
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, g_shtex);
    glUniform1i(um.shadow, 0);
    gfx_mesh_draw(&m_ground);
    if (m_scene.nvert > 0) gfx_mesh_draw(&m_scene);

    /* 透明 pass 公共状态 */
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND);
    glBlendEquation(GL_FUNC_ADD);

    /* 建筑描边 */
    if (o.show_edges && g_nedge > 0) {
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        gfx_lines3(g_edge, g_nedge);
    }

    /* 覆盖热图 (路径损耗或外部 SINR 数据源; SINR 在两种接收模式下都可叠加) */
    if (o.show_heat && (rxmode == 1 || g_heat_src) && (rx || g_heat_src) && p_heat) {
        heat_upload(rx);
        if (g_heattex) {
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            glUseProgram(p_heat);
            glUniformMatrix4fv(uh.mvp, 1, GL_FALSE, vp.m);
            glUniform1f(uh.opacity, 0.85f);
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, g_heattex);
            glUniform1i(uh.tex, 0);
            gfx_mesh_draw(&m_heat);
        }
    }

    /* 射线: 支持仅筛选 TX->RX 到达多径并高亮标记交互点 */
    if (o.show_rays) {
        glBlendFunc(GL_SRC_ALPHA, GL_ONE);
        if (!g_only_tx_rx && viz) {
            draw_rays(viz, o.ray_stride);
        }
        if (g_probe_pl && g_probe_pl->n > 0) {
            draw_probe_paths(g_probe_pl, g_probe_sel, unit);
        }
    }

    /* 发射机标记: 首个为橙色主站, 其余为冷色次级基站 (仅球+辉光) */
    glBlendFunc(GL_SRC_ALPHA, GL_ONE);
    if (txs && ntx > 0) {
        static const float SEC[4][3] = {
            { 0.35f, 0.72f, 1.00f }, { 0.55f, 0.95f, 0.72f },
            { 0.85f, 0.70f, 1.00f }, { 1.00f, 0.85f, 0.55f }
        };
        for (int i = 0; i < ntx; i++) {
            if (i == 0) draw_tx(eye, txs[i], sd, t, unit, 1.00f, 0.62f, 0.20f, 1);
            else {
                const float *c = SEC[(i - 1) & 3];
                draw_tx(eye, txs[i], sd, t, unit, c[0], c[1], c[2], 0);
            }
        }
    }

    /* 接收机 RX (UE) 3D 翠青色信标 + TX->RX 空间连线 (无论热图还是路径模式均常驻可见) */
    {
        V3 rx_pos = rb;
        if (isfinite(rx_pos.x) && isfinite(rx_pos.y) && isfinite(rx_pos.z)) {
            glBlendFunc(GL_SRC_ALPHA, GL_ONE);
            draw_tx(eye, rx_pos, sd, t * 1.15f + 1.2f, unit * 0.92f, 0.10f, 0.95f, 0.72f, 1);
            if (txs && ntx > 0) {
                V3 a0 = txs[0], b0 = rx_pos;
                V3 d = sb(b0, a0);
                float L = ln(d);
                if (L > 0.5f) {
                    V3 dir = ml(d, 1.0f / L);
                    float dash = clampf(g_world * 0.010f, 1.0f, 4.0f);
                    float gap = dash * 0.65f;
                    int nd = (int)(L / (dash + gap)) + 1;
                    if (nd > 600) nd = 600;
                    V3C *lv = buf_need(nd * 2 + 16);
                    if (lv) {
                        int k = 0;
                        for (int i = 0; i < nd; i++) {
                            float s0 = (float)i * (dash + gap);
                            float s1 = s0 + dash;
                            if (s0 >= L) break;
                            if (s1 > L) s1 = L;
                            float u0 = s0 / L, u1 = s1 / L;
                            V3 p0 = ad(a0, ml(dir, s0)), p1 = ad(a0, ml(dir, s1));
                            lv[k++] = (V3C){ p0.x, p0.y, p0.z, 1.0f - 0.85f * u0, 0.65f + 0.30f * u0, 0.25f + 0.55f * u0, 0.65f };
                            lv[k++] = (V3C){ p1.x, p1.y, p1.z, 1.0f - 0.85f * u1, 0.65f + 0.30f * u1, 0.25f + 0.55f * u1, 0.65f };
                        }
                        gfx_lines3(lv, k);
                    }
                }
            }
        }
    }

    /* 接收路径 */
    if (rxmode == 0) {
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        draw_path(eye, rx, ra, rb, unit);
    }

    /* 收尾: 交还给 2D/UI 一个干净状态 */
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_TRUE);
    glEnable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, 0);
    glBindVertexArray(0);
    glUseProgram(0);
}