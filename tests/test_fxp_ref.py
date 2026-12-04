#!/usr/bin/env python3
"""test_fxp_ref.py — P5 bit-true 模型与独立 Python 整数实现逐比特对比, 并按 RTL 测试平台的方式读 .vec

每个模块都用 Python 大整数 (无 numpy 浮点参与运算路径) 重新实现, 与 C 模型 / 导出向量逐比特一致:
FFT (基 2 DIF, 每级 >>1 收敛舍入)、offset min-sum CNU、CORDIC NCO、16QAM max-log LLR、2x2 MMSE、CIC、CRC24A、38.211 Gold 加扰。
另外核对舍入语义 (floor / 半值向上 / 半值取偶) 与 Python 的 // 与 round() 的关系。
"""
import math
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
import em3d  # noqa: E402

passed = failed = 0


def check(name, cond):
    global passed, failed
    passed += bool(cond)
    failed += not cond
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}")


def shr(x, s, rnd):
    """独立实现: Python // 本身就是 floor"""
    if s <= 0:
        return x << (-s)
    q, rem, half = x >> s, x - ((x >> s) << s), 1 << (s - 1)
    if rnd == "trunc" or rem < half:
        return q
    if rem > half:
        return q + 1
    return q + 1 if rnd == "round" or (q & 1) else q


def sat(x, w):
    lo, hi = -(1 << (w - 1)), (1 << (w - 1)) - 1
    return lo if x < lo else hi if x > hi else x


def rha(v):
    return int(math.floor(v + 0.5)) if v >= 0 else -int(math.floor(-v + 0.5))


# ---------- 舍入语义 ----------
ok = all(em3d.fx_shift(x, s, r) == shr(x, s, r) for x in range(-300, 301) for s in (1, 2, 3, 5) for r in ("trunc", "round", "conv"))
check("fx_shift == Python floor/half-up/half-even reference for x in [-300, 300], s in {1,2,3,5}", ok)
check("conv rounding == Python round() (banker's) on half-integers", all(shr(x, 1, "conv") == round(x / 2) for x in range(-41, 42, 2)))

# ---------- FFT ----------
def fft_ref(re, im, dw=16, tw=16, inverse=False):
    n = len(re)
    a = 1 << (tw - 1)
    wr = [min(rha(math.cos(2 * math.pi * k / n) * a), a - 1) for k in range(n // 2)]
    wi = [min(rha(-math.sin(2 * math.pi * k / n) * a), a - 1) for k in range(n // 2)]
    re, im = list(map(int, re)), list(map(int, im))
    half, step = n // 2, 1
    while half >= 1:
        for g in range(0, n, 2 * half):
            for j in range(half):
                i0, i1 = g + j, g + j + half
                sr, si = re[i0] + re[i1], im[i0] + im[i1]
                dr, di = shr(re[i0] - re[i1], 1, "conv"), shr(im[i0] - im[i1], 1, "conv")
                cr, ci = wr[j * step], (-wi[j * step] if inverse else wi[j * step])
                re[i0], im[i0] = sat(shr(sr, 1, "conv"), dw), sat(shr(si, 1, "conv"), dw)
                re[i1], im[i1] = sat(shr(dr * cr - di * ci, tw - 1, "conv"), dw), sat(shr(dr * ci + di * cr, tw - 1, "conv"), dw)
        half //= 2
        step *= 2
    lg = n.bit_length() - 1
    br = [int(format(i, f"0{lg}b")[::-1], 2) for i in range(n)]
    return [re[br[i]] for i in range(n)], [im[br[i]] for i in range(n)]


rng = np.random.default_rng(5)
allok = True
for n in (16, 64, 256):
    for inv in (False, True):
        xr = np.clip(np.round(rng.normal(0, 8000, n)), -32768, 32767).astype(int)
        xi = np.clip(np.round(rng.normal(0, 8000, n)), -32768, 32767).astype(int)
        cr, ci, _ = em3d.fxb_fft(xr, xi, inverse=inv)
        pr, pi = fft_ref(xr, xi, inverse=inv)
        allok &= list(cr) == pr and list(ci) == pi
check("FFT: C bit-true == Python integer DIF (16/64/256 points, forward + inverse)", allok)
xr = np.full(64, 32767); xi = np.full(64, -32768)
cr, ci, nsat = em3d.fxb_fft(xr, xi)
pr, pi = fft_ref(xr, xi)
check("FFT: full-scale DC input (saturation corner) still bit-identical", list(cr) == pr and list(ci) == pi)

# ---------- CNU ----------
def cnu_ref(v, off, q):
    mx = (1 << (q - 1)) - 1
    mags = [min(abs(int(x)), mx) for x in v]
    sgn = sum(1 for x in v if x < 0) & 1
    out = []
    for i, x in enumerate(v):
        m = max(min(mags[:i] + mags[i + 1:]) - off, 0)
        out.append(-m if (sgn ^ (x < 0)) else m)
    return out


ok = True
for t in range(500):
    deg = int(rng.integers(3, 20))
    v = rng.integers(-40, 40, deg)
    ok &= list(em3d.fxb_cnu(v, 1, 6)) == cnu_ref(v, 1, 6)
check("CNU: 500 random checks (deg 3..19, includes out-of-range inputs) bit-identical (extrinsic min, ties)", ok)

# ---------- CORDIC ----------
def cordic_ref(p0, inc, n, iters=16, out_bits=16):
    G = 4
    at = [rha(math.atan(2.0 ** -i) / (2 * math.pi) * 4294967296.0) for i in range(iters)]
    k = 1.0
    for i in range(iters):
        k *= math.sqrt(1 + 2.0 ** (-2 * i))
    x0 = rha(2.0 ** (out_bits - 2 + G) / k)
    cs, ss = [], []
    for s in range(n):
        ph = (p0 + s * inc) & 0xFFFFFFFF
        q = ((ph + 0x20000000) & 0xFFFFFFFF) >> 30
        z = (ph - (q << 30)) & 0xFFFFFFFF
        z = z - (1 << 32) if z >= 1 << 31 else z
        x, y = x0, 0
        for i in range(iters):
            xs, ys = x >> i, y >> i
            if z >= 0:
                x, y, z = x - ys, y + xs, z - at[i]
            else:
                x, y, z = x + ys, y - xs, z + at[i]
        c, sn = [(x, y), (-y, x), (-x, -y), (y, -x)][q & 3]
        cs.append(shr(c, G, "round")); ss.append(shr(sn, G, "round"))
    return cs, ss


c, s = em3d.fxb_cordic(0x9ABCDEF0, 0x00FEDCBA, 2000)
pc, ps = cordic_ref(0x9ABCDEF0, 0x00FEDCBA, 2000)
check("CORDIC NCO: 2000 samples bit-identical to Python (32-bit phase wrap, quadrant fold, guard bits)", list(c) == pc and list(s) == ps)

# ---------- LLR ----------
def llr_ref(yi, yq, a, gain, sh, bits):
    mx = (1 << (bits - 1)) - 1
    out = [0] * 4
    for b, v in enumerate((int(yi), int(yq))):
        av, sg = abs(v), (-1 if v < 0 else 1)
        ms = 4 * a * v if av <= 2 * a else 8 * a * (v - sg * a)
        ma = 4 * a * (2 * a - av)
        out[b] = max(-mx, min(mx, shr(ms * gain, sh, "round")))
        out[2 + b] = max(-mx, min(mx, shr(ma * gain, sh, "round")))
    return out


yi = rng.integers(-6000, 6000, 3000); yq = rng.integers(-6000, 6000, 3000)
cl = em3d.fxb_llr(yi, yq, 4, 1295, 5, 20, 8).reshape(-1, 4)
ok = all(list(cl[i]) == llr_ref(yi[i], yq[i], 1295, 5, 20, 8) for i in range(3000))
check("LLR 16QAM: 3000 symbols bit-identical (piecewise max-log, symmetric saturation)", ok)

# ---------- MMSE 2x2 ----------
def mul_shift(a, b, s):
    return shr(a * b, s, "round")


def mmse_ref(h, y, s2):
    g00 = g11 = g01r = g01i = 0
    z = [0, 0, 0, 0]
    for r in range(2):
        ar, ai, br, bi = h[4 * r], h[4 * r + 1], h[4 * r + 2], h[4 * r + 3]
        g00 += ar * ar + ai * ai; g11 += br * br + bi * bi
        g01r += ar * br + ai * bi; g01i += ar * bi - ai * br
        yr, yi_ = y[2 * r], y[2 * r + 1]
        z[0] += ar * yr + ai * yi_; z[1] += ar * yi_ - ai * yr
        z[2] += br * yr + bi * yi_; z[3] += br * yi_ - bi * yr
    g00 += s2 << 12; g11 += s2 << 12
    det = mul_shift(g00, g11, 24) - mul_shift(g01r, g01r, 24) - mul_shift(g01i, g01i, 24)
    u = [mul_shift(g11, z[0], 24) - (mul_shift(g01r, z[2], 24) - mul_shift(g01i, z[3], 24)),
         mul_shift(g11, z[1], 24) - (mul_shift(g01r, z[3], 24) + mul_shift(g01i, z[2], 24)),
         mul_shift(g00, z[2], 24) - (mul_shift(g01r, z[0], 24) + mul_shift(g01i, z[1], 24)),
         mul_shift(g00, z[3], 24) - (mul_shift(g01r, z[1], 24) - mul_shift(g01i, z[0], 24))]
    recip = ((1 << 44) + det // 2) // det
    return [sat(mul_shift(v, recip, 32), 16) for v in u]


ok = True
for t in range(400):
    h = [int(v) for v in np.clip(np.round(rng.normal(0, 2800, 8)), -32768, 32767)]
    y = [int(v) for v in np.clip(np.round(rng.normal(0, 2800, 4)), -32768, 32767)]
    s2 = int(rng.integers(100, 1200))
    ok &= list(em3d.fxb_mmse2x2(h, y, s2)) == mmse_ref(h, y, s2)
check("MMSE 2x2: 400 random channels bit-identical (128-bit products, single reciprocal)", ok)

# ---------- CIC ----------
x = rng.integers(-32768, 32768, 4000)
o = em3d.fxb_cic(x, 4, 8, 16)
ref = x.astype(object)
for _ in range(4):
    ref = np.convolve(ref, np.ones(8, dtype=object))[: len(x)]
check("CIC N=4 R=8: equals exact integer boxcar^4 decimation (Python big ints)", list(o) == [int(v) for v in ref[7::8]])

# ---------- 导出向量: 按 RTL 测试平台的方式读入并逐比特复算 ----------
def crc24a_ref(bits):
    poly, reg = 0x864CFB, 0
    for b in list(bits) + [0] * 24:
        top = (reg >> 23) & 1
        reg = ((reg << 1) | int(b)) & 0xFFFFFF
        if top:
            reg ^= poly
    return reg


def gold_ref(c_init, n, nc=1600):
    x1 = [1] + [0] * 30
    x2 = [(c_init >> i) & 1 for i in range(31)]
    for k in range(nc + n):
        x1.append((x1[k + 3] + x1[k]) % 2)
        x2.append((x2[k + 3] + x2[k + 2] + x2[k + 1] + x2[k]) % 2)
    return [(x1[k + nc] + x2[k + nc]) % 2 for k in range(n)]


with tempfile.TemporaryDirectory() as d:
    for m in ("fft", "cnu", "cordic", "llr", "mmse2x2", "cic", "crc", "scrambler"):
        em3d.fx_export_vectors(m, d, 128, seed=7)
    hi, vi = em3d.read_vec(f"{d}/fft_in.vec"); ho, vo = em3d.read_vec(f"{d}/fft_out.vec")
    pr, pi = fft_ref(vi[:, 0], vi[:, 1])
    check("vec fft: Python re-computation of in.vec == out.vec", list(vo[:, 0]) == pr and list(vo[:, 1]) == pi and hi["fmt"].startswith("s16.15"))
    _, vi = em3d.read_vec(f"{d}/cnu_in.vec"); _, vo = em3d.read_vec(f"{d}/cnu_out.vec")
    check("vec cnu: all rows match", all(list(vo[r]) == cnu_ref(vi[r], 1, 6) for r in range(len(vi))))
    h, vi = em3d.read_vec(f"{d}/cordic_in.vec"); _, vo = em3d.read_vec(f"{d}/cordic_out.vec")
    pc, ps = cordic_ref(int(h["phase0"]), int(h["inc"]), len(vi))
    check("vec cordic: phases in in.vec advance by inc; cos/sin match", list(vi[:, 0]) == [(int(h["phase0"]) + i * int(h["inc"])) & 0xFFFFFFFF for i in range(len(vi))]
          and list(vo[:, 0]) == pc and list(vo[:, 1]) == ps)
    h, vi = em3d.read_vec(f"{d}/llr_in.vec"); _, vo = em3d.read_vec(f"{d}/llr_out.vec")
    a, g, sh = int(h["a_raw"]), int(h["gain"]), int(h["shift"])
    check("vec llr: all symbols match; LLRs not all saturated", all(list(vo[r]) == llr_ref(vi[r, 0], vi[r, 1], a, g, sh, 8) for r in range(len(vi)))
          and np.mean(np.abs(vo) == 127) < 0.5)
    _, vi = em3d.read_vec(f"{d}/mmse2x2_in.vec"); _, vo = em3d.read_vec(f"{d}/mmse2x2_out.vec")
    check("vec mmse2x2: all rows match", all(list(vo[r]) == mmse_ref([int(v) for v in vi[r, :8]], [int(v) for v in vi[r, 8:12]], int(vi[r, 12])) for r in range(len(vi))))
    h, vi = em3d.read_vec(f"{d}/cic_in.vec"); ho, vo = em3d.read_vec(f"{d}/cic_out.vec")
    ref = vi[:, 0].astype(object)
    for _ in range(int(h["stages"])):
        ref = np.convolve(ref, np.ones(int(h["R"]), dtype=object))[: len(ref)]
    check("vec cic: out.vec (s24) == boxcar^N decimation", list(vo[:, 0]) == [int(v) for v in ref[int(h["R"]) - 1::int(h["R"])]] and ho["fmt"].startswith("s24.0"))
    _, vi = em3d.read_vec(f"{d}/crc_in.vec"); _, vo = em3d.read_vec(f"{d}/crc_out.vec")
    check("vec crc: CRC24A by independent polynomial long division", int(vo[0, 0]) == crc24a_ref(vi[:, 0]))
    _, vi = em3d.read_vec(f"{d}/scrambler_in.vec"); _, vo = em3d.read_vec(f"{d}/scrambler_out.vec")
    check("vec scrambler: 38.211 §5.2.1 Gold sequence from c_init (independent LFSR)", list(vo[:, 0]) == gold_ref(int(vi[0, 0]), len(vo)))

b = em3d.fxb_budget(273, 30, 2, 8, 500.0)
check("budget: 8 modules via binding, FFT 4096-pt latency 4107 cycles", len(b) == 8 and b[0]["name"] == "fft" and b[0]["latency_cycles"] == 4107)

print(f"[test_fxp_ref] {passed} passed, {failed} failed")
sys.exit(1 if failed else 0)
