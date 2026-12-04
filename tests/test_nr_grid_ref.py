#!/usr/bin/env python3
"""test_nr_grid_ref.py — P1 构件与“独立 Python 参考实现”逐比特 / 逐样点对比 (≥ 30 组配置)

参考实现只依据 TS 38.211 / 38.212 / 38.214 条款文字从零写成, 不调用 C 库的任何中间结果:
  Gold 序列 (§5.2.1)、PSS/SSS (§7.4.2.2/7.4.2.3)、PDSCH DM-RS (§7.4.1.1.1)、CP 长度与 OFDM (§5.3.1, numpy.fft)、
  层映射 (Table 7.3.1.3-1)、CSI-RS (§7.4.1.5, Table 7.4.1.5.3-1 第 1..3 行)、LBRM N_cb (38.212 §5.4.2.1 + 38.214 §5.1.3.2 TBS 公式)。
注: 方案要求与 MATLAB 5G Toolbox 逐比特对比; CI 无 MATLAB 授权, 这里先用独立参考实现替代, 黄金向量入库留给后续。
"""
import math
import sys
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


def gold(c_init, length, nc=1600):
    x1 = np.zeros(nc + length + 31, dtype=np.uint8)
    x2 = np.zeros_like(x1)
    x1[0] = 1
    for i in range(31):
        x2[i] = (c_init >> i) & 1
    for n in range(nc + length):
        x1[n + 31] = (x1[n + 3] + x1[n]) % 2
        x2[n + 31] = (x2[n + 3] + x2[n + 2] + x2[n + 1] + x2[n]) % 2
    return (x1[nc:nc + length] + x2[nc:nc + length]) % 2


def ref_pss(nid2):
    x = [0, 1, 1, 0, 1, 1, 1]
    for i in range(127 - 7):
        x.append((x[i + 4] + x[i]) % 2)
    return np.array([1 - 2 * x[(n + 43 * nid2) % 127] for n in range(127)], dtype=np.float32)


def ref_sss(nid1, nid2):
    x0 = [1, 0, 0, 0, 0, 0, 0]
    x1 = [1, 0, 0, 0, 0, 0, 0]
    for i in range(127 - 7):
        x0.append((x0[i + 4] + x0[i]) % 2)
        x1.append((x1[i + 1] + x1[i]) % 2)
    m0 = 15 * (nid1 // 112) + 5 * nid2
    m1 = nid1 % 112
    return np.array([(1 - 2 * x0[(n + m0) % 127]) * (1 - 2 * x1[(n + m1) % 127]) for n in range(127)], dtype=np.float32)


def ref_dmrs(nsymb, slot, l, nid, nscid, length):
    cinit = ((1 << 17) * (nsymb * slot + l + 1) * (2 * nid + 1) + 2 * nid + nscid) % (1 << 31)
    c = gold(cinit, 2 * length).astype(np.float64)
    return ((1 - 2 * c[0::2]) + 1j * (1 - 2 * c[1::2])) / math.sqrt(2)


def ref_cp(mu, nfft, slot, l, ext=False):
    kappa = 64
    nu = 2048 * kappa * 2 ** -mu
    if ext:
        ncp = 512 * kappa * 2 ** -mu
    else:
        lsf = slot * 14 + l
        ncp = 144 * kappa * 2 ** -mu + (16 * kappa if lsf in (0, 7 * 2 ** mu) else 0)
    return int(round(ncp / nu * nfft))


def ref_ofdm(grid, mu, nfft, slot, ext=False):
    nsc = grid.shape[1]
    out = []
    for l in range(grid.shape[0]):
        X = np.zeros(nfft, dtype=complex)
        k = np.arange(nsc) - nsc // 2
        X[k % nfft] = grid[l]
        x = np.fft.ifft(X) * math.sqrt(nfft)
        cp = ref_cp(mu, nfft, slot, l, ext)
        out.append(np.concatenate([x[nfft - cp:], x]))
    return np.concatenate(out)


def ref_tbs_lbrm(nprb, qm, layers):
    ninfo = 156 * nprb * (948 / 1024) * qm * layers
    n = math.floor(math.log2(ninfo - 24)) - 5
    nip = max(3840, (2 ** n) * math.floor((ninfo - 24) / 2 ** n + 0.5))
    if nip > 8424:
        c = math.ceil((nip + 24) / 8424)
        return 8 * c * math.ceil((nip + 24) / (8 * c)) - 24
    return 8 * math.ceil((nip + 24) / 8) - 24


def ref_lbrm_prb(m):
    for lim, val in ((33, 32), (67, 66), (108, 107), (136, 135), (163, 162), (218, 217)):
        if m < lim:
            return val
    return 273


print("=== test_nr_grid_ref (independent Python reference) ===")
n_cfg = 0
# SSB: 全部 3 个 PSS + 12 组 SSS (含边界 N_ID1 = 0 / 111 / 112 / 335)
ok = all(np.array_equal(em3d.pss(i), ref_pss(i)) for i in range(3))
n_cfg += 3
check("PSS: 3/3 sequences bit-exact", ok)
ids = [(0, 0), (0, 2), (1, 1), (111, 0), (112, 1), (113, 2), (200, 0), (223, 1), (224, 2), (300, 1), (334, 2), (335, 0)]
ok = all(np.array_equal(em3d.sss(a, b), ref_sss(a, b)) for a, b in ids)
n_cfg += len(ids)
check(f"SSS: {len(ids)}/{len(ids)} cell IDs bit-exact", ok)
# DM-RS: 8 组 (时隙/符号/N_ID/n_SCID/长度)
dm = [(14, 0, 2, 0, 0, 36), (14, 1, 3, 1, 1, 48), (14, 7, 11, 1007, 0, 72), (12, 3, 5, 500, 1, 24),
      (14, 19, 13, 65535, 0, 60), (14, 0, 0, 12, 1, 6), (14, 15, 7, 777, 0, 120), (12, 0, 2, 0, 1, 12)]
ok = all(np.allclose(em3d.dmrs_seq(*c), ref_dmrs(*c), atol=1e-7) for c in dm)
n_cfg += len(dm)
check(f"DM-RS: {len(dm)}/{len(dm)} sequences bit-exact (incl. N_ID = 65535)", ok)
# CP 长度: 全部 numerology x 3 个 FFT 尺寸 x 2 个时隙
ok = True
for mu in range(5):
    for nfft in (256, 1024, 4096):
        for slot in range(min(2, 2 ** mu)):
            if em3d.cp_lengths(mu, nfft, slot) != [ref_cp(mu, nfft, slot, l) for l in range(14)]:
                ok = False
ok = ok and em3d.cp_lengths(2, 1024, 0, ext_cp=True) == [ref_cp(2, 1024, 0, l, True) for l in range(12)]
check("CP lengths: mu 0..4 x N 256/1024/4096 x slots + extended CP match §5.3.1", ok)
# 时域 OFDM: 5 组配置逐样点
rng = np.random.default_rng(1)
ofdm_cfgs = [(0, 512, 0, 300), (1, 1024, 1, 624), (2, 256, 3, 132), (3, 2048, 5, 1584), (1, 4096, 0, 3276)]
ok = True
for mu, nfft, slot, nsc in ofdm_cfgs:
    g = (rng.choice([-1, 1], (14, nsc)) + 1j * rng.choice([-1, 1], (14, nsc))) / math.sqrt(2)
    if np.max(np.abs(em3d.ofdm_modulate(g, mu, nfft, slot) - ref_ofdm(g, mu, nfft, slot))) > 2e-6:
        ok = False
n_cfg += len(ofdm_cfgs)
check(f"OFDM: {len(ofdm_cfgs)} configs sample-exact vs numpy.fft reference (|err| < 2e-6)", ok)
# 层映射: 1..8 层
ok = True
for v in range(1, 9):
    v0, v1 = (v, 0) if v <= 4 else (v // 2, v - v // 2)
    m = 6
    d0 = rng.standard_normal(v0 * m) + 1j * rng.standard_normal(v0 * m)
    d1 = rng.standard_normal(v1 * m) + 1j * rng.standard_normal(v1 * m) if v1 else None
    x = em3d.layer_map(v, d0, d1)
    ref = np.zeros((v, m), dtype=complex)
    for i in range(m):
        for j in range(v0):
            ref[j, i] = d0[v0 * i + j]
        for j in range(v1):
            ref[v0 + j, i] = d1[v1 * i + j]
    ok = ok and np.allclose(x, ref.astype(np.complex64))
n_cfg += 8
check("layer mapping: 8/8 layer counts match Table 7.3.1.3-1", ok)
# LBRM
lb = [(25344, 1, 24, 1, 6), (25344, 2, 106, 2, 6), (25344, 3, 273, 4, 8), (11712, 1, 52, 2, 8), (19200, 4, 162, 4, 8), (66 * 384, 5, 217, 8, 8)]
ok = True
for n, c, prb, lay, qm in lb:
    want = min(n, (ref_tbs_lbrm(ref_lbrm_prb(prb), qm, min(lay, 4)) * 3) // (2 * c))
    ok = ok and em3d.lbrm_ncb(n, c, prb, lay, qm) == want
n_cfg += len(lb)
check(f"LBRM N_cb: {len(lb)}/{len(lb)} configs match 38.212 §5.4.2.1", ok)
# CSI-RS: 6 组 (row 1..3, 各密度)
def ref_csirs(row, dx2, rb_odd, k0, l0, nrb, slot, nid):
    rho = dx2 / 2
    x = 2 if row == 3 else 1
    alpha = rho if x == 1 else 2 * rho
    cinit = ((1 << 10) * (14 * slot + l0 + 1) * (2 * nid + 1) + nid) % (1 << 31)
    L = math.ceil(alpha * nrb) + 4
    c = gold(cinit, 2 * L).astype(np.float64)
    r = ((1 - 2 * c[0::2]) + 1j * (1 - 2 * c[1::2])) / math.sqrt(2)
    ks, ps, vs = [], [], []
    for rb in range(nrb):
        if dx2 == 1 and rb % 2 != rb_odd:
            continue
        kbars = [k0, k0 + 4, k0 + 8] if row == 1 else [k0]
        for kb in kbars:
            for kp in range(x):
                m = math.floor(rb * alpha) + kp + math.floor(kb * rho / 12)
                for p in range(x):
                    wf = -1 if (p == 1 and kp == 1) else 1
                    ks.append(12 * rb + kb + kp); ps.append(3000 + p); vs.append(wf * r[m])
    return np.array(ks), np.array(ps), np.array(vs)


cs = [(1, 6, 0, 0, 5, 24, 0, 0), (1, 6, 0, 3, 9, 52, 1, 1007), (2, 2, 0, 7, 12, 20, 3, 55),
      (2, 1, 1, 11, 4, 33, 0, 300), (3, 2, 0, 10, 6, 16, 1, 501), (3, 1, 0, 2, 13, 25, 2, 9)]
ok = True
for cfg in cs:
    k, p, v = em3d.csirs_map(*cfg)
    rk, rp, rv = ref_csirs(*cfg)
    ok = ok and np.array_equal(k, rk) and np.array_equal(p, rp) and np.allclose(v, rv, atol=1e-7)
n_cfg += len(cs)
check(f"CSI-RS: {len(cs)}/{len(cs)} configs (rows 1-3, density 3/1/0.5) bit-exact", ok)
check(f"coverage: {n_cfg} configurations compared (>= 30)", n_cfg >= 30)
print(f"[test_nr_grid_ref] {passed} passed, {failed} failed")
sys.exit(1 if failed else 0)
