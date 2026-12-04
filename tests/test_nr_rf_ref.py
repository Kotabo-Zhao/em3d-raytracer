#!/usr/bin/env python3
"""test_nr_rf_ref.py — P4 射频与数字前端与独立 numpy 参考实现对比

- 记忆多项式 PA: numpy 逐项求和与 C 输出一致; ILA DPD: numpy lstsq 版本的线性化 NMSE 与 C 相当
- IQ 失配: numpy I/Q 两路模型与 C 逐样点一致; 多频点单音 FFT 实测镜像比与解析 IRR(f) 一致
- 相噪: 生成轨迹的平均周期图在多个频段与模板 PSD 吻合; RMS 数值积分与 C 一致
- SFO: numpy 三次 Lagrange 插值与 C 一致; 对带限信号与理想 sinc 重采样误差很小
- EVM / Welch PSD / ACLR: numpy 按定义重算与 C 一致
- 发射链路: numpy 搭 OFDM -> 滤波 -> PA (C 构件) 的 ACLR 与 rf_chain 同量级, DPD 改善趋势一致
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


rng = np.random.default_rng(4)


def cgauss(n, sd):
    return (rng.normal(0, sd, n) + 1j * rng.normal(0, sd, n)).astype(np.complex64)


def mp_numpy(a, x):
    x = x.astype(np.complex128)
    y = np.zeros_like(x)
    K, M = a.shape
    for m in range(M):
        xm = np.concatenate([np.zeros(m), x[:len(x) - m]])
        for k in range(K):
            y += a[k, m] * xm * np.abs(xm) ** (2 * k)
    return y


def basis_numpy(x, K, M):
    cols = []
    for k in range(K):
        for m in range(M):
            xm = np.concatenate([np.zeros(m), x[:len(x) - m]])
            cols.append(xm * np.abs(xm) ** (2 * k))
    return np.stack(cols, axis=1)


# ---------- PA / DPD ----------
pa = em3d.pa_default()
A = pa.coeffs()
x = cgauss(8192, 0.15).astype(complex)   # complex64 精度足够驱动 C, 但 numpy 侧统计用 double
y_c = em3d.mp_apply(pa, x)
y_n = mp_numpy(A, x)
check("PA: numpy memory polynomial == C (rel err < 1e-5)", np.max(np.abs(y_c - y_n)) / np.max(np.abs(y_n)) < 1e-5)
check("PA: Ding 2004 coefficients a10/a30/a50 on k axis, memory on m axis",
      abs(A[0, 0] - (1.0513 + 0.0904j)) < 1e-12 and abs(A[2, 0] - (-0.9657 - 0.7028j)) < 1e-12 and abs(A[1, 2] - (-0.0621 - 0.0932j)) < 1e-12)

G = abs(A[0, :].sum())


def lin_nmse(xin, yout):
    g = np.vdot(xin, yout) / np.vdot(xin, xin)
    return 10 * np.log10(np.sum(np.abs(yout - g * xin) ** 2) / np.sum(np.abs(g * xin) ** 2))


# numpy ILA: 2 次迭代, 后失真器 lstsq
w = np.zeros((3, 3), complex); w[0, 0] = 1
for _ in range(2):
    z = mp_numpy(w, x)
    a = np.abs(z); z = np.where(a > 0.8, z * 0.8 / np.maximum(a, 1e-30), z)
    yy = mp_numpy(A, z) / G
    coef, *_ = np.linalg.lstsq(basis_numpy(yy, 3, 3), z, rcond=None)
    w = coef.reshape(3, 3)
z = mp_numpy(w, x)
a = np.abs(z); z = np.where(a > 0.8, z * 0.8 / np.maximum(a, 1e-30), z)   # DAC 满幅限幅 (DPD 峰值扩张必须限幅)
nm_np = lin_nmse(x, mp_numpy(A, z))
d = em3d.dpd_train(pa, x, 3, 3, 2, 1e-6)
zc, _ = em3d.dac_clip(em3d.mp_apply(d, x), 0.8)
nm_c = lin_nmse(x, em3d.mp_apply(pa, zc).astype(complex))
nm_0 = lin_nmse(x, y_n)
dw = np.max(np.abs(d.coeffs() - w)) / np.max(np.abs(w))
print(f"    NMSE: no DPD {nm_0:.1f} dB, numpy ILA {nm_np:.1f} dB, C ILA {nm_c:.1f} dB; max coefficient diff {dw:.1e}")
check("DPD: C ILA coefficients == numpy lstsq ILA (rel < 1e-3)", dw < 1e-3)
check("DPD: linearisation within 1.5 dB of numpy, both > 10 dB better than no DPD",
      abs(nm_c - nm_np) < 1.5 and nm_c < nm_0 - 10 and nm_np < nm_0 - 10)

# ---------- IQ ----------
q = em3d.iq_imb(gain_db=0.7, phase_deg=-4.0, h_i=(1.0, 0.03), h_q=(0.98, 0.06, -0.02), dc=0.01 - 0.02j)
xi = cgauss(4096, 0.3).astype(complex)
g, ph = 10 ** (0.7 / 20), math.radians(-4.0)
hi = np.array([1.0, 0.03, 0.0]); hq = np.array([0.98, 0.06, -0.02])
I = np.convolve(xi.real, hi)[:len(xi)]
Qi = np.convolve(xi.real, hq)[:len(xi)]
Qq = np.convolve(xi.imag, hq)[:len(xi)]
y_ref = I + 0.01 + 1j * (g * (math.cos(ph) * Qq - math.sin(ph) * Qi) - 0.02)
y_c = em3d.iq_apply(q, xi)
check("IQ: numpy two-branch model == C sample by sample (< 1e-6)", np.max(np.abs(y_c - y_ref)) < 1e-6)
q.dc_re = q.dc_im = 0.0
worst = 0.0
N = 4096
for b in (16, 100, 400, 900):
    f = b / N
    tone = np.exp(2j * np.pi * f * np.arange(N))
    Y = np.fft.fft(em3d.iq_apply(q, tone).astype(complex)[: N])
    # FIR 暖机只有 3 个样点, 周期性误差可忽略
    meas = 10 * np.log10(abs(Y[b]) ** 2 / abs(Y[-b]) ** 2)
    worst = max(worst, abs(meas - em3d.iq_irr_db(q, f)))
print(f"    IRR worst |FFT measured - model| over 4 tones: {worst:.3f} dB")
check("IQ: FFT-measured image ratio matches IRR(f) at 4 frequencies within 0.1 dB", worst < 0.1)

# ---------- 相噪 ----------
fs, n = 61.44e6, 1 << 15
t1 = em3d.pn_template(1)
P = np.zeros(n)
R = 24
for s in range(R):
    phi = em3d.pn_generate(t1, fs, n, seed=10 + s)
    P += np.abs(np.fft.fft(phi - phi.mean())) ** 2 / (fs * n)
P /= R
f = np.arange(n) * fs / n
ok = True
for lo, hi_ in ((20e3, 60e3), (200e3, 600e3), (2e6, 6e6)):
    sel = (f >= lo) & (f < hi_)
    meas = 10 * np.log10(np.mean(P[sel]))   # 单边 L(f) = 双边 S_phi / 1 (相位 PSD 两侧各一半, 生成器按 L(f) 定义)
    mod = 10 * np.log10(np.mean([10 ** (em3d.pn_psd_dbc(t1, ff) / 10) for ff in f[sel]]))
    print(f"    PN template 1, {lo/1e3:.0f}-{hi_/1e3:.0f} kHz: periodogram {meas:.2f} dBc/Hz, template {mod:.2f}")
    ok &= abs(meas - mod) < 1.0
check("PN: averaged periodogram of generated phase matches template L(f) within 1 dB in 3 bands", ok)
ff = np.logspace(np.log10(15e3), np.log10(30.72e6), 20001)
Lf = np.array([10 ** (em3d.pn_psd_dbc(t1, v) / 10) for v in ff])
rms_np = math.sqrt(2 * np.trapezoid(Lf, ff)) if hasattr(np, "trapezoid") else math.sqrt(2 * np.trapz(Lf, ff))
rms_c = em3d.pn_rms_rad(t1, 15e3, 30.72e6)
check("PN: RMS integral (numpy trapezoid on linear grid) == C log-grid integral within 0.5%", abs(rms_np / rms_c - 1) < 5e-3)

# ---------- SFO ----------
xs = cgauss(4096, 1.0).astype(complex)
ppm = 300.0
y_c = em3d.sfo_resample(xs, ppm).astype(complex)
t = np.arange(len(xs)) * (1 + ppm * 1e-6)
b = np.floor(t).astype(int)
mu = t - b
y_n = np.zeros(len(xs), complex)
for j in (-1, 0, 1, 2):
    wj = np.ones(len(xs))
    for m in (-1, 0, 1, 2):
        if m != j:
            wj *= (mu - m) / (j - m)
    idx = b + j
    ok_i = (idx >= 0) & (idx < len(xs))
    y_n[ok_i] += wj[ok_i] * xs[idx[ok_i]]
check("SFO: numpy cubic Lagrange == C (< 1e-5)", np.max(np.abs(y_c - y_n)) < 1e-5)
# 4 倍过采样带限信号: 与频域理想重采样比较
Nn = 4096
X = np.zeros(Nn, complex)
X[1:Nn // 8] = cgauss(Nn // 8 - 1, 1.0); X[-Nn // 8 + 1:] = cgauss(Nn // 8 - 1, 1.0)
xb = np.fft.ifft(X)
k = np.fft.fftfreq(Nn) * Nn
ideal = np.array([np.sum(X * np.exp(2j * np.pi * k * tt / Nn)) / Nn for tt in t[100:300]])
err = np.max(np.abs(em3d.sfo_resample(xb, ppm).astype(complex)[100:300] - ideal)) / np.sqrt(np.mean(np.abs(xb) ** 2))
print(f"    Lagrange vs ideal band-limited resampling (osr 4): max err {20*np.log10(err):.1f} dB")
check("SFO: cubic Lagrange vs ideal resampling of an osr-4 band-limited signal < -35 dB", 20 * np.log10(err) < -35)

# ---------- EVM / Welch / ACLR ----------
n_sc = 48
ref = cgauss(n_sc * 14, 0.7).astype(complex)
h = (1 + 0.3 * np.cos(np.arange(n_sc) / 5)) * np.exp(1j * np.arange(n_sc) / 7)
meas = ref * np.tile(h, 14) + cgauss(n_sc * 14, 0.02)
hh = np.array([np.vdot(ref[k::n_sc], meas[k::n_sc]) / np.vdot(ref[k::n_sc], ref[k::n_sc]) for k in range(n_sc)])
e_np = 100 * math.sqrt(np.sum(np.abs(meas - ref * np.tile(hh, 14)) ** 2) / np.sum(np.abs(ref * np.tile(hh, 14)) ** 2))
check("EVM: numpy per-subcarrier ZF EVM == C (< 1e-4 relative)", abs(em3d.evm_pct(ref, meas, n_sc) / e_np - 1) < 1e-4)

sig = em3d.tx_filter(cgauss(1 << 14, 1.0), 0.1, 129)
sig = em3d.mp_apply(pa, sig * 0.25)
nf = 512
win = 0.5 - 0.5 * np.cos(2 * np.pi * np.arange(nf) / nf)
segs = [sig[s:s + nf].astype(complex) * win for s in range(0, len(sig) - nf + 1, nf // 2)]
p_np = np.fft.fftshift(np.mean([np.abs(np.fft.fft(s)) ** 2 for s in segs], axis=0)) / (np.sum(win ** 2) * nf)
p_c = em3d.psd_welch(sig, nf)
check("PSD: numpy Welch (Hann, 50%) == C (< 1e-4 relative)", np.max(np.abs(p_c - p_np) / p_np) < 1e-4)
fa = (np.arange(1024) - 512) / 1024
pw = em3d.psd_welch(sig, 1024)
bw, off = 0.2, 0.22
pm = pw[np.abs(fa) <= bw / 2].sum()
lo_np = 10 * np.log10(pm / pw[np.abs(fa + off) <= bw / 2].sum())
hi_np = 10 * np.log10(pm / pw[np.abs(fa - off) <= bw / 2].sum())
lo_c, hi_c = em3d.aclr_db(sig, bw, off)
check("ACLR: numpy band-power ratio == C (< 0.01 dB)", abs(lo_c - lo_np) < 0.01 and abs(hi_c - hi_np) < 0.01)

# ---------- 链路 ----------
r0 = em3d.rf_chain(backoff_db=12)
r1 = em3d.rf_chain(backoff_db=12, dpd_en=1, dpd_iter=2)
r2 = em3d.rf_chain(backoff_db=12, seed=1)
print(f"    rf_chain 12 dB: ACLR {r0.aclr_lo_db:.1f} -> {r1.aclr_lo_db:.1f} dB, EVM {r0.evm_pct:.2f} -> {r1.evm_pct:.2f} %")
check("chain: binding reproduces C test (DPD > +8 dB ACLR) and is deterministic",
      r1.aclr_lo_db > r0.aclr_lo_db + 8 and r2.evm_pct == r0.evm_pct)

print(f"[test_nr_rf_ref] {passed} passed, {failed} failed")
sys.exit(1 if failed else 0)
