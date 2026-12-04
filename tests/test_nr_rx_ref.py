#!/usr/bin/env python3
"""test_nr_rx_ref.py — P3 接收机构件与独立 Python 参考实现对比

- SSB 波形: 按 38.211 §7.4.2/§7.4.3 用 numpy 独立生成 PSS/SSS 符号 (IFFT + CP) 与 C 波形逐样点一致
- 小区搜索: numpy 独立实现 (PSS 互相关 + 频域 SSS 相干检测) 与 C 的 cell ID / 定时一致 (20 组: AWGN/TDL, CFO)
- OLLA: 按更新规则 (ACK: -Δ·T/(1-T), NACK: +Δ) 从 C 链路的 ACK 序列重算 offset 轨迹并比对, 以及 MCS 选择规则
"""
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


def m_seq(taps, init, n=127):
    x = list(init)
    for i in range(n - 7):
        x.append(sum(x[i + t] for t in taps) % 2)
    return x


X_PSS = m_seq((4, 0), [0, 1, 1, 0, 1, 1, 1])
X0 = m_seq((4, 0), [1, 0, 0, 0, 0, 0, 0])
X1 = m_seq((1, 0), [1, 0, 0, 0, 0, 0, 0])


def pss(n2):
    return np.array([1 - 2 * X_PSS[(n + 43 * n2) % 127] for n in range(127)], float)


def sss(n1, n2):
    m0, m1 = 15 * (n1 // 112) + 5 * n2, n1 % 112
    return np.array([(1 - 2 * X0[(n + m0) % 127]) * (1 - 2 * X1[(n + m1) % 127]) for n in range(127)], float)


def sym_td(seq127, N, cp):
    X = np.zeros(N, complex)
    k = np.arange(127) + 56 - 120
    X[k % N] = seq127
    x = np.fft.ifft(X) * np.sqrt(N)
    return np.concatenate([x[N - cp:], x])


def ref_search(rx, N, cp):
    L = N + cp
    reps = [sym_td(pss(n2), N, cp)[cp:] for n2 in range(3)]
    best = (-1, 0, 0)
    for t in range(cp, len(rx) - 4 * L + cp + 1):
        seg = rx[t:t + N]
        e = np.vdot(seg, seg).real
        for n2, p in enumerate(reps):
            h = N // 2
            c1, c2 = np.vdot(p[:h], seg[:h]), np.vdot(p[h:], seg[h:])
            m = (abs(c1) ** 2 + abs(c2) ** 2) / e
            if m > best[0]:
                best = (m, t, n2, c1, c2)
    _, t, n2, c1, c2 = best
    fs = N * 15e3
    cfo = np.angle(c2 * np.conj(c1)) / (2 * np.pi * (N // 2) / fs)
    n = np.arange(len(rx))
    r = rx * np.exp(-2j * np.pi * cfo * n / fs)
    k = (np.arange(127) + 56 - 120) % N
    Yp = np.fft.fft(r[t:t + N])[k] / np.sqrt(N)
    Ys = np.fft.fft(r[t + 2 * L:t + 2 * L + N])[k] / np.sqrt(N)
    h = Yp * pss(n2)
    n1 = int(np.argmax([np.real(np.sum(sss(i, n2) * Ys * np.conj(h))) for i in range(336)]))
    return 3 * n1 + n2, t - cp


print("=== test_nr_rx_ref (independent Python reference) ===")
f = em3d.ssb_fmt(256)
N, cp = f.n_fft, f.cp
ok = True
for cell in (0, 1, 2, 503, 1007):
    w = em3d.ssb_waveform(f, cell)
    ok = ok and np.max(np.abs(w[:N + cp] - sym_td(pss(cell % 3), N, cp))) < 1e-5
    Y = np.fft.fft(w[2 * (N + cp) + cp:2 * (N + cp) + cp + N]) / np.sqrt(N)
    ok = ok and np.max(np.abs(Y[(np.arange(127) + 56 - 120) % N] - sss(cell // 3, cell % 3))) < 1e-5
check("SSB waveform: PSS symbol sample-exact and SSS subcarriers exact for 5 cell IDs", ok)

rng = np.random.default_rng(7)
agree, n_cases = 0, 20
for i in range(n_cases):
    cell = int(rng.integers(0, 1008))
    tdl = [None, "A", "C", "D"][i % 4]
    cfo = float(rng.uniform(-5000, 5000))
    off = int(rng.integers(0, 2 * N))
    w = em3d.ssb_waveform(f, cell, seed=i + 1)
    rx = em3d.sync_channel(f, w, 4 * (N + cp) + 3 * N, tdl=tdl, ds_ns=100, cfo_hz=cfo, snr_db=12.0, offset=off, seed=100 + i)
    r = em3d.cell_search(f, rx)
    rc, rt = ref_search(rx.astype(complex), N, cp)
    agree += (r.cell_id == rc == cell) and (r.timing == rt) and abs(r.timing - off) <= cp
check(f"cell search: C == numpy reference == truth (cell ID and timing) in {agree}/{n_cases} cases (AWGN/TDL-A/C/D, ±5 kHz CFO, 12 dB)",
      agree == n_cases)

cfg = em3d.Cfg(n_prb=6, snr_db=14)
ch = em3d.channel("tdl_c")
T, step = 0.1, 0.5
st, tr = em3d.olla_link(cfg, ch, target=T, step_db=step, bias_db=3.0, n_tb=80)
off, ok = 0.0, True
thr = [-6.5, -5.5, -4.5, -3.5, -2.5, -1.5, -0.6, 0.3, 1.2, 2.1, 2.8, 3.6, 4.5, 5.4, 6.3, 7.1, 7.9, 8.6, 9.4, 10.2,
       11.0, 11.8, 12.7, 13.5, 14.4, 15.3, 16.1, 17.0, 18.0]
for mcs, o, ack in tr:
    ok = ok and abs(o - off) < 1e-9
    want = max([m for m, t in enumerate(thr) if t <= 14 + 3.0 - off] or [0])
    ok = ok and int(mcs) == want
    off = off - step * T / (1 - T) if ack else off + step
check("OLLA: offset trajectory and MCS choices re-derived from the ACK sequence (80 real-link TBs)",
      ok and abs(off - st.final_offset_db) < 1e-9)
print(f"[test_nr_rx_ref] {passed} passed, {failed} failed")
sys.exit(1 if failed else 0)
