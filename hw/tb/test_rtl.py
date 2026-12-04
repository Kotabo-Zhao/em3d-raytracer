"""test_rtl.py — 参考 RTL 的 cocotb 测试 (P9)。
每个模块读 em3d_cli fx-vectors 导出的 <mod>_in.vec / <mod>_out.vec, 逐个样点逐比特对比, 报第一处不一致;
同时收集功能覆盖率 (每个模块一组 bin), 写 $EM3D_COV_DIR/<module>.json。
由 hw/run_rtl.py 调用 (环境变量 EM3D_VEC_DIR 指向向量目录)。"""
import json, os
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, ReadOnly

VEC = os.environ.get("EM3D_VEC_DIR", "build/rtl/vec")
COV = os.environ.get("EM3D_COV_DIR", "build/rtl/cov")


def read_vec(path):
    hdr, words = {}, []
    for line in open(path):
        line = line.strip()
        if line.startswith("//"):
            if "em3d-vec v1" in line:
                for tok in line.split()[3:]:
                    if "=" in tok:
                        k, v = tok.split("=", 1); hdr[k] = v
            continue
        words += [int(w, 16) for w in line.split()]
    fmt = hdr["fmt"].split(":")[0]
    w = int(fmt[1:].split(".")[0])
    vals = [(v - (1 << w)) if fmt[0] == "s" and v >> (w - 1) & 1 else v for v in words]
    f = int(hdr["fields"])
    return hdr, [vals[i:i + f] for i in range(0, len(vals), f)]


class Cov:
    """功能覆盖率: bins = {名字: 命中次数}; 全部 bin 命中才算 100%"""
    def __init__(self, module, names):
        self.module, self.bins = module, {n: 0 for n in names}
    def hit(self, name, cond=True):
        if cond: self.bins[name] += 1
    def save(self, n_vectors, mismatches):
        os.makedirs(COV, exist_ok=True)
        hit = sum(1 for v in self.bins.values() if v)
        json.dump({"module": self.module, "vectors": n_vectors, "mismatches": mismatches, "bins": self.bins,
                   "covered": hit, "total": len(self.bins), "pct": 100.0 * hit / len(self.bins)},
                  open(os.path.join(COV, self.module + ".json"), "w"), indent=1)
        return hit == len(self.bins)


def sval(sig):
    return sig.value.to_signed()


async def reset(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    dut.rst_n.value = 0
    for name in ("in_valid", "s_tvalid", "clr", "load"):
        if hasattr(dut, name): getattr(dut, name).value = 0
    for _ in range(3): await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)


def check(name, got, want, idx, first):
    if got != want and first[0] is None:
        first[0] = (idx, got, want)
    return got == want


def finish(cov, n, bad, first):
    full = cov.save(n, bad)
    assert bad == 0, f"{cov.module}: {bad} mismatches, first at vector {first[0][0]}: got {first[0][1]} want {first[0][2]}"
    assert full, f"{cov.module}: functional coverage incomplete: {[k for k, v in cov.bins.items() if not v]}"


@cocotb.test()
async def test_crc24a_serial(dut):
    _, vin = read_vec(f"{VEC}/crc_in.vec"); _, vout = read_vec(f"{VEC}/crc_out.vec")
    bits, want = [r[0] for r in vin], vout[0][0]
    cov = Cov("crc24a_serial", ["bit0", "bit1", "msb_feedback", "no_feedback", "clr_mid_stream"])
    await reset(dut)
    dut.clr.value = 0; dut.in_valid.value = 0
    # 先灌一段垃圾再 clr, 覆盖 "流中清零"
    for b in (1, 0, 1, 1):
        dut.in_valid.value = 1; dut.in_bit.value = b; await RisingEdge(dut.clk)
    dut.in_valid.value = 0; dut.clr.value = 1; await RisingEdge(dut.clk); dut.clr.value = 0
    cov.hit("clr_mid_stream")
    for b in bits:
        dut.in_valid.value = 1; dut.in_bit.value = b
        await ReadOnly()
        fb = (int(dut.crc.value) >> 23 & 1) ^ b
        cov.hit("bit1" if b else "bit0"); cov.hit("msb_feedback" if fb else "no_feedback")
        await RisingEdge(dut.clk)
    dut.in_valid.value = 0
    await RisingEdge(dut.clk); await ReadOnly()
    first = [None]
    bad = 0 if check("crc", int(dut.crc.value), want, 0, first) else 1
    finish(cov, 1, bad, first)


@cocotb.test()
async def test_gold_scrambler(dut):
    _, vin = read_vec(f"{VEC}/scrambler_in.vec"); _, vout = read_vec(f"{VEC}/scrambler_out.vec")
    cinit, want = vin[0][0], [r[0] for r in vout]
    cov = Cov("gold_scrambler", ["c0", "c1", "run_0_0", "run_1_1", "reload"])
    await reset(dut)
    dut.load.value = 1; dut.c_init.value = 0x1234567; await RisingEdge(dut.clk)   # 先装一个别的种子再重装
    dut.load.value = 0
    for _ in range(10): await RisingEdge(dut.clk)
    dut.load.value = 1; dut.c_init.value = cinit; await RisingEdge(dut.clk); dut.load.value = 0
    cov.hit("reload")
    got = []
    while len(got) < len(want):
        await RisingEdge(dut.clk); await ReadOnly()
        if int(dut.out_valid.value): got.append(int(dut.out_bit.value))
    first, bad = [None], 0
    for i, (g, w) in enumerate(zip(got, want)):
        bad += not check("c", g, w, i, first)
        cov.hit(f"c{g}")
        if i: cov.hit(f"run_{got[i-1]}_{g}", got[i-1] == g)
    finish(cov, len(want), bad, first)


@cocotb.test()
async def test_minsum_cnu(dut):
    _, vin = read_vec(f"{VEC}/cnu_in.vec"); _, vout = read_vec(f"{VEC}/cnu_out.vec")
    W, DC = 6, 8
    cov = Cov("minsum_cnu", [f"min1_at_{i}" for i in range(DC)] + ["parity_even", "parity_odd", "offset_clamp_zero", "tie_min1_min2", "backpressure"])
    await reset(dut)
    dut.m_tready.value = 1; dut.s_tvalid.value = 0
    first, bad = [None], 0
    for r, (row, exp) in enumerate(zip(vin, vout)):
        word = 0
        for i, l in enumerate(row): word |= (l & ((1 << W) - 1)) << (i * W)
        mags = [min(abs(l), 31) for l in row]
        m1 = min(mags); i1 = mags.index(m1); m2 = min(mags[:i1] + mags[i1+1:])
        cov.hit(f"min1_at_{i1}"); cov.hit("parity_odd" if sum(l < 0 for l in row) & 1 else "parity_even")
        cov.hit("offset_clamp_zero", m1 <= 1); cov.hit("tie_min1_min2", m1 == m2)
        dut.s_tdata.value = word; dut.s_tvalid.value = 1
        if r % 7 == 3:   # 下游反压一拍
            dut.m_tready.value = 0
            await RisingEdge(dut.clk)
            dut.m_tready.value = 1
            cov.hit("backpressure")
        await RisingEdge(dut.clk)
        while not int(dut.s_tready.value): await RisingEdge(dut.clk)
        dut.s_tvalid.value = 0
        await ReadOnly()
        out = int(dut.m_tdata.value)
        got = [((out >> (i * W)) & 63) - (64 if (out >> (i * W + W - 1)) & 1 else 0) for i in range(DC)]
        bad += not check("cnu", got, exp, r, first)
        await RisingEdge(dut.clk)
    finish(cov, len(vin), bad, first)


@cocotb.test()
async def test_cordic_nco(dut):
    _, vin = read_vec(f"{VEC}/cordic_in.vec"); _, vout = read_vec(f"{VEC}/cordic_out.vec")
    cov = Cov("cordic_nco", ["quadrant_0", "quadrant_1", "quadrant_2", "quadrant_3", "residual_pos", "residual_neg", "gap_in_stream"])
    await reset(dut)
    got = []
    async def collect():
        while True:
            await RisingEdge(dut.clk); await ReadOnly()
            if int(dut.out_valid.value): got.append([sval(dut.cos_o), sval(dut.sin_o)])
    cocotb.start_soon(collect())
    for k, row in enumerate(vin):
        ph = row[0] & 0xFFFFFFFF
        q = ((ph + 0x20000000) & 0xFFFFFFFF) >> 30
        r = (ph - (q << 30)) & 0xFFFFFFFF
        cov.hit(f"quadrant_{q}"); cov.hit("residual_neg" if r >> 31 else "residual_pos")
        dut.phase.value = ph; dut.in_valid.value = 1
        await RisingEdge(dut.clk)
        if k % 11 == 5:
            dut.in_valid.value = 0; await RisingEdge(dut.clk); cov.hit("gap_in_stream")
    dut.in_valid.value = 0
    for _ in range(30): await RisingEdge(dut.clk)
    first, bad = [None], 0
    for i, (g, w) in enumerate(zip(got, vout)): bad += not check("cordic", g, w, i, first)
    assert len(got) == len(vout), f"cordic: {len(got)} outputs, want {len(vout)}"
    finish(cov, len(vout), bad, first)


@cocotb.test()
async def test_llr_demod16(dut):
    hdr, vin = read_vec(f"{VEC}/llr_in.vec"); _, vout = read_vec(f"{VEC}/llr_out.vec")
    a = int(hdr["a_raw"])
    cov = Cov("llr_demod16", ["i_inner", "i_outer", "q_inner", "q_outer", "sat_pos", "sat_neg", "neg_input"])
    await reset(dut)
    got = []
    async def collect():
        while True:
            await RisingEdge(dut.clk); await ReadOnly()
            if int(dut.out_valid.value):
                w = int(dut.llr.value)
                got.append([((w >> (8 * k)) & 255) - (256 if (w >> (8 * k + 7)) & 1 else 0) for k in range(4)])
    cocotb.start_soon(collect())
    for row in vin:
        cov.hit("i_inner" if abs(row[0]) <= 2 * a else "i_outer"); cov.hit("q_inner" if abs(row[1]) <= 2 * a else "q_outer")
        cov.hit("neg_input", row[0] < 0 or row[1] < 0)
        dut.yi.value = row[0]; dut.yq.value = row[1]; dut.in_valid.value = 1
        await RisingEdge(dut.clk)
    dut.in_valid.value = 0
    for _ in range(6): await RisingEdge(dut.clk)
    first, bad = [None], 0
    for i, (g, w) in enumerate(zip(got, vout)):
        bad += not check("llr", g, w, i, first)
        cov.hit("sat_pos", 127 in w); cov.hit("sat_neg", -127 in w)
    assert len(got) == len(vout)
    finish(cov, len(vout), bad, first)


@cocotb.test()
async def test_cic_decim(dut):
    _, vin = read_vec(f"{VEC}/cic_in.vec"); _, vout = read_vec(f"{VEC}/cic_out.vec")
    B = 24
    cov = Cov("cic_decim", ["integrator_wrap", "out_pos", "out_neg", "in_full_scale", "stall"])
    await reset(dut)
    got = []
    async def collect():
        while True:
            await RisingEdge(dut.clk); await ReadOnly()
            if int(dut.out_valid.value): got.append(sval(dut.y))
    cocotb.start_soon(collect())
    acc = [0] * 4
    for k, row in enumerate(vin):
        x = row[0]
        v = x
        for s in range(4):
            raw = acc[s] + v
            cov.hit("integrator_wrap", raw >= (1 << (B - 1)) or raw < -(1 << (B - 1)))
            acc[s] = ((raw + (1 << (B - 1))) % (1 << B)) - (1 << (B - 1)); v = acc[s]
        cov.hit("in_full_scale", abs(x) > 30000)
        dut.x.value = x; dut.in_valid.value = 1
        await RisingEdge(dut.clk)
        if k % 13 == 6:
            dut.in_valid.value = 0; await RisingEdge(dut.clk); cov.hit("stall")
    dut.in_valid.value = 0
    for _ in range(4): await RisingEdge(dut.clk)
    first, bad = [None], 0
    for i, (g, w) in enumerate(zip(got, vout)):
        bad += not check("cic", g, w[0], i, first)
        cov.hit("out_pos" if w[0] > 0 else "out_neg")
    assert len(got) == len(vout), f"cic: {len(got)} outputs, want {len(vout)}"
    finish(cov, len(vout), bad, first)


@cocotb.test()
async def test_fft_r2sdf(dut):
    hdr, vin = read_vec(f"{VEC}/fft_in.vec"); _, vout = read_vec(f"{VEC}/fft_out.vec")
    n = int(hdr["n"]); lg = n.bit_length() - 1
    assert int(dut.N.value) == n, f"RTL N={int(dut.N.value)} but vectors n={n}"
    bitrev = lambda k: int(format(k, f"0{lg}b")[::-1], 2)
    cov = Cov("fft_r2sdf", ["two_frames_back_to_back", "out_large", "out_third_quadrant", "in_negative_re"])
    await reset(dut)
    got = []
    async def collect():
        while True:
            await RisingEdge(dut.clk); await ReadOnly()
            if int(dut.out_valid.value): got.append([sval(dut.out_re), sval(dut.out_im)])
    cocotb.start_soon(collect())
    for frame in range(2):   # 同一帧连送两遍: 第二帧检验帧间状态无残留
        for row in vin:
            dut.in_re.value = row[0]; dut.in_im.value = row[1]; dut.in_valid.value = 1
            await RisingEdge(dut.clk)
    for _ in range(2 * n):   # 冲刷 (流水共 N-1 个样点延迟 + 每级 1 拍寄存)
        dut.in_re.value = 0; dut.in_im.value = 0; dut.in_valid.value = 1
        await RisingEdge(dut.clk)
    dut.in_valid.value = 0
    for _ in range(4): await RisingEdge(dut.clk)
    cov.hit("two_frames_back_to_back")
    assert len(got) >= 2 * n, f"fft: only {len(got)} outputs for 2 frames of {n} (+{n} flush)"
    first, bad = [None], 0
    for f in range(2):
        for k in range(n):
            g = got[f * n + k]; w = vout[bitrev(k)]
            bad += not check("fft", g, w, f * n + k, first)
    for w in vout:
        cov.hit("out_large", max(abs(w[0]), abs(w[1])) > 2000)
        cov.hit("out_third_quadrant", w[0] < 0 and w[1] < 0)
    for r in vin: cov.hit("in_negative_re", r[0] < 0)
    finish(cov, 2 * n, bad, first)
