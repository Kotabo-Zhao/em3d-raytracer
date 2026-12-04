#!/usr/bin/env python3
"""wave_anim.py — RTL 波形驱动的动画 (P10): FFT 流水线数据流。
  python3 hw/wave_anim.py [--cli build/em3d_cli] [--out build/rtl]
步骤: em3d_cli fx-vectors 导出 fft_in/fft_out → iverilog 跑 tb_fft_wave.sv 出 VCD → em3d_cli anim vcd 导入成帧
(时钟周期时间基) → 写 JSON 与单文件 HTML 播放器 → 核对动画里 out_valid 期间的 out_re/out_im 与 em3d 期望逐比特一致
(位反序)。不一致或工具失败时退出码非 0。"""
import argparse, json, subprocess, sys
from pathlib import Path

HW = Path(__file__).resolve().parent
sys.path.insert(0, str(HW / "tb"))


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
    f = int(hdr["fields"])
    vals = [(v - (1 << 16)) if v >> 15 & 1 else v for v in words]
    return hdr, [vals[i:i + f] for i in range(0, len(vals), f)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cli", default="build/em3d_cli")
    ap.add_argument("--out", default="build/rtl")
    a = ap.parse_args()
    out = Path(a.out).resolve() / "anim"; out.mkdir(parents=True, exist_ok=True)
    vec = out / "vec"; vec.mkdir(exist_ok=True)
    subprocess.run([a.cli, "fx-vectors", "--dir", str(vec), "--module", "fft", "--n", "64", "--out", str(out / "fft.csv")],
                   check=True, stdout=subprocess.DEVNULL)
    sim = out / "tb_fft_wave.vvp"; vcd = out / "fft_r2sdf.vcd"
    subprocess.run(["iverilog", "-g2012", f'-DVEC="{vec / "fft_in.vec"}"', f"-I{HW / 'rtl'}", "-o", str(sim),
                    str(HW / "rtl" / "fft_r2sdf.sv"), str(HW / "tb" / "tb_fft_wave.sv")], check=True)
    subprocess.run(["vvp", "-n", str(sim), f"+vcd={vcd}"], check=True, stdout=subprocess.DEVNULL)
    js, html = out / "fft_r2sdf.anim.json", out / "fft_r2sdf.anim.html"
    r = subprocess.run([a.cli, "anim", "vcd", str(vcd), "--clk", "clk", "--signed", "in_re,in_im,out_re,out_im",
                        "--json", str(js), "--html", str(html)], check=True, capture_output=True, text=True)
    print("[wave_anim]", r.stdout.strip())
    d = json.loads(js.read_text())
    names = [t["name"] for t in d["tracks"]]
    def col(name):
        k = names.index(name); last, seq = None, []
        for fr in d["frames"]:
            v = fr["d"].get(str(k))
            if v is not None: last = v[0]
            seq.append(last)
        return seq
    ov, ore, oim = col("dut.out_valid"), col("dut.out_re"), col("dut.out_im")
    got = [(int(re), int(im)) for v, re, im in zip(ov, ore, oim) if v == 1]
    hdr, vout = read_vec(vec / "fft_out.vec")
    n = int(hdr["n"]); lg = n.bit_length() - 1
    bitrev = lambda k: int(format(k, f"0{lg}b")[::-1], 2)
    want = [tuple(vout[bitrev(k)]) for k in range(n)]
    if len(got) < n:
        print(f"[wave_anim] FAILED: only {len(got)} valid outputs in the animation"); sys.exit(1)
    bad = [k for k in range(n) if got[k] != want[k]]
    if bad:
        k = bad[0]; print(f"[wave_anim] FAILED: output {k}: animation {got[k]} vs em3d {want[k]} ({len(bad)} mismatches)"); sys.exit(1)
    print(f"[wave_anim] {len(d['frames'])} cycles, {len(names)} signals; {n} FFT outputs in the animation bit-exact vs em3d -> {html}")


if __name__ == "__main__":
    main()
