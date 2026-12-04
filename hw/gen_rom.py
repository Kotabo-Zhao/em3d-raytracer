#!/usr/bin/env python3
"""gen_rom.py — 把 em3d 导出的 ROM 向量 (fft_tw.vec / cordic_rom.vec) 转成 RTL 常数表 (P9)。
RTL 的常数与 bit-true 模型同源: CI 先 em3d_cli fx-vectors 导出, 再运行本脚本, 然后 git diff --exit-code hw/rtl/*.svh。
用法: python3 hw/gen_rom.py <vec_dir> [hw/rtl]"""
import sys, os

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

vec, out = sys.argv[1], (sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(__file__), "rtl"))
hdr, tw = read_vec(os.path.join(vec, "fft_tw.vec"))
n = 2 * len(tw)
L = [f"// fft_tw_rom.svh — 由 hw/gen_rom.py 从 em3d_cli fx-vectors 导出的 fft_tw.vec 生成 (N = {n}, s16.15, W_N^k = e^(-j2πk/N)), 不要手改",
     f"localparam int FFT_TW_N = {n};",
     "function automatic signed [15:0] tw_re(input integer k);", "    begin", "    case (k)"]
L += [f"        {k}: tw_re = 16'sd{v[0]};" if v[0] >= 0 else f"        {k}: tw_re = -16'sd{-v[0]};" for k, v in enumerate(tw)]
L += ["        default: tw_re = 16'sd0;", "    endcase", "    end", "endfunction",
      "function automatic signed [15:0] tw_im(input integer k);", "    begin", "    case (k)"]
L += [f"        {k}: tw_im = 16'sd{v[1]};" if v[1] >= 0 else f"        {k}: tw_im = -16'sd{-v[1]};" for k, v in enumerate(tw)]
L += ["        default: tw_im = 16'sd0;", "    endcase", "    end", "endfunction", ""]
open(os.path.join(out, "fft_tw_rom.svh"), "w").write("\n".join(L))
hdr, rom = read_vec(os.path.join(vec, "cordic_rom.vec"))
x0, at = rom[0][0], [r[0] for r in rom[1:]]
L = ["// cordic_rom.svh — 由 hw/gen_rom.py 从 em3d_cli fx-vectors 导出的 cordic_rom.vec 生成, 不要手改",
     "// x0 = round(2^(out_bits-2+G)/K), atan[i] = round(atan(2^-i)/(2π)·2^32)",
     f"localparam int CORDIC_ITERS = {len(at)};",
     f"localparam logic signed [23:0] CORDIC_X0 = 24'sd{x0};",
     "function automatic signed [32:0] cordic_atan(input integer i);", "    begin", "    case (i)"]
L += [f"        {i}: cordic_atan = 33'sd{a};" for i, a in enumerate(at)]
L += ["        default: cordic_atan = 33'sd0;", "    endcase", "    end", "endfunction", ""]
open(os.path.join(out, "cordic_rom.svh"), "w").write("\n".join(L))
print(f"[gen_rom] fft_tw_rom.svh (N={n}), cordic_rom.svh ({len(at)} iters)")
