// fft_r2sdf.sv — 基 2 单路延迟反馈 (R2SDF) DIF FFT, 1 样点/周期, 输出为位反序
//   第 s 级 (s = 0..log2N-1): 延迟 D = N/2^(s+1), 旋转因子步长 2^s; 蝶形和 >>1 收敛舍入后饱和到 16 位,
//   差 >>1 收敛舍入 (不饱和, 17 位) 后乘 W[j·2^s] (s16.15), >>15 收敛舍入, 饱和到 16 位 —— 与黄金模型逐比特一致
//   整体 = FFT/N。流水: 每级在 D 个输入后开始出数, 输出比输入晚 D 个样点 (+1 拍寄存); 数据只在 in_valid 时前进, 最后一帧之后需继续送 0 把结果推出 (测试送 2N 个)
// 黄金模型: src/core/fxp.c fxb_fft (dw=16, tw=16); 旋转因子表 fft_tw_rom.svh 由 hw/gen_rom.py 从导出的 fft_tw.vec 生成
`timescale 1ns/1ps
module fft_r2sdf #(
    parameter int N = 64
) (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               in_valid,
    input  logic signed [15:0] in_re,
    input  logic signed [15:0] in_im,
    output logic               out_valid,
    output logic signed [15:0] out_re,      // 位反序: 第 k 个输出 = X[bitrev(k)] / N
    output logic signed [15:0] out_im
);
    localparam int LG = $clog2(N);
    logic               v  [0:LG];
    logic signed [15:0] dr [0:LG];
    logic signed [15:0] di [0:LG];
    assign v[0] = in_valid; assign dr[0] = in_re; assign di[0] = in_im;
    genvar s;
    generate for (s = 0; s < LG; s++) begin : g_st
        r2sdf_stage #(.N(N), .D(N >> (s + 1)), .STEP(1 << s)) u_st (
            .clk(clk), .rst_n(rst_n),
            .in_valid(v[s]), .in_re(dr[s]), .in_im(di[s]),
            .out_valid(v[s+1]), .out_re(dr[s+1]), .out_im(di[s+1]));
    end endgenerate
    assign out_valid = v[LG]; assign out_re = dr[LG]; assign out_im = di[LG];
endmodule

module r2sdf_stage #(
    parameter int N    = 64,
    parameter int D    = 32,
    parameter int STEP = 1
) (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               in_valid,
    input  logic signed [15:0] in_re,
    input  logic signed [15:0] in_im,
    output logic               out_valid,
    output logic signed [15:0] out_re,
    output logic signed [15:0] out_im
);
`include "fft_tw_rom.svh"
    localparam int CW = (D > 1) ? $clog2(2 * D) : 1;
    logic [CW-1:0] cnt;
    logic          primed;
    logic signed [16:0] fr [0:D-1];      // 延迟线: 前半帧存 x[i0], 后半帧存差
    logic signed [16:0] fi [0:D-1];
    wire  signed [16:0] hr = fr[D-1], hi = fi[D-1];
    logic second;
    logic [CW-1:0] j;          // 帧内位置 (0..D-1), 旋转因子下标 = j·STEP
    generate if (D > 1) begin : g_d
        assign second = cnt[CW-1];
        assign j = {1'b0, cnt[CW-2:0]};
    end else begin : g_d1
        assign second = cnt[0];
        assign j = '0;
    end endgenerate

    // 收敛舍入 (半值取偶) 右移
    function automatic logic signed [40:0] shr_conv(input logic signed [40:0] x, input int sh);
        logic signed [40:0] q, rem, half;
        q    = x >>> sh;
        rem  = x - (q <<< sh);
        half = 41'sd1 <<< (sh - 1);
        if (rem > half || (rem == half && q[0])) q = q + 41'sd1;
        shr_conv = q;
    endfunction
    function automatic logic signed [15:0] sat16(input logic signed [40:0] x);
        if (x > 41'sd32767)       sat16 = 16'sd32767;
        else if (x < -41'sd32768) sat16 = -16'sd32768;
        else                      sat16 = x[15:0];
    endfunction

    logic signed [15:0] o_re, o_im;
    logic signed [16:0] push_re, push_im;
    always_comb begin
        logic signed [40:0] a_r, a_i, b_r, b_i, cr, ci, pr, pi, t1, t2;
        logic signed [15:0] tr, ti;
        logic signed [32:0] m_rr, m_ii, m_ri, m_ir;   // 17×16 位真实宽度乘法, 综合面积只按实际位宽计
        m_rr = '0; m_ii = '0; m_ri = '0; m_ir = '0;
        cr = '0; ci = '0; pr = '0; pi = '0; t1 = '0; t2 = '0; tr = '0; ti = '0;   // 默认值, 避免综合推断锁存器
        a_r = {{24{hr[16]}}, hr}; a_i = {{24{hi[16]}}, hi}; b_r = {{25{in_re[15]}}, in_re}; b_i = {{25{in_im[15]}}, in_im};
        if (!second) begin
            // 输出上一帧后半的差 × W[j·STEP], 存入本帧前半的 x[i0]
            tr = tw_re(j * STEP); ti = tw_im(j * STEP);
            m_rr = hr * tr; m_ii = hi * ti; m_ri = hr * ti; m_ir = hi * tr;
            cr = m_rr; ci = m_ii; pr = cr - ci;   // 有符号赋值自动符号扩展到 41 位
            cr = m_ri; ci = m_ir; pi = cr + ci;
            o_re = sat16(shr_conv(pr, 15));
            o_im = sat16(shr_conv(pi, 15));
            push_re = {in_re[15], in_re}; push_im = {in_im[15], in_im};
        end else begin
            o_re = sat16(shr_conv(a_r + b_r, 1));
            o_im = sat16(shr_conv(a_i + b_i, 1));
            t1 = shr_conv(a_r - b_r, 1); t2 = shr_conv(a_i - b_i, 1);
            push_re = t1[16:0]; push_im = t2[16:0];
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt <= '0; primed <= 1'b0; out_valid <= 1'b0;
        end else begin
            out_valid <= in_valid && (primed || second);
            if (in_valid) begin
                cnt <= (D > 1) ? cnt + 1'b1 : ~cnt;
                if (second) primed <= 1'b1;
            end
        end
    end
    always_ff @(posedge clk) begin
        if (in_valid) begin
            out_re <= o_re; out_im <= o_im;
            fr[0] <= push_re; fi[0] <= push_im;
            for (int k = 1; k < D; k++) begin fr[k] <= fr[k-1]; fi[k] <= fi[k-1]; end
        end
    end
endmodule
