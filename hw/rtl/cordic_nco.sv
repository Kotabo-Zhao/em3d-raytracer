// cordic_nco.sv — CORDIC 旋转模式求 cos/sin (NCO 的相位→幅度部分), 全流水, 1 样点/周期
//   相位 u32 (2π = 2^32) → 象限预旋转 (最近的 π/2 倍数, 残差 [-π/4, π/4)) → 16 次迭代 → 象限还原 → 去 4 位保护位 (四舍五入)
//   x0 = 2^(out_bits-2+G)/K 预除 CORDIC 增益, 输出 s16.14
// 黄金模型: src/core/fxp.c fxb_cordic_nco (逐比特一致); 常数表 cordic_rom.svh 由 hw/gen_rom.py 从导出的 cordic_rom.vec 生成
// 时延: 1 (预旋转) + 16 (迭代) + 1 (输出) = 18 周期
`timescale 1ns/1ps
module cordic_nco (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               in_valid,
    input  logic [31:0]        phase,
    output logic               out_valid,
    output logic signed [15:0] cos_o,
    output logic signed [15:0] sin_o
);
`include "cordic_rom.svh"
    localparam int N = CORDIC_ITERS;
    localparam int G = 4;
    logic signed [23:0] x [0:N];
    logic signed [23:0] y [0:N];
    logic signed [32:0] z [0:N];
    logic [1:0]         q [0:N];
    logic               v [0:N];

    // 级 0: 象限预旋转
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) v[0] <= 1'b0;
        else        v[0] <= in_valid;
    end
    always_ff @(posedge clk) begin
        logic [31:0] qq, r;
        qq   = (phase + 32'h2000_0000) >> 30;
        r    = phase - (qq << 30);
        q[0] <= qq[1:0];
        z[0] <= {r[31], r};          // 残差按有符号 32 位解释
        x[0] <= CORDIC_X0;
        y[0] <= '0;
    end
    // 级 1..N: 迭代 i = 0..N-1 (算术右移 = floor, 与模型的 floor_shr 一致)
    genvar i;
    generate for (i = 0; i < N; i++) begin : g_it
        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) v[i+1] <= 1'b0;
            else        v[i+1] <= v[i];
        end
        always_ff @(posedge clk) begin
            if (!z[i][32]) begin
                x[i+1] <= x[i] - (y[i] >>> i);
                y[i+1] <= y[i] + (x[i] >>> i);
                z[i+1] <= z[i] - cordic_atan(i);
            end else begin
                x[i+1] <= x[i] + (y[i] >>> i);
                y[i+1] <= y[i] - (x[i] >>> i);
                z[i+1] <= z[i] + cordic_atan(i);
            end
            q[i+1] <= q[i];
        end
    end endgenerate
    // 输出: 象限还原 + 四舍五入去保护位 ((v + 2^(G-1)) >>> G)
    logic signed [23:0] c, s;
    always_comb begin
        case (q[N])
            2'd0: begin c =  x[N]; s =  y[N]; end
            2'd1: begin c = -y[N]; s =  x[N]; end
            2'd2: begin c = -x[N]; s = -y[N]; end
            default: begin c = y[N]; s = -x[N]; end
        endcase
    end
    logic signed [23:0] cr, sr;
    assign cr = (c + 24'sd8) >>> G;
    assign sr = (s + 24'sd8) >>> G;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) out_valid <= 1'b0;
        else        out_valid <= v[N];
    end
    always_ff @(posedge clk) begin
        cos_o <= cr[15:0];
        sin_o <= sr[15:0];
    end
endmodule
