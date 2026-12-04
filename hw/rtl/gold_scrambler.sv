// gold_scrambler.sv — TS 38.211 §5.2.1 长度 31 Gold 序列 c(n) = x1(n+Nc) ⊕ x2(n+Nc), Nc = 1600
//   x1(n+31) = x1(n+3) ⊕ x1(n),  x1 初值 = 1
//   x2(n+31) = x2(n+3) ⊕ x2(n+2) ⊕ x2(n+1) ⊕ x2(n),  x2 初值 = c_init
// 结构: load 后先空转 Nc 拍 (教学版; 量产常用 x^Nc 跳转矩阵一拍跳过), 之后每拍输出 1 比特
// 黄金模型: src/core/nr_tx.c gold_generate; 向量: em3d_cli fx-vectors --module scrambler
`timescale 1ns/1ps
module gold_scrambler #(
    parameter int NC = 1600
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        load,
    input  logic [30:0] c_init,
    output logic        out_valid,
    output logic        out_bit
);
    logic [30:0] x1, x2;
    logic [$clog2(NC+1)-1:0] warm;
    wire b1 = x1[3] ^ x1[0];
    wire b2 = x2[3] ^ x2[2] ^ x2[1] ^ x2[0];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            x1 <= 31'd1; x2 <= '0; warm <= '0; out_valid <= 1'b0; out_bit <= 1'b0;
        end else if (load) begin
            x1 <= 31'd1; x2 <= c_init; warm <= '0; out_valid <= 1'b0;
        end else begin
            x1 <= {b1, x1[30:1]};
            x2 <= {b2, x2[30:1]};
            if (warm != NC[$clog2(NC+1)-1:0]) warm <= warm + 1'b1;
            out_valid <= (warm == NC[$clog2(NC+1)-1:0]);
            out_bit   <= x1[0] ^ x2[0];
        end
    end
endmodule
