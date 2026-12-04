// cic_decim.sv — Hogenauer CIC 抽取: N 级积分 → 每 R 取一 → N 级梳状 (差分延迟 1), 全精度 B = IN_BITS + N·log2(R) 位, 模 2^B 回绕
//   与黄金模型同序: 积分器在同一样点内级联更新 (教学版; 高速实现会在级间加流水, 输出相位随之移动)
// 黄金模型: src/core/fxp.c fxb_cic_decim; 向量: em3d_cli fx-vectors --module cic (stages=4 R=4 in_bits=16)
`timescale 1ns/1ps
module cic_decim #(
    parameter int N       = 4,
    parameter int R       = 4,
    parameter int IN_BITS = 16,
    parameter int B       = IN_BITS + N * $clog2(R)
) (
    input  logic                       clk,
    input  logic                       rst_n,
    input  logic                       in_valid,
    input  logic signed [IN_BITS-1:0]  x,
    output logic                       out_valid,
    output logic signed [B-1:0]        y
);
    logic signed [B-1:0] integ [N];
    logic signed [B-1:0] comb  [N];
    logic [$clog2(R+1)-1:0] ph;
    logic signed [B-1:0] in_n [N+1];
    logic signed [B-1:0] cv   [N+1];
    always_comb begin
        in_n[0] = B'(x);
        for (int k = 0; k < N; k++) in_n[k+1] = integ[k] + in_n[k];
        cv[0] = in_n[N];
        for (int k = 0; k < N; k++) cv[k+1] = cv[k] - comb[k];
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int k = 0; k < N; k++) begin integ[k] <= '0; comb[k] <= '0; end
            ph <= '0; out_valid <= 1'b0; y <= '0;
        end else begin
            out_valid <= 1'b0;
            if (in_valid) begin
                for (int k = 0; k < N; k++) integ[k] <= in_n[k+1];
                if (ph == R - 1) begin
                    ph <= '0;
                    for (int k = 0; k < N; k++) comb[k] <= cv[k];
                    y <= cv[N];
                    out_valid <= 1'b1;
                end else ph <= ph + 1'b1;
            end
        end
    end
endmodule
