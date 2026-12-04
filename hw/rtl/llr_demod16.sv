// llr_demod16.sv — 16QAM max-log LLR (38.211 Gray 映射, 逐轴分段线性), 1 RE/周期, 时延 2 周期
//   b0/b1 = I/Q 符号位:  |y| <= 2a ? 4a·y : 8a·(y - sgn(y)·a)
//   b2/b3 = I/Q 幅度位:  4a·(2a - |y|)
//   LLR = (metric·GAIN + 2^(SHIFT-1)) >>> SHIFT, 对称饱和 ±(2^(LLR_BITS-1)-1)
// 黄金模型: src/core/fxp.c fxb_llr_demod (qm=4); 向量: em3d_cli fx-vectors --module llr (a_raw/gain/shift 见向量头)
`timescale 1ns/1ps
module llr_demod16 #(
    parameter int A        = 1295,   // a = 1/√10 的 s16.12 量化值
    parameter int GAIN     = 5,
    parameter int SHIFT    = 20,
    parameter int LLR_BITS = 8
) (
    input  logic                       clk,
    input  logic                       rst_n,
    input  logic                       in_valid,
    input  logic signed [15:0]         yi,
    input  logic signed [15:0]         yq,
    output logic                       out_valid,
    output logic [4*LLR_BITS-1:0]      llr          // llr[k*LLR_BITS +: LLR_BITS] = b_k: {sign I, sign Q, amp I, amp Q} (38.211 比特序)
);
    localparam logic signed [47:0] A48  = 48'(A);
    localparam logic signed [47:0] MAXL = (48'sd1 <<< (LLR_BITS - 1)) - 48'sd1;
    logic signed [47:0] m_sign [2], m_amp [2];
    logic v1;

    function automatic logic signed [47:0] metric_sign(input logic signed [15:0] y);
        logic signed [47:0] v, av;
        v  = 48'(y);
        av = (v < 0) ? -v : v;
        if (av <= 2 * A48) return 4 * A48 * v;
        else               return 8 * A48 * (v - ((v < 0) ? -A48 : A48));
    endfunction
    function automatic logic signed [47:0] metric_amp(input logic signed [15:0] y);
        logic signed [47:0] v, av;
        v  = 48'(y);
        av = (v < 0) ? -v : v;
        return 4 * A48 * (2 * A48 - av);
    endfunction
    function automatic logic signed [LLR_BITS-1:0] scale_sat(input logic signed [47:0] m);
        logic signed [47:0] t;
        t = (m * GAIN + (48'sd1 <<< (SHIFT - 1))) >>> SHIFT;
        if (t > MAXL)       return LLR_BITS'(MAXL);
        else if (t < -MAXL) return LLR_BITS'(-MAXL);
        else                return LLR_BITS'(t);
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin v1 <= 1'b0; out_valid <= 1'b0; end
        else begin v1 <= in_valid; out_valid <= v1; end
    end
    always_ff @(posedge clk) begin
        m_sign[0] <= metric_sign(yi); m_sign[1] <= metric_sign(yq);
        m_amp[0]  <= metric_amp(yi);  m_amp[1]  <= metric_amp(yq);
        llr <= {scale_sat(m_amp[1]), scale_sat(m_amp[0]), scale_sat(m_sign[1]), scale_sat(m_sign[0])};
    end
endmodule
