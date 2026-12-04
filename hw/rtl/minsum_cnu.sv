// minsum_cnu.sv — 分层 offset min-sum 校验节点单元 (CNU), AXI-Stream valid/ready
// 输入: 一拍 DC 个 v2c LLR (W 位二补码); 输出: DC 个 c2v 消息
//   c2v_i = sign(prod_{j!=i} L_j) * max(min_{j!=i} |L_j| - BETA, 0)
// 黄金模型: src/core/fxp.c fxb_cnu_minsum; 向量: em3d_cli fx-vectors --module cnu (deg=8 offset=1 q=6)
// 只需 min1 / min2 / min1 的位置 / 总符号, 这是硬件省面积的关键 (压缩存储)。
`timescale 1ns/1ps
module minsum_cnu #(
    parameter int DC   = 8,   // 校验节点度 (行重); 向量 deg=8
    parameter int W    = 6,   // LLR 位宽
    parameter int BETA = 1    // offset (LSB)
) (
    input  logic              clk,
    input  logic              rst_n,
    input  logic [DC*W-1:0]   s_tdata,    // 打包 {L_{DC-1}, ..., L_0}
    input  logic              s_tvalid,
    output logic              s_tready,
    output logic [DC*W-1:0]   m_tdata,
    output logic              m_tvalid,
    input  logic              m_tready
);
    localparam int MW = W - 1;                  // 幅度位宽
    localparam logic [MW-1:0] MAXM = '1;        // 2^(W-1)-1, -2^(W-1) 饱和到它

    logic [MW-1:0] mag [DC];
    logic          sgn [DC];
    logic [MW-1:0] min1, min2;
    logic [$clog2(DC)-1:0] idx1;
    logic          sgn_all;
    logic [DC*W-1:0] c2v;

    always_comb begin
        min1 = MAXM; min2 = MAXM; idx1 = '0; sgn_all = 1'b0;
        for (int i = 0; i < DC; i++) begin
            logic signed [W-1:0] l;
            l      = s_tdata[i*W +: W];
            sgn[i] = l[W-1];
            if (l == {1'b1, {MW{1'b0}}}) mag[i] = MAXM;           // -2^(W-1) 取绝对值会溢出
            else                         mag[i] = l[W-1] ? MW'(-l) : l[MW-1:0];
            sgn_all ^= sgn[i];
            if (mag[i] < min1) begin
                min2 = min1; min1 = mag[i]; idx1 = i[$clog2(DC)-1:0];
            end else if (mag[i] < min2) begin
                min2 = mag[i];
            end
        end
        for (int i = 0; i < DC; i++) begin
            logic [MW-1:0] m;
            logic signed [W-1:0] v;
            m = (i[$clog2(DC)-1:0] == idx1) ? min2 : min1;
            m = (m > MW'(BETA)) ? m - MW'(BETA) : '0;
            v = {1'b0, m};
            c2v[i*W +: W] = (sgn_all ^ sgn[i]) ? -v : v;
        end
    end

    assign s_tready = !m_tvalid || m_tready;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)                    m_tvalid <= 1'b0;
        else if (s_tready)             m_tvalid <= s_tvalid;
    end
    always_ff @(posedge clk) if (s_tready && s_tvalid) m_tdata <= c2v;
endmodule
