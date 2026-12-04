// crc24a_serial.sv — TS 38.212 §5.1 CRC24A, 1 比特/周期 (MSB 先入), 寄存器初值 0, 不反转
// g(D) = D^24+D^23+D^18+D^17+D^14+D^11+D^10+D^7+D^6+D^5+D^4+D^3+D+1 (0x1864CFB, 去掉最高位 0x864CFB)
// 黄金模型: src/core/nr_tx.c nr_crc24a; 向量: em3d_cli fx-vectors --module crc
`timescale 1ns/1ps
module crc24a_serial (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        clr,        // 新 TB 开始前清零
    input  logic        in_valid,
    input  logic        in_bit,
    output logic [23:0] crc
);
    localparam logic [23:0] POLY = 24'h864CFB;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)        crc <= '0;
        else if (clr)      crc <= '0;
        else if (in_valid) crc <= {crc[22:0], 1'b0} ^ ((crc[23] ^ in_bit) ? POLY : 24'h0);
    end
endmodule
