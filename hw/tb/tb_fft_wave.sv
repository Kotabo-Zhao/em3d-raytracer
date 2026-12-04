// tb_fft_wave.sv — 给动画引擎出 VCD 波形 (P10): 用 em3d 导出的 fft_in.vec 驱动 R2SDF FFT, 一帧数据 + 2N 个 0 冲刷
//   iverilog -g2012 -DVEC=\"<dir>/fft_in.vec\" -Ihw/rtl hw/rtl/fft_r2sdf.sv hw/tb/tb_fft_wave.sv; vvp a.out +vcd=<out.vcd>
//   em3d_cli anim vcd <out.vcd> --clk clk --filter dut. --signed in_re,in_im,out_re,out_im  (hw/wave_anim.py 自动完成并核对)
`timescale 1ns/1ps
module tb_fft_wave;
    localparam int N = 64;
    logic clk = 0, rst_n = 0, in_valid = 0;
    logic signed [15:0] in_re = 0, in_im = 0;
    wire out_valid; wire signed [15:0] out_re, out_im;
    logic [15:0] mem [0:2*N-1];
    fft_r2sdf #(.N(N)) dut (.*);
    always #5 clk = ~clk;
    string vcd;
    initial begin
        if (!$value$plusargs("vcd=%s", vcd)) vcd = "fft.vcd";
        $readmemh(`VEC, mem);
        $dumpfile(vcd); $dumpvars(0, dut);
        repeat (2) @(posedge clk);
        rst_n = 1;
        @(posedge clk);
        for (int i = 0; i < 3 * N; i++) begin   // 一帧 + 2N 个 0: 每级输出寄存器也只在 in_valid 时前进, 总时延 N-1+log2N 个样点
            // 激励在下降沿改, 上升沿采样时已稳定
            @(negedge clk);
            in_valid = 1;
            if (i < N) begin in_re = mem[2*i]; in_im = mem[2*i+1]; end else begin in_re = 0; in_im = 0; end
        end
        @(negedge clk) in_valid = 0;
        repeat (4) @(posedge clk);
        $finish;
    end
endmodule
