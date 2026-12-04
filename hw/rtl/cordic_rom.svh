// cordic_rom.svh — 由 hw/gen_rom.py 从 em3d_cli fx-vectors 导出的 cordic_rom.vec 生成, 不要手改
// x0 = round(2^(out_bits-2+G)/K), atan[i] = round(atan(2^-i)/(2π)·2^32)
localparam int CORDIC_ITERS = 16;
localparam logic signed [23:0] CORDIC_X0 = 24'sd159188;
function automatic signed [32:0] cordic_atan(input integer i);
    begin
    case (i)
        0: cordic_atan = 33'sd536870912;
        1: cordic_atan = 33'sd316933406;
        2: cordic_atan = 33'sd167458907;
        3: cordic_atan = 33'sd85004756;
        4: cordic_atan = 33'sd42667331;
        5: cordic_atan = 33'sd21354465;
        6: cordic_atan = 33'sd10679838;
        7: cordic_atan = 33'sd5340245;
        8: cordic_atan = 33'sd2670163;
        9: cordic_atan = 33'sd1335087;
        10: cordic_atan = 33'sd667544;
        11: cordic_atan = 33'sd333772;
        12: cordic_atan = 33'sd166886;
        13: cordic_atan = 33'sd83443;
        14: cordic_atan = 33'sd41722;
        15: cordic_atan = 33'sd20861;
        default: cordic_atan = 33'sd0;
    endcase
    end
endfunction
