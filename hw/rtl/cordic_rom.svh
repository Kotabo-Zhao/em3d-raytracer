// cordic_rom.svh — 由 hw/gen_rom.py 从 em3d_cli fx-vectors 导出的 cordic_rom.vec 生成, 不要手改
// x0 = round(2^(out_bits-2+G)/K), atan[i] = round(atan(2^-i)/(2π)·2^32)
localparam int CORDIC_ITERS = 16;
localparam logic signed [23:0] CORDIC_X0 = 24'sd159188;
function automatic logic signed [32:0] cordic_atan(input int i);
    case (i)
        0: return 33'sd536870912;
        1: return 33'sd316933406;
        2: return 33'sd167458907;
        3: return 33'sd85004756;
        4: return 33'sd42667331;
        5: return 33'sd21354465;
        6: return 33'sd10679838;
        7: return 33'sd5340245;
        8: return 33'sd2670163;
        9: return 33'sd1335087;
        10: return 33'sd667544;
        11: return 33'sd333772;
        12: return 33'sd166886;
        13: return 33'sd83443;
        14: return 33'sd41722;
        15: return 33'sd20861;
        default: return 33'sd0;
    endcase
endfunction
