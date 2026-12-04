// fft_tw_rom.svh — 由 hw/gen_rom.py 从 em3d_cli fx-vectors 导出的 fft_tw.vec 生成 (N = 64, s16.15, W_N^k = e^(-j2πk/N)), 不要手改
localparam int FFT_TW_N = 64;
function automatic signed [15:0] tw_re(input integer k);
    begin
    case (k)
        0: tw_re = 16'sd32767;
        1: tw_re = 16'sd32610;
        2: tw_re = 16'sd32138;
        3: tw_re = 16'sd31357;
        4: tw_re = 16'sd30274;
        5: tw_re = 16'sd28899;
        6: tw_re = 16'sd27246;
        7: tw_re = 16'sd25330;
        8: tw_re = 16'sd23170;
        9: tw_re = 16'sd20788;
        10: tw_re = 16'sd18205;
        11: tw_re = 16'sd15447;
        12: tw_re = 16'sd12540;
        13: tw_re = 16'sd9512;
        14: tw_re = 16'sd6393;
        15: tw_re = 16'sd3212;
        16: tw_re = 16'sd0;
        17: tw_re = -16'sd3212;
        18: tw_re = -16'sd6393;
        19: tw_re = -16'sd9512;
        20: tw_re = -16'sd12540;
        21: tw_re = -16'sd15447;
        22: tw_re = -16'sd18205;
        23: tw_re = -16'sd20788;
        24: tw_re = -16'sd23170;
        25: tw_re = -16'sd25330;
        26: tw_re = -16'sd27246;
        27: tw_re = -16'sd28899;
        28: tw_re = -16'sd30274;
        29: tw_re = -16'sd31357;
        30: tw_re = -16'sd32138;
        31: tw_re = -16'sd32610;
        default: tw_re = 16'sd0;
    endcase
    end
endfunction
function automatic signed [15:0] tw_im(input integer k);
    begin
    case (k)
        0: tw_im = 16'sd0;
        1: tw_im = -16'sd3212;
        2: tw_im = -16'sd6393;
        3: tw_im = -16'sd9512;
        4: tw_im = -16'sd12540;
        5: tw_im = -16'sd15447;
        6: tw_im = -16'sd18205;
        7: tw_im = -16'sd20788;
        8: tw_im = -16'sd23170;
        9: tw_im = -16'sd25330;
        10: tw_im = -16'sd27246;
        11: tw_im = -16'sd28899;
        12: tw_im = -16'sd30274;
        13: tw_im = -16'sd31357;
        14: tw_im = -16'sd32138;
        15: tw_im = -16'sd32610;
        16: tw_im = -16'sd32768;
        17: tw_im = -16'sd32610;
        18: tw_im = -16'sd32138;
        19: tw_im = -16'sd31357;
        20: tw_im = -16'sd30274;
        21: tw_im = -16'sd28899;
        22: tw_im = -16'sd27246;
        23: tw_im = -16'sd25330;
        24: tw_im = -16'sd23170;
        25: tw_im = -16'sd20788;
        26: tw_im = -16'sd18205;
        27: tw_im = -16'sd15447;
        28: tw_im = -16'sd12540;
        29: tw_im = -16'sd9512;
        30: tw_im = -16'sd6393;
        31: tw_im = -16'sd3212;
        default: tw_im = 16'sd0;
    endcase
    end
endfunction
