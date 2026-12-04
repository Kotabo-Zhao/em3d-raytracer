// fft_tw_rom.svh — 由 hw/gen_rom.py 从 em3d_cli fx-vectors 导出的 fft_tw.vec 生成 (N = 64, s16.15, W_N^k = e^(-j2πk/N)), 不要手改
localparam int FFT_TW_N = 64;
function automatic logic signed [15:0] tw_re(input int k);
    case (k)
        0: return 16'sd32767;
        1: return 16'sd32610;
        2: return 16'sd32138;
        3: return 16'sd31357;
        4: return 16'sd30274;
        5: return 16'sd28899;
        6: return 16'sd27246;
        7: return 16'sd25330;
        8: return 16'sd23170;
        9: return 16'sd20788;
        10: return 16'sd18205;
        11: return 16'sd15447;
        12: return 16'sd12540;
        13: return 16'sd9512;
        14: return 16'sd6393;
        15: return 16'sd3212;
        16: return 16'sd0;
        17: return -16'sd3212;
        18: return -16'sd6393;
        19: return -16'sd9512;
        20: return -16'sd12540;
        21: return -16'sd15447;
        22: return -16'sd18205;
        23: return -16'sd20788;
        24: return -16'sd23170;
        25: return -16'sd25330;
        26: return -16'sd27246;
        27: return -16'sd28899;
        28: return -16'sd30274;
        29: return -16'sd31357;
        30: return -16'sd32138;
        31: return -16'sd32610;
        default: return 16'sd0;
    endcase
endfunction
function automatic logic signed [15:0] tw_im(input int k);
    case (k)
        0: return 16'sd0;
        1: return -16'sd3212;
        2: return -16'sd6393;
        3: return -16'sd9512;
        4: return -16'sd12540;
        5: return -16'sd15447;
        6: return -16'sd18205;
        7: return -16'sd20788;
        8: return -16'sd23170;
        9: return -16'sd25330;
        10: return -16'sd27246;
        11: return -16'sd28899;
        12: return -16'sd30274;
        13: return -16'sd31357;
        14: return -16'sd32138;
        15: return -16'sd32610;
        16: return -16'sd32768;
        17: return -16'sd32610;
        18: return -16'sd32138;
        19: return -16'sd31357;
        20: return -16'sd30274;
        21: return -16'sd28899;
        22: return -16'sd27246;
        23: return -16'sd25330;
        24: return -16'sd23170;
        25: return -16'sd20788;
        26: return -16'sd18205;
        27: return -16'sd15447;
        28: return -16'sd12540;
        29: return -16'sd9512;
        30: return -16'sd6393;
        31: return -16'sd3212;
        default: return 16'sd0;
    endcase
endfunction
