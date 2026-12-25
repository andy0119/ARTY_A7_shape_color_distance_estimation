`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// report : 依文字樣板 (report_tpl.vh，由 tools/gen_tables.py 產生) 把數值
//          轉成 ASCII 由 UART 送出；也負責傾印 160x120 快照和錄下來的相機訊號 (sig_probe)
//
//   樣板項目 14 bit: [13:11]=型別 0 字元 / 1 十進位數字 / 2 十六進位數字 / 3 結束
//                                   4 欄位值直接當 ASCII 字元
//                    字元:  [7:0] = ASCII
//                    欄位:  [10:4] = 欄位編號, [3:0] = 位數 (0 = 個位)
//   量測報告分成 T_STAT_R .. T_STAT_Y 四個樣板 (每色一行)，依序連續送出
// ---------------------------------------------------------------------------
module report #(
    parameter integer NF = 96            // 欄位數 (每欄 20 bit，最多 128)
)(
    input  wire           clk,
    input  wire           rst,
    input  wire [NF*20-1:0] fields,
    input  wire           req_stat,
    input  wire           req_info,
    input  wire           req_boot,
    input  wire           req_img,
    input  wire           req_wav,
    output reg  [14:0]    img_addr,         // 快照 / 相機訊號共用位址
    input  wire [7:0]     img_data,
    input  wire [7:0]     wav_data,
    output reg            tx_valid,
    output reg  [7:0]     tx_data,
    input  wire           tx_busy
);
    `include "report_tpl.vh"

    localparam [3:0] S_IDLE = 4'd0, S_LOAD = 4'd1, S_CINIT = 4'd2, S_CONV = 4'd3,
                     S_CSTORE = 4'd4, S_TPL = 4'd5, S_WAIT = 4'd6, S_IMG_A = 4'd7,
                     S_IMG_W1 = 4'd8, S_IMG_W2 = 4'd9, S_IMG_NX = 4'd10,
                     S_PREP = 4'd11, S_PREP2 = 4'd12;
    // 每個樣板項目: S_PREP 讀樣板 -> S_PREP2 從 NF 個欄位中選出 -> S_TPL 送出 (切短時序路徑)

    reg [3:0]  st, ret;
    reg [3:0]  cur_t;
    reg [7:0]  ti;
    reg [6:0]  fi;
    reg [4:0]  bi;
    reg [19:0] bin_sh;
    reg [23:0] bcd_sh;
    reg        p_stat, p_info, p_boot, p_img, p_wav;
    reg        is_wav;               // 正在送的是相機訊號

    reg [19:0] raw [0:NF-1];
    reg [23:0] bcd [0:NF-1];

    integer k;

    function [23:0] add3;
        input [23:0] v;
        integer j;
        begin
            for (j = 0; j < 6; j = j + 1)
                add3[j*4 +: 4] = (v[j*4 +: 4] >= 4'd5) ? v[j*4 +: 4] + 4'd3 : v[j*4 +: 4];
        end
    endfunction

    reg  [13:0] e;
    reg  [23:0] e_bcd;
    reg  [19:0] e_raw;
    wire [3:0]  e_p   = e[3:0];
    wire [3:0]  e_dig = e_bcd >> {e_p, 2'b00};
    wire [3:0]  e_hex = e_raw >> {e_p, 2'b00};
    wire [7:0]  e_hc  = (e_hex < 4'd10) ? (8'h30 + e_hex) : (8'h37 + e_hex);
    wire [19:0] fi_raw = raw[fi];

    always @(posedge clk) begin
        if (rst) begin
            st <= S_IDLE; ret <= S_IDLE; cur_t <= 4'd0; ti <= 8'd0; fi <= 7'd0; bi <= 5'd0;
            bin_sh <= 20'd0; bcd_sh <= 24'd0;
            p_stat <= 1'b0; p_info <= 1'b0; p_boot <= 1'b0; p_img <= 1'b0; p_wav <= 1'b0; is_wav <= 1'b0;
            img_addr <= 15'd0; tx_valid <= 1'b0; tx_data <= 8'h00;
            e <= 14'd0; e_bcd <= 24'd0; e_raw <= 20'd0;
        end else begin
            if (req_stat) p_stat <= 1'b1;
            if (req_info) p_info <= 1'b1;
            if (req_boot) begin p_boot <= 1'b1; p_info <= 1'b1; end
            if (req_img)  p_img  <= 1'b1;
            if (req_wav)  p_wav  <= 1'b1;

            case (st)
                S_IDLE: begin
                    if (p_img) begin
                        p_img <= 1'b0; cur_t <= T_IMGHDR; st <= S_LOAD;
                    end else if (p_wav) begin
                        p_wav <= 1'b0; cur_t <= T_WAVHDR; st <= S_LOAD;
                    end else if (p_boot) begin
                        p_boot <= 1'b0; cur_t <= T_BOOT; st <= S_LOAD;
                    end else if (p_info) begin
                        p_info <= 1'b0; cur_t <= T_INFO; st <= S_LOAD;
                    end else if (p_stat) begin
                        p_stat <= 1'b0; cur_t <= T_STAT_R; st <= S_LOAD;
                    end
                end
                S_LOAD: begin
                    for (k = 0; k < NF; k = k + 1) raw[k] <= fields[k*20 +: 20];
                    fi <= 7'd0;
                    st <= S_CINIT;
                end
                S_CINIT: begin
                    bin_sh <= (fi_raw > 20'd999999) ? 20'd999999 : fi_raw;
                    bcd_sh <= 24'd0;
                    bi <= 5'd0;
                    st <= S_CONV;
                end
                S_CONV: begin
                    {bcd_sh, bin_sh} <= {add3(bcd_sh), bin_sh} << 1;
                    if (bi == 5'd19) st <= S_CSTORE;
                    else bi <= bi + 5'd1;
                end
                S_CSTORE: begin
                    bcd[fi] <= bcd_sh;
                    if (fi == NF - 1) begin ti <= 8'd0; st <= S_PREP; end
                    else begin fi <= fi + 7'd1; st <= S_CINIT; end
                end
                S_PREP: begin
                    e  <= tpl_rom(cur_t, ti);
                    st <= S_PREP2;
                end
                S_PREP2: begin
                    e_bcd <= bcd[e[10:4]];
                    e_raw <= raw[e[10:4]];
                    st    <= S_TPL;
                end
                S_TPL: begin
                    case (e[13:11])
                        3'd0: begin tx_data <= e[7:0];        tx_valid <= 1'b1; ti <= ti + 8'd1; ret <= S_PREP; st <= S_WAIT; end
                        3'd1: begin tx_data <= 8'h30 + e_dig; tx_valid <= 1'b1; ti <= ti + 8'd1; ret <= S_PREP; st <= S_WAIT; end
                        3'd2: begin tx_data <= e_hc;          tx_valid <= 1'b1; ti <= ti + 8'd1; ret <= S_PREP; st <= S_WAIT; end
                        3'd4: begin tx_data <= e_raw[7:0];    tx_valid <= 1'b1; ti <= ti + 8'd1; ret <= S_PREP; st <= S_WAIT; end
                        default: begin
                            if (cur_t == T_IMGHDR || cur_t == T_WAVHDR) begin
                                img_addr <= 15'd0; is_wav <= (cur_t == T_WAVHDR); st <= S_IMG_A;
                            end
                            else if (cur_t == T_STAT_R || cur_t == T_STAT_G || cur_t == T_STAT_B) begin
                                cur_t <= cur_t + 4'd1; ti <= 8'd0; st <= S_PREP;   // 下一色的那一行
                            end
                            else st <= S_IDLE;
                        end
                    endcase
                end
                S_WAIT: begin
                    tx_valid <= 1'b0;
                    if (!tx_valid && !tx_busy) st <= ret;
                end
                S_IMG_A:  st <= S_IMG_W1;
                S_IMG_W1: st <= S_IMG_W2;
                S_IMG_W2: begin
                    tx_data <= is_wav ? wav_data : img_data; tx_valid <= 1'b1; ret <= S_IMG_NX; st <= S_WAIT;
                end
                S_IMG_NX: begin
                    if (img_addr == (is_wav ? 15'd4095 : 15'd19199)) begin
                        cur_t <= T_IMGEND; ti <= 8'd0; st <= S_PREP;
                    end else begin
                        img_addr <= img_addr + 15'd1; st <= S_IMG_A;
                    end
                end
                default: st <= S_IDLE;
            endcase
        end
    end
endmodule
