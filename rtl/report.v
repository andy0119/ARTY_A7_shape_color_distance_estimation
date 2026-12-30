`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// report : 依文字樣板 (report_tpl.vh，由 tools/gen_tables.py 產生) 把數值
//          轉成 ASCII 由 UART 送出；也負責傾印 160x120 快照和錄下來的相機訊號 (sig_probe)
//
//   樣板項目 14 bit: [13:11]=型別 0 字元 / 1 十進位數字 / 2 十六進位數字 / 3 結束
//                                   4 欄位值直接當 ASCII 字元 (0 = 不送)
//                    字元:  [7:0] = ASCII
//                    欄位:  [8:4] = 欄位編號, [3:0] = 位數 (0 = 個位)
//   欄位 0~9 是正在印的物體，16 起是系統資訊 (sys)
//
//   s_* 是物體清單 (依顏色、編號的順序，s_start 之後一次一個)，先存起來再印。正在印的時候來的新清單不收，
//   印出來的才會是同一張影像。每種顏色一行: 1~3 號一定印，沒有物體時形狀是 '-'；4 號以後有物體才印
// ---------------------------------------------------------------------------
module report #(
    parameter integer NSYS = 15          // 系統欄位數 (每欄 20 bit，最多 16)
)(
    input  wire           clk,
    input  wire           rst,
    input  wire           s_busy,        // 清單正在送
    input  wire           s_start,
    input  wire           s_v,
    input  wire [7:0]     s_a,           // {顏色, 編號}
    input  wire [7:0]     s_shape,
    input  wire [19:0]    s_dist,
    input  wire [10:0]    s_w, s_h, s_cx, s_cy,
    input  wire [19:0]    s_cnt,
    input  wire [NSYS*20-1:0] sys,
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
                     S_PREP = 4'd11, S_PREP2 = 4'd12, S_OBJ = 4'd13, S_OBJ2 = 4'd14;
    // 每個樣板項目: S_PREP 讀樣板 -> S_PREP2 讀出欄位 -> S_TPL 送出 (切短時序路徑)

    reg [3:0]  st, ret;
    reg [3:0]  cur_t;
    reg [7:0]  ti;
    reg [4:0]  fi;
    reg [4:0]  bi;
    reg [19:0] bin_sh;
    reg [23:0] bcd_sh;
    reg        p_stat, p_info, p_boot, p_img, p_wav;
    reg        is_wav;               // 正在送的是相機訊號
    reg        stat;                 // 正在印物體

    // ---------------- 物體清單
    (* ram_style = "distributed" *) reg [99:0] lst [0:63];
    reg         take;                // 這一份清單要收
    reg  [6:0]  cnt;                 // 有幾個物體
    reg  [6:0]  k;                   // 下一個要印的
    reg  [1:0]  c;                   // 正在印哪一行
    reg  [5:0]  id;                  // 1~3 號 (從 0 算)
    wire [99:0] lq = lst[k[5:0]];
    wire        mine = (k < cnt) && (lq[99:98] == c);        // 清單的下一個是這種顏色
    wire        here = mine && (id >= 6'd3 || lq[97:92] == id);
    reg         emp;                 // 印空的
    reg  [99:0] ob;                  // 正在印的物體
    wire [5:0]  num  = emp ? id : ob[97:92];
    wire [6:0]  num1 = {1'b0, num} + 7'd1;
    wire [2:0]  ten  = (num1 >= 7'd60) ? 3'd6 : (num1 >= 7'd50) ? 3'd5 : (num1 >= 7'd40) ? 3'd4 : (num1 >= 7'd30) ? 3'd3 :
                       (num1 >= 7'd20) ? 3'd2 : (num1 >= 7'd10) ? 3'd1 : 3'd0;
    wire [6:0]  one  = num1 - {1'b0, ten, 3'd0} - {3'd0, ten, 1'b0};
    wire [7:0]  let  = (c == 2'd0) ? "R" : (c == 2'd1) ? "G" : (c == 2'd2) ? "B" : "Y";
    always @(posedge clk) if (s_v && take) lst[cnt[5:0]] <= {s_a, s_shape, s_dist, s_w, s_h, s_cx, s_cy, s_cnt};

    // ---------------- 欄位: 先全部轉成 BCD 存起來 (物體 10 個、系統資訊 15 個)
    (* ram_style = "distributed" *) reg [19:0] raw [0:31];
    (* ram_style = "distributed" *) reg [23:0] bcd [0:31];
    wire [19:0] sys_q = sys[fi[3:0]*20 +: 20];
    reg  [19:0] fval;
    always @(*) begin
        if (fi[4]) fval = sys_q;
        else case (fi[3:0])
            4'd0: fval = emp ? 20'd0 : ob[83:64];
            4'd1: fval = emp ? 20'd0 : {9'd0, ob[63:53]};
            4'd2: fval = emp ? 20'd0 : {9'd0, ob[52:42]};
            4'd3: fval = emp ? 20'd0 : {9'd0, ob[41:31]};
            4'd4: fval = emp ? 20'd0 : {9'd0, ob[30:20]};
            4'd5: fval = emp ? 20'd0 : ob[19:0];
            4'd6: fval = {12'd0, emp ? "-" : ob[91:84]};
            4'd7: fval = {12'd0, let};
            4'd8: fval = (ten == 3'd0) ? 20'd0 : {12'd0, 5'b00110, ten};
            default: fval = {12'd0, 4'h3, one[3:0]};
        endcase
    end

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
    reg  [19:0] fv;
    wire [3:0]  e_p   = e[3:0];
    wire [3:0]  e_dig = e_bcd >> {e_p, 2'b00};
    wire [3:0]  e_hex = e_raw >> {e_p, 2'b00};
    wire [7:0]  e_hc  = (e_hex < 4'd10) ? (8'h30 + e_hex) : (8'h37 + e_hex);
    always @(posedge clk) if (st == S_CSTORE) begin raw[fi] <= fv; bcd[fi] <= bcd_sh; end

    always @(posedge clk) begin
        if (rst) begin
            st <= S_IDLE; ret <= S_IDLE; cur_t <= 4'd0; ti <= 8'd0; fi <= 5'd0; bi <= 5'd0;
            bin_sh <= 20'd0; bcd_sh <= 24'd0; fv <= 20'd0;
            p_stat <= 1'b0; p_info <= 1'b0; p_boot <= 1'b0; p_img <= 1'b0; p_wav <= 1'b0; is_wav <= 1'b0;
            img_addr <= 15'd0; tx_valid <= 1'b0; tx_data <= 8'h00;
            e <= 14'd0; e_bcd <= 24'd0; e_raw <= 20'd0;
            stat <= 1'b0; take <= 1'b0; cnt <= 7'd0; k <= 7'd0; c <= 2'd0; id <= 6'd0; emp <= 1'b1; ob <= 100'd0;
        end else begin
            if (s_start) begin take <= !stat; if (!stat) cnt <= 7'd0; end
            else if (s_v && take) cnt <= cnt + 7'd1;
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
                    end else if (p_stat && !s_busy && !s_start) begin                   // 清單正在更新就等它
                        p_stat <= 1'b0; stat <= 1'b1; k <= 7'd0; c <= 2'd0; id <= 6'd0; st <= S_OBJ;
                    end
                end
                // ---------------- 找這一行的下一個物體 (編號 1~3 沒有物體也要印)，沒有了就換行
                S_OBJ: begin
                    ob <= lq; emp <= !here; st <= S_OBJ2;
                    cur_t <= (here || id < 6'd3) ? ((id == 6'd0) ? T_OBJ : T_SEP) : T_EOL;
                    if (here) k <= k + 7'd1;
                end
                S_OBJ2: st <= S_LOAD;                                                   // 等編號轉成兩個字
                S_LOAD: begin fi <= (cur_t == T_INFO) ? 5'd16 : 5'd0; st <= S_CINIT; end
                S_CINIT: begin
                    fv <= fval;
                    bin_sh <= (fval > 20'd999999) ? 20'd999999 : fval;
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
                    if (fi == 5'd9 || fi == 5'd15 + NSYS) begin ti <= 8'd0; st <= S_PREP; end
                    else begin fi <= fi + 5'd1; st <= S_CINIT; end
                end
                S_PREP: begin
                    e  <= tpl_rom(cur_t, ti);
                    st <= S_PREP2;
                end
                S_PREP2: begin
                    e_bcd <= bcd[e[8:4]];
                    e_raw <= raw[e[8:4]];
                    st    <= S_TPL;
                end
                S_TPL: begin
                    ti <= ti + 8'd1; ret <= S_PREP;
                    case (e[13:11])
                        3'd0: begin tx_data <= e[7:0];        tx_valid <= 1'b1; st <= S_WAIT; end
                        3'd1: begin tx_data <= 8'h30 + e_dig; tx_valid <= 1'b1; st <= S_WAIT; end
                        3'd2: begin tx_data <= e_hc;          tx_valid <= 1'b1; st <= S_WAIT; end
                        3'd4: if (e_raw[7:0] == 8'd0) st <= S_PREP;
                              else begin tx_data <= e_raw[7:0]; tx_valid <= 1'b1; st <= S_WAIT; end
                        default: begin
                            ti <= 8'd0;
                            if (cur_t == T_IMGHDR || cur_t == T_WAVHDR) begin
                                img_addr <= 15'd0; is_wav <= (cur_t == T_WAVHDR); st <= S_IMG_A;
                            end
                            else if (cur_t == T_SEP) begin cur_t <= T_OBJ; st <= S_PREP; end
                            else if (cur_t == T_OBJ) begin if (id != 6'd3) id <= id + 6'd1; st <= S_OBJ; end      // 3 = 1~3 號都印過了
                            else if (cur_t == T_EOL) begin
                                c <= c + 2'd1; id <= 6'd0; st <= S_OBJ;                                         // 下一色的那一行
                                if (c == 2'd3) begin stat <= 1'b0; st <= S_IDLE; end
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
