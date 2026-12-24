`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// ovl_prep : (系統時脈域) 準備 HDMI 疊圖資料，並以 toggle 交握送到像素時脈域
//
//   每個物體一組 OVW = 195 bit:
//     [0]        有效
//     [11:1]     xmin     [22:12] xmax     [33:23] ymin     [44:34] ymax
//     [55:45]    標籤 X   [66:56] 標籤 Y
//     [194:67]   16 格文字，每格 16x16，例如「紅_正方形_距離34.6cm」(空白格不畫)
//                每格 8 bit: < 0x80 為 ASCII (8x8 放大 2 倍)，0x80+n 為中文字 n
//                (中文字表見 tools/gen_cjk_font.py: 0 紅 1 綠 2 藍 3 黃 4 正 5 方 6 形
//                 7 長 8 圓 9 三 10 角 11 未 12 知  13 距  14 離)
//   距離 (mm) 以循序 double-dabble 轉成 5 位 BCD，顯示成 cm 加一位小數
// ---------------------------------------------------------------------------
module ovl_prep #(
    parameter integer OVW  = 195,
    parameter integer NOBJ = 12,     // 物體數 (o = 顏色*NS + 第幾個)
    parameter integer NS   = 3
)(
    input  wire           clk,
    input  wire           rst,
    input  wire           hold,         // 1 = 資料還在更新，先不要送
    input  wire [NOBJ-1:0]    valid,
    input  wire [NOBJ*11-1:0] xmin, xmax, ymin, ymax,
    input  wire [NOBJ*8-1:0]  shape,
    input  wire [NOBJ*20-1:0] dist_mm,
    input  wire [NOBJ-1:0]    dist_valid,
    output reg  [NOBJ*OVW-1:0] ov,   // 送出後保持不變，直到收到 ack
    output reg            ov_tgl,
    input  wire           ack_tgl     // 來自像素域 (尚未同步)
);
    // ---------------- 距離 -> BCD (所有物體輪流)
    reg  [3:0]  ch;
    reg  [4:0]  it;
    reg  [16:0] bin;
    reg  [19:0] bcd;
    reg  [19:0] bcd_r [0:NOBJ-1];
    reg         busy;

    wire [19:0] dm = dist_mm[ch*20 +: 20];
    // 每個 BCD 位數 >= 5 先加 3，再左移
    wire [19:0] adj;
    genvar g;
    generate
        for (g = 0; g < 5; g = g + 1) begin : g_adj
            assign adj[g*4 +: 4] = (bcd[g*4 +: 4] >= 4'd5) ? bcd[g*4 +: 4] + 4'd3 : bcd[g*4 +: 4];
        end
    endgenerate

    always @(posedge clk) begin
        if (rst) begin
            ch <= 4'd0; it <= 5'd0; busy <= 1'b0; bin <= 17'd0; bcd <= 20'd0;
        end else if (!busy) begin
            bin  <= (dm > 20'd99999) ? 17'd99999 : dm[16:0];
            bcd  <= 20'd0;
            it   <= 5'd17;
            busy <= 1'b1;
        end else if (it != 5'd0) begin
            bcd <= {adj[18:0], bin[16]};
            bin <= {bin[15:0], 1'b0};
            it  <= it - 5'd1;
        end else begin
            bcd_r[ch] <= bcd;
            ch   <= (ch == NOBJ - 1) ? 4'd0 : ch + 4'd1;
            busy <= 1'b0;
        end
    end

    // ---------------- 組合每個物體的疊圖資料
    function [7:0] dig(input [3:0] v, input blank);
        dig = blank ? " " : ("0" + {4'd0, v});
    endfunction

    // 形狀字元 -> 三格中文
    function [23:0] shape_cjk(input [7:0] s);
        case (s)
            "S": shape_cjk = {8'h86, 8'h85, 8'h84};   // 正方形 (最低位元組是第一格)
            "R": shape_cjk = {8'h86, 8'h85, 8'h87};   // 長方形
            "C": shape_cjk = {" ",   8'h86, 8'h88};   // 圓形
            "T": shape_cjk = {8'h86, 8'h8A, 8'h89};   // 三角形
            "?": shape_cjk = {" ",   8'h8C, 8'h8B};   // 未知
            default: shape_cjk = {" ", " ", " "};
        endcase
    endfunction

    wire [NOBJ*OVW-1:0] ov_w;
    generate
        for (g = 0; g < NOBJ; g = g + 1) begin : g_obj
            localparam [7:0] CC = 8'h80 + g / NS;        // 顏色字
            wire [10:0] x0 = xmin[g*11 +: 11], x1 = xmax[g*11 +: 11];
            wire [10:0] y0 = ymin[g*11 +: 11], y1 = ymax[g*11 +: 11];
            wire [19:0] b  = bcd_r[g];
            wire        dv = dist_valid[g];
            wire        z4 = (b[19:16] == 4'd0);
            wire        z3 = z4 && (b[15:12] == 4'd0);
            wire        z2 = z3 && (b[11:8]  == 4'd0);
            // 標籤寬 256 (16 格 x 16)，高 16；放在外框上方，太靠上就放下方
            wire [10:0] lx = (x0 > 11'd384) ? 11'd384 : x0;
            wire [10:0] ly = (y0 >= 11'd18) ? y0 - 11'd18 :
                             (y1 > 11'd460) ? 11'd460 : y1 + 11'd3;
            // 文字靠左緊排，不留空格: 「紅_正方形_距離34.6cm」「綠_圓形_距離5.2cm」
            //   距離 8 格 (d4 d3 d2 d1 . d0 c m)，去掉前導 0 後往前移
            wire [1:0]  nb = z2 ? 2'd3 : z3 ? 2'd2 : z4 ? 2'd1 : 2'd0;
            wire [63:0] d8 = dv ? {"m", "c", dig(b[3:0], 1'b0), ".", dig(b[7:4], 1'b0),
                                   dig(b[11:8], 1'b0), dig(b[15:12], 1'b0), dig(b[19:16], 1'b0)}
                                : {8{" "}};
            wire [127:0] dw  = {{8{" "}}, d8} >> ({5'd0, nb} * 7'd8);
            wire [63:0] dsh = dw[63:0];
            wire [23:0] s3  = shape_cjk(shape[g*8 +: 8]);
            wire        two = (s3[23:16] == " ");          // 圓形、未知 只有 2 個字
            // 「顏色_形狀_距離xx.xcm」(空白格透明)
            wire [127:0] txt = two ? {{2{" "}}, dsh, 8'h8E, 8'h8D, "_", s3[15:0], "_", CC}
                                   : {dsh, 8'h8E, 8'h8D, "_", s3, "_", CC};   // 8D 距  8E 離
            assign ov_w[g*OVW +: OVW] = {txt, ly, lx, y1, y0, x1, x0, valid[g]};
        end
    endgenerate

    // ---------------- 交握: 送出 -> 等像素域在垂直遮沒期間拷貝完成 -> 再送下一筆
    (* ASYNC_REG = "TRUE" *) reg [2:0] ack_s = 3'b000;
    reg        wait_ack;
    reg [15:0] tick;
    always @(posedge clk) begin
        ack_s <= {ack_s[1:0], ack_tgl};
        if (rst) begin
            ov_tgl <= 1'b0; wait_ack <= 1'b0; tick <= 16'd0; ov <= {NOBJ*OVW{1'b0}};
        end else begin
            tick <= tick + 16'd1;
            if (wait_ack) begin
                if (ack_s[2] == ov_tgl) wait_ack <= 1'b0;
            end else if (tick[15] && !hold) begin
                ov       <= ov_w;
                ov_tgl   <= ~ov_tgl;
                wait_ack <= 1'b1;
                tick     <= 16'd0;
            end
        end
    end
endmodule
