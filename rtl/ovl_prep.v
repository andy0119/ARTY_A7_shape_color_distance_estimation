`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// ovl_prep : (系統時脈域) 準備 HDMI 疊圖資料，並以 toggle 交握送到像素時脈域
//
//   每個物體一組 OVW = 195 bit:
//     [0]        有效
//     [11:1]     xmin     [22:12] xmax     [33:23] ymin     [44:34] ymax
//     [55:45]    標籤 X   [66:56] 標籤 Y
//     [194:67]   16 格文字，每格 16x16，例如「紅_正方形_距離34.6cm」(空白格不畫)
//                認不出形狀的只寫「紅_未知」，不寫距離
//                每格 8 bit: < 0x80 為 ASCII (8x8 放大 2 倍)，0x80+n 為中文字 n
//                (中文字表見 tools/gen_cjk_font.py: 0 紅 1 綠 2 藍 3 黃 4 正 5 方 6 形
//                 7 長 8 圓 9 三 10 角 11 未 12 知  13 距  14 離)
//   一次處理一個物體: 距離 (mm) 轉 BCD (double-dabble，顯示成 cm 加一位小數) -> 組文字 -> 找標籤位置，
//   12 個都做完才送出去。最久約 9000 個時脈；途中 hold = 1 (資料要變了) 就重來
//
//   標籤位置: 物體的正上方、正下方 (先靠左對齊，再靠右對齊)，再往外一行 ... 共 16 個，依序檢查
//     第 1 輪: 不能碰到已經放好的標籤，也不能蓋到別的物體
//     第 2 輪: 只要求不碰到別的標籤
//     都不行才放在正上方。要換到順序比目前更前面的位置時，多要求 STAY 點的空隙，
//     物體微微晃動時標籤才不會來回跳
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
    localparam [10:0] GAP  = 11'd4;      // 標籤與其他東西的空隙 (輪廓線在物體外 2~3 點)
    localparam [10:0] STAY = 11'd8;
    localparam [2:0]  S_IDLE = 3'd0, S_LOAD = 3'd1, S_BCD = 3'd2, S_TEXT = 3'd3,
                      S_CAND = 3'd4, S_CHK  = 3'd5, S_PUT = 3'd6, S_NEXT = 3'd7;
    reg  [2:0]  st;
    reg  [3:0]  o;                       // 正在處理的物體

    // ---------------- 交握: 送出 -> 等像素域在垂直遮沒期間拷貝完成 -> 再做下一次
    (* ASYNC_REG = "TRUE" *) reg [2:0] ack_s = 3'b000;
    reg         wait_ack;
    reg  [15:0] tick;

    // ---------------- 目前的物體
    reg         v, dv;
    reg  [10:0] x0, x1, y0, y1;
    reg  [7:0]  shp;
    reg  [16:0] bin;
    reg  [19:0] bcd;
    reg  [4:0]  it;
    wire [19:0] dm = dist_mm[o*20 +: 20];
    wire [19:0] adj;                     // 每個 BCD 位數 >= 5 先加 3，再左移
    genvar g;
    generate
        for (g = 0; g < 5; g = g + 1) begin : g_adj
            assign adj[g*4 +: 4] = (bcd[g*4 +: 4] >= 4'd5) ? bcd[g*4 +: 4] + 4'd3 : bcd[g*4 +: 4];
        end
    endgenerate

    // ---------------- 文字: 靠左緊排，不留空格，例如「紅_正方形_距離34.6cm」「綠_圓形_距離5.2cm」
    function [7:0] dig(input [3:0] d); dig = 8'h30 + {4'd0, d}; endfunction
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
    //   距離 8 格 (d4 d3 d2 d1 . d0 c m)，去掉前導 0 後往前移
    wire         z4 = (bcd[19:16] == 4'd0), z3 = z4 && (bcd[15:12] == 4'd0), z2 = z3 && (bcd[11:8] == 4'd0);
    wire [1:0]   nb = z2 ? 2'd3 : z3 ? 2'd2 : z4 ? 2'd1 : 2'd0;
    wire [63:0]  d8 = dv ? {"m", "c", dig(bcd[3:0]), ".", dig(bcd[7:4]), dig(bcd[11:8]), dig(bcd[15:12]), dig(bcd[19:16])}
                         : {8{8'h20}};
    wire [127:0] dw = {{8{8'h20}}, d8} >> {nb, 3'd0};
    wire [23:0]  di = dv ? {8'h8E, 8'h8D, "_"} : {3{8'h20}};          // 「_距離」，沒有距離時不寫   8D 距  8E 離
    wire [23:0]  s3 = shape_cjk(shp);
    wire         two = (s3[23:16] == 8'h20);              // 圓形、未知 只有 2 個字
    reg  [1:0]   col;                                     // 顏色 = o / NS
    wire [7:0]   cc = {6'b1000_00, col};
    wire [4:0]   nch = (dv ? 5'd16 - {3'd0, nb} : 5'd5) - {4'd0, two};     // 幾格
    reg  [127:0] txt;
    reg  [8:0]   wid;                                     // 標籤寬 (點)

    // ---------------- 找位置
    reg  [4:0]  n;                       // [4] 第幾輪  [3:2] 第幾行  [1] 1 = 靠右對齊  [0] 1 = 下方
    reg  [4:0]  last [0:NOBJ-1];         // 上次用的位置
    reg  [4:0]  keep;                    // 這個物體上次用的位置
    wire [10:0] row = {5'd0, n[3:2], 4'd0} + {7'd0, n[3:2], 2'd0};         // 一行 20 點
    wire [10:0] up  = 11'd20 + row, dn = y1 + 11'd5 + row;
    wire [10:0] xl  = (x0 + {2'd0, wid} > 11'd640) ? 11'd640 - {2'd0, wid} : x0;
    wire [10:0] xr  = (x1 + 11'd1 > {2'd0, wid}) ? x1 + 11'd1 - {2'd0, wid} : 11'd0;
    reg  [10:0] lx, ly;
    reg  [10:0] ga;                      // 要求的空隙
    reg  [10:0] xe, ye;                  // 標籤右、下邊界 + 空隙
    reg  [4:0]  j;                       // 檢查對象: 0~11 已經放好的標籤，12~23 其他物體
    reg  [10:0] px [0:NOBJ-1], pe [0:NOBJ-1], py [0:NOBJ-1];               // 放好的標籤: 左、右、上
    reg  [NOBJ-1:0] pv;
    reg         iv, hit;
    reg  [10:0] i0, i1, i2, i3;          // 檢查對象的 左、右、上、下 (右、下已加上空隙)
    wire [3:0]  jb = (j < NOBJ) ? j[3:0] : j - NOBJ;
    wire        bx = (j >= NOBJ);
    wire [4:0]  je = n[4] ? NOBJ : 2 * NOBJ;               // 第 2 輪不檢查物體

    integer k;
    always @(posedge clk) begin
        ack_s <= {ack_s[1:0], ack_tgl};
        // 檢查 (兩級): 取出第 j 個對象 -> 比較
        iv <= (st == S_CHK) && (j < je) && (bx ? (valid[jb] && jb != o) : pv[jb]);
        i0 <= bx ? xmin[jb*11 +: 11] : px[jb];
        i2 <= bx ? ymin[jb*11 +: 11] : py[jb];
        i1 <= (bx ? xmax[jb*11 +: 11] + 11'd1 : pe[jb]) + ga;
        i3 <= (bx ? ymax[jb*11 +: 11] + 11'd1 : py[jb] + 11'd16) + ga;
        if (rst) begin
            ov_tgl <= 1'b0; wait_ack <= 1'b0; tick <= 16'd0; ov <= {NOBJ*OVW{1'b0}};
            st <= S_IDLE; o <= 4'd0; col <= 2'd0; pv <= {NOBJ{1'b0}}; hit <= 1'b0;
            for (k = 0; k < NOBJ; k = k + 1) last[k] <= 5'd0;
        end else begin
            tick <= tick + {15'd0, !tick[15]};
            if (wait_ack && ack_s[2] == ov_tgl) wait_ack <= 1'b0;
            if (hold) st <= S_IDLE;
            else case (st)
                S_IDLE: begin
                    o <= 4'd0; pv <= {NOBJ{1'b0}};
                    if (tick[15] && !wait_ack) st <= S_LOAD;
                end
                S_LOAD: begin
                    v  <= valid[o];           dv <= dist_valid[o];
                    x0 <= xmin[o*11 +: 11];   x1 <= xmax[o*11 +: 11];
                    y0 <= ymin[o*11 +: 11];   y1 <= ymax[o*11 +: 11];
                    shp <= shape[o*8 +: 8];   keep <= last[o];
                    col <= o / NS;
                    bin <= (dm > 20'd99999) ? 17'd99999 : dm[16:0];
                    bcd <= 20'd0; it <= 5'd17; n <= 5'd0;
                    st  <= S_BCD;
                end
                S_BCD: begin
                    bcd <= {adj[18:0], bin[16]};
                    bin <= {bin[15:0], 1'b0};
                    it  <= it - 5'd1;
                    if (it == 5'd1) st <= S_TEXT;
                end
                S_TEXT: begin
                    // 「顏色_形狀_距離xx.xcm」(空白格透明)
                    txt <= two ? {8'h20, dw[63:0], di, s3[15:0], "_", cc} : {dw[63:0], di, s3, "_", cc};
                    wid <= {nch, 4'd0};
                    st  <= v ? S_CAND : S_PUT;
                end
                S_CAND: begin
                    lx  <= n[1] ? xr : xl;
                    ly  <= n[0] ? dn : y0 - up;
                    ga  <= (n < keep) ? GAP + STAY : GAP;
                    j   <= 5'd0; hit <= 1'b0;
                    st  <= S_CHK;
                    if (n[0] ? (dn > 11'd464) : (y0 < up)) hit <= 1'b1;    // 超出畫面
                end
                S_CHK: begin
                    xe  <= lx + {2'd0, wid} + ga; ye <= ly + 11'd16 + ga;
                    if (iv && lx < i1 && i0 < xe && ly < i3 && i2 < ye) hit <= 1'b1;
                    if (hit || j == je + 5'd1) begin
                        if (!hit)            begin st <= S_PUT; last[o] <= n; end
                        else if (n != 5'd31) begin st <= S_CAND; n <= n + 5'd1; end
                        else if (keep != 5'd0) begin st <= S_CAND; n <= 5'd0; keep <= 5'd0; end     // 不要求額外空隙，重找
                        else begin                                         // 真的沒位置
                            st <= S_PUT; last[o] <= 5'd0; lx <= xl;
                            ly <= (y0 >= 11'd20) ? y0 - 11'd20 : (y1 > 11'd459) ? 11'd460 : y1 + 11'd5;
                        end
                    end else j <= j + 5'd1;
                end
                S_PUT: begin
                    ov[o*OVW +: OVW] <= {txt, ly, lx, y1, y0, x1, x0, v};
                    px[o] <= lx; pe[o] <= lx + {2'd0, wid}; py[o] <= ly; pv[o] <= v;
                    if (!v) last[o] <= 5'd0;
                    st <= S_NEXT;
                end
                S_NEXT: if (o != NOBJ - 1) begin o <= o + 4'd1; st <= S_LOAD; end
                        else begin ov_tgl <= ~ov_tgl; wait_ack <= 1'b1; tick <= 16'd0; st <= S_IDLE; end
            endcase
        end
    end
endmodule
