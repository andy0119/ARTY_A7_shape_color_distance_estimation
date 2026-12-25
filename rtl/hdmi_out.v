`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// hdmi_out : 640x480 @ 60 Hz DVI/HDMI 輸出 (像素時脈 25 MHz，序列 125 MHz DDR)
//
//   畫面 = 640x480 畫面緩衝 + 沿著物體邊緣的四色輪廓線 + 文字標籤 (例如「紅_正方形_距離34.6cm」)
//
//   MUSE LAB PMOD-HDMI v1.1 的差動對是「上下兩排同一行」(JB1/JB7, JB2/JB8 ...)，
//   與 Arty JB 的 FPGA 差動對 (JB1/JB2 ...) 不同，所以每條 TMDS 線用兩支單端腳
//   輸出互補訊號 (P = 資料, N = 反相)。
//   jb[0..3] = JB1..JB4, jb[4..7] = JB7..JB10，swap = 0 時:
//     JB1 D2-  JB2 D1-  JB3 D0-  JB4 CLK-
//     JB7 D2+  JB8 D1+  JB9 D0+  JB10 CLK+
//   swap = 1 時正負端對調。實測 Arty + MUSE LAB PMOD-HDMI 需要 swap = 1
//   (JB1-4 為正端)，top.v 以 ~SW0 接入，所以 SW0 放下即可
// ---------------------------------------------------------------------------
module hdmi_out #(
    parameter integer OVW  = 195,
    parameter integer NOBJ = 12,          // 物體數 (o = 顏色*NS + 第幾個)
    parameter integer NS   = 3
)(
    input  wire             clk_pix,
    input  wire             clk_ser,       // 5 x clk_pix，同一個 PLL
    input  wire             rst_pix,
    output wire [9:0]       fb_x,          // 畫面緩衝座標
    output wire [9:0]       fb_y,
    input  wire [23:0]      fb_rgb,        // fb_x / fb_y 之後 2 個時脈
    input  wire             fb_line,       // 這點在輪廓線上 (與 fb_rgb 同時)
    input  wire [1:0]       fb_lcol,       // 輪廓線的顏色 (0..3)
    input  wire             rect,          // 非同步，1 = 不畫輪廓線，改畫長方形外框
    input  wire [NOBJ*OVW-1:0] ov_in,      // 系統域資料 (交握保持穩定)
    input  wire             ov_tgl,        // 系統域 toggle (未同步)
    output reg              ov_ack,
    input  wire             swap,          // 非同步
    input  wire             no_sig,        // 非同步，1 = 相機沒有影像，畫面填深藍色
    output wire [7:0]       jb
);
    // ---------------------------------------------------------------- 時序
    localparam integer H_VIS = 640, H_FP = 16, H_SYNC = 96, H_TOT = 800;
    localparam integer V_VIS = 480, V_FP = 10, V_SYNC = 2,  V_TOT = 525;

    reg [9:0] hc, vc;
    always @(posedge clk_pix) begin
        if (rst_pix) begin
            hc <= 10'd0; vc <= 10'd0;
        end else if (hc == H_TOT - 1) begin
            hc <= 10'd0;
            vc <= (vc == V_TOT - 1) ? 10'd0 : vc + 10'd1;
        end else hc <= hc + 10'd1;
    end

    wire de0 = (hc < H_VIS) && (vc < V_VIS);
    wire hs0 = ~((hc >= H_VIS + H_FP) && (hc < H_VIS + H_FP + H_SYNC));   // 負極性
    wire vs0 = ~((vc >= V_VIS + V_FP) && (vc < V_VIS + V_FP + V_SYNC));

    assign fb_x = hc;
    assign fb_y = vc;

    // ---------------------------------------------------------------- 疊圖資料 (垂直遮沒時拷貝)
    (* ASYNC_REG = "TRUE" *) reg [2:0] tg_s = 3'b000;
    reg [NOBJ*OVW-1:0] ov;
    always @(posedge clk_pix) begin
        tg_s <= {tg_s[1:0], ov_tgl};
        if (rst_pix) begin
            ov_ack <= 1'b0; ov <= {NOBJ*OVW{1'b0}};
        end else if (tg_s[2] != ov_ack && vc == V_VIS && hc == 10'd0) begin
            // 位準比較 (不是邊緣偵測)，重置期間送來的資料也不會漏掉
            ov     <= ov_in;
            ov_ack <= tg_s[2];
        end
    end

    // ---------------------------------------------------------------- 8x8 字型
    function [7:0] font(input [7:0] ch, input [2:0] r);
        reg [63:0] g;
        begin
            case (ch)
                "0": g = 64'h3C666E7666663C00;
                "1": g = 64'h1838181818187E00;
                "2": g = 64'h3C66060C30607E00;
                "3": g = 64'h3C66061C06663C00;
                "4": g = 64'h0C1C3C6C7E0C0C00;
                "5": g = 64'h7E607C0606663C00;
                "6": g = 64'h3C66607C66663C00;
                "7": g = 64'h7E660C1818181800;
                "8": g = 64'h3C66663C66663C00;
                "9": g = 64'h3C66663E06663C00;
                "S": g = 64'h3C66603C06663C00;
                "R": g = 64'h7C66667C786C6600;
                "C": g = 64'h3C66606060663C00;
                "T": g = 64'h7E18181818181800;
                "?": g = 64'h3C66060C18001800;
                "-": g = 64'h0000007E00000000;
                "_": g = 64'h00000000000000FF;
                ".": g = 64'h0000000000181800;
                "c": g = 64'h00003C6060603C00;
                "m": g = 64'h0000667F7F6B6300;
                default: g = 64'h0;
            endcase
            font = g[(7 - r)*8 +: 8];
        end
    endfunction

    `include "cjk_font.vh"

    // 一格 16x16: ASCII 用 8x8 放大 2 倍，0x80 以上用中文字型
    function cell_bit(input [7:0] ch, input [3:0] r, input [3:0] c);
        reg [15:0] row16;
        reg [7:0]  row8;
        begin
            row16 = cjk_row(ch[3:0], r);
            row8  = font(ch, r[3:1]);
            cell_bit = ch[7] ? row16[4'd15 - c] : row8[3'd7 - c[3:1]];
        end
    endfunction

    // ---------------------------------------------------------------- 第 1、2 級: 外框 / 文字
    localparam [10:0] NEAR = 11'd8;       // 輪廓線只畫在物體外框往外 8 點以內 (移動中的物體，線會比外框先更新)
    reg [NOBJ-1:0] box1, lbl1, near1, box2, lbl2, near2, bit2;
    reg [3:0] ci1 [0:NOBJ-1];
    reg [3:0] gc1 [0:NOBJ-1], gr1 [0:NOBJ-1];
    reg       de1, hs1, vs1, de2, hs2, vs2;

    genvar g;
    generate
        for (g = 0; g < NOBJ; g = g + 1) begin : g_ov
            wire [OVW-1:0] o  = ov[g*OVW +: OVW];
            wire           v  = o[0];
            wire [10:0]    x0 = o[11:1],  x1 = o[22:12];
            wire [10:0]    y0 = o[33:23], y1 = o[44:34];
            wire [10:0]    lx = o[55:45], ly = o[66:56];
            wire [10:0]    h  = {1'b0, hc}, w = {1'b0, vc};
            wire inx = (h >= x0) && (h <= x1);
            wire iny = (w >= y0) && (w <= y1);
            wire ex  = (h == x0) || (h == x0 + 11'd1) || (h == x1) || (h == x1 - 11'd1);
            wire ey  = (w == y0) || (w == y0 + 11'd1) || (w == y1) || (w == y1 - 11'd1);
            wire [10:0] dx = h - lx, dy = w - ly;
            always @(posedge clk_pix) begin
                box1[g] <= v && ((inx && ey) || (iny && ex));
                near1[g] <= v && (h + NEAR >= x0) && (h <= x1 + NEAR) && (w + NEAR >= y0) && (w <= y1 + NEAR);
                lbl1[g] <= v && (h >= lx) && (dx < 11'd256) && (w >= ly) && (dy < 11'd16);
                ci1[g]  <= dx[7:4];
                gc1[g]  <= dx[3:0];
                gr1[g]  <= dy[3:0];
            end
            wire [127:0] txt = o[194:67];
            wire [7:0]   chr = txt[ci1[g]*8 +: 8];
            always @(posedge clk_pix) begin
                bit2[g] <= cell_bit(chr, gr1[g], gc1[g]);
                box2[g] <= box1[g];
                near2[g] <= near1[g];
                lbl2[g] <= lbl1[g] && (chr != " ");   // 空白格透明
            end
        end
    endgenerate

    always @(posedge clk_pix) begin
        de1 <= de0; hs1 <= hs0; vs1 <= vs0;
        de2 <= de1; hs2 <= hs1; vs2 <= vs1;
    end

    // ---------------------------------------------------------------- 第 3 級: 顏色選擇
    function [23:0] ocol(input integer k);
        case (k)
            0: ocol = 24'hFF2020;   // 紅
            1: ocol = 24'h20FF20;   // 綠
            2: ocol = 24'h2080FF;   // 藍
            default: ocol = 24'hFFFF00;   // 黃
        endcase
    endfunction

    reg [23:0] rgb3;
    reg        de3, hs3, vs3;
    (* ASYNC_REG = "TRUE" *) reg [1:0] ns_s = 2'b00;
    (* ASYNC_REG = "TRUE" *) reg [1:0] rc_s = 2'b00;
    always @(posedge clk_pix) begin ns_s <= {ns_s[0], no_sig}; rc_s <= {rc_s[0], rect}; end
    wire [23:0] vid = ns_s[1] ? 24'h000060 : fb_rgb;
    integer k;
    reg [23:0] pix;
    reg        done;
    always @(*) begin
        pix  = vid;
        done = 1'b0;
        for (k = 0; k < NOBJ; k = k + 1)
            if (!done && lbl2[k]) begin pix = bit2[k] ? ocol(k / NS) : 24'h000000; done = 1'b1; end
        for (k = 0; k < NOBJ; k = k + 1)
            if (!done && (rc_s[1] ? box2[k] : (near2[k] && fb_line && fb_lcol == k / NS))) begin
                pix = ocol(k / NS); done = 1'b1;
            end
    end
    always @(posedge clk_pix) begin
        rgb3 <= de2 ? pix : 24'h000000;
        de3 <= de2; hs3 <= hs2; vs3 <= vs2;
    end

    // ---------------------------------------------------------------- TMDS 編碼
    wire [9:0] sym0, sym1, sym2;
    tmds_enc u_b (.clk(clk_pix), .d(rgb3[7:0]),   .c({vs3, hs3}), .de(de3), .q(sym0));
    tmds_enc u_g (.clk(clk_pix), .d(rgb3[15:8]),  .c(2'b00),      .de(de3), .q(sym1));
    tmds_enc u_r (.clk(clk_pix), .d(rgb3[23:16]), .c(2'b00),      .de(de3), .q(sym2));

    // ---------------------------------------------------------------- 10:1 序列化 (125 MHz, 每時脈 2 bit)
    (* ASYNC_REG = "TRUE" *) reg [1:0] sw_s = 2'b00;
    reg [2:0] ph = 3'd0;
    reg [9:0] sh0, sh1, sh2, shc;
    always @(posedge clk_ser) begin
        sw_s <= {sw_s[0], swap};
        ph   <= (ph == 3'd4) ? 3'd0 : ph + 3'd1;
        if (ph == 3'd4) begin
            sh0 <= sym0; sh1 <= sym1; sh2 <= sym2; shc <= 10'b0000011111;
        end else begin
            sh0 <= sh0 >> 2; sh1 <= sh1 >> 2; sh2 <= sh2 >> 2; shc <= shc >> 2;
        end
    end

    // ch: 0 = D0, 1 = D1, 2 = D2, 3 = CLK
    wire [1:0] tb [0:3];
    assign tb[0] = sh0[1:0];
    assign tb[1] = sh1[1:0];
    assign tb[2] = sh2[1:0];
    assign tb[3] = shc[1:0];

    // 各通道在 jb 上的位置 (swap = 0): N 端 / P 端
    localparam [11:0] N_IDX = {3'd3, 3'd0, 3'd1, 3'd2};   // ch3..ch0 -> jb 索引
    localparam [11:0] P_IDX = {3'd7, 3'd4, 3'd5, 3'd6};

    wire [7:0] q;
    generate
        for (g = 0; g < 4; g = g + 1) begin : g_ser
            wire s = sw_s[1];
            ODDR #(.DDR_CLK_EDGE("SAME_EDGE"), .INIT(1'b0), .SRTYPE("SYNC")) u_p (
                .Q(q[P_IDX[g*3 +: 3]]), .C(clk_ser), .CE(1'b1),
                .D1(tb[g][0] ^ s), .D2(tb[g][1] ^ s), .R(1'b0), .S(1'b0));
            ODDR #(.DDR_CLK_EDGE("SAME_EDGE"), .INIT(1'b1), .SRTYPE("SYNC")) u_n (
                .Q(q[N_IDX[g*3 +: 3]]), .C(clk_ser), .CE(1'b1),
                .D1(~tb[g][0] ^ s), .D2(~tb[g][1] ^ s), .R(1'b0), .S(1'b0));
        end
    endgenerate
    assign jb = q;
endmodule
