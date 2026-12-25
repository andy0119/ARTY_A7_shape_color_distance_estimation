`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// color_mask : 每個像素屬於 紅 / 綠 / 藍 / 黃 哪一色 (HDMI 的輪廓線、快照、追蹤器都用這個結果)
//
//   1. 平滑分類: 3x3 九點相加後才判斷顏色 (規則見 color_detect)，雜訊剩 1/3，暗色方塊才認得完整
//   2. 補點: 7x7 = 49 點中有 TH 點 (過半) 是同一色，中間這點就算是；原本就是的點一律保留
//        凸形物體外面的點，過它的任何一條直線都把 49 點對稱分成兩半，物體最多佔 24 點，
//        所以不會往外長 (兩個同色物體之間的空隙要大於 3 點，否則會被連起來)
//   3. 修邊: 分類門檻會讓亮色物體偏大、暗色偏小 (距離就跟著偏近、偏遠)，所以邊界要重新決定:
//        離邊界 2 點以內的點 P，水平與垂直方向各取 4 點遠的兩側 A (物體內)、B (物體外)，
//        看 P 的顏色離 A 近還是離 B 近: (2P - A - B) . (A - B) > 0 就算物體內
//        也就是邊界定在「一半是物體、一半是背景」的位置，與物體、背景是什麼顏色無關
//        相機輸出有 gamma (暫存器 0x5481~0x548F)，要先換回線性亮度，「一半」才會在正確的位置
//
//   送進 (x, y) 時，輸出的是 (x-6, y-6) 的像素與結果。每列結束後補 6 點、每張結束後補 6 列空的，
//     把最後的結果推出來: 最後一列 (y = 479) 結束就開始補，約 3900 個時脈 (垂直遮沒約 45000 個)；
//     不足 480 列時等 frame_sync 才補。frame_sync 會等補完才送出，順序與像素一致
// ---------------------------------------------------------------------------
module color_mask #(
    parameter integer TH      = 25,          // 49 點過半
    parameter integer HUE_R_Y = 4,
    parameter integer HUE_R_M = 6,
    parameter integer HUE_Y   = 7,
    parameter integer HUE_G_C = 10,
    parameter integer HUE_B_C = 12,
    parameter integer HUE_B_M = 6
)(
    input  wire        clk,
    input  wire        rst,
    input  wire        valid,
    input  wire [15:0] pix,                  // RGB565
    input  wire [10:0] x,
    input  wire [10:0] y,
    input  wire        frame_sync,
    input  wire [7:0]  th,
    input  wire [7:0]  margin,
    output reg         o_valid,
    output reg  [15:0] o_pix,                // 原本的像素 (和結果對齊)
    output reg  [10:0] o_x,
    output reg  [10:0] o_y,
    output reg  [3:0]  o_m,                  // {黃, 藍, 綠, 紅}
    output reg         o_sync
);
    localparam [9:0] D = 10'd6;              // 總延遲 (列數與點數)
    wire vin = valid && (x < 11'd640) && (y < 11'd480);

    // ---------------------------------------------------------------- 補點 / 補列
    reg        inj;                          // 正在補
    reg        rows;                         // 這次要補到列 (不只補 6 點)
    reg        dirty;                        // 上次補完列之後又有新的像素
    reg        pend;                         // 收到 frame_sync，還沒送出去
    reg  [9:0] ix;
    reg  [8:0] ly;                           // 最後收到的列
    reg  [9:0] iy, iend;
    wire       tok = pend && (vin || (!inj && !dirty));     // 送出 frame_sync (新的一張已經開始時不再等)
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            inj <= 1'b0; rows <= 1'b0; dirty <= 1'b0; pend <= 1'b0;
            ix <= 10'd0; iy <= 10'd0; iend <= 10'd0; ly <= 9'd0;
        end else begin
            if (frame_sync) pend <= 1'b1;
            else if (tok)   pend <= 1'b0;
            if (vin) begin
                dirty <= 1'b1; ly <= y[8:0];
                inj   <= (x == 11'd639);
                rows  <= (y == 11'd479);
                ix    <= 10'd640;
                iy    <= y[9:0];
                iend  <= (y == 11'd479) ? 10'd479 + D : y[9:0];
            end else if (inj) begin
                if (ix != 10'd639 + D) ix <= ix + 10'd1;
                else if (iy != iend) begin ix <= 10'd0; iy <= iy + 10'd1; end
                else begin inj <= 1'b0; if (rows) dirty <= 1'b0; end
            end else if (pend && dirty) begin
                inj <= 1'b1; rows <= 1'b1; ix <= 10'd0; iy <= ly + 10'd1; iend <= ly + D;
            end
        end
    end

    // ---------------------------------------------------------------- 第 0 級: 前 10 列的像素
    wire       pv = vin || inj;
    wire [9:0] px = vin ? x[9:0] : ix;
    wire [9:0] py = vin ? y[9:0] : iy;
    wire       in = (px < 10'd640);                         // 補在右邊的點不存進列緩衝
    (* ram_style = "distributed" *) reg [159:0] lb [0:639]; // 前 10 列的像素，[15:0] 是上一列
    (* ram_style = "distributed" *) reg [23:0]  lm [0:639]; // 前 6 列的分類 (第 4 級用)
    (* ram_style = "distributed" *) reg [15:0]  lf [0:639]; // 前 4 列的補點結果 (第 6 級用)
    wire [15:0]  p0 = vin ? pix : 16'd0;
    wire [159:0] lq = (in && py != 10'd0) ? lb[px] : 160'd0;
    always @(posedge clk) if (pv && in) lb[px] <= {lq[143:0], p0};

    integer n0;                                              // 列緩衝從 0 開始 (模擬時才不會有未知值)
    initial for (n0 = 0; n0 < 640; n0 = n0 + 1) begin lb[n0] = 160'd0; lm[n0] = 24'd0; lf[n0] = 16'd0; end

    // 座標、有效訊號、frame_sync 跟著資料走
    localparam integer N = 11;                              // 級數
    reg  [N:1]  v, t;
    reg  [9:0]  xd [1:N];
    reg  [9:0]  yd [1:N];
    integer i;
    always @(posedge clk or posedge rst)
        if (rst) begin v <= {N{1'b0}}; t <= {N{1'b0}}; end
        else     begin v <= {v[N-1:1], pv}; t <= {t[N-1:1], tok}; end
    always @(posedge clk) begin
        xd[1] <= px; yd[1] <= py;
        for (i = 2; i <= N; i = i + 1) begin xd[i] <= xd[i-1]; yd[i] <= yd[i-1]; end
    end

    // ---------------------------------------------------------------- 第 1、2 級: 3x3 的和
    reg  [6:0]  cr, cb;                                     // 直的 3 點
    reg  [7:0]  cg;
    reg  [6:0]  cr1, cr2, cb1, cb2;                         // 前兩行
    reg  [7:0]  cg1, cg2;
    reg  [8:0]  sr, sb;
    reg  [9:0]  sg;
    reg  [47:0] tap1;                                       // 第 y-10、y-6、y-2 列，修邊用
    wire        f1 = (xd[1] == 10'd0);
    always @(posedge clk) begin
        cr <= {2'd0, p0[15:11]} + {2'd0, lq[15:11]} + {2'd0, lq[31:27]};
        cg <= {2'd0, p0[10:5]}  + {2'd0, lq[10:5]}  + {2'd0, lq[26:21]};
        cb <= {2'd0, p0[4:0]}   + {2'd0, lq[4:0]}   + {2'd0, lq[20:16]};
        tap1 <= {lq[9*16 +: 16], lq[5*16 +: 16], lq[1*16 +: 16]};
        if (v[1]) begin
            cr1 <= cr; cr2 <= f1 ? 7'd0 : cr1;
            cg1 <= cg; cg2 <= f1 ? 8'd0 : cg1;
            cb1 <= cb; cb2 <= f1 ? 7'd0 : cb1;
            sr  <= f1 ? {2'd0, cr} : {2'd0, cr} + {2'd0, cr1} + {2'd0, cr2};
            sg  <= f1 ? {2'd0, cg} : {2'd0, cg} + {2'd0, cg1} + {2'd0, cg2};
            sb  <= f1 ? {2'd0, cb} : {2'd0, cb} + {2'd0, cb1} + {2'd0, cb2};
        end
    end

    // ---------------------------------------------------------------- 第 3 級: 分類
    //   九點的和換成同樣的單位 (R、B 只有 5 bit，乘 2)，約等於 8 bit 數值的 2.25 倍；
    //   加上的常數是補回相機捨去的低位元 (平均半階)
    wire [9:0]  R = {sr, 1'b0} + 10'd9, G = sg + 10'd4, B = {sb, 1'b0} + 10'd9;
    wire [9:0]  mk  = {1'b0, margin, 1'b0} + {4'd0, margin[7:2]};       // margin * 2.25
    wire [9:0]  mx  = (R >= G) ? ((R >= B) ? R : B) : ((G >= B) ? G : B);
    wire [9:0]  mn  = (R <= G) ? ((R <= B) ? R : B) : ((G <= B) ? G : B);
    wire [9:0]  c   = mx - mn;
    wire [17:0] thx = th * mx;
    wire        sat = (c >= mk) && ({c, 8'd0} >= thx) && (c != 10'd0);
    // d * 16 <= k * c  等同  d / c <= k/16
    wire [13:0] r_hi = {mx - R, 4'd0}, g_hi = {mx - G, 4'd0};                             // 離最大值多遠
    wire [13:0] r_lo = {R - mn, 4'd0}, g_lo = {G - mn, 4'd0}, b_lo = {B - mn, 4'd0};      // 比最小值高多少
    wire [13:0] k_ry = c * HUE_R_Y, k_rm = c * HUE_R_M, k_y = c * HUE_Y;
    wire [13:0] k_gc = c * HUE_G_C, k_bc = c * HUE_B_C, k_bm = c * HUE_B_M;
    wire        yel = (r_hi <= k_y) && (g_hi <= k_y);
    wire [3:0]  mc;
    assign mc[3] = sat && yel;
    assign mc[0] = sat && !yel && (R == mx) && (g_lo <= k_ry) && (b_lo <= k_rm);
    assign mc[1] = sat && !yel && (G == mx) && (R != mx) && (b_lo <= k_gc);
    assign mc[2] = sat && (B == mx) && (R != mx) && (G != mx) && (g_lo <= k_bc) && (r_lo <= k_bm);
    wire        in2 = (xd[2] >= 10'd1) && (xd[2] <= 10'd640) && (yd[2] >= 10'd1) && (yd[2] <= {1'b0, ly} + 10'd1);
    reg  [3:0]  m3;                                         // (x-1, y-1) 的分類
    always @(posedge clk) m3 <= in2 ? mc : 4'd0;

    // ---------------------------------------------------------------- 第 4、5 級: 7x7 補點
    wire        mi  = (xd[3] >= 10'd1) && (xd[3] <= 10'd640);
    wire [9:0]  mxa = xd[3] - 10'd1;
    wire [27:0] cw = !mi ? 28'd0 : {(yd[3] <= 10'd1) ? 24'd0 : lm[mxa], m3};
    always @(posedge clk) if (v[3] && mi) lm[mxa] <= cw[23:0];
    wire [3:0]  fill;                                       // (x-4, y-4)
    genvar g;
    generate
        for (g = 0; g < 4; g = g + 1) begin : g_c
            reg [2:0]  cs;                                  // 直的 7 點
            reg        cen;                                 // 中間那一列的原始值
            reg [20:0] h;                                   // 最近 7 行
            reg [5:0]  sum;
            reg [3:0]  k;
            wire       f4 = (xd[4] == 10'd0);
            always @(posedge clk) begin
                cs  <= {2'b00, cw[g]}    + {2'b00, cw[g+4]}  + {2'b00, cw[g+8]} + {2'b00, cw[g+12]}
                     + {2'b00, cw[g+16]} + {2'b00, cw[g+20]} + {2'b00, cw[g+24]};
                cen <= cw[g+12];
                if (v[4]) begin
                    sum <= f4 ? {3'd0, cs}  : sum + {3'd0, cs} - {3'd0, h[20:18]};
                    h   <= f4 ? {18'd0, cs} : {h[17:0], cs};
                    k   <= f4 ? {3'd0, cen} : {k[2:0], cen};
                end
            end
            assign fill[g] = k[3] || (sum >= TH);
        end
    endgenerate

    // ---------------------------------------------------------------- 第 6 級: 補點結果的上下 2 列
    wire        fi  = (xd[5] >= 10'd4) && (xd[5] <= 10'd643);
    wire [9:0]  fxa = xd[5] - 10'd4;
    wire [15:0] lfq = (fi && yd[5] > 10'd4) ? lf[fxa] : 16'd0;
    always @(posedge clk) if (v[5] && fi) lf[fxa] <= {lfq[11:0], fill};
    reg  [3:0]  fn, fc, fp;                                 // 第 y-4、y-6、y-8 列
    always @(posedge clk) begin fn <= fi ? fill : 4'd0; fc <= lfq[7:4]; fp <= lfq[15:12]; end

    // ---------------------------------------------------------------- 第 7 級: 湊齊左右上下 (中心 (x-6, y-6))
    reg  [47:0] tp [2:6];                                   // 像素跟著延遲到第 6 級
    always @(posedge clk) begin
        tp[2] <= tap1;
        for (i = 3; i <= 6; i = i + 1) tp[i] <= tp[i-1];
    end
    reg  [15:0] qc [1:10];                                  // 中間那一列，最近 10 點
    reg  [15:0] qu [1:6];                                   // 上方 4 列
    reg  [15:0] qd [1:6];                                   // 下方 4 列
    reg  [3:0]  hc [1:4];
    reg  [3:0]  hn [1:2];
    reg  [3:0]  hp [1:2];
    always @(posedge clk) if (v[6]) begin
        qu[1] <= tp[6][47:32]; qc[1] <= tp[6][31:16]; qd[1] <= tp[6][15:0];
        hc[1] <= fc; hn[1] <= fn; hp[1] <= fp;
        for (i = 2; i <= 10; i = i + 1) qc[i] <= qc[i-1];
        for (i = 2; i <= 6;  i = i + 1) begin qu[i] <= qu[i-1]; qd[i] <= qd[i-1]; end
        for (i = 2; i <= 4;  i = i + 1) hc[i] <= hc[i-1];
        hn[2] <= hn[1]; hp[2] <= hp[1];
    end
    reg  [15:0] pp, pl, pr, pu, pd;                         // 中心、左、右、上、下 (4 點遠)
    reg  [3:0]  f0, fl, fr, fu, fd;                         // 補點結果: 中心、左、右、上、下 (2 點遠)
    always @(posedge clk) begin
        pp <= qc[6]; pl <= qc[10]; pr <= qc[2]; pu <= qu[6]; pd <= qd[6];
        f0 <= hc[2]; fl <= hc[4];  fr <= fc;    fu <= hp[2]; fd <= hn[2];
    end

    // ---------------------------------------------------------------- 第 8 級: 反 gamma
    function [7:0] lin5(input [4:0] a);                     // 255 * 線性亮度 (取每一階的中間值)
        case (a)
            5'd0:  lin5 = 8'd2;   5'd1:  lin5 = 8'd5;   5'd2:  lin5 = 8'd8;   5'd3:  lin5 = 8'd11;
            5'd4:  lin5 = 8'd14;  5'd5:  lin5 = 8'd17;  5'd6:  lin5 = 8'd21;  5'd7:  lin5 = 8'd24;
            5'd8:  lin5 = 8'd27;  5'd9:  lin5 = 8'd30;  5'd10: lin5 = 8'd33;  5'd11: lin5 = 8'd36;
            5'd12: lin5 = 8'd39;  5'd13: lin5 = 8'd44;  5'd14: lin5 = 8'd50;  5'd15: lin5 = 8'd55;
            5'd16: lin5 = 8'd61;  5'd17: lin5 = 8'd68;  5'd18: lin5 = 8'd74;  5'd19: lin5 = 8'd82;
            5'd20: lin5 = 8'd90;  5'd21: lin5 = 8'd98;  5'd22: lin5 = 8'd107; 5'd23: lin5 = 8'd118;
            5'd24: lin5 = 8'd130; 5'd25: lin5 = 8'd142; 5'd26: lin5 = 8'd157; 5'd27: lin5 = 8'd173;
            5'd28: lin5 = 8'd192; 5'd29: lin5 = 8'd212; 5'd30: lin5 = 8'd230; default: lin5 = 8'd248;
        endcase
    endfunction
    function [7:0] lin6(input [5:0] a);
        case (a)
            6'd0:  lin6 = 8'd1;   6'd1:  lin6 = 8'd3;   6'd2:  lin6 = 8'd5;   6'd3:  lin6 = 8'd6;
            6'd4:  lin6 = 8'd7;   6'd5:  lin6 = 8'd9;   6'd6:  lin6 = 8'd10;  6'd7:  lin6 = 8'd12;
            6'd8:  lin6 = 8'd14;  6'd9:  lin6 = 8'd15;  6'd10: lin6 = 8'd17;  6'd11: lin6 = 8'd18;
            6'd12: lin6 = 8'd20;  6'd13: lin6 = 8'd21;  6'd14: lin6 = 8'd23;  6'd15: lin6 = 8'd24;
            6'd16: lin6 = 8'd26;  6'd17: lin6 = 8'd28;  6'd18: lin6 = 8'd29;  6'd19: lin6 = 8'd31;
            6'd20: lin6 = 8'd32;  6'd21: lin6 = 8'd34;  6'd22: lin6 = 8'd35;  6'd23: lin6 = 8'd37;
            6'd24: lin6 = 8'd39;  6'd25: lin6 = 8'd41;  6'd26: lin6 = 8'd43;  6'd27: lin6 = 8'd46;
            6'd28: lin6 = 8'd48;  6'd29: lin6 = 8'd51;  6'd30: lin6 = 8'd54;  6'd31: lin6 = 8'd57;
            6'd32: lin6 = 8'd60;  6'd33: lin6 = 8'd63;  6'd34: lin6 = 8'd66;  6'd35: lin6 = 8'd69;
            6'd36: lin6 = 8'd73;  6'd37: lin6 = 8'd76;  6'd38: lin6 = 8'd80;  6'd39: lin6 = 8'd84;
            6'd40: lin6 = 8'd88;  6'd41: lin6 = 8'd92;  6'd42: lin6 = 8'd96;  6'd43: lin6 = 8'd100;
            6'd44: lin6 = 8'd105; 6'd45: lin6 = 8'd109; 6'd46: lin6 = 8'd115; 6'd47: lin6 = 8'd121;
            6'd48: lin6 = 8'd127; 6'd49: lin6 = 8'd133; 6'd50: lin6 = 8'd139; 6'd51: lin6 = 8'd145;
            6'd52: lin6 = 8'd153; 6'd53: lin6 = 8'd161; 6'd54: lin6 = 8'd169; 6'd55: lin6 = 8'd178;
            6'd56: lin6 = 8'd188; 6'd57: lin6 = 8'd197; 6'd58: lin6 = 8'd207; 6'd59: lin6 = 8'd216;
            6'd60: lin6 = 8'd225; 6'd61: lin6 = 8'd235; 6'd62: lin6 = 8'd244; default: lin6 = 8'd253;
        endcase
    endfunction
    function [23:0] lin(input [15:0] a); lin = {lin5(a[15:11]), lin6(a[10:5]), lin5(a[4:0])}; endfunction
    reg [23:0] lp, ll, lr, lu, ld;
    always @(posedge clk) begin lp <= lin(pp); ll <= lin(pl); lr <= lin(pr); lu <= lin(pu); ld <= lin(pd); end

    // ---------------------------------------------------------------- 第 9 ~ 11 級: (2P - A - B) . (A - B)
    //   水平: A = 左、B = 右；垂直: A = 上、B = 下。A 在物體內時，結果 > 0 代表 P 在物體內
    wire signed [20:0] sh, sv;
    reg  signed [20:0] th_h, th_v;
    wire signed [18:0] mhs [0:2];
    wire signed [18:0] mvs [0:2];
    generate
        for (g = 0; g < 3; g = g + 1) begin : g_p
            wire [7:0] a = lp[g*8 +: 8], b0 = ll[g*8 +: 8], b1 = lr[g*8 +: 8], b2 = lu[g*8 +: 8], b3 = ld[g*8 +: 8];
            reg  signed [8:0]  dh, dv;
            reg  signed [9:0]  eh, ev;
            reg  signed [18:0] mh, mv;
            always @(posedge clk) begin
                dh <= $signed({1'b0, b0}) - $signed({1'b0, b1});
                dv <= $signed({1'b0, b2}) - $signed({1'b0, b3});
                eh <= $signed({1'b0, a, 1'b0}) - $signed({2'b00, b0}) - $signed({2'b00, b1});
                ev <= $signed({1'b0, a, 1'b0}) - $signed({2'b00, b2}) - $signed({2'b00, b3});
                mh <= dh * eh;
                mv <= dv * ev;
            end
            assign mhs[g] = mh;
            assign mvs[g] = mv;
        end
    endgenerate
    assign sh = mhs[0] + mhs[1] + mhs[2];
    assign sv = mvs[0] + mvs[1] + mvs[2];
    always @(posedge clk) begin th_h <= sh; th_v <= sv; end

    // 補點結果與像素跟著延遲到第 11 級
    reg [19:0] fz [8:11];
    reg [15:0] pz [8:11];
    always @(posedge clk) begin
        fz[8] <= {fd, fu, fr, fl, f0};
        pz[8] <= pp;
        for (i = 9; i <= 11; i = i + 1) begin fz[i] <= fz[i-1]; pz[i] <= pz[i-1]; end
    end

    // ---------------------------------------------------------------- 第 12 級: 決定並輸出
    wire [3:0] nxt;
    generate
        for (g = 0; g < 4; g = g + 1) begin : g_o
            wire z0 = fz[11][g], zl = fz[11][4+g], zr = fz[11][8+g], zu = fz[11][12+g], zd = fz[11][16+g];
            wire signed [21:0] nh = (zl == zr) ? 22'sd0 : zl ? th_h : -th_h;
            wire signed [21:0] nv = (zu == zd) ? 22'sd0 : zu ? th_v : -th_v;
            wire signed [22:0] ns = nh + nv;
            assign nxt[g] = (ns == 23'sd0) ? z0 : !ns[22];              // 不在邊界，或兩側顏色一樣: 照補點結果
        end
    endgenerate
    wire ok = v[11] && (xd[11] >= D) && (yd[11] >= D);
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            o_valid <= 1'b0; o_pix <= 16'd0; o_x <= 11'd0; o_y <= 11'd0; o_m <= 4'd0; o_sync <= 1'b0;
        end else begin
            o_valid <= ok;
            o_sync  <= t[11];
            if (ok) begin
                o_x <= {1'b0, xd[11]} - {1'b0, D};
                o_y <= {1'b0, yd[11]} - {1'b0, D};
                o_m <= nxt;
                o_pix <= pz[11];
            end
        end
    end
endmodule
