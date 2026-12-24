`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// shape_classify : 判斷形狀，並估計物體「邊長」的像素數 (給測距用)
//
//   三個比值 (百分比，循序除法求得):
//     g = diag / (2*(W+H))     四個角都在 (沒轉的方形) 約 1.0，圓形 0.71
//     f = N / (W*H)            輪廓面積 / 外框面積
//     o = N / 八角形面積        外框再切掉四個 45 度角 (由 blob_tracker 提供)
//   各形狀 (理論值，轉 0~45 度):
//     方形   f 0.50~1.00   o 0.71~1.00   f+o >= 1.27
//     圓形   f 0.785       o 0.95
//     三角形 f 0.46~0.50   o 0.67~0.70   f+o <= 1.20
//   判斷順序:
//     a >= 0.30，或 a >= 0.15 且 f+o < 1.25 -> 'T' 三角形 (a = 切角不對稱度 / (W+H)；
//                                            方、圓、長方形中心對稱，a = 0；三角形任何角度 a >= 0.33)
//     g >= TH_DIAG 且 f >= TH_SQUARE      -> 'S' / 'R' (長寬比 > 1.4)  (正放的方塊)
//     f >= TH_FULL                        -> 'S' / 'R'  (方塊加上側面變成六角形)
//     o >= TH_CIRC_O 且 f >= TH_CIRC_F    -> 'C' 圓形
//     f + o >= TH_ROT                     -> 'S' / 'R'  (斜放的方塊)
//     f >= TH_TRI                         -> 'T' 三角形
//   無物體 '-'，太小或無法判斷 '?'
//
//   邊長估計 (不受旋轉影響，用輪廓面積 N 開根號):
//     正方形 sqrt(N')       圓形 (直徑) sqrt(N')*1.128    三角形 (正三角形邊長) sqrt(N')*1.520
//     長方形、無法判斷: 外框短邊 (同樣做側面補償)
//   輸出帶 4 bit 小數 (1/16 像素): 遠處的方塊只有二十幾個像素，取整數會差到 4%
//
//   立體側面補償 (comp = 1):
//     方塊有高度 (邊長 = 高)，離畫面中心 (dx, dy) 像素時，相機會斜斜看到側面，
//     側面在畫面上的寬度約為 邊長 * |dx| / f (水平) 與 邊長 * |dy| / f (垂直)，
//     所以 輪廓面積 N ≈ a^2 * (1 + (|dx|+|dy|)/f)，頂面邊長 a = sqrt(N * f / (f + |dx| + |dy|))
//     外框短邊同理: a = w * f / (f + |dx|) (或 h 與 |dy|)
//     f = F_PX (鏡頭焦距，像素)；平的紙片沒有側面，把 comp 設 0
//   每 64 個時脈重新計算一次 (輸入在一個影格內不變)
// ---------------------------------------------------------------------------
module shape_classify #(
    parameter integer TH_DIAG   = 82,
    parameter integer TH_SQUARE = 65,
    parameter integer TH_CIRC_O = 88,
    parameter integer TH_CIRC_F = 70,
    parameter integer TH_ROT    = 122,
    parameter integer TH_TRI    = 35,
    parameter integer TH_ASYM   = 15,     // a >= 0.15 且 f+o < TH_TRI_FO -> 三角形
    parameter integer TH_ASYM_H = 30,     // a >= 0.30 -> 一定是三角形 (理論 >= 0.33，方/圓 = 0)
    parameter integer TH_TRI_FO = 125,    // 三角形 f+o <= 1.20，斜放方形 >= 1.27
    parameter integer TH_FULL   = 86,     // f >= 0.86 -> 方形 (圓形 f 約 0.79；方塊加上側面的六角形 f 約 0.95)
    parameter integer MIN_SIDE  = 12,
    parameter integer F_PX      = 690,    // 側面補償用的焦距 (像素)
    parameter integer CX0       = 320,    // 畫面中心
    parameter integer CY0       = 240
)(
    input  wire        clk,
    input  wire        valid,
    input  wire [10:0] w,
    input  wire [10:0] h,
    input  wire [19:0] cnt,            // 輪廓面積
    input  wire [12:0] diag,
    input  wire [19:0] oct,            // 八角形面積
    input  wire [11:0] asym,           // 切角不對稱度
    input  wire [10:0] cx,             // 外框中心 (640x480 座標)
    input  wire [10:0] cy,
    input  wire        comp,           // 1 = 立體側面補償
    output reg  [7:0]  shape,          // ASCII
    output reg  [14:0] size,           // 邊長 (像素 * 16)
    output reg  [27:0] dbg             // 除錯: {a, g, o, f} 百分比
);
    // ---- 前置暫存器
    reg  [21:0] area;
    reg  [26:0] n100;
    reg  [19:0] d100;
    reg  [12:0] wh2;
    reg  [18:0] a100;
    reg  [11:0] whs;
    reg  [10:0] mn;
    reg         rect, tiny, v1;
    always @(posedge clk) begin
        area <= w * h;
        n100 <= cnt * 7'd100;
        d100 <= diag * 7'd100;
        a100 <= asym * 7'd100;
        whs  <= {1'b0, w} + {1'b0, h};
        wh2  <= {1'b0, w, 1'b0} + {1'b0, h, 1'b0};
        mn   <= (w < h) ? w : h;
        rect <= ({w, 3'b0} + {w, 1'b0} > {h, 3'b0} + {h, 2'b0} + {h, 1'b0}) ||   // w*10 > h*14
                ({h, 3'b0} + {h, 1'b0} > {w, 3'b0} + {w, 2'b0} + {w, 1'b0});
        tiny <= (w < MIN_SIDE) || (h < MIN_SIDE);
        v1   <= valid;
    end

    // ---- 側面補償的除數與被除數
    wire [10:0] adx = (cx > CX0) ? cx - CX0 : CX0 - cx;
    wire [10:0] ady = (cy > CY0) ? cy - CY0 : CY0 - cy;
    reg  [31:0] hc_n0, mc_n0;          // N * f、短邊 * f
    reg  [12:0] hc_d0, mc_d0;          // f + |dx| + |dy|、f + |dx| (或 |dy|)
    always @(posedge clk) begin
        hc_n0 <= cnt * F_PX;
        mc_n0 <= mn * F_PX * 16;             // 商帶 4 bit 小數
        hc_d0 <= comp ? F_PX + {2'b0, adx} + {2'b0, ady} : F_PX;
        mc_d0 <= !comp ? F_PX : (w < h) ? F_PX + {2'b0, adx} : F_PX + {2'b0, ady};
    end

    // ---- 循序計算
    reg  [5:0]  st = 6'd0;
    reg  [27:0] nf, no, ng, na;            // 被除數 (餘數)
    reg  [21:0] df, dn;
    reg  [12:0] dg;
    reg  [11:0] da;
    reg  [6:0]  qf, qo, qg, qa;           // 百分比 (上限 127)
    reg  [27:0] sq_n;                  // 開根號: sqrt(N' * 256) = sqrt(N') * 16
    reg  [27:0] sq_r;
    reg  [27:0] sq_b;
    reg  [10:0] mn_l;
    reg         rect_l, tiny_l, v_l;
    reg  [7:0]  shp;
    wire [2:0]  di = 3'd7 - st[2:0];   // st 1..7 -> 位元 6..0
    wire [4:0]  ci = 5'd20 - st[4:0];  // st 1..20 -> 位元 19..0 (補償除法)
    reg  [31:0] hc_n, mc_n;
    reg  [12:0] hc_d, mc_d;
    reg  [19:0] hc_q, mc_q;
    wire [44:0] hc_s = {32'd0, hc_d} << ci;
    wire [44:0] mc_s = {32'd0, mc_d} << ci;
    wire [27:0] df_s = {6'd0, df} << di;
    wire [27:0] dn_s = {6'd0, dn} << di;
    wire [27:0] dg_s = {15'd0, dg} << di;
    wire [27:0] da_s = {16'd0, da} << di;
    wire [28:0] sq_t = {1'b0, sq_r} + {1'b0, sq_b};
    wire [7:0]  fo   = {1'b0, qf} + {1'b0, qo};
    reg  [23:0] szm;

    always @(posedge clk) begin
        st <= st + 6'd1;
        if (st == 6'd0) begin
            hc_n <= hc_n0; hc_d <= hc_d0; hc_q <= 20'd0;
            mc_n <= mc_n0; mc_d <= mc_d0; mc_q <= 20'd0;
            nf <= {1'b0, n100}; no <= {1'b0, n100}; ng <= {8'd0, d100}; na <= {9'd0, a100}; da <= whs;
            df <= area; dn <= {2'b0, oct}; dg <= wh2;
            qf <= 7'd0; qo <= 7'd0; qg <= 7'd0; qa <= 7'd0;
            mn_l <= mn; rect_l <= rect; tiny_l <= tiny; v_l <= v1;
        end else begin
            if (st <= 6'd7) begin
                if (nf >= df_s) begin nf <= nf - df_s; qf[di] <= 1'b1; end
                if (no >= dn_s) begin no <= no - dn_s; qo[di] <= 1'b1; end
                if (ng >= dg_s) begin ng <= ng - dg_s; qg[di] <= 1'b1; end
                if (na >= da_s) begin na <= na - da_s; qa[di] <= 1'b1; end
            end
            if (st <= 6'd20) begin
                if ({13'd0, hc_n} >= hc_s) begin hc_n <= hc_n - hc_s[31:0]; hc_q[ci] <= 1'b1; end
                if ({13'd0, mc_n} >= mc_s) begin mc_n <= mc_n - mc_s[31:0]; mc_q[ci] <= 1'b1; end
            end
            if (st == 6'd21) begin
                sq_n <= {hc_q, 8'd0}; sq_r <= 28'd0; sq_b <= 28'h4000000;
            end
            if (st >= 6'd22 && st <= 6'd35) begin
                if ({1'b0, sq_n} >= sq_t) begin
                    sq_n <= sq_n - sq_t[27:0];
                    sq_r <= (sq_r >> 1) + sq_b;
                end else
                    sq_r <= sq_r >> 1;
                sq_b <= sq_b >> 2;
            end
            if (st == 6'd36) begin
                if (!v_l)                                  shp <= "-";
                else if (tiny_l)                           shp <= "?";
                else if (qf >= TH_TRI && (qa >= TH_ASYM_H || (qa >= TH_ASYM && fo < TH_TRI_FO)))
                                                           shp <= "T";   // 陰影/側面讓方塊略不對稱時仍判成方形
                else if (qg >= TH_DIAG && qf >= TH_SQUARE) shp <= rect_l ? "R" : "S";
                else if (qf >= TH_FULL)                    shp <= rect_l ? "R" : "S";   // 方塊 + 側面
                else if (qo >= TH_CIRC_O && qf >= TH_CIRC_F) shp <= "C";
                else if (fo >= TH_ROT)                     shp <= rect_l ? "R" : "S";
                else if (qf >= TH_TRI)                     shp <= "T";
                else                                       shp <= "?";
            end
            if (st == 6'd37) begin
                case (shp)
                    "S": szm <= {1'b0, sq_r[14:0], 8'd0};
                    "C": szm <= sq_r[14:0] * 9'd289;     // x 1.128
                    "T": szm <= sq_r[14:0] * 9'd389;     // x 1.520
                    "-": szm <= 24'd0;
                    default: szm <= {1'b0, mc_q[14:0], 8'd0};   // 長方形、無法判斷: 短邊 (已補償)
                endcase
            end
            if (st == 6'd38) begin
                shape <= shp;
                dbg   <= {qa, qg, qo, qf};
                size  <= szm[22:8] + {14'd0, szm[7]};   // 四捨五入
            end
        end
    end
endmodule
