`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// shape_classify : 判斷形狀，並估計物體「邊長」的像素數 (給測距用)
//   start 一個脈波開始計算，約 1500 個時脈後 done (不補償時約 400)；計算期間輸入必須保持不變
//
//   1. 長短邊 (不受旋轉影響)
//      由四個方向的寬度: 水平 w、垂直 h、對角 dp (x+y 的範圍)、dm (x-y 的範圍)
//      長 a、寬 b、轉 t 度的長方形:
//        w + h       = (a+b) (cos + sin)      (dp + dm)/2 = (a+b) max(cos, sin)
//        |w - h|     = (a-b) |cos - sin|      |dp - dm|/2 = (a-b) min(cos, sin)
//      所以 S = a+b = sqrt(V^2 + (w+h-V)^2)          V = (dp+dm)/2
//           D = a-b = sqrt(p^2 + (|w-h|+p)^2)        p = |dp-dm|/2
//      長寬比 > 1.4  <=>  6 D > S
//
//   2. 立體側面補償 (comp = 1)
//      相機垂直往下看時，物體 (高 = 邊長 b) 的側面朝畫面中心露出來。外框靠中心那一側的邊
//      離畫面中心 e 像素時，側面寬 v = e * b / f (物體跨過畫面中心線時看不到，v = 0)
//        水平 ex = |cx - CX0| - w/2，垂直 ey 同理，小於 0 算 0
//        對角 ep = |dx + dy| - dp/2，em = |dx - dy| - dm/2   (dx = cx - CX0, dy = cy - CY0)
//      四個方向的寬度、輪廓面積、八角形面積都扣掉側面，之後的判斷都用扣完的「頂面」
//      b 要先知道形狀才算得準 (圓是直徑、三角形是高)，所以重複 3 次:
//        第 1 次用原始外框估 b，第 2、3 次用上一次算出的邊長。平的紙片沒有側面，把 comp 設 0
//
//   3. 比值 (百分比): N = 輪廓面積
//        f = N/(w*h)   o = N/八角形面積   g = (dp+dm)/(2(w+h))   a = 切角不對稱度/(w+h)
//        r = N/(a*b) = 4N/(S^2-D^2)   方/長方 約 1.0，圓 1.34，三角形比長方形小
//      判斷順序:
//        a >= 0.30，或 a >= 0.15 且 f+o < 1.25，或 a >= 0.24 且 f+o < 1.34，
//        或 a >= 0.20 且 f+o < 1.46 且 r < 1.12 (遠處邊緣模糊的三角形)          -> 'T'
//            (方、圓、長方形中心對稱，a 約 0；正三角形任何角度 a >= 0.32，底 3.5 高 2 的三角形 a >= 0.19)
//        長寬比 > 1.4 且 r 在 0.85~1.18                 -> 'R' (任何角度)
//        g >= TH_DIAG 且 f >= TH_SQUARE，或 f >= TH_FULL -> 'S' / 'R' (正放)
//        o >= TH_CIRC_O 且 f >= TH_CIRC_F，或 r >= 1.17 且 f >= 0.60            -> 'C'
//        f+o >= TH_ROT，或 r 在 0.85~1.18 且 a < 0.15    -> 'S' / 'R' (斜放)
//        f >= TH_TRI -> 'T'，其他 '?'；無物體 '-'，太小 '?' ('?' 不知道該用哪個邊長，size 給 0，就不會有距離)
//
//   4. 邊長 (輸出帶 4 bit 小數；遠處的方塊只有二十幾個像素，取整數會差到 4%)
//        正方形 sqrt(N)   圓形 (直徑) sqrt(N)*1.128   三角形 (高) sqrt(N)*1.069
//          三角形是底 3.5 cm、高 2 cm: 面積 3.5 cm^2，高 = sqrt(N) * 2/sqrt(3.5)。換別的三角形要改 TRI_K
//        長方形、無法判斷: 短邊 = N / a
// ---------------------------------------------------------------------------
module shape_classify #(
    parameter integer TH_DIAG   = 82,
    parameter integer TH_SQUARE = 65,
    parameter integer TH_CIRC_O = 88,
    parameter integer TH_CIRC_F = 70,
    parameter integer TH_CIRC_R = 117,
    parameter integer TH_CIRC_L = 60,
    parameter integer TH_ROT    = 122,
    parameter integer TH_TRI    = 35,
    parameter integer TH_ASYM   = 15,
    parameter integer TH_ASYM_L = 20,
    parameter integer TH_ASYM_M = 24,
    parameter integer TH_ASYM_H = 30,
    parameter integer TH_TRI_FO = 125,
    parameter integer TH_TRI_FM = 134,
    parameter integer TH_TRI_FL = 146,
    parameter integer TH_TRI_R  = 112,
    parameter integer TH_FULL   = 86,
    parameter integer TH_BOX_L  = 85,
    parameter integer TH_BOX_H  = 118,
    parameter integer MIN_SIDE  = 12,
    parameter integer TRI_K     = 274,    // 三角形: 256 * 2 cm / sqrt(面積 cm^2) = 256 * 2 / sqrt(3.5)
    parameter integer F_PX      = 690,    // 側面補償用的焦距 (像素)
    parameter integer CX0       = 320,    // 畫面中心
    parameter integer CY0       = 240
)(
    input  wire        clk,
    input  wire        rst,
    input  wire        start,
    input  wire        valid,
    input  wire [10:0] w,
    input  wire [10:0] h,
    input  wire [19:0] cnt,            // 輪廓面積
    input  wire [11:0] dp,             // x+y 的範圍 (最大 - 最小)
    input  wire [11:0] dm,             // x-y 的範圍
    input  wire [19:0] oct,            // 八角形面積
    input  wire [11:0] asym,           // 切角不對稱度
    input  wire [10:0] cx,             // 外框中心 (640x480 座標)
    input  wire [10:0] cy,
    input  wire        comp,           // 1 = 立體側面補償
    output reg  [7:0]  shape,          // ASCII
    output reg  [14:0] size,           // 邊長 (像素 * 16)
    output reg  [27:0] dbg,            // 除錯: {a, g, o, f} 百分比
    output reg         done
);
    // ---- 共用乘法器: 設好 ma / mb 之後第 2 個狀態可讀 mp
    reg  [15:0] ma, mb;
    reg  [31:0] mp;
    always @(posedge clk) mp <= ma * mb;

    // ---- 共用循序除法器 (32 / 28 bit，32 個時脈)
    reg         dv_go, dv_busy;
    reg  [5:0]  dv_n;
    reg  [31:0] dv_a, dv_q;
    reg  [27:0] dv_b;
    reg  [28:0] dv_r;
    wire [28:0] dv_rs = {dv_r[27:0], dv_q[31]};
    always @(posedge clk) begin
        if (rst) dv_busy <= 1'b0;
        else if (dv_go) begin dv_q <= dv_a; dv_r <= 29'd0; dv_n <= 6'd32; dv_busy <= 1'b1; end
        else if (dv_busy) begin
            if (dv_rs >= {1'b0, dv_b}) begin dv_r <= dv_rs - {1'b0, dv_b}; dv_q <= {dv_q[30:0], 1'b1}; end
            else                       begin dv_r <= dv_rs;                dv_q <= {dv_q[30:0], 1'b0}; end
            dv_n <= dv_n - 6'd1;
            if (dv_n == 6'd1) dv_busy <= 1'b0;
        end
    end
    wire [6:0] dv_pct = (dv_q > 32'd127) ? 7'd127 : dv_q[6:0];

    // ---- 共用循序開根號 (32 bit -> 16 bit，16 個時脈)
    reg         sq_go, sq_busy;
    reg  [31:0] sq_a, sq_n, sq_r, sq_b;
    wire [32:0] sq_t = {1'b0, sq_r} + {1'b0, sq_b};
    always @(posedge clk) begin
        if (rst) sq_busy <= 1'b0;
        else if (sq_go) begin sq_n <= sq_a; sq_r <= 32'd0; sq_b <= 32'h40000000; sq_busy <= 1'b1; end
        else if (sq_busy) begin
            if ({1'b0, sq_n} >= sq_t) begin sq_n <= sq_n - sq_t[31:0]; sq_r <= (sq_r >> 1) + sq_b; end
            else                      sq_r <= sq_r >> 1;
            sq_b <= sq_b >> 2;
            if (sq_b[0]) sq_busy <= 1'b0;
        end
    end

    // ---- 主狀態機。長度都是 Q4 (像素 * 16)，面積是 Q4 (像素^2 * 16)
    reg  [5:0]  pc;
    reg  [1:0]  it;                         // 0 = 原始外框，1..3 = 第幾次扣掉側面 (3 = 最後一次)
    reg  [15:0] ww, hh, pp, mm;             // 四個方向的寬度
    reg  [15:0] ex, ey, ep, em, vx, vy, vp, al, be;
    reg         same;                       // 中心往畫面中央的方向是 (1,1) 還是 (1,-1)
    reg  [15:0] uu, vv, vc, p, q, dwh;
    reg  [31:0] s2, d2;
    reg  [15:0] ss, dd, b1;
    reg  [23:0] nn, oo;                     // N、八角形面積
    reg  [31:0] sw;
    reg         rect;
    reg  [6:0]  qf, qo, qg, qa, qr;
    reg  [7:0]  shp;
    reg  [23:0] szm;
    wire        idle = !dv_go && !dv_busy && !sq_go && !sq_busy;
    wire [7:0]  fo   = {1'b0, qf} + {1'b0, qo};
    wire        box  = (qr >= TH_BOX_L) && (qr <= TH_BOX_H);
    wire [10:0] adx  = (cx > CX0) ? cx - CX0 : CX0 - cx;
    wire [10:0] ady  = (cy > CY0) ? cy - CY0 : CY0 - cy;
    wire        sgn  = ((cx >= CX0) == (cy >= CY0));            // dx、dy 同號
    wire [11:0] ads  = {1'b0, adx} + {1'b0, ady};
    wire [11:0] add  = (adx > ady) ? {1'b0, adx - ady} : {1'b0, ady - adx};
    wire [12:0] adp  = {sgn ? ads : add, 1'b0};                 // 2 * |dx + dy|
    wire [12:0] adm  = {sgn ? add : ads, 1'b0};                 // 2 * |dx - dy|
    wire [12:0] wp   = {1'b0, dp} + 13'd1, wm = {1'b0, dm} + 13'd1;
    wire [15:0] w_0  = {1'b0, w, 4'd0}, h_0 = {1'b0, h, 4'd0};  // 沒有扣側面的寬度
    wire [15:0] p_0  = {wp[11:0], 4'd0}, m_0 = {wm[11:0], 4'd0};

    function [31:0] x100(input [23:0] v);
        x100 = {2'd0, v, 6'd0} + {3'd0, v, 5'd0} + {6'd0, v, 2'd0};
    endfunction
    function [23:0] sub_min(input [23:0] a, input [31:0] b);      // a - b，至少 1 像素^2
        sub_min = ({8'd0, a} > b + 32'd16) ? a - b[23:0] : 24'd16;
    endfunction
    function [15:0] sub_w(input [15:0] a, input [15:0] b);        // a - b，至少 1 像素
        sub_w = ({1'b0, a} > {1'b0, b} + 17'd16) ? a - b : 16'd16;
    endfunction
    wire [14:0] szq = szm[22:8] + {14'd0, szm[7]};                // 四捨五入

    always @(posedge clk) begin
        done <= 1'b0; dv_go <= 1'b0; sq_go <= 1'b0;
        if (rst) begin
            pc <= 6'd0; shape <= "-"; size <= 15'd0; dbg <= 28'd0;
        end else case (pc)
            6'd0: if (start) begin
                it <= comp ? 2'd0 : 2'd3;
                ww <= w_0; hh <= h_0; pp <= p_0; mm <= m_0;
                nn <= {cnt, 4'd0};                oo <= {oct, 4'd0};
                ex <= ({adx, 1'b0} > {1'b0, w}) ? {1'b0, {adx, 1'b0} - {1'b0, w}, 3'd0} : 16'd0;
                ey <= ({ady, 1'b0} > {1'b0, h}) ? {1'b0, {ady, 1'b0} - {1'b0, h}, 3'd0} : 16'd0;
                ep <= (adp > wp) ? {adp - wp, 3'd0} : 16'd0;
                em <= (adm > wm) ? {adm - wm, 3'd0} : 16'd0;
                same <= sgn;
                qf <= 7'd0; qo <= 7'd0; qg <= 7'd0; qa <= 7'd0; qr <= 7'd0;
                if (!valid)                              begin shp <= "-"; szm <= 24'd0; pc <= 6'd50; end
                else if (w < MIN_SIDE || h < MIN_SIDE)   begin shp <= "?"; szm <= 24'd0; pc <= 6'd50; end
                else pc <= 6'd1;
            end
            // ---------------- S 與 D
            6'd1: begin
                uu <= ww + hh; vv <= (pp + mm) >> 1;
                p  <= ((pp > mm) ? pp - mm : mm - pp) >> 1;
                dwh <= (ww > hh) ? ww - hh : hh - ww;
                pc <= 6'd2;
            end
            6'd2: begin vc <= (uu > vv) ? uu - vv : 16'd0; q <= dwh + p; pc <= 6'd3; end
            6'd3: begin ma <= vv; mb <= vv; pc <= 6'd4; end
            6'd4: begin ma <= vc; mb <= vc; pc <= 6'd5; end
            6'd5: begin s2 <= mp;      ma <= p; mb <= p; pc <= 6'd6; end
            6'd6: begin s2 <= s2 + mp; ma <= q; mb <= q; pc <= 6'd7; end
            6'd7: begin d2 <= mp; sq_a <= s2; sq_go <= 1'b1; pc <= 6'd8; end
            6'd8: begin d2 <= d2 + mp; pc <= 6'd9; end
            6'd9: if (idle) begin ss <= sq_r[15:0]; sq_a <= d2; sq_go <= 1'b1; pc <= 6'd10; end
            6'd10: if (idle) begin
                dd <= (sq_r[15:0] < ss) ? sq_r[15:0] : ss - 16'd1;
                pc <= (it != 2'd0) ? 6'd30 : 6'd11;
            end
            // ---------------- 第 1 次的 b 取 (S-D)/2 與 sqrt(N) 中較小的
            6'd11: begin b1 <= (ss - dd) >> 1; sq_a <= {4'd0, nn, 4'd0}; sq_go <= 1'b1; pc <= 6'd12; end
            6'd12: if (idle) begin
                if (sq_r[15:0] < b1) b1 <= sq_r[15:0];
                pc <= 6'd13;
            end
            // ---------------- 四個方向的側面寬: v = e * b / f (乘法比除法早一步準備好)
            6'd13: begin ma <= ex; mb <= b1; pc <= 6'd14; end
            6'd14: begin ma <= ey; pc <= 6'd15; end
            6'd15: begin dv_a <= mp; dv_b <= F_PX * 16; dv_go <= 1'b1; pc <= 6'd16; end
            6'd16: if (idle) begin vx <= dv_q[15:0]; dv_a <= mp; dv_go <= 1'b1; ma <= ep; pc <= 6'd17; end
            6'd17: if (idle) begin vy <= dv_q[15:0]; dv_a <= mp; dv_go <= 1'b1; ma <= em; pc <= 6'd18; end
            6'd18: if (idle) begin vp <= dv_q[15:0]; dv_a <= mp; dv_go <= 1'b1; pc <= 6'd19; end
            6'd19: if (idle) begin
                al <= (vx >= vy) ? vx - vy : vy - vx;
                be <= (vx >= vy) ? vy : vx;
                ww <= sub_w(w_0, vx); hh <= sub_w(h_0, vy);
                pp <= sub_w(p_0, vp); mm <= sub_w(m_0, dv_q[15:0]);
                nn <= {cnt, 4'd0};    oo <= {oct, 4'd0};
                pc <= 6'd20;
            end
            // 側面面積 = 沿 x 或 y 的位移 * 垂直方向寬度 + 沿對角的位移 * 對角寬度
            6'd20: begin ma <= al; mb <= (vx >= vy) ? hh : ww; pc <= 6'd21; end
            6'd21: begin ma <= be; mb <= same ? mm : pp;       pc <= 6'd22; end
            6'd22: begin sw <= mp;      ma <= al; mb <= be;    pc <= 6'd23; end
            6'd23: begin sw <= sw + mp; pc <= 6'd24; end
            6'd24: begin nn <= sub_min(nn, sw >> 4); sw <= sw + mp; pc <= 6'd25; end
            6'd25: begin oo <= sub_min(oo, sw >> 4); it <= it + 2'd1; pc <= 6'd1; end
            // ---------------- 比值
            6'd30: begin
                rect <= ({dd, 2'b00} + {dd, 1'b0} > {2'b00, ss});
                b1   <= (ss + dd) >> 1;                    // 長邊 a
                d2   <= (s2 > d2) ? (s2 - d2) >> 6 : 32'd1; // a*b (Q4)
                ma <= ww; mb <= hh; pc <= 6'd31;
            end
            6'd31: begin dv_a <= x100(nn); dv_b <= oo; dv_go <= 1'b1; pc <= 6'd32; end
            6'd32: if (idle) begin qo <= dv_pct; dv_b <= mp[31:4]; dv_go <= 1'b1; pc <= 6'd33; end
            6'd33: if (idle) begin qf <= dv_pct; dv_b <= (d2[27:0] == 28'd0) ? 28'd1 : d2[27:0]; dv_go <= 1'b1; pc <= 6'd34; end
            6'd34: if (idle) begin
                qr <= dv_pct;
                dv_a <= x100({8'd0, pp} + {8'd0, mm} - 24'd32); dv_b <= {11'd0, ww, 1'b0} + {11'd0, hh, 1'b0};
                dv_go <= 1'b1; pc <= 6'd35;
            end
            6'd35: if (idle) begin
                qg <= dv_pct;
                dv_a <= x100({8'd0, asym, 4'd0}); dv_b <= {12'd0, ww} + {12'd0, hh};
                dv_go <= 1'b1; pc <= 6'd36;
            end
            6'd36: if (idle) begin qa <= dv_pct; pc <= 6'd37; end
            // ---------------- 判斷
            6'd37: begin
                if (qf >= TH_TRI && (qa >= TH_ASYM_H || (qa >= TH_ASYM && fo < TH_TRI_FO) ||
                                     (qa >= TH_ASYM_M && fo < TH_TRI_FM) ||
                                     (qa >= TH_ASYM_L && fo < TH_TRI_FL && qr < TH_TRI_R && qg < TH_DIAG))) shp <= "T";
                else if (rect && box)                                       shp <= "R";
                else if ((qg >= TH_DIAG && qf >= TH_SQUARE) || qf >= TH_FULL) shp <= rect ? "R" : "S";
                else if ((qo >= TH_CIRC_O && qf >= TH_CIRC_F) ||
                         (qr >= TH_CIRC_R && qf >= TH_CIRC_L && qg < TH_DIAG)) shp <= "C";
                else if (fo >= TH_ROT || (box && qa < TH_ASYM))             shp <= rect ? "R" : "S";
                else if (qf >= TH_TRI)                                      shp <= "T";
                else                                                        shp <= "?";
                pc <= 6'd38;
            end
            // ---------------- 邊長
            6'd38: begin
                if (shp == "R" || shp == "?") begin dv_a <= {4'd0, nn, 4'd0}; dv_b <= {12'd0, b1}; dv_go <= 1'b1; end
                else                          begin sq_a <= {4'd0, nn, 4'd0}; sq_go <= 1'b1; end
                pc <= 6'd39;
            end
            6'd39: if (idle) begin
                case (shp)
                    "S":     szm <= {sq_r[15:0], 8'd0};
                    "C":     szm <= sq_r[14:0] * 9'd289;     // x 1.128
                    "T":     szm <= sq_r[14:0] * TRI_K[8:0];  // x 1.069
                    default: szm <= {dv_q[15:0], 8'd0};
                endcase
                pc <= 6'd40;
            end
            // 還沒算完 3 次: 用這次的邊長當物體高度，從原始外框重新扣一次側面
            6'd40: if (it != 2'd3) begin b1 <= {1'b0, szq}; pc <= 6'd13; end else pc <= 6'd50;
            6'd50: begin
                shape <= shp;
                dbg   <= {qa, qg, qo, qf};
                size  <= (shp == "?") ? 15'd0 : szq;
                done  <= 1'b1;
                pc    <= 6'd0;
            end
            default: pc <= 6'd0;
        endcase
    end
endmodule
