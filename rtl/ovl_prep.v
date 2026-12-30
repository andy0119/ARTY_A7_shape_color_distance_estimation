`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// ovl_prep : (系統時脈域) 準備 HDMI 疊圖資料 (每個物體的外框、標籤位置、標籤內容)，寫進 hdmi_out 的疊圖記憶體
//
//   疊圖記憶體有兩份: 寫畫面沒在用的那一份 (第 ~ov_tgl 份)，寫完 ov_tgl 反相，像素域在垂直遮沒時換過去並回 ack
//     外框 ov_box = {顏色 2, y1, y0, x1, x0 各 11}
//     標籤 ov_lab = {格數 5, 顏色 2, 形狀 3, 有沒有距離 1, 距離前面有幾個 0 (不顯示) 2, 距離 BCD 20, Y 11, X 11}
//     ov_n = 幾個物體    ov_lv = 標籤的寫法 (每格 16x16，文字用物體的顏色):
//       0: 「紅_正方形_距離34.6cm」 認不出形狀的只寫「紅_未知」，不寫距離
//       1: 「方34.6」               物體多到 LV1 個以上，完整的標籤擺不下
//       2: 「方35」                 物體多到 LV2 個以上 (四捨五入到公分)
//
//   s_* 是物體清單 (依顏色、編號的順序，s_start 之後一次一個)，先存起來；hold = 0 之後一次處理一個物體:
//     距離 (mm) 轉 BCD (double-dabble，顯示成 cm 加一位小數) -> 標籤多寬 -> 找標籤位置
//   全部做完才送出去。12 個最久約 9000 個時脈，64 個最久約 3 ms；途中 hold = 1 (資料要變了) 就重來
//
//   標籤位置: 物體的正上方、正下方 (先靠左對齊，再靠右對齊)，再往外一行 ... 共 16 個，依序檢查
//     第 1 輪: 不能碰到已經放好的標籤，也不能蓋到別的物體
//     縮短的標籤多試 3 個: 寫在物體自己身上 (中間、上緣、下緣)
//     第 2 輪: 只要求不碰到別的標籤
//     都不行才放在正上方。要換到順序比目前更前面的位置時，多要求 STAY 點的空隙，
//     物體微微晃動時標籤才不會來回跳；縮短的標籤 (很擠) 在原來的位置只要沒真的碰到別的東西就留著
// ---------------------------------------------------------------------------
module ovl_prep #(
    parameter integer LV1 = 13,
    parameter integer LV2 = 33
)(
    input  wire        clk,
    input  wire        rst,
    input  wire        hold,         // 1 = 資料還在更新，先不要送
    input  wire        s_start,
    input  wire        s_v,
    input  wire [1:0]  s_c,          // 顏色
    input  wire [5:0]  s_p,          // 在物體表的位置 (同一個物體一直不變)
    input  wire        s_same,       // 和上一張是同一個物體
    input  wire [10:0] s_x0, s_x1, s_y0, s_y1,
    input  wire [7:0]  s_shape,
    input  wire [19:0] s_dist,       // mm
    input  wire        s_dv,
    output wire        ov_we,
    output wire [6:0]  ov_a,
    output wire [45:0] ov_box,
    output wire [54:0] ov_lab,
    output reg  [6:0]  ov_n,
    output reg  [1:0]  ov_lv,
    output reg         ov_tgl,
    input  wire        ack_tgl       // 來自像素域 (尚未同步)
);
    localparam [10:0] GAP  = 11'd4;      // 標籤與其他東西的空隙 (輪廓線在物體外 2~3 點)
    localparam [10:0] STAY = 11'd8;
    localparam [2:0]  S_IDLE = 3'd0, S_LOAD = 3'd1, S_BCD = 3'd2, S_TEXT = 3'd3,
                      S_CAND = 3'd4, S_CHK  = 3'd5, S_PUT = 3'd6, S_NEXT = 3'd7;
    reg  [2:0]  st;
    reg  [5:0]  o;                       // 正在處理的物體
    reg  [6:0]  cnt;                     // 有幾個物體
    reg  [1:0]  lv;
    reg  [6:0]  j;                       // 檢查對象

    // ---------------- 物體清單: 正在處理的一個、檢查對象的外框、放好的標籤 (左、右、上)、上次用的位置
    function [2:0] code(input [7:0] s);  // 形狀字元 -> 代號
        case (s) "S": code = 3'd0; "R": code = 3'd1; "C": code = 3'd2; "T": code = 3'd3; default: code = 3'd4; endcase
    endfunction
    (* ram_style = "distributed" *) reg [75:0] lst [0:63];
    (* ram_style = "distributed" *) reg [43:0] box [0:63];
    (* ram_style = "distributed" *) reg [32:0] lab [0:63];
    (* ram_style = "distributed" *) reg [5:0]  last [0:63];                    // 依物體表的位置，換了物體就歸零
    wire [75:0] lq = lst[o];
    wire [43:0] bq = box[j[5:0]];
    wire [32:0] aq = lab[j[5:0]];
    always @(posedge clk) if (s_v) begin
        lst[cnt[5:0]] <= {s_c, s_p, code(s_shape), s_dv, s_dist, s_y1, s_y0, s_x1, s_x0};
        box[cnt[5:0]] <= {s_y1, s_y0, s_x1, s_x0};
    end

    // ---------------- 交握: 送出 -> 等像素域在垂直遮沒期間換過去 -> 再做下一次
    (* ASYNC_REG = "TRUE" *) reg [2:0] ack_s = 3'b000;
    reg         wait_ack;
    reg  [15:0] tick;

    // ---------------- 目前的物體
    reg  [1:0]  c;
    reg  [5:0]  sp;
    reg  [2:0]  sh;
    reg         dv;
    reg  [10:0] x0, x1, y0, y1;
    reg  [16:0] bin;
    reg  [19:0] bcd;
    reg  [4:0]  it;
    wire [19:0] dm = lq[63:44];
    wire [19:0] adj;                     // 每個 BCD 位數 >= 5 先加 3，再左移
    genvar g;
    generate
        for (g = 0; g < 5; g = g + 1) begin : g_adj
            assign adj[g*4 +: 4] = (bcd[g*4 +: 4] >= 4'd5) ? bcd[g*4 +: 4] + 4'd3 : bcd[g*4 +: 4];
        end
    endgenerate

    // ---------------- 標籤幾格 (靠左緊排，不留空格)
    wire         z4 = (bcd[19:16] == 4'd0), z3 = z4 && (bcd[15:12] == 4'd0), z2 = z3 && (bcd[11:8] == 4'd0);
    wire [1:0]   nb = z2 ? 2'd3 : z3 ? 2'd2 : z4 ? 2'd1 : 2'd0;
    wire         two = (sh == 3'd2) || (sh == 3'd4);                       // 圓形、未知 只有 2 個字
    wire [4:0]   nch = (lv == 2'd0) ? (dv ? 5'd16 - {3'd0, nb} : 5'd5) - {4'd0, two} :
                       (lv == 2'd1) ? (dv ? 5'd7 - {3'd0, nb} : 5'd1) : (dv ? 5'd5 - {3'd0, nb} : 5'd1);
    reg  [4:0]   nc;
    reg  [1:0]   nz;
    wire [10:0]  wid = {2'd0, nc, 4'd0};                                   // 標籤寬 (點)

    // ---------------- 找位置
    reg  [5:0]  n;                       // [5:4] 0 第 1 輪、1 物體身上、2 第 2 輪  [3:2] 第幾行  [1] 1 = 靠右對齊  [0] 1 = 下方
    reg  [5:0]  keep;                    // 這個物體上次用的位置
    wire [10:0] row = {5'd0, n[3:2], 4'd0} + {7'd0, n[3:2], 2'd0};         // 一行 20 點
    wire [10:0] up  = 11'd20 + row, dn = y1 + 11'd5 + row;
    wire [10:0] xl  = (x0 + wid > 11'd640) ? 11'd640 - wid : x0;
    wire [10:0] xr  = (x1 + 11'd1 > wid) ? x1 + 11'd1 - wid : 11'd0;
    reg  [11:0] sx, sy;                  // 中心 * 2
    wire [10:0] xm  = sx[11:1], hw = {1'b0, wid[10:1]};
    wire [10:0] xc  = (xm < hw) ? 11'd0 : (xm + hw > 11'd640) ? 11'd640 - wid : xm - hw;
    wire [10:0] yc  = n[1] ? y1 - 11'd18 : n[0] ? y0 + 11'd3 : sy[11:1] - 11'd8;
    wire [5:0]  n_nx = (n == 6'd15) ? ((lv == 2'd0) ? 6'd32 : 6'd16) : (n == 6'd18) ? 6'd32 : n + 6'd1;
    reg  [10:0] lx, ly;
    reg  [10:0] ga;                      // 要求的空隙
    reg  [10:0] xe, ye;                  // 標籤右、下邊界 + 空隙
    reg         av, bv, hit;
    reg  [10:0] a0, a1, a2, a3;          // 放好的標籤 左、右、上、下 (右、下已加上空隙)
    reg  [10:0] b0, b1, b2, b3;          // 其他物體的外框

    assign ov_we  = (st == S_PUT) && !hold;
    assign ov_a   = {~ov_tgl, o};
    assign ov_box = {c, y1, y0, x1, x0};
    assign ov_lab = {nc, c, sh, dv, nz, bcd, ly, lx};
    always @(posedge clk) begin
        if (ov_we) lab[o] <= {ly, lx + wid, lx};
        if (s_v ? !s_same : ov_we) last[s_v ? s_p : sp] <= s_v ? 6'd0 : keep;       // 找到位置之後 keep 就是新的位置
    end

    always @(posedge clk) begin
        ack_s <= {ack_s[1:0], ack_tgl};
        // 檢查 (兩級): 取出第 j 個對象 -> 比較。同時看第 j 個放好的標籤和第 j 個物體
        av <= (st == S_CHK) && (j < {1'b0, o});
        bv <= (st == S_CHK) && (j < cnt) && (j[5:0] != o) && !n[5];                 // 第 2 輪不檢查物體
        a0 <= aq[10:0];  a1 <= aq[21:11] + ga;          a2 <= aq[32:22];  a3 <= aq[32:22] + 11'd16 + ga;
        b0 <= bq[10:0];  b1 <= bq[21:11] + 11'd1 + ga;  b2 <= bq[32:22];  b3 <= bq[43:33] + 11'd1 + ga;
        sx <= {1'b0, x0} + {1'b0, x1};  sy <= {1'b0, y0} + {1'b0, y1};
        if (rst) begin
            ov_tgl <= 1'b0; ov_n <= 7'd0; ov_lv <= 2'd0; wait_ack <= 1'b0; tick <= 16'd0;
            st <= S_IDLE; o <= 6'd0; cnt <= 7'd0; lv <= 2'd0; hit <= 1'b0;
        end else begin
            tick <= tick + {15'd0, !tick[15]};
            if (wait_ack && ack_s[2] == ov_tgl) wait_ack <= 1'b0;
            if (s_start)  cnt <= 7'd0;
            else if (s_v) cnt <= cnt + 7'd1;
            if (hold) st <= S_IDLE;
            else case (st)
                S_IDLE: begin
                    o <= 6'd0;
                    if (tick[15] && !wait_ack) begin
                        // 數量在交界上來回時不要一直換寫法: 變短之後要再少幾個才變回來
                        if (cnt >= LV2 || (lv == 2'd2 && cnt >= LV2 - 4)) lv <= 2'd2;
                        else if (cnt >= LV1 || (lv != 2'd0 && cnt >= LV1 - 2)) lv <= 2'd1;
                        else lv <= 2'd0;
                        st <= (cnt == 7'd0) ? S_NEXT : S_LOAD;
                    end
                end
                S_LOAD: begin
                    {c, sp, sh, dv} <= lq[75:64];
                    {y1, y0, x1, x0} <= lq[43:0];
                    keep <= last[lq[73:68]];
                    // 只寫到公分時先加 5 mm，再去掉最後一位
                    bin <= (dm > 20'd99994) ? ((lv == 2'd2 || dm > 20'd99999) ? 17'd99999 : dm[16:0]) : dm[16:0] + ((lv == 2'd2) ? 17'd5 : 17'd0);
                    bcd <= 20'd0; it <= 5'd17; n <= 6'd0;
                    st  <= S_BCD;
                end
                S_BCD: begin
                    bcd <= {adj[18:0], bin[16]};
                    bin <= {bin[15:0], 1'b0};
                    it  <= it - 5'd1;
                    if (it == 5'd1) st <= S_TEXT;
                end
                S_TEXT: begin nc <= nch; nz <= nb; st <= S_CAND; end
                S_CAND: begin
                    lx  <= n[4] ? xc : n[1] ? xr : xl;
                    ly  <= n[4] ? yc : n[0] ? dn : y0 - up;
                    ga  <= (n < keep) ? GAP + STAY : (n == keep && n != 6'd0 && lv != 2'd0) ? 11'd1 : GAP;
                    j   <= 7'd0;
                    st  <= S_CHK;
                    // 超出畫面 (小於 0 會變成很大的數)。要換回前面的位置時，離畫面邊緣也要多 STAY 點
                    hit <= n[4] ? (yc > 11'd464) : n[0] ? (dn > ((n < keep) ? 11'd464 - STAY : 11'd464)) : (y0 < up + ((n < keep) ? STAY : 11'd0));
                end
                S_CHK: begin
                    xe  <= lx + wid + ga; ye <= ly + 11'd16 + ga;
                    if ((av && lx < a1 && a0 < xe && ly < a3 && a2 < ye) ||
                        (bv && lx < b1 && b0 < xe && ly < b3 && b2 < ye)) hit <= 1'b1;
                    if (hit || j == cnt + 7'd1) begin
                        if (!hit)            begin st <= S_PUT; keep <= n; end
                        else if (n != 6'd47) begin st <= S_CAND; n <= n_nx; end
                        else if (keep != 6'd0) begin st <= S_CAND; n <= 6'd0; keep <= 6'd0; end     // 不要求額外空隙，重找
                        else begin                                         // 真的沒位置
                            st <= S_PUT; lx <= xl;
                            ly <= (y0 >= 11'd20) ? y0 - 11'd20 : (y1 > 11'd459) ? 11'd460 : y1 + 11'd5;
                        end
                    end else j <= j + 7'd1;
                end
                S_PUT: st <= S_NEXT;                                       // 寫進疊圖記憶體
                S_NEXT: if (cnt != 7'd0 && {1'b0, o} != cnt - 7'd1) begin o <= o + 6'd1; st <= S_LOAD; end
                        else begin
                            ov_tgl <= ~ov_tgl; ov_n <= cnt; ov_lv <= lv; wait_ack <= 1'b1; tick <= 16'd0; st <= S_IDLE;
                        end
            endcase
        end
    end
endmodule
