`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// obj_match : 讓同一個物體在每張影像都用同一個編號，並保管物體表
//
//   blob_tracker 的順序是「先結束的先給」，同色的兩個方塊並排時，雜訊會讓它們的順序每張互換；
//   後面的平滑是照編號做的，兩個方塊就會混在一起。這裡和上一張影像比對位置，排回原來的編號:
//     同一種顏色裡，從「新、舊中心最近」的一對開始配，|dx| + |dy| 要小於舊外框的 (寬 + 高) / 2
//     配不到的新物體給這種顏色最小的空編號，same = 0 (後面的平滑重新開始)；沒有新物體的編號取消
//
//   每種顏色的編號各自從 0 開始。物體的資料放在 64 個位置的記憶體裡 (物體表)，不分顏色共用，
//   同一個物體一直待在同一個位置；map 記住「顏色 + 編號」放在哪個位置。一次比一對，數量再多電路也一樣大
//
//   start 給一個脈波，配完後 done (clear = 1: 當成沒有任何物體)。每色 3 個約 600 個時脈，
//   64 個都同色也不到 1.5 ms。計算期間 i_n 與結果表 (i_k 選第幾個，i_q 是內容) 必須保持不變
//
//   配完之後 (busy = 0) 可以用 rd_p 讀物體表: 下一個時脈 o_*，再下一個時脈寬、高、中心
//   walk 給一個脈波: 依「顏色、編號」的順序走過每個物體，w_v = 1 時 w_a / w_p 已經穩定 5 個時脈，之後再停 1 個時脈
// ---------------------------------------------------------------------------
module obj_match #(
    parameter integer PW = 96
)(
    input  wire            clk,
    input  wire            rst,
    input  wire            start,
    input  wire            clear,
    // 這張影像的結果 {顏色 2, y1, y0, x1, x0 各 11, pay}，pay 是跟著物體走的其他資料，內容不影響配對
    input  wire [6:0]      i_n,
    output reg  [5:0]      i_k,
    input  wire [PW+45:0]  i_q,
    // 物體表
    output reg  [63:0]     valid,               // 哪些位置有物體
    output wire [3:0]      any,                 // 每種顏色有沒有物體
    input  wire [5:0]      rd_p,
    output wire            o_same,              // 和上一張是同一個物體
    output wire [10:0]     o_x0, o_x1, o_y0, o_y1,
    output wire [PW-1:0]   o_pay,
    output reg  [10:0]     o_w, o_h, o_cx, o_cy,
    output reg             busy,
    output reg             done,
    // 依顏色、編號的順序走一遍
    input  wire            walk,
    output reg             w_busy,
    output reg             w_v,
    output reg  [7:0]      w_a,                 // {顏色, 編號}
    output reg  [5:0]      w_p,                 // 在物體表的哪個位置
    output reg             w_done
);
    `include "low64.vh"
    localparam [3:0] S_IDLE = 4'd0, S_GET  = 4'd1, S_ROUND = 4'd2, S_OLD  = 4'd3, S_CMP  = 4'd4, S_PAIR = 4'd5, S_NEXT = 4'd6,
                     S_NEW  = 4'd7, S_FREE = 4'd8, S_LOAD  = 4'd9, S_PUT  = 4'd10, S_WALK = 4'd11, S_WOUT = 4'd12;
    reg  [3:0]     st;
    reg            fresh;                       // 0 = 和舊的配對，1 = 剩下的放進空的編號
    reg  [1:0]     c;                           // 顏色
    reg  [6:0]     k;
    reg  [2:0]     w;                           // 還要等幾個時脈

    reg  [63:0]    nm  [0:3];                   // 每種顏色還沒放好的新物體 (結果表的第幾個)
    reg  [63:0]    idv [0:3];                   // 每種顏色有哪些編號在用
    reg  [63:0]    om;                          // 這種顏色的舊編號，還沒配到的
    reg  [63:0]    jr;                          // 還要看的編號 (放新物體時: 空的編號)
    reg  [5:0]     id, p;                       // 編號、在物體表的位置
    (* ram_style = "distributed" *) reg [5:0] map [0:255];
    wire [5:0]     map_q = map[{c, id}];
    assign any = {|idv[3], |idv[2], |idv[1], |idv[0]};

    // ---- 物體表 {same, y1, y0, x1, x0, pay}
    localparam integer TW = PW + 45;
    (* ram_style = "distributed" *) reg [TW-1:0] tab [0:63];
    reg  [TW-1:0]  tq;
    reg            psame;
    wire [5:0]     tab_a = busy ? p : rd_p;
    wire [11:0]    sum_x = {1'b0, o_x0} + {1'b0, o_x1}, sum_y = {1'b0, o_y0} + {1'b0, o_y1};
    assign {o_same, o_y1, o_y0, o_x1, o_x0, o_pay} = tq;
    always @(posedge clk) begin
        if (st == S_PUT) begin tab[p] <= {psame, i_q[PW+43:0]}; map[{c, id}] <= p; end
        tq   <= tab[tab_a];
        o_w  <= o_x1 - o_x0 + 11'd1;  o_h  <= o_y1 - o_y0 + 11'd1;
        o_cx <= sum_x[11:1];          o_cy <= sum_y[11:1];
    end

    // ---- 舊的一個 (停住) 和每個新的比，每個時脈一個: kr 還沒比的 -> i_k -> 外框 -> 中心 * 2 -> 差 -> 距離 * 2
    reg  [63:0]    kr;
    reg            v0, v1, v2, v3, v4;
    reg  [5:0]     k1, k2, k3, k4;
    reg  [10:0]    nx0, nx1, ny0, ny1;
    reg  [11:0]    nsx, nsy, osx, osy, lim, adx, ady;
    reg  [12:0]    d2;
    reg            bv;                          // 目前最近的一對
    reg  [12:0]    bd;
    reg  [5:0]     bk, bid, bp;
    wire           feed = (st == S_CMP) && (w == 3'd0) && (kr != 64'd0);
    always @(posedge clk) begin
        k1 <= i_k; k2 <= k1; k3 <= k2; k4 <= k3;
        {ny1, ny0, nx1, nx0} <= i_q[PW +: 44];
        nsx <= {1'b0, nx0} + {1'b0, nx1};               nsy <= {1'b0, ny0} + {1'b0, ny1};
        adx <= (nsx > osx) ? nsx - osx : osx - nsx;     ady <= (nsy > osy) ? nsy - osy : osy - nsy;
        d2  <= {1'b0, adx} + {1'b0, ady};
        if (st == S_CMP && w == 3'd1) begin
            osx <= sum_x; osy <= sum_y;
            lim <= {1'b0, o_x1 - o_x0} + {1'b0, o_y1 - o_y0} + 12'd2;                    // 舊外框的寬 + 高
        end
        if (rst) {v0, v1, v2, v3, v4} <= 5'd0;
        else begin v0 <= feed; v1 <= v0; v2 <= v1; v3 <= v2; v4 <= v3; end
    end

    wire [5:0]     jlow = low64(jr);
    wire [5:0]     klow = low64(kr);
    integer        i;
    always @(posedge clk) begin
        done <= 1'b0; w_v <= 1'b0; w_done <= 1'b0;
        if (rst) begin
            st <= S_IDLE; busy <= 1'b0; w_busy <= 1'b0; fresh <= 1'b0; c <= 2'd0; k <= 7'd0; w <= 3'd0;
            om <= 64'd0; jr <= 64'd0; kr <= 64'd0; id <= 6'd0; p <= 6'd0; psame <= 1'b0; valid <= 64'd0;
            bv <= 1'b0; bd <= 13'd0; bk <= 6'd0; bid <= 6'd0; bp <= 6'd0; i_k <= 6'd0; w_a <= 8'd0; w_p <= 6'd0;
            for (i = 0; i < 4; i = i + 1) begin nm[i] <= 64'd0; idv[i] <= 64'd0; end
        end else begin
            if (v4 && d2 < {1'b0, lim} && (!bv || d2 < bd)) begin bv <= 1'b1; bd <= d2; bk <= k4; bid <= id; bp <= p; end
            case (st)
                S_IDLE: if (start) begin
                    busy <= 1'b1; k <= clear ? 7'd0 : i_n; i_k <= 6'd0; w <= 3'd1; c <= 2'd0; fresh <= 1'b0; valid <= 64'd0;
                    for (i = 0; i < 4; i = i + 1) nm[i] <= 64'd0;
                    om <= idv[0]; st <= S_GET;
                end else if (walk) begin
                    w_busy <= 1'b1; c <= 2'd0; jr <= idv[0]; st <= S_WALK;
                end
                // ---------------- 看每個新物體是什麼顏色 (k = 還有幾個)
                S_GET: if (k == 7'd0) st <= S_ROUND;
                       else if (w != 3'd0) w <= w - 3'd1;
                       else begin nm[i_q[PW+45 -: 2]][i_k] <= 1'b1; i_k <= i_k + 6'd1; k <= k - 7'd1; w <= 3'd1; end
                // ---------------- 比每一對，最近的配好，再找下一對
                S_ROUND: begin bv <= 1'b0; jr <= (nm[c] == 64'd0) ? 64'd0 : om; st <= S_OLD; end
                S_OLD: if (jr == 64'd0) st <= S_PAIR;
                       else begin id <= jlow; jr <= jr & (jr - 64'd1); w <= 3'd3; st <= S_CMP; end
                S_CMP: begin
                    if (w == 3'd3) p <= map_q;                                            // -> 讀出舊的外框 -> 中心、範圍
                    if (w == 3'd1) kr <= nm[c];
                    if (w != 3'd0) w <= w - 3'd1;
                    else if (feed) begin i_k <= klow; kr <= kr & (kr - 64'd1); end
                    else if (!(v0 | v1 | v2 | v3 | v4)) st <= S_OLD;
                end
                S_PAIR: if (bv) begin
                            id <= bid; p <= bp; i_k <= bk; psame <= 1'b1; w <= 3'd1; st <= S_LOAD;
                            om[bid] <= 1'b0; nm[c][bk] <= 1'b0;
                        end else begin idv[c] <= idv[c] & ~om; st <= S_NEXT; end          // 沒配到的舊編號取消
                S_NEXT: begin                                                             // 換下一種顏色；四色都配完，再放新的
                    c <= c + 2'd1; om <= idv[c + 2'd1];
                    if (c == 2'd3) fresh <= 1'b1;
                    if (c == 2'd3 && fresh) begin st <= S_IDLE; busy <= 1'b0; done <= 1'b1; end
                    else st <= (c == 2'd3 || fresh) ? S_NEW : S_ROUND;
                end
                // ---------------- 剩下的新物體放進空的編號、空的位置
                S_NEW: begin kr <= nm[c]; jr <= ~idv[c]; st <= (nm[c] == 64'd0) ? S_NEXT : S_FREE; end
                S_FREE: begin
                    i_k <= klow; nm[c][klow] <= 1'b0;
                    id <= jlow; idv[c][jlow] <= 1'b1; p <= low64(~valid);
                    psame <= 1'b0; w <= 3'd1; st <= S_LOAD;
                end
                S_LOAD: begin w <= w - 3'd1; if (w == 3'd0) st <= S_PUT; end               // 等 i_q
                S_PUT:  begin valid[p] <= 1'b1; st <= fresh ? S_NEW : S_ROUND; end
                // ---------------- 走一遍
                S_WALK: if (jr == 64'd0) begin
                            c <= c + 2'd1; jr <= idv[c + 2'd1];
                            if (c == 2'd3) begin st <= S_IDLE; w_busy <= 1'b0; w_done <= 1'b1; end
                        end else begin id <= jlow; jr <= jr & (jr - 64'd1); w <= 3'd6; st <= S_WOUT; end
                S_WOUT: begin
                    if (w == 3'd6) begin w_a <= {c, id}; w_p <= map_q; end
                    if (w == 3'd1) w_v <= 1'b1;
                    w <= w - 3'd1;
                    if (w == 3'd0) st <= S_WALK;
                end
                default: st <= S_IDLE;
            endcase
        end
    end
endmodule
