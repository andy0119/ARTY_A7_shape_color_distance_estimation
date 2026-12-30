`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// shape_multi : 所有物體輪流使用同一個 shape_classify (每個約 1500 個時脈，64 個約 1 ms)
//   start 之後依序計算物體表裡每個有物體的位置，全部算完後 done 給一個脈波
//   p 是正在算的位置，下面的輸入是物體表中這個位置的資料 (p 換了 3 個時脈之後要保持不變)
//   算好的形狀、邊長放在記憶體裡，busy = 0 時用 rd_p 讀 (下一個時脈有效)
//
//   形狀穩定: 雜訊會讓剛好在判斷邊界的物體，每張影像判斷不同，標籤和距離就跟著跳。
//   同一個物體 (same = 1) 判斷不同時先沿用原來的形狀和邊長，「不同」比「相同」多 HOLD 張才換
//   (15 FPS 時約 0.3 秒)；剛出現或剛換過形狀的只要多 HOLD - 2 張，第一張剛好判錯才能很快改對。
//   原來是 '?' 就馬上換。fresh = 1: 邊長不能和以前的平均 (換了物體或形狀)
// ---------------------------------------------------------------------------
module shape_multi #(
    parameter integer F_PX = 690,
    parameter integer HOLD = 5          // 4..8，1 = 不穩定
)(
    input  wire        clk,
    input  wire        rst,
    input  wire        start,
    input  wire        comp,
    input  wire [63:0] valid,           // 物體表的哪些位置有物體
    output reg  [5:0]  p,
    input  wire        same,            // 和上一張是同一個物體
    input  wire [10:0] w, h, cx, cy,
    input  wire [19:0] cnt,
    input  wire [11:0] dp, dm,
    input  wire [19:0] oct,
    input  wire [11:0] asym,
    input  wire [5:0]  rd_p,
    output wire [7:0]  shape,
    output wire [14:0] size,
    output wire [27:0] dbg,             // 這一張的特徵 (沒有穩定過)
    output wire        fresh,
    output reg         busy,
    output reg         done
);
    `include "low64.vh"
    reg  [63:0] left;                   // 還沒算的位置
    reg         go, comp_l;
    reg  [2:0]  st;
    wire        e_done;
    wire [7:0]  e_shape;
    wire [14:0] e_size;
    wire [27:0] e_dbg;

    shape_classify #(.F_PX(F_PX)) u_eng (
        .clk(clk), .rst(rst), .start(go), .valid(1'b1), .w(w), .h(h), .cnt(cnt), .dp(dp), .dm(dm),
        .oct(oct), .asym(asym), .cx(cx), .cy(cy), .comp(comp_l),
        .shape(e_shape), .size(e_size), .dbg(e_dbg), .done(e_done));

    // 每個位置目前的 {hc, fresh, 形狀, 邊長, 特徵}。hc = 「不同」比「相同」多幾張 (剛開始從 NEW 算起)
    localparam [2:0] NEW = (HOLD > 3) ? 3'd2 : 3'd0;
    (* ram_style = "distributed" *) reg [54:0] tab [0:63];
    reg  [54:0] q;
    wire [2:0]  hc;
    wire [5:0]  tab_a = busy ? p : rd_p;
    assign {hc, fresh, shape, size, dbg} = q;
    wire        diff = (e_shape != shape);
    wire        keep = same && diff && (shape != "-") && (shape != "?") && (hc != HOLD - 1);
    wire [2:0]  hc_n = keep ? hc + 3'd1 : !(same && !diff) ? NEW : (hc != 3'd0) ? hc - 3'd1 : 3'd0;
    wire        we   = (st == 3'd6) && e_done;
    always @(posedge clk) begin
        q <= tab[tab_a];
        if (we) tab[p] <= {hc_n, !same || (diff && !keep), keep ? shape : e_shape, keep ? size : e_size, e_dbg};
    end

    always @(posedge clk) begin
        go   <= 1'b0;
        done <= 1'b0;
        if (rst) begin
            st <= 3'd0; busy <= 1'b0; comp_l <= 1'b0; p <= 6'd0; left <= 64'd0;
        end else case (st)
            3'd0: if (start) begin busy <= 1'b1; comp_l <= comp; left <= valid; st <= 3'd1; end
            3'd1: if (left == 64'd0) begin busy <= 1'b0; done <= 1'b1; st <= 3'd0; end
                  else begin p <= low64(left); left <= left & (left - 64'd1); st <= 3'd2; end
            3'd2: st <= 3'd3;                           // 等物體表讀出來，寬、高、中心算好
            3'd3: st <= 3'd4;
            3'd4: st <= 3'd5;
            3'd5: begin go <= 1'b1; st <= 3'd6; end
            default: if (e_done) st <= 3'd1;
        endcase
    end
endmodule
