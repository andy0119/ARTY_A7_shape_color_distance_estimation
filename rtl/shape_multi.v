`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// shape_multi : N 個物體輪流使用同一個 shape_classify (每個約 500 個時脈)
//   start 之後依序計算，全部算完時結果一起更新，done 給一個脈波
//   計算期間 (busy = 1) 輸入必須保持不變
//
//   形狀穩定: 雜訊會讓剛好在判斷邊界的物體，每張影像判斷不同，標籤和距離就跟著跳。
//   同一個物體 (same = 1) 判斷不同時先沿用原來的形狀和邊長，「不同」比「相同」多 HOLD 張才換
//   (15 FPS 時約 0.3 秒)；剛出現或剛換過形狀的只要多 HOLD - 2 張，第一張剛好判錯才能很快改對。
//   原來是 '?' 就馬上換。fresh = 1: 邊長不能和以前的平均 (換了物體或形狀)
// ---------------------------------------------------------------------------
module shape_multi #(
    parameter integer N    = 12,
    parameter integer F_PX = 690,
    parameter integer HOLD = 5          // 4..8，1 = 不穩定
)(
    input  wire            clk,
    input  wire            rst,
    input  wire            start,
    input  wire            comp,
    input  wire [N-1:0]    valid,
    input  wire [N-1:0]    same,        // 和上一張是同一個物體
    input  wire [N*11-1:0] w, h, cx, cy,
    input  wire [N*20-1:0] cnt,
    input  wire [N*12-1:0] dp, dm,
    input  wire [N*20-1:0] oct,
    input  wire [N*12-1:0] asym,
    output reg  [N*8-1:0]  shape,
    output reg  [N*15-1:0] size,
    output reg  [N*28-1:0] dbg,         // 這一張的特徵 (沒有穩定過)
    output reg  [N-1:0]    fresh,
    output reg             busy,
    output reg             done
);
    reg  [4:0]  i;
    reg         go, comp_l;
    reg  [2:0]  st;
    wire        e_done;
    wire [7:0]  e_shape;
    wire [14:0] e_size;
    wire [27:0] e_dbg;

    // 選出第 i 個物體 (打一級暫存器)
    reg         v1, s1;
    reg  [10:0] w1, h1, cx1, cy1;
    reg  [19:0] cnt1, oct1;
    reg  [11:0] dp1, dm1, asym1;
    reg  [7:0]  hs;                     // 這個編號目前的形狀、邊長
    reg  [14:0] hz;
    always @(posedge clk) begin
        v1    <= valid[i];         s1  <= same[i];
        hs    <= shape[i*8 +: 8];  hz  <= size[i*15 +: 15];
        w1    <= w  [i*11 +: 11];  h1  <= h  [i*11 +: 11];
        cx1   <= cx [i*11 +: 11];  cy1 <= cy [i*11 +: 11];
        cnt1  <= cnt[i*20 +: 20];  oct1 <= oct[i*20 +: 20];
        dp1   <= dp [i*12 +: 12];  dm1 <= dm [i*12 +: 12];
        asym1 <= asym[i*12 +: 12];
    end

    shape_classify #(.F_PX(F_PX)) u_eng (
        .clk(clk), .rst(rst), .start(go), .valid(v1), .w(w1), .h(h1), .cnt(cnt1), .dp(dp1), .dm(dm1),
        .oct(oct1), .asym(asym1), .cx(cx1), .cy(cy1), .comp(comp_l),
        .shape(e_shape), .size(e_size), .dbg(e_dbg), .done(e_done));

    // 形狀穩定
    localparam [2:0] NEW = (HOLD > 3) ? 3'd2 : 3'd0;
    reg  [2:0]  hc [0:N-1];             // 「不同」比「相同」多幾張 (剛開始從 NEW 算起)
    wire        diff = (e_shape != hs);
    wire        keep = v1 && s1 && diff && (hs != "-") && (hs != "?") && (hc[i] != HOLD - 1);
    integer     k;

    reg [N-1:0]    fresh_n;
    reg [N*8-1:0]  shape_n;
    reg [N*15-1:0] size_n;
    reg [N*28-1:0] dbg_n;

    always @(posedge clk) begin
        go   <= 1'b0;
        done <= 1'b0;
        if (rst) begin
            st <= 3'd0; i <= 5'd0; busy <= 1'b0; comp_l <= 1'b0;
            shape <= {N{8'h2D}}; size <= {N*15{1'b0}}; dbg <= {N*28{1'b0}};
            shape_n <= {N{8'h2D}}; size_n <= {N*15{1'b0}}; dbg_n <= {N*28{1'b0}}; fresh <= {N{1'b1}}; fresh_n <= {N{1'b1}};
            for (k = 0; k < N; k = k + 1) hc[k] <= NEW;
        end else case (st)
            3'd0: if (start) begin i <= 5'd0; busy <= 1'b1; comp_l <= comp; st <= 3'd1; end
            3'd1: st <= 3'd2;                       // 等輸入選擇暫存器
            3'd2: begin go <= 1'b1; st <= 3'd3; end
            3'd3: if (e_done) begin
                shape_n[i*8  +: 8]  <= keep ? hs : e_shape;
                size_n [i*15 +: 15] <= keep ? hz : e_size;
                fresh_n[i]          <= !s1 || (diff && !keep);
                hc[i]               <= keep ? hc[i] + 3'd1 : !(v1 && s1 && !diff) ? NEW : (hc[i] != 3'd0) ? hc[i] - 3'd1 : 3'd0;
                dbg_n  [i*28 +: 28] <= e_dbg;
                if (i == N - 1) st <= 3'd4;
                else begin i <= i + 5'd1; st <= 3'd1; end
            end
            default: begin
                shape <= shape_n; size <= size_n; dbg <= dbg_n; fresh <= fresh_n;
                busy <= 1'b0; done <= 1'b1; st <= 3'd0;
            end
        endcase
    end
endmodule
