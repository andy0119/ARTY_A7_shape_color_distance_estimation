`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// outline : 沿著物體邊緣的輪廓線 (給 HDMI 畫面用，圓形就是圓框、轉斜的方塊就是斜框)
//
//   輸入是「每點屬於哪個顏色」(color_mask 修過邊的結果)，四色各自處理:
//     1. 平滑: 7x7 = 49 點中有 TH 點以上被認出來，才算是物體。
//        暗色方塊裡常有零星沒認出來的點、背景也有雜點，直接描邊會很亂
//     2. 描邊: 在物體外面、距離 2 點以內的點 (5x5 去掉四個角) 就是輪廓線，2 點寬
//   邊緣清楚的物體，平滑後會往外多 1 點，所以線和物體之間約有 1 點的空隙
//
//   需要往下看 5 列、往右看 5 點，所以送進 (x, y) 時，輸出的是 (x-5, y-5) 那一點的結果
//   (讀出時再對齊，見 hdmi_fb)；畫面最右 5 行、最下 5 列沒有輪廓線
//   要不要畫由 hdmi_out 決定: 只畫有效物體附近、顏色相同的線
// ---------------------------------------------------------------------------
module outline #(
    parameter integer TH = 20                // 49 點的 40%
)(
    input  wire       clk,
    input  wire       valid,                 // 只能在 640x480 範圍內為 1，每列都要從 x = 0 送到 639
    input  wire [9:0] x,
    input  wire [8:0] y,
    input  wire [3:0] m,                     // [0] 紅 [1] 綠 [2] 藍 [3] 黃
    output reg        o_line,                // valid 之後 4 個時脈
    output reg  [1:0] o_col                  // 線的顏色 (0..3)
);
    reg       v1 = 1'b0, v2 = 1'b0, v3 = 1'b0;
    reg       first1, first2, top1, top2;    // 每列第一點 / 第一列: 前面的資料當作 0
    reg [9:0] x1, x2;
    always @(posedge clk) begin
        v1 <= valid;  first1 <= (x == 10'd0);  top1 <= (y == 9'd0);  x1 <= x;
        v2 <= v1;     first2 <= first1;        top2 <= top1;         x2 <= x1;
        v3 <= v2;
    end

    // 前 6 列的 m，[3:0] 是上一列
    (* ram_style = "distributed" *) reg [23:0] lb1 [0:639];
    wire [27:0] c1 = {(y == 9'd0) ? 24'd0 : lb1[x], m};
    always @(posedge clk) if (valid) lb1[x] <= c1[23:0];

    // 前 4 列的平滑結果，[3:0] 是上一列
    (* ram_style = "distributed" *) reg [15:0] lb2 [0:639];
    wire [3:0]  f;
    wire [19:0] c2 = {top2 ? 16'd0 : lb2[x2], f};
    always @(posedge clk) if (v2) lb2[x2] <= c2[15:0];

    wire [3:0] e;
    genvar c;
    generate
        for (c = 0; c < 4; c = c + 1) begin : g_c
            // 第 1 級: 直的 7 點加總
            reg [2:0] cs;
            always @(posedge clk) if (valid)
                cs <= {2'b00, c1[c]}    + {2'b00, c1[c+4]}  + {2'b00, c1[c+8]} + {2'b00, c1[c+12]}
                    + {2'b00, c1[c+16]} + {2'b00, c1[c+20]} + {2'b00, c1[c+24]};
            // 第 2 級: 最近 7 行的總和 (加新的、減掉 7 行前的)
            reg [20:0] h;
            reg [5:0]  sum;                  // 0..49
            always @(posedge clk) if (v1) begin
                sum <= first1 ? {3'd0, cs}  : sum + {3'd0, cs} - {3'd0, h[20:18]};
                h   <= first1 ? {18'd0, cs} : {h[17:0], cs};
            end
            assign f[c] = (sum >= TH);
            // 第 3 級: 平滑結果的 5x5 視窗，每 5 bit 一行，最低 5 bit 是最新的一行
            reg [24:0] w;
            wire [4:0] col = {c2[c+16], c2[c+12], c2[c+8], c2[c+4], c2[c]};
            always @(posedge clk) if (v2) w <= first2 ? {20'd0, col} : {w[19:0], col};
            assign e[c] = !w[12] && |(w & 25'b01110_11111_11111_11111_01110);
        end
    endgenerate

    // 第 4 級
    always @(posedge clk) begin
        o_line <= v3 && (|e);
        o_col  <= e[0] ? 2'd0 : e[1] ? 2'd1 : e[2] ? 2'd2 : 2'd3;
    end
endmodule
