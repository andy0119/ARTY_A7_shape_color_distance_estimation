`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// hdmi_fb : 640x480 畫面緩衝 (亮度每像素一份，顏色每 2x2 像素共用一份) + 輪廓線
//   完整的 640x480 RGB565 需要 133 塊以上的 BRAM，xc7a100t 只有 135 塊、放不下，
//   所以用 YCoCg-R 轉換 (只有加減、可逆) 後，把顏色的解析度減半:
//     亮度 Y + 是不是輪廓線   640x480 x (8 + 1) bit  -> 75 塊 RAMB36 (4K x 9)
//     顏色 Co, Cg (2x2 平均)  320x240 x 9 bit x 2    -> 38 塊
//     輪廓線是哪一色          160x120 x 2 bit        ->  1.5 塊 (每 4x4 像素共用)
//     讀出時亮度延遲 5 列     5 x 640 x 8 bit        ->  1 塊
//   黑白細節是完整的 640x480；2x2 內顏色相同時還原值與原本完全一樣
//
//   寫入: 相機 PCLK 域 (color_mask 的輸出)
//   讀出: HDMI 像素時脈域，給掃描座標後 2 個時脈輸出 RGB888 與輪廓線
//     outline 算出來的是 (x-5, y-5) 的結果，卻和 (x, y) 的亮度存在同一個位址，
//     所以提早 5 列、5 點讀，輪廓線直接用，亮度延遲 5 列、5 點再用
//   overlay = 1 時，被判定為目標顏色的像素以洋紅色標示
// ---------------------------------------------------------------------------
module hdmi_fb #(
    parameter integer H_TOT = 800,   // HDMI 每列總點數 / 每張總列數 (含遮沒)，列數要是 5 的倍數
    parameter integer V_TOT = 525
)(
    input  wire        pclk,
    input  wire        s1_valid,
    input  wire [15:0] s1_pix,
    input  wire [10:0] s1_x,
    input  wire [10:0] s1_y,
    input  wire [3:0]  s1_match,
    input  wire        overlay,      // 非同步、準靜態
    input  wire        clk_pix,
    input  wire [9:0]  rd_x,         // 掃描座標 (0..H_TOT-1, 0..V_TOT-1)，必須連續掃描
    input  wire [9:0]  rd_y,
    output reg  [23:0] rd_rgb,
    output reg         rd_line,      // 1 = 這點在輪廓線上
    output reg  [1:0]  rd_lcol       // 輪廓線的顏色 (0 紅 1 綠 2 藍 3 黃)
);
    localparam integer D = 5;        // outline 的延遲 (列數與點數)

    (* ASYNC_REG = "TRUE" *) reg [1:0] ov_s = 2'b00;
    always @(posedge pclk) ov_s <= {ov_s[0], overlay};

    // ---------------------------------------------------------------- 寫入
    wire        in_v = s1_valid && (s1_x < 11'd640) && (s1_y < 11'd480);
    wire        ln;
    wire [1:0]  ln_c;
    outline u_ol (.clk(pclk), .valid(in_v), .x(s1_x[9:0]), .y(s1_y[8:0]), .m(s1_match), .o_line(ln), .o_col(ln_c));

    // 第 1、2 級: 選色，等 outline
    reg  [34:0] d0, d1;
    reg         vd0 = 1'b0, vd1 = 1'b0;
    always @(posedge pclk) begin
        vd0 <= in_v;
        d0  <= {(ov_s[1] && (|s1_match)) ? 16'hF81F : s1_pix, s1_y[8:0], s1_x[9:0]};
        vd1 <= vd0;
        d1  <= d0;
    end
    // 第 3 級: 展開成 RGB888
    wire [15:0] p = d1[34:19];
    reg         v1 = 1'b0;
    reg  [7:0]  r1, g1, b1;
    reg  [9:0]  x1;
    reg  [8:0]  y1;
    always @(posedge pclk) begin
        v1 <= vd1;
        r1 <= {p[15:11], p[15:13]};
        g1 <= {p[10:5],  p[10:9]};
        b1 <= {p[4:0],   p[4:2]};
        x1 <= d1[9:0];
        y1 <= d1[18:10];
    end

    // 第 4 級: RGB -> YCoCg-R。顏色取 2x2 四點的平均 (上面兩點的和先存起來)
    wire signed [8:0]  co = $signed({1'b0, r1}) - $signed({1'b0, b1});
    wire signed [9:0]  t1 = $signed({2'b00, b1}) + (co >>> 1);          // 0..255
    wire signed [9:0]  cg = $signed({2'b00, g1}) - t1;                  // -255..255
    wire signed [9:0]  yy = t1 + (cg >>> 1);                            // 0..255
    reg  signed [8:0]  co_l, cg_l;                                      // 左邊那點
    wire signed [9:0]  co_2 = co_l + co;
    wire signed [9:0]  cg_2 = cg_l + $signed(cg[8:0]);
    (* ram_style = "distributed" *) reg [19:0] up [0:319];              // 上面兩點的和
    wire [19:0]        up_q = up[x1[9:1]];
    wire signed [10:0] co_4 = co_2 + $signed(up_q[19:10]) + 11'sd2;     // 四點的和，+2 是四捨五入
    wire signed [10:0] cg_4 = cg_2 + $signed(up_q[9:0])   + 11'sd2;
    reg         we_y = 1'b0, we_c = 1'b0;
    reg  [7:0]  wd_y;
    reg  [17:0] wd_c;
    reg  [18:0] wa_y;                                                   // y*640 + x
    reg  [16:0] wa_c;                                                   // (y/2)*320 + x/2
    reg  [14:0] wa_l;                                                   // (y/4)*160 + x/4
    always @(posedge pclk) begin
        we_y <= v1;
        we_c <= v1 && x1[0] && y1[0];
        wd_y <= yy[7:0];
        wd_c <= {co_4[10:2], cg_4[10:2]};
        wa_y <= {1'b0, y1, 9'd0} + {3'd0, y1, 7'd0} + {9'd0, x1};
        wa_c <= {1'b0, y1[8:1], 8'd0} + {3'd0, y1[8:1], 6'd0} + {8'd0, x1[9:1]};
        wa_l <= {1'b0, y1[8:2], 7'd0} + {3'd0, y1[8:2], 5'd0} + {7'd0, x1[9:2]};
        if (v1 && !x1[0]) begin co_l <= co; cg_l <= cg[8:0]; end
        if (v1 && x1[0] && !y1[0]) up[x1[9:1]] <= {co_2, cg_2};
    end

    // ---------------------------------------------------------------- 讀出位址
    wire        wrap = (rd_x >= H_TOT - D);                             // 提早讀到下一列的開頭
    wire [9:0]  fx   = wrap ? rd_x - (H_TOT - D) : rd_x + D;
    wire [9:0]  fyt  = rd_y + D + wrap;
    wire [9:0]  fy   = (fyt >= V_TOT) ? fyt - V_TOT : fyt;
    wire        fin  = (fx < 10'd640) && (fy < 10'd480);
    wire [18:0] ra_y = {1'b0, fy[8:0], 9'd0} + {3'd0, fy[8:0], 7'd0} + {9'd0, fx};
    wire [14:0] ra_l = {1'b0, fy[8:2], 7'd0} + {3'd0, fy[8:2], 5'd0} + {7'd0, fx[9:2]};
    wire [16:0] ra_c = {1'b0, rd_y[8:1], 8'd0} + {3'd0, rd_y[8:1], 6'd0} + {8'd0, rd_x[9:1]};

    // ---------------------------------------------------------------- 記憶體
    wire [8:0]  q_y;
    wire [17:0] q_c;
    wire [1:0]  q_l;
    fb_ram #(.W(9), .BANKS(75), .BW(7), .AW(12)) u_y  (.wclk(pclk), .we(we_y), .wa(wa_y), .wd({ln, wd_y}),
                                                       .rclk(clk_pix), .ra(ra_y), .q(q_y));
    fb_ram #(.W(9), .BANKS(19), .BW(5), .AW(12)) u_co (.wclk(pclk), .we(we_c), .wa(wa_c), .wd(wd_c[17:9]),
                                                       .rclk(clk_pix), .ra(ra_c), .q(q_c[17:9]));
    fb_ram #(.W(9), .BANKS(19), .BW(5), .AW(12)) u_cg (.wclk(pclk), .we(we_c), .wa(wa_c), .wd(wd_c[8:0]),
                                                       .rclk(clk_pix), .ra(ra_c), .q(q_c[8:0]));
    fb_ram #(.W(2), .BANKS(3),  .BW(2), .AW(13)) u_lc (.wclk(pclk), .we(we_y && ln), .wa(wa_l), .wd(ln_c),
                                                       .rclk(clk_pix), .ra(ra_l), .q(q_l));

    // 亮度延遲: 先移位到與 rd_x 對齊，再用 5 列的環狀緩衝 (同一位址先讀出 5 列前的，再寫入新的)
    (* ram_style = "block" *) reg [7:0] ring [0:4095];
    reg  [31:0] sh;
    reg  [11:0] base = 12'd0;                                           // (列數 mod 5) * 640
    reg  [7:0]  q_d;
    wire [11:0] rp = base + {2'd0, rd_x};
    wire        rw = (rd_x < 10'd640) && ((rd_y < 480 - D) || (rd_y >= V_TOT - D));
    always @(posedge clk_pix) begin
        sh <= {sh[23:0], q_y[7:0]};
        if (rd_x == H_TOT - 1) base <= (base == 12'd2560) ? 12'd0 : base + 12'd640;
        if (rw) ring[rp] <= sh[31:24];
        q_d <= ring[rp];
    end

    // ---------------------------------------------------------------- YCoCg-R -> RGB888
    // 顏色是共用的，邊緣處還原值可能超出範圍，要限制在 0..255
    function [7:0] sat(input signed [11:0] v);
        sat = v[11] ? 8'd0 : (|v[10:8]) ? 8'd255 : v[7:0];
    endfunction
    wire signed [8:0]  rco = q_c[17:9];
    wire signed [8:0]  rcg = q_c[8:0];
    wire signed [11:0] rt = $signed({4'd0, q_d}) - (rcg >>> 1);
    wire signed [11:0] rg = rt + rcg;
    wire signed [11:0] rb = rt - (rco >>> 1);
    wire signed [11:0] rr = rb + rco;
    reg  fin_d = 1'b0;
    // 三色分開寫: 合成一行 {sat(rr), sat(rg), sat(rb)} 時，xsim 2025.2 的最佳化會讓綠色慢一拍 (-O0 正常)
    always @(posedge clk_pix) begin
        rd_rgb[23:16] <= sat(rr);
        rd_rgb[15:8]  <= sat(rg);
        rd_rgb[7:0]   <= sat(rb);
        fin_d   <= fin;
        rd_line <= fin_d && q_y[8];
        rd_lcol <= q_l;
    end
endmodule

// ---------------------------------------------------------------------------
// fb_ram : 由 BANKS 塊 2^AW x W 的 BRAM 組成的雙時脈記憶體，讀出延遲 1 個時脈
//   自己分塊，是因為交給工具自動切會用 32K x 1 的組態，深度不是 2 的次方時浪費很多
//   只有被選到的那一塊會動作 (省電)
// ---------------------------------------------------------------------------
module fb_ram #(
    parameter integer W     = 9,
    parameter integer BANKS = 75,
    parameter integer BW    = 7,             // 選塊的位元數
    parameter integer AW    = 12             // 每塊的位址位元數
)(
    input  wire             wclk,
    input  wire             we,
    input  wire [BW+AW-1:0] wa,
    input  wire [W-1:0]     wd,
    input  wire             rclk,
    input  wire [BW+AW-1:0] ra,
    output wire [W-1:0]     q
);
    wire [BANKS*W-1:0] qa;
    reg  [BW-1:0]      sel;
    always @(posedge rclk) sel <= ra[BW+AW-1:AW];

    genvar i;
    generate
        for (i = 0; i < BANKS; i = i + 1) begin : g_b
            (* ram_style = "block" *) reg [W-1:0] mem [0:(1<<AW)-1];
            reg  [W-1:0] r;
            always @(posedge wclk) if (we && wa[BW+AW-1:AW] == i) mem[wa[AW-1:0]] <= wd;
            always @(posedge rclk) if (ra[BW+AW-1:AW] == i) r <= mem[ra[AW-1:0]];
            assign qa[i*W +: W] = r;
        end
    endgenerate
    assign q = qa[sel*W +: W];
endmodule
