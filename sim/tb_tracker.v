`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// tb_tracker : color_detect (color_mask + blob_tracker) 的特殊情況
//   1. 上方 6 個小雜物 + 下方 1 個大方塊 -> 7 個都要找到 (同一種顏色沒有數量限制)
//   2. 兩條相距 40 像素、外框重疊的斜條   -> 兩個物體
//   3. U 形 (兩臂最後相連)               -> 一個物體
//   4. 貼著畫面右下角的方塊              -> 最後一列也要算到
//   5. 四分之一的點沒認出來的方塊 (雜訊) -> 邊長不能縮小；背景雜點不能變成物體
//   6. 12 個 46x46 的方塊，顏色有亮有暗、邊緣模糊，放在淺灰 / 深灰背景
//                                        -> 不管什麼顏色，量到的大小都要一樣 (距離才會一樣)
//   7. 超過 64 個物體: 留下最大的，別種顏色的方塊不會被擠掉
//   8. 色相: 四色要認得，橘 / 洋紅 / 青 / 紫 / 膚色不算任何顏色
//   另外每張都用最直接的方式重算一次 (九點相加再分類、數 49 點、和兩側比較)，
//   和 color_mask 的輸出逐點比對，座標與順序也要正確
// ---------------------------------------------------------------------------
module tb_tracker;
    reg clk = 0; always #5 clk = ~clk;
    reg rst = 1, v = 0, fs = 0;
    reg [10:0] x = 0, y = 0;
    reg [15:0] p = 0;
    localparam integer NS = 60;                           // 每種顏色記幾個 (第 c*NS + 第幾個)
    reg  [4*NS-1:0] rv; reg [4*NS*11-1:0] x0, x1, y0, y1; reg [4*NS*20-1:0] cnt, hull;
    wire tgl; reg ack = 0; wire [6:0] rn; reg [5:0] ri = 0; wire [141:0] rq;
    color_detect dut (.clk(clk), .rst(rst), .pix_valid(v), .pix(p), .x(x), .y(y), .frame_sync(fs), .th(8'd96), .margin(8'd16),
        .s1_valid(), .s1_pix(), .s1_x(), .s1_y(), .s1_match(), .s1_sync(), .res_n(rn), .res_tgl(tgl), .res_ack(ack), .rd_i(ri), .rd_q(rq));

    localparam [15:0] RED = 16'hF800, GRAY = 16'h8410;
    integer nc [0:3], rk, rj;
    task collect;                                         // 讀出結果表，依顏色排好
        begin
            rv = 0; for (rk = 0; rk < 4; rk = rk + 1) nc[rk] = 0;
            for (rk = 0; rk < rn; rk = rk + 1) begin
                ri = rk; #1 rj = rq[141:140] * NS + nc[rq[141:140]]; nc[rq[141:140]] = nc[rq[141:140]] + 1; rv[rj] = 1;
                {y1[rj*11 +: 11], y0[rj*11 +: 11], x1[rj*11 +: 11], x0[rj*11 +: 11], cnt[rj*20 +: 20], hull[rj*20 +: 20]} = rq[139:56];
            end
            ack = tgl;
        end
    endtask
    integer errors = 0, i, j, k, big;
    task chk(input [255:0] name, input integer got, input integer exp);
        if (got !== exp) begin errors = errors + 1; $display("FAIL %0s: got %0d, expected %0d", name, got, exp); end
        else $display("ok   %0s = %0d", name, got);
    endtask
    task rng(input [255:0] name, input integer got, input integer lo, input integer hi);
        if (!(got >= lo && got <= hi)) begin errors = errors + 1; $display("FAIL %0s: got %0d, expected %0d..%0d", name, got, lo, hi); end
        else $display("ok   %0s = %0d", name, got);
    endtask

    // ---------------------------------------------------------------- 相機的 gamma 曲線 (暫存器 0x5481 ~ 0x548F)
    real gx [0:16], gy [0:16];
    integer l5 [0:31], l6 [0:63];
    function real f_lin(input real c);                       // 0..255 -> 線性 0..1
        integer n;
        begin f_lin = 1.0; for (n = 15; n >= 0; n = n - 1) if (c <= gy[n+1]) f_lin = (gx[n] + (gx[n+1] - gx[n]) * (c - gy[n]) / (gy[n+1] - gy[n])) / 256.0; end
    endfunction
    function real f_enc(input real c);
        integer n;
        begin f_enc = 255.0; for (n = 15; n >= 0; n = n - 1) if (c * 256.0 <= gx[n+1]) f_enc = gy[n] + (gy[n+1] - gy[n]) * (c * 256.0 - gx[n]) / (gx[n+1] - gx[n]); end
    endfunction
    initial begin
        gx[0] = 0;   gx[1] = 4;   gx[2] = 8;   gx[3] = 16;  gx[4] = 32;  gx[5] = 40;  gx[6] = 48;   gx[7] = 56;   gx[8] = 64;
        gx[9] = 72;  gx[10] = 80; gx[11] = 96; gx[12] = 112; gx[13] = 144; gx[14] = 176; gx[15] = 208; gx[16] = 256;
        gy[0] = 0;   gy[1] = 8;   gy[2] = 20;  gy[3] = 40;  gy[4] = 81;  gy[5] = 101; gy[6] = 113;  gy[7] = 125;  gy[8] = 135;
        gy[9] = 145; gy[10] = 154; gy[11] = 170; gy[12] = 184; gy[13] = 205; gy[14] = 221; gy[15] = 234; gy[16] = 255;
        for (i = 0; i < 32; i = i + 1) l5[i] = f_lin(8.0 * i + 4.0) * 255.0;      // 每一階的中間值 (轉整數時四捨五入)
        for (i = 0; i < 64; i = i + 1) l6[i] = f_lin(4.0 * i + 2.0) * 255.0;
    end

    // ---------------------------------------------------------------- 參考模型
    reg  [15:0] img [0:307199];
    reg  [3:0]  mm [0:307199], ff [0:307199];
    integer     n_px = 0, n_bad = 0, s_bad = 0, last = 0, slast = 0, n_yb = 0, n_ye = 480, n_sync = 0, a, b, c, n, q, sgn;
    integer     sr, sg, sb, R, G, B, mx, mn, cc, t [0:1];
    reg  [3:0]  e;
    reg         sat, yel;
    function integer lum(input integer k3, input integer px, input integer py);           // 線性亮度，畫面外 = 黑
        reg [15:0] w;
        begin
            w = (px >= 0 && px < 640 && py >= n_yb && py < n_ye) ? img[py*640 + px] : 16'd0;
            lum = (k3 == 0) ? l5[w[15:11]] : (k3 == 1) ? l6[w[10:5]] : l5[w[4:0]];
        end
    endfunction
    function [3:0] fat(input integer px, input integer py); fat = (px >= 0 && px < 640 && py >= n_yb && py < n_ye) ? ff[py*640 + px] : 4'd0; endfunction
    task fillat(input integer px, input integer py);
        if (px >= 0 && py >= n_yb && px < 640 && py < n_ye) begin
            e = mm[py*640 + px];
            for (c = 0; c < 4; c = c + 1) begin
                n = 0;
                for (b = py - 3; b <= py + 3; b = b + 1) for (a = px - 3; a <= px + 3; a = a + 1)
                    if (a >= 0 && a < 640 && b >= n_yb && b < n_ye) n = n + mm[b*640 + a][c];
                if (n >= 25) e[c] = 1'b1;
            end
            ff[py*640 + px] = e;
        end
    endtask
    // 平滑分類 (color_mask 內部第 3 級)
    wire [9:0]  sx1 = dut.u_mask.xd[3], sy1 = dut.u_mask.yd[3];
    wire        sm_v = dut.u_mask.v[3] && sx1 >= 1 && sx1 <= 640 && sy1 >= 1 && sy1 <= dut.u_mask.ly + 1;
    wire [9:0]  sm_x = sx1 - 1, sm_y = sy1 - 1;
    wire [3:0]  sm_m = dut.u_mask.m3;
    integer X, Y, k3;
    always @(posedge clk) begin
        if (sm_v && sm_y >= n_yb) begin                       // 平滑分類: 九點相加，R、B 換成 6 bit 單位
            X = sm_x; Y = sm_y; sr = 0; sg = 0; sb = 0;
            for (b = Y - 1; b <= Y + 1; b = b + 1) for (a = X - 1; a <= X + 1; a = a + 1)
                if (a >= 0 && a < 640 && b >= n_yb && b < n_ye) begin sr = sr + img[b*640+a][15:11]; sg = sg + img[b*640+a][10:5]; sb = sb + img[b*640+a][4:0]; end
            R = 2*sr + 9; G = sg + 4; B = 2*sb + 9;
            mx = (R > G) ? ((R > B) ? R : B) : ((G > B) ? G : B); mn = (R < G) ? ((R < B) ? R : B) : ((G < B) ? G : B); cc = mx - mn;
            sat = cc >= 36 && cc * 256 >= 96 * mx;                           // 16 * 2.25 = 36
            yel = (mx - R) * 16 <= 7 * cc && (mx - G) * 16 <= 7 * cc;
            e = 4'd0;
            if (sat) begin
                if (yel) e[3] = 1'b1;
                else if (R == mx) e[0] = (G - mn) * 16 <= 4 * cc && (B - mn) * 16 <= 6 * cc;
                else if (G == mx) e[1] = (B - mn) * 16 <= 10 * cc;
                else e[2] = (G - mn) * 16 <= 12 * cc && (R - mn) * 16 <= 6 * cc;
            end
            mm[Y*640 + X] = e;
            if (sm_m !== e || Y*640 + X != slast) s_bad = s_bad + 1;
            slast = Y*640 + X + 1;
            fillat(X - 3, Y - 3);                                            // 這時 49 點都有了
            if (X == 639) for (k = 637; k < 640; k = k + 1) fillat(k, Y - 3);
            if (Y == n_ye - 1) begin fillat(X - 3, Y - 2); fillat(X - 3, Y - 1); fillat(X - 3, Y);
                if (X == 639) for (k = 637; k < 640; k = k + 1) begin fillat(k, Y - 2); fillat(k, Y - 1); fillat(k, Y); end end
        end
        if (dut.s1_valid && dut.s1_y >= n_yb) begin             // 修邊: 看這點的顏色離哪一側近
            X = dut.s1_x; Y = dut.s1_y; t[0] = 0; t[1] = 0;
            for (k3 = 0; k3 < 3; k3 = k3 + 1) begin
                t[0] = t[0] + (2*lum(k3, X, Y) - lum(k3, X-4, Y) - lum(k3, X+4, Y)) * (lum(k3, X-4, Y) - lum(k3, X+4, Y));
                t[1] = t[1] + (2*lum(k3, X, Y) - lum(k3, X, Y-4) - lum(k3, X, Y+4)) * (lum(k3, X, Y-4) - lum(k3, X, Y+4));
            end
            for (c = 0; c < 4; c = c + 1) begin
                q = 0;
                if (((fat(X-2, Y) >> c) & 1) != ((fat(X+2, Y) >> c) & 1)) q = q + (((fat(X-2, Y) >> c) & 1) ? t[0] : -t[0]);
                if (((fat(X, Y-2) >> c) & 1) != ((fat(X, Y+2) >> c) & 1)) q = q + (((fat(X, Y-2) >> c) & 1) ? t[1] : -t[1]);
                e[c] = (q > 0) || (q == 0 && ((fat(X, Y) >> c) & 1));      // 不在邊界，或兩側一樣: 不變
            end
            if (dut.s1_match !== e || dut.s1_pix !== img[Y*640 + X] || Y*640 + X != last) begin n_bad = n_bad + 1; if (n_bad < 6) $display("     (%0d,%0d) got %b expected %b t %0d %0d F %b l%b r%b u%b d%b", X, Y, dut.s1_match, e, t[0], t[1], fat(X,Y), fat(X-2,Y), fat(X+2,Y), fat(X,Y-2), fat(X,Y+2)); end
            last = Y*640 + X + 1; n_px = n_px + 1;
        end
        if (dut.s1_sync) n_sync = n_px;                        // 送出 frame_sync 時已經輸出幾點
    end

    // ---------------------------------------------------------------- 影像
    function hitp(input integer s, input integer a, input integer b);
        case (s)
            1: hitp = (b >= 20 && b < 40 && a >= 20 && a < 500 && (a - 20) % 80 < 20) || (b >= 100 && b < 160 && a >= 300 && a < 360);
            2: hitp = b >= 20 && b < 120 && ((a >= 100 + b && a < 120 + b) || (a >= 160 + b && a < 180 + b));
            3: hitp = b >= 20 && b < 100 && a >= 100 && a < 200 && (a < 120 || a >= 180 || b >= 80);
            // 96 個紅色小方塊 (高 15，寬 15~19)，下面一個大的
            6: hitp = (b >= 10 && b < 106 && a >= 8 && a < 632 && (b - 10) % 24 < 15 && (a - 8) % 26 < 15 + ((b - 10) / 24 * 24 + (a - 8) / 26) % 5) ||
                      (b >= 112 && b < 152 && a >= 20 && a < 60);
            5: hitp = (a >= 100 && a < 146 && b >= 40 && b < 86) ? ({$random} % 4 != 0) : ({$random} % 33 == 0);
            default: hitp = b >= 440 && a >= 600;
        endcase
    endfunction
    // 12 個方塊: 左上角 (30 + 100*i, 12 + 66*j)，邊緣是 3 點寬的漸層 (一半的位置在 46x46 的邊界)，加上 +-3 的雜訊
    reg [23:0] col [0:11];
    initial begin
        col[0] = {8'd215, 8'd45,  8'd50};  col[1] = {8'd45,  8'd125, 8'd65};  col[2]  = {8'd45, 8'd85, 8'd165}; col[3]  = {8'd235, 8'd195, 8'd45};     // 亮
        col[4] = {8'd170, 8'd20,  8'd30};  col[5] = {8'd30,  8'd75,  8'd50};  col[6]  = {8'd38, 8'd62, 8'd100}; col[7]  = {8'd205, 8'd155, 8'd35};     // 中
        col[8] = {8'd110, 8'd18,  8'd24};  col[9] = {8'd22,  8'd58,  8'd36};  col[10] = {8'd30, 8'd48, 8'd84};  col[11] = {8'd140, 8'd104, 8'd22};     // 暗
    end
    function real ramp(input integer d);                      // d = 這點在邊界內幾點 (0 = 緊貼邊界的內側)
        ramp = (d >= 1) ? 1.0 : (d <= -2) ? 0.0 : (d + 2.0) / 3.0;
    endfunction
    function [15:0] soft(input integer bg, input integer a, input integer b);
        integer bi, bj, u, w, m, ch, z [0:2]; real cov, vv;
        begin
            bi = (a - 20) / 100; bj = (b - 2) / 66; u = a - 30 - 100*bi; w = b - 12 - 66*bj; cov = 0.0; m = 0;
            if (a >= 20 && b >= 2 && bi < 6 && bj < 2) begin
                m = bj*6 + bi;
                cov = ramp((u < 23) ? u : 45 - u) * ramp((w < 23) ? w : 45 - w);
            end
            for (ch = 0; ch < 3; ch = ch + 1) begin
                vv = f_enc(cov * f_lin(col[m][8*(2-ch) +: 8]) + (1.0 - cov) * f_lin(bg)) + ({$random} % 7) - 3.0;
                z[ch] = (vv < 0) ? 0 : (vv > 255) ? 255 : vv;
            end
            soft = {z[0][7:3], z[1][7:2], z[2][7:3]};
        end
    endfunction

    function [15:0] three(input integer n); three = (n == 0) ? {5'd3, 6'd13, 5'd5} : (n == 1) ? {5'd4, 6'd12, 5'd8} : {5'd24, 6'd36, 5'd3}; endfunction     // 綠、藍、黃
    reg t0;
    task frame(input integer s, input integer yb, input integer ye);
        begin
            for (i = 0; i < 307200; i = i + 1) begin
                img[i] = (i / 640 < yb || i / 640 >= ye) ? 16'd0 : (s >= 100) ? soft(s, i % 640, i / 640) :
                         (s == 6 && i / 640 >= 120 && i / 640 < 136 && i % 640 >= 100 && i % 640 < 460 && (i % 640 - 100) % 40 < 16) ? three((i % 640 - 100) / 120) : hitp(s, i % 640, i / 640) ? RED : GRAY;
                mm[i] = 4'd0; ff[i] = 4'd0;
            end
            n_yb = yb; n_ye = ye; last = yb*640; slast = last; n_px = 0; n_bad = 0; s_bad = 0; n_sync = 0;
            for (j = yb; j < ye; j = j + 1) begin
                for (i = 0; i < 642; i = i + 1)               // 多送 2 點，超出畫面的不能算
                    @(negedge clk) begin v = 1; x = i; y = j; p = (i >= 640) ? RED : img[j*640 + i]; end
                @(negedge clk) v = 0;
                repeat (9) @(negedge clk);                    // 水平遮沒 (實際約 600 個時脈)
            end
            t0 = tgl; fs = 1; @(negedge clk) fs = 0;
            repeat (4300) @(negedge clk);                     // 補 6 列 + 結算
            chk("result toggled once", tgl !== t0, 1); collect;
            chk("smoothed mask wrong points", s_bad, 0);
            chk("refined mask wrong points", n_bad, 0);
            chk("all points before frame end", n_sync, (ye - yb)*640);
        end
    endtask
    task color(input [4:0] r, input [5:0] g, input [4:0] b, input [3:0] exp, input [127:0] name);
        begin
            n_yb = 480;                                       // 不比對參考模型
            for (j = 0; j < 3; j = j + 1) for (i = 0; i < 4; i = i + 1) @(negedge clk) begin v = 1; x = i; y = j; p = {r, g, b}; end
            @(negedge clk) v = 0;
            wait (sm_v && sm_x == 1 && sm_y == 1);
            chk(name, sm_m, exp);
            repeat (4) @(negedge clk);
        end
    endtask

    integer o, wmin, wmax, amin, amax, nobj, t6 [0:5];
    task sizes(input [127:0] name);                           // 12 個方塊的寬、高、面積
        begin
            wmin = 999; wmax = 0; amin = 99999; amax = 0; nobj = 0;
            for (o = 0; o < 4*NS; o = o + 1) if (rv[o]) begin
                nobj = nobj + 1;
                for (k = 0; k < 2; k = k + 1) begin
                    n = k ? x1[o*11 +: 11] - x0[o*11 +: 11] + 1 : y1[o*11 +: 11] - y0[o*11 +: 11] + 1;
                    if (n < wmin) wmin = n; if (n > wmax) wmax = n;
                end
                if (hull[o*20 +: 20] < amin) amin = hull[o*20 +: 20];
                if (hull[o*20 +: 20] > amax) amax = hull[o*20 +: 20];
            end
            $display("     %0s: width/height %0d..%0d, area %0d..%0d (true 46, 2116)", name, wmin, wmax, amin, amax);
            chk("12 colours found", nobj, 12);
            rng("smallest side", wmin, 45, 47); rng("largest side", wmax, 45, 47);
            rng("smallest area", amin, 2116*96/100, 2116*104/100); rng("largest area", amax, 2116*96/100, 2116*104/100);
        end
    endtask

    initial begin
        #100 rst = 0;
        frame(1, 0, 180); big = 0;
        for (k = 0; k < NS; k = k + 1) if (rv[k] && x0[k*11 +: 11] == 300 && y0[k*11 +: 11] == 100 && cnt[k*20 +: 20] == 3600) big = big + 1;
        chk("big block found", big, 1); chk("objects", rn, 7); chk("all red", rv[NS-1:0], 7'h7F);
        frame(2, 0, 140); chk("two bars", rv[NS-1:0], 3); rng("bar pixels (true 2000)", cnt[19:0], 1990, 2010);
        frame(3, 0, 120); chk("U shape", rv[NS-1:0], 1); chk("U xmin", x0[10:0], 100); chk("U xmax", x1[10:0], 199);
        rng("U pixels (true 4400)", cnt[19:0], 4400, 4410);   // 內凹的角會補幾點
        frame(4, 430, 480); chk("corner", rv[NS-1:0], 1); chk("corner ymax", y1[10:0], 479); chk("corner pixels", cnt[19:0], 1600);
        chk("corner hull", hull[19:0], 1600);
        frame(5, 0, 130); chk("noisy block only", rn, 1);
        rng("noisy width", x1[10:0] - x0[10:0] + 1, 45, 48); rng("noisy height", y1[10:0] - y0[10:0] + 1, 45, 48);
        rng("noisy area (true 2116)", hull[19:0], 2010, 2222);
        // 紅色 97 個 + 綠、藍、黃各 3 個: 表只有 64 格，綠、藍、黃都要在，紅色留下最大的 55 個
        frame(6, 0, 156); chk("table full", rn, 64); chk("green kept", nc[1], 3); chk("blue kept", nc[2], 3); chk("yellow kept", nc[3], 3);
        for (k = 0; k < 6; k = k + 1) t6[k] = 0;
        for (k = 0; k < NS; k = k + 1) if (rv[k]) begin n = x1[k*11 +: 11] - x0[k*11 +: 11] + 1; if (n >= 15 && n < 20) t6[n - 15] = t6[n - 15] + 1; else if (n == 40) t6[5] = t6[5] + 1; end
        chk("big red kept", t6[5], 1); chk("19 wide (all 19)", t6[4], 19); chk("18 wide (all 19)", t6[3], 19); chk("17 wide (16 of 19)", t6[2], 16); chk("16 wide", t6[1], 0); chk("15 wide", t6[0], 0);
        frame(196, 0, 132); sizes("light background");
        frame(150, 0, 132); sizes("mid background");
        // 實拍方塊的顏色 (docs/images/hdmi_result.jpg)
        color(5'd24, 6'd4,  5'd5,  4'b0001, "red");    color(5'd3,  6'd13, 5'd5,  4'b0010, "green");
        color(5'd4,  6'd12, 5'd8,  4'b0100, "blue");   color(5'd24, 6'd36, 5'd3,  4'b1000, "yellow");
        color(5'd18, 6'd24, 5'd3,  4'b1000, "yellow side");
        color(5'd31, 6'd32, 5'd0,  4'b0000, "orange"); color(5'd31, 6'd0,  5'd31, 4'b0000, "magenta");
        color(5'd0,  6'd63, 5'd31, 4'b0000, "cyan");   color(5'd16, 6'd0,  5'd31, 4'b0000, "purple");
        color(5'd25, 6'd33, 5'd12, 4'b0000, "skin");   color(5'd16, 6'd32, 5'd16, 4'b0000, "gray");
        if (errors == 0) $display("PASS"); else $display("FAILED with %0d errors", errors);
        $finish;
    end
endmodule
