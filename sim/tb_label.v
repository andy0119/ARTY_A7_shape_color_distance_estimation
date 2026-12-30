`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// tb_label : HDMI 標籤 (ovl_prep) 的內容與位置，文字由 hdmi_out 的電路排出來
//   1. 固定例子: 文字、單一物體的位置、靠邊、一排物體；物體多的時候的兩種短標籤、寫法的切換
//   2. 600 組隨機物體 (每組 1~12 個)、60 組很多物體 (13~64 個): 標籤不能超出畫面、不能互相重疊；
//      真的重疊或蓋到別的物體時，確認每個位置都不能放才算對。同時算舊的放法會重疊幾次
//   3. 物體每次晃動 1 點，標籤不能上下跳來跳去 (讓開一次可以，不能一直換)
//   4. 計算到一半資料改變: 送出去的一定是同一組資料
// ---------------------------------------------------------------------------
module tb_label;
    localparam integer NO = 64;
    reg clk = 0; always #5 clk = ~clk;
    reg rst = 1, hold = 0;
    reg  [NO-1:0]    valid = 0, dvalid = 0;
    reg  [NO*11-1:0] xmin = 0, xmax = 0, ymin = 0, ymax = 0;
    reg  [NO*8-1:0]  shape = 0;
    reg  [NO*20-1:0] dist = 0;
    // 物體清單，第 o 個的顏色 = o % 4
    reg s_start = 0, s_v = 0, s_same = 0; reg [5:0] s_p = 0; integer nl;
    wire ov_we, tgl; wire [6:0] ov_a, ov_n; wire [45:0] ov_box; wire [54:0] ov_lab; wire [1:0] ov_lv; reg ack = 0;
    ovl_prep dut (.clk(clk), .rst(rst), .hold(hold), .s_start(s_start), .s_v(s_v), .s_c(s_p[1:0]), .s_p(s_p), .s_same(s_same),
        .s_x0(xmin[s_p*11 +: 11]), .s_x1(xmax[s_p*11 +: 11]), .s_y0(ymin[s_p*11 +: 11]), .s_y1(ymax[s_p*11 +: 11]),
        .s_shape(shape[s_p*8 +: 8]), .s_dist(dist[s_p*20 +: 20]), .s_dv(dvalid[s_p]),
        .ov_we(ov_we), .ov_a(ov_a), .ov_box(ov_box), .ov_lab(ov_lab), .ov_n(ov_n), .ov_lv(ov_lv), .ov_tgl(tgl), .ack_tgl(ack));
    // 只用 hdmi_out 的疊圖記憶體和「第幾格是什麼字」，像素時脈停著
    reg [6:0] rk = 0; reg [4:0] rt = 0;
    hdmi_out u_h (.clk_pix(1'b0), .clk_ser(1'b0), .rst_pix(1'b0), .fb_x(), .fb_y(), .fb_rgb(24'd0), .fb_line(1'b0), .fb_lcol(2'd0), .rect(1'b0),
        .clk_sys(clk), .ov_we(ov_we), .ov_a(ov_a), .ov_box(ov_box), .ov_lab(ov_lab), .ov_n(ov_n), .ov_lv(ov_lv), .ov_tgl(tgl), .ov_ack(),
        .swap(1'b0), .no_sig(1'b0), .jb());
    initial begin force u_h.ov_ack = tgl; force u_h.lv = ov_lv; force u_h.lk = rk; force u_h.lt = rt; end

    integer errors = 0, seed = 7, i, j, k, c, m, mvm = 0;
    reg     t;
    task chk(input [255:0] name, input integer got, input integer exp);
        if (got !== exp) begin errors = errors + 1; $display("FAIL %0s: got %0d, expected %0d", name, got, exp); end
        else $display("ok   %0s = %0d", name, got);
    endtask
    task obj(input integer o, input integer x, input integer y, input integer w, input integer h, input [7:0] s, input integer d);
        begin
            valid[o] = (w != 0); dvalid[o] = (d != 0); xmin[o*11 +: 11] = x; xmax[o*11 +: 11] = x + w - 1;
            ymin[o*11 +: 11] = y; ymax[o*11 +: 11] = y + h - 1; shape[o*8 +: 8] = s; dist[o*20 +: 20] = d;
        end
    endtask
    task send(input same);                                        // 送一份清單
        begin
            @(negedge clk) hold = 1; s_same = same; s_start = 1; @(negedge clk) s_start = 0;
            for (nl = 0; nl < NO; nl = nl + 1) if (valid[nl]) begin s_p = nl; s_v = 1; @(negedge clk) s_v = 0; @(negedge clk); end
            hold = 0;
        end
    endtask
    // 等「現在的資料」送出來。times = 2: 第一次是新的物體，第二次是同一個
    integer clks, most = 0, times2;
    task update(input integer times, input fresh);
        for (times2 = 0; times2 < times; times2 = times2 + 1) begin
            send(!fresh || times2 > 0); dut.tick = 16'h8000; t = tgl; clks = 0;
            while (tgl === t) begin @(negedge clk); clks = clks + 1; end
            if (clks > most) most = clks;
            ack = tgl; repeat (6) @(negedge clk);
        end
    endtask
    integer lx [0:NO-1], ly [0:NO-1], lw [0:NO-1], ox [0:NO-1], oy [0:NO-1];
    reg [44:0] bx [0:NO-1]; reg [127:0] tx [0:NO-1]; integer cnt, n_txt;
    task look;                                                    // 取出標籤，順序和清單一樣
        begin
            cnt = 0;
            for (i = 0; i < NO; i = i + 1) if (valid[i]) begin
                rk = cnt; cnt = cnt + 1; #1; lx[i] = u_h.l_x; ly[i] = u_h.l_y; bx[i] = {u_h.box_ram[{tgl, rk[5:0]}]}; lw[i] = 0;
                for (j = 0; j < 16; j = j + 1) begin rt = j; #1 tx[i][j*8 +: 8] = u_h.l_ch; if (u_h.l_ch != " ") lw[i] = 16 * (j + 1); end
                if (lw[i] != 16 * u_h.l_nc) n_txt = n_txt + 1;    // 找位置時用的寬度要和文字一樣
            end
            if (ov_n != cnt) n_txt = n_txt + 1;
        end
    endtask
    function hit(input integer ax, input integer ay, input integer aw, input integer bx, input integer by, input integer bw, input integer gap);
        hit = ax < bx + bw + gap && bx < ax + aw + gap && ay < by + 16 + gap && by < ay + 16 + gap;
    endfunction
    function onobj(input integer ax, input integer ay, input integer aw, input integer q, input integer gap);      // 標籤碰到第 q 個物體
        onobj = ax < xmax[q*11 +: 11] + 1 + gap && xmin[q*11 +: 11] < ax + aw + gap && ay < ymax[q*11 +: 11] + 1 + gap && ymin[q*11 +: 11] < ay + 16 + gap;
    endfunction
    integer n_lab, n_hit, n_bad, n_old, n_out, n_cov, n_jump, n_all, n_mix, cy, cx, free, clear1;
    task places;                                                  // free: 有位置不碰到別的標籤  clear1: 而且不蓋到別的物體
        begin
            free = 0; clear1 = 0;
            for (c = 0; c < ((ov_lv == 0) ? 16 : 19); c = c + 1) begin
                if (c < 16) begin
                    cy = (c % 2) ? ymax[i*11 +: 11] + 5 + 20 * (c / 4) : ymin[i*11 +: 11] - 20 - 20 * (c / 4);
                    cx = (c & 2) ? xmax[i*11 +: 11] + 1 - lw[i] : xmin[i*11 +: 11];
                end else begin                                    // 寫在物體自己身上: 中間、上緣、下緣
                    cy = (c == 16) ? (ymin[i*11 +: 11] + ymax[i*11 +: 11]) / 2 - 8 : (c == 17) ? ymin[i*11 +: 11] + 3 : ymax[i*11 +: 11] - 18;
                    cx = (xmin[i*11 +: 11] + xmax[i*11 +: 11]) / 2 - lw[i] / 2;
                end
                if (cx < 0) cx = 0; if (cx + lw[i] > 640) cx = 640 - lw[i];
                k = (cy >= 0 && cy <= 464);
                for (m = 0; m < i; m = m + 1) if (valid[m] && hit(cx, cy, lw[i], lx[m], ly[m], lw[m], 4)) k = 0;
                if (k && c < 16) free = 1;
                for (m = 0; m < NO; m = m + 1) if (valid[m] && m != i && onobj(cx, cy, lw[i], m, 4)) k = 0;
                if (k) clear1 = 1;
            end
        end
    endtask
    integer cov, ovl;
    task judge;
        begin
            look;
            for (i = 0; i < NO; i = i + 1) if (valid[i]) begin
                n_lab = n_lab + 1; cov = 0; ovl = 0;
                if (lx[i] < 0 || lx[i] + lw[i] > 640 || ly[i] < 0 || ly[i] + 16 > 480) n_out = n_out + 1;
                if ({i[1:0], ymax[i*11 +: 11], ymin[i*11 +: 11], xmax[i*11 +: 11], xmin[i*11 +: 11]} !== u_h.box_ram[{tgl, 6'd0} + pos(i)]) n_bad = n_bad + 1;
                for (j = 0; j < i; j = j + 1) if (valid[j]) begin
                    if (hit(lx[i], ly[i], lw[i], lx[j], ly[j], lw[j], 0)) begin n_hit = n_hit + 1; ovl = 1; end
                    // 舊的放法: 寬度固定 256，放上方，太靠上就放下方
                    if (hit((xmin[i*11 +: 11] > 384) ? 384 : xmin[i*11 +: 11], (ymin[i*11 +: 11] >= 20) ? ymin[i*11 +: 11] - 20 : ymax[i*11 +: 11] + 5, lw[i],
                            (xmin[j*11 +: 11] > 384) ? 384 : xmin[j*11 +: 11], (ymin[j*11 +: 11] >= 20) ? ymin[j*11 +: 11] - 20 : ymax[j*11 +: 11] + 5, lw[j], 0)) n_old = n_old + 1;
                end
                for (j = 0; j < NO; j = j + 1) if (valid[j] && j != i && onobj(lx[i], ly[i], lw[i], j, 0)) begin n_cov = n_cov + 1; cov = 1; end
                if (cov || ovl) begin places; if ((ovl && free) || clear1) n_bad = n_bad + 1; end       // 明明有位置卻沒用
            end
        end
    endtask
    function [6:0] pos(input integer o); integer q; begin pos = 0; for (q = 0; q < o; q = q + 1) if (valid[q]) pos = pos + 1; end endfunction
    task clear; begin n_lab = 0; n_hit = 0; n_bad = 0; n_old = 0; n_out = 0; n_cov = 0; end endtask
    integer nob, s, ok, x, y, run;
    task random_set(input integer cnt, input integer big, input integer gap);        // cnt 個不重疊的物體
        begin
            valid = 0; nob = 0;
            for (k = 0; k < 4000 && nob < cnt; k = k + 1) begin
                s = 18 + $unsigned($random(seed)) % big; x = $unsigned($random(seed)) % (640 - s); y = $unsigned($random(seed)) % (480 - s); ok = 1;
                for (j = 0; j < nob; j = j + 1) if (x < xmax[j*11 +: 11] + gap && xmin[j*11 +: 11] < x + s + gap && y < ymax[j*11 +: 11] + gap && ymin[j*11 +: 11] < y + s + gap) ok = 0;
                if (ok) begin
                    obj(nob, x, y, s, s, ($random(seed) & 1) ? "S" : "C", 50 + $unsigned($random(seed)) % 1200); nob = nob + 1;
                end
            end
        end
    endtask

    initial begin
        n_txt = 0;
        #100 @(negedge clk) rst = 0;
        // ---- 固定例子
        obj(0, 100, 200, 40, 40, "S", 346); update(2, 1); look;
        chk("label x", lx[0], 100); chk("label above", ly[0], 180); chk("label width", lw[0], 14*16);
        chk("text", tx[0] === {{2{8'h20}}, "m", "c", "6", ".", "4", "3", 8'h8E, 8'h8D, "_", 8'h86, 8'h85, 8'h84, "_", 8'h80} , 1);
        obj(0, 0, 0, 0, 0, "-", 0); obj(11, 600, 5, 30, 30, "C", 52); update(2, 1); look;
        chk("right edge", lx[11] + lw[11], 640); chk("too high: below", ly[11], 34 + 5);
        chk("text 5.2cm", tx[11] === {{4{8'h20}}, "m", "c", "2", ".", "5", 8'h8E, 8'h8D, "_", 8'h86, 8'h88, "_", 8'h83}, 1);
        obj(11, 600, 5, 30, 30, "T", 1234); update(2, 1); look; chk("text 123.4cm", tx[11] === {8'h20, "m", "c", "4", ".", "3", "2", "1", 8'h8E, 8'h8D, "_", 8'h86, 8'h8A, 8'h89, "_", 8'h83}, 1);
        obj(11, 600, 0, 30, 480, "R", 0); update(2, 1); look; chk("full height object", ly[11], 460); chk("no distance: 5 cells", lw[11], 80);
        obj(11, 300, 200, 30, 30, "?", 0); update(2, 1); look; chk("text unknown", tx[11] === {{12{8'h20}}, 8'h8C, 8'h8B, "_", 8'h83}, 1);
        // 一排 6 個物體，間隔 70 點
        obj(11, 0, 0, 0, 0, "-", 0);
        for (k = 0; k < 6; k = k + 1) obj(k, 60 + 70*k, 220, 40, 40, "S", 300 + k);
        clear; update(2, 1); judge; chk("row of 6: overlaps", n_hit, 0); chk("row of 6: covers objects", n_cov, 0); chk("row of 6: old overlaps", n_old > 5, 1);
        $display("     row of 6: label y = %0d %0d %0d %0d %0d %0d", ly[0], ly[1], ly[2], ly[3], ly[4], ly[5]);
        // ---- 物體多: 12 個以內完整的標籤，13 個以上「方34.6」，33 個以上「方35」；變少時要再少幾個才換回來
        for (k = 0; k < 64; k = k + 1) obj(k, 20 + 76 * (k % 8), 20 + 57 * (k / 8), 30, 30, (k % 4 == 0) ? "S" : (k % 4 == 1) ? "R" : (k % 4 == 2) ? "C" : "T", 346);
        valid = 64'hFFF;           update(1, 1); chk("12 objects: full label", ov_lv, 0);
        valid = 64'h1FFF;          update(1, 1); chk("13 objects: short", ov_lv, 1); look;
        chk("text short 34.6", tx[0] === {{11{8'h20}}, "6", ".", "4", "3", 8'h85}, 1);  chk("text short R", tx[1][7:0], 8'h87); chk("text short C", tx[2][7:0], 8'h88); chk("text short T", tx[3][7:0], 8'h8A);
        valid = 64'h7FF;           update(1, 0); chk("11 objects: still short", ov_lv, 1);
        valid = 64'h3FF;           update(1, 0); chk("10 objects: full again", ov_lv, 0);
        valid = 64'h1_FFFF_FFFF;   obj(5, 20 + 76 * 5, 20, 30, 30, "S", 1234); obj(6, 20 + 76 * 6, 20, 30, 30, "S", 95); obj(7, 20 + 76 * 7, 20, 30, 30, "?", 0); obj(8, 20, 77, 30, 30, "S", 344);
        update(1, 1); chk("33 objects: shorter", ov_lv, 2); look;
        chk("text 35", tx[0] === {{13{8'h20}}, "5", "3", 8'h85}, 1); chk("text 123", tx[5] === {{12{8'h20}}, "3", "2", "1", 8'h85}, 1); chk("text 10 (9.5)", tx[6] === {{13{8'h20}}, "0", "1", 8'h85}, 1);
        chk("text ?", tx[7] === {{15{8'h20}}, "?"}, 1); chk("text 34 (34.4)", tx[8] === {{13{8'h20}}, "4", "3", 8'h85}, 1);
        valid = 64'h1FFF_FFFF;     update(1, 0); chk("29 objects: still shorter", ov_lv, 2);
        valid = 64'hFFF_FFFF;      update(1, 0); chk("28 objects: short", ov_lv, 1);
        for (k = 0; k < 64; k = k + 1) obj(k, 20 + 76 * (k % 8), 20 + 57 * (k / 8), 30, 30, "S", 300 + k);
        clear; update(2, 1); judge; chk("8 x 8 blocks: overlaps", n_hit, 0); chk("8 x 8 blocks: covers objects", n_cov, 0); chk("8 x 8 blocks: bad", n_bad + n_out, 0);
        valid = 0; update(1, 1); chk("no objects", ov_n, 0);
        // ---- 隨機
        clear; most = 0;
        for (run = 0; run < 600; run = run + 1) begin random_set(1 + run % 12, 50, 14); update(2, 1); judge; end
        chk("random: labels off screen", n_out, 0); chk("random: bad box or missed place", n_bad, 0);
        $display("     600 sets, %0d labels: overlapping pairs %0d (old way %0d), objects covered %0d, longest %0d clocks", n_lab, n_hit, n_old, n_cov, most);
        chk("random: overlaps < 2% of old", n_hit * 50 < n_old, 1);
        chk("time < 10000 clocks", most < 10000, 1);
        clear; most = 0; i = 0;
        for (run = 0; run < 30; run = run + 1) begin random_set(13 + $unsigned($random(seed)) % 20, 30, 10); update(2, 1); judge; end
        chk("13~32: labels off screen", n_out, 0); chk("13~32: bad box or missed place", n_bad, 0);
        $display("     30 sets, %0d labels: overlapping pairs %0d (old way %0d), objects covered %0d, longest %0d clocks", n_lab, n_hit, n_old, n_cov, most);
        chk("13~32: no overlaps", n_hit, 0);
        clear;
        for (run = 0; run < 30; run = run + 1) begin random_set(33 + $unsigned($random(seed)) % 32, 24, 8); update(2, 1); judge; end
        chk("33~64: labels off screen", n_out, 0); chk("33~64: bad box or missed place", n_bad, 0);
        $display("     30 sets, %0d labels: overlapping pairs %0d (old way %0d), objects covered %0d, longest %0d clocks", n_lab, n_hit, n_old, n_cov, most);
        chk("33~64: overlaps < 2% of old", n_hit * 50 < n_old, 1); chk("time < 300000 clocks (3 ms)", most < 300000, 1);
        chk("text and width agree", n_txt, 0);
        // ---- 晃動
        n_jump = 0; n_all = 0;
        for (run = 0; run < 20; run = run + 1) begin random_set(8, 50, 14); jitter; end
        $display("     jitter: 20 sets x 8 labels x 20 frames, moved away %0d times", n_all); chk("jitter: labels that keep jumping", n_jump, 0);
        // 方塊的上緣剛好在「標籤放得下、放不下」的交界，下緣也是: 標籤只能讓開一次
        for (k = 0; k < 2; k = k + 1) begin
            valid = 0; n_all = 0;
            for (run = 0; run < 20; run = run + 1) begin
                obj(0, 300, (k == 0) ? 19 + run % 3 : 0, 40, (k == 0) ? 40 : 458 + run % 3, "S", 300); obj(1, 200, (k == 0) ? 200 : 459 - run % 3, 440, 20, "S", 300);
                update(1, run == 0); look; if (run > 0 && (ly[0] - oy[0] > 6 || oy[0] - ly[0] > 6)) n_all = n_all + 1; oy[0] = ly[0];
            end
            chk("edge of the screen: label moves at most once", n_all <= 1, 1);
        end
        n_jump = 0; n_all = 0;
        for (run = 0; run < 5; run = run + 1) begin random_set(24, 30, 10); jitter; end
        $display("     jitter: 5 sets x 24 labels x 20 frames, moved away %0d times", n_all); chk("jitter 24: labels that keep jumping", n_jump, 0);
        n_jump = 0; n_all = 0; mvm = 0;
        for (run = 0; run < 6; run = run + 1) begin random_set(48, 24, 8); jitter; end
        $display("     jitter: 6 sets x 48 labels x 20 frames, moved away %0d times, one label at most %0d times", n_all, mvm); chk("jitter 48: under 3% keep jumping", n_jump < 9, 1);
        // ---- 計算到一半資料改變
        n_mix = 0; valid = 0;
        for (run = 0; run < 200; run = run + 1) begin
            mixset(run * 2); send(1); dut.tick = 16'h8000; t = tgl;
            repeat ($unsigned($random(seed)) % 3000) if (tgl === t) @(negedge clk);
            if (tgl === t) begin mixset(run * 2 + 1); send(1); end                                  // 還沒送出就換一組
            while (tgl === t) @(negedge clk);
            for (i = 1; i < 12; i = i + 1) if (u_h.box_ram[{tgl, 6'd0} + i][10:0] != u_h.box_ram[{tgl, 6'd0}][10:0] + i * 20) n_mix = n_mix + 1;
            ack = tgl; repeat (6) @(negedge clk);
        end
        chk("mixed data", n_mix, 0);
        if (errors == 0) $display("PASS"); else $display("FAILED with %0d errors", errors);
        $finish;
    end
    task mixset(input integer b); for (k = 0; k < 12; k = k + 1) obj(k, (b * 7) % 300 + 20 * k, 100 + b % 100, 10, 10, "S", 300); endtask
    integer q, mv [0:NO-1];
    task jitter;                                                  // 同一組物體，每次晃動 -1..1 點
        reg [NO*11-1:0] bx0, bx1, by0, by1;
        begin
            bx0 = xmin; bx1 = xmax; by0 = ymin; by1 = ymax; update(3, 1); look;
            for (i = 0; i < NO; i = i + 1) begin ox[i] = lx[i]; oy[i] = ly[i]; mv[i] = 0; end
            for (q = 0; q < 20; q = q + 1) begin
                for (k = 0; k < NO; k = k + 1) if (valid[k]) begin
                    x = $unsigned($random(seed)) % 3; y = $unsigned($random(seed)) % 3;
                    xmin[k*11 +: 11] = bx0[k*11 +: 11] + x - (x > 0); xmax[k*11 +: 11] = bx1[k*11 +: 11] + x - (x > 0);
                    ymin[k*11 +: 11] = by0[k*11 +: 11] + y - (y > 0); ymax[k*11 +: 11] = by1[k*11 +: 11] + y - (y > 0);
                end
                update(1, 0); look;
                for (i = 0; i < NO; i = i + 1) if (valid[i]) begin
                    if (ly[i] - oy[i] > 6 || oy[i] - ly[i] > 6 || lx[i] - ox[i] > 6 || ox[i] - lx[i] > 6) begin mv[i] = mv[i] + 1; n_all = n_all + 1; end
                    ox[i] = lx[i]; oy[i] = ly[i];
                end
            end
            for (i = 0; i < NO; i = i + 1) if (valid[i]) begin if (mv[i] > 2) n_jump = n_jump + 1; if (mv[i] > mvm) mvm = mv[i]; end
        end
    endtask
endmodule
