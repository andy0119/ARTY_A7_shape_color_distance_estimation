`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// tb_label : HDMI 標籤 (ovl_prep) 的內容與位置
//   1. 固定例子: 文字、單一物體的位置、靠邊、一排物體
//   2. 600 組隨機物體 (每組 1~12 個): 標籤不能超出畫面、不能互相重疊；
//      真的重疊時，確認 16 個位置都不能放才算對。同時算舊的放法會重疊幾次
//   3. 物體每次晃動 1 點，標籤不能上下跳來跳去 (讓開一次可以，不能一直換)
//   4. 計算到一半資料改變: 送出去的一定是同一組資料
// ---------------------------------------------------------------------------
module tb_label;
    localparam integer OVW = 195, NO = 12;
    reg clk = 0; always #5 clk = ~clk;
    reg rst = 1, hold = 0;
    reg  [NO-1:0]    valid = 0, dvalid = 0;
    reg  [NO*11-1:0] xmin = 0, xmax = 0, ymin = 0, ymax = 0;
    reg  [NO*8-1:0]  shape = 0;
    reg  [NO*20-1:0] dist = 0;
    wire [NO*OVW-1:0] ov;
    wire tgl; reg ack = 0;
    ovl_prep dut (.clk(clk), .rst(rst), .hold(hold), .valid(valid), .xmin(xmin), .xmax(xmax), .ymin(ymin), .ymax(ymax),
                  .shape(shape), .dist_mm(dist), .dist_valid(dvalid), .ov(ov), .ov_tgl(tgl), .ack_tgl(ack));

    integer errors = 0, seed = 7, i, j, k, c, m;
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
    // 等「現在的資料」送出來: 把進行中的作廢，再等一次完整的更新
    integer clks, most = 0;
    task update(input integer times);
        repeat (times) begin
            @(negedge clk) hold = 1; @(negedge clk) hold = 0; dut.tick = 16'h8000; t = tgl; clks = 0;
            while (tgl === t) begin @(negedge clk); clks = clks + 1; end
            if (clks > most) most = clks;
            ack = tgl; repeat (6) @(negedge clk);
        end
    endtask
    integer lx [0:NO-1], ly [0:NO-1], lw [0:NO-1], ox [0:NO-1], oy [0:NO-1];
    reg [127:0] tx;
    task look;                                                    // 取出標籤
        for (i = 0; i < NO; i = i + 1) begin
            lx[i] = ov[i*OVW+45 +: 11]; ly[i] = ov[i*OVW+56 +: 11]; tx = ov[i*OVW+67 +: 128]; lw[i] = 0;
            for (j = 0; j < 16; j = j + 1) if (tx[j*8 +: 8] != " ") lw[i] = 16 * (j + 1);
        end
    endtask
    function hit(input integer ax, input integer ay, input integer aw, input integer bx, input integer by, input integer bw, input integer gap);
        hit = ax < bx + bw + gap && bx < ax + aw + gap && ay < by + 16 + gap && by < ay + 16 + gap;
    endfunction
    integer n_lab, n_hit, n_bad, n_old, n_out, n_cov, n_jump, n_all, n_mix, cy, cx, free;
    task judge;
        begin
            look;
            for (i = 0; i < NO; i = i + 1) if (valid[i]) begin
                n_lab = n_lab + 1;
                if (lx[i] < 0 || lx[i] + lw[i] > 640 || ly[i] < 0 || ly[i] + 16 > 480) n_out = n_out + 1;
                if (ov[i*OVW +: 45] !== {ymax[i*11 +: 11], ymin[i*11 +: 11], xmax[i*11 +: 11], xmin[i*11 +: 11], 1'b1}) n_bad = n_bad + 1;
                for (j = 0; j < i; j = j + 1) if (valid[j]) begin
                    if (hit(lx[i], ly[i], lw[i], lx[j], ly[j], lw[j], 0)) begin       // 重疊: 16 個位置都要真的不能放
                        n_hit = n_hit + 1;
                        for (c = 0; c < 16; c = c + 1) begin
                            cy = (c % 2) ? ymax[i*11 +: 11] + 5 + 20 * (c / 4) : ymin[i*11 +: 11] - 20 - 20 * (c / 4);
                            cx = (c & 2) ? xmax[i*11 +: 11] + 1 - lw[i] : xmin[i*11 +: 11]; if (cx < 0) cx = 0; if (cx + lw[i] > 640) cx = 640 - lw[i];
                            free = (cy >= 0 && cy <= 464);
                            for (m = 0; m < i; m = m + 1) if (valid[m] && hit(cx, cy, lw[i], lx[m], ly[m], lw[m], 4)) free = 0;
                            if (free) n_bad = n_bad + 1;
                        end
                    end
                    // 舊的放法: 寬度固定 256，放上方，太靠上就放下方
                    if (hit((xmin[i*11 +: 11] > 384) ? 384 : xmin[i*11 +: 11], (ymin[i*11 +: 11] >= 20) ? ymin[i*11 +: 11] - 20 : ymax[i*11 +: 11] + 5, lw[i],
                            (xmin[j*11 +: 11] > 384) ? 384 : xmin[j*11 +: 11], (ymin[j*11 +: 11] >= 20) ? ymin[j*11 +: 11] - 20 : ymax[j*11 +: 11] + 5, lw[j], 0)) n_old = n_old + 1;
                end
                for (j = 0; j < NO; j = j + 1) if (valid[j] && j != i)
                    if (lx[i] <= xmax[j*11 +: 11] && xmin[j*11 +: 11] < lx[i] + lw[i] && ly[i] <= ymax[j*11 +: 11] && ymin[j*11 +: 11] < ly[i] + 16) n_cov = n_cov + 1;
            end
        end
    endtask
    task clear; begin n_lab = 0; n_hit = 0; n_bad = 0; n_old = 0; n_out = 0; n_cov = 0; end endtask
    integer nob, s, ok, x, y, run;
    task random_set(input integer cnt);                           // cnt 個不重疊的物體
        begin
            valid = 0; nob = 0;
            for (k = 0; k < 400 && nob < cnt; k = k + 1) begin
                s = 18 + $unsigned($random(seed)) % 50; x = $unsigned($random(seed)) % (640 - s); y = $unsigned($random(seed)) % (480 - s); ok = 1;
                for (j = 0; j < nob; j = j + 1) if (x < xmax[j*11 +: 11] + 14 && xmin[j*11 +: 11] < x + s + 14 && y < ymax[j*11 +: 11] + 14 && ymin[j*11 +: 11] < y + s + 14) ok = 0;
                if (ok) begin
                    obj(nob, x, y, s, s, ($random(seed) & 1) ? "S" : "C", 50 + $unsigned($random(seed)) % 1200); nob = nob + 1;
                end
            end
        end
    endtask

    initial begin
        #100 @(negedge clk) rst = 0;
        // ---- 固定例子
        obj(0, 100, 200, 40, 40, "S", 346); update(2); look;
        chk("label x", lx[0], 100); chk("label above", ly[0], 180); chk("label width", lw[0], 14*16);
        chk("text", ov[67 +: 128] === {{2{8'h20}}, "m", "c", "6", ".", "4", "3", 8'h8E, 8'h8D, "_", 8'h86, 8'h85, 8'h84, "_", 8'h80} , 1);
        obj(0, 0, 0, 0, 0, "-", 0); obj(11, 600, 5, 30, 30, "C", 52); update(2); look;
        chk("right edge", lx[11] + lw[11], 640); chk("too high: below", ly[11], 34 + 5);
        chk("text 5.2cm", ov[11*OVW+67 +: 128] === {{4{8'h20}}, "m", "c", "2", ".", "5", 8'h8E, 8'h8D, "_", 8'h86, 8'h88, "_", 8'h83}, 1);
        obj(11, 600, 5, 30, 30, "T", 1234); update(2); look; chk("text 123.4cm", ov[11*OVW+67 +: 128] === {8'h20, "m", "c", "4", ".", "3", "2", "1", 8'h8E, 8'h8D, "_", 8'h86, 8'h8A, 8'h89, "_", 8'h83}, 1);
        obj(11, 600, 0, 30, 480, "R", 0); update(2); look; chk("full height object", ly[11], 460); chk("no distance: 5 cells", lw[11], 80);
        obj(11, 300, 200, 30, 30, "?", 0); update(2); look; chk("text unknown", ov[11*OVW+67 +: 128] === {{12{8'h20}}, 8'h8C, 8'h8B, "_", 8'h83}, 1);
        // 一排 6 個物體，間隔 70 點
        obj(11, 0, 0, 0, 0, "-", 0);
        for (k = 0; k < 6; k = k + 1) obj(k, 60 + 70*k, 220, 40, 40, "S", 300 + k);
        clear; update(2); judge; chk("row of 6: overlaps", n_hit, 0); chk("row of 6: covers objects", n_cov, 0); chk("row of 6: old overlaps", n_old > 5, 1);
        $display("     row of 6: label y = %0d %0d %0d %0d %0d %0d", ly[0], ly[1], ly[2], ly[3], ly[4], ly[5]);
        // ---- 隨機
        clear;
        for (run = 0; run < 600; run = run + 1) begin random_set(1 + run % 12); update(2); judge; end
        chk("random: labels off screen", n_out, 0); chk("random: bad box or missed place", n_bad, 0);
        $display("     600 sets, %0d labels: overlapping pairs %0d (old way %0d), objects covered %0d, longest %0d clocks", n_lab, n_hit, n_old, n_cov, most);
        chk("random: overlaps < 2% of old", n_hit * 50 < n_old, 1);
        chk("time < 10000 clocks", most < 10000, 1);
        // ---- 晃動
        n_jump = 0; n_all = 0;
        for (run = 0; run < 20; run = run + 1) begin random_set(8); jitter; end
        $display("     jitter: 20 sets x 8 labels x 20 frames, moved away %0d times", n_all); chk("jitter: labels that keep jumping", n_jump, 0);
        // ---- 計算到一半資料改變
        n_mix = 0;
        for (run = 0; run < 200; run = run + 1) begin
            @(negedge clk) hold = 1; mixset(run * 2); @(negedge clk) hold = 0; dut.tick = 16'h8000; t = tgl;
            repeat ($unsigned($random(seed)) % 3000) if (tgl === t) @(negedge clk);
            if (tgl === t) begin hold = 1; mixset(run * 2 + 1); repeat (3) @(negedge clk); hold = 0; end    // 還沒送出就換一組
            while (tgl === t) @(negedge clk);
            for (i = 1; i < NO; i = i + 1) if (ov[i*OVW+1 +: 11] != ov[1 +: 11] + i * 20) n_mix = n_mix + 1;
            ack = tgl; repeat (6) @(negedge clk);
        end
        chk("mixed data", n_mix, 0);
        if (errors == 0) $display("PASS"); else $display("FAILED with %0d errors", errors);
        $finish;
    end
    task mixset(input integer b); for (k = 0; k < NO; k = k + 1) obj(k, (b * 7) % 300 + 20 * k, 100 + b % 100, 10, 10, "S", 300); endtask
    integer q, mv [0:NO-1];
    task jitter;                                                  // 同一組物體，每次晃動 -1..1 點
        reg [NO*11-1:0] bx0, bx1, by0, by1;
        begin
            bx0 = xmin; bx1 = xmax; by0 = ymin; by1 = ymax; update(3); look;
            for (i = 0; i < NO; i = i + 1) begin ox[i] = lx[i]; oy[i] = ly[i]; mv[i] = 0; end
            for (q = 0; q < 20; q = q + 1) begin
                for (k = 0; k < NO; k = k + 1) if (valid[k]) begin
                    x = $unsigned($random(seed)) % 3; y = $unsigned($random(seed)) % 3;
                    xmin[k*11 +: 11] = bx0[k*11 +: 11] + x - (x > 0); xmax[k*11 +: 11] = bx1[k*11 +: 11] + x - (x > 0);
                    ymin[k*11 +: 11] = by0[k*11 +: 11] + y - (y > 0); ymax[k*11 +: 11] = by1[k*11 +: 11] + y - (y > 0);
                end
                update(1); look;
                for (i = 0; i < NO; i = i + 1) if (valid[i]) begin
                    if (ly[i] - oy[i] > 6 || oy[i] - ly[i] > 6 || lx[i] - ox[i] > 6 || ox[i] - lx[i] > 6) begin mv[i] = mv[i] + 1; n_all = n_all + 1; end
                    ox[i] = lx[i]; oy[i] = ly[i];
                end
            end
            for (i = 0; i < NO; i = i + 1) if (valid[i] && mv[i] > 2) n_jump = n_jump + 1;
        end
    endtask
endmodule
