`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// tb_steady : 數字和標籤穩不穩 (obj_match -> shape_multi -> distance_multi)
//   1. 三個並排的同色物體，每張影像送進來的順序都不同 -> 編號不變、距離不會混在一起
//   2. 形狀判斷每張忽 S 忽 C -> 標籤和距離不跟著跳；真的換了形狀 -> 5 張內換過去
//   3. 單張抓壞的影像不會讓距離跳一下；一直都那樣才接受
//   4. 物體拿走、放上新的、瞬間移到別處 -> 其他物體的編號不變，新物體馬上顯示正確距離
//   5. 隨機 400 張: 四種顏色的物體移動、出現、消失、順序打亂，逐一核對編號
// ---------------------------------------------------------------------------
module tb_steady;
    localparam integer NO = 12;
    reg clk = 0; always #5 clk = ~clk;
    reg rst = 1, start = 0, clr = 0;
    reg  [NO-1:0]    v = 0;
    reg  [NO*11-1:0] x0 = 0, x1 = 0, y0 = 0, y1 = 0;
    reg  [NO*96-1:0] pay = 0;
    wire [NO-1:0]    ov, same, fresh;
    wire [NO*11-1:0] ox0, ox1, oy0, oy1;
    wire [NO*96-1:0] op;
    wire             mdone, sdone, upd;
    obj_match #(.NC(4), .NS(3), .PW(96)) u_m (.clk(clk), .rst(rst), .start(start), .clear(clr),
        .i_valid(v), .i_x0(x0), .i_x1(x1), .i_y0(y0), .i_y1(y1), .i_pay(pay),
        .o_valid(ov), .o_x0(ox0), .o_x1(ox1), .o_y0(oy0), .o_y1(oy1), .o_pay(op), .same(same), .busy(), .done(mdone));

    reg  [NO*11-1:0] w, h, cx, cy;
    wire [NO*20-1:0] id, hull, oct;             // 像素數的欄位拿來放物體代號
    wire [NO*12-1:0] dp, dm, asym;
    genvar g;
    generate for (g = 0; g < NO; g = g + 1) begin : g_o
        assign {id[g*20 +: 20], hull[g*20 +: 20], oct[g*20 +: 20], dp[g*12 +: 12], dm[g*12 +: 12], asym[g*12 +: 12]} = op[g*96 +: 96];
        always @(posedge clk) begin
            w[g*11 +: 11] <= ox1[g*11 +: 11] - ox0[g*11 +: 11] + 11'd1; cx[g*11 +: 11] <= (ox0[g*11 +: 11] + ox1[g*11 +: 11]) >> 1;
            h[g*11 +: 11] <= oy1[g*11 +: 11] - oy0[g*11 +: 11] + 11'd1; cy[g*11 +: 11] <= (oy0[g*11 +: 11] + oy1[g*11 +: 11]) >> 1;
        end
    end endgenerate
    reg  [2:0] dly = 0;
    always @(posedge clk) dly <= {dly[1:0], mdone};
    wire [NO*8-1:0]  shp;
    wire [NO*15-1:0] sz;
    shape_multi #(.N(NO)) u_s (.clk(clk), .rst(rst), .start(dly[2]), .comp(1'b0), .valid(ov), .same(same), .w(w), .h(h), .cx(cx), .cy(cy),
        .cnt(hull), .dp(dp), .dm(dm), .oct(oct), .asym(asym), .shape(shp), .size(sz), .dbg(), .fresh(fresh), .busy(), .done(sdone));
    wire [NO*20-1:0] dist;
    wire [NO-1:0]    dv;
    distance_multi #(.N(NO), .CAL_DIST_MM(300), .OBJ_WIDTH_MM(20), .FOCAL_PX(690)) u_d (.clk(clk), .rst(rst), .new_res(sdone), .valid(ov),
        .meas_px(sz), .fresh(fresh), .calibrate(1'b0), .calibrate2(1'b0), .dist_mm(dist), .dist_valid(dv), .k_fx(), .ofs(), .upd(upd), .idle());

    integer errors = 0, k, n, c, q, s, t, bad, sw;
    task ok(input [64*8-1:0] name, input cond);
        begin if (cond) $display("ok   %0s", name); else begin errors = errors + 1; $display("FAIL %0s", name); end end
    endtask
    task clean; begin v = 0; clr = 0; end endtask
    reg [19:0] p_n, p_o;
    reg [11:0] p_d;
    // 在第 i 個輸入放一個物體: 中心 (px, py)、寬 a、形狀 (0 = 正方形, 1 = 圓形)、代號
    task put(input integer i, input integer px, input integer py, input integer a, input integer circ, input integer tag);
        begin
            v[i] = 1; x0[i*11 +: 11] = px - a/2; x1[i*11 +: 11] = px - a/2 + a - 1; y0[i*11 +: 11] = py - a/2; y1[i*11 +: 11] = py - a/2 + a - 1;
            p_n = circ ? a*a*785/1000 : a*a;            // 輪廓面積
            p_o = circ ? a*a*828/1000 : a*a;            // 八角形
            p_d = circ ? a*1414/1000 : 2*a - 2;         // 對角寬度
            pay[i*96 +: 96] = {tag[19:0], p_n, p_o, p_d, p_d, 12'd0};
        end
    endtask
    task frame; begin @(negedge clk) start = 1; @(negedge clk) start = 0; while (!upd) @(negedge clk); repeat (3) @(negedge clk); end endtask
    function integer slot(input integer tag); integer m; begin slot = -1; for (m = 0; m < NO; m = m + 1) if (ov[m] && id[m*20 +: 20] == tag) slot = m; end endfunction
    function integer mm(input integer tag); begin mm = (slot(tag) < 0 || !dv[slot(tag)]) ? 0 : dist[slot(tag)*20 +: 20]; end endfunction
    function [7:0] sh(input integer tag); begin sh = (slot(tag) < 0) ? "-" : shp[slot(tag)*8 +: 8]; end endfunction

    // 隨機測試: 每個物體的顏色、位置、大小、在不在畫面裡
    integer wx [0:11], wy [0:11], wa [0:11], pos [0:11], ord [0:2]; reg on [0:11], was [0:11];
    initial begin
        #100 rst = 0;
        $display("---- 三個並排的紅色物體，順序每張不同 ----");
        bad = 0;
        for (n = 0; n < 60; n = n + 1) begin
            clean; k = n % 3; put(k, 150, 200, 46, 0, 1); put((k + 1 + n / 7 % 2) % 3, 300, 200, 40, 0, 2); put((k + 2 - n / 7 % 2) % 3, 450, 200, 34, 0, 3); frame;
            if (n == 0) begin pos[0] = slot(1); pos[1] = slot(2); pos[2] = slot(3); end
            if (slot(1) != pos[0] || slot(2) != pos[1] || slot(3) != pos[2]) bad = bad + 1;
            if (n > 0 && (same !== 12'h007 || mm(1) != 300 || mm(2) != 345 || mm(3) != 405)) bad = bad + 1;
        end
        ok("60 frames: numbers stay, distances do not mix", bad == 0);

        $display("---- 形狀判斷忽 S 忽 C ----");
        bad = 0; sw = 0;
        for (n = 0; n < 200; n = n + 1) begin
            clean; put(n % 2, 150, 200, 46, ($random & 7) < 3, 1); put(1 - n % 2, 300, 200, 40, 0, 2); frame;
            if (sh(1) != "S" || mm(1) != 300) bad = bad + 1;
        end
        $display("     200 frames, %0d with another label or distance", bad);
        ok("37% wrong frames: label and distance hold", bad < 20);
        for (n = 0; n < 12; n = n + 1) begin clean; put(0, 150, 200, 46, 0, 1); put(1, 300, 200, 40, 0, 2); frame; end
        ok("back to S, 300 mm", sh(1) == "S" && mm(1) == 300);
        for (n = 1; n <= 12 && sh(1) != "C"; n = n + 1) begin clean; put(0, 150, 200, 46, 1, 1); put(1, 300, 200, 40, 0, 2); frame; end
        $display("     really a circle: label changes after %0d frames, distance %0d mm", n - 1, mm(1));
        ok("real change is taken over in 5 frames", n - 1 == 5 && mm(1) >= 297 && mm(1) <= 303);

        $display("---- 單張抓壞的影像 ----");
        for (n = 0; n < 12; n = n + 1) begin clean; put(0, 150, 200, 46, 0, 1); put(1, 300, 200, 40, 0, 2); frame; end
        bad = 0;
        for (n = 0; n < 30; n = n + 1) begin clean; put(0, 150, 200, (n % 10 < 3) ? 26 : 46, 0, 1); put(1, 300, 200, 40, 0, 2); frame; if (mm(1) != 300 || mm(2) != 345) bad = bad + 1; end
        ok("up to 3 bad frames in a row: distance does not move", bad == 0);
        for (n = 1; n <= 12 && mm(1) == 300; n = n + 1) begin clean; put(0, 150, 200, 26, 0, 1); put(1, 300, 200, 40, 0, 2); frame; end
        ok("really smaller: taken over in frame 4", n - 1 == 4 && mm(1) == 530);

        $display("---- 移動一點點、大小有雜訊 ----");
        for (n = 0; n < 12; n = n + 1) begin clean; put(0, 150, 200, 46, 0, 1); put(1, 300, 200, 40, 0, 2); frame; end
        for (n = 1; n <= 30 && (mm(1) < 327 || mm(1) > 331); n = n + 1) begin clean; put(0, 150, 200, 42, 0, 1); put(1, 300, 200, 40, 0, 2); frame; end
        $display("     300 -> 329 mm: there after %0d frames", n - 1);
        ok("moved 3 cm away: right after 4 frames", n - 1 <= 4 && mm(2) == 345);
        // 馬上又移回來: 4 張內到 3% 以內，剩下的一點點 1 秒 (15 張) 內收完
        for (n = 1; n <= 4; n = n + 1) begin clean; put(0, 150, 200, 46, 0, 1); put(1, 300, 200, 40, 0, 2); frame; end
        s = mm(1);
        for (n = 5; n <= 15; n = n + 1) begin clean; put(0, 150, 200, 46, 0, 1); put(1, 300, 200, 40, 0, 2); frame; end
        $display("     moved back at once: %0d mm after 4 frames, %0d mm after 15", s, mm(1));
        ok("moved back at once: within 3% after 4 frames, 1% after 15", s >= 291 && s <= 309 && mm(1) >= 297 && mm(1) <= 303 && mm(2) == 345);
        for (n = 0; n < 12; n = n + 1) begin clean; put(0, 150, 200, 46, 0, 1); frame; end
        s = 0; for (n = 0; n < 3; n = n + 1) begin clean; put(0, 150, 200, 42, 0, 1); frame; if (mm(1) > s) s = mm(1); end
        for (n = 0; n < 12; n = n + 1) begin clean; put(0, 150, 200, 46, 0, 1); frame; if (mm(1) > s) s = mm(1); end
        $display("     3 frames 9%% too small: distance goes up to %0d mm", s);
        ok("3 frames 9% off: distance moves less than 4%", s <= 312 && mm(1) >= 299 && mm(1) <= 302);
        s = 0; t = 9999; for (n = 0; n < 220; n = n + 1) begin clean; put(0, 150, 200, 46 + ($random & 1), 0, 1); frame; if (n >= 20) begin if (mm(1) > s) s = mm(1); if (mm(1) < t) t = mm(1); end end
        $display("     size changes by 1 px at random: %0d..%0d mm", t, s);
        ok("1 px of noise: distance stays within 7 mm", s - t <= 7);

        $display("---- 拿走、放新的、瞬間移動 ----");
        clean; put(0, 150, 200, 46, 0, 1); put(1, 300, 200, 40, 0, 2); put(2, 450, 200, 34, 0, 3); frame; pos[1] = slot(2); pos[2] = slot(3);
        clean; put(0, 300, 200, 40, 0, 2); put(1, 450, 200, 34, 0, 3); frame;
        ok("first one removed: the others keep their numbers", slot(2) == pos[1] && slot(3) == pos[2] && slot(1) == -1 && mm(2) == 345 && mm(3) == 405);
        clean; put(0, 100, 400, 56, 1, 4); put(1, 300, 200, 40, 0, 2); put(2, 450, 200, 34, 0, 3); frame;
        ok("new object: shape and distance right at once", slot(2) == pos[1] && slot(3) == pos[2] && sh(4) == "C" && mm(4) >= 244 && mm(4) <= 249 && !same[slot(4)]);
        clean; put(0, 500, 400, 46, 0, 4); put(1, 300, 200, 40, 0, 2); put(2, 450, 200, 34, 0, 3); frame;
        ok("moved far away: starts again, no averaging", sh(4) == "S" && mm(4) == 300 && slot(2) == pos[1] && slot(3) == pos[2]);
        clr = 1; frame; ok("no camera signal: everything cleared", ov == 0 && dv == 0 && shp == {NO{8'h2D}});
        clean; put(5, 200, 200, 46, 0, 9); frame; ok("comes back at once, colour kept", slot(9) == 3 && mm(9) == 300);
        clean; put(0, 150, 200, 46, 1, 7); frame;
        for (n = 1; n <= 12 && sh(7) != "S"; n = n + 1) begin clean; put(0, 150, 200, 46, 0, 7); frame; end
        ok("first picture was wrong: corrected after 3 more", n - 1 == 3 && mm(7) == 300);

        $display("---- 隨機 400 張 ----");
        clr = 1; frame; bad = 0; t = 0; clean;
        for (k = 0; k < 12; k = k + 1) begin on[k] = 0; was[k] = 0; pos[k] = -1; wx[k] = 60 + 170 * (k % 4); wy[k] = 60 + 160 * (k / 4); wa[k] = 20 + $unsigned($random) % 40; end
        for (n = 0; n < 400; n = n + 1) begin
            clean;
            for (c = 0; c < 4; c = c + 1) begin                       // 顏色 c 的物體代號 c*3 .. c*3+2
                s = $unsigned($random) % 3; q = 1 + $unsigned($random) % 2;
                for (k = 0; k < 3; k = k + 1) begin
                    if ($unsigned($random) % 20 == 0) on[c*3+k] = !on[c*3+k];
                    wx[c*3+k] = wx[c*3+k] + $unsigned($random) % 5 - 2; wy[c*3+k] = wy[c*3+k] + $unsigned($random) % 5 - 2;
                    if (on[c*3+k]) put(c*3 + (s + k*q) % 3, wx[c*3+k], wy[c*3+k], wa[c*3+k], k == 1, 100 + c*3 + k);
                end
            end
            frame;
            for (k = 0; k < 12; k = k + 1) begin
                s = slot(100 + k);
                if (on[k] != (s >= 0)) bad = bad + 1;                                       // 在畫面裡的都要有，不在的都要沒有
                if (on[k] && s >= 0) begin
                    t = t + 1;
                    if (s / 3 != k / 3) bad = bad + 1;                                      // 顏色不能變
                    if (was[k] ? (s != pos[k] || !same[s]) : same[s]) bad = bad + 1;        // 編號不變；新來的要重新開始
                    if (shp[s*8 +: 8] != ((k % 3 == 1) ? "C" : "S")) bad = bad + 1;
                    pos[k] = s;
                end
                was[k] = on[k];
            end
        end
        $display("     %0d objects checked, %0d wrong", t, bad);
        ok("numbers, colours, shapes all right", bad == 0 && t > 1000);
        if (errors == 0) $display("PASS"); else $display("FAILED with %0d errors", errors);
        $finish;
    end
endmodule
