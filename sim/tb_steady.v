`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// tb_steady : 數字和標籤穩不穩 (obj_match -> shape_multi -> distance_multi)
//   1. 三個並排的同色物體，每張影像送進來的順序都不同 -> 編號不變、距離不會混在一起
//   2. 形狀判斷每張忽 S 忽 C -> 標籤和距離不跟著跳；真的換了形狀 -> 5 張內換過去
//   3. 單張抓壞的影像不會讓距離跳一下；一直都那樣才接受
//   4. 物體拿走、放上新的、瞬間移到別處 -> 其他物體的編號不變，新物體馬上顯示正確距離
//   5. 隨機 400 張: 四種顏色各 8 個物體移動、出現、消失、順序打亂，逐一核對編號
//   測試裡的位置 = 顏色*8 + 第幾個
// ---------------------------------------------------------------------------
module tb_steady;
    localparam integer M = 8, NO = 4*M;
    reg clk = 0; always #5 clk = ~clk;
    reg rst = 1, start = 0, clr = 0;
    reg  [NO-1:0]    v = 0;
    reg  [NO*11-1:0] x0 = 0, x1 = 0, y0 = 0, y1 = 0;
    reg  [NO*96-1:0] pay = 0;
    // 這張影像的物體清單，和 blob_tracker 的結果表格式一樣
    reg  [6:0]   i_n; wire [5:0] i_k; reg [141:0] lst [0:63];
    wire [63:0]  valid; wire o_same, mdone, sdone, sbusy, upd, dbusy;
    wire [10:0]  ow, oh, ocx, ocy; wire [95:0] op; wire [5:0] sp, dp_;
    wire [5:0]   rd_p = sbusy ? sp : dp_;
    obj_match u_m (.clk(clk), .rst(rst), .start(start), .clear(clr), .i_n(i_n), .i_k(i_k), .i_q(lst[i_k]),
        .valid(valid), .any(), .rd_p(rd_p), .o_same(o_same), .o_x0(), .o_x1(), .o_y0(), .o_y1(), .o_pay(op), .o_w(ow), .o_h(oh), .o_cx(ocx), .o_cy(ocy),
        .busy(), .done(mdone), .walk(1'b0), .w_busy(), .w_v(), .w_a(), .w_p(), .w_done());
    wire [14:0]  osz; wire ofr;                 // 像素數的欄位拿來放物體代號
    shape_multi u_s (.clk(clk), .rst(rst), .start(mdone), .comp(1'b0), .valid(valid), .p(sp), .same(o_same), .w(ow), .h(oh), .cx(ocx), .cy(ocy),
        .cnt(op[75:56]), .oct(op[55:36]), .dp(op[35:24]), .dm(op[23:12]), .asym(op[11:0]),
        .rd_p(rd_p), .shape(), .size(osz), .dbg(), .fresh(ofr), .busy(sbusy), .done(sdone));
    distance_multi #(.CAL_DIST_MM(300), .OBJ_WIDTH_MM(20), .FOCAL_PX(690)) u_d (.clk(clk), .rst(rst), .new_res(sdone), .valid(valid), .p(dp_),
        .meas_px(osz), .fresh(ofr), .calibrate(1'b0), .calibrate2(1'b0), .rd_p(rd_p), .dist_mm(), .dist_valid(), .k_fx(), .ofs(), .upd(upd), .busy(dbusy));

    // 算完之後從物體表取出來，排成 顏色*8 + 編號
    reg  [NO-1:0]    ov, same, dv; reg [NO*20-1:0] id, dist; reg [NO*8-1:0] shp; reg [5:0] pl; integer oi, extra;
    task collect; begin
        extra = 0;
        for (oi = 0; oi < 256; oi = oi + 1) if (oi % 64 >= M && u_m.idv[oi / 64][oi % 64]) extra = extra + 1;       // 不該用到更大的編號
        for (oi = 0; oi < NO; oi = oi + 1) begin
            pl = u_m.map[oi / M * 64 + oi % M]; ov[oi] = u_m.idv[oi / M][oi % M]; same[oi] = 0; dv[oi] = 0; shp[oi*8 +: 8] = "-"; id[oi*20 +: 20] = 0; dist[oi*20 +: 20] = 0;
            if (ov[oi]) begin same[oi] = u_m.tab[pl][140]; id[oi*20 +: 20] = u_m.tab[pl][95:76]; shp[oi*8 +: 8] = u_s.tab[pl][50:43]; {dv[oi], dist[oi*20 +: 20]} = u_d.res[pl]; end
        end
    end endtask

    integer errors = 0, k, n, c, q, s, t, bad, sw, over = 0; reg [1:0] c2;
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
    task frame; begin
        i_n = 0; for (oi = 0; oi < NO; oi = oi + 1) if (v[oi]) begin c2 = oi / M; lst[i_n] = {c2, y1[oi*11 +: 11], y0[oi*11 +: 11], x1[oi*11 +: 11], x0[oi*11 +: 11], pay[oi*96 +: 96]}; i_n = i_n + 1; end
        @(negedge clk) start = 1; @(negedge clk) start = 0; while (!upd) @(negedge clk); repeat (3) @(negedge clk); collect; if (extra != 0) over = over + 1;
    end endtask
    function integer slot(input integer tag); integer m; begin slot = -1; for (m = 0; m < NO; m = m + 1) if (ov[m] && id[m*20 +: 20] == tag) slot = m; end endfunction
    function integer mm(input integer tag); begin mm = (slot(tag) < 0 || !dv[slot(tag)]) ? 0 : dist[slot(tag)*20 +: 20]; end endfunction
    function [7:0] sh(input integer tag); begin sh = (slot(tag) < 0) ? "-" : shp[slot(tag)*8 +: 8]; end endfunction

    // 隨機測試: 每個物體的顏色、位置、大小、在不在畫面裡
    integer wx [0:NO-1], wy [0:NO-1], wa [0:NO-1], pos [0:NO-1]; reg on [0:NO-1], was [0:NO-1];
    task walk(inout integer a, input integer home); begin a = a + $unsigned($random) % 5 - 2; if (a > home + 12) a = home + 12; if (a < home - 12) a = home - 12; end endtask      // 只在原來的位置附近走動
    initial begin
        #100 rst = 0;
        $display("---- 三個並排的紅色物體，順序每張不同 ----");
        bad = 0;
        for (n = 0; n < 60; n = n + 1) begin
            clean; k = n % 3; put(k, 150, 200, 46, 0, 1); put((k + 1 + n / 7 % 2) % 3, 300, 200, 40, 0, 2); put((k + 2 - n / 7 % 2) % 3, 450, 200, 34, 0, 3); frame;
            if (n == 0) begin pos[0] = slot(1); pos[1] = slot(2); pos[2] = slot(3); end
            if (slot(1) != pos[0] || slot(2) != pos[1] || slot(3) != pos[2]) bad = bad + 1;
            if (n > 0 && (same !== 32'h007 || mm(1) != 300 || mm(2) != 345 || mm(3) != 405)) bad = bad + 1;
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
        clean; put(M + 2, 200, 200, 46, 0, 9); frame; ok("comes back at once, colour kept", slot(9) == M && mm(9) == 300);
        clean; put(0, 150, 200, 46, 1, 7); frame;
        for (n = 1; n <= 12 && sh(7) != "S"; n = n + 1) begin clean; put(0, 150, 200, 46, 0, 7); frame; end
        ok("first picture was wrong: corrected after 3 more", n - 1 == 3 && mm(7) == 300);

        $display("---- 隨機 400 張 ----");
        clr = 1; frame; bad = 0; t = 0; clean;
        for (k = 0; k < NO; k = k + 1) begin on[k] = 0; was[k] = 0; pos[k] = -1; wx[k] = 40 + 78 * (k % M); wy[k] = 60 + 110 * (k / M); wa[k] = 20 + $unsigned($random) % 30; end
        for (n = 0; n < 400; n = n + 1) begin
            clean;
            for (c = 0; c < 4; c = c + 1) begin                       // 顏色 c 的物體代號 c*8 .. c*8+7
                s = $unsigned($random) % M; q = 1 + 2 * ($unsigned($random) % 4);
                for (k = 0; k < M; k = k + 1) begin
                    if ($unsigned($random) % 20 == 0) on[c*M+k] = !on[c*M+k];
                    walk(wx[c*M+k], 40 + 78 * k); walk(wy[c*M+k], 60 + 110 * c);
                    if (on[c*M+k]) put(c*M + (s + k*q) % M, wx[c*M+k], wy[c*M+k], wa[c*M+k], k % 3 == 1, 100 + c*M + k);
                end
            end
            frame;
            for (k = 0; k < NO; k = k + 1) begin
                s = slot(100 + k);
                if (on[k] != (s >= 0)) bad = bad + 1;                                       // 在畫面裡的都要有，不在的都要沒有
                if (on[k] && s >= 0) begin
                    t = t + 1;
                    if (s / M != k / M) bad = bad + 1;                                      // 顏色不能變
                    if (was[k] ? (s != pos[k] || !same[s]) : same[s]) bad = bad + 1;        // 編號不變；新來的要重新開始
                    if (shp[s*8 +: 8] != ((k % M % 3 == 1) ? "C" : "S")) bad = bad + 1;
                    pos[k] = s;
                end
                was[k] = on[k];
            end
        end
        $display("     %0d objects checked, %0d wrong", t, bad);
        ok("numbers, colours, shapes all right", bad == 0 && t > 4000);
        ok("lowest free number is used", over == 0);
        if (errors == 0) $display("PASS"); else $display("FAILED with %0d errors", errors);
        $finish;
    end
endmodule
