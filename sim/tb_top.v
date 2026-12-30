`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// tb_top : 整顆 top，從相機腳位送影像、從 UART 腳位下指令 (需要 sim/xilinx_stubs.v)
//   畫面: 轉 30 度的紅色長方形 (80x40)、藍色正方形 (46x46)、橘色方塊 (不該被認出來)
//   檢查: 形狀、距離、輪廓線、兩點校正指令、INFO 的 OFS、相機停止輸出後清掉結果並亮紅燈、
//         計算途中 VSYNC 又來一次
//   (相機的 SCCB 沒有模擬，init_done / 晶片 ID 用 force 給)
// ---------------------------------------------------------------------------
module tb_top;
    reg clk = 0; always #5 clk = ~clk;
    reg pclk = 0, pon = 1; always #17.857 if (pon) pclk = ~pclk;     // 28 MHz
    reg vs = 0, hr = 0, rxd = 1;
    reg [7:0] d = 0;
    wire txd, lr, lg, lb; wire [3:0] led; wire [7:0] jc, jb;
    // map 0: JC2 = PCLK, JC3 = HREF, JC9 = VSYNC；JD 上排 D7 D5 D3 D1，下排 D6 D4 D2 D0
    assign jc[1] = pclk; assign jc[2] = hr; assign jc[6] = vs;
    pullup (jc[3]); pullup (jc[7]);
    top dut (.clk100(clk), .ck_rst_n(1'b1), .btn(4'd0), .sw(4'b0100), .led(led), .led0_r(lr), .led0_g(lg), .led0_b(lb),
        .uart_txd(txd), .uart_rxd(rxd), .jc(jc), .jd({d[0], d[2], d[4], d[6], d[1], d[3], d[5], d[7]}), .jb(jb));

    integer errors = 0, i, j, k;
    // 某種顏色的第 id 個物體 (從 0 算): 在物體表的哪個位置、有沒有、形狀、距離
    function [5:0]  pl(input integer c, input integer id); pl = dut.u_match.map[c * 64 + id]; endfunction
    function        has(input integer c, input integer id); has = dut.u_match.idv[c][id]; endfunction
    function [7:0]  shp(input integer c, input integer id); shp = has(c, id) ? dut.u_shape.tab[pl(c, id)][50:43] : "-"; endfunction
    function        dv(input integer c, input integer id); dv = has(c, id) && dut.u_dist.res[pl(c, id)][20]; endfunction
    function [19:0] mm(input integer c, input integer id); mm = dut.u_dist.res[pl(c, id)][19:0]; endfunction
    localparam R = 0, G = 1, B = 2, Y = 3;
    real t0;
    task chk(input [255:0] name, input integer got, input integer lo, input integer hi);
        if (^got === 1'bx || got < lo || got > hi) begin errors = errors + 1; $display("FAIL %0s: got %0d, expected %0d..%0d", name, got, lo, hi); end
        else $display("ok   %0s = %0d", name, got);
    endtask
    real u, q;
    reg [15:0] p;
    task frame;
        begin
            @(negedge pclk) vs = 1; repeat (400) @(negedge pclk); vs = 0; repeat (100) @(negedge pclk);
            for (j = 0; j < 104; j = j + 1) begin
                for (i = 0; i < 640; i = i + 1) begin
                    u = (i - 150.3) * 0.8660 + (j - 60.2) * 0.5; q = (j - 60.2) * 0.8660 - (i - 150.3) * 0.5;
                    p = (u >= -40 && u < 40 && q >= -20 && q < 20)       ? {5'd24, 6'd4,  5'd5} :
                        (i >= 300 && i < 346 && j >= 40 && j < 86)       ? {5'd4,  6'd12, 5'd8} :
                        (i >= 450 && i < 510 && j >= 30 && j < 90)       ? {5'd31, 6'd32, 5'd0} : 16'h8410;
                    @(negedge pclk) begin hr = 1; d = p[15:8]; end
                    @(negedge pclk) d = p[7:0];
                end
                @(negedge pclk) hr = 0; repeat (30) @(negedge pclk);
            end
        end
    endtask
    // UART (電腦端 921600)
    localparam real BT = 1085.07;
    reg [7:0] r; reg [8*9-1:0] last = 0, ofs = 0;
    always begin
        @(negedge txd); #(BT*1.5);
        for (k = 0; k < 8; k = k + 1) begin r[k] = txd; #(BT); end
        if (r == 8'h0D && last[71:40] == "OFS=") ofs = last;
        last = {last[63:0], r};
    end
    integer b;
    task send(input [7:0] c);
        begin rxd = 0; #(BT); for (b = 0; b < 8; b = b + 1) begin rxd = c[b]; #(BT); end rxd = 1; #(2*BT); end
    endtask

    initial begin
        force dut.init_done = 1'b1; force dut.chip_id = 16'h5640; force dut.sccb_err = 8'd0;
        // 螢幕時脈: 640x480@60 的標準是 25.175 或 25.2 MHz，容許 0.5%；序列時脈剛好是 5 倍
        #1000 @(posedge dut.clk_pix) t0 = $realtime; repeat (200) @(posedge dut.clk_pix); chk("screen clock (kHz)", 200.0e6 / ($realtime - t0), 25049, 25326);
        @(posedge dut.clk_ser) t0 = $realtime; repeat (1000) @(posedge dut.clk_ser); chk("5 x screen clock (kHz)", 1000.0e6 / ($realtime - t0), 5*25049, 5*25326);
        #2000;
        frame; frame;                                   // 第 2 個 vsync 結算第 1 張
        chk("red: one", dut.u_match.idv[R][31:0], 1, 1); chk("red shape R", shp(R, 0), "R", "R");
        chk("red dist (40 px)", mm(R, 0), 335, 360);
        chk("green / yellow none", {dut.o_any[Y], dut.o_any[G]}, 0, 0);
        chk("blue: one", dut.u_match.idv[B][31:0], 1, 1); chk("blue shape S", shp(B, 0), "S", "S");
        chk("blue dist (46 px)", mm(B, 0), 297, 303);
        chk("frame width", dut.o_fw, 640, 640);
        chk("led", led, 4'b0101, 4'b0101);
        // 輪廓線存在 (x+5, y+5) 的位址: 藍色方塊上緣 y = 40，線在 37、38；橘色方塊上緣 y = 30，不該有線
        i = 0; j = 0; k = 0;
        for (b = 315; b < 341; b = b + 1) begin
            i = i + dut.u_fb.u_y.g_b[6].mem[42*640 + b - 24576][8] + dut.u_fb.u_y.g_b[6].mem[43*640 + b - 24576][8];
            j = j + dut.u_fb.u_y.g_b[6].mem[41*640 + b - 24576][8] + dut.u_fb.u_y.g_b[6].mem[44*640 + b - 24576][8];
            k = k + (dut.u_fb.u_lc.g_b[0].mem[10*160 + b/4] == 2'd2);
        end
        chk("outline above blue block", i, 52, 52); chk("outline is 2 px wide", j, 0, 0); chk("outline colour is blue", k, 26, 26);
        i = 0;
        for (b = 465; b < 500; b = b + 1) for (j = 32; j < 35; j = j + 1) i = i + dut.u_fb.u_y.g_b[5].mem[j*640 + b - 20480][8];
        chk("no outline on orange block", i, 0, 0);
        chk("no red led", dut.led0_r, 0, 0);
        // 兩點校正: 30 cm 看到 48 px、60 cm 看到 25 px -> e = 2 px、K = 300*46
        force dut.u_dist.amax_r = 20'd12288; #100 send("c"); #2000 chk("K after c", dut.k_fx >> 4, 14400, 14400);
        force dut.u_dist.amax_r = 20'd6400;  #100 send("C"); #2000 chk("K after C", dut.k_fx >> 4, 13800, 13800);
        chk("e (px/256)", dut.e_ofs, 512, 512);
        force dut.u_dist.amax_r = 20'd12288; #100 send("C"); #2000 chk("bad C ignored", dut.e_ofs, 512, 512);
        send("i"); #9000000 chk("INFO prints OFS=+0200", ofs == "OFS=+0200", 1, 1);
        // 相機停掉超過 1 秒 (直接把計數器撥到快滿)
        pon = 0; @(negedge clk) force dut.sig_cnt = 28'd99_999_999; repeat (3) @(negedge clk); release dut.sig_cnt;
        repeat (12000) @(posedge clk);
        chk("lost: objects cleared", |dut.o_valid, 0, 0); chk("lost: nothing to label", dut.u_ovl.cnt, 0, 0);
        chk("lost: nothing to print", dut.u_rep.cnt, 0, 0); chk("lost: leds off", led, 0, 0);
        i = 0; j = 0; repeat (32) @(posedge clk) begin i = i + lr; j = j + lg; end
        chk("lost: red led", i, 1, 32); chk("lost: green led off", j, 0, 0);
        pon = 1; frame; frame; chk("recovered", has(R, 0), 1, 1); chk("recovered: signal ok", dut.no_sig, 0, 0);
        // 換張訊號有雜訊: 上一張還在計算時 VSYNC 又來一次 (中間沒有影像)，算到一半的結果不能被清掉
        @(negedge pclk) vs = 1; repeat (400) @(negedge pclk); vs = 0;
        wait (dut.shp_busy); @(negedge pclk) vs = 1; repeat (20) @(negedge pclk); vs = 0;
        wait (dut.dist_upd); repeat (2000) @(negedge pclk);
        chk("VSYNC twice: red kept", dv(R, 0), 1, 1); chk("VSYNC twice: red dist", mm(R, 0), 350, 376);          // 前面校正過: 13800 / (40 - 2) = 363
        chk("VSYNC twice: blue kept", dv(B, 0), 1, 1); chk("VSYNC twice: blue dist", mm(B, 0), 311, 317);  // 13800 / (46 - 2) = 314
        if (errors == 0) $display("PASS"); else $display("FAILED with %0d errors", errors);
        $finish;
    end
endmodule
