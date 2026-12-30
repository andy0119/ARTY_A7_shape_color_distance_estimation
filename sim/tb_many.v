`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// tb_many : 整顆 top，畫面裡有很多方塊 (需要 sim/xilinx_stubs.v)，影像從相機腳位送進來
//   第 1、2 張: 64 個四種顏色混在一起的方塊 (18x18)，第 2 張整個移動 (3, 2) 點
//     -> 每一個都要找到，顏色、位置、形狀、距離正確，移動後編號不變；標籤不超出畫面；文字每一個都有印
//   第 3 張: 只剩一種顏色，64 個都是黃色 -> 一種顏色也可以 64 個
//   第 4 張: 96 個 -> 留下 64 個，四種顏色都還在，不會當掉
//   第 5 張: 沒有方塊 -> 全部清掉
// ---------------------------------------------------------------------------
module tb_many;
    reg clk = 0; always #5 clk = ~clk;
    reg pclk = 0; always #17.857 pclk = ~pclk;                       // 28 MHz
    reg vs = 0, hr = 0; reg [7:0] d = 0;
    wire [3:0] led; wire [7:0] jc, jb;
    assign jc[1] = pclk; assign jc[2] = hr; assign jc[6] = vs;
    pullup (jc[3]); pullup (jc[7]);
    top #(.STAT_EVERY(1)) dut (.clk100(clk), .ck_rst_n(1'b1), .btn(4'd0), .sw(4'b0100), .led(led), .led0_r(), .led0_g(), .led0_b(),
        .uart_txd(), .uart_rxd(1'b1), .jc(jc), .jd({d[0], d[2], d[4], d[6], d[1], d[3], d[5], d[7]}), .jb(jb));

    integer errors = 0, i, j, k, m, c, id;
    task chk(input [319:0] name, input integer got, input integer lo, input integer hi);
        if (^got === 1'bx || got < lo || got > hi) begin errors = errors + 1; $display("FAIL %0s: got %0d, expected %0d..%0d", name, got, lo, hi); end
        else $display("ok   %0s = %0d", name, got);
    endtask
    // 第 q 個位置 (4 列 x 24 行，間隔 26 x 24 點) 有沒有方塊、什麼顏色
    integer mode = 0, sx = 0, sy = 0, q, nc = 0; reg [7:0] tx [0:16383];
    function        used(input integer q); used = (mode == 4) ? 1'b0 : (mode == 3) ? 1'b1 : (q % 3 != 2); endfunction
    function [1:0]  col(input integer q); col = (mode == 2) ? 2'd3 : (q * 7 + q / 5) % 4; endfunction
    function [15:0] rgb(input [1:0] c); rgb = (c == 0) ? {5'd24, 6'd4, 5'd5} : (c == 1) ? {5'd3, 6'd13, 5'd5} : (c == 2) ? {5'd4, 6'd12, 5'd8} : {5'd24, 6'd36, 5'd3}; endfunction
    reg [15:0] p;
    integer t0 = 0, cyc = 0, tcalc = 0; always @(posedge clk) begin cyc = cyc + 1; if (dut.mat_go) t0 = cyc; if (dut.dist_upd) tcalc = cyc - t0; end
    task frame;                                                       // 一張影像 + 下一個 VSYNC，等算完、標籤和文字都送完
        begin
            @(negedge pclk) vs = 1; repeat (400) @(negedge pclk); vs = 0; repeat (100) @(negedge pclk);
            for (j = 0; j < 112; j = j + 1) begin
                for (i = 0; i < 640; i = i + 1) begin
                    p = 16'h8410; q = (j - 8 - sy) / 24 * 24 + (i - 6 - sx) / 26;
                    if (j >= 8 + sy && i >= 6 + sx && (j - 8 - sy) / 24 < 4 && (i - 6 - sx) / 26 < 24 && (j - 8 - sy) % 24 < 18 && (i - 6 - sx) % 26 < 18 && used(q)) p = rgb(col(q));
                    @(negedge pclk) begin hr = 1; d = p[15:8]; end
                    @(negedge pclk) d = p[7:0];
                end
                @(negedge pclk) hr = 0; repeat (30) @(negedge pclk);
            end
            @(negedge pclk) vs = 1; nc = 0; repeat (400) @(negedge pclk); vs = 0;
            wait (dut.dist_upd); m = dut.ov_tgl; wait (dut.ov_tgl != m); repeat (600000) @(posedge clk); // 讀完編號、標籤、文字
        end
    endtask
    // UART: 直接看送出的字 (不等它一個位元一個位元送完)
    always @(posedge clk) if (dut.tx_valid) begin tx[nc] = dut.tx_data; nc = nc + 1; end
    initial begin
        force dut.tx_busy = 1'b0; force dut.clk_pix = 1'b0; force dut.clk_ser = 1'b0; force dut.ov_ack = dut.ov_tgl;       // HDMI 在 tb_hdmi 檢查
        force dut.init_done = 1'b1; force dut.chip_id = 16'h5640; force dut.sccb_err = 8'd0; force dut.u_rep.p_info = 1'b0; force dut.u_rep.p_boot = 1'b0;
    end

    // 每個方塊都要在物體表裡，而且只有一個；記住它的編號
    reg [7:0] num [0:95]; integer n_miss, n_shape, n_dist, n_move, dmin, dmax, x, y; reg [5:0] pl; reg [140:0] tb; reg [20:0] rs;
    task look(input check_move);
        begin
            n_miss = 0; n_shape = 0; n_dist = 0; n_move = 0; dmin = 9999; dmax = 0;
            for (q = 0; q < 96; q = q + 1) if (used(q)) begin
                x = 6 + sx + 26 * (q % 24); y = 8 + sy + 24 * (q / 24); c = col(q); k = 0;
                for (id = 0; id < 64; id = id + 1) if (dut.u_match.idv[c][id]) begin
                    pl = dut.u_match.map[c * 64 + id]; tb = dut.u_match.tab[pl];
                    if (tb[96 +: 11] + 1 >= x && tb[96 +: 11] <= x + 1 && tb[118 +: 11] + 1 >= y && tb[118 +: 11] <= y + 1 && tb[107 +: 11] + 1 >= x + 17 && tb[107 +: 11] <= x + 18 && tb[129 +: 11] + 1 >= y + 17 && tb[129 +: 11] <= y + 18) begin
                        k = k + 1; if (check_move && num[q] != c * 64 + id) n_move = n_move + 1; num[q] = c * 64 + id;
                        rs = dut.u_dist.res[pl]; if (dut.u_shape.tab[pl][50:43] != "S") n_shape = n_shape + 1;
                        if (!rs[20] || rs[19:0] < 690 || rs[19:0] > 850) n_dist = n_dist + 1; if (rs[19:0] < dmin) dmin = rs[19:0]; if (rs[19:0] > dmax) dmax = rs[19:0];
                    end
                end
                if (k != 1) n_miss = n_miss + 1;
            end
            $display("     distances %0d..%0d mm (13800 / 18 = 767), calculated in %0d clocks", dmin, dmax, tcalc);
        end
    endtask
    // 標籤: 疊圖記憶體的內容 (這裡把 64 個方塊擠在畫面上方四分之一，一定有些標籤沒位置；標籤的位置在 tb_label 檢查)
    integer lx [0:63], ly [0:63], lw [0:63], n_off, n_over;
    task labels;
        begin
            n_off = 0; n_over = 0;
            for (k = 0; k < dut.ov_n; k = k + 1) begin
                lx[k] = dut.u_hdmi.lab_ram[{dut.ov_tgl, k[5:0]}][10:0]; ly[k] = dut.u_hdmi.lab_ram[{dut.ov_tgl, k[5:0]}][21:11]; lw[k] = 16 * dut.u_hdmi.lab_ram[{dut.ov_tgl, k[5:0]}][54:50];
                if (lw[k] == 0 || lx[k] + lw[k] > 640 || ly[k] > 464) n_off = n_off + 1;
                for (i = 0; i < k; i = i + 1) if (lx[i] < lx[k] + lw[k] && lx[k] < lx[i] + lw[i] && ly[i] < ly[k] + 16 && ly[k] < ly[i] + 16) n_over = n_over + 1;
            end
        end
    endtask
    // 文字: 四行，每個 "顏色編號:" 算一個；有物體的個數、四行的開頭
    integer n_line, n_item, n_real;
    task text;
        begin
            n_line = 0; n_item = 0; n_real = 0;
            for (k = 0; k < nc; k = k + 1) begin
                if (tx[k] == 8'h0A) n_line = n_line + 1;
                if (tx[k] == ":") begin n_item = n_item + 1; if (tx[k + 1] != "-") n_real = n_real + 1; end
            end
        end
    endtask

    initial begin
        #2000; mode = 0; frame;                                       // 第一個 VSYNC 之前沒有影像
        look(0); chk("64 blocks: objects", dut.r_n, 64, 64); chk("64 blocks: missing", n_miss, 0, 0); chk("wrong shapes", n_shape, 0, 0); chk("wrong distances", n_dist, 0, 0);
        chk("leds", led, 15, 15); chk("places used", &dut.o_valid, 1, 1); chk("calculation time (clocks)", tcalc, 1, 250000);
        labels; chk("labels", dut.ov_n, 64, 64); chk("form of the labels", dut.ov_lv, 2, 2); chk("labels off screen", n_off, 0, 0); chk("labels on each other", n_over, 0, 20);
        text; chk("text lines", n_line, 4, 4); chk("objects in the text", n_real, 64, 64);
        sx = 3; sy = 2; frame; look(1); chk("moved: missing", n_miss, 0, 0); chk("moved: numbers changed", n_move, 0, 0); chk("moved: wrong shapes", n_shape, 0, 0); chk("moved: wrong distances", n_dist, 0, 0);
        mode = 2; frame; look(0); chk("64 yellow: objects", dut.r_n, 64, 64); chk("64 yellow: missing", n_miss, 0, 0); chk("64 yellow: wrong shapes", n_shape, 0, 0); chk("64 yellow: only this led", led, 8, 8);
        chk("64 yellow: highest number", &dut.u_match.idv[3], 1, 1); chk("64 yellow: calculation time (clocks)", tcalc, 1, 300000); text; chk("64 yellow: objects in the text", n_real, 64, 64);
        mode = 3; frame; chk("96 blocks: objects", dut.r_n, 64, 64); chk("96 blocks: all colours", led, 15, 15);
        mode = 4; frame; chk("no blocks: objects", dut.r_n, 0, 0); chk("no blocks: leds", led, 0, 0); chk("no blocks: labels", dut.ov_n, 0, 0); text; chk("no blocks: objects in the text", n_real, 0, 0);
        if (errors == 0) $display("PASS"); else $display("FAILED with %0d errors", errors);
        $finish;
    end
    initial begin #200_000_000; $display("FAILED: timeout"); $finish; end
endmodule
