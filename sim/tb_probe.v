`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// tb_probe : 錄相機訊號 (sig_probe) 的整顆測試，把 UART 送出的內容存成 probe.hex，
//   由 PC 程式 (tools/signal_check.py) 分析，算出來的時間要和這裡設定的延遲一樣 (sim/check_probe.py)
//   case.txt: 0 = 正常 (各條線延遲不同)   1 = 另一種插法、D3 斷線、D0 D1 碰在一起、延遲超出約束   2 = 沒接相機
// ---------------------------------------------------------------------------
module tb_probe;
    reg clk = 0; always #5 clk = ~clk;
    integer cs = 0, f, i, n = 0;
    reg ori = 0, on = 1;
    wire [7:0] jc, jd, jb; wire [3:0] led; wire lr, lg, lb, txd; reg rxd = 1;
    wire cp, ch, cv, sl; wire [7:0] cd;
    // 排線延遲: Dn 上升 1.0 + 0.5n ns、下降再多 0.4 ns (cs = 1 時全部加 4 ns，D7 另外有 ±1.5 ns 抖動)；HREF 1.5 ns；PCLK 0
    reg [7:0] dd = 0; reg hd = 0; real ex = 0.0, jit = 0.0;
    genvar g;
    generate for (g = 0; g < 8; g = g + 1) begin : g_d
        always @(posedge cd[g]) dd[g] <= #(1.0 + 0.5 * g + ex + ((g == 7) ? jit * ($random % 1000) / 1000.0 : 0.0)) 1'b1;
        always @(negedge cd[g]) dd[g] <= #(1.4 + 0.5 * g + ex + ((g == 7) ? jit * ($random % 1000) / 1000.0 : 0.0)) 1'b0;
    end endgenerate
    always @(ch) hd <= #(1.5 + ex) ch;
    wire [7:0] w = (cs == 1) ? {dd[7:4], 1'b0, dd[2:1], dd[1]} : dd;
    wire [7:0] cam_jc = {1'bz, cv, 1'bz, 1'bz, 1'bz, hd, cp, 1'bz};
    wire [7:0] cam_jd = {w[0], w[2], w[4], w[6], w[1], w[3], w[5], w[7]};
    generate for (g = 0; g < 8; g = g + 1) begin : g_p
        assign jc[g] = !on ? 1'bz : ori ? cam_jc[g ^ 4] : cam_jc[g];
        assign jd[g] = !on ? 1'bz : ori ? cam_jd[g ^ 4] : cam_jd[g];
        if (g != 3 && g != 7) pulldown (jc[g]);
        pulldown (jd[g]);
    end endgenerate
    assign jc[7] = (on && !ori && sl) ? 1'b0 : 1'bz;
    assign jc[3] = (on &&  ori && sl) ? 1'b0 : 1'bz;
    pullup (jc[3]); pullup (jc[7]);
    ov5640_model #(.PCLK_HALF(17.857), .LINES(40), .NOISE(1)) cam (.power(on), .nack_pm(10'd0), .xclk(ori ? jc[1] : jc[5]), .scl(ori ? jc[7] : jc[3]), .sda(ori ? jc[3] : jc[7]),
        .sda_low(sl), .pclk(cp), .href(ch), .vsync(cv), .d(cd));
    top #(.SYS_HZ(1_000_000), .BAUD(250_000)) dut (.clk100(clk), .ck_rst_n(1'b1), .btn(4'd0), .sw(4'b0100), .led(led), .led0_r(lr), .led0_g(lg), .led0_b(lb),
        .uart_txd(txd), .uart_rxd(rxd), .jc(jc), .jd(jd), .jb(jb));
    initial begin force dut.clk_pix = 1'b0; force dut.clk_ser = 1'b0; end        // HDMI 和這裡無關
    task send(input [7:0] c); integer b; begin
        @(negedge clk) rxd = 0; repeat (4) @(negedge clk);
        for (b = 0; b < 8; b = b + 1) begin rxd = c[b]; repeat (4) @(negedge clk); end
        rxd = 1; repeat (8) @(negedge clk);
    end endtask
    always @(posedge clk) if (dut.tx_valid) begin $fwrite(f, "%02x\n", dut.tx_data); n = n + 1; end
    task record(input integer k); for (i = 0; i < k; i = i + 1) begin send("w"); @(posedge dut.wav_done); wait (dut.u_rep.img_addr == 15'd0); wait (dut.u_rep.img_addr == 15'd4095); #20000; #(777 * i); end endtask
    initial begin
        i = $fopen("case.txt", "r"); if (i != 0) begin n = $fscanf(i, "%d", cs); $fclose(i); n = 0; end
        ori = (cs == 1); on = (cs != 2); if (cs == 1) begin ex = 4.0; jit = 1.5; end
        f = $fopen("probe.hex", "w");
        if (on) begin wait (dut.init_done === 1'b1); #3000000; end else #1500000;
        send("i"); #100000; send("P"); #400000;
        if (on) $display("bars on: %h", cam.mem[16'h503D]);
        record(8); send("p"); #400000; if (on) $display("bars off: %h", cam.mem[16'h503D]); record(4);
        $fclose(f); $display("DONE %0d bytes, map %0d", n, dut.map_sel); $finish;
    end
endmodule
