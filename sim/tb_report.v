`timescale 1ns/1ps
// tb_report : 檢查 UART 報告文字 (每色一行，1~3 號一定印，4 號以後有物體才印；INFO)，逐行和期望文字比對
//   另外檢查: 正在印的時候來了新的清單，印出來的還是同一張影像的資料
module tb_report;
    reg clk = 0; always #5 clk = ~clk;
    reg rst = 1;
    localparam integer NSYS = 15;
    reg  [NSYS*20-1:0] sys = 0;
    reg  req_stat = 0, req_info = 0, s_start = 0, s_v = 0, s_busy = 0;
    reg  [7:0] s_a = 0, s_shape = 0; reg [19:0] s_dist = 0, s_cnt = 0; reg [10:0] s_w = 0, s_h = 0, s_cx = 0, s_cy = 0;
    wire tx_valid; wire [7:0] tx_data;
    reg  busy = 0;
    report #(.NSYS(NSYS)) u (.clk(clk), .rst(rst), .s_busy(s_busy), .s_start(s_start), .s_v(s_v), .s_a(s_a), .s_shape(s_shape), .s_dist(s_dist),
        .s_w(s_w), .s_h(s_h), .s_cx(s_cx), .s_cy(s_cy), .s_cnt(s_cnt), .sys(sys), .req_stat(req_stat), .req_info(req_info),
        .req_boot(1'b0), .req_img(1'b0), .req_wav(1'b0), .img_addr(), .img_data(8'h00), .wav_data(8'h00),
        .tx_valid(tx_valid), .tx_data(tx_data), .tx_busy(busy));
    always @(posedge clk) if (tx_valid) $write("%c", tx_data);
    integer errors = 0, lines = 0, k;
    reg [8*300-1:0] got = 0, exp;
    always @(posedge clk) if (tx_valid) begin
        if (tx_data == 8'h0A) begin
            lines = lines + 1;
            case (lines)
                1: exp = "R1:S D=00346 W=080 H=000 X=000 Y=000 N=000000 | R2:R D=01234 W=000 H=040 X=000 Y=000 N=000000 | R3:- D=00000 W=000 H=000 X=000 Y=000 N=000000";
                2: exp = "G1:C D=00350 W=000 H=000 X=000 Y=000 N=005013 | G2:- D=00000 W=000 H=000 X=000 Y=000 N=000000 | G3:- D=00000 W=000 H=000 X=000 Y=000 N=000000";
                3: exp = "B1:- D=00000 W=000 H=000 X=000 Y=000 N=000000 | B2:- D=00000 W=000 H=000 X=000 Y=000 N=000000 | B3:- D=00000 W=000 H=000 X=000 Y=000 N=000000";
                4: exp = "Y1:- D=00000 W=000 H=000 X=000 Y=000 N=000000 | Y2:- D=00000 W=000 H=000 X=000 Y=000 N=000000 | Y3:- D=00000 W=000 H=000 X=000 Y=000 N=000000";
                // 第二份清單: 1~3 號一定印，4 號以後只印有物體的
                5: exp = "R1:S D=00300 W=046 H=046 X=100 Y=200 N=002116 | R2:- D=00000 W=000 H=000 X=000 Y=000 N=000000 | R3:C D=00301 W=046 H=046 X=100 Y=200 N=002116 | R5:S D=00302 W=046 H=046 X=100 Y=200 N=002116 | R64:T D=00303 W=046 H=046 X=100 Y=200 N=002116";
                6: exp = "G1:- D=00000 W=000 H=000 X=000 Y=000 N=000000 | G2:- D=00000 W=000 H=000 X=000 Y=000 N=000000 | G3:- D=00000 W=000 H=000 X=000 Y=000 N=000000";
                7: exp = "B1:- D=00000 W=000 H=000 X=000 Y=000 N=000000 | B2:- D=00000 W=000 H=000 X=000 Y=000 N=000000 | B3:- D=00000 W=000 H=000 X=000 Y=000 N=000000";
                8: exp = "Y1:- D=00000 W=000 H=000 X=000 Y=000 N=000000 | Y2:- D=00000 W=000 H=000 X=000 Y=000 N=000000 | Y3:- D=00000 W=000 H=000 X=000 Y=000 N=000000 | Y10:R D=00400 W=046 H=046 X=100 Y=200 N=002116 | Y29:? D=00000 W=046 H=046 X=100 Y=200 N=002116";
                default: exp = "INFO F=0640x0000 FPS=000 PCLK=00000kHz K=011080 TH=000 MG=000 INIT=0 ID=5640 ERR=000 MAP=0 TRY=000 TEMP=045 OFS=-0150";
            endcase
            if (got !== exp) begin errors = errors + 1; $display("FAIL line %0d", lines); end
            else $display("ok   line %0d", lines);
            got = 0;
        end else if (tx_data != 8'h0D) got = {got[8*299-1:0], tx_data};
    end
    task item(input integer c, input integer id, input [7:0] sh, input integer d, input integer w, input integer h, input integer cx, input integer cy, input integer n);
        begin
            @(negedge clk) s_a = c * 64 + id - 1; s_shape = sh; s_dist = d; s_w = w; s_h = h; s_cx = cx; s_cy = cy; s_cnt = n; s_v = 1;
            @(negedge clk) s_v = 0; repeat (6) @(negedge clk);
        end
    endtask
    task open; begin @(negedge clk) s_start = 1; s_busy = 1; @(negedge clk) s_start = 0; end endtask
    task shut; begin s_busy = 0; repeat (3) @(negedge clk); end endtask
    task print; begin @(negedge clk) req_stat = 1; @(negedge clk) req_stat = 0; end endtask
    initial begin
        sys[0*20 +: 20] = 11080; sys[3*20 +: 20] = 16'h5640; sys[5*20 +: 20] = 640;
        sys[12*20 +: 20] = "-"; sys[13*20 +: 20] = 150; sys[14*20 +: 20] = 45;
        #50 rst = 0;
        // 紅 1: 正方形 346 mm；紅 2: 長方形 1234 mm；綠 1: 圓形
        open; item(0, 1, "S", 346, 80, 0, 0, 0, 0); item(0, 2, "R", 1234, 0, 40, 0, 0, 0); item(1, 1, "C", 350, 0, 0, 0, 0, 5013); shut; print;
        // 印到一半來了別的清單: 不能混進來
        #100000 open; item(2, 1, "T", 777, 1, 2, 3, 4, 5); item(3, 7, "T", 777, 1, 2, 3, 4, 5); shut;
        wait (lines == 4); #1000;
        // 要印的時候清單正在送: 等它送完
        open; item(0, 1, "S", 300, 46, 46, 100, 200, 2116); print; #3000 item(0, 3, "C", 301, 46, 46, 100, 200, 2116); item(0, 5, "S", 302, 46, 46, 100, 200, 2116);
        item(0, 64, "T", 303, 46, 46, 100, 200, 2116); item(3, 10, "R", 400, 46, 46, 100, 200, 2116); item(3, 29, "?", 0, 46, 46, 100, 200, 2116); shut;
        wait (lines == 8); #1000;
        @(posedge clk) req_info = 1; @(posedge clk) req_info = 0;
        #100000;
        if (errors == 0 && lines == 9) $display("PASS"); else $display("FAILED with %0d errors, %0d lines", errors, lines);
        $finish;
    end
    initial begin #20_000_000; $display("FAILED: timeout"); $finish; end
endmodule
