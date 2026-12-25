`timescale 1ns/1ps
// tb_report : 檢查 UART 報告文字 (每色一行、12 個物體、INFO)，逐行和期望文字比對
module tb_report;
    reg clk = 0; always #5 clk = ~clk;
    reg rst = 1;
    localparam integer NF = 99;
    reg  [NF*20-1:0] fields;
    reg req_stat = 0, req_info = 0;
    wire tx_valid; wire [7:0] tx_data;
    reg  busy = 0;
    report #(.NF(NF)) u (.clk(clk), .rst(rst), .fields(fields), .req_stat(req_stat), .req_info(req_info),
        .req_boot(1'b0), .req_img(1'b0), .req_wav(1'b0), .img_addr(), .img_data(8'h00), .wav_data(8'h00),
        .tx_valid(tx_valid), .tx_data(tx_data), .tx_busy(busy));
    always @(posedge clk) if (tx_valid) $write("%c", tx_data);
    integer o, errors = 0, lines = 0;
    reg [8*160-1:0] got = 0, exp;
    always @(posedge clk) if (tx_valid) begin
        if (tx_data == 8'h0A) begin
            lines = lines + 1;
            case (lines)
                1: exp = "R1:S D=00346 W=080 H=000 X=000 Y=000 N=000000 | R2:R D=01234 W=000 H=040 X=000 Y=000 N=000000 | R3:- D=00000 W=000 H=000 X=000 Y=000 N=000000";
                2: exp = "G1:C D=00350 W=000 H=000 X=000 Y=000 N=005013 | G2:- D=00000 W=000 H=000 X=000 Y=000 N=000000 | G3:- D=00000 W=000 H=000 X=000 Y=000 N=000000";
                3: exp = "B1:- D=00000 W=000 H=000 X=000 Y=000 N=000000 | B2:- D=00000 W=000 H=000 X=000 Y=000 N=000000 | B3:- D=00000 W=000 H=000 X=000 Y=000 N=000000";
                4: exp = "Y1:- D=00000 W=000 H=000 X=000 Y=000 N=000000 | Y2:- D=00000 W=000 H=000 X=000 Y=000 N=000000 | Y3:- D=00000 W=000 H=000 X=000 Y=000 N=000000";
                default: exp = "INFO F=0640x0000 FPS=000 PCLK=00000kHz K=011080 TH=000 MG=000 INIT=0 ID=5640 ERR=000 MAP=0 TRY=000 TEMP=045 OFS=-0150";
            endcase
            if (got !== exp) begin errors = errors + 1; $display("FAIL line %0d", lines); end
            else $display("ok   line %0d", lines);
            got = 0;
        end else if (tx_data != 8'h0D) got = {got[8*159-1:0], tx_data};
    end
    initial begin
        fields = 0;
        // 紅 1: 正方形 346 mm；紅 2: 長方形 1234 mm；綠 1: 圓形
        fields[(0*7+0)*20 +: 20] = 346;  fields[(0*7+1)*20 +: 20] = 80; fields[(0*7+6)*20 +: 20] = "S";
        fields[(1*7+0)*20 +: 20] = 1234; fields[(1*7+2)*20 +: 20] = 40; fields[(1*7+6)*20 +: 20] = "R";
        fields[(3*7+0)*20 +: 20] = 350;  fields[(3*7+5)*20 +: 20] = 5013; fields[(3*7+6)*20 +: 20] = "C";
        for (o = 0; o < 12; o = o + 1) if (o != 0 && o != 1 && o != 3) fields[(o*7+6)*20 +: 20] = "-";
        fields[84*20 +: 20] = 11080; fields[87*20 +: 20] = 16'h5640; fields[89*20 +: 20] = 640;
        fields[96*20 +: 20] = "-"; fields[97*20 +: 20] = 150; fields[98*20 +: 20] = 45;
        #50 rst = 0;
        @(posedge clk) req_stat = 1; @(posedge clk) req_stat = 0;
        #400000;
        @(posedge clk) req_info = 1; @(posedge clk) req_info = 0;
        #100000;
        if (errors == 0 && lines == 5) $display("PASS"); else $display("FAILED with %0d errors, %0d lines", errors, lines);
        $finish;
    end
endmodule
