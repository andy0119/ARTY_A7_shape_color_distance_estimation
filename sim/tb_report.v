`timescale 1ns/1ps
// tb_report : 檢查 UART 報告文字 (每色一行、12 個物體、INFO)
module tb_report;
    reg clk = 0; always #5 clk = ~clk;
    reg rst = 1;
    localparam integer NF = 98;
    reg  [NF*20-1:0] fields;
    reg req_stat = 0, req_info = 0;
    wire tx_valid; wire [7:0] tx_data;
    reg  busy = 0;
    report #(.NF(NF)) u (.clk(clk), .rst(rst), .fields(fields), .req_stat(req_stat), .req_info(req_info),
        .req_boot(1'b0), .req_img(1'b0), .img_addr(), .img_data(8'h00),
        .tx_valid(tx_valid), .tx_data(tx_data), .tx_busy(busy));
    always @(posedge clk) if (tx_valid) $write("%c", tx_data);
    integer o;
    initial begin
        fields = 0;
        // 紅 1: 正方形 346 mm；紅 2: 長方形 1234 mm；綠 1: 圓形
        fields[(0*7+0)*20 +: 20] = 346;  fields[(0*7+1)*20 +: 20] = 80; fields[(0*7+6)*20 +: 20] = "S";
        fields[(1*7+0)*20 +: 20] = 1234; fields[(1*7+2)*20 +: 20] = 40; fields[(1*7+6)*20 +: 20] = "R";
        fields[(3*7+0)*20 +: 20] = 350;  fields[(3*7+5)*20 +: 20] = 5013; fields[(3*7+6)*20 +: 20] = "C";
        for (o = 0; o < 12; o = o + 1) if (o != 0 && o != 1 && o != 3) fields[(o*7+6)*20 +: 20] = "-";
        fields[84*20 +: 20] = 11080; fields[87*20 +: 20] = 16'h5640; fields[89*20 +: 20] = 640;
        fields[96*20 +: 20] = "-"; fields[97*20 +: 20] = 150;
        #50 rst = 0;
        @(posedge clk) req_stat = 1; @(posedge clk) req_stat = 0;
        #400000;
        @(posedge clk) req_info = 1; @(posedge clk) req_info = 0;
        #100000 $finish;
    end
endmodule
