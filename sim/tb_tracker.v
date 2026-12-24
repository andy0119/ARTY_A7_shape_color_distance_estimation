`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// tb_tracker : color_detect + blob_tracker 的特殊情況
//   1. 上方 6 個小雜物 + 下方 1 個大方塊 -> 大方塊一定要留下
//   2. 兩條相距 40 像素、外框重疊的斜條   -> 兩個物體
//   3. U 形 (兩臂最後相連)               -> 一個物體
//   4. 貼著畫面右下角的方塊              -> 最後一列也要算到
//   5. 色相: 四色要認得，橘 / 洋紅 / 青 / 紫 / 膚色不算任何顏色
// ---------------------------------------------------------------------------
module tb_tracker;
    reg clk = 0; always #5 clk = ~clk;
    reg rst = 1, v = 0, fs = 0;
    reg [10:0] x = 0, y = 0;
    reg [15:0] p = 0;
    wire [11:0] rv; wire [131:0] x0, x1, y0, y1; wire [239:0] cnt, hull; wire [3:0] m; wire tgl;
    color_detect dut (.clk(clk), .rst(rst), .pix_valid(v), .pix(p), .x(x), .y(y), .frame_sync(fs), .th(8'd96), .margin(8'd24),
        .s1_valid(), .s1_pix(), .s1_x(), .s1_y(), .s1_match(m), .res_valid(rv), .res_xmin(x0), .res_xmax(x1),
        .res_ymin(y0), .res_ymax(y1), .res_cnt(cnt), .res_dp(), .res_dm(), .res_hull(hull), .res_oct(), .res_asym(), .res_tgl(tgl));

    localparam [15:0] RED = 16'hF800, GRAY = 16'h8410;
    integer errors = 0, i, j, k, big, sc;
    task chk(input [255:0] name, input integer got, input integer exp);
        if (got !== exp) begin errors = errors + 1; $display("FAIL %0s: got %0d, expected %0d", name, got, exp); end
        else $display("ok   %0s = %0d", name, got);
    endtask
    function hitp(input integer s, input integer a, input integer b);
        case (s)
            1: hitp = (b >= 20 && b < 40 && a >= 20 && a < 500 && (a - 20) % 80 < 20) || (b >= 100 && b < 160 && a >= 300 && a < 360);
            2: hitp = b >= 20 && b < 120 && ((a >= 100 + b && a < 120 + b) || (a >= 160 + b && a < 180 + b));
            3: hitp = b >= 20 && b < 100 && a >= 100 && a < 200 && (a < 120 || a >= 180 || b >= 80);
            default: hitp = b >= 440 && a >= 600;
        endcase
    endfunction
    reg t0;
    task frame(input integer s, input integer yb, input integer ye);
        begin
            for (j = yb; j < ye; j = j + 1) for (i = 0; i < 640; i = i + 1)
                @(negedge clk) begin v = 1; x = i; y = j; p = hitp(s, i, j) ? RED : GRAY; end
            @(negedge clk) v = 0;
            repeat (4) @(negedge clk);
            t0 = tgl; fs = 1; @(negedge clk) fs = 0;
            repeat (100) @(negedge clk);
            chk("result toggled once", tgl !== t0, 1);
        end
    endtask
    task color(input [4:0] r, input [5:0] g, input [4:0] b, input [3:0] exp, input [127:0] name);
        begin @(negedge clk) begin v = 1; x = 0; y = 0; p = {r, g, b}; end @(negedge clk) v = 0; chk(name, m, exp); end
    endtask

    initial begin
        #100 rst = 0;
        frame(1, 0, 180); big = 0;
        for (k = 0; k < 3; k = k + 1) if (rv[k] && x0[k*11 +: 11] == 300 && y0[k*11 +: 11] == 100 && cnt[k*20 +: 20] == 3600) big = big + 1;
        chk("big block kept", big, 1); chk("objects", rv[2:0], 7);
        frame(2, 0, 140); chk("two bars", rv[2:0], 3); chk("bar pixels", cnt[19:0], 2000);
        frame(3, 0, 120); chk("U shape", rv[2:0], 1); chk("U xmin", x0[10:0], 100); chk("U xmax", x1[10:0], 199);
        chk("U pixels", cnt[19:0], 60*40 + 20*100);
        frame(4, 430, 480); chk("corner", rv[2:0], 1); chk("corner ymax", y1[10:0], 479); chk("corner pixels", cnt[19:0], 1600);
        chk("corner hull", hull[19:0], 1600);
        // 實拍方塊的顏色 (docs/images/hdmi_result.jpg)
        color(5'd24, 6'd4,  5'd5,  4'b0001, "red");    color(5'd3,  6'd13, 5'd5,  4'b0010, "green");
        color(5'd4,  6'd12, 5'd8,  4'b0100, "blue");   color(5'd24, 6'd36, 5'd3,  4'b1000, "yellow");
        color(5'd18, 6'd24, 5'd3,  4'b1000, "yellow side");
        color(5'd31, 6'd32, 5'd0,  4'b0000, "orange"); color(5'd31, 6'd0,  5'd31, 4'b0000, "magenta");
        color(5'd0,  6'd63, 5'd31, 4'b0000, "cyan");   color(5'd16, 6'd0,  5'd31, 4'b0000, "purple");
        color(5'd25, 6'd33, 5'd12, 4'b0000, "skin");   color(5'd16, 6'd32, 5'd16, 4'b0000, "gray");
        if (errors == 0) $display("PASS"); else $display("FAILED with %0d errors", errors);
        $finish;
    end
endmodule
