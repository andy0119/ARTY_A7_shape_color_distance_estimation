`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// tb_hdmi : 驗證 HDMI 輸出
//   - 從 jb 腳位 (P 端) 收回 DDR 序列資料，以時脈通道對齊 10 bit 字
//   - TMDS 解碼，重建一整張 640x480 畫面
//   - 檢查: 時序 (每列 640 個有效像素、480 列、hsync/vsync 寬度)、
//           畫面緩衝放大、紅色外框、標籤文字、正負端互補
// ---------------------------------------------------------------------------
module tb_hdmi;
    reg clk_pix = 0, clk_ser = 0, clk = 0;
    always #20 clk_pix = ~clk_pix;      // 25 MHz
    always #4  clk_ser = ~clk_ser;      // 125 MHz (相位與 clk_pix 對齊)
    always #5  clk     = ~clk;          // 100 MHz 系統

    reg rst = 1, rst_pix = 1;

    // ---- 假的畫面緩衝: 像素 (x, y) = {x[4:0], y[5:0], 5'b0} 之類的圖樣，延遲 2 時脈
    wire [16:0] fb_addr;
    reg  [16:0] a1, a2;
    always @(posedge clk_pix) begin a1 <= fb_addr; a2 <= a1; end
    wire [8:0]  fx = a2 % 320;
    wire [7:0]  fy = a2 / 320;
    wire [15:0] fb_data = {fx[4:0], fy[5:0], 5'b10101};

    // ---- 疊圖: 只有紅色物體，外框 (100,120)-(259,279)，距離 346 mm，形狀 S
    localparam integer OVW = 171;
    localparam integer NO = 12;
    reg  [NO-1:0]    valid = 12'b1;
    reg  [NO*11-1:0] xmin = {121'd0, 11'd100}, xmax = {121'd0, 11'd259};
    reg  [NO*11-1:0] ymin = {121'd0, 11'd120}, ymax = {121'd0, 11'd279};
    reg  [NO*8-1:0]  shape = {{11{"-"}}, "S"};
    reg  [NO*20-1:0] dist  = {220'd0, 20'd346};
    reg  [NO-1:0]    dvalid = 12'b1;
    wire [NO*OVW-1:0] ov;
    wire ov_tgl, ov_ack;
    ovl_prep #(.OVW(OVW)) u_prep (.clk(clk), .rst(rst), .valid(valid), .xmin(xmin), .xmax(xmax),
        .ymin(ymin), .ymax(ymax), .shape(shape), .dist_mm(dist), .dist_valid(dvalid),
        .ov(ov), .ov_tgl(ov_tgl), .ack_tgl(ov_ack));

    wire [7:0] jb;
    reg swap = 0;
    hdmi_out #(.OVW(OVW)) dut (.clk_pix(clk_pix), .clk_ser(clk_ser), .rst_pix(rst_pix),
        .fb_addr(fb_addr), .fb_data(fb_data), .ov_in(ov), .ov_tgl(ov_tgl), .ov_ack(ov_ack),
        .swap(swap), .jb(jb));

    // ---- 收序列資料 (P 端: D0=jb[6], D1=jb[5], D2=jb[4], CLK=jb[7])
    reg [9:0] w0, w1, w2, wc;
    integer nbit = 0;
    task shift_in;
        begin
            w0 = {jb[6], w0[9:1]}; w1 = {jb[5], w1[9:1]}; w2 = {jb[4], w2[9:1]}; wc = {jb[7], wc[9:1]};
            nbit = nbit + 1;
        end
    endtask
    integer comp_err = 0;
    always @(posedge clk_ser) begin #2; shift_in; if (jb[7:4] !== ~jb[3:0]) comp_err = comp_err + 1; end
    always @(negedge clk_ser) begin #2; shift_in; end

    // ---- TMDS 解碼
    function [9:0] dec(input [9:0] s);      // {is_ctrl, c[1:0]? , data[7:0]} -> 回傳 {ctrl, 1'b?, data}
        reg [7:0] d; integer k;
        begin
            case (s)
                10'b1101010100: dec = {2'b10, 8'd0};
                10'b0010101011: dec = {2'b10, 8'd1};
                10'b0101010100: dec = {2'b10, 8'd2};
                10'b1010101011: dec = {2'b10, 8'd3};
                default: begin
                    d = s[9] ? ~s[7:0] : s[7:0];
                    dec[0] = d[0];
                    for (k = 1; k < 8; k = k + 1)
                        dec[k] = s[8] ? (d[k] ^ d[k-1]) : ~(d[k] ^ d[k-1]);
                    dec[9:8] = 2'b00;
                end
            endcase
        end
    endfunction

    // ---- 以時脈通道對齊，重建畫面
    reg [23:0] img [0:639][0:479];
    integer x = 0, y = -1, prev_de = 0, line_px = 0, bad_line = 0, lines = 0;
    integer hs_len = 0, hs_max = 0, cap = 0, frame_done = 0;
    reg aligned = 0;
    reg [9:0] r0, r1, r2;
    always @(posedge clk_ser or negedge clk_ser) begin
        #3;
        if (!aligned) begin
            if (wc == 10'b0000011111 && nbit >= 10) begin aligned = 1; nbit = 0; end
        end else if (nbit == 10) begin
            nbit = 0;
            if (wc !== 10'b0000011111) begin $display("FAIL lost alignment at %0t", $time); comp_err = comp_err + 1; end
            r0 = dec(w0); r1 = dec(w1); r2 = dec(w2);
            if (r0[9]) begin                                 // 控制期間
                if (prev_de) begin
                    if (cap && line_px != 640) bad_line = bad_line + 1;
                    lines = lines + 1;
                end
                prev_de = 0;
                if (!r0[1]) begin
                    if (cap && frame_done == 0 && lines >= 480) frame_done = 1;
                    if (!cap && $time > 34_000_000) cap = 1;
                    lines = 0; y = -1;
                end
                if (!r0[0]) hs_len = hs_len + 1; else begin if (hs_len > hs_max) hs_max = hs_len; hs_len = 0; end
            end else begin
                if (!prev_de) begin line_px = 0; y = y + 1; end
                if (cap && y >= 0 && y < 480 && line_px < 640 && frame_done == 0)
                    img[line_px][y] = {r2[7:0], r1[7:0], r0[7:0]};
                line_px = line_px + 1;
                prev_de = 1;
            end
        end
    end

    integer errors = 0;
    task chk(input [255:0] name, input integer got, input integer exp);
        begin
            if (got !== exp) begin $display("FAIL %0s: got %0d (0x%0h), expected %0d (0x%0h)", name, got, got, exp, exp); errors = errors + 1; end
            else $display("ok   %0s = %0d (0x%0h)", name, got, got);
        end
    endtask

    // 期望的影像像素 (fb 放大 2 倍 + RGB565 展開)
    function [23:0] vid(input integer px, input integer py);
        reg [15:0] p; reg [8:0] fx_; reg [7:0] fy_;
        begin
            fx_ = px / 2; fy_ = py / 2;
            p = {fx_[4:0], fy_[5:0], 5'b10101};
            vid = {p[15:11], p[15:13], p[10:5], p[10:9], p[4:0], p[4:2]};
        end
    endfunction

    function exp_cjk(input integer idx, input integer r, input integer c);
        reg [15:0] row;
        begin
            row = dut.cjk_row(idx[3:0], r[3:0]);
            exp_cjk = row[15 - c];
        end
    endfunction

    integer i, j, tpx;
    initial begin
        #100 rst = 0;
        #200 rst_pix = 0;
        // 等 3 張畫面 (疊圖在第 1 次垂直遮沒載入，第 2 張開始完整收)
        wait (frame_done == 1);
        $display("---- link ----");
        chk("serial/complement errors", comp_err, 0);
        chk("lines with != 640 px", bad_line, 0);
        chk("hsync width (pixels)", hs_max, 96);
        $display("---- video ----");
        chk("pixel (10,10)",  img[10][10],  vid(10, 10));
        chk("pixel (11,11)",  img[11][11],  vid(11, 11));
        chk("pixel (639,479)", img[639][479], vid(639, 479));
        chk("pixel (400,300)", img[400][300], vid(400, 300));
        $display("---- red box ----");
        chk("box top-left (100,120)",   img[100][120], 24'hFF2020);
        chk("box top (180,121)",        img[180][121], 24'hFF2020);
        chk("box right (259,200)",      img[259][200], 24'hFF2020);
        chk("box bottom (150,279)",     img[150][279], 24'hFF2020);
        chk("inside box (180,200)",     img[180][200], vid(180, 200));
        $display("---- label (above box at y=102..117, x=100..307) ----");
        // 標籤背景是黑色，文字是紅色；統計標籤區內紅色像素
        tpx = 0;
        for (i = 100; i < 292; i = i + 1)
            for (j = 102; j < 118; j = j + 1)
                if (img[i][j] == 24'hFF2020) tpx = tpx + 1;
                else if (img[i][j] != 24'h000000) begin
                    if (errors < 20) $display("FAIL label px (%0d,%0d) = %h", i, j, img[i][j]);
                    errors = errors + 1;
                end
        $display("     label red pixels = %0d", tpx);
        // 「紅正方形 _ __34.6cm」: 格 0..3 中文，格 4..6 空白，格 7 = '3'
        // 中文格 n 第 r 列 = cjk_row；逐點比對 4 個中文字
        for (i = 0; i < 4; i = i + 1)
            for (j = 0; j < 16; j = j + 1)
                for (tpx = 0; tpx < 16; tpx = tpx + 1)
                    if ((img[100 + i*16 + tpx][102 + j] == 24'hFF2020) !==
                        exp_cjk(i == 0 ? 0 : 3 + i, j, tpx)) begin
                        if (errors < 20) $display("FAIL cjk cell %0d (%0d,%0d)", i, tpx, j);
                        errors = errors + 1;
                    end
        tpx = 0;
        // 「紅正方形距離34.6cm」: 格 4、5 = 距離 (中文字 13、14)，格 6 = '3'，格 8 = '.'，格 10、11 = cm，格 12 空白
        for (i = 4; i < 6; i = i + 1)
            for (j = 0; j < 16; j = j + 1)
                for (tpx = 0; tpx < 16; tpx = tpx + 1)
                    if ((img[100 + i*16 + tpx][102 + j] == 24'hFF2020) !== exp_cjk(i + 9, j, tpx)) begin
                        if (errors < 20) $display("FAIL cjk cell %0d (%0d,%0d)", i, tpx, j);
                        errors = errors + 1;
                    end
        tpx = 0;
        chk("'3' row0 x+3", img[100 + 6*16 + 3][102], 24'h000000);
        chk("'3' row0 x+4", img[100 + 6*16 + 4][102], 24'hFF2020);
        chk("'3' row0 x+11", img[100 + 6*16 + 11][103], 24'hFF2020);
        chk("'.' cell 8 row5 x+6", img[100 + 8*16 + 6][102 + 10], 24'hFF2020);
        chk("'c' row2 x+4", img[100 + 10*16 + 4][102 + 4], 24'hFF2020);
        chk("'m' row2 x+2", img[100 + 11*16 + 2][102 + 4], 24'hFF2020);
        chk("cell 12 transparent", img[100 + 12*16 + 6][110], vid(100 + 12*16 + 6, 110));
        // ASCII 畫出整個標籤，方便目視
        for (j = 102; j < 118; j = j + 1) begin
            $write("     ");
            for (i = 100; i < 308; i = i + 1) $write("%s", img[i][j] == 24'hFF2020 ? "#" : ".");
            $write("\n");
        end
        if (errors == 0) $display("PASS");
        else             $display("FAILED with %0d errors", errors);
        $finish;
    end

    initial begin #80_000_000; $display("TIMEOUT"); $finish; end
endmodule
