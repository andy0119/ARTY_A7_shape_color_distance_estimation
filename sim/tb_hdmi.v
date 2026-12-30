`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// tb_hdmi : 驗證 HDMI 輸出
//   - 從 jb 腳位 (P 端) 收回 DDR 序列資料，以時脈通道對齊 10 bit 字
//   - TMDS 解碼，重建一整張 640x480 畫面
//   - 檢查: 時序 (每列 640 個有效像素、480 列、hsync/vsync 寬度)、
//           畫面緩衝 (真正的 hdmi_fb，整張 640x480 逐點比對)、標籤文字、正負端互補、
//           紅色圓形的輪廓線是一整圈圓、SW3 (rect) = 1 時改回長方形外框
// ---------------------------------------------------------------------------
module tb_hdmi;
    reg clk_pix = 0, clk_ser = 0, clk = 0;
    always #20 clk_pix = ~clk_pix;      // 25 MHz
    always #4  clk_ser = ~clk_ser;      // 125 MHz (相位與 clk_pix 對齊)
    always #5  clk     = ~clk;          // 100 MHz 系統

    reg rst = 1, rst_pix = 1;

    // ---- 畫面緩衝: 開始時寫入一整張圖樣 (8x8 交錯: 每點獨立的黑白 / 每 2x2 一種顏色)
    wire [9:0]  fb_x, fb_y;
    wire [23:0] fb_rgb;
    reg         wv = 0;
    reg  [15:0] wp = 0;
    reg  [10:0] wx = 0, wy = 0;
    reg  [3:0]  wm = 0;
    wire        fb_line;
    wire [1:0]  fb_lcol;
    reg         pck = 0, prun = 1;      // 寫完就停，模擬比較快
    always #5 if (prun) pck = ~pck;
    hdmi_fb u_fb (.pclk(pck), .s1_valid(wv), .s1_pix(wp), .s1_x(wx), .s1_y(wy), .s1_match(wm), .overlay(1'b0),
        .clk_pix(clk_pix), .rd_x(fb_x), .rd_y(fb_y), .rd_rgb(fb_rgb), .rd_line(fb_line), .rd_lcol(fb_lcol));
    // 被認出來的點: 紅色圓 (半徑 80)、藍色圓 (半徑 40)、一塊沒有對應物體的綠色 (不該畫線)
    function [3:0] mat(input integer px, input integer py);
        mat = {1'b0, (2*px - 879) * (2*px - 879) + (2*py - 799) * (2*py - 799) < 6400,
               px >= 500 && px < 530 && py >= 100 && py < 130,
               (2*px - 359) * (2*px - 359) + (2*py - 399) * (2*py - 399) < 25600};
    endfunction
    function [15:0] pat(input integer px, input integer py);
        reg [31:0] h; reg bw;
        begin
            bw = px[3] ^ py[3];
            h = (bw ? px : px / 2 + 5000) * 32'd73856093 ^ (bw ? py : py / 2) * 32'd19349663;
            h = (h ^ (h >> 13)) * 32'd1274126177;
            pat = bw ? {16{h[20]}} : h[31:16];
        end
    endfunction
    integer wi, wj;
    initial begin
        #100;
        for (wj = 0; wj < 480; wj = wj + 1) for (wi = 0; wi < 640; wi = wi + 1)
            @(negedge pck) begin wv = 1; wx = wi; wy = wj; wp = pat(wi, wj); wm = mat(wi, wj); end
        @(negedge pck) wv = 0;
        repeat (10) @(negedge pck); prun = 0;
    end

    // ---- 疊圖: 紅色物體，外框 (100,120)-(259,279)，距離 346 mm，形狀 S
    //            藍色物體，外框 (400,360)-(479,439) (掃到這裡時 rect = 1)
    reg         s_start = 0, s_v = 0; reg [5:0] s_p = 0;
    wire        second = (s_p == 6'd1);                     // 第 0 個紅色、第 1 個藍色
    wire        ov_we, ov_tgl, ov_ack; wire [6:0] ov_a, ov_n; wire [45:0] ov_box; wire [54:0] ov_lab; wire [1:0] ov_lv;
    ovl_prep u_prep (.clk(clk), .rst(rst), .hold(1'b0), .s_start(s_start), .s_v(s_v), .s_c(second ? 2'd2 : 2'd0), .s_p(s_p), .s_same(1'b0),
        .s_x0(second ? 11'd400 : 11'd100), .s_x1(second ? 11'd479 : 11'd259), .s_y0(second ? 11'd360 : 11'd120), .s_y1(second ? 11'd439 : 11'd279),
        .s_shape(second ? "-" : "S"), .s_dist(second ? 20'd0 : 20'd346), .s_dv(!second),
        .ov_we(ov_we), .ov_a(ov_a), .ov_box(ov_box), .ov_lab(ov_lab), .ov_n(ov_n), .ov_lv(ov_lv), .ov_tgl(ov_tgl), .ack_tgl(ov_ack));
    initial begin
        wait (!rst); repeat (4) @(negedge clk);
        s_start = 1; @(negedge clk) s_start = 0;
        s_v = 1; @(negedge clk) s_v = 0; s_p = 1; @(negedge clk) s_v = 1; @(negedge clk) s_v = 0;
    end

    wire [7:0] jb;
    reg swap = 0;
    reg rect = 0;                       // 掃到第 330 列以後改成長方形外框
    hdmi_out dut (.clk_pix(clk_pix), .clk_ser(clk_ser), .rst_pix(rst_pix),
        .fb_x(fb_x), .fb_y(fb_y), .fb_rgb(fb_rgb), .fb_line(fb_line), .fb_lcol(fb_lcol),
        .rect(rect), .clk_sys(clk), .ov_we(ov_we), .ov_a(ov_a), .ov_box(ov_box), .ov_lab(ov_lab), .ov_n(ov_n), .ov_lv(ov_lv), .ov_tgl(ov_tgl), .ov_ack(ov_ack),
        .swap(swap), .no_sig(1'b0), .jb(jb));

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
    always @(y) rect = cap && (y >= 330);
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
                    if (!cap && $time > 15_500_000) cap = 1;     // 第 1 次垂直遮沒 (15.7 ms)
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

    // 期望的影像像素 (RGB565 展開)
    function [23:0] vid(input integer px, input integer py);
        reg [15:0] p;
        begin
            p = pat(px, py);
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

    integer i, j, tpx, nline;
    reg [180:0] ang;
    real rr;
    initial begin
        #100 rst = 0;
        #200 rst_pix = 0;
        // 疊圖在第 1 次垂直遮沒載入，完整收第 2 張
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
        tpx = 0;                                             // 兩個物體與標籤附近以外的全部像素
        for (j = 0; j < 480; j = j + 1) for (i = 0; i < 640; i = i + 1)
            if (!(i >= 96 && i < 356 && j >= 100 && j < 284) && !(i >= 384 && i < 640 && j >= 340 && j < 440) &&
                img[i][j] !== vid(i, j)) tpx = tpx + 1;
        chk("whole 640x480 picture: wrong pixels", tpx, 0);
        $display("---- outline (red circle, radius 80) ----");
        // 每一點: 線上的點離圓心 80.5 ~ 82.9 (另外用 Python 算過)；圓內與圓外都是影像。每個角度都要有線 (一整圈不能斷)
        tpx = 0; nline = 0; ang = 0;
        for (j = 116; j < 284; j = j + 1) for (i = 96; i < 264; i = i + 1) begin
            rr = $sqrt((i - 179.5) * (i - 179.5) + (j - 199.5) * (j - 199.5));
            if (rr > 80.4 && rr < 83.0) begin
                if (img[i][j] === 24'hFF2020) begin nline = nline + 1; ang[$rtoi(($atan2(j - 199.5, i - 179.5) + 3.1415926) * 28.64)] = 1'b1; end
            end else if (img[i][j] !== vid(i, j)) tpx = tpx + 1;
        end
        chk("wrong pixels inside / outside ring", tpx, 0);
        chk("ring closed (180 directions)", &ang[179:0], 1);
        chk("ring about 2 px wide", nline > 850 && nline < 1250, 1);
        chk("no rectangle corner (100,120)", img[100][120], vid(100, 120));
        $display("---- rectangle when SW3 is up (blue) ----");
        chk("box top-left (400,360)",   img[400][360], 24'h2080FF);
        chk("box top (440,361)",        img[440][361], 24'h2080FF);
        chk("box right (479,400)",      img[479][400], 24'h2080FF);
        chk("box bottom (440,439)",     img[440][439], 24'h2080FF);
        chk("no outline (398,400)",     img[398][400], vid(398, 400));
        chk("inside box (440,400)",     img[440][400], vid(440, 400));
        $display("---- label (above object at y=100..115, x=100..355) ----");
        // 「紅_正方形_距離34.6cm」: 格 0 紅, 1 _, 2..4 正方形, 5 _, 6..7 距離, 8..13 "34.6cm", 14..15 空
        // 有字的格: 背景黑、文字紅
        tpx = 0;
        for (i = 100; i < 356; i = i + 1)
            if ((i - 100) / 16 < 14)
                for (j = 100; j < 116; j = j + 1)
                    if (img[i][j] == 24'hFF2020) tpx = tpx + 1;
                    else if (img[i][j] != 24'h000000) begin
                        if (errors < 20) $display("FAIL label px (%0d,%0d) = %h", i, j, img[i][j]);
                        errors = errors + 1;
                    end
        $display("     label red pixels = %0d", tpx);
        // 中文格逐點比對: 格 -> 字索引
        for (i = 0; i < 8; i = i + 1)
            if (i != 1 && i != 5)
                for (j = 0; j < 16; j = j + 1)
                    for (tpx = 0; tpx < 16; tpx = tpx + 1)
                        if ((img[100 + i*16 + tpx][100 + j] == 24'hFF2020) !==
                            exp_cjk(i == 0 ? 0 : i <= 4 ? i + 2 : i + 7, j, tpx)) begin
                            if (errors < 20) $display("FAIL cjk cell %0d (%0d,%0d)", i, tpx, j);
                            errors = errors + 1;
                        end
        tpx = 0;
        chk("'_' cell 1 row7", img[100 + 1*16 + 6][100 + 15], 24'hFF2020);
        chk("'_' cell 1 row0", img[100 + 1*16 + 6][100], 24'h000000);
        chk("'_' cell 5 row7", img[100 + 5*16 + 6][100 + 14], 24'hFF2020);
        chk("cell 14 transparent", img[100 + 14*16 + 6][108], vid(100 + 14*16 + 6, 108));
        chk("'3' row0 x+3", img[100 + 8*16 + 3][100], 24'h000000);
        chk("'3' row0 x+4", img[100 + 8*16 + 4][100], 24'hFF2020);
        chk("'3' row0 x+11", img[100 + 8*16 + 11][101], 24'hFF2020);
        chk("'.' cell 10 row5 x+6", img[100 + 10*16 + 6][100 + 10], 24'hFF2020);
        chk("'c' row2 x+4", img[100 + 12*16 + 4][100 + 4], 24'hFF2020);
        chk("'m' row2 x+2", img[100 + 13*16 + 2][100 + 4], 24'hFF2020);
        // ASCII 畫出整個標籤，方便目視
        for (j = 100; j < 116; j = j + 1) begin
            $write("     ");
            for (i = 100; i < 356; i = i + 1) $write("%s", img[i][j] == 24'hFF2020 ? "#" : ".");
            $write("\n");
        end
        if (errors == 0) $display("PASS");
        else             $display("FAILED with %0d errors", errors);
        $finish;
    end

    initial begin #80_000_000; $display("TIMEOUT"); $finish; end
endmodule
