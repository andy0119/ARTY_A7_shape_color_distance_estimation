`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// tb_pipeline : 模擬 OV5640 DVP 輸出 (640x480 RGB565)，畫面中同時有
//     紅色正方形  x 200..279, y 100..179           (80x80)   -> 紅色第 1 個物體
//     紅色長方形  x 500..579, y 300..339           (80x40)   -> 紅色第 2 個物體 (同色分開)
//     綠色圓形    圓心 (450,140), 半徑 40            (外框 79x79)
//     藍色三角形  頂點 (320,300), 底 y=379, 寬=高    (外框 79x76，最上 4 列寬度 < 4 被雜點濾波去掉)
//     暗藍正方形  x 50..109,  y 380..439  (RGB 0,0,99，內部有反光破洞) -> 藍色第 2 個，判成 S
//     暗綠圓角方  x 150..209, y 380..439  (RGB 0,56,0，圓角半徑 10) -> 綠色第 2 個，判成 S
//     黃色正方形  中心 (570,90)，邊長 56，轉 20 度   -> 斜放仍判成 S，邊長約 56
//     加幾個紅色雜點
//   驗證: 同色多物體分離、外框、形狀判斷 (S/R/C/T/-)、距離與校正
//   物體編號 o = 顏色*3 + 第幾個: 紅 0..2  綠 3..5  藍 6..8  黃 9..11
//   預設 K = 50*554 = 27700:  w=80 -> 346 mm,  w=79 -> 350 mm
// ---------------------------------------------------------------------------
module tb_pipeline;
    reg pclk = 0;
    always #20 pclk = ~pclk;           // 25 MHz
    reg clk = 0;
    always #5 clk = ~clk;              // 100 MHz

    reg rst = 1;
    reg vsync = 0, href = 0;
    reg [7:0] d = 0;

    // ---- DUT ----
    wire        pv, fsync;
    wire [15:0] pd;
    wire [10:0] px, py, fw, fh;
    cam_capture u_cap (.pclk(pclk), .rst(rst), .vsync_in(vsync), .href_in(href), .d_in(d),
        .pix_valid(pv), .pix_data(pd), .x(px), .y(py), .frame_sync(fsync), .frame_w(fw), .frame_h(fh));

    wire s1_v; wire [3:0] s1_m; wire [15:0] s1_p; wire [10:0] s1_x, s1_y;
    localparam integer NO = 12;
    wire [NO-1:0] r_valid; wire r_tgl;
    wire [NO*11-1:0] xmin, xmax, ymin, ymax; wire [NO*20-1:0] cnt; wire [NO*13-1:0] diag; wire [NO*20-1:0] hull, oct; wire [NO*12-1:0] asym;
    color_detect #(.NS(3), .MIN_RUN(4), .MIN_PIX(150)) u_det (
        .clk(pclk), .rst(rst), .pix_valid(pv), .pix(pd), .x(px), .y(py), .frame_sync(fsync),
        .th(8'd96), .margin(8'd32),
        .s1_valid(s1_v), .s1_pix(s1_p), .s1_x(s1_x), .s1_y(s1_y), .s1_match(s1_m),
        .res_valid(r_valid), .res_xmin(xmin), .res_xmax(xmax), .res_ymin(ymin), .res_ymax(ymax),
        .res_cnt(cnt), .res_diag(diag), .res_hull(hull), .res_oct(oct), .res_asym(asym), .res_tgl(r_tgl));

    // 形狀
    wire [10:0] w [0:NO-1];
    wire [10:0] h [0:NO-1];
    wire [7:0]  shape [0:NO-1];
    wire [14:0] size_fx [0:NO-1];          // 像素 * 16
    wire [10:0] size  [0:NO-1];
    genvar c;
    generate
        for (c = 0; c < NO; c = c + 1) begin : g
            assign w[c] = r_valid[c] ? xmax[c*11 +: 11] - xmin[c*11 +: 11] + 11'd1 : 11'd0;
            assign h[c] = r_valid[c] ? ymax[c*11 +: 11] - ymin[c*11 +: 11] + 11'd1 : 11'd0;
            shape_classify u_s (.clk(clk), .valid(r_valid[c]), .w(w[c]), .h(h[c]), .cnt(hull[c*20 +: 20]), .diag(diag[c*13 +: 13]),
                                .oct(oct[c*20 +: 20]), .asym(asym[c*12 +: 12]),
                                .cx(11'd320), .cy(11'd240), .comp(1'b0), .shape(shape[c]), .size(size_fx[c]));
            assign size[c] = (size_fx[c] + 15'd8) >> 4;
        end
    endgenerate

    // 立體側面補償: 用實際外框中心，comp = 1 (紅方 o=0、紅長方 o=1)
    wire [7:0]  shp_c0, shp_c1;
    wire [14:0] szf_c0, szf_c1;
    wire [10:0] sz_c0 = (szf_c0 + 15'd8) >> 4, sz_c1 = (szf_c1 + 15'd8) >> 4;
    shape_classify u_c0 (.clk(clk), .valid(r_valid[0]), .w(w[0]), .h(h[0]), .cnt(hull[0*20 +: 20]),
        .diag(diag[0*13 +: 13]), .oct(oct[0*20 +: 20]), .asym(asym[0*12 +: 12]),
        .cx((xmin[0*11 +: 11] + xmax[0*11 +: 11]) >> 1), .cy((ymin[0*11 +: 11] + ymax[0*11 +: 11]) >> 1),
        .comp(1'b1), .shape(shp_c0), .size(szf_c0));
    shape_classify u_c1 (.clk(clk), .valid(r_valid[1]), .w(w[1]), .h(h[1]), .cnt(hull[1*20 +: 20]),
        .diag(diag[1*13 +: 13]), .oct(oct[1*20 +: 20]), .asym(asym[1*12 +: 12]),
        .cx((xmin[1*11 +: 11] + xmax[1*11 +: 11]) >> 1), .cy((ymin[1*11 +: 11] + ymax[1*11 +: 11]) >> 1),
        .comp(1'b1), .shape(shp_c1), .size(szf_c1));

    // 測距
    reg        new_res = 0, cal = 0;
    reg [NO*15-1:0] meas = 0;
    wire [NO*20-1:0] dist; wire [NO-1:0] dvalid; wire upd; wire [31:0] kfx;
    distance_multi #(.N(NO), .CAL_DIST_MM(300), .OBJ_WIDTH_MM(50), .FOCAL_PX(554)) u_dist (
        .clk(clk), .rst(rst), .new_res(new_res), .valid(r_valid), .meas_px(meas), .calibrate(cal), .calibrate2(1'b0),
        .dist_mm(dist), .dist_valid(dvalid), .k_fx(kfx), .ofs(), .upd(upd));

    // ---- 影像產生 ----
    function [15:0] pixel(input integer x, input integer y);
        integer dx, dy, cx, cy, ru, rv;
        begin
            dx = x - 450; dy = y - 140;
            ru = (x - 570) * 940 + (y - 90) * 342;      // 轉 20 度 (cos=0.940, sin=0.342)
            rv = (y - 90) * 940 - (x - 570) * 342;
            // 圓角方塊: 角落到圓角圓心的距離
            cx = (x < 160) ? 160 - x : (x > 199) ? x - 199 : 0;
            cy = (y < 390) ? 390 - y : (y > 429) ? y - 429 : 0;
            if (x >= 200 && x < 280 && y >= 100 && y < 180)            pixel = 16'hF800;  // 紅 方
            else if (x >= 500 && x < 580 && y >= 300 && y < 340)       pixel = 16'hF800;  // 紅 長方
            else if (dx*dx + dy*dy < 1600)                              pixel = 16'h07E0;  // 綠 圓
            else if (x >= 50 && x < 110 && y >= 380 && y < 440 &&
                     !(x > 55 && x < 104 && y > 385 && y < 434 && (x - 50) % 15 < 8 && (y - 380) % 15 < 8))
                                                                        pixel = 16'h000C;  // 暗藍 方 (內部有破洞)
            else if (x >= 150 && x < 210 && y >= 380 && y < 440 && cx*cx + cy*cy <= 100)
                                                                        pixel = 16'h01C0;  // 暗綠 圓角方
            else if (y >= 300 && y < 380 &&
                     2*((x > 320) ? x - 320 : 320 - x) <= y - 300)      pixel = 16'h001F;  // 藍 三角
            else if (ru >= -28000 && ru < 28000 && rv >= -28000 && rv < 28000) pixel = 16'hFFE0;  // 黃 斜方
            else if ((x == 50 && y == 50) || (x == 600 && y == 400) || (x == 601 && y == 400))
                                                                        pixel = 16'hF800;  // 雜點
            else                                                        pixel = 16'h8410;  // 灰
        end
    endfunction

    task send_frame;
        integer x, y;
        reg [15:0] p;
        begin
            @(negedge pclk) vsync = 1;
            repeat (3000) @(negedge pclk);
            vsync = 0;
            repeat (2000) @(negedge pclk);
            for (y = 0; y < 480; y = y + 1) begin
                for (x = 0; x < 640; x = x + 1) begin
                    p = pixel(x, y);
                    @(negedge pclk) begin href = 1; d = p[15:8]; end
                    @(negedge pclk) begin d = p[7:0]; end
                end
                @(negedge pclk) href = 0;
                repeat (200) @(negedge pclk);
            end
            repeat (1000) @(negedge pclk);
        end
    endtask

    integer errors = 0, i;
    task check(input [255:0] name, input integer got, input integer exp);
        begin
            if (got !== exp) begin
                $display("FAIL %0s: got %0d, expected %0d", name, got, exp);
                errors = errors + 1;
            end else $display("ok   %0s = %0d", name, got);
        end
    endtask
    task check_c(input [255:0] name, input [7:0] got, input [7:0] exp);
        begin
            if (got !== exp) begin
                $display("FAIL %0s: got '%c', expected '%c'", name, got, exp);
                errors = errors + 1;
            end else $display("ok   %0s = '%c'", name, got);
        end
    endtask

    task check_range(input [255:0] name, input integer got, input integer lo, input integer hi);
        begin
            if (got < lo || got > hi) begin
                $display("FAIL %0s: got %0d, expected %0d..%0d", name, got, lo, hi);
                errors = errors + 1;
            end else $display("ok   %0s = %0d", name, got);
        end
    endtask

    task run_dist;
        begin
            @(posedge clk) new_res = 1;
            @(posedge clk) new_res = 0;
            wait (upd); @(posedge clk);
        end
    endtask

    initial begin
        repeat (10) @(posedge pclk);
        rst = 0;
        send_frame;                          // 第 1 影格
        send_frame;                          // 第 2 影格
        @(negedge pclk) vsync = 1;           // 第 3 個 frame_sync -> 鎖存第 2 影格
        repeat (20) @(negedge pclk);
        repeat (150) @(posedge clk);         // 形狀判斷 / 邊長 (循序計算，64 時脈一輪) 延遲

        $display("---- frame ----");
        check("frame_w", fw, 640);
        check("frame_h", fh, 480);

        $display("---- red square ----");
        check("R valid", r_valid[0], 1);
        check("R xmin", xmin[0*11 +: 11], 200);  check("R xmax", xmax[0*11 +: 11], 279);
        check("R ymin", ymin[0*11 +: 11], 100);  check("R ymax", ymax[0*11 +: 11], 179);
        check("R count", cnt[0*20 +: 20], 6400);
        check_c("R shape", shape[0], "S");

        $display("---- red rectangle (2nd red object) ----");
        check("R2 valid", r_valid[1], 1);
        check("R2 xmin", xmin[1*11 +: 11], 500);  check("R2 xmax", xmax[1*11 +: 11], 579);
        check("R2 ymin", ymin[1*11 +: 11], 300);  check("R2 ymax", ymax[1*11 +: 11], 339);
        check("R2 count", cnt[1*20 +: 20], 3200);
        check_c("R2 shape", shape[1], "R");
        check("R3 valid", r_valid[2], 0);

        $display("---- green circle ----");
        check("G valid", r_valid[3], 1);
        check("G xmin", xmin[3*11 +: 11], 411);  check("G xmax", xmax[3*11 +: 11], 489);
        check("G ymin", ymin[3*11 +: 11], 101);  check("G ymax", ymax[3*11 +: 11], 179);
        $display("     G count = %0d (fill %0d%%)", cnt[3*20 +: 20], cnt[3*20 +: 20]*100/(w[3]*h[3]));
        check_c("G shape", shape[3], "C");

        $display("---- blue triangle ----");
        check("B valid", r_valid[6], 1);
        check("B xmin", xmin[6*11 +: 11], 281);  check("B xmax", xmax[6*11 +: 11], 359);
        check("B ymin", ymin[6*11 +: 11], 304);  check("B ymax", ymax[6*11 +: 11], 379);
        $display("     B count = %0d (fill %0d%%)", cnt[6*20 +: 20], cnt[6*20 +: 20]*100/(w[6]*h[6]));
        $display("     B asym = %0d vs W+H = %0d", asym[6*12 +: 12], w[6] + h[6]);
        check_c("B shape", shape[6], "T");

        $display("---- dark blue square / dark green rounded square ----");
        check("B2 valid", r_valid[7], 1);
        check("B2 xmin", xmin[7*11 +: 11], 50);   check("B2 ymax", ymax[7*11 +: 11], 439);
        $display("     B2 count = %0d (fill %0d%%), hull = %0d (%0d%%)", cnt[7*20 +: 20],
                 cnt[7*20 +: 20]*100/(w[7]*h[7]), hull[7*20 +: 20], hull[7*20 +: 20]*100/(w[7]*h[7]));
        check_c("B2 shape", shape[7], "S");
        check("G2 valid", r_valid[4], 1);
        check("G2 xmin", xmin[4*11 +: 11], 150);  check("G2 xmax", xmax[4*11 +: 11], 209);
        $display("     G2 count = %0d (fill %0d%%), diag = %0d vs 2(W+H) = %0d",
                 cnt[4*20 +: 20], cnt[4*20 +: 20]*100/(w[4]*h[4]), diag[4*13 +: 13], 2*(w[4]+h[4]));
        check_c("G2 shape", shape[4], "S");
        $display("     G1 circle diag = %0d vs 2(W+H) = %0d", diag[3*13 +: 13], 2*(w[3]+h[3]));
        $display("     B1 triangle diag = %0d vs 2(W+H) = %0d", diag[6*13 +: 13], 2*(w[6]+h[6]));

        $display("---- yellow square rotated 20 deg ----");
        check("Y valid", r_valid[9], 1);
        $display("     Y box %0dx%0d hull = %0d oct = %0d diag = %0d", w[9], h[9], hull[9*20 +: 20], oct[9*20 +: 20], diag[9*13 +: 13]);
        check_c("Y shape", shape[9], "S");
        check("Y2 valid", r_valid[10], 0);
        check_c("Y2 shape", shape[10], "-");

        $display("---- size (side length, px) ----");
        check_range("R size (80x80)", size[0], 79, 81);
        check_range("R2 size (80x40 rect)", size[1], 40, 40);
        check_range("G size (circle d=79)", size[3], 77, 81);
        check_range("B size (triangle, 等面積正三角形邊長 ~86)", size[6], 82, 89);
        check_range("Y size (rotated 56)", size[9], 54, 58);
        check_range("B2 size (60)", size[7], 59, 61);
        check_range("G2 size (60 rounded)", size[4], 57, 61);

        $display("---- cube side-face compensation (f = 690) ----");
        // 紅方 中心 (239,139): |dx|+|dy| = 81+101 -> sqrt(6400*690/872) = 71.1
        check_range("R size comp", sz_c0, 70, 72);
        check_c("R shape comp", shp_c0, "S");
        // 紅長方 中心 (539,319): 短邊 h=40, |dy| = 79 -> 40*690/769 = 35.9
        check_range("R2 size comp", sz_c1, 35, 36);
        check_c("R2 shape comp", shp_c1, "R");

        $display("---- distance (default K) ----");
        for (i = 0; i < NO; i = i + 1) meas[i*15 +: 15] = {w[i], 4'd0};
        run_dist;
        check("R dist", dist[0*20 +: 20], 346);
        check("R2 dist", dist[1*20 +: 20], 346);
        check("G dist", dist[3*20 +: 20], 350);
        check("B dist", dist[6*20 +: 20], 350);
        check("Y2 dist valid", dvalid[10], 0);

        // 校正: 畫面中最大的是紅色 (w=80) -> K = 300*80；之後紅色 w=40 應得 600 mm
        $display("---- calibrate on largest (red w=80 @ 300 mm), then red w=40 ----");
        @(posedge clk) cal = 1;
        @(posedge clk) cal = 0;
        meas[0 +: 15] = {11'd40, 4'd0};
        repeat (40) run_dist;
        check("R dist after cal", dist[0*20 +: 20], 600);
        check("G dist after cal", dist[3*20 +: 20], 303);   // 384000 / (79*16) = 303.8

        if (errors == 0) $display("PASS");
        else             $display("FAILED with %0d errors", errors);
        $finish;
    end
endmodule
