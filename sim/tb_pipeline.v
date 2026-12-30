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
//   測試裡的編號 o = 顏色*3 + 第幾個: 紅 0..2  綠 3..5  藍 6..8  黃 9..11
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

    localparam integer NO = 12;
    wire [6:0] r_n; wire [5:0] r_k; wire [141:0] r_q; wire r_tgl; reg r_ack = 0;
    color_detect #(.MIN_RUN(4), .MIN_PIX(150)) u_det (
        .clk(pclk), .rst(rst), .pix_valid(pv), .pix(pd), .x(px), .y(py), .frame_sync(fsync),
        .th(8'd96), .margin(8'd32),
        .s1_valid(), .s1_pix(), .s1_x(), .s1_y(), .s1_match(), .s1_sync(),
        .res_n(r_n), .res_tgl(r_tgl), .res_ack(r_ack), .rd_i(r_k), .rd_q(r_q));

    // 編號，物體表
    reg         mat_go = 0;
    wire [63:0] o_valid; wire [10:0] o_w, o_h, o_cx, o_cy; wire [95:0] o_pay; wire mat_done;
    wire [5:0]  p0, p1, pd0; wire b0, b1, done0;
    obj_match u_m (.clk(clk), .rst(rst), .start(mat_go), .clear(1'b0), .i_n(r_n), .i_k(r_k), .i_q(r_q),
        .valid(o_valid), .any(), .rd_p(b0 ? p0 : p1), .o_same(), .o_x0(), .o_x1(), .o_y0(), .o_y1(), .o_pay(o_pay),
        .o_w(o_w), .o_h(o_h), .o_cx(o_cx), .o_cy(o_cy), .busy(), .done(mat_done),
        .walk(1'b0), .w_busy(), .w_v(), .w_a(), .w_p(), .w_done());
    // 形狀  u_s0: 平面 (comp = 0)   u_s1: 立體側面補償 (comp = 1)，u_s0 算完才算
    shape_multi u_s0 (.clk(clk), .rst(rst), .start(mat_done), .comp(1'b0), .valid(o_valid), .p(p0), .same(1'b0), .w(o_w), .h(o_h), .cx(o_cx), .cy(o_cy),
        .cnt(o_pay[75:56]), .oct(o_pay[55:36]), .dp(o_pay[35:24]), .dm(o_pay[23:12]), .asym(o_pay[11:0]),
        .rd_p(6'd0), .shape(), .size(), .dbg(), .fresh(), .busy(b0), .done(done0));
    shape_multi u_s1 (.clk(clk), .rst(rst), .start(done0), .comp(1'b1), .valid(o_valid), .p(p1), .same(1'b0), .w(o_w), .h(o_h), .cx(o_cx), .cy(o_cy),
        .cnt(o_pay[75:56]), .oct(o_pay[55:36]), .dp(o_pay[35:24]), .dm(o_pay[23:12]), .asym(o_pay[11:0]),
        .rd_p(6'd0), .shape(), .size(), .dbg(), .fresh(), .busy(b1), .done());

    // 測距，邊長由測試給 (照物體表的位置)
    reg         new_res = 0, cal = 0, first = 1;      // first: 新物體，不和以前的平均
    reg  [14:0] meas [0:63];
    wire        upd; wire [31:0] kfx;
    distance_multi #(.CAL_DIST_MM(300), .OBJ_WIDTH_MM(50), .FOCAL_PX(554)) u_dist (
        .clk(clk), .rst(rst), .new_res(new_res), .valid(o_valid), .p(pd0), .meas_px(meas[pd0]), .fresh(first), .calibrate(cal), .calibrate2(1'b0),
        .rd_p(6'd0), .dist_mm(), .dist_valid(), .k_fx(kfx), .ofs(), .upd(upd), .busy());

    // 從物體表取出來，排成 顏色*3 + 第幾個
    reg  [NO-1:0]    r_valid; reg [NO*11-1:0] xmin, xmax, ymin, ymax; reg [NO*20-1:0] cnt, hull, oct, dist; reg [NO*12-1:0] dp, dm, asym;
    reg  [10:0] w [0:NO-1], h [0:NO-1], size [0:NO-1], size1 [0:NO-1]; reg [7:0] shape [0:NO-1], shape1 [0:NO-1]; reg [5:0] pl [0:NO-1]; reg [NO-1:0] dvalid;
    integer o;
    task collect;
        for (o = 0; o < NO; o = o + 1) begin
            pl[o] = u_m.map[o / 3 * 64 + o % 3]; r_valid[o] = u_m.idv[o / 3][o % 3]; w[o] = 0; h[o] = 0; size[o] = 0; size1[o] = 0; shape[o] = "-"; shape1[o] = "-"; dvalid[o] = 0;
            if (r_valid[o]) begin
                {ymax[o*11 +: 11], ymin[o*11 +: 11], xmax[o*11 +: 11], xmin[o*11 +: 11], cnt[o*20 +: 20], hull[o*20 +: 20], oct[o*20 +: 20], dp[o*12 +: 12], dm[o*12 +: 12], asym[o*12 +: 12]} = u_m.tab[pl[o]][139:0];
                w[o] = xmax[o*11 +: 11] - xmin[o*11 +: 11] + 1; h[o] = ymax[o*11 +: 11] - ymin[o*11 +: 11] + 1;
                shape[o] = u_s0.tab[pl[o]][50:43]; size[o] = (u_s0.tab[pl[o]][42:28] + 8) >> 4; shape1[o] = u_s1.tab[pl[o]][50:43]; size1[o] = (u_s1.tab[pl[o]][42:28] + 8) >> 4;
                {dvalid[o], dist[o*20 +: 20]} = u_dist.res[pl[o]];
            end
        end
    endtask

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
            wait (upd); @(posedge clk); first = 0;
        end
    endtask

    initial begin
        repeat (10) @(posedge pclk);
        rst = 0;
        send_frame; r_ack = r_tgl;           // 第 1 影格 (讀完要回覆，才會收下一張)
        send_frame; r_ack = r_tgl;           // 第 2 影格
        @(negedge pclk) vsync = 1;           // 第 3 個 frame_sync -> 鎖存第 2 影格
        repeat (4300) @(negedge pclk);       // 補 6 列 + 結算
        @(posedge clk) mat_go = 1;
        @(posedge clk) mat_go = 0;
        repeat (2 * 7 * 1700) @(posedge clk);   // 編號、形狀判斷 / 邊長 (7 個物體輪流，算兩次)
        collect; r_ack = r_tgl;

        $display("---- frame ----");
        check("frame_w", fw, 640);
        check("frame_h", fh, 480);
        check("objects", r_n, 7);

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
                 cnt[4*20 +: 20], cnt[4*20 +: 20]*100/(w[4]*h[4]), dp[4*12 +: 12] + dm[4*12 +: 12], 2*(w[4]+h[4]));
        check_c("G2 shape", shape[4], "S");
        $display("     G1 circle diag = %0d vs 2(W+H) = %0d", dp[3*12 +: 12] + dm[3*12 +: 12], 2*(w[3]+h[3]));
        $display("     B1 triangle diag = %0d vs 2(W+H) = %0d", dp[6*12 +: 12] + dm[6*12 +: 12], 2*(w[6]+h[6]));

        $display("---- yellow square rotated 20 deg ----");
        check("Y valid", r_valid[9], 1);
        $display("     Y box %0dx%0d hull = %0d oct = %0d diag = %0d", w[9], h[9], hull[9*20 +: 20], oct[9*20 +: 20], dp[9*12 +: 12] + dm[9*12 +: 12]);
        check_c("Y shape", shape[9], "S");
        check("Y2 valid", r_valid[10], 0);
        check_c("Y2 shape", shape[10], "-");

        $display("---- size (side length, px) ----");
        check_range("R size (80x80)", size[0], 79, 81);
        check_range("R2 size (80x40 rect)", size[1], 40, 40);
        check_range("G size (circle d=79)", size[3], 77, 81);
        check_range("B size (triangle, 面積開根號 x 1.069 ~60)", size[6], 58, 63);
        check_range("Y size (rotated 56)", size[9], 54, 58);
        check_range("B2 size (60)", size[7], 59, 61);
        check_range("G2 size (60 rounded)", size[4], 57, 61);

        $display("---- cube side-face compensation (f = 690) ----");
        // 紅方 中心 (239,139)、80x80: e = (81-40, 101-40) -> 側面 v = (4.75, 7.07)
        //   側面面積 = (7.07-4.75)*75.2 + 4.75*156.7 = 919 -> sqrt(6400-919) = 74.0
        check_range("R size comp", size1[0], 73, 75);
        check_c("R shape comp", shape1[0], "S");
        // 紅長方 中心 (539,319)、80x40: e = (219-40, 79-20) -> v = (10.4, 3.4)
        //   h' = 36.6，頂面面積 / 長邊 = 35.4 (平面圖沒有真的側面，所以會比 40 小)
        check_range("R2 size comp", size1[1], 34, 37);
        check_c("R2 shape comp", shape1[1], "R");

        $display("---- distance (default K) ----");
        for (i = 0; i < NO; i = i + 1) if (r_valid[i]) meas[pl[i]] = {w[i], 4'd0};
        run_dist; collect;
        check("R dist", dist[0*20 +: 20], 346);
        check("R2 dist", dist[1*20 +: 20], 346);
        check("G dist", dist[3*20 +: 20], 350);
        check("B dist", dist[6*20 +: 20], 350);
        check("Y2 dist valid", dvalid[10], 0);

        // 校正: 畫面中最大的是紅色 (w=80) -> K = 300*80；之後紅色 w=40 應得 600 mm
        $display("---- calibrate on largest (red w=80 @ 300 mm), then red w=40 ----");
        @(posedge clk) cal = 1;
        @(posedge clk) cal = 0;
        meas[pl[0]] = {11'd40, 4'd0};
        repeat (40) run_dist; collect;
        check("R dist after cal", dist[0*20 +: 20], 600);
        check("G dist after cal", dist[3*20 +: 20], 303);   // 384000 / (79*16) = 303.8

        if (errors == 0) $display("PASS");
        else             $display("FAILED with %0d errors", errors);
        $finish;
    end
endmodule
