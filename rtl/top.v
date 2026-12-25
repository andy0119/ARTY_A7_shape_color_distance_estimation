`timescale 1ns/1ps
// ===========================================================================
// Arty A7-100T + OV5640 (DVP, Pmod) 彩色方塊辨識 + 單眼測距
//
//  相機 -> RGB565 640x480 -> 紅/綠/藍/黃 四色同時分割 -> 每色最多 3 個物體 (連通區域)，各自外框
//       -> 形狀 (方 S / 長方 R / 圓 C / 三角 T) + 距離 D = K / (w - e) (含立體側面補償)
//  結果: HDMI 即時畫面 + 中文標籤、UART 921600 文字輸出、LED 指示、快照影像 (160x120) 傾印到 PC
//
//  HDMI (PMOD-HDMI 插 JB): 640x480 即時畫面 + 沿著物體邊緣的四色輪廓線 + 形狀/距離標籤
//  SW[0]   HDMI 正負端對調 (預設 0 = JB1-4 正端，已實測可用；換別片板子沒畫面時再切)
//  SW[1]   1 = 除錯: UART 的 W/H/X/Y 改成形狀特徵 f/o/g/a (%)，N 改成測距用邊長
//  SW[2]   0 = 立體方塊側面補償 (預設), 1 = 平的紙片，不做補償
//  SW[3]   快照 / HDMI 畫面中把偵測到的像素標成洋紅色，輪廓線換成長方形外框
//  BTN0 快照   BTN1 校正 (任一方塊放在 CAL_DIST_MM 處，取畫面中最大的)
//  BTN2 重新初始化相機   BTN3 顯示資訊
//  UART 指令: s 快照, c 校正, C 第二點校正 (2 * CAL_DIST_MM 處), r 重新初始化, i 資訊, t/T 門檻 -/+8, m/M 色差 -/+8,
//             P/p 相機測試彩條 開/關, w 錄相機訊號 (給 tools/signal_check.py 用)
//  LED0..3 = 偵測到 紅 / 綠 / 藍 / 黃 方塊 (任一個)
//  RGB LD0: 藍 = 初始化中, 綠 = 相機 OK, 紅 = 讀不到相機 / SCCB 錯誤 / 超過 1 秒沒有影像
//  超過 1 秒沒有影像時，清掉所有物體 (不會停在舊的距離)，HDMI 影像換成深藍色；3 秒後自動重新初始化相機
// ===========================================================================
module top #(
    parameter integer SYS_HZ       = 100_000_000,
    parameter integer BAUD         = 921_600,
    parameter integer CAL_DIST_MM  = 300,
    parameter integer OBJ_WIDTH_MM = 20,      // 方塊寬 2 cm (校正後以實測為準)
    parameter integer FOCAL_PX     = 690,       // 實測校正 (2026-12-06): 2 cm 方塊在 30 cm、補償側面後約 46 px -> K = 13800
    parameter integer EDGE_OFS_X100 = 0,        // 邊緣偏差 e (1/100 像素)，可填入 INFO 的 OFS 值
    parameter integer STAT_EVERY   = 3,
    parameter [7:0]   TH_INIT      = 8'd96,
    parameter [7:0]   MARGIN_INIT  = 8'd16      // TH = 最低飽和度 (/256)，MG = 最低彩度 (max-min)
)(
    input  wire       clk100,
    input  wire       ck_rst_n,
    input  wire [3:0] btn,
    input  wire [3:0] sw,
    output wire [3:0] led,
    output wire       led0_r,
    output wire       led0_g,
    output wire       led0_b,
    output wire       uart_txd,
    input  wire       uart_rxd,
    // PMOD-CAMERA v1.0 (MUSE LAB) 插在 JC + JD
    //   jc[0..3] = JC1..JC4, jc[4..7] = JC7..JC10 (jd 同理)
    //   絲印: JC 一排 NC PK HR SCL，另一排 NC XK US SDA
    //         JD 一排 D7 D5 D3 D1，  另一排 D6 D4 D2 D0
    //   哪一排是 Pmod 1-4 腳由 map_sel 決定 (開機時自動偵測)
    inout  wire [7:0] jc,
    input  wire [7:0] jd,
    // PMOD-HDMI v1.1 (MUSE LAB) 插在 JB: jb[0..3] = JB1..JB4, jb[4..7] = JB7..JB10
    output wire [7:0] jb
);
    localparam integer UART_DIV = SYS_HZ / BAUD;
    localparam integer NS   = 3;            // 每色最多物體數
    localparam integer NOBJ = 4 * NS;       // 物體 o = 顏色*NS + 第幾個

    // ------------------------------------------------------------------ 時脈
    wire clk, clk_xclk, locked, clk_pix, clk_ser, locked_hdmi;
    clk_gen u_clk (.clk100(clk100), .clk_sys(clk), .clk_xclk(clk_xclk), .locked(locked),
                   .clk_pix(clk_pix), .clk_ser(clk_ser), .locked_hdmi(locked_hdmi));

    // ------------------------------------------------------------------ 相機腳位對應
    //  map_sel = 0: 「PK HR SCL / D7 D5 D3 D1」那排 = Pmod 1-4 腳
    //  map_sel = 1: 上下排對調
    //  在 map 0 下各訊號所在的 jc/jd 索引；map 1 時索引 ^ 4 (換排)
    wire map_sel;
    wire [2:0] m4 = {map_sel, 2'b00};
    localparam [2:0] I_PCLK = 3'd1, I_HREF = 3'd2, I_SCL = 3'd3,
                     I_XCLK = 3'd5, I_VSYNC = 3'd6, I_SDA = 3'd7;

    // XCLK: 兩個候選腳各一個 ODDR，只有被選中的那支會輸出
    wire xq_a, xq_b;
    ODDR #(.DDR_CLK_EDGE("SAME_EDGE"), .INIT(1'b0), .SRTYPE("SYNC")) u_xclk_a (
        .Q(xq_a), .C(clk_xclk), .CE(1'b1), .D1(1'b1), .D2(1'b0), .R(1'b0), .S(1'b0));
    ODDR #(.DDR_CLK_EDGE("SAME_EDGE"), .INIT(1'b0), .SRTYPE("SYNC")) u_xclk_b (
        .Q(xq_b), .C(clk_xclk), .CE(1'b1), .D1(1'b1), .D2(1'b0), .R(1'b0), .S(1'b0));

    wire scl_drv, sda_oe;
    wire xclk_en;
    assign jc[5] = (!map_sel && xclk_en)       ? xq_a : 1'bz;   // map0: JC8 = XCLK
    assign jc[1] = ( map_sel && xclk_en)       ? xq_b : 1'bz;   // map1: JC2 = XCLK
    // SCL / SDA 都是開汲極: 只拉低或放開，靠相機板上的上拉電阻
    //   jc[3]: map0 = SCL, map1 = SDA      jc[7]: map0 = SDA, map1 = SCL
    assign jc[3] = ((!map_sel && !scl_drv) || ( map_sel && sda_oe)) ? 1'b0 : 1'bz;
    assign jc[7] = (( map_sel && !scl_drv) || (!map_sel && sda_oe)) ? 1'b0 : 1'bz;
    assign jc[0] = 1'bz;  assign jc[2] = 1'bz;
    assign jc[4] = 1'bz;  assign jc[6] = 1'bz;

    wire cam_pclk_raw = jc[I_PCLK  ^ m4];
    wire cam_href     = jc[I_HREF  ^ m4];
    wire cam_vsync    = jc[I_VSYNC ^ m4];
    wire sda_in       = jc[I_SDA   ^ m4];
    // D7..D0: map0 時 jd[0..3] = D7 D5 D3 D1, jd[4..7] = D6 D4 D2 D0
    wire [7:0] cam_d  = map_sel ? {jd[4], jd[0], jd[5], jd[1], jd[6], jd[2], jd[7], jd[3]}
                                : {jd[0], jd[4], jd[1], jd[5], jd[2], jd[6], jd[3], jd[7]};

    wire pclk;
    BUFG u_pclk_bufg (.I(cam_pclk_raw), .O(pclk));

    // ------------------------------------------------------------------ 重置
    // RESET 按鈕要連續按住 0.2 秒才算: 開啟 COM 埠時 USB 晶片的短暫訊號不會重置設計
    // (否則每次開 PuTTY，校正值就會消失)
    (* ASYNC_REG = "TRUE" *) reg [1:0] rstn_s = 2'b11;
    reg [24:0] rbtn_cnt = 25'd0;
    reg        rbtn = 1'b0;
    always @(posedge clk) begin
        rstn_s <= {rstn_s[0], ck_rst_n};
        if (rstn_s[1]) begin rbtn_cnt <= 25'd0; rbtn <= 1'b0; end
        else if (rbtn_cnt == SYS_HZ / 5) rbtn <= 1'b1;
        else rbtn_cnt <= rbtn_cnt + 25'd1;
    end
    reg [7:0] rst_sh = 8'hFF;
    always @(posedge clk) rst_sh <= (!locked || rbtn) ? 8'hFF : {rst_sh[6:0], 1'b0};
    wire rst = rst_sh[7];

    reg [2:0] prst_sh;
    always @(posedge pclk or posedge rst)
        if (rst) prst_sh <= 3'b111;
        else     prst_sh <= {prst_sh[1:0], 1'b0};
    wire prst = prst_sh[2];

    // ------------------------------------------------------------------ 按鍵 / UART 指令
    wire [3:0] bp;
    debounce #(.N(4), .CNT(SYS_HZ / 100)) u_db (.clk(clk), .in(btn), .press(bp));

    wire       rx_v;
    wire [7:0] rx_d;
    uart_rx #(.DIV(UART_DIV)) u_rx (.clk(clk), .rst(rst), .rxd(uart_rxd), .valid(rx_v), .data(rx_d));

    wire cmd_snap  = bp[0] | (rx_v && rx_d == "s");
    wire cmd_cal   = bp[1] | (rx_v && rx_d == "c");
    wire cmd_cal2  = rx_v && rx_d == "C";
    wire cmd_reinit= bp[2] | (rx_v && rx_d == "r");
    wire cmd_info  = bp[3] | (rx_v && rx_d == "i");
    wire cmd_wave  = rx_v && rx_d == "w";       // 錄相機訊號
    reg  bars;                                  // P / p: 相機測試彩條 開 / 關
    always @(posedge clk)
        if (rst) bars <= 1'b0;
        else if (rx_v && (rx_d == "P" || rx_d == "p")) bars <= (rx_d == "P");

    reg [7:0] th, margin;
    always @(posedge clk) begin
        if (rst) begin
            th <= TH_INIT; margin <= MARGIN_INIT;
        end else if (rx_v) begin
            case (rx_d)
                "t": if (th     >= 8'd8)   th     <= th - 8'd8;
                "T": if (th     <= 8'd247) th     <= th + 8'd8;
                "m": if (margin >= 8'd8)   margin <= margin - 8'd8;
                "M": if (margin <= 8'd247) margin <= margin + 8'd8;
                default: ;
            endcase
        end
    end

    // ------------------------------------------------------------------ 相機控制
    wire        init_done;
    wire [15:0] chip_id;
    wire [7:0]  sccb_err, id_tries;
    reg         live;               // 影像正在送 (收到過影格，而且 1 秒內還有)
    reg         auto_init;          // 影像中斷太久，自動重新初始化

    // 此相機板沒有 RESET / PWDN 腳，cam_rst_n / cam_pwdn 不接出
    ov5640_ctrl #(.SYS_HZ(SYS_HZ), .SCCB_HZ(50_000)) u_ctrl (
        .clk(clk), .rst(rst), .restart(cmd_reinit | auto_init), .live(live), .bars(bars), .xclk_en(xclk_en),
        .cam_rst_n(), .cam_pwdn(),
        .scl(scl_drv), .sda_oe(sda_oe), .sda_in(sda_in),
        .init_done(init_done), .chip_id(chip_id), .err_cnt(sccb_err),
        .map_sel(map_sel), .tries(id_tries));

    // ------------------------------------------------------------------ PCLK 域: 擷取 + 偵測
    wire        pv, fsync;
    wire [15:0] pd;
    wire [10:0] px, py, fw, fh;

    cam_capture u_cap (
        .pclk(pclk), .rst(prst), .vsync_in(cam_vsync), .href_in(cam_href), .d_in(cam_d),
        .pix_valid(pv), .pix_data(pd), .x(px), .y(py),
        .frame_sync(fsync), .frame_w(fw), .frame_h(fh));

    wire        s1_v, s1_fs;
    wire [3:0]  s1_m;
    wire [15:0] s1_p;
    wire [10:0] s1_x, s1_y;
    wire [NOBJ-1:0]    r_valid;
    wire               r_tgl;
    wire [NOBJ*11-1:0] r_xmin, r_xmax, r_ymin, r_ymax;
    wire [NOBJ*20-1:0] r_cnt;
    wire [NOBJ*20-1:0] r_hull, r_oct;
    wire [NOBJ*12-1:0] r_asym, r_dp, r_dm;

    color_detect #(.NS(NS), .MIN_RUN(4), .MIN_PIX(200)) u_det (
        .clk(pclk), .rst(prst), .pix_valid(pv), .pix(pd), .x(px), .y(py), .frame_sync(fsync),
        .th(th), .margin(margin),
        .s1_valid(s1_v), .s1_pix(s1_p), .s1_x(s1_x), .s1_y(s1_y), .s1_match(s1_m), .s1_sync(s1_fs),
        .res_valid(r_valid), .res_xmin(r_xmin), .res_xmax(r_xmax),
        .res_ymin(r_ymin), .res_ymax(r_ymax), .res_cnt(r_cnt), .res_dp(r_dp), .res_dm(r_dm), .res_hull(r_hull), .res_oct(r_oct), .res_asym(r_asym), .res_tgl(r_tgl));

    reg         snap_req_tgl;
    wire        snap_done_tgl;
    wire [14:0] img_addr;
    wire [7:0]  img_data;

    snapshot_buf u_snap (
        .pclk(pclk), .prst(prst),
        .s1_valid(s1_v), .s1_pix(s1_p), .s1_x(s1_x), .s1_y(s1_y), .s1_match(|s1_m),
        .frame_sync(s1_fs), .overlay(sw[3]),
        .req_tgl(snap_req_tgl), .done_tgl(snap_done_tgl),
        .clk_sys(clk), .rd_addr(img_addr), .rd_data(img_data));

    // HDMI 畫面緩衝 (640x480，顏色每 2x2 共用) 與輪廓線
    wire [9:0]  fb_x, fb_y;
    wire [23:0] fb_rgb;
    wire        fb_line;
    wire [1:0]  fb_lcol;
    hdmi_fb u_fb (
        .pclk(pclk), .s1_valid(s1_v), .s1_pix(s1_p), .s1_x(s1_x), .s1_y(s1_y), .s1_match(s1_m),
        .overlay(sw[3]), .clk_pix(clk_pix), .rd_x(fb_x), .rd_y(fb_y),
        .rd_rgb(fb_rgb), .rd_line(fb_line), .rd_lcol(fb_lcol));

    // PCLK 頻率量測用: PCLK/16 方波
    reg [3:0] pdiv = 4'd0;
    always @(posedge pclk) pdiv <= pdiv + 4'd1;

    // ------------------------------------------------------------------ 跨時脈域 -> 系統域
    (* ASYNC_REG = "TRUE" *) reg [2:0] res_s;
    (* ASYNC_REG = "TRUE" *) reg [2:0] snap_s;
    (* ASYNC_REG = "TRUE" *) reg [2:0] pdiv_s;
    always @(posedge clk) begin
        res_s  <= {res_s[1:0],  r_tgl};
        snap_s <= {snap_s[1:0], snap_done_tgl};
        pdiv_s <= {pdiv_s[1:0], pdiv[3]};
    end
    wire res_new  = res_s[2]  ^ res_s[1];
    wire snap_new = snap_s[2] ^ snap_s[1];
    wire pdiv_re  = pdiv_s[1] & ~pdiv_s[2];

    // 排好編號的物體 (同一個物體在每張影像都是同一個編號)
    wire [NOBJ-1:0]    o_valid, o_same;
    wire [NOBJ*11-1:0] o_xmin, o_xmax, o_ymin, o_ymax;
    wire [NOBJ*20-1:0] o_cnt;
    wire [NOBJ*20-1:0] o_hull, o_oct;
    wire [NOBJ*12-1:0] o_asym, o_dp, o_dm;
    reg  [10:0] o_fw, o_fh;
    // 超過 1 秒沒有新影格 -> no_sig，清掉物體並重算一次 (讓距離、標籤、報告都變成沒有物體)
    reg  [27:0] sig_cnt;
    reg         no_sig, no_sig_d;
    always @(posedge clk) begin
        no_sig_d <= no_sig;
        if (rst || res_new) begin sig_cnt <= 28'd0; no_sig <= 1'b0; end
        else if (sig_cnt == SYS_HZ - 1) no_sig <= 1'b1;
        else sig_cnt <= sig_cnt + 28'd1;
    end
    wire        sig_lost = no_sig && !no_sig_d;
    // 初始化成功之後影像中斷 3 秒 (例如接觸不良、相機瞬間斷電)，相機的設定已經不見了 -> 自動重新初始化
    reg  [1:0]  lost;
    wire        sec_tick;
    always @(posedge clk) begin
        if (rst || no_sig) live <= 1'b0;
        else if (res_new)  live <= 1'b1;
        auto_init <= 1'b0;
        if (rst || !no_sig || !init_done) lost <= 2'd0;
        else if (sec_tick) begin lost <= lost + 2'd1; auto_init <= (lost == 2'd2); end
    end
    // 偵測結果 (r_*，相機時脈域，整個影格期間都穩定) 先整批存進 c_* -> 排編號 -> 等寬高 / 中心打完暫存器 -> 算形狀 -> 算距離
    // 12 個物體約 0.15 ms。還沒算完又來一張 (VSYNC 有雜訊) 就不收，計算中的資料才不會被換掉
    reg                cap, cap_go, cap_clr;
    reg  [NOBJ-1:0]    c_valid;
    reg  [NOBJ*11-1:0] c_xmin, c_xmax, c_ymin, c_ymax;
    reg  [NOBJ*96-1:0] c_pay;
    reg  [2:0]  res_dly;
    wire        mat_busy, mat_done, res_go, shp_busy, dist_idle;
    wire        shp_start = res_dly[2];
    wire        calc_busy = cap || cap_go || mat_busy || mat_done || (|res_dly) || shp_busy || !dist_idle;
    wire [NOBJ*96-1:0] r_pay, o_pay;
    always @(posedge clk) begin
        res_dly <= {res_dly[1:0], mat_done};
        cap     <= res_new && !calc_busy && !rst;
        cap_go  <= cap || sig_lost;
        cap_clr <= sig_lost;
        if (cap) begin
            c_valid <= r_valid; c_xmin <= r_xmin; c_xmax <= r_xmax; c_ymin <= r_ymin; c_ymax <= r_ymax; c_pay <= r_pay;
            o_fw <= fw; o_fh <= fh;
        end
    end
    genvar c;
    generate
        for (c = 0; c < NOBJ; c = c + 1) begin : g_pay
            assign r_pay[c*96 +: 96] = {r_cnt[c*20 +: 20], r_hull[c*20 +: 20], r_oct[c*20 +: 20], r_dp[c*12 +: 12], r_dm[c*12 +: 12], r_asym[c*12 +: 12]};
            assign {o_cnt[c*20 +: 20], o_hull[c*20 +: 20], o_oct[c*20 +: 20], o_dp[c*12 +: 12], o_dm[c*12 +: 12], o_asym[c*12 +: 12]} = o_pay[c*96 +: 96];
        end
    endgenerate
    obj_match #(.NC(4), .NS(NS), .PW(96)) u_match (
        .clk(clk), .rst(rst), .start(cap_go), .clear(cap_clr),
        .i_valid(c_valid), .i_x0(c_xmin), .i_x1(c_xmax), .i_y0(c_ymin), .i_y1(c_ymax), .i_pay(c_pay),
        .o_valid(o_valid), .o_x0(o_xmin), .o_x1(o_xmax), .o_y0(o_ymin), .o_y1(o_ymax), .o_pay(o_pay),
        .same(o_same), .busy(mat_busy), .done(mat_done));

    // 每色外框寬高 / 中心 / 形狀 (都打一級暫存器，切短時序路徑)
    reg  [NOBJ*11-1:0] o_w, o_h, o_cx, o_cy;
    wire [NOBJ*15-1:0] o_meas;          // 邊長 (像素 * 16)
    wire [NOBJ*8-1:0]  o_shape;
    wire [NOBJ*28-1:0] o_dbg;
    wire [NOBJ-1:0]    o_fresh;         // 邊長不能和以前的平均
    generate
        for (c = 0; c < NOBJ; c = c + 1) begin : g_obj
            wire [10:0] x0 = o_xmin[c*11 +: 11], x1 = o_xmax[c*11 +: 11];
            wire [10:0] y0 = o_ymin[c*11 +: 11], y1 = o_ymax[c*11 +: 11];
            wire [11:0] sx = {1'b0, x0} + {1'b0, x1};
            wire [11:0] sy = {1'b0, y0} + {1'b0, y1};
            always @(posedge clk) begin
                o_w [c*11 +: 11] <= o_valid[c] ? (x1 - x0 + 11'd1) : 11'd0;
                o_h [c*11 +: 11] <= o_valid[c] ? (y1 - y0 + 11'd1) : 11'd0;
                o_cx[c*11 +: 11] <= o_valid[c] ? sx[11:1] : 11'd0;
                o_cy[c*11 +: 11] <= o_valid[c] ? sy[11:1] : 11'd0;
            end
        end
    endgenerate

    (* ASYNC_REG = "TRUE" *) reg [1:0] flat_s;
    always @(posedge clk) flat_s <= {flat_s[0], sw[2]};   // SW2 往上: 平的紙片，不做側面補償
    shape_multi #(.N(NOBJ), .F_PX(FOCAL_PX)) u_shape (
        .clk(clk), .rst(rst), .start(shp_start), .comp(~flat_s[1]),
        .valid(o_valid), .same(o_same), .w(o_w), .h(o_h), .cx(o_cx), .cy(o_cy),
        .cnt(o_hull), .dp(o_dp), .dm(o_dm), .oct(o_oct), .asym(o_asym),
        .shape(o_shape), .size(o_meas), .dbg(o_dbg), .fresh(o_fresh), .busy(shp_busy), .done(res_go));

    // ------------------------------------------------------------------ 測距 (四色)
    wire [NOBJ*20-1:0] dist_mm;
    wire [NOBJ-1:0]    dist_valid;
    wire               dist_upd;
    wire [31:0]        k_fx;
    wire signed [20:0] e_ofs;           // 邊緣偏差 (像素 * 256)

    distance_multi #(.N(NOBJ), .CAL_DIST_MM(CAL_DIST_MM), .OBJ_WIDTH_MM(OBJ_WIDTH_MM), .FOCAL_PX(FOCAL_PX),
                     .EDGE_OFS_X100(EDGE_OFS_X100)) u_dist (
        .clk(clk), .rst(rst), .new_res(res_go), .valid(o_valid),
        .meas_px(o_meas), .fresh(o_fresh), .calibrate(cmd_cal), .calibrate2(cmd_cal2),
        .dist_mm(dist_mm), .dist_valid(dist_valid), .k_fx(k_fx), .ofs(e_ofs), .upd(dist_upd), .idle(dist_idle));

    // ------------------------------------------------------------------ 量測統計: FPS / PCLK
    localparam integer ONE_MS = SYS_HZ / 1000;
    reg [31:0] ms_cnt;
    reg [9:0]  ms_in_s;
    reg [15:0] pcnt;
    reg [19:0] pclk_khz;
    reg [9:0]  fcnt;
    reg [19:0] fps;
    reg        sec_p;
    assign     sec_tick = sec_p;
    always @(posedge clk) begin
        if (rst) begin
            ms_cnt <= 0; ms_in_s <= 0; pcnt <= 0; pclk_khz <= 0; fcnt <= 0; fps <= 0; sec_p <= 0;
        end else begin
            sec_p <= 1'b0;
            if (res_new) fcnt <= fcnt + 10'd1;
            if (ms_cnt == ONE_MS - 1) begin
                ms_cnt   <= 0;
                pclk_khz <= {pcnt, 4'b0000};          // 1 ms 內 PCLK/16 的上升緣數 * 16
                pcnt     <= pdiv_re ? 16'd1 : 16'd0;
                if (ms_in_s == 10'd999) begin
                    ms_in_s <= 0; fps <= {10'd0, fcnt} + (res_new ? 20'd1 : 20'd0);
                    fcnt <= 0; sec_p <= 1'b1;
                end else ms_in_s <= ms_in_s + 10'd1;
            end else begin
                ms_cnt <= ms_cnt + 1;
                if (pdiv_re) pcnt <= pcnt + 16'd1;
            end
        end
    end

    // ------------------------------------------------------------------ 報告觸發
    reg [3:0] stat_div;
    reg       init_done_d, boot_sent;
    reg       req_stat, req_boot;
    always @(posedge clk) begin
        if (rst) begin
            stat_div <= 0; init_done_d <= 0; boot_sent <= 0; req_stat <= 0; req_boot <= 0;
            snap_req_tgl <= 1'b0;
        end else begin
            req_stat <= 1'b0;
            req_boot <= 1'b0;
            init_done_d <= init_done;
            if (dist_upd) begin
                if (stat_div >= STAT_EVERY - 1) begin stat_div <= 0; req_stat <= 1'b1; end
                else stat_div <= stat_div + 4'd1;
            end
            if (!boot_sent) begin boot_sent <= 1'b1; req_boot <= 1'b1; end
            else if (init_done && !init_done_d) req_boot <= 1'b1;
            if (cmd_snap) snap_req_tgl <= ~snap_req_tgl;
        end
    end

    // ------------------------------------------------------------------ UART 報告
    // 欄位編號與 tools/gen_tables.py 的樣板對應
    //   物體 o 佔 7 欄 (起點 o*7): 距離 寬 高 中心X 中心Y 像素數 形狀字元
    //   84 起為系統資訊
    (* ASYNC_REG = "TRUE" *) reg [1:0] dbg_s;       // SW1 往上: 除錯，改印形狀特徵
    always @(posedge clk) dbg_s <= {dbg_s[0], sw[1]};
    localparam integer NF = NOBJ * 7 + 15;
    wire [NOBJ*7*20-1:0] obj_fields;
    generate
        for (c = 0; c < NOBJ; c = c + 1) begin : g_fld
            assign obj_fields[(c*7+0)*20 +: 20] = dist_valid[c] ? dist_mm[c*20 +: 20] : 20'd0;
            // SW1 = 1 除錯模式: W=f% H=o% X=g% Y=a% (形狀特徵)，N=測距用的邊長 (像素)
            wire [27:0] db = o_dbg[c*28 +: 28];
            assign obj_fields[(c*7+1)*20 +: 20] = dbg_s[1] ? {13'd0, db[6:0]}   : {9'd0, o_w [c*11 +: 11]};
            assign obj_fields[(c*7+2)*20 +: 20] = dbg_s[1] ? {13'd0, db[13:7]}  : {9'd0, o_h [c*11 +: 11]};
            assign obj_fields[(c*7+3)*20 +: 20] = dbg_s[1] ? {13'd0, db[20:14]} : {9'd0, o_cx[c*11 +: 11]};
            assign obj_fields[(c*7+4)*20 +: 20] = dbg_s[1] ? {13'd0, db[27:21]} : {9'd0, o_cy[c*11 +: 11]};
            assign obj_fields[(c*7+5)*20 +: 20] = !o_valid[c] ? 20'd0 :
                                                  dbg_s[1] ? {9'd0, o_meas[c*15+4 +: 11]} : o_cnt[c*20 +: 20];
            assign obj_fields[(c*7+6)*20 +: 20] = {12'd0, o_shape[c*8 +: 8]};
        end
    endgenerate

    // 邊緣偏差印成 正負號 + 1/100 像素
    reg [19:0] ofs_abs, ofs_x100;
    always @(posedge clk) begin
        ofs_abs  <= e_ofs[20] ? -e_ofs : e_ofs;
        ofs_x100 <= (ofs_abs * 5'd25 + 25'd32) >> 6;
    end

    wire [7:0] temp;                        // 晶片溫度
    chip_temp #(.SYS_HZ(SYS_HZ)) u_temp (.clk(clk), .rst(rst), .temp(temp));

    wire [NF*20-1:0] fields = {
        {12'd0, temp},                      // 98
        ofs_x100,                           // 97
        {12'd0, e_ofs[20] ? "-" : "+"},      // 96
        {12'd0, id_tries},                  // 95
        {19'd0, map_sel},                   // 94
        {19'd0, init_done},                 // 93
        pclk_khz,                           // 92
        fps,                                // 91
        {9'd0, o_fh},                       // 90
        {9'd0, o_fw},                       // 89
        {12'd0, sccb_err},                  // 88
        {4'd0, chip_id},                    // 87
        {12'd0, margin},                    // 86
        {12'd0, th},                        // 85
        (k_fx[31:24] != 8'd0) ? 20'd999999 : k_fx[23:4],   // 84  K (mm*px)
        obj_fields                          // 0..83
    };

    wire       tx_valid, tx_busy;
    wire [7:0] tx_data;

    // 錄相機訊號 (Issue 4: 沒有示波器也能檢查 PCLK 和資料的相對時間、排線有沒有接好)
    wire       wav_done;
    wire [7:0] wav_data;
    sig_probe #(.WAIT(SYS_HZ / 20)) u_probe (
        .clk(clk), .rst(rst), .req(cmd_wave), .map_sel(map_sel),
        .jc_i({jc[6], jc[5], jc[2], jc[1]}), .jd_i(jd),
        .done(wav_done), .rd_addr(img_addr[11:0]), .rd_data(wav_data));

    report #(.NF(NF)) u_rep (
        .clk(clk), .rst(rst), .fields(fields),
        .req_stat(req_stat), .req_info(sec_tick | cmd_info), .req_boot(req_boot), .req_img(snap_new), .req_wav(wav_done),
        .img_addr(img_addr), .img_data(img_data), .wav_data(wav_data),
        .tx_valid(tx_valid), .tx_data(tx_data), .tx_busy(tx_busy));

    uart_tx #(.DIV(UART_DIV)) u_tx (.clk(clk), .rst(rst), .valid(tx_valid), .data(tx_data),
                                     .busy(tx_busy), .txd(uart_txd));

    // ------------------------------------------------------------------ HDMI 輸出
    localparam integer OVW = 195;
    wire [NOBJ*OVW-1:0] ov_bus;
    wire             ov_tgl, ov_ack;
    // 從收到新影格到距離、BCD 都算完之前不更新標籤，避免新外框配到舊距離
    reg [9:0] ov_wait;
    always @(posedge clk)
        if (rst || res_new || sig_lost || calc_busy) ov_wait <= 10'd1023;
        else if (ov_wait != 10'd0) ov_wait <= ov_wait - 10'd1;

    ovl_prep #(.OVW(OVW), .NOBJ(NOBJ), .NS(NS)) u_ovl (
        .clk(clk), .rst(rst), .hold(ov_wait != 10'd0), .valid(o_valid),
        .xmin(o_xmin), .xmax(o_xmax), .ymin(o_ymin), .ymax(o_ymax),
        .shape(o_shape), .dist_mm(dist_mm), .dist_valid(dist_valid),
        .ov(ov_bus), .ov_tgl(ov_tgl), .ack_tgl(ov_ack));

    (* ASYNC_REG = "TRUE" *) reg [1:0] hrst_s = 2'b11;
    reg [3:0] hrst_sh = 4'hF;
    always @(posedge clk_pix) begin
        hrst_s  <= {hrst_s[0], rst | ~locked_hdmi};
        hrst_sh <= hrst_s[1] ? 4'hF : {hrst_sh[2:0], 1'b0};
    end

    hdmi_out #(.OVW(OVW), .NOBJ(NOBJ), .NS(NS)) u_hdmi (
        .clk_pix(clk_pix), .clk_ser(clk_ser), .rst_pix(hrst_sh[3]),
        .fb_x(fb_x), .fb_y(fb_y), .fb_rgb(fb_rgb), .fb_line(fb_line), .fb_lcol(fb_lcol), .rect(sw[3]),
        .ov_in(ov_bus), .ov_tgl(ov_tgl), .ov_ack(ov_ack),
        .swap(~sw[0]), .no_sig(no_sig), .jb(jb));   // 實測: JB1-4 是正端，SW0 = 0 即正確

    // ------------------------------------------------------------------ LED
    generate
        for (c = 0; c < 4; c = c + 1) begin : g_led
            assign led[c] = |o_valid[c*NS +: NS];   // LED0..3 = 紅 / 綠 / 藍 / 黃
        end
    endgenerate

    reg [3:0] pwm = 4'd0;
    always @(posedge clk) pwm <= pwm + 4'd1;
    wire dim    = (pwm == 4'd0);                 // RGB LED 很亮，只開 1/16
    wire cam_ok = init_done && (sccb_err == 8'd0) && (chip_id == 16'h5640);
    wire cam_no = !init_done && (id_tries >= 8'd4);   // 兩種接法都試過兩次還是讀不到
    assign led0_b = dim && !init_done && !cam_no;
    assign led0_g = dim && cam_ok && !no_sig;
    assign led0_r = dim && (cam_no || (init_done && (!cam_ok || no_sig)));
endmodule
