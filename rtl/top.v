`timescale 1ns/1ps
// ===========================================================================
// Arty A7-100T + OV5640 (DVP, Pmod) 彩色方塊辨識 + 單眼測距
//
//  相機 -> RGB565 640x480 -> 紅/綠/藍/黃 四色同時分割 -> 物體 (連通區域)，四色合計最多 64 個，各自外框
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
    // 偵測結果放在記憶體裡 (整個影格期間都穩定)，系統域用 r_k 選第幾個來讀，讀完回 r_ack
    wire [6:0]   r_n;
    wire         r_tgl;
    reg          r_ack;
    wire [5:0]   r_k;
    wire [141:0] r_q;

    color_detect #(.N(64), .MIN_RUN(4), .MIN_PIX(200)) u_det (
        .clk(pclk), .rst(prst), .pix_valid(pv), .pix(pd), .x(px), .y(py), .frame_sync(fsync),
        .th(th), .margin(margin),
        .s1_valid(s1_v), .s1_pix(s1_p), .s1_x(s1_x), .s1_y(s1_y), .s1_match(s1_m), .s1_sync(s1_fs),
        .res_n(r_n), .res_tgl(r_tgl), .res_ack(r_ack), .rd_i(r_k), .rd_q(r_q));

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
    // 收到一張影像 -> 排編號 (物體存進物體表) -> 算形狀 -> 算距離 -> 依顏色、編號走一遍，把清單送給標籤和文字
    // 一個物體接一個物體算，每個約 16 us (12 個 0.2 ms，64 個最久約 2.5 ms)。還沒算完又來一張 (VSYNC 有雜訊) 就不收
    reg         calc;                   // 正在算
    reg         mat_go, mat_clr, clr_p; // clr_p: 影像中斷了，等算完就清掉所有物體
    wire        mat_busy, mat_done, shp_busy, shp_done, dst_busy, dst_done, dist_upd;
    always @(posedge clk) begin
        mat_go <= 1'b0; mat_clr <= 1'b0;
        if (rst) begin calc <= 1'b0; r_ack <= 1'b0; clr_p <= 1'b0; end
        else begin
            if (sig_lost) clr_p <= 1'b1;
            if (calc) begin
                if (dist_upd) calc <= 1'b0;
            end else if (res_new) begin calc <= 1'b1; mat_go <= 1'b1; clr_p <= 1'b0; o_fw <= fw; o_fh <= fh; end
            else if (clr_p) begin calc <= 1'b1; mat_go <= 1'b1; mat_clr <= 1'b1; clr_p <= 1'b0; end
            if (mat_done || (res_new && calc)) r_ack <= res_s[1];                        // 讀完了 (或不收)，可以換下一張
        end
    end

    wire [63:0]  o_valid;               // 物體表的哪些位置有物體
    wire [3:0]   o_any;                 // 每種顏色有沒有物體
    wire         o_same;
    wire [10:0]  o_x0, o_x1, o_y0, o_y1, o_w, o_h, o_cx, o_cy;
    wire [95:0]  o_pay;
    wire [19:0]  o_cnt, o_hull, o_oct;
    wire [11:0]  o_dp, o_dm, o_asym;
    assign {o_cnt, o_hull, o_oct, o_dp, o_dm, o_asym} = o_pay;
    // 物體表、形狀、距離都只有一個讀取端，輪到誰算就給誰用
    wire [5:0]   shp_p, dst_p, w_p;
    wire [5:0]   rd_p = shp_busy ? shp_p : dst_busy ? dst_p : w_p;
    wire         w_busy, w_v;
    wire [7:0]   w_a;                   // {顏色, 編號}
    obj_match #(.PW(96)) u_match (
        .clk(clk), .rst(rst), .start(mat_go), .clear(mat_clr), .i_n(r_n), .i_k(r_k), .i_q(r_q),
        .valid(o_valid), .any(o_any), .rd_p(rd_p), .o_same(o_same), .o_x0(o_x0), .o_x1(o_x1), .o_y0(o_y0), .o_y1(o_y1),
        .o_pay(o_pay), .o_w(o_w), .o_h(o_h), .o_cx(o_cx), .o_cy(o_cy), .busy(mat_busy), .done(mat_done),
        .walk(dst_done), .w_busy(w_busy), .w_v(w_v), .w_a(w_a), .w_p(w_p), .w_done(dist_upd));

    wire [14:0]  o_meas;                // 邊長 (像素 * 16)
    wire [7:0]   o_shape;
    wire [27:0]  o_dbg;
    wire         o_fresh;               // 邊長不能和以前的平均
    (* ASYNC_REG = "TRUE" *) reg [1:0] flat_s;
    always @(posedge clk) flat_s <= {flat_s[0], sw[2]};   // SW2 往上: 平的紙片，不做側面補償
    shape_multi #(.F_PX(FOCAL_PX)) u_shape (
        .clk(clk), .rst(rst), .start(mat_done), .comp(~flat_s[1]),
        .valid(o_valid), .p(shp_p), .same(o_same), .w(o_w), .h(o_h), .cx(o_cx), .cy(o_cy),
        .cnt(o_hull), .dp(o_dp), .dm(o_dm), .oct(o_oct), .asym(o_asym),
        .rd_p(rd_p), .shape(o_shape), .size(o_meas), .dbg(o_dbg), .fresh(o_fresh), .busy(shp_busy), .done(shp_done));

    // ------------------------------------------------------------------ 測距
    wire [19:0]        dist_mm;
    wire               dist_valid;
    wire [31:0]        k_fx;
    wire signed [20:0] e_ofs;           // 邊緣偏差 (像素 * 256)

    distance_multi #(.CAL_DIST_MM(CAL_DIST_MM), .OBJ_WIDTH_MM(OBJ_WIDTH_MM), .FOCAL_PX(FOCAL_PX),
                     .EDGE_OFS_X100(EDGE_OFS_X100)) u_dist (
        .clk(clk), .rst(rst), .new_res(shp_done), .valid(o_valid), .p(dst_p),
        .meas_px(o_meas), .fresh(o_fresh), .calibrate(cmd_cal), .calibrate2(cmd_cal2),
        .rd_p(rd_p), .dist_mm(dist_mm), .dist_valid(dist_valid), .k_fx(k_fx), .ofs(e_ofs), .upd(dst_done), .busy(dst_busy));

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
    // SW1 往上: 除錯模式，W=f% H=o% X=g% Y=a% (形狀特徵)，N=測距用的邊長 (像素)
    (* ASYNC_REG = "TRUE" *) reg [1:0] dbg_s;
    always @(posedge clk) dbg_s <= {dbg_s[0], sw[1]};
    wire [10:0] f_w  = dbg_s[1] ? {4'd0, o_dbg[6:0]}   : o_w;
    wire [10:0] f_h  = dbg_s[1] ? {4'd0, o_dbg[13:7]}  : o_h;
    wire [10:0] f_cx = dbg_s[1] ? {4'd0, o_dbg[20:14]} : o_cx;
    wire [10:0] f_cy = dbg_s[1] ? {4'd0, o_dbg[27:21]} : o_cy;
    wire [19:0] f_n  = dbg_s[1] ? {9'd0, o_meas[14:4]} : o_cnt;

    // 邊緣偏差印成 正負號 + 1/100 像素
    reg [19:0] ofs_abs, ofs_x100;
    always @(posedge clk) begin
        ofs_abs  <= e_ofs[20] ? -e_ofs : e_ofs;
        ofs_x100 <= (ofs_abs * 5'd25 + 25'd32) >> 6;
    end

    wire [7:0] temp;                        // 晶片溫度
    chip_temp #(.SYS_HZ(SYS_HZ)) u_temp (.clk(clk), .rst(rst), .temp(temp));

    // 系統資訊，順序與 tools/gen_tables.py 的 SYS + n 對應
    localparam integer NSYS = 15;
    wire [NSYS*20-1:0] fields = {
        {12'd0, temp},                      // 14
        ofs_x100,                           // 13
        {12'd0, e_ofs[20] ? "-" : "+"},      // 12
        {12'd0, id_tries},                  // 11
        {19'd0, map_sel},                   // 10
        {19'd0, init_done},                 // 9
        pclk_khz,                           // 8
        fps,                                // 7
        {9'd0, o_fh},                       // 6
        {9'd0, o_fw},                       // 5
        {12'd0, sccb_err},                  // 4
        {4'd0, chip_id},                    // 3
        {12'd0, margin},                    // 2
        {12'd0, th},                        // 1
        (k_fx[31:24] != 8'd0) ? 20'd999999 : k_fx[23:4]     // 0  K (mm*px)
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

    report #(.NSYS(NSYS)) u_rep (
        .clk(clk), .rst(rst), .s_busy(w_busy), .s_start(dst_done), .s_v(w_v), .s_a(w_a), .s_shape(o_shape),
        .s_dist(dist_valid ? dist_mm : 20'd0), .s_w(f_w), .s_h(f_h), .s_cx(f_cx), .s_cy(f_cy), .s_cnt(f_n), .sys(fields),
        .req_stat(req_stat), .req_info(sec_tick | cmd_info), .req_boot(req_boot), .req_img(snap_new), .req_wav(wav_done),
        .img_addr(img_addr), .img_data(img_data), .wav_data(wav_data),
        .tx_valid(tx_valid), .tx_data(tx_data), .tx_busy(tx_busy));

    uart_tx #(.DIV(UART_DIV)) u_tx (.clk(clk), .rst(rst), .valid(tx_valid), .data(tx_data),
                                     .busy(tx_busy), .txd(uart_txd));

    // ------------------------------------------------------------------ HDMI 輸出
    wire        ov_we, ov_tgl, ov_ack;
    wire [6:0]  ov_a, ov_n;
    wire [45:0] ov_box;
    wire [54:0] ov_lab;
    wire [1:0]  ov_lv;
    // 從收到新影格到距離、清單都更新完之前不更新標籤，避免新外框配到舊距離
    reg [9:0] ov_wait;
    always @(posedge clk)
        if (rst || res_new || sig_lost || calc) ov_wait <= 10'd1023;
        else if (ov_wait != 10'd0) ov_wait <= ov_wait - 10'd1;

    ovl_prep u_ovl (
        .clk(clk), .rst(rst), .hold(ov_wait != 10'd0),
        .s_start(dst_done), .s_v(w_v), .s_c(w_a[7:6]), .s_p(w_p), .s_same(o_same),
        .s_x0(o_x0), .s_x1(o_x1), .s_y0(o_y0), .s_y1(o_y1), .s_shape(o_shape), .s_dist(dist_mm), .s_dv(dist_valid),
        .ov_we(ov_we), .ov_a(ov_a), .ov_box(ov_box), .ov_lab(ov_lab), .ov_n(ov_n), .ov_lv(ov_lv),
        .ov_tgl(ov_tgl), .ack_tgl(ov_ack));

    (* ASYNC_REG = "TRUE" *) reg [1:0] hrst_s = 2'b11;
    reg [3:0] hrst_sh = 4'hF;
    always @(posedge clk_pix) begin
        hrst_s  <= {hrst_s[0], rst | ~locked_hdmi};
        hrst_sh <= hrst_s[1] ? 4'hF : {hrst_sh[2:0], 1'b0};
    end

    hdmi_out u_hdmi (
        .clk_pix(clk_pix), .clk_ser(clk_ser), .rst_pix(hrst_sh[3]),
        .fb_x(fb_x), .fb_y(fb_y), .fb_rgb(fb_rgb), .fb_line(fb_line), .fb_lcol(fb_lcol), .rect(sw[3]),
        .clk_sys(clk), .ov_we(ov_we), .ov_a(ov_a), .ov_box(ov_box), .ov_lab(ov_lab), .ov_n(ov_n), .ov_lv(ov_lv),
        .ov_tgl(ov_tgl), .ov_ack(ov_ack),
        .swap(~sw[0]), .no_sig(no_sig), .jb(jb));   // 實測: JB1-4 是正端，SW0 = 0 即正確

    // ------------------------------------------------------------------ LED
    assign led = o_any;                          // LED0..3 = 紅 / 綠 / 藍 / 黃

    reg [3:0] pwm = 4'd0;
    always @(posedge clk) pwm <= pwm + 4'd1;
    wire dim    = (pwm == 4'd0);                 // RGB LED 很亮，只開 1/16
    wire cam_ok = init_done && (sccb_err == 8'd0) && (chip_id == 16'h5640);
    wire cam_no = !init_done && (id_tries >= 8'd4);   // 兩種接法都試過兩次還是讀不到
    assign led0_b = dim && !init_done && !cam_no;
    assign led0_g = dim && cam_ok && !no_sig;
    assign led0_r = dim && (cam_no || (init_done && (!cam_ok || no_sig)));
endmodule
