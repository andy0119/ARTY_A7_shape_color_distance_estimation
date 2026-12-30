`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// hdmi_out : 640x480 @ 60 Hz DVI/HDMI 輸出 (像素時脈 25.2 MHz，序列 126 MHz DDR)
//
//   畫面 = 640x480 畫面緩衝 + 沿著物體邊緣的四色輪廓線 + 文字標籤 (例如「紅_正方形_距離34.6cm」)
//
//   物體的外框和標籤放在疊圖記憶體 (格式見 ovl_prep)。畫面在掃第 n 列時，先把第 n+1 列的標籤和
//   「哪些點在某個顏色的物體附近」畫進列緩衝，一次 16 點，一個物體接一個物體，下一列再照著顯示。
//   所以物體再多，電路也一樣大。兩個列緩衝輪流用，顯示過的順便清掉
//
//   MUSE LAB PMOD-HDMI v1.1 的差動對是「上下兩排同一行」(JB1/JB7, JB2/JB8 ...)，
//   與 Arty JB 的 FPGA 差動對 (JB1/JB2 ...) 不同，所以每條 TMDS 線用兩支單端腳
//   輸出互補訊號 (P = 資料, N = 反相)。
//   jb[0..3] = JB1..JB4, jb[4..7] = JB7..JB10，swap = 0 時:
//     JB1 D2-  JB2 D1-  JB3 D0-  JB4 CLK-
//     JB7 D2+  JB8 D1+  JB9 D0+  JB10 CLK+
//   swap = 1 時正負端對調。實測 Arty + MUSE LAB PMOD-HDMI 需要 swap = 1
//   (JB1-4 為正端)，top.v 以 ~SW0 接入，所以 SW0 放下即可
// ---------------------------------------------------------------------------
module hdmi_out (
    input  wire             clk_pix,
    input  wire             clk_ser,       // 5 x clk_pix，同一個 PLL
    input  wire             rst_pix,
    output wire [9:0]       fb_x,          // 畫面緩衝座標
    output wire [9:0]       fb_y,
    input  wire [23:0]      fb_rgb,        // fb_x / fb_y 之後 2 個時脈
    input  wire             fb_line,       // 這點在輪廓線上 (與 fb_rgb 同時)
    input  wire [1:0]       fb_lcol,       // 輪廓線的顏色 (0..3)
    input  wire             rect,          // 非同步，1 = 不畫輪廓線，改畫長方形外框
    // 疊圖記憶體的寫入端 (系統時脈域)，寫畫面沒在用的那一份
    input  wire             clk_sys,
    input  wire             ov_we,
    input  wire [6:0]       ov_a,          // {哪一份, 第幾個物體}
    input  wire [45:0]      ov_box,
    input  wire [54:0]      ov_lab,
    input  wire [6:0]       ov_n,          // 幾個物體 (ov_tgl 反相之後保持不變，直到收到 ack)
    input  wire [1:0]       ov_lv,         // 標籤的寫法
    input  wire             ov_tgl,        // 系統域 toggle (未同步)
    output reg              ov_ack,
    input  wire             swap,          // 非同步
    input  wire             no_sig,        // 非同步，1 = 相機沒有影像，畫面填深藍色
    output wire [7:0]       jb
);
    // ---------------------------------------------------------------- 時序
    localparam integer H_VIS = 640, H_FP = 16, H_SYNC = 96, H_TOT = 800;
    localparam integer V_VIS = 480, V_FP = 10, V_SYNC = 2,  V_TOT = 525;

    reg [9:0] hc, vc;
    always @(posedge clk_pix) begin
        if (rst_pix) begin
            hc <= 10'd0; vc <= 10'd0;
        end else if (hc == H_TOT - 1) begin
            hc <= 10'd0;
            vc <= (vc == V_TOT - 1) ? 10'd0 : vc + 10'd1;
        end else hc <= hc + 10'd1;
    end

    wire de0 = (hc < H_VIS) && (vc < V_VIS);
    wire hs0 = ~((hc >= H_VIS + H_FP) && (hc < H_VIS + H_FP + H_SYNC));   // 負極性
    wire vs0 = ~((vc >= V_VIS + V_FP) && (vc < V_VIS + V_FP + V_SYNC));

    assign fb_x = hc;
    assign fb_y = vc;

    // ---------------------------------------------------------------- 疊圖記憶體 (垂直遮沒時換一份)
    (* ram_style = "distributed" *) reg [45:0] box_ram [0:127];
    (* ram_style = "distributed" *) reg [54:0] lab_ram [0:127];
    always @(posedge clk_sys) if (ov_we) begin box_ram[ov_a] <= ov_box; lab_ram[ov_a] <= ov_lab; end
    (* ASYNC_REG = "TRUE" *) reg [2:0] tg_s = 3'b000;
    reg [6:0] n_obj;
    reg [1:0] lv;
    always @(posedge clk_pix) begin
        tg_s <= {tg_s[1:0], ov_tgl};
        if (rst_pix) begin
            ov_ack <= 1'b0; n_obj <= 7'd0; lv <= 2'd0;
        end else if (tg_s[2] != ov_ack && vc == V_VIS && hc == 10'd0) begin
            // 位準比較 (不是邊緣偵測)，重置期間送來的資料也不會漏掉。ov_ack 同時是「正在用哪一份」
            ov_ack <= tg_s[2]; n_obj <= ov_n; lv <= ov_lv;
        end
    end

    // ---------------------------------------------------------------- 8x8 字型
    function [7:0] font(input [7:0] ch, input [2:0] r);
        reg [63:0] g;
        begin
            case (ch)
                "0": g = 64'h3C666E7666663C00;
                "1": g = 64'h1838181818187E00;
                "2": g = 64'h3C66060C30607E00;
                "3": g = 64'h3C66061C06663C00;
                "4": g = 64'h0C1C3C6C7E0C0C00;
                "5": g = 64'h7E607C0606663C00;
                "6": g = 64'h3C66607C66663C00;
                "7": g = 64'h7E660C1818181800;
                "8": g = 64'h3C66663C66663C00;
                "9": g = 64'h3C66663E06663C00;
                "S": g = 64'h3C66603C06663C00;
                "R": g = 64'h7C66667C786C6600;
                "C": g = 64'h3C66606060663C00;
                "T": g = 64'h7E18181818181800;
                "?": g = 64'h3C66060C18001800;
                "-": g = 64'h0000007E00000000;
                "_": g = 64'h00000000000000FF;
                ".": g = 64'h0000000000181800;
                "c": g = 64'h00003C6060603C00;
                "m": g = 64'h0000667F7F6B6300;
                default: g = 64'h0;
            endcase
            font = g[(7 - r)*8 +: 8];
        end
    endfunction

    `include "cjk_font.vh"

    // 一格 16x16 的第 r 列 (bit15 = 最左邊): ASCII 用 8x8 放大 2 倍，0x80 以上用中文字型
    function [15:0] cell_row(input [7:0] ch, input [3:0] r);
        reg [7:0] f;
        begin
            f = font(ch, r[3:1]);
            cell_row = ch[7] ? cjk_row(ch[3:0], r) : {{2{f[7]}}, {2{f[6]}}, {2{f[5]}}, {2{f[4]}}, {2{f[3]}}, {2{f[2]}}, {2{f[1]}}, {2{f[0]}}};
        end
    endfunction

    // ---------------------------------------------------------------- 列緩衝: 每列 40 個字組，每組 16 點
    //   lb  標籤 {每點的顏色 2 bit * 16, 亮點 16, 有標籤 16}
    //   nb  四種顏色各 16 點: 在這種顏色的物體附近 (rect = 1 時: 在這種顏色的長方形外框上)
    //   bs = 正在顯示哪一個，另一個用來畫下一列
    reg        bs, rc_r, rc_d;                                   // rc_r / rc_d: 正在畫的、正在顯示的這一列是不是長方形外框
    (* ASYNC_REG = "TRUE" *) reg [1:0] rc_s = 2'b00;
    wire       eol = (hc == H_TOT - 1);
    wire [9:0] nl  = (vc == V_TOT - 1) ? 10'd0 : vc + 10'd1;     // 要先畫好的那一列
    wire       run = (nl < V_VIS) && (hc < H_TOT - 4);
    always @(posedge clk_pix) begin
        rc_s <= {rc_s[0], rect};
        if (rst_pix) begin bs <= 1'b0; rc_r <= 1'b0; rc_d <= 1'b0; end
        else if (eol) begin bs <= ~bs; rc_r <= rc_s[1]; rc_d <= rc_r; end
    end

    // ---- 畫標籤: 看第 lk 個物體的標籤有沒有經過這一列，有的話一格一格畫
    reg  [6:0]  lk;
    reg  [4:0]  lt;                                              // 第幾格 (多一格: 標籤不一定對齊字組，最後一格會跨到下一組)
    reg         ld;                                              // 正在畫
    reg  [15:0] l_row, l_on;                                     // 前一格的點
    wire [54:0] le = lab_ram[{ov_ack, lk[5:0]}];
    wire [4:0]  l_nc = le[54:50];
    wire [1:0]  l_c  = le[49:48];
    wire [2:0]  l_sh = le[47:45];
    wire        l_dv = le[44];
    wire [1:0]  l_nz = le[43:42];
    wire [19:0] l_d  = le[41:22];
    wire [10:0] l_y  = le[21:11], l_x = le[10:0];
    wire [10:0] l_dy = {1'b0, nl} - l_y;
    wire        l_in = (l_dy[10:4] == 7'd0);
    // 第 lt 格是什麼字 (中文字編號見 tools/gen_cjk_font.py: 0 紅 1 綠 2 藍 3 黃 4 正 5 方 6 形 7 長 8 圓 9 三 10 角 11 未 12 知 13 距 14 離)
    function [23:0] shape_cjk(input [2:0] s);
        case (s)
            3'd0: shape_cjk = {8'h86, 8'h85, 8'h84};             // 正方形 (最低位元組是第一格)
            3'd1: shape_cjk = {8'h86, 8'h85, 8'h87};             // 長方形
            3'd2: shape_cjk = {"_",   8'h86, 8'h88};             // 圓形
            3'd3: shape_cjk = {8'h86, 8'h8A, 8'h89};             // 三角形
            default: shape_cjk = {"_", 8'h8C, 8'h8B};            // 未知
        endcase
    endfunction
    wire        l_two = (l_sh == 3'd2) || (l_sh == 3'd4);
    wire [23:0] l_s3  = shape_cjk(l_sh);
    wire [4:0]  l_u   = lt - (l_two ? 5'd4 : 5'd5);              // 形狀後面的第幾格
    wire [3:0]  l_di  = ((lv == 2'd0) ? l_u[3:0] - 4'd3 : lt[3:0] - 4'd1) + {2'd0, l_nz};      // 距離的第幾個字，跳過前面的 0
    reg  [7:0]  l_dc, l_ch;
    always @(*) begin
        case (l_di)                                              // 1234.5cm，只寫到公分時沒有後面的
            4'd0: l_dc = {4'h3, l_d[19:16]};  4'd1: l_dc = {4'h3, l_d[15:12]};
            4'd2: l_dc = {4'h3, l_d[11:8]};   4'd3: l_dc = {4'h3, l_d[7:4]};
            4'd4: l_dc = ".";                 4'd5: l_dc = {4'h3, l_d[3:0]};
            4'd6: l_dc = "c";                 default: l_dc = "m";
        endcase
        if (lt >= l_nc) l_ch = " ";
        else if (lv != 2'd0) l_ch = (lt != 5'd0) ? l_dc : (l_sh == 3'd0) ? 8'h85 : (l_sh == 3'd1) ? 8'h87 :      // 方 長
                                    (l_sh == 3'd2) ? 8'h88 : (l_sh == 3'd3) ? 8'h8A : "?";                       // 圓 角
        else if (lt == 5'd0) l_ch = {6'b1000_00, l_c};
        else if (lt == 5'd1) l_ch = "_";
        else if (lt < 5'd5 && !(l_two && lt == 5'd4)) l_ch = (lt == 5'd2) ? l_s3[7:0] : (lt == 5'd3) ? l_s3[15:8] : l_s3[23:16];
        else l_ch = (l_u == 5'd0) ? "_" : (l_u == 5'd1) ? 8'h8D : (l_u == 5'd2) ? 8'h8E : l_dc;                  // _距離
    end
    wire [15:0] l_now = cell_row(l_ch, l_dy[3:0]);
    wire [15:0] l_occ = (l_ch == " ") ? 16'h0000 : 16'hFFFF;     // 空白格透明
    wire [31:0] l_w32 = {l_row, l_now} >> l_x[3:0], l_o32 = {l_on, l_occ} >> l_x[3:0];
    wire [6:0]  l_wa  = l_x[10:4] + {2'd0, lt};
    wire        l_we  = run && ld && (l_wa < 7'd40);
    always @(posedge clk_pix) begin
        if (rst_pix || eol) begin lk <= 7'd0; ld <= 1'b0; lt <= 5'd0; l_row <= 16'd0; l_on <= 16'd0; end
        else if (run && lk < n_obj) begin
            if (!ld) begin
                lt <= 5'd0; l_row <= 16'd0; l_on <= 16'd0;
                if (l_in) ld <= 1'b1; else lk <= lk + 7'd1;
            end else begin
                lt <= lt + 5'd1; l_row <= l_now; l_on <= l_occ;
                if (lt == l_nc) begin ld <= 1'b0; lk <= lk + 7'd1; end
            end
        end
    end

    // ---- 畫「物體附近」: 輪廓線只畫在物體外框往外 8 點以內 (移動中的物體，線會比外框先更新)
    localparam [10:0] NEAR = 11'd8;
    reg  [6:0]  nk;
    reg  [6:0]  nw;                                              // 第幾個字組
    reg         nd, nf;                                          // 正在畫、第一個字組
    wire [45:0] ne = box_ram[{ov_ack, nk[5:0]}];
    wire [1:0]  n_c  = ne[45:44];
    wire [10:0] n_y1 = ne[43:33], n_y0 = ne[32:22], n_x1 = ne[21:11], n_x0 = ne[10:0], n_v = {1'b0, nl};
    wire        n_in = rc_r ? (n_v >= n_y0 && n_v <= n_y1) : (n_v + NEAR >= n_y0 && n_v <= n_y1 + NEAR);
    wire        n_ey = (n_v == n_y0) || (n_v == n_y0 + 11'd1) || (n_v == n_y1) || (n_v == n_y1 - 11'd1);
    wire [10:0] n_lo = rc_r ? n_x0 : (n_x0 < NEAR) ? 11'd0 : n_x0 - NEAR;
    wire [10:0] n_hi = rc_r ? n_x1 : n_x1 + NEAR;
    wire [10:0] n_l2 = n_x0 + 11'd2, n_h2 = n_x1 - 11'd2;        // 長方形外框 2 點寬，裡面是空的
    function [15:0] from_px(input [6:0] wd, input [10:0] a);     // 這個字組裡 x >= a 的點
        from_px = (wd > a[10:4]) ? 16'hFFFF : (wd == a[10:4]) ? 16'hFFFF >> a[3:0] : 16'h0000;
    endfunction
    function [15:0] to_px(input [6:0] wd, input [10:0] a);       // x <= a 的點
        to_px = (wd < a[10:4]) ? 16'hFFFF : (wd == a[10:4]) ? ~(16'h7FFF >> a[3:0]) : 16'h0000;
    endfunction
    wire [15:0] n_all = from_px(nw, n_lo) & to_px(nw, n_hi);
    wire [15:0] n_px  = (rc_r && !n_ey) ? n_all & ~(from_px(nw, n_l2) & to_px(nw, n_h2)) : n_all;
    wire        n_we  = run && nd && (nw < 7'd40);
    always @(posedge clk_pix) begin
        if (rst_pix || eol) begin nk <= 7'd0; nd <= 1'b0; nw <= 7'd0; end
        else if (run && nk < n_obj) begin
            if (!nd) begin
                nw <= n_lo[10:4];
                if (n_in) nd <= 1'b1; else nk <= nk + 7'd1;
            end else begin
                nw <= nw + 7'd1;
                if (nw >= n_hi[10:4] || nw >= 7'd39) begin nd <= 1'b0; nk <= nk + 7'd1; end
            end
        end
    end

    // ---- 兩個列緩衝。顯示: 每個時脈看一點，看完一個字組就清掉；畫: 讀出來、疊上去、寫回去
    reg         de1, hs1, vs1, de2, hs2, vs2;
    reg  [9:0]  hc1;
    reg         lbl2, bit2;
    reg  [1:0]  col2;
    reg  [3:0]  near2;
    wire        clr = de1 && (hc1[3:0] == 4'd15);
    wire [63:0] lq [0:1], nq [0:1];
    wire [15:0] l_new = l_o32[15:0] & ~lq[~bs][15:0];            // 先畫的在上面
    wire [31:0] l_col;
    genvar g;
    generate
        for (g = 0; g < 16; g = g + 1) begin : g_col
            assign l_col[g*2 +: 2] = l_new[g] ? l_c : lq[~bs][32 + g*2 +: 2];
        end
        for (g = 0; g < 2; g = g + 1) begin : g_lb
            (* ram_style = "distributed" *) reg [63:0] lb [0:63];
            (* ram_style = "distributed" *) reg [63:0] nb [0:63];
            wire       show = (bs == g);
            wire [5:0] la = show ? hc1[9:4] : l_wa[5:0], na = show ? hc1[9:4] : nw[5:0];
            assign lq[g] = lb[la];
            assign nq[g] = nb[na];
            always @(posedge clk_pix) begin
                if (show ? clr : l_we) lb[la] <= show ? 64'd0 : {l_col, (lq[g][31:16] & ~l_new) | (l_w32[15:0] & l_new), lq[g][15:0] | l_o32[15:0]};
                if (show ? clr : n_we) nb[na] <= show ? 64'd0 : nq[g] | ({48'd0, n_px} << {n_c, 4'd0});
            end
        end
    endgenerate
    wire [3:0]  px1 = 4'd15 - hc1[3:0];
    always @(posedge clk_pix) begin
        hc1 <= hc;
        lbl2 <= lq[bs][{2'b00, px1}]; bit2 <= lq[bs][{2'b01, px1}]; col2 <= lq[bs][{1'b1, px1, 1'b0} +: 2];
        near2 <= {nq[bs][{2'd3, px1}], nq[bs][{2'd2, px1}], nq[bs][{2'd1, px1}], nq[bs][{2'd0, px1}]};
        de1 <= de0; hs1 <= hs0; vs1 <= vs0;
        de2 <= de1; hs2 <= hs1; vs2 <= vs1;
    end

    // ---------------------------------------------------------------- 第 3 級: 顏色選擇
    function [23:0] ocol(input [1:0] k);
        case (k)
            2'd0: ocol = 24'hFF2020;   // 紅
            2'd1: ocol = 24'h20FF20;   // 綠
            2'd2: ocol = 24'h2080FF;   // 藍
            default: ocol = 24'hFFFF00;   // 黃
        endcase
    endfunction

    reg [23:0] rgb3;
    reg        de3, hs3, vs3;
    (* ASYNC_REG = "TRUE" *) reg [1:0] ns_s = 2'b00;
    always @(posedge clk_pix) ns_s <= {ns_s[0], no_sig};
    wire [23:0] vid = ns_s[1] ? 24'h000060 : fb_rgb;
    wire [1:0]  rcol = near2[0] ? 2'd0 : near2[1] ? 2'd1 : near2[2] ? 2'd2 : 2'd3;
    wire [23:0] pix  = lbl2 ? (bit2 ? ocol(col2) : 24'h000000) :
                       rc_d ? ((|near2) ? ocol(rcol) : vid) :
                       (fb_line && near2[fb_lcol]) ? ocol(fb_lcol) : vid;
    always @(posedge clk_pix) begin
        rgb3 <= de2 ? pix : 24'h000000;
        de3 <= de2; hs3 <= hs2; vs3 <= vs2;
    end

    // ---------------------------------------------------------------- TMDS 編碼
    wire [9:0] sym0, sym1, sym2;
    tmds_enc u_b (.clk(clk_pix), .d(rgb3[7:0]),   .c({vs3, hs3}), .de(de3), .q(sym0));
    tmds_enc u_g (.clk(clk_pix), .d(rgb3[15:8]),  .c(2'b00),      .de(de3), .q(sym1));
    tmds_enc u_r (.clk(clk_pix), .d(rgb3[23:16]), .c(2'b00),      .de(de3), .q(sym2));

    // ---------------------------------------------------------------- 10:1 序列化 (126 MHz, 每時脈 2 bit)
    (* ASYNC_REG = "TRUE" *) reg [1:0] sw_s = 2'b00;
    reg [2:0] ph = 3'd0;
    reg [9:0] sh0, sh1, sh2, shc;
    always @(posedge clk_ser) begin
        sw_s <= {sw_s[0], swap};
        ph   <= (ph == 3'd4) ? 3'd0 : ph + 3'd1;
        if (ph == 3'd4) begin
            sh0 <= sym0; sh1 <= sym1; sh2 <= sym2; shc <= 10'b0000011111;
        end else begin
            sh0 <= sh0 >> 2; sh1 <= sh1 >> 2; sh2 <= sh2 >> 2; shc <= shc >> 2;
        end
    end

    // ch: 0 = D0, 1 = D1, 2 = D2, 3 = CLK
    wire [1:0] tb [0:3];
    assign tb[0] = sh0[1:0];
    assign tb[1] = sh1[1:0];
    assign tb[2] = sh2[1:0];
    assign tb[3] = shc[1:0];

    // 各通道在 jb 上的位置 (swap = 0): N 端 / P 端
    localparam [11:0] N_IDX = {3'd3, 3'd0, 3'd1, 3'd2};   // ch3..ch0 -> jb 索引
    localparam [11:0] P_IDX = {3'd7, 3'd4, 3'd5, 3'd6};

    wire [7:0] q;
    generate
        for (g = 0; g < 4; g = g + 1) begin : g_ser
            wire s = sw_s[1];
            ODDR #(.DDR_CLK_EDGE("SAME_EDGE"), .INIT(1'b0), .SRTYPE("SYNC")) u_p (
                .Q(q[P_IDX[g*3 +: 3]]), .C(clk_ser), .CE(1'b1),
                .D1(tb[g][0] ^ s), .D2(tb[g][1] ^ s), .R(1'b0), .S(1'b0));
            ODDR #(.DDR_CLK_EDGE("SAME_EDGE"), .INIT(1'b1), .SRTYPE("SYNC")) u_n (
                .Q(q[N_IDX[g*3 +: 3]]), .C(clk_ser), .CE(1'b1),
                .D1(~tb[g][0] ^ s), .D2(~tb[g][1] ^ s), .R(1'b0), .S(1'b0));
        end
    endgenerate
    assign jb = q;
endmodule
