`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// tb_fb : 640x480 畫面緩衝與輪廓線 (hdmi_fb + outline)
//   寫一整張，再照 HDMI 的掃描順序 (800x525) 讀回，每一點都比對。共兩張:
//     第 1 張: 像素間隔與相機相同 (每 2 個 PCLK 一點)，SW3 = 0
//     第 2 張: 物體換位置、每個 PCLK 一點、SW3 = 1 (確認沒有殘留上一張的線、洋紅色標示正確)
//   影像 (每 16x16 一種圖樣):
//     0 每點獨立的隨機黑白  -> 必須完全相同 (證明真的是 640x480，且位址沒有重疊)
//     1 每 2x2 一種隨機顏色 -> 必須完全相同 (轉換可逆)
//     2 每點差一階的漸層    -> 誤差 <= 8/255 (RGB565 一階就是 8)
//     3 紅 / 白交界在奇數點 -> 除了交界那 2x2，其他必須完全相同 (顏色不會往外暈開)
//   輪廓線: 用整列的位元運算重算一次「7x7 有 20 點以上，再往外 2 點」，與硬體逐點比對
//     物體有圓形 (四成的點沒認出來)、轉斜的長方形、不同色相鄰的方塊、貼著四個邊的方塊，
//     背景有 2% 的雜點
// ---------------------------------------------------------------------------
module tb_fb;
    parameter integer ROWS = 480;                       // 只測前幾列時改小 (偶數)
    reg pclk = 0, prun = 1; always #17.857 if (prun) pclk = ~pclk;
    reg cpix = 0, crun = 0; always #20     if (crun) cpix = ~cpix;
    reg v = 0, ovl = 0;
    reg  [3:0]  m = 0;
    reg  [15:0] p = 0;
    reg  [10:0] x = 0, y = 0;
    reg  [9:0]  hc = 0, vc = 10'd518;
    wire [23:0] q;
    wire        ln;
    wire [1:0]  lc;
    hdmi_fb dut (.pclk(pclk), .s1_valid(v), .s1_pix(p), .s1_x(x), .s1_y(y), .s1_match(m), .overlay(ovl),
                 .clk_pix(cpix), .rd_x(hc), .rd_y(vc), .rd_rgb(q), .rd_line(ln), .rd_lcol(lc));

    // ---------------------------------------------------------------- 影像與物體
    integer fr = 0;                                     // 第幾張
    function [31:0] hash(input integer a, input integer b);
        reg [31:0] h;
        begin h = a * 32'd73856093 ^ b * 32'd19349663; h = (h ^ (h >> 13)) * 32'd1274126177; hash = h ^ (h >> 16); end
    endfunction
    function [1:0] kind(input integer a, input integer b); kind = (a / 16 + b / 16 * 3) % 4; endfunction
    function [15:0] pat(input integer a, input integer b);
        reg [31:0] h; reg [4:0] i, j;
        begin
            i = a % 16; j = b % 16;
            case (kind(a, b))
                0: begin h = hash(a + fr, b); pat = {16{h[3]}}; end
                1: begin h = hash(a / 2, b / 2 + 1000 + fr); pat = h[15:0]; end
                2: pat = {5'd8 + i, {1'b0, i} + {1'b0, j} + 6'd10, 5'd28 - j};
                default: pat = (i < 7) ? 16'hF800 : 16'hFFFF;
            endcase
        end
    endfunction
    function [3:0] obj(input integer a, input integer b);
        reg [31:0] h; integer u, w, s;
        begin
            h = hash(a + 7, b + 3000 + fr); s = fr * 37;                        // 第 2 張全部往右移 37
            u = (a - 300 - s) * 87 + (b - 120) * 50; w = (b - 120) * 87 - (a - 300 - s) * 50;      // 轉 30 度 (x100)
            obj = 4'd0;
            if ((a - 120 - s) * (a - 120 - s) + (b - 110) * (b - 110) <= 1600) obj = (h[7:0] < 102) ? 4'd0 : 4'd1;
            if (u >= -4500 && u < 4500 && w >= -2000 && w < 2000) obj = 4'd2;
            if (a >= 400 + s && a < 450 + s && b >= 80 && b < 130) obj = 4'd4;  // 藍黃相鄰
            if (a >= 450 + s && a < 500 + s && b >= 80 && b < 130) obj = 4'd8;
            if (fr == 0 && a < 31 && b >= 300 && b < 350)   obj = 4'd1;         // 貼著左、上、下、右邊
            if (fr == 0 && a >= 200 && a < 240 && b < 26)   obj = 4'd2;
            if (fr == 0 && a >= 300 && a < 350 && b >= 440) obj = 4'd4;
            if (fr == 0 && a >= 600 && b >= 250 && b < 300) obj = 4'd8;
            if (h[15:8] < 5) obj = 4'd1 << h[17:16];                            // 雜點
        end
    endfunction

    // ---------------------------------------------------------------- 輪廓線的期望值
    localparam integer PW = 660;                        // 每列一個向量，位元 = x + 8
    reg [3:0]    mm [0:307199];
    reg [79:0]   sat_i [0:481*641-1];                   // 四色的累積和 (每色 20 bit)
    reg [PW-1:0] F  [0:3][0:499];                       // 平滑結果，列索引 = y + 8
    reg [PW-1:0] E  [0:3][0:479];
    reg [1:0]    bc [0:19199];                          // 每 4x4 位址一個顏色，後寫的蓋掉先寫的
    function [79:0] win(input integer a, input integer b);          // 7x7 的四色點數
        integer x0, x1, y0, y1;
        begin
            x0 = a < 3 ? 0 : a - 3; x1 = a + 4 > 640 ? 640 : a + 4; y0 = b < 3 ? 0 : b - 3; y1 = b + 4 > ROWS ? ROWS : b + 4;
            win = sat_i[y1*641 + x1] - sat_i[y0*641 + x1] - sat_i[y1*641 + x0] + sat_i[y0*641 + x0];
        end
    endfunction
    function [PW-1:0] w3(input [PW-1:0] r); w3 = r | (r << 1) | (r >> 1); endfunction
    function [PW-1:0] w5(input [PW-1:0] r); w5 = w3(r) | (r << 2) | (r >> 2); endfunction
    integer i, j, c, k;
    reg [79:0] row, t;
    task expect_lines;
        begin
            for (i = 0; i <= 640; i = i + 1) sat_i[i] = 0;
            for (j = 0; j < ROWS; j = j + 1) begin
                row = 0; sat_i[(j+1)*641] = 0;
                for (i = 0; i < 640; i = i + 1) begin
                    mm[j*640 + i] = obj(i, j); t = 0;
                    for (c = 0; c < 4; c = c + 1) t[c*20] = mm[j*640 + i][c];
                    row = row + t; sat_i[(j+1)*641 + i + 1] = sat_i[j*641 + i + 1] + row;
                end
            end
            for (c = 0; c < 4; c = c + 1) for (j = 0; j < 500; j = j + 1) F[c][j] = 0;
            for (j = -3; j < ROWS - 3; j = j + 1) for (i = -3; i < 637; i = i + 1) begin
                t = win(i, j);
                for (c = 0; c < 4; c = c + 1) F[c][j+8][i+8] = (t[c*20 +: 20] >= 20);
            end
            for (c = 0; c < 4; c = c + 1) for (j = 0; j < 480; j = j + 1)
                E[c][j] = (j > ROWS - 6) ? {PW{1'b0}} :
                    (w3(F[c][j+6]) | w5(F[c][j+7]) | w5(F[c][j+8]) | w5(F[c][j+9]) | w3(F[c][j+10])) & ~F[c][j+8];
            for (j = 0; j < ROWS - 5; j = j + 1) for (i = 0; i < 635; i = i + 1)
                if (E[0][j][i+8] | E[1][j][i+8] | E[2][j][i+8] | E[3][j][i+8])
                    bc[(j+5)/4*160 + (i+5)/4] = E[0][j][i+8] ? 0 : E[1][j][i+8] ? 1 : E[2][j][i+8] ? 2 : 3;
        end
    endtask

    // ---------------------------------------------------------------- 比對
    function [23:0] x888(input [15:0] a); x888 = {a[15:11], a[15:13], a[10:5], a[10:9], a[4:0], a[4:2]}; endfunction
    function integer ad(input [7:0] a, input [7:0] b); ad = a > b ? a - b : b - a; endfunction
    function integer err(input [23:0] a, input [23:0] b);
        begin err = ad(a[7:0], b[7:0]); if (ad(a[15:8], b[15:8]) > err) err = ad(a[15:8], b[15:8]);
              if (ad(a[23:16], b[23:16]) > err) err = ad(a[23:16], b[23:16]); end
    endfunction
    integer errors = 0, n, e, bad [0:3], mxe, unk, lbad, cbad, lcnt [0:3], mg, mgbad, X, Y, kk;
    reg [9:0] h1, h2, v1, v2;
    reg [3:0] any4;
    reg       wl;
    always @(posedge cpix) begin
        if (hc == 10'd799) begin hc <= 10'd0; vc <= (vc == 10'd524) ? 10'd0 : vc + 10'd1; end else hc <= hc + 10'd1;
        h1 <= hc; v1 <= vc; h2 <= h1; v2 <= v1;
    end
    // 座標給出去後 2 個時脈 (h2, v2) 的輸出
    always @(negedge cpix) if (crun && h2 < 640 && v2 < ROWS) begin
        X = h2; Y = v2; n = n + 1; kk = kind(X, Y);
        if (^q === 1'bx || ln === 1'bx) unk = unk + 1;
        // 影像。SW3 = 1 時，2x2 四點都被認出來的要變洋紅，都沒有的不變 (部分認出來的不比)
        k = (Y / 2 * 2) * 640 + X / 2 * 2;
        any4 = {|mm[k], |mm[k+1], |mm[k+640], |mm[k+641]};
        if (ovl && any4 == 4'hF) begin mg = mg + 1; if (q !== 24'hFF00FF) mgbad = mgbad + 1; end
        else if ((!ovl || any4 == 4'h0) && !(kk == 3 && (X % 16 == 6 || X % 16 == 7))) begin
            e = err(q, x888(pat(X, Y)));
            if (kk == 2) begin if (e > mxe) mxe = e; end
            else if (e != 0) bad[kk] = bad[kk] + 1;
        end
        // 輪廓線
        wl = (X < 635) && (E[0][Y][X+8] | E[1][Y][X+8] | E[2][Y][X+8] | E[3][Y][X+8]);
        if (ln !== wl) lbad = lbad + 1;
        else if (wl) begin
            lcnt[lc] = lcnt[lc] + 1;
            if (lc !== bc[(Y+5)/4*160 + (X+5)/4]) cbad = cbad + 1;
        end
    end

    task chk(input [255:0] name, input integer got, input integer lo, input integer hi);
        if (^got === 1'bx || got < lo || got > hi) begin errors = errors + 1; $display("FAIL %0s: got %0d, expected %0d..%0d", name, got, lo, hi); end
        else $display("ok   %0s = %0d", name, got);
    endtask
    task put(input integer a, input integer b, input [15:0] d, input [3:0] mk);
        begin
            @(negedge pclk) begin v = 1; x = a; y = b; p = d; m = mk; end
            if (fr == 0) @(negedge pclk) v = 0;
        end
    endtask

    integer a, b;
    initial begin
        for (fr = 0; fr < 2; fr = fr + 1) begin
            $display("---- picture %0d ----", fr + 1);
            ovl = fr; expect_lines; repeat (4) @(negedge pclk);
            for (b = 0; b < ROWS; b = b + 1) begin
                for (a = 0; a < 640; a = a + 1) put(a, b, pat(a, b), mm[b*640 + a]);
                put(640, b, 16'h07E0, 4'hF); put(641, b, 16'h07E0, 4'hF);       // 畫面外的點必須被忽略
            end
            if (ROWS == 480) for (a = 0; a < 640; a = a + 1) put(a, 480 + a % 2, 16'h07E0, 4'hF);
            @(negedge pclk) v = 0; repeat (8) @(negedge pclk);
            n = 0; mxe = 0; unk = 0; lbad = 0; cbad = 0; mg = 0; mgbad = 0;
            for (c = 0; c < 4; c = c + 1) begin bad[c] = 0; lcnt[c] = 0; end
            prun = 0; hc = 0; vc = 518; h2 = 700; h1 = 700; crun = 1;           // 從垂直遮沒開始掃一整張
            wait (vc == ROWS % 525 && hc == 10); @(posedge cpix) crun = 0; prun = 1;
            chk("pixels compared", n, 640 * ROWS, 640 * ROWS);
            chk("unknown outputs", unk, 0, 0);
            chk("random black/white: wrong", bad[0], 0, 0);
            chk("random 2x2 colours: wrong", bad[1], 0, 0);
            chk("gradient: max error (/255)", mxe, 0, 8);
            chk("red/white edge: wrong", bad[3], 0, 0);
            if (fr == 1) begin chk("SW3 magenta pixels", mg, 100, 307200); chk("SW3 magenta: wrong", mgbad, 0, 0); end
            chk("outline: wrong pixels", lbad, 0, 0);
            chk("outline: wrong colours", cbad, 0, 0);
            if (ROWS == 480) for (c = 0; c < 4; c = c + 1) chk("outline pixels of one colour", lcnt[c], 200, 3000);
        end
        if (errors == 0) $display("PASS"); else $display("FAILED with %0d errors", errors);
        $finish;
    end
endmodule
