`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// distance_multi : N 個物體的單眼測距 (針孔相機模型)
//
//      距離 D = f_px * W_mm / (w_px - e) = K / (w_px - e)
//
//   w_px : 每個物體的邊長像素數 (輸入 4 bit 小數)，各自做平滑 (8 bit 小數)
//          新的一張佔的比重: 剛出現或剛移動過依序是 1/2、1/4、1/4，之後都是 1/8 (很快到位，靜止後又很穩)
//          連續 MOVE 張都往同一邊差超過 1/32，就是方塊移動了，直接採用新的
//          差超過 1/4 的不平均進去 (單張抓壞的影像不會讓距離跳一下)
//   e    : 邊緣固定偏差 (像素)。色彩門檻會讓輪廓固定多抓或少抓一點，近處影響小，
//          越遠佔的比例越大，所以只校正一點時，離校正點越遠越不準
//   K    : 所有方塊一樣大，共用一個校正常數 (以 k_fx = K*16 儲存)
//          - 預設 K = OBJ_WIDTH_MM * FOCAL_PX
//          - 校正: 把任一方塊放在 CAL_DIST_MM 處按校正 -> 取畫面中最大的物體
//            K = CAL_DIST_MM * (w1 - e)
//          - 第二點 (選用): 再把同一個方塊放到 2 * CAL_DIST_MM 處按第二點校正
//            由 w1 - e = 2 * (w2 - e) 得 e = 2*w2 - w1，再重算 K
//            沒做過第一點、w2 >= w1、或 |e| > w1/4 (放錯位置或抓錯物體) 時不採用
//   每影格依序計算 N 個物體 (一個 32 bit 循序除法器輪流使用)
//   最大物體以另一個循序掃描器求得，不會產生長的組合邏輯路徑
// ---------------------------------------------------------------------------
module distance_multi #(
    parameter integer N            = 12,
    parameter integer CAL_DIST_MM  = 300,
    parameter integer OBJ_WIDTH_MM = 20,
    parameter integer FOCAL_PX     = 554,
    parameter integer EDGE_OFS_X100 = 0,      // e 的預設值 (1/100 像素，可為負)
    parameter integer MOVE         = 4        // 1..4
)(
    input  wire           clk,
    input  wire           rst,
    input  wire           new_res,      // 每影格一次
    input  wire [N-1:0]   valid,
    input  wire [N*15-1:0] meas_px,     // 每個物體 15 bit (像素 * 16)
    input  wire [N-1:0]   fresh,        // 換了物體或形狀: 不和以前的平均
    input  wire           calibrate,    // 第一點 (CAL_DIST_MM)
    input  wire           calibrate2,   // 第二點 (2 * CAL_DIST_MM)
    output reg  [N*20-1:0] dist_mm,     // 每個物體 20 bit
    output reg  [N-1:0]   dist_valid,
    output reg  [31:0]    k_fx,
    output reg  signed [20:0] ofs,      // e (像素 * 256)
    output reg            upd,          // 全部算完 (單一週期脈波)
    output wire           idle
);
    localparam [31:0] K_DEFAULT_FX = OBJ_WIDTH_MM * FOCAL_PX * 16;
    localparam signed [20:0] OFS_DEFAULT = EDGE_OFS_X100 * 256 / 100;

    localparam [2:0] S_IDLE = 3'd0, S_UPD = 3'd1, S_START = 3'd2,
                     S_DIV  = 3'd3, S_OUT = 3'd4, S_NEXT  = 3'd5, S_SEL = 3'd6, S_DIF = 3'd7;

    reg  [19:0] avg [0:N-1];         // 像素 * 256
    reg  [N-1:0] have;
    reg  [2:0]  st;
    reg  [4:0]  ch;
    reg  [5:0]  i;
    reg  [31:0] num, quo;
    reg  [20:0] rem;
    reg  [19:0] den;

    assign idle = (st == S_IDLE) && !new_res;

    // S_SEL 先把第 ch 個物體的量測值與平均值存起來，S_DIF 算差多少 (切短時序路徑)
    reg  [14:0] m;
    reg  [19:0] avg_c;
    reg         v_c, f_c, h_c;
    reg  [1:0]  mc [0:N-1];          // 已經連續幾張往同一邊差超過 1/32
    reg  [N-1:0] md;                 // 往哪一邊 (1 = 變小)
    reg  [1:0]  ac [0:N-1];          // 重新開始之後平均過幾次 (最多記到 3)
    reg  [1:0]  mc_c, ac_c;
    reg         md_c;
    wire [20:0] m16  = {2'd0, m, 4'd0};
    wire [20:0] a_c  = {1'b0, avg_c};
    reg  signed [21:0] step;         // 新的 - 平均
    reg         far, jump;           // 差超過 1/32、1/4
    wire [1:0]  n_c  = (md_c == step[21]) ? mc_c : 2'd0;
    wire        take = !h_c || f_c || (far && n_c == MOVE - 1);
    wire signed [21:0] part = (ac_c == 2'd0) ? step >>> 1 : (ac_c == 2'd3) ? step >>> 3 : step >>> 2;
    wire [20:0] rem_sh = {rem[19:0], num[31]};

    // ---- 校正用: 循序掃描找畫面中最大的物體
    reg  [4:0]  sc;
    reg  [19:0] run_max, amax_r;
    wire [19:0] a_sc = have[sc] ? avg[sc] : 20'd0;
    always @(posedge clk) begin
        if (rst) begin
            sc <= 5'd0; run_max <= 20'd0; amax_r <= 20'd0;
        end else if (sc == N - 1) begin
            amax_r  <= (a_sc > run_max) ? a_sc : run_max;
            run_max <= 20'd0;
            sc      <= 5'd0;
        end else begin
            if (a_sc > run_max) run_max <= a_sc;
            sc <= sc + 5'd1;
        end
    end
    // 校正要求先算好 e 與 w - e，下一個時脈再乘
    reg               cal_p;
    reg  [19:0]       w1;             // 第一點的邊長 (0 = 還沒校正)
    reg  signed [20:0] ofs_p, wk_p;   // 新的 e、第一點的 w1 - e
    wire signed [20:0] max_s = {1'b0, amax_r};
    wire signed [20:0] w1_s  = {1'b0, w1};
    wire signed [21:0] e2    = 2 * max_s - w1_s;
    wire signed [21:0] e_lim = w1_s >>> 2;
    wire              cal2_ok = (w1 != 20'd0) && (amax_r != 20'd0) && (amax_r < w1) &&
                                (e2 <= e_lim) && (e2 >= -e_lim);
    always @(posedge clk) begin
        cal_p <= 1'b0;
        if (rst) begin
            w1 <= 20'd0; ofs_p <= OFS_DEFAULT; wk_p <= 21'sd0;
        end else if (calibrate && amax_r != 20'd0) begin
            cal_p <= 1'b1; w1 <= amax_r; ofs_p <= ofs; wk_p <= max_s - ofs;
        end else if (calibrate2 && cal2_ok) begin
            cal_p <= 1'b1; ofs_p <= e2[20:0]; wk_p <= w1_s - e2[20:0];
        end
    end
    wire signed [21:0] den_s = $signed({2'b00, avg[ch]}) - ofs;    // w - e，至少 1 像素

    integer k;
    always @(posedge clk) begin
        if (rst) begin
            for (k = 0; k < N; k = k + 1) begin avg[k] <= 20'd0; mc[k] <= 2'd0; ac[k] <= 2'd0; end
            have <= {N{1'b0}}; md <= {N{1'b0}}; st <= S_IDLE; ch <= 5'd0; i <= 6'd0;
            num <= 32'd0; quo <= 32'd0; rem <= 21'd0; den <= 20'd1;
            dist_mm <= {N*20{1'b0}}; dist_valid <= {N{1'b0}}; k_fx <= K_DEFAULT_FX; ofs <= OFS_DEFAULT; upd <= 1'b0;
        end else begin
            upd <= 1'b0;

            if (cal_p && wk_p > 21'sd0) begin
                k_fx <= (CAL_DIST_MM * wk_p[19:0]) >> 4;
                ofs  <= ofs_p;
            end

            case (st)
                S_IDLE: if (new_res) begin ch <= 5'd0; st <= S_SEL; end
                S_SEL: begin
                    m     <= meas_px[ch*15 +: 15];
                    avg_c <= avg[ch];
                    v_c   <= valid[ch];
                    f_c   <= fresh[ch];
                    h_c   <= have[ch];
                    mc_c  <= mc[ch]; md_c <= md[ch]; ac_c <= ac[ch];
                    st    <= S_DIF;
                end
                S_DIF: begin
                    step <= $signed({1'b0, m16}) - $signed({1'b0, a_c});
                    far  <= (m16 > a_c + (a_c >> 5)) || (m16 < a_c - (a_c >> 5));
                    jump <= (m16 > a_c + (a_c >> 2)) || (m16 < a_c - (a_c >> 2));
                    st   <= S_UPD;
                end
                S_UPD: begin
                    if (v_c && m != 15'd0) begin
                        if (take) begin avg[ch] <= m16[19:0]; ac[ch] <= 2'd0; mc[ch] <= 2'd0; end
                        else begin
                            mc[ch] <= far ? n_c + 2'd1 : 2'd0;
                            md[ch] <= step[21];
                            if (!jump) begin
                                avg[ch] <= avg_c + part[19:0];
                                if (ac_c != 2'd3) ac[ch] <= ac_c + 2'd1;
                            end
                        end
                        have[ch] <= 1'b1;
                        st <= S_START;
                    end else begin
                        have[ch] <= 1'b0;
                        mc[ch] <= 2'd0;
                        dist_valid[ch] <= 1'b0;
                        st <= S_NEXT;
                    end
                end
                S_START: begin
                    num <= k_fx << 4; den <= (den_s < 22'sd256) ? 20'd256 : den_s[19:0]; quo <= 32'd0; rem <= 21'd0; i <= 6'd31;
                    st  <= S_DIV;
                end
                S_DIV: begin
                    num <= {num[30:0], 1'b0};
                    if (rem_sh >= {1'b0, den}) begin
                        rem <= rem_sh - {1'b0, den};
                        quo <= {quo[30:0], 1'b1};
                    end else begin
                        rem <= rem_sh;
                        quo <= {quo[30:0], 1'b0};
                    end
                    if (i == 6'd0) st <= S_OUT;
                    else i <= i - 6'd1;
                end
                S_OUT: begin
                    dist_mm[ch*20 +: 20] <= (quo > 32'd999999) ? 20'd999999 : quo[19:0];
                    dist_valid[ch] <= 1'b1;
                    st <= S_NEXT;
                end
                S_NEXT: begin
                    if (ch == N - 1) begin upd <= 1'b1; st <= S_IDLE; end
                    else begin ch <= ch + 5'd1; st <= S_SEL; end
                end
                default: st <= S_IDLE;
            endcase
        end
    end
endmodule
