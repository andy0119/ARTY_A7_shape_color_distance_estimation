`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// distance_multi : 所有物體的單眼測距 (針孔相機模型)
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
//   每影格依序計算每個有物體的位置 (一個 32 bit 循序除法器輪流使用，每個約 45 個時脈)
//   p 是正在算的位置，meas_px / fresh 是這個位置的資料 (p 換了 3 個時脈之後要保持不變)
//   平均值和距離放在記憶體裡，busy = 0 時用 rd_p 讀 (下一個時脈有效)
// ---------------------------------------------------------------------------
module distance_multi #(
    parameter integer CAL_DIST_MM  = 300,
    parameter integer OBJ_WIDTH_MM = 20,
    parameter integer FOCAL_PX     = 554,
    parameter integer EDGE_OFS_X100 = 0,      // e 的預設值 (1/100 像素，可為負)
    parameter integer MOVE         = 4        // 1..4
)(
    input  wire           clk,
    input  wire           rst,
    input  wire           new_res,      // 每影格一次
    input  wire [63:0]    valid,        // 物體表的哪些位置有物體
    output reg  [5:0]     p,
    input  wire [14:0]    meas_px,      // 邊長 (像素 * 16)
    input  wire           fresh,        // 換了物體或形狀: 不和以前的平均
    input  wire           calibrate,    // 第一點 (CAL_DIST_MM)
    input  wire           calibrate2,   // 第二點 (2 * CAL_DIST_MM)
    input  wire [5:0]     rd_p,
    output wire [19:0]    dist_mm,
    output wire           dist_valid,
    output reg  [31:0]    k_fx,
    output reg  signed [20:0] ofs,      // e (像素 * 256)
    output reg            upd,          // 全部算完 (單一週期脈波)
    output reg            busy
);
    `include "low64.vh"
    localparam [31:0] K_DEFAULT_FX = OBJ_WIDTH_MM * FOCAL_PX * 16;
    localparam signed [20:0] OFS_DEFAULT = EDGE_OFS_X100 * 256 / 100;

    localparam [3:0] S_IDLE = 4'd0, S_NEXT = 4'd1, S_RD = 4'd2, S_SEL = 4'd3, S_DIF = 4'd4,
                     S_UPD  = 4'd5, S_START = 4'd6, S_DIV = 4'd7, S_OUT = 4'd8;
    reg  [3:0]  st;
    reg  [63:0] left;                // 還沒算的位置
    reg  [1:0]  w;
    reg  [5:0]  i;
    reg  [31:0] num, quo;
    reg  [20:0] rem;
    reg  [19:0] den;

    // 每個位置記住的東西 {have, mc, md, ac, avg}
    //   avg 平均 (像素 * 256)   mc 已經連續幾張往同一邊差超過 1/32   md 往哪一邊 (1 = 變小)
    //   ac  重新開始之後平均過幾次 (最多記到 3)
    (* ram_style = "distributed" *) reg [25:0] mem [0:63];
    (* ram_style = "distributed" *) reg [20:0] res [0:63];           // {有沒有距離, 距離}
    reg  [20:0] res_q;
    assign {dist_valid, dist_mm} = res_q;

    // S_SEL 先把這個物體的量測值與平均值存起來，S_DIF 算差多少 (切短時序路徑)
    reg  [14:0] m;
    reg         f_c, h_c, md_c;
    reg  [1:0]  mc_c, ac_c;
    reg  [19:0] avg_c, avg_n;        // 原來的平均、新的平均
    wire [20:0] m16  = {2'd0, m, 4'd0};
    wire [20:0] a_c  = {1'b0, avg_c};
    reg  signed [21:0] step;         // 新的 - 平均
    reg         far, jump;           // 差超過 1/32、1/4
    wire [1:0]  n_c  = (md_c == step[21]) ? mc_c : 2'd0;
    wire        take = !h_c || f_c || (far && n_c == MOVE - 1);
    wire signed [21:0] part = (ac_c == 2'd0) ? step >>> 1 : (ac_c == 2'd3) ? step >>> 3 : step >>> 2;
    wire [19:0] avg_u = take ? m16[19:0] : jump ? avg_c : avg_c + part[19:0];
    wire [1:0]  ac_u  = take ? 2'd0 : (jump || ac_c == 2'd3) ? ac_c : ac_c + 2'd1;
    wire [1:0]  mc_u  = (take || !far) ? 2'd0 : n_c + 2'd1;
    wire        md_u  = take ? md_c : step[21];
    wire        none  = (m == 15'd0);                                // 認不出形狀，沒有邊長
    wire [20:0] rem_sh = {rem[19:0], num[31]};
    always @(posedge clk) begin
        res_q <= res[rd_p];
        if (st == S_UPD) mem[p] <= none ? 26'd0 : {1'b1, mc_u, md_u, ac_u, avg_u};
        if (st == S_OUT || (st == S_UPD && none)) res[p] <= (st == S_OUT) ? {1'b1, (quo > 32'd999999) ? 20'd999999 : quo[19:0]} : 21'd0;
    end

    // 校正要求先算好 e 與 w - e，下一個時脈再乘
    reg  [19:0]       run_max, amax_r;   // 畫面中最大的物體 (邊長的平均)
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
    wire signed [21:0] den_s = $signed({2'b00, avg_n}) - ofs;    // w - e，至少 1 像素

    always @(posedge clk) begin
        if (rst) begin
            st <= S_IDLE; busy <= 1'b0; left <= 64'd0; p <= 6'd0; w <= 2'd0; i <= 6'd0; run_max <= 20'd0; amax_r <= 20'd0;
            num <= 32'd0; quo <= 32'd0; rem <= 21'd0; den <= 20'd1; k_fx <= K_DEFAULT_FX; ofs <= OFS_DEFAULT; upd <= 1'b0;
        end else begin
            upd <= 1'b0;

            if (cal_p && wk_p > 21'sd0) begin
                k_fx <= (CAL_DIST_MM * wk_p[19:0]) >> 4;
                ofs  <= ofs_p;
            end

            case (st)
                S_IDLE: if (new_res) begin left <= valid; run_max <= 20'd0; busy <= 1'b1; st <= S_NEXT; end
                S_NEXT: if (left == 64'd0) begin amax_r <= run_max; upd <= 1'b1; busy <= 1'b0; st <= S_IDLE; end
                        else begin p <= low64(left); left <= left & (left - 64'd1); w <= 2'd2; st <= S_RD; end
                S_RD:   begin w <= w - 2'd1; if (w == 2'd0) st <= S_SEL; end           // 等 meas_px / fresh
                S_SEL: begin
                    m <= meas_px; f_c <= fresh;
                    {h_c, mc_c, md_c, ac_c, avg_c} <= mem[p];
                    st <= S_DIF;
                end
                S_DIF: begin
                    step <= $signed({1'b0, m16}) - $signed({1'b0, a_c});
                    far  <= (m16 > a_c + (a_c >> 5)) || (m16 < a_c - (a_c >> 5));
                    jump <= (m16 > a_c + (a_c >> 2)) || (m16 < a_c - (a_c >> 2));
                    st   <= S_UPD;
                end
                S_UPD: begin avg_n <= avg_u; st <= none ? S_NEXT : S_START; end
                S_START: begin
                    if (avg_n > run_max) run_max <= avg_n;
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
                S_OUT:   st <= S_NEXT;                                                 // 寫進 res
                default: st <= S_IDLE;
            endcase
        end
    end
endmodule
