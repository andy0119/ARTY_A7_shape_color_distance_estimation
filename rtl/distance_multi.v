`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// distance_multi : N 個物體的單眼測距 (針孔相機模型)
//
//      距離 D = f_px * W_mm / w_px = K / w_px
//
//   w_px : 每個物體的寬度 (或高度) 像素數，各自做 1/4 指數平滑 (4 bit 小數)
//   K    : 所有方塊一樣大，共用一個校正常數 (以 k_fx = K*16 儲存)
//          - 預設 K = OBJ_WIDTH_MM * FOCAL_PX
//          - 校正: 把任一方塊放在 CAL_DIST_MM 處按校正 -> 取畫面中最大的物體
//            K = CAL_DIST_MM * w_px
//   每影格依序計算 N 個物體 (一個 32 bit 循序除法器輪流使用)
//   最大物體以另一個循序掃描器求得，不會產生長的組合邏輯路徑
// ---------------------------------------------------------------------------
module distance_multi #(
    parameter integer N            = 12,
    parameter integer CAL_DIST_MM  = 300,
    parameter integer OBJ_WIDTH_MM = 20,
    parameter integer FOCAL_PX     = 554
)(
    input  wire           clk,
    input  wire           rst,
    input  wire           new_res,      // 每影格一次
    input  wire [N-1:0]   valid,
    input  wire [N*11-1:0] meas_px,     // 每個物體 11 bit
    input  wire           calibrate,
    output reg  [N*20-1:0] dist_mm,     // 每個物體 20 bit
    output reg  [N-1:0]   dist_valid,
    output reg  [31:0]    k_fx,
    output reg            upd           // 全部算完 (單一週期脈波)
);
    localparam [31:0] K_DEFAULT_FX = OBJ_WIDTH_MM * FOCAL_PX * 16;

    localparam [2:0] S_IDLE = 3'd0, S_UPD = 3'd1, S_START = 3'd2,
                     S_DIV  = 3'd3, S_OUT = 3'd4, S_NEXT  = 3'd5, S_SEL = 3'd6;

    reg  [19:0] avg [0:N-1];         // 像素 * 16
    reg  [N-1:0] have;
    reg  [2:0]  st;
    reg  [4:0]  ch;
    reg  [5:0]  i;
    reg  [31:0] num, quo;
    reg  [20:0] rem;
    reg  [19:0] den;

    // S_SEL 先把第 ch 個物體的量測值與平均值存起來 (切短時序路徑)
    reg  [10:0] m;
    reg  [19:0] avg_c;
    reg         v_c;
    wire [21:0] avg_step = {2'b00, 5'd0, m, 4'd0} - {2'b00, avg_c};   // 有號
    wire [20:0] rem_sh   = {rem[19:0], num[31]};
    // 尺寸突然差超過 1/4 (換了物體或快速移動) -> 不平滑，直接採用新值
    wire [20:0] m16      = {6'd0, m, 4'd0};
    wire [20:0] a_hi     = {1'b0, avg_c} + {3'd0, avg_c[19:2]};
    wire [20:0] a_lo     = {1'b0, avg_c} - {3'd0, avg_c[19:2]};
    wire        jump     = (m16 > a_hi) || (m16 < a_lo);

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
    reg cal_p;                        // 校正要求先記住，下一個時脈再乘
    always @(posedge clk) cal_p <= calibrate;

    integer k;
    always @(posedge clk) begin
        if (rst) begin
            for (k = 0; k < N; k = k + 1) avg[k] <= 20'd0;
            have <= {N{1'b0}}; st <= S_IDLE; ch <= 5'd0; i <= 6'd0;
            num <= 32'd0; quo <= 32'd0; rem <= 21'd0; den <= 20'd1;
            dist_mm <= {N*20{1'b0}}; dist_valid <= {N{1'b0}}; k_fx <= K_DEFAULT_FX; upd <= 1'b0;
        end else begin
            upd <= 1'b0;

            if (cal_p && amax_r != 20'd0)
                k_fx <= CAL_DIST_MM * amax_r;

            case (st)
                S_IDLE: if (new_res) begin ch <= 5'd0; st <= S_SEL; end
                S_SEL: begin
                    m     <= meas_px[ch*11 +: 11];
                    avg_c <= avg[ch];
                    v_c   <= valid[ch];
                    st    <= S_UPD;
                end
                S_UPD: begin
                    if (v_c && m != 11'd0) begin
                        if (!have[ch] || jump) avg[ch] <= {5'd0, m, 4'd0};
                        else           avg[ch] <= avg_c + {{2{avg_step[21]}}, avg_step[21:2]};
                        have[ch] <= 1'b1;
                        st <= S_START;
                    end else begin
                        have[ch] <= 1'b0;
                        dist_valid[ch] <= 1'b0;
                        st <= S_NEXT;
                    end
                end
                S_START: begin
                    num <= k_fx; den <= avg[ch]; quo <= 32'd0; rem <= 21'd0; i <= 6'd31;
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
