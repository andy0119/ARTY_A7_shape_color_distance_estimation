`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// blob_tracker : 四種顏色共用的串流式連通區域偵測 (不需影格緩衝)，輸出像素最多的 N 個物體
//
//   四種顏色各自找水平連續段，排進同一個佇列，由一套電路依序處理。追蹤中的物體 (追蹤槽) 和
//   結果都放在記憶體裡，一次比對一個，所以數量再多，電路也不會跟著變大:
//   1. 水平連續段 (run): 同一列連續 >= MIN_RUN 個符合的像素才算，濾掉雜點
//   2. 每段和同色的每個追蹤槽「上一次出現的那一列」比較 (不是和整個外框比):
//        列距 <= GAP_Y 且左右範圍 (放寬 GAP_X) 重疊，或在同一列相距 <= GAP_X
//      -> 沒有重疊: 開一個新槽 (四色合計 NA 個，每色至少保留 NA_MIN 個；沒有空槽就丟掉這段)
//      -> 有重疊:   併入第一個重疊的槽；若同時碰到好幾個槽 (例如 U 形)，全部合併成一個
//   3. 每換一列就檢查一次，下方超過 GAP_Y 列沒有新段的物體結束，結算並讓出追蹤槽:
//      像素數 >= MIN_PIX 且外框寬、高 >= MIN_SIDE 才算有效，存進結果表。
//      表滿了 (四色合計 N 個) 就換掉像素最少的，但每種顏色最大的 N_MIN 個一定留著，
//      所以某一種顏色的雜物再多，也不會擠掉別種顏色的方塊
//   4. frame_sync 後把還沒結束的物體也結算完，結果表換到另一半，res_tgl 反相。
//      讀取端 (別的時脈域) 讀完後讓 res_ack = res_tgl；還沒讀完又來一張影像時，新的那張不要
//
//   像素數 cnt 只計入符合的像素；hull = 每一列「最左到最右」的寬度總和 (輪廓面積)，
//     不受物體內部破洞、反光影響，給形狀判斷用
//   dp / dm = x+y 與 x-y 的範圍 (最大 - 最小)，即兩條對角線方向的寬度
//   oct  = 八角形外框面積 (外框切掉 4 個 45 度角)
//   asym = 切角不對稱度 |左上-右下| + |右上-左下| (三角形大，方/圓/長方 = 0)
//   rd_q (第 rd_i 個結果) = {顏色 2, y1, y0, x1, x0 各 11, cnt 20, hull 20, oct 20, dp 12, dm 12, asym 12}
// ---------------------------------------------------------------------------
module blob_tracker #(
    parameter integer N        = 64,     // 輸出幾個物體，四色合計 (<= 64)
    parameter integer N_MIN    = 3,      // 每種顏色最大的幾個一定留著
    parameter integer NA       = 64,     // 同時追蹤幾個，四色合計 (<= 64)
    parameter integer NA_MIN   = 5,      // 每種顏色至少保留幾個追蹤槽 (<= 7)
    parameter integer MIN_RUN  = 4,      // <= 6
    parameter integer MIN_PIX  = 150,
    parameter integer GAP_X    = 2,
    parameter integer GAP_Y    = 2,
    parameter integer MIN_SIDE = 12
)(
    input  wire           clk,
    input  wire           rst,
    input  wire           valid,
    input  wire [10:0]    x,
    input  wire [10:0]    y,
    input  wire [3:0]     match,        // [0] 紅 [1] 綠 [2] 藍 [3] 黃
    input  wire           frame_sync,
    output reg  [6:0]     res_n,        // 這張影像有幾個物體 (res_tgl 反相後保持不變)
    output reg            res_tgl,
    input  wire           res_ack,      // 非同步
    input  wire [5:0]     rd_i,         // 讀取端: 第幾個 (非同步讀取，可以用別的時脈)
    output wire [141:0]   rd_q
);
    // ------------------------------------------------------------ 第 1 段: 四種顏色各自找水平連續段
    wire [3:0]  run_end;
    wire [32:0] run_q [0:3];             // {y, 右, 左}
    reg  [3:0]  pend;                    // 有一段等著排進佇列 (同色兩段至少隔 5 點，來得及)
    genvar g;
    generate
        for (g = 0; g < 4; g = g + 1) begin : g_run
            reg  [2:0]  run;
            reg         in_run;
            reg  [10:0] rs, re, ry;
            reg  [32:0] q;
            wire [2:0]  base  = (x == 11'd0) ? 3'd0 : run;
            wire [2:0]  n     = !match[g] ? 3'd0 : (base > MIN_RUN) ? base : base + 3'd1;
            wire        good  = (n >= MIN_RUN);
            wire        first = (n == MIN_RUN);
            // 畫面最後一列碰到右緣的段沒有下一個像素，由 frame_sync 收尾
            assign run_end[g] = in_run && ((valid && !(good && !first)) || frame_sync);
            assign run_q[g]   = q;
            always @(posedge clk or posedge rst) begin
                if (rst) begin
                    run <= 3'd0; in_run <= 1'b0; rs <= 11'd0; re <= 11'd0; ry <= 11'd0; q <= 33'd0;
                end else begin
                    if (run_end[g]) q <= {ry, re, rs};
                    if (frame_sync) begin
                        run <= 3'd0; in_run <= 1'b0;
                    end else if (valid) begin
                        run <= n;
                        if (first) begin
                            in_run <= 1'b1; rs <= x - (MIN_RUN - 1); re <= x; ry <= y;
                        end else if (good) re <= x;
                        else in_run <= 1'b0;
                    end
                end
            end
        end
    endgenerate

    // ------------------------------------------------------------ 佇列: 連續段、換列、影格結束，依先後順序
    // 換列的記號排在上一列的段之後: 處理到它的時候，上一列的段一定都處理完了
    localparam integer QD = 64;
    localparam [1:0] K_RUN = 2'd0, K_ROW = 2'd1, K_END = 2'd2;
    (* ram_style = "distributed" *) reg [36:0] fifo [0:QD-1];
    reg  [6:0]  wp, rp;
    reg         row_p, end_p;            // 換列、影格結束的記號等著排進佇列
    reg  [10:0] row_y;
    wire [6:0]  fill   = wp - rp;
    wire        q_run  = |pend;
    wire [1:0]  q_c    = pend[0] ? 2'd0 : pend[1] ? 2'd1 : pend[2] ? 2'd2 : 2'd3;
    wire        room   = (fill < QD);
    wire        push   = q_run ? (fill < QD - 2) : ((row_p || end_p) && room);       // 留兩格給記號
    wire [36:0] q_d    = q_run ? {K_RUN, q_c, run_q[q_c]} : row_p ? {K_ROW, 2'd0, row_y, 22'd0} : {K_END, 35'd0};
    always @(posedge clk) if (push) fifo[wp[5:0]] <= q_d;
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            pend <= 4'd0; row_p <= 1'b0; end_p <= 1'b0; row_y <= 11'd0; wp <= 7'd0;
        end else begin
            if (push) wp <= wp + 7'd1;
            if (q_run) pend[q_c] <= 1'b0;                                            // 佇列滿了就丟掉這段
            else if (room) begin if (row_p) row_p <= 1'b0; else end_p <= 1'b0; end
            if (run_end[0]) pend[0] <= 1'b1;
            if (run_end[1]) pend[1] <= 1'b1;
            if (run_end[2]) pend[2] <= 1'b1;
            if (run_end[3]) pend[3] <= 1'b1;
            if (valid && x == 11'd0) begin row_p <= 1'b1; row_y <= y; end
            if (frame_sync) end_p <= 1'b1;
        end
    end

    // ------------------------------------------------------------ 追蹤槽 (記憶體)
    localparam integer SW = 189;
    (* ram_style = "distributed" *) reg [SW-1:0] slot [0:NA-1];
    reg  [NA-1:0] act [0:3];             // 每種顏色正在用哪些槽
    localparam [63:0] SLOTS = (NA >= 64) ? {64{1'b1}} : (64'd1 << NA) - 64'd1;
    wire [63:0]   act_any = act[0] | act[1] | act[2] | act[3];
    wire [63:0]   act_no  = ~act_any & SLOTS;

    `include "low64.vh"
    localparam [2:0] E_IDLE = 3'd0, E_PRE = 3'd1, E_SCAN = 3'd2, E_PUT = 3'd3, E_ROW = 3'd4, E_END = 3'd5;
    reg  [2:0]   es;
    reg          e_end;                  // 正在處理的是影格結束
    reg  [1:0]   e_c;
    reg  [10:0]  e_s, e_e, e_y;
    wire [36:0]  hd = fifo[rp[5:0]];

    // 依序讀出要比對的槽 (兩級): rem 還沒讀的 -> k 槽號 -> d 內容
    reg  [63:0]  rem;
    reg          kv, dv;
    reg  [5:0]   k, dk;
    reg  [SW-1:0] d;
    wire [19:0]  d_n, d_h;               // 像素數、已結束各列的寬度總和
    wire [10:0]  d_x0, d_x1, d_y0;       // 外框
    wire [11:0]  d_p0, d_p1, d_m0, d_m1; // x+y 與 x-y+512 的範圍
    wire [10:0]  d_ry, d_rl, d_rr;       // 最近一列的 y (也就是 ymax) 與左右界
    wire [10:0]  d_py, d_pl, d_pr;       // 再前一列 (沒有時 pl > pr，不會重疊)
    wire [1:0]   d_c;
    assign {d_c, d_n, d_h, d_x0, d_x1, d_y0, d_p0, d_p1, d_m0, d_m1, d_ry, d_rl, d_rr, d_py, d_pl, d_pr} = d;

    wire         fin_busy;
    wire         over = e_end || ({1'b0, e_y} > {1'b0, d_ry} + GAP_Y);     // 這個物體不會再有新的段
    wire         fin  = (es == E_ROW) && dv && over;
    wire         adv  = !(fin && fin_busy);                                 // 結算電路還在忙就等它

    // 與這個槽的重疊判斷
    wire [11:0]  e_gx = {1'b0, e_e} + GAP_X;
    wire         ov_c = ({1'b0, e_s} <= {1'b0, d_rr} + GAP_X) && (e_gx >= {1'b0, d_rl});
    wire         ov_p = ({1'b0, e_s} <= {1'b0, d_pr} + GAP_X) && (e_gx >= {1'b0, d_pl}) && ({1'b0, e_y} <= {1'b0, d_py} + GAP_Y);
    wire         cur  = (d_ry == e_y);
    wire         hit  = (es == E_SCAN) && dv && (cur ? (ov_c || ov_p) : (ov_c && ({1'b0, e_y} <= {1'b0, d_ry} + GAP_Y)));

    // 合併: 第一個命中的槽為目標，外框取聯集，像素數相加
    reg          any_hit;
    reg  [5:0]   tgt;
    reg  [10:0]  m_x0, m_x1, m_y0;
    reg  [11:0]  m_p0, m_p1, m_m0, m_m1;
    reg  [19:0]  m_n, m_h;               // m_h 不含目前這一列
    reg  [10:0]  m_rl, m_rr;             // 目前列 (e_y) 的左右界
    reg  [10:0]  m_py, m_pl, m_pr;       // 前一列
    wire [10:0]  c_py = cur ? d_py : d_ry, c_pl = cur ? d_pl : d_rl, c_pr = cur ? d_pr : d_rr;
    wire [20:0]  s_n  = {1'b0, m_n} + {1'b0, d_n};
    wire [20:0]  s_h  = {1'b0, m_h} + {1'b0, d_h} + (cur ? 21'd0 : {10'd0, d_rr - d_rl} + 21'd1);   // 該槽上一列結束

    // 空槽。自己的保留數還沒用滿一定可以開；用滿了，就要留下其他顏色的保留數
    reg  [6:0]   used [0:3];
    reg  [5:0]   fk;
    reg          fk_v;
    function [6:0] lack(input [6:0] u); lack = (u >= NA_MIN) ? 7'd0 : NA_MIN - u; endfunction
    wire [6:0]   n_free = NA - (used[0] + used[1] + used[2] + used[3]);
    wire [6:0]   n_keep = lack(used[0]) + lack(used[1]) + lack(used[2]) + lack(used[3]) - lack(used[e_c]);
    wire         open   = fk_v && (n_free > n_keep);

    wire         put    = (es == E_PUT) && (any_hit || open);
    wire [5:0]   put_k  = any_hit ? tgt : fk;
    always @(posedge clk)
        if (put) slot[put_k] <= {e_c, m_n, m_h, m_x0, m_x1, m_y0, m_p0, m_p1, m_m0, m_m1, e_y, m_rl, m_rr, m_py, m_pl, m_pr};

    integer i;
    (* ASYNC_REG = "TRUE" *) reg ack_1, ack_2;
    reg         bank;                    // 正在寫的那一半結果表
    reg  [6:0]  ln;                      // 這張影像已經有幾個結果
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            es <= E_IDLE; rp <= 7'd0; e_end <= 1'b0; e_c <= 2'd0; e_s <= 11'd0; e_e <= 11'd0; e_y <= 11'd0;
            rem <= 64'd0; kv <= 1'b0; dv <= 1'b0; k <= 6'd0; dk <= 6'd0; d <= {SW{1'b0}};
            any_hit <= 1'b0; tgt <= 6'd0; m_x0 <= 11'd0; m_x1 <= 11'd0; m_y0 <= 11'd0; m_p0 <= 12'd0; m_p1 <= 12'd0;
            m_m0 <= 12'd0; m_m1 <= 12'd0; m_n <= 20'd0; m_h <= 20'd0; m_rl <= 11'd0; m_rr <= 11'd0; m_py <= 11'd0; m_pl <= 11'd0; m_pr <= 11'd0;
            fk <= 6'd0; fk_v <= 1'b0; bank <= 1'b0; res_n <= 7'd0; res_tgl <= 1'b0; ack_1 <= 1'b0; ack_2 <= 1'b0;
            for (i = 0; i < 4; i = i + 1) begin act[i] <= {NA{1'b0}}; used[i] <= 7'd0; end
        end else begin
            ack_1 <= res_ack; ack_2 <= ack_1;
            fk <= low64(act_no); fk_v <= |act_no;
            if (adv) begin
                kv <= |rem; k <= low64(rem); rem <= rem & (rem - 64'd1);
                dv <= kv;   dk <= k;         d   <= slot[k];
            end
            case (es)
                E_IDLE: if (fill != 7'd0) begin
                    rp <= rp + 7'd1;
                    e_end <= (hd[36:35] == K_END); e_c <= hd[34:33]; {e_y, e_e, e_s} <= hd[32:0];
                    es <= E_PRE;
                    rem <= (hd[36:35] == K_RUN) ? act[hd[34:33]] : act_any;
                    any_hit <= (hd[36:35] != K_RUN);                          // 借來記住是不是連續段
                end
                E_PRE: begin
                    any_hit <= 1'b0;
                    m_x0 <= e_s; m_x1 <= e_e; m_y0 <= e_y; m_n <= {9'd0, e_e - e_s} + 20'd1; m_h <= 20'd0;
                    m_p0 <= {1'b0, e_s} + {1'b0, e_y};           m_p1 <= {1'b0, e_e} + {1'b0, e_y};
                    m_m0 <= {1'b0, e_s} + 12'd512 - {1'b0, e_y}; m_m1 <= {1'b0, e_e} + 12'd512 - {1'b0, e_y};
                    m_rl <= e_s; m_rr <= e_e; m_py <= 11'd0; m_pl <= 11'h7FF; m_pr <= 11'd0;
                    es <= any_hit ? E_ROW : E_SCAN;
                end
                E_SCAN: begin
                    if (hit) begin
                        any_hit <= 1'b1;
                        if (!any_hit) tgt <= dk;
                        else begin act[e_c][dk] <= 1'b0; used[e_c] <= used[e_c] - 7'd1; end      // 被合併掉
                        if (d_x0 < m_x0) m_x0 <= d_x0;
                        if (d_x1 > m_x1) m_x1 <= d_x1;
                        if (d_y0 < m_y0) m_y0 <= d_y0;
                        if (d_p0 < m_p0) m_p0 <= d_p0;
                        if (d_p1 > m_p1) m_p1 <= d_p1;
                        if (d_m0 < m_m0) m_m0 <= d_m0;
                        if (d_m1 > m_m1) m_m1 <= d_m1;
                        m_n <= s_n[20] ? 20'hFFFFF : s_n[19:0];
                        m_h <= s_h[20] ? 20'hFFFFF : s_h[19:0];
                        if (cur && d_rl < m_rl) m_rl <= d_rl;                 // 同一列: 併入目前列
                        if (cur && d_rr > m_rr) m_rr <= d_rr;
                        if (c_py > m_py) m_py <= c_py;
                        if (c_pl < m_pl) m_pl <= c_pl;
                        if (c_pr > m_pr) m_pr <= c_pr;
                    end
                    if (rem == 64'd0 && !kv) es <= E_PUT;
                end
                E_PUT: begin
                    if (!any_hit && open) begin act[e_c][fk] <= 1'b1; used[e_c] <= used[e_c] + 7'd1; end
                    es <= E_IDLE;
                end
                E_ROW: begin
                    if (fin && !fin_busy) begin act[d_c][dk] <= 1'b0; used[d_c] <= used[d_c] - 7'd1; end
                    if (adv && rem == 64'd0 && !kv) es <= e_end ? E_END : E_IDLE;
                end
                default: if (!fin_busy) begin                                 // E_END: 都結算完了，換一半
                    if (ack_2 == res_tgl) begin bank <= ~bank; res_n <= ln; res_tgl <= ~res_tgl; end
                    es <= E_IDLE;
                end
            endcase
        end
    end

    // ------------------------------------------------------------ 結算 (一次一個物體)
    reg  [2:0]  fs;                      // 0 = 閒置
    reg  [1:0]  fc;
    reg  [10:0] fx0, fx1, fy0, fy1;
    reg  [19:0] fn, fh, foct;
    reg  [11:0] fp0, fp1, fm0, fm1, fasym;
    reg         fok;
    assign fin_busy = (fs != 3'd0);
    // 八角形外框面積: 外框 W*H 減去四個角被 x+y / x-y 範圍切掉的三角形
    wire [12:0] a_tl = {1'b0, fp0} - ({2'b0, fx0} + {2'b0, fy0});
    wire [12:0] a_br = ({2'b0, fx1} + {2'b0, fy1}) - {1'b0, fp1};
    wire [12:0] a_tr = ({2'b0, fx1} + 13'd512 - {2'b0, fy0}) - {1'b0, fm1};
    wire [12:0] a_bl = {1'b0, fm0} - ({2'b0, fx0} + 13'd512 - {2'b0, fy1});
    reg  [10:0] c0, c1, c2, c3, fw, fht;
    reg  [21:0] wh, t0, t1, t2, t3;
    wire [23:0] tsum = ({2'b0, t0} + {2'b0, t1} + {2'b0, t2} + {2'b0, t3}) >> 1;

    // 結果表 (兩半輪流寫)，另外存一份顏色與像素數，表滿時找要換掉哪一個
    (* ram_style = "distributed" *) reg [141:0] res [0:2*N-1];
    (* ram_style = "distributed" *) reg [21:0]  siz [0:N-1];
    localparam integer LN = $clog2(N);
    reg  [6:0]  lc [0:3];                // 每種顏色各有幾個結果
    reg  [6:0]  si;
    reg  [5:0]  wi;                      // 寫到第幾個
    reg         sv, mv;                  // 正在看的 / 目前像素最少的
    reg  [5:0]  s_i, mi;
    reg  [1:0]  s_c, mc;
    reg  [19:0] s_sz, mn;
    wire        own  = (lc[fc] >= N_MIN);                                    // 自己的保留數用滿了
    wire        cand = sv && ((lc[s_c] > N_MIN) || (own && s_c == fc));      // 可以換掉的
    wire        we   = (fs == 3'd7);
    always @(posedge clk) if (we) begin
        res[{bank, wi[LN-1:0]}] <= {fc, fy1, fy0, fx1, fx0, fn, fh, foct, fp1 - fp0, fm1 - fm0, fasym};
        siz[wi[LN-1:0]]         <= {fc, fn};
    end
    assign rd_q = res[{~bank, rd_i[LN-1:0]}];

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            fs <= 3'd0; fok <= 1'b0; fc <= 2'd0;
            fx0 <= 11'd0; fx1 <= 11'd0; fy0 <= 11'd0; fy1 <= 11'd0; fn <= 20'd0; fh <= 20'd0; foct <= 20'd0;
            fp0 <= 12'd0; fp1 <= 12'd0; fm0 <= 12'd0; fm1 <= 12'd0; fasym <= 12'd0;
            c0 <= 11'd0; c1 <= 11'd0; c2 <= 11'd0; c3 <= 11'd0; fw <= 11'd0; fht <= 11'd0;
            wh <= 22'd0; t0 <= 22'd0; t1 <= 22'd0; t2 <= 22'd0; t3 <= 22'd0;
            ln <= 7'd0; si <= 7'd0; wi <= 6'd0; sv <= 1'b0; mv <= 1'b0; s_i <= 6'd0; mi <= 6'd0; s_c <= 2'd0; mc <= 2'd0; s_sz <= 20'd0; mn <= 20'd0;
            for (i = 0; i < 4; i = i + 1) lc[i] <= 7'd0;
        end else case (fs)
            3'd0: begin
                if (fin) begin
                    fc  <= d_c; fx0 <= d_x0; fx1 <= d_x1; fy0 <= d_y0; fy1 <= d_ry; fn <= d_n;
                    fp0 <= d_p0; fp1 <= d_p1; fm0 <= d_m0; fm1 <= d_m1;
                    fh  <= d_h + {9'd0, d_rr - d_rl} + 20'd1;
                    fs  <= 3'd1;
                end else if (es == E_END) begin                               // 下一張影像從頭開始
                    ln <= 7'd0; for (i = 0; i < 4; i = i + 1) lc[i] <= 7'd0;
                end
            end
            3'd1: begin
                c0  <= a_tl[12] ? 11'd0 : a_tl[10:0];
                c1  <= a_br[12] ? 11'd0 : a_br[10:0];
                c2  <= a_tr[12] ? 11'd0 : a_tr[10:0];
                c3  <= a_bl[12] ? 11'd0 : a_bl[10:0];
                fw  <= fx1 - fx0 + 11'd1; fht <= fy1 - fy0 + 11'd1;
                fs  <= 3'd2;
            end
            3'd2: begin                                 // 每個角切掉 c*(c+1)/2 個像素
                wh <= fw * fht;
                t0 <= c0 * (c0 + 11'd1); t1 <= c1 * (c1 + 11'd1);
                t2 <= c2 * (c2 + 11'd1); t3 <= c3 * (c3 + 11'd1);
                fok <= (fn >= MIN_PIX) && (fw >= MIN_SIDE) && (fht >= MIN_SIDE);
                fs <= 3'd3;
            end
            3'd3: begin
                foct  <= ({2'b0, wh} > tsum) ? wh - tsum[21:0] : 20'd1;
                fasym <= ((c0 > c1) ? {1'b0, c0 - c1} : {1'b0, c1 - c0}) +
                         ((c2 > c3) ? {1'b0, c2 - c3} : {1'b0, c3 - c2});
                fs <= 3'd4;
            end
            3'd4: begin
                si <= 7'd0; sv <= 1'b0; mv <= 1'b0; wi <= ln[5:0];
                if (!fok) fs <= 3'd0;
                else if (ln < N) begin ln <= ln + 7'd1; lc[fc] <= lc[fc] + 7'd1; fs <= 3'd7; end
                else fs <= 3'd5;                                              // 表滿了
            end
            3'd5: begin                                                       // 找像素最少的 (一樣少時取前面的)
                sv <= (si < N); s_i <= si[5:0]; {s_c, s_sz} <= siz[si[LN-1:0]];
                if (si <= N) si <= si + 7'd1;
                if (cand && (!mv || s_sz < mn)) begin mv <= 1'b1; mn <= s_sz; mi <= s_i; mc <= s_c; end
                if (si > N) fs <= 3'd6;
            end
            3'd6: begin                                                       // 比它大，或這種顏色還不到 N_MIN 個，就取代它
                wi <= mi; fs <= 3'd0;
                if (mv && (!own || fn > mn)) begin
                    fs <= 3'd7;
                    if (mc != fc) begin lc[mc] <= lc[mc] - 7'd1; lc[fc] <= lc[fc] + 7'd1; end
                end
            end
            default: fs <= 3'd0;                                              // 寫入
        endcase
    end
endmodule
