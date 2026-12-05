`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// blob_tracker : 單一顏色、最多 NS 個物體的串流式連通區域偵測 (不需影格緩衝)
//
//   1. 水平連續段 (run): 同一列連續 >= MIN_RUN 個符合的像素才算，濾掉雜點
//   2. 每段結束時，和每個物體槽比較:
//        段的 y <= 槽的 ymax + GAP_Y，且 x 範圍與槽的外框 x 範圍 (各放寬 GAP_X) 重疊
//      -> 沒有重疊: 開一個新槽 (槽滿了就丟掉這段)
//      -> 有重疊:   併入第一個重疊的槽；若同時碰到好幾個槽 (例如 U 形)，全部合併成一個
//   3. 已經結束 (下方超過 GAP_Y 列沒有新段) 且像素數 < MIN_PIX 的槽會被回收，
//      避免小雜點佔滿物體槽
//   4. frame_sync 時鎖存結果，像素數 >= MIN_PIX 的槽才算有效
//
//   「碰在一起的同色像素 = 同一個物體」；相距超過 GAP_X / GAP_Y 才會分開
//   像素數 N 包含整段連續像素，讓「填滿率 = N / (W*H)」可用來判斷形狀
//   另外記錄 x+y 與 x-y 的範圍 (對角線方向的寬度)，res_diag = 兩者相加:
//     正方形 / 矩形 ≈ 2*(W+H)，圓形 ≈ 0.71 * 2*(W+H)，可分辨圓角方塊與圓形
//   res_hull = 每一列「最左到最右」的寬度總和 (輪廓面積)，不受物體內部破洞、反光影響，
//     給形狀判斷用 (填滿率 = hull / (W*H))
//   有效條件: 像素數 >= MIN_PIX 且外框寬、高都 >= MIN_SIDE
//   結果匯流排: 槽 s 的 xmin = res_xmin[s*11 +: 11]，依此類推
// ---------------------------------------------------------------------------
module blob_tracker #(
    parameter integer NS      = 3,
    parameter integer MIN_RUN = 4,
    parameter integer MIN_PIX = 150,
    parameter integer GAP_X   = 2,
    parameter integer GAP_Y   = 2,
    parameter integer MIN_SIDE = 12
)(
    input  wire           clk,
    input  wire           rst,
    input  wire           valid,
    input  wire [10:0]    x,
    input  wire [10:0]    y,
    input  wire           match,
    input  wire           frame_sync,
    output reg  [NS-1:0]  res_valid,
    output reg  [NS*11-1:0] res_xmin,
    output reg  [NS*11-1:0] res_xmax,
    output reg  [NS*11-1:0] res_ymin,
    output reg  [NS*11-1:0] res_ymax,
    output reg  [NS*20-1:0] res_cnt,
    output reg  [NS*13-1:0] res_diag,
    output reg  [NS*20-1:0] res_hull,
    output reg  [NS*20-1:0] res_oct,     // 八角形外框面積 (外框切掉 4 個 45 度角)
    output reg  [NS*12-1:0] res_asym     // 切角不對稱度 |左上-右下| + |右上-左下| (三角形大，方/圓/長方 = 0)
);
    // ------------------------------------------------------------ 第 1 段: 找水平連續段
    reg  [7:0]  run;
    reg         in_run;
    reg  [10:0] rs, re, ry;
    reg  [19:0] rlen;

    wire [8:0]  run_base = (x == 11'd0) ? 9'd0 : {1'b0, run};
    wire [8:0]  run_n    = match ? run_base + 9'd1 : 9'd0;
    wire        good     = (run_n >= MIN_RUN);
    wire        first    = (run_n == MIN_RUN);
    wire        run_end  = valid && in_run && !(good && !first);

    // 段結束事件 (下一個時脈處理)
    reg         ev;
    reg  [10:0] ev_s, ev_e, ev_y;
    reg  [19:0] ev_n;
    reg  [11:0] ev_p0, ev_p1, ev_m0, ev_m1;      // x+y 與 x-y+512 的範圍

    // ------------------------------------------------------------ 物體槽
    reg  [NS-1:0] act;
    reg  [10:0]   sx0 [0:NS-1];
    reg  [10:0]   sx1 [0:NS-1];
    reg  [10:0]   sy0 [0:NS-1];
    reg  [10:0]   sy1 [0:NS-1];
    reg  [19:0]   sn  [0:NS-1];
    reg  [11:0]   sp0 [0:NS-1];
    reg  [11:0]   sp1 [0:NS-1];
    reg  [11:0]   sm0 [0:NS-1];
    reg  [11:0]   sm1 [0:NS-1];
    reg  [19:0]   sh  [0:NS-1];     // 已結束各列的寬度總和
    reg  [10:0]   sry [0:NS-1];     // 目前這一列的 y 與左右界
    reg  [10:0]   srl [0:NS-1];
    reg  [10:0]   srr [0:NS-1];

    // 與每個槽的重疊判斷
    wire [NS-1:0] hit;
    genvar g;
    generate
        for (g = 0; g < NS; g = g + 1) begin : g_hit
            wire [11:0] e_gx  = {1'b0, ev_e} + GAP_X;
            wire [11:0] s1_gx = {1'b0, sx1[g]} + GAP_X;
            wire [11:0] s1_gy = {1'b0, sy1[g]} + GAP_Y;
            assign hit[g] = act[g] && ({1'b0, ev_y} <= s1_gy) &&
                            ({1'b0, ev_s} <= s1_gx) && (e_gx >= {1'b0, sx0[g]});
        end
    endgenerate

    // 八角形外框面積: 外框 W*H 減去四個角被 x+y / x-y 範圍切掉的三角形
    //   (轉了角度的方塊、圓形，用它算填滿率不受旋轉影響)
    //   各槽持續計算 (兩級暫存器)，影格結束時槽內容早已穩定
    reg  [19:0] oct_r [0:NS-1];
    reg  [11:0] asym_r [0:NS-1];
    generate
        for (g = 0; g < NS; g = g + 1) begin : g_oct
            wire [12:0] a_tl = {1'b0, sp0[g]} - ({2'b0, sx0[g]} + {2'b0, sy0[g]});
            wire [12:0] a_br = ({2'b0, sx1[g]} + {2'b0, sy1[g]}) - {1'b0, sp1[g]};
            wire [12:0] a_tr = ({2'b0, sx1[g]} + 13'd512 - {2'b0, sy0[g]}) - {1'b0, sm1[g]};
            wire [12:0] a_bl = {1'b0, sm0[g]} - ({2'b0, sx0[g]} + 13'd512 - {2'b0, sy1[g]});
            reg  [10:0] c0, c1, c2, c3;
            reg  [21:0] wh;
            always @(posedge clk) begin
                c0 <= a_tl[12] ? 11'd0 : a_tl[10:0];
                c1 <= a_br[12] ? 11'd0 : a_br[10:0];
                c2 <= a_tr[12] ? 11'd0 : a_tr[10:0];
                c3 <= a_bl[12] ? 11'd0 : a_bl[10:0];
                wh <= (sx1[g] - sx0[g] + 11'd1) * (sy1[g] - sy0[g] + 11'd1);
            end
            // 每個角切掉 c*(c+1)/2 個像素
            wire [22:0] t0 = c0 * (c0 + 11'd1), t1 = c1 * (c1 + 11'd1);
            wire [22:0] t2 = c2 * (c2 + 11'd1), t3 = c3 * (c3 + 11'd1);
            wire [24:0] tsum = ({2'b0, t0} + {2'b0, t1} + {2'b0, t2} + {2'b0, t3}) >> 1;
            always @(posedge clk) begin
                oct_r[g]  <= ({3'b0, wh} > tsum) ? wh - tsum[21:0] : 20'd1;
                asym_r[g] <= ((c0 > c1) ? {1'b0, c0 - c1} : {1'b0, c1 - c0}) +
                             ((c2 > c3) ? {1'b0, c2 - c3} : {1'b0, c3 - c2});
            end
        end
    endgenerate

    // 合併: 第一個命中的槽為目標，外框取聯集，像素數相加
    integer k;
    reg  [NS-1:0] tgt_oh, free_oh;
    reg           any_hit, found;
    reg  [10:0]   m_x0, m_x1, m_y0, m_y1;
    reg  [11:0]   m_p0, m_p1, m_m0, m_m1;
    reg  [20:0]   m_n;
    reg  [20:0]   m_h;              // 合併後的 hull (不含目前列)
    reg  [10:0]   m_rl, m_rr;       // 合併後目前列 (ev_y) 的左右界
    always @(*) begin
        tgt_oh = {NS{1'b0}}; free_oh = {NS{1'b0}};
        any_hit = 1'b0; found = 1'b0;
        m_x0 = ev_s; m_x1 = ev_e; m_y0 = ev_y; m_y1 = ev_y; m_n = {1'b0, ev_n};
        m_p0 = ev_p0; m_p1 = ev_p1; m_m0 = ev_m0; m_m1 = ev_m1;
        m_h = 21'd0; m_rl = ev_s; m_rr = ev_e;
        for (k = 0; k < NS; k = k + 1) begin
            if (hit[k]) begin
                if (!any_hit) tgt_oh[k] = 1'b1;
                any_hit = 1'b1;
                if (sx0[k] < m_x0) m_x0 = sx0[k];
                if (sx1[k] > m_x1) m_x1 = sx1[k];
                if (sy0[k] < m_y0) m_y0 = sy0[k];
                if (sy1[k] > m_y1) m_y1 = sy1[k];
                if (sp0[k] < m_p0) m_p0 = sp0[k];
                if (sp1[k] > m_p1) m_p1 = sp1[k];
                if (sm0[k] < m_m0) m_m0 = sm0[k];
                if (sm1[k] > m_m1) m_m1 = sm1[k];
                m_n = m_n + {1'b0, sn[k]};
                m_h = m_h + {1'b0, sh[k]};
                if (sry[k] == ev_y) begin                       // 同一列: 併入目前列
                    if (srl[k] < m_rl) m_rl = srl[k];
                    if (srr[k] > m_rr) m_rr = srr[k];
                end else begin                                  // 該槽上一列結束
                    m_h = m_h + {10'd0, srr[k] - srl[k]} + 21'd1;
                end
            end
            if (!act[k] && !found) begin free_oh[k] = 1'b1; found = 1'b1; end
        end
    end
    wire [19:0] m_n_sat = m_n[20] ? 20'hFFFFF : m_n[19:0];
    wire [19:0] m_h_sat = m_h[20] ? 20'hFFFFF : m_h[19:0];

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            run <= 8'd0; in_run <= 1'b0; rs <= 11'd0; re <= 11'd0; ry <= 11'd0; rlen <= 20'd0;
            ev <= 1'b0; ev_s <= 11'd0; ev_e <= 11'd0; ev_y <= 11'd0; ev_n <= 20'd0;
            ev_p0 <= 12'd0; ev_p1 <= 12'd0; ev_m0 <= 12'd0; ev_m1 <= 12'd0;
            act <= {NS{1'b0}};
            for (k = 0; k < NS; k = k + 1) begin
                sx0[k] <= 11'd0; sx1[k] <= 11'd0; sy0[k] <= 11'd0; sy1[k] <= 11'd0; sn[k] <= 20'd0;
                sp0[k] <= 12'd0; sp1[k] <= 12'd0; sm0[k] <= 12'd0; sm1[k] <= 12'd0;
                sh[k] <= 20'd0; sry[k] <= 11'd0; srl[k] <= 11'd0; srr[k] <= 11'd0;
            end
            res_valid <= {NS{1'b0}}; res_xmin <= 0; res_xmax <= 0; res_ymin <= 0; res_ymax <= 0; res_cnt <= 0;
            res_diag <= 0; res_hull <= 0; res_oct <= 0; res_asym <= 0;
        end else if (frame_sync) begin
            // 鎖存結果並清空
            for (k = 0; k < NS; k = k + 1) begin
                res_valid[k]          <= act[k] && (sn[k] >= MIN_PIX) &&
                                         (sx1[k] - sx0[k] + 11'd1 >= MIN_SIDE) && (sy1[k] - sy0[k] + 11'd1 >= MIN_SIDE);
                res_hull[k*20 +: 20]  <= sh[k] + {9'd0, srr[k] - srl[k]} + 20'd1;
                res_oct [k*20 +: 20]  <= oct_r[k];
                res_asym[k*12 +: 12]  <= asym_r[k];
                res_xmin[k*11 +: 11]  <= sx0[k];
                res_xmax[k*11 +: 11]  <= sx1[k];
                res_ymin[k*11 +: 11]  <= sy0[k];
                res_ymax[k*11 +: 11]  <= sy1[k];
                res_cnt [k*20 +: 20]  <= sn[k];
                res_diag[k*13 +: 13]  <= {1'b0, sp1[k] - sp0[k]} + {1'b0, sm1[k] - sm0[k]};
            end
            act <= {NS{1'b0}};
            run <= 8'd0; in_run <= 1'b0; ev <= 1'b0;
        end else begin
            // ---- 連續段
            ev <= 1'b0;
            if (valid) begin
                run <= (run_n > 9'd255) ? 8'd255 : run_n[7:0];
                if (run_end) begin
                    ev <= 1'b1; ev_s <= rs; ev_e <= re; ev_y <= ry; ev_n <= rlen;
                    ev_p0 <= {1'b0, rs} + {1'b0, ry};
                    ev_p1 <= {1'b0, re} + {1'b0, ry};
                    ev_m0 <= {1'b0, rs} + 12'd512 - {1'b0, ry};
                    ev_m1 <= {1'b0, re} + 12'd512 - {1'b0, ry};
                end
                if (good && first) begin
                    in_run <= 1'b1; rs <= x - (MIN_RUN - 1); re <= x; ry <= y; rlen <= MIN_RUN;
                end else if (good) begin
                    re <= x; rlen <= (rlen == 20'hFFFFF) ? rlen : rlen + 20'd1;
                end else begin
                    in_run <= 1'b0;
                end
            end

            // ---- 段事件 -> 物體槽
            if (ev) begin
                if (any_hit) begin
                    for (k = 0; k < NS; k = k + 1) begin
                        if (tgt_oh[k]) begin
                            sx0[k] <= m_x0; sx1[k] <= m_x1; sy0[k] <= m_y0; sy1[k] <= m_y1; sn[k] <= m_n_sat;
                            sp0[k] <= m_p0; sp1[k] <= m_p1; sm0[k] <= m_m0; sm1[k] <= m_m1;
                            sh[k] <= m_h_sat; sry[k] <= ev_y; srl[k] <= m_rl; srr[k] <= m_rr;
                        end else if (hit[k]) begin
                            act[k] <= 1'b0;                 // 被合併掉
                        end
                    end
                end else if (found) begin
                    for (k = 0; k < NS; k = k + 1)
                        if (free_oh[k]) begin
                            act[k] <= 1'b1;
                            sx0[k] <= ev_s; sx1[k] <= ev_e; sy0[k] <= ev_y; sy1[k] <= ev_y; sn[k] <= ev_n;
                            sp0[k] <= ev_p0; sp1[k] <= ev_p1; sm0[k] <= ev_m0; sm1[k] <= ev_m1;
                            sh[k] <= 20'd0; sry[k] <= ev_y; srl[k] <= ev_s; srr[k] <= ev_e;
                        end
                end
            end else begin
                // ---- 回收已結束的小雜點
                for (k = 0; k < NS; k = k + 1)
                    if (act[k] && ({1'b0, y} > {1'b0, sy1[k]} + GAP_Y) && (sn[k] < MIN_PIX))
                        act[k] <= 1'b0;
            end
        end
    end
endmodule
