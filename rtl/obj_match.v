`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// obj_match : 讓同一個物體在每張影像都用同一個編號
//
//   blob_tracker 的編號是「先結束的先給」，同色的兩個方塊並排時，雜訊會讓它們的編號每張互換；
//   後面的平滑是照編號做的，兩個方塊就會混在一起。這裡和上一張影像比對位置，排回原來的編號:
//     同一種顏色裡，從「新、舊中心最近」的一對開始配，|dx| + |dy| 要小於舊外框的 (寬 + 高) / 2
//     配不到的新物體放進空的編號，same = 0 (後面的平滑重新開始)；沒有新物體的編號 valid = 0
//
//   start 給一個脈波，約 500 個時脈後 done (clear = 1: 當成沒有任何物體)。計算期間輸入必須保持不變，
//   輸出會陸續更新，等 done 之後再用。pay 是跟著物體走的其他資料，內容不影響配對
// ---------------------------------------------------------------------------
module obj_match #(
    parameter integer NC = 4,                   // 顏色數
    parameter integer NS = 3,                   // 每色幾個 (最多 4)
    parameter integer PW = 96
)(
    input  wire                clk,
    input  wire                rst,
    input  wire                start,
    input  wire                clear,
    input  wire [NC*NS-1:0]    i_valid,
    input  wire [NC*NS*11-1:0] i_x0, i_x1, i_y0, i_y1,
    input  wire [NC*NS*PW-1:0] i_pay,
    output reg  [NC*NS-1:0]    o_valid,
    output reg  [NC*NS*11-1:0] o_x0, o_x1, o_y0, o_y1,
    output reg  [NC*NS*PW-1:0] o_pay,
    output reg  [NC*NS-1:0]    same,            // 和上一張是同一個物體
    output reg                 busy,
    output reg                 done
);
    localparam [3:0] S_IDLE = 4'd0, S_SEL  = 4'd1, S_SUM  = 4'd2, S_ABS = 4'd3, S_CMP = 4'd4, S_PAIR = 4'd5,
                     S_LEFT = 4'd6, S_NEW  = 4'd7, S_LOAD = 4'd8, S_PUT = 4'd9, S_NEXT = 4'd10;
    reg  [3:0]     st, ret;
    reg            clr;
    reg  [4:0]     base;                        // 這個顏色的第一個編號
    reg  [1:0]     i, j;                        // 新的第 i 個、舊的第 j 個
    reg  [NS-1:0]  used, full;                  // 新的第 i 個已經放好、第 j 個編號已經有這一張的物體

    // ---- 選出一對 (打一級暫存器)，算中心距離 * 2
    wire [4:0]     ki = base + {3'd0, i}, kj = base + {3'd0, j};
    reg            nv, ov;
    reg  [10:0]    nx0, nx1, ny0, ny1, ox0, ox1, oy0, oy1;
    always @(posedge clk) begin
        nv  <= i_valid[ki] && !clr && !used[i];
        nx0 <= i_x0[ki*11 +: 11]; nx1 <= i_x1[ki*11 +: 11]; ny0 <= i_y0[ki*11 +: 11]; ny1 <= i_y1[ki*11 +: 11];
        ov  <= o_valid[kj] && !full[j];
        ox0 <= o_x0[kj*11 +: 11]; ox1 <= o_x1[kj*11 +: 11]; oy0 <= o_y0[kj*11 +: 11]; oy1 <= o_y1[kj*11 +: 11];
    end
    reg  [11:0]    nsx, nsy, osx, osy, lim, adx, ady;
    wire [12:0]    d2 = {1'b0, adx} + {1'b0, ady};
    reg            bv;                          // 目前最近的一對
    reg  [12:0]    bd;
    reg  [1:0]     bi, bj;

    // ---- 把第 pi 個新物體放進第 pj 個編號
    reg  [1:0]     pi, pj;
    reg            psame;
    wire [4:0]     kp = base + {3'd0, pi}, kq = base + {3'd0, pj};
    reg  [43:0]    box;
    reg  [PW-1:0]  pay;
    always @(posedge clk) begin
        box <= {i_y1[kp*11 +: 11], i_y0[kp*11 +: 11], i_x1[kp*11 +: 11], i_x0[kp*11 +: 11]};
        pay <= i_pay[kp*PW +: PW];
    end

    // 編號最小的空位
    reg  [1:0]     fj;
    integer        k;
    always @(*) begin
        fj = 2'd0;
        for (k = NS - 1; k >= 0; k = k - 1) if (!full[k]) fj = k[1:0];
    end

    always @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin
            st <= S_IDLE; ret <= S_IDLE; busy <= 1'b0; clr <= 1'b0; base <= 5'd0; i <= 2'd0; j <= 2'd0;
            used <= {NS{1'b0}}; full <= {NS{1'b0}}; o_valid <= {NC*NS{1'b0}}; same <= {NC*NS{1'b0}};
            bv <= 1'b0; pi <= 2'd0; pj <= 2'd0; psame <= 1'b0;
        end else case (st)
            S_IDLE: if (start) begin
                busy <= 1'b1; clr <= clear; base <= 5'd0; i <= 2'd0; j <= 2'd0; bv <= 1'b0;
                used <= {NS{1'b0}}; full <= {NS{1'b0}}; st <= S_SEL;
            end
            // ---------------- 比每一對
            S_SEL: st <= S_SUM;
            S_SUM: begin
                nsx <= {1'b0, nx0} + {1'b0, nx1}; nsy <= {1'b0, ny0} + {1'b0, ny1};
                osx <= {1'b0, ox0} + {1'b0, ox1}; osy <= {1'b0, oy0} + {1'b0, oy1};
                lim <= {1'b0, ox1 - ox0} + {1'b0, oy1 - oy0} + 12'd2;               // 舊外框的寬 + 高
                st  <= S_ABS;
            end
            S_ABS: begin
                adx <= (nsx > osx) ? nsx - osx : osx - nsx;
                ady <= (nsy > osy) ? nsy - osy : osy - nsy;
                st  <= S_CMP;
            end
            S_CMP: begin
                if (nv && ov && d2 < {1'b0, lim} && (!bv || d2 < bd)) begin bv <= 1'b1; bd <= d2; bi <= i; bj <= j; end
                st <= S_SEL;
                if (i != NS - 1) i <= i + 2'd1;
                else begin
                    i <= 2'd0;
                    if (j != NS - 1) j <= j + 2'd1;
                    else begin j <= 2'd0; st <= S_PAIR; end
                end
            end
            // ---------------- 最近的一對配好，再找下一對
            S_PAIR: begin
                pi <= bi; pj <= bj; psame <= 1'b1; bv <= 1'b0; ret <= S_SEL;
                st <= bv ? S_LOAD : S_LEFT;
            end
            // ---------------- 剩下的新物體放進空的編號
            S_LEFT: st <= S_NEW;                                                    // 等 nv
            S_NEW: begin
                pi <= i; pj <= fj; psame <= 1'b0; ret <= S_LEFT;
                if (nv) st <= S_LOAD;
                else if (i != NS - 1) begin i <= i + 2'd1; st <= S_LEFT; end
                else st <= S_NEXT;
            end
            S_LOAD: st <= S_PUT;                                                    // 等 box / pay
            S_PUT: begin
                o_valid[kq] <= 1'b1; same[kq] <= psame;
                {o_y1[kq*11 +: 11], o_y0[kq*11 +: 11], o_x1[kq*11 +: 11], o_x0[kq*11 +: 11]} <= box;
                o_pay[kq*PW +: PW] <= pay;
                used[pi] <= 1'b1; full[pj] <= 1'b1;
                st <= ret;
            end
            // ---------------- 沒有放東西的編號清掉，換下一種顏色
            S_NEXT: begin
                for (k = 0; k < NS; k = k + 1) if (!full[k]) begin o_valid[base + k] <= 1'b0; same[base + k] <= 1'b0; end
                used <= {NS{1'b0}}; full <= {NS{1'b0}}; i <= 2'd0; j <= 2'd0;
                if (base == (NC - 1) * NS) begin st <= S_IDLE; busy <= 1'b0; done <= 1'b1; end
                else begin base <= base + NS; st <= S_SEL; end
            end
            default: st <= S_IDLE;
        endcase
    end
endmodule
