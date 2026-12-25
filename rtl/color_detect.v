`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// color_detect : 同時追蹤 紅 / 綠 / 藍 / 黃 四種顏色 (每色最多 NS 個物體)
//
//  第 1 級: color_mask 產生每個像素的顏色遮罩 (平滑 -> 分類 -> 補點 -> 修邊，細節見該檔)
//           依「色相 + 飽和度」判斷像素屬於哪個顏色 (不看絕對亮度，暗的純色方塊也抓得到)
//           C = max - min (彩度)；需要 C >= margin 且 C/max >= th/256 (排除白、灰、淡色)
//           色相用「中間值 - 最小值」佔 C 的比例表示 (0 = 純色，1 = 兩色各半)，單位 1/16:
//           紅: R 最大，偏橘 <= HUE_R_Y，偏洋紅 <= HUE_R_M     (色相約 -22 ~ 15 度)
//           黃: R、G 都接近最大值，差距 <= HUE_Y                (約 34 ~ 86 度)
//           綠: G 最大 (且不是黃)，偏青 <= HUE_G_C              (約 86 ~ 157 度)
//           藍: B 最大，偏青 <= HUE_B_C，偏紫 <= HUE_B_M        (約 195 ~ 262 度)
//           範圍外 (橘、洋紅、青、紫、多數膚色) 不算任何顏色
//           實拍 (docs/images/hdmi_result.jpg) 方塊約為 紅 -7、黃 37~46、綠 143、藍 219 度
//  第 2 級: 每色一個 blob_tracker (連通區域，像素最多的 NS 個物體)
//  frame_sync 後四色都結算完，才翻轉 res_tgl (供跨時脈域使用)
//
//  結果匯流排: 物體 o = c*NS + s (c = 0 紅, 1 綠, 2 藍, 3 黃；s = 該色第幾個)
//    res_valid[o], res_xmin[o*11 +: 11] ... res_cnt[o*20 +: 20]
// ---------------------------------------------------------------------------
module color_detect #(
    parameter integer NS      = 3,
    parameter integer MIN_RUN = 4,
    parameter integer MIN_PIX = 200,
    parameter integer HUE_R_Y = 4,
    parameter integer HUE_R_M = 6,
    parameter integer HUE_Y   = 7,
    parameter integer HUE_G_C = 10,
    parameter integer HUE_B_C = 12,
    parameter integer HUE_B_M = 6
)(
    input  wire        clk,          // PCLK
    input  wire        rst,
    input  wire        pix_valid,
    input  wire [15:0] pix,
    input  wire [10:0] x,
    input  wire [10:0] y,
    input  wire        frame_sync,
    input  wire [7:0]  th,
    input  wire [7:0]  margin,
    // 像素與它的顏色 (給快照緩衝與 HDMI)，比輸入晚 6 列 6 點
    output wire        s1_valid,
    output wire [15:0] s1_pix,
    output wire [10:0] s1_x,
    output wire [10:0] s1_y,
    output wire [3:0]  s1_match,
    output wire        s1_sync,      // 跟著延遲的 frame_sync
    // 影格結果
    output wire [4*NS-1:0]    res_valid,
    output wire [4*NS*11-1:0] res_xmin,
    output wire [4*NS*11-1:0] res_xmax,
    output wire [4*NS*11-1:0] res_ymin,
    output wire [4*NS*11-1:0] res_ymax,
    output wire [4*NS*20-1:0] res_cnt,
    output wire [4*NS*12-1:0] res_dp,
    output wire [4*NS*12-1:0] res_dm,
    output wire [4*NS*20-1:0] res_hull,
    output wire [4*NS*20-1:0] res_oct,
    output wire [4*NS*12-1:0] res_asym,
    output reg         res_tgl
);
    // ---- 第 1 級：顏色遮罩 (座標、frame_sync 與像素一起延遲) -------------
    color_mask #(.HUE_R_Y(HUE_R_Y), .HUE_R_M(HUE_R_M), .HUE_Y(HUE_Y),
                 .HUE_G_C(HUE_G_C), .HUE_B_C(HUE_B_C), .HUE_B_M(HUE_B_M)) u_mask (
        .clk(clk), .rst(rst), .valid(pix_valid), .pix(pix), .x(x), .y(y), .frame_sync(frame_sync),
        .th(th), .margin(margin),
        .o_valid(s1_valid), .o_pix(s1_pix), .o_x(s1_x), .o_y(s1_y), .o_m(s1_match), .o_sync(s1_sync));

    // ---- 第 2 級：四個連通區域追蹤器 --------------------------------------
    reg  [3:0] got;                     // 哪幾色已結算完
    wire [3:0] upd;
    genvar c;
    generate
        for (c = 0; c < 4; c = c + 1) begin : g_trk
            blob_tracker #(.NS(NS), .MIN_RUN(MIN_RUN), .MIN_PIX(MIN_PIX)) u_trk (
                .clk(clk), .rst(rst),
                .valid(s1_valid), .x(s1_x), .y(s1_y), .match(s1_match[c]),
                .frame_sync(s1_sync),
                .res_valid(res_valid[c*NS +: NS]),
                .res_xmin(res_xmin[c*NS*11 +: NS*11]), .res_xmax(res_xmax[c*NS*11 +: NS*11]),
                .res_ymin(res_ymin[c*NS*11 +: NS*11]), .res_ymax(res_ymax[c*NS*11 +: NS*11]),
                .res_cnt (res_cnt [c*NS*20 +: NS*20]),
                .res_dp  (res_dp  [c*NS*12 +: NS*12]),
                .res_dm  (res_dm  [c*NS*12 +: NS*12]),
                .res_hull(res_hull[c*NS*20 +: NS*20]),
                .res_oct(res_oct[c*NS*20 +: NS*20]),
                .res_asym(res_asym[c*NS*12 +: NS*12]),
                .res_upd (upd[c]));
        end
    endgenerate

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            res_tgl <= 1'b0; got <= 4'd0;
        end else if (s1_sync) got <= 4'd0;           // 兩個 frame_sync 靠太近時，四色仍然對齊
        else if ((got | upd) == 4'hF) begin
            res_tgl <= ~res_tgl; got <= 4'd0;
        end else got <= got | upd;
    end
endmodule
