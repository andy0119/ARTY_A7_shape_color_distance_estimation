`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// color_detect : 同時追蹤 紅 / 綠 / 藍 / 黃 四種顏色 (四色合計最多 N 個物體，哪一色幾個都可以)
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
//  第 2 級: blob_tracker (連通區域，四色共用，像素最多的 N 個物體)
//  frame_sync 後四色都結算完，才翻轉 res_tgl (供跨時脈域使用)。結果放在記憶體裡，
//  讀取端用 rd_i 讀第幾個 (0 ~ res_n - 1)，欄位見 blob_tracker，讀完讓 res_ack = res_tgl
// ---------------------------------------------------------------------------
module color_detect #(
    parameter integer N       = 64,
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
    output wire [6:0]  res_n,
    output wire        res_tgl,
    input  wire        res_ack,      // 非同步
    input  wire [5:0]  rd_i,         // 可以用別的時脈
    output wire [141:0] rd_q
);
    // ---- 第 1 級：顏色遮罩 (座標、frame_sync 與像素一起延遲) -------------
    color_mask #(.HUE_R_Y(HUE_R_Y), .HUE_R_M(HUE_R_M), .HUE_Y(HUE_Y),
                 .HUE_G_C(HUE_G_C), .HUE_B_C(HUE_B_C), .HUE_B_M(HUE_B_M)) u_mask (
        .clk(clk), .rst(rst), .valid(pix_valid), .pix(pix), .x(x), .y(y), .frame_sync(frame_sync),
        .th(th), .margin(margin),
        .o_valid(s1_valid), .o_pix(s1_pix), .o_x(s1_x), .o_y(s1_y), .o_m(s1_match), .o_sync(s1_sync));

    // ---- 第 2 級：連通區域追蹤 --------------------------------------------
    blob_tracker #(.N(N), .MIN_RUN(MIN_RUN), .MIN_PIX(MIN_PIX)) u_trk (
        .clk(clk), .rst(rst), .valid(s1_valid), .x(s1_x), .y(s1_y), .match(s1_match), .frame_sync(s1_sync),
        .res_n(res_n), .res_tgl(res_tgl), .res_ack(res_ack), .rd_i(rd_i), .rd_q(rd_q));
endmodule
