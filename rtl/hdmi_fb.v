`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// hdmi_fb : 320x240 RGB565 畫面緩衝 (相機 640x480 每 2x2 取 1 點)
//   寫入: 相機 PCLK 域 (color_detect 第 1 級輸出)
//   讀出: HDMI 像素時脈域，2 個時脈延遲
//   overlay = 1 時，被判定為目標顏色的像素以洋紅色標示
// ---------------------------------------------------------------------------
module hdmi_fb (
    input  wire        pclk,
    input  wire        s1_valid,
    input  wire [15:0] s1_pix,
    input  wire [10:0] s1_x,
    input  wire [10:0] s1_y,
    input  wire        s1_match,
    input  wire        overlay,      // 非同步、準靜態
    input  wire        clk_pix,
    input  wire [16:0] rd_addr,
    output reg  [15:0] rd_data
);
    (* ram_style = "block" *) reg [15:0] mem [0:76799];

    (* ASYNC_REG = "TRUE" *) reg [1:0] ov_s = 2'b00;
    always @(posedge pclk) ov_s <= {ov_s[0], overlay};

    wire [7:0]  wy = s1_y[8:1];
    wire [8:0]  wx = s1_x[9:1];
    wire        we = s1_valid && !s1_x[0] && !s1_y[0] && (s1_x < 11'd640) && (s1_y < 11'd480);
    wire [16:0] wa = {1'b0, wy, 8'd0} + {3'd0, wy, 6'd0} + {8'd0, wx};   // y*320 + x
    wire [15:0] wd = (ov_s[1] && s1_match) ? 16'hF81F : s1_pix;

    always @(posedge pclk) if (we) mem[wa] <= wd;

    reg [15:0] rd0;
    always @(posedge clk_pix) begin
        rd0     <= mem[rd_addr];
        rd_data <= rd0;
    end
endmodule
