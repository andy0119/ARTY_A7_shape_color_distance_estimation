`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// snapshot_buf : 160x120 RGB332 快照 (由 640x480 每 4 點取 1 點)，19200 bytes BRAM
//   系統端翻轉 req_tgl 要求快照 -> 等下一個完整影格寫入 -> 翻轉 done_tgl
//   overlay=1 時，被判定為目標顏色的像素以洋紅色 (0xE3) 標示
// ---------------------------------------------------------------------------
module snapshot_buf (
    input  wire        pclk,
    input  wire        prst,
    input  wire        s1_valid,
    input  wire [15:0] s1_pix,
    input  wire [10:0] s1_x,
    input  wire [10:0] s1_y,
    input  wire        s1_match,
    input  wire        frame_sync,
    input  wire        overlay,     // 非同步、準靜態
    input  wire        req_tgl,     // 來自系統時脈域
    output reg         done_tgl,    // 給系統時脈域
    input  wire        clk_sys,
    input  wire [14:0] rd_addr,
    output wire [7:0]  rd_data      // rd_addr 之後 1 個時脈
);

    (* ASYNC_REG = "TRUE" *) reg [2:0] req_s;
    (* ASYNC_REG = "TRUE" *) reg [1:0] ov_s;
    reg pending, armed;

    always @(posedge pclk or posedge prst) begin
        if (prst) begin
            req_s <= 3'b000; ov_s <= 2'b00; pending <= 1'b0; armed <= 1'b0; done_tgl <= 1'b0;
        end else begin
            req_s <= {req_s[1:0], req_tgl};
            ov_s  <= {ov_s[0], overlay};
            if (req_s[2] ^ req_s[1]) pending <= 1'b1;
            if (frame_sync) begin
                if (armed) begin
                    armed    <= 1'b0;
                    done_tgl <= ~done_tgl;
                end else if (pending) begin
                    armed   <= 1'b1;
                    pending <= 1'b0;
                end
            end
        end
    end

    wire        we  = armed && s1_valid && (s1_x[1:0] == 2'b00) && (s1_y[1:0] == 2'b00) &&
                      (s1_x < 11'd640) && (s1_y < 11'd480);
    wire [14:0] wa  = {1'b0, s1_y[8:2], 7'b0} + {3'b0, s1_y[8:2], 5'b0} + {7'b0, s1_x[9:2]};
    wire [7:0]  px  = (ov_s[1] && s1_match) ? 8'hE3
                                            : {s1_pix[15:13], s1_pix[10:8], s1_pix[4:3]};

    // 4096 x 8 的 BRAM 5 塊 (fb_ram 在 hdmi_fb.v；讓工具自己切會用到 8 塊)
    fb_ram #(.W(8), .BANKS(5), .BW(3), .AW(12)) u_mem (.wclk(pclk), .we(we), .wa(wa), .wd(px),
                                                       .rclk(clk_sys), .ra(rd_addr), .q(rd_data));
endmodule
