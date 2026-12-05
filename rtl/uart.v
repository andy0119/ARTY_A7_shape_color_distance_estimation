`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// UART 8N1 傳送 / 接收 (DIV = SYS_HZ / BAUD)
// ---------------------------------------------------------------------------
module uart_tx #(
    parameter integer DIV = 108
)(
    input  wire       clk,
    input  wire       rst,
    input  wire       valid,
    input  wire [7:0] data,
    output reg        busy,
    output reg        txd
);
    reg [9:0]  sh;
    reg [3:0]  n;
    reg [15:0] cnt;

    always @(posedge clk) begin
        if (rst) begin
            busy <= 1'b0; txd <= 1'b1; sh <= 10'h3FF; n <= 4'd0; cnt <= 16'd0;
        end else if (!busy) begin
            txd <= 1'b1;
            if (valid) begin
                sh <= {1'b1, data, 1'b0};
                busy <= 1'b1; n <= 4'd0; cnt <= 16'd0;
            end
        end else begin
            txd <= sh[0];
            if (cnt == DIV - 1) begin
                cnt <= 16'd0;
                sh  <= {1'b1, sh[9:1]};
                if (n == 4'd9) busy <= 1'b0;
                else n <= n + 4'd1;
            end else cnt <= cnt + 16'd1;
        end
    end
endmodule

module uart_rx #(
    parameter integer DIV = 108
)(
    input  wire       clk,
    input  wire       rst,
    input  wire       rxd,
    output reg        valid,
    output reg  [7:0] data
);
    (* ASYNC_REG = "TRUE" *) reg [1:0] s;
    reg        busy;
    reg [3:0]  n;
    reg [15:0] cnt;
    reg [7:0]  sh;

    always @(posedge clk) begin
        if (rst) begin
            s <= 2'b11; busy <= 1'b0; n <= 4'd0; cnt <= 16'd0; sh <= 8'h0;
            valid <= 1'b0; data <= 8'h0;
        end else begin
            s <= {s[0], rxd};
            valid <= 1'b0;
            if (!busy) begin
                if (!s[1]) begin            // 起始位元
                    busy <= 1'b1; n <= 4'd0; cnt <= DIV / 2;
                end
            end else if (cnt == DIV - 1) begin
                cnt <= 16'd0;
                n   <= n + 4'd1;
                if (n == 4'd0) begin
                    if (s[1]) busy <= 1'b0;   // 假起始位元
                end else if (n <= 4'd8) begin
                    sh <= {s[1], sh[7:1]};
                end else begin                // 停止位元
                    busy <= 1'b0;
                    if (s[1]) begin valid <= 1'b1; data <= sh; end
                end
            end else cnt <= cnt + 16'd1;
        end
    end
endmodule

// ---------------------------------------------------------------------------
// 按鍵去彈跳：每 CNT 個時脈取樣一次，輸出按下瞬間的單一週期脈波
// ---------------------------------------------------------------------------
module debounce #(
    parameter integer N   = 4,
    parameter integer CNT = 1_000_000
)(
    input  wire         clk,
    input  wire [N-1:0] in,
    output reg  [N-1:0] press
);
    (* ASYNC_REG = "TRUE" *) reg [N-1:0] s0, s1;
    reg [N-1:0] state = {N{1'b0}};
    reg [31:0]  cnt   = 32'd0;
    always @(posedge clk) begin
        s0 <= in; s1 <= s0;
        press <= {N{1'b0}};
        if (cnt == CNT - 1) begin
            cnt   <= 32'd0;
            press <= s1 & ~state;
            state <= s1;
        end else cnt <= cnt + 32'd1;
    end
endmodule
