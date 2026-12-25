`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// sig_probe : 把相機的訊號腳錄下來 (沒有示波器時，拿 FPGA 當邏輯分析儀)
//   用 100 MHz 同時取樣 PCLK、HREF、VSYNC、D[7:0]，從一列影像開始連續錄 2048 點 (20.48 us)，
//   由 UART 送到 PC (指令 w)，tools/signal_check.py 把每個 PCLK 週期疊在一起，算出資料在什麼時候變化
//   (取樣點落在 PCLK 週期裡的位置每次都不同，疊起來的解析度約 1.4 ns，不是 10 ns)
//   第一級暫存器放在接腳旁邊 (IOB)，各支腳到取樣點的延遲才會一樣
// ---------------------------------------------------------------------------
module sig_probe #(
    parameter integer WAIT = 5_000_000      // 最多等多久 (時脈數)；沒有影像也會錄一段，才看得出哪支腳沒有訊號
)(
    input  wire        clk,
    input  wire        rst,
    input  wire        req,                 // 錄一次
    input  wire        map_sel,             // 相機的接法，和 top 一樣
    input  wire [3:0]  jc_i,                // {jc[6], jc[5], jc[2], jc[1]}
    input  wire [7:0]  jd_i,
    output reg         done,                // 錄好了 (單一週期)
    input  wire [11:0] rd_addr,             // 偶數 = D[7:0]，奇數 = {00000, PCLK, HREF, VSYNC}
    output reg  [7:0]  rd_data
);
    (* IOB = "TRUE" *) reg [3:0] c0;
    (* IOB = "TRUE" *) reg [7:0] d0;
    reg [3:0]  c1;
    reg [7:0]  d1;
    reg [10:0] s;                           // {PCLK, HREF, VSYNC, D7..D0}
    reg [10:0] dl [0:31];                   // 延遲 32 點，錄到的內容從 HREF 變化之前開始
    integer k;
    always @(posedge clk) begin
        c0 <= jc_i;  d0 <= jd_i;
        c1 <= c0;    d1 <= d0;
        s  <= map_sel ? {c1[2], c1[3], c1[1], d1[4], d1[0], d1[5], d1[1], d1[6], d1[2], d1[7], d1[3]}
                      : {c1[0], c1[1], c1[3], d1[0], d1[4], d1[1], d1[5], d1[2], d1[6], d1[3], d1[7]};
        dl[0] <= s;
        for (k = 1; k < 32; k = k + 1) dl[k] <= dl[k-1];
    end

    localparam [1:0] S_IDLE = 2'd0, S_WAIT = 2'd1, S_REC = 2'd2;
    reg [1:0]  st;
    reg [22:0] cnt;
    reg [3:0]  low;                         // HREF 已經連續幾點是低電位
    reg [10:0] wa;
    always @(posedge clk) begin
        if (rst) begin
            st <= S_IDLE; cnt <= 23'd0; low <= 4'd0; wa <= 11'd0; done <= 1'b0;
        end else begin
            done <= 1'b0;
            case (st)
                S_IDLE: begin
                    cnt <= 23'd0; low <= 4'd0; wa <= 11'd0;
                    if (req) st <= S_WAIT;
                end
                S_WAIT: begin
                    cnt <= cnt + 23'd1;
                    low <= s[9] ? 4'd0 : (low == 4'd15) ? 4'd15 : low + 4'd1;
                    if ((s[9] && low == 4'd15) || cnt == WAIT - 1) st <= S_REC;
                end
                default: begin
                    wa <= wa + 11'd1;
                    if (wa == 11'd2047) begin done <= 1'b1; st <= S_IDLE; end
                end
            endcase
        end
    end

    (* ram_style = "block" *) reg [15:0] mem [0:2047];
    reg [15:0] q;
    reg        odd;
    always @(posedge clk) begin
        if (st == S_REC) mem[wa] <= {5'd0, dl[31]};
        q       <= mem[rd_addr[11:1]];
        odd     <= rd_addr[0];
        rd_data <= odd ? q[15:8] : q[7:0];
    end
endmodule
