`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// tb_shape : 用 sim/shape_vectors.vh 檢查形狀與邊長 (各種形狀、旋轉角度、距離、位置)
//   平面 (comp = 0): 形狀必須全對，邊長誤差 <= 7%
//   立體 (comp = 1): 形狀 99% 以上正確，邊長平均誤差 <= 4%
//   (邊長誤差的百分比就是距離誤差的百分比)
// ---------------------------------------------------------------------------
module tb_shape;
    `include "shape_vectors.vh"
    reg clk = 0; always #5 clk = ~clk;
    reg rst = 1, start = 0;
    reg  [VW-1:0] v = 0;
    wire        solid;
    wire [10:0] w, h, cx, cy;
    wire [19:0] n, oct;
    wire [11:0] dp, dm, asym;
    wire [7:0]  want, shape;
    wire [14:0] want_sz, size;
    wire        done;
    assign {solid, w, h, n, dp, dm, oct, asym, cx, cy, want, want_sz} = v;
    shape_classify dut (.clk(clk), .rst(rst), .start(start), .valid(1'b1), .w(w), .h(h), .cnt(n), .dp(dp), .dm(dm),
        .oct(oct), .asym(asym), .cx(cx), .cy(cy), .comp(solid), .shape(shape), .size(size), .dbg(), .done(done));

    integer i, j, tot [0:1], bad [0:1], errors = 0;
    real    e, sum [0:1], mx [0:1];
    initial begin
        for (j = 0; j < 2; j = j + 1) begin tot[j] = 0; bad[j] = 0; sum[j] = 0; mx[j] = 0; end
        #100 rst = 0;
        for (i = 0; i < NV; i = i + 1) begin
            @(posedge clk) begin v <= vec[i]; start <= 1; end
            @(posedge clk) start <= 0;
            @(posedge done); @(posedge clk);
            j = solid; tot[j] = tot[j] + 1;
            e = $itor(size) / want_sz - 1.0; if (e < 0) e = -e;
            sum[j] = sum[j] + e; if (e > mx[j]) mx[j] = e;
            if (shape !== want) begin
                bad[j] = bad[j] + 1;
                $display("     #%0d %s: want %c got %c (w=%0d h=%0d at %0d,%0d)", i, solid ? "solid" : "flat", want, shape, w, h, cx, cy);
            end
        end
        for (j = 0; j < 2; j = j + 1)
            $display("%s: %0d cases, %0d wrong shape, size error mean %.2f%% max %.2f%%", j ? "solid" : "flat ",
                     tot[j], bad[j], 100.0 * sum[j] / tot[j], 100.0 * mx[j]);
        if (bad[0] != 0 || mx[0] > 0.07) errors = errors + 1;
        if (bad[1] * 100 > tot[1] || sum[1] / tot[1] > 0.04) errors = errors + 1;
        if (errors == 0) $display("PASS"); else $display("FAILED with %0d errors", errors);
        $finish;
    end
endmodule
