`timescale 1ns/1ps
// ---------------------------------------------------------------------------
// tb_distance : 遠距離測距準確度 (shape_classify 的邊長 + distance_multi)
//   2 cm 方塊、f = 690 px，輪廓固定多抓 / 少抓 e 像素，距離 150..700 mm
//   兩點校正 (300 / 600 mm) 後，每個距離誤差都要在 1% 以內
//   也檢查不合理的第二點校正不會被採用
// ---------------------------------------------------------------------------
module tb_distance;
    reg clk = 0; always #5 clk = ~clk;
    reg rst = 1, new_res = 0, cal = 0, cal2 = 0;
    reg  [10:0] w = 46;
    reg  [19:0] cnt = 2116;
    wire [7:0]  shape;
    wire [14:0] size;
    // 正放的方形: dp = dm = W+H-2，八角形 = 外框，切角 = 0
    reg  sgo = 0; wire sdone;
    shape_classify u_s (.clk(clk), .rst(rst), .start(sgo), .done(sdone), .valid(1'b1), .w(w), .h(w), .cnt(cnt),
        .dp({w, 1'b0} - 12'd2), .dm({w, 1'b0} - 12'd2),
        .oct({9'd0, w} * w), .asym(12'd0), .cx(11'd320), .cy(11'd240), .comp(1'b0),
        .shape(shape), .size(size), .dbg());

    // 物體表的第 5 和第 63 個位置都放這個方塊，兩個要一樣
    reg first = 1;                       // 重置後第一次: 新物體，不和以前的平均
    reg [5:0] rd_p = 5; wire [19:0] dist; wire dv, upd; wire [31:0] k_fx; wire signed [20:0] ofs;
    distance_multi #(.CAL_DIST_MM(300), .OBJ_WIDTH_MM(20), .FOCAL_PX(690)) u_d (
        .clk(clk), .rst(rst), .new_res(new_res), .valid(64'h8000_0000_0000_0020), .p(), .meas_px(size), .fresh(first),
        .calibrate(cal), .calibrate2(cal2), .rd_p(rd_p), .dist_mm(dist), .dist_valid(dv), .k_fx(k_fx), .ofs(ofs), .upd(upd), .busy());

    integer errors = 0, e, z, i, before;
    real    a;
    // 把方塊放到 z mm，邊緣偏差 e 像素，跑到平滑穩定
    task place(input integer z_mm, input integer e_px);
        begin
            a = 13800.0 / z_mm + e_px;
            cnt = $rtoi(a * a + 0.5); w = $rtoi(a + 0.5);
            @(posedge clk) sgo <= 1;
            @(posedge clk) sgo <= 0;
            @(posedge sdone); @(posedge clk);
            repeat (60) begin
                @(posedge clk) new_res <= 1;
                @(posedge clk) new_res <= 0;
                wait (upd); repeat (2) @(posedge clk); first = 0;
            end
        end
    endtask
    task pulse(input integer second);
        begin
            @(posedge clk) begin cal <= !second; cal2 <= second; end
            @(posedge clk) begin cal <= 0; cal2 <= 0; end
            repeat (5) @(posedge clk);
        end
    endtask

    initial begin
        #100 rst = 0;
        // 還沒做第一點就按第二點: 不採用
        place(600, 0); pulse(1);
        if (k_fx !== 13800*16 || ofs !== 0) begin errors = errors + 1; $display("FAIL cal2 without cal1 accepted"); end
        for (e = -2; e <= 2; e = e + 1) begin
            rst = 1; first = 1; repeat (4) @(posedge clk); rst = 0;
            place(300, e); pulse(0);
            place(600, e); before = dist; pulse(1); place(600, e);
            $display("---- e = %0d px: OFS = %0d/256 px, K = %0d, 600 mm: %0d -> %0d mm", e, ofs, k_fx >> 4, before, dist);
            for (z = 150; z <= 700; z = z + 50) begin
                place(z, e);
                if (shape !== "S" || !dv || u_d.res[63] !== {1'b1, dist} || $signed(dist) * 100 > z * 101 || $signed(dist) * 100 < z * 99) begin
                    errors = errors + 1; $display("FAIL z = %0d: got %0d mm (%c)", z, dist, shape);
                end else $display("ok   z = %0d -> %0d mm", z, dist);
            end
        end
        // 第二點放錯 (其實還在 300 mm): 不採用
        place(300, 2); i = k_fx; before = ofs; pulse(1);
        if (k_fx !== i || ofs !== before) begin errors = errors + 1; $display("FAIL bad cal2 accepted"); end
        if (errors == 0) $display("PASS"); else $display("FAILED with %0d errors", errors);
        $finish;
    end
endmodule
