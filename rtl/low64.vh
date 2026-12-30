// low64(v): 64 bit 裡最低的 1 在第幾位 (先看在哪一組 8 bit，再看組內)。依序走訪「有東西的位置」、找空位時使用
function [2:0] low8(input [7:0] v);
    low8 = v[0] ? 3'd0 : v[1] ? 3'd1 : v[2] ? 3'd2 : v[3] ? 3'd3 : v[4] ? 3'd4 : v[5] ? 3'd5 : v[6] ? 3'd6 : 3'd7;
endfunction
function [5:0] low64(input [63:0] v);
    reg [2:0] h;
    begin
        h = low8({|v[63:56], |v[55:48], |v[47:40], |v[39:32], |v[31:24], |v[23:16], |v[15:8], |v[7:0]});
        low64 = {h, low8(v[h*8 +: 8])};
    end
endfunction
