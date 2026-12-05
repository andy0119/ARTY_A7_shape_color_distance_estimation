#!/usr/bin/env python3
"""
產生 HDMI 標籤用的 16x16 中文點陣字型 -> rtl/cjk_font.vh

  pip install pillow
  python tools/gen_cjk_font.py

字型取自 Windows 的細明體 (mingliu.ttc, 16 px)，只取標籤需要的 13 個字。
索引 (與 rtl/ovl_prep.v 一致):
  0 紅  1 綠  2 藍  3 黃  4 正  5 方  6 形  7 長  8 圓  9 三  10 角  11 未  12 知  13 距  14 離
"""
import os
from PIL import Image, ImageDraw, ImageFont

CHARS = "紅綠藍黃正方形長圓三角未知距離"
FONT = "C:/Windows/Fonts/mingliu.ttc"
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")


def glyph(ch, font):
    im = Image.new("L", (16, 16), 0)
    d = ImageDraw.Draw(im)
    d.text((0, 0), ch, fill=255, font=font)
    return [sum((1 << (15 - x)) for x in range(16) if im.getpixel((x, y)) > 110) for y in range(16)]


def main():
    font = ImageFont.truetype(FONT, 16)
    out = ["// 由 tools/gen_cjk_font.py 產生，請勿手動修改",
           "// cjk_row(idx, row): 16x16 字型的一列，bit15 = 最左邊",
           "function [15:0] cjk_row(input [3:0] idx, input [3:0] row);",
           "    case ({idx, row})"]
    for i, ch in enumerate(CHARS):
        rows = glyph(ch, font)
        out.append(f"        // {i}: {ch}")
        for r, v in enumerate(rows):
            if v:
                out.append(f"        8'h{i:X}{r:X}: cjk_row = 16'h{v:04X};")
    out += ["        default: cjk_row = 16'h0000;", "    endcase", "endfunction", ""]
    path = os.path.join(ROOT, "rtl", "cjk_font.vh")
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(out))
    print("wrote", path)


if __name__ == "__main__":
    main()
