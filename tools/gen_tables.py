#!/usr/bin/env python3
"""
產生 rtl/ov5640_regs.vh (OV5640 初始化暫存器表) 與 rtl/report_tpl.vh (UART 文字樣板)。
修改下面的 OV5640_REGS 或 TEMPLATES 後執行:  python tools/gen_tables.py
"""
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DELAY = 0xFFFF  # 位址 0xFFFF = 延遲 data 毫秒

# ---------------------------------------------------------------------------
# OV5640: 24 MHz XCLK, DVP 8-bit, RGB565, 640x480 (全視野 binning + ISP 縮放)
# 若 PCLK 太快 (見 UART 的 INFO PCLK=)，可把 0x3035 的高 4 bit 調大 (系統除頻)。
# 影像上下顛倒 / 左右相反時，改 0x3820 / 0x3821 的 bit[2:1]。
# ---------------------------------------------------------------------------
OV5640_REGS = [
    (0x3103, 0x11), (0x3008, 0x82), (DELAY, 10),        # 軟體重置
    (0x3008, 0x42),                                     # power down (設定期間)
    (0x3103, 0x03),
    (0x3017, 0xFF), (0x3018, 0xFF),                     # DVP 腳位輸出致能
    (0x3034, 0x1A),
    (0x3035, 0x21),                                     # 系統時脈除頻 (PCLK/幀率)
    (0x3036, 0x46),
    (0x3037, 0x13),
    (0x3108, 0x01),
    (0x3630, 0x36), (0x3631, 0x0E), (0x3632, 0xE2), (0x3633, 0x12),
    (0x3621, 0xE0), (0x3704, 0xA0), (0x3703, 0x5A), (0x3715, 0x78),
    (0x3717, 0x01), (0x370B, 0x60), (0x3705, 0x1A), (0x3905, 0x02),
    (0x3906, 0x10), (0x3901, 0x0A), (0x3731, 0x12), (0x3600, 0x08),
    (0x3601, 0x33), (0x302D, 0x60), (0x3620, 0x52), (0x371B, 0x20),
    (0x471C, 0x50), (0x3A13, 0x43), (0x3A18, 0x00), (0x3A19, 0xF8),
    (0x3635, 0x13), (0x3636, 0x03), (0x3634, 0x40), (0x3622, 0x01),
    # 50/60Hz 閃爍偵測
    (0x3C01, 0x34), (0x3C04, 0x28), (0x3C05, 0x98), (0x3C06, 0x00),
    (0x3C07, 0x08), (0x3C08, 0x00), (0x3C09, 0x1C), (0x3C0A, 0x9C),
    (0x3C0B, 0x40),
    # 時序 / 視窗：全感光區 2624x1952 -> 輸出 640x480
    (0x3820, 0x41), (0x3821, 0x07),
    (0x3814, 0x31), (0x3815, 0x31),
    (0x3800, 0x00), (0x3801, 0x00), (0x3802, 0x00), (0x3803, 0x04),
    (0x3804, 0x0A), (0x3805, 0x3F), (0x3806, 0x07), (0x3807, 0x9B),
    (0x3808, 0x02), (0x3809, 0x80),                     # 輸出寬 640
    (0x380A, 0x01), (0x380B, 0xE0),                     # 輸出高 480
    (0x380C, 0x07), (0x380D, 0x68),                     # HTS 1896
    (0x380E, 0x03), (0x380F, 0xD8),                     # VTS 984
    (0x3810, 0x00), (0x3811, 0x10), (0x3812, 0x00), (0x3813, 0x06),
    (0x3618, 0x00), (0x3612, 0x29), (0x3708, 0x64), (0x3709, 0x52),
    (0x370C, 0x03),
    # AEC / AGC
    (0x3A02, 0x03), (0x3A03, 0xD8), (0x3A08, 0x01), (0x3A09, 0x27),
    (0x3A0A, 0x00), (0x3A0B, 0xF6), (0x3A0E, 0x03), (0x3A0D, 0x04),
    (0x3A14, 0x03), (0x3A15, 0xD8),
    (0x4001, 0x02), (0x4004, 0x02),
    (0x3000, 0x00), (0x3002, 0x1C), (0x3004, 0xFF), (0x3006, 0xC3),
    (0x300E, 0x58), (0x302E, 0x00),
    (0x4300, 0x61),                                     # 格式: RGB565
    (0x501F, 0x01),                                     # ISP 輸出 RGB
    (0x4713, 0x03), (0x4407, 0x04), (0x440E, 0x00),
    (0x460B, 0x35), (0x460C, 0x22), (0x4837, 0x22), (0x3824, 0x02),
    (0x5000, 0xA7), (0x5001, 0xA3),                     # ISP: 縮放/AWB/色彩矩陣 致能
    # AWB
    (0x5180, 0xFF), (0x5181, 0xF2), (0x5182, 0x00), (0x5183, 0x14),
    (0x5184, 0x25), (0x5185, 0x24), (0x5186, 0x09), (0x5187, 0x09),
    (0x5188, 0x09), (0x5189, 0x75), (0x518A, 0x54), (0x518B, 0xE0),
    (0x518C, 0xB2), (0x518D, 0x42), (0x518E, 0x3D), (0x518F, 0x56),
    (0x5190, 0x46), (0x5191, 0xF8), (0x5192, 0x04), (0x5193, 0x70),
    (0x5194, 0xF0), (0x5195, 0xF0), (0x5196, 0x03), (0x5197, 0x01),
    (0x5198, 0x04), (0x5199, 0x12), (0x519A, 0x04), (0x519B, 0x00),
    (0x519C, 0x06), (0x519D, 0x82), (0x519E, 0x38),
    # 色彩矩陣
    (0x5381, 0x1E), (0x5382, 0x5B), (0x5383, 0x08), (0x5384, 0x0A),
    (0x5385, 0x7E), (0x5386, 0x88), (0x5387, 0x7C), (0x5388, 0x6C),
    (0x5389, 0x10), (0x538A, 0x01), (0x538B, 0x98),
    # 銳利度 / 降噪
    (0x5300, 0x08), (0x5301, 0x30), (0x5302, 0x10), (0x5303, 0x00),
    (0x5304, 0x08), (0x5305, 0x30), (0x5306, 0x08), (0x5307, 0x16),
    (0x5309, 0x08), (0x530A, 0x30), (0x530B, 0x04), (0x530C, 0x06),
    # Gamma
    (0x5480, 0x01), (0x5481, 0x08), (0x5482, 0x14), (0x5483, 0x28),
    (0x5484, 0x51), (0x5485, 0x65), (0x5486, 0x71), (0x5487, 0x7D),
    (0x5488, 0x87), (0x5489, 0x91), (0x548A, 0x9A), (0x548B, 0xAA),
    (0x548C, 0xB8), (0x548D, 0xCD), (0x548E, 0xDD), (0x548F, 0xEA),
    (0x5490, 0x1D),
    # UV / 飽和度
    (0x5580, 0x06), (0x5583, 0x40), (0x5584, 0x10), (0x5589, 0x10),
    (0x558A, 0x00), (0x558B, 0xF8), (0x501D, 0x40),
    # AEC 目標亮度
    (0x5025, 0x00), (0x3A0F, 0x30), (0x3A10, 0x28), (0x3A1B, 0x30),
    (0x3A1E, 0x26), (0x3A11, 0x60), (0x3A1F, 0x14),
    (0x3008, 0x02),                                     # 喚醒，開始輸出影像
    (DELAY, 50),
]

# ---------------------------------------------------------------------------
# UART 文字樣板。欄位編號要和 rtl/top.v 的 fields 對應:
#  物體 o = c*3 + s (c: 0 紅 1 綠 2 藍 3 黃，s: 該色第 0..2 個) 佔 7 欄，起點 o*7:
#    +0 距離mm  +1 寬px  +2 高px  +3 中心X  +4 中心Y  +5 像素數  +6 形狀字元
#  84 K  85 TH  86 MARGIN  87 晶片ID  88 SCCB錯誤  89 影格寬  90 影格高
#  91 FPS  92 PCLK kHz  93 初始化完成  94 腳位接法  95 讀 ID 嘗試次數
#  96 邊緣偏差正負號  97 邊緣偏差 (1/100 像素)  98 晶片溫度 (攝氏)
# ("d", 欄位, 位數) 十進位 / ("x", 欄位, 位數) 十六進位 / ("c", 欄位) 欄位值當字元
# ---------------------------------------------------------------------------
NS = 3          # 每色物體數
SYS = 84        # 系統欄位起點


def _obj(label, o):
    b = o * 7
    return [label, ("c", b + 6), " D=", ("d", b + 0, 5), " W=", ("d", b + 1, 3),
            " H=", ("d", b + 2, 3), " X=", ("d", b + 3, 3), " Y=", ("d", b + 4, 3),
            " N=", ("d", b + 5, 6)]


def _color_line(letter, c):
    out = []
    for s in range(NS):
        if s:
            out.append(" | ")
        out += _obj(f"{letter}{s + 1}:", c * NS + s)
    return out + ["\r\n"]


TEMPLATES = {
    # 每色一行 (三個物體)，四行連續送出 (report.v 會從 T_STAT_R 接到 T_STAT_Y)，例如:
    # R1:S D=00346 W=080 H=080 X=239 Y=139 N=006400 | R2:R D=... | R3:- ...
    "T_STAT_R": _color_line("R", 0),
    "T_STAT_G": _color_line("G", 1),
    "T_STAT_B": _color_line("B", 2),
    "T_STAT_Y": _color_line("Y", 3),
    "T_INFO": ["INFO F=", ("d", SYS + 5, 4), "x", ("d", SYS + 6, 4), " FPS=", ("d", SYS + 7, 3),
               " PCLK=", ("d", SYS + 8, 5), "kHz K=", ("d", SYS + 0, 6), " TH=", ("d", SYS + 1, 3),
               " MG=", ("d", SYS + 2, 3), " INIT=", ("d", SYS + 9, 1),
               " ID=", ("x", SYS + 3, 4), " ERR=", ("d", SYS + 4, 3),
               " MAP=", ("d", SYS + 10, 1), " TRY=", ("d", SYS + 11, 3),
               " TEMP=", ("d", SYS + 14, 3),
               " OFS=", ("c", SYS + 12), ("d", SYS + 13, 4), "\r\n"],
    "T_BOOT": ["\r\n== Arty A7 + OV5640 color block distance meter ==\r\n"],
    "T_IMGHDR": ["IMG 160 120\r\n"],
    "T_IMGEND": ["\r\nEND\r\n"],
    "T_WAVHDR": ["WAV 2048\r\n"],                       # 後面接 4096 byte (rtl/sig_probe.v)，再接 T_IMGEND
}


def gen_regs():
    lines = ["// 自動產生 (tools/gen_tables.py)，請勿手動修改",
             f"localparam integer REG_COUNT = {len(OV5640_REGS)};",
             "function [23:0] reg_rom;",
             "    input [9:0] i;",
             "    begin",
             "        case (i)"]
    for i, (a, d) in enumerate(OV5640_REGS):
        lines.append(f"            10'd{i}: reg_rom = 24'h{a:04X}{d:02X};")
    lines += ["            default: reg_rom = 24'hFFFF01;",
              "        endcase",
              "    end",
              "endfunction", ""]
    (ROOT / "rtl" / "ov5640_regs.vh").write_text("\n".join(lines), encoding="utf-8")


def gen_tpl():
    out = ["// 自動產生 (tools/gen_tables.py)，請勿手動修改"]
    names = list(TEMPLATES)
    for n, name in enumerate(names):
        out.append(f"localparam [3:0] {name} = 4'd{n};")
    assert len(names) <= 16
    out += ["function [13:0] tpl_rom;", "    input [3:0] t;", "    input [7:0] i;",
            "    begin", "        tpl_rom = 14'h1800;", "        case ({t, i})"]
    for n, name in enumerate(names):
        entries = []
        for item in TEMPLATES[name]:
            if isinstance(item, str):
                for ch in item:
                    entries.append((0 << 11) | ord(ch))
            elif item[0] == "c":
                entries.append((4 << 11) | (item[1] << 4))
            else:
                kind, field, width = item
                typ = 1 if kind == "d" else 2
                for k in range(width):
                    pos = width - 1 - k
                    assert field < 128
                    entries.append((typ << 11) | (field << 4) | pos)
        entries.append(3 << 11)
        assert len(entries) <= 256, (name, len(entries))
        for i, e in enumerate(entries):
            out.append(f"            {{4'd{n}, 8'd{i}}}: tpl_rom = 14'h{e:04X};")
    out += ["            default: tpl_rom = 14'h1800;", "        endcase", "    end",
            "endfunction", ""]
    (ROOT / "rtl" / "report_tpl.vh").write_text("\n".join(out), encoding="utf-8")


if __name__ == "__main__":
    gen_regs()
    gen_tpl()
    print(f"OK: {len(OV5640_REGS)} 個暫存器項目, {len(TEMPLATES)} 個樣板")
