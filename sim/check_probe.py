#!/usr/bin/env python3
"""用 sim/tb_probe.v 錄到的 UART 內容檢查 tools/signal_check.py 算得對不對:  python sim/check_probe.py <probe.hex> <case>"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import signal_check as sc

sys.stdout.reconfigure(encoding="utf-8")
buf = bytes(int(x.replace("x", "0"), 16) for x in open(sys.argv[1]).read().split())    # 相機還沒啟動時，INFO 的影格大小在模擬裡是 x
case, blocks, i, err = int(sys.argv[2]), [], 0, 0
while (i := buf.find(sc.HEAD, i)) >= 0:
    i += len(sc.HEAD)
    blocks.append(buf[i:i + 2 * sc.N])
    assert buf[i + 2 * sc.N:i + 2 * sc.N + len(sc.TAIL)] == sc.TAIL
    i += 2 * sc.N
if len(sys.argv) > 3:                                                   # 順便轉成 --load 用的檔案
    open(sys.argv[3], "wb").write(bytes([case == 1]) + b"".join(blocks))
caps = [sc.decode(b) for b in blocks]
text, ok = sc.analyse(caps[:sc.BARS], caps[sc.BARS:], 1 if case == 1 else 0)
print(text)


def chk(name, cond):
    global err
    err += not cond
    print(("ok   " if cond else "FAIL ") + name)


chk("12 次錄製", len(blocks) == 12)
if case == 2:
    chk("說出沒有 PCLK", not ok and "沒有訊號" in text)
else:
    ex = 4.0 if case == 1 else 0.0
    worst = 0.0
    for n, r, f in [("HREF", 1.5 + ex, 1.5 + ex)] + [(f"D{b}", 1.0 + 0.5 * b + ex, 1.4 + 0.5 * b + ex) for b in range(8)]:
        if case == 1 and n in ("D0", "D3"):
            continue
        m = re.search(rf"^{n} .*之後 ([-\d.]+)(?: ~ ([-\d.]+))? ns", text, re.M)
        a, b = float(m[1]), float(m[2] or m[1])
        e = max(abs(a - min(r, f)), abs(b - max(r, f)))
        if n != "HREF":
            worst = max(worst, e)
        else:
            chk(f"HREF 誤差 {e:.1f} ns", e < 2.0)
    chk(f"D 的時間誤差最多 {worst:.1f} ns", worst < 0.8)
    chk("PCLK 28.00 MHz", "28.00 MHz" in text)
    if case == 0:
        chk("判斷正常", ok and "不用改" in text)
    else:
        chk("找到 D3 斷線、腳位正確", bool(re.search(r"^D3 .*沒有變化.*JD 的第 9 腳", text, re.M)))
        chk("找到 D0 D1 碰在一起", "D0 和 D1 永遠一樣" in text)
        chk("說出超出約束", not ok and "超出約束檔" in text)
        j = float(re.search(r"抖動 ±([\d.]+)", text)[1])
        chk(f"抖動 ±{j} ns (設定 ±1.5)", 0.8 < j < 2.0)
print("PASS" if not err else f"FAILED with {err} errors")
sys.exit(err != 0)
