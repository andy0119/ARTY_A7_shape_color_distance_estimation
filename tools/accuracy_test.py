#!/usr/bin/env python3
"""
實測距離誤差: 把方塊放好、輸入實際距離，自動算出誤差和標籤穩不穩，並存成表格

  python -m pip install pyserial
  python tools/accuracy_test.py               # 自動找板子的序列埠，先關掉 PuTTY 和 dist_viewer
  python tools/accuracy_test.py COM4          # 自己指定序列埠

畫面裡只放一個方塊，照提示輸入:
  30             鏡頭到方塊正面是 30 cm，錄 5 秒
  30 紅正方形    同上，後面的文字會寫進表格的備註
  c / C          30 cm / 60 cm 校正 (方塊先放好)
  q              結束，把結果存成 accuracy_日期_時間.md (Markdown 表格，可以直接貼到 GitHub Issue)
"""
import argparse
import collections
import re
import sys
import time

import board_port
from dist_viewer import COLORS, OBJ_RE, SHAPES

try:
    import serial
except ImportError as e:
    board_port.missing(e)

HEAD = "| 實際 (cm) | 量到 (cm) | 誤差 | 最小～最大 (cm) | 辨識結果 | 標籤換了幾次 | 沒抓到 | 備註 |\n|---|---|---|---|---|---|---|---|"


def record(ser, sec):
    """收 sec 秒，回傳 (每次輸出的物體 {編號: (形狀, mm, 像素數)}, 最後一行 INFO)"""
    ser.reset_input_buffer()
    end, buf, shots, info = time.time() + sec, b"", [], ""
    while time.time() < end:
        buf += ser.read(4096)
        *lines, buf = buf.split(b"\n")
        for line in lines:
            line = line.decode("ascii", "replace").strip()
            if line.startswith("INFO"):
                info = line
            objs = OBJ_RE.findall(line)
            if line.startswith("R1:"):                  # 每次輸出 R、G、B、Y 四行
                shots.append({})
            if shots:
                shots[-1].update({o[0] + o[1]: (o[2], int(o[3]), int(o[8])) for o in objs if o[2] != "-"})
    return shots[:-1], info                             # 最後一次可能沒收完


def summary(shots, true_cm, note):
    """整理成表格的一列。只看最常是「畫面中最大」的那個物體"""
    big = collections.Counter(max(s, key=lambda k: s[k][2]) for s in shots if s)
    if not big:
        return None
    key = big.most_common(1)[0][0]
    seen = [s[key] for s in shots if key in s]
    shapes = [o[0] for o in seen]
    mm = [o[1] for o in seen if o[1]]
    flips = sum(a != b for a, b in zip(shapes, shapes[1:]))
    label = COLORS[key[0]][0] + SHAPES[collections.Counter(shapes).most_common(1)[0][0]]
    if mm:
        avg = sum(mm) / len(mm) / 10
        dist = f"{avg:.1f} | {(avg / true_cm - 1) * 100:+.1f}% | {min(mm) / 10:.1f}～{max(mm) / 10:.1f}"
    else:
        dist = "- | - | -"
    return f"| {true_cm:g} | {dist} | {label} | {flips} | {len(shots) - len(seen)} / {len(shots)} | {note} |"


def main():
    ap = argparse.ArgumentParser(description="實測距離誤差與標籤穩定度")
    ap.add_argument("port", nargs="?", help="序列埠，例如 COM4 (不寫就自動找)")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--sec", type=float, default=5.0, help="每次錄幾秒 (預設 5)")
    a = ap.parse_args()
    port = a.port or board_port.find_port()
    try:
        ser = serial.Serial(port, a.baud, timeout=0.05)
    except (serial.SerialException, OSError) as e:
        sys.exit(f"打不開 {port}: {e}\n先關掉其他使用這個序列埠的程式 (PuTTY、dist_viewer)")
    print("輸入實際距離 (cm)，例如 30 或 30 紅正方形；c / C 校正；q 結束")
    rows, info = [], ""
    while True:
        try:
            cmd = input("> ").strip()
        except (EOFError, KeyboardInterrupt):
            break
        if cmd == "q":
            break
        num = re.match(r"(\d+(?:\.\d+)?)\s*(?:cm|公分)?\s*(.*)", cmd)
        if cmd not in ("c", "C") and not (num and float(num[1]) > 0):
            print("看不懂，請輸入距離、c、C 或 q")
            continue
        try:
            if num is None:
                ser.write(cmd.encode("ascii"))
            shots, new = record(ser, a.sec if num else 1.5)
        except (serial.SerialException, OSError) as e:
            print(f"連線中斷: {e}")
            break
        info = new or info
        if num is None:
            print(info or "沒有收到 INFO")
        elif not shots:
            print("沒有收到資料: 確認已經燒錄、序列埠編號正確")
        else:
            row = summary(shots, float(num[1]), num[2].replace("|", "/"))
            print(f"{HEAD}\n{row}" if row else "畫面裡沒有抓到物體")
            rows += [row] if row else []
    ser.close()
    if rows:
        name = time.strftime("accuracy_%Y%m%d_%H%M%S.md")
        with open(name, "w", encoding="utf-8") as f:
            f.write("\n".join([HEAD, *rows, "", f"`{info}`", ""]))
        print(f"已存成 {name}")


if __name__ == "__main__":
    main()
