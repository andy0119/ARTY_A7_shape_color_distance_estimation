#!/usr/bin/env python3
"""
Arty A7 + OV5640 彩色方塊辨識 / 測距 PC 端檢視工具

  pip install pyserial numpy matplotlib
  python tools/dist_viewer.py COMX            # 顯示量測 + 快照視窗
  python tools/dist_viewer.py COMX --auto     # 連續要求快照 (約 3~4 fps 的預覽)
  python tools/dist_viewer.py COMX --text     # 只在終端機印出文字

FPGA 每色輸出一行，每色最多三個物體 (相連的同色像素算一個物體)，例如:
  R1:S D=00346 W=080 H=080 X=239 Y=139 N=006400 | R2:R D=00350 ... | R3:- ...
  G1:C ... / B1:T ... / Y1:- ...
  形狀: S 正方形  R 長方形  C 圓形  T 三角形  ? 無法判斷  - 沒偵測到

視窗中按鍵 (會直接轉送給 FPGA):
  s 快照   c 校正 (任一方塊放在 30 cm 處)   C 第二點校正 (同一方塊放在 60 cm 處)   r 重新初始化相機   i 資訊
  t / T  顏色門檻 -/+8      m / M  色差 -/+8      q 離開
"""
import argparse
import re
import sys
import threading
import time

import serial

IMG_W, IMG_H = 160, 120
IMG_BYTES = IMG_W * IMG_H
OBJ_RE = re.compile(r"([RGBY])([1-3]):(.) D=(\d+) W=(\d+) H=(\d+) X=(\d+) Y=(\d+) N=(\d+)")
KEYS = [c + str(i) for c in "RGBY" for i in (1, 2, 3)]

COLORS = {"R": ("紅", "red"), "G": ("綠", "lime"), "B": ("藍", "deepskyblue"), "Y": ("黃", "yellow")}
SHAPES = {"S": "正方形", "R": "長方形", "C": "圓形", "T": "三角形", "?": "未知", "-": ""}


class Link:
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.lock = threading.Lock()
        self.objs = {}            # 'R1' -> dict
        self.info = ""
        self.image = None         # bytes
        self.image_seq = 0
        self.running = True
        self.buf = bytearray()
        threading.Thread(target=self._reader, daemon=True).start()

    def send(self, ch):
        self.ser.write(ch.encode("ascii"))

    def _reader(self):
        while self.running:
            data = self.ser.read(4096)
            if data:
                self.buf += data
                self._parse()

    def _parse(self):
        while True:
            nl = self.buf.find(b"\n")
            if nl < 0:
                return
            line = self.buf[:nl].decode("ascii", "replace").strip()
            if line.startswith("IMG "):
                need = nl + 1 + IMG_BYTES
                if len(self.buf) < need:
                    return                      # 等待影像資料收齊
                img = bytes(self.buf[nl + 1:need])
                del self.buf[:need]
                with self.lock:
                    self.image = img
                    self.image_seq += 1
                continue
            del self.buf[:nl + 1]
            if not line or line == "END":
                continue
            found = OBJ_RE.findall(line)
            if found:
                with self.lock:
                    for col, idx, shp, d, w, h, x, y, n in found:   # 每行一色，只更新該色
                        self.objs[col + idx] = dict(color=col, shape=shp, d=int(d), w=int(w), h=int(h),
                                                    x=int(x), y=int(y), n=int(n), valid=shp != "-")
            elif line.startswith("INFO"):
                with self.lock:
                    self.info = line
            print(line)


def describe(objs):
    parts = []
    for key in KEYS:
        o = objs.get(key)
        if o and o["valid"]:
            parts.append(f"{COLORS[o['color']][0]}{SHAPES[o['shape']]} {o['d'] / 10:.1f}cm")
    return "   ".join(parts) if parts else "未偵測到方塊"


def rgb332_to_array(raw):
    import numpy as np
    a = np.frombuffer(raw, dtype=np.uint8).reshape(IMG_H, IMG_W)
    r = ((a >> 5) & 7).astype(np.float32) / 7
    g = ((a >> 2) & 7).astype(np.float32) / 7
    b = (a & 3).astype(np.float32) / 3
    return np.dstack([r, g, b])


def run_gui(link, auto):
    import matplotlib
    import matplotlib.pyplot as plt
    import matplotlib.patches as patches

    for k in list(matplotlib.rcParams):
        if k.startswith("keymap."):
            matplotlib.rcParams[k] = []

    fig, ax = plt.subplots(figsize=(8, 6.8))
    fig.canvas.manager.set_window_title("Arty A7 OV5640 color blocks")
    im = ax.imshow(rgb332_to_array(bytes(IMG_BYTES)), interpolation="nearest")
    rects, labels = {}, {}
    for key in KEYS:
        col = COLORS[key[0]][1]
        rects[key] = patches.Rectangle((0, 0), 0, 0, fill=False, ec=col, lw=2, visible=False)
        ax.add_patch(rects[key])
        labels[key] = ax.text(0, 0, "", color="black", fontsize=9, visible=False,
                              bbox=dict(facecolor=col, alpha=0.85, pad=1.5, lw=0))
    title = ax.set_title("等待資料…")
    info_txt = fig.text(0.01, 0.01, "", fontsize=7, family="monospace")
    ax.set_xticks([]); ax.set_yticks([])

    def on_key(ev):
        if ev.key == "q":
            plt.close(fig)
        elif ev.key and len(ev.key) == 1 and ev.key in "scCritTmM":
            link.send(ev.key)

    fig.canvas.mpl_connect("key_press_event", on_key)

    last_seq = -1
    last_req = 0.0
    if auto:
        link.send("s")
    while plt.fignum_exists(fig.number):
        with link.lock:
            objs, info, img, seq = dict(link.objs), link.info, link.image, link.image_seq
        if img is not None and seq != last_seq:
            im.set_data(rgb332_to_array(img))
            last_seq = seq
            if auto:
                link.send("s"); last_req = time.time()
        if auto and time.time() - last_req > 2.0:      # 逾時重送
            link.send("s"); last_req = time.time()
        for key in KEYS:
            o = objs.get(key)
            if o and o["valid"]:
                x0 = (o["x"] - o["w"] / 2) / 4
                y0 = (o["y"] - o["h"] / 2) / 4
                rects[key].set_bounds(x0, y0, o["w"] / 4, o["h"] / 4)
                labels[key].set_position((x0, max(y0 - 2, 3)))
                labels[key].set_text(f"{COLORS[o['color']][0]}{SHAPES[o['shape']]} {o['d'] / 10:.1f}cm")
                rects[key].set_visible(True); labels[key].set_visible(True)
            else:
                rects[key].set_visible(False); labels[key].set_visible(False)
        title.set_text(describe(objs))
        info_txt.set_text(info)
        plt.pause(0.05)
    link.running = False


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", help="序列埠，例如 COM4 或 /dev/ttyUSB1")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--auto", action="store_true", help="連續要求快照")
    ap.add_argument("--text", action="store_true", help="只印文字，不開視窗")
    a = ap.parse_args()

    link = Link(a.port, a.baud)
    link.send("i")
    if a.text:
        try:
            while True:
                time.sleep(0.5)
        except KeyboardInterrupt:
            pass
    else:
        try:
            import matplotlib.pyplot as plt
            plt.rcParams["font.sans-serif"] = ["Microsoft JhengHei", "Noto Sans CJK TC", "DejaVu Sans"]
        except ImportError:
            sys.exit("請先安裝: pip install numpy matplotlib")
        run_gui(link, a.auto)


if __name__ == "__main__":
    main()
