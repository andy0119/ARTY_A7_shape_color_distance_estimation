#!/usr/bin/env python3
"""
Arty A7 + OV5640 彩色方塊辨識 / 測距 PC 端檢視工具

  python -m pip install pyserial numpy matplotlib
  python tools/dist_viewer.py                 # 顯示量測 + 快照視窗 (自動找板子的序列埠)
  python tools/dist_viewer.py --auto          # 連續要求快照 (約 3~4 fps 的預覽)
  python tools/dist_viewer.py --text          # 只在終端機印出文字
  python tools/dist_viewer.py COM4            # 自己指定序列埠

FPGA 每色輸出一行 (相連的同色像素算一個物體)，1~3 號一定會印，4 號以後有物體才印，四色合計最多 64 個，例如:
  R1:S D=00346 W=080 H=080 X=239 Y=139 N=006400 | R2:R D=00350 ... | R3:- ...
  G1:C ... / B1:T ... / Y1:- ...
  形狀: S 正方形  R 長方形  C 圓形  T 三角形  ? 無法判斷 (距離印 0)  - 沒偵測到

視窗中按鍵 (會直接轉送給 FPGA):
  s 快照   c 校正 (任一方塊放在 30 cm 處)   C 第二點校正 (同一方塊放在 60 cm 處)   r 重新初始化相機   i 資訊
  t / T  顏色門檻 -/+8      m / M  色差 -/+8      P / p  相機測試彩條 開 / 關      q 離開
"""
import argparse
import re
import sys
import threading
import time

import board_port

try:
    import serial
except ImportError as e:
    board_port.missing(e)

IMG_W, IMG_H = 160, 120
IMG_BYTES = IMG_W * IMG_H
IMG_TAIL = b"\r\nEND\r\n"     # 快照資料後面固定接這幾個位元組，用來確認中間沒有掉資料
OBJ_RE = re.compile(r"([RGBY])(\d{1,2}):(.) D=(\d+) W=(\d+) H=(\d+) X=(\d+) Y=(\d+) N=(\d+)")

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
        self.last_rx = time.time()
        self.buf = bytearray()
        threading.Thread(target=self._reader, daemon=True).start()

    def send(self, ch):
        try:
            self.ser.write(ch.encode("ascii"))
        except (serial.SerialException, OSError) as e:
            print(f"送不出去: {e}")

    def _reader(self):
        while self.running:
            try:
                data = self.ser.read(4096)
            except (serial.SerialException, OSError) as e:      # USB 線被拔掉
                print(f"連線中斷: {e}")
                self.running = False
                return
            if data:
                self.last_rx = time.time()
                self.buf += data
                self._parse()

    def silent(self):
        """超過 2 秒沒有收到任何資料"""
        return time.time() - self.last_rx > 2.0

    def _parse(self):
        while True:
            nl = self.buf.find(b"\n")
            if nl < 0:
                return
            line = self.buf[:nl].decode("ascii", "backslashreplace").strip()
            if line.startswith("IMG "):
                need = nl + 1 + IMG_BYTES + len(IMG_TAIL)
                if len(self.buf) < need:
                    return                      # 等待影像資料收齊
                if self.buf[need - len(IMG_TAIL):need] != IMG_TAIL:     # 傳輸中掉了資料，這張不要
                    end = self.buf.find(IMG_TAIL, nl + 1)
                    del self.buf[:end + len(IMG_TAIL) if end >= 0 else need]
                    print("快照資料不完整，略過這張")
                    continue
                img = bytes(self.buf[nl + 1:nl + 1 + IMG_BYTES])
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
                with self.lock:                                     # 每行一色，換掉該色原來的全部物體
                    self.objs = {k: o for k, o in self.objs.items() if k[0] != found[0][0]}
                    for col, idx, shp, d, w, h, x, y, n in found:
                        self.objs[col + idx] = dict(color=col, shape=shp, d=int(d), w=int(w), h=int(h),
                                                    x=int(x), y=int(y), n=int(n), valid=shp != "-")
            elif line.startswith("INFO"):
                with self.lock:
                    self.info = line
            print(line)


def caption(o):
    """例如「紅正方形 34.6cm」；認不出形狀時 FPGA 送的距離是 0，不顯示"""
    dist = f" {o['d'] / 10:.1f}cm" if o["d"] else ""
    return COLORS[o["color"]][0] + SHAPES.get(o["shape"], "") + dist


def describe(objs):
    keys = sorted((k for k, o in objs.items() if o["valid"]), key=lambda k: ("RGBY".index(k[0]), int(k[1:])))
    if len(keys) > 6:                                               # 太多就只寫數量，每一個的內容看畫面上的標籤
        return f"共 {len(keys)} 個: " + "  ".join(f"{COLORS[c][0]} {n}" for c in "RGBY" if (n := sum(k[0] == c for k in keys)))
    return "   ".join(caption(objs[k]) for k in keys) if keys else "未偵測到方塊"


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
    rects, labels = {}, {}                             # 'R1' -> 外框、標籤，第一次出現時才建立
    title = ax.set_title("等待資料…")
    info_txt = fig.text(0.01, 0.01, "", fontsize=7, family="monospace")
    ax.set_xticks([]); ax.set_yticks([])

    def on_key(ev):
        if ev.key == "q":
            plt.close(fig)
        elif ev.key and len(ev.key) == 1 and ev.key in "scCritTmMpP":
            link.send(ev.key)

    fig.canvas.mpl_connect("key_press_event", on_key)

    last_seq = -1
    last_req = 0.0
    if auto:
        link.send("s")
    while plt.fignum_exists(fig.number):
        with link.lock:
            objs, info, img, seq = dict(link.objs), link.info, link.image, link.image_seq
        if not link.running or link.silent():
            objs = {}                                  # 不留著舊的距離
        if img is not None and seq != last_seq:
            im.set_data(rgb332_to_array(img))
            last_seq = seq
            if auto and link.running:
                link.send("s"); last_req = time.time()
        if auto and link.running and time.time() - last_req > 2.0:      # 逾時重送
            link.send("s"); last_req = time.time()
        for key in {k for k, o in objs.items() if o["valid"]} | set(rects):
            o = objs.get(key)
            if key not in rects:
                col = COLORS[key[0]][1]
                rects[key] = ax.add_patch(patches.Rectangle((0, 0), 0, 0, fill=False, ec=col, lw=2, visible=False))
                labels[key] = ax.text(0, 0, "", color="black", fontsize=9, visible=False,
                                      bbox=dict(facecolor=col, alpha=0.85, pad=1.5, lw=0))
            if o and o["valid"]:
                x0 = (o["x"] - o["w"] / 2) / 4
                y0 = (o["y"] - o["h"] / 2) / 4
                rects[key].set_bounds(x0, y0, o["w"] / 4, o["h"] / 4)
                labels[key].set_position((x0, max(y0 - 2, 3)))
                labels[key].set_text(caption(o))
                rects[key].set_visible(True); labels[key].set_visible(True)
            else:
                rects[key].set_visible(False); labels[key].set_visible(False)
        title.set_text("連線中斷，請重新插 USB 線再執行一次" if not link.running else
                       "沒有收到資料: 檢查序列埠編號、板子有沒有燒錄" if link.silent() else describe(objs))
        info_txt.set_text(info)
        plt.pause(0.05)
    link.running = False


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", help="序列埠，例如 COM4 或 /dev/ttyUSB1；不給就自動找板子")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--auto", action="store_true", help="連續要求快照")
    ap.add_argument("--text", action="store_true", help="只印文字，不開視窗")
    a = ap.parse_args()
    a.port = a.port or board_port.find_port()

    try:
        link = Link(a.port, a.baud)
    except serial.SerialException as e:
        sys.exit(f"打不開 {a.port}: {e}\n(確認編號正確，而且沒有其他程式正在用這個序列埠)")
    link.send("i")
    if a.text:
        warned = False
        try:
            while link.running:
                time.sleep(0.5)
                if link.silent() and not warned:
                    print("沒有收到資料: 檢查序列埠編號、板子有沒有燒錄")
                warned = link.silent()
        except KeyboardInterrupt:
            pass
    else:
        try:
            import matplotlib.pyplot as plt
            plt.rcParams["font.sans-serif"] = ["Microsoft JhengHei", "Noto Sans CJK TC", "DejaVu Sans"]
        except ImportError as e:
            board_port.missing(e)
        run_gui(link, a.auto)


if __name__ == "__main__":
    main()
