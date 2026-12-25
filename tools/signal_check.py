#!/usr/bin/env python3
"""
相機訊號檢查 (不需要示波器)

  python -m pip install pyserial numpy
  python tools/signal_check.py                 # 約 5 秒，先關掉 PuTTY 和 dist_viewer (自動找板子的序列埠)
  python tools/signal_check.py COM4            # 自己指定序列埠
  python tools/signal_check.py --save raw.bin  # 另外把錄到的資料存檔
  python tools/signal_check.py --load raw.bin  # 分析存檔，不用接板子

FPGA 用 100 MHz 把相機的 PCLK、HREF、VSYNC、D0~D7 錄下來 (rtl/sig_probe.v)，每次 20.48 us。
相機每個 PCLK 送一個 byte，取樣點落在 PCLK 週期裡的位置每次都不同，把所有週期疊起來，
就能算出資料在 PCLK 下降緣之後多久變化 (誤差約 0.5 ns)。可以回答兩個問題:
  1. FPGA 在 PCLK 上升緣取樣，那時候資料穩定嗎？和 constraints/arty_a7_100t.xdc 的假設一樣嗎？
  2. 排線有沒有接好？ (某一條沒有訊號、兩條黏在一起)
"""
import argparse
import sys
import time

import board_port

try:
    import numpy as np
except ImportError as e:
    board_port.missing(e)

N = 2048
HEAD, TAIL = b"WAV 2048\r\n", b"\r\nEND\r\n"
TS = 10.0                       # 取樣間隔 (ns)
XDC_MIN, XDC_MAX = -2.0, 6.0    # 約束檔的假設: 資料在 PCLK 下降緣之後幾 ns 變化
BARS, PLAIN = 8, 4              # 測試彩條錄幾次、一般畫面錄幾次


def decode(raw):
    a = np.frombuffer(raw, dtype=np.uint8).reshape(-1, 2).astype(int)
    s = {f"D{b}": a[:, 0] >> b & 1 for b in range(8)}
    s.update(VSYNC=a[:, 1] & 1, HREF=a[:, 1] >> 1 & 1, PCLK=a[:, 1] >> 2 & 1)
    return s


def edges(v, d):
    """d = +1 上升緣、-1 下降緣、0 兩種；回傳時間 (以取樣點為單位，介於兩點中間)"""
    x = np.diff(v)
    return np.flatnonzero(x != 0 if d == 0 else x == d) + 0.5


def fit_clock(p):
    """PCLK 的 (週期, 上升緣位置, 下降緣位置, 不規則的邊緣數)，單位是取樣點；沒有時脈回傳 None"""
    r, f = edges(p, 1), edges(p, -1)
    if len(r) < 50 or len(f) < 50:
        return None
    dr = np.diff(r)
    T = dr[np.abs(dr - np.median(dr)) < 1.1].mean()
    n = np.concatenate([[0], np.cumsum(np.round(dr / T))])
    T, a = np.polyfit(n, r, 1)
    bad = int(np.sum(np.abs(r - a - T * n) > 0.9) + np.sum(np.diff(n) != 1))
    m = np.round((f - a) / T - 0.5)
    b = np.mean(f - T * m)
    return T, a, b, bad


def after_fall(t, T, b):
    """時間 t 在最近的 PCLK 下降緣之後多久 (取樣點，-T/2 ~ T/2)"""
    ph = np.exp(2j * np.pi * (t - b) / T).mean()
    c = np.angle(ph) / (2 * np.pi) * T                      # 先找大概的中心，再在附近取平均
    return c + (((t - b - c) + T / 2) % T - T / 2)


def analyse(caps, plain, map_sel=None):
    """caps = 測試彩條的錄製、plain = 一般畫面的錄製 (各為 decode 的結果)；回傳 (報告文字, 是否正常)"""
    out, ok = [], True
    alls = caps + plain
    clk = [fit_clock(c["PCLK"]) for c in alls]
    names = [f"D{b}" for b in range(8)]

    def level(n):
        return int(round(np.mean([c[n].mean() for c in alls])))

    def pin(n):                                              # 在 Pmod 上的位置
        if map_sel is None:
            return ""
        idx = {"D7": 0, "D5": 1, "D3": 2, "D1": 3, "D6": 4, "D4": 5, "D2": 6, "D0": 7}.get(n)
        port = "JD"
        if idx is None:
            idx, port = {"PCLK": 1, "HREF": 2, "VSYNC": 6}[n], "JC"
        if map_sel:
            idx ^= 4
        return f" ({port} 的第 {idx + 1 if idx < 4 else idx + 3} 腳)"

    good = [k for k in clk if k]
    if not good:
        out.append(f"PCLK   沒有訊號，一直是 {level('PCLK')}{pin('PCLK')}: 相機沒有在送影像，先看 LD0 是不是綠燈，再按 BTN2 重新初始化")
        return "\n".join(out), False
    T = np.mean([k[0] for k in good])
    high = np.mean([(k[2] - k[1]) % k[0] / k[0] for k in good])
    bad = sum(k[3] for k in good)
    note = "正常" if bad == 0 and 0.3 < high < 0.7 else f"有 {bad} 個不規則的邊緣，檢查排線" if bad else "高低電位時間差太多"
    ok &= note == "正常"
    out.append(f"PCLK   {1000 / (T * TS):.2f} MHz，高電位佔 {high * 100:.0f} %，{note}")

    lo, hi, jit = [], [], [0.0]
    for n in ["HREF"] + names:
        t = {1: [], -1: []}
        for c, k in zip(alls, clk):
            if k:
                for d in (1, -1):
                    e = edges(c[n], d)
                    if len(e):
                        t[d].append(((e - k[2]) / k[0], k[0]))
        cnt = sum(len(x) for d in t for x, _ in t[d])
        if cnt == 0:
            ok = False
            out.append(f"{n:6s} 沒有變化，一直是 {level(n)}{pin(n)}: 檢查這條線")
            continue
        both = np.concatenate([x for d in t for x, _ in t[d]])
        ph = np.angle(np.exp(2j * np.pi * both).mean()) / (2 * np.pi)
        v = []
        if n == "HREF":                                      # 每次錄製只有一兩個變化，全部一起平均
            v.append((ph + ((both - ph + 0.5) % 1 - 0.5)).mean() * T * TS)
            t = {1: [], -1: []}
        for d in (1, -1):
            if t[d]:
                x = np.concatenate([x for x, _ in t[d]])
                x = (ph + ((x - ph + 0.5) % 1 - 0.5)) * T * TS
                if len(x) >= 40:
                    v.append(x.mean())
                    # 變化發生在兩個取樣點之間 (x 是中點)。沒有抖動時 x 只會分散在 ±半個取樣間隔內，超出的就是抖動
                    p0, p1 = np.percentile(x, [0.5, 99.5])
                    jit.append(max(0.0, p1 - TS / 2 - v[-1], v[-1] - p0 - TS / 2))
        if not v:
            out.append(f"{n:6s} 只變化 {cnt} 次，次數太少，不算時間{pin(n)}")
            continue
        if n != "HREF":
            lo.append(min(v)); hi.append(max(v))
        rng = f"{min(v):.1f}" if max(v) - min(v) < 0.1 else f"{min(v):.1f} ~ {max(v):.1f}"
        out.append(f"{n:6s} 在 PCLK 下降緣之後 {rng} ns 變化 ({cnt} 次)" + ("，次數少，僅供參考" if n == "HREF" else ""))

    for i in range(8):                                       # 兩條線黏在一起: 一般畫面裡還是永遠一樣
        for j in range(i):
            a, b = (np.concatenate([c[names[k]] for c in plain]) if plain else np.zeros(1) for k in (j, i))
            if np.sum(np.diff(a) != 0) > 100 and np.array_equal(a, b):
                ok = False
                out.append(f"D{j} 和 D{i} 永遠一樣{pin(names[j])}{pin(names[i])}: 可能碰在一起")

    if lo:
        a, b, j = min(lo), max(hi), max(jit)
        Tn = T * TS
        out.append(f"資料在下降緣之後 {a:.1f} ~ {b:.1f} ns 變化" + (f"，再加上抖動 ±{j:.1f} ns" if j >= 0.05 else ""))
        a, b = a - j, b + j
        if max(abs(a), abs(b)) > Tn / 3:
            ok = False
            out.append("-> 資料變化的時間靠近 PCLK 上升緣，FPGA 也在上升緣取樣，會讀錯。要把相機的 PCLK 反相 (暫存器 0x4740 的 bit 5)")
        else:
            out.append(f"-> 上升緣取樣時，資料已經穩定 {(1 - high) * Tn - b:.1f} ns，之後還會維持 {high * Tn + a:.1f} ns")
            if a >= XDC_MIN and b <= XDC_MAX:
                out.append(f"-> 和約束檔的假設 ({XDC_MIN:g} ~ {XDC_MAX:g} ns) 相符，不用改")
            else:
                ok = False
                out.append(f"-> 超出約束檔的假設 ({XDC_MIN:g} ~ {XDC_MAX:g} ns)，把 constraints/arty_a7_100t.xdc 的 set_input_delay "
                           f"改成 -max {max(b, XDC_MAX):.1f}、-min {min(a, XDC_MIN):.1f} 再編譯一次")
    return "\n".join(out), ok


def read_until(ser, buf, mark, sec):
    end = time.time() + sec
    while mark not in buf:
        if time.time() > end:
            return None
        buf += ser.read(4096)
    i = buf.find(mark)
    head = bytes(buf[:i])
    del buf[:i + len(mark)]
    return head


def capture(ser):
    """錄一次；傳輸中掉資料就再錄，最多 3 次"""
    for _ in range(3):
        buf = bytearray()
        ser.write(b"w")
        if read_until(ser, buf, HEAD, 3) is None:
            continue
        end = time.time() + 3
        while len(buf) < 2 * N + len(TAIL) and time.time() < end:
            buf += ser.read(4096)
        if len(buf) >= 2 * N + len(TAIL) and buf[2 * N:2 * N + len(TAIL)] == TAIL:
            return bytes(buf[:2 * N])
    sys.exit("FPGA 沒有回應: 檢查序列埠編號，以及燒的是不是新版的 .bit")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", help="序列埠，例如 COM4 或 /dev/ttyUSB1；不給就自動找板子")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--save", metavar="檔案", help="把錄到的資料存起來")
    ap.add_argument("--load", metavar="檔案", help="分析存起來的資料，不用接板子")
    a = ap.parse_args()
    if a.load:
        raw = open(a.load, "rb").read()
        m, raw = raw[0], raw[1:]
    else:
        try:
            import serial
        except ImportError as e:
            board_port.missing(e)
        a.port = a.port or board_port.find_port()
        try:
            ser = serial.Serial(a.port, a.baud, timeout=0.05)
        except serial.SerialException as e:
            sys.exit(f"打不開 {a.port}: {e}\n(確認編號正確，而且沒有其他程式正在用這個序列埠)")
        buf = bytearray()
        ser.write(b"i")
        if read_until(ser, buf, b" MAP=", 3) is None:
            sys.exit("FPGA 沒有回應: 檢查序列埠編號、板子有沒有燒錄")
        while not buf:
            buf += ser.read(16)
        m = 1 if buf[:1] == b"1" else 0
        print("錄製中 (HDMI 會出現彩條，約 5 秒)…")
        try:
            ser.write(b"P")
            time.sleep(1.0)
            raw = b"".join(capture(ser) for _ in range(BARS))
        finally:
            ser.write(b"p")
        time.sleep(1.0)
        raw += b"".join(capture(ser) for _ in range(PLAIN))
        if a.save:
            open(a.save, "wb").write(bytes([m]) + raw)
    caps = [decode(raw[i:i + 2 * N]) for i in range(0, len(raw), 2 * N)]
    text, ok = analyse(caps[:BARS], caps[BARS:], m)
    print(text)
    print("結果: 正常" if ok else "結果: 有問題，看上面的說明")


if __name__ == "__main__":
    main()
