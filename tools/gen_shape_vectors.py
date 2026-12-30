#!/usr/bin/env python3
"""
產生 sim/shape_vectors.vh (給 sim/tb_shape.v 用的測試資料)，只需要標準函式庫:
  python tools/gen_shape_vectors.py

把 2 cm 的正方形、長方形 (30/40/60 x 20)、圓形、三角形 (底 35 x 高 20)，以各種距離、位置、旋轉角度
用針孔模型投影到 640x480，再算出 blob_tracker 會給的特徵。平面 (高 0) 與立體 (高 20 mm) 各一組。
每筆最後附上正確形狀與正確的邊長 (像素 * 16)。
"""
import math
from pathlib import Path

F = 690
ROOT = Path(__file__).resolve().parent.parent


def hull(pts):
    pts = sorted(set(pts))

    def half(ps):
        o = []
        for p in ps:
            while len(o) > 1 and ((o[-1][0] - o[-2][0]) * (p[1] - o[-2][1]) -
                                  (o[-1][1] - o[-2][1]) * (p[0] - o[-2][0])) <= 0:
                o.pop()
            o.append(p)
        return o
    return half(pts)[:-1] + half(pts[::-1])[:-1]


def rot(pts, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [(x * c - y * s, x * s + y * c) for x, y in pts]


def rect(a, b):
    return [(-a / 2, -b / 2), (a / 2, -b / 2), (a / 2, b / 2), (-a / 2, b / 2)]


def triangle(a, h):
    return [(0, -h * 2 / 3), (a / 2, h / 3), (-a / 2, h / 3)]


def regular(n, r):
    return [(r * math.sin(2 * math.pi * i / n), -r * math.cos(2 * math.pi * i / n)) for i in range(n)]


def features(poly):
    """逐列掃描，和 blob_tracker 一樣丟掉不到 4 像素的列"""
    rows = []
    for y in range(math.ceil(min(p[1] for p in poly)), math.floor(max(p[1] for p in poly)) + 1):
        xs = []
        for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]):
            if y0 != y1 and min(y0, y1) <= y <= max(y0, y1):
                xs.append(x0 + (x1 - x0) * (y - y0) / (y1 - y0))
        if xs and math.floor(max(xs)) - math.ceil(min(xs)) >= 3:
            rows.append((y, math.ceil(min(xs)), math.floor(max(xs))))
    x0, x1 = min(r[1] for r in rows), max(r[2] for r in rows)
    y0, y1 = rows[0][0], rows[-1][0]
    p0, p1 = min(l + y for y, l, r in rows), max(r + y for y, l, r in rows)
    m0, m1 = min(l - y for y, l, r in rows), max(r - y for y, l, r in rows)
    w, h, n = x1 - x0 + 1, y1 - y0 + 1, sum(r - l + 1 for y, l, r in rows)
    c = [max(0, v) for v in (p0 - x0 - y0, x1 + y1 - p1, x1 - y0 - m1, m0 - x0 + y1)]
    octa = w * h - sum(k * (k + 1) for k in c) // 2
    asym = abs(c[0] - c[1]) + abs(c[2] - c[3])
    return w, h, n, p1 - p0, m1 - m0, octa, asym, (x0 + x1) // 2, (y0 + y1) // 2


def main():
    shapes = [("S", rect(20, 20)), ("R", rect(30, 20)), ("R", rect(40, 20)), ("R", rect(60, 20)),
              ("C", regular(72, 10)), ("T", triangle(35, 20))]
    out = []
    for height in (0, 20):
        for name, base in shapes:
            for z in (200, 350, 600):
                for dx, dy in ((0, 0), (80, 60), (-150, 100), (200, -120), (0, 150)):
                    for deg in range(0, 180, 19):
                        pts = [(320.3 + F * (dx * z / F + x) / zz, 240.2 + F * (dy * z / F + y) / zz)
                               for zz in ({z, z + height}) for x, y in rot(base, deg + 0.3)]
                        poly = hull(pts)
                        if (min(p[0] for p in poly) < 1 or max(p[0] for p in poly) > 638 or
                                min(p[1] for p in poly) < 1 or max(p[1] for p in poly) > 478):
                            continue
                        f = features(poly)
                        if f[2] >= 300:
                            out.append((int(height > 0),) + f + (ord(name), round(F * 20 / z * 16)))
    widths = (1, 11, 11, 20, 12, 12, 20, 12, 11, 11, 8, 15)
    lines = ["// 自動產生 (tools/gen_shape_vectors.py)，請勿手動修改",
             "// {立體, w, h, N, dp, dm, 八角形, 不對稱, cx, cy, 形狀, 邊長*16}",
             f"localparam integer NV = {len(out)};", f"localparam integer VW = {sum(widths)};",
             "reg [VW-1:0] vec [0:NV-1];", "initial begin"]
    for i, v in enumerate(out):
        bits = 0
        for x, wd in zip(v, widths):
            assert 0 <= x < 1 << wd
            bits = bits << wd | x
        lines.append(f"    vec[{i}] = {sum(widths)}'h{bits:X};")
    lines += ["end", ""]
    (ROOT / "sim" / "shape_vectors.vh").write_text("\n".join(lines), encoding="utf-8", newline="\n")
    print(f"OK: {len(out)} 筆")


if __name__ == "__main__":
    main()
