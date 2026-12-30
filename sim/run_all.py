#!/usr/bin/env python3
"""
一次跑完所有模擬，最後印出每個測試有沒有通過

  python sim/run_all.py                    # 全部 (約 3 分鐘)
  python sim/run_all.py tb_shape tb_fb     # 只跑指定的
  python sim/run_all.py -j 2               # 同時最多跑 2 個 (預設是處理器執行緒數的一半)

用 Vivado 內建的模擬器，會自動找安裝位置；找不到時用 --vivado 指定，例如
  python sim/run_all.py --vivado C:/AMDDesignTools/2025.2/Vivado/bin
每個測試的紀錄在 sim/out/<測試名稱>/，失敗時看裡面的 xsim.txt
"""
import argparse
import glob
import os
import re
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

SIM = Path(__file__).resolve().parent
ROOT = SIM.parent
OUT = SIM / "out"
# 可以拆開同時跑的測試: 名稱 -> (參數檔, 幾部分)
PARTS = {"tb_camera": ("part.txt", 6), "tb_probe": ("case.txt", 3)}
SLOW = ["tb_many", "tb_top", "tb_probe", "tb_camera", "tb_hdmi", "tb_fb"]         # 先跑久的，總時間比較短


def find_vivado(given):
    exe = "xvlog.bat" if os.name == "nt" else "xvlog"
    if given:
        found = [Path(given)] if (Path(given) / exe).exists() else []
    else:
        w = shutil.which("xvlog")
        found = [Path(w).parent] if w else [Path(p).parent for pat in (
            "C:/AMDDesignTools/*/Vivado/bin/", "C:/Xilinx/Vivado/*/bin/", "C:/Xilinx/*/Vivado/bin/",
            "/opt/Xilinx/Vivado/*/bin/", "/tools/Xilinx/Vivado/*/bin/", "/opt/Xilinx/*/Vivado/bin/",
        ) for p in sorted(glob.glob(pat + exe), reverse=True)]
    if not found:
        sys.exit("找不到 Vivado 的模擬器，請用 --vivado 指定 bin 資料夾")
    return found[0]


def run(job):
    """回傳 (名稱, 有沒有過, 秒, 說明)"""
    name, tb, part, bindir = job
    t0 = time.time()
    d = OUT / name
    shutil.rmtree(d, ignore_errors=True)
    d.mkdir(parents=True, exist_ok=True)
    if part is not None:
        (d / PARTS[tb][0]).write_text(str(part))
    src = sorted((ROOT / "rtl").glob("*.v")) + [SIM / "xilinx_stubs.v", SIM / "ov5640_model.v", SIM / f"{tb}.v"]
    ext = ".bat" if os.name == "nt" else ""
    for log, cmd in (("xvlog.txt", ["xvlog", "-i", ROOT / "rtl", "-i", SIM, *src]),
                     ("xelab.txt", ["xelab", tb, "-s", "t", "-timescale", "1ns/1ps"]),
                     ("xsim.txt", ["xsim", "t", "-R"])):
        with open(d / log, "wb") as f:
            r = subprocess.run([str(bindir / (cmd[0] + ext)), *map(str, cmd[1:])], cwd=d, stdout=f, stderr=subprocess.STDOUT)
        if r.returncode and log != "xsim.txt":
            return name, False, time.time() - t0, f"{log[:-4]} 失敗，看 sim/out/{name}/{log}"
    text = (d / "xsim.txt").read_text(encoding="utf-8", errors="replace")
    fails = re.findall(r"^FAIL .*", text, re.M)
    if tb == "tb_probe":                                               # 這個由 PC 程式判斷
        r = subprocess.run([sys.executable, str(SIM / "check_probe.py"), str(d / "probe.hex"), str(part)], capture_output=True,
                           text=True, encoding="utf-8", errors="replace")
        text, fails = r.stdout + r.stderr, re.findall(r"^FAIL .*", r.stdout, re.M)
        (d / "check.txt").write_text(text, encoding="utf-8")
        if "No module named" in text:
            fails = ["需要 numpy: pip install numpy"]
    ok = bool(re.search(r"^PASS", text, re.M)) and not fails
    return name, ok, time.time() - t0, "" if ok else (fails[0].strip()[:100] if fails else f"沒有印出 PASS，看 sim/out/{name}/xsim.txt")


def main():
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("tests", nargs="*", help="測試名稱，例如 tb_shape；不給就全部跑")
    ap.add_argument("-j", type=int, default=max(1, (os.cpu_count() or 2) // 2), help="同時最多跑幾個")
    ap.add_argument("--vivado", help="Vivado 的 bin 資料夾")
    a = ap.parse_args()
    bindir = find_vivado(a.vivado)
    every = sorted(p.stem for p in SIM.glob("tb_*.v"))
    bad = [t for t in a.tests if t not in every]
    if bad:
        sys.exit(f"沒有這個測試: {' '.join(bad)}\n可以用的: {' '.join(every)}")
    tests = sorted(a.tests or every, key=lambda t: SLOW.index(t) if t in SLOW else 99)
    jobs = []
    for t in tests:
        if t in PARTS:
            jobs += [(f"{t}_{i}", t, i, bindir) for i in range(PARTS[t][1])]
        else:
            jobs.append((t, t, None, bindir))
    print(f"{len(jobs)} 個測試，同時跑 {a.j} 個，使用 {bindir}")
    t0, res = time.time(), []
    with ThreadPoolExecutor(a.j) as ex:
        for name, ok, sec, msg in ex.map(run, jobs):
            print(f"{'PASS' if ok else 'FAIL'}  {name:<13} {sec:4.0f} 秒  {msg}", flush=True)
            res.append(ok)
    print(f"{sum(res)} / {len(res)} 通過，共 {time.time() - t0:.0f} 秒")
    sys.exit(not all(res))


if __name__ == "__main__":
    main()
