# Arty A7-100T + OV5640 (PMOD-CAMERA V1.0) 彩色方塊辨識與測距

用一顆 OV5640 相機（DC-5M21-5640-B03-V1）在 Arty A7-100T 上**同時辨識紅、綠、藍、黃四色方塊**，
判斷每個方塊的**形狀**（正方形 / 長方形 / 圓形 / 三角形），並算出各自的**距離**。
全部影像處理都在 FPGA 內以 Verilog 串流方式完成（不用處理器、不需要 DDR 影格緩衝），
結果即時疊加在 **HDMI 畫面**（中文標籤，例如「紅_正方形_距離29.5cm」），同時經 USB-UART 輸出到 PC。

前提：每種顏色同時最多 **3 個**方塊（相連的同色像素算同一個物體），而且所有方塊**實際大小一樣**（預設 2 cm，校正一次即可全部通用）。

## 成果

| 硬體 | HDMI 輸出畫面 |
|---|---|
| <img src="docs/images/hardware.jpg" width="300"> | <img src="docs/images/hdmi_result.jpg" width="520"> |
| Arty A7-100T，JB 接 PMOD-HDMI，JC + JD 接 PMOD-CAMERA（OV5640） | 六個 2 cm 物體放在距鏡頭約 30 cm 的同一平面 |

上圖各物體的估測距離（實際距離約 30 cm，目測）：

| 物體 | 估測距離 | 誤差 |
|---|---|---|
| 黃色正方形 | 29.0 cm | −3.3% |
| 紅色長方形 | 29.5 cm | −1.7% |
| 紅色圓形 | 31.3 cm | +4.3% |
| 藍色正方形 | 31.4 cm | +4.7% |
| 紅色正方形（畫面角落） | 32.0 cm | +6.7% |
| 綠色正方形（畫面角落） | 32.7 cm | +9.0% |

形狀全部判斷正確，平均絕對誤差 1.5 cm（約 4.9%）。綠色方塊顏色較暗，部分像素沒被判成綠色、面積偏小，所以距離偏遠。

FPGA 資源（XC7A100T）：LUT 28,738（45.3%）、FF 19,019（15.0%）、Block RAM 57（42.2%）、DSP 157（65.4%），100 MHz 時序餘裕 0.89 ns。

開機、燒錄、校正與安全關閉的完整步驟見 [docs/boot_manual.pdf](docs/boot_manual.pdf)（原始檔 `docs/boot_manual.tex`）。

## 原理

單顆鏡頭沒有深度資訊，所以本專案用**針孔相機模型 + 已知大小的目標**：

```
        f_px × W_mm
  D  =  ───────────  =  K / w_px
            w_px
```

| 符號 | 意義 |
|---|---|
| `w_px` | 物體在畫面上的邊長（像素）：用輪廓面積 N 開根號換算，不受旋轉影響（正方形 √N，圓形直徑 1.128√N，正三角形邊長 1.520√N，長方形用外框短邊） |
| `W_mm` | 物體實際寬度 |
| `f_px` | 鏡頭焦距（以像素為單位） |
| `K` | 校正常數 = `f_px × W_mm`，**按一次校正鍵就能量出來**，不必知道焦距 |

校正：把任一個方塊放在離鏡頭 `CAL_DIST_MM`（預設 300 mm）的地方，按 **BTN1**（或送 `c`），
FPGA 取畫面中最大的方塊設定 `K = 300 × w_px`，四種顏色共用。之後方塊前後移動，距離就會跟著更新。

### 形狀判斷

FPGA 統計每個物體的輪廓面積 N（每一列最左到最右的寬度總和，不受內部反光破洞影響）、外框寬高 W、H，
以及 x+y、x−y 兩個 45 度方向的範圍。外框再切掉四個 45 度角得到「八角形外框」，四個切角的大小也拿來比對稱性。

- **對角線比** `g = diag / (2×(W+H))`：正放的方形 ≈ 1.0，圓形 ≈ 0.71
- **填滿率** `f = N / (W×H)`：正放的方形 1.0，圓形 0.785，三角形 ≈ 0.5
- **八角形填滿率** `o = N / 八角形面積`：方形（任何角度）0.71～1.0，圓形 0.95，三角形 ≈ 0.7
- **不對稱度** `a = (|左上切角−右下切角| + |右上切角−左下切角|) / (W+H)`：
  方形、長方形、圓形都是中心對稱，a = 0；三角形在任何角度 a ≥ 0.33

| 形狀 | 判斷條件（由上往下，先符合的先用） | 輸出 |
|---|---|---|
| 沒偵測到 | — | `-` |
| 太小 | 外框邊長 < 12 px | `?` |
| 三角形 | f ≥ 0.35，且 a ≥ 0.30 或（a ≥ 0.15 且 f + o < 1.25） | `T` |
| 正方形 / 長方形（正放） | g ≥ 0.82 且 f ≥ 0.65（長寬比 > 1.4 為長方形） | `S` / `R` |
| 正方形 / 長方形（看到側面） | f ≥ 0.86（方塊加上側面變成六角形） | `S` / `R` |
| 圓形 | o ≥ 0.88 且 f ≥ 0.70 | `C` |
| 正方形 / 長方形（斜放） | f + o ≥ 1.22 | `S` / `R` |
| 三角形 | f ≥ 0.35 | `T` |
| 其他 | 其餘情況 | `?` |

## 處理流程

```
OV5640 ──DVP──> cam_capture ──RGB565──> color_detect ─┬─ 紅 blob_tracker  ─┐
   ^               (PCLK 域)              (四色判斷)    ├─ 綠 blob_tracker  ─┤ 外框 + 像素數
   │                                                    ├─ 藍 blob_tracker  ─┤
   │                                                    └─ 黃 blob_tracker  ─┘
   │                                                              │ (跨到 100 MHz 域)
   │                                    shape_classify ◄──────────┤
   │                                    distance_multi ◄──────────┘
   │                                          ├──> report ──UART──> PC
   │                                          └──> ovl_prep (標籤文字)
   │                                                    │
   │       hdmi_fb (320x240 畫面緩衝) ──> hdmi_out (外框 + 中文標籤) ──> tmds_enc ──> PMOD-HDMI
   └── SCCB 初始化 (ov5640_ctrl)        snapshot_buf (160x120 快照) ──> report
```

| 檔案 | 功能 |
|---|---|
| `rtl/top.v` | 頂層、按鍵/指令、跨時脈域、FPS/PCLK 量測、LED |
| `rtl/clk_gen.v` | MMCM：100 MHz 系統時脈 + 24 MHz XCLK；HDMI 25 MHz 像素 / 125 MHz 序列時脈 |
| `rtl/sccb_master.v` | SCCB（I²C）讀寫，16-bit 暫存器位址 |
| `rtl/ov5640_ctrl.v` | 上電時序、讀晶片 ID、寫入暫存器表 |
| `rtl/ov5640_regs.vh` | OV5640 暫存器表（RGB565 640x480）**由 `tools/gen_tables.py` 產生** |
| `rtl/cam_capture.v` | DVP → 像素串流，自動偵測 VSYNC 極性 |
| `rtl/color_detect.v` | 四色同時分割（紅/綠/藍/黃），接四個追蹤器 |
| `rtl/blob_tracker.v` | 單色雜點濾波 + 每色 3 個物體槽：外框、像素數、輪廓面積、八角形面積、切角不對稱度 |
| `rtl/shape_classify.v` | 判斷形狀（不受旋轉影響），估計邊長給測距用，含立體側面補償 |
| `rtl/distance_multi.v` | 四色平滑 + 除法器求距離、校正 |
| `rtl/snapshot_buf.v` | 160x120 快照緩衝 |
| `rtl/report.v`, `rtl/report_tpl.vh` | UART 文字輸出 / 影像傾印 |
| `rtl/uart.v` | UART TX/RX、按鍵去彈跳 |
| `rtl/hdmi_fb.v` | 320x240 RGB565 畫面緩衝（BRAM） |
| `rtl/ovl_prep.v` | 準備每個物體的外框與 16 格標籤文字，送到像素時脈域 |
| `rtl/hdmi_out.v`, `rtl/tmds_enc.v` | 640x480 @ 60 Hz 時序、外框與文字疊加、TMDS 編碼與序列輸出 |
| `rtl/cjk_font.vh` | 標籤用的中文 16x16 字型 **由 `tools/gen_cjk_font.py` 產生** |
| `constraints/arty_a7_100t.xdc` | 腳位與時序約束 |
| `sim/tb_pipeline.v` | 測試平台（紅方、紅長方、綠圓、藍三角、破洞方塊、圓角方塊、斜放 20 度的黃方、側面補償） |
| `sim/tb_hdmi.v` | HDMI 測試平台：TMDS 解碼重建畫面，檢查外框與標籤 |
| `sim/tb_report.v` | UART 報告文字測試平台 |
| `sim/xilinx_stubs.v` | 給 Icarus 用的 MMCM / BUFG / ODDR 簡化模型 |
| `tools/dist_viewer.py` | PC 端檢視/校正工具 |
| `scripts/build.tcl`, `scripts/program.tcl` | 批次建置 / 燒錄 |
| `bitstream/arty_ov5640_distance.bit` | 已編好的 bitstream，可直接燒錄 |
| `docs/boot_manual.tex`, `docs/boot_manual.pdf` | Windows 開機手冊 |

## 接線

PMOD-CAMERA v1.0（MUSE LAB，鏡頭 DC-5M21-5640-B03）插在 **JC + JD**，PMOD-HDMI v1.1（MUSE LAB）插在 **JB**，HDMI 線接螢幕。
**插拔模組前一定要先拔掉 micro-USB 斷電。**

### 相機

相機板絲印（每支訊號腳有上下兩排文字）：

| 插座 | 一排 | 另一排 |
|---|---|---|
| JC | NC · PK(PCLK) · HR(HREF) · SCL · GND · 3V3 | NC · XK(XCLK) · US(VSYNC) · SDA · GND · 3V3 |
| JD | D7 · D5 · D3 · D1 · GND · 3V3 | D6 · D4 · D2 · D0 · GND · 3V3 |

從外觀無法確定哪一排對到 Pmod 的 1–4 腳，所以 FPGA 開機時會**自動判斷**：
先用接法 0（「PK HR SCL / D7 D5 D3 D1」那排 = Pmod 1–4 腳）讀晶片 ID，讀不到就換接法 1（上下排對調），
直到讀到 `0x5640`。UART 的 `INFO … MAP=` 會顯示用到的接法，`TRY=` 是嘗試次數。

- SCL / SDA 都是開汲極（只拉低、不推高）；試錯接法期間相機的影像輸出尚未開啟，不會互相對抗。
- 此相機板沒有 RESET / PWDN 腳，初始化只靠 SCCB 軟體重置（暫存器 0x3008）。
- JD 每支腳有 200 Ω 串聯電阻，資料線走 JD 沒問題。

### HDMI 輸出

- 640x480 @ 60 Hz（像素時脈 25 MHz）。畫面是相機影像（320x240 放大 2 倍）。
- 每個偵測到的方塊會畫上對應顏色的外框，上方標籤顯示顏色、形狀與距離，例如「紅_正方形_距離34.6cm」。
- 這片 PMOD-HDMI 的 TMDS 差動對是上下兩排同一行（JB1/JB7、JB2/JB8、JB3/JB9、JB4/JB10），
  不是 Arty 的 FPGA 差動對，所以每條線用兩支單端腳輸出互補訊號。
- 實測 JB1～JB4 那排是正端，已設為預設（SW0 放下）。換一片板子若沒畫面，再切 SW0（正負端對調）。

## 建置

需要 Vivado（2019.1 以後皆可，免費版即支援 xc7a100t）。

```powershell
vivado -mode batch -source scripts/build.tcl
```

產出 `build/arty_ov5640_distance.bit`，用 Hardware Manager 下載到板子，或在專案資料夾執行：

```powershell
vivado -mode batch -source scripts/program.tcl
```

不想自己編譯的話，`bitstream/arty_ov5640_distance.bit` 是已編好的版本。
想用 GUI：在 Vivado Tcl Console 執行 `source scripts/create_project.tcl`。

修改暫存器表或 UART 文字格式後要重新產生 `.vh`：

```powershell
python tools/gen_tables.py
```

### 模擬

`sim/tb_pipeline.v` 在畫面中放多個不同顏色與形狀的物體（含斜放 20 度的正方形），檢查外框、形狀（`S`/`R`/`C`/`T`/`-`）、邊長估計、距離與校正，最後印出 `PASS`。

- Vivado GUI：`create_project.tcl` 已把測試平台設為 sim top，直接按 **Run Simulation → Run Behavioral Simulation**，再 `run all`。
- Vivado 命令列（在專案資料夾執行）：
  ```powershell
  mkdir build\xsim -Force; cd build\xsim
  xvlog -i ..\..\rtl ..\..\sim\tb_pipeline.v ..\..\rtl\cam_capture.v ..\..\rtl\color_detect.v ..\..\rtl\blob_tracker.v ..\..\rtl\shape_classify.v ..\..\rtl\distance_multi.v
  xelab tb_pipeline -s tb_snap
  xsim tb_snap -R
  ```
  （`xvlog` 等指令在 `C:\AMDDesignTools\2025.2\Vivado\bin`，未加入 PATH 時請寫完整路徑）
- Icarus Verilog 等非 Xilinx 模擬器編譯完整 `top` 時要加入 `sim/xilinx_stubs.v`（MMCM/BUFG/ODDR 的簡化模型）；在 Vivado 裡不要加入這個檔案。

## 使用

1. 先開序列埠（PuTTY：Serial、**COMX**、**921600**、Flow control None），再用 Vivado 燒錄 bitstream。
2. 開機會印出：
   ```
   == Arty A7 + OV5640 color block distance meter ==
   INFO F=0640x0480 FPS=015 PCLK=28000kHz K=013800 TH=096 MG=024 INIT=1 ID=5640 ERR=000 MAP=0 TRY=001
   ```
   - `ID=5640` 且 `ERR=000` → 相機 I²C 正常（RGB LED 綠色），`MAP` 是偵測到的接法。
   - `ID=FFFF` 且 `TRY` 一直增加 → 兩種接法都讀不到，檢查相機有沒有插緊。
   - `F=0640x0480` 且 `FPS` 不為 0 → 影像資料正常。`PCLK=0` 表示相機沒有輸出影像。
3. 量測輸出（每 3 個影格輸出一次，每色一行、每行三個物體）：
   ```
   R1:S D=00346 W=080 H=080 X=239 Y=139 N=006400 | R2:R D=00346 W=080 H=040 X=539 Y=319 N=003200 | R3:- ...
   G1:C D=00350 W=079 H=079 X=450 Y=140 N=005013 | G2:- ... | G3:- ...
   B1:T ... / Y1:- ...（每色一行）
   ```
   `R1`～`R3` 是紅色第 1～3 個物體（`G` 綠、`B` 藍、`Y` 黃）；冒號後是形狀；
   `D` 距離 (mm)、`W/H` 外框寬高、`X/Y` 中心、`N` 像素數。
4. PC 工具（可看到快照、每個方塊的外框、形狀與距離）：
   ```powershell
   pip install pyserial numpy matplotlib
   python tools/dist_viewer.py COMX --auto
   ```
   （PuTTY 要先關掉，否則 COMX 會被佔住）

### 開關 / 按鍵 / 指令

| 控制 | 功能 |
|---|---|
| SW0 | HDMI 正負端對調（預設放下；換板子沒畫面時再切） |
| SW1 | 1 = 除錯模式：UART 的 W/H/X/Y 改成形狀特徵 f/o/g/a（百分比），N 改成測距用的邊長（像素） |
| SW2 | 0 = 立體方塊側面補償（預設），1 = 平的紙片，不做補償 |
| SW3 | 快照與 HDMI 畫面中把偵測到的像素標成洋紅色（調門檻用） |
| BTN0 / `s` | 快照（160x120 影像傳到 PC） |
| BTN1 / `c` | 校正（任一方塊放在 300 mm 處，取畫面中最大的） |
| BTN2 / `r` | 重新初始化相機 |
| BTN3 / `i` | 印出 INFO |
| `t` / `T` | 最低飽和度 TH −8 / +8（TH/256 = (max−min)/max，預設 96 ≈ 0.38） |
| `m` / `M` | 最低彩度 MG −8 / +8（max−min，預設 24） |
| LED0–3 | 偵測到 紅 / 綠 / 藍 / 黃 方塊 |

## 調整建議

- **目標物**：用顏色鮮明、不反光的方塊，正面對著鏡頭；背景避免出現同樣的顏色（例如白牆或灰色桌面）。
- **形狀**：判斷的是方塊**正面的輪廓**，在畫面平面內轉任何角度都可以；
  但立方體若傾斜到同時看到兩三個面，輪廓就不再是正方形。
- **顏色判斷**：用色相＋飽和度，不看絕對亮度（暗的綠色、藍色方塊也抓得到）。
  開 SW3，HDMI 畫面上被判定為目標的像素會變洋紅色：背景也有洋紅雜點→按 `T`/`M` 提高；方塊沒被塗滿→按 `t`/`m` 降低。
- **精度**：距離誤差 ≈ 像素誤差 / w。目標在畫面中越大越準；寬 80 px 時 ±1 px ≈ ±1.3%。
- **校正距離**：改 `top.v` 的 `CAL_DIST_MM`；未校正時的預設 K 由 `OBJ_WIDTH_MM × FOCAL_PX` 決定。
- **PCLK 太快 / 影像錯亂**：在 `tools/gen_tables.py` 把 `0x3035` 由 `0x21` 改成 `0x41`（降一半）後重新產生。
- **影像上下或左右顛倒**：改 `0x3820` / `0x3821` 的 bit[2:1]（不影響測距，只影響快照方向）。

## 限制與延伸

- 單眼測距需要**已知大小**的目標；所有方塊要一樣大，換不同大小的方塊要重新校正。
- 每種顏色同時最多 3 個方塊；碰在一起（間隔 2 個像素以內）的同色方塊會被當成一個物體。
- 物體需要正面朝向鏡頭；在畫面平面內旋轉沒關係，但前後傾斜會讓面積變小、距離偏大。
- 陰影被算進輪廓時，邊長會變大、距離偏近。
- **立體側面補償**：方塊離畫面中心越遠，相機越會斜斜看到它的側面（同顏色），輪廓變大、距離偏近。
  FPGA 依物體中心離畫面中心的距離 (dx, dy) 修正：頂面邊長 = √(N × f / (f + |dx| + |dy|))，f = 690 px。
  用平的彩色紙片時把 SW2 往上撥關掉補償。
- 延伸方向：
  - 兩顆相機做**雙目立體視覺**（視差 → 深度），不需要已知物體大小；Arty 的 4 個 Pmod 剛好能接兩顆。
  - 加一支雷射點/線做**主動三角測距**：雷射點在畫面中的位置偏移 ↔ 距離，對任何物體都適用。
  - 加 Pmod OLED / 七段顯示器直接在板上顯示距離。
