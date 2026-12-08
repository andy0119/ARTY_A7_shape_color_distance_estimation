# Arty A7-100T 彩色方塊辨識與測距　使用手冊

用一顆 OV5640 相機在 Arty A7-100T 上同時辨識**紅、綠、藍、黃**四色方塊，判斷**形狀**（正方形 / 長方形 / 圓形 / 三角形），並估測**距離**。
結果即時顯示在 **HDMI 螢幕**（例如「紅_正方形_距離29.5cm」），同時經 USB 序列埠輸出到電腦。

| 硬體 | HDMI 畫面 |
|---|---|
| <img src="docs/images/hardware.jpg" width="300"> | <img src="docs/images/hdmi_result.jpg" width="520"> |

更詳細的圖文步驟見 [docs/boot_manual.pdf](docs/boot_manual.pdf)。

## 1. 準備

| 項目 | 說明 |
|---|---|
| Arty A7-100T | FPGA 開發板 |
| PMOD-CAMERA v1.0（OV5640） | 插 **JC + JD** |
| PMOD-HDMI v1.1 | 插 **JB**，HDMI 線接螢幕 |
| micro-USB 線 | 供電、燒錄、序列埠 |
| 電腦 | 裝好 Vivado（燒錄用）與序列埠程式（PuTTY 等） |
| 方塊 | 2 cm，紅 / 綠 / 藍 / 黃，每種顏色最多 3 個 |

## 2. 接線

**插拔模組前一定要先拔掉 micro-USB 斷電。**

- 相機模組插在 JC + JD，HDMI 模組插在 JB。
- 對齊 Pmod 腳位：6、12 腳是 3.3 V，5、11 腳是 GND，不要插反或錯位。
- 相機兩排腳誰對到上排不用管，FPGA 開機會自動判斷。

## 3. 開機與燒錄

1. 接上 micro-USB，打開 HDMI 螢幕。
2. 打開裝置管理員 → 連接埠，找到 **USB Serial Port (COMX)**，記下 X。
3. 開序列埠程式：Serial、**COMX**、**921600**、Flow control None。
4. 燒錄 bitstream（已編好的檔案在 `bitstream/arty_ov5640_distance.bit`）：
   - Vivado Hardware Manager → Open Target → Auto Connect → Program Device，選上面的 `.bit`；或
   - 在專案資料夾執行：
     ```powershell
     vivado -mode batch -source scripts/program.tcl
     ```
5. 燒錄完成後序列埠會印出：
   ```
   == Arty A7 + OV5640 color block distance meter ==
   INFO F=0640x0480 FPS=015 PCLK=28000kHz K=013800 TH=096 MG=024 INIT=1 ID=5640 ERR=000 MAP=0 TRY=001
   ```
   看到 `ID=5640`、`ERR=000`、`FPS` 不為 0，且 HDMI 有畫面，就是正常。

> 板子斷電後設定會消失，每次開機都要重新燒錄。

## 4. 量測

1. 把方塊**正面朝向鏡頭**放在畫面中（在畫面內轉任何角度都可以）。
2. HDMI 畫面上每個方塊會出現同顏色的外框，上方標籤顯示「顏色_形狀_距離」。
3. 板上 LED0～LED3 分別在偵測到紅 / 綠 / 藍 / 黃時亮起。

### 校正（第一次使用或換了方塊大小時）

1. 把任一個方塊放在離鏡頭 **30 cm** 處（量鏡頭到方塊正面）。
2. 按 **BTN1**（或在序列埠送 `c`）。
3. FPGA 以畫面中最大的方塊為準，四種顏色共用同一個校正值，序列埠 `INFO` 的 `K=` 會更新。

未校正時使用預設值 `K=013800`（2 cm 方塊）。

## 5. 開關、按鍵與序列埠指令

| 控制 | 功能 |
|---|---|
| SW0 | HDMI 正負端對調（預設放下；沒畫面時再切） |
| SW1 | 往上 = 除錯模式（序列埠改輸出形狀特徵值） |
| SW2 | 放下 = 立體方塊（預設）；往上 = 平的彩色紙片 |
| SW3 | 往上 = 把判定為目標的像素塗成洋紅色（調門檻用） |
| BTN0 / `s` | 快照（160x120 影像傳到電腦） |
| BTN1 / `c` | 校正 |
| BTN2 / `r` | 重新初始化相機 |
| BTN3 / `i` | 印出 INFO |
| `t` / `T` | 飽和度門檻 TH −8 / +8（預設 96） |
| `m` / `M` | 彩度門檻 MG −8 / +8（預設 24） |

### 調整顏色門檻

把 SW3 往上，看 HDMI 畫面上的洋紅色：

- 背景也出現洋紅雜點 → 按 `T` 或 `M` 提高門檻。
- 方塊沒有被塗滿 → 按 `t` 或 `m` 降低門檻。

## 6. 序列埠輸出

每 3 個影格輸出一次，每種顏色一行、每行三個物體：

```
R1:S D=00346 W=080 H=080 X=239 Y=139 N=006400 | R2:R D=00346 ... | R3:- ...
G1:C D=00350 W=079 H=079 X=450 Y=140 N=005013 | G2:- ... | G3:- ...
```

| 欄位 | 意義 |
|---|---|
| `R1`～`R3` | 紅色第 1～3 個物體（`G` 綠、`B` 藍、`Y` 黃） |
| 冒號後 | 形狀：`S` 正方形、`R` 長方形、`C` 圓形、`T` 三角形、`?` 無法判斷、`-` 沒偵測到 |
| `D` | 距離（mm） |
| `W` / `H` | 外框寬、高（像素） |
| `X` / `Y` | 中心位置（像素） |
| `N` | 像素數 |

### 電腦端檢視工具（選用）

可以看到快照，以及每個方塊的外框、形狀與距離：

```powershell
pip install pyserial numpy matplotlib
python tools/dist_viewer.py COMX --auto
```

使用前要先關掉 PuTTY，否則序列埠會被佔住。

## 7. 安全關閉

1. 關掉序列埠程式（PuTTY 或檢視工具）。
2. Vivado Hardware Manager 選 **Close Server**，讓 Vivado 放開板子。
3. 拔掉 micro-USB 斷電。
4. 斷電後才可以拔相機與 HDMI 模組。

## 8. 問題排除

| 狀況 | 處理方式 |
|---|---|
| `ID=FFFF` 且 `TRY` 一直增加 | 相機沒插好：斷電後重新插緊 JC + JD |
| `PCLK=0` 或 `FPS=000` | 相機沒有輸出影像：按 BTN2 重新初始化，不行就斷電重插 |
| HDMI 沒畫面 | 確認模組插在 JB、螢幕輸入源正確，再切 SW0 試試 |
| 序列埠沒有文字 | 確認 COM 號碼與鮑率 921600；按 BTN3 印出 INFO |
| 方塊抓不到或抓不完整 | 依「調整顏色門檻」降低門檻；避免強光反射 |
| 背景被誤判成方塊 | 提高門檻；背景避免出現同樣顏色 |
| 距離整體偏大或偏小 | 重新校正（30 cm + BTN1） |
| 用平的紙片時距離偏遠 | 把 SW2 往上 |

## 自行編譯（選用）

需要 Vivado 2019.1 以後的版本（免費版即可）。在專案資料夾執行：

```powershell
vivado -mode batch -source scripts/build.tcl
```

產出 `build/arty_ov5640_distance.bit`。想用 GUI 的話，在 Vivado Tcl Console 執行 `source scripts/create_project.tcl`。
