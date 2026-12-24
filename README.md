# Arty A7-100T 彩色方塊辨識與測距　使用手冊

用一顆 OV5640 相機在 Arty A7-100T 上同時辨識**紅、綠、藍、黃**四色方塊，判斷**形狀**（正方形 / 長方形 / 圓形 / 三角形），並估測**距離**。
結果即時顯示在 **HDMI 螢幕**（例如「紅_正方形_距離29.5cm」），同時經 USB 序列埠輸出到電腦。

| 硬體 | HDMI 畫面 |
|---|---|
| <img src="docs/images/hardware.jpg" width="300"> | <img src="docs/images/hdmi_result.jpg" width="520"> |

更詳細的圖文步驟見 [docs/boot_manual.pdf](docs/boot_manual.pdf)（要修改請編輯同資料夾的 `boot_manual.docx`，再另存成 PDF）。

## 1. 準備

| 項目 | 說明 |
|---|---|
| Arty A7-100T | FPGA 開發板 |
| PMOD-CAMERA v1.0（OV5640） | 插 **JC + JD** |
| PMOD-HDMI v1.0 | 插 **JB**，HDMI 線接螢幕 |
| micro-USB 線 | 供電、燒錄、序列埠 |
| 電腦 | 裝好 Vivado（燒錄用）與序列埠程式（PuTTY 等） |
| 方塊 | 2 cm，紅 / 綠 / 藍 / 黃，每種顏色最多顯示 3 個（取最大的 3 個） |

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
     有自己編譯過（`build/` 裡有 `.bit`）就會燒自己編的，否則燒 `bitstream/` 裡附的；執行時會印出用的是哪一個。
5. 燒錄完成後序列埠會印出：
   ```
   == Arty A7 + OV5640 color block distance meter ==
   INFO F=0640x0480 FPS=015 PCLK=28000kHz K=013800 TH=096 MG=024 INIT=1 ID=5640 ERR=000 MAP=0 TRY=001 OFS=+0000
   ```
   看到 `ID=5640`、`ERR=000`、`FPS` 不為 0，且 HDMI 有畫面，就是正常。最後沒有 `OFS=` 表示燒到的是舊版，沒有第二點校正。

> 板子斷電後設定會消失，每次開機都要重新燒錄。不想每次燒的話，可以寫進板上的 Flash（會覆蓋 Flash 原本的內容，JP1 要插著才會從 Flash 開機）：
>
> ```powershell
> vivado -mode batch -source scripts/program_flash.tcl
> ```
>
> 預設的 Flash 型號是 S25FL128S。Arty A7 各版本用的不同，出現型號錯誤時，請看 `scripts/program_flash.tcl` 開頭的說明。

## 4. 量測

1. 把方塊**正面朝向鏡頭**放在畫面中（在畫面內轉任何角度都可以）。
2. HDMI 畫面上每個方塊會出現同顏色的外框，上方標籤顯示「顏色_形狀_距離」。
3. 板上標示 LD4～LD7 的四顆燈，分別在偵測到紅 / 綠 / 藍 / 黃時亮起。
4. RGB 燈 LD0：藍 = 初始化中，綠 = 相機正常，紅 = 讀不到相機、相機設定失敗，或超過 1 秒沒有影像。

可以量的距離大約到 **80 cm**，再遠方塊會小於 300 像素，被當成雜點濾掉。長方形以**短邊** 2 cm 計算距離。

### 校正（第一次使用或換了方塊大小時）

1. 把任一個方塊放在離鏡頭 **30 cm** 處（量鏡頭到方塊正面）。
2. 按 **BTN1**（或在序列埠送 `c`）。
3. FPGA 以畫面中最大的方塊為準，四種顏色共用同一個校正值，序列埠 `INFO` 的 `K=` 會更新。

未校正時使用預設值 `K=013800`（2 cm 方塊）。

#### 第二點校正（要量超過 30 cm 時建議做）

色彩門檻會讓方塊邊緣固定多抓或少抓一點點，方塊越遠、看起來越小，這個偏差的影響越大。再校正一點就能把它扣掉：

1. 先完成上面的 30 cm 校正。兩次校正都把方塊放在**畫面正中央**，而且畫面裡只留這一個方塊（中央看不到側面，誤差最小）。
2. **同一個方塊**移到離鏡頭 **60 cm** 處，等數字穩定（約 2 秒）。
3. 在序列埠送大寫 `C`，`INFO` 的 `OFS=`（邊緣偏差，單位 1/100 像素）與 `K=` 會更新。

如果 `OFS` 和 `K` 都沒變，表示這次結果不合理（位置不對，或抓到別的物體），沒有採用，請重做。
校正值按 RESET 或斷電後會消失；想固定下來，把 `K / 20` 填到 `rtl/top.v` 的 `FOCAL_PX`、`OFS` 填到 `EDGE_OFS_X100` 再重新編譯。

## 5. 開關、按鍵與序列埠指令

| 控制 | 功能 |
|---|---|
| SW0 | HDMI 正負端對調（預設放下；沒畫面時再切） |
| SW1 | 往上 = 除錯模式（序列埠改輸出形狀特徵值） |
| SW2 | 放下 = 立體方塊（預設，相機垂直往下看，會扣掉露出來的側面）；往上 = 平的彩色紙片 |
| SW3 | 往上 = 把判定為目標的像素塗成洋紅色（調門檻用） |
| BTN0 / `s` | 快照（160x120 影像傳到電腦） |
| BTN1 / `c` | 校正 |
| `C` | 第二點校正（60 cm） |
| BTN2 / `r` | 重新初始化相機 |
| BTN3 / `i` | 印出 INFO |
| `t` / `T` | 飽和度門檻 TH −8 / +8（預設 96） |
| `m` / `M` | 彩度門檻 MG −8 / +8（預設 24） |

### 調整顏色門檻

把 SW3 往上，看 HDMI 畫面上的洋紅色：

- 背景也出現洋紅雜點 → 按 `T` 或 `M` 提高門檻。
- 方塊沒有被塗滿 → 按 `t` 或 `m` 降低門檻。

## 6. 序列埠輸出

每 3 個影格輸出一次，每種顏色一行、每行三個物體（另外每秒輸出一行 `INFO`）：

```
R1:S D=00300 W=046 H=046 X=320 Y=240 N=002116 | R2:- ... | R3:- ...
G1:C D=00300 W=046 H=046 X=450 Y=240 N=001662 | G2:- ... | G3:- ...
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
| HDMI 影像變成整片深藍色、LD0 亮紅燈，或 `PCLK=0`、`FPS=000` | 相機沒有輸出影像：按 BTN2 重新初始化，不行就斷電重插 |
| HDMI 沒畫面 | 確認模組插在 JB、螢幕輸入源正確，再切 SW0 試試 |
| 序列埠沒有文字 | 確認 COM 號碼與鮑率 921600；按 BTN3 印出 INFO |
| 方塊抓不到或抓不完整 | 依「調整顏色門檻」降低門檻；避免強光反射 |
| 背景被誤判成方塊 | 提高門檻；背景避免出現同樣顏色 |
| 距離整體偏大或偏小 | 重新校正（30 cm + BTN1） |
| 30 cm 準，越遠越不準 | 做第二點校正（60 cm + `C`） |
| 用平的紙片時距離偏遠 | 把 SW2 往上 |

## 自行編譯（選用）

需要 Vivado 2019.1 以後的版本（免費版即可）。在專案資料夾執行：

```powershell
vivado -mode batch -source scripts/build.tcl
```

產出 `build/arty_ov5640_distance.bit`；時序沒過會直接報錯，不產生 `.bit`。專案請放在短一點的路徑（例如桌面），路徑太長 Vivado 會失敗。想用 GUI 的話，在 Vivado Tcl Console 執行 `source scripts/create_project.tcl`。

### 模擬（選用）

`sim/tb_*.v` 都會自動判定並印出 `PASS`。用 Vivado 內建的模擬器執行，例如 `tb_shape`：

```powershell
xvlog -i rtl -i sim (Get-ChildItem rtl/*.v).FullName sim/xilinx_stubs.v sim/tb_shape.v
```
```powershell
xelab tb_shape -s tb_shape
```
```powershell
xsim tb_shape -R
```

| 測試 | 內容 |
|---|---|
| `tb_top` | 整顆設計：相機腳位 → 辨識 → 校正指令 → 斷線處理 |
| `tb_shape` | 各種形狀、旋轉角度、距離、位置（資料由 `tools/gen_shape_vectors.py` 產生） |
| `tb_tracker` | 雜物過多、斜放相鄰、貼邊的物體，以及顏色範圍 |
| `tb_distance` | 15～70 cm 測距與兩點校正 |
| `tb_pipeline` / `tb_hdmi` / `tb_report` | 影像擷取到距離 / HDMI 輸出 / 序列埠文字 |
