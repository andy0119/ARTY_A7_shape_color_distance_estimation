# ---------------------------------------------------------------------------
# burn.ps1 : 燒錄 -> 檢查 -> 校正 -> 量準確度 (點兩下專案資料夾的 burn.bat 就會執行)
#   burn.bat          燒錄，再一步步做完後面的檢查和校正
#   burn.bat check    不燒錄，只做後面的步驟 (板子已經在跑)
#   burn.bat flash    寫進板上的 Flash，之後接電就會自動載入 (會蓋掉 Flash 原本的內容)
#   burn.bat -Vivado "D:\...\vivado.bat"    自己指定 Vivado 的位置
# 只用 Vivado 和 Windows 內建的功能，不用另外裝東西。過程和結果記錄在 build\burn_log.txt
# ---------------------------------------------------------------------------
param([string]$Mode = "burn", [string]$Vivado = "")
$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $PSScriptRoot
$LogFile = ""
$Points = 20, 30, 40, 50, 60, 70                  # 量準確度的距離 (cm)
$MeasureSec = 3                                   # 每個距離錄幾秒

function Write-Log([string]$text) {
    if ($LogFile) { try { Add-Content -LiteralPath $LogFile -Value $text -Encoding UTF8 } catch { } }
}
function Say([string]$text, [string]$color = "Gray") { Write-Host $text -ForegroundColor $color; Write-Log $text }

# ------------------------------------------------------------------ 找 Vivado、Python、板子
function Find-Vivado {
    if ($Vivado) { if (Test-Path -LiteralPath $Vivado) { return $Vivado } else { return $null } }
    $c = Get-Command "vivado.bat", "vivado_lab.bat" -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($c) { return $c.Source }
    $pat = foreach ($d in [IO.DriveInfo]::GetDrives() | Where-Object { $_.DriveType -eq "Fixed" -and $_.IsReady }) {
        foreach ($p in "AMDDesignTools\*\Vivado\bin\vivado.bat", "Xilinx\Vivado\*\bin\vivado.bat", "Xilinx\*\Vivado\bin\vivado.bat",
                       "AMDDesignTools\*\Vivado_Lab\bin\vivado_lab.bat", "Xilinx\Vivado_Lab\*\bin\vivado_lab.bat") { $d.Name + $p }
    }
    $f = Get-ChildItem $pat -ErrorAction SilentlyContinue |                                    # 有好幾個版本時用最新的
         Sort-Object { [regex]::Match($_.FullName, '20\d\d\.\d').Value } -Descending | Select-Object -First 1
    if ($f) { return $f.FullName }
    return $null
}
function Find-Python {
    $c = Get-Command "python" -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($c) { return $c.Source }
    return $null
}

# Arty A7 的 USB 晶片是 FT2232 (0403:6010)。Count: 接了幾塊板子；Port: 序列埠編號 (沒有就是空字串)
function Get-Board {
    $all = @(Get-CimInstance Win32_PnPEntity -Filter "PNPDeviceID LIKE '%VID_0403_PID_6010%'")      # _ 代表任何一個字元 (& 或 +)
    $n = @($all | Where-Object { $_.PNPDeviceID -match '^USB\\VID_0403&PID_6010\\' }).Count
    if ($all.Count -and -not $n) { $n = 1 }
    $com = @($all | Where-Object { $_.Name -match '\(COM\d+\)' })
    $b = @($com | Where-Object { $_.PNPDeviceID -match '\+[^\\]*B\\' })                              # 兩個通道都有序列埠時，UART 是 B 通道
    if ($b.Count) { $com = $b }
    $port = if ($com.Count) { [regex]::Match($com[0].Name, '\((COM\d+)\)').Groups[1].Value } else { "" }
    return @{ Count = $n; Port = $port }
}

# ------------------------------------------------------------------ 燒錄
function Invoke-Vivado([string]$viv, [string]$tcl, [string]$arg) {
    $a = @("-mode", "batch", "-nojournal", "-nolog", "-source", (Join-Path $Root "scripts\$tcl"))
    if ($arg) { $a += "-tclargs", $arg }
    Push-Location $env:TEMP                       # Vivado 會在目前資料夾留暫存檔
    try { & $viv $a } finally { Pop-Location }
}
# 執行 scripts 裡的 tcl。成功 (有印出 $done) 回傳空字串，失敗回傳原因
function Start-Tcl([string]$viv, [string]$tcl, [string]$done, [string]$arg = "") {
    $out = New-Object System.Collections.Generic.List[string]
    Invoke-Vivado $viv $tcl $arg | ForEach-Object {
        $out.Add([string]$_)
        if ($_ -match '^BITSTREAM: (.+)$') { Say ("  檔案: " + $Matches[1]) }
    }
    if ($out -contains $done) { return "" }
    Write-Log ($out -join "`r`n")
    # Vivado 會把 tcl 的原文也印出來 (前面有 #)，所以只比對行首
    if ($out -match '^NO_BIT') { return "找不到 .bit 檔，請重新下載專案。" }
    if ($out -match '^NO_DEVICE') { return "接到的板子不是 Arty A7-100T。" }
    if ($out -match "^NO_BOARD|^ERROR: .*'(connect_hw_server|get_hw_targets|open_hw_target)' failed") {
        return "Vivado 連不到板子。請檢查 USB 線和電源；如果開著別的 Vivado，請先在那裡中斷連線或關掉。"
    }
    return "沒有成功，Vivado 的訊息:`n  " + (@($out -match '^ERROR' | Select-Object -Last 4) -join "`n  ")
}
function Start-Burn([string]$viv) {
    Say "燒錄中，約 30 秒，請不要拔 USB 線..." Cyan
    $why = Start-Tcl $viv "program.tcl" "PROGRAM_OK"
    if ($why) { Say $why Red; return $false }
    Say "燒錄完成。" Green
    return $true
}
function Start-Flash([string]$viv) {
    Say "要把程式寫進板上的 Flash，之後接電就會自動載入。Flash 原本的內容會被蓋掉。" Yellow
    [void](Read-Host "按 Enter 開始 (不要寫就直接關掉視窗)")
    foreach ($part in "s25fl128sxxxxxx0-spi-x1_x2_x4", "mt25ql128-spi-x1_x2_x4") {      # Arty A7 各版本的 Flash 不同，第一種不行就換第二種
        Say "寫入中，約 2 分鐘，請不要拔 USB 線... ($(($part -split '-')[0]))" Cyan
        $why = Start-Tcl $viv "program_flash.tcl" "FLASH_OK" $part
        if (-not $why) {
            Say "Flash 寫好了。確認 JP1 有插著，拔掉 USB 等 5 秒再接上，然後執行 burn.bat check。有顯示 [OK] 版本，就表示接電會自動載入。" Green
            return $true
        }
        Say $why Red
        if ($why -notmatch '^沒有成功') { return $false }                                # 沒接好之類的原因，換晶片也沒用
    }
    return $false
}

# ------------------------------------------------------------------ 序列埠
function Open-Port([string]$name) {
    $sp = New-Object System.IO.Ports.SerialPort $name, 921600, "None", 8, "One"
    $sp.ReadBufferSize = 262144                   # 預設 4096 太小，輸出很快會掉字
    $sp.Encoding = [Text.Encoding]::GetEncoding(28591)                                      # 一個 byte 對一個字元，相機訊號是二進位
    $sp.Open()
    return $sp
}
function New-State { @{ Buf = ""; Info = $null; Raw = ""; Infos = 0; Lines = 0; Obj = @{}; Shots = $null; Errs = @{}; Rows = @(); K1 = ""; Again = $false; Cal = $false } }
# 讀進目前收到的文字，整理成 最新的 INFO 與 每種顏色看到的物體。不完整的行 (剛接上時) 會跳過
function Update-State($sp, $st) {
    $st.Buf += $sp.ReadExisting()
    while (($i = $st.Buf.IndexOf([char]10)) -ge 0) {
        $line = $st.Buf.Substring(0, $i).Trim(); $st.Buf = $st.Buf.Substring($i + 1)
        if ($line -match '^INFO F=\d{4}x\d{4} FPS=\d{3} PCLK=\d{5}kHz K=\d{6} TH=\d{3} MG=\d{3} INIT=\d ID=[0-9A-F]{4} ERR=\d{3} MAP=\d TRY=\d{3}( TEMP=\d{3})?( OFS=[+-]\d{4})?$') {
            $h = @{}; foreach ($m in [regex]::Matches($line, '([A-Z]+)=(\S+)')) { $h[$m.Groups[1].Value] = $m.Groups[2].Value }
            $st.Info = $h; $st.Raw = $line; $st.Infos++; $st.Lines++
        } elseif ($line -match '^([RGBY])1:') {
            $list = @()
            foreach ($m in [regex]::Matches($line, '([RGBY])(\d+):([SRCT?]) D=(\d{5}) W=\d+ H=\d+ X=\d+ Y=\d+ N=(\d{6})')) {
                $list += @{ Color = $m.Groups[1].Value; Shape = $m.Groups[3].Value; Mm = [int]$m.Groups[4].Value; N = [int]$m.Groups[5].Value }
            }
            $st.Obj[$line.Substring(0, 1)] = $list
            $st.Lines++
            if ($line[0] -eq 'Y' -and $null -ne $st.Shots) { $st.Shots.Add((Get-Largest $st)) }          # R、G、B、Y 四行收完算一次
        }
    }
}
# 只有一個物體時 PowerShell 會拆成單一物件，算個數要寫 @(Get-Objects $st).Count
function Get-Objects($st) { @($st.Obj.Values | ForEach-Object { $_ } | Where-Object { $_ }) }
function Get-Largest($st) { Get-Objects $st | Sort-Object { $_.N } -Descending | Select-Object -First 1 }
$ColorName = @{ R = "紅"; G = "綠"; B = "藍"; Y = "黃" }
$ShapeName = @{ S = "正方形"; R = "長方形"; C = "圓形"; T = "三角形"; "?" = "未知" }
function Get-Label($o) { $ColorName[$o.Color] + "_" + $ShapeName[$o.Shape] }
function Get-ObjectText($o) {
    $t = Get-Label $o
    if ($o.Mm -gt 0) { $t += "  " + ($o.Mm / 10).ToString("0.0") + " cm" }
    return $t
}
# 等到條件成立或時間到
function Wait-State($sp, $st, [double]$seconds, [scriptblock]$until) {
    $end = [DateTime]::Now.AddSeconds($seconds)
    while ([DateTime]::Now -lt $end) { Update-State $sp $st; if (& $until) { return $true }; Start-Sleep -Milliseconds 50 }
    return $false
}

# ------------------------------------------------------------------ 確認版本、相機、溫度
function Test-Board($sp, $st) {
    Say "等相機啟動..." Cyan
    $good = Wait-State $sp $st 15 { $st.Info -and $st.Info.ID -eq "5640" -and [int]$st.Info.FPS -gt 0 }
    $f = $st.Info
    Write-Log $st.Raw
    if (-not $f) {
        if ($st.Lines) { Say "[!] 有收到資料，但沒有 INFO。請按板子上的 BTN3，或重新執行一次。" Yellow }
        else { Say "[!] 序列埠沒有收到任何資料。$(if ($Mode -eq 'check') { '板子可能還沒燒錄，請直接點兩下 burn.bat。' })" Red }
        return $false
    }
    $ok = $true
    if ($f.ContainsKey("TEMP")) { Say "[OK] 版本: 新版" Green }
    else { Say "[!] 板子上跑的是舊版。請重新下載專案，再執行 burn.bat。" Red; $ok = $false }
    if ($f.ID -ne "5640") { Say "[!] 相機沒有回應 (ID=$($f.ID))。請先拔掉 USB 斷電，確認相機模組插在 JC + JD、有插到底，再重來。" Red; $ok = $false }
    elseif (-not $good) { Say "[!] 相機有回應，但沒有送影像 (FPS=0)。按板子上的 BTN2 重新初始化；還是不行就斷電重插。" Red; $ok = $false }
    else { Say "[OK] 相機: 正常，每秒 $([int]$f.FPS) 張影像 (螢幕沒有畫面的話，先確認 SW0 往下，再檢查 HDMI 線和輸入源)" Green }
    if ($f.ERR -ne "000") { Say "[!] 相機有設定沒有寫成功 (ERR=$($f.ERR))。按 BTN2 重新初始化，再看一次。" Yellow }
    if ($f.ContainsKey("TEMP") -and [int]$f.TEMP -gt 0) {
        $t = [int]$f.TEMP
        if ($t -ge 75) { Say "[!] 晶片溫度 $t 度，太熱了 (上限 85 度)。請先拔掉 USB 讓它降溫。" Red; $ok = $false }
        else { Say "[OK] 晶片溫度: $t 度 (上限 85 度)" Green }
    }
    return $ok
}

# ------------------------------------------------------------------ 相機訊號 (不用示波器，由 FPGA 錄下來)
# 錄一次 4096 byte；傳輸中掉資料就再錄，最多 3 次。內容是二進位，所以字串比對都要用 Ordinal
function Read-Wave($sp) {
    $head = "WAV 2048`r`n"; $tail = "`r`nEND`r`n"
    for ($try = 0; $try -lt 3; $try++) {
        $s = ""; $sp.Write("w"); $end = [DateTime]::Now.AddSeconds(2)
        while ([DateTime]::Now -lt $end) {
            $s += $sp.ReadExisting(); $i = $s.IndexOf($head, [StringComparison]::Ordinal)
            if ($i -ge 0 -and $s.Length -ge $i + $head.Length + 4096 + $tail.Length) {
                $i += $head.Length
                if ([string]::CompareOrdinal($s, $i + 4096, $tail, 0, $tail.Length) -eq 0) { return $s.Substring($i, 4096) }
                break
            }
            Start-Sleep -Milliseconds 20
        }
    }
    return ""
}
# 測試彩條錄 8 次、一般畫面錄 4 次，存成 tools/signal_check.py --load 的格式；有 Python 和 numpy 就順便分析
function Save-Signal($sp, $st) {
    Say "檢查相機訊號，約 4 秒 (螢幕會閃一下彩條)..." Cyan
    $raw = ""
    $sp.Write("P"); Start-Sleep -Seconds 1
    for ($i = 0; $i -lt 12; $i++) {
        if ($i -eq 8) { $sp.Write("p"); Start-Sleep -Seconds 1 }
        $w = Read-Wave $sp
        if (-not $w) { break }
        $raw += $w
    }
    $sp.Write("p")
    if ($raw.Length -ne 12 * 4096) { Say "[!] 沒有錄到相機訊號，先跳過。" Yellow; return }
    $file = Join-Path $Root "build\signal.bin"; $text = @(); $py = Find-Python
    [IO.File]::WriteAllBytes($file, [Text.Encoding]::GetEncoding(28591).GetBytes([string][char][int]$st.Info.MAP + $raw))
    if ($py) {
        $o = [IO.Path]::GetTempFileName(); $e = [IO.Path]::GetTempFileName(); $env:PYTHONIOENCODING = "utf-8"
        try {
            $p = Start-Process $py ('"{0}" --load "{1}"' -f (Join-Path $Root "tools\signal_check.py"), $file) -NoNewWindow -Wait -PassThru -RedirectStandardOutput $o -RedirectStandardError $e
            if ($p.ExitCode -eq 0) { $text = @(Get-Content -LiteralPath $o -Encoding UTF8) }
        } catch { }
        Remove-Item -LiteralPath $o, $e -ErrorAction SilentlyContinue
    }
    if (-not $text.Count) { Say "[OK] 相機訊號已錄下 (build\signal.bin)" Green; return }
    Write-Log ($text -join "`r`n")
    if ($text[-1] -eq "結果: 正常") { Say "[OK] 相機訊號: 正常" Green; return }
    Say "[!] 相機訊號和預期不同，可以先繼續校正，之後再處理:" Yellow
    $text | Where-Object { $_ -match '^->|沒有|不規則|太多|永遠一樣' } | ForEach-Object { Write-Host "    $_" -ForegroundColor Yellow }
}

# ------------------------------------------------------------------ 校正、量準確度
# 做第 step 步校正，回傳接下來要做第幾步
function Invoke-Calibration($sp, $st, [int]$step) {
    $goal = 300 * $step; $cm = 30 * $step
    Write-Host ""
    if ($step -eq 2 -and $st.Info.K -ne $st.K1) { Say "[!] 板子重設過，第 1 步的校正值不見了，要從第 1 步重來。" Yellow; return 1 }
    [void](Wait-State $sp $st 1 { @(Get-Objects $st).Count -gt 0 })      # 只是一瞬間沒抓到的話，等一下
    $n = @(Get-Objects $st).Count
    if ($n -eq 0) { Say "[!] 沒有看到方塊。放好之後再按一次 Enter。" Yellow; return $step }
    if ($n -gt 1) { Say "[!] 畫面裡有 $n 個物體，會用最大的那個校正。" Yellow }
    $old = $st.Info; $from = $st.Infos
    $sp.Write($(if ($step -eq 1) { "c" } else { "C" }))
    [void](Wait-State $sp $st 4 { $st.Infos -ge $from + 2 })
    $hit = Wait-State $sp $st 2 { $o = Get-Largest $st; $o -and [Math]::Abs($o.Mm - $goal) -le $goal * 0.03 }
    $new = $st.Info; $o = Get-Largest $st
    Write-Log $st.Raw
    if ($hit) {
        Say "[OK] $cm cm 校正完成，現在顯示 $(Get-ObjectText $o)" Green
        # 第二點放在大約 48~80 cm，FPGA 都會接受。正常的邊緣偏差只有 1、2 個像素，太大就是沒放準
        if ($step -eq 2 -and [Math]::Abs([int]$new.OFS) -gt 300 -and -not $st.Again) {
            Say "[!] 但是算出來的邊緣偏差很大 (OFS=$($new.OFS))，可能有一次沒放準。請用尺量好，從第 1 步再做一次。" Yellow
            $st.Again = $true                      # 只要求重做一次，第二次還是這樣就照用
            return 1
        }
        $st.K1 = $new.K; $st.Cal = $true
        return $step + 1
    }
    if ($old.K -eq $new.K -and $old.OFS -eq $new.OFS) { Say "[!] 這次沒有採用。確認方塊在 $cm cm、畫面裡只有它一個，再按一次 Enter。" Yellow }
    else { Say "[!] 校正後沒有顯示 $cm cm$(if ($o) { ' (現在是 ' + (Get-ObjectText $o) + ')' })。確認方塊沒有移動，再按一次 Enter。" Yellow }
    return $step
}
# 錄幾秒，算平均距離。沒量到回傳 $false
function Measure-Point($sp, $st, [int]$cm) {
    $st.Shots = New-Object System.Collections.Generic.List[object]
    [void](Wait-State $sp $st $MeasureSec { $false })
    $all = $st.Shots; $st.Shots = $null
    $seen = @($all | Where-Object { $_ }); $mm = @($seen | ForEach-Object { $_.Mm } | Where-Object { $_ -gt 0 })
    Write-Host ""
    if (-not $mm.Count) { Say "[!] 沒有量到距離。確認方塊在畫面裡、標籤不是「未知」，再按一次 Enter。" Yellow; return $false }
    $m = $mm | Measure-Object -Average -Minimum -Maximum
    $avg = $m.Average / 10; $err = ($avg / $cm - 1) * 100; $st.Errs[$cm] = $err
    $label = @($seen | ForEach-Object { Get-Label $_ }); $flips = 0
    for ($i = 1; $i -lt $label.Count; $i++) { if ($label[$i] -ne $label[$i - 1]) { $flips++ } }
    $most = ($label | Group-Object | Sort-Object Count -Descending | Select-Object -First 1).Name
    $note = $(if ($flips) { "，標籤跳了 $flips 次" }) + $(if ($seen.Count -lt $all.Count) { "，有 $($all.Count - $seen.Count) 次沒抓到" })
    Say ("{0} cm: 量到 {1:0.0} cm，誤差 {2:+0.0;-0.0;0.0} %{3}" -f $cm, $avg, $err, $note) Green
    $st.Rows += "| {0} | {1:0.0} | {2:+0.0;-0.0;0.0}% | {3:0.0}～{4:0.0} | {5} | {6} | {7} / {8} |" -f $cm, $avg, $err, ($m.Minimum / 10), ($m.Maximum / 10), $most, $flips, ($all.Count - $seen.Count), $all.Count
    return $true
}
# 量到的結果寫成表格 (和 tools/accuracy_test.py 一樣)，可以直接貼到 GitHub
function Write-Table($st) {
    if (-not $st.Rows.Count) { return }
    Write-Log ((@("", "| 實際 (cm) | 量到 (cm) | 誤差 | 最小～最大 (cm) | 辨識結果 | 標籤換了幾次 | 沒抓到 |", "|---|---|---|---|---|---|---|") + $st.Rows + "") -join "`r`n")
    $st.Rows = @()
}
# 按鍵只用 Enter 和 Esc: 注音輸入法開著時，數字和字母會被輸入法攔走
function Read-OneKey {
    try { if ([Console]::KeyAvailable) { return [string][Console]::ReadKey($true).Key } } catch { }
    return ""
}
function Show-Live([string]$text) {                # 同一行一直更新
    $w = 0; foreach ($c in $text.ToCharArray()) { $w += $(if ([int]$c -gt 255) { 2 } else { 1 }) }
    Write-Host ("`r" + $text + (" " * [Math]::Max(0, 76 - $w))) -NoNewline -ForegroundColor White
}
function Show-Step($st, [int]$step) {
    switch ($step) {
        1 { Say "第 1 步: 把一個方塊放在畫面正中央，正面離鏡頭 30 cm，畫面裡只留它一個。放好按 Enter。" }
        2 { Say "第 2 步: 同一個方塊改成離鏡頭 60 cm，一樣在正中央。等 2 秒，再按 Enter。" }
        3 {
            $st.Errs = @{}
            Say "第 3 步: 量準確度。同一個方塊依序放到 $($Points -join '、') cm，每次放好按 Enter。(不量就按 Esc 結束)"
            Say "-> 放到 $($Points[0]) cm，按 Enter。" Cyan
        }
        4 { Say "都做完了。最後看螢幕: 換別的顏色、把長方形轉一轉，標籤應該都對、不會跳。要從頭重做按 Enter，結束按 Esc。" }
    }
}
function Start-Guide($sp, $st) {
    Say ""
    Say "校正 (約 1 分鐘，隨時可以按 Esc 結束)" Cyan
    $step = 1; Show-Step $st $step
    $quiet = [DateTime]::Now; $lines = $st.Lines
    while ($true) {
        Update-State $sp $st
        if ($st.Lines -ne $lines) { $lines = $st.Lines; $quiet = [DateTime]::Now }
        $k = Read-OneKey
        if ($k -eq "Escape") { break }
        if ($k -eq "Enter") {
            $was = $step
            if ($step -le 2) { $step = Invoke-Calibration $sp $st $step }
            elseif ($step -eq 4) { Write-Host ""; $step = 1 }
            else {
                [void](Measure-Point $sp $st $Points[$st.Errs.Count])
                if ($st.Errs.Count -lt $Points.Count) { Say "-> 放到 $($Points[$st.Errs.Count]) cm，按 Enter。" Cyan }
                else {
                    $worst = $st.Errs.GetEnumerator() | Sort-Object { [Math]::Abs($_.Value) } -Descending | Select-Object -First 1
                    $mean = ($st.Errs.Values | ForEach-Object { [Math]::Abs($_) } | Measure-Object -Average).Average
                    Say ("量完了: 平均誤差 {0:0.0} %，最大 {1:0.0} % (在 {2} cm)。" -f $mean, [Math]::Abs($worst.Value), $worst.Key) Green
                    Write-Table $st
                    $step = 4
                }
            }
            if ($step -ne $was) { Show-Step $st $step }
            while (Read-OneKey) { }                # 處理的時候多按的不算
            $lines = -1
        }
        if (([DateTime]::Now - $quiet).TotalSeconds -gt 3) { Show-Live "(3 秒沒有收到資料，請檢查 USB 線)" }
        else {
            $n = @(Get-Objects $st).Count; $o = Get-Largest $st
            Show-Live $(if ($o) { "現在看到: " + (Get-ObjectText $o) + $(if ($n -gt 1) { "  (最大的；共 $n 個)" }) } else { "現在看到: (沒有方塊)" })
        }
        Start-Sleep -Milliseconds 200
    }
    Write-Host ""
    Write-Table $st
}

# ------------------------------------------------------------------ 主流程
function Start-Main {
    if ($Mode -notin "burn", "check", "flash") { Say "看不懂「$Mode」。可以用 burn.bat、burn.bat check 或 burn.bat flash。" Yellow; return 1 }
    try {
        [void](New-Item -ItemType Directory -Force (Join-Path $Root "build"))
        $script:LogFile = Join-Path $Root "build\burn_log.txt"
        Write-Log ("`r`n==== " + (Get-Date -Format "yyyy-MM-dd HH:mm:ss") + "  $Mode ====")
    } catch { }
    Write-Host "== Arty A7 彩色方塊辨識與測距 ==" -ForegroundColor White
    $b = Get-Board
    while ($b.Count -ne 1) {
        if ($b.Count) { Say "接了不只一塊板子。請只留要燒錄的那一塊，其他的先拔掉。" Yellow }
        else { Say "沒有看到板子。請用 micro-USB 線把 Arty A7 接到電腦 (相機插 JC + JD、HDMI 插 JB，要在接電之前插好)。" Yellow }
        [void](Read-Host "好了之後等 5 秒，按 Enter 繼續 (要結束就直接關掉視窗)")
        $b = Get-Board
    }
    if ($Mode -ne "check") {
        $viv = Find-Vivado
        if (-not $viv) {
            Say "找不到 Vivado。請先安裝 (只燒錄的話，免費的 Vivado Lab Edition 就可以)，或用 burn.bat -Vivado 指定 vivado.bat 的位置。" Red
            return 1
        }
        if ($Mode -eq "flash") { return $(if (Start-Flash $viv) { 0 } else { 1 }) }
        if (-not (Start-Burn $viv)) { return 1 }
    }
    if (-not $b.Port) { $b = Get-Board }
    if (-not $b.Port) {
        Say "找不到板子的序列埠，沒辦法檢查和校正。請到裝置管理員看有沒有 USB Serial Port，沒有的話要安裝 FTDI 的驅動程式 (VCP)。" Yellow
        return 1
    }
    $sp = $null
    while (-not $sp) {
        try { $sp = Open-Port $b.Port }
        catch {
            Write-Log $_.Exception.Message
            Say "打不開序列埠 $($b.Port)。如果開著 PuTTY 或其他序列埠程式，請先關掉。" Yellow
            [void](Read-Host "關掉之後按 Enter 再試一次 (要結束就直接關掉視窗)")
        }
    }
    $st = New-State; $ok = $false
    try {
        $ok = Test-Board $sp $st
        if ($ok) {
            if ($Mode -eq "burn") { Save-Signal $sp $st }
            Start-Guide $sp $st
        }
    } catch {
        Write-Host ""
        Say "中途斷線了，請檢查 USB 線，再點兩下 burn.bat。" Red
        Say ("  訊息: " + $_.Exception.Message) DarkGray
        return 1
    } finally { try { $sp.Close() } catch { } }
    if (-not $ok) { Say "處理好之後，再點兩下 burn.bat 重來一次就好。"; return 1 }
    if ($st.Cal) { Say "校正值: K=$($st.Info.K) OFS=$($st.Info.OFS)" }
    Say "完成，板子會繼續跑。斷電後要重新燒錄；斷電或按 RESET 後要重新校正。" Green
    return 0
}

if ($Mode -ne "lib") { exit (Start-Main) }          # lib: 只載入函式 (測試用)
