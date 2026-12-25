# ---------------------------------------------------------------------------
# 非專案模式一鍵建置 (合成 -> 實作 -> bitstream)
#   vivado -mode batch -source scripts/build.tcl
# 專案請放在短一點的路徑 (例如桌面)，路徑太長時 Vivado 的暫存檔會超過 Windows 的 260 字元限制
# 產出: build/arty_ov5640_distance.bit 與時序/資源報告
# ---------------------------------------------------------------------------
set root  [file normalize [file join [file dirname [info script]] ..]]
set part  xc7a100tcsg324-1
set out   [file join $root build]
file mkdir $out

read_verilog [glob [file join $root rtl *.v]]
read_xdc     [file join $root constraints arty_a7_100t.xdc]

synth_design -top top -part $part -include_dirs [list [file join $root rtl]]
opt_design
place_design
phys_opt_design
route_design
phys_opt_design

report_timing_summary -file [file join $out timing.rpt]
report_timing -max_paths 30 -nworst 1 -unique_pins -file [file join $out timing_paths.rpt]
report_utilization    -file [file join $out utilization.rpt]
# 耗電與晶片溫度: 用偏嚴的條件估算 (環境 40 度、沒有風、最耗電的晶片)，商用級晶片上限是 85 度
set_operating_conditions -process maximum -ambient_temp 40 -airflow 0
set power [report_power -return_string]
set f [open [file join $out power.rpt] w]; puts $f $power; close $f
foreach key {{Total On-Chip Power (W)} {Junction Temperature (C)}} {
    foreach line [split $power "\n"] { if {[string first $key $line] >= 0} { puts "POWER $line"; break } }
}
# 時序沒過就不產生 bitstream (避免燒進會隨溫度 / 板子時好時壞的版本)
foreach {name opt} {setup -setup hold -hold} {
    set p [get_timing_paths $opt -max_paths 1]
    set slack [expr {[llength $p] ? [get_property SLACK $p] : 0.0}]
    puts "TIMING $name slack = $slack ns"
    if {$slack < 0} { error "TIMING_FAILED: $name slack = $slack ns，見 [file join $out timing.rpt]" }
}
write_bitstream -force [file join $out arty_ov5640_distance.bit]
puts "DONE: [file join $out arty_ov5640_distance.bit]"
