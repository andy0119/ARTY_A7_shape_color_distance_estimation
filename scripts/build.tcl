# ---------------------------------------------------------------------------
# 非專案模式一鍵建置 (合成 -> 實作 -> bitstream)
#   vivado -mode batch -source scripts/build.tcl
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

report_timing_summary -file [file join $out timing.rpt]
report_timing -max_paths 30 -nworst 1 -unique_pins -file [file join $out timing_paths.rpt]
report_utilization    -file [file join $out utilization.rpt]
write_bitstream -force [file join $out arty_ov5640_distance.bit]
puts "DONE: [file join $out arty_ov5640_distance.bit]"
