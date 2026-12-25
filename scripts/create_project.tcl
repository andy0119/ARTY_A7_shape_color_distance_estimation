# ---------------------------------------------------------------------------
# 建立 Vivado GUI 專案 (之後可在 GUI 裡按 Generate Bitstream)
#   在 Vivado Tcl Console:  source <路徑>/scripts/create_project.tcl
# ---------------------------------------------------------------------------
set root [file normalize [file join [file dirname [info script]] ..]]
set part xc7a100tcsg324-1

create_project arty_ov5640_distance [file join $root vivado] -part $part -force

add_files -norecurse [glob [file join $root rtl *.v]]
add_files -norecurse [glob [file join $root rtl *.vh]]
set_property file_type {Verilog Header} [get_files *.vh]
add_files -fileset constrs_1 -norecurse [file join $root constraints arty_a7_100t.xdc]
add_files -fileset sim_1 -norecurse [glob [file join $root sim tb_*.v]]
add_files -fileset sim_1 -norecurse [file join $root sim ov5640_model.v]

set_property include_dirs [list [file join $root rtl]] [get_filesets sources_1]
set_property include_dirs [list [file join $root rtl] [file join $root sim]] [get_filesets sim_1]
set_property top top [get_filesets sources_1]
set_property top tb_pipeline [get_filesets sim_1]
update_compile_order -fileset sources_1

# 和 build.tcl 用一樣的步驟，少了這兩個時序可能不會過
set_property STEPS.PHYS_OPT_DESIGN.IS_ENABLED true [get_runs impl_1]
set_property STEPS.POST_ROUTE_PHYS_OPT_DESIGN.IS_ENABLED true [get_runs impl_1]

puts "專案已建立: [file join $root vivado arty_ov5640_distance.xpr]"
