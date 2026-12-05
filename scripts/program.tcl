# ---------------------------------------------------------------------------
# 透過 USB-JTAG 把 bitstream 燒進 Arty A7 (揮發性，斷電後消失)
#   vivado -mode batch -source scripts/program.tcl
# ---------------------------------------------------------------------------
set root [file normalize [file join [file dirname [info script]] ..]]
set bit  [file join $root build arty_ov5640_distance.bit]

open_hw_manager
connect_hw_server -allow_non_jtag
set targets [get_hw_targets]
if {[llength $targets] == 0} { error "NO_BOARD: no JTAG target found (check USB cable / power)" }
puts "Targets: $targets"
open_hw_target [lindex $targets 0]

set dev [lindex [get_hw_devices xc7a100t*] 0]
if {$dev eq ""} { error "NO_DEVICE: devices = [get_hw_devices]" }
current_hw_device $dev
set_property PROGRAM.FILE $bit $dev
program_hw_devices $dev
refresh_hw_device $dev
puts "PROGRAM_OK"
close_hw_target
disconnect_hw_server
