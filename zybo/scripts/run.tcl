# xsct run.tcl : program the FPGA and run the application over JTAG (board must be powered)
set Z [file normalize [file join [file dirname [info script]] ..]]
set HW $Z/ws/aeris_platform/hw
connect
targets -set -nocase -filter {name =~ "ARM*#0"}
rst -system
after 3000
targets -set -nocase -filter {name =~ "ARM*#0"}
rst -processor
after 500
targets -set -nocase -filter {name =~ "xc7z*"}
fpga -file $HW/system_wrapper.bit
targets -set -nocase -filter {name =~ "ARM*#0"}
source $HW/ps7_init.tcl
ps7_init
ps7_post_config
dow $Z/sw/build/aeris_app.elf
con
puts "RUNNING"
exit
