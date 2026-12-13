# vivado -mode batch -source build_bitstream.tcl   (run hls/build_hls.tcl first)
# Needs the Digilent Zybo Z7-20 board files. Output: hw/system_wrapper.xsa
set H [file dirname [file normalize [info script]]]
create_project aeris $H/prj -part xc7z020clg400-1 -force
set_property board_part digilentinc.com:zybo-z7-20:part0:1.2 [current_project]
set_property ip_repo_paths $H/../hls/prj/sol1/impl/ip [current_project]
update_ip_catalog
add_files -norecurse [glob $H/rtl/*.v]
add_files -fileset constrs_1 -norecurse [glob $H/xdc/*.xdc]
update_compile_order -fileset sources_1
import_files -norecurse $H/system.bd
set bd [get_files system.bd]
open_bd_design $bd
upgrade_ip -quiet [get_ips -quiet]
validate_bd_design
save_bd_design
generate_target all $bd
add_files -norecurse [make_wrapper -files $bd -top]
set_property top system_wrapper [current_fileset]
update_compile_order -fileset sources_1
launch_runs impl_1 -to_step write_bitstream -jobs 4
wait_on_run impl_1
write_hw_platform -fixed -include_bit -force $H/system_wrapper.xsa
exit
