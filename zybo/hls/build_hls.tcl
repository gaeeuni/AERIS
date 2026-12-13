# vitis_hls -f build_hls.tcl : C simulation, synthesis and IP export of the CNN accelerator
cd [file dirname [file normalize [info script]]]
open_project -reset prj
set_top aeris_cnn_accel
add_files src/aeris_cnn_accel.cpp
add_files src/aeris_cnn_accel.h
add_files src/cnn_weights.h
add_files -tb src/tb_cnn.cpp
open_solution -reset sol1
set_part {xc7z020clg400-1}
create_clock -period 10 -name default
set R [file normalize raw]
csim_design -argv "$R/runway_msfs.raw $R/rwy_a.raw $R/rwy_b.raw $R/rwy_c.raw"
csynth_design
export_design -format ip_catalog
exit
