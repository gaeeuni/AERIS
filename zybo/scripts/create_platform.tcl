# xsct create_platform.tcl : FreeRTOS + lwIP platform from hw/system_wrapper.xsa
set Z [file normalize [file join [file dirname [info script]] ..]]
setws $Z/ws
platform create -name aeris_platform -hw $Z/hw/system_wrapper.xsa -proc ps7_cortexa9_0 -os freertos10_xilinx -out $Z/ws
domain active freertos10_xilinx_domain
bsp setlib -name lwip213
bsp config api_mode SOCKET_API
bsp config total_heap_size 524288
bsp config pbuf_pool_size 1024
bsp config n_rx_descriptors 256
bsp write
platform generate
puts "PLATFORM_DONE"
exit
