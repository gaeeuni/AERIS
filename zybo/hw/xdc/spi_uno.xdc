# L7: Zybo (SPI master, software-driven via AXI GPIO) <-> Uno (slave). Pmod JE1..JE4
# spi_out[0]=CS_n (JE1 V12), spi_out[1]=SCK (JE2 W16), spi_out[2]=MOSI (JE3 J15), spi_miso = JE4 H15
set_property -dict {PACKAGE_PIN V12 IOSTANDARD LVCMOS33} [get_ports {spi_out[0]}]
set_property -dict {PACKAGE_PIN W16 IOSTANDARD LVCMOS33} [get_ports {spi_out[1]}]
set_property -dict {PACKAGE_PIN J15 IOSTANDARD LVCMOS33} [get_ports {spi_out[2]}]
set_property -dict {PACKAGE_PIN H15 IOSTANDARD LVCMOS33} [get_ports spi_miso]
