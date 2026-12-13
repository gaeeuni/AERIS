# L6: Zybo <-> N2 (Pmod JC). JC1 = TX (to N2 PB11 RX), JC2 = RX (from N2 PB10 TX)
set_property -dict {PACKAGE_PIN V15 IOSTANDARD LVCMOS33} [get_ports uart_n2_tx]
set_property -dict {PACKAGE_PIN W15 IOSTANDARD LVCMOS33} [get_ports uart_n2_rx]
