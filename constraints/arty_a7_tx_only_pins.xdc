# Arty A7-100T Rev D/E pin assignments and 100 MHz board clock.
# External interface timing is reviewed separately from this pin plan.

set_property -dict {PACKAGE_PIN E3 IOSTANDARD LVCMOS33} [get_ports clk100MHz]
create_clock -name sys_clk -period 10.000 [get_ports clk100MHz]
set_property -dict {PACKAGE_PIN D9 IOSTANDARD LVCMOS33} [get_ports reset_btn]

# Existing sensor-hub example: JA magnetometer I2C and GNSS UART/PPS.
set_property -dict {PACKAGE_PIN G13 IOSTANDARD LVCMOS33} [get_ports mmc_scl]
set_property -dict {PACKAGE_PIN B11 IOSTANDARD LVCMOS33} [get_ports mmc_sda]
set_property -dict {PACKAGE_PIN A11 IOSTANDARD LVCMOS33} [get_ports gnss_rx]
set_property -dict {PACKAGE_PIN D12 IOSTANDARD LVCMOS33} [get_ports gnss_tx]
set_property -dict {PACKAGE_PIN D13 IOSTANDARD LVCMOS33} [get_ports gnss_pps]

# Existing sensor-hub example: JB IMU SPI and active-low interrupt.
set_property -dict {PACKAGE_PIN E15 IOSTANDARD LVCMOS33} [get_ports imu_cs_n]
set_property -dict {PACKAGE_PIN E16 IOSTANDARD LVCMOS33} [get_ports imu_mosi]
set_property -dict {PACKAGE_PIN D15 IOSTANDARD LVCMOS33} [get_ports imu_miso]
set_property -dict {PACKAGE_PIN C15 IOSTANDARD LVCMOS33} [get_ports imu_sclk]
set_property -dict {PACKAGE_PIN J17 IOSTANDARD LVCMOS33} [get_ports imu_int1_n]

# Existing sensor-hub example: JD barometer SPI and interrupt.
set_property -dict {PACKAGE_PIN D4 IOSTANDARD LVCMOS33 SLEW SLOW} [get_ports baro_cs_n]
set_property -dict {PACKAGE_PIN D3 IOSTANDARD LVCMOS33 SLEW SLOW} [get_ports baro_mosi]
set_property -dict {PACKAGE_PIN F4 IOSTANDARD LVCMOS33} [get_ports baro_miso]
set_property -dict {PACKAGE_PIN F3 IOSTANDARD LVCMOS33 SLEW SLOW} [get_ports baro_sclk]
set_property -dict {PACKAGE_PIN E2 IOSTANDARD LVCMOS33} [get_ports baro_int]

# STM transmit-only SPI on JC1/JC2/JC3 (NSS/SCK/MOSI).
set_property -dict {PACKAGE_PIN U12 IOSTANDARD LVCMOS33} [get_ports stm_cs_n]
set_property -dict {PACKAGE_PIN V12 IOSTANDARD LVCMOS33} [get_ports stm_sclk]
set_property -dict {PACKAGE_PIN V10 IOSTANDARD LVCMOS33} [get_ports stm_mosi]

# User selected main computation debug on onboard USB UART (D10).
# Sensor debug remains available separately on JC8; adapter/wiring is unverified.
set_property -dict {PACKAGE_PIN D10 IOSTANDARD LVCMOS33} [get_ports uart_tx]
set_property -dict {PACKAGE_PIN V14 IOSTANDARD LVCMOS33} [get_ports sensor_uart_tx]
# Board status LEDs follow the existing sensor-hub example.
set_property -dict {PACKAGE_PIN H5 IOSTANDARD LVCMOS33} [get_ports {led[0]}]
set_property -dict {PACKAGE_PIN J5 IOSTANDARD LVCMOS33} [get_ports {led[1]}]
set_property -dict {PACKAGE_PIN T9 IOSTANDARD LVCMOS33} [get_ports {led[2]}]
set_property -dict {PACKAGE_PIN T10 IOSTANDARD LVCMOS33} [get_ports {led[3]}]

set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]
