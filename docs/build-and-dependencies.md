# Build context and dependencies

## Hardware baseline

- Board/device: Arty A7-100T, `xc7a100tcsg324-1`.
- FPGA tools: Vivado 2024.2; 100 MHz clock on E3.
- Selected board TOP: `nav_sensor_board_tx_only`.
- Sensor interfaces: IMU/BARO SPI, magnetometer I2C, GNSS UART/PPS.
- MCU link: 20 MHz SPI Mode 3, 8-bit, MSB first, FPGA-to-STM32 transmit-only.
- STM32 receiver: SPI3 slave, PB3 SCK / PB5 MOSI / PA4 hardware NSS, DMA buffer in ordinary SRAM. The generic receiver module also configures PB4 MISO.

Use the [final constraints](../constraints/arty_a7_tx_only_pins.xdc) as the pin reference. A matching ground and correct peripheral voltage/interface configuration are required. The final local project and bitstream were preserved separately from this source publication.

## Required FPGA dependencies

The final local Vivado project registers 198 inputs: 151 HDL files, 29 ROM data files, 17 XCI files, and one XDC. This publication copies 65 reviewed project-owned HDL files and the XDC without changing their bytes.

A full hardware build additionally requires:

1. **C94 `all_hls_nav_top`**: the separately supplied EKF engine's 80 HDL files, 29 ROM files and 10 floating-point IP configurations. Its mode/handshake/port definitions must match the integration exactly. The earlier C11 handoff is not an interchangeable substitute.
2. **Generated sensor integration wrappers**: the `sensor_hub_sensors` hierarchy and four generated frontend wrapper modules. Six generated HDL files are listed in [dependency-inventory.json](dependency-inventory.json) with hashes. They are omitted alongside generated/vendor implementations rather than repackaged under a project license.
3. **AMD IP generation**: AXI Quad SPI, AXI UART16550, AXI IIC, constant and VIO implementations. Seven project parameter references are in [ip/configuration](../ip/configuration/). They record original component values; they are not executable IP recreation scripts.

The VIO module is `nav_board_vio`, with three output probes (64-bit session, 32-bit epoch, 8-bit control) and twelve input probes. Output initialization is zero. Preserve the exact widths and board wrapper's rearm behavior.

Do not replace missing modules with stubs when measuring utilization or timing. The published resource table refers to the complete final implemented design, not the reduced source bundle alone.

## Project integration procedure

Use the complete retained final project when available. For a new authorized project, restore matching C94/ROM/generated-IP dependencies first, add the final HDL and XDC, set the TOP and device above, and verify the actual resolved compile graph and IP versions before building. This publication avoids offering an untested project-generation command.

The final board uses a shared-reset counter with `UNIT_STEP_TICKS=1`, `TX_ONLY=1`, and a 12-clock STM NSS setup interval. Changing those assumptions produces a different design and requires new verification and timing analysis.

## MCU integration

`firmware/stm32/FPGA_Link.c` and `.h` are the project receiver/decoder module. They depend on the original STM32F405 project, `system_def.h`, CMSIS/device definitions, startup/linker configuration and the surrounding application. They are not a standalone firmware image.

Start RX DMA before enabling the FPGA stream. Drain the 2,048-byte ring before DMA overwrites unread data. A decoded packet is not the same event as applying it to the mission application's state or completing SD logging.

## Host tools

The binary decoders use Python's standard library. Live serial monitoring additionally requires `pyserial`. See [tools/README.md](../tools/README.md). No serial port is opened by the publication integrity check.
