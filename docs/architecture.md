# Architecture

## Work partition

The FPGA owns sensor acquisition, timestamped buffering, sample selection, initialization/control, EKF execution, result capture, and packet transmission. The STM32 receives and decodes packets while retaining mission functions, telemetry, and logging. The host PC displays passive observations; it is outside the real-time computation path.

| Block | Main sources | Responsibility |
| --- | --- | --- |
| Board | `nav_sensor_board_tx_only.sv` | Physical pins, 100 MHz reset release, shared tick counter, manual VIO controls |
| Sensor integration | `nav_sensor_top.sv`, `sensor_hub_catalog_core.sv` | Sensor interfaces, native records, FIFO backpressure and the HUB boundary |
| Navigation | `nav_top.sv`, `nav_control_core.sv` | Selection, epochs/timestamps, INIT/LOAD/RUN gating, admission and fault accounting |
| Input conversion | `nav_ingress_checked.sv`, `nav_native_mapper_checked.sv` | Checked records and the accepted request presented to the engine |
| EKF dependency | `all_hls_nav_top` (C94) | Initialization, nominal-state prediction, full covariance and measurement corrections |
| Packet | `packet_core.sv`, `packet_ekf_engine_capture.sv` | Protected result capture, packet construction, transport ownership |
| SPI | `fpga_stm_link.v`, `fpga_stm_link_core.sv` | Byte stream and physical transmission; final board mode is TX_ONLY |
| Debug | `debug_uart_ekf_engine_observer.sv`, `debug_uart_core.sv` | Passive binary observation, with loss accounting instead of computation stalls |
| MCU | `FPGA_Link.c`, `FPGA_Link.h` | SPI3 slave/DMA buffering and explicit PKT2 field decoding |

Filenames in this table refer to `rtl/` except the MCU files in `firmware/stm32/`. The integration source `nav_compute_top_packet_r3_debug400_next.sv` declares module `nav_compute_top`; its historical filename is retained byte-for-byte.

## Sensor boundary

The sensors are ICM-45686 (IMU), MAX-M10S (GNSS), MMC5603 (magnetometer), and BMP585 (barometer). Native records preserve source identity, sample time, sequence and validity/error metadata. FIFOs and ingress storage have different ownership roles; they do not guarantee lossless operation under infinite downstream stalls.

IMU measurements are body-axis acceleration in m/s² and angular rate in rad/s. Magnetometer measurements are body-axis Tesla. GNSS retains its native integer fields and provenance before the engine's local conversion. Barometer input is pressure in hPa/mbar and temperature in °C. The integration must not apply the same unit conversion or calibration twice.

## Initialization and result ownership

The controller selects and holds a complete request while the engine executes. Result space is reserved before launch. INIT Complete supplies the computed initial state; RUN is gated until the same initial state has been explicitly loaded and acknowledged. A full FIFO or the end of sample collection alone does not enable RUN.

The Packet capture boundary owns the engine completion handshake and atomically preserves the result with its accepted request. A later sensor value is not substituted into an earlier result. The generic Packet/link implementation retains session, frame and retry identities. The selected board wrapper sets transmit-only operation, so physical SPI completion does not establish an MCU application acknowledgement or SD-card persistence.

## Timing closure in the final TOP

The chosen board configuration is `d_ram_local_ticks`. It uses the board's common-reset 64-bit counter, incremented once per 100 MHz clock, with `UNIT_STEP_TICKS=1`. The board wrapper sets `CS_SETUP_CYCLES=12` (120 ns nominal FPGA clock interval) for STM32 SPI setup margin.

The final integration uses a registered sensor-to-ingress boundary, checked ingress and split control/result boundaries. These changes address integration path depth while preserving the supplied engine's internal arithmetic architecture. The post-route timing result applies to this concrete board configuration, not every generic parameter combination.

## C94 arithmetic dependency

The engine retains a 22-component nominal state and a 21 x 21 error covariance. The poster describes one shared FP32 multiplier/adder covariance lane, a two-bank BRAM matrix pool, and 64 interleaved LUTRAM partial-sum contexts. Structural zeros and identity contributions reduce the multiplication count for the two covariance products from 18,522 to 1,386. The same matrix kernel serves covariance prediction and Joseph-form correction.

The two-/four-lane extensions in the poster are future work. They are not used to claim the measured final implementation's resource or latency results.
