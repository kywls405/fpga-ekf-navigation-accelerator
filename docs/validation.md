# Validation and measured results

The final poster and preserved implementation/test records describe complementary evidence. Publishing this repository did not rerun synthesis, simulation, firmware builds, or board tests.

## Routed implementation

The final `nav_sensor_board_tx_only` design targets `xc7a100tcsg324-1` in Vivado 2024.2. The original selected implementation and preserved rebuild have WNS +0.099 ns, WHS +0.013 ns and WPWS +3.750 ns at a 10 ns clock. Setup, hold and pulse-width failing endpoint counts are zero.

Resource totals are 49,821 LUT, 64,705 FF, 31 DSP, and 28 RAMB36 plus 3 RAMB18. Memory usage is 59 BRAM18K equivalents; parent/child utilization and memory-equivalent units must not be summed again. LUTRAM 4,192 and SRL 205 are included in the 49,821 LUT total.

[Summary with original report hashes](../results/post-route-summary.json) · [Selected original report sections](../results/vivado-report-excerpt.txt)

This is constrained internal timing after routing. The source XDC defines the board clock and pin assignments. External sensor/SPI timing, board wiring and live DMA/RTOS behavior have their own checks; positive internal WNS alone does not establish them.

## RTL and software verification

| Scope | Preserved result | Interpretation |
| --- | --- | --- |
| Poster engine verification | 10,477 INIT calls; 25 RUN commands; 441 covariance elements checked per RUN | Bit-for-bit comparison with the C++ reference; not an independent proof of navigation equations |
| Final integrated C94 regression | Each Debug mode: 10,472 INIT + 1 LOAD + 14 RUN; 104,869 checks | Matching computation and 10,487 PKT2 records between Debug ON/OFF |
| Physical transport tail in RTL regression | Final 16 packets; 46,520 sampled edges | Actual PHY RTL at the tail; earlier traffic uses accelerated transport |
| Final sensor transport models | 37 focused checks | Digital sensor models including FIFO/full, NACK/watchdog, missing DRDY and reset cases |
| STM32 receiver checks | Cortex-M4 compile/link; host replay of 10,487 PKT2 records; 879 ring wraps | Software and buffering evidence, separate from sustained physical DMA load |

The poster's 10,477-call engine test and 10,472-call integrated test are different runs; their counts are not combined.

## Poster-reported processing measurements

At 100 MHz, state plus full covariance prediction takes 28,441 cycles / 284.41 us. That is 45.5% of the nominal 625 us IMU interval. Other measured FPGA update latencies are GNSS 807.63 us, barometer 332.59 us and magnetometer 663.61 us. These kernel timings do not by themselves establish the worst-case schedule for simultaneous measurements.

Measured MCU CPU utilization changes from 69.20% to 27.47%, a reduction of 41.73 percentage points. Relative latency comparisons are in [poster-measurements.json](../results/poster-measurements.json).

## Ground comparison

The poster uses a common 1,013.7 s ground-test interval and a Pixhawk RTK reference.

| RMSE metric | Baseline Electra | FPGA Electra |
| --- | ---: | ---: |
| Horizontal position (m) | 1.655 | 1.639 |
| Vertical position (m) | 2.001 | 2.101 |
| 3D position (m) | 2.597 | 2.644 |
| 3D velocity (m/s) | 0.133 | 0.123 |
| Roll (deg) | 0.484 | 0.404 |
| Pitch (deg) | 0.614 | 0.628 |

The systems show comparable agreement with this reference. Some metrics improve and some increase. The test does not establish flight qualification or universally lower navigation error.
