# FPGA EKF Navigation Accelerator

FPGA-assisted navigation for small launch vehicles, developed at Konkuk University. An Artix-7 acquires and timestamps four sensors, runs initialization and an EKF engine, and streams navigation packets to an STM32. The MCU retains mission management, telemetry, and logging responsibilities.

[![Published FPGA–MCU navigation architecture, extracted from the research poster](docs/images/system-architecture.webp)](docs/images/system-architecture.webp)

*Published FPGA–MCU navigation architecture, extracted from the research poster.*

[Architecture](docs/architecture.md) · [Validation](docs/validation.md) · [Research poster](docs/poster/navigation-accelerator-poster.pdf)

**Final integrated design: 100 MHz after routing, 78.58% LUT utilization, and 284.41 us nominal-state plus covariance prediction.**

[Research poster](docs/poster/navigation-accelerator-poster.pdf) | [Architecture](docs/architecture.md) | [Validation](docs/validation.md) | [Build dependencies](docs/build-and-dependencies.md) | [한국어 소개](docs/README.ko.md)

## Measured results

| Metric | Baseline MCU | FPGA-assisted system |
| --- | ---: | ---: |
| MCU CPU utilization | 69.20% | 27.47% |
| IMU prediction latency | 1,953.10 us | 284.41 us |
| GNSS update latency | 2,215.76 us | 807.63 us |
| Barometer update latency | 1,207.42 us | 332.59 us |
| Magnetometer update latency | 1,773.30 us | 663.61 us |

At 100 MHz, prediction of the nominal state and the full 21 x 21 covariance takes **28,441 cycles**, or **45.5% of a 625 us IMU period**. The baseline scheduled covariance prediction at 200 Hz and nominal-state prediction at 1.6 kHz. MCU CPU utilization fell by **41.73 percentage points**. These are measurements reported in the final poster; individual kernel latencies do not establish worst-case mixed-sensor system throughput.

### Integrated post-route utilization

Device: **XC7A100T-CSG324-1**. Tool: **Vivado 2024.2**. Board TOP: `nav_sensor_board_tx_only`.

| Resource | Used | Available | Utilization |
| --- | ---: | ---: | ---: |
| LUT | 49,821 | 63,400 | 78.58% |
| FF | 64,705 | 126,800 | 51.03% |
| BRAM18K equivalent | 59 | 270 | 21.85% |
| DSP48E1 | 31 | 240 | 12.92% |

**100 MHz internal timing met after routing:** WNS **+0.099 ns**, WHS **+0.013 ns**, with no setup or hold violations. BRAM usage is 28 RAMB36 plus 3 RAMB18, equivalent to 29.5 BRAM36 tiles or 59 BRAM18K blocks. LUTRAM and SRLs are already included in the LUT total.

[Machine-readable resource summary](results/post-route-summary.json) · [Preserved report excerpts](results/vivado-report-excerpt.txt)

## System architecture

```mermaid
flowchart LR
    S[IMU / GNSS / MAG / BARO] --> A[Sensor IPs and timestamped FIFOs]
    A --> N[HUB and navigation controller]
    N --> E[C94 INIT / LOAD / RUN engine]
    E --> P[Atomic result capture and packetizer]
    P --> X[20 MHz SPI transmit]
    X --> M[STM32 packet receiver]
    M --> F[Mission tasks / telemetry / logging]
    N -. passive observation .-> D[Binary UART debug]
    E -.-> D
    D --> H[PC decoder and live monitor]
```

The controller preserves the accepted measurement and its timestamp, reserves result capacity before launching computation, and enters RUN only after the computed initial state has been loaded and acknowledged. Debug is a passive observation path. The final board image uses **FPGA-to-STM32 transmit-only SPI**; the generic link RTL also contains other modes.

The supplied C94 engine uses one shared pipelined FP32 covariance lane, BRAM matrix storage, and interleaved LUTRAM partial sums. The final timing closure work preserved the engine's internal arithmetic architecture and improved integration/control boundaries. See [architecture and ownership](docs/architecture.md).

## Verification and ground comparison

- The poster reports bit-for-bit agreement with the C++ reference across **10,477 initialization calls and 25 RUN commands**, checking all 441 covariance elements on every RUN.
- The final integrated regression checked **10,472 INIT + 1 LOAD + 14 RUN** in each Debug ON/OFF mode. Computation results and 10,487 PKT2 records matched between modes. The tail used the actual SPI PHY RTL; accelerated transport was used earlier in the regression.
- The final poster compares the two systems against a Pixhawk RTK reference over a common **1,013.7 s** ground interval. Results show comparable agreement; not every error metric improves.

These are distinct verification scopes. The software/RTL checks, routed timing, and poster-reported hardware measurements are described separately in [validation](docs/validation.md).

## Repository layout

```text
rtl/                    Reviewed final sensor, HUB, control, Packet, Debug and SPI RTL
constraints/            Final Arty A7-100T pin and 100 MHz clock constraints
ip/configuration/       Sensor-interface and VIO parameter references
firmware/stm32/         FPGA SPI/DMA receiver and PKT2 decoder integration module
tools/                  Read-only UART monitor and binary decoders
docs/                   Architecture, dependencies, validation, credits and poster
results/                Curated measurements and post-route report excerpts
scripts/                Publication integrity check
```

This is a reviewed source-and-results publication of the final ASEC design. The separately supplied EKF core, vendor-generated IP implementations, full MCU SDK, build caches, bitstreams, and raw telemetry are excluded. A complete Vivado rebuild requires those dependencies. See [source scope and credits](docs/source-scope.md).

## Read the poster

Click the preview to open the original PDF.

[![Research poster: FPGA-based EKF navigation computation accelerator](docs/images/poster.png)](docs/poster/navigation-accelerator-poster.pdf)

## Explore the source

1. Start with [architecture](docs/architecture.md) and the [board wrapper](rtl/nav_sensor_board_tx_only.sv).
2. Review [build dependencies](docs/build-and-dependencies.md) before attempting a hardware build.
3. Use the [host tools](tools/README.md) to decode the binary observation stream.
4. Run `python scripts/verify_publication.py` to check the copied source and poster hashes. This check does not run FPGA simulation or synthesis.

Authors listed on the poster: **Junho Lee, Yeongjin Kim, Kyuho Lee, and Minwoo Hong**. This repository presents the final project and preserves the separation between the externally supplied EKF engine and the sensor/control/transport integration. See [credits and source terms](docs/source-scope.md).
