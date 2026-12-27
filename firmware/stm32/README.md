# STM32 FPGA link module

`FPGA_Link.c` and `FPGA_Link.h` are byte-identical copies of the final project's FPGA receiver/PKT2 decoder integration module. SPI3 is configured as a Mode 3, 8-bit, MSB-first slave. The 2,048-byte DMA ring resides in ordinary SRAM.

The module depends on `system_def.h`, STM32F405 device/CMSIS definitions, original startup/linker arrangement and the application consuming decoded packets. It is not a complete firmware build. Mission control and SD logging are outside this module; decoding a packet does not demonstrate that those operations have completed.

See [build context](../../docs/build-and-dependencies.md) and [validation](../../docs/validation.md) for the original compile/replay evidence and its limits.
