# UART observation tools

These tools inspect passive debug streams without controlling FPGA computation. `parsers/decode_trace.py` decodes HUB1 sensor records; `parsers/minimal_debug_packet.py` decodes D11C/D11M computation observations. `live_monitor.py` displays recent values and frame age.

For live serial use, install `pyserial` in your Python environment and select the actual ports:

```powershell
python -m pip install pyserial
python tools/live_monitor.py --list-ports
python tools/live_monitor.py --sensor COM6
python tools/live_monitor.py --ekf COM14
python tools/live_monitor.py --sensor COM6 --ekf COM14
```

COM6 and COM14 are examples. Set `--baud` to the configured FPGA UART rate (2,000,000 bps in the retained monitor setup). The Arty USB UART carries main Debug; optional sensor Debug TX uses JC8 with a suitable adapter and common ground.

D11C contains the observation associated with a normal RUN result, not every sensor or INIT sample. HUB1 carries acquisition records. Neither UART output alone proves successful STM32 SPI reception. Frame age, sample sequence and validity fields must be considered when interpreting values.

These files are unchanged publication copies. The decoders use only the standard library; `pyserial` is needed only for live monitoring. No raw captures are included.
