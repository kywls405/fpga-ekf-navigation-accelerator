"""Live HUB1 sensor and D11C/D11M EKF UART monitor (read only)."""
from __future__ import annotations

import argparse
import math
import struct
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "parsers"))
import decode_trace as hub
import minimal_debug_packet as ekf


class StreamDecoder:
    """Recover frames across arbitrary read boundaries; reject bad frames."""

    def __init__(self, kind):
        self.kind = kind
        self.magic = b"HUB1" if kind == "sensor" else b"\xa5\x5a"
        self.buffer = bytearray()
        self.bad = 0
        self.noise = 0

    def feed(self, chunk):
        self.buffer.extend(chunk)
        frames = []
        while True:
            pos = self.buffer.find(self.magic)
            if pos < 0:
                keep = min(len(self.buffer), len(self.magic) - 1)
                self.noise += len(self.buffer) - keep
                if keep:
                    del self.buffer[:-keep]
                else:
                    self.buffer.clear()
                break
            if pos:
                self.noise += pos
                del self.buffer[:pos]
            if len(self.buffer) < 8:
                break
            if self.kind == "sensor":
                payload = self.buffer[7]
                length = 36 + payload
                plausible = payload in (64, 128)
                decode = hub.decode_frame
            else:
                length = 36 + struct.unpack_from("<H", self.buffer, 6)[0]
                plausible = 36 <= length <= 199
                decode = ekf.decode_frame
            if not plausible:
                self.bad += 1
                del self.buffer[0]
                continue
            if len(self.buffer) < length:
                break
            try:
                frame = decode(bytes(self.buffer[:length]))
            except (ValueError, struct.error, OverflowError):
                self.bad += 1
                del self.buffer[0]
                continue
            del self.buffer[:length]
            frames.append(frame)
        return frames


class Reader:
    def __init__(self, kind, port, baud, serial_module):
        self.kind, self.port = kind, port
        self.decoder = StreamDecoder(kind)
        self.ser = serial_module.Serial(port=None, baudrate=baud, bytesize=8,
            parity="N", stopbits=1, timeout=0.1, xonxoff=False,
            rtscts=False, dsrdtr=False)
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.port = port
        self.lock = threading.Lock()
        self.latest = {}
        self.counts = {}
        self.byte_count = 0
        self.error = None
        self.stop = threading.Event()

    def start(self):
        self.ser.open()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        try:
            while not self.stop.is_set():
                chunk = self.ser.read(8192)
                if not chunk:
                    continue
                decoded = self.decoder.feed(chunk)
                now = time.monotonic()
                with self.lock:
                    self.byte_count += len(chunk)
                    for frame in decoded:
                        key = frame.get("source") if self.kind == "sensor" else frame.get("record")
                        self.latest[key] = (now, frame)
                        self.counts[key] = self.counts.get(key, 0) + 1
                        if self.kind == "ekf" and key == "run":
                            # Keep one independent latest observation per sensor;
                            # fast IMU updates must not erase slower GNSS/BARO/MAG.
                            self.latest[f"observation:{frame['source']}"] = (now, frame)
        except Exception as exc:
            with self.lock:
                self.error = str(exc)

    def snapshot(self):
        with self.lock:
            return dict(self.latest), dict(self.counts), self.byte_count, self.error

    def close(self):
        self.stop.set()
        if hasattr(self, "thread"):
            self.thread.join(timeout=2)
        if self.ser.is_open:
            self.ser.close()


def fmt(values, digits=5):
    return "[" + ", ".join("?" if x is None or not math.isfinite(x) else f"{x:.{digits}g}" for x in values) + "]"


def describe_sensor(frame):
    n = frame["native"]
    source = frame["source"]
    if not frame["native_valid"]:
        err = n.get("error")
        sid = n.get("sensor_id")
        details = []
        if err is not None:
            details.append(f"error=0x{err:02X}")
        if sid is not None:
            details.append(f"id=0x{sid:02X}")
        if source == "GNSS":
            details.append(f"fix={n['fix_type']} sats={n['num_sv']}")
        return "INVALID (not a valid measurement) " + " ".join(details)
    if source == "IMU":
        return f"accel m/s^2={fmt(n['accel_body_mps2'])} gyro rad/s={fmt(n['gyro_body_radps'])} id=0x{n['sensor_id']:02X}"
    if source == "MAG":
        return f"mag uncalibrated T={fmt(n['mag_body_tesla_uncalibrated'])}"
    if source == "BARO":
        return f"temperature C={n['temperature_c']:.4f} pressure hPa={n['pressure_hpa']:.4f}"
    return (f"fix={n['fix_type']} sats={n['num_sv']} lat={n['lat_deg']:.7f} "
            f"lon={n['lon_deg']:.7f} altitude m={n['hmsl_m']:.3f}")


def describe_ekf(frame):
    if frame["record"] == "status":
        return (f"epoch={frame['epoch']} valid={frame['epoch_valid']} observed={frame['observed']} "
                f"eligible={frame['eligible']} skipped={frame['skipped']} "
                f"dropped={frame['dropped']} malformed={frame['malformed']} admitted={frame['admitted']}")
    state = struct.unpack("<22f", bytes.fromhex(frame["nominal_bits"]))
    return (f"epoch={frame['epoch']} source={frame['source']} seq={frame['sample_seq']} "
            f"sample_valid={frame['sample_valid']} tag_valid={frame['tag_valid']}\n"
            f"    position={fmt(state[0:3])} velocity={fmt(state[3:6])} quaternion_wxyz={fmt(state[6:10])}\n"
            f"    accel_bias={fmt(state[10:13])} gyro_bias={fmt(state[13:16])} "
            f"mag_bias={fmt(state[16:19])} world_mag={fmt(state[19:22])}")


def describe_ekf_observation(frame):
    """D11C native observation bytes, not the complete sensor HUB stream."""
    raw = bytes.fromhex(frame["native_bits"])
    if not frame["sample_valid"] or not frame["tag_valid"]:
        return (f"INVALID sample_valid={frame['sample_valid']} "
                f"tag_valid={frame['tag_valid']} raw_hex={raw.hex()}")
    source = frame["source"]
    if source == 1:
        values = struct.unpack("<6f", raw)
        return f"accel body m/s^2={fmt(values[:3])} gyro body rad/s={fmt(values[3:])}"
    if source == 3:
        return f"mag body uncalibrated T={fmt(struct.unpack('<3f', raw))}"
    if source == 4:
        pressure, temperature = struct.unpack("<2f", raw)
        return f"pressure hPa={fmt([pressure])} temperature C={fmt([temperature])}"
    if source == 2:
        fix, flags, satellites, itow, lon, lat, height, hacc, vacc, vn, ve, vd, sacc = struct.unpack(
            "<BBBIiiiIIiiiI", raw)
        return (f"fix={fix} flags=0x{flags:02X} satellites={satellites} iTOW_ms={itow} "
                f"lat_deg={lat * 1e-7:.7f} lon_deg={lon * 1e-7:.7f} hMSL_m={height * .001:.3f} "
                f"velocity_NED_m/s={fmt([vn * .001, ve * .001, vd * .001])} "
                f"hAcc_m={hacc * .001:.3f} vAcc_m={vacc * .001:.3f} sAcc_m/s={sacc * .001:.3f}")
    return f"unknown sensor source={source} raw_hex={raw.hex()}"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sensor", metavar="COM", help="HUB1 sensor UART port, e.g. COM6")
    parser.add_argument("--ekf", metavar="COM", help="D11C/D11M main debug UART port, e.g. COM14")
    parser.add_argument("--baud", type=int, default=2000000, help="UART baud for both ports (default 2000000)")
    parser.add_argument("--interval", type=float, default=1.0, help="display refresh seconds (default 1)")
    parser.add_argument("--list-ports", action="store_true", help="list available serial ports")
    args = parser.parse_args()
    try:
        import serial
        import serial.tools.list_ports
    except ImportError:
        parser.exit(2, "pyserial not installed. Run: python -m pip install pyserial\n")
    if args.list_ports:
        ports = list(serial.tools.list_ports.comports())
        if not ports:
            print("No serial ports found.")
        for port in ports:
            print(f"{port.device}: {port.description}")
        return
    if not args.sensor and not args.ekf:
        parser.error("specify --sensor COMx, --ekf COMy, or --list-ports")
    if args.sensor and args.ekf and args.sensor.casefold() == args.ekf.casefold():
        parser.error("sensor and EKF must use different COM ports")
    if args.interval < 0.2 or not math.isfinite(args.interval) or args.baud <= 0:
        parser.error("interval must be at least 0.2 seconds and baud must be positive")

    readers = []
    try:
        for kind, port in (("sensor", args.sensor), ("ekf", args.ekf)):
            if port:
                reader = Reader(kind, port, args.baud, serial)
                readers.append(reader)
                reader.start()
                print(f"Connected {kind}: {port} at {args.baud} 8N1", flush=True)
        print("Read-only monitor. Ctrl+C to stop. Values are latest received; age is shown.", flush=True)
        while True:
            time.sleep(args.interval)
            now = time.monotonic()
            print(f"\n--- {time.strftime('%H:%M:%S')} ---", flush=True)
            for reader in readers:
                latest, counts, total, error = reader.snapshot()
                print(f"{reader.kind.upper()} {reader.port}: bytes={total} frames={sum(counts.values())} rejected={reader.decoder.bad} discarded_bytes={reader.decoder.noise}")
                if error:
                    print(f"  SERIAL ERROR: {error}")
                    continue
                if not latest:
                    print("  Waiting for valid frames...")
                keys = ("IMU", "GNSS", "MAG", "BARO") if reader.kind == "sensor" else ("status", "run")
                for key in keys:
                    if key in latest:
                        stamp, frame = latest[key]
                        desc = describe_sensor(frame) if reader.kind == "sensor" else describe_ekf(frame)
                        print(f"  {key} age={now-stamp:.1f}s: {desc}")
                if reader.kind == "ekf" and "run" not in latest:
                    print("  RUN result: not received yet (status frames are not EKF results).")
                if reader.kind == "ekf":
                    for source, name in ((1, "IMU"), (2, "GNSS"), (3, "MAG"), (4, "BARO")):
                        key = f"observation:{source}"
                        if key in latest:
                            stamp, frame = latest[key]
                            print(f"  EKF input {name} age={now-stamp:.1f}s seq={frame['sample_seq']}: "
                                  f"{describe_ekf_observation(frame)}")
            sys.stdout.flush()
            if all(r.error for r in readers):
                return 1
    except KeyboardInterrupt:
        print("\nStopped.")
    except (serial.SerialException, OSError) as exc:
        print(f"Serial port error: {exc}. Close CoolTerm/serial monitor or check the port.", file=sys.stderr)
        return 1
    finally:
        for reader in readers:
            reader.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main() or 0)
