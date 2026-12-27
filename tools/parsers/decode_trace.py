"""Decode HUB1 raw acquisition traces. This is not an EKF result decoder."""
from __future__ import annotations
import argparse
import json
import math
import struct
import zlib
from pathlib import Path

MAGIC = b"HUB1"
SOURCES = {1: "IMU", 2: "GNSS", 3: "MAG", 4: "BARO"}


def u32(data: bytes, offset: int) -> int:
    return struct.unpack_from("<I", data, offset)[0]


def i32(data: bytes, offset: int) -> int:
    return struct.unpack_from("<i", data, offset)[0]


def u64(data: bytes, offset: int) -> int:
    return struct.unpack_from("<Q", data, offset)[0]


def native_fields(source: int, data: bytes, *, allow_legacy_imu: bool = False,
                  allow_legacy_mag: bool = False, allow_legacy_baro: bool = False) -> dict:
    if source == 1:
        if u32(data, 0) != 0x31554D49:
            raise ValueError("invalid IMU1 magic")
        version = data[7]
        fields = {
            "record_version": version, "error": data[4], "flags": data[5], "sensor_id": data[6],
            "error_count": u32(data, 36), "drdy_ticks": u64(data, 40),
            "done_ticks": u64(data, 48), "period_ticks_low32": u32(data, 56),
            "missed_drdy": u32(data, 60),
        }
        if version == 2:
            values = list(struct.unpack_from("<6f", data, 12))
            finite = all(math.isfinite(value) for value in values)
            display_values = [value if math.isfinite(value) else None for value in values]
            fields.update({
                "encoding": "binary32_body_si", "si_finite": finite,
                "accel_body_mps2": display_values[:3], "gyro_body_radps": display_values[3:],
                "si_binary32_bits": [u32(data, n) for n in (12, 16, 20, 24, 28, 32)],
            })
        elif version == 1 and allow_legacy_imu:
            fields.update({
                "encoding": "legacy_body_counts", "accel_body_counts": [i32(data, n) for n in (12, 16, 20)],
                "gyro_body_counts": [i32(data, n) for n in (24, 28, 32)],
            })
        else:
            raise ValueError("unsupported IMU version; SI requires v2, archived v1 requires --allow-legacy-imu")
        return fields
    if source == 2:
        if data[:3] != b"GN\x01":
            raise ValueError("unsupported GNSS native layout")
        pvt = data[36:]
        return {
            "encoding": "GN1_native_v1",
            "raw_native_13": {name: (data[offset] if name in ("fixType", "flags", "numSV") else
                                     i32(data, offset) if name in ("lon", "lat", "hMSL", "velN", "velE", "velD")
                                     else u32(data, offset)) for name, offset in
                              (("iTOW", 36), ("fixType", 56), ("flags", 57), ("numSV", 59),
                               ("lon", 60), ("lat", 64), ("hMSL", 72), ("hAcc", 76), ("vAcc", 80),
                               ("velN", 84), ("velE", 88), ("velD", 92), ("sAcc", 104))},
            "metadata_flags": data[3], "rx_start_ticks": u64(data, 8),
            "rx_done_ticks": u64(data, 16), "pps_ticks": u64(data, 24),
            "itow_delta_ms": u32(data, 32), "itow_ms": u32(pvt, 0),
            "fix_type": pvt[20], "gnss_fix_ok": bool(pvt[21] & 1), "num_sv": pvt[23],
            "lon_deg": i32(pvt, 24) * 1e-7, "lat_deg": i32(pvt, 28) * 1e-7,
            "hmsl_m": i32(pvt, 36) * .001,
            "velocity_ned_mps": [i32(pvt, n) * .001 for n in (48, 52, 56)],
            "hacc_m": u32(pvt, 40) * .001, "vacc_m": u32(pvt, 44) * .001,
            "sacc_mps": u32(pvt, 68) * .001,
        }
    if source == 3:
        magic = u32(data, 0)
        fields = {
            "error": data[37], "flags": data[36], "sensor_id": data[38], "status": data[39],
            "request_ticks": u64(data, 8), "done_ticks": u64(data, 16),
            "success_count": u32(data, 40), "error_count": u32(data, 44),
            "missed_slots": u32(data, 48), "fifo_drops_before_enqueue": u32(data, 52),
            "period_ticks": u64(data, 56),
        }
        if magic == 0x4D414702:
            values = list(struct.unpack_from("<3f", data, 24))
            fields.update({"record_version": 2, "encoding": "binary32_body_tesla",
                           "si_finite": all(math.isfinite(value) for value in values),
                           "mag_body_tesla_uncalibrated": [value if math.isfinite(value) else None for value in values],
                           "si_binary32_bits": [u32(data, n) for n in (24, 28, 32)]})
        elif magic == 0x4D414701 and allow_legacy_mag:
            fields.update({"record_version": 1, "encoding": "legacy_MAG1_counts",
                           "mag_body_counts": [i32(data, n) for n in (24, 28, 32)]})
        else:
            raise ValueError("unsupported MAG version; Tesla requires v2, archived v1 requires --allow-legacy-mag")
        return fields
    fields = {
        "record_version": data[7], "error": data[4], "flags": data[5], "sensor_id": data[6],
        "drdy_observed": bool(data[5] & 4), "int_status": data[20], "nvm_status": data[21],
        "osr_config": data[22], "effective_osr": data[23],
        "trigger_ticks": u64(data, 24), "drdy_ticks": u64(data, 32), "done_ticks": u64(data, 40),
        "period_ticks": u32(data, 48), "success_count": u32(data, 52),
        "error_count": u32(data, 56), "missed_slots": u32(data, 60),
    }
    if u32(data, 0) == 0x33524142 and data[7] == 3:
        temperature, pressure = struct.unpack_from("<2f", data, 12)
        fields.update({
            "encoding": "BAR3_binary32_hpa_degC", "si_finite": math.isfinite(temperature) and math.isfinite(pressure),
            "temperature_c": temperature if math.isfinite(temperature) else None,
            "pressure_hpa": pressure if math.isfinite(pressure) else None,
            "pressure_mbar": pressure if math.isfinite(pressure) else None,
            "si_binary32_bits": [u32(data, 12), u32(data, 16)],
        })
    elif u32(data, 0) == 0x31524142 and data[7] == 1 and allow_legacy_baro:
        fields.update({"encoding": "legacy_BAR1_v1_fixed_point",
                       "temperature_c": i32(data, 12) / 65536, "pressure_pa": u32(data, 16) / 64})
    else:
        raise ValueError("unsupported BARO version; require BAR3/v3, archived BAR1 requires --allow-legacy-baro; BAR2 is rejected")
    return fields


def decode_frame(frame: bytes, *, allow_legacy_imu: bool = False, allow_legacy_mag: bool = False,
                 allow_legacy_baro: bool = False) -> dict:
    if len(frame) < 36 or frame[:4] != MAGIC or frame[4] != 1 or frame[5] not in SOURCES:
        raise ValueError("invalid HUB1 header")
    source, flags, length = frame[5:8]
    if flags & 0xF8 or not flags & 2 or (flags & 1 and not flags & 4):
        raise ValueError("invalid flags or non-native consumer")
    if length != (128 if source == 2 else 64) or len(frame) != 36 + length:
        raise ValueError("invalid native record length")
    if zlib.crc32(frame[:-4]) != u32(frame, len(frame) - 4):
        raise ValueError("CRC mismatch")
    payload = frame[32:-4]
    offset = 4 if source in (2, 3) else 8
    if u32(frame, 12) != u32(payload, offset):
        raise ValueError("header/payload sequence mismatch")
    tick_offset = {1: 40, 2: 8, 3: 8, 4: 32}[source]
    if u64(frame, 16) != u64(payload, tick_offset):
        raise ValueError("header/payload timestamp mismatch")
    native = native_fields(source, payload, allow_legacy_imu=allow_legacy_imu,
                           allow_legacy_mag=allow_legacy_mag, allow_legacy_baro=allow_legacy_baro)
    if source in (1, 3, 4) and native.get("si_finite") is False and flags & 1:
        raise ValueError("non-finite SI cannot be advertised as native-valid")
    if source == 1:
        quality = payload[5] & 3 == 3 and payload[4] == 0 and payload[6] == 0xE9
    elif source == 2:
        quality = bool(payload[3] & 1) and not payload[3] & 8 and bool(payload[3] & 64) and bool(payload[3] & 36)
    elif source == 3:
        quality = bool(payload[36] & 1) and not payload[36] & 2 and payload[37] == 0 and payload[38] == 0x10
    else:
        required_flags = 7 if native["record_version"] == 3 else 3
        quality = payload[5] & required_flags == required_flags and payload[4] == 0 and payload[6] == 0x51
    if flags & 1 and not quality:
        raise ValueError("native-valid header contradicts sensor quality fields")
    return {
        "source": SOURCES[source], "source_id": source,
        "trace_attempt_seq": u32(frame, 8), "sensor_seq": u32(frame, 12),
        "sensor_ticks": u64(frame, 16), "native_accept_ticks": u64(frame, 24),
        "native_valid": bool(flags & 1), "format_ok": bool(flags & 4),
        "consumer": "native_acquisition_test", "tick_seconds": 1e-8,
        "native": native,
    }


def decode_stream(data: bytes, *, allow_legacy_imu: bool = False,
                  allow_legacy_mag: bool = False, allow_legacy_baro: bool = False) -> tuple[list[dict], dict]:
    frames, stats, pos = [], {"noise_bytes": 0, "invalid_frames": 0, "incomplete_tail": 0}, 0
    versions = {}
    while pos < len(data):
        start = data.find(MAGIC, pos)
        if start < 0:
            stats["noise_bytes"] += len(data) - pos
            break
        stats["noise_bytes"] += start - pos
        if len(data) - start < 8:
            stats["incomplete_tail"] = len(data) - start
            break
        length = 36 + data[start + 7]
        if data[start + 7] not in (64, 128):
            stats["invalid_frames"] += 1
            pos = start + 1
            continue
        if len(data) - start < length:
            stats["incomplete_tail"] = len(data) - start
            break
        try:
            decoded = decode_frame(data[start:start + length], allow_legacy_imu=allow_legacy_imu,
                                   allow_legacy_mag=allow_legacy_mag, allow_legacy_baro=allow_legacy_baro)
        except ValueError:
            stats["invalid_frames"] += 1
            pos = start + 1
            continue
        if decoded["source_id"] in (1, 3, 4):
            source = decoded["source"]
            version = decoded["native"]["record_version"]
            if source in versions and version != versions[source]:
                raise ValueError(f"mixed {source} native record versions in one capture")
            versions[source] = version
        frames.append(decoded)
        pos = start + length
    return frames, stats


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path)
    parser.add_argument("--hex", action="store_true", help="input is whitespace-separated captured hex bytes")
    parser.add_argument("--allow-legacy-imu", action="store_true", help="explicitly decode archived homogeneous IMU v1 count captures")
    parser.add_argument("--allow-legacy-mag", action="store_true", help="explicitly decode archived homogeneous MAG v1 count captures")
    parser.add_argument("--allow-legacy-baro", action="store_true", help="explicitly decode archived BAR1/v1 fixed point only; BAR2 is rejected")
    args = parser.parse_args()
    raw = bytes.fromhex(args.path.read_text()) if args.hex else args.path.read_bytes()
    frames, stats = decode_stream(raw, allow_legacy_imu=args.allow_legacy_imu,
                                 allow_legacy_mag=args.allow_legacy_mag, allow_legacy_baro=args.allow_legacy_baro)
    print(json.dumps({"frames": frames, "statistics": stats}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()

