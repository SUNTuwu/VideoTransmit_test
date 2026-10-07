#!/usr/bin/env python3
"""Validate and record the IMU1 USB stream; see docs/imu_protocol.md.

Usage: py -3.13 tools/imu_probe.py --port COM3 --seconds 20 --json artifacts/imu.json
No numpy required. `--self-test` needs only the Python standard library.
"""
from __future__ import annotations
import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import struct
import sys
import time
import zlib

MAGIC = b"IMU1"
PACKET_SIZE = 40


class PacketParser:
    def __init__(self):
        self.buffer = bytearray()
        self.crc_errors = 0
        self.discarded_bytes = 0

    def feed(self, data: bytes):
        self.buffer.extend(data)
        packets = []
        while len(self.buffer) >= 4:
            pos = self.buffer.find(MAGIC)
            if pos < 0:
                count = max(0, len(self.buffer) - 3)
                self.discarded_bytes += count
                del self.buffer[:count]
                break
            if pos:
                self.discarded_bytes += pos
                del self.buffer[:pos]
            if len(self.buffer) < PACKET_SIZE:
                break
            packet = bytes(self.buffer[:PACKET_SIZE])
            if zlib.crc32(packet[:36]) != struct.unpack_from("<I", packet, 36)[0]:
                self.crc_errors += 1
                self.discarded_bytes += 1
                del self.buffer[0]
                continue
            del self.buffer[:PACKET_SIZE]
            if packet[4] != 1 or packet[5] not in (1, 2, 3):
                self.discarded_bytes += PACKET_SIZE
                continue
            packets.append(packet)
        return packets


def decode_packet(packet: bytes):
    version, kind, flags, seq, timestamp_us = struct.unpack_from("<BBHIQ", packet, 4)
    result = dict(type=kind, version=version, flags=flags, seq=seq, timestamp_us=timestamp_us)
    if kind == 1:
        ax, ay, az, gx, gy, gz, temp, dropped = struct.unpack_from("<7hH", packet, 20)
        result.update(accel_g=[ax / 8192., ay / 8192., az / 8192.],
                      gyro_dps=[gx / 16.4, gy / 16.4, gz / 16.4],
                      temperature_c=temp / 340. + 36.53, dropped=dropped)
    elif kind == 2:
        result["send_us"] = struct.unpack_from("<Q", packet, 20)[0]
    elif kind == 3:
        whoami, address, rate, errors, interrupts, dropped = struct.unpack_from("<BBHIII", packet, 20)
        result.update(whoami=whoami, address=address, sample_hz=rate,
                      i2c_errors=errors, interrupts=interrupts, dropped=dropped)
    return result


def sync_observation(item, sent, arrival):
    """Validate a round trip; never conceal impossible timing by clamping RTT."""
    device_work_ns = (item["send_us"] - item["timestamp_us"]) * 1000
    rtt_ns = arrival - sent - device_work_ns
    if arrival < sent or not 0 <= device_work_ns <= 10_000_000 or not 0 <= rtt_ns <= 50_000_000:
        return None
    offset_ns = (sent + arrival) / 2 - (item["timestamp_us"] + item["send_us"]) * 500
    return dict(rtt_ms=rtt_ns / 1e6, offset_ns=offset_ns,
                host_mid_ns=(sent + arrival) / 2)


def self_test():
    raw = bytearray(40)
    struct.pack_into("<4sBBHIQ7hH", raw, 0, MAGIC, 1, 1, 19, 123, 123456789,
                     8192, 0, -8192, 164, -164, 0, 340, 0)
    struct.pack_into("<I", raw, 36, zlib.crc32(raw[:36]))
    for split in range(41):
        parser = PacketParser()
        packets = parser.feed(raw[:split]) + parser.feed(raw[split:])
        assert len(packets) == 1 and packets[0] == raw
    bad = raw.copy(); bad[24] ^= 1
    parser = PacketParser()
    packets = []
    for b in b"noiseIM" + bad + raw + raw:
        packets.extend(parser.feed(bytes([b])))
    assert len(packets) == 2 and parser.crc_errors == 1
    sample = decode_packet(packets[0])
    assert sample["seq"] == 123 and sample["accel_g"] == [1., 0., -1.]
    assert sample["gyro_dps"] == [10., -10., 0.]
    sync = dict(timestamp_us=1000, send_us=1020)
    observation = sync_observation(sync, 10_900_000, 11_120_000)
    assert observation and abs(observation["rtt_ms"] - .2) < 1e-9
    assert observation["offset_ns"] == 10_000_000
    assert sync_observation(sync, 100, 110) is None
    assert sync_observation(dict(timestamp_us=1020, send_us=1000), 0, 100_000) is None
    assert sync_observation(sync, 0, 100_000_000) is None
    print("PASS: packet splits, CRC/noise recovery, signed scales, impossible/delayed sync rejection")


def percentile(values, p):
    if not values:
        return None
    ordered = sorted(values)
    return ordered[round((len(ordered) - 1) * p)]


def probe(args):
    import serial
    from serial.tools import list_ports
    ports = [dict(port=p.device, description=p.description, vid=p.vid, pid=p.pid)
             for p in list_ports.comports()]
    if args.list:
        return dict(ports=ports)
    port = args.port
    if not port:
        matches = [p["port"] for p in ports if p["vid"] == 0x303a and p["pid"] == 0x1001]
        if len(matches) != 1:
            raise RuntimeError(f"Specify --port; expected one Espressif USB CDC, found: {ports}")
        port = matches[0]
    parser = PacketParser()
    samples, statuses, syncs = [], [], []
    read_sizes, read_times = [], []
    sync_rejected = 0
    pending = {}
    ser = serial.Serial()
    ser.port = port; ser.baudrate = 921600; ser.timeout = .003; ser.write_timeout = .1
    # Avoid the native USB download-mode/reset combination on open.
    ser.dtr = False; ser.rts = False
    ser.open()
    try:
        ser.reset_input_buffer()
        start = time.perf_counter_ns(); stop = start + int(args.seconds * 1e9)
        next_sync = start; nonce = 0
        while (now := time.perf_counter_ns()) < stop:
            if now >= next_sync:
                nonce += 1
                pending[nonce] = time.perf_counter_ns()
                ser.write(b"SYNC" + struct.pack("<I", nonce))
                next_sync = now + 100_000_000
                for old in list(pending):
                    if now - pending[old] > 2_000_000_000:
                        del pending[old]
            # Read exactly what is already available; no large blocking read batching.
            data = ser.read(max(1, min(4096, ser.in_waiting)))
            arrival = time.perf_counter_ns()
            if data:
                read_sizes.append(len(data)); read_times.append(arrival)
            for packet in parser.feed(data):
                item = decode_packet(packet); item["host_ns"] = arrival
                if item["type"] == 1:
                    samples.append(item)
                elif item["type"] == 3:
                    statuses.append(item)
                elif item["seq"] in pending:
                    sent = pending.pop(item["seq"])
                    observation = sync_observation(item, sent, arrival)
                    if observation:
                        syncs.append(observation)
                    else:
                        sync_rejected += 1
    finally:
        ser.close()
    if not samples:
        return dict(ok=False, port=port, error="No valid IMU sample received", ports=ports,
                    statuses=statuses[-3:], crc_errors=parser.crc_errors)
    delta_us = [b["timestamp_us"] - a["timestamp_us"] for a, b in zip(samples, samples[1:])]
    seq_deltas = [(b["seq"] - a["seq"]) & 0xffffffff for a, b in zip(samples, samples[1:])]
    resets = sum(d <= 0 for d in delta_us) + sum(d > 0x80000000 for d in seq_deltas)
    gaps = sum(max(0, d - 1) for d in seq_deltas if d < 0x80000000)
    span = samples[-1]["timestamp_us"] - samples[0]["timestamp_us"]
    rate = (len(samples) - 1) * 1e6 / span if span > 0 else 0
    gravity = [math.sqrt(sum(x * x for x in s["accel_g"])) for s in samples]
    gyro_rms = math.sqrt(statistics.mean(sum(v * v for v in s["gyro_dps"]) for s in samples))
    interrupt_fraction = statistics.mean(bool(s["flags"] & 2) for s in samples)
    status = statuses[-1] if statuses else {}
    dropped_delta = ((status["dropped"] - statuses[0]["dropped"]) & 0xffffffff
                     if len(statuses) > 1 else (samples[-1]["dropped"] - samples[0]["dropped"]) & 0xffff)
    error_delta = status.get("i2c_errors", 0) - (statuses[0]["i2c_errors"] if statuses else 0)
    expected_rate = status.get("sample_hz", 500)
    checks = dict(samples_present=True, crc_clean=parser.crc_errors == 0,
                  sequence_contiguous=gaps == 0, device_no_reset=resets == 0,
                  no_new_device_drops=dropped_delta == 0, no_new_i2c_errors=error_delta == 0,
                  rate_within_3_percent=abs(rate - expected_rate) <= expected_rate * .03,
                  interrupt_timestamps=interrupt_fraction > .99, whoami_ok=status.get("whoami") == 0x68,
                  sync_received=bool(syncs))
    if args.stationary:
        checks["stationary_gravity_0_8_to_1_2_g"] = .8 < statistics.mean(gravity) < 1.2
    best = min(syncs, key=lambda x: x["rtt_ms"]) if syncs else None
    # This is a USB/host timing estimate, not an optical motion-to-photon measurement.
    ages = [(s["host_ns"] - s["timestamp_us"] * 1000 - best["offset_ns"]) / 1e6
            for s in samples] if best else []
    receive_gaps_ms = [(b-a)/1e6 for a,b in zip(read_times, read_times[1:])]
    report = dict(ok=all(checks.values()), port=port, seconds=args.seconds, samples=len(samples),
                  rate_hz=rate, timestamp_delta_us_median=statistics.median(delta_us) if delta_us else None,
                  timestamp_delta_us_p99=percentile(delta_us, .99), sequence_missing=gaps,
                  crc_errors=parser.crc_errors, discarded_bytes=parser.discarded_bytes,
                  device_drop_delta=dropped_delta, i2c_error_delta=error_delta,
                  interrupt_fraction=interrupt_fraction, gravity_norm_g_mean=statistics.mean(gravity),
                  gyro_norm_dps_rms=gyro_rms, temperature_c_mean=statistics.mean(s["temperature_c"] for s in samples),
                  sync_count=len(syncs), sync_best_rtt_ms=best["rtt_ms"] if best else None,
                  sync_rejected=sync_rejected,
                  sync_best_offset_ns=best["offset_ns"] if best else None,
                  transport_age_ms_median=percentile(ages, .5), transport_age_ms_p99=percentile(ages, .99),
                  transport_age_ms_min=min(ages) if ages else None,
                  transport_age_negative_fraction=statistics.mean(age < 0 for age in ages) if ages else None,
                  sync_midpoint_uncertainty_ms=best["rtt_ms"] / 2 if best else None,
                  host_read_count=len(read_sizes), host_read_bytes_mean=statistics.mean(read_sizes),
                  host_read_gap_ms_p99=percentile(receive_gaps_ms, .99),
                  timing_note="Offset uses minimum-RTT midpoint; asymmetric USB delay and clock drift remain. MPU gyro DLPF adds ~2.8 ms before DRDY.",
                  last_status=status, checks=checks)
    if args.csv:
        path = Path(args.csv); path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(["seq", "device_us", "host_ns", "ax_g", "ay_g", "az_g",
                             "gx_dps", "gy_dps", "gz_dps", "temp_c", "flags", "dropped"])
            for s in samples:
                writer.writerow([s["seq"], s["timestamp_us"], s["host_ns"], *s["accel_g"],
                                 *s["gyro_dps"], s["temperature_c"], s["flags"], s["dropped"]])
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port")
    parser.add_argument("--seconds", type=float, default=15)
    parser.add_argument("--json")
    parser.add_argument("--csv")
    parser.add_argument("--stationary", action="store_true", help="Also check gravity norm; keep rig still")
    parser.add_argument("--list", action="store_true")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        self_test(); return 0
    if args.seconds <= 0:
        parser.error("--seconds must be positive")
    try:
        report = probe(args)
    except Exception as exc:
        report = dict(ok=False, error=str(exc), exception=type(exc).__name__)
    text = json.dumps(report, indent=2, ensure_ascii=True)
    print(text)
    if args.json:
        path = Path(args.json); path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text + "\n", encoding="utf-8")
    return 0 if report.get("ok", args.list) else 2


if __name__ == "__main__":
    sys.exit(main())
