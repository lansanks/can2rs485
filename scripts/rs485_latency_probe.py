#!/usr/bin/env python3
"""High-rate RS485 loopback latency probe for fixed-size STM32 echo firmware."""

from __future__ import annotations

import argparse
import math
import os
import select
import sys
import time
from typing import Iterable

try:
    import serial
except ImportError:
    serial = None


DEFAULT_BAUD = 4_000_000
DEFAULT_RATE_HZ = 200.0
DEFAULT_DURATION_S = 10.0
DEFAULT_FRAME = bytes.fromhex("FE EE 11 00 00 3D 00 00 00 00 00 00 00 00 05 7B 7B")
DEFAULT_SEQ_OFFSET = 3
DEFAULT_READ_SIZE = 4096


class FixedFrameParser:
    def __init__(self, frame_size: int, header: bytes | None) -> None:
        self.frame_size = frame_size
        self.header = header
        self.buffer = bytearray()
        self.dropped = 0

    def feed(self, data: bytes) -> list[bytes]:
        if self.header is None:
            return self._feed_fixed(data)
        return self._feed_header_sync(data)

    def _feed_fixed(self, data: bytes) -> list[bytes]:
        frames: list[bytes] = []
        self.buffer.extend(data)
        while len(self.buffer) >= self.frame_size:
            frames.append(bytes(self.buffer[: self.frame_size]))
            del self.buffer[: self.frame_size]
        return frames

    def _feed_header_sync(self, data: bytes) -> list[bytes]:
        frames: list[bytes] = []
        header = self.header
        assert header is not None

        self.buffer.extend(data)
        while True:
            header_pos = self.buffer.find(header)
            if header_pos < 0:
                keep = bool(self.buffer and self.buffer[-1] == header[0])
                self.dropped += len(self.buffer) - (1 if keep else 0)
                self.buffer[:] = header[:1] if keep else b""
                break

            if header_pos > 0:
                self.dropped += header_pos
                del self.buffer[:header_pos]

            if len(self.buffer) < self.frame_size:
                break

            frames.append(bytes(self.buffer[: self.frame_size]))
            del self.buffer[: self.frame_size]

        return frames


def require_pyserial() -> None:
    if serial is None:
        raise SystemExit("pyserial is required. Install it with: python3 -m pip install pyserial")


def parse_hex_bytes(text: str) -> bytes:
    cleaned = text.replace(",", " ").replace(":", " ").replace("-", " ")
    parts = cleaned.split()
    if len(parts) == 1 and len(parts[0]) > 2:
        token = parts[0]
        if token.startswith(("0x", "0X")):
            token = token[2:]
        return bytes.fromhex(token)
    return bytes(int(part.removeprefix("0x"), 16) for part in parts)


def positive_float(text: str) -> float:
    value = float(text)
    if value <= 0.0:
        raise argparse.ArgumentTypeError("value must be positive")
    return value


def positive_int(text: str) -> int:
    value = int(text, 0)
    if value <= 0:
        raise argparse.ArgumentTypeError("value must be positive")
    return value


def find_latency_timer_path(port: str) -> str | None:
    tty_name = os.path.basename(os.path.realpath(port))
    device_path = os.path.realpath(os.path.join("/sys/class/tty", tty_name, "device"))

    current = device_path
    for _ in range(8):
        latency_path = os.path.join(current, "latency_timer")
        if os.path.exists(latency_path):
            return latency_path
        parent = os.path.dirname(current)
        if parent == current:
            break
        current = parent
    return None


def configure_serial_low_latency(port: str, enabled: bool) -> None:
    if not enabled:
        return

    latency_path = find_latency_timer_path(port)
    if latency_path is None:
        print(f"No USB serial latency_timer found for {port}.", flush=True)
        return

    try:
        with open(latency_path, "r", encoding="ascii") as fp:
            before = fp.read().strip()
    except OSError as exc:
        print(f"Could not read {latency_path}: {exc}", flush=True)
        return

    if before != "1":
        try:
            with open(latency_path, "w", encoding="ascii") as fp:
                fp.write("1\n")
        except OSError as exc:
            print(f"Could not set {latency_path}: {exc}", flush=True)
            return

    try:
        with open(latency_path, "r", encoding="ascii") as fp:
            after = fp.read().strip()
    except OSError:
        after = "unknown"

    print(f"USB serial latency_timer: {latency_path} {before} -> {after} ms", flush=True)


def percentile(sorted_values: list[float], percent: float) -> float:
    if not sorted_values:
        return 0.0
    index = max(0, min(len(sorted_values) - 1, math.ceil((percent / 100.0) * len(sorted_values)) - 1))
    return sorted_values[index]


def read_serial_available(ser: serial.Serial, read_size: int) -> bytes:
    waiting = ser.in_waiting
    if waiting <= 0:
        return b""

    chunks = [ser.read(min(waiting, read_size))]
    while ser.in_waiting > 0:
        chunks.append(ser.read(min(ser.in_waiting, read_size)))
    return b"".join(chunks)


def build_frame(base_frame: bytes, seq_offset: int, seq: int) -> bytes:
    frame = bytearray(base_frame)
    frame[seq_offset : seq_offset + 2] = (seq & 0xFFFF).to_bytes(2, "little")
    return bytes(frame)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Measure fixed-frame RS485 echo latency and batching.")
    parser.add_argument("port", help="serial port, for example /dev/ttyUSB0")
    parser.add_argument("--baud", type=positive_int, default=DEFAULT_BAUD)
    parser.add_argument("--rate-hz", type=positive_float, default=DEFAULT_RATE_HZ)
    parser.add_argument("--duration", type=positive_float, default=DEFAULT_DURATION_S)
    parser.add_argument("--frame-hex", type=parse_hex_bytes, default=DEFAULT_FRAME)
    parser.add_argument("--frame-size", type=positive_int, default=len(DEFAULT_FRAME))
    parser.add_argument("--seq-offset", type=int, default=DEFAULT_SEQ_OFFSET)
    parser.add_argument("--read-size", type=positive_int, default=DEFAULT_READ_SIZE)
    parser.add_argument("--drain-time", type=positive_float, default=0.5)
    parser.add_argument("--no-header-sync", action="store_true", help="parse fixed chunks without FE EE resync")
    parser.add_argument("--no-configure-low-latency", action="store_true")
    return parser


def run_probe(args: argparse.Namespace) -> int:
    if len(args.frame_hex) != args.frame_size:
        raise SystemExit(f"--frame-hex length {len(args.frame_hex)} does not match --frame-size {args.frame_size}")
    if args.seq_offset < 0 or (args.seq_offset + 2) > args.frame_size:
        raise SystemExit("--seq-offset must leave room for two sequence bytes inside the frame")
    if args.duration * args.rate_hz >= 65535:
        raise SystemExit("sequence is 16-bit; reduce --duration or --rate-hz below 65535 total frames")

    configure_serial_low_latency(args.port, not args.no_configure_low_latency)

    header = None if args.no_header_sync else args.frame_hex[:2]
    parser = FixedFrameParser(args.frame_size, header)
    period_s = 1.0 / args.rate_hz
    sent_times_ns: dict[int, int] = {}
    received: set[int] = set()
    latencies_ms: list[float] = []

    sent = 0
    dup = 0
    future = 0
    reads = 0
    rx_bytes = 0
    max_read = 0
    max_rx_gap_ms = 0.0
    late_gt20ms = 0
    last_rx_ns: int | None = None

    with serial.Serial(args.port, args.baud, timeout=0, write_timeout=0.05) as ser:
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        print(
            f"Starting RS485 latency probe: port={args.port} baud={args.baud} "
            f"rate={args.rate_hz:.1f}Hz duration={args.duration:.3f}s frame_size={args.frame_size}",
            flush=True,
        )

        start_s = time.monotonic()
        end_send_s = start_s + args.duration
        end_read_s = end_send_s + args.drain_time
        next_send_s = start_s

        while time.monotonic() < end_read_s:
            now_s = time.monotonic()

            if now_s < end_send_s and now_s >= next_send_s:
                frame = build_frame(args.frame_hex, args.seq_offset, sent)
                sent_times_ns[sent] = time.monotonic_ns()
                ser.write(frame)
                ser.flush()
                sent += 1
                next_send_s += period_s
                if next_send_s < now_s:
                    next_send_s = now_s + period_s

            data = read_serial_available(ser, args.read_size)
            if data:
                reads += 1
                rx_bytes += len(data)
                max_read = max(max_read, len(data))
                for frame in parser.feed(data):
                    rx_ns = time.monotonic_ns()
                    if last_rx_ns is not None:
                        max_rx_gap_ms = max(max_rx_gap_ms, (rx_ns - last_rx_ns) / 1_000_000.0)
                    last_rx_ns = rx_ns

                    seq = int.from_bytes(frame[args.seq_offset : args.seq_offset + 2], "little")
                    if seq in received:
                        dup += 1
                        continue
                    received.add(seq)

                    sent_ns = sent_times_ns.get(seq)
                    if sent_ns is None:
                        future += 1
                        continue

                    latency_ms = (rx_ns - sent_ns) / 1_000_000.0
                    latencies_ms.append(latency_ms)
                    if latency_ms > 20.0:
                        late_gt20ms += 1

            timeout_s = min(0.001, max(0.0, next_send_s - time.monotonic()))
            if timeout_s > 0.0:
                try:
                    select.select([ser.fileno()], [], [], timeout_s)
                except (OSError, ValueError):
                    time.sleep(timeout_s)

    valid_rx = sum(1 for seq in received if seq in sent_times_ns)
    missing = sent - valid_rx
    sorted_latencies = sorted(latencies_ms)

    print(
        f"SUMMARY sent={sent} unique_rx={valid_rx} missing={missing} dup={dup} future={future} "
        f"dropped={parser.dropped} reads={reads} rx_bytes={rx_bytes} max_read={max_read} "
        f"max_rx_gap_ms={max_rx_gap_ms:.3f}",
        flush=True,
    )
    print(
        f"LATENCY_MS count={len(sorted_latencies)} "
        f"p50={percentile(sorted_latencies, 50):.3f} "
        f"p95={percentile(sorted_latencies, 95):.3f} "
        f"p99={percentile(sorted_latencies, 99):.3f} "
        f"max={(sorted_latencies[-1] if sorted_latencies else 0.0):.3f}",
        flush=True,
    )
    print(f"late_gt20ms={late_gt20ms}", flush=True)
    return 0


def main(argv: Iterable[str] | None = None) -> int:
    require_pyserial()
    args = build_parser().parse_args(argv)
    return run_probe(args)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
