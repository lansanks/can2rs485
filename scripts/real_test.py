#!/usr/bin/env python3
"""Real RS485 bridge test for commanding one RS01 motor through the STM32 bridge."""

from __future__ import annotations

import argparse
import os
import select
import signal
import sys
import time
from dataclasses import dataclass, field
from typing import Iterable

try:
    import serial
except ImportError:
    serial = None


DEFAULT_BAUD = 4_000_000
DEFAULT_RATE_HZ = 200.0
DEFAULT_RS485_ID = 1
DEFAULT_RS01_CAN_ID = 1
DEFAULT_TARGET_VELOCITY_RAD_S = 1.5
DEFAULT_KD = 1.0
DEFAULT_STOP_FRAMES = 20

UNITREE_COMMAND_SIZE = 17
UNITREE_FEEDBACK_SIZE = 16
UNITREE_COMMAND_HEAD = b"\xFE\xEE"
UNITREE_FEEDBACK_HEAD = b"\xFD\xEE"
UNITREE_MODE_STOP = 0
UNITREE_MODE_FOC = 1
UNITREE_TWO_PI = 6.2831853071795864769

DECODE_ERROR_KINDS = ("crc", "header", "length", "format")
FAULT_LABELS = {
    0: "normal",
    1: "over_temperature",
    2: "over_current",
    3: "voltage_fault",
    4: "encoder_fault",
    5: "reserved_5",
    6: "reserved_6",
    7: "reserved_7",
}


@dataclass(frozen=True)
class MotorCommand:
    motor_id: int
    mode: int
    position_rad: float
    velocity_rad_s: float
    torque_nm: float
    kp: float
    kd: float


@dataclass(frozen=True)
class MotorFeedback:
    motor_id: int
    mode: int
    position_rad: float
    velocity_rad_s: float
    torque_nm: float
    temperature_c: float
    fault: int


@dataclass
class TestStats:
    feedback_timeout: int = 0
    stale_feedback: int = 0
    extra_feedback: int = 0
    motor_fault_counts: list[int] = field(default_factory=lambda: [0] * 8)
    non_foc_feedback: int = 0

    def record_feedback(self, feedback: MotorFeedback) -> None:
        fault = feedback.fault & 0x07
        self.motor_fault_counts[fault] += 1
        if feedback.mode != UNITREE_MODE_FOC:
            self.non_foc_feedback += 1


class FeedbackDecodeError(ValueError):
    def __init__(self, kind: str, message: str) -> None:
        super().__init__(message)
        self.kind = kind


class UnitreeFeedbackParser:
    def __init__(self) -> None:
        self._buffer = bytearray()
        self.bad_frames = 0
        self.decode_errors = {kind: 0 for kind in DECODE_ERROR_KINDS}
        self.dropped_bytes = 0

    def feed(self, data: bytes) -> list[MotorFeedback]:
        decoded: list[MotorFeedback] = []

        self._buffer.extend(data)
        while True:
            header_pos = self._buffer.find(UNITREE_FEEDBACK_HEAD)
            if header_pos < 0:
                keep_head = bool(self._buffer and self._buffer[-1] == UNITREE_FEEDBACK_HEAD[0])
                self.dropped_bytes += len(self._buffer) - (1 if keep_head else 0)
                self._buffer[:] = UNITREE_FEEDBACK_HEAD[:1] if keep_head else b""
                break

            if header_pos > 0:
                self.dropped_bytes += header_pos
                del self._buffer[:header_pos]

            if len(self._buffer) < UNITREE_FEEDBACK_SIZE:
                break

            frame = bytes(self._buffer[:UNITREE_FEEDBACK_SIZE])
            try:
                decoded.append(decode_unitree_feedback(frame))
                del self._buffer[:UNITREE_FEEDBACK_SIZE]
            except FeedbackDecodeError as exc:
                self.bad_frames += 1
                self.decode_errors[exc.kind] = self.decode_errors.get(exc.kind, 0) + 1
                print(f"{time.time():.6f} BAD_FEEDBACK {exc}", flush=True)
                del self._buffer[0]
            except ValueError as exc:
                self.bad_frames += 1
                self.decode_errors["format"] += 1
                print(f"{time.time():.6f} BAD_FEEDBACK {exc}", flush=True)
                del self._buffer[0]

        return decoded


def require_pyserial() -> None:
    if serial is None:
        raise SystemExit("pyserial is required. Install it with: python3 -m pip install pyserial")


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
        except PermissionError:
            print(
                f"Warning: {latency_path} is {before} ms. Run: echo 1 | sudo tee {latency_path}",
                flush=True,
            )
            return
        except OSError as exc:
            print(f"Could not set {latency_path}: {exc}", flush=True)
            return

    try:
        with open(latency_path, "r", encoding="ascii") as fp:
            after = fp.read().strip()
    except OSError:
        after = "unknown"

    print(f"USB serial latency_timer: {latency_path} {before} -> {after} ms", flush=True)


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def crc16_ccitt(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = ((crc >> 1) ^ 0x8408) & 0xFFFF
            else:
                crc = (crc >> 1) & 0xFFFF
    return crc


def int16_to_bytes_le(value: int) -> bytes:
    return int(value).to_bytes(2, "little", signed=True)


def int32_to_bytes_le(value: int) -> bytes:
    return int(value).to_bytes(4, "little", signed=True)


def uint16_to_bytes_le(value: int) -> bytes:
    return int(value).to_bytes(2, "little", signed=False)


def encode_unitree_command(command: MotorCommand) -> bytes:
    frame = bytearray(UNITREE_COMMAND_SIZE)
    frame[0:2] = UNITREE_COMMAND_HEAD
    frame[2] = (command.motor_id & 0x0F) | ((command.mode & 0x07) << 4)
    frame[3:5] = int16_to_bytes_le(round(clamp(command.torque_nm, -127.99, 127.99) * 256.0))
    frame[5:7] = int16_to_bytes_le(round((command.velocity_rad_s / UNITREE_TWO_PI) * 256.0))
    frame[7:11] = int32_to_bytes_le(round((command.position_rad / UNITREE_TWO_PI) * 32768.0))
    frame[11:13] = uint16_to_bytes_le(round(clamp(command.kp, 0.0, 51.199) * 1280.0))
    frame[13:15] = uint16_to_bytes_le(round(clamp(command.kd, 0.0, 51.199) * 1280.0))
    frame[15:17] = uint16_to_bytes_le(crc16_ccitt(bytes(frame[:15])))
    return bytes(frame)


def decode_unitree_feedback(frame: bytes) -> MotorFeedback:
    if len(frame) != UNITREE_FEEDBACK_SIZE:
        raise FeedbackDecodeError("length", f"bad length {len(frame)}")
    if frame[:2] != UNITREE_FEEDBACK_HEAD:
        raise FeedbackDecodeError("header", "bad header")

    expected_crc = crc16_ccitt(frame[:14])
    actual_crc = int.from_bytes(frame[14:16], "little")
    if actual_crc != expected_crc:
        raise FeedbackDecodeError("crc", f"bad CRC got=0x{actual_crc:04X} expected=0x{expected_crc:04X}")

    mode_byte = frame[2]
    torque_raw = int.from_bytes(frame[3:5], "little", signed=True)
    velocity_raw = int.from_bytes(frame[5:7], "little", signed=True)
    position_raw = int.from_bytes(frame[7:11], "little", signed=True)
    packed_fault = int.from_bytes(frame[12:14], "little")

    return MotorFeedback(
        motor_id=mode_byte & 0x0F,
        mode=(mode_byte >> 4) & 0x07,
        torque_nm=torque_raw / 256.0,
        velocity_rad_s=(velocity_raw / 256.0) * UNITREE_TWO_PI,
        position_rad=(position_raw / 32768.0) * UNITREE_TWO_PI,
        temperature_c=float(int.from_bytes(frame[11:12], "little", signed=True)),
        fault=packed_fault & 0x07,
    )


def parse_id(text: str) -> int:
    try:
        value = int(text, 0)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid ID: {text}") from exc
    if not 0 <= value <= 14:
        raise argparse.ArgumentTypeError("RS485 motor ID must be in 0..14; broadcast ID 15 is not allowed by this real test")
    return value


def positive_float(text: str) -> float:
    try:
        value = float(text)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid float: {text}") from exc
    if value <= 0.0:
        raise argparse.ArgumentTypeError("value must be positive")
    return value


def nonnegative_float(text: str) -> float:
    try:
        value = float(text)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid float: {text}") from exc
    if value < 0.0:
        raise argparse.ArgumentTypeError("value must be non-negative")
    return value


def format_feedback(feedback: MotorFeedback, seq: int, sent: int, bad: int) -> str:
    return (
        f"{time.time():.6f} FB#{seq} sent={sent} bad={bad} "
        f"id={feedback.motor_id} mode={feedback.mode} "
        f"q={feedback.position_rad:+.4f}rad "
        f"dq={feedback.velocity_rad_s:+.4f}rad/s "
        f"tau={feedback.torque_nm:+.4f}Nm "
        f"temp={feedback.temperature_c:.1f}C fault={feedback.fault}"
    )


def print_error_table(parser: UnitreeFeedbackParser, stats: TestStats) -> None:
    rows: list[tuple[str, int]] = [
        ("bad_feedback_total", parser.bad_frames),
        ("bad_feedback_crc", parser.decode_errors.get("crc", 0)),
        ("bad_feedback_header", parser.decode_errors.get("header", 0)),
        ("bad_feedback_length", parser.decode_errors.get("length", 0)),
        ("bad_feedback_format", parser.decode_errors.get("format", 0)),
        ("dropped_rx_bytes", parser.dropped_bytes),
        ("feedback_timeout", stats.feedback_timeout),
        ("stale_feedback", stats.stale_feedback),
        ("extra_feedback", stats.extra_feedback),
        ("non_foc_feedback", stats.non_foc_feedback),
        ("motor_fault_total", sum(stats.motor_fault_counts[1:])),
    ]

    rows.extend(
        (f"motor_fault_{fault}_{FAULT_LABELS.get(fault, 'unknown')}", count)
        for fault, count in enumerate(stats.motor_fault_counts)
    )

    name_width = max(len("metric"), *(len(name) for name, _ in rows))
    value_width = max(len("count"), *(len(str(value)) for _, value in rows))

    print("\nError summary:", flush=True)
    print(f"+-{'-' * name_width}-+-{'-' * value_width}-+", flush=True)
    print(f"| {'metric'.ljust(name_width)} | {'count'.rjust(value_width)} |", flush=True)
    print(f"+-{'-' * name_width}-+-{'-' * value_width}-+", flush=True)
    for name, value in rows:
        print(f"| {name.ljust(name_width)} | {str(value).rjust(value_width)} |", flush=True)
    print(f"+-{'-' * name_width}-+-{'-' * value_width}-+", flush=True)


def send_stop_frames(ser: serial.Serial, rs485_id: int, count: int, period_s: float) -> None:
    stop = encode_unitree_command(
        MotorCommand(
            motor_id=rs485_id,
            mode=UNITREE_MODE_STOP,
            position_rad=0.0,
            velocity_rad_s=0.0,
            torque_nm=0.0,
            kp=0.0,
            kd=0.0,
        )
    )
    for _ in range(max(0, count)):
        ser.write(stop)
        ser.flush()
        time.sleep(period_s)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Send GO-M8010-compatible RS485 command frames to the STM32 bridge "
            "and print RS485 feedback in real time."
        )
    )
    parser.add_argument("port", help="RS485 serial port, for example /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    parser.add_argument("--rate-hz", type=positive_float, default=DEFAULT_RATE_HZ)
    parser.add_argument("--duration", type=nonnegative_float, default=0.0,
                        help="Run time in seconds; 0 means until Ctrl+C.")
    parser.add_argument("--rs485-id", type=parse_id, default=DEFAULT_RS485_ID,
                        help="Unitree RS485 command motor ID. Default is 1.")
    parser.add_argument("--rs01-can-id", type=int, default=DEFAULT_RS01_CAN_ID,
                        help="Expected RS01 CAN ID, for display only. The STM32 firmware mapping controls the real CAN target.")
    parser.add_argument("--velocity", type=float, default=DEFAULT_TARGET_VELOCITY_RAD_S,
                        help="Target velocity dq in rad/s. Default is 1.5.")
    parser.add_argument("--kd", type=nonnegative_float, default=DEFAULT_KD,
                        help="Velocity gain Kd. Default is 1.0.")
    parser.add_argument("--stop-frames", type=int, default=DEFAULT_STOP_FRAMES,
                        help="Number of stop frames sent on exit.")
    parser.add_argument("--print-every", type=int, default=1,
                        help="Print every N decoded feedback frames.")
    parser.add_argument("--sendrecv", action="store_true",
                        help="Send one command, then wait for one feedback frame before sending the next command.")
    parser.add_argument("--recv-timeout-ms", type=positive_float, default=20.0,
                        help="Feedback wait timeout used with --sendrecv. Default is 20 ms.")
    parser.add_argument("--no-configure-low-latency", action="store_true",
                        help="Do not try to set USB serial latency_timer to 1 ms.")
    return parser


def read_serial_available(ser: serial.Serial) -> bytes:
    waiting = ser.in_waiting
    if waiting <= 0:
        try:
            readable, _, _ = select.select([ser.fileno()], [], [], 0)
        except (OSError, ValueError):
            readable = []
        if not readable:
            return b""
        waiting = max(1, ser.in_waiting)

    chunks = [ser.read(waiting)]
    while ser.in_waiting > 0:
        chunks.append(ser.read(ser.in_waiting))

    return b"".join(chunks)


def read_available_feedback(ser: serial.Serial, parser: UnitreeFeedbackParser) -> list[MotorFeedback]:
    data = read_serial_available(ser)
    if not data:
        return []
    return parser.feed(data)


def read_feedback_until(
    ser: serial.Serial,
    parser: UnitreeFeedbackParser,
    deadline: float,
) -> list[MotorFeedback]:
    while time.monotonic() < deadline:
        feedback = read_available_feedback(ser, parser)
        if feedback:
            return feedback

        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            break
        try:
            select.select([ser.fileno()], [], [], min(0.002, remaining))
        except (OSError, ValueError):
            time.sleep(min(0.0001, remaining))
    return []


def main(argv: Iterable[str] | None = None) -> int:
    require_pyserial()
    args = build_parser().parse_args(argv)

    period_s = 1.0 / args.rate_hz
    command = encode_unitree_command(
        MotorCommand(
            motor_id=args.rs485_id,
            mode=UNITREE_MODE_FOC,
            position_rad=0.0,
            velocity_rad_s=args.velocity,
            torque_nm=0.0,
            kp=0.0,
            kd=args.kd,
        )
    )

    stop_requested = False

    def handle_signal(signum: int, _frame: object) -> None:
        nonlocal stop_requested
        if signum in (signal.SIGINT, signal.SIGTERM):
            stop_requested = True

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    sent = 0
    feedback_count = 0
    stats = TestStats()
    start_time = time.monotonic()
    next_send = start_time
    parser = UnitreeFeedbackParser()

    configure_serial_low_latency(args.port, not args.no_configure_low_latency)

    print(
        f"Starting real RS485 test: port={args.port} baud={args.baud} "
        f"rs485_id={args.rs485_id} expected_rs01_can_id={args.rs01_can_id} "
        f"rate={args.rate_hz:.1f}Hz "
        f"dq={args.velocity:.3f}rad/s kd={args.kd:.3f} "
        f"sendrecv={'on' if args.sendrecv else 'off'}",
        flush=True,
    )
    print(
        "Note: RS01 CAN ID is not encoded in the Unitree RS485 frame; "
        "the STM32 firmware must map this RS485 command to the expected CAN ID.",
        flush=True,
    )

    with serial.Serial(args.port, args.baud, timeout=0, write_timeout=0.02) as ser:
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        try:
            while not stop_requested:
                now = time.monotonic()
                if args.duration > 0.0 and (now - start_time) >= args.duration:
                    break

                if args.sendrecv:
                    stale_feedback = read_available_feedback(ser, parser)
                    if stale_feedback:
                        stats.stale_feedback += len(stale_feedback)
                        for feedback in stale_feedback:
                            stats.record_feedback(feedback)
                            print(f"{time.time():.6f} STALE_FEEDBACK {feedback}", flush=True)

                    if now < next_send:
                        time.sleep(max(0.0, min(0.001, next_send - now)))
                        continue

                    ser.write(command)
                    ser.flush()
                    sent += 1

                    deadline = time.monotonic() + (args.recv_timeout_ms / 1000.0)
                    feedback_list = read_feedback_until(ser, parser, deadline)
                    if not feedback_list:
                        stats.feedback_timeout += 1
                        print(f"{time.time():.6f} FEEDBACK_TIMEOUT sent={sent}", flush=True)
                    else:
                        for index, feedback in enumerate(feedback_list):
                            stats.record_feedback(feedback)
                            if index == 0:
                                feedback_count += 1
                                if args.print_every > 0 and (feedback_count % args.print_every) == 0:
                                    print(format_feedback(feedback, feedback_count, sent, parser.bad_frames), flush=True)
                            else:
                                stats.extra_feedback += 1
                                print(f"{time.time():.6f} EXTRA_FEEDBACK {feedback}", flush=True)

                    next_send += period_s
                    if next_send < time.monotonic():
                        next_send = time.monotonic() + period_s
                    continue

                if now >= next_send:
                    ser.write(command)
                    ser.flush()
                    sent += 1
                    next_send += period_s
                    if next_send < now:
                        next_send = now + period_s

                waiting = ser.in_waiting
                if waiting:
                    data = ser.read(waiting)
                    for feedback in parser.feed(data):
                        stats.record_feedback(feedback)
                        feedback_count += 1
                        if args.print_every > 0 and (feedback_count % args.print_every) == 0:
                            print(format_feedback(feedback, feedback_count, sent, parser.bad_frames), flush=True)

                sleep_time = max(0.0, min(0.001, next_send - time.monotonic()))
                if sleep_time > 0.0:
                    time.sleep(sleep_time)
        finally:
            print("Stopping: sending RS485 stop frames...", flush=True)
            send_stop_frames(ser, args.rs485_id, args.stop_frames, period_s)

    elapsed = max(0.001, time.monotonic() - start_time)
    print(
        f"Done: sent={sent} feedback={feedback_count} bad_feedback={parser.bad_frames} "
        f"feedback_timeout={stats.feedback_timeout} stale_feedback={stats.stale_feedback} "
        f"extra_feedback={stats.extra_feedback} motor_fault={sum(stats.motor_fault_counts[1:])} "
        f"elapsed={elapsed:.3f}s avg_rate={sent / elapsed:.1f}Hz",
        flush=True,
    )
    print_error_table(parser, stats)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
