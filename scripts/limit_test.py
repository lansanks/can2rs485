#!/usr/bin/env python3
"""Closed-loop upper-limit test for the RS485-CAN-RS485 bridge."""

from __future__ import annotations

import argparse
import math
import signal
import sys
import time
from dataclasses import dataclass, field
from typing import Callable, Iterable

import real_test as rt


DEFAULT_DURATION_S = 10.0
DEFAULT_WARMUP_S = 1.0
DEFAULT_DRAIN_MS = 50.0
DEFAULT_REPORT_EVERY_S = 1.0
DEFAULT_RECV_TIMEOUT_MS = 20.0
DEFAULT_STOP_PERIOD_MS = 2.0
DEFAULT_VELOCITY_RAD_S = 0.0
DEFAULT_KD = 0.0


@dataclass
class LimitStats:
    sent: int = 0
    feedback: int = 0
    feedback_timeout: int = 0
    stale_feedback: int = 0
    extra_feedback: int = 0
    non_foc_feedback: int = 0
    wrong_id_feedback: int = 0
    write_errors: int = 0
    timeout_streak: int = 0
    max_timeout_streak: int = 0
    motor_fault_counts: list[int] = field(default_factory=lambda: [0] * 8)
    rtt_ms: list[float] = field(default_factory=list)

    def record_feedback(self, feedback: rt.MotorFeedback, expected_id: int) -> None:
        fault = feedback.fault & 0x07
        self.motor_fault_counts[fault] += 1
        if feedback.mode != rt.UNITREE_MODE_FOC:
            self.non_foc_feedback += 1
        if feedback.motor_id != expected_id:
            self.wrong_id_feedback += 1

    def record_timeout(self) -> None:
        self.feedback_timeout += 1
        self.timeout_streak += 1
        self.max_timeout_streak = max(self.max_timeout_streak, self.timeout_streak)

    def record_success(self, rtt_ms: float) -> None:
        self.feedback += 1
        self.timeout_streak = 0
        self.rtt_ms.append(rtt_ms)


def percentile(sorted_values: list[float], percent: float) -> float:
    if not sorted_values:
        return 0.0
    index = max(0, min(len(sorted_values) - 1, math.ceil((percent / 100.0) * len(sorted_values)) - 1))
    return sorted_values[index]


def nonnegative_int(text: str) -> int:
    try:
        value = int(text, 0)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid int: {text}") from exc
    if value < 0:
        raise argparse.ArgumentTypeError("value must be non-negative")
    return value


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Measure the upper request/response rate of the STM32 bridge by sending "
            "the next GO-M8010-compatible RS485 command immediately after feedback."
        )
    )
    parser.add_argument("port", help="RS485 serial port, for example /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=rt.DEFAULT_BAUD)
    parser.add_argument("--duration", type=rt.nonnegative_float, default=DEFAULT_DURATION_S,
                        help="Measurement duration in seconds; 0 means until Ctrl+C.")
    parser.add_argument("--warmup", type=rt.nonnegative_float, default=DEFAULT_WARMUP_S,
                        help="Warmup duration before measured samples. Default is 1 s.")
    parser.add_argument("--drain-ms", type=rt.nonnegative_float, default=DEFAULT_DRAIN_MS,
                        help="Drain time between warmup and measurement. Default is 50 ms.")
    parser.add_argument("--rs485-id", type=rt.parse_id, default=rt.DEFAULT_RS485_ID)
    parser.add_argument("--velocity", type=float, default=DEFAULT_VELOCITY_RAD_S,
                        help="Target velocity dq in rad/s. Default is 0 for a static limit test.")
    parser.add_argument("--kd", type=rt.nonnegative_float, default=DEFAULT_KD,
                        help="Velocity gain Kd. Default is 0 for a static limit test.")
    parser.add_argument("--recv-timeout-ms", type=rt.positive_float, default=DEFAULT_RECV_TIMEOUT_MS,
                        help="Per-command feedback timeout. Default is 20 ms.")
    parser.add_argument("--write-timeout-ms", type=rt.positive_float, default=20.0,
                        help="Serial write timeout. Default is 20 ms.")
    parser.add_argument("--stop-frames", type=nonnegative_int, default=rt.DEFAULT_STOP_FRAMES,
                        help="Number of stop frames sent on exit.")
    parser.add_argument("--stop-period-ms", type=rt.nonnegative_float, default=DEFAULT_STOP_PERIOD_MS,
                        help="Delay between stop frames on exit.")
    parser.add_argument("--report-every", type=rt.nonnegative_float, default=DEFAULT_REPORT_EVERY_S,
                        help="Progress report period in seconds; 0 disables progress reports.")
    parser.add_argument("--print-every", type=nonnegative_int, default=0,
                        help="Print every N successful feedback frames; 0 disables per-frame prints.")
    parser.add_argument("--no-flush", action="store_true",
                        help="Do not call serial.flush() after each command write.")
    parser.add_argument("--no-configure-low-latency", action="store_true",
                        help="Do not try to set USB serial latency_timer to 1 ms.")
    return parser


def make_command(args: argparse.Namespace) -> bytes:
    return rt.encode_unitree_command(
        rt.MotorCommand(
            motor_id=args.rs485_id,
            mode=rt.UNITREE_MODE_FOC,
            position_rad=0.0,
            velocity_rad_s=args.velocity,
            torque_nm=0.0,
            kp=0.0,
            kd=args.kd,
        )
    )


def serial_write_command(ser: object, command: bytes, flush: bool) -> bool:
    try:
        ser.write(command)
        if flush:
            ser.flush()
        return True
    except Exception as exc:
        print(f"{time.time():.6f} WRITE_ERROR {exc}", flush=True)
        return False


def drain_feedback(
    ser: object,
    parser: rt.UnitreeFeedbackParser,
    stats: LimitStats,
    expected_id: int,
    duration_s: float,
) -> None:
    end_time = time.monotonic() + max(0.0, duration_s)
    while time.monotonic() < end_time:
        feedback_list = rt.read_available_feedback(ser, parser)
        if feedback_list:
            stats.stale_feedback += len(feedback_list)
            for feedback in feedback_list:
                stats.record_feedback(feedback, expected_id)
            continue
        time.sleep(0.001)


def print_progress(label: str, stats: LimitStats, parser: rt.UnitreeFeedbackParser, elapsed: float) -> None:
    elapsed = max(0.001, elapsed)
    sorted_rtt = sorted(stats.rtt_ms)
    print(
        f"{label}: t={elapsed:.3f}s sent={stats.sent} feedback={stats.feedback} "
        f"request_rate={stats.sent / elapsed:.1f}Hz feedback_rate={stats.feedback / elapsed:.1f}Hz "
        f"timeout={stats.feedback_timeout} stale={stats.stale_feedback} extra={stats.extra_feedback} "
        f"bad={parser.bad_frames} rtt_p50_ms={percentile(sorted_rtt, 50):.3f} "
        f"rtt_p95_ms={percentile(sorted_rtt, 95):.3f}",
        flush=True,
    )


def run_phase(
    ser: object,
    parser: rt.UnitreeFeedbackParser,
    args: argparse.Namespace,
    command: bytes,
    duration_s: float,
    label: str,
    should_stop: Callable[[], bool],
) -> LimitStats:
    stats = LimitStats()
    phase_start = time.monotonic()
    next_report = phase_start + args.report_every if args.report_every > 0.0 else float("inf")
    timeout_s = args.recv_timeout_ms / 1000.0

    while not should_stop():
        now = time.monotonic()
        if duration_s > 0.0 and (now - phase_start) >= duration_s:
            break

        stale_feedback = rt.read_available_feedback(ser, parser)
        if stale_feedback:
            stats.stale_feedback += len(stale_feedback)
            for feedback in stale_feedback:
                stats.record_feedback(feedback, args.rs485_id)

        send_ns = time.monotonic_ns()
        if not serial_write_command(ser, command, not args.no_flush):
            stats.write_errors += 1
            time.sleep(0.001)
            continue
        stats.sent += 1

        feedback_list = rt.read_feedback_until(ser, parser, time.monotonic() + timeout_s)
        rx_ns = time.monotonic_ns()
        if not feedback_list:
            stats.record_timeout()
        else:
            for index, feedback in enumerate(feedback_list):
                stats.record_feedback(feedback, args.rs485_id)
                if index == 0:
                    rtt_ms = (rx_ns - send_ns) / 1_000_000.0
                    stats.record_success(rtt_ms)
                    if args.print_every > 0 and (stats.feedback % args.print_every) == 0:
                        print(
                            f"{time.time():.6f} FB#{stats.feedback} sent={stats.sent} "
                            f"rtt_ms={rtt_ms:.3f} id={feedback.motor_id} mode={feedback.mode} "
                            f"dq={feedback.velocity_rad_s:+.4f}rad/s fault={feedback.fault}",
                            flush=True,
                        )
                else:
                    stats.extra_feedback += 1

        if time.monotonic() >= next_report:
            print_progress(label, stats, parser, time.monotonic() - phase_start)
            next_report += args.report_every

    return stats


def print_summary(label: str, stats: LimitStats, parser: rt.UnitreeFeedbackParser, elapsed: float) -> None:
    elapsed = max(0.001, elapsed)
    sorted_rtt = sorted(stats.rtt_ms)
    motor_fault_total = sum(stats.motor_fault_counts[1:])
    print(
        f"{label}_SUMMARY sent={stats.sent} feedback={stats.feedback} "
        f"request_rate_hz={stats.sent / elapsed:.1f} feedback_rate_hz={stats.feedback / elapsed:.1f} "
        f"timeout={stats.feedback_timeout} max_timeout_streak={stats.max_timeout_streak} "
        f"stale={stats.stale_feedback} extra={stats.extra_feedback} bad={parser.bad_frames} "
        f"dropped_rx_bytes={parser.dropped_bytes} write_errors={stats.write_errors} "
        f"wrong_id={stats.wrong_id_feedback} non_foc={stats.non_foc_feedback} "
        f"motor_fault={motor_fault_total} elapsed={elapsed:.3f}s",
        flush=True,
    )
    print(
        f"{label}_RTT_MS count={len(sorted_rtt)} "
        f"avg={(sum(sorted_rtt) / len(sorted_rtt) if sorted_rtt else 0.0):.3f} "
        f"p50={percentile(sorted_rtt, 50):.3f} "
        f"p95={percentile(sorted_rtt, 95):.3f} "
        f"p99={percentile(sorted_rtt, 99):.3f} "
        f"max={(sorted_rtt[-1] if sorted_rtt else 0.0):.3f}",
        flush=True,
    )


def main(argv: Iterable[str] | None = None) -> int:
    rt.require_pyserial()
    args = build_parser().parse_args(argv)
    command = make_command(args)

    stop_requested = False

    def handle_signal(signum: int, _frame: object) -> None:
        nonlocal stop_requested
        if signum in (signal.SIGINT, signal.SIGTERM):
            stop_requested = True

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    def should_stop() -> bool:
        return stop_requested

    rt.configure_serial_low_latency(args.port, not args.no_configure_low_latency)
    print(
        f"Starting bridge limit test: port={args.port} baud={args.baud} "
        f"rs485_id={args.rs485_id} warmup={args.warmup:.3f}s duration={args.duration:.3f}s "
        f"recv_timeout={args.recv_timeout_ms:.3f}ms velocity={args.velocity:.3f}rad/s "
        f"kd={args.kd:.3f} flush={'off' if args.no_flush else 'on'}",
        flush=True,
    )

    measurement_parser = rt.UnitreeFeedbackParser()
    measurement_stats = LimitStats()
    measurement_elapsed = 0.0

    with rt.serial.Serial(
        args.port,
        args.baud,
        timeout=0,
        write_timeout=args.write_timeout_ms / 1000.0,
    ) as ser:
        ser.reset_input_buffer()
        ser.reset_output_buffer()

        try:
            if args.warmup > 0.0:
                warmup_parser = rt.UnitreeFeedbackParser()
                warmup_start = time.monotonic()
                warmup_stats = run_phase(
                    ser,
                    warmup_parser,
                    args,
                    command,
                    args.warmup,
                    "WARMUP",
                    should_stop,
                )
                warmup_elapsed = time.monotonic() - warmup_start
                print_summary("WARMUP", warmup_stats, warmup_parser, warmup_elapsed)

                if args.drain_ms > 0.0:
                    drain_feedback(
                        ser,
                        warmup_parser,
                        warmup_stats,
                        args.rs485_id,
                        args.drain_ms / 1000.0,
                    )
                ser.reset_input_buffer()

            measurement_parser = rt.UnitreeFeedbackParser()
            measurement_start = time.monotonic()
            measurement_stats = run_phase(
                ser,
                measurement_parser,
                args,
                command,
                args.duration,
                "MEASURE",
                should_stop,
            )
            measurement_elapsed = time.monotonic() - measurement_start
        finally:
            print("Stopping: sending RS485 stop frames...", flush=True)
            rt.send_stop_frames(
                ser,
                args.rs485_id,
                args.stop_frames,
                args.stop_period_ms / 1000.0,
            )

    print_summary("MEASURE", measurement_stats, measurement_parser, measurement_elapsed)
    print(
        f"LIMIT_HZ request={measurement_stats.sent / max(0.001, measurement_elapsed):.1f} "
        f"feedback={measurement_stats.feedback / max(0.001, measurement_elapsed):.1f}",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
