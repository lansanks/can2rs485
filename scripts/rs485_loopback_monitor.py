#!/usr/bin/env python3
"""RS485/CAN bridge monitor for the STM32 bridge board."""

from __future__ import annotations

import argparse
import os
import select
import socket
import struct
import sys
import time
from dataclasses import dataclass
from typing import Iterable

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None


DEFAULT_BAUD = 4_000_000
DEFAULT_READ_SIZE = 4096
DEFAULT_TEST_FRAME = bytes.fromhex("55 AA 00 01 02 03 04 05 06 07 08 09")
DEFAULT_CAN_ID = 0x123
DEFAULT_CAN_DATA = bytes.fromhex("11 22 33 44")

BRIDGE_SOF0 = 0xA5
BRIDGE_SOF1 = 0x5A
BRIDGE_TYPE_CAN_CLASSIC_DATA = 0x01
BRIDGE_TYPE_DIAGNOSTIC = 0x7E
BRIDGE_FLAG_EXTENDED_ID = 0x01
BRIDGE_WIRE_SIZE = 18

CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000
CAN_SFF_MASK = 0x7FF
CAN_EFF_MASK = 0x1FFFFFFF
CAN_FRAME_STRUCT = struct.Struct("=IB3x8s")


@dataclass(frozen=True)
class CanFrame:
    can_id: int
    data: bytes
    extended: bool = False


@dataclass(frozen=True)
class BridgeDiagnostic:
    event: int
    rs485_rx_frames: int
    rs485_to_can_frames: int
    bridge_can_tx_errors: int
    can_tx_queued: int
    can_tx_submitted: int
    can_tx_completed: int
    flags: int


def require_pyserial() -> None:
    if serial is None:
        raise SystemExit(
            "pyserial is required. Install it with: python3 -m pip install pyserial"
        )


def require_socketcan() -> None:
    if not hasattr(socket, "AF_CAN") or not hasattr(socket, "CAN_RAW"):
        raise SystemExit("SocketCAN is required. Run this script on Linux with a CAN interface such as can0.")


def parse_hex_bytes(text: str) -> bytes:
    cleaned = text.replace(",", " ").replace(":", " ").replace("-", " ")
    parts = cleaned.split()

    if len(parts) == 1 and len(parts[0]) > 2:
        token = parts[0]
        if token.startswith(("0x", "0X")):
            token = token[2:]
        if len(token) % 2 != 0:
            raise argparse.ArgumentTypeError("hex string must contain full bytes")
        try:
            return bytes.fromhex(token)
        except ValueError as exc:
            raise argparse.ArgumentTypeError(str(exc)) from exc

    values = []
    for part in parts:
        if part.startswith(("0x", "0X")):
            part = part[2:]
        try:
            value = int(part, 16)
        except ValueError as exc:
            raise argparse.ArgumentTypeError(f"invalid hex byte: {part}") from exc
        if not 0 <= value <= 0xFF:
            raise argparse.ArgumentTypeError(f"hex byte out of range: {part}")
        values.append(value)

    if not values:
        raise argparse.ArgumentTypeError("empty hex payload")

    return bytes(values)


def parse_can_id(text: str) -> int:
    try:
        value = int(text, 0)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid CAN ID: {text}") from exc

    if not 0 <= value <= CAN_EFF_MASK:
        raise argparse.ArgumentTypeError("CAN ID must be in 0..0x1fffffff")
    return value


def printable_ascii(data: bytes) -> str:
    return "".join(chr(byte) if 32 <= byte <= 126 else "." for byte in data)


def format_bytes(data: bytes) -> str:
    hex_text = " ".join(f"{byte:02X}" for byte in data)
    return f"len={len(data):04d} hex={hex_text} ascii={printable_ascii(data)}"


def format_can_frame(frame: CanFrame) -> str:
    id_width = 8 if frame.extended else 3
    id_type = "EXT" if frame.extended else "STD"
    data_hex = " ".join(f"{byte:02X}" for byte in frame.data)
    return f"{id_type} id=0x{frame.can_id:0{id_width}X} dlc={len(frame.data)} data={data_hex}"


def frame_matches(actual: CanFrame, expected: CanFrame) -> bool:
    return (
        actual.can_id == expected.can_id
        and actual.extended == expected.extended
        and actual.data == expected.data
    )


def diagnostic_event_name(event: int) -> str:
    names = {
        0x11: "RS485_FRAME_QUEUED_CAN",
        0x12: "CAN_QUEUE_FAILED",
        0x13: "CAN_TX_SUBMITTED",
        0x14: "CAN_TX_COMPLETED",
        0x21: "BAD_CRC",
        0x22: "BAD_FORMAT",
    }
    return names.get(event, f"UNKNOWN_0x{event:02X}")


def format_bridge_diagnostic(diag: BridgeDiagnostic) -> str:
    flags = []
    if diag.flags & 0x01:
        flags.append("crc_errors")
    if diag.flags & 0x02:
        flags.append("format_errors")
    if diag.flags & 0x04:
        flags.append("bridge_can_tx_errors")
    if diag.flags & 0x08:
        flags.append("can_tx_errors")
    if diag.flags & 0x10:
        flags.append("can_bus_off")
    flag_text = ",".join(flags) if flags else "none"

    return (
        f"event={diagnostic_event_name(diag.event)} "
        f"rs485_rx_frames={diag.rs485_rx_frames} "
        f"rs485_to_can_frames={diag.rs485_to_can_frames} "
        f"bridge_can_tx_errors={diag.bridge_can_tx_errors} "
        f"can_tx_queued={diag.can_tx_queued} "
        f"can_tx_submitted={diag.can_tx_submitted} "
        f"can_tx_completed={diag.can_tx_completed} "
        f"flags={flag_text}"
    )


def print_ports() -> None:
    require_pyserial()
    ports = list(list_ports.comports())
    if not ports:
        print("No serial ports found.")
        return

    for port in ports:
        print(f"{port.device}\t{port.description}")


def print_can_interfaces() -> None:
    sys_net = "/sys/class/net"
    if not os.path.isdir(sys_net):
        print("No /sys/class/net found. SocketCAN interface listing is unavailable.")
        return

    found = False
    for name in sorted(os.listdir(sys_net)):
        type_path = os.path.join(sys_net, name, "type")
        try:
            with open(type_path, "r", encoding="ascii") as fp:
                if fp.read().strip() != "280":
                    continue
        except OSError:
            continue

        found = True
        operstate_path = os.path.join(sys_net, name, "operstate")
        try:
            with open(operstate_path, "r", encoding="ascii") as fp:
                state = fp.read().strip()
        except OSError:
            state = "unknown"
        print(f"{name}\tstate={state}")

    if not found:
        print("No SocketCAN interfaces found.")


def crc8_update(crc: int, byte: int) -> int:
    crc ^= byte
    for _ in range(8):
        if crc & 0x80:
            crc = ((crc << 1) ^ 0x07) & 0xFF
        else:
            crc = (crc << 1) & 0xFF
    return crc


def crc8(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc = crc8_update(crc, byte)
    return crc


def encode_bridge_frame(frame: CanFrame) -> bytes:
    if len(frame.data) > 8:
        raise ValueError("Classic CAN payload must be 0..8 bytes")
    if frame.extended:
        if frame.can_id > CAN_EFF_MASK:
            raise ValueError("extended CAN ID must be <= 0x1fffffff")
    elif frame.can_id > CAN_SFF_MASK:
        raise ValueError("standard CAN ID must be <= 0x7ff; use --extended for 29-bit IDs")

    payload = bytearray(BRIDGE_WIRE_SIZE)
    payload[0] = BRIDGE_SOF0
    payload[1] = BRIDGE_SOF1
    payload[2] = BRIDGE_TYPE_CAN_CLASSIC_DATA
    payload[3] = BRIDGE_FLAG_EXTENDED_ID if frame.extended else 0
    payload[4:8] = frame.can_id.to_bytes(4, "little")
    payload[8] = len(frame.data)
    payload[9 : 9 + len(frame.data)] = frame.data
    payload[17] = crc8(payload[:17])
    return bytes(payload)


def decode_bridge_frame(payload: bytes) -> CanFrame:
    if len(payload) != BRIDGE_WIRE_SIZE:
        raise ValueError(f"bridge frame must be {BRIDGE_WIRE_SIZE} bytes")
    if payload[0] != BRIDGE_SOF0 or payload[1] != BRIDGE_SOF1:
        raise ValueError("bad bridge SOF")
    if crc8(payload[:17]) != payload[17]:
        raise ValueError(f"bad bridge CRC: got 0x{payload[17]:02X}, expected 0x{crc8(payload[:17]):02X}")
    if payload[2] != BRIDGE_TYPE_CAN_CLASSIC_DATA:
        raise ValueError(f"unsupported bridge type: 0x{payload[2]:02X}")
    if payload[3] & ~BRIDGE_FLAG_EXTENDED_ID:
        raise ValueError(f"unsupported bridge flags: 0x{payload[3]:02X}")
    dlc = payload[8]
    if dlc > 8:
        raise ValueError(f"invalid Classic CAN DLC in bridge frame: {dlc}")

    extended = bool(payload[3] & BRIDGE_FLAG_EXTENDED_ID)
    can_id = int.from_bytes(payload[4:8], "little")
    if extended:
        if can_id > CAN_EFF_MASK:
            raise ValueError(f"extended CAN ID out of range: 0x{can_id:X}")
    elif can_id > CAN_SFF_MASK:
        raise ValueError(f"standard CAN ID out of range: 0x{can_id:X}")

    return CanFrame(can_id=can_id, data=bytes(payload[9 : 9 + dlc]), extended=extended)


def decode_bridge_diagnostic(payload: bytes) -> BridgeDiagnostic:
    if len(payload) != BRIDGE_WIRE_SIZE:
        raise ValueError(f"diagnostic frame must be {BRIDGE_WIRE_SIZE} bytes")
    if payload[0] != BRIDGE_SOF0 or payload[1] != BRIDGE_SOF1:
        raise ValueError("bad diagnostic SOF")
    if crc8(payload[:17]) != payload[17]:
        raise ValueError(f"bad diagnostic CRC: got 0x{payload[17]:02X}, expected 0x{crc8(payload[:17]):02X}")
    if payload[2] != BRIDGE_TYPE_DIAGNOSTIC:
        raise ValueError(f"unsupported diagnostic type: 0x{payload[2]:02X}")

    return BridgeDiagnostic(
        event=payload[3],
        rs485_rx_frames=int.from_bytes(payload[4:6], "little"),
        rs485_to_can_frames=int.from_bytes(payload[6:8], "little"),
        bridge_can_tx_errors=int.from_bytes(payload[8:10], "little"),
        can_tx_queued=int.from_bytes(payload[10:12], "little"),
        can_tx_submitted=int.from_bytes(payload[12:14], "little"),
        can_tx_completed=int.from_bytes(payload[14:16], "little"),
        flags=payload[16],
    )


class BridgeFrameParser:
    def __init__(self) -> None:
        self._buffer = bytearray()

    def feed(self, data: bytes) -> list[CanFrame | BridgeDiagnostic]:
        frames: list[CanFrame | BridgeDiagnostic] = []

        for byte in data:
            if not self._buffer:
                if byte == BRIDGE_SOF0:
                    self._buffer.append(byte)
                continue

            if len(self._buffer) == 1:
                if byte == BRIDGE_SOF1:
                    self._buffer.append(byte)
                elif byte == BRIDGE_SOF0:
                    self._buffer[0] = byte
                else:
                    self._buffer.clear()
                continue

            self._buffer.append(byte)
            if len(self._buffer) < BRIDGE_WIRE_SIZE:
                continue

            raw = bytes(self._buffer)
            self._buffer.clear()
            try:
                if raw[2] == BRIDGE_TYPE_CAN_CLASSIC_DATA:
                    frames.append(decode_bridge_frame(raw))
                elif raw[2] == BRIDGE_TYPE_DIAGNOSTIC:
                    frames.append(decode_bridge_diagnostic(raw))
                else:
                    raise ValueError(f"unsupported bridge type: 0x{raw[2]:02X}")
            except ValueError as exc:
                print(f"{time.time():.6f} RS485 BRIDGE DECODE ERROR {exc} raw={format_bytes(raw)}", flush=True)

        return frames


def write_frame(ser: serial.Serial, payload: bytes) -> None:
    ser.reset_input_buffer()
    written = ser.write(payload)
    ser.flush()
    print(f"{time.time():.6f} TX {format_bytes(payload[:written])}", flush=True)


def read_available(ser: serial.Serial, read_size: int) -> bytes:
    waiting = ser.in_waiting
    if waiting <= 0:
        waiting = 1
    return ser.read(min(max(waiting, 1), read_size))


def open_can_socket(iface: str) -> socket.socket:
    require_socketcan()
    can_sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    can_sock.bind((iface,))
    can_sock.setblocking(False)
    return can_sock


def socketcan_pack(frame: CanFrame) -> bytes:
    if len(frame.data) > 8:
        raise ValueError("Classic CAN payload must be 0..8 bytes")

    can_id = frame.can_id
    if frame.extended:
        can_id |= CAN_EFF_FLAG

    return CAN_FRAME_STRUCT.pack(can_id, len(frame.data), frame.data.ljust(8, b"\x00"))


def socketcan_unpack(raw: bytes) -> CanFrame:
    can_id_flags, dlc, data = CAN_FRAME_STRUCT.unpack(raw[: CAN_FRAME_STRUCT.size])
    extended = bool(can_id_flags & CAN_EFF_FLAG)
    can_id = can_id_flags & (CAN_EFF_MASK if extended else CAN_SFF_MASK)
    return CanFrame(can_id=can_id, data=bytes(data[:dlc]), extended=extended)


def send_can_frame(can_sock: socket.socket, frame: CanFrame) -> None:
    raw = socketcan_pack(frame)
    sent = can_sock.send(raw)
    print(f"{time.time():.6f} CAN TX {format_can_frame(frame)} raw_len={sent}", flush=True)


def recv_can_frame(can_sock: socket.socket, timeout_s: float) -> CanFrame | None:
    readable, _, _ = select.select([can_sock], [], [], timeout_s)
    if not readable:
        return None
    raw = can_sock.recv(CAN_FRAME_STRUCT.size)
    frame = socketcan_unpack(raw)
    print(f"{time.time():.6f} CAN RX {format_can_frame(frame)}", flush=True)
    return frame


def drain_can_socket(can_sock: socket.socket) -> int:
    drained = 0
    while True:
        readable, _, _ = select.select([can_sock], [], [], 0)
        if not readable:
            return drained
        can_sock.recv(CAN_FRAME_STRUCT.size)
        drained += 1


def print_bridge_format() -> None:
    print(
        "Bridge RS485 wire frame: "
        f"{BRIDGE_WIRE_SIZE} bytes, SOF=A5 5A, type=01, "
        "flags bit0=extended-id, id=little-endian u32, dlc=0..8, data[8], crc8/poly=0x07",
        flush=True,
    )


def monitor(
    ser: serial.Serial,
    read_size: int,
    payload: bytes | None,
    interval_s: float | None,
    can_sock: socket.socket | None = None,
) -> None:
    next_tx_time = time.monotonic()
    bridge_parser = BridgeFrameParser()

    if payload is not None and interval_s is None:
        write_frame(ser, payload)

    while True:
        now = time.monotonic()
        if payload is not None and interval_s is not None and now >= next_tx_time:
            write_frame(ser, payload)
            next_tx_time = now + interval_s

        data = read_available(ser, read_size)
        if data:
            print(f"{time.time():.6f} RX {format_bytes(data)}", flush=True)
            for frame in bridge_parser.feed(data):
                if isinstance(frame, BridgeDiagnostic):
                    print(f"{time.time():.6f} RS485 DIAG {format_bridge_diagnostic(frame)}", flush=True)
                else:
                    print(f"{time.time():.6f} RS485 BRIDGE RX {format_can_frame(frame)}", flush=True)

        if can_sock is not None:
            while True:
                frame = recv_can_frame(can_sock, 0)
                if frame is None:
                    break


def run_rs485_to_can(
    ser: serial.Serial,
    can_sock: socket.socket,
    expected: CanFrame,
    timeout_s: float,
) -> bool:
    bridge_payload = encode_bridge_frame(expected)
    parser = BridgeFrameParser()
    ser.reset_input_buffer()
    drained = drain_can_socket(can_sock)
    print(f"[RS485->CAN] Drained stale CAN frames: {drained}", flush=True)
    print(f"[RS485->CAN] Expected CAN frame: {format_can_frame(expected)}", flush=True)
    print(f"[RS485->CAN] TX RS485 bridge frame: {format_bytes(bridge_payload)}", flush=True)

    write_frame(ser, bridge_payload)
    deadline = time.monotonic() + timeout_s
    observed = 0

    while time.monotonic() < deadline:
        remaining = max(0.0, deadline - time.monotonic())
        frame = recv_can_frame(can_sock, min(0.05, remaining))
        if frame is None:
            data = read_available(ser, 4096)
            if data:
                print(f"{time.time():.6f} RS485 RX {format_bytes(data)}", flush=True)
                for parsed in parser.feed(data):
                    if isinstance(parsed, BridgeDiagnostic):
                        print(f"{time.time():.6f} RS485 DIAG {format_bridge_diagnostic(parsed)}", flush=True)
                    else:
                        print(f"{time.time():.6f} RS485 BRIDGE RX {format_can_frame(parsed)}", flush=True)
            continue

        observed += 1
        if frame_matches(frame, expected):
            print(f"[PASS] RS485->CAN matched after {observed} CAN frame(s).", flush=True)
            return True

        print(f"[RS485->CAN] Ignored non-matching CAN frame: {format_can_frame(frame)}", flush=True)

    print(f"[FAIL] RS485->CAN timed out after {timeout_s:.3f}s. Observed CAN frames: {observed}", flush=True)
    return False


def run_can_to_rs485(
    ser: serial.Serial,
    can_sock: socket.socket,
    expected: CanFrame,
    read_size: int,
    timeout_s: float,
) -> bool:
    ser.reset_input_buffer()
    drained = drain_can_socket(can_sock)
    parser = BridgeFrameParser()
    print(f"[CAN->RS485] Drained stale CAN frames: {drained}", flush=True)
    print(f"[CAN->RS485] TX CAN frame: {format_can_frame(expected)}", flush=True)
    send_can_frame(can_sock, expected)

    deadline = time.monotonic() + timeout_s
    observed = 0

    while time.monotonic() < deadline:
        data = read_available(ser, read_size)
        if not data:
            continue

        print(f"{time.time():.6f} RS485 RX {format_bytes(data)}", flush=True)
        for frame in parser.feed(data):
            if isinstance(frame, BridgeDiagnostic):
                print(f"{time.time():.6f} RS485 DIAG {format_bridge_diagnostic(frame)}", flush=True)
                continue
            observed += 1
            print(f"{time.time():.6f} RS485 BRIDGE RX {format_can_frame(frame)}", flush=True)
            if frame_matches(frame, expected):
                print(f"[PASS] CAN->RS485 matched after {observed} RS485 bridge frame(s).", flush=True)
                return True
            print(f"[CAN->RS485] Ignored non-matching RS485 bridge frame: {format_can_frame(frame)}", flush=True)

    print(f"[FAIL] CAN->RS485 timed out after {timeout_s:.3f}s. Observed RS485 bridge frames: {observed}", flush=True)
    return False


def positive_float(value: str) -> float:
    parsed = float(value)
    if parsed <= 0.0:
        raise argparse.ArgumentTypeError("value must be greater than 0")
    return parsed


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Listen to STM32 RS485 data and run RS485/CAN bridge validation tests."
    )
    parser.add_argument("port", nargs="?", help="serial port, for example /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="baud rate")
    parser.add_argument("--read-size", type=int, default=DEFAULT_READ_SIZE)
    parser.add_argument("--list", action="store_true", help="list serial ports and exit")
    parser.add_argument("--list-can", action="store_true", help="list SocketCAN interfaces and exit")
    parser.add_argument(
        "--mode",
        choices=("monitor", "rs485-to-can", "can-to-rs485", "both"),
        default="monitor",
        help="test mode; monitor preserves the original RS485 monitor behavior",
    )
    parser.add_argument("--can-iface", help="SocketCAN interface, for example can0")
    parser.add_argument("--can-id", type=parse_can_id, default=DEFAULT_CAN_ID, help="CAN ID for bridge tests")
    parser.add_argument(
        "--can-data",
        type=parse_hex_bytes,
        default=DEFAULT_CAN_DATA,
        help='CAN payload for bridge tests, 0..8 bytes, for example "11 22 33 44"',
    )
    parser.add_argument("--extended", action="store_true", help="use 29-bit extended CAN ID")
    parser.add_argument("--test-timeout", type=positive_float, default=2.0, help="bridge test timeout in seconds")
    parser.add_argument(
        "--send-hex",
        type=parse_hex_bytes,
        help='send one hex frame, for example "55 AA 01 02" or "55aa0102"',
    )
    parser.add_argument(
        "--send-default",
        action="store_true",
        help="send a built-in test frame",
    )
    parser.add_argument(
        "--interval",
        type=positive_float,
        help="send the selected frame periodically at this interval in seconds",
    )
    parser.add_argument("--timeout", type=float, default=0.05, help="serial read timeout")
    return parser


def select_payload(send_hex: bytes | None, send_default: bool) -> bytes | None:
    if send_hex is not None and send_default:
        raise SystemExit("Use either --send-hex or --send-default, not both.")
    if send_hex is not None:
        return send_hex
    if send_default:
        return DEFAULT_TEST_FRAME
    return None


def main(argv: Iterable[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.list:
        require_pyserial()
        print_ports()
    if args.list_can:
        print_can_interfaces()
    if args.list or args.list_can:
        return 0

    if not args.port:
        parser.error("port is required unless --list is used")
    if args.mode != "monitor" and not args.can_iface:
        parser.error("--can-iface is required for bridge test modes")
    if args.can_data is not None and len(args.can_data) > 8:
        parser.error("--can-data must contain 0..8 bytes for Classic CAN")
    if args.can_id > CAN_SFF_MASK and not args.extended:
        parser.error("--can-id is above 0x7ff; use --extended for a 29-bit CAN ID")

    require_pyserial()
    payload = select_payload(args.send_hex, args.send_default)
    test_frame = CanFrame(can_id=args.can_id, data=args.can_data, extended=args.extended)

    try:
        with serial.Serial(
            port=args.port,
            baudrate=args.baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=args.timeout,
            write_timeout=1.0,
        ) as ser:
            ser.reset_input_buffer()
            ser.reset_output_buffer()
            print(f"Opened {ser.port} at {ser.baudrate} baud. Press Ctrl-C to stop.")
            print_bridge_format()

            can_sock = None
            if args.can_iface:
                can_sock = open_can_socket(args.can_iface)
                print(f"Opened SocketCAN interface {args.can_iface}.", flush=True)

            try:
                if args.mode == "monitor":
                    monitor(ser, args.read_size, payload, args.interval, can_sock)
                elif args.mode == "rs485-to-can":
                    return 0 if run_rs485_to_can(ser, can_sock, test_frame, args.test_timeout) else 2
                elif args.mode == "can-to-rs485":
                    return 0 if run_can_to_rs485(ser, can_sock, test_frame, args.read_size, args.test_timeout) else 2
                else:
                    rs485_to_can_ok = run_rs485_to_can(ser, can_sock, test_frame, args.test_timeout)
                    can_to_rs485_ok = run_can_to_rs485(ser, can_sock, test_frame, args.read_size, args.test_timeout)
                    if rs485_to_can_ok and can_to_rs485_ok:
                        print("[PASS] Both bridge directions matched.", flush=True)
                        return 0
                    print("[FAIL] One or more bridge directions failed.", flush=True)
                    return 2
            finally:
                if can_sock is not None:
                    can_sock.close()
    except KeyboardInterrupt:
        print("\nStopped.")
        return 0
    except serial.SerialException as exc:
        print(f"Serial error: {exc}", file=sys.stderr)
        return 1
    except OSError as exc:
        print(f"I/O error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
