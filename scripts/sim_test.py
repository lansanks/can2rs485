#!/usr/bin/env python3
"""Protocol-level simulator for the GO-M8010 RS485 to RS01 CAN bridge."""

from __future__ import annotations

import argparse
import select
import socket
import struct
import sys
import threading
import time
from dataclasses import dataclass
from typing import Iterable

try:
    import serial
except ImportError:
    serial = None


DEFAULT_BAUD = 4_000_000
DEFAULT_PERIOD_S = 0.01
DEFAULT_DURATION_S = 5.0
DEFAULT_RS485_ID = 0
DEFAULT_RS01_ID = 0x7F
DEFAULT_MASTER_ID = 0xFD

UNITREE_COMMAND_SIZE = 17
UNITREE_FEEDBACK_SIZE = 16
UNITREE_COMMAND_HEAD = b"\xFE\xEE"
UNITREE_FEEDBACK_HEAD = b"\xFD\xEE"
UNITREE_MODE_STOP = 0
UNITREE_MODE_FOC = 1
UNITREE_TWO_PI = 6.2831853071795864769

RS01_TYPE_MOTION_CONTROL = 1
RS01_TYPE_FEEDBACK = 2
RS01_TYPE_ENABLE = 3
RS01_TYPE_STOP = 4
RS01_TYPE_SET_SINGLE_PARAMETER = 0x12
RS01_PARAM_RUN_MODE = 0x7005
RS01_RUN_MODE_MOTION = 0
RS01_MODE_RESET = 0
RS01_MODE_MOTOR = 2

CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000
CAN_EFF_MASK = 0x1FFFFFFF
CAN_FRAME_STRUCT = struct.Struct("=IB3x8s")

RS01_POS_MIN = -12.57
RS01_POS_MAX = 12.57
RS01_VEL_MIN = -44.0
RS01_VEL_MAX = 44.0
RS01_TORQUE_MIN = -17.0
RS01_TORQUE_MAX = 17.0
RS01_KP_MIN = 0.0
RS01_KP_MAX = 500.0
RS01_KD_MIN = 0.0
RS01_KD_MAX = 5.0


@dataclass
class MotorCommand:
    motor_id: int
    mode: int
    position_rad: float
    velocity_rad_s: float
    torque_nm: float
    kp: float
    kd: float


@dataclass
class MotorFeedback:
    motor_id: int
    mode: int
    position_rad: float
    velocity_rad_s: float
    torque_nm: float
    temperature_c: float
    fault: int


@dataclass
class CanFrame:
    can_id: int
    data: bytes
    extended: bool = True


def require_pyserial() -> None:
    if serial is None:
        raise SystemExit("pyserial is required. Install it with: python3 -m pip install pyserial")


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
        raise ValueError("bad Unitree feedback length")
    if frame[:2] != UNITREE_FEEDBACK_HEAD:
        raise ValueError("bad Unitree feedback header")
    expected_crc = crc16_ccitt(frame[:14])
    actual_crc = int.from_bytes(frame[14:16], "little")
    if actual_crc != expected_crc:
        raise ValueError(f"bad Unitree feedback CRC got=0x{actual_crc:04X} expected=0x{expected_crc:04X}")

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


class UnitreeFeedbackParser:
    def __init__(self) -> None:
        self._buf = bytearray()
        self.bad_frames = 0

    def feed(self, data: bytes) -> list[MotorFeedback]:
        decoded: list[MotorFeedback] = []
        for byte in data:
            if not self._buf:
                if byte == UNITREE_FEEDBACK_HEAD[0]:
                    self._buf.append(byte)
                continue

            if len(self._buf) == 1:
                if byte == UNITREE_FEEDBACK_HEAD[1]:
                    self._buf.append(byte)
                elif byte == UNITREE_FEEDBACK_HEAD[0]:
                    self._buf[0] = byte
                else:
                    self._buf.clear()
                continue

            self._buf.append(byte)
            if len(self._buf) < UNITREE_FEEDBACK_SIZE:
                continue

            raw = bytes(self._buf)
            self._buf.clear()
            try:
                decoded.append(decode_unitree_feedback(raw))
            except ValueError as exc:
                self.bad_frames += 1
                print(f"{time.time():.6f} RS485 feedback decode error: {exc}", flush=True)
        return decoded


def float_to_uint16(value: float, low: float, high: float) -> int:
    value = clamp(value, low, high)
    return round((value - low) * 65535.0 / (high - low))


def uint16_to_float(value: int, low: float, high: float) -> float:
    return (value * (high - low) / 65535.0) + low


def make_rs01_id(frame_type: int, data_field: int, target_id: int) -> int:
    return ((frame_type & 0x1F) << 24) | ((data_field & 0xFFFF) << 8) | (target_id & 0xFF)


def split_rs01_id(can_id: int) -> tuple[int, int, int]:
    return (can_id >> 24) & 0x1F, (can_id >> 8) & 0xFFFF, can_id & 0xFF


def decode_rs01_motion_command(frame: CanFrame, expected_motor_id: int) -> MotorCommand | None:
    frame_type, data_field, target_id = split_rs01_id(frame.can_id)
    if not frame.extended or frame_type != RS01_TYPE_MOTION_CONTROL or target_id != expected_motor_id:
        return None
    if len(frame.data) != 8:
        return None

    return MotorCommand(
        motor_id=target_id,
        mode=UNITREE_MODE_FOC,
        torque_nm=uint16_to_float(data_field, RS01_TORQUE_MIN, RS01_TORQUE_MAX),
        position_rad=uint16_to_float(int.from_bytes(frame.data[0:2], "big"), RS01_POS_MIN, RS01_POS_MAX),
        velocity_rad_s=uint16_to_float(int.from_bytes(frame.data[2:4], "big"), RS01_VEL_MIN, RS01_VEL_MAX),
        kp=uint16_to_float(int.from_bytes(frame.data[4:6], "big"), RS01_KP_MIN, RS01_KP_MAX),
        kd=uint16_to_float(int.from_bytes(frame.data[6:8], "big"), RS01_KD_MIN, RS01_KD_MAX),
    )


def encode_rs01_feedback(feedback: MotorFeedback, master_id: int) -> CanFrame:
    mode_state = RS01_MODE_MOTOR if feedback.mode == UNITREE_MODE_FOC else RS01_MODE_RESET
    data_field = (
        (feedback.motor_id & 0xFF)
        | ((feedback.fault & 0x3F) << 8)
        | ((mode_state & 0x03) << 14)
    )
    data = bytearray(8)
    data[0:2] = float_to_uint16(feedback.position_rad, RS01_POS_MIN, RS01_POS_MAX).to_bytes(2, "big")
    data[2:4] = float_to_uint16(feedback.velocity_rad_s, RS01_VEL_MIN, RS01_VEL_MAX).to_bytes(2, "big")
    data[4:6] = float_to_uint16(feedback.torque_nm, RS01_TORQUE_MIN, RS01_TORQUE_MAX).to_bytes(2, "big")
    data[6:8] = round(clamp(feedback.temperature_c, 0.0, 6553.5) * 10.0).to_bytes(2, "big")
    return CanFrame(can_id=make_rs01_id(RS01_TYPE_FEEDBACK, data_field, master_id), data=bytes(data))


def socketcan_pack(frame: CanFrame) -> bytes:
    can_id = frame.can_id | (CAN_EFF_FLAG if frame.extended else 0)
    return CAN_FRAME_STRUCT.pack(can_id, len(frame.data), frame.data.ljust(8, b"\x00"))


def socketcan_unpack(raw: bytes) -> CanFrame:
    can_id_flags, dlc, data = CAN_FRAME_STRUCT.unpack(raw[: CAN_FRAME_STRUCT.size])
    extended = bool(can_id_flags & CAN_EFF_FLAG)
    can_id = can_id_flags & CAN_EFF_MASK
    return CanFrame(can_id=can_id, data=bytes(data[:dlc]), extended=extended)


def open_can_socket(iface: str) -> socket.socket:
    if not hasattr(socket, "AF_CAN") or not hasattr(socket, "CAN_RAW"):
        raise SystemExit("SocketCAN is required. Run this script on Linux with a CAN interface such as can0.")
    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.bind((iface,))
    sock.setblocking(False)
    if hasattr(socket, "CAN_RAW_RECV_OWN_MSGS"):
        sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_RECV_OWN_MSGS, struct.pack("i", 0))
    return sock


def send_can(sock: socket.socket, frame: CanFrame) -> None:
    sock.send(socketcan_pack(frame))


class UpperRs485Thread(threading.Thread):
    def __init__(
        self,
        ser: serial.Serial,
        stop_event: threading.Event,
        command: MotorCommand,
        period_s: float,
        verbose: bool,
    ) -> None:
        super().__init__(name="rs485-upper", daemon=True)
        self.ser = ser
        self.stop_event = stop_event
        self.command = command
        self.period_s = period_s
        self.verbose = verbose
        self.sent = 0
        self.received = 0
        self.last_feedback: MotorFeedback | None = None
        self.parser = UnitreeFeedbackParser()

    def run(self) -> None:
        next_send = time.monotonic()
        next_report = time.monotonic() + 0.5
        payload = encode_unitree_command(self.command)

        while not self.stop_event.is_set():
            now = time.monotonic()
            if now >= next_send:
                self.ser.write(payload)
                self.ser.flush()
                self.sent += 1
                next_send += self.period_s
                if next_send < now:
                    next_send = now + self.period_s

            waiting = self.ser.in_waiting
            if waiting:
                data = self.ser.read(waiting)
                for feedback in self.parser.feed(data):
                    self.received += 1
                    self.last_feedback = feedback
                    if self.verbose:
                        print(f"{time.time():.6f} RS485 state {feedback}", flush=True)

            if now >= next_report:
                print(
                    f"{time.time():.6f} upper sent={self.sent} "
                    f"state_rx={self.received} bad_state={self.parser.bad_frames}",
                    flush=True,
                )
                next_report = now + 0.5

            self.stop_event.wait(min(0.001, max(0.0, next_send - time.monotonic())))


class CanMotorThread(threading.Thread):
    def __init__(
        self,
        sock: socket.socket,
        stop_event: threading.Event,
        motor_id: int,
        master_id: int,
        verbose: bool,
    ) -> None:
        super().__init__(name="can-motor", daemon=True)
        self.sock = sock
        self.stop_event = stop_event
        self.motor_id = motor_id
        self.master_id = master_id
        self.verbose = verbose
        self.enabled = False
        self.position_rad = 0.0
        self.velocity_rad_s = 0.0
        self.torque_nm = 0.0
        self.temperature_c = 30.0
        self.last_update = time.monotonic()
        self.control_rx = 0
        self.enable_rx = 0
        self.stop_rx = 0
        self.motion_mode_rx = 0
        self.bad_mode_rx = 0
        self.feedback_tx = 0
        self.motion_mode_configured = False

    def _make_feedback(self) -> MotorFeedback:
        return MotorFeedback(
            motor_id=self.motor_id,
            mode=UNITREE_MODE_FOC if self.enabled else UNITREE_MODE_STOP,
            position_rad=self.position_rad,
            velocity_rad_s=self.velocity_rad_s,
            torque_nm=self.torque_nm,
            temperature_c=self.temperature_c,
            fault=0,
        )

    def _send_feedback(self) -> None:
        send_can(self.sock, encode_rs01_feedback(self._make_feedback(), self.master_id))
        self.feedback_tx += 1

    def _step_state(self, command: MotorCommand) -> None:
        now = time.monotonic()
        dt = clamp(now - self.last_update, 0.0005, 0.05)
        self.last_update = now

        if not self.enabled:
            self.torque_nm = 0.0
            self.velocity_rad_s *= 0.9
            return

        position_error = command.position_rad - self.position_rad
        velocity_error = command.velocity_rad_s - self.velocity_rad_s
        requested_torque = command.torque_nm + command.kp * position_error + command.kd * velocity_error
        self.torque_nm = clamp(requested_torque, RS01_TORQUE_MIN, RS01_TORQUE_MAX)

        accel = (self.torque_nm * 3.0) + (velocity_error * 6.0) - (self.velocity_rad_s * 0.15)
        self.velocity_rad_s = clamp(self.velocity_rad_s + accel * dt, RS01_VEL_MIN, RS01_VEL_MAX)
        self.position_rad += self.velocity_rad_s * dt
        while self.position_rad > RS01_POS_MAX:
            self.position_rad -= (RS01_POS_MAX - RS01_POS_MIN)
        while self.position_rad < RS01_POS_MIN:
            self.position_rad += (RS01_POS_MAX - RS01_POS_MIN)
        self.temperature_c = clamp(self.temperature_c + abs(self.torque_nm) * dt * 0.02, 20.0, 90.0)

    def _handle_frame(self, frame: CanFrame) -> None:
        frame_type, _, target_id = split_rs01_id(frame.can_id)
        if not frame.extended or target_id != self.motor_id:
            return

        if frame_type == RS01_TYPE_ENABLE:
            self.enabled = True
            self.enable_rx += 1
            self._send_feedback()
            if self.verbose:
                print(f"{time.time():.6f} CAN motor enable", flush=True)
            return

        if frame_type == RS01_TYPE_STOP:
            self.enabled = False
            self.stop_rx += 1
            self._send_feedback()
            if self.verbose:
                print(f"{time.time():.6f} CAN motor stop", flush=True)
            return

        if frame_type == RS01_TYPE_SET_SINGLE_PARAMETER:
            if len(frame.data) != 8:
                self.bad_mode_rx += 1
                return

            param_index = int.from_bytes(frame.data[0:2], "little")
            param_value = frame.data[4]
            if param_index == RS01_PARAM_RUN_MODE and param_value == RS01_RUN_MODE_MOTION:
                self.motion_mode_configured = True
                self.motion_mode_rx += 1
                if self.verbose:
                    print(f"{time.time():.6f} CAN motor run_mode=motion", flush=True)
            elif param_index == RS01_PARAM_RUN_MODE:
                self.bad_mode_rx += 1
                if self.verbose:
                    print(
                        f"{time.time():.6f} CAN motor bad run_mode={param_value}",
                        flush=True,
                    )
            return

        command = decode_rs01_motion_command(frame, self.motor_id)
        if command is None:
            return

        if not self.motion_mode_configured:
            if self.verbose:
                print(f"{time.time():.6f} CAN command ignored before run_mode=motion", flush=True)
            return

        self.control_rx += 1
        self._step_state(command)
        self._send_feedback()
        if self.verbose:
            print(f"{time.time():.6f} CAN command {command}", flush=True)

    def run(self) -> None:
        next_report = time.monotonic() + 0.5
        while not self.stop_event.is_set():
            readable, _, _ = select.select([self.sock], [], [], 0.002)
            if readable:
                raw = self.sock.recv(CAN_FRAME_STRUCT.size)
                self._handle_frame(socketcan_unpack(raw))

            now = time.monotonic()
            if now >= next_report:
                print(
                    f"{time.time():.6f} motor enable_rx={self.enable_rx} "
                    f"control_rx={self.control_rx} stop_rx={self.stop_rx} "
                    f"motion_mode_rx={self.motion_mode_rx} bad_mode_rx={self.bad_mode_rx} "
                    f"state_tx={self.feedback_tx}",
                    flush=True,
                )
                next_report = now + 0.5


def positive_float(value: str) -> float:
    parsed = float(value)
    if parsed <= 0.0:
        raise argparse.ArgumentTypeError("value must be greater than 0")
    return parsed


def parse_int(value: str) -> int:
    return int(value, 0)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Simulate an RS485 upper controller and an RS01 CAN motor around the STM32 bridge."
    )
    parser.add_argument("port", help="RS485 serial port, for example /dev/ttyUSB0")
    parser.add_argument("--can-iface", default="can0", help="SocketCAN interface")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    parser.add_argument("--duration", type=positive_float, default=DEFAULT_DURATION_S)
    parser.add_argument("--period", type=positive_float, default=DEFAULT_PERIOD_S)
    parser.add_argument("--rs485-id", type=parse_int, default=DEFAULT_RS485_ID)
    parser.add_argument("--rs01-id", type=parse_int, default=DEFAULT_RS01_ID)
    parser.add_argument("--master-id", type=parse_int, default=DEFAULT_MASTER_ID)
    parser.add_argument("--mode", type=parse_int, default=UNITREE_MODE_FOC)
    parser.add_argument("--pos", type=float, default=0.0)
    parser.add_argument("--vel", type=float, default=1.0)
    parser.add_argument("--torque", type=float, default=0.0)
    parser.add_argument("--kp", type=float, default=0.0)
    parser.add_argument("--kd", type=float, default=1.0)
    parser.add_argument("--verbose", action="store_true")
    return parser


def main(argv: Iterable[str] | None = None) -> int:
    require_pyserial()
    args = build_parser().parse_args(argv)

    command = MotorCommand(
        motor_id=args.rs485_id,
        mode=args.mode,
        position_rad=args.pos,
        velocity_rad_s=args.vel,
        torque_nm=args.torque,
        kp=args.kp,
        kd=args.kd,
    )

    stop_event = threading.Event()
    with serial.Serial(args.port, args.baud, timeout=0, write_timeout=0.1) as ser:
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        can_sock = open_can_socket(args.can_iface)
        try:
            upper = UpperRs485Thread(ser, stop_event, command, args.period, args.verbose)
            motor = CanMotorThread(can_sock, stop_event, args.rs01_id, args.master_id, args.verbose)
            motor.start()
            upper.start()

            time.sleep(args.duration)
            stop_event.set()
            upper.join(timeout=1.0)
            motor.join(timeout=1.0)
        finally:
            can_sock.close()

    print(
        f"summary upper_sent={upper.sent} upper_state_rx={upper.received} "
        f"upper_bad_state={upper.parser.bad_frames} motor_enable_rx={motor.enable_rx} "
        f"motor_motion_mode_rx={motor.motion_mode_rx} motor_bad_mode_rx={motor.bad_mode_rx} "
        f"motor_control_rx={motor.control_rx} motor_state_tx={motor.feedback_tx}",
        flush=True,
    )

    if upper.sent == 0 or motor.motion_mode_rx == 0 or motor.control_rx == 0 or upper.received == 0:
        print("[FAIL] Protocol simulation did not complete both bridge directions.", flush=True)
        return 1

    if motor.bad_mode_rx != 0:
        print("[FAIL] Unexpected RS01 run_mode parameter writes were observed.", flush=True)
        return 1

    if upper.parser.bad_frames != 0:
        print("[FAIL] RS485 feedback CRC/format errors were observed.", flush=True)
        return 1

    print("[PASS] RS485 command -> CAN control -> CAN state -> RS485 feedback path is active.", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
