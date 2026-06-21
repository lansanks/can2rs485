# Stage 3 - Real Motor Protocol Bridge

## Status

Stage 3 replaces the Stage 2 temporary 18-byte RS485/CAN validation wrapper with
real motor protocol translation based on the manuals in `inf/`.

Current firmware status:

```text
Build: PASS after RS485 sendRecv response gating update
sim_test.py hardware loop test: pending rerun after RS485 sendRecv response gating update
Temporary Stage 2 bridge wrapper: not used by default firmware
```

Important: a previous experimental stability change that coalesced RS485
feedback, added enable pending state, and added a 100 ms timeout stop caused
`sim_test.py` to fail and was reverted. Do not reintroduce that state-machine
change without redesigning and testing it in smaller pieces.

## Active Firmware Path

Default production path:

```text
main.c
  -> motor_bridge_init()
      -> rs485_bus_init(&huart2)
      -> can_bus_init(&hfdcan1)
      -> motor_protocol_bridge_init()
  -> motor_bridge_poll()
      -> rs485_bus_poll()
      -> can_bus_poll()
      -> motor_protocol_bridge_poll()
      -> can_bus_poll()
```

Relevant files:

```text
Core/Inc/common/motor_types.h
Core/Inc/protocol/unitree_rs485/unitree_rs485_protocol.h
Core/Src/protocol/unitree_rs485/unitree_rs485_protocol.c
Core/Inc/protocol/rs01_can/rs01_can_protocol.h
Core/Src/protocol/rs01_can/rs01_can_protocol.c
Core/Inc/bridge/motor_protocol_bridge.h
Core/Src/bridge/motor_protocol_bridge.c
scripts/sim_test.py
```

`Core/Src/bridge/can_rs485_frame_bridge.c` is kept only as Stage 2 reference
code. It is not in the default `CMakeLists.txt` source list.

## Translation Model

The bridge does semantic protocol translation, not byte payload forwarding.

RS485 command path:

```text
GO-M8010-6 RS485 command bytes
  -> unitree_rs485_decode_command()
  -> motor_command_t
       id, mode, position_rad, velocity_rad_s, torque_nm, kp, kd
  -> rs01_can_encode_motion_control()
  -> RS01 private CAN extended frame
```

CAN feedback path:

```text
RS01 private CAN feedback frame
  -> rs01_can_decode_feedback()
  -> motor_feedback_t
       id, mode, position_rad, velocity_rad_s, torque_nm, temperature_c, fault
  -> unitree_rs485_encode_feedback()
  -> GO-M8010-6 RS485 feedback bytes
```

The internal shared semantic structures are in:

```text
Core/Inc/common/motor_types.h
```

## GO-M8010-6 RS485 Protocol

Communication config:

```text
RS485 / UART
Baud: 4 Mbps
Format: 8N1
```

Upper-controller command frame:

```text
Length: 17 bytes
byte 0..1   FE EE
byte 2      bit0..3 motor ID, bit4..6 mode
byte 3..4   torque int16 little-endian, torque_nm * 256
byte 5..6   velocity int16 little-endian, velocity_rad_s / 2pi * 256
byte 7..10  position int32 little-endian, position_rad / 2pi * 32768
byte 11..12 Kp uint16 little-endian, kp * 1280
byte 13..14 Kd uint16 little-endian, kd * 1280
byte 15..16 CRC16_CCITT reflected, poly 0x8408, init 0, little-endian over byte 0..14
```

Bridge feedback frame:

```text
Length: 16 bytes
byte 0..1   FD EE
byte 2      bit0..3 motor ID, bit4..6 mode
byte 3..4   torque int16 little-endian, torque_nm * 256
byte 5..6   velocity int16 little-endian, velocity_rad_s / 2pi * 256
byte 7..10  position int32 little-endian, position_rad / 2pi * 32768
byte 11     temperature int8 Celsius
byte 12..13 low 3 bits motor error code, force field currently zero
byte 14..15 CRC16_CCITT reflected, poly 0x8408, init 0, little-endian over byte 0..13
```

Supported command modes:

```text
0 = stop / lock
1 = FOC closed loop
2 = encoder calibration, currently ignored by bridge
3..7 = reserved, currently ignored by bridge
```

Broadcast ID:

```text
RS485 ID 15 is treated as broadcast.
Broadcast commands are forwarded to CAN but do not enable RS485 feedback.
```

## RS01 CAN Protocol

Communication config:

```text
Classic CAN 2.0
Bitrate: 1 Mbps
Frame type: 29-bit extended ID
DLC: 8
```

Private protocol 29-bit ID layout:

```text
bit28..24  communication type
bit23..8   protocol data field
bit7..0    target address
```

Type 1 motion-control command:

```text
ID type=1
ID data field = torque uint16 mapped -17..17 Nm
ID target = RS01 CAN ID

data[0..1] position uint16 big-endian mapped -12.57..12.57 rad
data[2..3] velocity uint16 big-endian mapped -44..44 rad/s
data[4..5] Kp uint16 big-endian mapped 0..500
data[6..7] Kd uint16 big-endian mapped 0..5
```

Type 2 feedback:

```text
ID type=2
ID data field:
  bit7..0    current motor CAN ID
  bit13..8   fault bits
  bit15..14  mode state
ID target = master CAN ID

data[0..1] position uint16 big-endian mapped -12.57..12.57 rad
data[2..3] velocity uint16 big-endian mapped -44..44 rad/s
data[4..5] torque uint16 big-endian mapped -17..17 Nm
data[6..7] temperature uint16 big-endian, Celsius * 10
```

The bridge also emits:

```text
Type 4 stop before the first FOC control startup sequence
Type 18 set single parameter, currently used to write run_mode 0x7005 = 0
Type 3 enable after run_mode is set to motion mode
Type 1 zero motion-control frame after enable during startup
Type 4 stop when the RS485 command mode is 0
```

## Current Bridge Behavior

Default ID mapping:

```text
MOTOR_BRIDGE_RS485_VIRTUAL_ID       0
MOTOR_BRIDGE_RS01_CAN_ID            1
MOTOR_BRIDGE_RS01_MASTER_ID         0xFD
MOTOR_BRIDGE_ACCEPT_ALL_RS485_IDS   1
MOTOR_BRIDGE_RS01_CAN_ID_FOLLOWS_RS485 1
```

With default settings:

```text
RS485 commands for IDs 0..14 are accepted.
Accepted non-broadcast FOC commands are mapped to the same RS01 CAN ID.
For example, RS485 ID 1 maps to RS01 CAN ID 1.
RS485 ID 15 broadcast commands use fallback RS01 CAN ID 1 and no RS485 feedback is returned.
RS01 feedback must target master ID 0xFD.
```

The mapping values are CMake cache parameters and can be overridden, for example:

```bash
cmake -S . -B build/DebugMake \
  -DMOTOR_BRIDGE_ACCEPT_ALL_RS485_IDS=ON \
  -DMOTOR_BRIDGE_RS01_CAN_ID_FOLLOWS_RS485=ON \
  -DMOTOR_BRIDGE_RS01_CAN_ID=1 \
  -DMOTOR_BRIDGE_RS01_MASTER_ID=0xFD
```

Current feedback behavior:

```text
Each accepted non-broadcast GO-M8010-6 RS485 command arms at most one pending
RS485 feedback response.

The next accepted RS01 type 2 feedback frame for the pending CAN target is
converted to one GO-M8010-6 RS485 feedback frame. Broadcast commands and
unsolicited RS01 feedback are suppressed.

For pending FOC commands, reset/stop-state RS01 feedback is suppressed unless a
fault is present. This keeps the startup stop/run_mode/enable/control sequence
from emitting multiple RS485 feedback frames for one upstream sendRecv call.
```

This behavior is request-response gating for Unitree-style `serial.sendRecv`.
It is not a general feedback coalescing or rate-limiting state machine.

Current startup behavior:

```text
The first accepted FOC command after reset or after an RS485 stop command queues:
RS01 stop -> write run_mode 0x7005 = 0 -> RS01 enable -> zero motion-control.
The triggering RS485 command is not forwarded as motion control; subsequent FOC
commands are forwarded normally.
```

## Host Simulation

`scripts/sim_test.py` is the Stage 3 validation tool. It uses two threads:

```text
Thread 1: simulated upper controller
  - sends GO-M8010-6 RS485 command frames periodically
  - receives and validates GO-M8010-6 RS485 feedback frames

Thread 2: simulated RS01 CAN motor
  - receives RS01 private CAN run_mode/enable/control/stop frames
  - returns RS01 private CAN feedback frames
```

Example:

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up

./scripts/sim_test.py /dev/ttyUSB0 \
  --can-iface can0 \
  --rs485-id 0 \
  --rs01-id 0x7f \
  --master-id 0xfd \
  --period 0.01 \
  --duration 5
```

Expected result:

```text
[PASS] RS485 command -> CAN control -> CAN state -> RS485 feedback path is active.
```

Expected PASS shape:

```text
upper_sent ~= motor_control_rx ~= upper_state_rx
upper_bad_state = 0
motor_motion_mode_rx >= 1 after startup
motor_enable_rx >= 1 after startup
```

For the real RS01 hardware path, `scripts/real_test.py --sendrecv` sends one
17-byte RS485 command and waits for one 16-byte RS485 feedback frame before the
next command. This better matches the Unitree SDK `serial.sendRecv(cmd, data)`
timing than the older continuous write / asynchronous read loop.

## Notes For Next Work

Do not treat a successful byte-level test as final motor safety validation. The
current bridge has no final safety module yet.

Recommended next improvements, each as a separate tested change:

1. Add command timeout stop, but do not change feedback forwarding at the same
   time.
2. Add safe limits in a `safety` module before CAN command packing.
3. Add RS485 feedback rate limiting only after defining how many responses the
   upstream controller expects.
4. If RS01 active reporting is enabled later, cache latest CAN feedback first,
   then decide when RS485 is allowed to reply.

Avoid the reverted failed design:

```text
single pending_rs485_response bool
can_enable_pending set only from CAN TX queue success
feedback coalescing mixed with timeout stop in one change
```

That experiment caused `sim_test.py` to fail with zero CAN frames observed by
the simulated motor and was removed.
