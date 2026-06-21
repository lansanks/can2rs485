# Stage 2 - CAN Communication Baseline And Bidirectional Bridge Test

## Current Scope

Stage 2 establishes the CAN side of the STM32 bridge and validates bidirectional transport between RS485 and CAN.

This stage still does not implement the real motor protocol mapping. Instead, it adds a reusable Classic CAN communication layer and a temporary binary bridge-frame format that carries one CAN frame over the RS485 byte stream. After this stage, the intended next step is to replace the temporary bridge-frame parser with real RS485 motor protocol parsing and then map decoded commands to CAN motor commands.

## Active Firmware Path

Production/default firmware path:

```text
main.c
  -> motor_bridge_init()
      -> rs485_bus_init(&huart2)
      -> can_bus_init(&hfdcan1)
      -> can_rs485_frame_bridge_init()
  -> motor_bridge_poll()
      -> rs485_bus_poll()
      -> can_bus_poll()
      -> can_rs485_frame_bridge_poll()
      -> can_bus_poll()
```

Relevant files:

```text
Core/Inc/base_comm/can/can_bus.h
Core/Src/base_comm/can/can_bus.c
Core/Inc/base_comm/rs485/rs485_bus.h
Core/Src/base_comm/rs485/rs485_bus.c
Core/Inc/bridge/can_rs485_frame_bridge.h
Core/Src/bridge/can_rs485_frame_bridge.c
Core/Inc/bridge/motor_bridge.h
Core/Src/bridge/motor_bridge.c
Core/Src/fdcan.c
Core/Src/stm32g4xx_it.c
scripts/rs485_loopback_monitor.py
```

`main.c` remains thin. Bridge behavior is wired through `motor_bridge`.

## CAN Hardware Configuration

FDCAN1 is used for CAN:

```text
PA11 -> FDCAN1_RX
PA12 -> FDCAN1_TX
Mode: Classic CAN
Nominal bitrate: 1 Mbps
Frame mode: normal
```

The current CubeMX-generated FDCAN timing is:

```text
FDCAN kernel clock: 170 MHz
NominalPrescaler: 10
NominalTimeSeg1: 13
NominalTimeSeg2: 3
NominalSyncJumpWidth: 1
Calculated nominal bitrate: about 1 Mbps
```

`fdcan.c` has a user-code override in `HAL_FDCAN_MspInit()` that reconfigures PA11/PA12 GPIO speed to `GPIO_SPEED_FREQ_VERY_HIGH`. Keep this override unless CubeMX is later configured to generate the same speed.

The board schematic shows a TJA1051-family CAN transceiver:

```text
U8 pin1 TXD <- STM32 CAN_TX / PA12
U8 pin4 RXD -> STM32 CAN_RX / PA11
U8 pin8 S   -> GND
U8 pin3 VCC -> 5V
U8 pin5 VIO -> 3.3V logic rail
CANH/CANL have onboard 120 ohm termination
```

For a direct USB-CAN-to-board test, enable 120 ohm termination on the USB-CAN side too, so the two-node bus has about 60 ohm total resistance between CANH and CANL when unpowered.

## CAN Data Path

CAN receive path:

```text
FDCAN1 RX FIFO0
  -> FDCAN1_IT0 interrupt
  -> HAL_FDCAN_RxFifo0Callback()
  -> can_bus RX software queue
  -> can_bus_read()
  -> bridge/protocol layer
```

CAN transmit path:

```text
bridge/protocol layer
  -> can_bus_write()
  -> can_bus TX software queue
  -> can_bus_poll()
  -> HAL_FDCAN_AddMessageToTxFifoQ()
  -> FDCAN hardware TX FIFO
```

`can_bus` supports Classic CAN data frames only at this stage:

```text
Standard ID: 11-bit
Extended ID: 29-bit
Payload length: 0..8 bytes
Remote frames: rejected
CAN FD payloads: not used
```

Public CAN API:

```c
bool can_bus_init(FDCAN_HandleTypeDef *hfdcan);
void can_bus_poll(void);

bool can_bus_read(can_bus_frame_t *frame);
bool can_bus_write(const can_bus_frame_t *frame);
can_bus_stats_t can_bus_get_stats(void);

void can_bus_irq_handler(void);
```

`can_bus_stats_t` includes RX/TX counters, overflow counters, protocol error counters, bus-off count, FDCAN error counters, and `tx_completed` from the FDCAN TX complete callback.

## RS485 RX Robustness Update

Stage 2 also updated the RS485 receive layer.

Previously, DMA bytes were moved into the software RX ring only from UART IDLE / DMA half-transfer / DMA transfer-complete callbacks. For short high-speed frames, the bridge parser could miss data until an event fired. `rs485_bus.c` now actively synchronizes the current DMA write index before polling and reading:

```text
rs485_bus_poll()
rs485_bus_read_byte()
rs485_bus_read()
```

This keeps the upper protocol layer from depending entirely on IDLE timing and is part of the reusable production RS485 path.

## Temporary RS485 Bridge Frame Format

For Stage 2 validation, one CAN frame is transported over RS485 using a fixed 18-byte binary frame:

```text
byte 0      0xA5
byte 1      0x5A
byte 2      type = 0x01 for Classic CAN data
byte 3      flags bit0: 1 = extended CAN ID, 0 = standard CAN ID
byte 4..7   CAN ID, little-endian uint32
byte 8      CAN payload length, 0..8
byte 9..16  CAN payload slot, unused bytes are zero
byte 17     CRC8, polynomial 0x07, init 0, over byte 0..16
```

Example bridge frame:

```text
A5 5A 01 00 23 01 00 00 04 11 22 33 44 00 00 00 00 BB
```

This represents:

```text
CAN standard ID: 0x123
DLC: 4
Data: 11 22 33 44
```

This 18-byte format is not the final motor protocol. It is a bounded, CRC-protected validation wrapper around one Classic CAN frame. Future RS485 motor protocol code should replace `can_rs485_frame_bridge` as the RS485 parser/mapper while continuing to use `can_bus` for CAN transport.

## Interrupt Chain

CAN interrupt chain:

```text
FDCAN1_IT0_IRQHandler()
  -> can_bus_irq_handler()
      -> HAL_FDCAN_IRQHandler()
          -> HAL_FDCAN_RxFifo0Callback()
          -> HAL_FDCAN_TxBufferCompleteCallback()
          -> HAL_FDCAN_ErrorCallback()
          -> HAL_FDCAN_ErrorStatusCallback()
```

RS485 interrupt chain remains from Stage 1:

```text
DMA1_Channel1_IRQHandler()
  -> rs485_bus_dma_irq_handler()

USART2_IRQHandler()
  -> HAL_UART_IRQHandler(&huart2)
```

## Build Variants

Production/default bridge build:

```bash
cmake --build build/DebugMake
```

Output:

```text
build/DebugMake/stm32_project.elf
```

RS485 loopback debug build from Stage 1:

```bash
cmake -S . -B build/DebugLoopback \
  -G "Unix Makefiles" \
  -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake \
  -DENABLE_RS485_LOOPBACK_DEBUG=ON

cmake --build build/DebugLoopback
```

Output:

```text
build/DebugLoopback/stm32_project.elf
```

Bridge diagnostic build:

```bash
cmake -S . -B build/DebugBridgeDiag \
  -G "Unix Makefiles" \
  -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake \
  -DENABLE_BRIDGE_DIAGNOSTIC_RS485=ON

cmake --build build/DebugBridgeDiag
```

Output:

```text
build/DebugBridgeDiag/stm32_project.elf
```

Standalone CAN TX debug build:

```bash
cmake -S . -B build/DebugCanTx \
  -G "Unix Makefiles" \
  -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake \
  -DENABLE_CAN_TX_DEBUG=ON

cmake --build build/DebugCanTx
```

Output:

```text
build/DebugCanTx/stm32_project.elf
```

`ENABLE_CAN_TX_DEBUG=ON` changes firmware behavior completely: it initializes CAN only and sends a fixed CAN frame every 10 ms. It is for hardware bring-up only.

## Flashing

Production bridge firmware:

```bash
./scripts/flash_jlink.sh build/DebugMake/stm32_project.elf
```

Bridge diagnostic firmware:

```bash
./scripts/flash_jlink.sh build/DebugBridgeDiag/stm32_project.elf
```

Standalone CAN TX firmware:

```bash
./scripts/flash_jlink.sh build/DebugCanTx/stm32_project.elf
```

## Host-Side Test Script

The host-side test script is:

```text
scripts/rs485_loopback_monitor.py
```

It now supports:

```text
monitor        Original RS485 monitor mode, optionally also prints CAN RX
rs485-to-can   Sends one RS485 bridge frame and waits for matching CAN RX
can-to-rs485   Sends one CAN frame and waits for matching RS485 bridge frame
both           Runs both directions
```

List serial ports:

```bash
./scripts/rs485_loopback_monitor.py --list
```

List SocketCAN interfaces:

```bash
./scripts/rs485_loopback_monitor.py --list-can
```

Bring up USB-CAN:

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
```

Check CAN state:

```bash
ip -details -statistics link show can0
```

Run full bidirectional bridge test:

```bash
./scripts/rs485_loopback_monitor.py /dev/ttyUSB0 \
  --can-iface can0 \
  --mode both \
  --can-id 0x123 \
  --can-data "11 22 33 44" \
  --test-timeout 2
```

Expected successful output includes:

```text
[PASS] RS485->CAN matched after 1 CAN frame(s).
[PASS] CAN->RS485 matched after 1 RS485 bridge frame(s).
[PASS] Both bridge directions matched.
```

The script uses Linux SocketCAN directly. It does not require `python-can`, but it does require `pyserial`.

CAN bus monitor:

```bash
candump -td -x can0
```

Install if needed:

```bash
sudo apt-get install can-utils
```

## Diagnostic Modes

### Bridge RS485 Diagnostics

When built with:

```text
ENABLE_BRIDGE_DIAGNOSTIC_RS485=ON
```

the bridge emits RS485 diagnostic frames with type `0x7E`. The host script decodes these as:

```text
RS485 DIAG event=RS485_FRAME_QUEUED_CAN ...
RS485 DIAG event=CAN_TX_SUBMITTED ...
RS485 DIAG event=CAN_TX_COMPLETED ...
```

This was used to confirm that RS485-to-CAN failures were not caused by RS485 parsing or CAN TX submission.

### Standalone CAN TX Debug

When built with:

```text
ENABLE_CAN_TX_DEBUG=ON
```

firmware sends the following frame every 10 ms:

```text
CAN ID: 0x123
DLC: 8
Data: 11 22 33 44 55 66 77 seq
```

Expected `candump` output:

```text
can0  RX - -  123   [8]  11 22 33 44 55 66 77 00
can0  RX - -  123   [8]  11 22 33 44 55 66 77 01
...
```

This mode is useful for checking PA12/TXD, CANH/CANL, transceiver state, USB-CAN state, termination, and physical wiring.

## Validation History And Closure

Stage 2 encountered an apparent one-way failure:

```text
CAN -> RS485: PASS
RS485 -> CAN: FAIL
```

Bridge diagnostics later showed:

```text
RS485_FRAME_QUEUED_CAN
CAN_TX_SUBMITTED
CAN_TX_COMPLETED
```

This proved the STM32 firmware received RS485 data, parsed the bridge frame, queued CAN TX, submitted it to FDCAN, and got a TX complete callback. The host still saw no RX frames until the USB-CAN device was unplugged and replugged.

After replugging the USB-CAN adapter and selecting proper CAN termination, standalone CAN TX produced continuous `candump` RX frames, and the production bridge passed both directions:

```text
[PASS] RS485->CAN matched after 1 CAN frame(s).
[PASS] CAN->RS485 matched after 1 RS485 bridge frame(s).
[PASS] Both bridge directions matched.
```

Current Stage 2 closure status:

```text
CAN receive path: complete
CAN transmit path: complete
FDCAN interrupt integration: complete
RS485-to-CAN validation wrapper: complete
CAN-to-RS485 validation wrapper: complete
Host bidirectional test script: complete
Standalone CAN TX diagnostic mode: complete
Bridge diagnostic mode: complete
Real RS485 motor protocol parsing: not started
Real CAN motor command mapping: not started
End-to-end motor control: not started
```

## Important Notes For Future Work

- Use `build/DebugMake/stm32_project.elf` for normal bridge validation.
- Use `build/DebugCanTx/stm32_project.elf` only for physical CAN TX debug.
- Use `build/DebugBridgeDiag/stm32_project.elf` only when internal bridge counters are needed.
- If CAN behaves strangely, check `ip -details -statistics link show can0` and consider replugging the USB-CAN adapter. In this stage, a stale USB-CAN state caused false RS485-to-CAN failures.
- `candump` lines marked `TX` are local USB-CAN echo, not frames received from STM32. Look for `RX` frames when validating STM32 transmit.
- The board already has a 120 ohm CAN termination resistor. For a direct two-node USB-CAN-to-board setup, enable 120 ohm termination on the USB-CAN side too.
- The temporary 18-byte bridge format is not the final RS485 motor protocol. Do not build final motor protocol assumptions around it.

## Suggested Next Stage

The next stage should add RS485 motor protocol parsing and command decoding. It should consume bytes from:

```c
rs485_bus_read()
```

and publish decoded commands into a bridge/mapping layer that can call:

```c
can_bus_write()
```

Do not call HAL UART, DMA, or FDCAN APIs directly from protocol parsing code.
