# Stage 1 - RS485 Communication Baseline

## Current Scope

Stage 1 establishes the RS485 side of the STM32 bridge as a reusable communication layer.

This stage does not parse the motor protocol and does not perform RS485-CAN conversion yet. The intended result is a stable RS485 byte-stream interface that later protocol and bridge code can consume.

## Active Firmware Path

The production firmware path is:

```text
main.c
  -> motor_bridge_init()
      -> rs485_bus_init(&huart2)
  -> motor_bridge_poll()
      -> rs485_bus_poll()
```

Relevant files:

```text
Core/Inc/bridge/motor_bridge.h
Core/Src/bridge/motor_bridge.c
Core/Inc/base_comm/rs485/rs485_bus.h
Core/Src/base_comm/rs485/rs485_bus.c
```

`main.c` should stay thin. Future protocol parsing and bridge logic should be added under `bridge`, `protocol`, and `safety`, not directly into `main.c`.

## RS485 Hardware Configuration

USART2 is used for RS485:

```text
PA1 -> USART2_DE
PA2 -> USART2_TX
PA3 -> USART2_RX
Baud rate: 4,000,000
Format: 8N1
DE polarity: active high
```

The project currently initializes USART2 through CubeMX-generated `MX_USART2_UART_Init()`. Additional runtime setup for DMA RX is handled inside `rs485_bus.c`.

Current code manually configures:

```text
DMA1_Channel1 -> USART2_RX
DMA request: DMA_REQUEST_USART2_RX
Mode: circular
Priority: high
```

Do not also configure USART2_RX DMA in CubeMX unless the manual DMA setup in `rs485_bus.c` is removed or reconciled. Double-configuring the same DMA channel would create conflicting initialization.

## RX Data Path

RS485 receive is implemented as:

```text
USART2 RX
  -> DMA circular buffer
  -> UART IDLE / DMA half-transfer / DMA transfer-complete events
  -> rs485_bus software RX ring buffer
  -> rs485_bus_read() / rs485_bus_read_byte()
  -> future protocol parser
```

Buffer sizes:

```text
RS485_DMA_RX_BUFFER_SIZE = 1024 bytes
RS485_RX_BUFFER_SIZE     = 4096 bytes
```

The DMA buffer absorbs high-rate UART RX traffic with low interrupt load. The software ring buffer provides a stable byte-stream interface for upper layers.

Expected future integration:

```text
motor_bridge_poll()
  -> rs485_bus_poll()
  -> unitree_rs485_protocol parser consumes rs485_bus_read()
  -> bridge maps decoded command to CAN command
```

Protocol code should not call HAL UART or DMA APIs directly. It should consume bytes from `rs485_bus`.

## TX Data Path

RS485 transmit is exposed through:

```c
bool rs485_bus_write(const uint8_t *data, size_t len, uint32_t timeout_ms);
```

Transmit flow:

```text
rs485_bus_write()
  -> synchronize pending DMA RX bytes into software ring
  -> stop RX DMA
  -> HAL_UART_Transmit()
  -> clear RX/error flags
  -> restart RX DMA
```

This matches the half-duplex RS485 bus model. Upper layers should only transmit when the protocol requires a response or bridge feedback frame.

## Interrupt Chain

The interrupt chain is:

```text
DMA1_Channel1_IRQHandler()
  -> rs485_bus_dma_irq_handler()
      -> HAL_DMA_IRQHandler()
      -> HAL_UARTEx_RxEventCallback()

USART2_IRQHandler()
  -> HAL_UART_IRQHandler()
      -> HAL_UARTEx_RxEventCallback() on IDLE
      -> HAL_UART_ErrorCallback() on UART errors
```

`HAL_UARTEx_RxEventCallback()` transfers newly received DMA bytes into the software RX ring.

`HAL_UART_ErrorCallback()` records an RX error and allows `rs485_bus_poll()` to restart RX DMA.

## Public RS485 API

Current public API:

```c
bool rs485_bus_init(UART_HandleTypeDef *huart);
void rs485_bus_poll(void);

bool rs485_bus_read_byte(uint8_t *byte);
size_t rs485_bus_read(uint8_t *data, size_t max_len);

bool rs485_bus_write(const uint8_t *data, size_t len, uint32_t timeout_ms);
rs485_bus_stats_t rs485_bus_get_stats(void);
```

`rs485_bus_stats_t` contains counters for:

```text
rx_bytes
tx_bytes
rx_overflow
rx_errors
tx_errors
rx_idle_events
rx_dma_events
rx_restarts
last_rx_tick
last_tx_tick
```

These counters are intended for bring-up and later fault diagnostics.

## Debug Loopback Entry

Production firmware does not loop back RS485 data by default.

A separate debug entry exists:

```text
Core/Inc/Debug/rs485_loopback_debug.h
Core/Src/Debug/rs485_loopback_debug.c
```

It is enabled only when this CMake option is ON:

```text
ENABLE_RS485_LOOPBACK_DEBUG=ON
```

When enabled, `motor_bridge_poll()` additionally calls:

```c
rs485_loopback_debug_poll();
```

The debug loopback consumes bytes through the same final `rs485_bus` API and sends them back with `rs485_bus_write()`. It does not bypass or replace the production RS485 communication layer.

## Build Variants

Production build:

```bash
cmake --build build/DebugMake
```

Output:

```text
build/DebugMake/stm32_project.elf
```

Loopback debug build:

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

The two build directories are independent. Choose the `.elf` from the intended build directory when flashing.

## Flashing With J-Link

A J-Link flashing helper exists:

```bash
./scripts/flash_jlink.sh build/DebugMake/stm32_project.elf
```

For loopback debug firmware:

```bash
./scripts/flash_jlink.sh build/DebugLoopback/stm32_project.elf
```

Default J-Link settings:

```text
Device: STM32G431CB
Interface: SWD
Speed: 4000 kHz
```

The speed can be reduced if connection is unstable:

```bash
JLINK_SPEED=1000 ./scripts/flash_jlink.sh build/DebugMake/stm32_project.elf
```

## Host-Side RS485 Test Script

The host-side serial test script is:

```text
scripts/rs485_loopback_monitor.py
```

Example for loopback debug firmware:

```bash
./scripts/rs485_loopback_monitor.py /dev/ttyUSB0 --send-hex "55 AA 01 02" --interval 1
```

Production firmware will not echo these bytes. Echo is expected only from the loopback debug build.

## Stage 1 Closure

Stage 1 is complete when:

1. Production firmware builds without loopback behavior.
2. Loopback debug firmware can be built separately with `ENABLE_RS485_LOOPBACK_DEBUG=ON`.
3. RS485 loopback debug confirms byte-for-byte RX/TX correctness at 4 Mbps.
4. The reusable RS485 API is available for the next stage.

Current status:

```text
Production RS485 DMA RX path: complete
RS485 TX API: complete
Debug loopback entry: complete
Host loopback monitor script: complete
Protocol parsing: not started
CAN bridge integration: not started
```

The next stage should add RS485 motor protocol parsing under:

```text
Core/Inc/protocol/unitree_rs485/
Core/Src/protocol/unitree_rs485/
```

That parser should consume bytes from `rs485_bus_read()` and should not depend on HAL UART or DMA directly.
