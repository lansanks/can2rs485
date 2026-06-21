# RS485-CAN 调试阶段总结

本文用于给下一个 Codex 窗口快速接手当前问题。

## 当前结论

当前 RS485 分批回包问题已经定位并修复。

已经验证：

- 宇树官方 USB-RS485 模块直连宇树 GO-M8010-6 电机，可以稳定做到约 `1000Hz` 一问一答 `sendRecv`。
- 同一个 USB-RS485 模块接 STM32 raw echo 固件时，`200Hz` 和 Python 可达到的近 `1000Hz` 测试都无丢帧、无 UART 错误。
- 旧 STM32 loopback 的几十到一百多毫秒分批回发，根因在 `rs485_bus` 软件路径：发送时反复 stop/start RX DMA、flush RX FIFO，并依赖 HAL ReceiveToIdle 状态机，导致半双工收发窗口和 DMA 状态抖动。
- 已将 `rs485_bus` 改成手动 circular DMA 接收，发送时不再停止 RX DMA；loopback 诊断也改成按 `FE EE + 17B` 帧同步后立即回显。

当前板子已经刷回正常 RS485-CAN bridge 固件：`build/DebugMake/stm32_project.elf`，未开启 `ENABLE_RS485_LOOPBACK_DEBUG` 或 `ENABLE_RS485_RAW_ECHO_DEBUG`。

正常桥接固件短测 `scripts/real_test.py --sendrecv` 仍无 RS485 反馈，但 GDB 计数器显示 RS485 命令已经进入 STM32，CAN 侧出现 `bus_off`/TX error counter 增加且无 CAN RX 反馈。因此这是下一阶段 CAN 物理链路、bitrate、供电、接线、终端电阻或是否有可 ACK 节点的问题，不是已修复的 RS485 batching 问题。RS01 ID 映射需要在 CAN 可 ACK 后再确认。

## 背景目标

原目标是让 PC 通过 USB-RS485 发送 GO-M8010-6 风格 RS485 命令到 STM32，STM32 转 CAN 控制 RS01 电机，并通过 RS485 返回反馈。

运行 `scripts/real_test.py` 时遇到：

- 初期通信速率偏低；
- 之后偶发/成批 `FEEDBACK_TIMEOUT`；
- timeout 后常出现大量 `STALE_FEEDBACK`、`EXTRA_FEEDBACK`；
- 表现像反馈被缓存一段时间后成批返回。

## 已修改代码

### STM32 RS485 驱动

文件：

- `Core/Src/base_comm/rs485/rs485_bus.c`
- `Core/Inc/base_comm/rs485/rs485_bus.h`
- `Core/Src/Debug/rs485_loopback_debug.c`

修改：

- RX 改为手动启动 `DMA_CIRCULAR`，通过 `CNDTR` 计算 DMA 写指针并搬运到软件环形缓冲。
- `rs485_bus_write()` 发送前只同步已接收 DMA 数据，不再 `HAL_UART_DMAStop()`、flush RX、重新 `HAL_UARTEx_ReceiveToIdle_DMA()`。
- `rs485_bus_poll()` 增加 UART ORE/FE/NE/PE 错误检查和 DMA 掉线恢复。
- loopback 诊断固件不再按 1ms idle 聚合回显，改为按 `FE EE` 帧头和固定 17 字节帧立即回显。

修复后 loopback 实测：

```text
200Hz / 10s:
SUMMARY sent=2000 unique_rx=2000 missing=0 dup=0 future=0 dropped=0 reads=2007 rx_bytes=34000 max_read=17 max_rx_gap_ms=7.512
LATENCY_MS count=2000 p50=1.829 p95=2.852 p99=2.884 max=3.257
late_gt20ms=0

1000Hz / 10s Python probe:
SUMMARY sent=7576 unique_rx=7576 missing=0 dup=0 future=0 dropped=0 reads=5939 rx_bytes=128792 max_read=51 max_rx_gap_ms=4.027
LATENCY_MS count=7576 p50=0.927 p95=2.937 p99=3.026 max=4.023
late_gt20ms=0
```

loopback 后 GDB 读取 `rs485_bus` 统计：

```text
rx_bytes=162792 tx_bytes=162792 rx_overflow=0 rx_errors=0
tx_errors=0 rx_idle_events=0 rx_dma_events=0 rx_restarts=1
```

正常桥接固件短测：

```bash
./scripts/real_test.py /dev/ttyUSB0 \
  --baud 4000000 \
  --sendrecv \
  --rate-hz 200 \
  --duration 5 \
  --velocity 0 \
  --kd 0 \
  --print-every 100
```

结果：

```text
Done: sent=185 feedback=0 bad_feedback=0 feedback_timeout=185
stale_feedback=0 extra_feedback=0 elapsed=5.152s avg_rate=35.9Hz
```

对应 GDB 计数器：

```text
rs485_bus: rx_bytes=3485 rx_errors=0 tx_errors=0 rx_restarts=1
bridge: rs485_rx_bytes=3485 rs485_commands=205 rs485_ignored_commands=0
bridge: can_control_frames=34 can_feedback_frames=0 can_tx_errors=174
can_bus: rx_frames=0 tx_queued=34 tx_frames=3 tx_overflow=174
can_bus: bus_off=2 protocol_errors=41 tx_error_counter=248
```

判读：RS485 接收和命令解析正常；CAN 发送无法完成并进入错误状态，需查 CAN 侧。

### STM32 FDCAN

文件：

- `Core/Src/fdcan.c`
- `stm32_project.ioc`

修改：

- 启用 FDCAN `AutoRetransmission = ENABLE`。

结论：

- 该改动不是当前 timeout 根因。开启后问题仍存在。

### STM32 协议桥

文件：

- `Core/Src/bridge/motor_protocol_bridge.c`

修改：

- 添加 RS01 CAN type-2 反馈缓存。
- RS485 命令到来时，如果已有同 ID 缓存反馈，则可立即返回缓存反馈，不必每次都等待新的 CAN 反馈。

测试结果：

```text
Done: sent=5384 feedback=5147 bad_feedback=1 feedback_timeout=237
stale_feedback=217 extra_feedback=81 elapsed=32.269s avg_rate=166.8Hz
```

缓存反馈改善了一部分速率，但 timeout/分批反馈仍存在。

### PC 测试脚本

文件：

- `scripts/real_test.py`

修改：

- 尝试自动设置 FTDI `/sys/class/tty/ttyUSB0/device/latency_timer = 1`。
- 使用 `select()` 加 `in_waiting` drain 方式读串口。
- 添加 `--no-configure-low-latency`。

结论：

- 将 `latency_timer` 从 16 改到 1 后，速率明显提升。
- 但在 STM32 链路下仍有成批 timeout。

### 宇树 SDK 示例

文件：

- `doc/unitree_actuator_sdk/example/example_goM8010_6_motor.cpp`

修改：

- 原本示例每次循环打印大量电机状态，无法准确测速。
- 已改为固定时长通信测速程序：
  - 持续发送 GO-M8010-6 速度控制命令；
  - 每秒打印 `sent`、`feedback`、`bad`、`rate`、`feedback_rate`；
  - 结束发送 20 帧零速停止命令。

编译命令：

```bash
cd ~/Stm32Cube/rs485CanTrans/doc/unitree_actuator_sdk
cmake --build build --target example_goM8010_6_motor -j4
```

运行示例：

```bash
cd ~/Stm32Cube/rs485CanTrans/doc/unitree_actuator_sdk/build
sudo ./example_goM8010_6_motor
```

或零速测速：

```bash
sudo ./example_goM8010_6_motor /dev/ttyUSB0 10 0 0 0.01
```

参数：

```text
sudo ./example_goM8010_6_motor [port=/dev/ttyUSB0] [duration_s=20]
                               [output_velocity_rad_s=-6.28]
                               [period_us=0] [kd=0.01]
```

## 关键测试结果

### 1. 宇树官方 USB-RS485 直连宇树电机

用户运行：

```bash
cd ~/Stm32Cube/rs485CanTrans/doc/unitree_actuator_sdk/build
sudo ./example_goM8010_6_motor
```

启动前：

```text
cat /sys/class/tty/ttyUSB0/device/latency_timer
16
```

运行后 SDK 自动把 `latency_timer` 改成了 `1`。例程源码中看不到，是预编译库 `libUnitreeMotorSDK_Linux64.so` 内部串口实现做的。

关键输出：

```text
t=2.001s sent=1760 feedback=1748 bad=12 rate=1000.109Hz feedback_rate=1000.109Hz
...
t=19.017s sent=18776 feedback=18764 bad=12 rate=1000.084Hz feedback_rate=1000.084Hz
Done: sent=19760 sendrecv_ok=19748 feedback=19748 bad_feedback=12
elapsed=20.001s avg_send_rate=987.968Hz avg_feedback_rate=987.368Hz
```

结论：

- 启动初期有 12 次 timeout，可忽略。
- 稳态 `sendRecv` 和反馈都约 `1000Hz`。
- 这个 USB-RS485 模块本身可以支撑至少 `1000Hz`。

### 2. STM32 RS485 loopback 回环测试

当前使用同一个宇树官方 USB-RS485 模块，接 STM32 RS485，STM32 固件应为 `ENABLE_RS485_LOOPBACK_DEBUG=ON`。

测试条件：

```text
latency_timer_before=1
baud=4000000
rate=200Hz
duration=10s
frame=17 bytes, with sequence number
```

结果：

```text
latency_timer_before=1
DRAIN bytes=0 reads=0
latency_timer_after=1
SUMMARY sent=2000 unique_rx=1677 missing=323 dup=761 future=70 dropped=6148 reads=381 rx_bytes=48016 max_read=553 max_rx_gap_ms=155.080
LATENCY_MS count=1677 p50=69.942 p95=146.793 p99=154.032 max=299.991
late_gt20ms=1331
```

结论：

- STM32 loopback 下仍然有明显分批回发。
- `p50` 约 70ms，`p95` 约 147ms，最大收包间隔约 155ms。
- 这与之前 `real_test.py` 中连续 timeout 后成批 stale/extra feedback 的现象一致。

### 3. 更早的 USB-RS485 适配器排查

曾经试过多个非官方或疑似故障 USB-RS485 模块：

- 有的能收到数据，但严重分批回包；
- 有的完全 `rx_bytes=0`；
- A/B 交换和重新接线后仍为 0；
- 后确认至少有一个模块硬件/接线状态异常。

这些模块不再作为主要判断依据。当前可靠判断基于宇树官方 USB-RS485 模块。

## `latency_timer` 观察

FTDI 默认：

```bash
cat /sys/class/tty/ttyUSB0/device/latency_timer
16
```

手动设置：

```bash
echo 1 | sudo tee /sys/class/tty/ttyUSB0/device/latency_timer
```

宇树 SDK 运行后也会自动变成：

```text
1
```

注意：

- USB 设备重新插拔/重新枚举后会恢复 16。
- 对 FTDI 来说，`latency_timer=16` 会引入明显聚合延迟。
- 但当前 STM32 loopback 测试已在 `latency_timer=1` 下仍然出现严重分批回包，所以当前问题不能再归因于 PC 端 FTDI latency。

## 重要命令备忘

### 新增 RS485 raw echo 诊断固件

为排除当前 `rs485_bus_write()` 停/启 RX DMA 和 loopback 1ms idle 判定的影响，已新增一个低开销对照固件：

```bash
cmake -S . -B build/DebugRs485RawEcho \
  -G "Unix Makefiles" \
  -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake \
  -DENABLE_RS485_RAW_ECHO_DEBUG=ON

cmake --build build/DebugRs485RawEcho -j4
./scripts/flash_jlink.sh build/DebugRs485RawEcho/stm32_project.elf
```

该固件只做 USART2 原始 17 字节回显：

- 不经过 `rs485_bus`；
- 不停/启 RX DMA；
- 不走 CAN/bridge；
- 默认按 `FE EE` 帧头重同步，凑满 17 字节后立即回显；
- 诊断计数器保存在 RAM 符号 `rs485_raw_echo_debug_stats`，可用 J-Link/GDB 读取。

PC 侧延迟/分批测试脚本：

```bash
sudo ./scripts/rs485_latency_probe.py /dev/ttyUSB0 \
  --baud 4000000 \
  --rate-hz 200 \
  --duration 10
```

终端 GDB 读取诊断计数器：

```bash
JLinkGDBServerCLExe -select USB -device STM32G431CB -if SWD -speed 4000 -noir -nogui -singlerun

arm-none-eabi-gdb -q build/DebugRs485RawEcho/stm32_project.elf \
  -ex "target remote :2331" \
  -ex "monitor halt" \
  -ex "p rs485_raw_echo_debug_stats" \
  -ex "p/x USART2->ISR" \
  -ex "monitor go" \
  -ex "detach" \
  -ex "quit"
```

判读：

- 如果旧 loopback 慢、raw echo 正常：优先修 `rs485_bus_write()` / DMA stop-start / idle 判定。
- 如果 raw echo 仍然分批或错误计数增加：优先查 USART 波特率误差、DE/收发器、A/B 接线、终端电阻和物理层波形。
- raw echo 的目标验收：`200Hz`、`10s`、`17B`，`missing=0 dup=0 future=0`，无几十毫秒级分批延迟。

当前 raw echo 实测结果：

```text
200Hz / 10s:
SUMMARY sent=2000 unique_rx=2000 missing=0 dup=0 future=0 dropped=0 reads=2000 rx_bytes=34000 max_read=17 max_rx_gap_ms=7.524
LATENCY_MS count=2000 p50=1.867 p95=2.898 p99=2.944 max=3.047
late_gt20ms=0

1000Hz / 10s Python probe:
SUMMARY sent=7517 unique_rx=7517 missing=0 dup=0 future=0 dropped=0 reads=5935 rx_bytes=127789 max_read=40 max_rx_gap_ms=4.566
LATENCY_MS count=7517 p50=1.913 p95=2.961 p99=3.639 max=4.164
late_gt20ms=0
```

GDB 读取 `rs485_raw_echo_debug_stats`：

```text
rx_bytes=161789 tx_bytes=161789 rx_frames=9517 tx_frames=9517
rx_resyncs=0 rx_overrun_errors=0 rx_frame_errors=0 rx_noise_errors=0
rx_parity_errors=0 tx_errors=0
```

结论：同一硬件链路在 raw echo 固件下没有复现旧 loopback 的几十到上百毫秒分批问题，也没有 UART 错误计数。下一步应优先修复 `rs485_bus_write()` 停/启 RX DMA、flush RX FIFO 和 loopback 1ms idle 聚合策略。

检查 FTDI latency：

```bash
cat /sys/class/tty/ttyUSB0/device/latency_timer
```

设置低延迟：

```bash
echo 1 | sudo tee /sys/class/tty/ttyUSB0/device/latency_timer
```

编译宇树 SDK 示例：

```bash
cd ~/Stm32Cube/rs485CanTrans/doc/unitree_actuator_sdk
cmake --build build --target example_goM8010_6_motor -j4
```

运行宇树 SDK 测速：

```bash
cd ~/Stm32Cube/rs485CanTrans/doc/unitree_actuator_sdk/build
sudo ./example_goM8010_6_motor /dev/ttyUSB0 20 -6.28 0 0.01
```

确认当前 STM32 是否为 loopback 固件：

```bash
python3 scripts/rs485_loopback_monitor.py /dev/ttyUSB0 \
  --baud 4000000 \
  --send-hex "FE EE 11 00 00 3D 00 00 00 00 00 00 00 00 05 7B 7B" \
  --timeout 0.01
```

如果收到原样回显，就是 loopback 固件。
