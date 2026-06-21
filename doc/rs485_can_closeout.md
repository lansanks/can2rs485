# RS485-CAN 问题收口记录

本文记录本轮 RS485-CAN bridge 调试的收口结果：改了什么、怎么验证、最终达到什么状态。

## 1. 问题背景

目标链路：

```text
PC USB-RS485
  -> STM32 USART2 RS485
  -> STM32 FDCAN1
  -> RS01 电机
  -> STM32 FDCAN1
  -> STM32 USART2 RS485
  -> PC
```

原始问题表现：

- `scripts/real_test.py --sendrecv` 会出现 `FEEDBACK_TIMEOUT`。
- timeout 后经常出现成批 `STALE_FEEDBACK` / `EXTRA_FEEDBACK`。
- STM32 RS485 loopback 下也有几十到一百多毫秒的分批回包。
- USB-RS485 模块直连宇树 GO-M8010-6 电机时能稳定接近 `1000Hz`，说明 PC 端串口模块不是主要瓶颈。

## 2. 代码收口

### RS485 驱动

主要文件：

- `Core/Src/base_comm/rs485/rs485_bus.c`
- `Core/Inc/base_comm/rs485/rs485_bus.h`

关键改动：

- RX 改成手动 `DMA_CIRCULAR`。
- 通过 DMA `CNDTR` 计算写指针，将 DMA 缓冲数据同步到软件环形缓冲。
- `rs485_bus_write()` 发送时不再停止 RX DMA。
- 移除发送路径里的 `HAL_UART_DMAStop()` / flush RX / 重新 `HAL_UARTEx_ReceiveToIdle_DMA()` 这一套停启流程。
- `rs485_bus_poll()` 增加 UART `ORE/FE/NE/PE` 错误检测和 DMA 掉线恢复。

核心结论：旧实现的问题在于半双工发送时频繁停启 RX DMA 和 flush RX，导致接收窗口和 HAL UART DMA 状态不稳定，最终表现为分批回包和延迟堆积。

### Loopback 诊断固件

主要文件：

- `Core/Src/Debug/rs485_loopback_debug.c`

关键改动：

- 不再用 1ms idle 聚合后回显。
- 改成按 `FE EE` 帧头同步，凑满固定 `17B` 后立即回显。
- 修掉回显失败后 `echo_len` 可能停在满缓冲长度的边界隐患。

### Raw Echo 诊断固件和测试脚本

新增/使用：

- `Core/Src/Debug/rs485_raw_echo_debug.c`
- `Core/Inc/Debug/rs485_raw_echo_debug.h`
- `scripts/rs485_latency_probe.py`

用途：

- 绕过 `rs485_bus` 和 bridge 逻辑，只测 USART2 原始 17 字节回显。
- 用于确认硬件链路、USB-RS485、DE 方向控制和 4Mbps 串口本身没有问题。

## 3. 实验验证

### 3.1 USB-RS485 直连电机

宇树官方 USB-RS485 模块直连 GO-M8010-6 电机，SDK `sendRecv` 可稳定接近 `1000Hz`。

结论：

- USB-RS485 模块不是当前分批回包的根因。
- PC 端 FTDI `latency_timer=1` 后串口链路可用。

### 3.2 修复前 STM32 Loopback

条件：

```text
baud=4000000
rate=200Hz
duration=10s
frame=17B
```

修复前典型结果：

```text
SUMMARY sent=2000 unique_rx=1677 missing=323 dup=761 future=70 dropped=6148
LATENCY_MS p50=69.942 p95=146.793 p99=154.032 max=299.991
late_gt20ms=1331
```

结论：

- STM32 RS485 软件路径存在严重分批回包。
- 问题不在 PC 端，也不在 USB-RS485 模块。

### 3.3 Raw Echo 对照

Raw echo 固件绕过 `rs485_bus` 后：

```text
200Hz / 10s:
sent=2000 unique_rx=2000 missing=0 dup=0 future=0 dropped=0
p50=1.867ms p95=2.898ms p99=2.944ms max=3.047ms
late_gt20ms=0

1000Hz / 10s Python probe:
sent=7517 unique_rx=7517 missing=0 dup=0 future=0 dropped=0
p50=1.913ms p95=2.961ms p99=3.639ms max=4.164ms
late_gt20ms=0
```

GDB 计数器：

```text
rx_bytes=161789 tx_bytes=161789 rx_frames=9517 tx_frames=9517
rx_resyncs=0 rx_overrun_errors=0 rx_frame_errors=0
rx_noise_errors=0 rx_parity_errors=0 tx_errors=0
```

结论：

- 物理链路和 USART2 原始收发正常。
- 根因收敛到 `rs485_bus` 停启 RX DMA 和旧 loopback idle 聚合策略。

### 3.4 修复后 STM32 Loopback

修复后结果：

```text
200Hz / 10s:
SUMMARY sent=2000 unique_rx=2000 missing=0 dup=0 future=0 dropped=0
LATENCY_MS p50=1.829 p95=2.852 p99=2.884 max=3.257
late_gt20ms=0

1000Hz / 10s Python probe:
SUMMARY sent=7576 unique_rx=7576 missing=0 dup=0 future=0 dropped=0
LATENCY_MS p50=0.927 p95=2.937 p99=3.026 max=4.023
late_gt20ms=0
```

GDB 计数器：

```text
rx_bytes=162792 tx_bytes=162792 rx_overflow=0 rx_errors=0
tx_errors=0 rx_idle_events=0 rx_dma_events=0 rx_restarts=1
```

结论：

- RS485 分批回包问题已修复。
- 修复后没有丢帧、重复帧、未来帧或 UART 错误。

### 3.5 CAN 未供电时的桥接测试

当 CAN 侧未接电机/未供电时，`real_test.py --sendrecv` 无反馈。

GDB 计数器显示：

```text
rs485_bus: rx_bytes=3485 rx_errors=0 tx_errors=0 rx_restarts=1
bridge: rs485_rx_bytes=3485 rs485_commands=205 rs485_ignored_commands=0
bridge: can_control_frames=34 can_feedback_frames=0 can_tx_errors=174
can_bus: rx_frames=0 tx_queued=34 tx_frames=3 tx_overflow=174
can_bus: bus_off=2 protocol_errors=41 tx_error_counter=248
```

结论：

- RS485 命令已经进入 STM32 并被正确解析。
- 无反馈来自 CAN 侧无 ACK / 无电机 / 未供电，不是 RS485 问题。

### 3.6 CAN 接电机供电后的真实测试

接上 RS01 电机并供电后，真实 `sendrecv` 测试结果：

```text
Done: sent=6522 feedback=6522 bad_feedback=0 feedback_timeout=0
stale_feedback=0 extra_feedback=0 motor_fault=0
elapsed=20.065s avg_rate=325.0Hz

bad_feedback_total=0
dropped_rx_bytes=0
feedback_timeout=0
stale_feedback=0
extra_feedback=0
motor_fault_0_normal=6522
```

结论：

- RS485-CAN-RS485 闭环已经打通。
- 没有 timeout、坏帧、stale feedback、extra feedback 或电机 fault。
- 当前 `--sendrecv` 一问一答模式下实际稳定速率约 `300Hz+`。

## 4. 最终成果

本轮收口后的状态：

- RS485 分批回包问题已修复。
- STM32 loopback 在 `200Hz/10s` 下零丢帧，最大延迟约 `3.3ms`。
- Python probe 近 `1000Hz` 压测下零丢帧，最大延迟约 `4ms`。
- 正常 bridge 固件已经刷回板子：`build/DebugMake/stm32_project.elf`。
- 接上 CAN 电机供电后，真实 RS485-CAN-RS485 闭环无 timeout，反馈数量与发送数量一致。
- 当前真实闭环测试稳定在约 `325Hz`，这是目前 Python `sendrecv` 测试脚本和完整链路一问一答延迟下的实际表现，不是消息损失。
- 后续对接宇树官方 SDK 时，已确认 GO-M8010-6 CRC 应使用官方 reflected CRC-CCITT 变体：poly `0x8408`、init `0`、little-endian；旧的非反射 `0x1021` 算法只能和早期自写 Python 脚本互通，不能被官方 SDK `sendRecv` 接受。

## 5. 后续可选优化

当前功能已经可用。若后续要继续提速，可按收益优先级做：

1. 优化 `scripts/real_test.py --sendrecv` 节拍逻辑，增加“收到反馈后立即发送下一帧”的极限模式。
2. 减少 Python/pyserial 的 flush、select、打印开销。
3. 在 STM32 侧进一步测量 RS485 RX、CAN TX、CAN RX、RS485 TX 各阶段耗时。
4. 如果目标必须接近 `1000Hz` 闭环，再考虑协议层是否允许异步发送命令、缓存最新反馈，而不是严格一问一答。

当前结论：RS485 侧问题已经收口，系统已经进入可用状态。
