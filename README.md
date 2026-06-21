# RS485-CAN 电机协议转发板

本项目是一个基于 STM32 的 RS485 到 CAN 电机协议转发固件。
> 将一个rs01电机伪装成宇树go m8010 6电机 或者修改protocol中的协议解析方式，能适配更多相同语意结构的电机，将其伪装成宇树电机

转发板在上位机或原控制器看来是一个宇树 GO-M8010-6 RS485 电机；
实际内部会把 GO-M8010-6 风格的 RS485 控制帧转换成 RS01 电机的 CAN
控制帧，再把 RS01 的 CAN 反馈转换回 GO-M8010-6 风格的 RS485 反馈。

## 当前状态

- MCU：STM32G431
- RS485 侧：USART2，4 Mbps，兼容 GO-M8010-6 的 17 字节命令帧 / 16 字节反馈帧
- CAN 侧：FDCAN1，Classic CAN 2.0，1 Mbps，RS01 私有协议
- 默认 ID 映射：RS485 电机 ID 直接映射到 RS01 CAN ID
- 已验证链路：宇树 SDK `sendRecv()` -> STM32 转发板 -> RS01 CAN 电机 -> RS485 反馈
- 已验证速率：使用宇树 C++ SDK 示例可稳定约 1000 Hz `sendRecv`，测试中无坏反馈
## 代码
Core中是主要代码，doc里面有两个电机库以及开发过程中与ai交互的说明文件，inf是板子的原理图和电机的资料，scripts是一些常用测试脚本

主要关注core和scripts
## 硬件连接

典型连接方式：

```text
PC / 上位控制器
  -> USB-RS485 或 RS485 主机
  -> STM32 转发板
  -> CAN 收发器
  -> RS01 电机
```

RS485 使用 4 Mbps 8N1。CAN 使用 1 Mbps Classic CAN。测试电机运动前，
需要确认 CANH/CANL、终端电阻、电机供电和共地都正确。

建议最终使用时让 STM32 转发板和 RS01 电机使用同一供电域。如果只给 RS01
电机断电重启，而 STM32 不重启，STM32 可能仍然保留之前的 RS01 启动状态；
此时需要发送 STOP 命令或重启 STM32 后再控制。

## 编译和刷写

Debug 固件：

```bash
cmake --build build/DebugMake -j4
./scripts/flash_jlink.sh build/DebugMake/stm32_project.elf
```

Release 固件：

```bash
cmake -S . -B build/ReleaseMake \
  -G "Unix Makefiles" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake

cmake --build build/ReleaseMake -j4
./scripts/flash_jlink.sh build/ReleaseMake/stm32_project.elf
```

## 使用宇树 C++ SDK 控制

PC 侧可以直接使用宇树官方 SDK。电机类型使用 `MotorType::GO_M8010_6`，
转发板会在内部完成到 RS01 CAN 协议的转换。

注意：如果希望直接按 RS01 / 输出端单位控制，不要再乘 GO-M8010-6 的减速比。
速度命令直接填写目标输出端速度即可。

推荐的低速测试命令：

```text
motor_id = 1
mode     = FOC
q        = 0
dq       = 1.0 rad/s
tau      = 0
kp       = 0
kd       = 1.0
```

已修改好的 C++ 示例：

```bash
cd doc/unitree_actuator_sdk/build
sudo ./example_goM8010_6_motor /dev/ttyUSB0 20 1.0 0 1.0 1
```

参数顺序：

```text
port duration_s velocity_rad_s period_us kd motor_id
```

## 使用宇树 Python SDK 控制

宇树 Python wrapper 也可以使用。核心设置如下：

```python
cmd.motorType = MotorType.GO_M8010_6
data.motorType = MotorType.GO_M8010_6
cmd.id = 1
cmd.mode = queryMotorMode(MotorType.GO_M8010_6, MotorMode.FOC)
cmd.q = 0.0
cmd.dq = 1.0
cmd.kp = 0.0
cmd.kd = 1.0
cmd.tau = 0.0
serial.sendRecv(cmd, data)
```


## 安全注意事项

- 不要用广播 ID 15 做 `sendRecv`；广播帧不会返回反馈。
- 如果上位机程序退出时没有发送 STOP，电机可能继续执行最后一条命令。
- 当前固件还没有最终版的命令超时自动停机逻辑。
- 实际应用代码应在退出、异常和通信中断时主动发送 STOP/BRAKE。
- 如果 RS01 和 STM32 同源断电重启，可以规避“电机单独重启但 STM32 仍记住旧启动状态”的问题。

## 常用测试脚本

```bash
./scripts/real_test.py /dev/ttyUSB0 --sendrecv --rs485-id 1 --velocity 1.0 --kd 1.0
./scripts/limit_test.py /dev/ttyUSB0 --duration 20 --rs485-id 1
```

`limit_test.py` 会在收到反馈后立刻发送下一条命令，用于测量当前链路的一问一答上限。
