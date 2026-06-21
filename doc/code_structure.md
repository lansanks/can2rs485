# Code Structure Guide

本文档定义本工程后续代码组织方式。新的 Codex 会话在写代码前应先阅读本文件，并尽量遵循这里的目录、职责和依赖边界。

## 基本原则

本工程是 STM32 上的 RS485-CAN 电机协议转换模块。代码应按功能分层，避免把底层通信、协议解析、桥接映射和安全逻辑全部写进 `main.c`。

`Core/Src` 和 `Core/Inc` 目录结构保持一致，也就是每个源码模块在 `Core/Src/...` 下有对应 `.c` 文件，在 `Core/Inc/...` 下有对应 `.h` 文件。

CubeMX 生成文件尽量只保留初始化职责。业务代码应放到下面定义的目录中。

## 目标目录结构

```text
Core/
  Inc/
    base_comm/
      can/
      rs485/
    protocol/
      unitree_rs485/
      rs01_can/
    bridge/
    safety/
    rs01_lib/

  Src/
    base_comm/
      can/
      rs485/
    protocol/
      unitree_rs485/
      rs01_can/
    bridge/
    safety/
    rs01_lib/
```

说明：

- `base_comm` 用于放置 CAN 和 RS485 底层通信封装。
- `protocol` 用于放置两种电机协议的解析、打包和单位换算。
- `bridge` 用于放置 RS485 命令到 CAN 命令、CAN 反馈到 RS485 反馈的桥接逻辑。
- `safety` 用于放置限幅、超时、故障处理和安全停机逻辑。
- `rs01_lib` 预留给后续移植 RS01 电机官方或第三方 STM32 驱动库。

## 命名风格

本工程统一使用 C 工程中较常见的 `lower_snake_case` 风格。

约定：

- 目录名：小写下划线，例如 `base_comm`、`rs01_lib`。
- 文件名：小写下划线，例如 `can_bus.c`、`unitree_rs485_protocol.c`。
- 函数名：小写下划线，例如 `motor_bridge_init()`。
- 变量名：小写下划线，例如 `virtual_motor_id`。
- 结构体类型：小写下划线加 `_t` 后缀，例如 `motor_command_t`。
- 枚举类型：小写下划线加 `_t` 后缀，例如 `bridge_state_t`。
- 宏：大写下划线，例如 `APP_MODE_BRIDGE`。
- CubeMX/HAL 自动生成的命名保持原样，不强行改写。

## 模块职责

### `base_comm/can`

CAN/FDCAN 底层通信封装。

职责：

- 启动 FDCAN 外设。
- 配置 CAN 标准帧/扩展帧过滤器。
- 提供 CAN 发送接口。
- 提供 CAN 接收缓存、轮询或回调接口。
- 维护 CAN 错误统计，例如 bus-off、error passive、tx fail、rx overflow。

不负责：

- 不解析具体电机协议。
- 不做 RS01 命令字段打包。
- 不做控制策略。

建议文件：

```text
Core/Inc/base_comm/can/can_bus.h
Core/Src/base_comm/can/can_bus.c
```

### `base_comm/rs485`

RS485/UART 底层通信封装。

职责：

- 启动 USART2 RS485 通信。
- 管理 RX 缓冲区。
- 提供字节流读取接口。
- 提供 RS485 发送接口。
- 后续可切换为 DMA circular + IDLE 或中断接收。

不负责：

- 不解析 Unitree RS485 电机协议。
- 不计算协议 CRC。
- 不决定是否需要回复某个电机 ID。

建议文件：

```text
Core/Inc/base_comm/rs485/rs485_bus.h
Core/Src/base_comm/rs485/rs485_bus.c
```

### `protocol/unitree_rs485`

RS485 电机协议解析与打包。

职责：

- 解析 RS485 主机侧 17 字节控制帧。
- 生成 RS485 电机侧 16 字节反馈帧。
- 校验和生成 CRC16_CCITT。
- 完成协议整数值与物理单位之间的换算。
- 识别电机 ID、广播 ID、运行模式、控制参数。

不负责：

- 不直接调用 HAL UART 发送接收。
- 不直接发送 CAN。
- 不保存系统级安全状态。

建议文件：

```text
Core/Inc/protocol/unitree_rs485/unitree_rs485_protocol.h
Core/Src/protocol/unitree_rs485/unitree_rs485_protocol.c
```

### `protocol/rs01_can`

RS01 CAN 电机协议解析与打包。

职责：

- 打包 RS01 CAN 控制帧。
- 解析 RS01 CAN 反馈帧。
- 支持私有协议优先，后续可扩展 MIT 或 CANopen。
- 处理 RS01 CAN 扩展帧 ID 字段。
- 完成 CAN 协议整数值与物理单位之间的换算。

不负责：

- 不直接操作 FDCAN HAL。
- 不直接解析 RS485 字节流。
- 不做安全限幅，限幅应放在 `safety` 或 `bridge` 中统一处理。

建议文件：

```text
Core/Inc/protocol/rs01_can/rs01_can_protocol.h
Core/Src/protocol/rs01_can/rs01_can_protocol.c
```

### `bridge`

协议桥接和业务主逻辑。

职责：

- 维护虚拟 RS485 电机 ID 和 CAN 电机 ID 的映射。
- 接收已经解析好的 RS485 命令。
- 调用安全模块进行限幅和状态判断。
- 将 RS485 命令转换为 RS01 CAN 命令。
- 将 RS01 CAN 反馈缓存转换为 RS485 反馈。
- 管理桥接状态机，例如未使能、等待命令、运行、超时、故障停机。

不负责：

- 不直接解析裸 UART 字节。
- 不直接拼协议字节细节。
- 不在这里写大量 HAL 外设细节。

建议文件：

```text
Core/Inc/bridge/motor_bridge.h
Core/Src/bridge/motor_bridge.c
```

### `safety`

安全策略。

职责：

- 命令限幅，例如位置、速度、力矩、电流、Kp、Kd。
- 通信超时检测。
- CAN 电机故障状态判断。
- 安全停机策略，例如零力矩、disable、stop frame。
- 提供统一安全状态给 `bridge` 使用。

不负责：

- 不解析协议。
- 不直接操作 HAL。
- 不持有复杂通信缓冲区。

建议文件：

```text
Core/Inc/safety/safety.h
Core/Src/safety/safety.c
```

### `rs01_lib`

RS01 电机库移植目录。

职责：

- 后续移植 RS01 电机的 STM32 驱动库或官方示例代码。
- 保留原库相对独立，减少对移植代码的侵入式修改。
- 如果需要适配本工程，应优先在 `protocol/rs01_can` 或 `bridge` 中写薄封装，而不是大改库源码。

建议：

- 不让 `main.c` 直接依赖 `rs01_lib`。
- 不让 RS485 协议层依赖 `rs01_lib`。
- 如果库里已有 CAN 打包逻辑，可由 `protocol/rs01_can` 进行适配或转发。

## 推荐依赖方向

依赖关系应尽量保持单向：

```text
main.c
  -> app or bridge
      -> safety
      -> protocol/unitree_rs485
      -> protocol/rs01_can
      -> base_comm/rs485
      -> base_comm/can
      -> rs01_lib, optional
```

协议层不应依赖底层通信层：

```text
protocol/*  不直接调用 HAL_UART 或 HAL_FDCAN
```

底层通信层不应依赖协议层：

```text
base_comm/*  不包含 Unitree 或 RS01 协议字段定义
```

桥接层是主要组合点：

```text
bridge  可以同时使用 base_comm、protocol 和 safety
```

## 统一数据结构建议

为了减少协议之间的直接耦合，建议使用内部统一命令和反馈结构。实际字段可按需求调整。

```c
typedef struct {
    uint8_t id;
    uint8_t mode;
    float pos_rad;
    float vel_rad_s;
    float torque_nm;
    float kp;
    float kd;
    uint32_t stamp_ms;
    bool broadcast;
} motor_command_t;

typedef struct {
    uint8_t id;
    float pos_rad;
    float vel_rad_s;
    float torque_nm;
    float temp_c;
    uint32_t fault;
    uint32_t stamp_ms;
    bool valid;
} motor_feedback_t;
```

如果结构体被多个模块共享，可放在：

```text
Core/Inc/bridge/motor_types.h
```

或者后续建立：

```text
Core/Inc/common/motor_types.h
```

但在没有必要前，暂不新增过多公共目录。

## `main.c` 约定

`main.c` 应尽量保持简单。

推荐形式：

```c
int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_FDCAN1_Init();
    MX_USART2_UART_Init();

    app_init();

    while (1) {
        app_poll();
    }
}
```

如果暂时不建立 `app` 模块，也可以由 `bridge` 暴露类似接口：

```c
motor_bridge_init();
motor_bridge_poll();
```

## 开发阶段建议

建议按阶段编写测试入口，不要一次性写完整桥接：

1. RS485 接收/回环测试。
2. CAN loopback 测试。
3. CAN normal mode 外部收发测试。
4. RS01 电机独立控制测试。
5. RS485 协议只读解析。
6. RS485 到 CAN 单向控制。
7. CAN 反馈到 RS485 反馈闭环。

阶段性测试代码可以放在：

```text
Core/Inc/bridge/test_modes.h
Core/Src/bridge/test_modes.c
```

也可以通过编译宏选择：

```c
#define APP_MODE_RS485_RX_TEST
#define APP_MODE_CAN_LOOPBACK
#define APP_MODE_CAN_MOTOR_TEST
#define APP_MODE_RS485_SNIFFER
#define APP_MODE_BRIDGE
```

## 后续 Codex 写代码时的要求

1. 新增业务代码时优先放入本文件定义的目录。
2. 不把协议解析和 HAL 通信操作混在同一个文件里。
3. 不在 `main.c` 中堆积复杂业务逻辑。
4. 修改 CubeMX 生成文件时，尽量使用 `USER CODE` 区域。
5. 如果新增目录或打破本结构，需要先说明原因并更新本文档。
