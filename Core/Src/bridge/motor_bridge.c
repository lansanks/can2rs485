#include "bridge/motor_bridge.h"

#if defined(ENABLE_RS485_LOOPBACK_DEBUG) && (ENABLE_RS485_LOOPBACK_DEBUG)
#include "Debug/rs485_loopback_debug.h"
#endif
#if defined(ENABLE_RS485_RAW_ECHO_DEBUG) && (ENABLE_RS485_RAW_ECHO_DEBUG)
#include "Debug/rs485_raw_echo_debug.h"
#endif
#if defined(ENABLE_CAN_TX_DEBUG) && (ENABLE_CAN_TX_DEBUG)
#include "Debug/can_tx_debug.h"
#endif
#include "base_comm/can/can_bus.h"
#include "base_comm/rs485/rs485_bus.h"
#include "bridge/motor_protocol_bridge.h"
#include "fdcan.h"
#include "usart.h"

void motor_bridge_init(void)
{
#if defined(ENABLE_CAN_TX_DEBUG) && (ENABLE_CAN_TX_DEBUG)
    can_tx_debug_init();
#elif defined(ENABLE_RS485_RAW_ECHO_DEBUG) && (ENABLE_RS485_RAW_ECHO_DEBUG)
    rs485_raw_echo_debug_init();
#else
    (void)rs485_bus_init(&huart2);
#if defined(ENABLE_RS485_LOOPBACK_DEBUG) && (ENABLE_RS485_LOOPBACK_DEBUG)
#else
    (void)can_bus_init(&hfdcan1);
    motor_protocol_bridge_init();
#endif
#endif
}

void motor_bridge_poll(void)
{
#if defined(ENABLE_CAN_TX_DEBUG) && (ENABLE_CAN_TX_DEBUG)
    can_tx_debug_poll();
#elif defined(ENABLE_RS485_RAW_ECHO_DEBUG) && (ENABLE_RS485_RAW_ECHO_DEBUG)
    rs485_raw_echo_debug_poll();
#else
    rs485_bus_poll();
#if defined(ENABLE_RS485_LOOPBACK_DEBUG) && (ENABLE_RS485_LOOPBACK_DEBUG)
    rs485_loopback_debug_poll();
#else
    can_bus_poll();
    motor_protocol_bridge_poll();
    can_bus_poll();
#endif
#endif
}
