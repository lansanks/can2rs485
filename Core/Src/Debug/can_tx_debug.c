#include "Debug/can_tx_debug.h"

#if defined(ENABLE_CAN_TX_DEBUG) && (ENABLE_CAN_TX_DEBUG)

#include "base_comm/can/can_bus.h"
#include "fdcan.h"
#include "main.h"

#define CAN_TX_DEBUG_INTERVAL_MS 10U
#define CAN_TX_DEBUG_ID 0x123U

static uint32_t next_tx_tick;
static uint8_t sequence;

void can_tx_debug_init(void)
{
    (void)can_bus_init(&hfdcan1);
    next_tx_tick = HAL_GetTick();
    sequence = 0U;
}

void can_tx_debug_poll(void)
{
    can_bus_poll();

    const uint32_t now = HAL_GetTick();
    if ((int32_t)(now - next_tx_tick) < 0) {
        return;
    }

    can_bus_frame_t frame = {
        .id = CAN_TX_DEBUG_ID,
        .len = 8U,
        .flags = 0U,
        .data = {0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U, 0x77U, 0x00U},
    };
    frame.data[7] = sequence++;

    (void)can_bus_write(&frame);
    can_bus_poll();
    next_tx_tick = now + CAN_TX_DEBUG_INTERVAL_MS;
}

#else

void can_tx_debug_init(void)
{
}

void can_tx_debug_poll(void)
{
}

#endif
