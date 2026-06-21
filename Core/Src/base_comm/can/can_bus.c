#include "base_comm/can/can_bus.h"

#include <string.h>

#ifndef ENABLE_CAN_TX_COMPLETE_DEBUG
#define ENABLE_CAN_TX_COMPLETE_DEBUG 0
#endif

static FDCAN_HandleTypeDef *can_fdcan;
static can_bus_frame_t rx_queue[CAN_BUS_RX_QUEUE_SIZE];
static can_bus_frame_t tx_queue[CAN_BUS_TX_QUEUE_SIZE];
static volatile uint8_t rx_head;
static volatile uint8_t rx_tail;
static volatile uint8_t tx_head;
static volatile uint8_t tx_tail;
static volatile bool can_started;
static volatile bool bus_off_latched;
static volatile can_bus_stats_t stats;

static uint32_t critical_enter(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void critical_exit(uint32_t primask)
{
    if (primask == 0U) {
        __enable_irq();
    }
}

static uint8_t next_rx_index(uint8_t index)
{
    return (uint8_t)((index + 1U) % CAN_BUS_RX_QUEUE_SIZE);
}

static uint8_t next_tx_index(uint8_t index)
{
    return (uint8_t)((index + 1U) % CAN_BUS_TX_QUEUE_SIZE);
}

static bool frame_uses_extended_id(const can_bus_frame_t *frame)
{
    return (frame->flags & CAN_BUS_FRAME_FLAG_EXTENDED_ID) != 0U;
}

static bool validate_frame(const can_bus_frame_t *frame)
{
    if ((frame == NULL) || (frame->len > CAN_BUS_MAX_DATA_SIZE)) {
        return false;
    }

    if (frame_uses_extended_id(frame)) {
        return frame->id <= 0x1FFFFFFFU;
    }

    return frame->id <= 0x7FFU;
}

static uint8_t fdcan_dlc_to_len(uint32_t dlc)
{
    switch (dlc) {
    case FDCAN_DLC_BYTES_0:
        return 0U;
    case FDCAN_DLC_BYTES_1:
        return 1U;
    case FDCAN_DLC_BYTES_2:
        return 2U;
    case FDCAN_DLC_BYTES_3:
        return 3U;
    case FDCAN_DLC_BYTES_4:
        return 4U;
    case FDCAN_DLC_BYTES_5:
        return 5U;
    case FDCAN_DLC_BYTES_6:
        return 6U;
    case FDCAN_DLC_BYTES_7:
        return 7U;
    case FDCAN_DLC_BYTES_8:
        return 8U;
    default:
        stats.rx_truncated++;
        return CAN_BUS_MAX_DATA_SIZE;
    }
}

static uint32_t len_to_fdcan_dlc(uint8_t len)
{
    static const uint32_t dlc_table[CAN_BUS_MAX_DATA_SIZE + 1U] = {
        FDCAN_DLC_BYTES_0,
        FDCAN_DLC_BYTES_1,
        FDCAN_DLC_BYTES_2,
        FDCAN_DLC_BYTES_3,
        FDCAN_DLC_BYTES_4,
        FDCAN_DLC_BYTES_5,
        FDCAN_DLC_BYTES_6,
        FDCAN_DLC_BYTES_7,
        FDCAN_DLC_BYTES_8,
    };

    return dlc_table[len];
}

static void push_rx_frame(const can_bus_frame_t *frame)
{
    const uint8_t next_head = next_rx_index(rx_head);

    if (next_head == rx_tail) {
        stats.rx_overflow++;
        return;
    }

    rx_queue[rx_head] = *frame;
    rx_head = next_head;
    stats.rx_frames++;
    stats.last_rx_tick = HAL_GetTick();
}

static void drain_rx_fifo(void)
{
    while ((can_fdcan != NULL) &&
           (HAL_FDCAN_GetRxFifoFillLevel(can_fdcan, FDCAN_RX_FIFO0) > 0U)) {
        FDCAN_RxHeaderTypeDef rx_header;
        uint8_t rx_payload[64];

        if (HAL_FDCAN_GetRxMessage(can_fdcan, FDCAN_RX_FIFO0, &rx_header, rx_payload) != HAL_OK) {
            stats.rx_errors++;
            stats.last_error_code = HAL_FDCAN_GetError(can_fdcan);
            break;
        }

        if (rx_header.RxFrameType != FDCAN_DATA_FRAME) {
            continue;
        }

        can_bus_frame_t frame = {0};
        frame.id = rx_header.Identifier;
        frame.len = fdcan_dlc_to_len(rx_header.DataLength);
        frame.flags = (rx_header.IdType == FDCAN_EXTENDED_ID) ? CAN_BUS_FRAME_FLAG_EXTENDED_ID : 0U;

        for (uint8_t index = 0U; index < frame.len; index++) {
            frame.data[index] = rx_payload[index];
        }

        push_rx_frame(&frame);
    }
}

static bool peek_tx_frame(can_bus_frame_t *frame)
{
    bool available = false;
    const uint32_t primask = critical_enter();

    if (tx_tail != tx_head) {
        *frame = tx_queue[tx_tail];
        available = true;
    }

    critical_exit(primask);
    return available;
}

static void pop_tx_frame(void)
{
    const uint32_t primask = critical_enter();

    if (tx_tail != tx_head) {
        tx_tail = next_tx_index(tx_tail);
    }

    critical_exit(primask);
}

static void service_tx_fifo(void)
{
    if ((can_fdcan == NULL) || !can_started || bus_off_latched) {
        return;
    }

    while (HAL_FDCAN_GetTxFifoFreeLevel(can_fdcan) > 0U) {
        can_bus_frame_t frame;

        if (!peek_tx_frame(&frame)) {
            break;
        }

        FDCAN_TxHeaderTypeDef tx_header = {0};
        tx_header.Identifier = frame.id;
        tx_header.IdType = frame_uses_extended_id(&frame) ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
        tx_header.TxFrameType = FDCAN_DATA_FRAME;
        tx_header.DataLength = len_to_fdcan_dlc(frame.len);
        tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
        tx_header.BitRateSwitch = FDCAN_BRS_OFF;
        tx_header.FDFormat = FDCAN_CLASSIC_CAN;
        tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
        tx_header.MessageMarker = 0U;

        if (HAL_FDCAN_AddMessageToTxFifoQ(can_fdcan, &tx_header, frame.data) != HAL_OK) {
            stats.tx_errors++;
            stats.last_error_code = HAL_FDCAN_GetError(can_fdcan);
            break;
        }

        pop_tx_frame();
        stats.tx_frames++;
        stats.last_tx_tick = HAL_GetTick();
    }
}

static void update_protocol_status(void)
{
    FDCAN_ProtocolStatusTypeDef protocol_status;
    FDCAN_ErrorCountersTypeDef error_counters;

    if (can_fdcan == NULL) {
        return;
    }

    if (HAL_FDCAN_GetErrorCounters(can_fdcan, &error_counters) == HAL_OK) {
        stats.tx_error_counter = error_counters.TxErrorCnt;
        stats.rx_error_counter = error_counters.RxErrorCnt;
    }

    if (HAL_FDCAN_GetProtocolStatus(can_fdcan, &protocol_status) != HAL_OK) {
        return;
    }

    if ((protocol_status.LastErrorCode != FDCAN_PROTOCOL_ERROR_NONE) &&
        (protocol_status.LastErrorCode != FDCAN_PROTOCOL_ERROR_NO_CHANGE)) {
        stats.protocol_errors++;
    }

    if (protocol_status.BusOff != 0U) {
        if (!bus_off_latched) {
            stats.bus_off++;
            bus_off_latched = true;
        }
        return;
    }

    bus_off_latched = false;
}

bool can_bus_init(FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan == NULL) {
        return false;
    }

    const uint32_t primask = critical_enter();
    can_fdcan = hfdcan;
    rx_head = 0U;
    rx_tail = 0U;
    tx_head = 0U;
    tx_tail = 0U;
    can_started = false;
    bus_off_latched = false;
    memset((void *)&stats, 0, sizeof(stats));
    critical_exit(primask);

    if (HAL_FDCAN_ConfigGlobalFilter(hfdcan,
                                     FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK) {
        stats.last_error_code = HAL_FDCAN_GetError(hfdcan);
        return false;
    }

    uint32_t active_its = FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                          FDCAN_IT_RX_FIFO0_FULL |
                          FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
                          FDCAN_IT_BUS_OFF |
                          FDCAN_IT_ERROR_WARNING |
                          FDCAN_IT_ERROR_PASSIVE |
                          FDCAN_IT_ARB_PROTOCOL_ERROR |
                          FDCAN_IT_DATA_PROTOCOL_ERROR |
                          FDCAN_IT_ERROR_LOGGING_OVERFLOW;
    const uint32_t line0_groups = FDCAN_IT_GROUP_RX_FIFO0 |
                                  FDCAN_IT_GROUP_SMSG |
                                  FDCAN_IT_GROUP_PROTOCOL_ERROR |
                                  FDCAN_IT_GROUP_BIT_LINE_ERROR;
    uint32_t tx_buffers = 0U;

#if ENABLE_CAN_TX_COMPLETE_DEBUG
    active_its |= FDCAN_IT_TX_COMPLETE;
    tx_buffers = FDCAN_TX_BUFFER0 | FDCAN_TX_BUFFER1 | FDCAN_TX_BUFFER2;
#endif

    if (HAL_FDCAN_ConfigInterruptLines(hfdcan, line0_groups, FDCAN_INTERRUPT_LINE0) != HAL_OK) {
        stats.last_error_code = HAL_FDCAN_GetError(hfdcan);
        return false;
    }

    if (HAL_FDCAN_ActivateNotification(hfdcan, active_its, tx_buffers) != HAL_OK) {
        stats.last_error_code = HAL_FDCAN_GetError(hfdcan);
        return false;
    }

    HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);

    if (HAL_FDCAN_Start(hfdcan) != HAL_OK) {
        stats.last_error_code = HAL_FDCAN_GetError(hfdcan);
        return false;
    }

    can_started = true;
    return true;
}

void can_bus_poll(void)
{
    if ((can_fdcan == NULL) || !can_started) {
        return;
    }

    drain_rx_fifo();
    service_tx_fifo();
    update_protocol_status();
}

bool can_bus_read(can_bus_frame_t *frame)
{
    bool available = false;

    if (frame == NULL) {
        return false;
    }

    const uint32_t primask = critical_enter();

    if (rx_tail != rx_head) {
        *frame = rx_queue[rx_tail];
        rx_tail = next_rx_index(rx_tail);
        available = true;
    }

    critical_exit(primask);
    return available;
}

bool can_bus_write(const can_bus_frame_t *frame)
{
    if (!validate_frame(frame)) {
        return false;
    }

    const uint32_t primask = critical_enter();
    const uint8_t next_head = next_tx_index(tx_head);

    if (next_head == tx_tail) {
        stats.tx_overflow++;
        critical_exit(primask);
        return false;
    }

    tx_queue[tx_head] = *frame;
    tx_head = next_head;
    stats.tx_queued++;
    critical_exit(primask);
    return true;
}

can_bus_stats_t can_bus_get_stats(void)
{
    can_bus_stats_t snapshot;
    const uint32_t primask = critical_enter();

    snapshot = stats;

    critical_exit(primask);
    return snapshot;
}

void can_bus_irq_handler(void)
{
    if (can_fdcan != NULL) {
        HAL_FDCAN_IRQHandler(can_fdcan);
    }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if (hfdcan != can_fdcan) {
        return;
    }

    if ((RxFifo0ITs & FDCAN_FLAG_RX_FIFO0_FULL) != 0U) {
        stats.rx_fifo_full++;
    }

    if ((RxFifo0ITs & FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST) != 0U) {
        stats.rx_fifo_lost++;
    }

    drain_rx_fifo();
}

void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan == can_fdcan) {
        stats.last_error_code = HAL_FDCAN_GetError(hfdcan);
        stats.protocol_errors++;
    }
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    if (hfdcan != can_fdcan) {
        return;
    }

    stats.last_error_code = ErrorStatusITs;
    stats.protocol_errors++;

    if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0U) {
        stats.bus_off++;
        bus_off_latched = true;
    }
}

void HAL_FDCAN_TxBufferCompleteCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t BufferIndexes)
{
    if (hfdcan != can_fdcan) {
        return;
    }

    if ((BufferIndexes & FDCAN_TX_BUFFER0) != 0U) {
        stats.tx_completed++;
    }
    if ((BufferIndexes & FDCAN_TX_BUFFER1) != 0U) {
        stats.tx_completed++;
    }
    if ((BufferIndexes & FDCAN_TX_BUFFER2) != 0U) {
        stats.tx_completed++;
    }
}
