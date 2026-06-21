#include "bridge/can_rs485_frame_bridge.h"

#include "base_comm/can/can_bus.h"
#include "base_comm/rs485/rs485_bus.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#define RS485_READ_CHUNK_SIZE 128U
#define CAN_TO_RS485_BATCH_FRAMES 8U
#define RS485_TX_TIMEOUT_MS 2U

static volatile can_rs485_frame_bridge_stats_t stats;
static uint8_t parser_buffer[CAN_RS485_FRAME_BRIDGE_WIRE_SIZE];
static uint8_t parser_pos;
static uint8_t rs485_read_buffer[RS485_READ_CHUNK_SIZE];
static uint8_t rs485_tx_buffer[CAN_RS485_FRAME_BRIDGE_WIRE_SIZE * CAN_TO_RS485_BATCH_FRAMES];

#if defined(ENABLE_BRIDGE_DIAGNOSTIC_RS485) && (ENABLE_BRIDGE_DIAGNOSTIC_RS485)
static uint32_t last_diag_can_tx_frames;
static uint32_t last_diag_can_tx_completed;
#endif

static uint8_t crc8_update(uint8_t crc, uint8_t byte)
{
    crc ^= byte;

    for (uint8_t bit = 0U; bit < 8U; bit++) {
        if ((crc & 0x80U) != 0U) {
            crc = (uint8_t)((crc << 1U) ^ 0x07U);
        } else {
            crc = (uint8_t)(crc << 1U);
        }
    }

    return crc;
}

static uint8_t crc8_calc(const uint8_t *data, size_t len)
{
    uint8_t crc = 0U;

    for (size_t index = 0U; index < len; index++) {
        crc = crc8_update(crc, data[index]);
    }

    return crc;
}

static void put_u32_le(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)((value >> 8U) & 0xFFU);
    dst[2] = (uint8_t)((value >> 16U) & 0xFFU);
    dst[3] = (uint8_t)((value >> 24U) & 0xFFU);
}

static uint32_t get_u32_le(const uint8_t *src)
{
    return ((uint32_t)src[0]) |
           ((uint32_t)src[1] << 8U) |
           ((uint32_t)src[2] << 16U) |
           ((uint32_t)src[3] << 24U);
}

static bool frame_uses_extended_id(const can_bus_frame_t *frame)
{
    return (frame->flags & CAN_BUS_FRAME_FLAG_EXTENDED_ID) != 0U;
}

static bool encode_wire_frame(const can_bus_frame_t *can_frame, uint8_t *wire_frame)
{
    if ((can_frame == NULL) || (wire_frame == NULL) || (can_frame->len > CAN_BUS_MAX_DATA_SIZE)) {
        return false;
    }

    if (frame_uses_extended_id(can_frame)) {
        if (can_frame->id > 0x1FFFFFFFU) {
            return false;
        }
    } else if (can_frame->id > 0x7FFU) {
        return false;
    }

    memset(wire_frame, 0, CAN_RS485_FRAME_BRIDGE_WIRE_SIZE);
    wire_frame[0] = CAN_RS485_FRAME_BRIDGE_SOF0;
    wire_frame[1] = CAN_RS485_FRAME_BRIDGE_SOF1;
    wire_frame[2] = CAN_RS485_FRAME_BRIDGE_TYPE_CAN_CLASSIC_DATA;
    wire_frame[3] = frame_uses_extended_id(can_frame) ? CAN_RS485_FRAME_BRIDGE_FLAG_EXTENDED_ID : 0U;
    put_u32_le(&wire_frame[4], can_frame->id);
    wire_frame[8] = can_frame->len;

    for (uint8_t index = 0U; index < can_frame->len; index++) {
        wire_frame[9U + index] = can_frame->data[index];
    }

    wire_frame[17] = crc8_calc(wire_frame, CAN_RS485_FRAME_BRIDGE_WIRE_SIZE - 1U);
    return true;
}

#if defined(ENABLE_BRIDGE_DIAGNOSTIC_RS485) && (ENABLE_BRIDGE_DIAGNOSTIC_RS485)
static void put_u16_le(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

static uint16_t counter_low16(uint32_t value)
{
    return (uint16_t)(value & 0xFFFFU);
}

static void emit_diagnostic(uint8_t event_code)
{
    uint8_t wire_frame[CAN_RS485_FRAME_BRIDGE_WIRE_SIZE] = {0};
    const can_bus_stats_t can_stats = can_bus_get_stats();
    const uint8_t flags = ((stats.rs485_crc_errors != 0U) ? 0x01U : 0U) |
                          ((stats.rs485_format_errors != 0U) ? 0x02U : 0U) |
                          ((stats.can_tx_errors != 0U) ? 0x04U : 0U) |
                          ((can_stats.tx_errors != 0U) ? 0x08U : 0U) |
                          ((can_stats.bus_off != 0U) ? 0x10U : 0U);

    wire_frame[0] = CAN_RS485_FRAME_BRIDGE_SOF0;
    wire_frame[1] = CAN_RS485_FRAME_BRIDGE_SOF1;
    wire_frame[2] = CAN_RS485_FRAME_BRIDGE_TYPE_DIAGNOSTIC;
    wire_frame[3] = event_code;
    put_u16_le(&wire_frame[4], counter_low16(stats.rs485_rx_frames));
    put_u16_le(&wire_frame[6], counter_low16(stats.rs485_to_can_frames));
    put_u16_le(&wire_frame[8], counter_low16(stats.can_tx_errors));
    put_u16_le(&wire_frame[10], counter_low16(can_stats.tx_queued));
    put_u16_le(&wire_frame[12], counter_low16(can_stats.tx_frames));
    put_u16_le(&wire_frame[14], counter_low16(can_stats.tx_completed));
    wire_frame[16] = flags;
    wire_frame[17] = crc8_calc(wire_frame, CAN_RS485_FRAME_BRIDGE_WIRE_SIZE - 1U);

    (void)rs485_bus_write(wire_frame, sizeof(wire_frame), RS485_TX_TIMEOUT_MS);
}

static void emit_can_progress_diagnostics(void)
{
    const can_bus_stats_t can_stats = can_bus_get_stats();

    if (can_stats.tx_frames != last_diag_can_tx_frames) {
        last_diag_can_tx_frames = can_stats.tx_frames;
        emit_diagnostic(CAN_RS485_FRAME_BRIDGE_DIAG_CAN_TX_SUBMITTED);
    }

    if (can_stats.tx_completed != last_diag_can_tx_completed) {
        last_diag_can_tx_completed = can_stats.tx_completed;
        emit_diagnostic(CAN_RS485_FRAME_BRIDGE_DIAG_CAN_TX_COMPLETED);
    }
}
#else
static void emit_diagnostic(uint8_t event_code)
{
    (void)event_code;
}

static void emit_can_progress_diagnostics(void)
{
}
#endif

static bool decode_wire_frame(const uint8_t *wire_frame, can_bus_frame_t *can_frame)
{
    if ((wire_frame == NULL) || (can_frame == NULL)) {
        return false;
    }

    if ((wire_frame[0] != CAN_RS485_FRAME_BRIDGE_SOF0) ||
        (wire_frame[1] != CAN_RS485_FRAME_BRIDGE_SOF1)) {
        return false;
    }

    if (crc8_calc(wire_frame, CAN_RS485_FRAME_BRIDGE_WIRE_SIZE - 1U) != wire_frame[17]) {
        stats.rs485_crc_errors++;
        emit_diagnostic(CAN_RS485_FRAME_BRIDGE_DIAG_BAD_CRC);
        return false;
    }

    if ((wire_frame[2] != CAN_RS485_FRAME_BRIDGE_TYPE_CAN_CLASSIC_DATA) ||
        ((wire_frame[3] & ~CAN_RS485_FRAME_BRIDGE_FLAG_EXTENDED_ID) != 0U) ||
        (wire_frame[8] > CAN_BUS_MAX_DATA_SIZE)) {
        stats.rs485_format_errors++;
        emit_diagnostic(CAN_RS485_FRAME_BRIDGE_DIAG_BAD_FORMAT);
        return false;
    }

    memset(can_frame, 0, sizeof(*can_frame));
    can_frame->id = get_u32_le(&wire_frame[4]);
    can_frame->len = wire_frame[8];
    can_frame->flags = (wire_frame[3] & CAN_RS485_FRAME_BRIDGE_FLAG_EXTENDED_ID) != 0U
                         ? CAN_BUS_FRAME_FLAG_EXTENDED_ID
                         : 0U;

    if (frame_uses_extended_id(can_frame)) {
        if (can_frame->id > 0x1FFFFFFFU) {
            stats.rs485_format_errors++;
            emit_diagnostic(CAN_RS485_FRAME_BRIDGE_DIAG_BAD_FORMAT);
            return false;
        }
    } else if (can_frame->id > 0x7FFU) {
        stats.rs485_format_errors++;
        emit_diagnostic(CAN_RS485_FRAME_BRIDGE_DIAG_BAD_FORMAT);
        return false;
    }

    for (uint8_t index = 0U; index < can_frame->len; index++) {
        can_frame->data[index] = wire_frame[9U + index];
    }

    return true;
}

static void process_wire_frame(const uint8_t *wire_frame)
{
    can_bus_frame_t can_frame;

    stats.rs485_rx_frames++;

    if (!decode_wire_frame(wire_frame, &can_frame)) {
        return;
    }

    if (!can_bus_write(&can_frame)) {
        stats.can_tx_errors++;
        emit_diagnostic(CAN_RS485_FRAME_BRIDGE_DIAG_CAN_QUEUE_FAILED);
        return;
    }

    stats.rs485_to_can_frames++;
    emit_diagnostic(CAN_RS485_FRAME_BRIDGE_DIAG_RS485_TO_CAN_QUEUED);
}

static void parser_consume(uint8_t byte)
{
    if (parser_pos == 0U) {
        if (byte == CAN_RS485_FRAME_BRIDGE_SOF0) {
            parser_buffer[parser_pos++] = byte;
        }
        return;
    }

    if (parser_pos == 1U) {
        if (byte == CAN_RS485_FRAME_BRIDGE_SOF1) {
            parser_buffer[parser_pos++] = byte;
        } else {
            if (byte == CAN_RS485_FRAME_BRIDGE_SOF0) {
                parser_buffer[0] = byte;
                parser_pos = 1U;
            } else {
                parser_pos = 0U;
            }
        }
        return;
    }

    parser_buffer[parser_pos++] = byte;

    if (parser_pos >= CAN_RS485_FRAME_BRIDGE_WIRE_SIZE) {
        process_wire_frame(parser_buffer);
        parser_pos = 0U;
    }
}

static void forward_rs485_to_can(void)
{
    const size_t read_len = rs485_bus_read(rs485_read_buffer, sizeof(rs485_read_buffer));

    stats.rs485_rx_bytes += (uint32_t)read_len;

    for (size_t index = 0U; index < read_len; index++) {
        parser_consume(rs485_read_buffer[index]);
    }
}

static void forward_can_to_rs485(void)
{
    size_t tx_len = 0U;
    can_bus_frame_t can_frame;

    while ((tx_len + CAN_RS485_FRAME_BRIDGE_WIRE_SIZE) <= sizeof(rs485_tx_buffer)) {
        if (!can_bus_read(&can_frame)) {
            break;
        }

        if (!encode_wire_frame(&can_frame, &rs485_tx_buffer[tx_len])) {
            continue;
        }

        tx_len += CAN_RS485_FRAME_BRIDGE_WIRE_SIZE;
        stats.can_to_rs485_frames++;
    }

    if (tx_len == 0U) {
        return;
    }

    if (!rs485_bus_write(rs485_tx_buffer, tx_len, RS485_TX_TIMEOUT_MS)) {
        stats.rs485_tx_errors++;
    }
}

void can_rs485_frame_bridge_init(void)
{
    memset((void *)&stats, 0, sizeof(stats));
    parser_pos = 0U;
#if defined(ENABLE_BRIDGE_DIAGNOSTIC_RS485) && (ENABLE_BRIDGE_DIAGNOSTIC_RS485)
    last_diag_can_tx_frames = 0U;
    last_diag_can_tx_completed = 0U;
#endif
}

void can_rs485_frame_bridge_poll(void)
{
    forward_rs485_to_can();
    forward_can_to_rs485();
    emit_can_progress_diagnostics();
}

can_rs485_frame_bridge_stats_t can_rs485_frame_bridge_get_stats(void)
{
    can_rs485_frame_bridge_stats_t snapshot;
    const uint32_t primask = __get_PRIMASK();

    __disable_irq();
    snapshot = stats;
    if (primask == 0U) {
        __enable_irq();
    }

    return snapshot;
}
