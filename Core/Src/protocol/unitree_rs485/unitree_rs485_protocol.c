#include "protocol/unitree_rs485/unitree_rs485_protocol.h"

#include <string.h>

#define UNITREE_TWO_PI 6.2831853071795864769f

static uint16_t get_u16_le(const uint8_t *src)
{
    return (uint16_t)(((uint16_t)src[0]) | ((uint16_t)src[1] << 8U));
}

static int16_t get_i16_le(const uint8_t *src)
{
    return (int16_t)get_u16_le(src);
}

static int32_t get_i32_le(const uint8_t *src)
{
    return (int32_t)(((uint32_t)src[0]) |
                     ((uint32_t)src[1] << 8U) |
                     ((uint32_t)src[2] << 16U) |
                     ((uint32_t)src[3] << 24U));
}

static void put_u16_le(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

static void put_i16_le(uint8_t *dst, int16_t value)
{
    put_u16_le(dst, (uint16_t)value);
}

static void put_i32_le(uint8_t *dst, int32_t value)
{
    const uint32_t raw = (uint32_t)value;
    dst[0] = (uint8_t)(raw & 0xFFU);
    dst[1] = (uint8_t)((raw >> 8U) & 0xFFU);
    dst[2] = (uint8_t)((raw >> 16U) & 0xFFU);
    dst[3] = (uint8_t)((raw >> 24U) & 0xFFU);
}

static float clamp_float(float value, float min_value, float max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

static int32_t round_to_i32(float value)
{
    if (value >= 0.0f) {
        return (int32_t)(value + 0.5f);
    }
    return (int32_t)(value - 0.5f);
}

static int16_t float_to_i16_scaled(float value, float scale)
{
    const int32_t raw = round_to_i32(value * scale);

    if (raw > 32767) {
        return 32767;
    }
    if (raw < -32768) {
        return -32768;
    }
    return (int16_t)raw;
}

uint16_t unitree_rs485_crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0U;

    if (data == NULL) {
        return 0U;
    }

    for (size_t index = 0U; index < len; index++) {
        crc ^= data[index];
        for (uint8_t bit = 0U; bit < 8U; bit++) {
            if ((crc & 0x0001U) != 0U) {
                crc = (uint16_t)((crc >> 1U) ^ 0x8408U);
            } else {
                crc = (uint16_t)(crc >> 1U);
            }
        }
    }

    return crc;
}

void unitree_rs485_parser_init(unitree_rs485_parser_t *parser)
{
    if (parser == NULL) {
        return;
    }

    memset(parser, 0, sizeof(*parser));
}

bool unitree_rs485_decode_command(const uint8_t *frame, size_t len, motor_command_t *command)
{
    if ((frame == NULL) || (command == NULL) || (len != UNITREE_RS485_COMMAND_SIZE)) {
        return false;
    }

    if ((frame[0] != UNITREE_RS485_COMMAND_HEAD0) ||
        (frame[1] != UNITREE_RS485_COMMAND_HEAD1)) {
        return false;
    }

    const uint16_t received_crc = get_u16_le(&frame[15]);
    const uint16_t calculated_crc = unitree_rs485_crc16_ccitt(frame, 15U);

    if (received_crc != calculated_crc) {
        return false;
    }

    memset(command, 0, sizeof(*command));
    command->id = frame[2] & 0x0FU;
    command->mode = (frame[2] >> 4U) & 0x07U;
    command->torque_nm = ((float)get_i16_le(&frame[3])) / 256.0f;
    command->velocity_rad_s = (((float)get_i16_le(&frame[5])) / 256.0f) * UNITREE_TWO_PI;
    command->position_rad = (((float)get_i32_le(&frame[7])) / 32768.0f) * UNITREE_TWO_PI;
    command->kp = ((float)get_u16_le(&frame[11])) / 1280.0f;
    command->kd = ((float)get_u16_le(&frame[13])) / 1280.0f;
    command->broadcast = command->id == UNITREE_RS485_BROADCAST_ID;

    return true;
}

bool unitree_rs485_parser_feed(unitree_rs485_parser_t *parser,
                               uint8_t byte,
                               motor_command_t *command)
{
    if ((parser == NULL) || (command == NULL)) {
        return false;
    }

    parser->stats.rx_bytes++;

    if (parser->pos == 0U) {
        if (byte == UNITREE_RS485_COMMAND_HEAD0) {
            parser->buffer[parser->pos++] = byte;
        }
        return false;
    }

    if (parser->pos == 1U) {
        if (byte == UNITREE_RS485_COMMAND_HEAD1) {
            parser->buffer[parser->pos++] = byte;
        } else if (byte == UNITREE_RS485_COMMAND_HEAD0) {
            parser->buffer[0] = byte;
            parser->pos = 1U;
        } else {
            parser->pos = 0U;
        }
        return false;
    }

    parser->buffer[parser->pos++] = byte;
    if (parser->pos < UNITREE_RS485_COMMAND_SIZE) {
        return false;
    }

    parser->stats.rx_frames++;
    parser->pos = 0U;

    if (!unitree_rs485_decode_command(parser->buffer, UNITREE_RS485_COMMAND_SIZE, command)) {
        if (unitree_rs485_crc16_ccitt(parser->buffer, 15U) != get_u16_le(&parser->buffer[15])) {
            parser->stats.crc_errors++;
        } else {
            parser->stats.format_errors++;
        }
        return false;
    }

    parser->stats.decoded_commands++;
    return true;
}

bool unitree_rs485_encode_feedback(const motor_feedback_t *feedback, uint8_t *frame, size_t len)
{
    if ((feedback == NULL) || (frame == NULL) || (len < UNITREE_RS485_FEEDBACK_SIZE)) {
        return false;
    }

    memset(frame, 0, UNITREE_RS485_FEEDBACK_SIZE);
    frame[0] = UNITREE_RS485_FEEDBACK_HEAD0;
    frame[1] = UNITREE_RS485_FEEDBACK_HEAD1;
    frame[2] = (uint8_t)((feedback->id & 0x0FU) | ((feedback->mode & 0x07U) << 4U));

    put_i16_le(&frame[3], float_to_i16_scaled(feedback->torque_nm, 256.0f));
    put_i16_le(&frame[5], float_to_i16_scaled(feedback->velocity_rad_s / UNITREE_TWO_PI, 256.0f));
    put_i32_le(&frame[7], round_to_i32((feedback->position_rad / UNITREE_TWO_PI) * 32768.0f));

    const float temp_c = clamp_float(feedback->temperature_c, -128.0f, 127.0f);
    frame[11] = (uint8_t)((int8_t)round_to_i32(temp_c));

    const uint16_t force_raw = 0U;
    const uint8_t motor_error = (uint8_t)(feedback->fault & 0x07U);
    frame[12] = (uint8_t)((motor_error & 0x07U) | ((force_raw & 0x1FU) << 3U));
    frame[13] = (uint8_t)((force_raw >> 5U) & 0x7FU);

    put_u16_le(&frame[14], unitree_rs485_crc16_ccitt(frame, 14U));
    return true;
}
