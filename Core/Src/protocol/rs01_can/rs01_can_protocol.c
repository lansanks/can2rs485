#include "protocol/rs01_can/rs01_can_protocol.h"

#include <string.h>

#define RS01_POS_MIN_RAD      (-12.57f)
#define RS01_POS_MAX_RAD      (12.57f)
#define RS01_VEL_MIN_RAD_S    (-44.0f)
#define RS01_VEL_MAX_RAD_S    (44.0f)
#define RS01_TORQUE_MIN_NM    (-17.0f)
#define RS01_TORQUE_MAX_NM    (17.0f)
#define RS01_KP_MIN           (0.0f)
#define RS01_KP_MAX           (500.0f)
#define RS01_KD_MIN           (0.0f)
#define RS01_KD_MAX           (5.0f)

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

static uint16_t round_to_u16(float value)
{
    if (value <= 0.0f) {
        return 0U;
    }
    if (value >= 65535.0f) {
        return 65535U;
    }
    return (uint16_t)(value + 0.5f);
}

static uint16_t float_to_uint16_range(float value, float min_value, float max_value)
{
    const float clipped = clamp_float(value, min_value, max_value);
    const float span = max_value - min_value;

    if (span <= 0.0f) {
        return 0U;
    }

    return round_to_u16(((clipped - min_value) * 65535.0f) / span);
}

static float uint16_to_float_range(uint16_t raw, float min_value, float max_value)
{
    const float span = max_value - min_value;
    return (((float)raw) * span / 65535.0f) + min_value;
}

static uint16_t get_u16_be(const uint8_t *src)
{
    return (uint16_t)(((uint16_t)src[0] << 8U) | (uint16_t)src[1]);
}

static void put_u16_be(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)((value >> 8U) & 0xFFU);
    dst[1] = (uint8_t)(value & 0xFFU);
}

static void put_u16_le(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

static uint32_t make_private_id(uint8_t type, uint16_t data, uint8_t target_id)
{
    return (((uint32_t)type & 0x1FU) << 24U) |
           (((uint32_t)data & 0xFFFFU) << 8U) |
           ((uint32_t)target_id);
}

static uint16_t get_private_data(const can_bus_frame_t *frame)
{
    return (uint16_t)((frame->id >> 8U) & 0xFFFFU);
}

static bool is_valid_private_frame(const can_bus_frame_t *frame)
{
    if ((frame == NULL) || (frame->len != RS01_CAN_PRIVATE_DLC)) {
        return false;
    }

    if ((frame->flags & CAN_BUS_FRAME_FLAG_EXTENDED_ID) == 0U) {
        return false;
    }

    return frame->id <= 0x1FFFFFFFU;
}

uint8_t rs01_can_get_type(const can_bus_frame_t *frame)
{
    if (frame == NULL) {
        return 0xFFU;
    }

    return (uint8_t)((frame->id >> 24U) & 0x1FU);
}

uint8_t rs01_can_get_target_id(const can_bus_frame_t *frame)
{
    if (frame == NULL) {
        return 0xFFU;
    }

    return (uint8_t)(frame->id & 0xFFU);
}

bool rs01_can_encode_enable(uint8_t motor_id, uint8_t master_id, can_bus_frame_t *frame)
{
    if (frame == NULL) {
        return false;
    }

    memset(frame, 0, sizeof(*frame));
    frame->id = make_private_id(RS01_CAN_TYPE_ENABLE, master_id, motor_id);
    frame->len = RS01_CAN_PRIVATE_DLC;
    frame->flags = CAN_BUS_FRAME_FLAG_EXTENDED_ID;
    return true;
}

bool rs01_can_encode_stop(uint8_t motor_id,
                          uint8_t master_id,
                          bool clear_fault,
                          can_bus_frame_t *frame)
{
    if (frame == NULL) {
        return false;
    }

    memset(frame, 0, sizeof(*frame));
    frame->id = make_private_id(RS01_CAN_TYPE_STOP, master_id, motor_id);
    frame->len = RS01_CAN_PRIVATE_DLC;
    frame->flags = CAN_BUS_FRAME_FLAG_EXTENDED_ID;
    frame->data[0] = clear_fault ? 1U : 0U;
    return true;
}

bool rs01_can_encode_write_param_u8(uint8_t motor_id,
                                    uint8_t master_id,
                                    uint16_t param_index,
                                    uint8_t value,
                                    can_bus_frame_t *frame)
{
    if (frame == NULL) {
        return false;
    }

    memset(frame, 0, sizeof(*frame));
    frame->id = make_private_id(RS01_CAN_TYPE_SET_SINGLE_PARAMETER, master_id, motor_id);
    frame->len = RS01_CAN_PRIVATE_DLC;
    frame->flags = CAN_BUS_FRAME_FLAG_EXTENDED_ID;
    put_u16_le(&frame->data[0], param_index);
    frame->data[4] = value;
    return true;
}

bool rs01_can_encode_motion_control(uint8_t motor_id,
                                    const motor_command_t *command,
                                    can_bus_frame_t *frame)
{
    if ((command == NULL) || (frame == NULL)) {
        return false;
    }

    const uint16_t torque_raw = float_to_uint16_range(command->torque_nm,
                                                      RS01_TORQUE_MIN_NM,
                                                      RS01_TORQUE_MAX_NM);

    memset(frame, 0, sizeof(*frame));
    frame->id = make_private_id(RS01_CAN_TYPE_MOTION_CONTROL, torque_raw, motor_id);
    frame->len = RS01_CAN_PRIVATE_DLC;
    frame->flags = CAN_BUS_FRAME_FLAG_EXTENDED_ID;

    put_u16_be(&frame->data[0], float_to_uint16_range(command->position_rad,
                                                       RS01_POS_MIN_RAD,
                                                       RS01_POS_MAX_RAD));
    put_u16_be(&frame->data[2], float_to_uint16_range(command->velocity_rad_s,
                                                       RS01_VEL_MIN_RAD_S,
                                                       RS01_VEL_MAX_RAD_S));
    put_u16_be(&frame->data[4], float_to_uint16_range(command->kp,
                                                       RS01_KP_MIN,
                                                       RS01_KP_MAX));
    put_u16_be(&frame->data[6], float_to_uint16_range(command->kd,
                                                       RS01_KD_MIN,
                                                       RS01_KD_MAX));

    return true;
}

bool rs01_can_decode_feedback(const can_bus_frame_t *frame,
                              uint8_t expected_master_id,
                              motor_feedback_t *feedback)
{
    if (!is_valid_private_frame(frame) || (feedback == NULL)) {
        return false;
    }

    if ((rs01_can_get_type(frame) != RS01_CAN_TYPE_FEEDBACK) ||
        (rs01_can_get_target_id(frame) != expected_master_id)) {
        return false;
    }

    const uint16_t data = get_private_data(frame);
    const uint8_t motor_id = (uint8_t)(data & 0xFFU);
    const uint32_t fault = (uint32_t)((data >> 8U) & 0x3FU);
    const uint8_t mode_state = (uint8_t)((data >> 14U) & 0x03U);
    const uint16_t temp_raw = get_u16_be(&frame->data[6]);

    memset(feedback, 0, sizeof(*feedback));
    feedback->id = motor_id;
    feedback->mode = mode_state;
    feedback->position_rad = uint16_to_float_range(get_u16_be(&frame->data[0]),
                                                   RS01_POS_MIN_RAD,
                                                   RS01_POS_MAX_RAD);
    feedback->velocity_rad_s = uint16_to_float_range(get_u16_be(&frame->data[2]),
                                                     RS01_VEL_MIN_RAD_S,
                                                     RS01_VEL_MAX_RAD_S);
    feedback->torque_nm = uint16_to_float_range(get_u16_be(&frame->data[4]),
                                                RS01_TORQUE_MIN_NM,
                                                RS01_TORQUE_MAX_NM);
    feedback->temperature_c = ((float)temp_raw) / 10.0f;
    feedback->fault = fault;
    feedback->valid = true;

    return true;
}
