#include "bridge/motor_protocol_bridge.h"

#include "base_comm/can/can_bus.h"
#include "base_comm/rs485/rs485_bus.h"
#include "main.h"
#include "protocol/rs01_can/rs01_can_protocol.h"
#include "protocol/unitree_rs485/unitree_rs485_protocol.h"

#include <stdbool.h>
#include <string.h>

#define MOTOR_PROTOCOL_BRIDGE_RS485_READ_CHUNK_SIZE 128U
#define MOTOR_PROTOCOL_BRIDGE_RS485_TX_TIMEOUT_MS   2U
#define MOTOR_PROTOCOL_BRIDGE_FEEDBACK_CACHE_SIZE   16U
#define MOTOR_PROTOCOL_BRIDGE_STARTUP_STATE_SIZE    16U
#define MOTOR_PROTOCOL_BRIDGE_STARTUP_RETRY_MS      300U

#ifndef MOTOR_BRIDGE_RS485_VIRTUAL_ID
#define MOTOR_BRIDGE_RS485_VIRTUAL_ID 0U
#endif

#ifndef MOTOR_BRIDGE_ACCEPT_ALL_RS485_IDS
#define MOTOR_BRIDGE_ACCEPT_ALL_RS485_IDS 1
#endif

#ifndef MOTOR_BRIDGE_RS01_CAN_ID
#define MOTOR_BRIDGE_RS01_CAN_ID 1U
#endif

#ifndef MOTOR_BRIDGE_RS01_CAN_ID_FOLLOWS_RS485
#define MOTOR_BRIDGE_RS01_CAN_ID_FOLLOWS_RS485 1
#endif

#ifndef MOTOR_BRIDGE_RS01_MASTER_ID
#define MOTOR_BRIDGE_RS01_MASTER_ID RS01_CAN_DEFAULT_MASTER_ID
#endif

static unitree_rs485_parser_t rs485_parser;
static uint8_t rs485_read_buffer[MOTOR_PROTOCOL_BRIDGE_RS485_READ_CHUNK_SIZE];
static volatile motor_protocol_bridge_stats_t stats;
static bool rs01_motion_startup_confirmed[MOTOR_PROTOCOL_BRIDGE_STARTUP_STATE_SIZE];
static bool rs01_motion_startup_attempted[MOTOR_PROTOCOL_BRIDGE_STARTUP_STATE_SIZE];
static uint32_t rs01_last_startup_attempt_ms[MOTOR_PROTOCOL_BRIDGE_STARTUP_STATE_SIZE];
static bool pending_rs485_response;
static uint8_t pending_rs485_response_id;
static uint8_t pending_rs485_response_mode;
static uint8_t pending_rs01_feedback_id;

typedef struct {
    bool valid;
    motor_feedback_t feedback;
} feedback_cache_entry_t;

static feedback_cache_entry_t feedback_cache[MOTOR_PROTOCOL_BRIDGE_FEEDBACK_CACHE_SIZE];
static uint8_t feedback_cache_replace_index;

static void complete_or_arm_rs485_response(const motor_command_t *command, uint8_t rs01_target_id);
static void complete_or_clear_rs485_response(const motor_command_t *command,
                                             uint8_t rs01_target_id,
                                             bool can_queued);

static bool command_targets_bridge(const motor_command_t *command)
{
    if (command == NULL) {
        return false;
    }

    if (command->broadcast) {
        return true;
    }

#if MOTOR_BRIDGE_ACCEPT_ALL_RS485_IDS
    return command->id <= 14U;
#else
    return command->id == (uint8_t)MOTOR_BRIDGE_RS485_VIRTUAL_ID;
#endif
}

static uint8_t rs01_target_id_for_command(const motor_command_t *command)
{
#if MOTOR_BRIDGE_RS01_CAN_ID_FOLLOWS_RS485
    return command->broadcast ? (uint8_t)MOTOR_BRIDGE_RS01_CAN_ID : command->id;
#else
    (void)command;
    return (uint8_t)MOTOR_BRIDGE_RS01_CAN_ID;
#endif
}

static bool can_feedback_matches_target(uint8_t can_id)
{
#if MOTOR_BRIDGE_RS01_CAN_ID_FOLLOWS_RS485
    return can_id <= 14U;
#else
    return can_id == (uint8_t)MOTOR_BRIDGE_RS01_CAN_ID;
#endif
}

static uint32_t map_rs01_fault_to_unitree_error(uint32_t rs01_fault)
{
    if (rs01_fault == 0U) {
        return 0U;
    }
    if ((rs01_fault & RS01_CAN_FAULT_OVERTEMP) != 0U) {
        return 1U;
    }
    if ((rs01_fault & (RS01_CAN_FAULT_PHASE_CURRENT | RS01_CAN_FAULT_OVERLOAD)) != 0U) {
        return 2U;
    }
    if ((rs01_fault & RS01_CAN_FAULT_UNDERVOLTAGE) != 0U) {
        return 3U;
    }
    if ((rs01_fault & (RS01_CAN_FAULT_ENCODER | RS01_CAN_FAULT_UNCALIBRATED)) != 0U) {
        return 4U;
    }
    return 1U;
}

static bool queue_can_frame(const can_bus_frame_t *frame)
{
    if (!can_bus_write(frame)) {
        stats.can_tx_errors++;
        return false;
    }

    stats.can_control_frames++;
    return true;
}

static void clear_pending_rs485_response(void)
{
    pending_rs485_response = false;
}

static bool rs01_startup_state_index(uint8_t rs01_target_id, uint8_t *index)
{
    if ((index == NULL) || (rs01_target_id >= MOTOR_PROTOCOL_BRIDGE_STARTUP_STATE_SIZE)) {
        return false;
    }

    *index = rs01_target_id;
    return true;
}

static bool rs01_motion_startup_is_confirmed(uint8_t rs01_target_id)
{
    uint8_t index;

    if (!rs01_startup_state_index(rs01_target_id, &index)) {
        return false;
    }

    return rs01_motion_startup_confirmed[index];
}

static void set_rs01_motion_startup_confirmed(uint8_t rs01_target_id, bool confirmed)
{
    uint8_t index;

    if (!rs01_startup_state_index(rs01_target_id, &index)) {
        return;
    }

    rs01_motion_startup_confirmed[index] = confirmed;
}

static bool rs01_motion_startup_retry_due(uint8_t rs01_target_id, uint32_t now_ms)
{
    uint8_t index;

    if (!rs01_startup_state_index(rs01_target_id, &index)) {
        return false;
    }

    if (!rs01_motion_startup_attempted[index]) {
        return true;
    }

    return (uint32_t)(now_ms - rs01_last_startup_attempt_ms[index]) >=
           (uint32_t)MOTOR_PROTOCOL_BRIDGE_STARTUP_RETRY_MS;
}

static void record_rs01_motion_startup_attempt(uint8_t rs01_target_id, uint32_t now_ms)
{
    uint8_t index;

    if (!rs01_startup_state_index(rs01_target_id, &index)) {
        return;
    }

    rs01_motion_startup_attempted[index] = true;
    rs01_last_startup_attempt_ms[index] = now_ms;
}

static void clear_rs01_motion_startup_state(uint8_t rs01_target_id)
{
    uint8_t index;

    if (!rs01_startup_state_index(rs01_target_id, &index)) {
        return;
    }

    rs01_motion_startup_confirmed[index] = false;
    rs01_motion_startup_attempted[index] = false;
    rs01_last_startup_attempt_ms[index] = 0U;
}

static bool rs01_feedback_confirms_startup(const motor_feedback_t *feedback)
{
    if (feedback == NULL) {
        return false;
    }

    return (feedback->fault != 0U) || (feedback->mode == RS01_CAN_MODE_STATE_MOTOR);
}

static void cache_rs01_feedback(const motor_feedback_t *feedback)
{
    if (feedback == NULL) {
        return;
    }

    for (uint8_t index = 0U; index < MOTOR_PROTOCOL_BRIDGE_FEEDBACK_CACHE_SIZE; index++) {
        if (feedback_cache[index].valid && (feedback_cache[index].feedback.id == feedback->id)) {
            feedback_cache[index].feedback = *feedback;
            return;
        }
    }

    for (uint8_t index = 0U; index < MOTOR_PROTOCOL_BRIDGE_FEEDBACK_CACHE_SIZE; index++) {
        if (!feedback_cache[index].valid) {
            feedback_cache[index].valid = true;
            feedback_cache[index].feedback = *feedback;
            return;
        }
    }

    feedback_cache[feedback_cache_replace_index].valid = true;
    feedback_cache[feedback_cache_replace_index].feedback = *feedback;
    feedback_cache_replace_index =
        (uint8_t)((feedback_cache_replace_index + 1U) % MOTOR_PROTOCOL_BRIDGE_FEEDBACK_CACHE_SIZE);
}

static bool get_cached_rs01_feedback(uint8_t rs01_target_id, motor_feedback_t *feedback)
{
    if (feedback == NULL) {
        return false;
    }

    for (uint8_t index = 0U; index < MOTOR_PROTOCOL_BRIDGE_FEEDBACK_CACHE_SIZE; index++) {
        if (feedback_cache[index].valid && (feedback_cache[index].feedback.id == rs01_target_id)) {
            *feedback = feedback_cache[index].feedback;
            return true;
        }
    }

    return false;
}

static void arm_pending_rs485_response(const motor_command_t *command, uint8_t rs01_target_id)
{
    if ((command == NULL) || command->broadcast) {
        clear_pending_rs485_response();
        return;
    }

    if (pending_rs485_response) {
        stats.rs485_pending_overwritten++;
    }

    pending_rs485_response = true;
    pending_rs485_response_id = command->id;
    pending_rs485_response_mode = command->mode;
    pending_rs01_feedback_id = rs01_target_id;
}

static bool queue_rs01_motion_startup(uint8_t rs01_target_id)
{
    can_bus_frame_t frame;
    motor_command_t zero_command = {0};
    const uint8_t master_id = (uint8_t)MOTOR_BRIDGE_RS01_MASTER_ID;

    if (!rs01_can_encode_stop(rs01_target_id, master_id, false, &frame) ||
        !queue_can_frame(&frame)) {
        return false;
    }

    if (!rs01_can_encode_write_param_u8(rs01_target_id,
                                        master_id,
                                        RS01_CAN_PARAM_RUN_MODE,
                                        RS01_CAN_RUN_MODE_MOTION,
                                        &frame) ||
        !queue_can_frame(&frame)) {
        return false;
    }

    if (!rs01_can_encode_enable(rs01_target_id, master_id, &frame) ||
        !queue_can_frame(&frame)) {
        return false;
    }

    zero_command.mode = UNITREE_RS485_MODE_FOC;
    if (!rs01_can_encode_motion_control(rs01_target_id, &zero_command, &frame) ||
        !queue_can_frame(&frame)) {
        return false;
    }

    return true;
}

static void forward_command_to_can(const motor_command_t *command)
{
    can_bus_frame_t frame;
    const uint8_t rs01_target_id = rs01_target_id_for_command(command);

    if (command->mode == UNITREE_RS485_MODE_STOP) {
        if (rs01_can_encode_stop(rs01_target_id,
                                 (uint8_t)MOTOR_BRIDGE_RS01_MASTER_ID,
                                 false,
                                 &frame)) {
            complete_or_clear_rs485_response(command, rs01_target_id, queue_can_frame(&frame));
        } else {
            clear_pending_rs485_response();
        }
        clear_rs01_motion_startup_state(rs01_target_id);
        return;
    }

    if (command->mode != UNITREE_RS485_MODE_FOC) {
        clear_pending_rs485_response();
        stats.rs485_ignored_commands++;
        return;
    }

    if (!rs01_motion_startup_is_confirmed(rs01_target_id)) {
        const uint32_t now_ms = HAL_GetTick();
        if (rs01_motion_startup_retry_due(rs01_target_id, now_ms)) {
            record_rs01_motion_startup_attempt(rs01_target_id, now_ms);
            if (queue_rs01_motion_startup(rs01_target_id)) {
                arm_pending_rs485_response(command, rs01_target_id);
            } else {
                clear_pending_rs485_response();
            }
        } else {
            arm_pending_rs485_response(command, rs01_target_id);
        }
        return;
    }

    if (rs01_can_encode_motion_control(rs01_target_id, command, &frame)) {
        complete_or_clear_rs485_response(command, rs01_target_id, queue_can_frame(&frame));
    } else {
        clear_pending_rs485_response();
    }
}

static void consume_rs485_byte(uint8_t byte)
{
    motor_command_t command;

    if (!unitree_rs485_parser_feed(&rs485_parser, byte, &command)) {
        return;
    }

    command.stamp_ms = HAL_GetTick();
    stats.rs485_commands++;

    if (!command_targets_bridge(&command)) {
        stats.rs485_ignored_commands++;
        return;
    }

    forward_command_to_can(&command);
}

static void forward_rs485_commands_to_can(void)
{
    const size_t read_len = rs485_bus_read(rs485_read_buffer, sizeof(rs485_read_buffer));

    stats.rs485_rx_bytes += (uint32_t)read_len;
    for (size_t index = 0U; index < read_len; index++) {
        consume_rs485_byte(rs485_read_buffer[index]);
    }
}

static uint8_t rs485_feedback_mode_from_rs01(const motor_feedback_t *feedback, uint8_t requested_mode)
{
    if (requested_mode == UNITREE_RS485_MODE_STOP) {
        return UNITREE_RS485_MODE_STOP;
    }

    if ((feedback->fault == 0U) && (feedback->mode == RS01_CAN_MODE_STATE_MOTOR)) {
        return UNITREE_RS485_MODE_FOC;
    }

    return UNITREE_RS485_MODE_STOP;
}

static bool feedback_accepts_requested_response(const motor_feedback_t *feedback,
                                                uint8_t rs01_target_id,
                                                uint8_t requested_mode)
{
    if ((feedback == NULL) || (feedback->id != rs01_target_id)) {
        return false;
    }

    if (requested_mode == UNITREE_RS485_MODE_FOC) {
        return (feedback->fault != 0U) || (feedback->mode == RS01_CAN_MODE_STATE_MOTOR);
    }

    return requested_mode == UNITREE_RS485_MODE_STOP;
}

static bool pending_response_accepts_feedback(const motor_feedback_t *feedback)
{
    if ((feedback == NULL) || !pending_rs485_response) {
        return false;
    }

    return feedback_accepts_requested_response(feedback,
                                               pending_rs01_feedback_id,
                                               pending_rs485_response_mode);
}

static bool send_rs485_feedback_response(const motor_feedback_t *rs01_feedback,
                                         uint8_t response_id,
                                         uint8_t response_mode)
{
    motor_feedback_t rs485_feedback = *rs01_feedback;
    uint8_t rs485_frame[UNITREE_RS485_FEEDBACK_SIZE];

    rs485_feedback.id = response_id;
    rs485_feedback.mode = rs485_feedback_mode_from_rs01(rs01_feedback, response_mode);
    rs485_feedback.fault = map_rs01_fault_to_unitree_error(rs01_feedback->fault);
    rs485_feedback.stamp_ms = HAL_GetTick();

    if (!unitree_rs485_encode_feedback(&rs485_feedback, rs485_frame, sizeof(rs485_frame))) {
        stats.rs485_tx_errors++;
        return false;
    }

    if (!rs485_bus_write(rs485_frame, sizeof(rs485_frame), MOTOR_PROTOCOL_BRIDGE_RS485_TX_TIMEOUT_MS)) {
        stats.rs485_tx_errors++;
        return false;
    }

    stats.rs485_feedback_frames++;
    return true;
}

static bool respond_from_cached_feedback(const motor_command_t *command, uint8_t rs01_target_id)
{
    motor_feedback_t cached_feedback;

    if ((command == NULL) || command->broadcast) {
        return false;
    }

    if (!get_cached_rs01_feedback(rs01_target_id, &cached_feedback)) {
        return false;
    }

    if (!feedback_accepts_requested_response(&cached_feedback, rs01_target_id, command->mode)) {
        return false;
    }

    if (!send_rs485_feedback_response(&cached_feedback, command->id, command->mode)) {
        return false;
    }

    clear_pending_rs485_response();
    return true;
}

static void complete_or_arm_rs485_response(const motor_command_t *command, uint8_t rs01_target_id)
{
    if (!respond_from_cached_feedback(command, rs01_target_id)) {
        arm_pending_rs485_response(command, rs01_target_id);
    }
}

static void complete_or_clear_rs485_response(const motor_command_t *command,
                                             uint8_t rs01_target_id,
                                             bool can_queued)
{
    if (can_queued) {
        complete_or_arm_rs485_response(command, rs01_target_id);
        return;
    }

    if (!respond_from_cached_feedback(command, rs01_target_id)) {
        clear_pending_rs485_response();
    }
}

static void forward_can_feedback_to_rs485(void)
{
    can_bus_frame_t can_frame;

    while (can_bus_read(&can_frame)) {
        motor_feedback_t rs01_feedback;

        if (!rs01_can_decode_feedback(&can_frame,
                                      (uint8_t)MOTOR_BRIDGE_RS01_MASTER_ID,
                                      &rs01_feedback)) {
            continue;
        }

        if (!can_feedback_matches_target(rs01_feedback.id)) {
            continue;
        }

        stats.can_feedback_frames++;
        rs01_feedback.stamp_ms = HAL_GetTick();
        if (rs01_feedback_confirms_startup(&rs01_feedback)) {
            set_rs01_motion_startup_confirmed(rs01_feedback.id, true);
        }
        cache_rs01_feedback(&rs01_feedback);

        if (!pending_response_accepts_feedback(&rs01_feedback)) {
            stats.rs485_feedback_suppressed++;
            continue;
        }

        const uint8_t response_id = pending_rs485_response_id;
        const uint8_t response_mode = pending_rs485_response_mode;

        clear_pending_rs485_response();

        (void)send_rs485_feedback_response(&rs01_feedback, response_id, response_mode);
    }
}

void motor_protocol_bridge_init(void)
{
    memset((void *)&stats, 0, sizeof(stats));
    unitree_rs485_parser_init(&rs485_parser);
    memset(rs01_motion_startup_confirmed, 0, sizeof(rs01_motion_startup_confirmed));
    memset(rs01_motion_startup_attempted, 0, sizeof(rs01_motion_startup_attempted));
    memset(rs01_last_startup_attempt_ms, 0, sizeof(rs01_last_startup_attempt_ms));
    pending_rs485_response = false;
    pending_rs485_response_id = (uint8_t)MOTOR_BRIDGE_RS485_VIRTUAL_ID;
    pending_rs485_response_mode = UNITREE_RS485_MODE_STOP;
    pending_rs01_feedback_id = (uint8_t)MOTOR_BRIDGE_RS01_CAN_ID;
    memset(feedback_cache, 0, sizeof(feedback_cache));
    feedback_cache_replace_index = 0U;
}

void motor_protocol_bridge_poll(void)
{
    forward_rs485_commands_to_can();
    can_bus_poll();
    forward_can_feedback_to_rs485();
}

motor_protocol_bridge_stats_t motor_protocol_bridge_get_stats(void)
{
    motor_protocol_bridge_stats_t snapshot;
    const uint32_t primask = __get_PRIMASK();

    __disable_irq();
    snapshot = stats;
    if (primask == 0U) {
        __enable_irq();
    }

    return snapshot;
}
