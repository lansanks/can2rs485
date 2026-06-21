#ifndef RS01_CAN_PROTOCOL_H
#define RS01_CAN_PROTOCOL_H

#include "base_comm/can/can_bus.h"
#include "common/motor_types.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RS01_CAN_PRIVATE_DLC              8U
#define RS01_CAN_DEFAULT_MASTER_ID        0xFDU
#define RS01_CAN_DEFAULT_MOTOR_ID         0x7FU

#define RS01_CAN_TYPE_GET_ID              0U
#define RS01_CAN_TYPE_MOTION_CONTROL      1U
#define RS01_CAN_TYPE_FEEDBACK            2U
#define RS01_CAN_TYPE_ENABLE              3U
#define RS01_CAN_TYPE_STOP                4U
#define RS01_CAN_TYPE_SET_SINGLE_PARAMETER 0x12U

#define RS01_CAN_PARAM_RUN_MODE           0x7005U

#define RS01_CAN_RUN_MODE_MOTION          0U

#define RS01_CAN_MODE_STATE_RESET         0U
#define RS01_CAN_MODE_STATE_CALIBRATION   1U
#define RS01_CAN_MODE_STATE_MOTOR         2U

#define RS01_CAN_FAULT_UNDERVOLTAGE       (1UL << 0U)
#define RS01_CAN_FAULT_PHASE_CURRENT      (1UL << 1U)
#define RS01_CAN_FAULT_OVERTEMP           (1UL << 2U)
#define RS01_CAN_FAULT_ENCODER            (1UL << 3U)
#define RS01_CAN_FAULT_OVERLOAD           (1UL << 4U)
#define RS01_CAN_FAULT_UNCALIBRATED       (1UL << 5U)

uint8_t rs01_can_get_type(const can_bus_frame_t *frame);
uint8_t rs01_can_get_target_id(const can_bus_frame_t *frame);

bool rs01_can_encode_enable(uint8_t motor_id,
                            uint8_t master_id,
                            can_bus_frame_t *frame);
bool rs01_can_encode_stop(uint8_t motor_id,
                          uint8_t master_id,
                          bool clear_fault,
                          can_bus_frame_t *frame);
bool rs01_can_encode_write_param_u8(uint8_t motor_id,
                                    uint8_t master_id,
                                    uint16_t param_index,
                                    uint8_t value,
                                    can_bus_frame_t *frame);
bool rs01_can_encode_motion_control(uint8_t motor_id,
                                    const motor_command_t *command,
                                    can_bus_frame_t *frame);
bool rs01_can_decode_feedback(const can_bus_frame_t *frame,
                              uint8_t expected_master_id,
                              motor_feedback_t *feedback);

#ifdef __cplusplus
}
#endif

#endif /* RS01_CAN_PROTOCOL_H */
