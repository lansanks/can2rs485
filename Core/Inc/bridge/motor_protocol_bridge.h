#ifndef MOTOR_PROTOCOL_BRIDGE_H
#define MOTOR_PROTOCOL_BRIDGE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t rs485_rx_bytes;
    uint32_t rs485_commands;
    uint32_t rs485_ignored_commands;
    uint32_t rs485_feedback_frames;
    uint32_t rs485_feedback_suppressed;
    uint32_t rs485_pending_overwritten;
    uint32_t can_control_frames;
    uint32_t can_feedback_frames;
    uint32_t can_tx_errors;
    uint32_t rs485_tx_errors;
} motor_protocol_bridge_stats_t;

void motor_protocol_bridge_init(void);
void motor_protocol_bridge_poll(void);
motor_protocol_bridge_stats_t motor_protocol_bridge_get_stats(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_PROTOCOL_BRIDGE_H */
