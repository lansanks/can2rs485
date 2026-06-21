#ifndef MOTOR_TYPES_H
#define MOTOR_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t id;
    uint8_t mode;
    float position_rad;
    float velocity_rad_s;
    float torque_nm;
    float kp;
    float kd;
    uint32_t stamp_ms;
    bool broadcast;
} motor_command_t;

typedef struct {
    uint8_t id;
    uint8_t mode;
    float position_rad;
    float velocity_rad_s;
    float torque_nm;
    float temperature_c;
    uint32_t fault;
    uint32_t stamp_ms;
    bool valid;
} motor_feedback_t;

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_TYPES_H */
