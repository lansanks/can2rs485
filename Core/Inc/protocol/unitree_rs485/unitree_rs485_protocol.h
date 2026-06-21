#ifndef UNITREE_RS485_PROTOCOL_H
#define UNITREE_RS485_PROTOCOL_H

#include "common/motor_types.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define UNITREE_RS485_COMMAND_SIZE       17U
#define UNITREE_RS485_FEEDBACK_SIZE      16U
#define UNITREE_RS485_COMMAND_HEAD0      0xFEU
#define UNITREE_RS485_COMMAND_HEAD1      0xEEU
#define UNITREE_RS485_FEEDBACK_HEAD0     0xFDU
#define UNITREE_RS485_FEEDBACK_HEAD1     0xEEU
#define UNITREE_RS485_BROADCAST_ID       15U

#define UNITREE_RS485_MODE_STOP          0U
#define UNITREE_RS485_MODE_FOC           1U
#define UNITREE_RS485_MODE_CALIBRATION   2U

typedef struct {
    uint32_t rx_bytes;
    uint32_t rx_frames;
    uint32_t decoded_commands;
    uint32_t crc_errors;
    uint32_t format_errors;
} unitree_rs485_parser_stats_t;

typedef struct {
    uint8_t buffer[UNITREE_RS485_COMMAND_SIZE];
    uint8_t pos;
    unitree_rs485_parser_stats_t stats;
} unitree_rs485_parser_t;

void unitree_rs485_parser_init(unitree_rs485_parser_t *parser);
bool unitree_rs485_parser_feed(unitree_rs485_parser_t *parser,
                               uint8_t byte,
                               motor_command_t *command);

bool unitree_rs485_decode_command(const uint8_t *frame,
                                  size_t len,
                                  motor_command_t *command);
bool unitree_rs485_encode_feedback(const motor_feedback_t *feedback,
                                   uint8_t *frame,
                                   size_t len);

uint16_t unitree_rs485_crc16_ccitt(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* UNITREE_RS485_PROTOCOL_H */
