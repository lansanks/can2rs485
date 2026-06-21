#ifndef CAN_RS485_FRAME_BRIDGE_H
#define CAN_RS485_FRAME_BRIDGE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CAN_RS485_FRAME_BRIDGE_SOF0 0xA5U
#define CAN_RS485_FRAME_BRIDGE_SOF1 0x5AU
#define CAN_RS485_FRAME_BRIDGE_TYPE_CAN_CLASSIC_DATA 0x01U
#define CAN_RS485_FRAME_BRIDGE_TYPE_DIAGNOSTIC 0x7EU
#define CAN_RS485_FRAME_BRIDGE_FLAG_EXTENDED_ID 0x01U
#define CAN_RS485_FRAME_BRIDGE_WIRE_SIZE 18U

#define CAN_RS485_FRAME_BRIDGE_DIAG_RS485_TO_CAN_QUEUED 0x11U
#define CAN_RS485_FRAME_BRIDGE_DIAG_CAN_QUEUE_FAILED    0x12U
#define CAN_RS485_FRAME_BRIDGE_DIAG_CAN_TX_SUBMITTED    0x13U
#define CAN_RS485_FRAME_BRIDGE_DIAG_CAN_TX_COMPLETED    0x14U
#define CAN_RS485_FRAME_BRIDGE_DIAG_BAD_CRC             0x21U
#define CAN_RS485_FRAME_BRIDGE_DIAG_BAD_FORMAT          0x22U

typedef struct {
    uint32_t rs485_rx_bytes;
    uint32_t rs485_rx_frames;
    uint32_t rs485_crc_errors;
    uint32_t rs485_format_errors;
    uint32_t rs485_to_can_frames;
    uint32_t can_to_rs485_frames;
    uint32_t can_tx_errors;
    uint32_t rs485_tx_errors;
} can_rs485_frame_bridge_stats_t;

void can_rs485_frame_bridge_init(void);
void can_rs485_frame_bridge_poll(void);
can_rs485_frame_bridge_stats_t can_rs485_frame_bridge_get_stats(void);

#ifdef __cplusplus
}
#endif

#endif /* CAN_RS485_FRAME_BRIDGE_H */
