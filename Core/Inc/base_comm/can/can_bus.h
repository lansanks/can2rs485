#ifndef CAN_BUS_H
#define CAN_BUS_H

#include "main.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CAN_BUS_MAX_DATA_SIZE 8U
#define CAN_BUS_RX_QUEUE_SIZE 32U
#define CAN_BUS_TX_QUEUE_SIZE 32U

#define CAN_BUS_FRAME_FLAG_EXTENDED_ID 0x01U

typedef struct {
    uint32_t id;
    uint8_t len;
    uint8_t flags;
    uint8_t data[CAN_BUS_MAX_DATA_SIZE];
} can_bus_frame_t;

typedef struct {
    uint32_t rx_frames;
    uint32_t rx_overflow;
    uint32_t rx_errors;
    uint32_t rx_fifo_full;
    uint32_t rx_fifo_lost;
    uint32_t rx_truncated;
    uint32_t tx_queued;
    uint32_t tx_frames;
    uint32_t tx_completed;
    uint32_t tx_overflow;
    uint32_t tx_errors;
    uint32_t bus_off;
    uint32_t protocol_errors;
    uint32_t last_rx_tick;
    uint32_t last_tx_tick;
    uint32_t last_error_code;
    uint32_t tx_error_counter;
    uint32_t rx_error_counter;
} can_bus_stats_t;

bool can_bus_init(FDCAN_HandleTypeDef *hfdcan);
void can_bus_poll(void);

bool can_bus_read(can_bus_frame_t *frame);
bool can_bus_write(const can_bus_frame_t *frame);
can_bus_stats_t can_bus_get_stats(void);

void can_bus_irq_handler(void);

#ifdef __cplusplus
}
#endif

#endif /* CAN_BUS_H */
