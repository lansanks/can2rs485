#ifndef RS485_BUS_H
#define RS485_BUS_H

#include "main.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RS485_DMA_RX_BUFFER_SIZE 1024U
#define RS485_RX_BUFFER_SIZE     4096U

typedef struct {
    uint32_t rx_bytes;
    uint32_t tx_bytes;
    uint32_t rx_overflow;
    uint32_t rx_errors;
    uint32_t tx_errors;
    uint32_t rx_idle_events;
    uint32_t rx_dma_events;
    uint32_t rx_restarts;
    uint32_t last_rx_tick;
    uint32_t last_tx_tick;
} rs485_bus_stats_t;

bool rs485_bus_init(UART_HandleTypeDef *huart);
void rs485_bus_poll(void);

bool rs485_bus_read_byte(uint8_t *byte);
size_t rs485_bus_read(uint8_t *data, size_t max_len);

bool rs485_bus_write(const uint8_t *data, size_t len, uint32_t timeout_ms);
rs485_bus_stats_t rs485_bus_get_stats(void);

void rs485_bus_dma_irq_handler(void);

#ifdef __cplusplus
}
#endif

#endif /* RS485_BUS_H */
