#ifndef RS485_RAW_ECHO_DEBUG_H
#define RS485_RAW_ECHO_DEBUG_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t rx_bytes;
    uint32_t tx_bytes;
    uint32_t rx_frames;
    uint32_t tx_frames;
    uint32_t rx_resyncs;
    uint32_t rx_overrun_errors;
    uint32_t rx_frame_errors;
    uint32_t rx_noise_errors;
    uint32_t rx_parity_errors;
    uint32_t tx_errors;
    uint32_t max_rx_gap_cycles;
    uint32_t last_rx_cycle;
    uint32_t last_tx_cycle;
    uint32_t last_usart_isr;
} rs485_raw_echo_debug_stats_t;

extern volatile rs485_raw_echo_debug_stats_t rs485_raw_echo_debug_stats;

bool rs485_raw_echo_debug_enabled(void);
void rs485_raw_echo_debug_init(void);
void rs485_raw_echo_debug_poll(void);

#ifdef __cplusplus
}
#endif

#endif /* RS485_RAW_ECHO_DEBUG_H */
