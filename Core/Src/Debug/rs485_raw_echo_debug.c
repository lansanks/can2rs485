#include "Debug/rs485_raw_echo_debug.h"

#if defined(ENABLE_RS485_RAW_ECHO_DEBUG) && (ENABLE_RS485_RAW_ECHO_DEBUG)

#include "main.h"
#include "usart.h"

#include <string.h>

#ifndef RS485_RAW_ECHO_FRAME_SIZE
#define RS485_RAW_ECHO_FRAME_SIZE 17U
#endif

#ifndef RS485_RAW_ECHO_REQUIRE_UNITREE_HEADER
#define RS485_RAW_ECHO_REQUIRE_UNITREE_HEADER 1
#endif

#define RS485_RAW_ECHO_HEADER0 0xFEU
#define RS485_RAW_ECHO_HEADER1 0xEEU
#define RS485_RAW_ECHO_TX_TIMEOUT_MS 2U

volatile rs485_raw_echo_debug_stats_t rs485_raw_echo_debug_stats;

static uint8_t frame_buffer[RS485_RAW_ECHO_FRAME_SIZE];
static uint16_t frame_len;

static void enable_cycle_counter(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint32_t cycle_now(void)
{
    return DWT->CYCCNT;
}

static void record_rx_cycle(void)
{
    const uint32_t now = cycle_now();
    const uint32_t last = rs485_raw_echo_debug_stats.last_rx_cycle;

    if (last != 0U) {
        const uint32_t gap = now - last;
        if (gap > rs485_raw_echo_debug_stats.max_rx_gap_cycles) {
            rs485_raw_echo_debug_stats.max_rx_gap_cycles = gap;
        }
    }

    rs485_raw_echo_debug_stats.last_rx_cycle = now;
}

static bool wait_usart_flag(uint32_t flag)
{
    const uint32_t start = HAL_GetTick();

    while (__HAL_UART_GET_FLAG(&huart2, flag) == RESET) {
        if ((HAL_GetTick() - start) > RS485_RAW_ECHO_TX_TIMEOUT_MS) {
            return false;
        }
    }

    return true;
}

static bool raw_uart_transmit(const uint8_t *data, uint16_t len)
{
    for (uint16_t index = 0U; index < len; index++) {
        if (!wait_usart_flag(UART_FLAG_TXE)) {
            return false;
        }
        huart2.Instance->TDR = data[index];
    }

    return wait_usart_flag(UART_FLAG_TC);
}

static void clear_usart_errors(uint32_t isr)
{
    if ((isr & USART_ISR_ORE) != 0U) {
        rs485_raw_echo_debug_stats.rx_overrun_errors++;
        __HAL_UART_CLEAR_OREFLAG(&huart2);
    }
    if ((isr & USART_ISR_FE) != 0U) {
        rs485_raw_echo_debug_stats.rx_frame_errors++;
        __HAL_UART_CLEAR_FEFLAG(&huart2);
    }
    if ((isr & USART_ISR_NE) != 0U) {
        rs485_raw_echo_debug_stats.rx_noise_errors++;
        __HAL_UART_CLEAR_NEFLAG(&huart2);
    }
    if ((isr & USART_ISR_PE) != 0U) {
        rs485_raw_echo_debug_stats.rx_parity_errors++;
        __HAL_UART_CLEAR_PEFLAG(&huart2);
    }
}

static void echo_complete_frame(void)
{
    rs485_raw_echo_debug_stats.rx_frames++;

    if (raw_uart_transmit(frame_buffer, (uint16_t)sizeof(frame_buffer))) {
        rs485_raw_echo_debug_stats.tx_frames++;
        rs485_raw_echo_debug_stats.tx_bytes += (uint32_t)sizeof(frame_buffer);
        rs485_raw_echo_debug_stats.last_tx_cycle = cycle_now();
    } else {
        rs485_raw_echo_debug_stats.tx_errors++;
        __HAL_UART_CLEAR_FLAG(&huart2, UART_CLEAR_TCF);
    }

    frame_len = 0U;
}

static void consume_rx_byte(uint8_t byte)
{
#if RS485_RAW_ECHO_REQUIRE_UNITREE_HEADER
    if (frame_len == 0U) {
        if (byte != RS485_RAW_ECHO_HEADER0) {
            rs485_raw_echo_debug_stats.rx_resyncs++;
            return;
        }
        frame_buffer[frame_len++] = byte;
        return;
    }

    if (frame_len == 1U) {
        if (byte != RS485_RAW_ECHO_HEADER1) {
            rs485_raw_echo_debug_stats.rx_resyncs++;
            if (byte == RS485_RAW_ECHO_HEADER0) {
                frame_buffer[0] = byte;
                frame_len = 1U;
            } else {
                frame_len = 0U;
            }
            return;
        }
        frame_buffer[frame_len++] = byte;
        return;
    }
#endif

    frame_buffer[frame_len++] = byte;
    if (frame_len >= sizeof(frame_buffer)) {
        echo_complete_frame();
    }
}

bool rs485_raw_echo_debug_enabled(void)
{
    return true;
}

void rs485_raw_echo_debug_init(void)
{
    memset((void *)&rs485_raw_echo_debug_stats, 0, sizeof(rs485_raw_echo_debug_stats));
    frame_len = 0U;
    enable_cycle_counter();
    __HAL_UART_CLEAR_FLAG(&huart2, UART_CLEAR_TCF);
    __HAL_UART_CLEAR_IDLEFLAG(&huart2);
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    __HAL_UART_CLEAR_FEFLAG(&huart2);
    __HAL_UART_CLEAR_NEFLAG(&huart2);
    __HAL_UART_CLEAR_PEFLAG(&huart2);
    __HAL_UART_SEND_REQ(&huart2, UART_RXDATA_FLUSH_REQUEST);
}

void rs485_raw_echo_debug_poll(void)
{
    uint32_t isr = huart2.Instance->ISR;
    rs485_raw_echo_debug_stats.last_usart_isr = isr;
    clear_usart_errors(isr);

    while ((isr & USART_ISR_RXNE_RXFNE) != 0U) {
        const uint8_t byte = (uint8_t)(huart2.Instance->RDR & 0xFFU);

        rs485_raw_echo_debug_stats.rx_bytes++;
        record_rx_cycle();
        consume_rx_byte(byte);

        isr = huart2.Instance->ISR;
        rs485_raw_echo_debug_stats.last_usart_isr = isr;
        clear_usart_errors(isr);
    }
}

#else

volatile rs485_raw_echo_debug_stats_t rs485_raw_echo_debug_stats;

bool rs485_raw_echo_debug_enabled(void)
{
    return false;
}

void rs485_raw_echo_debug_init(void)
{
}

void rs485_raw_echo_debug_poll(void)
{
}

#endif
