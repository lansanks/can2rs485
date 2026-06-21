#include "base_comm/rs485/rs485_bus.h"

#include <limits.h>
#include <string.h>

static UART_HandleTypeDef *rs485_uart;
static DMA_HandleTypeDef rx_dma;
static uint8_t dma_rx_buffer[RS485_DMA_RX_BUFFER_SIZE];
static uint8_t rx_buffer[RS485_RX_BUFFER_SIZE];
static volatile uint16_t dma_read_index;
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static volatile bool rx_dma_started;
static volatile rs485_bus_stats_t stats;

static uint16_t next_rx_index(uint16_t index)
{
    return (uint16_t)((index + 1U) % RS485_RX_BUFFER_SIZE);
}

static void clear_uart_error_flags(UART_HandleTypeDef *huart)
{
    __HAL_UART_CLEAR_IDLEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_OREFLAG(huart);
}

static void flush_uart_rx(UART_HandleTypeDef *huart)
{
    __HAL_UART_SEND_REQ(huart, UART_RXDATA_FLUSH_REQUEST);
}

static void push_rx_byte(uint8_t byte, uint32_t now)
{
    const uint16_t next_head = next_rx_index(rx_head);

    if (next_head == rx_tail) {
        stats.rx_overflow++;
        return;
    }

    rx_buffer[rx_head] = byte;
    rx_head = next_head;
    stats.rx_bytes++;
    stats.last_rx_tick = now;
}

static void capture_dma_range(uint16_t start, uint16_t end)
{
    const uint32_t now = HAL_GetTick();

    if (start >= end) {
        return;
    }

    for (uint16_t index = start; index < end; index++) {
        push_rx_byte(dma_rx_buffer[index], now);
    }
}

static void capture_dma_until(uint16_t position)
{
    const uint16_t start = dma_read_index;

    if (position > RS485_DMA_RX_BUFFER_SIZE) {
        position = RS485_DMA_RX_BUFFER_SIZE;
    }

    if (position == start) {
        return;
    }

    if (position == RS485_DMA_RX_BUFFER_SIZE) {
        capture_dma_range(start, RS485_DMA_RX_BUFFER_SIZE);
        dma_read_index = 0U;
    } else if (position > start) {
        capture_dma_range(start, position);
        dma_read_index = position;
    } else {
        capture_dma_range(start, RS485_DMA_RX_BUFFER_SIZE);
        capture_dma_range(0U, position);
        dma_read_index = position;
    }
}

static uint16_t get_dma_write_index(void)
{
    if ((rs485_uart == NULL) || (rs485_uart->hdmarx == NULL)) {
        return 0U;
    }

    return (uint16_t)(RS485_DMA_RX_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(rs485_uart->hdmarx));
}

static void sync_rx_dma(void)
{
    if (!rx_dma_started) {
        return;
    }

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    capture_dma_until(get_dma_write_index());
    if (primask == 0U) {
        __enable_irq();
    }
}

static bool pop_rx_byte(uint8_t *byte)
{
    if (rx_tail == rx_head) {
        return false;
    }

    *byte = rx_buffer[rx_tail];
    rx_tail = next_rx_index(rx_tail);
    return true;
}

static bool init_rx_dma(UART_HandleTypeDef *huart)
{
    __HAL_RCC_DMAMUX1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    rx_dma.Instance = DMA1_Channel1;
    rx_dma.Init.Request = DMA_REQUEST_USART2_RX;
    rx_dma.Init.Direction = DMA_PERIPH_TO_MEMORY;
    rx_dma.Init.PeriphInc = DMA_PINC_DISABLE;
    rx_dma.Init.MemInc = DMA_MINC_ENABLE;
    rx_dma.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    rx_dma.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    rx_dma.Init.Mode = DMA_CIRCULAR;
    rx_dma.Init.Priority = DMA_PRIORITY_HIGH;

    (void)HAL_DMA_DeInit(&rx_dma);
    if (HAL_DMA_Init(&rx_dma) != HAL_OK) {
        return false;
    }

    __HAL_LINKDMA(huart, hdmarx, rx_dma);

    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

    return true;
}

static void service_uart_errors(void)
{
    if (rs485_uart == NULL) {
        return;
    }

    const uint32_t isr = rs485_uart->Instance->ISR;
    const uint32_t error_flags = isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE);

    if (error_flags == 0U) {
        return;
    }

    stats.rx_errors++;
    clear_uart_error_flags(rs485_uart);
    if ((error_flags & USART_ISR_ORE) != 0U) {
        flush_uart_rx(rs485_uart);
    }
}

static bool start_rx_dma(void)
{
    if (rs485_uart == NULL) {
        return false;
    }

    CLEAR_BIT(rs485_uart->Instance->CR3, USART_CR3_DMAR);
    (void)HAL_DMA_Abort(&rx_dma);
    clear_uart_error_flags(rs485_uart);
    flush_uart_rx(rs485_uart);
    dma_read_index = 0U;

    if (HAL_DMA_Start(&rx_dma,
                      (uint32_t)&rs485_uart->Instance->RDR,
                      (uint32_t)dma_rx_buffer,
                      RS485_DMA_RX_BUFFER_SIZE) != HAL_OK) {
        stats.rx_errors++;
        rx_dma_started = false;
        return false;
    }

    SET_BIT(rs485_uart->Instance->CR3, USART_CR3_DMAR);
    rx_dma_started = true;
    stats.rx_restarts++;
    return true;
}

bool rs485_bus_init(UART_HandleTypeDef *huart)
{
    if (huart == NULL) {
        return false;
    }

    __disable_irq();
    rs485_uart = huart;
    rx_head = 0U;
    rx_tail = 0U;
    dma_read_index = 0U;
    rx_dma_started = false;
    memset((void *)&stats, 0, sizeof(stats));
    __enable_irq();

    if (!init_rx_dma(huart)) {
        stats.rx_errors++;
        return false;
    }

    clear_uart_error_flags(huart);
    return start_rx_dma();
}

void rs485_bus_poll(void)
{
    if (rs485_uart == NULL) {
        return;
    }

    sync_rx_dma();
    service_uart_errors();

    if (!rx_dma_started || ((rx_dma.Instance->CCR & DMA_CCR_EN) == 0U)) {
        (void)start_rx_dma();
    }
}

bool rs485_bus_read_byte(uint8_t *byte)
{
    if (byte == NULL) {
        return false;
    }

    sync_rx_dma();
    return pop_rx_byte(byte);
}

size_t rs485_bus_read(uint8_t *data, size_t max_len)
{
    size_t count = 0U;

    if (data == NULL) {
        return 0U;
    }

    sync_rx_dma();

    while ((count < max_len) && pop_rx_byte(&data[count])) {
        count++;
    }

    return count;
}

bool rs485_bus_write(const uint8_t *data, size_t len, uint32_t timeout_ms)
{
    size_t offset = 0U;
    bool ok = true;

    if ((rs485_uart == NULL) || ((data == NULL) && (len > 0U))) {
        return false;
    }

    if (len == 0U) {
        return true;
    }

    sync_rx_dma();

    while (offset < len) {
        const size_t remaining = len - offset;
        const uint16_t chunk_len = (remaining > UINT16_MAX) ? UINT16_MAX : (uint16_t)remaining;

        if (HAL_UART_Transmit(rs485_uart, (uint8_t *)&data[offset], chunk_len, timeout_ms) != HAL_OK) {
            stats.tx_errors++;
            ok = false;
            break;
        }

        offset += chunk_len;
    }

    if (ok) {
        stats.tx_bytes += (uint32_t)len;
        stats.last_tx_tick = HAL_GetTick();
    }

    return ok;
}

rs485_bus_stats_t rs485_bus_get_stats(void)
{
    rs485_bus_stats_t snapshot;

    __disable_irq();
    snapshot = stats;
    __enable_irq();

    return snapshot;
}

void rs485_bus_dma_irq_handler(void)
{
    if (rx_dma.Instance != NULL) {
        HAL_DMA_IRQHandler(&rx_dma);
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart != rs485_uart) {
        return;
    }

    const HAL_UART_RxEventTypeTypeDef event_type = HAL_UARTEx_GetRxEventType(huart);

    if (event_type == HAL_UART_RXEVENT_IDLE) {
        stats.rx_idle_events++;
        if ((Size == RS485_DMA_RX_BUFFER_SIZE) && (dma_read_index == 0U)) {
            return;
        }
    } else {
        stats.rx_dma_events++;
    }

    capture_dma_until(Size);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == rs485_uart) {
        stats.rx_errors++;
        clear_uart_error_flags(huart);
        flush_uart_rx(huart);
        rx_dma_started = false;
    }
}
