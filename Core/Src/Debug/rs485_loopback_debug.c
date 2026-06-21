#include "Debug/rs485_loopback_debug.h"

#include "base_comm/rs485/rs485_bus.h"
#include "main.h"

#if defined(ENABLE_RS485_LOOPBACK_DEBUG) && (ENABLE_RS485_LOOPBACK_DEBUG)

#define RS485_LOOPBACK_READ_BUFFER_SIZE 128U
#define RS485_LOOPBACK_FRAME_SIZE       17U
#define RS485_LOOPBACK_HEADER0          0xFEU
#define RS485_LOOPBACK_HEADER1          0xEEU
#define RS485_TX_TIMEOUT_MS             10U

bool rs485_loopback_debug_enabled(void)
{
    return true;
}

void rs485_loopback_debug_poll(void)
{
    static uint8_t read_buffer[RS485_LOOPBACK_READ_BUFFER_SIZE];
    static uint8_t echo_frame[RS485_LOOPBACK_FRAME_SIZE];
    static size_t echo_len;

    if (echo_len >= sizeof(echo_frame)) {
        echo_len = 0U;
    }

    const size_t read_len = rs485_bus_read(read_buffer, sizeof(read_buffer));

    for (size_t index = 0U; index < read_len; index++) {
        const uint8_t byte = read_buffer[index];

        if (echo_len == 0U) {
            if (byte != RS485_LOOPBACK_HEADER0) {
                continue;
            }
            echo_frame[echo_len++] = byte;
            continue;
        }

        if (echo_len == 1U) {
            if (byte != RS485_LOOPBACK_HEADER1) {
                echo_len = (byte == RS485_LOOPBACK_HEADER0) ? 1U : 0U;
                echo_frame[0] = RS485_LOOPBACK_HEADER0;
                continue;
            }
            echo_frame[echo_len++] = byte;
            continue;
        }

        echo_frame[echo_len++] = byte;

        if (echo_len < sizeof(echo_frame)) {
            continue;
        }

        if (!rs485_bus_write(echo_frame, sizeof(echo_frame), RS485_TX_TIMEOUT_MS)) {
            echo_len = 0U;
            return;
        }
        echo_len = 0U;
    }
}

#else

bool rs485_loopback_debug_enabled(void)
{
    return false;
}

void rs485_loopback_debug_poll(void)
{
}

#endif
