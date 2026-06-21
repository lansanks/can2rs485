#ifndef RS485_LOOPBACK_DEBUG_H
#define RS485_LOOPBACK_DEBUG_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

bool rs485_loopback_debug_enabled(void);
void rs485_loopback_debug_poll(void);

#ifdef __cplusplus
}
#endif

#endif /* RS485_LOOPBACK_DEBUG_H */
