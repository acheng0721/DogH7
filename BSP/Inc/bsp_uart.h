#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>
#include "bsp_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*BspUartRxByteCallback)(void *ctx, uint8_t byte, uint32_t error_code, uint32_t tick_ms);
typedef void (*BspUartErrorCallback)(void *ctx, uint32_t error_code);

void Bsp_Uart1RegisterCallbacks(BspUartRxByteCallback on_rx,
                                BspUartErrorCallback on_error,
                                void *ctx);
BspStatus Bsp_Uart1StartRxByte(void);
void Bsp_Uart1ClearAndFlushRx(void);
void Bsp_Uart1AbortAndFlushRx(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_UART_H */
