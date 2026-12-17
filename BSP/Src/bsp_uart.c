#include "bsp_uart.h"
#include "usart.h"
#include <stddef.h>

static BspUartRxByteCallback s_rx_cb;
static BspUartErrorCallback s_err_cb;
static void *s_cb_ctx;
static uint8_t s_rx_byte;

void Bsp_Uart1RegisterCallbacks(BspUartRxByteCallback on_rx,
                                BspUartErrorCallback on_error,
                                void *ctx)
{
  s_rx_cb = on_rx;
  s_err_cb = on_error;
  s_cb_ctx = ctx;
}

void Bsp_Uart1ClearAndFlushRx(void)
{
  __HAL_UART_CLEAR_FLAG(&huart1, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_FEF);
  __HAL_UART_SEND_REQ(&huart1, UART_RXDATA_FLUSH_REQUEST);
}

void Bsp_Uart1AbortAndFlushRx(void)
{
  (void)HAL_UART_AbortReceive(&huart1);
  Bsp_Uart1ClearAndFlushRx();
}

BspStatus Bsp_Uart1StartRxByte(void)
{
  HAL_StatusTypeDef st = HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1U);
  return (st == HAL_OK) ? BSP_OK : BSP_ERROR;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart1 && s_rx_cb != NULL) {
    s_rx_cb(s_cb_ctx, s_rx_byte, huart->ErrorCode, HAL_GetTick());
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart1 && s_err_cb != NULL) {
    s_err_cb(s_cb_ctx, huart->ErrorCode);
  }
}
