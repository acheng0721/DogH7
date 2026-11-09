/* Interrupt-driven, byte-for-byte USART1 echo, without blocking the USB/main loop. */
#include "serial_echo_demo.h"
#include "usart.h"
#include <string.h>

#define SERIAL_ECHO_BUFFER_SIZE 8192U
#define SERIAL_ECHO_BUFFER_MASK (SERIAL_ECHO_BUFFER_SIZE - 1U)

/* Only the USART1 ISR accesses the queue after initialization. */
static uint8_t queue[SERIAL_ECHO_BUFFER_SIZE];
static uint32_t head;
static uint32_t tail;
volatile SerialEcho_Diagnostics_t serial_echo_diagnostics;

void SerialEcho_Init(void)
{
  HAL_NVIC_DisableIRQ(USART1_IRQn);
  CLEAR_BIT(USART1->CR1, USART_CR1_RXNEIE_RXFNEIE | USART_CR1_TXEIE_TXFNFIE);
  head = 0U;
  tail = 0U;
  memset((void *)&serial_echo_diagnostics, 0, sizeof(serial_echo_diagnostics));
  USART1->RQR = USART_RQR_RXFRQ;
  USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
  SET_BIT(USART1->CR3, USART_CR3_EIE);
  SET_BIT(USART1->CR1, USART_CR1_PEIE | USART_CR1_RXNEIE_RXFNEIE);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
}

void SerialEcho_IRQHandler(void)
{
  uint32_t status = USART1->ISR;
  uint32_t clear = 0U;
  if ((status & USART_ISR_ORE) != 0U)
  {
    serial_echo_diagnostics.overrun_errors++;
    clear |= USART_ICR_ORECF;
  }
  if ((status & USART_ISR_FE) != 0U)
  {
    serial_echo_diagnostics.framing_errors++;
    clear |= USART_ICR_FECF;
  }
  if ((status & USART_ISR_NE) != 0U)
  {
    serial_echo_diagnostics.noise_errors++;
    clear |= USART_ICR_NECF;
  }
  if ((status & USART_ISR_PE) != 0U)
  {
    serial_echo_diagnostics.parity_errors++;
    clear |= USART_ICR_PECF;
  }
  if (clear != 0U) USART1->ICR = clear;

  if ((status & USART_ISR_RXNE_RXFNE) != 0U)
  {
    uint8_t byte = (uint8_t)USART1->RDR;
    serial_echo_diagnostics.received_bytes++;
    if ((head - tail) < SERIAL_ECHO_BUFFER_SIZE)
    {
      queue[head & SERIAL_ECHO_BUFFER_MASK] = byte;
      head++;
      uint32_t queued = head - tail;
      if (queued > serial_echo_diagnostics.max_queued_bytes)
        serial_echo_diagnostics.max_queued_bytes = queued;
      SET_BIT(USART1->CR1, USART_CR1_TXEIE_TXFNFIE);
    }
    else serial_echo_diagnostics.dropped_bytes++;
  }

  if ((USART1->ISR & USART_ISR_TXE_TXFNF) != 0U)
  {
    if (head != tail)
    {
      USART1->TDR = queue[tail & SERIAL_ECHO_BUFFER_MASK];
      tail++;
      serial_echo_diagnostics.transmitted_bytes++;
    }
    if (head == tail) CLEAR_BIT(USART1->CR1, USART_CR1_TXEIE_TXFNFIE);
  }
}
