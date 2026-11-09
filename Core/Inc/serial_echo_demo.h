#ifndef SERIAL_ECHO_DEMO_H
#define SERIAL_ECHO_DEMO_H

#include <stdint.h>

typedef struct
{
  uint32_t received_bytes;
  uint32_t transmitted_bytes; /* Written to TDR; the last byte may still be on wire. */
  uint32_t dropped_bytes;
  uint32_t overrun_errors;
  uint32_t framing_errors;
  uint32_t noise_errors;
  uint32_t parity_errors;
  uint32_t max_queued_bytes;
} SerialEcho_Diagnostics_t;

extern volatile SerialEcho_Diagnostics_t serial_echo_diagnostics;

/* Echo firmware only. Owns USART1 IRQ instead of HAL's interrupt state machine. */
void SerialEcho_Init(void);
void SerialEcho_IRQHandler(void);

#endif
