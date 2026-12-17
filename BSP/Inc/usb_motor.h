#ifndef USB_MOTOR_H
#define USB_MOTOR_H

#include <stdint.h>

typedef struct
{
  uint32_t configured, session;
  uint32_t received_bytes, transmitted_bytes, rx_backpressure_count;
  uint32_t rx_error_count, tx_dropped_messages, api_error_count;
} UsbMotorDiagnostics;
extern volatile UsbMotorDiagnostics usb_motor_diagnostics;

/* USB interrupt callbacks. */
void UsbMotor_Configure(uint8_t *rx_buffer);
void UsbMotor_Deconfigure(void);
void UsbMotor_Receive(const uint8_t *data, uint32_t length);
void UsbMotor_TransmitComplete(void);

/* Main-loop APIs, all nonblocking; Send copies bytes before returning. */
void UsbMotor_Service(void);
uint32_t UsbMotor_Read(uint8_t *data, uint32_t capacity, uint32_t *session);
int UsbMotor_Send(const char *data, uint32_t length);
int UsbMotor_Connected(void);
uint32_t UsbMotor_Session(void);
void UsbMotor_DiscardInput(void);

#endif
