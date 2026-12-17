#ifndef USB_ECHO_DEMO_H
#define USB_ECHO_DEMO_H

#include <stdint.h>

typedef struct
{
  uint32_t configure_count;
  uint32_t deconfigure_count;
  uint32_t received_packets;
  uint32_t received_bytes;
  uint32_t transmitted_bytes;
  uint32_t backpressure_count;
  uint32_t aborted_bytes; /* Not completed when USB resets or deconfigures. */
  uint32_t api_error_count;
  uint32_t max_queued_bytes;
  uint32_t queued_bytes;
  uint32_t configured;
} UsbEcho_Diagnostics_t;

extern volatile UsbEcho_Diagnostics_t usb_echo_diagnostics;

/* Called only by the USB CDC callbacks, all in OTG_FS interrupt context. */
void UsbEcho_Configure(uint8_t *rx_buffer);
void UsbEcho_Deconfigure(void);
void UsbEcho_Receive(const uint8_t *data, uint32_t length);
void UsbEcho_TransmitComplete(void);

/* Main-loop retry for a temporarily unavailable USB API; never waits for I/O. */
void UsbEcho_Service(void);

#endif
