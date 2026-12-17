#ifndef BSP_USB_H
#define BSP_USB_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if DOGH7_ECHO_DEMO
void Bsp_UsbEchoService(void);
#else
void Bsp_UsbService(void);
uint32_t Bsp_UsbRead(uint8_t *data, uint32_t capacity, uint32_t *session);
int Bsp_UsbSend(const char *data, uint32_t length);
int Bsp_UsbConnected(void);
uint32_t Bsp_UsbSession(void);
void Bsp_UsbDiscardInput(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* BSP_USB_H */
