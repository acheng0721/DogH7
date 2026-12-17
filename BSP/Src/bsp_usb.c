#include "bsp_usb.h"

#if DOGH7_ECHO_DEMO
#include "usb_echo_demo.h"

void Bsp_UsbEchoService(void)
{
  UsbEcho_Service();
}
#else
#include "usb_motor.h"

void Bsp_UsbService(void)
{
  UsbMotor_Service();
}

uint32_t Bsp_UsbRead(uint8_t *data, uint32_t capacity, uint32_t *session)
{
  return UsbMotor_Read(data, capacity, session);
}

int Bsp_UsbSend(const char *data, uint32_t length)
{
  return UsbMotor_Send(data, length);
}

int Bsp_UsbConnected(void)
{
  return UsbMotor_Connected();
}

uint32_t Bsp_UsbSession(void)
{
  return UsbMotor_Session();
}

void Bsp_UsbDiscardInput(void)
{
  UsbMotor_DiscardInput();
}
#endif
