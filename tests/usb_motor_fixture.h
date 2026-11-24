/* Drive actual CDC callbacks, queues, stream parser and main.c command handlers. */
#include "main.h"
#include "usb_motor.h"
#include "motor_command.h"
#include "motor_homing.h"
#include "usbd_cdc_if.h"
#include "stm32h7xx.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "usb_motor_under_test.inc"

USBD_HandleTypeDef hUsbDeviceFS;
static USBD_CDC_HandleTypeDef cdc;
static uint32_t tick = 1000U, irq_enabled = 1U;
static int armed, fail_next_send;
static char output[262144];
static uint32_t output_length;
uint32_t HAL_GetTick(void) { return tick; }
uint32_t NVIC_GetEnableIRQ(int irq) { assert(irq == OTG_FS_IRQn); return irq_enabled; }
void NVIC_DisableIRQ(int irq) { assert(irq == OTG_FS_IRQn); irq_enabled = 0U; }
void NVIC_EnableIRQ(int irq) { assert(irq == OTG_FS_IRQn); irq_enabled = 1U; }
uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef *d, uint8_t *p, uint32_t n)
{ (void)d; cdc.TxBuffer = p; cdc.TxLength = n; return USBD_OK; }
uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *d, uint8_t *p)
{ (void)d; cdc.RxBuffer = p; return USBD_OK; }
uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *d)
{ (void)d; assert(!armed); armed = 1; return USBD_OK; }
uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef *d)
{
  (void)d;
  if (fail_next_send) { fail_next_send = 0; return USBD_BUSY; }
  assert(!cdc.TxState && cdc.TxLength && cdc.TxLength <= 256U);
  cdc.TxState = 1U;
  return USBD_OK;
}
static void configure(void)
{
  memset(&cdc, 0, sizeof(cdc));
  hUsbDeviceFS.pClassData = &cdc;
  hUsbDeviceFS.dev_state = USBD_STATE_CONFIGURED;
  armed = 0;
  assert(USBD_Interface_fops_FS.Init() == USBD_OK);
  USBD_CDC_ReceivePacket(&hUsbDeviceFS);
}
static void drain_tx(void)
{
  while (cdc.TxState)
  {
    assert(output_length + cdc.TxLength < sizeof(output));
    memcpy(output + output_length, cdc.TxBuffer, cdc.TxLength);
    output_length += cdc.TxLength;
    output[output_length] = 0;
    cdc.TxState = 0U;
    USBD_Interface_fops_FS.TransmitCplt(cdc.TxBuffer, &cdc.TxLength, 1U);
  }
}
static void send_bytes(const void *data, uint32_t n)
{
  assert(armed && n <= 64U);
  memcpy(cdc.RxBuffer, data, n);
  armed = 0;
  assert(USBD_Interface_fops_FS.Receive(cdc.RxBuffer, &n) == USBD_OK);
}
