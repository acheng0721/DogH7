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

static FDCAN_TypeDef fdcan_registers, fdcan2_registers;
static FDCAN_HandleTypeDef hfdcan1 = {&fdcan_registers};
#if !DOGH7_MOTOR1_CALIBRATION
static FDCAN_HandleTypeDef hfdcan2 = {&fdcan2_registers};
#endif
static unsigned zero_frame_count, zero_abort_count;
static uint8_t zero_frame_bus;
static uint16_t zero_frame_id;
static uint8_t zero_frame_data[8], zero_tx_pending;
static HAL_StatusTypeDef zero_queue_status;

static HAL_StatusTypeDef Motorevo_Send8(uint8_t bus, uint16_t id, const uint8_t data[8])
{
  if (zero_queue_status != HAL_OK) return zero_queue_status;
  zero_frame_count++;
  zero_frame_bus = bus;
  zero_frame_id = id;
  memcpy(zero_frame_data, data, sizeof(zero_frame_data));
  zero_tx_pending = 1U;
  if (bus == 1U) fdcan2_registers.TXBTO = 0U;
  else fdcan_registers.TXBTO = 0U;
  return HAL_OK;
}
static int is_valid_can_handle(const FDCAN_HandleTypeDef *handle)
{
#if DOGH7_MOTOR1_CALIBRATION
  return handle == &hfdcan1;
#else
  return handle == &hfdcan1 || handle == &hfdcan2;
#endif
}
static uint32_t HAL_FDCAN_GetLatestTxFifoQRequestBuffer(const FDCAN_HandleTypeDef *handle)
{ assert(is_valid_can_handle(handle)); return 1U; }
static uint32_t HAL_FDCAN_IsTxBufferMessagePending(const FDCAN_HandleTypeDef *handle, uint32_t buffer)
{ assert(is_valid_can_handle(handle) && buffer == 1U); return zero_tx_pending; }
static HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *handle, uint32_t buffer)
{ assert(is_valid_can_handle(handle) && buffer == 1U); zero_abort_count++; zero_tx_pending = 0U; return HAL_OK; }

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
