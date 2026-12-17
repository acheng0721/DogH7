/* Drive actual CDC callbacks, USB queues, stream parser and real App/DogController via MotorMock. */
#ifndef USB_MOTOR_FIXTURE_H
#define USB_MOTOR_FIXTURE_H

#include "dog_controller.h"
#include "dog_telemetry.h"
#include "motor_command.h"
#include "motor_mock.h"
#include "motor_motorevo.h"
#include "telemetry_fmt.h"
#include "usb_motor.h"
#include "usbd_cdc_if.h"
#include "stm32h7xx.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

USBD_HandleTypeDef hUsbDeviceFS;
static USBD_CDC_HandleTypeDef cdc;
static uint32_t tick = 1000U, irq_enabled = 1U;
static int armed, fail_next_send;
static char output[262144];
static uint32_t output_length;

static DogController s_ctrl;
static MotorDriver s_motor_drv;
static MotorMockCtx s_mock;

static void fixture_comm_service(void *ctx) { (void)ctx; UsbMotor_Service(); }
static int fixture_comm_connected(void *ctx) { (void)ctx; return UsbMotor_Connected(); }
static uint32_t fixture_comm_session(void *ctx) { (void)ctx; return UsbMotor_Session(); }
static uint32_t fixture_comm_read(void *ctx, uint8_t *data, uint32_t cap, uint32_t *sess)
{
  (void)ctx;
  return UsbMotor_Read(data, cap, sess);
}
static int fixture_comm_send(void *ctx, const char *data, uint32_t len)
{
  (void)ctx;
  return UsbMotor_Send(data, len);
}
static void fixture_comm_discard(void *ctx) { (void)ctx; UsbMotor_DiscardInput(); }

static const CommTransportOps s_fixture_comm_ops = {
  .service       = fixture_comm_service,
  .connected     = fixture_comm_connected,
  .session       = fixture_comm_session,
  .read          = fixture_comm_read,
  .send          = fixture_comm_send,
  .discard_input = fixture_comm_discard
};

static CommTransport s_fixture_comm = {
  .ops = &s_fixture_comm_ops,
  .ctx = NULL
};

static uint32_t fixture_get_tick(void *ctx) { (void)ctx; return tick; }
static void fixture_delay_ms(void *ctx, uint32_t ms) { (void)ctx; tick += ms; }

static void init_fixture_controller(void)
{
  MotorMock_Init(&s_motor_drv, &s_mock);
  const ClockOps clk = {
    .get_tick_ms = fixture_get_tick,
    .delay_ms    = fixture_delay_ms
  };
  DogController_Init(&s_ctrl, &s_motor_drv, NULL, NULL, &s_fixture_comm, &clk);
}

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
  while (cdc.TxState) {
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

#endif /* USB_MOTOR_FIXTURE_H */
