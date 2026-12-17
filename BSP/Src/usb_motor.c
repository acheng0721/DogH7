/* CDC OUT -> main-loop RX queue; main-loop messages -> CDC IN TX queue.
 * Only this module owns CDC IN in motor builds. No CAN or parsing in USB IRQ.
 */
#include "usb_motor.h"
#include "usbd_cdc_if.h"
#include "stm32h7xx.h"
#include <string.h>

#define RX_SIZE 1024U
#define TX_SIZE 8192U /* Entire worst-case twelve-axis report must fit atomically. */
#define TX_CHUNK 256U
extern USBD_HandleTypeDef hUsbDeviceFS;
volatile UsbMotorDiagnostics usb_motor_diagnostics;
static uint8_t rx[RX_SIZE], tx[TX_SIZE];
static uint32_t rx_head, rx_tail, tx_head, tx_tail, tx_length;
static uint8_t *receive_buffer;
static uint8_t receive_armed, backpressured;

static uint32_t lock(void)
{
  uint32_t enabled = NVIC_GetEnableIRQ(OTG_FS_IRQn);
  NVIC_DisableIRQ(OTG_FS_IRQn);
  return enabled;
}
static void unlock(uint32_t enabled)
{
  if (enabled != 0U) NVIC_EnableIRQ(OTG_FS_IRQn);
}

int UsbMotor_Connected(void)
{
  return usb_motor_diagnostics.configured != 0U &&
         hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED &&
         hUsbDeviceFS.pClassData != NULL;
}
uint32_t UsbMotor_Session(void) { return usb_motor_diagnostics.session; }

/* Called from USB IRQ, or with that IRQ disabled by the main loop. */
static void pump(void)
{
  if (!UsbMotor_Connected()) return;
  if (receive_armed == 0U)
  {
    if (RX_SIZE - (rx_head - rx_tail) >= CDC_DATA_FS_MAX_PACKET_SIZE)
    {
      if (USBD_CDC_SetRxBuffer(&hUsbDeviceFS, receive_buffer) == USBD_OK &&
          USBD_CDC_ReceivePacket(&hUsbDeviceFS) == USBD_OK)
      { receive_armed = 1U; backpressured = 0U; }
      else usb_motor_diagnostics.api_error_count++;
    }
    else if (backpressured == 0U)
    {
      backpressured = 1U;
      usb_motor_diagnostics.rx_backpressure_count++;
    }
  }
  USBD_CDC_HandleTypeDef *cdc = hUsbDeviceFS.pClassData;
  if (tx_length == 0U && tx_head != tx_tail && cdc->TxState == 0U)
  {
    uint32_t offset = tx_tail & (TX_SIZE - 1U);
    uint32_t n = tx_head - tx_tail;
    if (n > TX_SIZE - offset) n = TX_SIZE - offset;
    if (n > TX_CHUNK) n = TX_CHUNK;
    tx_length = n;
    if (USBD_CDC_SetTxBuffer(&hUsbDeviceFS, &tx[offset], n) != USBD_OK ||
        USBD_CDC_TransmitPacket(&hUsbDeviceFS) != USBD_OK)
    { tx_length = 0U; usb_motor_diagnostics.api_error_count++; }
  }
}

void UsbMotor_Configure(uint8_t *rx_buffer)
{
  rx_head = rx_tail = tx_head = tx_tail = tx_length = 0U;
  receive_buffer = rx_buffer;
  receive_armed = 1U; /* Class driver arms the initial OUT after Init returns. */
  backpressured = 0U;
  usb_motor_diagnostics.session++;
  usb_motor_diagnostics.configured = 1U;
}
void UsbMotor_Deconfigure(void)
{
  usb_motor_diagnostics.configured = 0U;
  usb_motor_diagnostics.session++;
  rx_head = rx_tail = tx_head = tx_tail = tx_length = 0U;
  receive_armed = backpressured = 0U;
}
void UsbMotor_Receive(const uint8_t *data, uint32_t length)
{
  receive_armed = 0U;
  usb_motor_diagnostics.received_bytes += length;
  if (length > CDC_DATA_FS_MAX_PACKET_SIZE || length > RX_SIZE - (rx_head - rx_tail))
  {
    /* Invalidate the entire stream if the endpoint contract is violated. */
    rx_tail = rx_head;
    usb_motor_diagnostics.session++;
    usb_motor_diagnostics.rx_error_count++;
  }
  else
  {
    for (uint32_t i = 0U; i < length; i++) rx[rx_head++ & (RX_SIZE - 1U)] = data[i];
  }
  pump();
}
void UsbMotor_TransmitComplete(void)
{
  tx_tail += tx_length;
  usb_motor_diagnostics.transmitted_bytes += tx_length;
  tx_length = 0U;
  pump();
}
void UsbMotor_Service(void)
{
  uint32_t enabled = lock();
  pump();
  unlock(enabled);
}
uint32_t UsbMotor_Read(uint8_t *data, uint32_t capacity, uint32_t *session)
{
  uint32_t enabled = lock();
  uint32_t n = UsbMotor_Connected() ? rx_head - rx_tail : 0U;
  if (n > capacity) n = capacity;
  for (uint32_t i = 0U; i < n; i++) data[i] = rx[rx_tail++ & (RX_SIZE - 1U)];
  *session = usb_motor_diagnostics.session;
  pump();
  unlock(enabled);
  return n;
}
int UsbMotor_Send(const char *data, uint32_t length)
{
  uint32_t enabled = lock();
  int accepted = UsbMotor_Connected() && length <= TX_SIZE - (tx_head - tx_tail);
  if (accepted)
  {
    for (uint32_t i = 0U; i < length; i++) tx[tx_head++ & (TX_SIZE - 1U)] = (uint8_t)data[i];
    pump();
  }
  else usb_motor_diagnostics.tx_dropped_messages++;
  unlock(enabled);
  return accepted;
}
void UsbMotor_DiscardInput(void)
{
  uint32_t enabled = lock();
  rx_tail = rx_head;
  usb_motor_diagnostics.session++;
  pump();
  unlock(enabled);
}
