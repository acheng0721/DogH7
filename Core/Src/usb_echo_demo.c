/* USB FS CDC stream echo. Keep IN data alive until completion, including ZLP.
 * OUT is left unarmed (USB NAK) when the queue is full: no silent data drops.
 * The Echo firmware owns CDC IN; do not mix other CDC_Transmit_FS callers in.
 */
#include "usb_echo_demo.h"
#include "usbd_cdc_if.h"
#include "stm32h7xx.h"
#include <string.h>

#define USB_ECHO_QUEUE_SIZE 16384U
#define USB_ECHO_QUEUE_MASK (USB_ECHO_QUEUE_SIZE - 1U)
#define USB_ECHO_TX_CHUNK 1024U

extern USBD_HandleTypeDef hUsbDeviceFS;
volatile UsbEcho_Diagnostics_t usb_echo_diagnostics;

static uint8_t queue[USB_ECHO_QUEUE_SIZE];
static uint32_t head;
static uint32_t tail;
static uint32_t tx_length;
static uint8_t *receive_buffer;
static const uint8_t *pending_data;
static uint32_t pending_length;
static uint8_t receive_armed;
static uint8_t backpressured;

/* USB IRQ context, or main with only OTG_FS_IRQn disabled. */
static void pump(void)
{
  if ((usb_echo_diagnostics.configured == 0U) ||
      (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) ||
      (hUsbDeviceFS.pClassData == NULL)) return;

  uint32_t free_bytes = USB_ECHO_QUEUE_SIZE - (head - tail);
  if ((pending_length != 0U) && (free_bytes >= pending_length))
  {
    uint32_t offset = head & USB_ECHO_QUEUE_MASK;
    uint32_t first = USB_ECHO_QUEUE_SIZE - offset;
    if (first > pending_length) first = pending_length;
    memcpy(&queue[offset], pending_data, first);
    memcpy(queue, pending_data + first, pending_length - first);
    head += pending_length;
    pending_length = 0U;
    free_bytes = USB_ECHO_QUEUE_SIZE - (head - tail);
    usb_echo_diagnostics.queued_bytes = head - tail;
    if ((head - tail) > usb_echo_diagnostics.max_queued_bytes)
      usb_echo_diagnostics.max_queued_bytes = head - tail;
  }

  if (receive_armed == 0U)
  {
    if ((pending_length == 0U) && (free_bytes >= CDC_DATA_FS_MAX_PACKET_SIZE))
    {
      if ((USBD_CDC_SetRxBuffer(&hUsbDeviceFS, receive_buffer) == USBD_OK) &&
          (USBD_CDC_ReceivePacket(&hUsbDeviceFS) == USBD_OK))
      {
        receive_armed = 1U;
        backpressured = 0U;
      }
      else usb_echo_diagnostics.api_error_count++;
    }
    else if (backpressured == 0U)
    {
      backpressured = 1U;
      usb_echo_diagnostics.backpressure_count++;
    }
  }

  USBD_CDC_HandleTypeDef *cdc = hUsbDeviceFS.pClassData;
  if ((tx_length == 0U) && (head != tail) && (cdc->TxState == 0U))
  {
    uint32_t offset = tail & USB_ECHO_QUEUE_MASK;
    uint32_t length = head - tail;
    if (length > USB_ECHO_QUEUE_SIZE - offset) length = USB_ECHO_QUEUE_SIZE - offset;
    if (length > USB_ECHO_TX_CHUNK) length = USB_ECHO_TX_CHUNK;
    tx_length = length;
    if ((USBD_CDC_SetTxBuffer(&hUsbDeviceFS, &queue[offset], length) != USBD_OK) ||
        (USBD_CDC_TransmitPacket(&hUsbDeviceFS) != USBD_OK))
    {
      tx_length = 0U;
      usb_echo_diagnostics.api_error_count++;
    }
  }
}

void UsbEcho_Configure(uint8_t *rx_buffer)
{
  usb_echo_diagnostics.aborted_bytes += head - tail + pending_length;
  head = tail = tx_length = pending_length = 0U;
  receive_buffer = rx_buffer;
  /* USBD_CDC_Init arms the first OUT packet after this callback returns. */
  receive_armed = 1U;
  backpressured = 0U;
  usb_echo_diagnostics.queued_bytes = 0U;
  usb_echo_diagnostics.configured = 1U;
  usb_echo_diagnostics.configure_count++;
}

void UsbEcho_Deconfigure(void)
{
  usb_echo_diagnostics.aborted_bytes += head - tail + pending_length;
  head = tail = tx_length = pending_length = 0U;
  receive_armed = 0U;
  usb_echo_diagnostics.queued_bytes = 0U;
  usb_echo_diagnostics.configured = 0U;
  usb_echo_diagnostics.deconfigure_count++;
}

void UsbEcho_Receive(const uint8_t *data, uint32_t length)
{
  receive_armed = 0U;
  usb_echo_diagnostics.received_packets++;
  usb_echo_diagnostics.received_bytes += length;
  /* The FS OUT endpoint accepts at most 64 bytes per receive completion. */
  if ((pending_length != 0U) || (length > CDC_DATA_FS_MAX_PACKET_SIZE))
  {
    usb_echo_diagnostics.api_error_count++;
    usb_echo_diagnostics.aborted_bytes += length;
  }
  else
  {
    pending_data = data;
    pending_length = length;
  }
  pump();
}

void UsbEcho_TransmitComplete(void)
{
  tail += tx_length;
  usb_echo_diagnostics.transmitted_bytes += tx_length;
  tx_length = 0U;
  usb_echo_diagnostics.queued_bytes = head - tail;
  pump();
}

void UsbEcho_Service(void)
{
  /* Serialize with reset/OUT/IN callbacks, without masking UART or SysTick. */
  if (NVIC_GetEnableIRQ(OTG_FS_IRQn) != 0U)
  {
    NVIC_DisableIRQ(OTG_FS_IRQn);
    pump();
    NVIC_EnableIRQ(OTG_FS_IRQn);
  }
}
