/* Exercise the actual CDC interface callbacks and echo queue with delayed IN ACKs. */
#include "usb_echo_demo.h"
#include "usbd_cdc_if.h"
#include "stm32h7xx.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

USBD_HandleTypeDef hUsbDeviceFS;
static USBD_CDC_HandleTypeDef cdc;
static uint32_t irq_enabled = 1U;
static int armed;
static int fail_next_send;
static uint8_t expected[300000];
static uint32_t sent, delivered;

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
  assert(cdc.TxState == 0U);
  assert(cdc.TxLength > 0U && cdc.TxLength <= 1024U);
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
  /* The class driver arms OUT after the interface's Init callback. */
  USBD_CDC_ReceivePacket(&hUsbDeviceFS);
}

static void send_packet(uint32_t n)
{
  assert(armed && n <= 64U);
  for (uint32_t i = 0U; i < n; ++i)
    expected[sent + i] = (uint8_t)((sent + i) * 37U + 11U);
  memcpy(cdc.RxBuffer, &expected[sent], n);
  sent += n;
  armed = 0;
  assert(USBD_Interface_fops_FS.Receive(cdc.RxBuffer, &n) == USBD_OK);
}

static void complete_in(void)
{
  assert(cdc.TxState == 1U && delivered + cdc.TxLength <= sent);
  assert(memcmp(cdc.TxBuffer, &expected[delivered], cdc.TxLength) == 0);
  delivered += cdc.TxLength;
  cdc.TxState = 0U;
  /* The real USB class calls this only after all IN packets and optional ZLP. */
  assert(USBD_Interface_fops_FS.TransmitCplt(cdc.TxBuffer, &cdc.TxLength, 1U) == USBD_OK);
}

int main(void)
{
  assert(CDC_Transmit_FS(expected, 1) == USBD_FAIL); /* No null dereference pre-enumeration. */
  configure();
  uint8_t line[7], changed[7] = {0x00, 0x10, 0x0E, 0x00, 0, 0, 8};
  assert(USBD_Interface_fops_FS.Control(CDC_GET_LINE_CODING, line, 7) == USBD_OK);
  assert(line[0] == 0 && line[1] == 0xC2 && line[2] == 1 && line[6] == 8);
  assert(USBD_Interface_fops_FS.Control(CDC_SET_LINE_CODING, changed, 7) == USBD_OK);
  assert(USBD_Interface_fops_FS.Control(CDC_GET_LINE_CODING, line, 7) == USBD_OK);
  assert(memcmp(line, changed, 7) == 0);
  assert(USBD_Interface_fops_FS.Control(CDC_SET_LINE_CODING, line, 6) == USBD_FAIL);
  send_packet(0);
  assert(armed && cdc.TxState == 0U);

  /* Fill the queue while the host delays IN; verify no overwrite and OUT NAK. */
  while (armed) send_packet(64);
  assert(sent == 16384U && usb_echo_diagnostics.backpressure_count == 1U);
  assert(usb_echo_diagnostics.queued_bytes == 16384U);
  while (sent < 262151U || delivered < sent)
  {
    if (armed && sent < 262151U)
    {
      uint32_t n = 262151U - sent;
      send_packet(n > 64U ? 64U : n);
    }
    else complete_in();
  }
  assert(usb_echo_diagnostics.received_bytes == sent);
  assert(usb_echo_diagnostics.transmitted_bytes == delivered);
  assert(usb_echo_diagnostics.queued_bytes == 0U);
  assert(usb_echo_diagnostics.api_error_count == 0U);

  /* A transient busy result keeps bytes queued; the main-loop retry sends them. */
  fail_next_send = 1;
  send_packet(7);
  assert(cdc.TxState == 0U && usb_echo_diagnostics.queued_bytes == 7U);
  irq_enabled = 0U;
  UsbEcho_Service();
  assert(irq_enabled == 0U && cdc.TxState == 0U);
  irq_enabled = 1U;
  UsbEcho_Service();
  assert(irq_enabled == 1U && cdc.TxState == 1U);
  complete_in();

  /* Reset cancels an outstanding IN transfer and starts a fresh stream. */
  send_packet(64);
  assert(USBD_Interface_fops_FS.DeInit() == USBD_OK);
  assert(usb_echo_diagnostics.aborted_bytes == 64U);
  assert(usb_echo_diagnostics.configured == 0U);
  delivered = sent; /* The reset canceled these bytes; do not expect them on a new connection. */
  configure();
  send_packet(7);
  complete_in();
  assert(usb_echo_diagnostics.queued_bytes == 0U);
  puts("PASS: USB CDC binary echo, IN buffer lifetime, delayed host reads / OUT NAK,");
  puts("      256 KiB stream and ring wrap, control requests, busy retry and reset recovery.");
  return 0;
}
