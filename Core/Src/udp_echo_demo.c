/* Byte-for-byte UDP echo. No motor protocol parsing or CAN transmission. */
#include "udp_echo_demo.h"
#include "w5500_udp.h"
#include <string.h>

static uint8_t payload[W5500_UDP_MAX_PAYLOAD];
static uint16_t payload_length;
static W5500_Endpoint_t peer;
static uint8_t pending;
UdpEcho_Diagnostics_t udp_echo_diagnostics;

void UdpEcho_Init(void)
{
  pending = 0U;
  payload_length = 0U;
  memset(&udp_echo_diagnostics, 0, sizeof(udp_echo_diagnostics));
}

void UdpEcho_Service(uint32_t now)
{
  W5500_UDP_Poll(now);
  if (!W5500_UDP_IsReady())
  {
    if (pending != 0U) udp_echo_diagnostics.dropped_count++;
    pending = 0U;
    return;
  }

  /* Keep the payload and source endpoint until the previous send has completed. */
  if (pending == 0U)
  {
    int received = W5500_UDP_Receive(payload, sizeof(payload), &payload_length, &peer);
    if (received < 0)
    {
      udp_echo_diagnostics.dropped_count++;
      return;
    }
    if (received == 0) return;
    udp_echo_diagnostics.received_count++;
    /* The current W5500 send API accepts nonempty data and a nonzero UDP port. */
    if ((payload_length == 0U) || (peer.port == 0U))
    {
      udp_echo_diagnostics.dropped_count++;
      return;
    }
    pending = 1U;
  }

  if (W5500_UDP_Send(payload, payload_length, &peer, now))
  {
    pending = 0U;
    udp_echo_diagnostics.queued_count++;
  }
}
