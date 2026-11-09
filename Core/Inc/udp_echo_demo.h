#ifndef UDP_ECHO_DEMO_H
#define UDP_ECHO_DEMO_H

#include <stdint.h>

typedef struct
{
  uint32_t received_count;
  uint32_t queued_count; /* Handed to W5500; TX completion is in w5500_diagnostics. */
  uint32_t dropped_count;
} UdpEcho_Diagnostics_t;

extern UdpEcho_Diagnostics_t udp_echo_diagnostics;

/* W5500_UDP_Init must already have been called. Main-loop context only. */
void UdpEcho_Init(void);
void UdpEcho_Service(uint32_t now);

#endif
