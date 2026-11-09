#ifndef W5500_UDP_H
#define W5500_UDP_H

#include <stdint.h>

/* Transport capacity; the current motor command parser still accepts A/B only. */
#define W5500_UDP_MAX_PAYLOAD (512U)

typedef struct
{
  uint8_t ip[4];
  uint16_t port;
} W5500_Endpoint_t;

typedef enum
{
  W5500_ERROR_NONE = 0,
  W5500_ERROR_SPI,
  W5500_ERROR_VERSION,
  W5500_ERROR_CONFIG,
  W5500_ERROR_SOCKET,
  W5500_ERROR_COMMAND_TIMEOUT,
  W5500_ERROR_LINK_DOWN,
  W5500_ERROR_TX_TIMEOUT,
  W5500_ERROR_RX_FRAME
} W5500_Error_t;

typedef struct
{
  uint8_t chip_version;
  uint8_t link_up;
  uint8_t ready;
  uint8_t socket_status;
  uint32_t reset_count;
  uint32_t io_error_count;
  uint32_t rx_packet_count;
  uint32_t rx_dropped_count;
  uint32_t tx_packet_count;
  uint32_t tx_timeout_count;
  uint32_t socket_recovery_count;
  uint32_t spi_recovery_count;
  uint32_t link_down_count;
  uint32_t config_error_count;
  uint32_t command_timeout_count;
  uint32_t version_error_count;
  uint32_t last_error;
  uint32_t last_hal_status;
  uint32_t last_spi_error;
} W5500_Diagnostics_t;

extern W5500_Diagnostics_t w5500_diagnostics;

/* Call only from the main loop, after MX_GPIO_Init and MX_SPI1_Init. */
void W5500_UDP_Init(uint32_t now);
void W5500_UDP_Poll(uint32_t now);
uint8_t W5500_UDP_IsReady(void);
/* 1 = whole datagram received, 0 = none, -1 = oversized datagram discarded. */
int W5500_UDP_Receive(uint8_t *data, uint16_t capacity, uint16_t *length,
                      W5500_Endpoint_t *source);
/* Returns immediately without waiting for ARP or transmission completion. */
uint8_t W5500_UDP_Send(const uint8_t *data, uint16_t length,
                       const W5500_Endpoint_t *destination, uint32_t now);

#endif
