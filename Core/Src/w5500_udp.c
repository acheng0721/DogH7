/* W5500 socket 0, UDP, SPI variable-length data mode. No software IP stack. */
#include "w5500_udp.h"
#include "motor_network_config.h"
#include "main.h"
#include "spi.h"
#include <stddef.h>
#include <string.h>

#define BLOCK_COMMON       0U
#define BLOCK_SOCKET0      1U
#define BLOCK_TX0          2U
#define BLOCK_RX0          3U
#define REG_GATEWAY        0x0001U
#define REG_SUBNET         0x0005U
#define REG_MAC            0x0009U
#define REG_IP             0x000FU
#define REG_RETRY_TIME     0x0019U
#define REG_RETRY_COUNT    0x001BU
#define REG_PHY            0x002EU
#define REG_VERSION        0x0039U
#define SN_MODE            0x0000U
#define SN_COMMAND         0x0001U
#define SN_INTERRUPT       0x0002U
#define SN_STATUS          0x0003U
#define SN_PORT            0x0004U
#define SN_DEST_IP         0x000CU
#define SN_DEST_PORT       0x0010U
#define SN_RX_SIZE         0x001EU
#define SN_TX_SIZE         0x001FU
#define SN_TX_FREE         0x0020U
#define SN_TX_WRITE        0x0024U
#define SN_RX_RECEIVED     0x0026U
#define SN_RX_READ         0x0028U
#define COMMAND_OPEN       0x01U
#define COMMAND_CLOSE      0x10U
#define COMMAND_SEND       0x20U
#define COMMAND_RECEIVE    0x40U
#define INTERRUPT_SEND_OK  0x10U
#define INTERRUPT_TIMEOUT  0x08U
#define STATUS_UDP         0x22U
#define BUFFER_SIZE        16384U
#define TRANSFER_MAX       128U
/* HAL uses whole SysTick ticks: 1 ms may expire at the next tick boundary. */
#define SPI_TIMEOUT_MS     2U
#define RETRY_MS           100U
#define SEND_TIMEOUT_MS    500U
#define COMMAND_TIMEOUT_MS 20U
#define HARD_RESET_MIN_MS  5000U
#define HEALTH_CHECK_MS    1000U
#define MAX_RECOVERY_FAILURES 3U

typedef enum { RESET_LOW, RESET_WAIT, CLOSE_WAIT, OPEN_WAIT, RUNNING, RETRY_WAIT } State_t;
static State_t state;
static uint32_t next_tick;
static uint32_t next_link_tick;
static uint32_t send_tick;
static uint32_t command_tick;
static uint32_t last_reset_tick;
static uint32_t next_health_tick;
static uint32_t recovery_failures;
static uint8_t send_pending;
static uint8_t command_busy;
static uint8_t spi_recovery_needed;
W5500_Diagnostics_t w5500_diagnostics;

/* A peer/UDP failure must not disturb the PHY or restart auto-negotiation. */
static void fail(W5500_Error_t reason, uint32_t now)
{
  w5500_diagnostics.last_error = (uint32_t)reason;
  if (reason == W5500_ERROR_LINK_DOWN) w5500_diagnostics.link_down_count++;
  else if (reason == W5500_ERROR_TX_TIMEOUT) w5500_diagnostics.tx_timeout_count++;
  else w5500_diagnostics.io_error_count++;
  if (reason == W5500_ERROR_CONFIG) w5500_diagnostics.config_error_count++;
  if (reason == W5500_ERROR_VERSION) w5500_diagnostics.version_error_count++;
  if (reason == W5500_ERROR_COMMAND_TIMEOUT) w5500_diagnostics.command_timeout_count++;
  if (state != RUNNING) recovery_failures++;
  else recovery_failures = 0U;
  w5500_diagnostics.ready = 0U;
  send_pending = 0U;
  command_busy = 0U;
  state = RETRY_WAIT;
  next_tick = now + RETRY_MS;
}

/* One bounded full-duplex transfer keeps CS low for header and payload. */
static uint8_t transfer(uint8_t block, uint16_t address, uint8_t write,
                         uint8_t *data, uint16_t length)
{
  uint8_t tx[TRANSFER_MAX + 3U] = {0};
  uint8_t rx[TRANSFER_MAX + 3U];
  if ((length == 0U) || (length > TRANSFER_MAX))
  {
    return 0U;
  }
  tx[0] = (uint8_t)(address >> 8);
  tx[1] = (uint8_t)address;
  tx[2] = (uint8_t)((block << 3) | ((write != 0U) ? 0x04U : 0U));
  if (write != 0U)
  {
    memcpy(&tx[3], data, length);
  }
  HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_RESET);
  HAL_StatusTypeDef result = HAL_SPI_TransmitReceive(
      &hspi1, tx, rx, (uint16_t)(length + 3U), SPI_TIMEOUT_MS);
  HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_SET);
  if (result != HAL_OK)
  {
    w5500_diagnostics.last_hal_status = (uint32_t)result;
    w5500_diagnostics.last_spi_error = HAL_SPI_GetError(&hspi1);
    spi_recovery_needed = 1U;
    fail(W5500_ERROR_SPI, HAL_GetTick());
    return 0U;
  }
  if (write == 0U)
  {
    memcpy(data, &rx[3], length);
  }
  return 1U;
}

static uint8_t read8(uint8_t block, uint16_t address, uint8_t *value)
{
  return transfer(block, address, 0U, value, 1U);
}

static uint8_t write8(uint8_t block, uint16_t address, uint8_t value)
{
  return transfer(block, address, 1U, &value, 1U);
}

static uint8_t read16(uint16_t address, uint16_t *value)
{
  uint8_t bytes[2];
  if (!transfer(BLOCK_SOCKET0, address, 0U, bytes, sizeof(bytes))) return 0U;
  *value = (uint16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
  return 1U;
}

static uint8_t write16(uint16_t address, uint16_t value)
{
  uint8_t bytes[2] = {(uint8_t)(value >> 8), (uint8_t)value};
  return transfer(BLOCK_SOCKET0, address, 1U, bytes, sizeof(bytes));
}

/* RX_RSR/TX_FSR change asynchronously; never spin indefinitely for stability. */
static uint8_t read_count(uint16_t address, uint16_t *value)
{
  uint16_t previous;
  if (!read16(address, &previous)) return 0U;
  for (unsigned attempt = 0U; attempt < 3U; attempt++)
  {
    if (!read16(address, value)) return 0U;
    if (*value == previous) return 1U;
    previous = *value;
  }
  return 0U;
}

static uint8_t ring_transfer(uint8_t block, uint16_t pointer, uint8_t write,
                              uint8_t *data, uint16_t length)
{
  uint16_t offset = pointer % BUFFER_SIZE;
  while (length != 0U)
  {
    uint16_t chunk = (uint16_t)(BUFFER_SIZE - offset);
    if (chunk > TRANSFER_MAX) chunk = TRANSFER_MAX;
    if (chunk > length) chunk = length;
    if (!transfer(block, offset, write, data, chunk)) return 0U;
    length = (uint16_t)(length - chunk);
    data += chunk;
    offset = (uint16_t)((offset + chunk) % BUFFER_SIZE);
  }
  return 1U;
}

static uint8_t verify(uint8_t block, uint16_t address,
                        const uint8_t *expected, uint16_t length)
{
  uint8_t actual[18];
  if ((length > sizeof(actual)) ||
      !transfer(block, address, 0U, actual, length)) return 0U;
  if (memcmp(actual, expected, length) != 0)
  {
    fail(W5500_ERROR_CONFIG, HAL_GetTick());
    return 0U;
  }
  return 1U;
}

static uint8_t network_config(uint8_t write)
{
  uint8_t gateway[] = MOTOR_NET_GATEWAY;
  uint8_t subnet[] = MOTOR_NET_SUBNET;
  uint8_t mac[] = MOTOR_NET_MAC;
  uint8_t ip[] = MOTOR_NET_IP;
  uint8_t config[18];
  uint8_t retry[] = {0x03U, 0xE8U, 2U}; /* 100 ms ARP retry, two retries. */
  memcpy(config, gateway, 4U);
  memcpy(config + 4U, subnet, 4U);
  memcpy(config + 8U, mac, 6U);
  memcpy(config + 14U, ip, 4U);
  if (!read8(BLOCK_COMMON, REG_VERSION, &w5500_diagnostics.chip_version)) return 0U;
  if (w5500_diagnostics.chip_version != 0x04U)
  {
    fail(W5500_ERROR_VERSION, HAL_GetTick());
    return 0U;
  }
  if ((write != 0U) &&
      (!transfer(BLOCK_COMMON, REG_GATEWAY, 1U, config, sizeof(config)) ||
       !transfer(BLOCK_COMMON, REG_RETRY_TIME, 1U, retry, sizeof(retry)))) return 0U;
  return verify(BLOCK_COMMON, REG_GATEWAY, config, sizeof(config)) &&
         verify(BLOCK_COMMON, REG_RETRY_TIME, retry, sizeof(retry));
}

static uint8_t open_socket(void)
{
  uint8_t sizes[] = {BUFFER_SIZE / 1024U, BUFFER_SIZE / 1024U};
  uint8_t mode = 0x02U;
  uint8_t port[] = {(uint8_t)(MOTOR_NET_PORT >> 8), (uint8_t)MOTOR_NET_PORT};
  for (uint8_t socket = 0U; socket < 8U; socket++)
  {
    uint8_t block = (uint8_t)(1U + socket * 4U);
    /* Release the reset-default buffers before assigning all RAM to socket 0. */
    if (!write8(block, SN_RX_SIZE, 0U) ||
        !write8(block, SN_TX_SIZE, 0U)) return 0U;
  }
  return write8(BLOCK_SOCKET0, SN_RX_SIZE, BUFFER_SIZE / 1024U) &&
         write8(BLOCK_SOCKET0, SN_TX_SIZE, BUFFER_SIZE / 1024U) &&
         write8(BLOCK_SOCKET0, SN_MODE, 0x02U) &&
         write16(SN_PORT, MOTOR_NET_PORT) &&
         verify(BLOCK_SOCKET0, SN_RX_SIZE, sizes, sizeof(sizes)) &&
         verify(BLOCK_SOCKET0, SN_MODE, &mode, sizeof(mode)) &&
         verify(BLOCK_SOCKET0, SN_PORT, port, sizeof(port)) &&
         write8(BLOCK_SOCKET0, SN_INTERRUPT, 0xFFU) &&
         write8(BLOCK_SOCKET0, SN_COMMAND, COMMAND_OPEN);
}

static uint8_t verify_socket(void)
{
  uint8_t sizes[] = {BUFFER_SIZE / 1024U, BUFFER_SIZE / 1024U};
  uint8_t mode = 0x02U;
  uint8_t port[] = {(uint8_t)(MOTOR_NET_PORT >> 8), (uint8_t)MOTOR_NET_PORT};
  return verify(BLOCK_SOCKET0, SN_RX_SIZE, sizes, sizeof(sizes)) &&
         verify(BLOCK_SOCKET0, SN_MODE, &mode, sizeof(mode)) &&
         verify(BLOCK_SOCKET0, SN_PORT, port, sizeof(port));
}

static void close_socket(uint32_t now)
{
  if (!write8(BLOCK_SOCKET0, SN_COMMAND, COMMAND_CLOSE)) return;
  state = CLOSE_WAIT;
  next_tick = now + COMMAND_TIMEOUT_MS;
}

void W5500_UDP_Init(uint32_t now)
{
  w5500_diagnostics.ready = 0U;
  w5500_diagnostics.link_up = 0U;
  w5500_diagnostics.reset_count++;
  send_pending = 0U;
  command_busy = 0U;
  recovery_failures = 0U;
  last_reset_tick = now;
  HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(W5500_RST_GPIO_Port, W5500_RST_Pin, GPIO_PIN_RESET);
  state = RESET_LOW;
  next_tick = now + 2U;
}

void W5500_UDP_Poll(uint32_t now)
{
  uint8_t value, command;
  if (state != RUNNING)
  {
    switch (state)
    {
      case RESET_LOW:
        if ((int32_t)(now - next_tick) < 0) return;
        HAL_GPIO_WritePin(W5500_RST_GPIO_Port, W5500_RST_Pin, GPIO_PIN_SET);
        state = RESET_WAIT;
        next_tick = now + 50U;
        return;
      case RESET_WAIT:
        if ((int32_t)(now - next_tick) < 0) return;
        if (network_config(1U)) close_socket(now);
        return;
      case CLOSE_WAIT:
        if (!read8(BLOCK_SOCKET0, SN_COMMAND, &command) ||
            !read8(BLOCK_SOCKET0, SN_STATUS, &value)) return;
        if ((command != 0U) || (value != 0U))
        {
          if ((int32_t)(now - next_tick) >= 0)
            fail(W5500_ERROR_COMMAND_TIMEOUT, now);
          return;
        }
        if (open_socket())
        {
          state = OPEN_WAIT;
          next_tick = HAL_GetTick() + COMMAND_TIMEOUT_MS;
        }
        return;
      case OPEN_WAIT:
        if (!read8(BLOCK_SOCKET0, SN_COMMAND, &command) ||
            !read8(BLOCK_SOCKET0, SN_STATUS, &value)) return;
        w5500_diagnostics.socket_status = value;
        if ((command != 0U) || (value != STATUS_UDP))
        {
          if ((int32_t)(now - next_tick) >= 0)
            fail(W5500_ERROR_COMMAND_TIMEOUT, now);
          return;
        }
        state = RUNNING;
        recovery_failures = 0U;
        next_link_tick = now;
        next_health_tick = now + HEALTH_CHECK_MS;
        break;
      case RETRY_WAIT:
        if ((int32_t)(now - next_tick) < 0) return;
        /* Escalate only after repeated recovery failures, with a PHY reset cooldown. */
        if ((recovery_failures >= MAX_RECOVERY_FAILURES) &&
            ((uint32_t)(now - last_reset_tick) >= HARD_RESET_MIN_MS))
        {
          W5500_UDP_Init(now);
          return;
        }
        if (spi_recovery_needed != 0U)
        {
          w5500_diagnostics.spi_recovery_count++;
          if (SPI1_Recover() != HAL_OK)
          {
            fail(W5500_ERROR_SPI, now);
            return;
          }
          spi_recovery_needed = 0U;
        }
        if (network_config(1U))
        {
          w5500_diagnostics.socket_recovery_count++;
          close_socket(HAL_GetTick());
        }
        return;
      default: return;
    }
  }
  if ((int32_t)(now - next_link_tick) >= 0)
  {
    next_link_tick = now + 20U;
    if (!read8(BLOCK_COMMON, REG_PHY, &value)) return;
    if (((value & 1U) == 0U) && (w5500_diagnostics.link_up != 0U))
    {
      /* Flush old commands through socket CLOSE, leaving the PHY untouched. */
      w5500_diagnostics.link_up = 0U;
      fail(W5500_ERROR_LINK_DOWN, now);
      return;
    }
    w5500_diagnostics.link_up = value & 1U;
  }
  if (!read8(BLOCK_SOCKET0, SN_STATUS, &value)) return;
  w5500_diagnostics.socket_status = value;
  if (value != STATUS_UDP)
  {
    fail(W5500_ERROR_SOCKET, now);
    return;
  }
  if (!read8(BLOCK_SOCKET0, SN_COMMAND, &command)) return;
  if (command == 0U) command_busy = 0U;
  else if (command_busy == 0U)
  {
    command_busy = 1U;
    command_tick = now;
  }
  else if ((uint32_t)(now - command_tick) >= COMMAND_TIMEOUT_MS)
  {
    fail(W5500_ERROR_COMMAND_TIMEOUT, now);
    return;
  }
  if ((int32_t)(now - next_health_tick) >= 0)
  {
    next_health_tick = now + HEALTH_CHECK_MS;
    if (!network_config(0U) || !verify_socket()) return;
  }
  w5500_diagnostics.ready = w5500_diagnostics.link_up;
  if (send_pending != 0U)
  {
    if (!read8(BLOCK_SOCKET0, SN_INTERRUPT, &value)) return;
    if ((value & INTERRUPT_TIMEOUT) != 0U)
    {
      fail(W5500_ERROR_TX_TIMEOUT, now);
      return;
    }
    if ((value & INTERRUPT_SEND_OK) != 0U)
    {
      if (!write8(BLOCK_SOCKET0, SN_INTERRUPT, INTERRUPT_SEND_OK)) return;
      send_pending = 0U;
      w5500_diagnostics.tx_packet_count++;
    }
    else if ((uint32_t)(now - send_tick) >= SEND_TIMEOUT_MS)
    {
      fail(W5500_ERROR_TX_TIMEOUT, now);
    }
  }
}

uint8_t W5500_UDP_IsReady(void)
{
  return w5500_diagnostics.ready;
}

int W5500_UDP_Receive(uint8_t *data, uint16_t capacity, uint16_t *length,
                      W5500_Endpoint_t *source)
{
  uint8_t command;
  uint8_t header[8];
  uint16_t available, pointer, payload;
  if (!W5500_UDP_IsReady() || (data == NULL) || (source == NULL) ||
      (length == NULL)) return 0;
  if (!read8(BLOCK_SOCKET0, SN_COMMAND, &command) || (command != 0U) ||
      !read_count(SN_RX_RECEIVED, &available) || (available < sizeof(header))) return 0;
  if (!read16(SN_RX_READ, &pointer) ||
      !ring_transfer(BLOCK_RX0, pointer, 0U, header, sizeof(header))) return 0;
  payload = (uint16_t)(((uint16_t)header[6] << 8) | header[7]);
  if ((payload > BUFFER_SIZE - sizeof(header)) || (available > BUFFER_SIZE))
  {
    fail(W5500_ERROR_RX_FRAME, HAL_GetTick());
    return 0;
  }
  if (available < payload + sizeof(header)) return 0;
  if ((payload <= capacity) && (payload <= W5500_UDP_MAX_PAYLOAD) &&
      !ring_transfer(BLOCK_RX0, (uint16_t)(pointer + sizeof(header)),
                     0U, data, payload)) return 0;
  if (!write16(SN_RX_READ, (uint16_t)(pointer + sizeof(header) + payload)) ||
      !write8(BLOCK_SOCKET0, SN_COMMAND, COMMAND_RECEIVE)) return 0;
  if ((payload > capacity) || (payload > W5500_UDP_MAX_PAYLOAD))
  {
    w5500_diagnostics.rx_dropped_count++;
    return -1;
  }
  memcpy(source->ip, header, sizeof(source->ip));
  source->port = (uint16_t)(((uint16_t)header[4] << 8) | header[5]);
  *length = payload;
  w5500_diagnostics.rx_packet_count++;
  return 1;
}

uint8_t W5500_UDP_Send(const uint8_t *data, uint16_t length,
                       const W5500_Endpoint_t *destination, uint32_t now)
{
  uint8_t command;
  uint16_t available, pointer;
  if (!W5500_UDP_IsReady() || (send_pending != 0U) || (data == NULL) ||
      (destination == NULL) || (destination->port == 0U) ||
      (length == 0U) || (length > W5500_UDP_MAX_PAYLOAD)) return 0U;
  if (!read8(BLOCK_SOCKET0, SN_COMMAND, &command) || (command != 0U) ||
      !read_count(SN_TX_FREE, &available) || (available < length)) return 0U;
  uint8_t ip[4];
  memcpy(ip, destination->ip, sizeof(ip));
  if (!transfer(BLOCK_SOCKET0, SN_DEST_IP, 1U, ip, sizeof(ip)) ||
      !write16(SN_DEST_PORT, destination->port) ||
      !read16(SN_TX_WRITE, &pointer) ||
      !ring_transfer(BLOCK_TX0, pointer, 1U, (uint8_t *)data, length) ||
      !write16(SN_TX_WRITE, (uint16_t)(pointer + length)) ||
      !write8(BLOCK_SOCKET0, SN_INTERRUPT, INTERRUPT_SEND_OK | INTERRUPT_TIMEOUT) ||
      !write8(BLOCK_SOCKET0, SN_COMMAND, COMMAND_SEND)) return 0U;
  send_pending = 1U;
  send_tick = now;
  return 1U;
}
