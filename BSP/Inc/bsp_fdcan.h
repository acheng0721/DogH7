#ifndef BSP_FDCAN_H
#define BSP_FDCAN_H

#include <stdint.h>
#include "bsp_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_CAN_BUS_1         (0U)
#define BSP_CAN_BUS_2         (1U)
#define BSP_CAN_MAX_FRAME_LEN (64U)

typedef struct {
  uint32_t id;
  uint8_t is_extended;
  uint8_t is_remote;
  uint8_t length;
  uint8_t data[BSP_CAN_MAX_FRAME_LEN];
} BspCanFrame;

typedef struct {
  uint32_t tx_error_cnt;
  uint32_t rx_error_cnt;
  uint32_t bus_off;
  uint32_t last_error_code;
  uint32_t data_last_error_code;
} BspCanStatus;

BspStatus Bsp_FdcanStart(uint8_t bus);
BspStatus Bsp_FdcanRestart(uint8_t bus);
BspStatus Bsp_FdcanSend(uint8_t bus, uint16_t std_id, uint8_t length, const uint8_t *data);
int Bsp_FdcanReceive(uint8_t bus, BspCanFrame *out_frame);
uint32_t Bsp_FdcanGetError(uint8_t bus);
BspStatus Bsp_FdcanGetStatus(uint8_t bus, BspCanStatus *out_status);

/* TX FIFO buffer tracking for synchronous flash-write confirmation (e.g., Drive Zero). */
uint32_t Bsp_FdcanGetLatestTxBuffer(uint8_t bus);
int Bsp_FdcanIsTxBufferPending(uint8_t bus, uint32_t tx_buffer);
BspStatus Bsp_FdcanAbortTxRequest(uint8_t bus, uint32_t tx_buffer);
int Bsp_FdcanIsTxBufferOccurred(uint8_t bus, uint32_t tx_buffer);

#ifdef __cplusplus
}
#endif

#endif /* BSP_FDCAN_H */
