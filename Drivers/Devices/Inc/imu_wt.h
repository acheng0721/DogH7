#ifndef IMU_WT_H
#define IMU_WT_H

#include <stdbool.h>
#include <stdint.h>
#include "imu_driver.h"

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_WT_RX_CAPACITY (512U)

typedef struct {
  uint8_t rx_buffer[IMU_WT_RX_CAPACITY];
  uint32_t rx_at[IMU_WT_RX_CAPACITY];
  volatile uint16_t head;
  volatile uint16_t tail;
  volatile bool reset_pending;
  volatile bool rearm_pending;
  volatile uint32_t rx_bytes;
  volatile uint32_t uart_errors;
  volatile uint32_t dropped_bytes;
  volatile uint32_t last_error;
  WtImuParser parser;
  bool initialized;
} ImuWtCtx;

extern const ImuOps g_imu_wt_ops;

void ImuWt_Bind(ImuDevice *dev, ImuWtCtx *ctx);

#ifdef __cplusplus
}
#endif

#endif /* IMU_WT_H */
