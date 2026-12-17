#ifndef IMU_DRIVER_H
#define IMU_DRIVER_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_types.h"
#include "wt_imu_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint32_t rx_bytes;
  uint32_t uart_errors;
  uint32_t dropped_bytes;
  uint32_t last_error;
  uint32_t checksum_errors;
  uint32_t gyro_frames;
  uint32_t angle_frames;
} ImuDiagnostics;

typedef struct ImuDevice ImuDevice;

typedef struct {
  BspStatus (*init)(ImuDevice *dev);
  void (*process)(ImuDevice *dev);
  const WtImuData *(*get_data)(const ImuDevice *dev);
  ImuDiagnostics (*get_diagnostics)(const ImuDevice *dev);
  bool (*is_recovering)(const ImuDevice *dev);
} ImuOps;

struct ImuDevice {
  const ImuOps *ops;
  void *ctx;
};

#ifdef __cplusplus
}
#endif

#endif /* IMU_DRIVER_H */
