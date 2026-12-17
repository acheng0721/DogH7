#ifndef TOF_DRIVER_H
#define TOF_DRIVER_H

#include <stdint.h>
#include "bsp_types.h"
#include "vl53l0x.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint8_t initialized;
  uint8_t sample_valid;
  uint8_t model_id;
  uint8_t range_status;
  uint16_t distance_mm;
  uint16_t raw_distance_mm;
  uint32_t sample_count;
  Vl53l0xStatus last_error;
} TofSnapshot;

typedef struct TofDevice TofDevice;

typedef struct {
  BspStatus (*init)(TofDevice *dev);
  Vl53l0xStatus (*poll)(TofDevice *dev);
  void (*get_snapshot)(const TofDevice *dev, TofSnapshot *out);
  void (*mark_uninitialized)(TofDevice *dev);
} TofOps;

struct TofDevice {
  const TofOps *ops;
  void *ctx;
};

typedef struct {
  Vl53l0xDevice vl;
  uint32_t i2c_timeout_ms;
} TofVl53l0xCtx;

extern const TofOps g_tof_vl53l0x_ops;

void TofVl53l0x_Bind(TofDevice *dev, TofVl53l0xCtx *ctx, uint32_t i2c_timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* TOF_DRIVER_H */
