#ifndef VL53L0X_H
#define VL53L0X_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* VL53L0X 7-bit default address (0x29) shifted left for STM32 HAL 8-bit API. */
#define VL53L0X_DEFAULT_ADDR_7BIT  (0x29U)
#define VL53L0X_DEFAULT_ADDR_8BIT  ((uint16_t)(VL53L0X_DEFAULT_ADDR_7BIT << 1))
#define VL53L0X_MODEL_ID_EXPECTED  (0xEEU)

typedef enum
{
  VL53L0X_OK = 0,
  VL53L0X_ERR_IO = 1,
  VL53L0X_ERR_MODEL_ID = 2,
  VL53L0X_ERR_TIMEOUT = 3,
  VL53L0X_ERR_NOT_READY = 4
} Vl53l0xStatus;

typedef int (*Vl53l0xWriteFn)(void *ctx, uint16_t dev_addr_8bit, uint8_t reg,
                              const uint8_t *data, uint16_t len);
typedef int (*Vl53l0xReadFn)(void *ctx, uint16_t dev_addr_8bit, uint8_t reg,
                             uint8_t *data, uint16_t len);
typedef uint32_t (*Vl53l0xGetTickFn)(void *ctx);

typedef struct
{
  Vl53l0xWriteFn write;
  Vl53l0xReadFn read;
  Vl53l0xGetTickFn get_tick;
  void *ctx;
  uint16_t addr_8bit;
} Vl53l0xBus;

typedef struct
{
  Vl53l0xBus bus;
  uint8_t stop_variable;
  uint8_t initialized;
  uint8_t model_id;
  uint8_t range_status;
  uint8_t sample_valid;
  uint16_t distance_mm;
  uint16_t raw_distance_mm;
  uint32_t sample_count;
  uint32_t last_sample_tick;
  uint32_t io_error_count;
  Vl53l0xStatus last_error;
} Vl53l0xDevice;

/* Initialize VL53L0X (Model ID check, 2.8V I/O, SPAD map, ST tuning, VHV/Phase cal)
 * and start continuous back-to-back ranging (~33 ms period). */
Vl53l0xStatus Vl53l0x_Init(Vl53l0xDevice *dev, const Vl53l0xBus *bus);

/* Non-blocking poll for a newly completed continuous range sample.
 * Returns VL53L0X_OK when a new sample was read (check dev->sample_valid and
 * dev->distance_mm), VL53L0X_ERR_NOT_READY if measurement is still in progress,
 * or VL53L0X_ERR_IO on I2C failure. */
Vl53l0xStatus Vl53l0x_PollContinuous(Vl53l0xDevice *dev);

/* Human-readable name for the VL53L0X 4-bit range status code. */
const char *Vl53l0x_RangeStatusName(uint8_t range_status);

#ifdef __cplusplus
}
#endif

#endif /* VL53L0X_H */
