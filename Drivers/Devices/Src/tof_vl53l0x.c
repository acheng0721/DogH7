#include "tof_driver.h"
#include "bsp_i2c.h"
#include "bsp_system.h"
#include <stddef.h>
#include <string.h>

static int tof_i2c_write(void *ctx, uint16_t dev_addr_8bit, uint8_t reg,
                         const uint8_t *data, uint16_t len)
{
  const TofVl53l0xCtx *tof = (const TofVl53l0xCtx *)ctx;
  return (Bsp_I2c1MemWrite(dev_addr_8bit, reg, data, len, tof->i2c_timeout_ms) == BSP_OK) ? 0 : -1;
}

static int tof_i2c_read(void *ctx, uint16_t dev_addr_8bit, uint8_t reg,
                        uint8_t *data, uint16_t len)
{
  const TofVl53l0xCtx *tof = (const TofVl53l0xCtx *)ctx;
  return (Bsp_I2c1MemRead(dev_addr_8bit, reg, data, len, tof->i2c_timeout_ms) == BSP_OK) ? 0 : -1;
}

static uint32_t tof_get_tick(void *ctx)
{
  (void)ctx;
  return Bsp_GetTickMs();
}

static BspStatus tof_vl_init(TofDevice *dev)
{
  if (dev == NULL || dev->ctx == NULL) return BSP_INVALID_PARAM;
  TofVl53l0xCtx *ctx = (TofVl53l0xCtx *)dev->ctx;
  const Vl53l0xBus bus = {
    .write     = tof_i2c_write,
    .read      = tof_i2c_read,
    .get_tick  = tof_get_tick,
    .ctx       = ctx,
    .addr_8bit = VL53L0X_DEFAULT_ADDR_8BIT
  };
  Bsp_I2c1RecoverIfBusy();
  return (Vl53l0x_Init(&ctx->vl, &bus) == VL53L0X_OK) ? BSP_OK : BSP_ERROR;
}

static Vl53l0xStatus tof_vl_poll(TofDevice *dev)
{
  if (dev == NULL || dev->ctx == NULL) return VL53L0X_ERR_IO;
  TofVl53l0xCtx *ctx = (TofVl53l0xCtx *)dev->ctx;
  return Vl53l0x_PollContinuous(&ctx->vl);
}

static void tof_vl_get_snapshot(const TofDevice *dev, TofSnapshot *out)
{
  if (out == NULL) return;
  memset(out, 0, sizeof(*out));
  if (dev == NULL || dev->ctx == NULL) return;
  const Vl53l0xDevice *vl = &((const TofVl53l0xCtx *)dev->ctx)->vl;
  out->initialized     = vl->initialized;
  out->sample_valid    = vl->sample_valid;
  out->model_id        = vl->model_id;
  out->range_status    = vl->range_status;
  out->distance_mm     = vl->distance_mm;
  out->raw_distance_mm = vl->raw_distance_mm;
  out->sample_count    = vl->sample_count;
  out->last_error      = vl->last_error;
}

static void tof_vl_mark_uninitialized(TofDevice *dev)
{
  if (dev == NULL || dev->ctx == NULL) return;
  ((TofVl53l0xCtx *)dev->ctx)->vl.initialized = 0U;
}

const TofOps g_tof_vl53l0x_ops = {
  .init               = tof_vl_init,
  .poll               = tof_vl_poll,
  .get_snapshot       = tof_vl_get_snapshot,
  .mark_uninitialized = tof_vl_mark_uninitialized
};

void TofVl53l0x_Bind(TofDevice *dev, TofVl53l0xCtx *ctx, uint32_t i2c_timeout_ms)
{
  memset(ctx, 0, sizeof(*ctx));
  ctx->i2c_timeout_ms = i2c_timeout_ms;
  dev->ops = &g_tof_vl53l0x_ops;
  dev->ctx = ctx;
}
