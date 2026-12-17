#include "vl53l0x.h"

#include <stddef.h>
#include <string.h>

#define REG_SYSRANGE_START                           (0x00U)
#define REG_SYSTEM_SEQUENCE_CONFIG                   (0x01U)
#define REG_SYSTEM_INTERRUPT_CONFIG_GPIO             (0x0AU)
#define REG_SYSTEM_INTERRUPT_CLEAR                   (0x0BU)
#define REG_RESULT_INTERRUPT_STATUS                  (0x13U)
#define REG_RESULT_RANGE_STATUS                      (0x14U)
#define REG_FINAL_RANGE_MIN_COUNT_RATE_RTN_LIMIT     (0x44U)
#define REG_MSRC_CONFIG_CONTROL                      (0x60U)
#define REG_GPIO_HV_MUX_ACTIVE_HIGH                  (0x84U)
#define REG_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV         (0x89U)
#define REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0         (0xB0U)
#define REG_IDENTIFICATION_MODEL_ID                  (0xC0U)

#define VL53L0X_CAL_TIMEOUT_MS                       (200U)
#define VL53L0X_SPAD_TIMEOUT_MS                      (100U)
#define VL53L0X_RANGE_VALID_CODE                     (11U)
#define VL53L0X_OUT_OF_RANGE_MM                      (8190U)

/* Standard ST / Pololu VL53L0X default tuning register table. */
static const uint8_t vl53l0x_default_tuning[][2] =
{
  {0xFFU, 0x01U}, {0x00U, 0x00U}, {0xFFU, 0x00U}, {0x09U, 0x00U},
  {0x10U, 0x00U}, {0x11U, 0x00U}, {0x24U, 0x01U}, {0x25U, 0xFFU},
  {0x75U, 0x00U}, {0xFFU, 0x01U}, {0x4EU, 0x2CU}, {0x48U, 0x00U},
  {0x30U, 0x20U}, {0xFFU, 0x00U}, {0x30U, 0x09U}, {0x54U, 0x00U},
  {0x31U, 0x04U}, {0x32U, 0x03U}, {0x40U, 0x83U}, {0x46U, 0x25U},
  {0x60U, 0x00U}, {0x27U, 0x00U}, {0x50U, 0x06U}, {0x51U, 0x00U},
  {0x52U, 0x96U}, {0x56U, 0x08U}, {0x57U, 0x30U}, {0x61U, 0x00U},
  {0x62U, 0x00U}, {0x64U, 0x00U}, {0x65U, 0x00U}, {0x66U, 0xA0U},
  {0xFFU, 0x01U}, {0x22U, 0x32U}, {0x47U, 0x14U}, {0x49U, 0xFFU},
  {0x4AU, 0x00U}, {0xFFU, 0x00U}, {0x7AU, 0x0AU}, {0x7BU, 0x00U},
  {0x78U, 0x21U}, {0xFFU, 0x01U}, {0x23U, 0x34U}, {0x42U, 0x00U},
  {0x44U, 0xFFU}, {0x45U, 0x26U}, {0x46U, 0x05U}, {0x40U, 0x40U},
  {0x0EU, 0x06U}, {0x20U, 0x1AU}, {0x43U, 0x40U}, {0xFFU, 0x00U},
  {0x34U, 0x03U}, {0x35U, 0x44U}, {0xFFU, 0x01U}, {0x31U, 0x04U},
  {0x4BU, 0x09U}, {0x4CU, 0x05U}, {0x4DU, 0x04U}, {0xFFU, 0x00U},
  {0x44U, 0x00U}, {0x45U, 0x20U}, {0x47U, 0x08U}, {0x48U, 0x28U},
  {0x67U, 0x00U}, {0x70U, 0x04U}, {0x71U, 0x01U}, {0x72U, 0xFEU},
  {0x76U, 0x00U}, {0x77U, 0x00U}, {0xFFU, 0x01U}, {0x0DU, 0x01U},
  {0xFFU, 0x00U}, {0x80U, 0x01U}, {0x01U, 0xF8U}, {0xFFU, 0x01U},
  {0x8EU, 0x01U}, {0x00U, 0x01U}, {0xFFU, 0x00U}, {0x80U, 0x00U}
};

static int vl53l0x_write_reg(Vl53l0xDevice *dev, uint8_t reg, uint8_t val)
{
  return dev->bus.write(dev->bus.ctx, dev->bus.addr_8bit, reg, &val, 1U);
}

static int vl53l0x_write_reg16(Vl53l0xDevice *dev, uint8_t reg, uint16_t val)
{
  uint8_t buf[2];
  buf[0] = (uint8_t)(val >> 8);
  buf[1] = (uint8_t)(val & 0xFFU);
  return dev->bus.write(dev->bus.ctx, dev->bus.addr_8bit, reg, buf, 2U);
}

static int vl53l0x_read_reg(Vl53l0xDevice *dev, uint8_t reg, uint8_t *val)
{
  return dev->bus.read(dev->bus.ctx, dev->bus.addr_8bit, reg, val, 1U);
}

static uint32_t vl53l0x_now(const Vl53l0xDevice *dev)
{
  return dev->bus.get_tick != NULL ? dev->bus.get_tick(dev->bus.ctx) : 0U;
}

static Vl53l0xStatus vl53l0x_get_spad_info(Vl53l0xDevice *dev,
                                           uint8_t *count,
                                           uint8_t *type_is_aperture)
{
  uint8_t tmp = 0U;
  uint32_t start = vl53l0x_now(dev);

  if (vl53l0x_write_reg(dev, 0x80U, 0x01U) != 0 ||
      vl53l0x_write_reg(dev, 0xFFU, 0x01U) != 0 ||
      vl53l0x_write_reg(dev, 0x00U, 0x00U) != 0 ||
      vl53l0x_write_reg(dev, 0xFFU, 0x06U) != 0 ||
      vl53l0x_read_reg(dev, 0x83U, &tmp) != 0 ||
      vl53l0x_write_reg(dev, 0x83U, (uint8_t)(tmp | 0x04U)) != 0 ||
      vl53l0x_write_reg(dev, 0xFFU, 0x07U) != 0 ||
      vl53l0x_write_reg(dev, 0x81U, 0x01U) != 0 ||
      vl53l0x_write_reg(dev, 0x80U, 0x01U) != 0 ||
      vl53l0x_write_reg(dev, 0x94U, 0x6BU) != 0 ||
      vl53l0x_write_reg(dev, 0x83U, 0x00U) != 0)
  {
    return VL53L0X_ERR_IO;
  }

  for (;;)
  {
    if (vl53l0x_read_reg(dev, 0x83U, &tmp) != 0)
    {
      return VL53L0X_ERR_IO;
    }
    if (tmp != 0x00U)
    {
      break;
    }
    if ((uint32_t)(vl53l0x_now(dev) - start) >= VL53L0X_SPAD_TIMEOUT_MS)
    {
      return VL53L0X_ERR_TIMEOUT;
    }
  }

  if (vl53l0x_write_reg(dev, 0x83U, 0x01U) != 0 ||
      vl53l0x_read_reg(dev, 0x92U, &tmp) != 0)
  {
    return VL53L0X_ERR_IO;
  }

  *count = (uint8_t)(tmp & 0x7FU);
  *type_is_aperture = (uint8_t)((tmp >> 7) & 0x01U);

  if (vl53l0x_write_reg(dev, 0x81U, 0x00U) != 0 ||
      vl53l0x_write_reg(dev, 0xFFU, 0x06U) != 0 ||
      vl53l0x_read_reg(dev, 0x83U, &tmp) != 0 ||
      vl53l0x_write_reg(dev, 0x83U, (uint8_t)(tmp & (uint8_t)~0x04U)) != 0 ||
      vl53l0x_write_reg(dev, 0xFFU, 0x01U) != 0 ||
      vl53l0x_write_reg(dev, 0x00U, 0x01U) != 0 ||
      vl53l0x_write_reg(dev, 0xFFU, 0x00U) != 0 ||
      vl53l0x_write_reg(dev, 0x80U, 0x00U) != 0)
  {
    return VL53L0X_ERR_IO;
  }

  return VL53L0X_OK;
}

static Vl53l0xStatus vl53l0x_perform_single_ref_cal(Vl53l0xDevice *dev,
                                                    uint8_t vhv_init_byte)
{
  uint8_t irq = 0U;
  uint32_t start = vl53l0x_now(dev);

  if (vl53l0x_write_reg(dev, REG_SYSRANGE_START, (uint8_t)(0x01U | vhv_init_byte)) != 0)
  {
    return VL53L0X_ERR_IO;
  }

  for (;;)
  {
    if (vl53l0x_read_reg(dev, REG_RESULT_INTERRUPT_STATUS, &irq) != 0)
    {
      return VL53L0X_ERR_IO;
    }
    if ((irq & 0x07U) != 0U)
    {
      break;
    }
    if ((uint32_t)(vl53l0x_now(dev) - start) >= VL53L0X_CAL_TIMEOUT_MS)
    {
      return VL53L0X_ERR_TIMEOUT;
    }
  }

  if (vl53l0x_write_reg(dev, REG_SYSTEM_INTERRUPT_CLEAR, 0x01U) != 0 ||
      vl53l0x_write_reg(dev, REG_SYSRANGE_START, 0x00U) != 0)
  {
    return VL53L0X_ERR_IO;
  }

  return VL53L0X_OK;
}

Vl53l0xStatus Vl53l0x_Init(Vl53l0xDevice *dev, const Vl53l0xBus *bus)
{
  uint8_t val = 0U;
  uint8_t spad_count = 0U;
  uint8_t spad_is_aperture = 0U;
  uint8_t ref_spad_map[6] = {0};
  Vl53l0xStatus status;

  if (dev == NULL || bus == NULL || bus->write == NULL || bus->read == NULL)
  {
    return VL53L0X_ERR_IO;
  }

  memset(dev, 0, sizeof(*dev));
  dev->bus = *bus;
  if (dev->bus.addr_8bit == 0U)
  {
    dev->bus.addr_8bit = VL53L0X_DEFAULT_ADDR_8BIT;
  }

  /* 1. Verify VL53L0X model ID (0xEE). */
  if (vl53l0x_read_reg(dev, REG_IDENTIFICATION_MODEL_ID, &dev->model_id) != 0)
  {
    dev->last_error = VL53L0X_ERR_IO;
    dev->io_error_count++;
    return VL53L0X_ERR_IO;
  }
  if (dev->model_id != VL53L0X_MODEL_ID_EXPECTED)
  {
    dev->last_error = VL53L0X_ERR_MODEL_ID;
    return VL53L0X_ERR_MODEL_ID;
  }

  /* 2. Configure 2.8V I/O mode (compatible with 3.3V STM32H7) and standard I2C. */
  if (vl53l0x_read_reg(dev, REG_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV, &val) != 0 ||
      vl53l0x_write_reg(dev, REG_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV, (uint8_t)(val | 0x01U)) != 0 ||
      vl53l0x_write_reg(dev, 0x88U, 0x00U) != 0 ||
      vl53l0x_write_reg(dev, 0x80U, 0x01U) != 0 ||
      vl53l0x_write_reg(dev, 0xFFU, 0x01U) != 0 ||
      vl53l0x_write_reg(dev, 0x00U, 0x00U) != 0 ||
      vl53l0x_read_reg(dev, 0x91U, &dev->stop_variable) != 0 ||
      vl53l0x_write_reg(dev, 0x00U, 0x01U) != 0 ||
      vl53l0x_write_reg(dev, 0xFFU, 0x00U) != 0 ||
      vl53l0x_write_reg(dev, 0x80U, 0x00U) != 0)
  {
    dev->last_error = VL53L0X_ERR_IO;
    dev->io_error_count++;
    return VL53L0X_ERR_IO;
  }

  /* 3. Disable MSRC/pre-range signal rate limit checks, set 0.25 MCPS limit. */
  if (vl53l0x_read_reg(dev, REG_MSRC_CONFIG_CONTROL, &val) != 0 ||
      vl53l0x_write_reg(dev, REG_MSRC_CONFIG_CONTROL, (uint8_t)(val | 0x12U)) != 0 ||
      vl53l0x_write_reg16(dev, REG_FINAL_RANGE_MIN_COUNT_RATE_RTN_LIMIT, 32U) != 0 ||
      vl53l0x_write_reg(dev, REG_SYSTEM_SEQUENCE_CONFIG, 0xFFU) != 0)
  {
    dev->last_error = VL53L0X_ERR_IO;
    dev->io_error_count++;
    return VL53L0X_ERR_IO;
  }

  /* 4. Load factory SPAD info and apply SPAD enable map. */
  status = vl53l0x_get_spad_info(dev, &spad_count, &spad_is_aperture);
  if (status != VL53L0X_OK)
  {
    dev->last_error = status;
    return status;
  }

  if (dev->bus.read(dev->bus.ctx, dev->bus.addr_8bit,
                    REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6U) != 0 ||
      vl53l0x_write_reg(dev, 0xFFU, 0x01U) != 0 ||
      vl53l0x_write_reg(dev, 0x4FU, 0x00U) != 0 ||
      vl53l0x_write_reg(dev, 0x4EU, 0x2CU) != 0 ||
      vl53l0x_write_reg(dev, 0xFFU, 0x00U) != 0 ||
      vl53l0x_write_reg(dev, 0xB6U, 0xB4U) != 0)
  {
    dev->last_error = VL53L0X_ERR_IO;
    dev->io_error_count++;
    return VL53L0X_ERR_IO;
  }

  uint8_t first_spad_to_enable = spad_is_aperture != 0U ? 12U : 0U;
  uint8_t spads_enabled = 0U;
  for (uint8_t i = 0U; i < 48U; i++)
  {
    uint8_t byte_idx = (uint8_t)(i / 8U);
    uint8_t bit_mask = (uint8_t)(1U << (i % 8U));
    if (i < first_spad_to_enable || spads_enabled == spad_count)
    {
      ref_spad_map[byte_idx] &= (uint8_t)~bit_mask;
    }
    else if ((ref_spad_map[byte_idx] & bit_mask) != 0U)
    {
      spads_enabled++;
    }
  }

  if (dev->bus.write(dev->bus.ctx, dev->bus.addr_8bit,
                     REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6U) != 0)
  {
    dev->last_error = VL53L0X_ERR_IO;
    dev->io_error_count++;
    return VL53L0X_ERR_IO;
  }

  /* 5. Load ST default tuning settings. */
  for (size_t i = 0U; i < sizeof(vl53l0x_default_tuning) / sizeof(vl53l0x_default_tuning[0]); i++)
  {
    if (vl53l0x_write_reg(dev, vl53l0x_default_tuning[i][0], vl53l0x_default_tuning[i][1]) != 0)
    {
      dev->last_error = VL53L0X_ERR_IO;
      dev->io_error_count++;
      return VL53L0X_ERR_IO;
    }
  }

  /* 6. Configure interrupt on new sample ready (active low). */
  if (vl53l0x_write_reg(dev, REG_SYSTEM_INTERRUPT_CONFIG_GPIO, 0x04U) != 0 ||
      vl53l0x_read_reg(dev, REG_GPIO_HV_MUX_ACTIVE_HIGH, &val) != 0 ||
      vl53l0x_write_reg(dev, REG_GPIO_HV_MUX_ACTIVE_HIGH, (uint8_t)(val & (uint8_t)~0x10U)) != 0 ||
      vl53l0x_write_reg(dev, REG_SYSTEM_INTERRUPT_CLEAR, 0x01U) != 0)
  {
    dev->last_error = VL53L0X_ERR_IO;
    dev->io_error_count++;
    return VL53L0X_ERR_IO;
  }

  /* 7. Run VHV and Phase reference calibrations, then enable DSS + Pre + Final range. */
  if (vl53l0x_write_reg(dev, REG_SYSTEM_SEQUENCE_CONFIG, 0x01U) != 0)
  {
    dev->last_error = VL53L0X_ERR_IO;
    return VL53L0X_ERR_IO;
  }
  status = vl53l0x_perform_single_ref_cal(dev, 0x40U);
  if (status != VL53L0X_OK)
  {
    dev->last_error = status;
    return status;
  }

  if (vl53l0x_write_reg(dev, REG_SYSTEM_SEQUENCE_CONFIG, 0x02U) != 0)
  {
    dev->last_error = VL53L0X_ERR_IO;
    return VL53L0X_ERR_IO;
  }
  status = vl53l0x_perform_single_ref_cal(dev, 0x00U);
  if (status != VL53L0X_OK)
  {
    dev->last_error = status;
    return status;
  }

  if (vl53l0x_write_reg(dev, REG_SYSTEM_SEQUENCE_CONFIG, 0xE8U) != 0)
  {
    dev->last_error = VL53L0X_ERR_IO;
    return VL53L0X_ERR_IO;
  }

  /* 8. Start continuous back-to-back ranging (~33 ms period). */
  if (vl53l0x_write_reg(dev, 0x80U, 0x01U) != 0 ||
      vl53l0x_write_reg(dev, 0xFFU, 0x01U) != 0 ||
      vl53l0x_write_reg(dev, 0x00U, 0x00U) != 0 ||
      vl53l0x_write_reg(dev, 0x91U, dev->stop_variable) != 0 ||
      vl53l0x_write_reg(dev, 0x00U, 0x01U) != 0 ||
      vl53l0x_write_reg(dev, 0xFFU, 0x00U) != 0 ||
      vl53l0x_write_reg(dev, 0x80U, 0x00U) != 0 ||
      vl53l0x_write_reg(dev, REG_SYSRANGE_START, 0x02U) != 0)
  {
    dev->last_error = VL53L0X_ERR_IO;
    dev->io_error_count++;
    return VL53L0X_ERR_IO;
  }

  dev->initialized = 1U;
  dev->last_error = VL53L0X_OK;
  return VL53L0X_OK;
}

Vl53l0xStatus Vl53l0x_PollContinuous(Vl53l0xDevice *dev)
{
  uint8_t irq = 0U;
  uint8_t result[12];

  if (dev == NULL || dev->initialized == 0U)
  {
    return VL53L0X_ERR_IO;
  }

  if (vl53l0x_read_reg(dev, REG_RESULT_INTERRUPT_STATUS, &irq) != 0)
  {
    dev->io_error_count++;
    dev->last_error = VL53L0X_ERR_IO;
    return VL53L0X_ERR_IO;
  }

  if ((irq & 0x07U) == 0U)
  {
    return VL53L0X_ERR_NOT_READY;
  }

  if (dev->bus.read(dev->bus.ctx, dev->bus.addr_8bit,
                    REG_RESULT_RANGE_STATUS, result, sizeof(result)) != 0 ||
      vl53l0x_write_reg(dev, REG_SYSTEM_INTERRUPT_CLEAR, 0x01U) != 0)
  {
    dev->io_error_count++;
    dev->last_error = VL53L0X_ERR_IO;
    return VL53L0X_ERR_IO;
  }

  dev->range_status = (uint8_t)((result[0] & 0x78U) >> 3);
  dev->raw_distance_mm = (uint16_t)(((uint16_t)result[10] << 8) | result[11]);
  dev->sample_count++;
  dev->last_sample_tick = vl53l0x_now(dev);

  if (dev->range_status == VL53L0X_RANGE_VALID_CODE &&
      dev->raw_distance_mm < VL53L0X_OUT_OF_RANGE_MM)
  {
    dev->distance_mm = dev->raw_distance_mm;
    dev->sample_valid = 1U;
  }
  else
  {
    dev->sample_valid = 0U;
  }

  dev->last_error = VL53L0X_OK;
  return VL53L0X_OK;
}

const char *Vl53l0x_RangeStatusName(uint8_t range_status)
{
  switch (range_status)
  {
    case 1U:  return "SIGMA_FAIL";
    case 2U:  return "SIGNAL_FAIL";
    case 3U:  return "MIN_RANGE";
    case 4U:  return "PHASE_FAIL";
    case 5U:  return "HW_FAIL";
    case 7U:  return "WRAP_FAIL";
    case 8U:  return "ALGO_UNDERFLOW";
    case 11U: return "OK";
    default:  return "INVALID";
  }
}
