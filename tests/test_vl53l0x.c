#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "vl53l0x.h"

typedef struct
{
  uint8_t regs[256];
  uint8_t spad_nvm[6];
  uint8_t spad_written[6];
  uint8_t fail_io;
  uint8_t irq_ready;
  uint8_t range_status_reg;
  uint16_t range_mm;
  uint32_t tick;
  uint32_t write_count;
  uint32_t int_clear_count;
} MockVl53l0x;

static int mock_write(void *ctx, uint16_t dev_addr_8bit, uint8_t reg,
                      const uint8_t *data, uint16_t len)
{
  MockVl53l0x *m = (MockVl53l0x *)ctx;
  assert(dev_addr_8bit == VL53L0X_DEFAULT_ADDR_8BIT);
  if (m->fail_io) return -1;
  m->write_count++;
  if (reg == 0xB0U && len == 6U)
  {
    memcpy(m->spad_written, data, 6U);
    return 0;
  }
  for (uint16_t i = 0U; i < len; i++)
  {
    m->regs[(uint8_t)(reg + i)] = data[i];
  }
  if (reg == 0x83U && len == 1U && data[0] == 0x00U)
  {
    /* SPAD NVM info ready on next read. */
    m->regs[0x83U] = 0x01U;
  }
  if (m->regs[0xFFU] == 0x00U && reg == 0x00U && len == 1U && (data[0] & 0x01U) != 0U)
  {
    /* Single-ref calibration completes immediately (bank 0 SYSRANGE_START). */
    m->regs[0x13U] = 0x04U;
  }
  if (reg == 0x0BU && len == 1U && data[0] == 0x01U)
  {
    m->int_clear_count++;
    m->regs[0x13U] = 0x00U;
    m->irq_ready = 0U;
  }
  return 0;
}

static int mock_read(void *ctx, uint16_t dev_addr_8bit, uint8_t reg,
                     uint8_t *data, uint16_t len)
{
  MockVl53l0x *m = (MockVl53l0x *)ctx;
  assert(dev_addr_8bit == VL53L0X_DEFAULT_ADDR_8BIT);
  if (m->fail_io) return -1;
  if (reg == 0xB0U && len == 6U)
  {
    memcpy(data, m->spad_nvm, 6U);
    return 0;
  }
  if (reg == 0x13U && len == 1U)
  {
    data[0] = m->irq_ready ? 0x04U : m->regs[0x13U];
    return 0;
  }
  if (reg == 0x14U && len == 12U)
  {
    memset(data, 0, 12U);
    data[0] = (uint8_t)((m->range_status_reg & 0x0FU) << 3);
    data[10] = (uint8_t)(m->range_mm >> 8);
    data[11] = (uint8_t)(m->range_mm & 0xFFU);
    return 0;
  }
  for (uint16_t i = 0U; i < len; i++)
  {
    data[i] = m->regs[(uint8_t)(reg + i)];
  }
  return 0;
}

static uint32_t mock_tick(void *ctx)
{
  MockVl53l0x *m = (MockVl53l0x *)ctx;
  m->tick += 1U;
  return m->tick;
}

int main(void)
{
  MockVl53l0x m;
  Vl53l0xDevice dev;
  Vl53l0xBus bus = {mock_write, mock_read, mock_tick, &m, VL53L0X_DEFAULT_ADDR_8BIT};

  /* 1. I2C NACK / not connected */
  memset(&m, 0, sizeof(m));
  m.fail_io = 1U;
  assert(Vl53l0x_Init(&dev, &bus) == VL53L0X_ERR_IO);
  assert(dev.initialized == 0U);
  assert(dev.last_error == VL53L0X_ERR_IO);

  /* 2. Wrong model ID (e.g., VL53L1X = 0xEA) */
  memset(&m, 0, sizeof(m));
  m.regs[0xC0U] = 0xEAU;
  assert(Vl53l0x_Init(&dev, &bus) == VL53L0X_ERR_MODEL_ID);
  assert(dev.initialized == 0U);
  assert(dev.model_id == 0xEAU);

  /* 3. Valid VL53L0X init + SPAD selection + continuous mode */
  memset(&m, 0, sizeof(m));
  m.regs[0xC0U] = VL53L0X_MODEL_ID_EXPECTED;
  m.regs[0x91U] = 0x3CU;
  m.regs[0x92U] = (uint8_t)(0x80U | 4U); /* aperture SPAD, count = 4 */
  memset(m.spad_nvm, 0xFF, sizeof(m.spad_nvm));
  assert(Vl53l0x_Init(&dev, &bus) == VL53L0X_OK);
  assert(dev.initialized == 1U);
  assert(dev.stop_variable == 0x3CU);
  assert((m.regs[0x89U] & 0x01U) == 0x01U); /* 2.8V I/O enabled */
  assert(m.regs[0x01U] == 0xE8U);           /* DSS + Pre + Final sequence */
  assert(m.regs[0x00U] == 0x02U);           /* continuous back-to-back started */
  /* First 12 SPADs disabled (aperture starts at bit 12), next 4 enabled (bits 12..15). */
  assert(m.spad_written[0] == 0x00U);
  assert(m.spad_written[1] == 0xF0U);
  assert(m.spad_written[2] == 0x00U);

  /* 4. Poll when measurement is still running */
  assert(Vl53l0x_PollContinuous(&dev) == VL53L0X_ERR_NOT_READY);
  assert(dev.sample_count == 0U);

  /* 5. Valid range sample (245 mm, status=11 OK) */
  m.irq_ready = 1U;
  m.range_status_reg = 11U;
  m.range_mm = 245U;
  assert(Vl53l0x_PollContinuous(&dev) == VL53L0X_OK);
  assert(dev.sample_valid == 1U);
  assert(dev.distance_mm == 245U);
  assert(dev.raw_distance_mm == 245U);
  assert(dev.range_status == 11U);
  assert(dev.sample_count == 1U);
  assert(strcmp(Vl53l0x_RangeStatusName(dev.range_status), "OK") == 0);

  /* 6. Out-of-range sample (status=4 PHASE_FAIL, raw=8190 mm) */
  m.irq_ready = 1U;
  m.range_status_reg = 4U;
  m.range_mm = 8190U;
  assert(Vl53l0x_PollContinuous(&dev) == VL53L0X_OK);
  assert(dev.sample_valid == 0U);
  assert(dev.raw_distance_mm == 8190U);
  assert(dev.range_status == 4U);
  assert(strcmp(Vl53l0x_RangeStatusName(dev.range_status), "PHASE_FAIL") == 0);

  printf("PASS: VL53L0X init, SPAD map, continuous polling, valid/out-of-range and I2C error handling.\n");
  return 0;
}
