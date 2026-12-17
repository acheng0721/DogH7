#include "bsp_i2c.h"
#include "i2c.h"

void Bsp_I2c1RecoverIfBusy(void)
{
  if (HAL_I2C_GetState(&hi2c1) != HAL_I2C_STATE_READY) {
    (void)HAL_I2C_DeInit(&hi2c1);
    MX_I2C1_Init();
  }
}

BspStatus Bsp_I2c1MemWrite(uint16_t dev_addr_8bit, uint8_t reg,
                           const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
  HAL_StatusTypeDef st = HAL_I2C_Mem_Write(&hi2c1, dev_addr_8bit, reg,
                                           I2C_MEMADD_SIZE_8BIT,
                                           (uint8_t *)data, len, timeout_ms);
  return (st == HAL_OK) ? BSP_OK : BSP_ERROR;
}

BspStatus Bsp_I2c1MemRead(uint16_t dev_addr_8bit, uint8_t reg,
                          uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
  HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1, dev_addr_8bit, reg,
                                          I2C_MEMADD_SIZE_8BIT,
                                          data, len, timeout_ms);
  return (st == HAL_OK) ? BSP_OK : BSP_ERROR;
}
