#ifndef BSP_I2C_H
#define BSP_I2C_H

#include <stdint.h>
#include "bsp_types.h"

#ifdef __cplusplus
extern "C" {
#endif

void Bsp_I2c1RecoverIfBusy(void);
BspStatus Bsp_I2c1MemWrite(uint16_t dev_addr_8bit, uint8_t reg,
                           const uint8_t *data, uint16_t len, uint32_t timeout_ms);
BspStatus Bsp_I2c1MemRead(uint16_t dev_addr_8bit, uint8_t reg,
                          uint8_t *data, uint16_t len, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* BSP_I2C_H */
