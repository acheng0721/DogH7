#ifndef TEST_MAIN_H
#define TEST_MAIN_H
#include <stdint.h>
typedef int HAL_StatusTypeDef;
typedef int SPI_HandleTypeDef;
typedef int GPIO_PinState;
#define HAL_OK 0
#define HAL_ERROR 1
#define GPIO_PIN_SET 1
#define GPIO_PIN_RESET 0
#define W5500_CS_GPIO_Port 1
#define W5500_CS_Pin 0
#define W5500_RST_GPIO_Port 1
#define W5500_RST_Pin 1
#define FDCAN_STANDARD_ID 0U
#define FDCAN_DATA_FRAME 0U
#define FDCAN_DLC_BYTES_8 8U
typedef struct { uint32_t IdType, RxFrameType, DataLength, Identifier; } FDCAN_RxHeaderTypeDef;
uint32_t HAL_GetTick(void);
void HAL_GPIO_WritePin(int port, int pin, GPIO_PinState state);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *handle,
    const uint8_t *tx, uint8_t *rx, uint16_t size, uint32_t timeout);
#endif
