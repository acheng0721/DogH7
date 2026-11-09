#ifndef TEST_SPI_H
#define TEST_SPI_H
#include "main.h"
extern SPI_HandleTypeDef hspi1;
HAL_StatusTypeDef SPI1_Recover(void);
uint32_t HAL_SPI_GetError(const SPI_HandleTypeDef *handle);
#endif
