#ifndef TEST_MAIN_H
#define TEST_MAIN_H
#include <stdint.h>
#define FDCAN_STANDARD_ID 0U
#define FDCAN_DATA_FRAME 0U
#define FDCAN_DLC_BYTES_8 8U
typedef struct { uint32_t IdType, RxFrameType, DataLength, Identifier; } FDCAN_RxHeaderTypeDef;
uint32_t HAL_GetTick(void);
#endif
