#ifndef TEST_MAIN_H
#define TEST_MAIN_H
#include <stdint.h>
#define FDCAN_STANDARD_ID 0U
#define FDCAN_DATA_FRAME 0U
#define FDCAN_DLC_BYTES_8 8U
#define FDCAN_DLC_BYTES_64 64U
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { uint32_t IdType, RxFrameType, DataLength, Identifier; } FDCAN_RxHeaderTypeDef;
typedef struct { uint32_t TXBTO; } FDCAN_TypeDef;
typedef struct { FDCAN_TypeDef *Instance; } FDCAN_HandleTypeDef;
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t milliseconds);
uint32_t HAL_FDCAN_GetError(void *handle);
#if DOGH7_MOTOR1_CALIBRATION
typedef struct { uint32_t BusOff, LastErrorCode, DataLastErrorCode; } FDCAN_ProtocolStatusTypeDef;
typedef struct { uint32_t TxErrorCnt, RxErrorCnt; } FDCAN_ErrorCountersTypeDef;
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(const void *handle, FDCAN_ProtocolStatusTypeDef *status);
HAL_StatusTypeDef HAL_FDCAN_GetErrorCounters(const void *handle, FDCAN_ErrorCountersTypeDef *counters);
#endif
#endif
