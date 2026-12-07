#ifndef WT_IMU_H
#define WT_IMU_H

#include "main.h"
#include "wt_imu_protocol.h"

/* Baud rate is configured in CubeMX and must match the sensor's current rate.
 * The firmware never changes sensor settings or writes its flash. */
#define WT_IMU_REPORT_PERIOD_MS 200U /* Z angle only, 5 Hz. */
#define WT_IMU_RX_CAPACITY 512U

HAL_StatusTypeDef WtImu_Init(UART_HandleTypeDef *sensor, UART_HandleTypeDef *host);
void WtImu_Process(void);
void WtImu_SetReportingEnabled(bool enabled);
bool WtImu_Recovering(void);
typedef struct {
    uint32_t rx_bytes, uart_errors, dropped_bytes, last_error;
    uint32_t checksum_errors, gyro_frames, angle_frames;
} WtImuDiagnostics;
/* Main-loop snapshot for diagnostics; never changes sensor settings. */
WtImuDiagnostics WtImu_GetDiagnostics(void);
/* Return true only for the sensor UART; route from the existing HAL callbacks. */
bool WtImu_RxCpltCallback(UART_HandleTypeDef *uart);
bool WtImu_ErrorCallback(UART_HandleTypeDef *uart);
/* Main-loop access only. Check per-group RX timestamps before control use. */
const WtImuData *WtImu_GetData(void);

#endif
