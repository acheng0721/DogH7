#ifndef WT_IMU_PROTOCOL_H
#define WT_IMU_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

/* WIT-Motion standard 11-byte binary frame definitions (JY901 / WT901 / HWT905, etc.):
 *   Byte 0:   0x55 header
 *   Byte 1:   Packet ID (0x51=Accel, 0x52=Gyro, 0x53=Angle)
 *   Byte 2..9: 4 little-endian int16_t fields
 *   Byte 10:  8-bit sum of bytes 0..9
 */
#define WT_IMU_FRAME_SIZE 11U
#define WT_IMU_HEADER     0x55U
#define WT_IMU_ID_ACCEL   0x51U
#define WT_IMU_ID_GYRO    0x52U
#define WT_IMU_ID_ANGLE   0x53U

#define WT_IMU_VALID_ACCEL (1U << 0)
#define WT_IMU_VALID_GYRO  (1U << 1)
#define WT_IMU_VALID_ANGLE (1U << 2)

#define WT_IMU_FRESH_MS   200U

typedef struct {
    float accel_g[3];        /* Linear acceleration (g), range +/-16 g */
    float gyro_dps[3];       /* Angular velocity (deg/s), range +/-2000 deg/s */
    float gyro_rad_s[3];     /* Angular velocity (rad/s) */
    float angle_deg[3];      /* Euler angles [roll, pitch, yaw] (deg), range +/-180 deg */
    float temp_c;            /* Sensor temperature (deg C) */
    uint8_t valid_mask;      /* Bit0=accel, Bit1=gyro, Bit2=angle */
    uint32_t received_at[3]; /* Last valid RX tick (ms) for [accel, gyro, angle] */
    uint32_t frames[3];      /* Valid frame counters for [accel, gyro, angle] */
} WtImuData;

typedef struct {
    uint8_t frame[WT_IMU_FRAME_SIZE];
    uint8_t index;
    uint32_t checksum_errors;
    WtImuData data;
} WtImuParser;

void WtImuParser_Init(WtImuParser *parser);
void WtImuParser_ResetFrame(WtImuParser *parser);
bool WtImuParser_Feed(WtImuParser *parser, uint8_t byte, uint32_t received_at_ms);

#endif
