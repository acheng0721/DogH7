//用于实现WT IMU协议解析功能，包括初始化解析器、重置帧、喂入字节数据以及解析加速度计、陀螺仪和角度数据等功能。
#include "wt_imu_protocol.h"

#include <string.h>

#define WT_IMU_DEG_TO_RAD (0.01745329251994329577f)

static int16_t decode_i16_le(const uint8_t *p)
{
    uint16_t raw = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
    return (int16_t)raw;
}

static bool is_known_packet_id(uint8_t id)
{
    return id >= 0x50U && id <= 0x5FU;
}

static void resync_after_error(WtImuParser *parser)
{
    /* Scan inside the failed 11-byte window for the next 0x55 header so a real
     * frame starting inside corrupted bytes is never discarded. */
    for (uint8_t i = 1U; i < WT_IMU_FRAME_SIZE; ++i) {
        if (parser->frame[i] == WT_IMU_HEADER) {
            uint8_t remaining = (uint8_t)(WT_IMU_FRAME_SIZE - i);
            if (remaining >= 2U && !is_known_packet_id(parser->frame[i + 1U])) {
                continue;
            }
            memmove(parser->frame, &parser->frame[i], remaining);
            parser->index = remaining;
            return;
        }
    }
    parser->index = 0U;
}

void WtImuParser_Init(WtImuParser *parser)
{
    if (parser == NULL) return;
    memset(parser, 0, sizeof(*parser));
}

void WtImuParser_ResetFrame(WtImuParser *parser)
{
    if (parser == NULL) return;
    parser->index = 0U;
}

bool WtImuParser_Feed(WtImuParser *parser, uint8_t byte, uint32_t received_at_ms)
{
    if (parser == NULL) return false;

    if (parser->index == 0U) {
        if (byte != WT_IMU_HEADER) return false;
        parser->frame[0] = byte;
        parser->index = 1U;
        return false;
    }

    if (parser->index == 1U && !is_known_packet_id(byte)) {
        if (byte == WT_IMU_HEADER) {
            parser->frame[0] = WT_IMU_HEADER;
            parser->index = 1U;
        } else {
            parser->index = 0U;
        }
        return false;
    }

    parser->frame[parser->index++] = byte;
    if (parser->index < WT_IMU_FRAME_SIZE) return false;

    uint8_t sum = 0U;
    for (uint8_t i = 0U; i < WT_IMU_FRAME_SIZE - 1U; ++i) {
        sum = (uint8_t)(sum + parser->frame[i]);
    }
    if (sum != parser->frame[WT_IMU_FRAME_SIZE - 1U]) {
        ++parser->checksum_errors;
        resync_after_error(parser);
        return false;
    }

    int16_t raw0 = decode_i16_le(&parser->frame[2]);
    int16_t raw1 = decode_i16_le(&parser->frame[4]);
    int16_t raw2 = decode_i16_le(&parser->frame[6]);
    int16_t raw3 = decode_i16_le(&parser->frame[8]);
    uint8_t id = parser->frame[1];
    parser->index = 0U;

    if (id == WT_IMU_ID_ACCEL) {
        parser->data.accel_g[0] = (float)raw0 * (16.0f / 32768.0f);
        parser->data.accel_g[1] = (float)raw1 * (16.0f / 32768.0f);
        parser->data.accel_g[2] = (float)raw2 * (16.0f / 32768.0f);
        parser->data.temp_c = (float)raw3 * 0.01f;
        parser->data.valid_mask |= WT_IMU_VALID_ACCEL;
        parser->data.received_at[0] = received_at_ms;
        ++parser->data.frames[0];
        return true;
    }

    if (id == WT_IMU_ID_GYRO) {
        const float dps_scale = 2000.0f / 32768.0f;
        parser->data.gyro_dps[0] = (float)raw0 * dps_scale;
        parser->data.gyro_dps[1] = (float)raw1 * dps_scale;
        parser->data.gyro_dps[2] = (float)raw2 * dps_scale;
        parser->data.gyro_rad_s[0] = parser->data.gyro_dps[0] * WT_IMU_DEG_TO_RAD;
        parser->data.gyro_rad_s[1] = parser->data.gyro_dps[1] * WT_IMU_DEG_TO_RAD;
        parser->data.gyro_rad_s[2] = parser->data.gyro_dps[2] * WT_IMU_DEG_TO_RAD;
        parser->data.valid_mask |= WT_IMU_VALID_GYRO;
        parser->data.received_at[1] = received_at_ms;
        ++parser->data.frames[1];
        return true;
    }

    if (id == WT_IMU_ID_ANGLE) {
        const float deg_scale = 180.0f / 32768.0f;
        parser->data.angle_deg[0] = (float)raw0 * deg_scale;
        parser->data.angle_deg[1] = (float)raw1 * deg_scale;
        parser->data.angle_deg[2] = (float)raw2 * deg_scale;
        parser->data.valid_mask |= WT_IMU_VALID_ANGLE;
        parser->data.received_at[2] = received_at_ms;
        ++parser->data.frames[2];
        return true;
    }

    return true;
}
