#include "wt_imu_protocol.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

static void build_frame(uint8_t out[WT_IMU_FRAME_SIZE], uint8_t id,
                        int16_t d0, int16_t d1, int16_t d2, int16_t d3)
{
    out[0] = WT_IMU_HEADER;
    out[1] = id;
    out[2] = (uint8_t)((uint16_t)d0 & 0xFFU);
    out[3] = (uint8_t)(((uint16_t)d0 >> 8) & 0xFFU);
    out[4] = (uint8_t)((uint16_t)d1 & 0xFFU);
    out[5] = (uint8_t)(((uint16_t)d1 >> 8) & 0xFFU);
    out[6] = (uint8_t)((uint16_t)d2 & 0xFFU);
    out[7] = (uint8_t)(((uint16_t)d2 >> 8) & 0xFFU);
    out[8] = (uint8_t)((uint16_t)d3 & 0xFFU);
    out[9] = (uint8_t)(((uint16_t)d3 >> 8) & 0xFFU);
    uint8_t sum = 0U;
    for (unsigned i = 0U; i < 10U; ++i) sum = (uint8_t)(sum + out[i]);
    out[10] = sum;
}

static bool feed_bytes(WtImuParser *p, const uint8_t *buf, size_t n, uint32_t ts)
{
    bool completed = false;
    for (size_t i = 0U; i < n; ++i) {
        if (WtImuParser_Feed(p, buf[i], ts)) completed = true;
    }
    return completed;
}

int main(void)
{
    WtImuParser p;
    WtImuParser_Init(&p);
    assert(p.data.valid_mask == 0U && p.checksum_errors == 0U);

    /* Leading garbage before a valid 0x51 accel frame. */
    const uint8_t noise[] = {0x00, 0xAA, 0x55, 0x01, 0xFF};
    assert(!feed_bytes(&p, noise, sizeof(noise), 100U));

    uint8_t f[WT_IMU_FRAME_SIZE];
    /* Accel: (0, -1g, +1g), temp = 26.50 C */
    build_frame(f, WT_IMU_ID_ACCEL, 0, -2048, 2048, 2650);
    assert(feed_bytes(&p, f, sizeof(f), 110U));
    assert((p.data.valid_mask & WT_IMU_VALID_ACCEL) != 0U);
    assert(p.data.received_at[0] == 110U && p.data.frames[0] == 1U);
    assert(fabsf(p.data.accel_g[0]) < 1e-4f);
    assert(fabsf(p.data.accel_g[1] + 1.0f) < 1e-4f);
    assert(fabsf(p.data.accel_g[2] - 1.0f) < 1e-4f);
    assert(fabsf(p.data.temp_c - 26.5f) < 1e-4f);

    /* Gyro: (+1000 dps, -500 dps, +250 dps) */
    build_frame(f, WT_IMU_ID_GYRO, 16384, -8192, 4096, 0);
    assert(feed_bytes(&p, f, sizeof(f), 120U));
    assert((p.data.valid_mask & WT_IMU_VALID_GYRO) != 0U);
    assert(p.data.received_at[1] == 120U && p.data.frames[1] == 1U);
    assert(fabsf(p.data.gyro_dps[0] - 1000.0f) < 0.01f);
    assert(fabsf(p.data.gyro_dps[1] + 500.0f) < 0.01f);
    assert(fabsf(p.data.gyro_dps[2] - 250.0f) < 0.01f);
    assert(fabsf(p.data.gyro_rad_s[0] - 1000.0f * 0.0174532925f) < 0.001f);

    /* Angle: roll=+90 deg, pitch=-45 deg, yaw=+22.5 deg */
    build_frame(f, WT_IMU_ID_ANGLE, 16384, -8192, 4096, 0);
    assert(feed_bytes(&p, f, sizeof(f), 130U));
    assert((p.data.valid_mask & WT_IMU_VALID_ANGLE) != 0U);
    assert(p.data.received_at[2] == 130U && p.data.frames[2] == 1U);
    assert(fabsf(p.data.angle_deg[0] - 90.0f) < 0.01f);
    assert(fabsf(p.data.angle_deg[1] + 45.0f) < 0.01f);
    assert(fabsf(p.data.angle_deg[2] - 22.5f) < 0.01f);

    /* Corrupted frame containing a real 0x55 0x53 frame starting mid-way must resync cleanly. */
    uint8_t partial_bad[4] = {0x55, 0x52, 0x11, 0x22};
    uint8_t good_angle[WT_IMU_FRAME_SIZE];
    build_frame(good_angle, WT_IMU_ID_ANGLE, -4096, 2048, -16384, 0);
    assert(!feed_bytes(&p, partial_bad, sizeof(partial_bad), 200U));
    assert(feed_bytes(&p, good_angle, sizeof(good_angle), 205U));
    assert(p.checksum_errors == 1U);
    assert(p.data.frames[2] == 2U && p.data.received_at[2] == 205U);
    assert(fabsf(p.data.angle_deg[0] + 22.5f) < 0.01f);
    assert(fabsf(p.data.angle_deg[1] - 11.25f) < 0.01f);
    assert(fabsf(p.data.angle_deg[2] + 90.0f) < 0.01f);

    /* ResetFrame discards partial bytes without wiping last valid measurements or timestamps. */
    assert(!WtImuParser_Feed(&p, 0x55U, 210U));
    assert(!WtImuParser_Feed(&p, 0x53U, 210U));
    WtImuParser_ResetFrame(&p);
    assert(p.index == 0U && p.data.received_at[2] == 205U);
    assert(fabsf(p.data.angle_deg[2] + 90.0f) < 0.01f);

    puts("PASS: WIT IMU 11-byte binary protocol (accel/gyro/angle, checksum resync and reset).");
    return 0;
}
