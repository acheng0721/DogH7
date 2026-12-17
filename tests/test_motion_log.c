#include "motion_log.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void near(float actual, float expected, float tol)
{
  assert(fabsf(actual - expected) <= tol);
}

int main(void)
{
  MotionLog_t log;
  memset(&log, 0, sizeof(log));

  float tgt[MOTION_LOG_AXIS_COUNT] = {14.0f, -49.0f, 1.0f, 14.0f, -49.0f, 1.0f,
                                      14.0f, -49.0f, 1.0f, 14.0f, -49.0f, 1.0f};
  float act[MOTION_LOG_AXIS_COUNT] = {14.0f, -49.0f, 1.0f, 14.0f, -49.0f, 1.0f,
                                      14.0f, -49.0f, 1.0f, 14.0f, -49.0f, 1.0f};
  float tq[MOTION_LOG_AXIS_COUNT] = {0};

  /* Inactive motion must not record anything. */
  MotionLog_Step(&log, 100U, 0U, tgt, act, tq);
  assert(log.count == 0U && log.recording == 0U && log.session_id == 0U);

  /* Action 1: knee A ramps +14 -> +34 deg with +4.0 deg tracking lag and +3.5 Nm torque. */
  uint32_t t = 1000U;
  for (unsigned k = 0U; k < 40U; k++)
  {
    tgt[0] = 14.0f + 0.5f * (float)k;
    act[0] = tgt[0] - 4.0f;
    tq[0] = 3.5f;
    MotionLog_Step(&log, t, 1U, tgt, act, tq);
    t += 5U; /* 5 ms control loop -> records every 10 ms (20 samples) */
  }
  assert(log.session_id == 1U && log.recording == 1U);
  assert(log.count == 20U && log.total_samples == 20U);
  near(log.stats[0].max_pos_err_deg, 4.0f, 0.02f);
  near(log.stats[0].min_neg_err_deg, 0.0f, 0.02f);
  near(log.stats[0].max_abs_torque_nm, 3.5f, 0.02f);
  near(log.stats[0].sum_abs_err_deg / (float)log.total_samples, 4.0f, 0.02f);

  /* Hold constant targets (with tiny +/-0.05 deg IMU jitter) for >= 600 ms -> auto-freeze! */
  for (unsigned k = 0U; k < 140U; k++)
  {
    tgt[0] = 33.5f + ((k % 2U) ? 0.05f : -0.05f);
    act[0] = 33.5f;
    tq[0] = 0.2f;
    MotionLog_Step(&log, t, 1U, tgt, act, tq);
    t += 5U;
  }
  assert(log.recording == 0U);
  uint16_t frozen_count = log.count;
  assert(frozen_count > 20U && frozen_count < 100U);

  /* Staying stationary while frozen must NOT overwrite session 1. */
  for (unsigned k = 0U; k < 40U; k++)
  {
    MotionLog_Step(&log, t, 1U, tgt, act, tq);
    t += 5U;
  }
  assert(log.session_id == 1U && log.count == frozen_count);

  /* Action 2: new movement (>= 0.35 deg from anchor) auto-starts session 2 and wraps ring > 500! */
  for (unsigned k = 0U; k < 1100U; k++)
  {
    float phase = (float)k * 0.05f;
    tgt[3] = 20.0f + 10.0f * sinf(phase);
    act[3] = tgt[3] + 2.5f; /* negative error = -2.5 deg (overshoot / sag) */
    tq[3] = -4.2f;
    MotionLog_Step(&log, t, 1U, tgt, act, tq);
    t += 5U;
  }
  assert(log.session_id == 2U && log.recording == 1U);
  assert(log.count == MOTION_LOG_CAPACITY);
  assert(log.total_samples == 550U);
  near(log.stats[3].min_neg_err_deg, -2.5f, 0.02f);
  near(log.stats[3].max_abs_torque_nm, 4.2f, 0.02f);

  /* Chronological sample ordering after ring wrap must be strictly increasing by 10 ms. */
  MotionLogSample_t first, second, last;
  assert(MotionLog_GetSample(&log, 0U, &first));
  assert(MotionLog_GetSample(&log, 1U, &second));
  assert(MotionLog_GetSample(&log, MOTION_LOG_CAPACITY - 1U, &last));
  assert(!MotionLog_GetSample(&log, MOTION_LOG_CAPACITY, &last));
  assert(second.tick_ms - first.tick_ms == MOTION_LOG_SAMPLE_PERIOD_MS);
  assert(MotionLog_DurationMs(&log) == (MOTION_LOG_CAPACITY - 1U) * MOTION_LOG_SAMPLE_PERIOD_MS);

  /* Freeze preserves data; Clear wipes buffer while preserving monotonic session_id. */
  MotionLog_Freeze(&log);
  assert(log.recording == 0U && log.count == MOTION_LOG_CAPACITY);
  MotionLog_Clear(&log);
  assert(log.count == 0U && log.total_samples == 0U && log.session_id == 2U);

  puts("PASS: 12-axis MCU motion log auto-start, 100 Hz ring wrap, error stats and auto-freeze.");
  return 0;
}
