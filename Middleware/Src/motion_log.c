//用于实现动作日志记录功能，包括启动动作会话、记录采样数据、计算统计信息以及获取采样数据和动作持续时间等功能。
#include "motion_log.h"
#include <math.h>
#include <string.h>

static int16_t motion_log_to_centi(float value)
{
  if (!isfinite(value)) return 0;
  float scaled = value * 100.0f;
  if (scaled >= 32767.0f) return 32767;
  if (scaled <= -32767.0f) return -32767;
  return (int16_t)(scaled >= 0.0f ? (scaled + 0.5f) : (scaled - 0.5f));
}

static void motion_log_start_session(MotionLog_t *log,
                                     uint32_t now_ms,
                                     const float target_deg[MOTION_LOG_AXIS_COUNT])
{
  log->session_id++;
  log->start_tick_ms = now_ms;
  log->last_tick_ms = now_ms;
  log->last_sample_tick_ms = now_ms - MOTION_LOG_SAMPLE_PERIOD_MS;
  log->total_samples = 0U;
  log->head = 0U;
  log->count = 0U;
  log->idle_ms = 0U;
  log->recording = 1U;
  memset(log->stats, 0, sizeof(log->stats));
  for (uint8_t i = 0U; i < MOTION_LOG_AXIS_COUNT; i++)
  {
    log->anchor_target_deg[i] = target_deg[i];
  }
  log->anchor_valid = 1U;
}

static void motion_log_record_sample(MotionLog_t *log,
                                     uint32_t now_ms,
                                     const float target_deg[MOTION_LOG_AXIS_COUNT],
                                     const float actual_deg[MOTION_LOG_AXIS_COUNT],
                                     const float torque_nm[MOTION_LOG_AXIS_COUNT])
{
  MotionLogSample_t *slot = &log->samples[log->head];
  slot->tick_ms = now_ms;
  uint32_t rel_ms = now_ms - log->start_tick_ms;

  for (uint8_t i = 0U; i < MOTION_LOG_AXIS_COUNT; i++)
  {
    float tgt = isfinite(target_deg[i]) ? target_deg[i] : 0.0f;
    float act = isfinite(actual_deg[i]) ? actual_deg[i] : 0.0f;
    float tq = isfinite(torque_nm[i]) ? torque_nm[i] : 0.0f;
    float err = tgt - act;
    float abs_err = fabsf(err);
    float abs_tq = fabsf(tq);
    MotionLogAxisStats_t *st = &log->stats[i];

    slot->target_cdeg[i] = motion_log_to_centi(tgt);
    slot->actual_cdeg[i] = motion_log_to_centi(act);
    slot->torque_mnm[i] = motion_log_to_centi(tq);

    st->sum_abs_err_deg += abs_err;
    st->sum_sq_err_deg2 += err * err;
    if (err > st->max_pos_err_deg) st->max_pos_err_deg = err;
    if (err < st->min_neg_err_deg) st->min_neg_err_deg = err;
    if (abs_err >= st->max_abs_err_deg)
    {
      st->max_abs_err_deg = abs_err;
      st->worst_target_deg = tgt;
      st->worst_actual_deg = act;
      st->worst_torque_nm = tq;
      st->worst_rel_ms = rel_ms;
    }
    if (abs_tq > st->max_abs_torque_nm) st->max_abs_torque_nm = abs_tq;
  }

  log->head = (uint16_t)((log->head + 1U) % MOTION_LOG_CAPACITY);
  if (log->count < MOTION_LOG_CAPACITY) log->count++;
  log->total_samples++;
  log->last_sample_tick_ms = now_ms;
}

void MotionLog_Clear(MotionLog_t *log)
{
  uint32_t preserved_id = log->session_id;
  memset(log, 0, sizeof(*log));
  log->session_id = preserved_id;
}

void MotionLog_Freeze(MotionLog_t *log)
{
  log->recording = 0U;
  log->idle_ms = 0U;
}

void MotionLog_Step(MotionLog_t *log,
                    uint32_t now_ms,
                    uint8_t motion_active,
                    const float target_deg[MOTION_LOG_AXIS_COUNT],
                    const float actual_deg[MOTION_LOG_AXIS_COUNT],
                    const float torque_nm[MOTION_LOG_AXIS_COUNT])
{
  if (motion_active == 0U)
  {
    if (log->recording != 0U)
    {
      MotionLog_Freeze(log);
    }
    log->anchor_valid = 0U;
    return;
  }

  float max_delta = 0.0f;
  if (log->anchor_valid != 0U)
  {
    for (uint8_t i = 0U; i < MOTION_LOG_AXIS_COUNT; i++)
    {
      float d = fabsf(target_deg[i] - log->anchor_target_deg[i]);
      if (d > max_delta) max_delta = d;
    }
  }

  if (log->recording == 0U)
  {
    if (log->anchor_valid == 0U || max_delta >= MOTION_LOG_START_DELTA_DEG)
    {
      motion_log_start_session(log, now_ms, target_deg);
      motion_log_record_sample(log, now_ms, target_deg, actual_deg, torque_nm);
    }
    return;
  }

  uint32_t dt_ms = now_ms - log->last_tick_ms;
  if (dt_ms > 50U) dt_ms = 50U;
  log->last_tick_ms = now_ms;

  if (max_delta < MOTION_LOG_IDLE_DELTA_DEG)
  {
    if (log->idle_ms < 60000U) log->idle_ms = (uint16_t)(log->idle_ms + dt_ms);
  }
  else
  {
    log->idle_ms = 0U;
    for (uint8_t i = 0U; i < MOTION_LOG_AXIS_COUNT; i++)
    {
      log->anchor_target_deg[i] = target_deg[i];
    }
  }

  if ((uint32_t)(now_ms - log->last_sample_tick_ms) >= MOTION_LOG_SAMPLE_PERIOD_MS)
  {
    motion_log_record_sample(log, now_ms, target_deg, actual_deg, torque_nm);
  }

  if (log->idle_ms >= MOTION_LOG_IDLE_FREEZE_MS &&
      log->total_samples >= MOTION_LOG_MIN_SAMPLES_TO_FREEZE)
  {
    MotionLog_Freeze(log);
    for (uint8_t i = 0U; i < MOTION_LOG_AXIS_COUNT; i++)
    {
      log->anchor_target_deg[i] = target_deg[i];
    }
    log->anchor_valid = 1U;
  }
}

int MotionLog_GetSample(const MotionLog_t *log,
                        uint16_t chronological_index,
                        MotionLogSample_t *out)
{
  if (chronological_index >= log->count) return 0;
  uint16_t oldest = (log->count == MOTION_LOG_CAPACITY) ? log->head : 0U;
  uint16_t idx = (uint16_t)((oldest + chronological_index) % MOTION_LOG_CAPACITY);
  *out = log->samples[idx];
  return 1;
}

uint32_t MotionLog_DurationMs(const MotionLog_t *log)
{
  if (log->count < 2U) return 0U;
  MotionLogSample_t first, last;
  (void)MotionLog_GetSample(log, 0U, &first);
  (void)MotionLog_GetSample(log, (uint16_t)(log->count - 1U), &last);
  return last.tick_ms - first.tick_ms;
}
