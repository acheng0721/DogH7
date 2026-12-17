//用于实现安全监控功能，包括位置和扭矩限制检查，以及计算淡入淡出阻尼输出等功能。
#include "safety_monitor.h"
#include <math.h>

#define SAFETY_DEG_TO_RAD (0.01745329251994329577f)

int Safety_PositionOutsideLimits(float feedback_position_rad,
                                 float position_min_deg,
                                 float position_max_deg,
                                 float theta_min,
                                 float theta_max,
                                 float gear_ratio,
                                 float margin_rad)
{
  /* The drive may round an endpoint down by one native position code. */
  float tolerance = (theta_max - theta_min) / (65535.0f * gear_ratio);
  float total_margin = margin_rad + tolerance;
  return (feedback_position_rad < position_min_deg * SAFETY_DEG_TO_RAD - total_margin ||
          feedback_position_rad > position_max_deg * SAFETY_DEG_TO_RAD + total_margin)
             ? 1
             : 0;
}

int Safety_TorqueOutsideLimit(float feedback_torque_nm, float torque_limit_nm)
{
  return (torque_limit_nm > 0.0f && fabsf(feedback_torque_nm) > torque_limit_nm) ? 1 : 0;
}

void Safety_ComputeFadeDamp(const SafetyTorqueConfig *cfg,
                            uint32_t damp_elapsed_ms,
                            uint8_t is_hard_trip,
                            uint8_t is_overloaded_axis,
                            float mit_kp,
                            float mit_kd,
                            float damp_kd,
                            float hold_start_rad,
                            float hold_actual_rad,
                            SafetyFadeDampOutput *out)
{
  uint32_t fade_ms;
  if (is_hard_trip != 0U) {
    fade_ms = (is_overloaded_axis != 0U) ? cfg->hard_trip_fade_ms : cfg->hard_fade_ms;
  } else {
    fade_ms = (is_overloaded_axis != 0U) ? cfg->trip_axis_fade_ms : cfg->kp_fade_ms;
  }

  float kp_scale = 0.0f;
  if (fade_ms > 0U && damp_elapsed_ms < fade_ms) {
    float u = (float)damp_elapsed_ms / (float)fade_ms;
    kp_scale = 1.0f - u * u * (3.0f - 2.0f * u);
  }

  float kd_blend = 1.0f - kp_scale;
  float kp_eff = mit_kp * kp_scale;
  float kd_eff = mit_kd * kp_scale + damp_kd * kd_blend;

  if (cfg->damp_max_ms > cfg->kd_tail_fade_ms &&
      damp_elapsed_ms > (cfg->damp_max_ms - cfg->kd_tail_fade_ms)) {
    float tail_u = (float)(damp_elapsed_ms - (cfg->damp_max_ms - cfg->kd_tail_fade_ms)) /
                   (float)cfg->kd_tail_fade_ms;
    if (tail_u > 1.0f) {
      tail_u = 1.0f;
    }
    kd_eff *= (1.0f - tail_u * tail_u * (3.0f - 2.0f * tail_u));
  }

  out->hold_pos_rad = hold_actual_rad + (hold_start_rad - hold_actual_rad) * kp_scale;
  out->kp_eff = kp_eff;
  out->kd_eff = kd_eff;
}
