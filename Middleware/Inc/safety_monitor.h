#ifndef SAFETY_MONITOR_H
#define SAFETY_MONITOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint32_t soft_debounce_ms;
  float hard_mult;
  uint32_t hard_debounce_ms;
  uint32_t kp_fade_ms;
  uint32_t trip_axis_fade_ms;
  uint32_t hard_fade_ms;
  uint32_t hard_trip_fade_ms;
  uint32_t damp_min_ms;
  uint32_t damp_max_ms;
  uint32_t kd_tail_fade_ms;
  uint32_t still_hold_ms;
  float still_vel_rad_s;
} SafetyTorqueConfig;

typedef struct {
  float hold_pos_rad;
  float kp_eff;
  float kd_eff;
} SafetyFadeDampOutput;

int Safety_PositionOutsideLimits(float feedback_position_rad,
                                 float position_min_deg,
                                 float position_max_deg,
                                 float theta_min,
                                 float theta_max,
                                 float gear_ratio,
                                 float margin_rad);

int Safety_TorqueOutsideLimit(float feedback_torque_nm, float torque_limit_nm);

void Safety_ComputeFadeDamp(const SafetyTorqueConfig *cfg,
                            uint32_t damp_elapsed_ms,
                            uint8_t is_hard_trip,
                            uint8_t is_overloaded_axis,
                            float mit_kp,
                            float mit_kd,
                            float damp_kd,
                            float hold_start_rad,
                            float hold_actual_rad,
                            SafetyFadeDampOutput *out);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_MONITOR_H */
