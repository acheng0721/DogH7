//用于配置狗的电机参数和安全扭矩参数，包括定义电机范围、轴配置以及安全扭矩配置，并提供获取这些配置的接口函数。
#include "dog_config.h"

static const MotorRange s_motor1_range = {
  MOTOR_THETA_MIN, MOTOR_THETA_MAX,
  MOTOR_VELOCITY_MIN, MOTOR_VELOCITY_MAX,
  MOTOR_KP_MIN, MOTOR_KP_MAX,
  MOTOR_KD_MIN, MOTOR_KD_MAX,
  MOTOR1_TORQUE_MIN, MOTOR1_TORQUE_MAX
};

#if !DOGH7_MOTOR1_CALIBRATION
static const MotorRange s_motor2_range = {
  MOTOR_THETA_MIN, MOTOR_THETA_MAX,
  MOTOR_VELOCITY_MIN, MOTOR_VELOCITY_MAX,
  MOTOR_KP_MIN, MOTOR_KP_MAX,
  MOTOR_KD_MIN, MOTOR_KD_MAX,
  MOTOR2_TORQUE_MIN, MOTOR2_TORQUE_MAX
};

static const MotorRange s_motor3_range = {
  MOTOR_THETA_MIN, MOTOR_THETA_MAX,
  MOTOR_VELOCITY_MIN, MOTOR_VELOCITY_MAX,
  MOTOR_KP_MIN, MOTOR_KP_MAX,
  MOTOR_KD_MIN, MOTOR_KD_MAX,
  MOTOR3_TORQUE_MIN, MOTOR3_TORQUE_MAX
};
#endif

static const MotorAxisConfig s_axis_configs[MOTOR_COUNT] = {
  {
    .bus = MOTOR_CAN_BUS_1, .id = MOTOR1_ID, .display_id = 1U, .axis_label = 'A',
    .range = &s_motor1_range, .gear_ratio = MOTOR1_GEAR_RATIO, .direction = MOTOR1_DIRECTION,
    .drive_zero_angle_deg = MOTOR1_DRIVE_ZERO_DEG,
    .position_min_deg = MOTOR1_POSITION_MIN_DEG, .position_max_deg = MOTOR1_POSITION_MAX_DEG,
    .default_position_speed_deg_s = MOTOR1_POSITION_SPEED_DEG_S,
    .mit_kp = MOTOR1_MIT_KP, .mit_kd = MOTOR1_MIT_KD, .damp_kd = MOTOR1_DAMP_KD,
    .torque_limit_nm = MOTOR1_TORQUE_LIMIT_NM,
    .motor_speed_warn_rad_s = MOTOR_KNEE_SPEED_WARN_RAD_S
  },
#if !DOGH7_MOTOR1_CALIBRATION
  {
    .bus = MOTOR_CAN_BUS_1, .id = MOTOR2_ID, .display_id = 2U, .axis_label = 'B',
    .range = &s_motor2_range, .gear_ratio = MOTOR2_GEAR_RATIO, .direction = MOTOR2_DIRECTION,
    .drive_zero_angle_deg = MOTOR2_DRIVE_ZERO_DEG,
    .position_min_deg = MOTOR2_POSITION_MIN_DEG, .position_max_deg = MOTOR2_POSITION_MAX_DEG,
    .default_position_speed_deg_s = MOTOR2_POSITION_SPEED_DEG_S,
    .mit_kp = MOTOR2_MIT_KP, .mit_kd = MOTOR2_MIT_KD, .damp_kd = MOTOR2_DAMP_KD,
    .torque_limit_nm = MOTOR2_TORQUE_LIMIT_NM,
    .motor_speed_warn_rad_s = MOTOR_THIGH_SPEED_WARN_RAD_S
  },
  {
    .bus = MOTOR_CAN_BUS_1, .id = MOTOR3_ID, .display_id = 3U, .axis_label = 'C',
    .range = &s_motor3_range, .gear_ratio = MOTOR3_GEAR_RATIO, .direction = MOTOR3_DIRECTION,
    .drive_zero_angle_deg = MOTOR3_DRIVE_ZERO_DEG,
    .position_min_deg = MOTOR3_POSITION_MIN_DEG, .position_max_deg = MOTOR3_POSITION_MAX_DEG,
    .default_position_speed_deg_s = MOTOR3_POSITION_SPEED_DEG_S,
    .mit_kp = MOTOR3_MIT_KP, .mit_kd = MOTOR3_MIT_KD, .damp_kd = MOTOR3_DAMP_KD,
    .torque_limit_nm = MOTOR3_TORQUE_LIMIT_NM,
    .motor_speed_warn_rad_s = MOTOR_HIP_SPEED_WARN_RAD_S
  },
  {
    .bus = MOTOR_CAN_BUS_1, .id = MOTOR4_ID, .display_id = 4U, .axis_label = 'D',
    .range = &s_motor1_range, .gear_ratio = MOTOR4_GEAR_RATIO, .direction = MOTOR4_DIRECTION,
    .drive_zero_angle_deg = MOTOR4_DRIVE_ZERO_DEG,
    .position_min_deg = MOTOR4_POSITION_MIN_DEG, .position_max_deg = MOTOR4_POSITION_MAX_DEG,
    .default_position_speed_deg_s = MOTOR4_POSITION_SPEED_DEG_S,
    .mit_kp = MOTOR1_MIT_KP, .mit_kd = MOTOR1_MIT_KD, .damp_kd = MOTOR1_DAMP_KD,
    .torque_limit_nm = MOTOR4_TORQUE_LIMIT_NM,
    .motor_speed_warn_rad_s = MOTOR_KNEE_SPEED_WARN_RAD_S
  },
  {
    .bus = MOTOR_CAN_BUS_1, .id = MOTOR5_ID, .display_id = 5U, .axis_label = 'E',
    .range = &s_motor2_range, .gear_ratio = MOTOR5_GEAR_RATIO, .direction = MOTOR5_DIRECTION,
    .drive_zero_angle_deg = MOTOR5_DRIVE_ZERO_DEG,
    .position_min_deg = MOTOR5_POSITION_MIN_DEG, .position_max_deg = MOTOR5_POSITION_MAX_DEG,
    .default_position_speed_deg_s = MOTOR5_POSITION_SPEED_DEG_S,
    .mit_kp = MOTOR2_MIT_KP, .mit_kd = MOTOR2_MIT_KD, .damp_kd = MOTOR2_DAMP_KD,
    .torque_limit_nm = MOTOR5_TORQUE_LIMIT_NM,
    .motor_speed_warn_rad_s = MOTOR_THIGH_SPEED_WARN_RAD_S
  },
  {
    .bus = MOTOR_CAN_BUS_1, .id = MOTOR6_ID, .display_id = 6U, .axis_label = 'F',
    .range = &s_motor3_range, .gear_ratio = MOTOR6_GEAR_RATIO, .direction = MOTOR6_DIRECTION,
    .drive_zero_angle_deg = MOTOR6_DRIVE_ZERO_DEG,
    .position_min_deg = MOTOR6_POSITION_MIN_DEG, .position_max_deg = MOTOR6_POSITION_MAX_DEG,
    .default_position_speed_deg_s = MOTOR6_POSITION_SPEED_DEG_S,
    .mit_kp = MOTOR3_MIT_KP, .mit_kd = MOTOR3_MIT_KD, .damp_kd = MOTOR3_DAMP_KD,
    .torque_limit_nm = MOTOR6_TORQUE_LIMIT_NM,
    .motor_speed_warn_rad_s = MOTOR_HIP_SPEED_WARN_RAD_S
  },
  {
    .bus = MOTOR_CAN_BUS_2, .id = MOTOR7_ID, .display_id = 7U, .axis_label = 'a',
    .range = &s_motor1_range, .gear_ratio = MOTOR7_GEAR_RATIO, .direction = MOTOR7_DIRECTION,
    .drive_zero_angle_deg = MOTOR7_DRIVE_ZERO_DEG,
    .position_min_deg = MOTOR7_POSITION_MIN_DEG, .position_max_deg = MOTOR7_POSITION_MAX_DEG,
    .default_position_speed_deg_s = MOTOR7_POSITION_SPEED_DEG_S,
    .mit_kp = MOTOR1_MIT_KP, .mit_kd = MOTOR1_MIT_KD, .damp_kd = MOTOR1_DAMP_KD,
    .torque_limit_nm = MOTOR7_TORQUE_LIMIT_NM,
    .motor_speed_warn_rad_s = MOTOR_KNEE_SPEED_WARN_RAD_S
  },
  {
    .bus = MOTOR_CAN_BUS_2, .id = MOTOR8_ID, .display_id = 8U, .axis_label = 'b',
    .range = &s_motor2_range, .gear_ratio = MOTOR8_GEAR_RATIO, .direction = MOTOR8_DIRECTION,
    .drive_zero_angle_deg = MOTOR8_DRIVE_ZERO_DEG,
    .position_min_deg = MOTOR8_POSITION_MIN_DEG, .position_max_deg = MOTOR8_POSITION_MAX_DEG,
    .default_position_speed_deg_s = MOTOR8_POSITION_SPEED_DEG_S,
    .mit_kp = MOTOR2_MIT_KP, .mit_kd = MOTOR2_MIT_KD, .damp_kd = MOTOR2_DAMP_KD,
    .torque_limit_nm = MOTOR8_TORQUE_LIMIT_NM,
    .motor_speed_warn_rad_s = MOTOR_THIGH_SPEED_WARN_RAD_S
  },
  {
    .bus = MOTOR_CAN_BUS_2, .id = MOTOR9_ID, .display_id = 9U, .axis_label = 'c',
    .range = &s_motor3_range, .gear_ratio = MOTOR9_GEAR_RATIO, .direction = MOTOR9_DIRECTION,
    .drive_zero_angle_deg = MOTOR9_DRIVE_ZERO_DEG,
    .position_min_deg = MOTOR9_POSITION_MIN_DEG, .position_max_deg = MOTOR9_POSITION_MAX_DEG,
    .default_position_speed_deg_s = MOTOR9_POSITION_SPEED_DEG_S,
    .mit_kp = MOTOR3_MIT_KP, .mit_kd = MOTOR3_MIT_KD, .damp_kd = MOTOR3_DAMP_KD,
    .torque_limit_nm = MOTOR9_TORQUE_LIMIT_NM,
    .motor_speed_warn_rad_s = MOTOR_HIP_SPEED_WARN_RAD_S
  },
  {
    .bus = MOTOR_CAN_BUS_2, .id = MOTOR10_ID, .display_id = 10U, .axis_label = 'd',
    .range = &s_motor1_range, .gear_ratio = MOTOR10_GEAR_RATIO, .direction = MOTOR10_DIRECTION,
    .drive_zero_angle_deg = MOTOR10_DRIVE_ZERO_DEG,
    .position_min_deg = MOTOR10_POSITION_MIN_DEG, .position_max_deg = MOTOR10_POSITION_MAX_DEG,
    .default_position_speed_deg_s = MOTOR10_POSITION_SPEED_DEG_S,
    .mit_kp = MOTOR1_MIT_KP, .mit_kd = MOTOR1_MIT_KD, .damp_kd = MOTOR1_DAMP_KD,
    .torque_limit_nm = MOTOR10_TORQUE_LIMIT_NM,
    .motor_speed_warn_rad_s = MOTOR_KNEE_SPEED_WARN_RAD_S
  },
  {
    .bus = MOTOR_CAN_BUS_2, .id = MOTOR11_ID, .display_id = 11U, .axis_label = 'e',
    .range = &s_motor2_range, .gear_ratio = MOTOR11_GEAR_RATIO, .direction = MOTOR11_DIRECTION,
    .drive_zero_angle_deg = MOTOR11_DRIVE_ZERO_DEG,
    .position_min_deg = MOTOR11_POSITION_MIN_DEG, .position_max_deg = MOTOR11_POSITION_MAX_DEG,
    .default_position_speed_deg_s = MOTOR11_POSITION_SPEED_DEG_S,
    .mit_kp = MOTOR2_MIT_KP, .mit_kd = MOTOR2_MIT_KD, .damp_kd = MOTOR2_DAMP_KD,
    .torque_limit_nm = MOTOR11_TORQUE_LIMIT_NM,
    .motor_speed_warn_rad_s = MOTOR_THIGH_SPEED_WARN_RAD_S
  },
  {
    .bus = MOTOR_CAN_BUS_2, .id = MOTOR12_ID, .display_id = 12U, .axis_label = 'f',
    .range = &s_motor3_range, .gear_ratio = MOTOR12_GEAR_RATIO, .direction = MOTOR12_DIRECTION,
    .drive_zero_angle_deg = MOTOR12_DRIVE_ZERO_DEG,
    .position_min_deg = MOTOR12_POSITION_MIN_DEG, .position_max_deg = MOTOR12_POSITION_MAX_DEG,
    .default_position_speed_deg_s = MOTOR12_POSITION_SPEED_DEG_S,
    .mit_kp = MOTOR3_MIT_KP, .mit_kd = MOTOR3_MIT_KD, .damp_kd = MOTOR3_DAMP_KD,
    .torque_limit_nm = MOTOR12_TORQUE_LIMIT_NM,
    .motor_speed_warn_rad_s = MOTOR_HIP_SPEED_WARN_RAD_S
  }
#endif
};

static const SafetyTorqueConfig s_safety_torque_cfg = {
  .soft_debounce_ms  = MOTOR_TORQUE_DEBOUNCE_MS,
  .hard_mult         = MOTOR_TORQUE_HARD_MULT,
  .hard_debounce_ms  = MOTOR_TORQUE_HARD_DEBOUNCE_MS,
  .kp_fade_ms        = MOTOR_TORQUE_KP_FADE_MS,
  .trip_axis_fade_ms = MOTOR_TORQUE_TRIP_AXIS_FADE_MS,
  .hard_fade_ms      = MOTOR_TORQUE_HARD_FADE_MS,
  .hard_trip_fade_ms = MOTOR_TORQUE_HARD_TRIP_FADE_MS,
  .damp_min_ms       = MOTOR_TORQUE_DAMP_MIN_MS,
  .damp_max_ms       = MOTOR_TORQUE_DAMP_MAX_MS,
  .kd_tail_fade_ms   = MOTOR_TORQUE_KD_TAIL_FADE_MS,
  .still_hold_ms     = MOTOR_TORQUE_STILL_HOLD_MS,
  .still_vel_rad_s   = MOTOR_TORQUE_STILL_VEL_RAD_S
};

const MotorAxisConfig *DogConfig_GetAxisConfigs(void)
{
  return s_axis_configs;
}

const SafetyTorqueConfig *DogConfig_GetSafetyTorqueConfig(void)
{
  return &s_safety_torque_cfg;
}
