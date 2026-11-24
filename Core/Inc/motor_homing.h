#ifndef MOTOR_HOMING_H
#define MOTOR_HOMING_H

#include <stdint.h>

/* Output-shaft radians/rad/s; torque is native motor-side feedback in Nm. */
typedef enum { HOME_IDLE, HOME_SEEK, HOME_BACKOFF, HOME_DONE, HOME_FAILED } MotorHomingState;
typedef enum { HOME_OK, HOME_CANCELLED, HOME_FEEDBACK, HOME_OVER_TORQUE,
               HOME_TIMEOUT, HOME_TRAVEL, HOME_LOADED, HOME_CONFIG } MotorHomingError;
typedef struct {
  float contact_nm, abort_nm, speed_rad_s, travel_rad;
} MotorHomingConfig;
typedef struct {
  float position_rad, velocity_rad_s, torque_nm;
  uint32_t sequence, tick;
  uint8_t healthy;
} MotorHomingSample;
typedef struct {
  MotorHomingState state, failed_state;
  MotorHomingError error;
  MotorHomingConfig config;
  float start_rad, floor_rad, ceiling_rad;
  /* The backoff reference can lead feedback past the measured travel ceiling. */
  float reference_ceiling_rad;
  /* The first above-threshold sample fixes the backoff target. */
  float contact_rad, contact_torque_nm, backoff_target_rad;
  float reference_rad, velocity_rad_s, abort_torque_nm;
  uint32_t start_tick, phase_tick, last_sequence;
} MotorHoming;

int MotorHoming_Active(const MotorHoming *home);
int MotorHoming_Start(MotorHoming *home, const MotorHomingConfig *config,
                      const MotorHomingSample *sample, uint32_t now);
void MotorHoming_Update(MotorHoming *home, const MotorHomingSample *sample,
                        uint32_t now, float dt);
void MotorHoming_Cancel(MotorHoming *home, MotorHomingError error);
const char *MotorHoming_StateName(MotorHomingState state);
const char *MotorHoming_ErrorName(MotorHomingError error);

#endif
