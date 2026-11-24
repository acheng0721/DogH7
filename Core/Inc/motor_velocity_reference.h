#ifndef MOTOR_VELOCITY_REFERENCE_H
#define MOTOR_VELOCITY_REFERENCE_H

/* Move the position reference toward the integrated velocity target. The
 * velocity feedforward follows the step that was actually taken. */
static inline float MotorVelocityReference_Step(float *position_rad, float target_rad,
                                                float speed_limit_rad_s, float dt)
{
  if (dt <= 0.0f) return 0.0f;

  float step = target_rad - *position_rad;
  float max_step = speed_limit_rad_s * dt;
  if (step > max_step)
  {
    *position_rad += max_step;
    return speed_limit_rad_s;
  }
  if (step < -max_step)
  {
    *position_rad -= max_step;
    return -speed_limit_rad_s;
  }

  *position_rad = target_rad;
  return step / dt;
}

#endif
